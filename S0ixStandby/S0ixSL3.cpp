//
//  S0ixSL3.cpp
//  S0ixStandby — Surface Laptop 3 (Intel Ice Lake) wake-source, PMC/SLP_S0
//  debug, and runtime experiment extensions on top of upstream v0.11.9.
//
//  Kept in a dedicated translation unit so upstream S0ixStandby updates rebase
//  with minimal touchpoints in S0ixStandby.cpp / S0ixStandby.hpp.
//
//  Boot-args (every "-s0ixfoo" flag is also accepted as "s0ixfoo=1" because
//  OpenCore with SecureBootModel drops "-s..." arguments in boot.efi):
//    s0ixsciwake=1    unmask the ACPI SCI in the IOAPIC for the Deep Idle halt
//    s0ixpwrbtn=1     alias for -s0ixpwrbtnwake; also clears PWRBTN_STS at wake
//                     after recording it and publishes Wake Type = "User"
//                     (disable User wake promotion with s0ixpwrbtnuser=0)
//    s0ixsamwake=1|2  arm SAM wake GPIO 0xAA (GPP_F10, GPI0 IRQ 14) during Deep
//                     Idle when lid is open so built-in keyboard/touchpad wake
//                     the laptop (1 = let buffered HID promote DarkWake->FullWake;
//                     2 = also publish Wake Type = "User" directly)
//    s0ixgpekeep=1    keep s0ixecgpe enabled while awake (250 ms timer; needed
//                     when an SSDT gives LID0 a _PRW on that GPE)
//    s0ixslps0dbg=1   latch & decode Ice Lake slp_s0_debug_status (0x10B4..BC)
//    s0ixdbg=1        also enables Ice Lake PMC LTR/PPFEAR & live C-state readout
//    s0ixrt=1         runtime control via IORegistryEntrySetCFProperty(
//                     "S0ixControl", {rpd3: 0|1})
//    s0ixwdog=N       arm the boot CPU's TSC-deadline timer N s ahead at halt
//    s0ixwakepanic=N  panic with wake diagnostics if publish() hasn't run in N s
//
//  SPDX-License-Identifier: BSD-3-Clause
//

#include "S0ixStandby.hpp"
#include <IOKit/IOLib.h>
#include <IOKit/acpi/IOACPIPlatformExpert.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <libkern/OSByteOrder.h>
#include <libkern/libkern.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <architecture/i386/pio.h>

#define LOG(fmt, ...)  s0ixLog(fmt, ##__VA_ARGS__)

static const uint32_t kSleepTypeDeepIdle = 7;   // kIOPMSleepTypeDeepIdle

static inline void snAdd(size_t &n, size_t cap, int r)
{
	if (r <= 0 || cap == 0 || n >= cap) return;
	size_t add = (size_t)r;
	n = (add < cap - n) ? (n + add) : (cap - 1);
}

static inline uint64_t rdmsr(uint32_t msr)
{
	uint32_t lo, hi;
	asm volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(msr));
	return ((uint64_t)hi << 32) | lo;
}

static inline void wrmsr(uint32_t msr, uint64_t v)
{
	asm volatile("wrmsr" : : "c"(msr), "a"((uint32_t)v), "d"((uint32_t)(v >> 32)));
}

static inline uint64_t rdtsc()
{
	uint32_t lo, hi;
	asm volatile("rdtsc" : "=a"(lo), "=d"(hi));
	return ((uint64_t)hi << 32) | lo;
}

static inline uint32_t ioapicRead(volatile uint32_t *base, uint32_t reg)
{
	base[0] = reg;              // IOREGSEL
	return base[4];             // IOWIN at +0x10
}

static inline void ioapicWrite(volatile uint32_t *base, uint32_t reg, uint32_t v)
{
	base[0] = reg;
	base[4] = v;
}

static uint16_t sl3PciCapOff(IOPCIDevice *d, uint8_t id)
{
	UInt8 off = 0;
	return d->findPCICapability(id, &off) ? off : 0;
}

// --- Boot-args -------------------------------------------------------------

void S0ixStandby::sl3ParseBootArgs()
{
	sl3SciWake = s0ixBootArg("-s0ixsciwake");
	sl3ClearPwrbtnSts = s0ixBootArg("-s0ixpwrbtn");
	{
		uint32_t v = 1;
		if (PE_parse_boot_argn("s0ixpwrbtnuser", &v, sizeof(v)))
			sl3PwrbtnUserWake = (v != 0);
	}
	{
		uint32_t v = 0;
		if (PE_parse_boot_argn("s0ixsamwake", &v, sizeof(v)) && v)
			sl3SamWakeMode = (uint8_t)(v > 2u ? 2u : v);
	}
	sl3GpeKeep = s0ixBootArg("-s0ixgpekeep");
	sl3RtControl = s0ixBootArg("-s0ixrt");
	sl3RpD3 = s0ixBootArg("-s0ixrpd3");
	sl3XsqdEnable = s0ixBootArg("-s0ixxsqd");
	uint32_t mphy = 0;
	if (PE_parse_boot_argn("s0ixmphy", &mphy, sizeof(mphy)))
		sl3MphyMask = mphy;
	uint32_t l12d0 = 0;
	if (PE_parse_boot_argn("s0ixl12d0", &l12d0, sizeof(l12d0)) && l12d0)
		sl3L12D0Mode = (uint8_t)(l12d0 > 2u ? 2u : l12d0);
}

bool S0ixStandby::sl3NeedQuiesce() const
{
	return sl3WdogSecs != 0 || sl3Ioapic != nullptr || sl3GpioCom1 != nullptr || sl3PmcDiag || sl3SlpS0Dbg || sl3XsqdEnable;
}

// --- LAPIC & TSC-deadline watchdog (s0ixwdog=N) ----------------------------

static const uint32_t kMsrApicBase = 0x1B, kMsrTscDeadline = 0x6E0, kMsrX2LvtTimer = 0x832;

uint32_t S0ixStandby::sl3LvtTimer()
{
	if (sl3X2Apic) return (uint32_t)rdmsr(kMsrX2LvtTimer);
	if (sl3Lapic) return sl3Lapic[0x320 / 4];
	return 0xFFFFFFFFu;
}

void S0ixStandby::sl3SetupLapic()
{
	if (sl3Lapic || sl3X2Apic) return;
	uint64_t base = rdmsr(kMsrApicBase);
	sl3X2Apic = (base & (1ULL << 10)) != 0;
	if (sl3X2Apic) return;
	IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(base & 0xFFFFFF000ULL, 0x1000, kIODirectionIn);
	if (!md) return;
	sl3LapicMap = md->map(kIOMapInhibitCache);
	md->release();
	if (sl3LapicMap) sl3Lapic = reinterpret_cast<volatile uint32_t *>(sl3LapicMap->getVirtualAddress());
}

void S0ixStandby::sl3SetupWatchdog()
{
	uint32_t secs = 0;
	if (!PE_parse_boot_argn("s0ixwdog", &secs, sizeof(secs)) || !secs) {
		setProperty("Watchdog wake", "off (boot-arg s0ixwdog=<seconds>)");
		return;
	}
	if (secs > 3600) secs = 3600;

	uint64_t t0 = rdtsc(), a0 = mach_absolute_time();
	IODelay(20000);
	uint64_t t1 = rdtsc(), a1 = mach_absolute_time();
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(a1 - a0, &ns);
	if (ns) sl3TscHz = (t1 - t0) * 1000000000ULL / ns;

	sl3SetupLapic();
	uint32_t lvt = sl3LvtTimer();
	bool deadline = lvt != 0xFFFFFFFFu && ((lvt >> 17) & 3) == 2;
	char buf[160];
	if (!sl3TscHz || !deadline) {
		snprintf(buf, sizeof(buf), "unavailable: TSC %llu Hz, LVT timer 0x%08x (%s APIC), not TSC-deadline mode",
		         (unsigned long long)sl3TscHz, lvt, sl3X2Apic ? "x2" : "x");
		setProperty("Watchdog wake", buf);
		LOG("watchdog %s", buf);
		return;
	}
	sl3WdogSecs = secs;
	snprintf(buf, sizeof(buf), "armed: %u s after each Deep Idle halt (TSC %llu Hz, LVT timer 0x%08x, %s APIC)",
	         secs, (unsigned long long)sl3TscHz, lvt, sl3X2Apic ? "x2" : "x");
	setProperty("Watchdog wake", buf);
	LOG("watchdog %s", buf);
}

// --- SCI IOAPIC routing & unmasking (s0ixsciwake=1) ------------------------

void S0ixStandby::sl3SetupSci()
{
	sl3SetupLapic();
	const OSData *fadt = acpiTable("FACP");
	if (!fadt || fadt->getLength() < 48) { setProperty("SCI", "unavailable: short FADT"); return; }
	const uint8_t *f = static_cast<const uint8_t *>(fadt->getBytesNoCopy());
	uint32_t irq = OSReadLittleInt16(f, 46);

	const OSData *madt = acpiTable("APIC");
	if (!madt || madt->getLength() < 44) { setProperty("SCI", "unavailable: no MADT"); return; }
	const uint8_t *m = static_cast<const uint8_t *>(madt->getBytesNoCopy());
	uint32_t mlen = OSReadLittleInt32(m, 4);
	if (mlen > madt->getLength()) mlen = madt->getLength();

	uint32_t gsi = irq;
	struct { uint64_t addr; uint32_t base; } io[8] {};
	uint32_t nio = 0;
	for (uint32_t off = 44; off + 2 <= mlen; ) {
		uint8_t type = m[off], l = m[off + 1];
		if (l < 2 || off + l > mlen) break;
		if (type == 1 && l >= 12 && nio < 8) {
			io[nio].addr = OSReadLittleInt32(m, off + 4);
			io[nio].base = OSReadLittleInt32(m, off + 8);
			nio++;
		}
		if (type == 2 && l >= 10 && m[off + 3] == irq)
			gsi = OSReadLittleInt32(m, off + 4);
		off += l;
	}
	int best = -1;
	for (uint32_t i = 0; i < nio; i++)
		if (io[i].base <= gsi && (best < 0 || io[i].base > io[best].base)) best = (int)i;
	if (best < 0) { setProperty("SCI", "unavailable: no IOAPIC for the SCI"); return; }

	IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(io[best].addr, 0x1000, kIODirectionInOut);
	if (md) {
		sl3IoapicMap = md->map(kIOMapInhibitCache);
		md->release();
		if (sl3IoapicMap) sl3Ioapic = reinterpret_cast<volatile uint32_t *>(sl3IoapicMap->getVirtualAddress());
	}
	if (!sl3Ioapic) { setProperty("SCI", "unavailable: IOAPIC not mappable"); return; }

	sl3IoapicBase = io[best].base;
	{
		uint32_t sel = sl3Ioapic[0];
		sl3IoapicMaxEntry = (ioapicRead(sl3Ioapic, 0x01u) >> 16) & 0xFFu;
		sl3Ioapic[0] = sel;
	}
	sl3SciGsi = gsi;
	sl3SciPin = gsi - io[best].base;
	char buf[192];
	snprintf(buf, sizeof(buf), "IRQ %u = GSI %u, IOAPIC 0x%llx pin %u (max %u); read at each Deep Idle halt%s%s",
	         irq, gsi, (unsigned long long)io[best].addr, sl3SciPin, sl3IoapicMaxEntry,
	         sl3SciWake ? "; unmasked for the halt (s0ixsciwake)" : "",
	         pwrbtnWake ? (sl3ClearPwrbtnSts ? "; PWRBTN_EN armed for the halt (s0ixpwrbtn)" : "; PWRBTN_EN armed for the halt (-s0ixpwrbtnwake)") : "");
	setProperty("SCI", buf);
	LOG("SCI %s", buf);
}

// --- SAM GPIO wake (0xAA = GPP_F10) & Power button pad diag (0x23 = GPP_B3) ---
// Ice Lake-LP (INT3455) register offsets (verified against Linux pinctrl-icelake.c):
//   Community 0 (bar 0): pin_base 0;   GPP_B = reg_num 1, base 8, padown_num 1 -> GPP_B3  = padno 11, bit 3
//   Community 1 (bar 1): pin_base 59;  GPP_F = reg_num 2, base 104, padown_num 6 -> GPP_F10 = padno 55, bit 10
static const uint32_t kIclRevId       = 0x000u;
static const uint32_t kIclPadBar      = 0x00Cu;
static const uint32_t kIclPadOwnBase  = 0x020u;
static const uint32_t kIclLockBase    = 0x080u;
static const uint32_t kIclHostOwnBase = 0x0B0u;
static const uint32_t kIclGpiIsBase   = 0x100u;
static const uint32_t kIclGpiIeBase   = 0x110u;

static const uint32_t kSamPadNo       = 55u;   // hw_pin 114 - pin_base 59
static const uint32_t kSamRegNum      = 2u;    // GPP_F
static const uint32_t kSamBit         = 10u;   // GPP_F10
static const uint32_t kSamPadOwnOff   = kIclPadOwnBase + (6u + (kSamBit / 8u)) * 4u; // 0x03C
static const uint32_t kSamPadOwnShift = (kSamBit % 8u) * 4u;                         // 8
static const uint32_t kSamLockOff     = kIclLockBase + kSamRegNum * 8u;              // 0x090
static const uint32_t kSamHostOwnOff  = kIclHostOwnBase + kSamRegNum * 4u;           // 0x0B8
static const uint32_t kSamGpiIsOff    = kIclGpiIsBase + kSamRegNum * 4u;             // 0x108
static const uint32_t kSamGpiIeOff    = kIclGpiIeBase + kSamRegNum * 4u;             // 0x118

static const uint32_t kPwrPadNo       = 11u;   // hw_pin 11 - pin_base 0
static const uint32_t kPwrRegNum      = 1u;    // GPP_B
static const uint32_t kPwrBit         = 3u;    // GPP_B3
static const uint32_t kPwrHostOwnOff  = kIclHostOwnBase + kPwrRegNum * 4u;           // 0x0B4
static const uint32_t kPwrGpiIsOff    = kIclGpiIsBase + kPwrRegNum * 4u;             // 0x104
static const uint32_t kPwrGpiIeOff    = kIclGpiIeBase + kPwrRegNum * 4u;             // 0x114

static const uint32_t kPadCfgRxState  = 1u << 1;
static const uint32_t kPadCfgRxDis    = 1u << 9;
static const uint32_t kPadCfgPmodeMsk = 0xFu << 10;
static const uint32_t kPadCfgRoutMsk  = 0xFu << 17; // NMI/SMI/SCI/IOxAPIC direct routing
static const uint32_t kPadCfgRxInv    = 1u << 23;
static const uint32_t kPadCfgRxEvMsk  = 3u << 25;
static const uint32_t kPadCfgRxEvEdge = 1u << 25;

static bool sl3InitCommunityGeom(volatile uint32_t *base, uint32_t maxPadNo, uint32_t &padBarOut, uint32_t &strideOut)
{
	if (!base) return false;
	uint32_t rev = (base[kIclRevId / 4u] >> 16) & 0xFFFFu;
	uint32_t padbar = base[kIclPadBar / 4u];
	uint32_t stride = (rev >= 0x94u) ? 16u : 8u;
	if (padbar == 0 || padbar == 0xFFFFFFFFu || (padbar & 3u) != 0) return false;
	if ((uint64_t)padbar + (uint64_t)(maxPadNo + 1u) * stride > 0x10000ULL) return false;
	padBarOut = padbar;
	strideOut = stride;
	return true;
}

void S0ixStandby::sl3SetupSamWake()
{
	if (!sl3WakeTypeKey) sl3WakeTypeKey = OSSymbol::withCString(kIOPMRootDomainWakeTypeKey);
	if (!sl3WakeTypeUser) sl3WakeTypeUser = OSString::withCString("User");

	// Find LID0 (PNP0C0D) once for wake-time lid verification.
	if (!sl3LidDev) {
		if (const IORegistryPlane *plane = IORegistryEntry::getPlane("IOACPIPlane")) {
			if (IORegistryIterator *it = IORegistryIterator::iterateOver(plane, kIORegistryIterateRecursively)) {
				OSString *hid = OSString::withCString("PNP0C0D");
				while (IORegistryEntry *e = it->getNextObject()) {
					IOACPIPlatformDevice *d = OSDynamicCast(IOACPIPlatformDevice, e);
					if (d && hid && d->compareName(hid, nullptr)) {
						sl3LidDev = d;
						sl3LidDev->retain();
						break;
					}
				}
				OSSafeReleaseNULL(hid);
				it->release();
			}
		}
	}

	if (sl3GpioMapped) return;
	// Only Ice Lake-LP (CPU model 0x7E) uses this GPI0 community layout.
	if (cpuModel != 0x7Eu) {
		setProperty("SL3 SAM wake", "off (not Ice Lake-LP)");
		return;
	}

	IOService *gpioDev = nullptr;
	if (OSDictionary *m = nameMatching("INT3455")) {
		if (OSIterator *it = getMatchingServices(m)) {
			if (IOService *s = OSDynamicCast(IOService, it->getNextObject())) {
				gpioDev = s;
				gpioDev->retain();
			}
			it->release();
		}
		m->release();
	}
	if (!gpioDev) {
		setProperty("SL3 SAM wake", "pending: INT3455 (GPI0) not matched yet");
		return;
	}

	// Read GPI0 IOAPIC GSI from IOInterruptSpecifiers[0].
	if (OSObject *prop = gpioDev->copyProperty("IOInterruptSpecifiers")) {
		OSArray *specs = OSDynamicCast(OSArray, prop);
		OSData *spec = specs ? OSDynamicCast(OSData, specs->getObject(0)) : nullptr;
		if (spec && spec->getLength() >= 4) {
			uint32_t gsi = 0;
			memcpy(&gsi, spec->getBytesNoCopy(), sizeof(gsi));
			if (sl3Ioapic && gsi >= sl3IoapicBase && (gsi - sl3IoapicBase) <= sl3IoapicMaxEntry) {
				sl3GpioGsi = gsi;
				sl3GpioPin = gsi - sl3IoapicBase;
				sl3GpioPinValid = true;
			}
		}
		prop->release();
	}

	// Map Community 0 (read-only diag for GPP_B3) and Community 1 (RW for GPP_F10).
	if (gpioDev->getDeviceMemoryCount() >= 2) {
		if (IODeviceMemory *m0 = gpioDev->getDeviceMemoryWithIndex(0)) {
			IOByteCount segLen = 0;
			addr64_t phys = (m0->getLength() >= 0x10000) ? m0->getPhysicalSegment(0, &segLen) : 0;
			if (phys && segLen >= 0x10000) {
				if (IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(phys, 0x10000, kIODirectionIn)) {
					sl3GpioCom0Map = md->map(kIOMapInhibitCache);
					md->release();
					if (sl3GpioCom0Map) {
						volatile uint32_t *p = reinterpret_cast<volatile uint32_t *>(sl3GpioCom0Map->getVirtualAddress());
						if (sl3InitCommunityGeom(p, kPwrPadNo, sl3GpioCom0PadBar, sl3GpioCom0Stride))
							sl3GpioCom0 = p;
						else
							OSSafeReleaseNULL(sl3GpioCom0Map);
					}
				}
			}
		}
		if (IODeviceMemory *m1 = gpioDev->getDeviceMemoryWithIndex(1)) {
			IOByteCount segLen = 0;
			addr64_t phys = (m1->getLength() >= 0x10000) ? m1->getPhysicalSegment(0, &segLen) : 0;
			if (phys && segLen >= 0x10000) {
				if (IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(phys, 0x10000, kIODirectionInOut)) {
					sl3GpioCom1Map = md->map(kIOMapInhibitCache);
					md->release();
					if (sl3GpioCom1Map) {
						volatile uint32_t *p = reinterpret_cast<volatile uint32_t *>(sl3GpioCom1Map->getVirtualAddress());
						if (sl3InitCommunityGeom(p, kSamPadNo, sl3GpioCom1PadBar, sl3GpioCom1Stride))
							sl3GpioCom1 = p;
						else
							OSSafeReleaseNULL(sl3GpioCom1Map);
					}
				}
			}
		}
	}
	gpioDev->release();

	sl3GpioMapped = (sl3GpioCom1 != nullptr);
	sl3PublishBootPads();

	char buf[192];
	snprintf(buf, sizeof(buf), "%s (s0ixsamwake=%u); GPI0 GSI %u (pin %u %s), Com0 %s, Com1 %s; PWRBTN User wake %s",
	         sl3SamWakeMode == 0 ? "diag only" : (sl3SamWakeMode == 1 ? "armed (HID DarkWake->FullWake)" : "armed (direct User wake)"),
	         sl3SamWakeMode, sl3GpioGsi, sl3GpioPin, sl3GpioPinValid ? "ok" : "invalid",
	         sl3GpioCom0 ? "ok" : "no", sl3GpioCom1 ? "ok" : "no",
	         (sl3ClearPwrbtnSts && sl3PwrbtnUserWake) ? "on" : "off");
	setProperty("SL3 SAM wake", buf);
	LOG("SL3 SAM wake: %s", buf);
}

void S0ixStandby::sl3PublishBootPads()
{
	char buf[256];
	size_t n = 0;
	buf[0] = 0;
	if (sl3GpioCom1) {
		uint32_t pad0 = sl3GpioCom1[(sl3GpioCom1PadBar + kSamPadNo * sl3GpioCom1Stride) / 4u];
		uint32_t own  = (sl3GpioCom1[kSamPadOwnOff / 4u] >> kSamPadOwnShift) & 0xFu;
		uint32_t lock = (sl3GpioCom1[kSamLockOff / 4u] >> kSamBit) & 1u;
		uint32_t hown = (sl3GpioCom1[kSamHostOwnOff / 4u] >> kSamBit) & 1u;
		uint32_t is   = (sl3GpioCom1[kSamGpiIsOff / 4u] >> kSamBit) & 1u;
		uint32_t ie   = (sl3GpioCom1[kSamGpiIeOff / 4u] >> kSamBit) & 1u;
		snAdd(n, sizeof(buf), snprintf(buf + n, sizeof(buf) - n,
		      "GPP_F10(0xAA): PAD0=0x%08x RX=%u RXEV=%u OWN=%u LOCK=%u HOWN=%u IS=%u IE=%u",
		      pad0, (pad0 >> 1) & 1u, (pad0 >> 25) & 3u, own, lock, hown, is, ie));
	}
	if (sl3GpioCom0) {
		uint32_t pad0 = sl3GpioCom0[(sl3GpioCom0PadBar + kPwrPadNo * sl3GpioCom0Stride) / 4u];
		uint32_t hown = (sl3GpioCom0[kPwrHostOwnOff / 4u] >> kPwrBit) & 1u;
		uint32_t is   = (sl3GpioCom0[kPwrGpiIsOff / 4u] >> kPwrBit) & 1u;
		uint32_t ie   = (sl3GpioCom0[kPwrGpiIeOff / 4u] >> kPwrBit) & 1u;
		snAdd(n, sizeof(buf), snprintf(buf + n, sizeof(buf) - n,
		      "%sGPP_B3(0x23): PAD0=0x%08x RX=%u RXEV=%u HOWN=%u IS=%u IE=%u",
		      n ? " | " : "", pad0, (pad0 >> 1) & 1u, (pad0 >> 25) & 3u, hown, is, ie));
	}
	if (n) setProperty("SL3 GPIO pads at boot", buf);
}

void S0ixStandby::sl3ReportUserWake(const char *source)
{
	IOPMrootDomain *root = getPMRootDomain();
	if (!root || !sl3WakeTypeKey || !sl3WakeTypeUser) {
		snprintf(sl3LastUserWake, sizeof(sl3LastUserWake), "%s: no root domain", source);
		return;
	}
	// Check live firmware _LID before promoting to FullWake (never light up inside a closed lid).
	if (sl3LidDev) {
		UInt32 lidVal = 0;
		if (sl3LidDev->evaluateInteger("_LID", &lidVal) != kIOReturnSuccess) {
			snprintf(sl3LastUserWake, sizeof(sl3LastUserWake), "%s: _LID eval failed (kept dark)", source);
			return;
		}
		if (!lidVal) {
			snprintf(sl3LastUserWake, sizeof(sl3LastUserWake), "%s: lid closed (kept dark)", source);
			return;
		}
	} else if (!sl3LidOpenAtSleep) {
		snprintf(sl3LastUserWake, sizeof(sl3LastUserWake), "%s: lid closed at sleep and no LID0 (kept dark)", source);
		return;
	}
	OSObject *obj = root->copyProperty(kIOPMRootDomainWakeTypeKey);
	OSString *cur = OSDynamicCast(OSString, obj);
	if (cur && cur->getLength() > 0) {
		snprintf(sl3LastUserWake, sizeof(sl3LastUserWake), "%s: kept existing Wake Type '%s'", source, cur->getCStringNoCopy());
	} else {
		root->setProperty(sl3WakeTypeKey, sl3WakeTypeUser);
		sl3UserWakeCount++;
		snprintf(sl3LastUserWake, sizeof(sl3LastUserWake), "%s: published Wake Type 'User' (total %u)", source, sl3UserWakeCount);
	}
	OSSafeReleaseNULL(obj);
}

void S0ixStandby::sl3PublishSamWake()
{
	if (sl3LastUserWake[0])
		setProperty("SL3 User wake", sl3LastUserWake);
	if (!sl3SamDiagValid) return;
	sl3SamDiagValid = false;
	char buf[384];
	snprintf(buf, sizeof(buf),
	         "mode=%u lidOpen=%u arm=%s; samWakes=%u gpioUnmasks=%u; "
	         "IRQ%u RTE 0x%08x->0x%08x (IRR=%u); "
	         "GPP_F10 halt: PAD0=0x%08x(RX=%u) HOWN=%u IS=%u IE=%u OWN=%u LOCK=%u | "
	         "armed: PAD0=0x%08x IE=%u | "
	         "active: PAD0=0x%08x(RX=%u) IS=%u IE=%u",
	         sl3SamWakeMode, sl3LidOpenAtSleep ? 1u : 0u, sl3SamArmNote[0] ? sl3SamArmNote : "-",
	         sl3SamWakeCount, sl3GpioUnmaskCount,
	         sl3GpioGsi, sl3GpioRteAtHalt, sl3GpioRteAtActive, (sl3GpioRteAtActive >> 14) & 1u,
	         sl3SamPad0AtHalt, (sl3SamPad0AtHalt >> 1) & 1u, (sl3SamHostOwnAtHalt >> kSamBit) & 1u,
	         (sl3SamIsAtHalt >> kSamBit) & 1u, (sl3SamIeAtHalt >> kSamBit) & 1u,
	         sl3SamOwnAtHalt, sl3SamLockAtHalt,
	         sl3SamPad0Armed, (sl3SamIeArmed >> kSamBit) & 1u,
	         sl3SamPad0AtActive, (sl3SamPad0AtActive >> 1) & 1u,
	         (sl3SamIsAtActive >> kSamBit) & 1u, (sl3SamIeAtActive >> kSamBit) & 1u);
	setProperty("SL3 SAM wake at last halt", buf);

	if (sl3GpioCom0) {
		char pb[192];
		snprintf(pb, sizeof(pb),
		         "GPP_B3(0x23) halt: PAD0=0x%08x(RX=%u) IS=%u IE=%u | active: PAD0=0x%08x(RX=%u) IS=%u",
		         sl3PwrPad0AtHalt, (sl3PwrPad0AtHalt >> 1) & 1u,
		         (sl3PwrIsAtHalt >> kPwrBit) & 1u, (sl3PwrIeAtHalt >> kPwrBit) & 1u,
		         sl3PwrPad0AtActive, (sl3PwrPad0AtActive >> 1) & 1u, (sl3PwrIsAtActive >> kPwrBit) & 1u);
		setProperty("SL3 PWRBTN pad at last halt", pb);
	}
}

void S0ixStandby::sl3PublishSci()
{
	if (!sl3SciValid) return;
	sl3SciValid = false;
	char buf[224];
	uint32_t r = sl3SciRteAtHalt;
	snprintf(buf, sizeof(buf), "RTE 0x%08x (vector 0x%02x, %s, %s, %s)%s; after the halt 0x%08x; TPR 0x%02x PPR 0x%02x",
	         r, r & 0xFFu, (r >> 16) & 1 ? "MASKED" : "unmasked", (r >> 15) & 1 ? "level" : "edge",
	         (r >> 14) & 1 ? "remote IRR set" : "remote IRR clear",
	         (sl3SciWake && ((r >> 16) & 1)) ? ", unmasked by s0ixsciwake" : "",
	         sl3SciRteAtActive, sl3TprAtHalt & 0xFFu, sl3PprAtHalt & 0xFFu);
	setProperty("SCI at last halt", buf);
	setProperty("SCI unmasks", (unsigned long long)sl3SciUnmaskCount, 32);
	if (sl3ClearPwrbtnSts)
		setProperty("SL3 PWRBTN wakes", (unsigned long long)sl3PwrbtnWakes, 32);
}

// --- GPE keep-alive timer (s0ixgpekeep=1) ----------------------------------

void S0ixStandby::sl3GpeKeepTimerFired(OSObject *owner, IOTimerEventSource *sender)
{
	S0ixStandby *self = OSDynamicCast(S0ixStandby, owner);
	if (!self) return;
	if (!self->sl3InSleep && self->gpe0EnPort && self->ecGpe != 0xFFFFFFFFu) {
		uint16_t ep = (uint16_t)(self->gpe0EnPort + self->ecGpe / 8);
		uint16_t sp = (uint16_t)(self->gpe0StsPort + self->ecGpe / 8);
		uint8_t m = (uint8_t)(1u << (self->ecGpe % 8));
		uint8_t en = inb(ep);
		if (!(en & m)) {
			if (!(inb(sp) & m) || ++self->sl3GpeKeepStale >= 4) {
				outb(ep, (uint8_t)(en | m));
				self->sl3GpeKeepCount++;
				self->sl3GpeKeepStale = 0;
			}
		} else {
			self->sl3GpeKeepStale = 0;
		}
	}
	sender->setTimeoutMS(250);
}

// --- Wake stall watchdog panic (s0ixwakepanic=N) ---------------------------

void S0ixStandby::sl3WakeCheckFired(thread_call_param_t param, thread_call_param_t)
{
	S0ixStandby *self = static_cast<S0ixStandby *>(param);
	if (!self || self->sl3WakePublished) return;
	panic("S0ixStandby: wake #%u stalled: publish() has not run %u s after the wake action "
	      "(step %u/4, sleep type %u; GPU verdict %u, reset %u in %u us, engines 0x%x; watchdog wakes %u)",
	      self->sleepCount, self->sl3WakePanicSecs, self->sl3WakeStep, self->lastSleepType,
	      self->gpuVerdict, self->gpuResetResult, self->gpuResetUs, self->gpuEnginesReady, self->sl3WdogFired);
}

// --- Ice Lake PMC diagnostics & slp_s0_debug_status (s0ixslps0dbg=1) -------

static const uint32_t kSl3PmcSlpS0 = 0x193C, kSl3PmcPmCfg = 0x1818, kSl3PmcPpfear0 = 0x1D90;

struct Sl3LtrReg { uint32_t off; const char *name; };
static const Sl3LtrReg kSl3LtrRegs[] = {
	{ 0x1B50, "CURRENT_PLATFORM" }, { 0x1B54, "AGGREGATED_SYSTEM" },
	{ 0x1B60, "SOUTHPORT_A" }, { 0x1B64, "SOUTHPORT_B" }, { 0x1B68, "SATA" }, { 0x1B6C, "GIGABIT_ETHERNET" },
	{ 0x1B70, "XHCI" }, { 0x1B74, "Reserved" }, { 0x1B78, "ME" }, { 0x1B7C, "EVA" },
	{ 0x1B80, "SOUTHPORT_C" }, { 0x1B84, "HD_AUDIO" }, { 0x1B88, "CNV" }, { 0x1B8C, "LPSS" },
	{ 0x1B90, "SOUTHPORT_D" }, { 0x1B94, "SOUTHPORT_E" }, { 0x1B98, "CAMERA" }, { 0x1B9C, "ESPI" },
	{ 0x1BA0, "SCC" }, { 0x1BA4, "ISH" }, { 0x1BA8, "UFSX2" }, { 0x1BAC, "EMMC" }, { 0x1BFC, "WIGIG" },
};

static void sl3LtrFormat(uint32_t half, char *out, size_t size)
{
	if (!(half & 0x8000u)) { snprintf(out, size, "none"); return; }
	uint32_t val = half & 0x3FFu, sc = (half >> 10) & 7u;
	if (sc > 5) { snprintf(out, size, "?0x%04x", half); return; }
	uint64_t ns = val;
	for (uint32_t i = 0; i < sc; i++) ns *= 32;
	if (ns < 1000) snprintf(out, size, "%llu ns", (unsigned long long)ns);
	else if (ns < 1000000) snprintf(out, size, "%llu us", (unsigned long long)(ns / 1000));
	else snprintf(out, size, "%llu ms", (unsigned long long)(ns / 1000000));
}

void S0ixStandby::sl3SetupPmcDiag()
{
	static_assert(sizeof(kSl3LtrRegs) / sizeof(kSl3LtrRegs[0]) == kSl3LtrCount, "SL3 LTR table size");
	bool icl = (cpuModel == 0x7Du || cpuModel == 0x7Eu);
	bool pageOk = icl && counterPage && (counterAddr & 0xFFFu) == (kSl3PmcSlpS0 & 0xFFFu);
	sl3PmcDiag = s0ixDebugEnabled() && pageOk;
	setProperty("PMC diagnostics", sl3PmcDiag ? "on: LTR + power gating (Ice Lake layout), every 60 s and at each Deep Idle halt"
	                                          : (s0ixDebugEnabled() ? "unavailable (layout known for Ice Lake only)" : "off (s0ixdbg=1 enables it)"));
	if (pageOk && (s0ixBootArg("-s0ixslps0dbg") || sl3XsqdEnable || sl3MphyMask != 0)) {
		IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(counterAddr & ~0xFFFULL, 0x1000, kIODirectionInOut);
		if (md) {
			sl3PmcRwMap = md->map(kIOMapInhibitCache);
			md->release();
			if (sl3PmcRwMap) sl3PmcRw = reinterpret_cast<volatile uint32_t *>(sl3PmcRwMap->getVirtualAddress());
		}
		sl3SlpS0Dbg = s0ixBootArg("-s0ixslps0dbg") && (sl3PmcRw != nullptr);
		setProperty("SLP_S0 debug", sl3SlpS0Dbg ? "on (s0ixslps0dbg): latched every 60 s, at each Deep Idle halt and right after it"
		                                        : (s0ixBootArg("-s0ixslps0dbg") ? "mapping failed" : "off"));
	}
	setProperty("XSQD sleep clear", sl3XsqdEnable ? (sl3PmcRw ? "armed (s0ixxsqd=1: clears PWRM+0x1B1C bit 22 at Deep Idle quiesce)" : "unavailable: PMC RW map failed")
	                                              : "off (boot-arg s0ixxsqd=1)");
	if (sl3MphyMask) {
		char mb[128];
		snprintf(mb, sizeof(mb), sl3PmcRw ? "armed (s0ixmphy=0x%08x on PWRM+0x10D0)" : "unavailable: PMC RW map failed (mask 0x%08x)", sl3MphyMask);
		setProperty("ModPHY PG request", mb);
	}
}

void S0ixStandby::sl3ReadPmcDiag(uint32_t *ltr, uint8_t *pf, uint32_t &pmCfg)
{
	auto rd = [&](uint32_t off) -> uint32_t { return counterPage[(off - 0x1000u) / 4u]; };
	for (uint32_t i = 0; i < kSl3LtrCount; i++) ltr[i] = rd(kSl3LtrRegs[i].off);
	uint32_t a = rd(kSl3PmcPpfear0), b = rd(kSl3PmcPpfear0 + 4u);
	for (uint32_t i = 0; i < 4; i++) { pf[i] = (uint8_t)(a >> (8 * i)); pf[4 + i] = (uint8_t)(b >> (8 * i)); }
	pmCfg = rd(kSl3PmcPmCfg);
}

void S0ixStandby::sl3PublishPmcDiag(const char *key, const uint32_t *ltr, const uint8_t *pf, uint32_t pmCfg)
{
	OSArray *arr = OSArray::withCapacity(kSl3LtrCount + 2);
	if (!arr) return;
	char line[128], sn[24], ns[24];
	for (uint32_t i = 0; i < kSl3LtrCount; i++) {
		sl3LtrFormat(ltr[i] & 0xFFFFu, sn, sizeof(sn));
		sl3LtrFormat(ltr[i] >> 16, ns, sizeof(ns));
		snprintf(line, sizeof(line), "%-17s 0x%04x raw 0x%08x: snoop %s, no-snoop %s",
		         kSl3LtrRegs[i].name, kSl3LtrRegs[i].off, ltr[i], sn, ns);
		if (OSString *str = OSString::withCString(line)) { arr->setObject(str); str->release(); }
	}
	snprintf(line, sizeof(line), "PPFEAR (1 = power gated) %02x %02x %02x %02x %02x %02x %02x %02x; PM_CFG 0x%08x%s",
	         pf[0], pf[1], pf[2], pf[3], pf[4], pf[5], pf[6], pf[7], pmCfg,
	         (pmCfg >> 22) & 1 ? " (read disable bit set: values may be invalid)" : "");
	if (OSString *str = OSString::withCString(line)) { arr->setObject(str); str->release(); }
	setProperty(key, arr);
	arr->release();
}

void S0ixStandby::sl3ReadSlpS0Dbg(uint32_t *out)
{
	const uint32_t cfgIdx = (kSl3PmcPmCfg - 0x1000u) / 4u, dbgIdx = (0x10B4u - 0x1000u) / 4u;
	uint32_t cfg = sl3PmcRw[cfgIdx];
	sl3PmcRw[cfgIdx] = cfg | (1u << 31);
	(void)sl3PmcRw[cfgIdx];
	for (uint32_t i = 0; i < 3; i++) out[i] = sl3PmcRw[dbgIdx + i];
	sl3PmcRw[cfgIdx] = cfg & ~(1u << 31);
}

void S0ixStandby::sl3PublishSlpS0Dbg(const char *key, const uint32_t *d)
{
	static const char *const names[3][16] = {
		{"AUDIO_D3", "OTG_D3", "XHCI_D3", "LPIO_D3", "SDX_D3", "SATA_D3", "UFS0_D3", "UFS1_D3", "EMMC_D3"},
		{"SDIO_PLL_OFF", "USB2_PLL_OFF", "AUDIO_PLL_OFF", "OC_PLL_OFF", "MAIN_PLL_OFF", "XOSC_OFF", "LPC_CLKS_GATED",
		 "PCIE_CLKREQS_IDLE", "AUDIO_ROSC_OFF", "HPET_XOSC_CLK_REQ", "PMC_ROSC_SLOW_CLK", "AON2_ROSC_GATED", "CLKACKS_DEASSERTED"},
		{"MPHY_CORE_GATED", "CSME_GATED", "USB2_SUS_GATED", "DYN_FLEX_IO_IDLE", "GBE_NO_LINK", "THERM_SEN_DISABLED",
		 "PCIE_LOW_POWER", "ISH_VNNAON_REQ_ACT", "ISH_VNN_REQ_ACT", "CNV_VNNAON_REQ_ACT", "CNV_VNN_REQ_ACT",
		 "NPK_VNNON_REQ_ACT", "PMSYNC_STATE_IDLE", "ALST_GT_THRES", "PMC_ARC_PG_READY"},
	};
	char line[400];
	size_t n = 0;
	snAdd(n, sizeof(line), snprintf(line, sizeof(line), "raw %08x %08x %08x; No:", d[0], d[1], d[2]));
	for (uint32_t r = 0; r < 3; r++)
		for (uint32_t b = 0; b < 16; b++)
			if (names[r][b] && !((d[r] >> b) & 1u) && n + 1 < sizeof(line))
				snAdd(n, sizeof(line), snprintf(line + n, sizeof(line) - n, " %s", names[r][b]));
	setProperty(key, line);
}

// --- Live package C-state readout (s0ixdbg=1) ------------------------------

void S0ixStandby::sl3PublishLiveCStates()
{
	static const char *const kCsNames[kCStateCount] = { "PC2", "PC3", "PC6", "PC7", "PC8", "PC9", "PC10" };
	if (!cstateMask) return;
	uint64_t now[kCStateCount];
	readCStates(now);
	uint64_t tsc = rdtsc();
	char line[320]; size_t n = 0; line[0] = 0;
	uint64_t dt = sl3LiveTsc ? tsc - sl3LiveTsc : 0;
	for (uint32_t i = 0; i < kCStateCount && n + 1 < sizeof(line); i++) {
		if (!(cstateMask & (1u << i))) continue;
		if (dt)
			snAdd(n, sizeof(line), snprintf(line + n, sizeof(line) - n, "%s 0x%llx (+%llu.%02llu%%) ",
			      kCsNames[i], (unsigned long long)now[i],
			      (unsigned long long)((now[i] - sl3LiveCs[i]) * 100 / dt),
			      (unsigned long long)((now[i] - sl3LiveCs[i]) * 10000 / dt % 100)));
		else
			snAdd(n, sizeof(line), snprintf(line + n, sizeof(line) - n, "%s 0x%llx ",
			      kCsNames[i], (unsigned long long)now[i]));
	}
	if (n + 1 < sizeof(line))
		snAdd(n, sizeof(line), snprintf(line + n, sizeof(line) - n, "| E2 0x%llx 1FC 0x%llx",
		      (unsigned long long)rdmsr(0xE2), (unsigned long long)rdmsr(0x1FC)));
	for (uint32_t i = 0; i < kCStateCount; i++) sl3LiveCs[i] = now[i];

	bool extCst = (cpuModel == 0x7Du || cpuModel == 0x7Eu || cpuModel == 0x8Cu || cpuModel == 0x8Du);
	if (extCst) {
		static const uint32_t msrs[3] = { 0x659, 0x65A, 0x65B };
		static const char *const names[3] = { "any core C0", "any graphics engine C0", "core+graphics C0" };
		char c0[200]; size_t m = 0; c0[0] = 0;
		for (uint32_t i = 0; i < 3 && m + 1 < sizeof(c0); i++) {
			uint64_t v = rdmsr(msrs[i]);
			if (dt)
				snAdd(m, sizeof(c0), snprintf(c0 + m, sizeof(c0) - m, "%s%s %llu.%02llu%%",
				      i ? ", " : "", names[i],
				      (unsigned long long)((v - sl3LiveC0[i]) * 100 / dt),
				      (unsigned long long)((v - sl3LiveC0[i]) * 10000 / dt % 100)));
			sl3LiveC0[i] = v;
		}
		if (dt) setProperty("Package C0 residency (share of last interval)", c0);
	}
	sl3LiveTsc = tsc;
	setProperty("Package C-state MSRs now (share of last interval)", line);
}

// --- Runtime control (s0ixrt=1) & NVMe root port D3hot (rpd3) --------------

void S0ixStandby::sl3FindNvmeLink()
{
	if (sl3NvmeScanned) return;
	sl3NvmeScanned = true;
	OSDictionary *match = serviceMatching("IOPCIDevice");
	OSIterator *it = match ? getMatchingServices(match) : nullptr;
	OSSafeReleaseNULL(match);
	if (!it) return;
	while (OSObject *o = it->getNextObject()) {
		IOPCIDevice *dev = OSDynamicCast(IOPCIDevice, o);
		if (!dev) continue;
		uint32_t cls = dev->configRead32(kIOPCIConfigClassCode) >> 16;
		if (cls != 0x0108) continue;
		IOService *br = dev->getProvider();
		IOPCIDevice *rp = br ? OSDynamicCast(IOPCIDevice, br->getProvider()) : nullptr;
		if (rp) {
			rp->retain();
			dev->retain();
			sl3NvmeRp = rp;
			sl3NvmeEp = dev;
			break;
		}
	}
	it->release();
}

void S0ixStandby::sl3RpD3Enter()
{
	sl3RpD3Applied = false;
	sl3FindNvmeLink();
	if (!sl3NvmeRp) {
		snprintf(sl3RpD3Report, sizeof(sl3RpD3Report), "no NVMe root port found");
		return;
	}
	uint16_t pmR = sl3PciCapOff(sl3NvmeRp, kIOPCIPowerManagementCapability);
	if (!pmR) {
		snprintf(sl3RpD3Report, sizeof(sl3RpD3Report), "skipped: no PM cap on root port");
		return;
	}
	// IMPORTANT: Do NOT read sl3NvmeEp (01:00.0) config space here! Any config
	// TLP to 01:00.0 after macOS puts it in D3hot wakes the link out of PCI-PM L1
	// and clamps sleep at PC3. Only touch the root port (00:1d.0) on bus 0.
	uint16_t r = sl3NvmeRp->configRead16(pmR + 4);
	if (r == 0xFFFFu || (r & 3u) != 0u || !(r & 8u)) {
		snprintf(sl3RpD3Report, sizeof(sl3RpD3Report),
		         "skipped: rp PMCSR 0x%04x (need rp D0 + NoSoftReset)", r);
		return;
	}
	sl3RpPmCap = pmR;
	sl3RpPmcsrSaved = r;
	sl3NvmeRp->configWrite16(pmR + 4, (uint16_t)((r & ~3u) | 3u));
	sl3RpD3Applied = true;
	snprintf(sl3RpD3Report, sizeof(sl3RpD3Report), "applied: rp PMCSR 0x%04x -> 0x%04x (01:00.0 untouched)",
	         r, sl3NvmeRp->configRead16(pmR + 4));
}

void S0ixStandby::sl3RpD3Exit()
{
	if (!sl3RpD3Applied || !sl3NvmeRp || !sl3RpPmCap) return;
	sl3NvmeRp->configWrite16(sl3RpPmCap + 4, (uint16_t)(sl3RpPmcsrSaved & ~3u));
	IODelay(10000);   // D3hot -> D0 recovery time
	sl3RpD3Applied = false;
}

// --- PWRM+0x1B1C bit 22 (XSQD: XTAL / XOSC Squelch Disable) ---------------
// In the SL3 DSDT (Method S023), XSQD is only cleared when Display, HDA, CNVi
// Wi-Fi, and CNVi BT all invoke their Windows ACPI power methods. When XSQD=1,
// the Ice Lake PMC keeps XOSC running (XOSC_OFF=0). Clear it for Deep Idle and
// restore on wake.
static const uint32_t kSl3PmcModPhyReq = 0x10D0u;
static const uint32_t kSl3PmcModPhyAck = 0x10D4u;
static const uint32_t kSl3PmcXsqdReg   = 0x1B1Cu;
static const uint32_t kSl3XsqdBit      = (1u << 22);

void S0ixStandby::sl3XsqdEnter()
{
	sl3XsqdCleared = false;
	if (!sl3XsqdEnable || !sl3PmcRw) return;
	const uint32_t idx = (kSl3PmcXsqdReg - 0x1000u) / 4u;
	sl3XsqdBefore = sl3PmcRw[idx];
	if (sl3XsqdBefore & kSl3XsqdBit) {
		sl3PmcRw[idx] = sl3XsqdBefore & ~kSl3XsqdBit;
		sl3XsqdAfter = sl3PmcRw[idx];
		sl3XsqdCleared = true;
	} else {
		sl3XsqdAfter = sl3XsqdBefore;
	}
}

void S0ixStandby::sl3XsqdExit()
{
	if (!sl3XsqdCleared || !sl3PmcRw) return;
	const uint32_t idx = (kSl3PmcXsqdReg - 0x1000u) / 4u;
	sl3PmcRw[idx] = sl3PmcRw[idx] | kSl3XsqdBit;
	(void)sl3PmcRw[idx];
	sl3XsqdCleared = false;
}

void S0ixStandby::sl3MphyEnter()
{
	sl3MphyAdded = 0;
	sl3MphyWaitUs = 0;
	if (!sl3MphyMask || !sl3PmcRw) return;
	const uint32_t reqIdx = (kSl3PmcModPhyReq - 0x1000u) / 4u;
	const uint32_t ackIdx = (kSl3PmcModPhyAck - 0x1000u) / 4u;
	sl3MphyReqBefore = sl3PmcRw[reqIdx];
	sl3MphyAdded = sl3MphyMask & ~sl3MphyReqBefore;
	if (sl3MphyAdded) {
		sl3PmcRw[reqIdx] = sl3MphyReqBefore | sl3MphyAdded;
		for (uint32_t us = 0; us < 5000; us += 10) {
			if ((sl3PmcRw[ackIdx] & sl3MphyAdded) == sl3MphyAdded) break;
			IODelay(10);
			sl3MphyWaitUs = us + 10;
		}
	}
	sl3MphyReqAfter = sl3PmcRw[reqIdx];
	sl3MphyAckAfter = sl3PmcRw[ackIdx];
}

void S0ixStandby::sl3MphyExit()
{
	if (!sl3MphyAdded || !sl3PmcRw) return;
	const uint32_t reqIdx = (kSl3PmcModPhyReq - 0x1000u) / 4u;
	const uint32_t ackIdx = (kSl3PmcModPhyAck - 0x1000u) / 4u;
	sl3PmcRw[reqIdx] = sl3PmcRw[reqIdx] & ~sl3MphyAdded;
	for (uint32_t us = 0; us < 5000; us += 10) {
		if ((sl3PmcRw[ackIdx] & sl3MphyAdded) == 0) break;
		IODelay(10);
	}
	sl3MphyAdded = 0;
}

// --- D0-time NVMe L1.2 + CLKREQ# (s0ixl12d0=1|2) ---------------------------
// Programs PCIe L1 PM Substates + Clock Power Management (CLKREQ#) on the NVMe
// root-port link strictly while the endpoint is in D0 (after boot and after
// wake), NEVER during sleep/D3hot. Touching 01:00.0 config space after macOS
// puts it in D3hot wakes the link from PCI-PM L1 back to L0 and clamps sleep
// at PC3; programming L1.2 upfront in D0 avoids all post-D3hot config accesses.

static uint32_t sl3L12TPowerOnUs(uint32_t cap)
{
	static const uint32_t kScaleUs[4] = { 2, 10, 100, 0 };
	return kScaleUs[(cap >> 16) & 3u] * ((cap >> 19) & 0x1Fu);
}

void S0ixStandby::sl3L12D0TimerFired(OSObject *owner, IOTimerEventSource *)
{
	if (S0ixStandby *self = OSDynamicCast(S0ixStandby, owner))
		self->sl3ApplyNvmeL12D0(self->sl3L12D0Done ? "wake" : "boot");
}

void S0ixStandby::sl3ApplyNvmeL12D0(const char *when)
{
	if (!sl3L12D0Mode || sl3InSleep) return;
	sl3FindNvmeLink();
	if (!sl3NvmeRp || !sl3NvmeEp) {
		setProperty("NVMe D0 L1.2", "no NVMe root-port link found");
		return;
	}
	IOPCIDevice *rp = sl3NvmeRp, *ep = sl3NvmeEp;
	const uint16_t pmE = sl3PciCapOff(ep, kIOPCIPowerManagementCapability);
	const uint16_t pcieR = sl3PciCapOff(rp, kIOPCIPCIExpressCapability);
	const uint16_t pcieE = sl3PciCapOff(ep, kIOPCIPCIExpressCapability);
	IOByteCount l1ssR = 0, l1ssE = 0;
	if (!rp->extendedFindPCICapability((UInt32)kIOPCIExpressL1PMSubstatesCapability, &l1ssR)) l1ssR = 0;
	if (!ep->extendedFindPCICapability((UInt32)kIOPCIExpressL1PMSubstatesCapability, &l1ssE)) l1ssE = 0;
	if (!pmE || !pcieR || !pcieE || !l1ssR || !l1ssE) {
		setProperty("NVMe D0 L1.2", "skipped: missing PCIe/PM/L1SS capability");
		return;
	}

	// Hard D0 guard: never touch config space unless endpoint is in D0.
	const uint16_t pmcsr = ep->configRead16(pmE + 4);
	if (pmcsr == 0xFFFFu || (pmcsr & 3u) != 0u) {
		sl3L12D0Skips++;
		char b[96];
		snprintf(b, sizeof(b), "deferred (%s): endpoint not in D0 (PMCSR 0x%04x, skips %u)", when, pmcsr, sl3L12D0Skips);
		setProperty("NVMe D0 L1.2", b);
		return;
	}

	const uint32_t pc = rp->extendedConfigRead32(l1ssR + 4);
	const uint32_t dc = ep->extendedConfigRead32(l1ssE + 4);
	if (!(pc & dc & 0x10u) || !(pc & dc & 0x01u)) {
		setProperty("NVMe D0 L1.2", "skipped: L1.2 not supported on both ends");
		return;
	}

	const uint32_t wantEn = (pc & dc) & (sl3L12D0Mode == 1u ? 0x0Fu : 0x03u);
	const uint32_t cmrt = ((pc >> 8) & 0xFFu) > ((dc >> 8) & 0xFFu) ? ((pc >> 8) & 0xFFu) : ((dc >> 8) & 0xFFu);
	const uint32_t tpoCap = sl3L12TPowerOnUs(pc) >= sl3L12TPowerOnUs(dc) ? pc : dc;
	const uint32_t ctl2 = (((tpoCap >> 19) & 0x1Fu) << 3) | ((tpoCap >> 16) & 3u);
	const uint64_t ns = (2ULL + 4ULL + cmrt + sl3L12TPowerOnUs(tpoCap)) * 1000ULL;
	uint32_t scale = 0, val = (uint32_t)ns;
	static const uint64_t kUnit[6] = { 1, 32, 1024, 32768, 1048576, 33554432 };
	while (scale < 5u && ns > kUnit[scale] * 0x3FFULL) {
		scale++;
		val = (uint32_t)((ns + kUnit[scale] - 1ULL) / kUnit[scale]);
	}
	const uint32_t th = (scale << 29) | ((val & 0x3FFu) << 16);

	const bool capClk = (ep->configRead32(pcieE + 0x0C) & (1u << 18)) != 0;
	const bool multi = (ep->configRead8(0x0E) & 0x80u) != 0;
	const uint16_t epClk = (capClk && !multi) ? (uint16_t)(1u << 8) : 0u;

	// PCIe spec requires LTR Mechanism Enable (DevCtl2 bit 10) on both ends for L1.2.
	uint16_t dc2R = rp->configRead16(pcieR + 0x28);
	uint16_t dc2E = ep->configRead16(pcieE + 0x28);
	const bool ltrSupR = (rp->configRead32(pcieR + 0x24) & (1u << 11)) != 0;
	const bool ltrSupE = (ep->configRead32(pcieE + 0x24) & (1u << 11)) != 0;
	if (ltrSupR && !(dc2R & (1u << 10))) {
		dc2R |= (uint16_t)(1u << 10);
		rp->configWrite16(pcieR + 0x28, dc2R);
	}
	if (ltrSupE && !(dc2E & (1u << 10))) {
		dc2E |= (uint16_t)(1u << 10);
		ep->configWrite16(pcieE + 0x28, dc2E);
	}

	static const uint32_t kEnMask   = 0x0000000Fu;
	static const uint32_t kCmrtMask = 0x0000FF00u;
	static const uint32_t kThMask   = 0xE3FF0000u;
	static const uint32_t kCtl2Mask = 0x000000FBu;

	const uint16_t lnkR = rp->configRead16(pcieR + 0x10);
	const uint16_t lnkE = ep->configRead16(pcieE + 0x10);
	const uint32_t r1 = rp->extendedConfigRead32(l1ssR + 8);
	const uint32_t d1 = ep->extendedConfigRead32(l1ssE + 8);
	const uint32_t r2 = rp->extendedConfigRead32(l1ssR + 0x0C);
	const uint32_t d2 = ep->extendedConfigRead32(l1ssE + 0x0C);

	const bool alreadyOk =
		((r1 & kEnMask) == wantEn) && ((d1 & kEnMask) == wantEn) &&
		((r1 & kCmrtMask) == (cmrt << 8)) &&
		((r1 & kThMask) == th) && ((d1 & kThMask) == th) &&
		((r2 & kCtl2Mask) == ctl2) && ((d2 & kCtl2Mask) == ctl2) &&
		(!epClk || (lnkE & epClk));

	if (!alreadyOk) {
		// PCIe r6.0 5.5.4 / Linux aspm.c order:
		// 1. ASPM off (endpoint first), enable CLKREQ# on endpoint.
		ep->configWrite16(pcieE + 0x10, (uint16_t)((lnkE & ~0x0003u) | epClk));
		rp->configWrite16(pcieR + 0x10, (uint16_t)(lnkR & ~0x0003u));
		// 2. L1SS enables off while timing fields change (endpoint first).
		ep->extendedConfigWrite32(l1ssE + 8, d1 & ~kEnMask);
		rp->extendedConfigWrite32(l1ssR + 8, r1 & ~kEnMask);
		// 3. T_POWER_ON on both ends.
		rp->extendedConfigWrite32(l1ssR + 0x0C, (r2 & ~kCtl2Mask) | ctl2);
		ep->extendedConfigWrite32(l1ssE + 0x0C, (d2 & ~kCtl2Mask) | ctl2);
		// 4. CMRT (upstream) and LTR_L1.2_THRESHOLD (both), enables still off.
		const uint32_t np = (r1 & ~(kEnMask | kCmrtMask | kThMask)) | th | (cmrt << 8);
		const uint32_t nd = (d1 & ~(kEnMask | kThMask)) | th;
		rp->extendedConfigWrite32(l1ssR + 8, np);
		ep->extendedConfigWrite32(l1ssE + 8, nd);
		// 5. Enable L1SS (upstream first).
		rp->extendedConfigWrite32(l1ssR + 8, np | wantEn);
		ep->extendedConfigWrite32(l1ssE + 8, nd | wantEn);
		// 6. Restore ASPM (upstream first), keeping CLKREQ# on endpoint.
		rp->configWrite16(pcieR + 0x10, lnkR);
		ep->configWrite16(pcieE + 0x10, (uint16_t)(lnkE | epClk));
		sl3L12D0Applies++;
	}

	const uint16_t lnkR2 = rp->configRead16(pcieR + 0x10);
	const uint16_t lnkE2 = ep->configRead16(pcieE + 0x10);
	const uint32_t r1b = rp->extendedConfigRead32(l1ssR + 8);
	const uint32_t d1b = ep->extendedConfigRead32(l1ssE + 8);
	const uint32_t r2b = rp->extendedConfigRead32(l1ssR + 0x0C);
	const uint32_t d2b = ep->extendedConfigRead32(l1ssE + 0x0C);
	dc2R = rp->configRead16(pcieR + 0x28);
	dc2E = ep->configRead16(pcieE + 0x28);

	sl3L12D0Done = true;
	char buf[320];
	snprintf(buf, sizeof(buf),
	         "%s (%s, mode %u, applies %u): rp lnk=0x%04x ctl1=0x%08x ctl2=0x%02x ltr=%u | ep lnk=0x%04x ctl1=0x%08x ctl2=0x%02x ltr=%u (thresh %llu ns)",
	         alreadyOk ? "already armed" : "armed", when, sl3L12D0Mode, sl3L12D0Applies,
	         lnkR2, r1b, r2b & 0xFFu, (dc2R >> 10) & 1u,
	         lnkE2, d1b, d2b & 0xFFu, (dc2E >> 10) & 1u,
	         (unsigned long long)ns);
	setProperty("NVMe D0 L1.2", buf);
	LOG("NVMe D0 L1.2: %s", buf);
}

IOReturn S0ixStandby::setProperties(OSObject *properties)
{
	if (!sl3RtControl) return kIOReturnUnsupported;
	OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
	OSDictionary *ctl = dict ? OSDynamicCast(OSDictionary, dict->getObject("S0ixControl")) : nullptr;
	if (!ctl) return kIOReturnBadArgument;
	if (OSNumber *v = OSDynamicCast(OSNumber, ctl->getObject("rpd3")))
		sl3RpD3 = (v->unsigned32BitValue() != 0);
	char buf[64];
	snprintf(buf, sizeof(buf), "rpd3 %u", sl3RpD3 ? 1u : 0u);
	setProperty("Runtime control", buf);
	return kIOReturnSuccess;
}

// --- Lifecycle & sleep/wake hooks called from S0ixStandby.cpp --------------

void S0ixStandby::sl3StartAfterMeter()
{
	sl3SetupPmcDiag();
	if (cstateMask) {
		sl3PublishLiveCStates();
		if (OSObject *o = getProperty("Package C-state MSRs now (share of last interval)"))
			setProperty("Package C-state MSRs at kext start", o);
	}
}

void S0ixStandby::sl3StartAfterWakeInfo()
{
	sl3SetupSci();
	sl3SetupSamWake();
	sl3SetupWatchdog();

	if (sl3GpeKeep && workLoop && gpe0EnPort && ecGpe != 0xFFFFFFFFu) {
		sl3GpeKeepTimer = IOTimerEventSource::timerEventSource(this, &S0ixStandby::sl3GpeKeepTimerFired);
		if (sl3GpeKeepTimer && workLoop->addEventSource(sl3GpeKeepTimer) != kIOReturnSuccess)
			OSSafeReleaseNULL(sl3GpeKeepTimer);
		if (sl3GpeKeepTimer) sl3GpeKeepTimer->setTimeoutMS(1000);
	}
	{
		char b[112];
		if (sl3GpeKeepTimer) snprintf(b, sizeof(b), "on: GPE 0x%x re-enabled while awake (every 250 ms check)", ecGpe);
		else snprintf(b, sizeof(b), "%s", sl3GpeKeep ? "unavailable (needs s0ixecgpe and a GPE0 block)" : "off (boot-arg s0ixgpekeep=1)");
		setProperty("GPE keep-alive", b);
	}

	uint32_t wp = 0;
	if (PE_parse_boot_argn("s0ixwakepanic", &wp, sizeof(wp)) && wp) {
		sl3WakePanicSecs = wp < 10 ? 10 : (wp > 600 ? 600 : wp);
		sl3WakeCheck = thread_call_allocate(&S0ixStandby::sl3WakeCheckFired, this);
	}
	{
		char b[96];
		if (sl3WakeCheck) snprintf(b, sizeof(b), "armed: panic if a wake has not completed %u s after the wake action", sl3WakePanicSecs);
		else snprintf(b, sizeof(b), "off (boot-arg s0ixwakepanic=<seconds>)");
		setProperty("Wake stall panic", b);
	}

	if (sl3L12D0Mode && l12Enabled) {
		sl3L12D0Mode = 0;
		setProperty("NVMe D0 L1.2", "disabled: conflicts with s0ixl12");
	} else if (sl3L12D0Mode && workLoop) {
		sl3L12D0Timer = IOTimerEventSource::timerEventSource(this, &S0ixStandby::sl3L12D0TimerFired);
		if (sl3L12D0Timer && workLoop->addEventSource(sl3L12D0Timer) != kIOReturnSuccess)
			OSSafeReleaseNULL(sl3L12D0Timer);
		if (sl3L12D0Timer) sl3L12D0Timer->setTimeoutMS(15000);
		setProperty("NVMe D0 L1.2", sl3L12D0Mode == 1u
		            ? "pending (mode 1: ASPM+PCI-PM L1.2 + CLKREQ# in D0, 15 s after boot)"
		            : "pending (mode 2: PCI-PM L1.2 + CLKREQ# in D0, 15 s after boot)");
	} else {
		setProperty("NVMe D0 L1.2", "off (boot-arg s0ixl12d0=1|2)");
	}
}

void S0ixStandby::sl3Stop()
{
	if (sl3WakeCheck) thread_call_cancel_wait(sl3WakeCheck);
	if (sl3L12D0Timer) {
		sl3L12D0Timer->cancelTimeout();
		if (workLoop) workLoop->removeEventSource(sl3L12D0Timer);
	}
	if (sl3GpeKeepTimer) {
		sl3GpeKeepTimer->cancelTimeout();
		if (workLoop) workLoop->removeEventSource(sl3GpeKeepTimer);
	}
}

void S0ixStandby::sl3Free()
{
	OSSafeReleaseNULL(sl3L12D0Timer);
	OSSafeReleaseNULL(sl3GpeKeepTimer);
	sl3PmcRw = nullptr;
	OSSafeReleaseNULL(sl3PmcRwMap);
	OSSafeReleaseNULL(sl3NvmeRp);
	OSSafeReleaseNULL(sl3NvmeEp);
	sl3Lapic = nullptr;
	OSSafeReleaseNULL(sl3LapicMap);
	sl3Ioapic = nullptr;
	OSSafeReleaseNULL(sl3IoapicMap);
	sl3GpioCom0 = nullptr;
	OSSafeReleaseNULL(sl3GpioCom0Map);
	sl3GpioCom1 = nullptr;
	OSSafeReleaseNULL(sl3GpioCom1Map);
	OSSafeReleaseNULL(sl3LidDev);
	OSSafeReleaseNULL(sl3WakeTypeKey);
	OSSafeReleaseNULL(sl3WakeTypeUser);
	if (sl3WakeCheck) {
		thread_call_cancel_wait(sl3WakeCheck);
		thread_call_free(sl3WakeCheck);
		sl3WakeCheck = nullptr;
	}
}

void S0ixStandby::sl3BattTick()
{
	if (!sl3GpioMapped && cpuModel == 0x7Eu)
		sl3SetupSamWake();
	if (sl3L12D0Mode && !sl3InSleep && !sl3L12D0Done)
		sl3ApplyNvmeL12D0("retry");
	if (s0ixDebugEnabled()) sl3PublishLiveCStates();
	if (s0ixDebugEnabled() && sl3PmcDiag) {
		uint32_t ltr[kSl3LtrCount], cfg = 0;
		uint8_t pf[kSl3PfearBytes];
		sl3ReadPmcDiag(ltr, pf, cfg);
		sl3PublishPmcDiag("PMC now", ltr, pf, cfg);
	}
	if (sl3SlpS0Dbg && !sl3InSleep) {
		uint32_t d[3];
		sl3ReadSlpS0Dbg(d);
		sl3PublishSlpS0Dbg("SLP_S0 debug now", d);
	}
	if (counterPage && !sl3InSleep && (sl3PmcDiag || sl3SlpS0Dbg || sl3XsqdEnable)) {
		uint32_t r10d0 = counterPage[(kSl3PmcModPhyReq - 0x1000u) / 4u];
		uint32_t r10d4 = counterPage[(kSl3PmcModPhyAck - 0x1000u) / 4u];
		uint32_t r1b1c = counterPage[(kSl3PmcXsqdReg - 0x1000u) / 4u];
		char b[160];
		snprintf(b, sizeof(b), "MODPHY_REQ(0x10D0)=0x%08x ACK(0x10D4)=0x%08x XSQD_REG(0x1B1C)=0x%08x (XSQD=%u)",
		         r10d0, r10d4, r1b1c, (r1b1c >> 22) & 1u);
		setProperty("SL3 PMC S0ix regs now", b);
	}
}

void S0ixStandby::sl3OnSleepStart()
{
	sl3InSleep = true;
	sl3PwrbtnWoke = false;
	sl3SamWoke = false;
	sl3LidOpenAtSleep = false;
	if (IOPMrootDomain *root = getPMRootDomain()) {
		if (OSObject *cs = root->copyProperty("AppleClamshellState")) {
			if (OSBoolean *b = OSDynamicCast(OSBoolean, cs))
				sl3LidOpenAtSleep = b->isFalse();
			cs->release();
		}
	}
	if (sl3L12D0Timer) sl3L12D0Timer->cancelTimeout();
	if (sl3WakeCheck) thread_call_cancel(sl3WakeCheck);
}

void S0ixStandby::sl3OnSleepDevices()
{
	if (lastSleepType == kSleepTypeDeepIdle && sl3RpD3)
		sl3RpD3Enter();
	if (lastSleepType == kSleepTypeDeepIdle && sl3MphyMask)
		sl3MphyEnter();
}

void S0ixStandby::sl3OnWakeEarly()
{
	sl3XsqdExit();
	sl3MphyExit();
	sl3RpD3Exit();
	sl3WakeStep = 1;
	sl3WakePublished = false;
	if (sl3WakeCheck) {
		uint64_t deadline = 0;
		clock_interval_to_deadline(sl3WakePanicSecs, NSEC_PER_SEC, &deadline);
		thread_call_enter_delayed(sl3WakeCheck, deadline);
	}
}

void S0ixStandby::sl3OnWakeLate()
{
	if (sl3PmcDiagHalt) {
		for (uint32_t i = 0; i < kSl3LtrCount; i++) sl3LtrSnap[i] = sl3LtrAtHalt[i];
		for (uint32_t i = 0; i < kSl3PfearBytes; i++) sl3PfearSnap[i] = sl3PfearAtHalt[i];
		sl3PmCfgSnap = sl3PmCfgAtHalt;
		sl3PmcDiagSnapValid = true;
		sl3PmcDiagHalt = false;
	}
	if (sl3DbgHalt) {
		for (uint32_t i = 0; i < 3; i++) {
			sl3DbgSnap[i] = sl3DbgAtHalt[i];
			sl3DbgSnapAfter[i] = sl3DbgAfterHalt[i];
		}
		sl3DbgSnapValid = true;
		sl3DbgSnapAfterValid = sl3DbgAfter;
		sl3DbgHalt = sl3DbgAfter = false;
	}
	if (sl3PmcExtraHalt) {
		for (uint32_t i = 0; i < 3; i++) sl3PmcExtraSnap[i] = sl3PmcExtraAtHalt[i];
		sl3PmcExtraSnapValid = true;
		sl3PmcExtraHalt = false;
	}
	// Promote hardware user wakes (PWRBTN, and SAM in mode 2) directly to FullWake
	// before IOPMrootDomain::powerChangeDone() reads "Wake Type".
	if (lastSleepType == kSleepTypeDeepIdle) {
		if (sl3PwrbtnWoke && sl3PwrbtnUserWake) {
			sl3ReportUserWake("PWRBTN");
		} else if (sl3SamWoke) {
			if (sl3SamWakeMode >= 2)
				sl3ReportUserWake("SAM(GPP_F10)");
			else
				snprintf(sl3LastUserWake, sizeof(sl3LastUserWake), "SAM(GPP_F10): DarkWake (mode 1, awaiting HID)");
		}
	}
	sl3InSleep = false;
	sl3WakeStep = 4;
}

// Interrupts disabled, single boot CPU: MSR / MMIO / port I/O only.
void S0ixStandby::sl3Quiesce()
{
	sl3PwrbtnCleared = false;
	sl3PwrbtnWoke = false;
	sl3SamArmed = false;
	sl3SamWoke = false;
	sl3GpioUnmasked = false;
	sl3SamTouchedMask = 0;
	sl3SamArmNote[0] = 0;
	if (!sl3InSleep) {
		sl3WdogDeadline = 0;
		return;
	}
	if (sl3WdogSecs && sl3TscHz && lastSleepType == kSleepTypeDeepIdle) {
		sl3WdogDeadline = rdtsc() + (uint64_t)sl3WdogSecs * sl3TscHz;
		wrmsr(kMsrTscDeadline, sl3WdogDeadline);
	} else {
		sl3WdogDeadline = 0;
	}
	if (lastSleepType == kSleepTypeDeepIdle) {
		if (sl3Lapic) {
			sl3TprAtHalt = sl3Lapic[0x80 / 4];
			sl3PprAtHalt = sl3Lapic[0xA0 / 4];
		}
		if (sl3Ioapic) {
			uint32_t sel = sl3Ioapic[0];
			sl3SciRteAtHalt = ioapicRead(sl3Ioapic, 0x10u + 2u * sl3SciPin);
			if (sl3SciWake && (sl3SciRteAtHalt & (1u << 16))) {
				ioapicWrite(sl3Ioapic, 0x10u + 2u * sl3SciPin, sl3SciRteAtHalt & ~(1u << 16));
				sl3SciUnmasked = true;
				sl3SciUnmaskCount++;
			}
			if (sl3GpioPinValid)
				sl3GpioRteAtHalt = ioapicRead(sl3Ioapic, 0x10u + 2u * sl3GpioPin);
			sl3Ioapic[0] = sel;
			sl3SciValid = true;
		}
		if (sl3GpioCom0) {
			sl3PwrPad0AtHalt = sl3GpioCom0[(sl3GpioCom0PadBar + kPwrPadNo * sl3GpioCom0Stride) / 4u];
			sl3PwrIsAtHalt   = sl3GpioCom0[kPwrGpiIsOff / 4u];
			sl3PwrIeAtHalt   = sl3GpioCom0[kPwrGpiIeOff / 4u];
		}
		if (sl3GpioCom1) {
			const uint32_t padIdx = (sl3GpioCom1PadBar + kSamPadNo * sl3GpioCom1Stride) / 4u;
			sl3SamPad0AtHalt    = sl3GpioCom1[padIdx];
			sl3SamHostOwnAtHalt = sl3GpioCom1[kSamHostOwnOff / 4u];
			sl3SamIsAtHalt      = sl3GpioCom1[kSamGpiIsOff / 4u];
			sl3SamIeAtHalt      = sl3GpioCom1[kSamGpiIeOff / 4u];
			sl3SamOwnAtHalt     = (sl3GpioCom1[kSamPadOwnOff / 4u] >> kSamPadOwnShift) & 0xFu;
			sl3SamLockAtHalt    = (sl3GpioCom1[kSamLockOff / 4u] >> kSamBit) & 1u;
			sl3SamPad0Armed     = sl3SamPad0AtHalt;
			sl3SamIsArmed       = sl3SamIsAtHalt;
			sl3SamIeArmed       = sl3SamIeAtHalt;
			sl3SamDiagValid     = true;

			if (sl3SamWakeMode == 0) {
				snprintf(sl3SamArmNote, sizeof(sl3SamArmNote), "off");
			} else if (!sl3LidOpenAtSleep) {
				snprintf(sl3SamArmNote, sizeof(sl3SamArmNote), "skipped(lid-closed)");
			} else if (!sl3Ioapic || !sl3GpioPinValid) {
				snprintf(sl3SamArmNote, sizeof(sl3SamArmNote), "skipped(no-ioapic)");
			} else if (sl3SamOwnAtHalt != 0) {
				snprintf(sl3SamArmNote, sizeof(sl3SamArmNote), "skipped(not-host-owned)");
			} else if ((sl3GpioRteAtHalt & 0xFFu) < 0x20u) {
				snprintf(sl3SamArmNote, sizeof(sl3SamArmNote), "skipped(bad-vec)");
			} else if (!((sl3SamHostOwnAtHalt >> kSamBit) & 1u) && sl3SamLockAtHalt) {
				snprintf(sl3SamArmNote, sizeof(sl3SamArmNote), "skipped(locked-acpi)");
			} else {
				// Ensure GPP_F10 is host-owned GPIO input with rising-edge trigger and GPI_IE enabled.
				if (!((sl3SamHostOwnAtHalt >> kSamBit) & 1u)) {
					sl3GpioCom1[kSamHostOwnOff / 4u] = sl3SamHostOwnAtHalt | (1u << kSamBit);
					sl3SamTouchedMask |= 1u;
				}
				uint32_t wantPad = (sl3SamPad0AtHalt & ~(kPadCfgPmodeMsk | kPadCfgRxDis | kPadCfgRoutMsk | kPadCfgRxInv | kPadCfgRxEvMsk)) | kPadCfgRxEvEdge;
				if (wantPad != sl3SamPad0AtHalt && !sl3SamLockAtHalt) {
					sl3GpioCom1[padIdx] = wantPad;
					sl3SamTouchedMask |= 2u;
				}
				// Clear any stale edge latched during sleep entry before unmasking IRQ 14.
				sl3GpioCom1[kSamGpiIsOff / 4u] = (1u << kSamBit);
				if (!((sl3SamIeAtHalt >> kSamBit) & 1u)) {
					sl3GpioCom1[kSamGpiIeOff / 4u] = sl3SamIeAtHalt | (1u << kSamBit);
					sl3SamTouchedMask |= 4u;
				}
				sl3SamPad0Armed = sl3GpioCom1[padIdx];
				sl3SamIsArmed   = sl3GpioCom1[kSamGpiIsOff / 4u];
				sl3SamIeArmed   = sl3GpioCom1[kSamGpiIeOff / 4u];

				uint32_t sel = sl3Ioapic[0];
				if (sl3GpioRteAtHalt & (1u << 16)) {
					ioapicWrite(sl3Ioapic, 0x10u + 2u * sl3GpioPin, sl3GpioRteAtHalt & ~(1u << 16));
					sl3GpioUnmasked = true;
					sl3GpioUnmaskCount++;
				}
				sl3Ioapic[0] = sel;
				sl3SamArmed = true;
				snprintf(sl3SamArmNote, sizeof(sl3SamArmNote), "armed(t=0x%x)", sl3SamTouchedMask);
			}
		}
	}
	if (lastSleepType == kSleepTypeDeepIdle && sl3XsqdEnable)
		sl3XsqdEnter();
	if (sl3PmcDiag) {
		sl3ReadPmcDiag(sl3LtrAtHalt, sl3PfearAtHalt, sl3PmCfgAtHalt);
		sl3PmcDiagHalt = true;
	}
	if (sl3SlpS0Dbg) {
		sl3ReadSlpS0Dbg(sl3DbgAtHalt);
		sl3DbgHalt = true;
		sl3DbgAfter = false;
	}
	if (counterPage && (sl3PmcDiag || sl3SlpS0Dbg || sl3XsqdEnable || sl3MphyMask != 0)) {
		sl3PmcExtraAtHalt[0] = counterPage[(kSl3PmcModPhyReq - 0x1000u) / 4u];
		sl3PmcExtraAtHalt[1] = counterPage[(kSl3PmcModPhyAck - 0x1000u) / 4u];
		sl3PmcExtraAtHalt[2] = counterPage[(kSl3PmcXsqdReg - 0x1000u) / 4u];
		sl3PmcExtraHalt = true;
	}
}

// Interrupts disabled, single boot CPU; called after upstream reads pm1StsAtWake.
void S0ixStandby::sl3Active()
{
	if (!sl3InSleep) return;
	if (sl3SlpS0Dbg && sl3DbgHalt) {
		sl3ReadSlpS0Dbg(sl3DbgAfterHalt);
		sl3DbgAfter = true;
	}
	sl3XsqdExit();
	if (sl3WdogDeadline && rdtsc() >= sl3WdogDeadline)
		sl3WdogFired++;
	if (sl3GpioCom0) {
		sl3PwrPad0AtActive = sl3GpioCom0[(sl3GpioCom0PadBar + kPwrPadNo * sl3GpioCom0Stride) / 4u];
		sl3PwrIsAtActive   = sl3GpioCom0[kPwrGpiIsOff / 4u];
	}
	if (sl3GpioCom1 && sl3SamDiagValid) {
		const uint32_t padIdx = (sl3GpioCom1PadBar + kSamPadNo * sl3GpioCom1Stride) / 4u;
		sl3SamPad0AtActive    = sl3GpioCom1[padIdx];
		sl3SamHostOwnAtActive = sl3GpioCom1[kSamHostOwnOff / 4u];
		sl3SamIsAtActive      = sl3GpioCom1[kSamGpiIsOff / 4u];
		sl3SamIeAtActive      = sl3GpioCom1[kSamGpiIeOff / 4u];
	}
	if (sl3Ioapic && (sl3SciUnmasked || sl3SciValid || sl3GpioUnmasked || sl3GpioPinValid)) {
		uint32_t sel = sl3Ioapic[0];
		if (sl3SciUnmasked || sl3SciValid) {
			sl3SciRteAtActive = ioapicRead(sl3Ioapic, 0x10u + 2u * sl3SciPin);
			if (sl3SciUnmasked) {
				ioapicWrite(sl3Ioapic, 0x10u + 2u * sl3SciPin, sl3SciRteAtHalt);
				sl3SciUnmasked = false;
			}
		}
		if (sl3GpioPinValid) {
			sl3GpioRteAtActive = ioapicRead(sl3Ioapic, 0x10u + 2u * sl3GpioPin);
			bool samIs = (sl3SamIsAtActive & (1u << kSamBit)) != 0;
			bool gpioIrr = (sl3GpioRteAtActive & (1u << 14)) != 0;
			bool samRx = (sl3SamPad0AtActive & kPadCfgRxState) != 0;
			if (sl3SamArmed) {
				if (samIs || (gpioIrr && samRx)) {
					sl3SamWoke = true;
					sl3SamWakeCount++;
				}
				sl3SamArmed = false;
			}
			if (sl3GpioUnmasked) {
				ioapicWrite(sl3Ioapic, 0x10u + 2u * sl3GpioPin, sl3GpioRteAtHalt);
				sl3GpioUnmasked = false;
			}
		}
		sl3Ioapic[0] = sel;
	}
	if (sl3GpioCom1 && (sl3SamTouchedMask || (sl3SamIsAtActive & (1u << kSamBit)))) {
		// Clear GPP_F10 GPI_IS before picSleepWake(0) reopens IRQ 14 (prevents storm before VoodooGPIO resumes).
		if (sl3SamIsAtActive & (1u << kSamBit))
			sl3GpioCom1[kSamGpiIsOff / 4u] = (1u << kSamBit);
		if (sl3SamTouchedMask & 4u)
			sl3GpioCom1[kSamGpiIeOff / 4u] = sl3SamIeAtHalt;
		if (sl3SamTouchedMask & 2u) {
			const uint32_t padIdx = (sl3GpioCom1PadBar + kSamPadNo * sl3GpioCom1Stride) / 4u;
			sl3GpioCom1[padIdx] = sl3SamPad0AtHalt;
		}
		if (sl3SamTouchedMask & 1u)
			sl3GpioCom1[kSamHostOwnOff / 4u] = sl3SamHostOwnAtHalt;
		sl3SamTouchedMask = 0;
	}
	if (pwrbtnArmed && sl3ClearPwrbtnSts && !sl3PwrbtnCleared && pm1StsPort) {
		if (pm1StsAtWake & (1u << 8)) {
			sl3PwrbtnWakes++;
			sl3PwrbtnWoke = true;
		}
		outw(pm1StsPort, (uint16_t)(1u << 8));   // W1C: clear before ACPI looks (control-method button)
		sl3PwrbtnCleared = true;
	}
}

void S0ixStandby::sl3Publish()
{
	sl3WakePublished = true;
	if (sl3WakeCheck) thread_call_cancel(sl3WakeCheck);
	if (sl3WdogSecs) setProperty("Watchdog wakes", (unsigned long long)sl3WdogFired, 32);
	if (sl3GpeKeepTimer) setProperty("GPE keep-alive re-enables", (unsigned long long)sl3GpeKeepCount, 32);
	sl3PublishSci();
	sl3PublishSamWake();
	if (sl3PmcDiagSnapValid) {
		sl3PmcDiagSnapValid = false;
		sl3PublishPmcDiag("PMC at last halt", sl3LtrSnap, sl3PfearSnap, sl3PmCfgSnap);
	}
	if (sl3RpD3 && sl3RpD3Report[0])
		setProperty("Root port D3 at last sleep", sl3RpD3Report);
	if (sl3DbgSnapValid) {
		sl3DbgSnapValid = false;
		sl3PublishSlpS0Dbg("SLP_S0 debug at last halt", sl3DbgSnap);
		if (sl3DbgSnapAfterValid)
			sl3PublishSlpS0Dbg("SLP_S0 debug right after last halt", sl3DbgSnapAfter);
	}
	if (sl3PmcExtraSnapValid) {
		sl3PmcExtraSnapValid = false;
		char b[200];
		snprintf(b, sizeof(b), "MODPHY_REQ(0x10D0)=0x%08x ACK(0x10D4)=0x%08x XSQD_REG(0x1B1C)=0x%08x (XSQD=%u)",
		         sl3PmcExtraSnap[0], sl3PmcExtraSnap[1], sl3PmcExtraSnap[2], (sl3PmcExtraSnap[2] >> 22) & 1u);
		setProperty("SL3 PMC S0ix regs at halt", b);
	}
	if (sl3XsqdEnable) {
		char b[128];
		snprintf(b, sizeof(b), "0x%08x -> 0x%08x (XSQD %u -> %u)",
		         sl3XsqdBefore, sl3XsqdAfter, (sl3XsqdBefore >> 22) & 1u, (sl3XsqdAfter >> 22) & 1u);
		setProperty("XSQD at last sleep", b);
	}
	if (sl3MphyMask) {
		char b[160];
		snprintf(b, sizeof(b), "mask 0x%08x req 0x%08x -> 0x%08x ack 0x%08x (%u us)",
		         sl3MphyMask, sl3MphyReqBefore, sl3MphyReqAfter, sl3MphyAckAfter, sl3MphyWaitUs);
		setProperty("ModPHY PG at last sleep", b);
	}
	if (sl3L12D0Mode && sl3L12D0Timer && !sl3InSleep)
		sl3L12D0Timer->setTimeoutMS(5000);
}
