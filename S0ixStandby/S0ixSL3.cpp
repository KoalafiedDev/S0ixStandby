//
//  S0ixSL3.cpp
//  S0ixStandby — Surface Laptop 3 (Intel Ice Lake) wake-source, PMC/SLP_S0
//  debug, and runtime experiment extensions on top of upstream v0.10.11.
//
//  Kept in a dedicated translation unit so upstream S0ixStandby updates rebase
//  with minimal touchpoints in S0ixStandby.cpp / S0ixStandby.hpp.
//
//  Boot-args (every "-s0ixfoo" flag is also accepted as "s0ixfoo=1" because
//  OpenCore with SecureBootModel drops "-s..." arguments in boot.efi):
//    s0ixsciwake=1    unmask the ACPI SCI in the IOAPIC for the Deep Idle halt
//    s0ixpwrbtn=1     alias for -s0ixpwrbtnwake; also clears PWRBTN_STS at wake
//                     after recording it (control-method power button machines)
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
	sl3GpeKeep = s0ixBootArg("-s0ixgpekeep");
	sl3RtControl = s0ixBootArg("-s0ixrt");
}

bool S0ixStandby::sl3NeedQuiesce() const
{
	return sl3WdogSecs != 0 || sl3Ioapic != nullptr || sl3PmcDiag || sl3SlpS0Dbg;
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

	sl3SciGsi = gsi;
	sl3SciPin = gsi - io[best].base;
	char buf[192];
	snprintf(buf, sizeof(buf), "IRQ %u = GSI %u, IOAPIC 0x%llx pin %u; read at each Deep Idle halt%s%s",
	         irq, gsi, (unsigned long long)io[best].addr, sl3SciPin,
	         sl3SciWake ? "; unmasked for the halt (s0ixsciwake)" : "",
	         pwrbtnWake ? (sl3ClearPwrbtnSts ? "; PWRBTN_EN armed for the halt (s0ixpwrbtn)" : "; PWRBTN_EN armed for the halt (-s0ixpwrbtnwake)") : "");
	setProperty("SCI", buf);
	LOG("SCI %s", buf);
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
	if (pageOk && s0ixBootArg("-s0ixslps0dbg")) {
		IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(counterAddr & ~0xFFFULL, 0x1000, kIODirectionInOut);
		if (md) {
			sl3PmcRwMap = md->map(kIOMapInhibitCache);
			md->release();
			if (sl3PmcRwMap) sl3PmcRw = reinterpret_cast<volatile uint32_t *>(sl3PmcRwMap->getVirtualAddress());
		}
		sl3SlpS0Dbg = (sl3PmcRw != nullptr);
		setProperty("SLP_S0 debug", sl3SlpS0Dbg ? "on (s0ixslps0dbg): latched every 60 s, at each Deep Idle halt and right after it"
		                                        : "mapping failed");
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
	if (!sl3NvmeRp || !sl3NvmeEp) {
		snprintf(sl3RpD3Report, sizeof(sl3RpD3Report), "no NVMe link found");
		return;
	}
	uint16_t pmR = sl3PciCapOff(sl3NvmeRp, kIOPCIPowerManagementCapability);
	uint16_t pmE = sl3PciCapOff(sl3NvmeEp, kIOPCIPowerManagementCapability);
	if (!pmR || !pmE) {
		snprintf(sl3RpD3Report, sizeof(sl3RpD3Report), "skipped: no PM cap");
		return;
	}
	uint16_t r = sl3NvmeRp->configRead16(pmR + 4);
	uint16_t e = sl3NvmeEp->configRead16(pmE + 4);
	if ((e & 3u) != 3u || (r & 3u) != 0u || !(r & 8u)) {
		snprintf(sl3RpD3Report, sizeof(sl3RpD3Report),
		         "skipped: rp PMCSR 0x%04x ep PMCSR 0x%04x (need ep D3, rp D0 + NoSoftReset)", r, e);
		return;
	}
	sl3RpPmCap = pmR;
	sl3RpPmcsrSaved = r;
	sl3NvmeRp->configWrite16(pmR + 4, (uint16_t)((r & ~3u) | 3u));
	sl3RpD3Applied = true;
	snprintf(sl3RpD3Report, sizeof(sl3RpD3Report), "applied: rp PMCSR 0x%04x -> 0x%04x (ep 0x%04x)",
	         r, sl3NvmeRp->configRead16(pmR + 4), e);
}

void S0ixStandby::sl3RpD3Exit()
{
	if (!sl3RpD3Applied || !sl3NvmeRp || !sl3RpPmCap) return;
	sl3NvmeRp->configWrite16(sl3RpPmCap + 4, (uint16_t)(sl3RpPmcsrSaved & ~3u));
	IODelay(10000);   // D3hot -> D0 recovery time
	sl3RpD3Applied = false;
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
}

void S0ixStandby::sl3Stop()
{
	if (sl3WakeCheck) thread_call_cancel_wait(sl3WakeCheck);
	if (sl3GpeKeepTimer) {
		sl3GpeKeepTimer->cancelTimeout();
		if (workLoop) workLoop->removeEventSource(sl3GpeKeepTimer);
	}
}

void S0ixStandby::sl3Free()
{
	OSSafeReleaseNULL(sl3GpeKeepTimer);
	sl3PmcRw = nullptr;
	OSSafeReleaseNULL(sl3PmcRwMap);
	OSSafeReleaseNULL(sl3NvmeRp);
	OSSafeReleaseNULL(sl3NvmeEp);
	sl3Lapic = nullptr;
	OSSafeReleaseNULL(sl3LapicMap);
	sl3Ioapic = nullptr;
	OSSafeReleaseNULL(sl3IoapicMap);
	if (sl3WakeCheck) {
		thread_call_cancel_wait(sl3WakeCheck);
		thread_call_free(sl3WakeCheck);
		sl3WakeCheck = nullptr;
	}
}

void S0ixStandby::sl3BattTick()
{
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
}

void S0ixStandby::sl3OnSleepStart()
{
	sl3InSleep = true;
	if (sl3WakeCheck) thread_call_cancel(sl3WakeCheck);
}

void S0ixStandby::sl3OnSleepDevices()
{
	if (lastSleepType == kSleepTypeDeepIdle && sl3RpD3)
		sl3RpD3Enter();
}

void S0ixStandby::sl3OnWakeEarly()
{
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
	sl3InSleep = false;
	sl3WakeStep = 4;
}

// Interrupts disabled, single boot CPU: MSR / MMIO / port I/O only.
void S0ixStandby::sl3Quiesce()
{
	sl3PwrbtnCleared = false;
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
			sl3Ioapic[0] = sel;
			sl3SciValid = true;
		}
	}
	if (sl3PmcDiag) {
		sl3ReadPmcDiag(sl3LtrAtHalt, sl3PfearAtHalt, sl3PmCfgAtHalt);
		sl3PmcDiagHalt = true;
	}
	if (sl3SlpS0Dbg) {
		sl3ReadSlpS0Dbg(sl3DbgAtHalt);
		sl3DbgHalt = true;
		sl3DbgAfter = false;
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
	if (sl3WdogDeadline && rdtsc() >= sl3WdogDeadline)
		sl3WdogFired++;
	if (sl3Ioapic && (sl3SciUnmasked || sl3SciValid)) {
		uint32_t sel = sl3Ioapic[0];
		sl3SciRteAtActive = ioapicRead(sl3Ioapic, 0x10u + 2u * sl3SciPin);
		if (sl3SciUnmasked) {
			ioapicWrite(sl3Ioapic, 0x10u + 2u * sl3SciPin, sl3SciRteAtHalt);
			sl3SciUnmasked = false;
		}
		sl3Ioapic[0] = sel;
	}
	if (pwrbtnArmed && sl3ClearPwrbtnSts && !sl3PwrbtnCleared && pm1StsPort) {
		if (pm1StsAtWake & (1u << 8)) sl3PwrbtnWakes++;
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
}
