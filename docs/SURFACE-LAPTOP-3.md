# Surface Laptop 3 (Intel, Ice Lake) notes

Tested on a Surface Laptop 3 15" (i7-1065G7, Iris Plus G7 8086:8a52) with OpenCore and the
[Surface-Laptop-3-OpenCore](https://github.com/jlempen/Surface-Laptop-3-OpenCore) guide setup,
macOS 26. ACPI S3 does not work on this machine (lid close cold-boots), Deep Idle does.

## Result

- Lid close sleeps, lid open and the power button wake from Deep Idle; the panel is back within
  a second (with the DDI B fix below).
- During the Deep Idle halt the CPU package reaches PC10 (99–100 %).
- SLP_S0 (platform S0ix) is not reached yet; see "Open issues".

## What is needed

ACPI (in `acpi/` and `acpi/surface-laptop-3/`):

| Table | Why |
|---|---|
| `SSDT-DEEPIDLE` | macOS Deep Idle sleep (all platforms) |
| `SSDT-PEPD-DARWIN` + OpenCore patch `PEPD _STA → XSTA` | the firmware hides PEPD (INT33A1) from macOS |
| `SSDT-LID-PRW` | gives `LID0` a `_PRW` (GPE 0x4D), so macOS arms the lid for wake |

Boot arguments:

```
s0ixecgpe=0x4D s0ixecwake=1 s0ixsciwake=1 s0ixpwrbtn=1 s0ixgpekeep=1
```

- `s0ixsciwake=1`: macOS masks the SCI (IRQ 9) in the IOAPIC for Deep Idle, so no ACPI event can
  wake the CPU. The kext unmasks it for the halt only.
- `s0ixpwrbtn=1`: the FADT says "control-method power button", so macOS never enables the fixed
  power button event. The kext arms `PWRBTN_EN` for the halt and clears it again at wake.
- `s0ixecgpe=0x4D s0ixecwake=1`: the lid GPE; armed for the halt.
- `s0ixgpekeep=1`: ACPICA does not runtime-enable a GPE that a `_PRW` refers to, so with
  `SSDT-LID-PRW` lid-close events would be ignored while awake. The kext keeps GPE 0x4D enabled.
- With OpenCore `SecureBootModel` set, boot.efi drops `-s…` style arguments; every flag of this kext
  is therefore also accepted as `name=1`.

## Things found outside this kext

- **No package C-states at all (battery drain), awake and asleep:** with SMBIOS MacBookPro16,1
  (a Coffee Lake model) AGPM programs the Coffee Lake IGPU profile into the Ice Lake GT
  (`RC6_WAKE_RATE_LIMIT` 0x50); the GT never enters RC6, so the package stays in PC0.
  Fix: a codeless AGPM injector that gives the board ID the IGPU dictionary of an Ice Lake Mac
  (MacBookPro16,2), or use an Ice Lake SMBIOS. Afterwards Deep Idle reaches PC10.
- **Touchscreen with the lid closed:** the IPTS touchscreen reports phantom taps when the lid presses
  the glass, which wakes macOS from DarkWake again and again and keeps the ME (which carries IPTS)
  awake. The touch driver should ignore input while the lid is closed.
- **Battery / AC events after a wake:** the Surface aggregator stops sending battery events after a
  Deep Idle wake although BigSurface re-registers them 50 ms after wake; re-registering a few
  seconds later fixes it (small helper kext, tied to the BigSurface build in use).
- **10 s black screen at boot and at every wake:** DDI B is not wired on the SL3 (the VBT lists only
  eDP on DDI A and DP++ type-C on DDI C and DDI E), but its hot-plug pin (GPP_A18, locked by the
  firmware) reads high, so SDEISR always reports a sink on DDI B. `AppleIntelPort::probePortState()`
  then runs `setDPPowerState()` on DDI B at boot and at every wake: DPCD 0x600 over an AUX channel
  nothing answers, up to 500 tries or 10 s ("Failed to set DP power state in 10s"), before the
  panel is lit. A rare wake panic ("AUX power well hardware state update failed") came from the
  same port. Fix: a small Lilu plugin that wraps `AppleIntelPortHAL::probeHPDState()` (vtable slot
  0x190) and reports HPD low for port index 1 only; the type-C ports are untouched. Boot and wake
  then light the panel within a second. Do not turn that connector into a dummy entry with the
  pre-ICL 12-byte `framebuffer-con1-alldata` format: ICL connector entries are 24 bytes, and the
  malformed patch made AppleIntelICLGraphics panic at boot ("Unsupported ICL Sku").
- **Intermittent black-screen boot (~1 in 4 cold boots):** the internal panel sometimes stays black
  after the framebuffer driver takes over the EFI boot display — a pipe-A FIFO underrun storm that
  begins at the first mode set and does not clear on its own. This is the known Ice Lake Display Data
  Buffer problem (WhateverGreen FAQ: "Display Pipe Underrun occurred on pipe(s) A" / "Internal cached
  DBuf values are not set. Failed to distribute DBufs"). `enable-dbuf-early-optimizer` with its default
  `dbuf-optimizer-delay` of 1 s is not enough on this panel. Setting `dbuf-optimizer-delay = <00000000>`
  (0 s) — so Apple's DBUF optimizer runs the moment the mode set completes instead of one second later —
  removed it: 0 black screens in ~20 cold boots, previously about 1 in 4. Verify at runtime with
  `DBUFOptimizeTime` = 0 in the framebuffer controller's `FeatureControl`. (WhateverGreen warns that a
  delay of 0 can cause flicker on some panels; none was seen here.)
- `s0ixwifipm` (Wi-Fi function to D3 for sleep) made the halt worse (PC3 instead of PC10) here.

## Open issues (SLP_S0)

`s0ixdbg=1 s0ixslps0dbg=1` (on `0.5.4`) showed the latched SLP_S0 debug status at each halt. Remaining
blockers recorded on `0.5.4`: `XOSC_OFF` (with `HPET_XOSC_CLK_REQ` set, although the HPET counter is
off), `PCIE_LOW_POWER` / `MPHY_CORE_GATED` (PCIe group C, the NVMe root port; L1.2 is already enabled
on both ends, but the root port stays in D0 during sleep), `AUDIO_PLL_OFF`, and the CNVi Wi-Fi block
not being power gated.

## v0.10.11 port (`surface-laptop-3-v0.10.11` branch)

Rebased cleanly onto upstream `v0.10.11` with SL3-specific wake, diagnostics and runtime experiments
isolated in `S0ixStandby/S0ixSL3.cpp` (plus Ice Lake `cpu-7e` platform data in `Info.plist` and the
Cannon Point / Ice Lake LTR map in `S0ixPci.cpp`):

- **HPET standing-comparator fix (on by default in `v0.10.11`):** directly targets `HPET_XOSC_CLK_REQ`
  / `XOSC_OFF` (`s0ixnohpetfix=1` disables it). Verified on SL3: clears all 4 standing comparators
  (`timers 0xf`) at boot.
- **HDA clock/power gating (`s0ixhdapm=1 s0ixhdapg=0`):** targets `00:1f.3` (`8086:34c8`). Live test
  on SL3 showed `PGCTL` is already `0x00000000`, `CGCTL` bit 23 is read-only (`0x007b09ff -> 0x007b09ff`),
  and `HDA_PGD0`/`HDA_PGD3` are already power-gated at halt — so this flag is a harmless no-op on Ice Lake-LP.
- **AC RTC dark-wake block (`s0ixacnortc=1`):** suppresses the 5-minute AC maintenance dark-wake loop at
  100 % battery.
- **CNVi Wi-Fi:** `ForbiddenItlwm 0.7.0-beta.3+` / `0.8.0-alpha.1` stops CNVi firmware on sleep (FINDINGS §16).
- **Live result (2026-12-19, 20 min battery clamshell sleep):** 0 dark wakes, `PC10 = 99 %`, `CC7 = 100 %`,
  display `DC9`, 1.8 s lid wake (`GPE 0x4d`), battery `7 % -> 6 %`; `SLP_S0` remains `0` with only `SPC`
  (NVMe root port `RP09`) and `CNVI` listed in `Last SLP_S0 blockers at halt`.
- **Retained SL3 extensions:** `name=1` boot-arg fallback for `SecureBootModel`, `s0ixsciwake=1` (IOAPIC
  SCI unmask), `s0ixpwrbtn=1` alias (for `-s0ixpwrbtnwake` + `PWRBTN_STS` clear after wake capture),
  `s0ixgpekeep=1`, `s0ixslps0dbg=1`, `s0ixrt=1` (`rpd3` for testing NVMe root port `RP09`), `s0ixwdog=N`,
  and `s0ixwakepanic=N`.
- **Avoid `-s0ixlpssd3` on SL3** without excluding `00:1e.0` (`UA00` Surface Serial Hub / `BigSurface`).
