# Surface Laptop 3 (Intel, Ice Lake) notes

Tested on a Surface Laptop 3 15" (i7-1065G7, Iris Plus G7 8086:8a52) with OpenCore and the
[Surface-Laptop-3-OpenCore](https://github.com/jlempen/Surface-Laptop-3-OpenCore) guide setup,
macOS 26. ACPI S3 does not work on this machine (lid close cold-boots); Deep Idle + S4 standby
hibernation does.

## Result

- Lid close enters Deep Idle; lid open, a single power-button press, built-in keyboard keys,
  and touchpad input wake directly to FullWake within a second (with `SL3DisplayFix` and
  `s0ixsamwake=2`).
- During the Deep Idle halt the CPU package reaches PC10 (99-100 %) and display reaches DC9.
- On battery, macOS transitions from Deep Idle to S4 standby hibernation (`hibernatemode 3`,
  `standby 1`, `HibernationFixup` `hbfx-ahbm=53`) after 1.5 h (< 50 % battery) / 3 h (>= 50 %),
  reducing overnight battery drain to near zero.
  Don't add HibernationFixup flag 128 (`DisableStimulusDarkWakeActivityTickle`, e.g. `hbfx-ahbm=181`).
  Its `evaluatePolicy` hook drops `kStimulusDarkWakeActivityTickle`, so a lid-open or
  power-button wake stays a DarkWake (keyboard backlight on, panel off) and re-sleeps after ~5 s.
- `SLP_S0` (platform S0ix) itself remains 0; see "Open issues".

## What is needed

ACPI (in `acpi/` and `acpi/surface-laptop-3/`):

| Table | Why |
|---|---|
| `SSDT-DEEPIDLE` | macOS Deep Idle sleep (all platforms) |
| `SSDT-PEPD-DARWIN` + OpenCore patch `PEPD _STA -> XSTA` | the firmware hides PEPD (INT33A1) from macOS |
| `SSDT-LID-PRW` | gives `LID0` a `_PRW` (GPE 0x4D), so macOS arms the lid for wake |

Boot arguments:

```
s0ixecgpe=0x4D s0ixecwake=1 s0ixsciwake=1 s0ixpwrbtn=1 s0ixgpekeep=1
s0ixhdapm=1 s0ixhdapg=0 s0ixacnortc=1 s0ixd3=1 s0ixwifipm=1 s0ixl12d0=1
s0ixsamwake=2
```

- `s0ixsciwake=1`: macOS masks the SCI (IRQ 9) in the IOAPIC for Deep Idle, so no ACPI event can
  wake the CPU. The kext unmasks it for the halt only.
- `s0ixpwrbtn=1`: the FADT says "control-method power button", so macOS never enables the fixed
  power button event. The kext arms `PWRBTN_EN` for the halt, clears `PWRBTN_STS` at wake, and
  publishes `Wake Type = "User"` on `IOPMrootDomain` (guarded by live ACPI `_LID`) so a single
  press wakes directly to FullWake instead of DarkWake (opt out with `s0ixpwrbtnuser=0`).
- `s0ixsamwake=1|2`: arms the Surface Aggregator Module (SAM) wake GPIO (`0xAA` = `GPP_F10`,
  `GPI0` Community 1 pad 55, IOAPIC IRQ 14) during Deep Idle **only when the lid is open**, so
  built-in keyboard keys and touchpad input wake the laptop. Mode `1` lets SAM's replayed HID
  events promote DarkWake to FullWake; mode `2` (recommended) also publishes `Wake Type = "User"`
  directly (guarded by live `_LID`) for instant single-tap touchpad and keypress FullWake.
  Requires the `VoodooGPIO` `intel_pinctrl_resume()` `GPI_IE` fix and `SurfaceSerialHubDriver`
  sleep BAT-event mute in `BigSurfaceSLB3`.
- `s0ixecgpe=0x4D s0ixecwake=1`: the lid GPE; armed for the halt.
- `s0ixgpekeep=1`: ACPICA does not runtime-enable a GPE that a `_PRW` refers to, so with
  `SSDT-LID-PRW` lid-close events would be ignored while awake. The kext keeps GPE 0x4D enabled.
- `s0ixacnortc=1`: blocks RTC maintenance dark wakes while on AC (stops the 5-minute AC wake loop
  at 100 % battery).
- `s0ixd3=1`: puts driverless PCI endpoints into D3hot (`00:04.0 8086:8a03` Intel DPTF on SL3).
- `s0ixwifipm=1`: enables PCI PM D3 for CNVi Wi-Fi (`00:14.3 8086:34f0`) during sleep. (Earlier
  tests regressed to PC3 before `ForbiddenItlwm 0.8.0-alpha.1` and `pci-aspm-default` L1; verified
  clean at PC10 now.)
- `s0ixl12d0=1`: programs PCIe L1.2 PM Substates + Clock Power Management (`CLKREQ#`) + LTR on the
  NVMe root port (`00:1d.0`) and endpoint (`01:00.0`) strictly while the endpoint is in D0 (15 s
  after boot and 5 s after wake, never during sleep/D3hot). Touching `01:00.0` config space after
  macOS puts it in D3hot wakes the link back to L0 and clamps sleep at PC3; doing it in D0 avoids
  post-D3hot config TLPs completely. Conflicts with upstream `s0ixl12` (disabled if both are set).
- With OpenCore `SecureBootModel` set, `boot.efi` drops `-s...` style arguments; every flag of this
  kext is therefore also accepted as `name=1`.

## Things found outside this kext

- **No package C-states at all (battery drain), awake and asleep:** with SMBIOS `MacBookPro16,1`
  (a Coffee Lake model) AGPM programs the Coffee Lake IGPU profile into the Ice Lake GT
  (`RC6_WAKE_RATE_LIMIT` `0x50`); the GT never enters RC6, so the package stays in PC0.
  Fix: a codeless AGPM injector (`AGPMInjectorSL3`) that gives the board ID the IGPU dictionary of
  an Ice Lake Mac (`MacBookPro16,2`), or use an Ice Lake SMBIOS. Afterwards Deep Idle reaches PC10.
- **Touchscreen with the lid closed:** the IPTS touchscreen reports phantom taps when the lid
  presses the glass, which wakes macOS from DarkWake again and again and keeps the ME awake. Fixed
  in `BigSurfaceHIDDriver` by dropping frames while `AppleClamshellState` is closed.
- **Built-in keyboard/touchpad dead after S4 hibernation resume:** SAM drops host event
  registrations across S4 power-off, so `BigSurfaceSLB3` must re-enable all registered SAM event
  handlers when waking from hibernation (`IOPMSystemSleepType` 3-6 or `IOHibernateState == 2`).
- **Built-in keyboard/touchpad wake & power-button level tracking (`BigSurfaceSLB3` + `VoodooGPIO`):**
  upstream `VoodooGPIO::intel_pinctrl_resume()` indexed `communities->regs` instead of
  `community->regs`, wiping Community 1..3 `GPI_IE` (including SAM wake pin `0xAA` / `GPP_F10`)
  after the first sleep, and `VoodooGPIO::getPinStatus()` computed pad offsets from
  `pad_group->base` instead of `intel_get_padcfg()`, causing `GPP_B3` (`0x23`) to always read `1`.
  Fixing both in `VoodooGPIO` restores SAM GPIO wake across sleeps and enables true hardware
  level-aware power-button tracking in `SurfaceButtonDriver`, while muting `SSH_TC_BAT` events in
  `SurfaceSerialHubDriver` during sleep prevents battery updates from triggering spurious SAM wakes.
- **10 s black screen at boot/wake & intermittent black boots:** solved by `SL3DisplayFix` (DDI B
  HPD mask, plus `displaypolicyd`/AGDP, DBUF Slice 2 guard, and Ice Lake HDMI/DP audio) and
  `dbuf-optimizer-delay = <00000000>`.
- **PCIe ASPM L1 on NVMe & CNVi Wi-Fi:** setting `pci-aspm-default = <02000000>` in OpenCore
  `DeviceProperties` on `PciRoot(0x0)/Pci(0x1D,0x0)` (RP09), `.../Pci(0x0,0x0)` (NVMe), and
  `PciRoot(0x0)/Pci(0x14,0x3)` (AX201) enables L1 ASPM alongside `s0ixl12d0=1` and `s0ixwifipm=1`.

## Open issues (SLP_S0)

With `v0.10.11` (SL3 port), the HPET standing-comparator fix (default on) clears all 4 standing
comparators (`timers 0xf`) and `HDA_PGD0`/`HDA_PGD3` gate cleanly at halt (`PGCTL` is already 0,
`CGCTL` bit 23 is read-only on Ice Lake-LP `8086:34c8`). `s0ixl12d0=1` arms NVMe L1.2 + `CLKREQ#` +
LTR cleanly in D0 (`ctl1=0x4058280f`/`0x4058000f`, `thresh 90000 ns`), `s0ixwifipm=1` enables Wi-Fi
D3 for sleep, and `s0ixd3=1` puts DPTF `00:04.0` in D3hot.

Even with those active, `SLP_S0` remains `0` on macOS: `Last SLP_S0 blockers at halt` still shows
`SPC` (NVMe root port `RP09`) and `CNVI`, and DSDT `Method S023` leaves PMC `XSQD` (`PWRM+0x1B1C`
bit 22) set unless Windows ACPI power methods run across Display, HDA, Wi-Fi, and BT. Diagnostic
flags (`s0ixrpd3=1`, `s0ixxsqd=1`, `s0ixmphy=<hexmask>`, `s0ixslps0dbg=1`) are included in
`S0ixSL3.cpp` for probing, while real overnight battery life is solved cleanly via S4 standby
hibernation (`pmset -b hibernatemode 3 standby 1` + `HibernationFixup` `hbfx-ahbm=53`).

## v0.11.9 port (`surface-laptop-3-v0.11.9` branch)

Rebased cleanly onto upstream `v0.11.9` with SL3-specific wake, power-management, and diagnostic
extensions isolated in `S0ixStandby/S0ixSL3.cpp` (plus the Cannon Point / Ice Lake LTR map in
`S0ixPci.cpp`; Ice Lake-LP 9-byte `cpu-7e` platform data is now provided by upstream `Info.plist`):

- **Upstream `v0.10.12–v0.11.9` additions picked up:** 9-byte Ice Lake `cpu-7e` blocker map,
  `Last LPM substates` clear on S4 hibernation resume, bus-0-only `-s0ixpcidump` at sleep,
  always-on `PME status at wake`, `s0ixhaltgpe` / `s0ixlidpoll` lid helpers, and updated companion
  app (History, Tests, Help panes).
- **Retained SL3 extensions:** `name=1` boot-arg fallback for `SecureBootModel`, `s0ixsciwake=1`
  (IOAPIC SCI unmask), `s0ixpwrbtn=1` alias (`-s0ixpwrbtnwake` + `PWRBTN_STS` clear + direct
  `Wake Type = "User"` promotion, opt-out `s0ixpwrbtnuser=0`), `s0ixsamwake=1|2` (lid-open SAM
  GPIO `0xAA` / `GPP_F10` keyboard & touchpad wake via `GPI0` IRQ 14), `s0ixgpekeep=1`, `s0ixl12d0=1|2` (D0-time NVMe L1.2 + `CLKREQ#` + LTR), `s0ixslps0dbg=1`,
  `s0ixrt=1` / `s0ixrpd3=1` (NVMe root port `RP09` D3hot without touching `01:00.0`), `s0ixxsqd=1`
  (PMC `PWRM+0x1B1C` bit 22 test), `s0ixmphy=<hexmask>` (`PWRM+0x10D0` ModPHY PG test),
  `s0ixwdog=N`, and `s0ixwakepanic=N`.
- **Avoid `-s0ixlpssd3` on SL3** without excluding `00:1e.0` (`UA00` Surface Serial Hub / `BigSurface`).
