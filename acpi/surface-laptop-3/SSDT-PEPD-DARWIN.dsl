/*
 * SSDT-PEPD-DARWIN: make the Intel low-power S0 device (\_SB.PEPD,
 * INT33A1 / PNP0D80) present on macOS, so S0ixStandby.kext can attach to it.
 *
 * The Surface Laptop 3 firmware only reports PEPD to Windows 2015 or newer:
 *     _STA = 0x0F if OSYS >= 0x07DF (or OSYS >= 0x07DC and S0ID == 1), else 0
 * macOS answers none of those _OSI strings, so PEPD is hidden there.
 *
 * Needs the OpenCore ACPI patch "PEPD: _STA to XSTA" (DSDT, unique bytes
 * 5F53544100A01E9192954F5359530BDF07 -> 58535441...). Every other OS gets the
 * firmware's own method (now XSTA) unchanged.
 *
 * Only affects what reports PEPD as present; no _DSM is called by this table.
 */
DefinitionBlock ("", "SSDT", 2, "S0IX", "PEPDDRWN", 0x00001000)
{
    External (_SB_.PEPD, DeviceObj)
    External (_SB_.PEPD.XSTA, MethodObj)    // 0 Arguments

    Scope (\_SB.PEPD)
    {
        Method (_STA, 0, NotSerialized)  // _STA: Status
        {
            If (_OSI ("Darwin"))
            {
                Return (0x0F)
            }

            Return (\_SB.PEPD.XSTA ())
        }
    }
}
