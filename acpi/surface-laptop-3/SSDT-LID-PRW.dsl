/*
 * SSDT-LID-PRW: give the Surface Laptop 3 lid device a wake GPE on macOS.
 * LID0 has no _PRW, so macOS never arms the lid GPE (0x4D, _GPE._L4D) for
 * sleep. Linux does the same through drivers/platform/surface/surface_gpe.c.
 * Darwin only: OpenCore also injects SSDTs when booting Windows.
 */
DefinitionBlock ("", "SSDT", 2, "S0IX", "LIDPRW", 0x00001000)
{
    External (_SB_.LID0, DeviceObj)

    Scope (\_SB.LID0)
    {
        If (_OSI ("Darwin"))
        {
            Name (_PRW, Package (0x02)
            {
                0x4D,
                0x03
            })
        }
    }
}
