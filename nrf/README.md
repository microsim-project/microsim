# microsim-nrf

Nordic's microcontrollers for Microsim: the nRF52840. So far it has the core,
the memories and of the peripherals the CLOCK, the POWER, the NVMC, the write
protection of the ACL, the UICR, the FICR, the GPIO, the GPIOTE, the SAADC, the
COMP, the LPCOMP, the QDEC, the TIMERs, the RTCs, the WDT, the PWMs, the UART,
the UARTEs, the SPIs, the SPIMs, the SPISs, the TWIs, the TWIMs, the TWISs, the
QSPI, the USBD, the TEMP, the RNG, the RADIO at 1 and 2 Mbit/s, the ECB, the
CCM, the AAR, the PPI, the EGUs and the FPU's interrupt. This is enough to run
the boot loader that the Seeed XIAO nRF52840 comes with.

A peripheral that is not modelled stops the run with a fault that names it when
the firmware touches it.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
