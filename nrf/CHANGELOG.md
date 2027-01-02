# Changelog

What changes for users of `microsim-nrf`.

## 0.1.0

The first release. It simulates Nordic's nRF52840. Touching a peripheral without
a model is a fault that names it and the register.

- Runs firmware from the flash and the RAM on its Cortex-M4F, with the CLOCK,
  the POWER, the NVMC, the write protection of the ACL, the UICR, the FICR, the
  GPIO, the GPIOTE, the SAADC, the COMP, the LPCOMP, the QDEC, the TIMERs, the
  RTCs, the WDT, the PWMs, the UART, the UARTEs, the SPIs, the SPIMs, the SPISs,
  the TWIs, the TWIMs, the TWISs, the QSPI, the USBD, the TEMP, the RNG, the
  RADIO at 1 and 2 Mbit/s, the ECB, the CCM, the AAR, the PPI, the EGUs and the
  FPU's interrupt.
- The cycle counter of the DWT, CYCCNT.
- The wait states of the flash and the instruction cache, and the slower fetches
  from the RAM at 0x2000_0000, close to what a chip takes. The cache's profiling
  counts its hits and misses.
