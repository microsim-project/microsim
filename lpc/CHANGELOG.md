# Changelog

What changes for users of `microsim-lpc`.

## 0.1.0 (unreleased)

- LPC55S69: runs a plain image from the flash and the RAM on CPU0, a Cortex-M33
  with TrustZone, in Secure or in Non-secure state. Touching a peripheral is a
  fault that names it and the register.
