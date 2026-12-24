# USB to serial firmware

The firmware of the ATmega16U2 on the Arduino Uno R3, which is a CDC-ACM serial
port to the host:

- The firmware is `firmwares/atmegaxxu2/arduino-usbserial` of
  [ArduinoCore-avr](https://github.com/arduino/ArduinoCore-avr) 1.8.6, the
  submodule `vendor/ArduinoCore-avr`.
- It is built with [LUFA](https://github.com/abcminiuser/lufa) 100807, as
  Arduino says to, which is the submodule `vendor/lufa-100807`. The release has
  no tag there. The submodule is at the commit named after it, 9274610a.

Both are by Dean Camera, under the permissive licence in LUFA's
`LUFA/License.txt` and in each file. `../build.sh` builds `../usb-serial.elf`
from them, with the options of Arduino's makefile, for the ATmega16U2.
