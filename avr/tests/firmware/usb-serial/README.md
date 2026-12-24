# USB to serial firmware

The firmware of the ATmega16U2 on the Arduino Uno R3, which is a CDC-ACM serial
port to the host. The files are unmodified copies of only those the build needs:

- `arduino-usbserial` is from `firmwares/atmegaxxu2/arduino-usbserial` of
  [ArduinoCore-avr](https://github.com/arduino/ArduinoCore-avr) 1.8.6.
- `LUFA` is from [LUFA](https://github.com/abcminiuser/lufa), commit 3c72896e of
  5 August 2010. Arduino says to build with LUFA 100807, two days later.

Both are by Dean Camera, under the permissive licence in `LUFA/License.txt` and
in each file. `../build.sh` builds `../usb-serial.elf` from them, with the
options of Arduino's makefile, for the ATmega16U2.
