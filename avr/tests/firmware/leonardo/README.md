# Firmware of the Arduino Leonardo

The boot loader of the Arduino Leonardo and two of LUFA's demos, for the
ATmega32U4:

- The boot loader, Caterina, is `bootloaders/caterina` of
  [ArduinoCore-avr](https://github.com/arduino/ArduinoCore-avr) 1.8.6, the
  submodule `vendor/ArduinoCore-avr`.
- The demos are `Keyboard` and `VirtualSerial` in `Demos/Device/ClassDriver` of
  [LUFA](https://github.com/abcminiuser/lufa) 111009, the submodule
  `vendor/lufa-111009`. Arduino says to build the boot loader with that version.
- `Board` is ours. It has the joystick, the button and the LEDs of the test
  bench, which the demos use.

All but `Board` are by Dean Camera, under the permissive licence in LUFA's
`LUFA/License.txt` and in each file. `../build.sh` builds `../caterina.elf`,
`../lufa-keyboard.elf` and `../lufa-virtual-serial.elf` from them, with the
options of the makefiles they come with. It says which more the boot loader
needs with today's compiler.

`VirtualSerial` does not get as far as to send anything: `../../leonardo.rs`
has the two faults that it stops on.
