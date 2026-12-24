# A sketch on the Arduino Leonardo

`sketch.cpp` is ours. `../build.sh` builds `../leonardo-sketch.elf` from it and
Arduino's core with the Leonardo's variant, in `cores/arduino` and
`variants/leonardo` of [ArduinoCore-avr][core] 1.8.6. That is the submodule
`vendor/ArduinoCore-avr`, which the build needs:

```sh
git submodule update --init vendor/ArduinoCore-avr
```

The options are those of its `platform.txt` and `boards.txt`, but for the USB
identifiers, which are not Arduino's, and what `../build.sh` says.

`../leonardo-sketch.elf` contains the core, unmodified. Most of it is under the
GNU Lesser General Public License, version 2.1 or later, in `LGPL-2.1.txt`,
copyright the Arduino team, David A. Mellis, Nicholas Zambetti and others. The
USB core, `USBCore.cpp`, `USBCore.h`, `USBDesc.h` and `CDC.cpp`, is copyright
Peter Barrett, under the permissive licence in these files. Its other files name
their authors too. To run the sketch with a changed core, change the submodule
and build it again.

[core]: https://github.com/arduino/ArduinoCore-avr
