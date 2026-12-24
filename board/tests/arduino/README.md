# Arduino

`uno-th-rev3e.nets` has the nets of the Arduino Uno R3, for the test that
compares the board file with them: a line per net, with its name and the pads on
it, each with the name of its pin.

[nets.py](nets.py) made it from `UNO-TH_Rev3e.sch` in Arduino's EAGLE files,
<https://content.arduino.cc/assets/UNO-TH_Rev3e.zip>, whose SHA-256 is
`680cba4a0e6fb3a42ebc0d7055a1c924baabc19ebfd328e8da4454fa8fed7145`. The
schematic is by Arduino, which publishes it under
[CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/deed.en) in
<https://docs.arduino.cc/resources/schematics/A000066-schematics.pdf>. So is the
list of its nets.
