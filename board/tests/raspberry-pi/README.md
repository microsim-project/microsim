# Raspberry Pi

`raspberry-pi-pico-r3.nets` has the nets of the Raspberry Pi Pico, for the test
that compares the board file with them: a line per net, with its name and the
pins on it.

[nets.py](nets.py) made it from the lines and the texts of
`RPI-PICO-R3-PUBLIC-SCHEMATIC.pdf` in Raspberry Pi's design files,
<https://datasheets.raspberrypi.com/pico/RPi-Pico-R3-PUBLIC-20200119.zip>, whose
SHA-256 is `90d120b7664bb1b7a458c50ab65ed087e28116e849f627793dc1ecf1585d415a`.
The other files are in formats that it does not read. The files are "made
available openly, with no limitations".

A net without a name is called `N` and a number. The connectors J1 and J2 are
left out, and so are the pins of Q1 and D2.
