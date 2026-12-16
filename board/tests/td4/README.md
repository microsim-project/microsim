# TD4

The netlist of the TD4, a 4-bit CPU built from 74HC parts, by wuxx:
<https://github.com/wuxx/TD4-4BIT-CPU>. It is derived from the schematic in
that repository, `TD4-SCH.pdf`, and is under the same BSD 3-Clause licence,
in [LICENSE](LICENSE).

`td4.net` is written as KiCad's Eeschema exports a netlist. It was made from
the PDF, which names each pin and net label in hidden text at its place:

- The wires, pins, power symbols, net labels and ports of both schematic
  pages were matched by position. The two pages connect through the ports
  `A0` to `A3` and `D0` to `D7`. `VCC` and `VCC5V` are one net, joined at the
  USB connector J1, and the netlist calls it `VCC`.
- Net names with an overbar start with `~`, such as `~LOAD0`. `SEL_A` and
  `SEL_B` are as drawn. `D5` is also labelled `SEL_B`, and the netlist calls
  it `D5`.
- The switch matrix of page 2, S1 to S16 and D1 to D128, follows one
  pattern: diode 8k+j's anode is on pin 8+j of switch k+1, its cathode on
  the 74HC154's output Yk, and pin j of each switch on data line j, the
  74HC540's input A(j). The matrix is written from that pattern. The
  extraction confirms 320 of its 384 connections and contradicts none. The
  rest have pin labels the PDF's text mangles, and were checked by eye.
- The symbols of U1, U2, U10 and U11 hide their supply pins. The netlist puts
  pin 14 on `VCC` and pin 7 on `GND`, as on each part's package.
- The values of the 74HC parts, resistors and capacitors are as printed. The
  diodes are 1N4148, as the repository's README says. The schematic prints
  no value for the LEDs, the switches and P0, and the netlist names them by
  what they are.

The schematic leaves the inputs of U1's first flip-flop, pins 1 to 4,
unconnected, and a net label `C2` on page 1 on no wire.
