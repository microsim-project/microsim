# Changelog

What changes for users of `microsim-msp430`.

## 0.3.0

Counts external clocks as they come at the pins, and models the pin oscillator
of the MSP430G2553 and the 1.2 V reference output of the MSP430FR2433.

### Breaking changes

- The noun comes first in the names of functions.
- Uses `microsim-core` 0.3.0, `microsim-desc` 0.3.0 and `microsim-loader` 0.3.0.
- The name of a built chip, which its faults and findings show too, is its
  part's, such as `MSP430G2553IN20`, not `MSP430G2553`.
- Needs Rust 1.95 or later. It was 1.91.

### Additions

- The MSP430G2553's pin oscillator, for capacitive touch, which was a fault:
  PxSEL2 without PxSEL makes a pin oscillate at a frequency that the capacitors
  from it to ground set, as a straight line of the period through the
  datasheet's typical values at 10 pF and 20 pF. Timer0_A3 counts it at INCLK
  and captures it at CCI2B, and INCLK floats while no pin oscillates. A load
  outside 10 pF to 100 pF, anything else on the pin, P2.6 and P2.7, and two
  oscillators at once fault.
- The MSP430FR2433's PMMCTL2 EXTREFEN, which was a fault, puts the 1.2-V
  reference on P1.4/A4/VREF+ while A4 is selected with SYSCFG2's ADCPCTL4: at a
  level nobody knows until the reference has settled, and at the chip's
  parameter `VREF+`, 1.19 V typically, after. A load of more than 1 mA is a
  finding. EXTREFEN without INTREFEN faults as undefined.
- Timer_A counts the rising edges at TACLK and INCLK, TASSELx 00b and 11b,
  whatever the pin reads: pulses at any time, as from a flow meter, which were a
  fault, and a clock that changes while the timer counts it, which was a fault
  too. A pulse shorter than 40 % of a period of the fastest fTA allows is a
  finding, as is a pin that floats or whose level is not known.
- The UARTs of USCI_A and eUSCI_A on UCLK, UCSSELx 00b, count its rising edges,
  whatever the pin reads: pulses at any time, and a level, at which they wait,
  which were a fault, and a clock that changes while they count it, which was a
  fault too. In low-frequency mode they sample at the falls between the rises. A
  pulse shorter than 40 % of a period of the fastest UCLK, and a bit shorter
  than BITCLK allows, are findings.
- The MSP430FR2433's I2C master on UCLKI, UCSSELx 00b, counts its rising edges
  as the UARTs count UCLK's. A period of SCL that UCLKI's pulses make shorter
  than fSCL allows is a finding.
- The descriptions of the MSP430G2553 and the MSP430FR2433 give each register's
  bits, those that its figure in the family's user's guide names, but for the
  TLV's of the MSP430FR2433.

## 0.2.0

Models the MSP430FR2433's ADC, RTC counter, hardware multiplier and lowest power
modes, builds it by part name, makes the MSP430G2553's comparator references
ratios of VCC, and hides the models of the peripherals.

### Breaking changes

- The models of the peripherals, such as `bcs` and `timer_a`, are no longer
  public, nor are those in `fr2xx` but for `chip`. `Calibrated` and
  `Adc10Calibration` are in `msp430g2553`, and `Descriptors` with what it holds
  is in `msp430fr2433`. The chips, their `Config`, `Mcu` and `Standalone`, the
  cores in `cpu` and `cpux` and the machine in `bare` stay as they were.
- `param` and `param_force` of both `Config`s, and
  `fr2xx::chip::Config::revision`, fail with `microsim_core::part::SetupError`,
  which was a `String`. `blueprint::blueprint` fails with `blueprint::Error`.
- On the MSP430G2553, Comparator_A+'s V(Ref025) and V(Ref050) are ratios of VCC,
  24 % and 48 %, where they were voltages at VCC = 3 V. `param` sets them as
  ratios.
- Uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.

### MSP430FR2433

- Models the ADC, with SYSCFG2's ADCPCTLx, which make its pins analog, the RTC
  counter, the CRC module, the 32-bit hardware multiplier, the device
  descriptors, LPM3.5 and LPM4.5. Firmware that used them faulted before.
- `Config::descriptors` gives the MSP430FR2433 the values of its descriptors
  that differ from unit to unit.
- Models PMMCTL2's internal 1.5-V reference and the temperature sensor, on the
  ADC's channels 13 and 12 and as VR+ with ADCSREFx = 001b. tSETTLE(REF),
  VREF(1.5V) and tSENSOR(sample) are parameters of the chip's description.
  `fr2xx::chip::Config::temperature` sets the temperature the sensor reads.
- The DCO's frequencies at DCOFTRIM 0 and 7 are parameters of the chip's
  description, and `fr2xx::chip::Config::dco_trim` gives a unit's at any
  DCOFTRIM. With them the software trim runs, and CSCTL0 reads and writes the
  DCO's tap. The FLL that starts above its target reads too fast, sets FLLULIFG
  and locks after tFLL,lock, where it faulted before. FLLWARNEN can be set while
  the FLL stays locked.
- eUSCI_B's I2C mode models UCETXINT, the early UCTXIFG0 of a slave, UCSWACK and
  UCTXACK, the address acknowledge by software, UCCLTOx, the clock low time-out
  on MODCLK, and a master on MODCLK, UCSSELx 01b. Firmware that used them
  faulted before.
- eUSCI_A's UART and the SPI masters of eUSCI_A and eUSCI_B count MODCLK,
  UCSSELx 01b, at fMODOSC, where they faulted before. Each character an SPI
  master on MODCLK starts is a finding, by SLAZ664S USCI45.
- An I2C master of eUSCI_B counts UCLKI, UCSSELx 00b, a clock that the board
  drives at UCBxCLK, where it faulted before. One faster than feUSCI is a
  finding.
- `CHIPS` has the MSP430FR2433, and `blueprint::blueprint` builds it, so that it
  can be built by part name. Its part's handle is a `Die`, whose temperature the
  ADC's temperature sensor reads. It can be built from a netlist too.
- A pulse on RST/NMI that comes and goes between two edges of MCLK resets the
  chip. Before, it went unnoticed.

### MSP430G2553

- The brownout reset holds the chip while VCC is below V(B_IT-), and until it
  rises above V(B_IT-) + Vhys(B_IT-), and td(BOR) counts from then. The RAM
  loses what it holds while VCC is below V(RAMh). All three are parameters of
  the chip's description. A chip on a low supply ran before.
- tREFON, tSensor(sample) and tVMID(sample) are parameters of the chip's
  description. The reference on VREF+ settles after this chip's tREFON, and a
  conversion against it faults within the longest.

### MSP430G2553 and MSP430FR2433

- The UART of USCI_A and eUSCI_A counts UCLK, UCSSELx 00b, a clock that the
  board drives at UCAxCLK, where it faulted before. One faster than fUSCI is a
  finding, which on the MSP430G2553 is the fSYSTEM that VCC allows.
- Timer_A counts a clock that the board drives at TACLK or INCLK, TASSELx 00b
  and 11b, where it faulted before. One faster than fTA is a finding, which on
  the MSP430G2553 is the fSYSTEM that VCC allows. Timer1_A3 of the MSP430G2553
  has INCLK at P3.7.
- The watchdog and Timer_A count on across a change of the clock they count,
  where the clock module faulted before. On the MSP430FR2433 that includes
  SMCLKOFF and CSCTL8's request enables.
- The serial ports go on with their new clock after a change of it between
  characters, and Timer_A's capture of ACLK goes on across one, where the clock
  module faulted before. A change during a character faults.
- A switch of MCLK's or SMCLK's source keeps the old clock to its next edge, and
  then holds it through the new clock's next edge, as SLAU144K section 5.2.8 and
  SLAU445I section 3.2.14 have it. Before, the new clock counted from the write,
  so firmware ran up to a cycle of each clock early, and a peripheral counted
  the old clock's last edge late.

## 0.1.0

The first release, with the MSP430 core, the MSP430G2553 and the MSP430FR2433.
