//! The ADC of the LPC55S69 against the user manual, UM11126 rev 2.8 chapter 38.

use microsim_core::FindingKind;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive;
use microsim_core::units::Voltage;

use crate::bench::{ANACTRL, Bench, PMC, SYSCON, config};
use crate::dma::{FROM, WORDS};

const PRESETCTRLSET0: u32 = SYSCON + 0x120;
const PRESETCTRLCLR0: u32 = SYSCON + 0x140;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLSET1: u32 = SYSCON + 0x224;
const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const CTIMERCLKSEL0: u32 = SYSCON + 0x26C;
const ADCCLKSEL: u32 = SYSCON + 0x2A4;
const ADCCLKDIV: u32 = SYSCON + 0x394;
const PDRUNCFGSET0: u32 = PMC + 0xC0;
const PDRUNCFGCLR0: u32 = PMC + 0xC8;
const AUX_BIAS: u32 = ANACTRL + 0xB4;
const IOCON: u32 = 0x4000_1000;
const ADC_BIT: u32 = 1 << 27;
const PDEN_AUXBIAS: u32 = 1 << 19;
const HALT: u32 = 1 << 30;

const ADC: u32 = 0x400A_0000;
const CTRL: u32 = ADC + 0x10;
const STAT: u32 = ADC + 0x14;
const IE: u32 = ADC + 0x18;
const DE: u32 = ADC + 0x1C;
const CFG: u32 = ADC + 0x20;
const PAUSE: u32 = ADC + 0x24;
const SWTRIG: u32 = ADC + 0x34;
const TSTAT: u32 = ADC + 0x38;
const OFSTRIM: u32 = ADC + 0x40;
const GCC0: u32 = ADC + 0xF0;
const GCC1: u32 = ADC + 0xF4;
const GCR0: u32 = ADC + 0xF8;
const GCR1: u32 = ADC + 0xFC;
const CAL_GAR0: u32 = ADC + 0x400;
const CAL_GBR0: u32 = ADC + 0x500;
const fn tctrl(trigger: u32) -> u32 {
    ADC + 0xA0 + 4 * trigger
}
const fn fctrl(fifo: u32) -> u32 {
    ADC + 0xE0 + 4 * fifo
}
const fn resfifo(fifo: u32) -> u32 {
    ADC + 0x300 + 4 * fifo
}
const fn cmdl(command: u32) -> u32 {
    ADC + 0x100 + 8 * (command - 1)
}
const fn cmdh(command: u32) -> u32 {
    cmdl(command) + 4
}
const fn cv(command: u32) -> u32 {
    ADC + 0x200 + 4 * (command - 1)
}

/// CTRL (table 716).
const ADCEN: u32 = 1;
const RST: u32 = 1 << 1;
const CAL_REQ: u32 = 1 << 3;
const CALOFS: u32 = 1 << 4;
const RSTFIFO0: u32 = 1 << 8;
const RSTFIFO1: u32 = 1 << 9;
/// STAT (table 717).
const RDY0: u32 = 1;
const FOF0: u32 = 1 << 1;
const RDY1: u32 = 1 << 2;
const TEXC_INT: u32 = 1 << 8;
const TCOMP_INT: u32 = 1 << 9;
const CAL_RDY: u32 = 1 << 10;
const ADC_ACTIVE: u32 = 1 << 11;
/// CFG (table 720).
const VREFP: u32 = 2 << 6;
const TRES: u32 = 1 << 8;
const HPT_EXDI: u32 = 1 << 10;
const PWREN: u32 = 1 << 28;
const fn pudly(delay: u32) -> u32 {
    delay << 16
}
/// VREFP, and 8 clocks for the analog circuits to start, which take 5 us.
const CONFIG: u32 = VREFP | pudly(2);
const PAUSEEN: u32 = 1 << 31;
/// TCTRLn (table 725).
const HTEN: u32 = 1;
const RSYNC: u32 = 1 << 15;
const TO_FIFO1: u32 = 1 << 1;
const B_TO_FIFO1: u32 = 1 << 2;
const fn priority(priority: u32) -> u32 {
    priority << 8
}
const fn command(command: u32) -> u32 {
    command << 24
}
/// GCRn (table 728).
const RDY: u32 = 1 << 24;
/// CMDLn (table 729).
const B: u32 = 1 << 5;
const DIFFERENTIAL: u32 = 2 << 5;
const BOTH: u32 = 3 << 5;
const HIGH: u32 = 1 << 7;
const VDDA: u32 = 12;
const BANDGAP: u32 = 13;
/// CMDHn (table 730).
const STORE_ON_TRUE: u32 = 2;
const REPEAT_UNTIL_TRUE: u32 = 3;
const WAIT_TRIG: u32 = 1 << 2;
const LWI: u32 = 1 << 7;
const fn sts(power: u32) -> u32 {
    power << 8
}
const fn averages(power: u32) -> u32 {
    power << 12
}
const fn loops(count: u32) -> u32 {
    count << 16
}
const fn next(command: u32) -> u32 {
    command << 24
}
/// RESFIFOn (table 733).
const VALID: u32 = 1 << 31;

/// The clock of [`adc`] is 1.5 MHz, a tenth of which the tests wait at least.
const CLOCK_PS: u64 = 666_667;
const ASW: u32 = 1 << 10;
const DIGIMODE: u32 = 1 << 8;

/// The supply of the chip in volts, which is the reference.
const SUPPLY: f64 = 3.6;

/// What has a pin at this part of the reference.
fn at(part: f64) -> Drive {
    Drive::Voltage(Voltage::from_uv((SUPPLY * part * 1e6).round() as i64))
}

/// The code of the bandgap, 1 V.
fn bandgap() -> u32 {
    (65_536.0 / SUPPLY).round() as u32
}

fn clocks(count: u64) -> Time {
    Time::from_ps(count * CLOCK_PS)
}

/// The clocks of a conversion with an STS of 0.
const CONVERSION: u64 = 16;

/// Give the ADC of `b` its clock, the main clock of 12 MHz by 8, and its
/// reference.
fn powered(mut b: Bench) -> Bench {
    b.write(AHBCLKCTRLSET0, ADC_BIT | 1 << 13);
    b.write(AHBCLKCTRLSET2, 1 << 27);
    b.write(PDRUNCFGCLR0, PDEN_AUXBIAS);
    b.write(AUX_BIAS, 0x0007_03A2);
    b.write(ADCCLKSEL, 0);
    b.write(ADCCLKDIV, 7);
    b.wait(clocks(4)).unwrap();
    b
}

/// Have the ADC on with `cfg` and the gains that calibrate it.
fn enable(b: &mut Bench, cfg: u32) {
    b.write(CFG, cfg);
    for gain in [GCR0, GCR1] {
        b.write(gain, RDY | 24);
    }
    b.write(CTRL, ADCEN);
    b.wait(clocks(5)).unwrap();
}

fn adc_with(cfg: u32) -> Bench {
    let mut b = powered(Bench::new());
    enable(&mut b, cfg);
    b
}

fn adc() -> Bench {
    adc_with(CONFIG)
}

impl Bench {
    /// Have the software trigger 0 run the command 1, which is these registers.
    fn command_set(&mut self, low: u32, high: u32) {
        self.write(cmdl(1), low);
        self.write(cmdh(1), high);
        self.write(tctrl(0), command(1));
    }

    fn results(&mut self, fifo: u32) -> u32 {
        self.read(fctrl(fifo)) & 0x1F
    }

    /// Run until the FIFO 0 has `count` results, and return the time.
    fn results_wait(&mut self, count: u32) -> Time {
        for _ in 0..200_000 {
            if self.results(0) >= count {
                return self.0.now();
            }
            self.wait(Time::from_ns(100)).unwrap();
        }
        panic!("no result {count}");
    }

    /// Trigger what `triggers` says and take the result of FIFO 0.
    fn convert(&mut self, triggers: u32) -> u32 {
        self.write(SWTRIG, triggers);
        self.results_wait(1);
        self.read(resfifo(0))
    }

    /// The code of `channel`, which a command with `low` and `high` converts.
    fn code(&mut self, low: u32, high: u32) -> u32 {
        self.command_set(low, high);
        let code = self.convert(1) & 0xFFFF;
        self.wait(clocks(2)).unwrap();
        code
    }

    /// Connect the pin PIO`port`_`pin` to the ADC, and have it at `part` of the
    /// reference.
    fn analog_drive(&mut self, port: u32, pin: u32, part: f64) {
        self.write(IOCON + 4 * (32 * port + pin), ASW);
        let driver = self.driver_add(&format!("PIO{port}_{pin}"));
        self.drive(driver, at(part));
    }

    fn kinds(&self) -> Vec<FindingKind> {
        self.findings().iter().map(|finding| finding.0).collect()
    }
}

/// Whether something took these clocks, as its start and end are not seen at
/// the edges.
fn assert_took(start: Time, end: Time, expected: u64) {
    let taken = clocks_between(start, end);
    assert!((expected - 1..=expected).contains(&taken), "{taken} for {expected}");
}

/// How many clocks lie between `from` and `to`.
fn clocks_between(from: Time, to: Time) -> u64 {
    ((to - from).as_ps() + CLOCK_PS / 2) / CLOCK_PS
}

/// Table 713. Table 720 has a REFSEL of 2 after reset, where table 713 has
/// 0x0080_0000 for CFG.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = powered(Bench::new());
    let registers = [ADC, ADC + 4, CTRL, STAT, IE, DE, CFG, PAUSE, TSTAT, OFSTRIM, GCC0, GCR1];
    let values = registers.map(|register| b.read(register));
    let expected = [0x0200_2C0B, 0x0F04_1010, 0, 0, 0, 0, 0x0080_0000, 0, 0, 0, 0, 0];
    assert_eq!(values, expected);
    for register in [tctrl(15), fctrl(1), cmdl(15), cmdh(15), cv(4), resfifo(1), CAL_GAR0] {
        assert_eq!(b.read(register), 0);
    }
}

/// Section 38.6.27: the result with the trigger, the command and VALID. An
/// empty FIFO has VALID at 0.
#[test]
fn a_software_trigger_converts_a_pin() {
    let mut b = adc();
    b.analog_drive(0, 23, 0.25);
    b.command_set(HIGH, 0);
    b.write(tctrl(3), command(1));
    assert_eq!(b.convert(1 << 3), VALID | 1 << 24 | 3 << 16 | 0x4000);
    assert_eq!(b.read(resfifo(0)) & VALID, 0);
    assert_eq!(b.findings(), []);
}

/// Table 710.
#[test]
fn every_channel_has_its_pins() {
    let pins = [[23, 16], [10, 11], [15, 12], [31, 32], [40, 41]];
    let mut b = adc();
    for (channel, sides) in pins.into_iter().enumerate() {
        for (side, pin) in sides.into_iter().enumerate() {
            let part = (2 * channel + side + 1) as f64 / 16.0;
            b.analog_drive(pin / 32, pin % 32, part);
        }
    }
    for channel in 0..5 {
        for side in 0..2 {
            let code = b.code(channel | (side * B) | HIGH, 0);
            assert_eq!(code, 0x1000 * (2 * channel + side + 1), "{channel} {side}");
        }
    }
    assert_eq!(b.findings(), []);
}

/// Table 712.
#[test]
fn the_channels_inside_the_chip_are_vdda_and_the_bandgap() {
    let mut b = adc();
    assert_eq!(b.code(VDDA | HIGH, 0), 0xFFFF);
    assert_eq!(b.code(BANDGAP | HIGH, 0), bandgap());
}

/// Table 732: the format of a result, by CTYPE and MODE.
#[test]
fn results_have_the_format_of_their_mode() {
    let mut b = adc();
    b.analog_drive(0, 23, 0.25);
    b.analog_drive(0, 16, 0.5);
    assert_eq!(b.code(0, 0), 0x400 << 3);
    assert_eq!(b.code(B, 0), 0x800 << 3);
    assert_eq!(b.code(VDDA, 0), 0x7FF8);
    // The difference is a quarter of the reference below 0.
    assert_eq!(b.code(DIFFERENTIAL | HIGH, 0), 0xE000);
    assert_eq!(b.code(DIFFERENTIAL, 0), 0xE000);
}

/// Table 729: with CTYPE at 3 both sides are converted, and table 725 has a
/// FIFO for each.
#[test]
fn both_sides_can_be_converted_at_once() {
    let mut b = adc();
    b.analog_drive(0, 23, 0.25);
    b.analog_drive(0, 16, 0.5);
    b.command_set(BOTH | HIGH, 0);
    b.convert(1);
    assert_eq!(b.read(resfifo(0)) & 0xFFFF, 0x8000);
    b.write(tctrl(0), command(1) | B_TO_FIFO1);
    assert_eq!(b.convert(1) & 0xFFFF, 0x4000);
    assert_eq!(b.read(resfifo(1)) & 0xFFFF, 0x8000);
    b.write(tctrl(0), command(1) | TO_FIFO1);
    b.write(SWTRIG, 1);
    b.results_wait(1);
    assert_eq!([b.read(resfifo(0)), b.read(resfifo(1))].map(|r| r & 0xFFFF), [0x8000, 0x4000]);
}

/// Table 337: on revision 0A the switches of eight pins are closed with ASW at
/// 0.
#[test]
fn revision_0a_has_inverted_analog_switches() {
    for (revision, closed) in [("0A", 0), ("1B", ASW)] {
        let mut b = powered(Bench::with(config().revision(revision).unwrap()));
        enable(&mut b, CONFIG);
        b.0.sim.allow(FindingKind::InputDisabled);
        b.analog_drive(0, 15, 0.5);
        b.analog_drive(0, 23, 0.5);
        b.write(IOCON + 4 * 15, closed);
        assert_eq!([b.code(2 | HIGH, 0), b.code(HIGH, 0)], [0x8000; 2]);
        assert_eq!(b.findings(), []);
        b.write(IOCON + 4 * 15, closed ^ ASW);
        assert_eq!(b.code(2 | HIGH, 0), 0);
        assert_eq!(b.kinds(), [FindingKind::InputDisabled]);
    }
}

/// Section 15.4.2.7 has DIGIMODE at 0 for an analog input.
#[test]
fn a_pin_that_is_not_an_analog_input_is_a_finding() {
    for iocon in [0, ASW | DIGIMODE] {
        let mut b = adc();
        b.0.sim.allow(FindingKind::InputDisabled);
        b.analog_drive(0, 23, 0.5);
        b.write(IOCON + 4 * 23, iocon);
        assert_eq!(b.code(HIGH, 0), 0);
        assert_eq!(b.findings(), [(FindingKind::InputDisabled, "ADC0")]);
    }
}

#[test]
fn a_floating_input_is_a_finding() {
    let mut b = adc();
    b.0.sim.allow(FindingKind::FloatingInput);
    b.write(IOCON + 4 * 23, ASW);
    assert_eq!(b.code(HIGH, 0), 0);
    assert_eq!(b.findings(), [(FindingKind::FloatingInput, "ADC0")]);
}

/// Table 730: STS adds 2^STS clocks to the 3.5 of a sample. By the data sheet,
/// LPC55S6x rev 2.5 table 42 note 4, an STS of 3 gives 1 Msample/s at 24 MHz.
#[test]
fn a_conversion_takes_24_clocks_with_an_sts_of_3() {
    for (power, expected) in [(0, 16), (1, 18), (3, 24), (7, 144)] {
        let mut b = adc();
        b.command_set(BANDGAP, sts(power) | loops(2));
        b.write(SWTRIG, 1);
        let first = b.results_wait(1);
        let second = b.results_wait(2);
        assert_eq!(clocks_between(first, second), expected, "STS {power}");
    }
}

/// The input counts at the end of the sample.
#[test]
fn the_input_is_taken_as_the_sample_ends() {
    // The sample ends 8 clocks for the start and 4 + 128 after the trigger.
    for (change, code) in [(136, 0x8000), (144, 0x4000)] {
        let mut b = adc();
        b.write(IOCON + 4 * 23, ASW);
        let driver = b.driver_add("PIO0_23");
        b.drive(driver, at(0.25));
        b.command_set(HIGH, sts(7));
        b.write(SWTRIG, 1);
        let time = b.0.now() + clocks(change);
        b.drive_at(driver, vec![(time, at(0.5))]);
        b.results_wait(1);
        assert_eq!(b.read(resfifo(0)) & 0xFFFF, code, "{change}");
    }
}

/// Table 720: PUDLY times 4 clocks before the first conversion, and with PWREN
/// not again. The converter needs 5 us, 7.5 clocks here, by the data sheet's
/// table 42.
#[test]
fn the_analog_circuits_start_before_the_first_conversion() {
    for (cfg, second) in [(0, 80 + CONVERSION), (PWREN, CONVERSION)] {
        let mut b = adc_with(VREFP | pudly(20) | cfg);
        b.wait(clocks(100)).unwrap();
        b.command_set(BANDGAP, 0);
        for _ in 0..2 {
            let start = b.0.now();
            b.write(SWTRIG, 1);
            let end = b.results_wait(1);
            assert_took(start, end, second);
            b.read(resfifo(0));
            b.wait(clocks(3)).unwrap();
        }
    }
}

#[test]
fn a_power_up_delay_that_is_too_short_is_a_finding() {
    let mut b = adc_with(VREFP | pudly(1));
    b.0.sim.allow(FindingKind::SetupTime);
    b.code(BANDGAP, 0);
    assert_eq!(b.kinds(), [FindingKind::SetupTime]);
}

/// Table 725: TDLY, and `fsl_lpadc.h`: "the trigger event starts the
/// conversion after 2^TDLY clocks".
#[test]
fn a_trigger_can_be_delayed() {
    let mut b = adc();
    b.write(cmdl(1), BANDGAP);
    b.write(tctrl(0), command(1) | 6 << 16);
    let start = b.0.now();
    b.write(SWTRIG, 1);
    assert_took(start, b.results_wait(1), 8 + 64 + CONVERSION);
}

/// Table 730: AVGS averages 2^AVGS conversions to one result.
#[test]
fn a_result_can_be_an_average() {
    let mut b = adc();
    b.write(IOCON + 4 * 23, ASW);
    let driver = b.driver_add("PIO0_23");
    b.drive(driver, at(0.25));
    b.command_set(HIGH, averages(2));
    b.write(SWTRIG, 1);
    let start = b.0.now();
    // For the last of the four.
    let time = start + clocks(8 + 3 * CONVERSION);
    b.drive_at(driver, vec![(time, at(0.5))]);
    assert_took(start, b.results_wait(1), 8 + 64);
    assert_eq!(b.read(resfifo(0)) & 0xFFFF, 0x5000);
}

/// Table 732: the lowest three bits are 0 in standard resolution.
#[test]
fn an_average_in_standard_resolution_is_rounded_down() {
    let mut b = adc();
    b.write(IOCON + 4 * 23, ASW);
    let driver = b.driver_add("PIO0_23");
    b.drive(driver, at(0.25));
    b.command_set(0, averages(1));
    b.write(SWTRIG, 1);
    let time = b.0.now() + clocks(8 + CONVERSION);
    b.drive_at(driver, vec![(time, at(0.25 + 1.0 / 4096.0))]);
    b.results_wait(1);
    assert_eq!(b.read(resfifo(0)) & 0xFFFF, 0x400 << 3);
}

/// Table 730: LOOP repeats a command, LWI goes on by a channel each time, and
/// NEXT names the command after it. LOOPCNT and CMDSRC tell which one a result
/// is of.
#[test]
fn a_sequence_has_loops_and_commands() {
    let mut b = adc();
    b.analog_drive(0, 23, 0.25);
    b.analog_drive(0, 10, 0.5);
    b.write(cmdl(5), BANDGAP | HIGH);
    b.command_set(HIGH, loops(1) | LWI | next(5));
    b.write(SWTRIG, 1);
    b.results_wait(3);
    let results = [0; 3].map(|_| b.read(resfifo(0)));
    let expected = [1 << 24 | 0x4000, 1 << 24 | 1 << 20 | 0x8000, 5 << 24 | bandgap()];
    assert_eq!(results, expected.map(|result| VALID | result));
    assert_eq!(b.read(STAT) & ADC_ACTIVE, 0);
}

/// Table 721: PAUSEDLY times 4 clocks between two conversions.
#[test]
fn a_pause_goes_between_conversions() {
    let mut b = powered(Bench::new());
    b.write(PAUSE, PAUSEEN | 10);
    enable(&mut b, CONFIG);
    b.command_set(BANDGAP, loops(1));
    b.write(SWTRIG, 1);
    let first = b.results_wait(1);
    assert_eq!(clocks_between(first, b.results_wait(2)), CONVERSION + 40);
}

/// Table 730: with WAIT_TRIG a command waits for its trigger to come again.
#[test]
fn a_command_can_wait_for_its_trigger() {
    let mut b = adc();
    b.write(cmdl(2), BANDGAP);
    b.write(cmdh(2), WAIT_TRIG);
    b.command_set(BANDGAP, next(2));
    b.write(SWTRIG, 1);
    b.wait(clocks(100)).unwrap();
    assert_eq!(b.results(0), 1);
    assert_eq!(b.read(STAT) & (0xF << 24 | ADC_ACTIVE), 2 << 24 | ADC_ACTIVE);
    b.write(SWTRIG, 1);
    b.wait(clocks(20)).unwrap();
    assert_eq!((b.results(0), b.read(STAT) & ADC_ACTIVE), (2, 0));
}

/// One that waits is between two commands, where any TPRICTRL has a trigger
/// with a higher priority interrupt it.
#[test]
fn a_command_that_waits_can_be_interrupted() {
    let mut b = powered(Bench::counting(IE, 0));
    enable(&mut b, CONFIG | 2);
    b.write(IE, TEXC_INT);
    b.write(cmdl(2), BANDGAP);
    b.command_set(BANDGAP, WAIT_TRIG);
    b.write(tctrl(0), command(1) | priority(1));
    b.write(tctrl(1), command(2));
    b.write(SWTRIG, 1);
    b.wait(clocks(20)).unwrap();
    assert_eq!((b.results(0), b.interrupts(22)), (0, 0));
    b.write(SWTRIG, 2);
    b.wait(clocks(40)).unwrap();
    assert_eq!((b.results(0), b.read(TSTAT), b.interrupts(22)), (1, 1, 1));
}

/// Table 717: ADC_ACTIVE, TRGACT and CMDACT while a sequence runs.
#[test]
fn stat_shows_the_trigger_and_the_command() {
    let mut b = adc();
    b.write(cmdl(9), BANDGAP);
    b.write(tctrl(7), command(9));
    b.write(SWTRIG, 1 << 7);
    b.wait(clocks(12)).unwrap();
    assert_eq!(b.read(STAT) & !CAL_RDY, 9 << 24 | 7 << 16 | ADC_ACTIVE);
    b.wait(clocks(20)).unwrap();
    assert_eq!(b.read(STAT) & !CAL_RDY, RDY0);
}

/// Section 38.7.4: the one with the highest priority goes first, and by
/// `fsl_lpadc.h` the one with the lowest number of equal ones.
#[test]
fn pending_triggers_are_served_by_their_priority() {
    let mut b = adc();
    b.write(cmdl(1), BANDGAP);
    for (trigger, level) in [(1, 5), (2, 3), (3, 3), (4, 0)] {
        b.write(tctrl(trigger), command(1) | priority(level));
    }
    b.write(SWTRIG, 0x1E);
    b.results_wait(4);
    assert_eq!([0; 4].map(|_| b.read(resfifo(0)) >> 16 & 0xF), [4, 2, 3, 1]);
}

/// Table 720: TPRICTRL has a trigger of a higher priority interrupt a sequence
/// at once, after the conversion or after the command. TSTAT has the one that
/// it interrupted.
#[test]
fn a_trigger_with_a_higher_priority_interrupts_a_sequence() {
    for (control, results) in [(0, 1), (1, 2), (2, 3)] {
        let mut b = adc_with(CONFIG | control);
        b.write(cmdl(2), BANDGAP);
        b.write(cmdh(2), 0);
        b.command_set(BANDGAP, loops(1) | next(2));
        b.write(tctrl(0), command(1) | priority(2));
        b.write(tctrl(1), command(2) | priority(1));
        b.write(SWTRIG, 1);
        b.wait(clocks(16)).unwrap();
        b.write(SWTRIG, 2);
        b.wait(clocks(150)).unwrap();
        assert_eq!(b.results(0), results, "TPRICTRL {control}");
        let mut sources = Vec::new();
        for _ in 0..results {
            sources.push(b.read(resfifo(0)) >> 16 & 0xF);
        }
        assert_eq!(sources.pop(), Some(1));
        assert!(sources.iter().all(|&source| source == 0));
        assert_eq!((b.read(TSTAT), b.read(STAT) & TEXC_INT), (1, TEXC_INT));
        b.write(TSTAT, 1);
        b.write(STAT, TEXC_INT);
        assert_eq!((b.read(TSTAT), b.read(STAT) & TEXC_INT), (0, 0));
    }
}

/// An equal priority does not, and none does with HPT_EXDI (table 720).
#[test]
fn a_sequence_can_go_on_despite_another_trigger() {
    for (cfg, level) in [(0, 2), (HPT_EXDI, 1)] {
        let mut b = adc_with(CONFIG | cfg);
        b.command_set(BANDGAP, loops(1));
        b.write(cmdl(2), BANDGAP);
        b.write(tctrl(2), command(1) | priority(2));
        b.write(tctrl(1), command(2) | priority(level));
        b.write(SWTRIG, 1 << 2);
        b.wait(clocks(16)).unwrap();
        b.write(SWTRIG, 1 << 1);
        b.results_wait(3);
        assert_eq!([0; 3].map(|_| b.read(resfifo(0)) >> 16 & 0xF), [2, 2, 1]);
        assert_eq!(b.read(TSTAT), 0);
    }
}

/// ES_LPC55S6x rev 2.9 section 3.13, ADC.1.
#[test]
fn resuming_an_interrupted_sequence_is_a_fault() {
    let mut b = adc_with(CONFIG | TRES);
    b.command_set(BANDGAP, 0);
    b.write(tctrl(1), command(1) | priority(1));
    b.write(SWTRIG, 1 << 1);
    b.wait(clocks(12)).unwrap();
    b.write(SWTRIG, 1);
    let fault = b.wait(clocks(4)).unwrap_err().to_string();
    assert!(fault.contains("ADC.1"), "{fault}");
}

/// The sequence of trigger 0 that the tests of RSYNC abort, which has three
/// conversions and a priority of 2, after its first result. Trigger 1 has
/// `control`.
fn resynchronized(cfg: u32, control: u32) -> Bench {
    let mut b = adc_with(CONFIG | cfg);
    b.command_set(BANDGAP, loops(2));
    b.write(tctrl(0), command(1) | priority(2));
    b.write(tctrl(1), control);
    b.write(SWTRIG, 1);
    b.results_wait(1);
    b
}

/// Section 38.7.5.2: "If CFG\[TRES\] = 0b0 then the target sequence will be
/// aborted and the FIFO will be cleared after the RESYNC occurs." Figure 143
/// has trigger 1 do so to trigger 0, with a TCMD of 0. After it, "the ADC will
/// run the next trigger pending with the highest priority".
#[test]
fn a_trigger_with_rsync_aborts_a_sequence_and_clears_its_fifo() {
    let mut b = resynchronized(0, RSYNC | priority(1));
    b.write(SWTRIG, 1 << 1);
    b.wait(clocks(2)).unwrap();
    assert_eq!((b.results(0), b.read(STAT) & ADC_ACTIVE), (0, 0));
    b.wait(clocks(100)).unwrap();
    assert_eq!(b.results(0), 0);
    let mut b = resynchronized(0, RSYNC | priority(1));
    b.write(cmdl(2), BANDGAP);
    b.write(tctrl(2), command(2) | priority(3));
    b.write(SWTRIG, 1 << 1 | 1 << 2);
    b.wait(clocks(100)).unwrap();
    assert_eq!((b.results(0), b.read(resfifo(0)) >> 16 & 0xF), (1, 2));
}

/// Section 38.7.5.2: "The FIFO(s) cleared are based on the resync target".
#[test]
fn a_trigger_with_rsync_leaves_the_other_fifo() {
    let mut b = resynchronized(0, RSYNC | priority(1));
    b.wait(clocks(100)).unwrap();
    // FIFO 0 has three results, and the sequence is now for FIFO 1 alone.
    b.write(tctrl(0), command(1) | priority(2) | 3 << 1);
    b.write(SWTRIG, 1);
    b.wait(clocks(30)).unwrap();
    assert_eq!((b.results(0), b.results(1)), (3, 1));
    b.write(SWTRIG, 1 << 1);
    b.wait(clocks(100)).unwrap();
    assert_eq!((b.results(0), b.results(1)), (3, 0));
}

/// Section 38.7.5.2: "TCTRLn\[TPRI\] must be less than TCTRLm\[TPRI\]", the
/// target "must be equal to TCTRLn\[TCMD\]" and "must be executing commands",
/// with "at least one conversion left to begin". If not, "the trigger source n
/// will be ignored".
#[test]
fn a_trigger_with_rsync_is_ignored_without_its_target() {
    for control in [priority(2), priority(3), command(2) | priority(1)] {
        let mut b = resynchronized(0, RSYNC | control);
        b.write(SWTRIG, 1 << 1);
        b.wait(clocks(100)).unwrap();
        assert_eq!(b.results(0), 3, "{control:#x}");
    }
    // The last conversion has begun.
    let mut b = resynchronized(0, RSYNC | priority(1));
    b.results_wait(2);
    b.wait(clocks(4)).unwrap();
    b.write(SWTRIG, 1 << 1);
    b.wait(clocks(100)).unwrap();
    assert_eq!(b.results(0), 3);
    // Nothing runs, and what comes next is not affected.
    b.write(SWTRIG, 1 << 1);
    b.wait(clocks(4)).unwrap();
    b.write(SWTRIG, 1);
    b.wait(clocks(100)).unwrap();
    assert_eq!(b.results(0), 6);
}

/// Section 38.7.5.2: with TRES "the sequence will restart after the resync
/// occurs", of which ES_LPC55S6x rev 2.9 section 3.13, ADC.1, says "Trigger
/// can't restart when it is configured to do so".
#[test]
fn restarting_a_resynchronized_sequence_is_a_fault() {
    let mut b = resynchronized(TRES, RSYNC | priority(1));
    b.write(SWTRIG, 1 << 1);
    let fault = b.wait(clocks(4)).unwrap_err().to_string();
    assert!(fault.contains("ADC.1"), "{fault}");
}

/// Table 738: the outputs 4, 5 and 9 of the SCTimer are the hardware triggers 2
/// to 4.
#[test]
fn the_sctimer_can_trigger_conversions() {
    for (trigger, output) in [(2, 4), (3, 5), (4, 9)] {
        let mut b = adc();
        b.write(AHBCLKCTRLSET1, 1 << 2);
        b.write(cmdl(1), BANDGAP);
        b.write(tctrl(trigger), command(1) | HTEN);
        // Toggle the output at each match, which limits the counter, every 50
        // us.
        let registers = [
            (0x000, 1 | 1 << 7 | 1 << 17),
            (0x100, 599),
            (0x304, 1 << 12),
            (0x300, 1),
            (0x500 + 8 * output, 1),
            (0x504 + 8 * output, 1),
            (0x058, 3 << (2 * output)),
            (0x004, 0),
        ];
        for (offset, value) in registers {
            b.write(0x4008_5000 + offset, value);
        }
        b.wait(Time::from_us(380)).unwrap();
        assert_eq!(b.results(0), 4, "output {output}");
        assert_eq!(b.read(resfifo(0)) >> 16 & 0xF, trigger);
    }
}

/// Section 38.7.9 and table 740: a result outside the range from CVL to CVH, or
/// with a CVL above CVH inside it, is stored, and others are not.
#[test]
fn a_compare_stores_only_the_results_that_are_true() {
    let ranges = [
        (0x6000, 0xA000, false),
        (0xA000, 0x6000, true),
        (0xA000, 0x9000, false),
        (0x7000, 0x6000, false),
        (0x8000, 0x9000, false),
        (0x8001, 0x9000, true),
        (0x7000, 0x8000, false),
        (0x7000, 0x7FFF, true),
    ];
    for (low, high, is_stored) in ranges {
        let mut b = adc();
        b.analog_drive(0, 23, 0.5);
        b.write(cv(1), high << 16 | low);
        b.command_set(HIGH, STORE_ON_TRUE);
        b.write(SWTRIG, 1);
        b.wait(clocks(40)).unwrap();
        assert_eq!(b.results(0), u32::from(is_stored), "{low:#X} {high:#X}");
    }
}

/// Table 740 compares differential results with a sign.
#[test]
fn a_compare_of_a_difference_has_a_sign() {
    for (low, high, is_stored) in [(0xF000, 0x1000, true), (0xC000, 0x1000, false)] {
        let mut b = adc();
        b.analog_drive(0, 23, 0.25);
        b.analog_drive(0, 16, 0.5);
        b.write(cv(1), high << 16 | low);
        b.command_set(DIFFERENTIAL | HIGH, STORE_ON_TRUE);
        b.write(SWTRIG, 1);
        b.wait(clocks(40)).unwrap();
        assert_eq!(b.results(0), u32::from(is_stored), "{low:#X}");
    }
}

/// Section 38.7.9: a CMPEN of 3 repeats the channel until it is true, with 5
/// clocks for the comparison.
#[test]
fn a_compare_can_repeat_until_it_is_true() {
    let mut b = adc();
    b.write(IOCON + 4 * 23, ASW);
    let driver = b.driver_add("PIO0_23");
    b.drive(driver, at(0.25));
    b.write(cv(1), 0x6000_0000);
    b.command_set(HIGH, REPEAT_UNTIL_TRUE);
    let start = b.0.now();
    b.write(SWTRIG, 1);
    // The second sample ends 8 + 21 + 4 clocks on.
    b.drive_at(driver, vec![(start + clocks(40), at(0.5))]);
    assert_took(start, b.results_wait(1), 8 + 3 * 21);
    assert_eq!(b.read(resfifo(0)), VALID | 1 << 24 | 0x8000);
}

/// Table 717: RDYn is set with more results than FWMARK, and requests the
/// interrupt with FWMIEn.
#[test]
fn a_fifo_requests_an_interrupt_above_its_watermark() {
    let mut b = powered(Bench::counting(IE, 0));
    enable(&mut b, CONFIG);
    b.write(fctrl(1), 2 << 16);
    b.write(IE, 1 << 2);
    b.command_set(BANDGAP, 0);
    b.write(tctrl(0), command(1) | TO_FIFO1);
    for (count, is_ready) in [(1, false), (2, false), (3, true)] {
        b.write(SWTRIG, 1);
        b.wait(clocks(40)).unwrap();
        assert_eq!(b.read(fctrl(1)), 2 << 16 | count);
        assert_eq!(b.read(STAT) & (RDY0 | RDY1), if is_ready { RDY1 } else { 0 });
        assert_eq!(b.interrupts(22), u32::from(is_ready));
    }
    b.read(resfifo(1));
    assert_eq!(b.read(STAT) & RDY1, 0);
}

/// Table 718: TCOMP_IE has a bit for each trigger, and TSTAT has which one is
/// complete.
#[test]
fn a_complete_trigger_requests_an_interrupt() {
    let mut b = powered(Bench::counting(STAT, TCOMP_INT));
    enable(&mut b, CONFIG);
    b.write(IE, 1 << (16 + 5));
    b.command_set(BANDGAP, 0);
    b.write(tctrl(5), command(1));
    for (trigger, count) in [(0, 0), (5, 1)] {
        b.write(SWTRIG, 1 << trigger);
        b.wait(clocks(40)).unwrap();
        assert_eq!(b.interrupts(22), count);
        assert_eq!(b.read(TSTAT), count << (16 + 5));
    }
}

/// Table 717: FOFn is set as a result finds its FIFO full, and "no new triggers
/// are detected until the overflow flag is cleared".
#[test]
fn an_overflow_ends_the_sequence_and_holds_the_triggers_off() {
    let mut b = powered(Bench::counting(IE, 0));
    enable(&mut b, CONFIG);
    b.write(IE, 1 << 1);
    b.write(cmdl(2), BANDGAP);
    b.write(cmdh(2), loops(15));
    b.command_set(BANDGAP, loops(15) | next(2));
    b.write(tctrl(1), command(1) | priority(1));
    b.write(SWTRIG, 3);
    b.wait(clocks(8 + 16 * CONVERSION + 8)).unwrap();
    assert_eq!((b.results(0), b.read(STAT) & FOF0), (16, 0));
    b.wait(clocks(CONVERSION)).unwrap();
    assert_eq!(b.read(STAT) & (FOF0 | ADC_ACTIVE), FOF0);
    assert_eq!((b.results(0), b.interrupts(22)), (16, 1));
    b.write(CTRL, ADCEN | RSTFIFO0);
    b.write(SWTRIG, 1);
    b.wait(clocks(40)).unwrap();
    assert_eq!((b.results(0), b.read(CTRL)), (0, ADCEN));
    b.write(STAT, FOF0);
    b.command_set(BANDGAP, 0);
    b.convert(1);
}

/// Section 38.6.6: a FIFO above its watermark requests a transfer of DMA0,
/// whose channels 21 and 22 are the ADC's (table 415).
#[test]
fn the_fifos_request_transfers_of_the_dma() {
    for (fifo, channel) in [(0, 21), (1, 22)] {
        let mut b = adc();
        b.dma_on();
        b.write(fctrl(fifo), 2 << 16);
        b.write(DE, 1 << fifo);
        b.requests_serve(channel, [resfifo(fifo), FROM], WORDS, 4);
        b.command_set(BANDGAP | HIGH, loops(3));
        b.write(tctrl(0), command(1) | (fifo * TO_FIFO1));
        b.write(SWTRIG, 1);
        b.wait(clocks(8 + 2 * CONVERSION + 8)).unwrap();
        assert_eq!(b.transfers_left(channel), 4);
        b.wait(clocks(2 * CONVERSION)).unwrap();
        assert_eq!((b.transfers_left(channel), b.results(fifo)), (2, 2));
        assert_eq!(b.read(FROM) & 0xFFFF, bandgap());
        assert_eq!(b.findings(), []);
    }
}

/// "The ADC FIFO watermark level must be set to a minimum value of 2" (section
/// 38.6.6).
#[test]
fn a_dma_with_a_low_watermark_is_a_finding() {
    let mut b = adc();
    b.0.sim.allow(FindingKind::Overrun);
    b.write(DE, 1);
    b.write(fctrl(0), 1 << 16);
    b.command_set(BANDGAP, loops(1));
    b.write(SWTRIG, 1);
    b.results_wait(2);
    assert_eq!(b.kinds(), [FindingKind::Overrun]);
}

/// Table 738: the pin interrupts 0 and 1 are the hardware triggers 0 and 1.
#[test]
fn a_pin_interrupt_can_trigger_a_conversion() {
    let mut b = adc();
    b.write(AHBCLKCTRLSET0, 1 << 11 | 1 << 18);
    b.write(IOCON + 4 * 5, DIGIMODE);
    let driver = b.driver_add("PIO0_5");
    b.drive(driver, Drive::Low);
    // PINTSEL1 selects PIO0_5, whose rising edges PINT detects.
    b.write(0x4000_60C4, 5);
    b.write(0x4000_4008, 1 << 1);
    b.command_set(BANDGAP, 0);
    b.wait(clocks(10)).unwrap();
    for (control, count) in [(0, 0), (HTEN, 1)] {
        b.write(tctrl(1), command(1) | control);
        b.drive(driver, Drive::High);
        b.wait(clocks(40)).unwrap();
        b.drive(driver, Drive::Low);
        b.wait(clocks(4)).unwrap();
        assert_eq!(b.results(0), count);
        // The interrupt is cleared for the next edge.
        b.write(0x4000_4024, 1 << 1);
        b.wait(clocks(4)).unwrap();
    }
    assert_eq!(b.read(resfifo(0)) >> 16 & 0xF, 1);
}

/// Table 738: the match output 3 of CTIMER0 to 4 is the hardware trigger 5 to
/// 9.
#[test]
fn the_timers_can_trigger_conversions() {
    let timers = [0x4000_8000, 0x4000_9000, 0x4002_8000, 0x4002_9000, 0x4002_A000];
    for (n, timer) in (0..).zip(timers) {
        let mut b = adc();
        b.write(AHBCLKCTRLSET1, 1 << 26 | 1 << 27);
        b.write(AHBCLKCTRLSET2, 1 << 21 | 1 << 22);
        b.write(AHBCLKCTRLSET1, 1 << 22);
        b.write(CTIMERCLKSEL0 + 4 * n, 0);
        b.write(cmdl(1), BANDGAP);
        b.write(tctrl(5 + n), command(1) | HTEN);
        // Toggle MAT3 at each match, which resets the timer, every 50 us.
        for (offset, value) in [(0x24, 599), (0x14, 1 << 10), (0x3C, 3 << 10), (0x04, 1)] {
            b.write(timer + offset, value);
        }
        b.wait(Time::from_us(380)).unwrap();
        assert_eq!(b.results(0), 4, "CTIMER{n}");
        assert_eq!(b.read(resfifo(0)) >> 16 & 0xF, 5 + n);
    }
}

/// Table 725: a TCMD of 0 has the trigger ignored.
#[test]
fn a_trigger_without_a_command_is_ignored() {
    let mut b = adc();
    b.write(SWTRIG, 0xFFFF);
    b.wait(clocks(40)).unwrap();
    assert_eq!(b.read(STAT), CAL_RDY);
}

/// Table 722: "Writes to SWTRIG register are ignored while CTRL[ADCEN] is
/// clear", and section 38.6.9 has 3 clocks after ADCEN for the first.
#[test]
fn a_software_trigger_needs_the_adc_to_be_enabled() {
    let mut b = adc();
    b.command_set(BANDGAP, 0);
    b.write(CTRL, 0);
    b.write(SWTRIG, 1);
    b.write(CTRL, ADCEN);
    let refused = b.refusal(SWTRIG, 1);
    assert!(refused.contains("within 3 of its clocks"), "{refused}");
    b.wait(clocks(4)).unwrap();
    assert_eq!(b.read(STAT) & ADC_ACTIVE, 0);
    b.convert(1);
}

#[test]
fn disabling_the_adc_ends_a_sequence() {
    let mut b = adc();
    b.command_set(BANDGAP, loops(1));
    b.write(tctrl(1), command(1));
    b.write(SWTRIG, 3);
    b.results_wait(1);
    b.write(CTRL, 0);
    b.wait(clocks(4)).unwrap();
    b.write(CTRL, ADCEN);
    b.wait(clocks(60)).unwrap();
    assert_eq!((b.results(0), b.read(STAT) & ADC_ACTIVE), (1, 0));
    assert_eq!(b.read(cmdl(1)), BANDGAP);
}

/// Table 716: RSTFIFOn. RST resets the registers, all but CTRL as
/// `fsl_lpadc.c` has it.
#[test]
fn the_resets_of_ctrl_clear_the_fifos_and_the_registers() {
    let mut b = adc();
    b.command_set(BANDGAP, loops(1));
    b.write(SWTRIG, 1);
    b.results_wait(2);
    b.write(CTRL, ADCEN | RSTFIFO1);
    assert_eq!(b.results(0), 2);
    b.write(CTRL, ADCEN | RSTFIFO0);
    assert_eq!((b.results(0), b.read(CTRL)), (0, ADCEN));
    b.write(CTRL, RST);
    b.write(CTRL, 0);
    let registers = [cmdl(1), cmdh(1), tctrl(0), CFG, GCR0, STAT];
    assert_eq!(registers.map(|register| b.read(register)), [0, 0, 0, 0x0080_0000, 0, 0]);
}

#[test]
fn a_peripheral_reset_resets_the_adc() {
    let mut b = adc();
    b.command_set(BANDGAP, loops(5));
    b.write(SWTRIG, 1);
    b.results_wait(1);
    b.write(PRESETCTRLSET0, ADC_BIT);
    b.write(PRESETCTRLCLR0, ADC_BIT);
    b.wait(clocks(60)).unwrap();
    assert_eq!([CTRL, STAT, fctrl(0), cmdl(1)].map(|register| b.read(register)), [0; 4]);
}

/// Table 720: "Writes to CFG while ADCEN is set are ignored".
#[test]
fn cfg_keeps_its_value_while_the_adc_is_enabled() {
    let mut b = adc();
    b.write(CFG, 0);
    assert_eq!(b.read(CFG), CONFIG);
    b.write(CTRL, 0);
    b.write(CFG, VREFP);
    assert_eq!(b.read(CFG), VREFP);
}

/// Section 38.7.5, as `LPADC_DoAutoCalibration` of `fsl_lpadc.c` does it: the
/// gain is 131072 / (131072 - GAIN_CAL). The data sheet's table 42 has 24 LSB
/// for the error of the full scale before.
#[test]
fn a_calibration_corrects_the_gain() {
    let mut b = powered(Bench::new());
    b.0.sim.allow(FindingKind::SetupTime);
    b.write(CFG, CONFIG);
    b.write(CTRL, ADCEN);
    b.wait(clocks(5)).unwrap();
    b.analog_drive(0, 23, 0.75);
    assert_eq!(b.code(HIGH, 0), 0xC000 - 18);
    assert_eq!(b.kinds(), [FindingKind::SetupTime]);
    b.write(CTRL, ADCEN | CAL_REQ);
    b.wait(clocks(2)).unwrap();
    assert_eq!((b.read(CTRL), b.read(GCC0), b.read(STAT)), (ADCEN, 0, ADC_ACTIVE));
    while b.read(GCC0) & RDY == 0 || b.read(GCC1) & RDY == 0 {
        b.wait(clocks(10)).unwrap();
    }
    for (measured, gain) in [(GCC0, GCR0), (GCC1, GCR1)] {
        assert_eq!(b.read(STAT) & CAL_RDY, 0);
        let measured = f64::from(b.read(measured) & 0xFFFF);
        let value = (131_072.0 / (131_072.0 - measured) * 65_536.0) as u32;
        b.write(gain, value);
        b.write(gain, value | RDY);
    }
    assert_eq!(b.read(STAT) & CAL_RDY, CAL_RDY);
    b.wait(clocks(2)).unwrap();
    assert_eq!(b.code(HIGH, 0), 0xC000);
    assert_eq!(b.kinds().len(), 1);
}

/// Table 716: CAL_AVGS averages 2 to its power of conversions, here for each of
/// the 33 codes.
#[test]
fn the_averages_make_a_calibration_longer() {
    let taken = [0, 3].map(|power| {
        let mut b = adc();
        b.write(CTRL, ADCEN | CAL_REQ | power << 16);
        let start = b.0.now();
        while b.read(GCC0) == 0 {
            b.wait(clocks(4)).unwrap();
        }
        assert_eq!((b.read(GCR0), b.read(STAT) & CAL_RDY), (24, 0));
        clocks_between(start, b.0.now())
    });
    assert!(taken[0].abs_diff(33 * 16) < 8 && taken[1].abs_diff(33 * 128) < 8, "{taken:?}");
}

/// Section 38.7.5.3: CALOFS sets CAL_RDY and is cleared, and OFSTRIM has the
/// result.
#[test]
fn an_offset_calibration_sets_the_trim() {
    let mut b = adc();
    b.write(OFSTRIM, 0x001F_0011);
    assert_eq!(b.read(OFSTRIM), 0x001F_0011);
    b.write(CTRL, ADCEN | CALOFS);
    assert_eq!(b.read(CTRL) & CALOFS, CALOFS);
    // The ADC clears it, and not the program.
    b.write(CTRL, ADCEN);
    assert_eq!(b.read(CTRL) & CALOFS, CALOFS);
    b.wait(clocks(20)).unwrap();
    assert_eq!((b.read(CTRL), b.read(OFSTRIM)), (ADCEN, 0));
    assert_eq!(b.read(STAT), CAL_RDY);
    b.write(STAT, !0);
    assert_eq!(b.read(STAT), CAL_RDY);
}

/// GCRn end a calibration only once GCCn have what it measured.
#[test]
fn an_early_gain_does_not_end_a_calibration() {
    let mut b = adc();
    b.write(CTRL, ADCEN | CAL_REQ);
    b.wait(clocks(20)).unwrap();
    b.write(GCR0, RDY | 24);
    b.write(GCR1, RDY | 24);
    assert_eq!(b.read(STAT), ADC_ACTIVE);
    b.wait(clocks(34 * CONVERSION)).unwrap();
    assert_eq!(b.read(STAT), CAL_RDY);
    // Without ADCEN it waits to begin.
    b.write(CTRL, 0);
    b.write(CTRL, CAL_REQ);
    b.write(GCR0, RDY | 24);
    b.write(GCR1, RDY | 24);
    assert_eq!(b.read(STAT), 0);
}

/// ES_LPC55S6x rev 2.9 section 3.14, ADC.2: on revision 0A CALOFS is only
/// cleared if a register of the ADC is accessed.
#[test]
fn an_offset_calibration_of_revision_0a_needs_accesses() {
    let calibrating = |revision| {
        let mut b = powered(Bench::with(config().revision(revision).unwrap()));
        enable(&mut b, CONFIG);
        b.write(CTRL, ADCEN | CALOFS | 7 << 16);
        b
    };
    // Each of them takes 16 * 128 clocks.
    let mut b = calibrating("0A");
    b.0.sim.allow(FindingKind::Erratum);
    b.wait(clocks(5000)).unwrap();
    assert_eq!(b.read(CTRL) & CALOFS, CALOFS);
    assert_eq!(b.kinds(), [FindingKind::Erratum; 2]);
    let mut b = calibrating("0A");
    for _ in 0..60 {
        b.wait(clocks(40)).unwrap();
        b.read(STAT);
    }
    assert_eq!((b.read(CTRL) & CALOFS, b.kinds()), (0, vec![]));
    let mut b = calibrating("1B");
    b.wait(clocks(5000)).unwrap();
    assert_eq!((b.read(CTRL) & CALOFS, b.kinds()), (0, vec![]));
}

/// Table 741: the widths of the calibration's codes, which "can only be
/// accessed" with ADCEN at 0. `LPADC_SetCalibrationValue` puts old ones back.
#[test]
fn an_old_calibration_can_be_put_back() {
    let mut b = powered(Bench::new());
    for (register, value) in [(CAL_GAR0, 0x7FF), (CAL_GBR0 + 4 * 16, 0xFFFF)] {
        b.write(register, value);
        assert_eq!(b.read(register), value);
    }
    assert!(b.refusal(CAL_GAR0, 0x800).contains("a reserved bit"));
    b.write(GCR0, RDY | 1 << 16 | 24);
    assert_eq!(b.read(STAT) & CAL_RDY, 0);
    b.write(GCR1, RDY | 1 << 16 | 24);
    assert_eq!(b.read(STAT) & CAL_RDY, CAL_RDY);
    b.write(CTRL, ADCEN);
    assert!(b.refusal(CAL_GAR0, 0).contains("while it is enabled"));
}

/// Table 737: a clock of at most 24 MHz.
#[test]
fn a_clock_above_24_mhz_is_a_finding() {
    for (divider, delay, findings) in [(2, 40, vec![FindingKind::SpeedGrade]), (3, 30, vec![])] {
        let mut b = powered(Bench::new());
        b.0.sim.allow(FindingKind::SpeedGrade);
        // The FRO of 96 MHz (ENA_96MHZCLK).
        let control = b.read(ANACTRL + 0x10);
        b.write(ANACTRL + 0x10, control | 1 << 30);
        b.write(ADCCLKSEL, 2);
        b.write(ADCCLKDIV, divider);
        b.wait(Time::from_us(50)).unwrap();
        // The delay is 5 us, no less.
        enable(&mut b, VREFP | pudly(delay));
        b.command_set(BANDGAP, 0);
        b.convert(1);
        assert_eq!(b.kinds(), findings);
    }
}

/// Table 106 and table 78.
#[test]
fn the_adc_does_nothing_without_a_clock() {
    let mut b = adc();
    b.0.sim.allow(FindingKind::ClockStopped);
    b.command_set(BANDGAP, 0);
    b.write(ADCCLKDIV, HALT);
    b.write(SWTRIG, 1);
    b.wait(clocks(60)).unwrap();
    assert_eq!(b.results(0), 0);
    assert_eq!(b.findings(), [(FindingKind::ClockStopped, "ADC0")]);
    b.write(ADCCLKDIV, 7);
    b.wait(clocks(60)).unwrap();
    assert_eq!(b.results(0), 1);
    let refused = b.refusal(ADCCLKSEL, 3);
    assert!(refused.contains("the reserved source of ADCCLKSEL"), "{refused}");
}

/// Section 38.2: the reference has to be on, with PDEN_AUXBIAS and
/// VREF1VENABLE.
#[test]
fn a_conversion_without_the_reference_is_a_finding() {
    for (register, value) in [(PDRUNCFGSET0, PDEN_AUXBIAS), (AUX_BIAS, 0x0007_03A0)] {
        let mut b = adc();
        b.command_set(BANDGAP, 0);
        b.write(register, value);
        assert!(b.refusal(SWTRIG, 1).contains("without its 1 V reference"));
        let mut b = adc();
        b.0.sim.allow(FindingKind::UnknownVoltage);
        b.write(register, value);
        assert_eq!(b.code(BANDGAP | HIGH, 0), bandgap());
        assert_eq!(b.kinds(), [FindingKind::UnknownVoltage]);
    }
    assert!(adc().refusal(AUX_BIAS, 0).contains("the reserved bits of AUX_BIAS"));
}

#[test]
fn what_the_adc_has_no_model_for_is_a_fault() {
    let refusals = [
        (tctrl(0), 1 << 14, "a reserved bit"),
        (tctrl(11), HTEN, "by the core's events"),
        (tctrl(12), HTEN, "by the pattern match"),
        (tctrl(13), HTEN, "without a source"),
        (cmdh(1), 1, "the reserved CMPEN"),
        (cmdh(5), 2, "a reserved bit"),
        (PAUSE, 0, "PAUSE while the ADC is enabled"),
        (GCC0, 0, "only read"),
        (IE, 1 << 4, "a reserved bit"),
    ];
    for (register, value, what) in refusals {
        let refused = adc().refusal(register, value);
        assert!(refused.contains(what), "{refused}");
    }
    let mut b = powered(Bench::new());
    assert!(b.refusal(CFG, 3).contains("the reserved TPRICTRL"));
    b.write(CTRL, RST);
    assert!(b.refusal(IE, 1).contains("while RST holds it in reset"));
    let conversions = [
        (CONFIG, 26, "the temperature sensor"),
        (CONFIG, 5, "a channel of the ADC without an input"),
        (CONFIG, VDDA | B, "a channel of the ADC without an input"),
        (pudly(2), BANDGAP, "a reserved REFSEL"),
    ];
    for (cfg, low, what) in conversions {
        let mut b = adc_with(cfg);
        b.command_set(low, 0);
        b.write(SWTRIG, 1);
        let fault = b.wait(clocks(20)).unwrap_err().to_string();
        assert!(fault.contains(what), "{fault}");
    }
}

/// Sections 38.6.12, 38.6.17 and 38.6.19: they must not change while the ADC
/// uses them.
#[test]
fn changing_what_the_adc_is_using_is_a_fault() {
    for register in [tctrl(0), cmdl(1), cmdh(1), cv(1)] {
        let mut b = adc();
        b.command_set(BANDGAP, 0);
        b.write(cmdl(2), 0);
        b.write(SWTRIG, 1);
        b.wait(clocks(12)).unwrap();
        for other in [tctrl(1), cmdl(2), cmdh(2), cv(2)] {
            b.write(other, 0);
        }
        let refused = b.refusal(register, 0);
        assert!(refused.contains("that the ADC is using"), "{refused}");
    }
}
