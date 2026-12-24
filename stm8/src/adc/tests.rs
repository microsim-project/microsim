//! ADC1 on an STM8S103F3 at 5 V, converting AIN3 on PD2 (DS6120 rev 15
//! table 6), which a source on the board holds. Most tests set the ADC up
//! through the debugger while the core sleeps, at the 2 MHz of reset, where
//! SPSEL 000 gives fADC 1 MHz, and a conversion of 14 cycles of fADC takes
//! 28 of fMASTER (RM0016 rev 14 sections 24.5.9 and 24.11.4).

use microsim_asm::stm8_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::Stop;
use microsim_core::sim::net::SourceId;
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};
use microsim_loader::parse_ihex;

use crate::chip::{Config, Standalone};
use crate::description::Description;
use crate::halt::tests::{named, of_u1, unmodelled_in};
use crate::{stm8s103, stm8s207};

/// ADC1's registers on the STM8S103. DS6120 rev 15 table 8.
const ADC: u32 = 0x53E0;
const CSR: u32 = ADC + 0x20;
const CR1: u32 = ADC + 0x21;
const CR2: u32 = ADC + 0x22;
const CR3: u32 = ADC + 0x23;
const DRH: u32 = ADC + 0x24;
const DRL: u32 = ADC + 0x25;
const TDRL: u32 = ADC + 0x27;
const HTRH: u32 = ADC + 0x28;
const PD_IDR: u32 = 0x5010;
const PD_DDR: u32 = 0x5011;
const PD_CR1: u32 = 0x5012;
const CLK_CKDIVR: u32 = 0x50C6;
const CLK_PCKENR2: u32 = 0x50CA;

/// ADC_CSR's bits. RM0016 rev 14 section 24.11.3.
const EOC: u32 = 1 << 7;
const EOCIE: u32 = 1 << 5;
/// AIN3, on PD2.
const AIN3: u32 = 3;
/// ADC_CR1's bits. Section 24.11.4.
const CONT: u32 = 1 << 1;
const ADON: u32 = 1 << 0;
/// ADC_CR2's bits. Section 24.11.5.
const EXTTRIG: u32 = 1 << 6;
const ALIGN: u32 = 1 << 3;
const SCAN: u32 = 1 << 1;
/// ADC_CR3's DBUF. Section 24.11.6.
const DBUF: u32 = 1 << 7;

/// A conversion at fADC 1 MHz, in cycles of fMASTER at 2 MHz.
const CONVERSION: u64 = 28;
/// tSTAB, 7 µs, in cycles of fMASTER at 2 MHz. DS6120 rev 15 table 45.
const T_STAB: u64 = 14;

/// The most cycles a test runs for.
const MAX_CYCLES: u64 = 10_000;

struct Bench {
    mcu: Standalone,
    /// What holds the pin of the channel.
    source: SourceId,
}

/// A chip of `device`, at 5 V, running `hex` until its core sleeps.
fn chip_of(device: &'static Description, hex: &str) -> Standalone {
    let mut mcu =
        Standalone::new(Config::new(device).params(Param::Typical).skip_start_up()).unwrap();
    mcu.set_volts(5.0);
    mcu.load(&parse_ihex(hex).unwrap()).unwrap();
    mcu
}

/// An STM8S103F3 sleeping in WFI, with PD2 at `volts`, AIN3 selected, and
/// the ADC off.
fn bench(volts: f64) -> Bench {
    bench_running(stm8_asm!("wfi"), volts)
}

/// [`bench`], running `hex`.
fn bench_running(hex: &str, volts: f64) -> Bench {
    bench_on(chip_of(stm8s103::device(), hex), volts)
}

/// [`bench`], on the chip `mcu`.
fn bench_on(mut mcu: Standalone, volts: f64) -> Bench {
    let pin = mcu.pin("PD2").unwrap();
    let gnd = mcu.rails.gnd;
    let source = mcu.sim.add_source(pin, gnd, volts);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    let mut b = Bench { mcu, source };
    b.set(CSR, AIN3);
    b
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        self
    }

    fn now(&self) -> u64 {
        self.mcu.cycles()
    }

    fn write(&mut self, addr: u32, value: u32) -> Result<(), ComponentFault> {
        self.mcu.write(addr, Size::Byte, value).map_err(of_u1)
    }

    fn set(&mut self, addr: u32, value: u32) -> &mut Self {
        self.write(addr, value).unwrap();
        self
    }

    fn read(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Byte).unwrap()
    }

    /// Power the ADC up with `cr1`, ADON among its bits, and wait out
    /// tSTAB.
    fn power_up(&mut self, cr1: u32) -> &mut Self {
        self.set(CR1, cr1);
        let ready = self.now() + T_STAB;
        self.at(ready)
    }

    /// Start a conversion with ADON again, at the cycle it gives.
    fn start(&mut self) -> u64 {
        let cr1 = self.read(CR1);
        self.set(CR1, cr1);
        self.now()
    }

    /// Run until EOC reads as set, and return the first cycle at which it
    /// does.
    fn until_eoc(&mut self) -> u64 {
        for _ in 0..MAX_CYCLES {
            if self.read(CSR) & EOC != 0 {
                return self.now();
            }
            let next = self.now() + 1;
            self.at(next);
        }
        panic!("EOC is not set");
    }

    /// The result, read high byte first, as with ALIGN clear.
    fn left(&mut self) -> u32 {
        let high = self.read(DRH);
        high << 2 | self.read(DRL)
    }

    /// The result, read low byte first, as with ALIGN set.
    fn right(&mut self) -> u32 {
        let low = self.read(DRL);
        self.read(DRH) << 8 | low
    }

    /// A conversion of PD2 at `volts`, from the ADC powered up, read with
    /// ALIGN clear.
    fn convert(&mut self, volts: f64) -> u32 {
        let csr = self.read(CSR);
        self.set(CSR, csr & !EOC);
        self.mcu.sim.set_source(self.source, volts);
        self.start();
        self.until_eoc();
        self.left()
    }

    fn findings(&self) -> Vec<FindingKind> {
        self.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }
}

/// ADC1 refusing something it does not model.
fn refused(what: &'static str) -> Result<(), ComponentFault> {
    Err(unmodelled_in("ADC1", what))
}

// ---- conversions ----

/// DS6120 rev 15 figure 42: 1 LSB is (VDD - VSS) / 1024, so 2.5 V of 5 V is
/// 512, 1 V is 204.8, which the ideal curve has as 204, and 5 V the top
/// code, 1023. RM0016 rev 14 table 72: the STM8S103's VREF+ is bonded to
/// VDDA, and VDDA to VDD.
#[test]
fn a_conversion_gives_the_code_of_the_pins_voltage_against_vdd() {
    let mut b = bench(0.0);
    b.power_up(ADON);
    assert_eq!(b.convert(2.5), 512);
    assert_eq!(b.convert(1.0), 204);
    assert_eq!(b.convert(5.0), 1023);
    assert_eq!(b.convert(0.0), 0);
}

/// RM0016 rev 14 section 24.5.9: "The ADC conversion time takes 14 clock
/// cycles", which section 24.5.4 ends by setting EOC. Section 24.11.4:
/// SPSEL 000 has fADC fMASTER / 2.
#[test]
fn a_conversion_takes_14_cycles_of_fadc() {
    let mut b = bench(2.5);
    b.power_up(ADON);
    let start = b.start();
    assert_eq!(b.until_eoc(), start + CONVERSION);
}

/// RM0016 rev 14 section 24.11.4: SPSEL 100 has fADC fMASTER / 8, which at
/// 16 MHz is 2 MHz: 14 cycles of it are 112 of fMASTER.
#[test]
fn spsel_divides_fmaster_for_fadc() {
    let mut b = bench(2.5);
    b.power_up(0b100 << 4 | ADON);
    b.set(CLK_CKDIVR, 0x00);
    let start = b.start();
    assert_eq!(b.until_eoc(), start + 14 * 8);
}

/// RM0016 rev 14 section 24.5.1: "When the ADON bit is set for the first
/// time, it wakes up the ADC from power down mode. To start conversion, set
/// the ADON bit in the ADC_CR1 register with a second write instruction."
#[test]
fn the_first_adon_powers_the_adc_up_and_the_second_starts_a_conversion() {
    let mut b = bench(2.5);
    b.power_up(ADON);
    let later = b.now() + 10 * CONVERSION;
    b.at(later);
    assert_eq!(b.read(CSR) & EOC, 0);
    b.start();
    b.until_eoc();
}

/// RM0016 rev 14 section 24.11.4: "If any other bit in this register apart
/// from ADON is changed at the same time, then conversion is not
/// triggered."
#[test]
fn adon_with_another_bit_changed_starts_no_conversion() {
    let mut b = bench(2.5);
    b.power_up(ADON);
    b.set(CR1, CONT | ADON);
    let later = b.now() + 10 * CONVERSION;
    b.at(later);
    assert_eq!(b.read(CSR) & EOC, 0);
}

/// DS6120 rev 15 table 45: tS is 0.75 µs at fADC 4 MHz, and 0.5 µs at 6 MHz:
/// 3 cycles of fADC, 6 of fMASTER here. "After the end of the sample time
/// tS, changes of the analog input voltage have no effect on the conversion
/// result."
#[test]
fn a_conversion_samples_the_pin_for_its_first_3_cycles_of_fadc() {
    for (change, code) in [(5, 819), (7, 204)] {
        let mut b = bench(1.0);
        b.power_up(ADON);
        let start = b.start();
        b.at(start + change);
        b.mcu.sim.set_source(b.source, 4.0);
        b.until_eoc();
        assert_eq!(b.left(), code, "the pin changing {change} cycles in");
    }
}

/// RM0016 rev 14 section 24.5.4: "In continuous conversion mode, the ADC
/// starts another conversion as soon as it finishes one."
#[test]
fn continuous_mode_starts_a_conversion_as_each_ends() {
    let mut b = bench(2.5);
    b.power_up(CONT | ADON);
    let start = b.start();
    for n in 1..4 {
        assert_eq!(b.until_eoc(), start + n * CONVERSION);
        b.set(CSR, AIN3);
    }
}

/// RM0016 rev 14 section 24.5.4: "To stop continuous conversion, reset the
/// CONT bit". The model lets the conversion under way end.
#[test]
fn clearing_cont_lets_the_conversion_under_way_end_and_stops() {
    let mut b = bench(2.5);
    b.power_up(CONT | ADON);
    let start = b.start();
    b.at(start + 10);
    b.set(CR1, ADON);
    assert_eq!(b.until_eoc(), start + CONVERSION);
    b.set(CSR, AIN3);
    b.at(start + 5 * CONVERSION);
    assert_eq!(b.read(CSR) & EOC, 0);
}

/// RM0016 rev 14 section 24.5.3: "If the channel selection is changed
/// during a conversion, the current conversion is reset and a new start
/// pulse is sent to the ADC." DS6120 rev 15 table 6: AIN4 is on PD3.
#[test]
fn changing_the_channel_during_a_conversion_starts_it_again() {
    let mut b = bench(2.5);
    let pd3 = b.mcu.pin("PD3").unwrap();
    let gnd = b.mcu.rails.gnd;
    b.mcu.sim.add_source(pd3, gnd, 1.0);
    b.power_up(ADON);
    let start = b.start();
    b.at(start + 10);
    b.set(CSR, 4);
    assert_eq!(b.until_eoc(), start + 10 + CONVERSION);
    assert_eq!(b.left(), 204);
}

/// RM0016 rev 14 section 24.11.3: EOC "is cleared by software by writing
/// '0'".
#[test]
fn writing_0_to_eoc_clears_it() {
    let mut b = bench(2.5);
    b.power_up(ADON);
    b.start();
    b.until_eoc();
    b.set(CSR, AIN3);
    assert_eq!(b.read(CSR), AIN3);
}

// ---- results ----

/// RM0016 rev 14 section 24.8 and figure 165: with ALIGN clear, ADC_DRH has
/// the 8 upper bits and ADC_DRL the 2 lower ones. 4 V of 5 V is 819, 0x333.
#[test]
fn left_alignment_puts_the_upper_8_bits_in_drh() {
    let mut b = bench(4.0);
    b.power_up(ADON);
    b.start();
    b.until_eoc();
    assert_eq!((b.read(DRH), b.read(DRL)), (0xCC, 0b11));
}

/// RM0016 rev 14 section 24.8 and figure 164: with ALIGN set, ADC_DRL has
/// the 8 lower bits and ADC_DRH the 2 upper ones, read low byte first.
#[test]
fn right_alignment_puts_the_lower_8_bits_in_drl() {
    let mut b = bench(4.0);
    b.set(CR2, ALIGN);
    b.power_up(ADON);
    b.start();
    b.until_eoc();
    assert_eq!((b.read(DRL), b.read(DRH)), (0x33, 0b11));
}

/// RM0016 rev 14 section 24.2: "Data alignment with in-built data
/// coherency", by the order of section 24.9: with ALIGN set, reading
/// ADC_DRL first holds ADC_DRH for the read after.
#[test]
fn reading_the_first_byte_of_dr_holds_the_other_for_its_read() {
    let mut b = bench(1.0);
    b.set(CR2, ALIGN);
    b.power_up(CONT | ADON);
    let start = b.start();
    b.until_eoc();
    assert_eq!(b.read(DRL), 0xCC);
    b.mcu.sim.set_source(b.source, 4.0);
    b.at(start + 2 * CONVERSION + 1);
    assert_eq!(b.read(DRH), 0);
    assert_eq!(b.right(), 819);
}

/// RM0016 rev 14 section 24.9: the bytes "must be read in a specific order
/// to guarantee data coherency", ADC_DRH first with ALIGN clear and ADC_DRL
/// first with it set (section 24.11.5). Section 24.8 has LDW read ADC_DRL
/// first, where PM0044 rev 3 section 6.6 has it read ADC_DRH first.
#[test]
fn reading_the_bytes_of_dr_in_the_other_order_faults() {
    let what = "reading ADC_DRH and ADC_DRL in the order RM0016 rev 14 section 24.9 rules out";
    for (cr2, first) in [(0, DRL), (ALIGN, DRH)] {
        let mut b = bench(2.5);
        b.set(CR2, cr2);
        b.power_up(ADON);
        b.start();
        b.until_eoc();
        let fault = b.mcu.read(first, Size::Byte).map(|_| ()).map_err(of_u1);
        assert_eq!(fault, refused(what), "ADC_CR2 {cr2:#x}");
    }
}

/// RM0016 rev 14 section 24.11.7: ADC_DRH's reset value is 0xXX. Reading it
/// before a conversion is a finding.
#[test]
fn reading_dr_before_a_conversion_is_a_finding() {
    let mut b = bench(2.5);
    b.mcu.sim.allow(FindingKind::UndefinedRegister);
    b.read(DRH);
    assert_eq!(b.findings(), [FindingKind::UndefinedRegister]);
}

/// A pin that nothing drives has no voltage to convert: a finding, which
/// leaves ADC_DR undefined. AIN4 is on PD3, which floats.
#[test]
fn converting_a_floating_pin_is_a_finding_and_leaves_dr_undefined() {
    let mut b = bench(2.5);
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.mcu.sim.allow(FindingKind::UndefinedRegister);
    b.set(CSR, 4).power_up(ADON);
    b.start();
    b.until_eoc();
    assert_eq!(b.findings(), [FindingKind::FloatingInput]);
    b.left();
    assert_eq!(b.mcu.sim.findings()[0].net, b.mcu.pin("PD3").ok());
    assert_eq!(b.findings()[1..], [FindingKind::UndefinedRegister]);
}

// ---- the interrupt ----

/// Sleeps in WFI, with a handler for ADC1's interrupt, IRQ 22, at vector 24
/// (RM0016 rev 14 section 6.1), that sets 0x0010 and clears EOC.
const HANDLED: &str = stm8_asm!(
    "
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int handler
    start:
        wfi
        jra start
    handler:
        mov 0x0010, #1
        bres 0x5400, #7
        iret
    "
);

/// RM0016 rev 14 section 24.11.3: with EOCIE, "An interrupt is generated
/// when the EOC bit is set". DS6120 rev 15 table 10: ADC1's is IRQ 22.
#[test]
fn eoc_with_eocie_requests_the_interrupt() {
    for eocie in [0, EOCIE] {
        let mut b = bench_running(HANDLED, 2.5);
        b.set(CSR, eocie | AIN3).power_up(ADON);
        let start = b.start();
        b.at(start + CONVERSION + 20);
        let handled = b.mcu.mem.peek(0x0010) == Some(1);
        assert_eq!(handled, eocie != 0, "ADC_CSR.EOCIE {eocie:#x}");
    }
}

// ---- limits ----

/// DS6120 rev 15 table 45: fADC is at most 4 MHz, or 6 MHz with VDD from 4.5
/// V. At fMASTER 16 MHz, SPSEL 001 gives 5.33 MHz, and 000 8 MHz.
#[test]
fn fadc_above_its_most_is_a_finding() {
    for (volts, spsel, finding) in [(5.0, 0b001, false), (5.0, 0b000, true), (3.3, 0b001, true)] {
        let mut b = bench(1.0);
        b.mcu.set_volts(volts);
        b.mcu.sim.allow(FindingKind::ClockFrequency);
        b.set(CLK_CKDIVR, 0x00);
        b.set(CR1, spsel << 4 | ADON);
        let ready = b.now() + 8 * T_STAB;
        b.at(ready);
        b.start();
        b.until_eoc();
        let found = b.findings() == [FindingKind::ClockFrequency];
        assert_eq!(found, finding, "{volts} V, SPSEL {spsel:#b}");
    }
}

/// fADC's limits are for the nominal frequency of the HSI.
///
/// DS6120 rev 15 table 45: fADC is at most 4 MHz with VDD below 4.5 V, and at
/// least 1 MHz. SPSEL 010 at 16 MHz gives the one, and 000 at 2 MHz the other.
/// The HSI is up to 3 % off (table 34).
#[test]
fn an_hsi_that_is_off_keeps_fadc_within_its_limits() {
    for (param, ckdivr, spsel) in [(Param::Maximum, 0x00, 0b010), (Param::Minimum, 0x18, 0b000)] {
        let config = Config::new(stm8s103::device()).params(param).skip_start_up();
        let mut mcu = Standalone::new(config).unwrap();
        mcu.set_volts(3.3);
        mcu.load(&parse_ihex(stm8_asm!("wfi")).unwrap()).unwrap();
        let mut b = bench_on(mcu, 1.0);
        b.set(CLK_CKDIVR, ckdivr);
        b.set(CR1, spsel << 4 | ADON);
        let ready = b.now() + 9 * T_STAB;
        b.at(ready);
        b.start();
        b.until_eoc();
        assert_eq!(b.findings(), [], "{param:?}");
    }
}

/// DS6120 rev 15 table 45: fADC is at least 1 MHz. SPSEL 001 at 2 MHz gives
/// 0.67 MHz.
#[test]
fn fadc_below_1_mhz_faults() {
    let mut b = bench(2.5);
    b.power_up(0b001 << 4 | ADON);
    let what = "an ADC conversion with fADC below 1 MHz, the least of DS6120 rev 15";
    assert_eq!(b.write(CR1, 0b001 << 4 | ADON), refused(what));
}

/// DS6120 rev 15 table 45: tSTAB, the "Wakeup time from standby", is 7 µs.
/// RM0016 rev 14 section 24.5.7: "If an external trigger occurs before
/// tSTAB elapses, the result will not be accurate." Section 24.5.9 has
/// tSTAB "equivalent to one conversion time".
#[test]
fn a_conversion_within_tstab_of_powering_up_is_a_finding() {
    for (wait, finding) in [(T_STAB - 1, true), (T_STAB, false)] {
        let mut b = bench(2.5);
        b.mcu.sim.allow(FindingKind::SetupTime);
        b.set(CR1, ADON);
        let at = b.now() + wait;
        b.at(at).start();
        let found = b.findings() == [FindingKind::SetupTime];
        assert_eq!(found, finding, "starting {wait} cycles after ADON");
    }
}

/// DS5855 rev 16 table 44: the conversion voltage range is VREF- to VREF+.
/// The STM8S103 has them at VSS and VDD (RM0016 rev 14 table 72).
#[test]
fn a_pin_above_vref_plus_faults() {
    let mut b = bench(5.5);
    b.power_up(ADON);
    b.start();
    let later = b.mcu.time_of_cycle(b.now() + CONVERSION);
    let what = "an ADC conversion of a pin outside VREF- to VREF+";
    assert_eq!(of_u1(b.mcu.advance_to(later).unwrap_err()), unmodelled_in("ADC1", what));
}

/// DS6120 rev 15 table 6: AIN0 and AIN1 are on no pin of the STM8S103F3.
#[test]
fn a_conversion_of_a_channel_no_pin_carries_faults() {
    let mut b = bench(2.5);
    b.set(CSR, 0).power_up(ADON);
    let what = "an ADC conversion of a channel that no pin carries";
    assert_eq!(b.write(CR1, ADON), refused(what));
}

// ---- the STM8S207's reference ----

/// An STM8S207RB sleeping in WFI, at 5 V, with VDDA on the supply, and
/// VREF+ at `vref` against VREF- on the ground if it is given: on pins 18,
/// 19 and 21 of the LQFP64 (DS5839 rev 13 table 6). AIN0, on PB0, is at
/// `volts`, and selected.
fn stm8s207(vref: Option<f64>, volts: f64) -> Bench {
    let config = Config::new(stm8s207::device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::wired(config, |sim, rails, chip| {
        let chip = chip.supply("19", rails.vcc);
        match vref {
            Some(vref) => {
                let net = sim.add_net("VREF+");
                sim.add_source(net, rails.gnd, vref);
                chip.supply("18", net).supply("21", rails.gnd)
            }
            None => chip,
        }
    })
    .unwrap();
    mcu.set_volts(5.0);
    mcu.load(&parse_ihex(stm8_asm!("wfi")).unwrap()).unwrap();
    let pin = mcu.pin("PB0").unwrap();
    let gnd = mcu.rails.gnd;
    let source = mcu.sim.add_source(pin, gnd, volts);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    Bench { mcu, source }
}

/// ADC2's registers on the STM8S207. DS5839 rev 13 table 9.
const ADC2_CSR: u32 = 0x5400;
const ADC2_CR1: u32 = 0x5401;

/// RM0016 rev 14 section 24.5.8: "In analog zooming, the reference voltage
/// is chosen to allow increased resolution in a reduced voltage range": 2 V
/// of a VREF+ at 4 V is 512.
#[test]
fn the_stm8s207_converts_against_vref_plus() {
    let mut b = stm8s207(Some(4.0), 2.0);
    b.set(ADC2_CSR, 0).set(ADC2_CR1, ADON);
    let ready = b.now() + T_STAB;
    b.at(ready).set(ADC2_CR1, ADON);
    b.until_eoc_at(ADC2_CSR);
    let high = b.read(ADC2_CSR + 4);
    assert_eq!(high << 2 | b.read(ADC2_CSR + 5), 512);
}

impl Bench {
    /// Run until EOC reads as set in `csr`.
    fn until_eoc_at(&mut self, csr: u32) {
        for _ in 0..MAX_CYCLES {
            if self.read(csr) & EOC != 0 {
                return;
            }
            let next = self.now() + 1;
            self.at(next);
        }
        panic!("EOC is not set");
    }
}

/// RM0016 rev 14 table 72: VREF+ is from 2.75 V to VDDA, and the STM8S207's
/// is a pin of its own, which the board has to connect.
#[test]
fn the_stm8s207_faults_with_vref_plus_below_2_75_v_or_on_no_net() {
    for (vref, what) in [
        (Some(2.5), "an ADC conversion with VREF+ outside 2.75 V to VDDA"),
        (None, "an ADC conversion with its reference or supply on no net or at no known voltage"),
    ] {
        let mut b = stm8s207(vref, 1.0);
        b.set(ADC2_CSR, 0).set(ADC2_CR1, ADON);
        let ready = b.now() + T_STAB;
        b.at(ready).set(ADC2_CR1, ADON);
        let later = b.mcu.time_of_cycle(b.now() + CONVERSION);
        assert_eq!(of_u1(b.mcu.advance_to(later).unwrap_err()), unmodelled_in("ADC2", what));
    }
}

// ---- pins ----

/// RM0016 rev 14 section 24.5.1: "When the ADC is powered on, the digital
/// input and output stages of the selected channel are disabled", and
/// section 24.11.10: a TD bit "disables the I/O port input Schmitt trigger
/// of the corresponding ADC input channel x even if this channel is not
/// being converted". The model's port reads the pin as 0.
#[test]
fn the_adc_disables_the_digital_input_of_its_pin() {
    let mut b = bench(5.0);
    assert_eq!(b.read(PD_IDR) & 1 << 2, 1 << 2);
    b.set(CR1, ADON);
    assert_eq!(b.read(PD_IDR) & 1 << 2, 0);
    b.set(CR1, 0);
    assert_eq!(b.read(PD_IDR) & 1 << 2, 1 << 2);
    b.set(TDRL, 1 << AIN3);
    assert_eq!(b.read(PD_IDR) & 1 << 2, 0);
}

/// RM0016 rev 14 section 24.5.1 has the output stage of the selected
/// channel disabled, without saying what is left of the port's settings.
/// AIN4 is on PD3, which nothing else drives.
#[test]
fn an_output_or_a_pull_up_on_the_pin_the_adc_samples_faults() {
    let what = "the ADC on with an output, a pull-up or an interrupt on the pin of its channel";
    for (register, value) in [(PD_DDR, 1 << 3), (PD_CR1, 1 << 3)] {
        let mut b = bench(2.5);
        b.set(CSR, 4).set(register, value);
        assert_eq!(b.write(CR1, ADON), refused(what));
        let mut b = bench(2.5);
        b.set(CSR, 4).set(CR1, ADON);
        let what = "an output, a pull-up or an interrupt on the pin the ADC samples";
        assert_eq!(b.write(register, value), Err(unmodelled_in("PD", what)));
    }
}

// ---- clocks and low-power modes ----

/// RM0016 rev 14 section 9.9.8: PCKEN23 in CLK_PCKENR2 gates the ADC's
/// clock. Section 9.5 has firmware disable a peripheral before it stops its
/// clock: closing the gate during a conversion is a finding, which holds the
/// conversion until the gate opens.
#[test]
fn closing_the_gate_during_a_conversion_is_a_finding_and_holds_it() {
    let mut b = bench(2.5);
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.power_up(ADON);
    let start = b.start();
    let gates = b.read(CLK_PCKENR2);
    b.at(start + 10).set(CLK_PCKENR2, gates & !(1 << 3));
    assert_eq!(b.findings(), [FindingKind::ClockStopped]);
    b.at(start + 40).set(CLK_PCKENR2, gates);
    assert_eq!(b.until_eoc(), start + 30 + CONVERSION);
}

/// RM0016 rev 14 table 73: "In devices with extended features, the ADC is
/// automatically switched off before entering Halt/Active-halt mode", ADC1
/// being the one with them (section 24.3). The conversion under way is
/// dropped.
#[test]
fn halt_mode_switches_adc1_off() {
    let mut mcu = chip_of(
        stm8s103::device(),
        stm8_asm!(
            "mov 0x5400, #3\n mov 0x5401, #1\n ld a, #10\n wait: dec a\n jrne wait\n \
             mov 0x5401, #1\n halt"
        ),
    );
    let pin = mcu.pin("PD2").unwrap();
    let gnd = mcu.rails.gnd;
    mcu.sim.add_source(pin, gnd, 2.5);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.read(CR1, Size::Byte), Ok(0));
    assert_eq!(mcu.read(CSR, Size::Byte), Ok(AIN3));
}

/// RM0016 rev 14 table 73 says what Halt mode does to the ADC of devices with
/// extended features alone, which ADC2 lacks (section 24.3).
#[test]
fn halt_mode_with_adc2_on_faults() {
    let program = stm8_asm!("mov 0x5401, #1\n halt");
    let mut mcu = chip_of(stm8s207::device(), program);
    let what =
        "Halt or Active-halt mode with ADC2 on, which RM0016 rev 14 table 73 does not describe";
    assert_eq!(of_u1(mcu.run(MAX_CYCLES).unwrap_err()), unmodelled_in("ADC2", what));
}

// ---- what is not modelled ----

#[test]
fn what_is_not_modelled_faults() {
    let mut b = bench(2.5);
    for (register, value, what) in [
        (CR1, 1 << 7, "setting a reserved bit of ADC_CR1"),
        (CR2, SCAN, "ADC scan mode (ADC_CR2.SCAN)"),
        (CR2, EXTTRIG, "an ADC's external trigger (ADC_CR2.EXTTRIG)"),
        (CR2, 1 << 0, "setting a reserved bit of ADC_CR2"),
        (CR3, DBUF, "ADC buffered continuous mode (ADC_CR3.DBUF)"),
        (CR3, 1 << 0, "setting a reserved bit of ADC_CR3"),
        (CSR, EOC | AIN3, "setting ADC_CSR.EOC by software"),
    ] {
        assert_eq!(b.write(register, value), refused(what), "{register:#x} {value:#x}");
    }
    b.power_up(ADON);
    let what = "changing ADC_CR1.SPSEL with the ADC on, whose next result RM0016 rev 14 section \
                24.11.4 has firmware ignore";
    assert_eq!(b.write(CR1, 1 << 4 | ADON), refused(what));
    b.start();
    assert_eq!(b.write(CR1, ADON), refused("ADC_CR1.ADON set again during a conversion"));
    let wide = b.mcu.read(DRH, Size::Half).map(|_| ()).map_err(of_u1);
    assert_eq!(wide, refused("an access to an ADC wider than a byte"));
}

/// DS6120 rev 15 table 8: the analog watchdog's registers and the data
/// buffers, which have no model, and no register from 0x53F4 to 0x53FF.
#[test]
fn the_registers_without_a_model_fault_naming_themselves() {
    let mut b = bench(2.5);
    for (addr, register, offset) in
        [(HTRH, Some("HTRH"), 0x28), (ADC, Some("DB0RH"), 0x00), (0x53F4, None, 0x14)]
    {
        let fault = b.mcu.read(addr, Size::Byte).map(|_| ()).map_err(of_u1);
        let register = register.map(str::to_owned);
        assert_eq!(fault, Err(named("ADC1", PeripheralFault::NoModel { register, offset })));
    }
}

/// RM0016 rev 14 section 24.11.3: AWDIE is "not available for ADC2", where
/// table 78 gives ADC2_CSR one.
#[test]
fn adc2_refuses_awdie() {
    let mut mcu = chip_of(stm8s207::device(), stm8_asm!("wfi"));
    let fault = mcu.write(ADC2_CSR, Size::Byte, 1 << 4).map_err(of_u1);
    let what = "ADC2's ADC_CSR.AWDIE, which RM0016 rev 14 section 24.11.3 says it lacks and table \
                78 gives it";
    assert_eq!(fault, Err(unmodelled_in("ADC2", what)));
}
