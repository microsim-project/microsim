//! Tests of OPAMP1 on the STM32U545, against RM0456 rev 7 chapter 38 and
//! DS14216 rev 5 table 119.
//!
//! The chip is on 3.3 V, and typical. HCLK is 4 MHz, so a cycle is 250 ns.

use microsim_core::sim::net::Element;
use microsim_core::units::{Capacitance, Resistance};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::adc::u5::tests::{
    AHB2ENR1, AHB3ENR, APB3ENR, BOOSTER, Bench as BenchOf, ON_VDD, PWR_SVMCR, SYSCFG_CFGR1, VDDA,
    config,
};
use crate::rcc::u5::tests::{SPIN, of, refusal_of};
use crate::stm32u545::Standalone;
use crate::{Param, dac};

mod second;

type Bench = BenchOf<0x4600_5000>;

const APB3RSTR: u32 = 0x4602_0C80;
/// OPAMPEN in RCC_APB3ENR, and OPAMPRST in RCC_APB3RSTR.
const OPAMPEN: u32 = 1 << 14;
const GPIOA: u32 = 0x4202_0000;
const DAC: u32 = 0x4602_1800;

/// OPAMP1_CSR for an amplifier that is on, as a follower, and with the PGA on
/// its resistors alone.
const ON: u32 = OPA_RANGE | OPAEN;
const FOLLOWER: u32 = ON | 0b11 << 2;
const PGA: u32 = ON | 0b10 << 2 | 0b10 << 8;
const CALIBRATING: u32 = ON | CALON | USERTRIM;

fn bench() -> Bench {
    bench_of(Param::Typical)
}

fn bench_of(params: Param) -> Bench {
    let mut b = Bench::of(of(config().params(params)));
    b.or(APB3ENR, OPAMPEN).us(1);
    b
}

impl Bench {
    fn net(&self, pin: &str) -> NetId {
        self.mcu.pad(pin).unwrap()
    }

    fn at(&self, pin: &str) -> Option<f64> {
        self.mcu.nets().voltage(self.net(pin), self.mcu.rails.gnd)
    }

    #[track_caller]
    fn assert_out(&self, expected: f64) -> &Self {
        let volts = self.at("PA3").expect("the output has a voltage");
        assert!((volts - expected).abs() < 2e-4, "{volts} V, not {expected} V");
        self
    }

    fn resistor(&mut self, ends: [NetId; 2], ohms: u64) -> &mut Self {
        let resistance = Resistance::from_ohms(ohms);
        let mut part = self.mcu.sim.component_build("R", None);
        part.element_add(Element::Resistor { ends, resistance });
        self
    }

    /// Put resistors on PA1, `below` to ground and `above` to PA3.
    fn divider(&mut self, below: u64, above: u64) -> &mut Self {
        let (minus, out, gnd) = (self.net("PA1"), self.net("PA3"), self.mcu.rails.gnd);
        self.resistor([minus, gnd], below).resistor([out, minus], above)
    }

    /// How long the output takes to where it settles, within 100 ns.
    #[track_caller]
    fn settles(&mut self, end: f64) -> f64 {
        let since = self.mcu.sim.now();
        while self.at("PA3").is_none_or(|volts| (volts - end).abs() > 2e-4) {
            let passed = self.mcu.sim.now() - since;
            assert!(passed < Time::from_us(100), "{:?} V, not {end} V", self.at("PA3"));
            self.after(Time::from_ns(100));
        }
        seconds(self.mcu.sim.now() - since) * 1e6
    }
}

#[track_caller]
fn assert_near(us: f64, expected: f64) {
    // Two cycles, and the step of the look.
    assert!((expected - 0.01..expected + 0.61).contains(&us), "{us} µs, not {expected} µs");
}

// ---- the functional modes ----

/// Section 38.3.4: "As soon as OPAEN is set to 1, the signal on the VINP pin is
/// copied to the OPAMP_VOUT pin", with OPAMODE 11.
#[test]
fn a_follower_copies_its_input() {
    let mut b = bench();
    // "The pin corresponding to OPAMP_VINM is free for another usage."
    b.volts("PA0", 1.0).volts("PA1", 2.0).set(reg::CSR, FOLLOWER).us(10).assert_out(1.0);
    for volts in [2.5, 0.3, 0.301, 3.0] {
        b.volts("PA0", volts).us(8).assert_out(volts);
    }
    assert_eq!(b.get(reg::CSR), FOLLOWER);
    assert_eq!(b.kinds(), []);
    // Section 38.3: "when disabled the output is high-impedance".
    b.set(reg::CSR, FOLLOWER & !OPAEN);
    b.us(1);
    assert_eq!(b.at("PA3"), None);
}

/// Section 38.5.1: PGA_GAIN is a gain of 2, 4, 8 or 16, and VM_SEL 1x has the
/// "inverting input not externally connected".
#[test]
fn pga_gain_multiplies_the_input() {
    for (select, gain) in [(0, 2.0), (1, 4.0), (2, 8.0), (3, 16.0)] {
        for minus in [0b10 << 8, 0b11 << 8] {
            let mut b = bench();
            b.volts("PA0", 0.1).volts("PA1", 2.0);
            b.set(reg::CSR, PGA | minus | select << 4).us(40).assert_out(0.1 * gain);
            b.volts("PA0", 0.15).us(20).assert_out(0.15 * gain);
            assert_eq!(b.kinds(), []);
        }
    }
}

/// Section 38.3.4: with VM_SEL 00, "Any external connection on VINP can be used
/// in parallel with the internal PGA". The resistors of table 119 are 120 kΩ
/// and 40 kΩ for a gain of 4. With 40 kΩ more to ground it is 7.
#[test]
fn a_resistor_on_vinm_changes_the_gain_of_the_pga() {
    let csr = PGA & !VM_SEL | 1 << 4;
    let mut b = bench();
    b.volts("PA0", 0.2).set(reg::CSR, csr).us(40).assert_out(0.8);
    assert!((b.at("PA1").unwrap() - 0.2).abs() < 1e-4);
    let ends = [b.net("PA1"), b.mcu.rails.gnd];
    b.resistor(ends, 40_000).volts("PA0", 0.3).us(40).assert_out(2.1);
    // Table 119 by PGA_GAIN: R2 and R1, with as much as R1 more to ground.
    for (select, r2, r1) in [(0, 80, 80), (1, 120, 40), (2, 140, 20), (3, 150, 10)] {
        let mut b = bench();
        let ends = [b.net("PA1"), b.mcu.rails.gnd];
        b.resistor(ends, r1 * 1000).volts("PA0", 0.05);
        let gain = 1.0 + 2.0 * r2 as f64 / r1 as f64;
        b.set(reg::CSR, PGA & !VM_SEL | select << 4).us(60).assert_out(0.05 * gain);
        assert_eq!(b.kinds(), []);
    }
}

/// Section 38.3.4: in standalone mode, "the two input pins and the output pin
/// are connected to the operational amplifier". OPAMODE 00 and 01 are the same.
#[test]
fn resistors_set_the_gain_in_standalone_mode() {
    for mode in [0b00, 0b01] {
        let mut b = bench();
        b.divider(10_000, 90_000).volts("PA0", 0.1).set(reg::CSR, ON | mode << 2);
        b.us(40).assert_out(1.0).at("PA1").unwrap();
        b.volts("PA0", 0.25).us(20).assert_out(2.5);
        assert_eq!(b.kinds(), []);
    }
}

/// The same mode, after a follower, which leaves the output where a circuit
/// outside would not have it: the output goes to its place without passing it.
#[test]
fn an_amplifier_learns_its_circuit_anew() {
    let mut b = bench();
    b.divider(50_000, 50_000).volts("PA0", 0.5).set(reg::CSR, ON).us(30).assert_out(1.0);
    b.set(reg::CSR, FOLLOWER).volts("PA0", 1.4).us(20).assert_out(1.4).at("PA1").unwrap();
    b.set(reg::CSR, ON);
    for _ in 0..200 {
        let volts = b.after(Time::from_ns(100)).at("PA3").unwrap();
        assert!(volts < 2.81, "{volts} V");
    }
    b.assert_out(2.8);
}

/// The same mode, with the output not fed back: it ends where the inputs ask it
/// to.
#[test]
fn an_amplifier_without_feedback_compares() {
    let mut b = bench();
    b.volts("PA0", 1.0).volts("PA1", 1.1).set(reg::CSR, ON).us(20).assert_out(0.1);
    b.volts("PA0", 1.2).us(20).assert_out(VDDA - 0.1);
    b.volts("PA1", 1.3).us(20).assert_out(0.1);
}

/// Table 363: VP_SEL selects dac1_out1.
#[test]
fn vp_sel_selects_the_dac() {
    let mut b = bench();
    b.or(AHB3ENR, 1 << 6).us(1);
    // MODE1 011: inside the chip only.
    b.put(DAC + dac::u5::reg::MCR, 0b011).put(DAC + dac::u5::reg::DHR[0][0], 0x800).us(1);
    b.put(DAC + dac::u5::reg::CR, 1).us(8);
    b.volts("PA0", 1.0).set(reg::CSR, FOLLOWER | VP_SEL).us(10).assert_out(VDDA / 2.0);
    b.put(DAC + dac::u5::reg::DHR[0][0], 0x400).us(10).assert_out(VDDA / 4.0);
    b.set(reg::CSR, FOLLOWER).us(10).assert_out(1.0);
    assert_eq!(b.kinds(), []);
}

/// Section 38.3.1: "The OPAMP registers configurations can be changed when the
/// OPAEN bit is set in OPAMPx_CSR."
#[test]
fn a_change_of_the_settings_moves_the_output() {
    let mut b = bench();
    b.volts("PA0", 0.2).set(reg::CSR, FOLLOWER).us(10).assert_out(0.2);
    b.set(reg::CSR, PGA).us(10).assert_out(0.4);
    b.set(reg::CSR, PGA | PGA_GAIN).us(20).assert_out(3.2);
    b.divider(10_000, 90_000).set(reg::CSR, ON).us(20).assert_out(2.0);
}

/// Table 119: VOLSAT is 100 mV and VOHSAT is VDDA - 100 mV in normal mode, and
/// 50 mV in low-power mode.
#[test]
fn the_output_saturates_near_the_supplies() {
    for (mode, near) in [(0, 0.1), (OPALPM, 0.05)] {
        let mut b = bench();
        b.volts("PA0", 0.0).set(reg::CSR, FOLLOWER | mode).us(41).assert_out(near);
        b.volts("PA0", VDDA).us(40).assert_out(VDDA - near);
        // The output goes with its supply.
        b.mcu.volts_set(3.0);
        b.volts("PA0", 3.0).us(40).assert_out(3.0 - near);
        // A gain that asks for more.
        b.set(reg::CSR, FOLLOWER & !OPAEN | mode).set(reg::CSR, PGA | 1 << 4 | mode);
        b.volts("PA0", 1.0).us(80).assert_out(3.0 - near);
        assert_eq!(b.kinds(), []);
    }
}

// ---- the times ----

/// Table 119: tWAKEUP is 10 µs at most, and 40 µs in low-power mode.
#[test]
fn the_output_is_unknown_for_the_longest_wake_up_time() {
    for (mode, wake_up) in [(0, 10), (OPALPM, 40)] {
        let mut b = bench();
        b.volts("PA0", 1.0).set(reg::CSR, FOLLOWER | mode).us(wake_up - 1);
        assert_eq!(b.at("PA3"), None);
        b.us(1).cycles(1).assert_out(1.0);
    }
}

/// Table 119: the slew rate in normal and low-power mode, and with OPAHSM:
/// 1, 0.25, 3.2 and 0.82 V/µs typical, and 0.5, 0.14, 1.4 and 0.38 V/µs at
/// least. GBW is 2 MHz and 0.5 MHz typical, and 0.4 MHz and 0.23 MHz at least.
#[test]
fn the_output_slews_and_settles() {
    let rates = [
        (Param::Typical, 0, 1.0, 2.0),
        (Param::Typical, OPALPM, 0.25, 0.5),
        (Param::Typical, OPAHSM, 3.2, 2.0),
        (Param::Typical, OPALPM | OPAHSM, 0.82, 0.5),
    ];
    for (params, mode, rate, bandwidth) in rates {
        let mut b = bench_of(params);
        b.volts("PA0", 0.5).set(reg::CSR, FOLLOWER | mode).us(41).volts("PA0", 2.5);
        // The exponential takes over where it is as fast as the slew rate.
        let tau = 1.0 / (TAU * bandwidth);
        let settling = f64::min(rate * tau, 2.0);
        let expected = (2.0 - settling) / rate + tau * (settling / 50e-6).ln();
        assert_near(b.settles(2.5), expected);
        b.volts("PA0", 0.5);
        assert_near(b.settles(0.5), expected);
    }
}

/// Table 119: the bandwidth of the PGA is GBW divided by the gain, and so it is
/// with resistors outside the chip.
#[test]
fn a_gain_divides_the_bandwidth() {
    let expected = |gain: f64| {
        // In volts and µs, for a step of 160 mV.
        let tau = gain / (TAU * 2.0);
        let settling = tau.min(0.16);
        (0.16 - settling) + tau * (settling / 50e-6).ln()
    };
    let mut b = bench();
    b.volts("PA0", 0.1).set(reg::CSR, PGA | PGA_GAIN).us(40).volts("PA0", 0.11);
    assert_near(b.settles(1.76), expected(16.0));
    let mut b = bench();
    b.divider(10_000, 150_000).volts("PA0", 0.1).set(reg::CSR, ON).us(60).volts("PA0", 0.11);
    assert_near(b.settles(1.76), expected(16.0));
}

/// The slew rate again: an output that is on its way goes as far as it gets
/// until the input changes.
#[test]
fn an_input_that_changes_turns_the_output_where_it_is() {
    let mut b = bench();
    b.volts("PA0", 0.5).set(reg::CSR, FOLLOWER).us(10).volts("PA0", 3.0).us(1);
    b.volts("PA0", 0.5).cycles(1);
    let volts = b.at("PA3").unwrap();
    // 1 V/µs for 1 µs and up to two cycles.
    assert!((1.2..=2.0).contains(&volts), "{volts} V");
    b.us(5).assert_out(0.5);
    // One that moves slowly is followed.
    for step in 0..20 {
        b.volts("PA0", 0.5 + 0.05 * f64::from(step)).us(1);
        let volts = b.at("PA3").unwrap();
        assert!((volts - 0.5 - 0.05 * f64::from(step)).abs() < 0.11, "{volts} V, {step}");
    }
}

/// A move of 2 V at 1 V/µs, with a time constant of 0.1 µs, which takes over
/// for the last 0.1 V.
#[test]
fn a_move_slews_and_then_settles() {
    let since = Time::from_us(5);
    for (from, to, way) in [(0.5, 2.5, 1.0), (2.5, 0.5, -1.0)] {
        let moving = Move { since, from, to, slew: 1e-6, tau: 0.1e-6 };
        let expect = |ns: u64, volts: f64| {
            let got = moving.volts_at(since + Time::from_ns(ns));
            assert!((got - volts).abs() < 1e-6, "{got} V after {ns} ns, not {volts} V");
        };
        expect(0, from);
        expect(1000, from + way);
        expect(1900, from + way * 1.9);
        expect(2000, to - way * 0.1 * (-1.0_f64).exp());
        // The logarithm of 0.1 V to 50 µV is 7.6.
        expect(2600, to - way * 0.1 * (-7.0_f64).exp());
        expect(2661, to);
    }
}

// ---- the calibration ----

/// Section 38.3.5: "Increment TRIMOFFSETN[4:0] in OPAMPx_OTR starting from 0,
/// until CALOUT changes to 1 in OPAMPx_CSR", and the same for the other three
/// values, which are those that the registers have after a reset.
#[test]
fn a_calibration_finds_the_factory_trimming() {
    let mut b = bench();
    let factory = [b.get(reg::OTR), b.get(reg::LPOTR)];
    assert_eq!(factory, TRAITS[0].trims);
    b.volts("PA0", 1.0).set(reg::OTR, 0).set(reg::LPOTR, 0);
    let mut found = [0; 2];
    for (register, mode) in [(0, 0), (1, OPALPM)] {
        for (shift, select) in [(0, 0), (8, CALSEL)] {
            b.set(reg::CSR, CALIBRATING | mode | select);
            let right = (0..32).find(|value| {
                b.set([reg::OTR, reg::LPOTR][register], found[register] | value << shift);
                b.after(Time::from_ms(1)).get(reg::CSR) & CALOUT != 0
            });
            found[register] |= right.expect("CALOUT is set") << shift;
        }
    }
    assert_eq!(found, factory);
    // Functional again, with the values found.
    b.set(reg::CSR, USERTRIM).set(reg::CSR, FOLLOWER | USERTRIM).us(10).assert_out(1.0);
    assert_eq!(b.kinds(), []);
}

/// Section 38.3.5: "The CALOUT flag needs up to 1 ms after the trimming value
/// is changed to become steady". Table 364: it is 0 in the other modes.
#[test]
fn calout_follows_after_a_millisecond() {
    let mut b = bench();
    let right = TRAITS[0].trims[0];
    let is_set = |b: &mut Bench| b.get(reg::CSR) & CALOUT != 0;
    b.set(reg::CSR, CALIBRATING).us(995);
    assert!(!is_set(&mut b));
    assert!(is_set(b.us(6)));
    b.set(reg::OTR, right - 1).us(995);
    assert!(is_set(&mut b));
    assert!(!is_set(b.us(6)));
    // The same value again is no change, nor is a write that reads as before.
    b.set(reg::OTR, right).us(500).set(reg::OTR, right).set(reg::CSR, CALIBRATING).us(505);
    assert!(is_set(&mut b));
    // Another pair of transistors has its own value.
    b.set(reg::OTR, right - 0x100).us(1001);
    assert!(is_set(&mut b));
    b.set(reg::CSR, CALIBRATING | CALSEL).us(1001);
    assert!(!is_set(&mut b));
    b.set(reg::OTR, right).us(1001);
    assert!(is_set(&mut b));
    assert!(!is_set(b.set(reg::CSR, CALIBRATING & !OPAEN).us(1001)));
    assert!(!is_set(b.set(reg::CSR, 0).set(reg::CSR, FOLLOWER | USERTRIM)));
}

/// Section 38.3: in calibration mode, "all input and output of the OPAMP are
/// then disconnected". Section 38.5.1: "all switches opened by hardware".
#[test]
fn a_calibration_does_not_see_the_inputs() {
    let mut b = bench();
    b.set(reg::CSR, CALIBRATING).us(1100);
    assert_eq!(b.kinds(), []);
    assert_eq!(b.at("PA3"), None);
    // The amplifier starts after it.
    b.volts("PA0", 1.0).set(reg::CSR, FOLLOWER).us(9);
    assert_eq!(b.at("PA3"), None);
    b.us(2).assert_out(1.0);
}

/// Section 38.3.5: the calibration reduces the offset "to less than +/- 1.5
/// mV", and table 119 has steps of 1.25 mV at most.
#[test]
fn a_user_trimming_is_that_of_the_calibration_or_next_to_it() {
    let what = "an OPAMP with a user trimming that is not its calibration's";
    for (register, mode) in [(reg::OTR, 0), (reg::LPOTR, OPALPM)] {
        let mut b = bench();
        let right = b.get(register);
        for step in [1, 0x100] {
            for trim in [right - step, right + step] {
                b.set(register, trim).set(reg::CSR, FOLLOWER | USERTRIM | mode).set(reg::CSR, 0);
            }
            for trim in [right - 2 * step, right + 2 * step] {
                b.set(register, trim);
                assert_eq!(b.refused(reg::CSR, FOLLOWER | USERTRIM | mode), what);
                // The factory's is used without USERTRIM.
                b.set(reg::CSR, FOLLOWER | mode).set(reg::CSR, 0);
            }
            b.set(register, right);
        }
        b.set(reg::CSR, FOLLOWER | USERTRIM | mode);
        assert_eq!(b.refused(register, 0), what);
    }
}

/// Section 38.3.5: "Clear OPAHSM to 0 in OPAMPx_CSR", "Set CALON and USERTRIM
/// to 1 in OPAMPx_CSR", and OPAMODE "must be set up to 00 or 01 (PGA disable)
/// or 11 (internal follower)".
#[test]
fn a_calibration_needs_its_settings() {
    let mut b = bench();
    for (csr, what) in [
        (CALIBRATING | OPAHSM, "a calibration of an OPAMP with OPAHSM set"),
        (CALIBRATING | 0b10 << 2, "a calibration of an OPAMP with its PGA enabled"),
        (
            CALIBRATING & !USERTRIM,
            "a calibration of an OPAMP with its factory trimming (USERTRIM clear)",
        ),
    ] {
        assert_eq!(b.refused(reg::CSR, csr), what);
        assert_eq!(b.get(reg::CSR), 0);
        // All of it can be set while the amplifier is off.
        b.set(reg::CSR, csr & !OPAEN).set(reg::CSR, 0);
    }
    for mode in [0b01, 0b11] {
        b.set(reg::CSR, CALIBRATING | mode << 2);
    }
}

// ---- what it needs ----

/// Section 38.5.1: OPA_RANGE "must be set before enabling the OPAMP".
/// OPALPM: "The OPAMP must be disabled to change this configuration."
#[test]
fn what_the_settings_rule_out_is_refused() {
    let mut b = bench();
    let what = "an OPAMP on with OPA_RANGE clear, which is reserved";
    assert_eq!(b.refused(reg::CSR, FOLLOWER & !OPA_RANGE), what);
    let what = "an OPAMP without PGA and with VM_SEL 1x, which leaves its input open";
    assert_eq!(b.refused(reg::CSR, ON | 0b10 << 8), what);
    let what = "the dedicated input of an OPAMP, for which the package has no pin";
    assert_eq!(b.refused(reg::CSR, ON | 0b01 << 8), what);
    assert_eq!(b.refused(reg::CSR, PGA & !VM_SEL | 0b01 << 8), what);
    // "These bits are used only when OPAMODE = 00, 01 or 10."
    b.set(reg::CSR, FOLLOWER | 0b01 << 8);
    let what = "a change of an OPAMP's OPALPM while it is on";
    assert_eq!(b.refused(reg::CSR, FOLLOWER | OPALPM), what);
    b.set(reg::CSR, OPALPM).set(reg::CSR, FOLLOWER | OPALPM);
    b.set(reg::CSR, 0).set(reg::CSR, CALIBRATING).set(reg::CSR, CALIBRATING | OPALPM);
    assert_eq!(b.refused(reg::CSR, FOLLOWER | USERTRIM), what);
    b.set(reg::CSR, FOLLOWER | USERTRIM | OPALPM);
    assert_eq!(b.refused(reg::CSR, FOLLOWER), what);
    let what = "setting a reserved bit of an OPAMP register";
    assert_eq!(b.refused(reg::CSR, 1 << 11), what);
    assert_eq!(b.refused(reg::OTR, 1 << 5), what);
    assert_eq!(b.refused(reg::LPOTR, 1 << 13), what);
    // CALOUT is read-only.
    b.set(reg::CSR, CALOUT);
    assert_eq!(b.get(reg::CSR), 0);
}

/// Section 38.5: "These registers are only accessible by word". Section 38.3.1:
/// "The operational amplifier clock is necessary for accessing the registers",
/// and not for the amplifier. Section 38.1: there is no OPAMP2.
#[test]
fn the_registers_need_words_and_the_clock() {
    let mut b = bench();
    let narrow = "an access to OPAMP narrower than a word";
    let base = 0x4600_5000;
    assert_eq!(b.mcu.read(base, Size::Half), refusal_of_undefined(narrow));
    assert_eq!(b.mcu.write(base + 4, Size::Byte, 0), refusal_of_undefined(narrow));
    assert!(b.mcu.read(base + 0x10, Size::Word).unwrap_err().to_string().contains("OPAMP"));
    b.volts("PA0", 1.0).set(reg::CSR, FOLLOWER);
    b.put(APB3ENR, 1 << 1).us(20).assert_out(1.0);
    b.volts("PA0", 2.0).us(10).assert_out(2.0);
    let what = "OPAMP with its clock disabled in RCC_APB3ENR";
    assert_eq!(b.mcu.read(base, Size::Word), refusal_of("OPAMP", what));
}

fn refusal_of_undefined<T>(what: &'static str) -> Result<T, Fault> {
    let Err(Fault::Component { component, .. }) = refusal_of::<T>("OPAMP", what) else {
        unreachable!()
    };
    let fault = PeripheralFault::Undefined { what };
    let fault = ComponentFault::Peripheral { peripheral: "OPAMP".into(), fault };
    Err(Fault::Component { component, fault })
}

/// Section 38.3.2: "The inputs and output pins must be configured in analog
/// mode (default state) in the corresponding GPIOx_MODER register."
#[test]
fn the_pins_have_to_be_in_analog_mode() {
    let cases = [
        // The pin, OPAMP1_CSR, and whether that uses the pin.
        (0, FOLLOWER, true),
        (0, FOLLOWER | VP_SEL, false),
        (1, FOLLOWER, false),
        (1, PGA, false),
        (1, PGA & !VM_SEL, true),
        (1, ON, true),
        (3, FOLLOWER, true),
    ];
    for (pin, csr, is_used) in cases {
        let mut b = bench();
        b.allow(FindingKind::FloatingInput).allow(FindingKind::UnknownInput);
        b.or(AHB2ENR1, 1).us(1).put(GPIOA, 0xABFF_FFFF & !(0b11 << (2 * pin)));
        b.set(reg::CSR, csr);
        if is_used {
            let what = "an OPAMP on a pin that is not in analog mode (GPIOx_MODER)";
            assert_eq!(b.fault(Time::from_us(12)), what, "PA{pin}, {csr:#x}");
        } else {
            b.us(12);
        }
    }
}

/// DS14216 rev 5 table 119: VDDA is 1.60 V at least. Section 10.10.5: ASV.
#[test]
fn an_amplifier_without_vdda_is_a_fault() {
    let mut b = bench();
    b.volts("PA0", 1.0).put(PWR_SVMCR, 0).set(reg::CSR, FOLLOWER);
    let what = "an OPAMP on with VDDA isolated (ASV in PWR_SVMCR clear)";
    assert_eq!(b.fault(Time::from_us(12)), what);
    let mut b = bench();
    b.volts("PA0", 1.0).set(reg::CSR, FOLLOWER).us(12).put(PWR_SVMCR, 0);
    assert_eq!(b.fault(Time::from_us(1)), what);
    // VDDA on a net of its own, pin 13 of the LQFP64.
    let mut supply = None;
    let mut mcu = Standalone::wired(config(), |sim, rails, chip| {
        let vdda = sim.net_add("VDDA");
        supply = Some(sim.source_add(vdda, rails.gnd, 1.7));
        chip.supply("13", vdda)
    })
    .unwrap();
    mcu.load(&elf_parse(SPIN, EM_ARM).unwrap()).unwrap();
    let mut b = Bench::of(mcu);
    b.or(APB3ENR, OPAMPEN).us(1);
    b.volts("PA0", 1.65).set(reg::CSR, FOLLOWER).us(12).assert_out(1.6);
    for volts in [1.65, 1.6] {
        let now = b.mcu.sim.now();
        b.mcu.nets_mut().source_set(supply.unwrap(), volts, now);
        b.volts("PA0", 1.6).us(1).assert_out(volts - 0.1);
    }
    let now = b.mcu.sim.now();
    b.mcu.nets_mut().source_set(supply.unwrap(), 1.59, now);
    assert_eq!(b.fault(Time::from_us(1)), "an OPAMP on with VDDA below 1.6 V");
}

/// DS14216 rev 5 table 119: CMIR is 0 to VDDA.
#[test]
fn an_input_outside_the_supplies_is_a_fault() {
    for volts in [-0.1, VDDA + 0.1] {
        let mut b = bench();
        b.volts("PA0", volts).set(reg::CSR, FOLLOWER);
        let what = "an input of an OPAMP outside 0 V to VDDA";
        assert_eq!(b.fault(Time::from_us(12)), what);
    }
}

/// An input that nothing drives is a finding, once, and the output stays.
#[test]
fn a_floating_input_is_a_finding() {
    let mut b = bench();
    b.allow(FindingKind::FloatingInput).set(reg::CSR, FOLLOWER).us(12);
    assert_eq!(b.kinds(), [FindingKind::FloatingInput]);
    b.mcu.volts_set(3.2);
    b.us(1);
    assert_eq!(b.kinds(), [FindingKind::FloatingInput]);
    b.volts("PA0", 1.0).us(12).assert_out(1.0);
    assert_eq!(b.kinds(), [FindingKind::FloatingInput]);
    let mut b = bench();
    b.allow(FindingKind::FloatingInput).volts("PA0", 1.0).set(reg::CSR, ON).us(12);
    assert_eq!(b.kinds(), [FindingKind::FloatingInput]);
}

/// Section 38.3.4: "a capacitor can be connected between VOUT and VINM for
/// filtering purpose". The nets do not solve it, and name it.
#[test]
fn a_filter_is_a_fault() {
    let mut b = bench();
    let (ends, capacitance) = ([b.net("PA3"), b.net("PA1")], Capacitance::from_pf(100));
    let mut part = b.mcu.sim.component_build("C1", None);
    part.element_add(Element::Capacitor { ends, capacitance });
    b.volts("PA0", 0.5).set(reg::CSR, PGA & !VM_SEL);
    let end = b.mcu.sim.now() + Time::from_us(20);
    let fault = b.mcu.advance_to(end).unwrap_err();
    let Fault::Component { fault, .. } = fault else { panic!("{fault:?}") };
    assert!(matches!(fault, ComponentFault::Unsolved { .. }), "{fault:?}");
}

/// Table 119: ILOAD is 500 µA in normal and 100 µA in low-power mode, and with
/// the PGA 450 µA and 50 µA.
#[test]
fn a_load_beyond_the_drive_current_is_a_finding() {
    for (csr, most) in
        [(FOLLOWER, 500e-6), (FOLLOWER | OPALPM, 100e-6), (PGA, 450e-6), (PGA | OPALPM, 50e-6)]
    {
        for (part, findings) in [(0.95, 0), (1.05, 1)] {
            let mut b = bench();
            let ends = [b.net("PA3"), b.mcu.rails.gnd];
            b.allow(FindingKind::Overcurrent).resistor(ends, (2.0 / (most * part)) as u64);
            let volts = if csr & PGA == PGA { 1.0 } else { 2.0 };
            b.volts("PA0", volts).set(reg::CSR, csr).us(80);
            assert_eq!(b.kinds().len(), findings, "{csr:#x}, {part}");
        }
    }
}

/// ES0587 rev 6 section 2.9.1: with ANASWVDD clear or BOOSTEN set, "OPAMP does
/// not work properly".
#[test]
fn the_analog_switches_need_vdd() {
    for (cfgr1, findings) in [(0, 1), (BOOSTER, 1), (ON_VDD | BOOSTER, 1), (ON_VDD, 0)] {
        let mut b = bench();
        b.allow(FindingKind::Erratum).put(SYSCFG_CFGR1, cfgr1).us(1);
        b.volts("PA0", 1.0).set(reg::CSR, FOLLOWER).us(20).volts("PA0", 2.0).us(10);
        assert_eq!(b.kinds().len(), findings, "{cfgr1:#x}");
        b.put(SYSCFG_CFGR1, ON_VDD).us(1).put(SYSCFG_CFGR1, 0).us(1);
        assert_eq!(b.kinds().len(), findings + 1);
    }
}

/// Section 11.8.28: OPAMPRST is "OPAMP reset". Section 38.5: the reset values.
#[test]
fn a_reset_by_rcc_switches_the_amplifier_off() {
    let mut b = bench();
    b.set(reg::OTR, 0).set(reg::LPOTR, 0).volts("PA0", 1.0).set(reg::CSR, FOLLOWER).us(12);
    b.put(APB3RSTR, OPAMPEN).put(APB3RSTR, 0).us(1);
    assert_eq!(b.at("PA3"), None);
    assert_eq!(
        [b.get(reg::CSR), b.get(reg::OTR), b.get(reg::LPOTR)],
        [0, TRAITS[0].trims[0], TRAITS[0].trims[1]]
    );
    b.set(reg::CSR, FOLLOWER).us(12).assert_out(1.0);
}
