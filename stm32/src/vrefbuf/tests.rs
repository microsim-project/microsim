//! Tests of VREFBUF on the STM32U545, against RM0456 rev 7 chapter 36.

use microsim_core::sim::Time;
use microsim_core::sim::net::SourceId;
use microsim_core::units::Capacitance;
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::*;
use crate::adc::u5::tests::what;
use crate::rcc::u5::tests::{chip, pass, refusal_of, spin};
use crate::stm32u545::{Standalone, part};
use crate::{Config, Param};

const VREFBUF: u32 = 0x4600_7400;
const APB3ENR: u32 = 0x4602_0CA8;
const APB3RSTR: u32 = 0x4602_0C80;
const VREFEN: u32 = 1 << 20;

const PWR_SVMCR: u32 = 0x4602_0810;
const ASV: u32 = 1 << 30;

fn clocked() -> Standalone {
    let mut mcu = chip();
    mcu.write(APB3ENR, Size::Word, VREFEN).unwrap();
    mcu
}

fn csr(mcu: &mut Standalone) -> u32 {
    mcu.read(VREFBUF, Size::Word).unwrap()
}

/// Section 36.5.1: HIZ is set after a reset, and VRS can be written with ENVR
/// clear. VRR is read-only.
#[test]
fn the_buffer_is_off_after_a_reset() {
    let mut mcu = clocked();
    assert_eq!(csr(&mut mcu), 0b10);
    for vrs in 0..4 {
        mcu.write(VREFBUF, Size::Word, vrs << 4 | VRR | HIZ).unwrap();
        assert_eq!(csr(&mut mcu), vrs << 4 | HIZ);
    }
    mcu.write(APB3RSTR, Size::Word, VREFEN).unwrap();
    mcu.write(APB3RSTR, Size::Word, 0).unwrap();
    assert_eq!(csr(&mut mcu), HIZ);
}

/// DS14216 rev 5 section 3.27: "The VREF+ pin is double-bonded with VDDA on
/// some packages. In these packages the internal voltage reference buffer is
/// not available." The LQFP64 is one (figure 11).
#[test]
fn the_buffer_is_not_available_on_the_package() {
    let buffer = "the voltage reference buffer (VREFBUF_CSR ENVR), which the package does not \
                  have, as VREF+ is on the pin of VDDA";
    let ground = "pulling VREF+ to ground (VREFBUF_CSR HIZ clear), which is on the pin of VDDA";
    let reserved = "setting a reserved bit of VREFBUF_CSR";
    let trim = "the trimming of the voltage reference buffer (VREFBUF_CCR)";
    let narrow = "an access to VREFBUF narrower than a word";
    let mut mcu = clocked();
    for (value, what) in [
        (0b01, buffer),
        (0b11, buffer),
        (0b00, ground),
        (1 << 2 | HIZ, reserved),
        (0b100 << 4 | HIZ, reserved),
    ] {
        assert_eq!(mcu.write(VREFBUF, Size::Word, value), refusal_of("VREFBUF", what));
    }
    assert_eq!(mcu.read(VREFBUF + CCR, Size::Word), refusal_of("VREFBUF", trim));
    assert_eq!(mcu.write(VREFBUF + CCR, Size::Word, 0), refusal_of("VREFBUF", trim));
    assert_eq!(mcu.read(VREFBUF, Size::Half), refusal_of("VREFBUF", narrow));
    assert!(mcu.read(VREFBUF + 8, Size::Word).is_err());
    let clock = "VREFBUF with its clock disabled in RCC_APB3ENR";
    mcu.write(APB3ENR, Size::Word, 0).unwrap();
    assert_eq!(mcu.read(VREFBUF, Size::Word), refusal_of("VREFBUF", clock));
}

/// An STM32U545VET on 3.3 V, whose pin 21 is VREF+, with what the test puts
/// on it.
struct Bench {
    mcu: Standalone,
    vref: NetId,
    vdda: SourceId,
}

/// The board with a capacitor of `load` nanofarads on VREF+, if it is not 0,
/// and a source of `volts` on it.
fn board(load: u64, volts: Option<f64>) -> Bench {
    let part = Box::leak(Box::new(part("STM32U545VET").unwrap()));
    let config = Config::new(part).params(Param::Typical).skip_start_up();
    let mut nets = None;
    let mut mcu = Standalone::wired(config, |sim, rails, chip| {
        let [vref, vdda] = ["REF", "ANALOG"].map(|name| sim.net_add(name));
        if load != 0 {
            let (ends, capacitance) = ([vref, rails.gnd], Capacitance::from_pf(load * 1000));
            sim.component_build("C1", None).element_add(Element::Capacitor { ends, capacitance });
        }
        if let Some(volts) = volts {
            sim.source_add(vref, rails.gnd, volts);
        }
        nets = Some((vref, sim.source_add(vdda, rails.gnd, 3.3)));
        chip.supply("21", vref).supply("22", vdda)
    })
    .unwrap();
    spin(&mut mcu);
    mcu.volts_set(3.3);
    let (vref, vdda) = nets.unwrap();
    let mut b = Bench { mcu, vref, vdda };
    let enables =
        [(APB3ENR, VREFEN | 1 << 1), (AHB3ENR, 1 << 2 | 1 << 5 | 1 << 6), (AHB2ENR1, 1 | 1 << 10)];
    for (address, bits) in enables {
        let enabled = b.mcu.read(address, Size::Word).unwrap();
        b.put(address, enabled | bits);
    }
    b.us(1).put(PWR_SVMCR, ASV).us(1);
    b
}

const AHB2ENR1: u32 = 0x4602_0C8C;
const AHB3ENR: u32 = 0x4602_0C94;
const DAC: u32 = 0x4602_1800;

impl Bench {
    #[track_caller]
    fn put(&mut self, address: u32, value: u32) -> &mut Self {
        self.mcu.write(address, Size::Word, value).unwrap();
        self
    }

    fn us(&mut self, time: u64) -> &mut Self {
        pass(&mut self.mcu, Time::from_us(time));
        self
    }

    fn volts(&self) -> Option<f64> {
        self.mcu.nets().voltage(self.vref, self.mcu.rails.gnd)
    }

    #[track_caller]
    fn refused(&mut self, value: u32) -> &'static str {
        what(self.mcu.write(VREFBUF, Size::Word, value).unwrap_err())
    }
}

/// Table 351, and DS14216 rev 5 table 117: the typical voltages of VRS, and
/// tSTART with 1.1 µF, 240 µs, after which VRR is set.
#[test]
fn the_buffer_drives_vref_after_its_start_up_time() {
    for (vrs, volts) in [(0, 1.5), (1, 1.8), (2, 2.048), (3, 2.5)] {
        let mut b = board(1100, None);
        assert_eq!(b.volts(), None);
        let on = vrs << 4 | ENVR;
        b.put(VREFBUF, on).us(238);
        assert_eq!((b.volts(), csr(&mut b.mcu)), (None, on));
        assert_eq!(b.mcu.nets().level(b.vref), Level::Unknown, "on its way");
        b.us(4);
        assert!((b.volts().unwrap() - volts).abs() < 1e-6, "{:?}", b.volts());
        assert_eq!(csr(&mut b.mcu), on | VRR);
        // "VREFBUF buffer off", and "VREF+ pin input mode".
        b.put(VREFBUF, vrs << 4 | HIZ).us(1);
        assert_eq!((b.volts(), csr(&mut b.mcu)), (None, vrs << 4 | HIZ));
    }
}

/// DS14216 rev 5 table 117: 110 µs with 0.5 µF, and 320 µs with 1.5 µF, from
/// each time that the buffer is switched on. In between, the times are those of
/// the next larger capacitor that the table has.
#[test]
fn the_start_up_time_is_that_of_the_capacitor() {
    for (load, time) in [(500, 110), (501, 240), (1000, 240), (1101, 320), (1500, 320)] {
        let mut b = board(load, None);
        for _ in 0..2 {
            b.put(VREFBUF, ENVR).us(time - 2);
            assert_eq!(csr(&mut b.mcu), ENVR, "{load}");
            // The same again does not start it anew.
            b.put(VREFBUF, ENVR).us(4);
            assert_eq!(csr(&mut b.mcu), ENVR | VRR, "{load}");
            b.put(VREFBUF, HIZ).us(1);
        }
    }
    for load in [499, 1501] {
        let mut b = board(load, None);
        assert_eq!(b.refused(ENVR), "VREFBUF with a load capacitor outside 0.5 to 1.5 µF");
    }
}

/// DS14216 rev 5 table 117: CL is 0.5 µF at least. One to another net than
/// ground is none.
#[test]
fn the_buffer_without_a_capacitor_is_a_finding() {
    let mut b = board(0, None);
    let ends = [b.vref, b.mcu.pad("PA0").unwrap()];
    let capacitance = Capacitance::from_pf(1_000_000);
    let mut c1 = b.mcu.sim.component_build("C1", None);
    c1.element_add(Element::Capacitor { ends, capacitance });
    let fault = b.mcu.write(VREFBUF, Size::Word, ENVR).unwrap_err();
    let Fault::Component { fault: ComponentFault::Finding { kind, net, .. }, .. } = fault else {
        panic!("{fault}");
    };
    assert_eq!(kind, FindingKind::LoadCapacitor);
    assert_eq!(net.as_deref(), Some("REF"));
}

/// Table 351: with ENVR and HIZ clear, "VREF+ pin pulled-down to VSSA".
#[test]
fn the_buffer_can_pull_vref_to_ground() {
    let mut b = board(1000, None);
    b.put(VREFBUF, 0).us(1);
    assert_eq!(b.volts(), Some(0.0));
    b.put(VREFBUF, HIZ).us(1);
    assert_eq!(b.volts(), None);
}

/// Section 36.5.1: VRS changes "only when the VREFBUF is disabled". DS14216 rev
/// 5 table 117: the least VDDA of the normal mode by VRS. Table 351 has a hold
/// mode, of which nobody says how the voltage falls.
#[test]
fn the_buffer_has_its_limits() {
    let mut b = board(1000, None);
    b.put(VREFBUF, ENVR);
    let changed = "another voltage for VREFBUF (VREFBUF_CSR VRS) while it is on";
    assert_eq!(b.refused(1 << 4 | ENVR), changed);
    assert_eq!(b.refused(ENVR | HIZ), "the hold mode of VREFBUF (VREFBUF_CSR ENVR and HIZ)");
    // Switched on in two steps, the buffer has nothing to hold in the first.
    b.put(VREFBUF, HIZ).put(VREFBUF, ENVR | HIZ).us(400);
    assert_eq!((b.volts(), csr(&mut b.mcu)), (None, ENVR | HIZ));
    b.put(VREFBUF, ENVR).us(400);
    assert_eq!(csr(&mut b.mcu), ENVR | VRR);

    let degraded = "the degraded mode of VREFBUF, with VDDA too low for its voltage";
    for (vrs, least) in [(0, 1.8), (1, 2.1), (2, 2.4), (3, 2.8)] {
        let mut b = board(1000, None);
        b.mcu.sim.source_set(b.vdda, least - 0.01);
        assert_eq!(b.refused(vrs << 4 | ENVR), degraded);
        b.mcu.sim.source_set(b.vdda, least);
        b.put(VREFBUF, vrs << 4 | ENVR);
    }
    let mut b = board(1000, None);
    b.put(PWR_SVMCR, 0);
    let isolated = "VREFBUF on with VDDA isolated (ASV in PWR_SVMCR clear)";
    assert_eq!(b.refused(ENVR), isolated);
}

/// Section 36.5: a reset of the peripheral switches the buffer off.
#[test]
fn a_reset_switches_the_buffer_off() {
    let mut b = board(1000, None);
    b.put(VREFBUF, ENVR).us(400).put(APB3RSTR, VREFEN).put(APB3RSTR, 0).us(1);
    assert_eq!((b.volts(), csr(&mut b.mcu)), (None, HIZ));
}

/// RM0456 rev 7 section 35.4.5: the output of the DAC is VREF+ × DOR / 4096.
/// Without the buffer (MODE 010) it reaches VREF+. DS14216 rev 5 table 115:
/// VREF+ is 1.6 V to VDDA.
#[test]
fn the_dac_runs_from_vref() {
    let on = |b: &mut Bench| {
        b.put(DAC + 0x3C, 0b010).put(DAC + 0x08, 2048).put(DAC, 1);
    };
    let pa4 = |b: &Bench| {
        let pin = b.mcu.pad("PA4").unwrap();
        b.mcu.nets().voltage(pin, b.mcu.rails.gnd).unwrap()
    };
    let mut b = board(1000, None);
    b.put(VREFBUF, 3 << 4 | ENVR).us(400);
    on(&mut b);
    b.us(20);
    assert!((pa4(&b) - 1.25).abs() < 1e-5, "{}", pa4(&b));

    let fault = |b: &mut Bench| {
        let until = b.mcu.sim.now() + Time::from_us(20);
        what(b.mcu.advance_to(until).unwrap_err())
    };
    for (volts, why) in [
        (None, "the DAC with no voltage known for VREF+"),
        (Some(1.59), "the DAC on with VREF+ below 1.6 V"),
        (Some(3.31), "the DAC on with VREF+ above VDDA"),
    ] {
        let mut b = board(1000, volts);
        on(&mut b);
        assert_eq!(fault(&mut b), why);
    }
}

/// The output follows VREF+ when that moves.
#[test]
fn the_dac_follows_vref() {
    let mut b = board(1000, None);
    let gnd = b.mcu.rails.gnd;
    let source = b.mcu.sim.source_add(b.vref, gnd, 3.0);
    b.put(DAC + 0x3C, 0b010).put(DAC + 0x08, 2048).put(DAC, 1).us(20);
    b.mcu.sim.source_set(source, 2.0);
    b.us(20);
    let pin = b.mcu.pad("PA4").unwrap();
    let volts = b.mcu.nets().voltage(pin, gnd).unwrap();
    assert!((volts - 1.0).abs() < 1e-5, "{volts}");
}
