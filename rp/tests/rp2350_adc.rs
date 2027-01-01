//! The RP2350's ADC: its inputs in each package, its supply, its interrupt and
//! erratum RP2350-E9.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8. What it has in common with the RP2040's has tests of its own
//! in `src/adc/tests.rs`.

use microsim_core::FindingKind;
use microsim_core::chip::oscillator::{self, Pins};
use microsim_core::sim::net::{Crystal, Element, NetId};
use microsim_core::sim::{Sim, Time};
use microsim_core::units::{Capacitance, Frequency, Resistance};
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_riscv::Size::Word;
use microsim_rp::rp2350::{Config, Mcu, Standalone, Stop};

use crate::rp2350::{CLR, SET, asm, config, unmodelled, with, x};

const RESETS: u32 = 0x4002_0000;
/// ADC, IO_BANK0 and PADS_BANK0 in RESET (table 567).
const PERIPHERALS: u32 = 1 | 1 << 6 | 1 << 9;
const CLK_ADC_CTRL: u32 = 0x4001_006C;
const PADS_BANK0: u32 = 0x4003_8000;

const ADC: u32 = 0x400A_0000;
const CS: u32 = ADC;
const RESULT: u32 = ADC + 0x04;
const FCS: u32 = ADC + 0x08;
const FIFO: u32 = ADC + 0x0C;

// CS (table 1174).
const EN: u32 = 1 << 0;
const TS_EN: u32 = 1 << 1;
const START_ONCE: u32 = 1 << 2;
const START_MANY: u32 = 1 << 3;
const READY: u32 = 1 << 8;
const AINSEL: u32 = 12;
const RROBIN: u32 = 16;

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Word, value).unwrap();
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

fn wait(mcu: &mut Standalone, us: u64) {
    mcu.advance_to(mcu.now() + Time::from_us(us)).unwrap();
}

/// Bring the ADC of `mcu`, which runs a loop, out of reset and have it ready.
/// Its clock is a crystal's 48 MHz.
fn start(mut mcu: Standalone) -> Standalone {
    let [input, output] = ["XIN", "XOUT"].map(|pin| mcu.pad(pin).unwrap());
    let pins = Pins { input, output, ground: mcu.rails.gnd };
    let mut y1 = mcu.sim.component_build("Y1", None);
    let crystal = Crystal::new(Frequency::from_mhz(48));
    oscillator::crystal_add(&mut y1, pins, crystal, Capacitance::from_pf(15));
    mcu.load(&elf_parse(asm!("1: addi a0, a0, 1\nj 1b"), EM_RISCV).unwrap()).unwrap();
    // XOSC, in its range of 25 to 60 MHz (table 610).
    write(&mut mcu, 0x4004_800C, 1);
    write(&mut mcu, 0x4004_8000, 0xFA_BAA2);
    wait(&mut mcu, 100);
    // AUXSRC 3 is the crystal (table 603).
    write(&mut mcu, CLK_ADC_CTRL, 3 << 5);
    write(&mut mcu, CLK_ADC_CTRL, 1 << 11 | 3 << 5);
    write(&mut mcu, RESETS + CLR, PERIPHERALS);
    write(&mut mcu, CS, EN | TS_EN);
    wait(&mut mcu, 1);
    assert_eq!(read(&mut mcu, CS), EN | TS_EN | READY);
    mcu
}

fn chip(config: Config) -> Standalone {
    start(Standalone::new(config).unwrap())
}

/// Put `volts` on `pin`.
fn supply(mcu: &mut Standalone, pin: &str, volts: f64) {
    let (net, gnd) = (mcu.pad(pin).unwrap(), mcu.rails.gnd);
    mcu.sim.source_add(net, gnd, volts);
}

/// Convert `input` once, and return the result.
fn convert(mcu: &mut Standalone, input: u32) -> u32 {
    write(mcu, CS, EN | TS_EN | input << AINSEL | START_ONCE);
    wait(mcu, 3);
    assert_ne!(read(mcu, CS) & READY, 0);
    read(mcu, RESULT)
}

/// The nearest code to `volts` of 3.3 V.
fn code(volts: f64) -> u32 {
    (volts / 3.3 * 4096.0).round() as u32
}

/// Table 1171: the RP2350A has channels 0 to 3 on GPIO26 to GPIO29. Table 1172:
/// the RP2350B has channels 0 to 7 on GPIO40 to GPIO47.
#[test]
fn each_channel_converts_its_pin() {
    for (part, first, count) in [("RP2350A", 26, 4), ("RP2350B", 40, 8)] {
        let mut mcu = chip(config().part(part));
        let volts = |channel| 0.3 + 0.35 * f64::from(channel);
        for channel in 0..count {
            supply(&mut mcu, &format!("GPIO{}", first + channel), volts(channel));
        }
        for channel in 0..count {
            assert_eq!(convert(&mut mcu, channel), code(volts(channel)), "{part} {channel}");
        }
    }
}

/// Section 12.4.6: the sensor is "connected to the fifth ADC channel
/// (AINSEL=4) on QFN-60 or the ninth ADC channel (AINSEL=8) on QFN-80", and "At
/// 3.3 V, a value of 891 returned by the ADC corresponds to a temperature of
/// 20.1°C".
#[test]
fn the_channel_after_the_pins_is_the_temperature_sensor() {
    for (part, channel) in [("RP2350A", 4), ("RP2350B", 8)] {
        let mut mcu = chip(config().part(part).temperature(20.1));
        assert_eq!(convert(&mut mcu, channel), 891, "{part}");
        let mut mcu = chip(config().part(part));
        let started = CS + SET;
        write(&mut mcu, CS, EN | TS_EN | channel << AINSEL);
        write(&mut mcu, started, START_ONCE);
        let (peripheral, what) = unmodelled(mcu.advance_to(mcu.now() + Time::from_us(3)));
        assert_eq!(peripheral, "ADC");
        assert!(what.contains("without a temperature"), "{what}");
    }
}

/// Table 1174, of AINSEL: "only ADC channels which are bonded are available".
/// It does not say what the others are.
#[test]
fn a_channel_that_the_package_does_not_have_is_not_modelled() {
    for (part, last) in [("RP2350A", 4), ("RP2350B", 8)] {
        let mut mcu = chip(config().part(part));
        let ainsel = (0..16).map(|channel| (channel, channel << AINSEL));
        let rrobin = (0..9).map(|channel| (channel, 1 << (RROBIN + channel)));
        for (channel, cs) in ainsel.chain(rrobin) {
            let written = mcu.write(CS, Word, EN | TS_EN | cs);
            if channel <= last {
                assert_eq!(written, Ok(()), "{part} {cs:#x}");
                assert_eq!(read(&mut mcu, CS), EN | TS_EN | READY | cs, "{part}");
            } else {
                let what = "an input that the ADC does not have";
                assert_eq!(unmodelled(written), ("ADC".into(), what), "{part} {cs:#x}");
            }
        }
    }
}

/// Section 12.4.3.3: AINSEL "automatically cycles to the next input whose
/// corresponding bit is set in RROBIN", through all nine of them.
#[test]
fn the_round_robin_has_the_inputs_of_the_rp2350b() {
    let mut mcu = chip(config().part("RP2350B").temperature(20.1));
    supply(&mut mcu, "GPIO40", 0.5);
    supply(&mut mcu, "GPIO47", 1.5);
    write(&mut mcu, FCS, 1);
    write(&mut mcu, CS, EN | TS_EN | 0x181 << RROBIN | START_MANY);
    // 2 us each (section 12.4.3).
    wait(&mut mcu, 9);
    let samples = [(); 4].map(|()| read(&mut mcu, FIFO));
    assert_eq!(samples, [code(0.5), code(1.5), 891, code(0.5)]);
}

/// Section 12.4.3.7: "RP2350 separates the ADC supply out on its own pin".
/// Section 1.2.1: ADC_AVDD is pin 44 of the RP2350A and 59 of the RP2350B.
#[test]
fn the_adc_measures_against_adc_avdd() {
    for (part, pin, input) in [("RP2350A", "44", "GPIO26"), ("RP2350B", "59", "GPIO40")] {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let avdd = sim.net_add("ADC_VREF");
        sim.source_add(avdd, rails.gnd, 3.0);
        let chip = Mcu::builder("U1", config().part(part)).supply(pin, avdd);
        let id = chip.rails(rails).build(&mut sim).unwrap();
        let mut mcu = start(Standalone { sim, id, rails });
        supply(&mut mcu, input, 1.5);
        assert_eq!(convert(&mut mcu, 0), 2048, "{part}");
    }
}

/// An RP2350A of `revision` with a divider of two resistors of 10 kohm on
/// GPIO26, whose pad has the control `pad`.
fn divided(revision: &str, pad: u32) -> Standalone {
    let mut mcu = chip(config().revision(revision).unwrap());
    let (net, rails) = (mcu.pad("GPIO26").unwrap(), mcu.rails);
    let mut divider = mcu.sim.component_build("R1", None).on(rails);
    let mut resistor = |to: NetId| {
        let resistance = Resistance::from_ohms(10_000);
        divider.element_add(Element::Resistor { ends: [net, to], resistance });
    };
    resistor(rails.vcc);
    resistor(rails.gnd);
    write(&mut mcu, PADS_BANK0 + 4 + 4 * 26, pad);
    mcu.sim.allow(FindingKind::UnknownInput);
    mcu
}

/// Erratum RP2350-E9, section D.5.1: with the input enabled and "the voltage on
/// the pad [...] within the undefined logic region", an A2's pad sources
/// "typically around 120uA", which moves the voltage of a divider. Section 12.4
/// has the firmware set "IE low and OD high" for an ADC input.
#[test]
fn the_leakage_of_an_enabled_input_disturbs_a_conversion_on_revision_a2() {
    const IE: u32 = 1 << 6;
    const OD: u32 = 1 << 7;
    for (revision, pad, findings) in [("A2", IE, 1), ("A2", OD, 0), ("A4", IE, 0)] {
        let mut mcu = divided(revision, pad);
        assert_eq!(convert(&mut mcu, 0), 2048, "{revision} {pad:#x}");
        assert_eq!(mcu.sim.findings().len(), findings, "{revision} {pad:#x}");
    }
    // A supply overcomes it.
    let mut mcu = divided("A2", IE);
    supply(&mut mcu, "GPIO26", 1.65);
    assert_eq!(convert(&mut mcu, 0), 2048);
    assert!(mcu.sim.findings().is_empty());
}

/// Table 95: ADC_IRQ_FIFO is interrupt 35.
#[test]
fn the_adc_has_its_interrupt() {
    let mut mcu = with(asm!(
        "
        .equ MEIPA, 0xBE1
        li t0, 0x40023000           # RESET, at the alias that clears
        li t1, 1
        sw t1, 0(t0)
        li t0, 0x400a0000
        sw t1, 0x1C(t0)             # INTF
        nop
        nop
        li t3, 2                    # The window of interrupts 32 to 47.
        csrrs a0, MEIPA, t3
        j .
        "
    ));
    assert_eq!(mcu.run(20_000), Ok(Stop::Halted));
    assert_eq!(x(&mcu, 10) >> 16, 1 << 3);
}
