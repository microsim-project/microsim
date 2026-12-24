//! LED controller tests against the PY32F030 Reference Manual V1.6 ("RM"), on
//! [`crate::testing`]'s bench.
//!
//! PCLK runs at 8 MHz, as HCLK does.

use microsim_core::sim::net::{Element, Level};
use microsim_core::units::Resistance;

use super::*;
use crate::testing::{Bench, RCC_CFGR};

const LED: u32 = 0x4000_2400;
const RCC_APBENR2: u32 = 0x4002_1040;
/// The LED controller's interrupt. RM section 12.1.3.
const IRQ: u32 = 30;
/// The pins of COM0 to COM3 as AF6, and of the segments A to G and the point as
/// AF3. PY32F030 Datasheet V1.8 sections 3.1 and 3.2.
const COM_PINS: [&str; 4] = ["PA15", "PB3", "PB4", "PB5"];
const SEGMENT_PINS: [&str; 8] = ["PB8", "PA0", "PA1", "PA2", "PA3", "PA4", "PA5", "PA6"];
const DIGITS: [u32; 4] = [0x3F, 0x86, 0x5B, 0xCF];
const RCC_IOPENR: u32 = 0x4002_1034;
/// The digit that is lit while none is.
const NONE: (u32, u32) = (0b1111, 0);

mod gate;

/// The bench from cycle 100, with the controller's pins set up and a digit in
/// each LED_DRx.
fn bench() -> Bench {
    let mut b = Bench::new(LED).enable(RCC_APBENR2, 1 << 23);
    route(&mut b);
    b.at(100);
    for (offset, digit) in (reg::DR0..).step_by(4).zip(DIGITS) {
        b.set(offset, digit);
    }
    b
}

/// Set up the controller's pins.
fn route(b: &mut Bench) {
    b.mcu.write(RCC_IOPENR, Size::Word, 0b11).unwrap();
    let (gpioa, gpiob) = (0x5000_0000, 0x5000_0400);
    // PA0 to PA6 and PA15 in alternate function mode, PA13 and PA14 as after
    // reset, and PB3, PB4, PB5 and PB8.
    for (address, value) in [
        (gpioa + 0x20, 0x0333_3333),
        (gpioa + 0x24, 0x6000_0000),
        (gpioa, 0xABFF_EAAA),
        (gpiob + 0x20, 0x0066_6000),
        (gpiob + 0x24, 0x0000_0003),
        (gpiob, 0xFFFE_FABF),
    ] {
        b.mcu.write(address, Size::Word, value).unwrap();
    }
}

/// The levels of the COM pins and of the segments' pins, one bit each.
fn shown(b: &Bench) -> (u32, u32) {
    let levels = |pins: &[&str]| {
        pins.iter().enumerate().fold(0, |bits, (bit, pin)| {
            bits | u32::from(b.mcu.nets().level(b.mcu.pad(pin).unwrap()) == Level::High) << bit
        })
    };
    (levels(&COM_PINS), levels(&SEGMENT_PINS))
}

/// What the pins show while `digit` is lit.
fn lit(digit: usize) -> (u32, u32) {
    (0b1111 & !(1 << digit), DIGITS[digit])
}

/// RM figure 16-3: the COMs go low in turn, each for T1, with T2 between them.
/// Section 16.3.1, LED_COM_SEL: one to four digits. Section 16.3.4: the bits of
/// LED_DRx are the segments A to G and the point.
#[test]
fn the_digits_light_up_in_turn() {
    for digits in 1..=4 {
        let mut b = bench();
        b.set(reg::TR, 5 << 8 | 20).set(reg::CR, (digits - 1) << 1 | LEDON);
        for turn in 0..2 * digits {
            let start = 100 + 25 * u64::from(turn);
            let digit = (turn % digits) as usize;
            // The port passes a change on in the cycle after it.
            for (cycle, expected) in
                [(start + 1, lit(digit)), (start + 19, lit(digit)), (start + 21, NONE)]
            {
                b.at(cycle);
                assert_eq!(shown(&b), expected, "{digits} digits, turn {turn}, at {cycle}");
            }
        }
    }
}

/// RM section 16.3.2: "fLED = fPCLK/(PR+1)".
#[test]
fn the_times_count_pclk_divided_by_pr_plus_1() {
    for (pr, ppre, period) in [(0, 0, 1), (9, 0, 10), (255, 0, 256), (9, 0b100, 20)] {
        let mut b = bench();
        b.mcu.write(RCC_CFGR, Size::Word, ppre << 12).unwrap();
        b.set(reg::PR, pr).set(reg::TR, 2 << 8 | 3).set(reg::CR, LEDON);
        b.at(100 + 3 * period - 1);
        assert_eq!(b.read(reg::IR), 0, "PR {pr}, PPRE {ppre:#b}");
        assert_eq!(b.at(100 + 3 * period).read(reg::IR), FLAG, "PR {pr}, PPRE {ppre:#b}");
        b.set(reg::IR, FLAG).at(100 + 8 * period - 1);
        assert_eq!(b.read(reg::IR), 0, "PR {pr}, PPRE {ppre:#b}");
        assert_eq!(b.at(100 + 8 * period).read(reg::IR), FLAG, "PR {pr}, PPRE {ppre:#b}");
    }
}

/// RM section 16.3.8: FLAG is "Set by hardware and cleared by software writing
/// 1". Section 16.3.1: IE enables the interrupt.
#[test]
fn the_end_of_a_digit_requests_the_interrupt() {
    for ie in [0, IE] {
        let mut b = bench();
        b.set(reg::TR, 5 << 8 | 20).set(reg::CR, ie | LEDON);
        assert!(!b.at(120).requests(IRQ));
        assert_eq!(b.at(121).requests(IRQ), ie != 0);
        assert_eq!(b.set(reg::IR, 0).read(reg::IR), FLAG);
        assert_eq!(b.set(reg::IR, FLAG).read(reg::IR), 0);
        assert!(!b.at(122).requests(IRQ));
    }
}

/// RM section 16.2: "The software selects the digital tube to be lit by writing
/// the LED_DRx register."
#[test]
fn a_write_of_the_data_shows_while_the_digit_is_lit() {
    let mut b = bench();
    b.set(reg::TR, 5 << 8 | 20).set(reg::CR, LEDON).at(110);
    b.set(reg::DR0, 0x77).set(reg::DR1, 0xFF).at(112);
    assert_eq!(shown(&b), (0b1110, 0x77));
}

/// RM section 16.3.3: "T2 cannot be 0, otherwise the hardware will not start
/// the scan sequence."
#[test]
fn nothing_lights_up_with_t2_at_0() {
    let mut b = bench();
    b.set(reg::TR, 20).set(reg::CR, LEDON);
    for cycle in [101, 150, 1000] {
        assert_eq!(b.at(cycle).read(reg::IR), 0);
        assert_eq!(shown(&b), NONE);
    }
}

/// LEDON switches the scan off, and starts it again from the first digit.
#[test]
fn a_scan_starts_with_the_first_digit() {
    let mut b = bench();
    b.set(reg::TR, 5 << 8 | 20).set(reg::CR, 0b11 << 1 | LEDON).at(130);
    assert_eq!(shown(&b), lit(1));
    b.set(reg::CR, 0b11 << 1).at(132);
    assert_eq!(shown(&b), NONE);
    b.set(reg::IR, FLAG).at(500);
    assert_eq!((shown(&b), b.read(reg::IR)), (NONE, 0));
    b.set(reg::CR, 0b11 << 1 | LEDON).at(502);
    assert_eq!(shown(&b), lit(0));
    // Off and on within a cycle.
    b.at(530).set(reg::CR, 0b11 << 1).set(reg::CR, 0b11 << 1 | LEDON).at(532);
    assert_eq!(shown(&b), lit(0));
    assert_eq!(b.set(reg::IR, FLAG).at(549).read(reg::IR), 0);
    assert_eq!(b.at(550).read(reg::IR), FLAG);
}

/// RM section 16.3: the bits that are not reserved.
#[test]
fn registers_read_back_what_was_written() {
    let mut b = bench();
    for (offset, bits) in [
        (reg::CR, 0x100E),
        (reg::PR, 0xFF),
        (reg::TR, 0xFFFF),
        (reg::DR0, 0xFF),
        (reg::DR1, 0xFF),
        (reg::DR2, 0xFF),
        (reg::DR3, 0xFF),
    ] {
        assert_eq!(b.set(offset, bits).read(offset), bits, "{offset:#x}");
        assert_eq!(b.set(offset, 0).read(offset), 0, "{offset:#x}");
    }
}

/// What the manual does not say is refused by name.
#[test]
fn what_is_not_modelled_is_refused() {
    for (offset, bit) in [(reg::CR, 4), (reg::PR, 8), (reg::TR, 16), (reg::DR3, 8), (reg::IR, 1)] {
        let text = bench().refused(offset, 1 << bit);
        assert!(text.contains("a reserved bit"), "{offset:#x}: {text}");
    }
    let mut b = bench();
    b.set(reg::TR, 1 << 8);
    assert!(b.refused(reg::CR, LEDON).contains("T1 at 0"));
    b.set(reg::TR, 1 << 8 | 1).set(reg::CR, LEDON);
    // As HAL_LED_Init does it again.
    b.set(reg::PR, 0).set(reg::TR, 1 << 8 | 1);
    for (offset, value, what) in [
        (reg::PR, 1, "LED_PR while LEDON is set"),
        (reg::TR, 1 << 8 | 2, "LED_TR while LEDON is set"),
        (reg::CR, 1 << 1 | LEDON, "LED_COM_SEL while LEDON is set"),
    ] {
        let text = b.refused(offset, value);
        assert!(text.contains(what), "{text}");
    }
    let text = Bench::new(LED).unreadable(reg::CR);
    assert!(text.contains("the LED controller with its clock disabled"), "{text}");
}

/// The resistance in ohms, to a hundredth, that COM0's pin sinks through while
/// the first digit is lit, with `cr` and with `speed` as its field of
/// GPIO_OSPEEDR.
fn com0(cr: u32, speed: u32) -> f64 {
    let mut b = bench();
    let (pin, rails) = (b.mcu.pad("PA15").unwrap(), b.mcu.rails);
    let resistance = Resistance::from_ohms(100);
    let mut r1 = b.mcu.sim.build_component("R1", None).on(rails);
    r1.add_element(Element::Resistor { ends: [rails.vcc, pin], resistance });
    let ospeedr = b.mcu.read(0x5000_0008, Size::Word).unwrap();
    b.mcu.write(0x5000_0008, Size::Word, ospeedr | speed << 30).unwrap();
    b.set(reg::TR, 0x0A0A);
    b.set(reg::CR, cr | LEDON);
    assert_eq!(b.mcu.nets().level(pin), Level::Low);
    let [at, vcc] = [pin, rails.vcc].map(|net| b.mcu.sim.voltage(net, rails.gnd).unwrap());
    (10_000.0 * at / (vcc - at)).round() / 100.0
}

/// RM section 16.3.1: with EHS, the OSPEEDR of a pin that is a COM selects a
/// "current sink capacity" of 20, 40, 60 or 80 mA. PY32F030 Datasheet V1.8
/// table 5-23: VOL is 0.7 V at each of them from 2.7 V. Without EHS a pin is no
/// "LED COM output", and has the 0.4 V at 8 mA of the others.
#[test]
fn ehs_has_ospeedr_select_the_current_of_a_com() {
    assert_eq!([0, 1, 2, 3].map(|speed| com0(EHS, speed)), [35.0, 17.5, 11.67, 8.75]);
    assert_eq!([0, 3].map(|speed| com0(0, speed)), [50.0; 2]);
}
