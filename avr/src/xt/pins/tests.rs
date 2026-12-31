//! What the pins do that the ATtiny1616 and ATtiny1617 have and the ATtiny1614
//! has not: those of port C, and PB4 to PB7. The test bench writes the
//! registers, as the program would. Section and table numbers are
//! DS40002204A's.

use microsim_asm::avr_asm;
use microsim_core::param::Param;
use microsim_core::sim::net::Drive::{self, High, Low};
use microsim_core::sim::net::Level;
use microsim_core::units::Voltage;

use crate::xt::Description;
use crate::xt::chip::Config;
use crate::xt::testing::{Bench, assert_fault};
use crate::{attiny1616, attiny1617};

const ASYNCCH2: u32 = 0x184;
const SYNCCH0: u32 = 0x18A;
const EVOUT2: u32 = 0x19C;
const EVOUT0: u32 = 0x19A;
const PORTMUX_CTRLA: u32 = 0x200;
const PORTMUX_CTRLB: u32 = 0x201;
const PORTMUX_CTRLC: u32 = 0x202;
const PORTMUX_CTRLD: u32 = 0x203;
const PORTA_DIR: u32 = 0x400;
const PORTB_DIR: u32 = 0x420;
const PORTC_DIR: u32 = 0x440;
const CCL: u32 = 0x1C0;
const ADC1: u32 = 0x640;
const AC0: u32 = 0x680;
const SPI0: u32 = 0x820;
const TCA0: u32 = 0xA00;
const TCB0: u32 = 0xA40;
const TCD0: u32 = 0xA80;

const IDLE: &[u8] = avr_asm!(mcu = "attiny1617", "rjmp .-2");

fn config(device: &'static Description) -> Config {
    Config::new(device).params(Param::Typical).skip_start_up()
}

/// An idle ATtiny1617 after `writes`.
fn bench(writes: &[(u32, u8)]) -> Bench {
    let mut mcu = Bench::with(config(attiny1617::device()), IDLE);
    set(&mut mcu, writes);
    mcu
}

fn set(mcu: &mut Bench, writes: &[(u32, u8)]) {
    for &(addr, value) in writes {
        mcu.put(addr, value).unwrap();
    }
}

fn volts(volts: f64) -> Drive {
    Drive::Voltage(Voltage::from_uv((volts * 1e6).round() as i64))
}

/// The pins among `pins` that changed in the next 200 cycles.
fn changing<'a>(mcu: &mut Bench, pins: &[&'a str]) -> Vec<&'a str> {
    let before: Vec<_> = pins.iter().map(|pin| mcu.edges(pin).len()).collect();
    mcu.run_for(200);
    let changed = pins.iter().zip(before).filter(|&(pin, before)| mcu.edges(pin).len() > before);
    changed.map(|(&pin, _)| pin).collect()
}

/// Section 16.5 and table 7-1: the port's registers are at 0x440, and those of
/// its virtual port at 0x08.
#[test]
fn port_c_drives_and_reads_its_pins() {
    let mut mcu = bench(&[(PORTC_DIR, 0b1), (PORTC_DIR + 4, 0b1)]);
    mcu.pin("PC5", High);
    for pin in ["PC1", "PC2", "PC3", "PC4"] {
        mcu.pin(pin, Low);
    }
    mcu.run_for(4);
    assert_eq!(mcu.level("PC0"), Level::High);
    assert_eq!((mcu.get(0x448), mcu.get(0x0A)), (0b10_0001, 0b10_0001));
    set(&mut mcu, &[(0x09, 0)]);
    mcu.run_for(1);
    assert_eq!(mcu.level("PC0"), Level::Low);
}

/// Table 7-2: port C has vector 5. Section 16.5.12: ISC of PC0 is at 0x450.
#[test]
fn port_c_has_an_interrupt() {
    let program = avr_asm!(
        mcu = "attiny1617",
        "rjmp start\n .org 0x14\n inc r20\n ldi r16, 1\n out 0x0B, r16\n reti
        start: clr r20\n ldi r16, 1\n sts 0x450, r16\n sei\n rjmp .-2"
    );
    let mut mcu = Bench::with(config(attiny1617::device()), program);
    mcu.pin("PC0", Low);
    mcu.run_for(50);
    let before = mcu.r(20);
    mcu.pin("PC0", High);
    mcu.run_for(50);
    assert_eq!(mcu.r(20) - before, 1);
}

/// Section 14.5.3: PC0 to PC5 are generators 0x0A to 0x0F of asynchronous
/// channel 2, and section 14.5.4: 0x07 to 0x0C of synchronous channel 0.
#[test]
fn the_pins_of_port_c_are_events() {
    for bit in 0..6 {
        let pin = format!("PC{bit}");
        for (channel, value, user) in [(ASYNCCH2, 0x0A + bit, 5), (SYNCCH0, 0x07 + bit, 1)] {
            let mut mcu = bench(&[(PORTA_DIR, 1 << 2), (PORTMUX_CTRLA, 1)]);
            mcu.pin(&pin, Low);
            set(&mut mcu, &[(channel, value), (EVOUT0, user)]);
            mcu.run_for(10);
            assert_eq!(mcu.level("PA2"), Level::Low, "{pin}");
            mcu.pin(&pin, High);
            mcu.run_for(10);
            assert_eq!(mcu.level("PA2"), Level::High, "{pin}");
        }
    }
}

/// Table 5-1: the ATtiny1616 has PC0 to PC3.
#[test]
fn the_attiny1616_has_no_event_of_a_pin_that_it_lacks() {
    let mut mcu = Bench::with(config(attiny1616::device()), IDLE);
    mcu.pin("PC3", Low);
    set(&mut mcu, &[(ASYNCCH2, 0x0D)]);
    assert_fault(&mcu.put(ASYNCCH2, 0x0E).unwrap_err(), "EVSYS", "package");
}

/// Table 5-1 and section 15.3.1: EVOUT2 is on PC2.
#[test]
fn evout2_is_on_pc2() {
    let mut mcu = bench(&[(PORTC_DIR, 1 << 2), (PORTMUX_CTRLA, 1 << 2)]);
    mcu.pin("PC0", High);
    set(&mut mcu, &[(ASYNCCH2, 0x0A), (EVOUT2, 5)]);
    mcu.run_for(4);
    assert_eq!(mcu.level("PC2"), Level::High);
}

/// Table 5-1 and section 15.3.4: PORTMUX moves TCB0 from PA5 to PC0, and TCB1
/// from PA3 to PC4.
#[test]
fn the_tcbs_have_alternate_pins_on_port_c() {
    for (timer, primary, alternate) in [(0, "PA5", "PC0"), (1, "PA3", "PC4")] {
        for (portmux, expected) in [(0, primary), (1 << timer, alternate)] {
            let mut mcu = bench(&[
                (PORTA_DIR, 0xFF),
                (PORTC_DIR, 0xFF),
                (PORTMUX_CTRLD, portmux),
                // 8-bit PWM of 10 cycles.
                (TCB0 + 0x10 * timer + 0xC, 9),
                (TCB0 + 0x10 * timer + 0xD, 4),
                (TCB0 + 0x10 * timer + 1, 1 << 4 | 7),
                (TCB0 + 0x10 * timer, 1),
            ]);
            assert_eq!(changing(&mut mcu, &[primary, alternate]), [expected]);
        }
    }
}

/// Table 5-1 and section 15.3.3: in split mode PORTMUX moves WO3 to WO5 from
/// PA3 to PA5 to PC3 to PC5, and WO1 and WO2 to PB4 and PB5.
#[test]
fn tca0_has_alternate_pins_on_ports_b_and_c() {
    let outputs = [(1, "PB1", "PB4"), (2, "PB2", "PB5")];
    let outputs = outputs.into_iter().chain([(3, "PA3", "PC3"), (4, "PA4", "PC4")]);
    for (output, primary, alternate) in outputs.chain([(5, "PA5", "PC5")]) {
        for (portmux, expected) in [(0, primary), (1 << output, alternate)] {
            // The high bytes are those of WO3 to WO5.
            let compare = 0x28 + 2 * (output % 3) + output / 3;
            let mut mcu = bench(&[
                (PORTA_DIR, 0xFF),
                (PORTB_DIR, 0xFF),
                (PORTC_DIR, 0xFF),
                (PORTMUX_CTRLC, portmux),
                (TCA0 + 3, 1),
                (TCA0 + 0x26, 9),
                (TCA0 + 0x27, 9),
                (TCA0 + compare, 4),
                // CMPnEN are bits 0 to 2 and 4 to 6.
                (TCA0 + 1, 1 << (output + output / 3)),
                (TCA0, 1),
            ]);
            assert_eq!(changing(&mut mcu, &[primary, alternate]), [expected], "WO{output}");
        }
    }
}

/// Table 5-1 and section 15.3.2: PORTMUX moves the SPI to PC0 to PC3.
#[test]
fn the_spi_has_alternate_pins_on_port_c() {
    let mut mcu = bench(&[(PORTMUX_CTRLB, 1 << 2), (PORTC_DIR, 0b0101)]);
    // MISO follows MOSI.
    let (from, to) = (mcu.pad("PC2").unwrap(), mcu.driver("PC1"));
    mcu.pin("PC1", Low);
    // A master without SS.
    set(&mut mcu, &[(SPI0 + 1, 1 << 2), (SPI0, 1 << 5 | 1)]);
    mcu.run_for(4);
    let before = mcu.edges("PC0").len();
    set(&mut mcu, &[(SPI0 + 4, 0xA5)]);
    for _ in 0..40 {
        let is_high = mcu.nets().level(from) == Level::High;
        mcu.drive(to, if is_high { High } else { Low });
        mcu.run_for(1);
    }
    assert_eq!(mcu.edges("PC0").len() - before, 16);
    assert_eq!(mcu.get(SPI0 + 4), 0xA5);
}

/// Table 5-1: IN0 to IN2 of LUT1 are on PC3 to PC5. Section 15.3.1: PORTMUX
/// moves its output from PA7 to PC1, and that of LUT0 from PA4 to PB4.
#[test]
fn lut1_has_its_pins_on_port_c() {
    for (input, pin) in ["PC3", "PC4", "PC5"].into_iter().enumerate() {
        for (portmux, output) in [(0, "PA7"), (1 << 5, "PC1")] {
            let selection = 5_u16 << (4 * input);
            let [low, high] = selection.to_le_bytes();
            let truth = [0b1010_1010, 0b1100_1100, 0b1111_0000][input];
            let mut mcu = bench(&[(PORTMUX_CTRLA, portmux)]);
            mcu.pin(pin, Low);
            let luts = [(CCL + 0xA, low), (CCL + 0xB, high), (CCL + 0xC, truth)];
            set(&mut mcu, &luts);
            set(&mut mcu, &[(CCL + 9, 1 << 3 | 1), (CCL, 1)]);
            mcu.run_for(4);
            assert_eq!(mcu.level(output), Level::Low, "{pin} {output}");
            mcu.pin(pin, High);
            mcu.run_for(4);
            assert_eq!(mcu.level(output), Level::High, "{pin} {output}");
        }
    }
    let mut mcu = bench(&[(PORTMUX_CTRLA, 1 << 4), (CCL + 8, 0xFF)]);
    set(&mut mcu, &[(CCL + 5, 1 << 3 | 1), (CCL, 1)]);
    mcu.run_for(4);
    assert_eq!((mcu.level("PB4"), mcu.level("PA4")), (Level::High, Level::Floating));
}

/// Table 5-1: inputs 4 to 11 of ADC1 are on PB7, PB6 and PC0 to PC5.
#[test]
fn adc1_converts_the_pins_of_port_c() {
    let pins = ["PB7", "PB6", "PC0", "PC1", "PC2", "PC3", "PC4", "PC5"];
    for (input, pin) in (4..).zip(pins) {
        let mut mcu = Bench::with(config(attiny1617::device()), IDLE);
        mcu.volts_set(5.0);
        mcu.pin(pin, volts(2.0));
        mcu.run_for(10);
        // VDD is the reference, and CLK_ADC is CLK_PER / 4.
        set(&mut mcu, &[(ADC1 + 2, 1 << 4 | 1), (ADC1 + 6, input), (ADC1, 1)]);
        set(&mut mcu, &[(ADC1 + 8, 1)]);
        mcu.run_for(80);
        let result = u16::from_le_bytes([mcu.get(ADC1 + 0x10), mcu.get(ADC1 + 0x11)]);
        // 2 / 5 of 1024.
        assert_eq!(result, 409, "{pin}");
    }
}

/// Table 5-1: which of PB4 to PB7 are inputs of the comparators, as MUXCTRLA
/// numbers those.
#[test]
fn the_comparators_have_inputs_on_port_b() {
    // The comparator, its positive and its negative input, and their pins.
    for (number, positive, negative) in [
        (0, (1, "PB5"), (0, "PA6")),
        (0, (3, "PB6"), (1, "PB4")),
        (1, (3, "PB4"), (1, "PB7")),
        (2, (2, "PB5"), (1, "PB6")),
        (2, (3, "PB7"), (0, "PA7")),
    ] {
        let base = AC0 + 8 * number;
        let mut mcu = Bench::with(config(attiny1617::device()), IDLE);
        mcu.volts_set(5.0);
        mcu.pin(positive.1, volts(2.0));
        mcu.pin(negative.1, volts(1.0));
        mcu.run_for(10);
        set(&mut mcu, &[(base + 2, positive.0 << 3 | negative.0), (base, 1)]);
        mcu.run_for(200);
        assert_eq!(mcu.get(base + 7) >> 4 & 1, 1, "AC{number} {positive:?}");
        mcu.pin(negative.1, volts(3.0));
        mcu.run_for(200);
        assert_eq!(mcu.get(base + 7) >> 4 & 1, 0, "AC{number} {negative:?}");
    }
}

/// Table 5-1 and section 22.5.3: WOC and WOD are on PC0 and PC1, and CMPCSEL
/// and CMPDSEL have each be WOA or WOB. Section 22.5.13: CMPCEN and CMPDEN.
#[test]
fn woc_and_wod_follow_woa_or_wob() {
    for (ctrlc, c, d) in
        [(0, "PA4", "PA4"), (1 << 6, "PA5", "PA4"), (1 << 7, "PA4", "PA5"), (3 << 6, "PA5", "PA5")]
    {
        let mut mcu = bench(&[(TCD0 + 2, ctrlc), (TCD0 + 0x12, 0xF0)]);
        for (register, value) in (0x28..).step_by(2).zip([20, 70, 130, 199]) {
            set(&mut mcu, &[(TCD0 + register, value), (TCD0 + register + 1, 0)]);
        }
        set(&mut mcu, &[(TCD0, 1)]);
        mcu.run_for(500);
        assert_eq!(mcu.edges("PC0"), mcu.edges(c), "{ctrlc:#x}");
        assert_eq!(mcu.edges("PC1"), mcu.edges(d), "{ctrlc:#x}");
        assert!(mcu.edges("PA4").len() > 10);
    }
}

/// Section 22.5.13: CMPC and CMPD are what they have while the TCD is off.
#[test]
fn woc_and_wod_have_a_value_of_their_own() {
    let mut mcu = bench(&[(TCD0 + 0x12, 0b1100 << 4 | 0b0100)]);
    mcu.run_for(1);
    assert_eq!((mcu.level("PC0"), mcu.level("PC1")), (Level::High, Level::Low));
}
