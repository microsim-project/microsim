//! Tests of the clock outputs on a whole chip, whose registers the test reads
//! and writes, as a debugger would. Quotes, sections and tables are of
//! RP2040-datasheet build 4c5ccacb2c2f.

use microsim_arm::mcu::Standalone;
use microsim_arm::scs::exception::IRQ0;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::Wave;

use super::*;
use crate::clocks::{KILL, NUDGE, PHASE};
use crate::tests::{chip_with_xosc, release};

const CLOCKS: u32 = 0x4000_8000;
const CLK_REF_CTRL: u32 = CLOCKS + 0x30;
const CLK_REF_DIV: u32 = CLOCKS + 0x34;
const CLK_SYS_CTRL: u32 = CLOCKS + 0x3C;
const CLK_SYS_DIV: u32 = CLOCKS + 0x40;
const CLK_USB_CTRL: u32 = CLOCKS + 0x54;
const CLK_ADC_CTRL: u32 = CLOCKS + 0x60;
const CLK_RTC_CTRL: u32 = CLOCKS + 0x6C;
const CLK_RTC_DIV: u32 = CLOCKS + 0x70;
const PLL_SYS: u32 = 0x4002_8000;
const PLL_USB: u32 = 0x4002_C000;
const IO_BANK0: u32 = 0x4001_4000;
const INTR2: u32 = IO_BANK0 + 0xF8;
const PROC0_INTE2: u32 = IO_BANK0 + 0x108;

/// AUXSRC's values (table 209).
const FROM_PLL_SYS: u32 = 0;
const FROM_PLL_USB: u32 = 3;
const FROM_ROSC: u32 = 4;
const FROM_XOSC: u32 = 5;
const FROM_SYS: u32 = 6;
const FROM_USB: u32 = 7;
const FROM_ADC: u32 = 8;
const FROM_RTC: u32 = 9;
const FROM_REF: u32 = 10;

const MHZ: u64 = 1_000_000;
/// The ring oscillator's frequency in the chip's description.
const ROSC_HZ: u64 = 6_500_000;

const fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// CTRL and DIV of the clock output `index`.
fn ctrl(index: u32) -> u32 {
    CLOCKS + 12 * index
}

fn div(index: u32) -> u32 {
    ctrl(index) + 4
}

/// The control register of GPIO `pin`.
fn gpio(pin: u32) -> u32 {
    IO_BANK0 + 4 + 8 * pin
}

#[track_caller]
fn write(chip: &mut Standalone, address: u32, value: u32) {
    chip.write(address, Size::Word, value).unwrap();
}

/// The text of the fault that the write raises.
#[track_caller]
fn refusal(chip: &mut Standalone, address: u32, value: u32) -> String {
    chip.write(address, Size::Word, value).unwrap_err().to_string()
}

#[track_caller]
fn read(chip: &mut Standalone, address: u32) -> u32 {
    chip.read(address, Size::Word).unwrap()
}

#[track_caller]
fn wait(chip: &mut Standalone, time: Time) {
    let until = chip.now() + time;
    chip.advance_to(until).unwrap();
}

/// A chip with its crystal oscillator at 12 MHz, the system PLL at 125 MHz and
/// the USB PLL at 48 MHz (section 2.18.3), and the four pins with their clock
/// outputs as their function. clk_sys runs from the ring oscillator.
fn chip() -> Standalone {
    let mut chip = without_pins();
    for pin in GPIOS {
        write(&mut chip, gpio(pin as u32), 8);
    }
    chip
}

/// [`chip`], with no function on its pins.
fn without_pins() -> Standalone {
    let mut chip = chip_with_xosc();
    for (pll, fbdiv, prim) in [(PLL_SYS, 125, 6 << 16 | 2 << 12), (PLL_USB, 100, 5 << 16 | 5 << 12)]
    {
        write(&mut chip, pll + 0x8, fbdiv);
        write(&mut chip, pll + 0xC, prim);
        write(&mut chip, pll + 0x4, 0x04);
    }
    crate::tests::pll_lock(&mut chip);
    release(&mut chip, "IO_BANK0");
    release(&mut chip, "PADS_BANK0");
    chip
}

/// The clock on `pin`, if it carries one, as its frequency over its divider.
fn clock_on(chip: &Standalone, pin: &str) -> Option<(u64, u32)> {
    let clock = chip.nets().wave(chip.pad(pin).unwrap()).clock()?;
    Some((clock.frequency().as_hz(), clock.divider()))
}

/// The changes of GPIO21 from `from` until now.
fn changes(chip: &Standalone, from: Time) -> Vec<(Time, Level)> {
    let changes = chip.nets().changes_in(chip.pad("GPIO21").unwrap(), from..chip.now());
    changes.map(|change| (change.time, change.to)).collect()
}

fn rises(chip: &Standalone, from: Time) -> Vec<Time> {
    let highs = changes(chip, from).into_iter().filter(|&(_, level)| level == Level::High);
    highs.map(|(time, _)| time).collect()
}

/// Tables 209 to 211: CTRL resets to 0, DIV to 1 and SELECTED is "hardwired to
/// 0x1". NUDGE, PHASE, DC50, ENABLE, KILL and AUXSRC are bits 20, 17 and 16,
/// 12, 11, 10, and 8 to 5 of CTRL, and the others are reserved. Table 208: the
/// registers of the four are 12 bytes apart.
#[test]
fn the_registers_reset_and_hold_as_the_tables_have_them() {
    let mut chip = chip();
    for index in 0..4 {
        assert_eq!(read(&mut chip, ctrl(index)), 0);
        assert_eq!(read(&mut chip, div(index)), 1 << 8);
        assert_eq!(read(&mut chip, ctrl(index) + 8), 1);
        let reserved = !(NUDGE | PHASE | KILL | ENABLE);
        write(&mut chip, ctrl(index), reserved);
        assert_eq!(read(&mut chip, ctrl(index)), DC50 | 0xF << 5);
        write(&mut chip, div(index), 0xABCD_EF12);
        assert_eq!(read(&mut chip, div(index)), 0xABCD_EF12);
        assert!(refusal(&mut chip, ctrl(index) + 8, 1).contains("a write to a read-only register"));
    }
}

/// Table 209 lists the sources: the PLLs, the oscillators, and the clocks of
/// the other generators, as those divide them.
#[test]
fn auxsrc_selects_the_clock_on_the_pin() {
    let mut chip = chip();
    write(&mut chip, CLK_REF_DIV, 2 << 8);
    write(&mut chip, CLK_USB_CTRL, ENABLE);
    write(&mut chip, CLK_ADC_CTRL + 4, 2 << 8);
    write(&mut chip, CLK_ADC_CTRL, ENABLE);
    write(&mut chip, CLK_RTC_DIV, 256 << 8);
    write(&mut chip, CLK_RTC_CTRL, ENABLE | 3 << 5);
    // The system PLL is above what a pin can carry.
    write(&mut chip, div(0), 4 << 8);
    let sources = [
        (FROM_PLL_SYS, (125 * MHZ, 4)),
        (FROM_PLL_USB, (48 * MHZ, 4)),
        (FROM_ROSC, (ROSC_HZ, 4)),
        (FROM_XOSC, (12 * MHZ, 4)),
        (FROM_SYS, (ROSC_HZ / 2, 4)),
        (FROM_USB, (48 * MHZ, 4)),
        (FROM_ADC, (48 * MHZ, 2 * 4)),
        (FROM_RTC, (12 * MHZ, 256 * 4)),
        (FROM_REF, (ROSC_HZ, 2 * 4)),
    ];
    for (source, expected) in sources {
        write(&mut chip, ctrl(0), ENABLE | source << 5);
        wait(&mut chip, us(100));
        assert_eq!(clock_on(&chip, "GPIO21"), Some(expected), "AUXSRC {source}");
        write(&mut chip, ctrl(0), source << 5);
        wait(&mut chip, us(100));
    }
}

/// Table 280: function 8 of GPIO21, GPIO23, GPIO24 and GPIO25 is CLOCK GPOUT0
/// to GPOUT3.
#[test]
fn each_output_is_on_its_own_pin() {
    let mut chip = chip();
    let pins = ["GPIO21", "GPIO23", "GPIO24", "GPIO25"];
    for (index, pin) in (0..).zip(pins) {
        write(&mut chip, ctrl(index), ENABLE | FROM_XOSC << 5);
        wait(&mut chip, us(1));
        for other in pins {
            let expected = (other == pin).then_some((12 * MHZ, 1));
            assert_eq!(clock_on(&chip, other), expected, "GPOUT{index} on {other}");
        }
        write(&mut chip, ctrl(index), FROM_XOSC << 5);
        wait(&mut chip, us(1));
    }
}

/// Table 210: INT is bits 31 to 8 of DIV, "0 -> divide by 2^16".
#[test]
fn int_divides_the_clock() {
    for (int, divider) in [(1, 1), (2, 2), (10, 10), (0xFF_FFFE, 0xFF_FFFE), (0, 1 << 16)] {
        let mut chip = chip();
        write(&mut chip, div(0), int << 8);
        write(&mut chip, ctrl(0), ENABLE | FROM_XOSC << 5);
        wait(&mut chip, us(1));
        assert_eq!(clock_on(&chip, "GPIO21"), Some((12 * MHZ, divider)), "INT {int}");
    }
}

/// Section 2.15.3.2: a generator needs "2 cycles of the new source to restart
/// the output". clk_sys has the edges of the chip's cycles.
#[test]
fn an_output_starts_two_cycles_of_its_source_after_the_write() {
    let mut chip = chip();
    let from = chip.now();
    write(&mut chip, ctrl(0), ENABLE | FROM_SYS << 5);
    wait(&mut chip, us(5));
    let edges = rises(&chip, from);
    let first = chip.chip.clock().edge_at_or_after(from) + 2;
    for (cycle, edge) in (first..).zip(&edges) {
        assert!(chip.time_of_cycle(cycle).as_ps().abs_diff(edge.as_ps()) <= 1, "{cycle}");
    }
    assert!(edges.len() > 25);
    write(&mut chip, ctrl(1), ENABLE | FROM_XOSC << 5);
    let net = chip.pad("GPIO23").unwrap();
    let start = chip.nets().wave(net).clock().map(Square::from);
    assert_eq!(start, Some(chip.now() + Time::from_ps(2 * 1_000_000 / 12)));
}

/// Section 2.15.3.3: "the enable is synchronised to the end of the clock cycle
/// so will not generate glitches when the clock generator is enabled or
/// disabled".
#[test]
fn a_disabled_output_ends_its_high_half_and_is_low() {
    let mut chip = chip();
    let net = chip.pad("GPIO21").unwrap();
    assert_eq!(chip.nets().wave(net), Wave::Steady(Level::Low), "disabled from the start");
    write(&mut chip, div(0), 120 << 8);
    write(&mut chip, ctrl(0), ENABLE | FROM_XOSC << 5);
    let start = chip.now();
    // 10 us long, and high for the first 5 us.
    wait(&mut chip, us(22));
    assert_eq!(chip.nets().level(net), Level::High);
    write(&mut chip, ctrl(0), FROM_XOSC << 5);
    wait(&mut chip, us(50));
    assert_eq!(chip.nets().wave(net), Wave::Steady(Level::Low));
    let changes = changes(&chip, start);
    assert_eq!(changes.len(), 6);
    assert!(changes.windows(2).all(|pair| pair[1].0 - pair[0].0 == us(5)), "{changes:?}");
}

/// Section 2.15.3.3: "the output clock will switch cleanly from one divisor to
/// another", by "synchronising the divisor change to the end of the clock
/// cycle".
#[test]
fn a_new_divisor_holds_from_the_end_of_the_cycle() {
    // In the high half and in the low half of a cycle of 10 us.
    for into in [2, 7] {
        let mut chip = chip();
        write(&mut chip, div(0), 120 << 8);
        write(&mut chip, ctrl(0), ENABLE | FROM_XOSC << 5);
        let start = chip.now();
        wait(&mut chip, us(20 + into));
        write(&mut chip, div(0), 24 << 8);
        wait(&mut chip, us(20));
        let edges = rises(&chip, start);
        let periods: Vec<_> = edges.windows(2).map(|pair| pair[1] - pair[0]).collect();
        assert_eq!(periods[..3], [us(10); 3], "{into} us into the third");
        assert!(periods.len() > 5 && periods[3..].iter().all(|&period| period == us(2)));
    }
}

/// An output of clk_sys follows it to another frequency, and no pulse is
/// shorter than half a period of the faster clock.
#[test]
fn an_output_of_clk_sys_follows_its_frequency() {
    let mut chip = chip();
    write(&mut chip, ctrl(0), ENABLE | FROM_SYS << 5);
    wait(&mut chip, us(2));
    let from = chip.now();
    write(&mut chip, CLK_REF_CTRL, 2);
    wait(&mut chip, us(2));
    assert_eq!(clock_on(&chip, "GPIO21"), Some((12 * MHZ, 1)));
    write(&mut chip, CLK_SYS_DIV, 2 << 8);
    wait(&mut chip, us(2));
    assert_eq!(clock_on(&chip, "GPIO21"), Some((6 * MHZ, 1)));
    let edge = rises(&chip, chip.now() - us(1))[0];
    let cycle = chip.chip.clock().edge_at_or_after(edge - Time::from_ps(1));
    assert!(chip.time_of_cycle(cycle).as_ps().abs_diff(edge.as_ps()) <= 1);
    for pair in changes(&chip, from).windows(2) {
        assert!(pair[1].0 - pair[0].0 >= Time::from_ps(41_666), "{pair:?}");
    }
}

/// A change made in the register of an oscillator reaches the output too.
#[test]
fn an_output_follows_the_ring_oscillators_divider() {
    let mut chip = chip();
    write(&mut chip, ctrl(0), ENABLE | FROM_ROSC << 5);
    wait(&mut chip, us(2));
    // DIV of ROSC: 0xaa0 and the divider, which resets to 16 (table 270).
    write(&mut chip, 0x4006_0010, 0xAA0 + 8);
    wait(&mut chip, us(2));
    assert_eq!(clock_on(&chip, "GPIO21"), Some((2 * ROSC_HZ, 1)));
}

/// Section 2.15.3.4: the divider "does not generate an even duty cycle clock
/// when dividing by odd numbers", and DC50 has it "restore a 50% duty cycle".
/// Nets carry only clocks that are high for half of their period.
#[test]
fn an_odd_divisor_needs_the_duty_cycle_correction() {
    let mut chip = chip();
    let uneven = "a clock output on a pin that is not high for half of its period";
    write(&mut chip, ctrl(0), ENABLE | FROM_XOSC << 5);
    assert!(refusal(&mut chip, div(0), 3 << 8).contains(uneven));
    write(&mut chip, ctrl(0), DC50 | ENABLE | FROM_XOSC << 5);
    write(&mut chip, div(0), 3 << 8);
    wait(&mut chip, us(1));
    assert_eq!(clock_on(&chip, "GPIO21"), Some((12 * MHZ, 3)));
    assert!(refusal(&mut chip, ctrl(0), ENABLE | FROM_XOSC << 5).contains(uneven));
}

/// Section 2.15.3.4: the correction shifts "the falling edge of the output
/// clock to the falling edge of the input clock", which is not in the middle if
/// the input is uneven itself. clk_sys has no correction (table 224). An even
/// divisor goes by the rising edges only.
#[test]
fn a_source_that_an_odd_number_divides_is_uneven_itself() {
    let mut chip = chip();
    let uneven = "a clock output on a pin that is not high for half of its period";
    write(&mut chip, CLK_SYS_DIV, 3 << 8);
    for int in [1, 5] {
        write(&mut chip, div(0), int << 8);
        let fault = refusal(&mut chip, ctrl(0), DC50 | ENABLE | FROM_SYS << 5);
        assert!(fault.contains(uneven), "INT {int}: {fault}");
    }
    write(&mut chip, div(0), 2 << 8);
    write(&mut chip, ctrl(0), ENABLE | FROM_SYS << 5);
    wait(&mut chip, us(5));
    assert_eq!(clock_on(&chip, "GPIO21"), Some((ROSC_HZ / 3, 2)));
}

/// Section 2.15.3.3: fractional division "yields a jittery clock". Section
/// 2.15.1: the outputs are "at up to 50 MHz". 24 bits of INT on top of those of
/// clk_rtc can leave the 32 bits of a clock's divider.
#[test]
fn a_clock_that_a_pin_cannot_carry_is_refused() {
    let mut chip = chip();
    write(&mut chip, ctrl(0), ENABLE | FROM_XOSC << 5);
    let fraction = refusal(&mut chip, div(0), 2 << 8 | 0x80);
    assert!(fraction.contains("a fractional divisor of a clock output on a pin"), "{fraction}");
    let fast = "a clock output on a pin of more than 50 MHz";
    write(&mut chip, div(1), 2 << 8);
    assert!(refusal(&mut chip, ctrl(1), ENABLE | FROM_PLL_SYS << 5).contains(fast));
    write(&mut chip, div(1), 4 << 8);
    write(&mut chip, ctrl(1), ENABLE | FROM_PLL_SYS << 5);
    write(&mut chip, CLK_RTC_DIV, 0xFF_FFFE << 8);
    write(&mut chip, CLK_RTC_CTRL, ENABLE | 3 << 5);
    write(&mut chip, div(2), 0x200 << 8);
    let slow = refusal(&mut chip, ctrl(2), ENABLE | FROM_RTC << 5);
    assert!(slow.contains("divided by 2^32 or more"), "{slow}");
}

/// Section 2.15.6.3: the SDK's clock_gpio_init_int_frac16 enables the
/// generator, then sets its divisor, and then has the pin carry the clock. In
/// between, clk_sys at 125 MHz is output undivided, to no pin.
#[test]
fn an_output_that_no_pin_carries_yet_can_be_anything() {
    let mut chip = without_pins();
    write(&mut chip, CLK_SYS_CTRL, 1);
    write(&mut chip, ctrl(0), FROM_SYS << 5 | ENABLE);
    let fast = "a clock output on a pin of more than 50 MHz";
    assert!(refusal(&mut chip, gpio(21), 8).contains(fast));
    assert_eq!(read(&mut chip, gpio(21)), 0x1F, "nothing changed");
    write(&mut chip, div(0), 10 << 8 | 1);
    wait(&mut chip, us(1));
    write(&mut chip, div(0), 10 << 8);
    write(&mut chip, gpio(21), 8);
    wait(&mut chip, us(1));
    assert_eq!(clock_on(&chip, "GPIO21"), Some((125 * MHZ, 10)));
}

/// Table 209: 1 and 2 in AUXSRC are the clock inputs, and 11 to 15 are not
/// given. A generator that is disabled and an oscillator that is off give no
/// clock.
#[test]
fn a_source_without_a_clock_is_refused() {
    let mut chip = chip();
    let disabled = "a clock from a generator that is disabled";
    let invalid = "an AUXSRC that the generator does not have";
    let pin = "a clock from GPIN0 or GPIN1 while its pin has another function";
    for (source, why) in [
        (1, pin),
        (2, pin),
        (FROM_USB, disabled),
        (FROM_ADC, disabled),
        (FROM_RTC, disabled),
        (11, invalid),
        (15, invalid),
    ] {
        let fault = refusal(&mut chip, ctrl(0), ENABLE | source << 5);
        assert!(fault.contains(why), "AUXSRC {source}: {fault}");
    }
    // Disabled under the output.
    write(&mut chip, CLK_USB_CTRL, ENABLE);
    write(&mut chip, ctrl(0), ENABLE | FROM_USB << 5);
    assert!(refusal(&mut chip, CLK_USB_CTRL, 0).contains(disabled));
    let off = refusal(&mut chip, PLL_USB + 0x4, 0x2D);
    assert!(off.contains("a clock from a PLL that has no output"), "{off}");
}

/// Table 209: AUXSRC "will glitch when switching", and KILL, NUDGE and PHASE
/// have no model.
#[test]
fn what_makes_an_output_glitch_is_refused() {
    let mut chip = chip();
    write(&mut chip, ctrl(0), ENABLE | FROM_XOSC << 5);
    for (value, why) in [
        // Another in bit 8 only.
        (ENABLE | 13 << 5, "a change of a generator's source while it is enabled"),
        (ENABLE | FROM_ROSC << 5, "a change of a generator's source while it is enabled"),
        (KILL | FROM_XOSC << 5, "killing a clock generator"),
        (NUDGE | FROM_XOSC << 5, "a nudge of a clock generator's phase"),
        (1 << 16 | FROM_XOSC << 5, "a delayed enable of a clock generator (PHASE)"),
    ] {
        let fault = refusal(&mut chip, ctrl(0), value);
        assert!(fault.contains(why), "{value:#x}: {fault}");
    }
}

/// Table 286: OUTOVER is 1 to invert the function's output, 2 to "drive output
/// low" and 3 to "drive output high", and OEOVER is 2 to "disable output". The
/// pad pulls down then (table 346).
#[test]
fn a_pins_overrides_hold_for_a_clock_but_for_the_inversion() {
    let mut chip = chip();
    let net = chip.pad("GPIO21").unwrap();
    write(&mut chip, ctrl(0), ENABLE | FROM_XOSC << 5);
    wait(&mut chip, us(1));
    for (io, level) in [(2 << 8, Level::Low), (3 << 8, Level::High), (2 << 12, Level::Low)] {
        write(&mut chip, gpio(21), io | 8);
        wait(&mut chip, us(1));
        assert_eq!(chip.nets().wave(net), Wave::Steady(level), "{io:#x}");
    }
    write(&mut chip, gpio(21), 8);
    wait(&mut chip, us(1));
    assert_eq!(clock_on(&chip, "GPIO21"), Some((12 * MHZ, 1)));
    let inverted = refusal(&mut chip, gpio(21), 1 << 8 | 8);
    assert!(inverted.contains("an inverted clock output (OUTOVER)"), "{inverted}");
}

/// Section 2.19.3: "The edge interrupts are stored in the INTR register". A
/// clock on the pin has both kinds, and once cleared they come again. Table
/// 289: GPIO21 has bits 23 to 20 of INTR2.
#[test]
fn the_edges_of_a_clock_are_in_intr() {
    let mut chip = chip();
    write(&mut chip, ctrl(0), ENABLE | FROM_PLL_USB << 5);
    wait(&mut chip, us(1_000));
    let gpio21 = |chip: &mut Standalone| read(chip, INTR2) >> 20 & 0xF;
    for _ in 0..2 {
        let intr = gpio21(&mut chip);
        assert_eq!(intr & 0b1100, 0b1100);
        let high = chip.nets().level(chip.pad("GPIO21").unwrap()) == Level::High;
        assert_eq!(intr & 0b0011, if high { 0b10 } else { 0b01 });
        write(&mut chip, INTR2, 0b1100 << 20);
        wait(&mut chip, us(1));
    }
    // Low now, and with an edge of each kind that the stop has not cleared.
    write(&mut chip, ctrl(0), FROM_PLL_USB << 5);
    wait(&mut chip, us(1));
    assert_eq!(gpio21(&mut chip), 0b1101);
    write(&mut chip, INTR2, 0b1100 << 20);
    assert_eq!(gpio21(&mut chip), 0b0001);
}

/// An interrupt on the pin of a clock is requested at its edges.
#[test]
fn a_clock_on_a_pin_requests_its_interrupt() {
    let mut chip = chip();
    write(&mut chip, div(0), 1200 << 8);
    write(&mut chip, PROC0_INTE2, 0b1000 << 20);
    write(&mut chip, ctrl(0), ENABLE | FROM_XOSC << 5);
    // IO_IRQ_BANK0 is interrupt 13 (table 81).
    let interrupt = IRQ0 + 13;
    assert!(!chip.cpu.scs.is_pending(interrupt));
    wait(&mut chip, us(1));
    assert!(chip.cpu.scs.is_pending(interrupt));
}

/// A reset of the chip disables the outputs (table 209) and takes the pins from
/// them (table 286).
#[test]
fn a_reset_of_the_chip_stops_the_outputs() {
    let mut chip = chip();
    write(&mut chip, ctrl(0), ENABLE | FROM_ROSC << 5);
    wait(&mut chip, us(1));
    assert!(clock_on(&chip, "GPIO21").is_some());
    chip.reset(Reset::External).unwrap();
    assert_eq!(read(&mut chip, ctrl(0)), 0);
    release(&mut chip, "IO_BANK0");
    write(&mut chip, gpio(21), 8);
    wait(&mut chip, us(1));
    let net = chip.pad("GPIO21").unwrap();
    assert_eq!(chip.nets().wave(net), Wave::Steady(Level::Low));
    // And it can be enabled again.
    write(&mut chip, ctrl(0), ENABLE | FROM_ROSC << 5);
    wait(&mut chip, us(1));
    assert_eq!(clock_on(&chip, "GPIO21"), Some((ROSC_HZ, 1)));
}
