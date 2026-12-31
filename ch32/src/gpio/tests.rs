//! Tests of the ports against the CH32V003 Reference Manual V1.9 ("RM").

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::{ComponentFault, Fault, FindingKind};

use crate::ch32v003::{Config, device};
use crate::testing::*;

const INDR: u32 = 0x08;
const OUTDR: u32 = 0x0C;
const BSHR: u32 = 0x10;
const BCR: u32 = 0x14;
const LCKR: u32 = 0x18;

// CNF and MODE: RM section 7.3.1.1.
const ANALOG: u32 = 0b0000;
const FLOATING: u32 = 0b0100;
const PULLED: u32 = 0b1000;
const PUSH_PULL: u32 = 0b0001;
const OPEN_DRAIN: u32 = 0b0101;
const MULTIPLEXED: u32 = 0b1001;

/// RM table 7-4 and section 7.3.1.1: every pin is a floating input.
#[test]
fn the_pins_start_as_floating_inputs() {
    let mut mcu = chip();
    for port in [GPIOA, GPIOC, GPIOD] {
        assert_eq!(read(&mut mcu, port), 0x4444_4444);
        assert_eq!(read(&mut mcu, port + OUTDR), 0);
        assert_eq!(read(&mut mcu, port + LCKR), 0);
    }
    for pad in ["PA1", "PA2", "PC0", "PC7", "PD0", "PD6"] {
        assert_eq!(level(&mcu, pad), Level::Floating, "{pad}");
    }
}

/// RM section 7.3.1.1: MODE has three speeds of an output, and CNF 00 is a
/// push-pull one.
#[test]
fn a_push_pull_output_drives_both_ways_at_every_speed() {
    for mode in 0b01..=0b11 {
        let mut mcu = chip();
        pins_set_up(&mut mcu, GPIOC, &[3], mode);
        assert_eq!(level(&mcu, "PC3"), Level::Low);
        set(&mut mcu, GPIOC + OUTDR, 1 << 3);
        assert_eq!(level(&mcu, "PC3"), Level::High);
        assert_eq!(read(&mut mcu, GPIOC + INDR) >> 3 & 1, 1);
    }
}

/// RM section 7.3.1.1: CNF 01 is an open-drain output.
#[test]
fn an_open_drain_output_only_drives_low() {
    let mut mcu = chip();
    pins_set_up(&mut mcu, GPIOD, &[4], OPEN_DRAIN);
    assert_eq!(level(&mcu, "PD4"), Level::Low);
    set(&mut mcu, GPIOD + BSHR, 1 << 4);
    assert_eq!(level(&mcu, "PD4"), Level::Floating);
}

/// RM section 7.3.1.3: OUTDR selects the pull, "1: Pull-up input; 0: Pull-down
/// input."
#[test]
fn outdr_selects_the_pull_of_an_input() {
    let mut mcu = chip();
    pins_set_up(&mut mcu, GPIOC, &[1, 2], PULLED);
    set(&mut mcu, GPIOC + OUTDR, 1 << 1);
    assert_eq!((level(&mcu, "PC1"), level(&mcu, "PC2")), (Level::High, Level::Low));
    assert_eq!(read(&mut mcu, GPIOC + INDR) & 0b110, 0b010);
    // It is only a pull: the board wins.
    let driver = bench(&mut mcu, "PC1");
    mcu.drive(driver, Drive::Low);
    assert_eq!(level(&mcu, "PC1"), Level::Low);
}

/// RM section 7.3.1.4: "If both BR and BS bits are set, the BS bit takes
/// effect." RM section 7.3.1.5: BCR clears bits.
#[test]
fn bshr_and_bcr_set_and_clear_single_pins() {
    let mut mcu = chip();
    set(&mut mcu, GPIOC + OUTDR, 0b1100);
    set(&mut mcu, GPIOC + BSHR, 0b0100 << 16 | 0b0001);
    assert_eq!(read(&mut mcu, GPIOC + OUTDR), 0b1001);
    set(&mut mcu, GPIOC + BSHR, 0b0011 << 16 | 0b0011);
    assert_eq!(read(&mut mcu, GPIOC + OUTDR), 0b1011);
    set(&mut mcu, GPIOC + BCR, 0b1010);
    assert_eq!(read(&mut mcu, GPIOC + OUTDR), 0b0001);
}

/// RM section 7.2.9: a pin in analog mode reads as 0.
#[test]
fn an_analog_pin_reads_as_zero() {
    let mut mcu = chip();
    let driver = bench(&mut mcu, "PC4");
    mcu.drive(driver, Drive::High);
    assert_eq!(read(&mut mcu, GPIOC + INDR), 1 << 4);
    pins_set_up(&mut mcu, GPIOC, &[4], ANALOG);
    assert_eq!(read(&mut mcu, GPIOC + INDR), 0);
}

/// Reading an input that nothing drives works by luck on hardware.
#[test]
fn reading_a_floating_input_of_the_board_is_a_finding() {
    let mut mcu = chip();
    bench(&mut mcu, "PC5");
    let fault = mcu.read(GPIOC + INDR, Size::Word).unwrap_err();
    assert!(matches!(
        fault,
        Fault::Component {
            fault: ComponentFault::Finding { kind: FindingKind::FloatingInput, .. },
            ..
        }
    ));
}

/// RM section 7.3.1.1: CNF 10 and 11 give an output to a peripheral. The manual
/// does not say what the pin does if none drives it.
#[test]
fn a_multiplexed_output_that_no_peripheral_drives_is_at_an_unknown_level() {
    let mut mcu = chip();
    pins_set_up(&mut mcu, GPIOC, &[0], MULTIPLEXED);
    assert_eq!(level(&mcu, "PC0"), Level::Unknown);
}

/// RM sections 7.3.1.1 to 7.3.1.6: what is reserved, the lock, and "must be
/// operated as words".
#[test]
fn what_has_no_model_in_a_port_is_refused_by_name() {
    let mut mcu = chip();
    refused(&mut mcu, GPIOC, 0x4444_444C, "reserved input mode");
    refused(&mut mcu, GPIOC + LCKR, 1 << 8, "LCKR");
    refused(&mut mcu, GPIOC + OUTDR, 1 << 8, "OUTDR");
    refused(&mut mcu, GPIOC + BSHR, 1 << 8, "BSHR");
    refused(&mut mcu, GPIOC + BCR, 1 << 8, "BCR");
    // Where a port of 16 pins has its second configuration register.
    refused(&mut mcu, GPIOC + 0x04, 0, "GPIOC");
    assert!(mcu.write(GPIOC + BSHR, Size::Half, 0).is_err());
    assert!(mcu.read(GPIOC, Size::Byte).is_err());
    assert!(mcu.write(GPIOC + OUTDR + 1, Size::Byte, 0).is_err());
}

/// ch32fun's example dma_gpio has the DMA write bytes to GPIOC_OUTDR, against
/// RM section 7.3.1, by which the registers "must be operated as words".
#[test]
fn a_byte_or_a_half_word_reaches_all_pins_of_a_port() {
    let mut mcu = chip();
    pins_set_up(&mut mcu, GPIOC, &[0, 7], 0b0011);
    for (size, value) in [(Size::Byte, 0x81), (Size::Half, 0x80)] {
        mcu.write(GPIOC + OUTDR, size, value).unwrap();
        assert_eq!(read(&mut mcu, GPIOC + OUTDR), value);
        assert_eq!(mcu.read(GPIOC + INDR, size).unwrap() & 0x81, value);
    }
}

/// RM section 7.3.2.1: PD1 is SWIO until SWCFG is 100. RM section 7.3.1.4 has
/// no exception for its output bit.
#[test]
fn pd1_is_a_gpio_pin_once_the_debug_interface_is_off() {
    let mut mcu = chip();
    set(&mut mcu, GPIOD + BSHR, 1 << 1);
    pins_set_up(&mut mcu, GPIOD, &[1], PULLED);
    assert_eq!(level(&mcu, "PD1"), Level::Floating);
    // The manual does not say whether the port drives the pad.
    pins_set_up(&mut mcu, GPIOD, &[1], PUSH_PULL);
    assert_eq!(level(&mcu, "PD1"), Level::Unknown);
    set(&mut mcu, AFIO_PCFR1, 0b100 << 24);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(level(&mcu, "PD1"), Level::High);
    // The debug interface takes the pad back.
    set(&mut mcu, AFIO_PCFR1, 0);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(level(&mcu, "PD1"), Level::Unknown);
}

/// RM section 7.3.2.1: PA1PA2_RM takes PA1 and PA2 from the port.
#[test]
fn pa1_and_pa2_are_the_crystals_while_pa1pa2_rm_is_set() {
    let mut mcu = chip();
    pins_set_up(&mut mcu, GPIOA, &[1, 2], PUSH_PULL);
    assert_eq!((level(&mcu, "PA1"), level(&mcu, "PA2")), (Level::Low, Level::Low));
    set(&mut mcu, AFIO_PCFR1, 1 << 15);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!((level(&mcu, "PA1"), level(&mcu, "PA2")), (Level::Floating, Level::Floating));
    set(&mut mcu, GPIOA, 0x4444_4414);
    refused(&mut mcu, GPIOA, 0x4444_4114, "PA1PA2_RM");
    set(&mut mcu, AFIO_PCFR1, 0);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!((level(&mcu, "PA1"), level(&mcu, "PA2")), (Level::Low, Level::Floating));
}

/// RM table 16-4: PD7 is NRST unless RST_MODE is 11.
#[test]
fn pd7_is_a_gpio_pin_only_if_the_option_bytes_say_so() {
    let mut mcu = chip();
    refused(&mut mcu, GPIOD, 0x1444_4444, "RST_MODE");
    pins_set_up(&mut mcu, GPIOD, &[7], PULLED);
    wait(&mut mcu, Time::from_us(1));
    // The pull-up of NRST, not the pull-down that OUTDR selects.
    assert_eq!(level(&mcu, "PD7"), Level::High);
    let mut mcu = chip_of(Config::new(device()).option("RST_MODE", 0b11));
    pins_set_up(&mut mcu, GPIOD, &[7], PUSH_PULL);
    assert_eq!(level(&mcu, "PD7"), Level::Low);
    pins_set_up(&mut mcu, GPIOD, &[7], FLOATING);
    assert_eq!(level(&mcu, "PD7"), Level::Floating);
}
