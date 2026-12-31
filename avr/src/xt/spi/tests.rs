//! The SPI of an ATtiny1614 at its pins. The test bench writes its registers,
//! as the program would. Section numbers are DS40002204A's.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::sim::net::Drive::{High, HighZ, Low};
use microsim_core::sim::net::{Drive, Level};

use crate::xt::testing::{Bench, assert_fault};

const CTRLA: u32 = 0x820;
const CTRLB: u32 = 0x821;
const INTCTRL: u32 = 0x822;
const INTFLAGS: u32 = 0x823;
const DATA: u32 = 0x824;
const PORTA_DIR: u32 = 0x400;
const PORTA_OUT: u32 = 0x404;
const PA3CTRL: u32 = 0x413;

const DORD: u8 = 1 << 6;
const MASTER: u8 = 1 << 5;
const CLK2X: u8 = 1 << 4;
const ENABLE: u8 = 1 << 0;
const BUFEN: u8 = 1 << 7;
const BUFWR: u8 = 1 << 6;
const SSD: u8 = 1 << 2;

const IF: u8 = 1 << 7;
const WRCOL: u8 = 1 << 6;
const RXCIF: u8 = 1 << 7;
const TXCIF: u8 = 1 << 6;
const DREIF: u8 = 1 << 5;
const SSIF: u8 = 1 << 4;
const BUFOVF: u8 = 1 << 0;

/// Table 5-1.
const MOSI: &str = "PA1";
const MISO: &str = "PA2";
const SCK: &str = "PA3";
const SS: &str = "PA4";

const IDLE: &[u8] = avr_asm!(mcu = "attiny1614", "rjmp .-2");

fn drive_of(high: bool) -> Drive {
    if high { High } else { Low }
}

/// An idle chip whose SPI is a master with MISO low, MOSI and SCK as outputs,
/// and `ctrla` and `ctrlb` besides what that takes.
fn master(ctrla: u8, ctrlb: u8) -> Bench {
    let mut mcu = Bench::new(IDLE);
    mcu.pin(MISO, Low);
    mcu.run_for(10);
    mcu.put(PORTA_DIR, 0b1010).unwrap();
    mcu.put(CTRLB, SSD | ctrlb).unwrap();
    mcu.put(CTRLA, ctrla | MASTER | ENABLE).unwrap();
    mcu.run_for(10);
    mcu
}

/// An idle chip whose SPI is a slave with its pins as outputs in DIR, which
/// only MISO is, and with SS high and SCK idle.
fn slave(ctrla: u8, ctrlb: u8) -> Bench {
    let mut mcu = Bench::new(IDLE);
    mcu.pin(MOSI, Low);
    mcu.pin(SCK, drive_of(ctrlb & 2 != 0));
    mcu.pin(SS, High);
    mcu.run_for(10);
    mcu.put(CTRLB, ctrlb).unwrap();
    mcu.put(CTRLA, ctrla | ENABLE).unwrap();
    mcu.put(PORTA_DIR, 0b1_1110).unwrap();
    mcu.run_for(10);
    mcu
}

/// Write DATA, and return the cycle.
fn send(mcu: &mut Bench, byte: u8) -> u64 {
    mcu.put(DATA, byte).unwrap();
    mcu.cycles()
}

/// When the pin `name` changed since the cycle `start`, in cycles from there.
fn edges(mcu: &Bench, name: &str, start: u64) -> Vec<u64> {
    let edges = mcu.edges(name).into_iter();
    edges.filter_map(|edge| edge.checked_sub(start)).filter(|&edge| edge > 0).collect()
}

/// The level of the pin `name` just before the cycle `cycle`.
fn level(mcu: &Bench, name: &str, cycle: u64) -> Level {
    let time = mcu.time_of_cycle(cycle);
    let history = mcu.nets().history(mcu.pad(name).unwrap());
    history.iter().rfind(|&&(at, _)| at < time).unwrap().1
}

/// What the pin `name` has just before each of the cycles, the first bit
/// highest.
fn byte(mcu: &Bench, name: &str, cycles: impl Iterator<Item = u64>) -> u8 {
    cycles.fold(0, |byte, cycle| byte << 1 | u8::from(level(mcu, name, cycle) == Level::High))
}

/// Clock a byte into the slave in the mode `mode`, with halves of 8 cycles from
/// now on, and return what it sent.
fn exchange(mcu: &mut Bench, mode: u8, sent: u8) -> u8 {
    const HALF: u64 = 8;
    let start = mcu.cycles() + 4;
    let (polarity, phase) = (mode & 2 != 0, u64::from(mode & 1));
    for bit in 0..8 {
        let leading = start + (2 * bit + 1) * HALF;
        mcu.pin_at(SCK, drive_of(!polarity), leading);
        mcu.pin_at(SCK, drive_of(polarity), leading + HALF);
        let setup = leading + phase * HALF - HALF;
        mcu.pin_at(MOSI, drive_of(sent >> (7 - bit) & 1 != 0), setup);
    }
    mcu.run_to(start + 17 * HALF);
    byte(mcu, MISO, (0..8).map(|bit| start + (2 * bit + 1 + phase) * HALF))
}

/// Select the slave, or let go of it.
fn select(mcu: &mut Bench, selected: bool) {
    mcu.pin(SS, drive_of(!selected));
    mcu.run_for(4);
}

// ---- master ----

/// Section 25.5.1: SCK has CLK_PER divided by 4, 16, 64 or 128, or twice that
/// with CLK2X. Section 25.5.4: IF is set once the byte is complete.
#[test]
fn a_master_has_seven_rates() {
    for (ctrla, period) in [
        (0, 4),
        (1 << 1, 16),
        (2 << 1, 64),
        (3 << 1, 128),
        (CLK2X, 2),
        (CLK2X | 1 << 1, 8),
        (CLK2X | 2 << 1, 32),
        (CLK2X | 3 << 1, 64),
    ] {
        let mut mcu = master(ctrla, 0);
        let start = send(&mut mcu, 0xA5);
        mcu.run_to(start + 8 * period);
        assert_eq!(mcu.get(INTFLAGS), 0, "{period}");
        mcu.run_to(start + 8 * period + 2);
        assert_eq!(mcu.get(INTFLAGS), IF, "{period}");
        let expected: Vec<u64> = (1..=16).map(|edge| edge * period / 2).collect();
        assert_eq!(edges(&mcu, SCK, start), expected);
    }
}

/// Figure 25-5 and section 25.5.2: which edges sample and which set up, with
/// each polarity.
#[test]
fn a_master_has_four_modes() {
    for mode in 0..4 {
        let mut mcu = master(1 << 1, mode);
        assert_eq!(mcu.level(SCK).bit(), Some(mode & 2 != 0));
        let start = send(&mut mcu, 0xA6);
        // The other side sets MISO up a half period before each sample.
        let sample = |bit: u64| start + 16 * bit + if mode & 1 == 0 { 8 } else { 16 };
        for bit in 0..8 {
            mcu.pin_at(MISO, drive_of(0x39 >> (7 - bit) & 1 != 0), sample(bit) - 7);
        }
        mcu.run_to(start + 140);
        assert_eq!(byte(&mcu, MOSI, (0..8).map(sample)), 0xA6, "{mode}");
        assert_eq!(mcu.get(DATA), 0x39, "{mode}");
        assert_eq!(mcu.level(SCK).bit(), Some(mode & 2 != 0));
    }
}

/// Section 25.5.1: with DORD the LSb goes first, and comes first.
#[test]
fn dord_reverses_the_bits() {
    let mut mcu = master(DORD, 0);
    let start = send(&mut mcu, 0b1100_1010);
    mcu.pin_at(MISO, High, start + 1);
    mcu.pin_at(MISO, Low, start + 7);
    mcu.run_to(start + 40);
    assert_eq!(byte(&mcu, MOSI, (0..8).map(|bit| start + 4 * bit + 2)), 0b0101_0011);
    assert_eq!(mcu.get(DATA), 0b0000_0011);
}

/// Section 25.5.4: a read of INTFLAGS and then an access of DATA clears the
/// flags. Neither does alone. In Microchip's simulator a written one does.
#[test]
fn the_flags_of_normal_mode_are_cleared_by_an_access_of_data() {
    let mut mcu = master(0, 0);
    send(&mut mcu, 1);
    mcu.run_for(40);
    mcu.get(DATA);
    assert_eq!(mcu.get(INTFLAGS), IF);
    assert_eq!(mcu.get(INTFLAGS), IF);
    mcu.get(DATA);
    assert_eq!(mcu.get(INTFLAGS), 0);
    send(&mut mcu, 1);
    mcu.run_for(40);
    mcu.put(INTFLAGS, IF).unwrap();
    assert_eq!(mcu.get(INTFLAGS), 0);
}

/// Table 7-2: the vector 26. Section 25.5.4: executing it clears IF.
#[test]
fn a_byte_requests_an_interrupt() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "
        jmp start
        .org 104
        lds r20, 0x823
        inc r21
        reti
    start:
        sei
        rjmp .-2
        "
    ));
    mcu.pin(MISO, Low);
    mcu.put(CTRLB, SSD).unwrap();
    mcu.put(INTCTRL, 1).unwrap();
    mcu.put(CTRLA, MASTER | ENABLE).unwrap();
    mcu.run_for(20);
    send(&mut mcu, 1);
    mcu.run_for(100);
    assert_eq!((mcu.r(20), mcu.r(21)), (0, 1));
}

/// Section 25.3.2.1.2: "The first write will be transmitted right away, and the
/// following write will go to the Transmit Data Buffer register." Section
/// 25.3.2.2.2: the order of the flags, a cycle apart. "The value 0x45 will be
/// lost" as DREIF is low.
#[test]
fn a_master_in_buffer_mode_sends_byte_after_byte() {
    let mut mcu = master(1 << 1, BUFEN);
    assert_eq!(mcu.get(INTFLAGS), DREIF);
    let start = send(&mut mcu, 0x43);
    assert_eq!(mcu.get(INTFLAGS), 0);
    mcu.run_to(start + 2);
    assert_eq!(mcu.get(INTFLAGS), DREIF);
    send(&mut mcu, 0x44);
    send(&mut mcu, 0x45);
    assert_eq!(mcu.get(INTFLAGS), 0);
    // The second starts a cycle after the end of the first.
    let second = start + 1 + 128 + 1;
    mcu.run_to(second);
    assert_eq!(mcu.get(INTFLAGS) & !RXCIF, DREIF);
    mcu.run_to(second + 2);
    assert_eq!(mcu.get(INTFLAGS), DREIF | RXCIF);
    mcu.run_to(second + 128);
    assert_eq!(mcu.get(INTFLAGS), DREIF | RXCIF);
    mcu.run_to(second + 132);
    assert_eq!(mcu.get(INTFLAGS), DREIF | RXCIF | TXCIF);
    let samples = |start: u64| (0..8).map(move |bit| start + 16 * bit + 8);
    assert_eq!(byte(&mcu, MOSI, samples(start + 1)), 0x43);
    assert_eq!(byte(&mcu, MOSI, samples(second)), 0x44);
    assert_eq!(edges(&mcu, SCK, start).len(), 32);
    mcu.put(INTFLAGS, TXCIF).unwrap();
    assert_eq!(mcu.get(INTFLAGS), DREIF | RXCIF);
}

/// Section 25.5.5: two bytes wait to be read and a third in the shift register,
/// which the start of the next loses: "the Buffer Overflow will not be set
/// before the start of a new serial transfer".
#[test]
fn a_fourth_byte_that_is_not_read_overflows() {
    let mut mcu = master(0, BUFEN);
    for (byte, flags) in [(1, 0), (2, 0), (3, 0), (4, BUFOVF)] {
        // MISO has the lowest bits of the number.
        let start = send(&mut mcu, 0);
        mcu.pin_at(MISO, drive_of(byte & 4 != 0), start + 1 + 4 * 5);
        mcu.pin_at(MISO, drive_of(byte & 2 != 0), start + 1 + 4 * 6);
        mcu.pin_at(MISO, drive_of(byte & 1 != 0), start + 1 + 4 * 7);
        mcu.pin_at(MISO, Low, start + 1 + 4 * 8);
        mcu.run_for(10);
        assert_eq!(mcu.get(INTFLAGS) & BUFOVF, flags, "{byte}");
        mcu.run_for(40);
    }
    assert_eq!(mcu.get(DATA), 1);
    assert_eq!(mcu.get(INTFLAGS), DREIF | RXCIF | TXCIF);
    assert_eq!(mcu.get(DATA), 2);
    assert_eq!(mcu.get(DATA), 4);
    assert_eq!(mcu.get(INTFLAGS), DREIF | TXCIF);
}

/// Section 25.5.3: each flag of buffer mode has its enable bit, and IE is that
/// of normal mode.
#[test]
fn the_flags_of_buffer_mode_request_the_interrupt() {
    for (enabled, requests) in [(0x80, 1), (0x40, 1), (0x20, 1), (0x10, 0), (0x01, 0)] {
        let mut mcu = Bench::new(avr_asm!(
            mcu = "attiny1614",
            "
            jmp start
            .org 104
            ldi r21, 1
            rjmp .-2
        start:
            sei
            rjmp .-2
            "
        ));
        mcu.pin(MISO, Low);
        mcu.put(CTRLB, SSD | BUFEN).unwrap();
        mcu.put(CTRLA, MASTER | ENABLE).unwrap();
        mcu.run_for(20);
        send(&mut mcu, 1);
        mcu.put(INTCTRL, enabled).unwrap();
        mcu.run_for(100);
        assert_eq!(mcu.r(21), requests, "{enabled:#x}");
    }
}

/// Section 25.3.2.1.3: SS as an input that is low makes a master a slave, with
/// IF, or SSIF in buffer mode. As an output, or with SSD, it does nothing.
#[test]
fn a_low_ss_makes_a_master_a_slave() {
    for (ctrlb, flags) in [(0, IF), (BUFEN, SSIF | DREIF)] {
        let mut mcu = Bench::new(IDLE);
        for (pin, drive) in [(SS, High), (MISO, Low), (SCK, HighZ), (MOSI, HighZ)] {
            mcu.pin(pin, drive);
        }
        mcu.run_for(10);
        mcu.put(PORTA_DIR, 0b1010).unwrap();
        mcu.put(CTRLB, ctrlb).unwrap();
        mcu.put(CTRLA, MASTER | ENABLE).unwrap();
        mcu.run_for(10);
        assert_eq!(mcu.get(CTRLA), MASTER | ENABLE);
        mcu.pin(SCK, Low);
        mcu.pin(SS, Low);
        mcu.run_for(4);
        assert_eq!((mcu.get(CTRLA), mcu.get(INTFLAGS)), (ENABLE, flags));
    }
    let mut mcu = master(0, 0);
    mcu.pin(SS, Low);
    mcu.run_for(4);
    assert_eq!(mcu.get(CTRLA), MASTER | ENABLE);

    let mut mcu = Bench::new(IDLE);
    mcu.put(PORTA_DIR, 0b1_1010).unwrap();
    mcu.put(PORTA_OUT, 0).unwrap();
    mcu.put(CTRLA, MASTER | ENABLE).unwrap();
    mcu.run_for(4);
    assert_eq!(mcu.get(CTRLA), MASTER | ENABLE);
}

/// Table 25-1: the direction of an output is the user's, and that of an input
/// is overridden.
#[test]
fn dir_decides_on_the_outputs_and_not_on_the_inputs() {
    let mut mcu = master(0, 0);
    // MISO is held low outside.
    mcu.put(PORTA_OUT, 0b1110).unwrap();
    mcu.put(PORTA_DIR, 0b1110).unwrap();
    mcu.run_for(4);
    assert_eq!(mcu.level(MISO), Level::Low);
    assert_eq!(mcu.level(SCK), Level::Low);
    mcu.put(PORTA_DIR, 0).unwrap();
    mcu.run_for(4);
    assert_eq!(mcu.level(SCK), Level::Floating);
    // Without the SPI they are OUT's.
    mcu.pin(MISO, HighZ);
    mcu.put(PORTA_DIR, 0b1110).unwrap();
    mcu.put(CTRLA, 0).unwrap();
    mcu.run_for(4);
    assert_eq!([MOSI, MISO, SCK].map(|pin| mcu.level(pin)), [Level::High; 3]);
}

/// Section 16.5.11: INVEN inverts what a pin has and what the peripheral reads.
#[test]
fn inven_inverts_the_clock() {
    let mut mcu = master(0, 0);
    mcu.put(PA3CTRL, 0x80).unwrap();
    mcu.run_for(4);
    assert_eq!(mcu.level(SCK), Level::High);

    // SCK that idles high at the pin does so low for the SPI.
    let mut mcu = slave(0, 0);
    mcu.put(PA3CTRL, 0x80).unwrap();
    mcu.pin(SCK, High);
    mcu.run_for(4);
    send(&mut mcu, 0x5A);
    select(&mut mcu, true);
    assert_eq!(exchange(&mut mcu, 2, 0xC3), 0x5A);
    assert_eq!(mcu.get(DATA), 0xC3);
}

// ---- slave ----

/// Figure 25-5: a slave in each of the modes.
#[test]
fn a_slave_has_four_modes() {
    for mode in 0..4 {
        let mut mcu = slave(0, mode);
        send(&mut mcu, 0xA6);
        select(&mut mcu, true);
        assert_eq!(exchange(&mut mcu, mode, 0x39), 0xA6, "{mode}");
        assert_eq!(mcu.get(INTFLAGS), IF);
        assert_eq!(mcu.get(DATA), 0x39, "{mode}");
        assert_eq!(mcu.get(INTFLAGS), 0);
    }
}

/// Section 25.5.1: DORD of a slave.
#[test]
fn a_slave_can_have_the_lsb_first() {
    let mut mcu = slave(DORD, 0);
    send(&mut mcu, 0b1100_1010);
    select(&mut mcu, true);
    assert_eq!(exchange(&mut mcu, 0, 0b0000_0111), 0b0101_0011);
    assert_eq!(mcu.get(DATA), 0b1110_0000);
}

/// Table 25-3: MISO is an output of a slave that SS selects, if DIR says so,
/// and tri-stated otherwise. SCK, MOSI and SS are inputs whatever DIR says.
#[test]
fn a_slave_has_miso_only_while_it_is_selected() {
    let mut mcu = slave(0, 0);
    assert_eq!(mcu.level(MISO), Level::Floating);
    select(&mut mcu, true);
    assert_eq!(mcu.level(MISO), Level::Low);
    assert_eq!(mcu.level(SS), Level::Low);
    mcu.put(PORTA_DIR, 0).unwrap();
    mcu.run_for(4);
    assert_eq!(mcu.level(MISO), Level::Floating);
    mcu.put(PORTA_DIR, 1 << 2).unwrap();
    select(&mut mcu, false);
    assert_eq!(mcu.level(MISO), Level::Floating);
}

/// Figure 25-2: 0x45, which is written during a byte, is ignored, with WRCOL.
#[test]
fn a_write_during_a_slaves_byte_is_ignored() {
    let mut mcu = slave(0, 0);
    send(&mut mcu, 0x43);
    select(&mut mcu, true);
    assert_eq!(exchange(&mut mcu, 0, 0), 0x43);
    send(&mut mcu, 0x44);
    mcu.pin(SCK, High);
    mcu.run_for(4);
    send(&mut mcu, 0x45);
    assert_eq!(mcu.get(INTFLAGS), IF | WRCOL);
    mcu.pin(SCK, Low);
    mcu.run_for(4);
    // Seven more bits of 0x44, and then its first again.
    for _ in 0..7 {
        for drive in [High, Low] {
            mcu.pin(SCK, drive);
            mcu.run_for(4);
        }
    }
    mcu.get(DATA);
    send(&mut mcu, 0x46);
    assert_eq!(exchange(&mut mcu, 0, 0), 0x46);
}

/// Section 25.3.2.2.1: with SS high "any partially received packet in the shift
/// register will be lost".
#[test]
fn ss_drops_a_partial_byte() {
    let mut mcu = slave(0, 0);
    select(&mut mcu, true);
    for drive in [High, Low, High, Low] {
        mcu.pin(SCK, drive);
        mcu.run_for(4);
    }
    select(&mut mcu, false);
    // It does not take the clock either.
    exchange(&mut mcu, 0, 0xFF);
    assert_eq!(mcu.get(INTFLAGS), 0);
    send(&mut mcu, 0x21);
    select(&mut mcu, true);
    assert_eq!(exchange(&mut mcu, 0, 0x9C), 0x21);
    assert_eq!(mcu.get(DATA), 0x9C);
}

/// Figures 25-3 and 25-4: with BUFWR clear a dummy byte goes first, and with it
/// set the first write goes to the shift register. 0x45 is lost.
#[test]
fn a_slave_in_buffer_mode_sends_what_is_written_ahead() {
    for (bufwr, dummies) in [(0, 1), (BUFWR, 0)] {
        let mut mcu = slave(0, BUFEN | bufwr);
        send(&mut mcu, 0x43);
        mcu.run_for(4);
        assert_eq!(mcu.get(INTFLAGS), if dummies == 1 { 0 } else { DREIF });
        select(&mut mcu, true);
        for _ in 0..dummies {
            assert_eq!(exchange(&mut mcu, 0, 0), 0);
            assert_eq!(mcu.get(INTFLAGS), RXCIF | DREIF);
            mcu.get(DATA);
        }
        send(&mut mcu, 0x44);
        assert_eq!(mcu.get(INTFLAGS), 0);
        send(&mut mcu, 0x45);
        assert_eq!(exchange(&mut mcu, 0, 0x11), 0x43);
        assert_eq!(mcu.get(DATA), 0x11);
        send(&mut mcu, 0x46);
        assert_eq!(exchange(&mut mcu, 0, 0), 0x44);
        assert_eq!(mcu.get(INTFLAGS), RXCIF | DREIF);
        assert_eq!(exchange(&mut mcu, 0, 0), 0x46);
        assert_eq!(mcu.get(INTFLAGS), RXCIF | DREIF | TXCIF);
    }
}

/// Section 25.3.2.2: SCK has to be low and high for two cycles of CLK_PER.
#[test]
fn a_clock_that_is_too_fast_for_a_slave_is_a_finding() {
    for (half, is_found) in [(2, false), (1, true)] {
        let mut mcu = slave(0, 0);
        select(&mut mcu, true);
        let start = mcu.cycles() + 4;
        for edge in 0..16 {
            mcu.pin_at(SCK, drive_of(edge % 2 == 0), start + edge * half);
        }
        if is_found {
            assert!(matches!(mcu.fault(), ComponentFault::Finding { .. }));
        } else {
            mcu.run_for(50);
            assert_eq!(mcu.get(INTFLAGS), IF);
        }
    }
}

#[test]
fn a_floating_input_is_a_finding() {
    let mut mcu = master(0, 0);
    mcu.pin(MISO, HighZ);
    send(&mut mcu, 1);
    assert!(matches!(mcu.fault(), ComponentFault::Finding { .. }));

    let mut mcu = slave(0, 0);
    mcu.pin(SS, HighZ);
    assert!(matches!(mcu.fault(), ComponentFault::Finding { .. }));
}

/// A byte that ENABLE ends has no flag.
#[test]
fn a_disabled_spi_drops_its_byte() {
    let mut mcu = master(0, 0);
    send(&mut mcu, 0xFF);
    mcu.run_for(10);
    mcu.put(CTRLA, 0).unwrap();
    mcu.run_for(60);
    mcu.put(CTRLA, MASTER | ENABLE).unwrap();
    assert_eq!(mcu.get(INTFLAGS), 0);
    let start = send(&mut mcu, 0x81);
    mcu.run_for(60);
    assert_eq!(byte(&mcu, MOSI, (0..8).map(|bit| start + 4 * bit + 2)), 0x81);
}

#[test]
fn what_no_document_settles_faults() {
    let mut mcu = Bench::new(IDLE);
    assert_fault(&mcu.put(DATA, 1).unwrap_err(), "SPI0", "disabled");

    // "A premature write will cause corruption": section 25.3.2.1.1.
    let mut mcu = master(0, 0);
    send(&mut mcu, 1);
    assert_fault(&mcu.put(DATA, 1).unwrap_err(), "SPI0", "corrupts");
    assert_fault(&mcu.put(CTRLB, SSD | 1).unwrap_err(), "SPI0", "CTRLB");
    assert_fault(&mcu.put(CTRLA, ENABLE).unwrap_err(), "SPI0", "CTRLA");

    let mut mcu = master(0, BUFEN);
    send(&mut mcu, 1);
    mcu.run_for(60);
    assert_fault(&mcu.put(INTFLAGS, RXCIF).unwrap_err(), "SPI0", "RXCIF");
    assert_fault(&mcu.put(CTRLB, SSD).unwrap_err(), "SPI0", "BUFEN");

    let mut mcu = slave(0, 0);
    mcu.pin(SCK, High);
    mcu.run_for(4);
    select(&mut mcu, true);
    mcu.pin(SCK, Low);
    assert_fault(&mcu.fault(), "SPI0", "idle level");

    let mut mcu = Bench::new(IDLE);
    mcu.pin(SS, High);
    mcu.pin(MISO, Low);
    mcu.put(CTRLA, MASTER | ENABLE).unwrap();
    mcu.run_for(4);
    send(&mut mcu, 1);
    mcu.run_for(4);
    mcu.pin(SS, Low);
    assert_fault(&mcu.fault(), "SPI0", "SS pulled low");
}

/// Table 11-1: the SPI stops in standby mode.
#[test]
fn a_byte_in_standby_mode_faults() {
    let mut mcu =
        Bench::new(avr_asm!(mcu = "attiny1614", "ldi r16, 3\n sts 0x50, r16\n sleep\n rjmp .-2"));
    mcu.pin(MISO, Low);
    mcu.put(CTRLB, SSD).unwrap();
    mcu.put(CTRLA, MASTER | ENABLE).unwrap();
    send(&mut mcu, 1);
    assert_fault(&mcu.fault(), "SPI0", "sleep mode");
}
