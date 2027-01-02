//! Tests of the DMA, which copies between SRAM and the registers of
//! peripherals, its own included.
//!
//! The core sleeps in WFI, so that a test can look at the DMA's registers
//! at the cycle it chooses: [`at`] runs to it.
//!
//! Most run on both chips. They name the registers and fields as the RP2040 has
//! them, and [`try_write`] and [`try_read`] put them where the RP2350 does.
//! Where a test of both cites the RP2040's datasheet, section 12.6 of the
//! RP2350's says the same.

use microsim_asm::pio_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Level;
use microsim_core::{ComponentFault, Fault, PeripheralFault};

use crate::both::{Chip, Kind, on_both};

const DMA: u32 = 0x5000_0000;
const SRAM: u32 = 0x2000_0000;
/// The registers of channel n follow those of channel 0 at this distance
/// (table 121).
const CHANNEL: u32 = 0x40;

// A channel's registers in its four aliases (table 119).
const READ_ADDR: u32 = 0x00;
const WRITE_ADDR: u32 = 0x04;
const TRANS_COUNT: u32 = 0x08;
const CTRL_TRIG: u32 = 0x0C;
const AL1_CTRL: u32 = 0x10;
const AL1_READ_ADDR: u32 = 0x14;
const AL1_WRITE_ADDR: u32 = 0x18;
const AL1_TRANS_COUNT_TRIG: u32 = 0x1C;
const AL2_CTRL: u32 = 0x20;
const AL2_TRANS_COUNT: u32 = 0x24;
const AL2_READ_ADDR: u32 = 0x28;
const AL2_WRITE_ADDR_TRIG: u32 = 0x2C;
const AL3_CTRL: u32 = 0x30;
const AL3_WRITE_ADDR: u32 = 0x34;
const AL3_TRANS_COUNT: u32 = 0x38;
const AL3_READ_ADDR_TRIG: u32 = 0x3C;

const INTR: u32 = 0x400;
const INTE0: u32 = 0x404;
const INTF0: u32 = 0x408;
const INTS0: u32 = 0x40C;
const INTE1: u32 = 0x414;
const INTS1: u32 = 0x41C;
const TIMER0: u32 = 0x420;
const TIMER1: u32 = 0x424;
const MULTI_CHAN_TRIGGER: u32 = 0x430;
const SNIFF_CTRL: u32 = 0x434;
const SNIFF_DATA: u32 = 0x438;
const CHAN_ABORT: u32 = 0x444;
const N_CHANNELS: u32 = 0x448;
const FIFO_LEVELS: u32 = 0x440;
const CH0_DBG_CTDREQ: u32 = 0x800;
const CH0_DBG_TCR: u32 = 0x804;

// The fields of CTRL (table 125).
const EN: u32 = 1 << 0;
const HIGH_PRIORITY: u32 = 1 << 1;
const SIZE_BYTE: u32 = 0 << 2;
const SIZE_HALFWORD: u32 = 1 << 2;
const SIZE_WORD: u32 = 2 << 2;
const INCR_READ: u32 = 1 << 4;
const INCR_WRITE: u32 = 1 << 5;
const RING_SEL: u32 = 1 << 10;
const IRQ_QUIET: u32 = 1 << 21;
const BSWAP: u32 = 1 << 22;
const SNIFF_EN: u32 = 1 << 23;
const BUSY: u32 = 1 << 24;
const WRITE_ERROR: u32 = 1 << 29;
const READ_ERROR: u32 = 1 << 30;
const AHB_ERROR: u32 = 1 << 31;
/// The RP2350's INCR_READ_REV and INCR_WRITE_REV, at bits that the RP2040 has
/// reserved.
const INCR_READ_REV: u32 = 1 << 27;
const INCR_WRITE_REV: u32 = 1 << 28;
/// TREQ_SEL 0x3f, "Permanent request, for unpaced transfers".
const PERMANENT: u32 = 0x3F << 15;

/// RING_SIZE: wrap on a boundary of `1 << bits` bytes.
fn ring(bits: u32) -> u32 {
    bits << 6
}

fn chain_to(channel: u32) -> u32 {
    channel << 11
}

fn treq(dreq: u32) -> u32 {
    dreq << 15
}

// TREQ_SEL's requests (tables 120 and 125).
const DREQ_PIO0_TX0: u32 = 0;
const DREQ_PIO0_RX0: u32 = 4;
/// The RP2350 has it at 49 (RP2350 table 1254).
const DREQ_XIP_STREAM: u32 = 37;
const TREQ_TIMER0: u32 = 0x3B;
const TREQ_TIMER1: u32 = 0x3C;

/// TIMERn with X and Y (table 145).
fn timer(x: u32, y: u32) -> u32 {
    x << 16 | y
}

/// The cycle the tests start at, with the core asleep.
const START: u64 = 10;

/// A chip whose ROM sleeps, at [`START`], with the DMA out of reset.
fn chip_of(kind: Kind) -> Chip {
    let mut chip = kind.chip();
    chip.release("DMA");
    at(&mut chip, START);
    chip
}

/// Run to `cycle`. A register read then reads what it was at that cycle.
fn at(chip: &mut Chip, cycle: u64) {
    chip.at(cycle);
}

fn release(chip: &mut Chip, name: &str) {
    chip.release(name);
}

/// Where the chip has `register`, and whether that is a channel's CTRL.
fn place(chip: &Chip, register: u32) -> (u32, bool) {
    let moved = (TIMER0..CH0_DBG_CTDREQ).contains(&(register & 0xFFF));
    let register = if moved && chip.kind().is_rp2350() { register + 0x20 } else { register };
    let ctrl = [CTRL_TRIG, AL1_CTRL, AL2_CTRL, AL3_CTRL].contains(&(register & 0x3F));
    (DMA + register, ctrl && register & 0xFFF < INTR)
}

/// The RP2040's CTRL as the RP2350 has it: the fields from RING_SIZE on are two
/// bits further up, as each of INCR_READ and INCR_WRITE has its REV after it.
fn ctrl_moved(ctrl: u32) -> u32 {
    let flag = |from: u32, to: u32| if ctrl & from != 0 { 1 << to } else { 0 };
    ctrl & 0xE000_001F
        | flag(INCR_READ_REV, 5)
        | flag(INCR_WRITE, 6)
        | flag(INCR_WRITE_REV, 7)
        | (ctrl & 0x01FF_FFC0) << 2
}

/// The other way around.
fn ctrl_moved_back(ctrl: u32) -> u32 {
    assert_eq!(ctrl & 0b11 << 27, 0, "reserved");
    let flag = |from: u32, to: u32| if ctrl & 1 << from != 0 { to } else { 0 };
    ctrl & 0xE000_001F
        | flag(5, INCR_READ_REV)
        | flag(6, INCR_WRITE)
        | flag(7, INCR_WRITE_REV)
        | ctrl >> 2 & 0x01FF_FFC0
}

fn try_write(chip: &mut Chip, register: u32, value: u32) -> Result<(), Fault> {
    let (addr, is_ctrl) = place(chip, register);
    let moved = is_ctrl && chip.kind().is_rp2350();
    chip.write(addr, Size::Word, if moved { ctrl_moved(value) } else { value })
}

fn try_read(chip: &mut Chip, register: u32) -> Result<u32, Fault> {
    let (addr, is_ctrl) = place(chip, register);
    let moved = is_ctrl && chip.kind().is_rp2350();
    let value = chip.read(addr, Size::Word)?;
    Ok(if moved { ctrl_moved_back(value) } else { value })
}

fn write(chip: &mut Chip, register: u32, value: u32) {
    try_write(chip, register, value).unwrap();
}

fn read(chip: &mut Chip, register: u32) -> u32 {
    try_read(chip, register).unwrap()
}

/// Write a register of channel `channel`.
fn ch_write(chip: &mut Chip, channel: u32, register: u32, value: u32) {
    write(chip, CHANNEL * channel + register, value);
}

fn ch_read(chip: &mut Chip, channel: u32, register: u32) -> u32 {
    read(chip, CHANNEL * channel + register)
}

/// Put `words` into SRAM from `addr` up.
fn fill(chip: &mut Chip, addr: u32, words: &[u32]) {
    for (addr, &word) in (addr..).step_by(4).zip(words) {
        chip.write(addr, Size::Word, word).unwrap();
    }
}

/// `count` words of SRAM from `addr` up.
fn words(chip: &mut Chip, addr: u32, count: usize) -> Vec<u32> {
    (addr..).step_by(4).take(count).map(|addr| chip.read(addr, Size::Word).unwrap()).collect()
}

/// Set up channel `channel` to transfer `count` times from `from` to `to`,
/// unpaced and chaining to nothing, with `ctrl` besides, without starting
/// it.
fn set_up(chip: &mut Chip, channel: u32, from: u32, to: u32, count: u32, ctrl: u32) {
    ch_write(chip, channel, READ_ADDR, from);
    ch_write(chip, channel, WRITE_ADDR, to);
    ch_write(chip, channel, TRANS_COUNT, count);
    ch_write(chip, channel, AL1_CTRL, EN | PERMANENT | chain_to(channel) | ctrl);
}

/// [`set_up`], and start the channel with a write to CTRL_TRIG.
fn start(chip: &mut Chip, channel: u32, from: u32, to: u32, count: u32, ctrl: u32) {
    set_up(chip, channel, from, to, count, ctrl);
    ch_write(chip, channel, CTRL_TRIG, EN | PERMANENT | chain_to(channel) | ctrl);
}

/// Words, copied from one buffer to another, incrementing both addresses.
const COPY: u32 = SIZE_WORD | INCR_READ | INCR_WRITE;
const FROM: u32 = SRAM + 0x1000;
/// In another bank of the SRAM, as the DMA's reads and writes wait for each
/// other in one.
const TO: u32 = 0x2004_0000;

/// The DMA's fault for `what`.
fn unmodelled(kind: Kind, what: &'static str) -> Fault {
    let fault = PeripheralFault::Unmodelled { what };
    kind.fault(ComponentFault::Peripheral { peripheral: "DMA".into(), fault })
}

// ---- transfers ----

/// A channel copies one word a cycle, as the DMA "can perform one read
/// access and one write access, up to 32 bits in size, every clock cycle".
/// The first writes four cycles after the trigger.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5. The datasheet does not
/// give the cycles from the trigger to the first write, which are an RP2040
/// B1's.
fn a_channel_copies_a_word_a_cycle(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[1, 2, 3, 4, 5, 6, 7, 8]);
    start(&mut chip, 0, FROM, TO, 8, COPY);
    for cycle in START..START + 4 {
        at(&mut chip, cycle);
        assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), 8, "{cycle}");
    }
    for written in 1..=8 {
        at(&mut chip, START + 3 + written);
        assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), 8 - written as u32, "{written}");
    }
    assert_eq!(words(&mut chip, TO, 9), [1, 2, 3, 4, 5, 6, 7, 8, 0]);
}

/// An access of the DMA to the APB takes as long as the bridge needs for it: a
/// write 4 cycles and a read 3.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.1.3: "APB bus accesses take
/// two cycles minimum", and the bridge adds "an additional cycle to read
/// accesses" and "two additional cycles to write accesses".
fn a_channel_waits_for_the_apb(kind: Kind) {
    const WDSEL: u32 = 0x4000_C004;
    let cycles = |from, to| {
        let mut chip = chip_of(kind);
        start(&mut chip, 0, from, to, 4, SIZE_WORD);
        let mut left = 4;
        let mut ends = Vec::new();
        for cycle in START + 1..START + 30 {
            at(&mut chip, cycle);
            let now = ch_read(&mut chip, 0, TRANS_COUNT);
            if now < left {
                ends.push(cycle - START);
            }
            left = now;
        }
        ends
    };
    assert_eq!(cycles(FROM, TO), [4, 5, 6, 7]);
    assert_eq!(cycles(FROM, WDSEL), [7, 11, 15, 19]);
    assert_eq!(cycles(WDSEL, TO), [6, 9, 12, 15]);
}

/// BUSY "goes high when the channel starts a new transfer sequence, and
/// low when the last transfer of that sequence completes".
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, BUSY.
fn a_channel_is_busy_until_its_last_transfer_has_written(kind: Kind) {
    let mut chip = chip_of(kind);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    start(&mut chip, 0, FROM, TO, 3, COPY);
    assert_ne!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    at(&mut chip, START + 5);
    assert_ne!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    at(&mut chip, START + 6);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
}

/// READ_ADDR and WRITE_ADDR are "the next address to be read" and
/// written, and TRANS_COUNT "the number of transfers remaining". They read
/// less the transfers that are in flight: erratum RP2040-E12 says
/// the value "is adjusted downward by the number of in-flight transfers".
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 122 to 124 and appendix
/// B.3.1.
fn the_registers_of_a_running_channel_show_its_progress(kind: Kind) {
    let mut chip = chip_of(kind);
    start(&mut chip, 0, FROM, TO, 4, COPY);
    at(&mut chip, START + 5);
    // Two transfers have written, and the others are in flight.
    assert_eq!(ch_read(&mut chip, 0, READ_ADDR), FROM + 8);
    assert_eq!(ch_read(&mut chip, 0, WRITE_ADDR), TO + 8);
    assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), 2);
    at(&mut chip, START + 7);
    assert_eq!(ch_read(&mut chip, 0, READ_ADDR), FROM + 16);
    assert_eq!(ch_read(&mut chip, 0, WRITE_ADDR), TO + 16);
}

/// Where an address does not increment, it still reads less the transfers
/// that are in flight: erratum RP2040-E12, "This logic does not take
/// into account that READ_ADDR and WRITE_ADDR do not increment linearly
/// for some transfer modes".
///
/// RP2040-datasheet build 4c5ccacb2c2f appendix B.3.1.
fn an_address_that_does_not_increment_reads_wrong_while_a_transfer_is_in_flight(kind: Kind) {
    let mut chip = chip_of(kind);
    start(&mut chip, 0, FROM, TO, 4, SIZE_WORD);
    at(&mut chip, START + 5);
    assert_eq!(ch_read(&mut chip, 0, READ_ADDR), FROM - 8);
    assert_eq!(ch_read(&mut chip, 0, WRITE_ADDR), TO - 8);
    at(&mut chip, START + 7);
    assert_eq!(ch_read(&mut chip, 0, READ_ADDR), FROM);
}

/// Without INCR_READ every read is "directed to the same, initial
/// address", and without INCR_WRITE every write.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, INCR_WRITE and
/// INCR_READ.
fn an_address_increments_only_if_the_channel_says_so(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[1, 2, 3]);
    start(&mut chip, 0, FROM, TO, 3, SIZE_WORD | INCR_READ);
    at(&mut chip, START + 6);
    assert_eq!(words(&mut chip, TO, 2), [3, 0], "each read wrote the same word");
    at(&mut chip, START + 8);
    start(&mut chip, 1, FROM, TO + 0x10, 3, SIZE_WORD | INCR_WRITE);
    at(&mut chip, START + 14);
    assert_eq!(words(&mut chip, TO + 0x10, 4), [1, 1, 1, 0], "each write read the same word");
}

/// DATA_SIZE sets "the size of each bus transfer (byte/halfword/word).
/// READ_ADDR and WRITE_ADDR advance by this amount (1/2/4 bytes) with each
/// transfer".
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, DATA_SIZE.
fn bytes_and_halfwords_move_the_addresses_by_their_size(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[0x4433_2211, 0x8877_6655]);
    start(&mut chip, 0, FROM, TO, 3, SIZE_BYTE | INCR_READ | INCR_WRITE);
    start(&mut chip, 1, FROM, TO + 0x10, 3, SIZE_HALFWORD | INCR_READ | INCR_WRITE);
    at(&mut chip, START + 10);
    assert_eq!(words(&mut chip, TO, 1), [0x0033_2211]);
    assert_eq!(words(&mut chip, TO + 0x10, 2), [0x4433_2211, 0x6655]);
    assert_eq!(ch_read(&mut chip, 0, READ_ADDR), FROM + 3);
    assert_eq!(ch_read(&mut chip, 1, WRITE_ADDR), TO + 0x16);
}

/// BSWAP: "For byte data, this has no effect. For halfword data, the two
/// bytes of each halfword are swapped. For word data, the four bytes of
/// each word are swapped to reverse order."
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, BSWAP.
fn bswap_reverses_the_bytes_of_each_transfer(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[0x4433_2211]);
    start(&mut chip, 0, FROM, TO, 1, COPY | BSWAP);
    start(&mut chip, 1, FROM, TO + 4, 2, SIZE_HALFWORD | INCR_READ | INCR_WRITE | BSWAP);
    start(&mut chip, 2, FROM, TO + 8, 1, SIZE_BYTE | BSWAP);
    at(&mut chip, START + 8);
    assert_eq!(words(&mut chip, TO, 3), [0x1122_3344, 0x3344_1122, 0x11]);
}

/// With RING_SIZE n, "only the lower n bits of the address will change",
/// of the read address with RING_SEL 0 and of the write address with 1.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, RING_SEL and RING_SIZE.
fn a_ring_wraps_an_address_on_its_boundary(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[1, 2, 3, 4]);
    // An 8-byte ring of the read address: 1, 2, 1, 2, 1.
    start(&mut chip, 0, FROM, TO, 5, COPY | ring(3));
    at(&mut chip, START + 8);
    assert_eq!(words(&mut chip, TO, 6), [1, 2, 1, 2, 1, 0]);
    // An 8-byte ring of the write address: 4 words onto 2.
    at(&mut chip, START + 11);
    start(&mut chip, 1, FROM, TO + 0x20, 4, COPY | ring(3) | RING_SEL);
    at(&mut chip, START + 18);
    assert_eq!(words(&mut chip, TO + 0x20, 3), [3, 4, 0]);
    assert_eq!(ch_read(&mut chip, 1, WRITE_ADDR), TO + 0x20);
}

/// The DMA writes to the registers of a peripheral as to memory: here to
/// its own, as a channel that loads control blocks does.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.2.2: "Channel A is
/// configured to perform a wrapped transfer from memory to channel B’s
/// control registers".
fn a_channel_writes_the_registers_of_a_peripheral(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[0x1234_5678, 0x9ABC_DEF0]);
    start(&mut chip, 0, FROM, DMA + CHANNEL * 5 + READ_ADDR, 2, COPY);
    at(&mut chip, START + 5);
    assert_eq!(ch_read(&mut chip, 5, READ_ADDR), 0x1234_5678);
    assert_eq!(ch_read(&mut chip, 5, WRITE_ADDR), 0x9ABC_DEF0);
}

// ---- aliases and triggers ----

/// "Each alias ... exposes the same four physical registers, but in a
/// different order."
///
/// RP2040-datasheet build 4c5ccacb2c2f table 119.
fn the_aliases_show_the_registers_in_their_orders(kind: Kind) {
    let mut chip = chip_of(kind);
    ch_write(&mut chip, 3, AL1_READ_ADDR, FROM);
    ch_write(&mut chip, 3, AL2_TRANS_COUNT, 7);
    ch_write(&mut chip, 3, AL3_WRITE_ADDR, TO);
    ch_write(&mut chip, 3, AL2_CTRL, SIZE_HALFWORD);
    for (register, value) in [
        (READ_ADDR, FROM),
        (AL1_READ_ADDR, FROM),
        (AL2_READ_ADDR, FROM),
        (WRITE_ADDR, TO),
        (AL1_WRITE_ADDR, TO),
        (AL3_WRITE_ADDR, TO),
        (AL2_TRANS_COUNT, 0),
        (AL3_TRANS_COUNT, 0),
        (AL1_CTRL, SIZE_HALFWORD),
        (AL3_CTRL, SIZE_HALFWORD),
    ] {
        assert_eq!(ch_read(&mut chip, 3, register), value, "{register:#x}");
    }
    assert_eq!(read(&mut chip, CH0_DBG_TCR + 3 * CHANNEL), 7);
}

/// "Writing to the trigger register starts the channel", the last of each
/// alias. A write to any other register does not.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.2.1.
fn a_write_to_a_trigger_register_starts_the_channel(kind: Kind) {
    let triggers = [
        (CTRL_TRIG, EN | PERMANENT | COPY),
        (AL1_TRANS_COUNT_TRIG, 2),
        (AL2_WRITE_ADDR_TRIG, TO),
        (AL3_READ_ADDR_TRIG, FROM),
    ];
    for (trigger, value) in triggers {
        let mut chip = chip_of(kind);
        set_up(&mut chip, 0, FROM, TO, 2, COPY);
        ch_write(&mut chip, 0, AL1_CTRL, EN | PERMANENT | COPY);
        for (register, value) in [(READ_ADDR, FROM), (WRITE_ADDR, TO), (TRANS_COUNT, 2)] {
            ch_write(&mut chip, 0, register, value);
        }
        assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0, "not a trigger");
        ch_write(&mut chip, 0, trigger, value);
        assert_ne!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0, "{trigger:#x}");
    }
}

/// Writing TRANS_COUNT "sets the RELOAD value", copied into the live
/// counter each time the channel is triggered, and shown by DBG_TCR. A
/// write while the channel runs does not change its sequence.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 124 and table 153.
fn trans_count_sets_the_length_of_the_next_sequence(kind: Kind) {
    let mut chip = chip_of(kind);
    start(&mut chip, 0, FROM, TO, 4, COPY);
    ch_write(&mut chip, 0, TRANS_COUNT, 2);
    assert_eq!(read(&mut chip, CH0_DBG_TCR), 2);
    at(&mut chip, START + 4);
    assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), 3, "the sequence in progress goes on");
    at(&mut chip, START + 7);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    ch_write(&mut chip, 0, AL3_READ_ADDR_TRIG, FROM);
    assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), 2, "the next is as long as written");
    assert_eq!(read(&mut chip, CH0_DBG_TCR), 2, "and so is the one after");
}

/// "If TRANS_COUNT is the channel trigger ..., the channel will start
/// immediately, and the value just written will be used".
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.1.2.
fn a_trigger_at_trans_count_starts_a_sequence_of_the_value_written(kind: Kind) {
    let mut chip = chip_of(kind);
    set_up(&mut chip, 0, FROM, TO, 9, COPY);
    ch_write(&mut chip, 0, AL1_TRANS_COUNT_TRIG, 3);
    assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), 3);
    at(&mut chip, START + 6);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
}

/// A trigger does not start a channel that is disabled, with CTRL_TRIG's
/// "just-written value of EN" if that is the trigger, nor one that is
/// running already.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.2.1, and section 2.5.2:
/// "Triggering a channel which is already running has no effect."
fn a_trigger_does_not_start_a_disabled_or_running_channel(kind: Kind) {
    let mut chip = chip_of(kind);
    set_up(&mut chip, 0, FROM, TO, 4, COPY);
    ch_write(&mut chip, 0, CTRL_TRIG, PERMANENT | COPY);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0, "disabled by the trigger");
    ch_write(&mut chip, 0, AL1_CTRL, PERMANENT | COPY);
    ch_write(&mut chip, 0, AL3_READ_ADDR_TRIG, FROM);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0, "disabled before");

    ch_write(&mut chip, 0, CTRL_TRIG, EN | PERMANENT | COPY);
    at(&mut chip, START + 5);
    ch_write(&mut chip, 0, AL1_TRANS_COUNT_TRIG, 4);
    assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), 2, "the count is not reloaded");
    at(&mut chip, START + 7);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
}

/// MULTI_CHAN_TRIGGER: "Writing a 1 to the relevant bit is the same as
/// writing to that channel's trigger register". It reads as 0.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 146.
fn multi_chan_trigger_starts_the_channels_it_names(kind: Kind) {
    let mut chip = chip_of(kind);
    for channel in [1, 4, 6] {
        set_up(&mut chip, channel, FROM, TO + 0x10 * channel, 1, COPY);
    }
    write(&mut chip, MULTI_CHAN_TRIGGER, 1 << 1 | 1 << 6);
    let busy = [1, 4, 6].map(|channel| ch_read(&mut chip, channel, AL1_CTRL) & BUSY != 0);
    assert_eq!(busy, [true, false, true]);
    assert_eq!(read(&mut chip, MULTI_CHAN_TRIGGER), 0);
}

/// "writing all-zeroes to a trigger register does not start the channel",
/// and with IRQ_QUIET raises its interrupt.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.2.3.
fn a_null_trigger_starts_nothing_and_raises_the_interrupt_of_a_quiet_channel(kind: Kind) {
    let mut chip = chip_of(kind);
    set_up(&mut chip, 0, FROM, TO, 4, COPY);
    set_up(&mut chip, 1, FROM, TO, 4, COPY | IRQ_QUIET);
    ch_write(&mut chip, 0, AL3_READ_ADDR_TRIG, 0);
    ch_write(&mut chip, 1, AL3_READ_ADDR_TRIG, 0);
    for channel in [0, 1] {
        assert_eq!(ch_read(&mut chip, channel, AL1_CTRL) & BUSY, 0);
    }
    assert_eq!(read(&mut chip, INTR), 1 << 1);
}

// ---- chaining ----

/// "When a channel completes, it can name a different channel to
/// immediately be triggered", which starts the sequence its TRANS_COUNT
/// was last written with. The other's first write comes four cycles after the
/// last of the first, as on an RP2040 B1.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.2.2.
fn a_channel_that_completes_starts_the_channel_chain_to_names(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[1, 2, 3, 4]);
    set_up(&mut chip, 7, FROM + 8, TO + 8, 2, COPY);
    ch_write(&mut chip, 7, TRANS_COUNT, 2);
    ch_write(&mut chip, 2, READ_ADDR, FROM);
    ch_write(&mut chip, 2, WRITE_ADDR, TO);
    ch_write(&mut chip, 2, TRANS_COUNT, 2);
    ch_write(&mut chip, 2, CTRL_TRIG, EN | PERMANENT | COPY | chain_to(7));
    at(&mut chip, START + 5);
    assert_ne!(ch_read(&mut chip, 7, AL1_CTRL) & BUSY, 0, "started as 2 completed");
    at(&mut chip, START + 8);
    assert_eq!(ch_read(&mut chip, 7, TRANS_COUNT), 2);
    at(&mut chip, START + 9);
    assert_eq!(ch_read(&mut chip, 7, TRANS_COUNT), 1);
    at(&mut chip, START + 10);
    assert_eq!(words(&mut chip, TO, 4), [1, 2, 3, 4]);
    assert_eq!(ch_read(&mut chip, 7, AL1_CTRL) & BUSY, 0);
}

/// "Setting CHAIN_TO to a channel’s own index means no chaining will take
/// place".
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.2.2.
fn a_channel_that_chains_to_itself_chains_to_nothing(kind: Kind) {
    let mut chip = chip_of(kind);
    ch_write(&mut chip, 3, TRANS_COUNT, 1);
    ch_write(&mut chip, 3, CTRL_TRIG, EN | PERMANENT | COPY | chain_to(3));
    at(&mut chip, START + 7);
    assert_eq!(ch_read(&mut chip, 3, AL1_CTRL) & BUSY, 0);
    assert_eq!(ch_read(&mut chip, 3, TRANS_COUNT), 0);
}

/// CTRL resets to 0, so that CHAIN_TO names channel 0 for every channel.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, and an RP2040 B1. rp2040.svd,
/// version 0.1, has CHAIN_TO name the channel itself. RP2350 datasheet, build
/// f6dffdf503a8, table 1259: "this field resets to 0, so channels 1 and above
/// will chain to channel 0 by default".
fn a_channels_chain_to_resets_to_channel_0(kind: Kind) {
    let mut chip = chip_of(kind);
    for channel in 0..kind.pick(12, 16) {
        assert_eq!(ch_read(&mut chip, channel, AL1_CTRL), 0, "{channel}");
    }
}

/// Control blocks: one channel loads TRANS_COUNT and READ_ADDR_TRIG of
/// another from a list, through alias 3, with a ring of 8 bytes on its
/// write address. The other chains back to it, and stops at the null
/// trigger that ends the list, which with IRQ_QUIET raises its interrupt.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.6.2, as in its example
/// `dma/control_blocks/control_blocks.c`.
fn a_channel_runs_another_from_a_list_of_control_blocks(kind: Kind) {
    let mut chip = chip_of(kind);
    let (control, data) = (0, 1);
    let text = SRAM + 0x3000;
    fill(&mut chip, text, &[0x6463_6261, 0x6867_6665]);
    let blocks = [3, text, 4, text + 3, 1, text + 7, 0, 0];
    fill(&mut chip, FROM, &blocks);
    let registers = DMA + CHANNEL * data + AL3_TRANS_COUNT;
    set_up(&mut chip, control, FROM, registers, 2, COPY | ring(3) | RING_SEL | IRQ_QUIET);
    let ctrl = SIZE_BYTE | INCR_READ | INCR_WRITE | IRQ_QUIET | chain_to(control);
    ch_write(&mut chip, data, WRITE_ADDR, TO);
    ch_write(&mut chip, data, AL1_CTRL, EN | PERMANENT | ctrl);
    write(&mut chip, MULTI_CHAN_TRIGGER, 1 << control);
    at(&mut chip, START + 40);
    let copied: Vec<u8> = words(&mut chip, TO, 2).iter().flat_map(|w| w.to_le_bytes()).collect();
    assert_eq!(&copied, b"abcdefgh");
    assert_eq!(read(&mut chip, INTR), 1 << data, "only the null trigger raised it");
    assert_eq!(ch_read(&mut chip, control, READ_ADDR), FROM + 32);
}

// ---- scheduling ----

/// "When multiple channels are active at the same time, the DMA shares
/// bandwidth evenly between the channels, with round-robin over all
/// channels which are currently requesting data transfers."
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.
fn channels_that_run_at_once_take_turns(kind: Kind) {
    let mut chip = chip_of(kind);
    for channel in 0..3 {
        set_up(&mut chip, channel, FROM, TO + 0x100 * channel, 4, COPY);
    }
    write(&mut chip, MULTI_CHAN_TRIGGER, 0b111);
    at(&mut chip, START + 9);
    let counts = [0, 1, 2].map(|channel| ch_read(&mut chip, channel, TRANS_COUNT));
    assert_eq!(counts, [2, 2, 2]);
}

/// HIGH_PRIORITY: "in each scheduling round, all high priority channels
/// are considered first, and then only a single low priority channel,
/// before returning to the high priority channels". Here channels 1 and 2
/// have it: the order is 1, 2, 0, 1, 2, 3.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, HIGH_PRIORITY.
fn high_priority_channels_go_first_in_each_round(kind: Kind) {
    let mut chip = chip_of(kind);
    for channel in 0..4 {
        let priority = if channel == 1 || channel == 2 { HIGH_PRIORITY } else { 0 };
        set_up(&mut chip, channel, FROM, TO + 0x100 * channel, 4, COPY | priority);
    }
    write(&mut chip, MULTI_CHAN_TRIGGER, 0b1111);
    at(&mut chip, START + 9);
    let counts = [0, 1, 2, 3].map(|channel| ch_read(&mut chip, channel, TRANS_COUNT));
    assert_eq!(counts, [3, 2, 2, 3]);
}

// ---- pausing and aborting ----

/// "Clearing EN while BUSY is high pauses the channel, and BUSY will stay
/// high while paused." Setting EN again goes on with the sequence.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, BUSY and EN.
fn clearing_en_pauses_a_channel(kind: Kind) {
    let mut chip = chip_of(kind);
    start(&mut chip, 0, FROM, TO, 6, COPY);
    at(&mut chip, START + 2);
    ch_write(&mut chip, 0, AL1_CTRL, PERMANENT | COPY);
    at(&mut chip, START + 10);
    // The transfers issued at START, START + 1 and START + 2 have written.
    assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), 3);
    assert_ne!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    ch_write(&mut chip, 0, AL1_CTRL, EN | PERMANENT | COPY);
    at(&mut chip, START + 16);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    assert_eq!(ch_read(&mut chip, 0, WRITE_ADDR), TO + 24);
}

/// CHAN_ABORT "clears the transfer counter and forces the channel into an
/// inactive state". It reads as 0 at once: erratum RP2040-E13, "the ABORT
/// bit does not wait for these in-flight transfers to complete before
/// clearing". A channel with nothing in flight raises no interrupt.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.5.3, table 150 and
/// appendix B.3.2.
fn chan_abort_ends_a_paused_channels_sequence(kind: Kind) {
    let mut chip = chip_of(kind);
    start(&mut chip, 0, FROM, TO, 6, COPY);
    ch_write(&mut chip, 0, AL1_CTRL, PERMANENT | COPY);
    at(&mut chip, START + 7);
    write(&mut chip, CHAN_ABORT, 1);
    assert_eq!(read(&mut chip, CHAN_ABORT), 0);
    assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), 0);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    assert_eq!(read(&mut chip, INTR), 0);
}

/// The transfers in flight when their channel is aborted "cannot be revoked":
/// the channel stays BUSY until they have written, and then completes as
/// normal, raising its interrupt, as erratum RP2040-E13 has it.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.5.3 and appendix B.3.2.
fn an_aborted_channel_completes_with_its_transfers_in_flight(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[1, 2, 3, 4]);
    start(&mut chip, 0, FROM, TO, 4, COPY);
    at(&mut chip, START + 1);
    write(&mut chip, CHAN_ABORT, 1);
    assert_ne!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    at(&mut chip, START + 5);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    assert_eq!(read(&mut chip, INTR), 1);
    assert_eq!(words(&mut chip, TO, 3), [1, 2, 0]);
}

// ---- bus errors ----

/// An address that nothing has is a bus error. The channel "halts when it
/// encounters any bus error, and always raises its channel IRQ flag":
/// READ_ERROR for a read, WRITE_ERROR for a write, and AHB_ERROR for
/// either. The address register shows where. On an RP2040 B1 it is off by the
/// transfers that were in flight, which the model is not.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, AHB_ERROR, READ_ERROR
/// and WRITE_ERROR.
fn a_bus_error_halts_the_channel_with_its_interrupt(kind: Kind) {
    const NOWHERE: u32 = 0x3000_0000;
    let mut chip = chip_of(kind);
    start(&mut chip, 0, NOWHERE, TO, 4, COPY | IRQ_QUIET);
    start(&mut chip, 1, FROM, NOWHERE, 4, COPY | IRQ_QUIET);
    at(&mut chip, START + 7);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & !0xFF_FFFF, AHB_ERROR | READ_ERROR);
    assert_eq!(ch_read(&mut chip, 1, AL1_CTRL) & !0xFF_FFFF, AHB_ERROR | WRITE_ERROR);
    assert_eq!(ch_read(&mut chip, 0, READ_ADDR), NOWHERE);
    assert_eq!(ch_read(&mut chip, 1, WRITE_ADDR), NOWHERE);
    assert_eq!(read(&mut chip, INTR), 0b11);
}

/// The DMA does not reach the SIO: a read or a write there is a bus error, and
/// leaves the SIO as it was.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.3.1: the SIO "is accessed via
/// each processor's IOPORT: this is an auxiliary bus port on the Cortex-M0+".
/// Section 2.1 lists the ports of the crossbar that the DMA is on, and the SIO
/// has none. Section 2.2: "Unmapped address ranges raise a bus error when
/// accessed."
fn an_access_to_the_sio_is_a_bus_error(kind: Kind) {
    const GPIO_OUT: u32 = 0xD000_0010;
    const SPINLOCK0: u32 = 0xD000_0100;
    const SPINLOCK_ST: u32 = 0xD000_005C;
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[1]);
    start(&mut chip, 0, SPINLOCK0, TO, 1, COPY);
    start(&mut chip, 1, FROM, GPIO_OUT, 1, COPY);
    at(&mut chip, START + 7);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & !0xFF_FFFF, AHB_ERROR | READ_ERROR);
    assert_eq!(ch_read(&mut chip, 1, AL1_CTRL) & !0xFF_FFFF, AHB_ERROR | WRITE_ERROR);
    assert_eq!(chip.read(SPINLOCK_ST, Size::Word), Ok(0), "not claimed");
    assert_eq!(chip.read(GPIO_OUT, Size::Word), Ok(0), "not written");
}

/// READ_ERROR and WRITE_ERROR: "Write one to clear."
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125.
fn writing_one_clears_an_error_flag(kind: Kind) {
    let mut chip = chip_of(kind);
    start(&mut chip, 0, 0x3000_0000, TO, 1, COPY);
    at(&mut chip, START + 2);
    let ctrl = ch_read(&mut chip, 0, AL1_CTRL);
    ch_write(&mut chip, 0, AL1_CTRL, ctrl & !READ_ERROR);
    assert_ne!(ch_read(&mut chip, 0, AL1_CTRL) & READ_ERROR, 0, "writing 0 keeps it");
    ch_write(&mut chip, 0, AL1_CTRL, ctrl);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & (READ_ERROR | AHB_ERROR), 0);
}

/// The atomic clear of CTRL clears the error flags it names, and an atomic
/// write of another field keeps them.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.1.2, "Addr + 0x3000 :
/// atomic bitmask clear on write", and table 125.
fn an_atomic_write_of_ctrl_clears_only_the_error_flags_it_names(kind: Kind) {
    for ctrl in [AL1_CTRL, AL2_CTRL, AL3_CTRL, CTRL_TRIG] {
        let mut chip = chip_of(kind);
        start(&mut chip, 0, 0x3000_0000, TO, 1, COPY);
        at(&mut chip, START + 2);
        ch_write(&mut chip, 0, ctrl + 0x3000, EN);
        ch_write(&mut chip, 0, ctrl + 0x2000, HIGH_PRIORITY);
        let held = ch_read(&mut chip, 0, AL1_CTRL);
        assert_eq!(held & (READ_ERROR | HIGH_PRIORITY | EN), READ_ERROR | HIGH_PRIORITY);
        ch_write(&mut chip, 0, ctrl + 0x3000, READ_ERROR);
        assert_eq!(ch_read(&mut chip, 0, AL1_CTRL), held & !(READ_ERROR | AHB_ERROR));
    }
}

// ---- interrupts ----

/// A channel raises its interrupt "On the completion of each transfer
/// sequence, if CTRL.IRQ_QUIET is disabled". INTS0 and INTS1 show those
/// that INTE0 and INTE1 pass, and writing a bit mask to INTR, INTS0 or
/// INTS1 clears them.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.4 and tables 138 to
/// 144.
fn a_channel_raises_its_interrupt_when_it_completes(kind: Kind) {
    let mut chip = chip_of(kind);
    start(&mut chip, 0, FROM, TO, 1, COPY);
    start(&mut chip, 1, FROM, TO, 1, COPY);
    start(&mut chip, 2, FROM, TO, 1, COPY | IRQ_QUIET);
    write(&mut chip, INTE0, 1 << 1);
    write(&mut chip, INTE1, 1 << 0 | 1 << 1);
    at(&mut chip, START + 7);
    assert_eq!(read(&mut chip, INTR), 0b011);
    assert_eq!(read(&mut chip, INTS0), 0b010);
    assert_eq!(read(&mut chip, INTS1), 0b011);
    write(&mut chip, INTS0, 0b010);
    assert_eq!(read(&mut chip, INTR), 0b001);
    write(&mut chip, INTR, 0b001);
    assert_eq!(read(&mut chip, INTS1), 0);
}

/// The atomic clear of INTR, INTS0 and INTS1 clears the channels it names, and
/// no others.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.1.2, "Addr + 0x3000 :
/// atomic bitmask clear on write", and tables 138, 141 and 144.
fn an_atomic_clear_clears_the_channels_interrupts_it_names(kind: Kind) {
    let mut chip = chip_of(kind);
    for channel in 0..4 {
        start(&mut chip, channel, FROM, TO, 1, COPY);
    }
    write(&mut chip, INTE0, 0b1111);
    write(&mut chip, INTE1, 0b1111);
    at(&mut chip, START + 8);
    for (register, clear, left) in
        [(INTR, 0b0001, 0b1110), (INTS0, 0b0010, 0b1100), (INTS1, 0b0100, 0b1000)]
    {
        write(&mut chip, register + 0x3000, clear);
        assert_eq!(read(&mut chip, INTR), left);
    }
}

/// INTF0 forces IRQ 0's status until it is cleared.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 140.
fn intf_forces_an_interrupt(kind: Kind) {
    let mut chip = chip_of(kind);
    write(&mut chip, INTF0, 1 << 5);
    assert_eq!(read(&mut chip, INTS0), 1 << 5);
    assert_eq!(read(&mut chip, INTR), 0, "INTR ignores forcing");
    write(&mut chip, INTF0, 0);
    assert_eq!(read(&mut chip, INTS0), 0);
}

/// The DMA's interrupts are 11 and 12 on the RP2040 and 10 to 13 on the RP2350,
/// requested from the third cycle after the one the channel completes at, as on
/// an RP2040 B1, and on the RP2350 a cycle earlier.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 81: DMA_IRQ_0 is 11 and
/// DMA_IRQ_1 is 12. RP2350 datasheet, build f6dffdf503a8, table 95 and section
/// 12.6.1.
fn the_dma_requests_its_interrupts(kind: Kind) {
    let numbers = kind.pick(&[11, 12][..], &[10, 11, 12, 13]);
    for (line, number) in (0..).zip(numbers) {
        let mut chip = chip_of(kind);
        start(&mut chip, 0, FROM, TO, 2, COPY);
        chip.write(DMA + INTE0 + 0x10 * line, Size::Word, 1).unwrap();
        let from = START + kind.pick(8, 7);
        at(&mut chip, from - 1);
        let lines = |cycle| chip.interrupts(cycle);
        assert_eq!((lines(from - 1), lines(from)), (0, 1 << number), "{line}");
    }
}

/// A channel reads five words ahead of its writes, if those wait.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5 does not give the depth of
/// the FIFOs. On an RP2040 B1 a channel that copied to the APB made five reads
/// in as many cycles, and then one for each write.
#[cfg(feature = "rp2040")]
#[test]
fn a_channel_reads_five_words_ahead() {
    const BUSCTRL: u32 = 0x4003_0000;
    // All accesses to SRAM0.
    const EVENT: u32 = 15;
    let mut chip = chip_of(Kind::Rp2040);
    chip.release("BUSCTRL");
    chip.write(BUSCTRL + 0xC, Size::Word, EVENT).unwrap();
    // From one word to SCRATCH0 of the watchdog.
    start(&mut chip, 0, 0x2000_0000, 0x4005_800C, 20, SIZE_WORD);
    let reads: Vec<u32> = (0..20)
        .map(|cycle| {
            at(&mut chip, START + cycle);
            chip.read(BUSCTRL + 0x8, Size::Word).unwrap()
        })
        .collect();
    let first = reads.iter().position(|&count| count == 1).unwrap();
    assert_eq!(reads[first..first + 12], [1, 2, 3, 4, 5, 5, 5, 6, 6, 6, 6, 7]);
}

// ---- other registers ----

/// N_CHANNELS: "The number of channels this DMA instance is equipped
/// with", 12 on the RP2040 and 16 on the RP2350. It is read-only.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 151 and section 2.5. RP2350
/// datasheet, build f6dffdf503a8, table 1291 and section 12.6.1.
fn the_dma_has_its_channels(kind: Kind) {
    let mut chip = chip_of(kind);
    assert_eq!(read(&mut chip, N_CHANNELS), kind.pick(12, 16));
    let written = try_write(&mut chip, N_CHANNELS, 0);
    assert_eq!(written, Err(unmodelled(kind, "a write to a read-only register")));
}

/// RESETS puts the DMA into reset, which stops a channel and brings back
/// the registers' reset values.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.14 (RESETS).
fn a_reset_stops_the_channels(kind: Kind) {
    let mut chip = chip_of(kind);
    start(&mut chip, 0, FROM, TO, 100, COPY);
    write(&mut chip, INTE0, 1);
    at(&mut chip, START + 2);
    chip.hold("DMA");
    release(&mut chip, "DMA");
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL), 0);
    assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), 0);
    assert_eq!(read(&mut chip, INTE0), 0);
    let copied = words(&mut chip, TO, 4);
    at(&mut chip, START + 20);
    assert_eq!(words(&mut chip, TO, 4), copied, "nothing more was copied");
}

// ---- what has no model ----

/// A channel paced by the DREQ of a peripheral other than a PIO block has
/// no model yet, nor one paced by a DREQ the RP2040 does not have (table
/// 120 has 40): it faults when it starts. One set up so and not started
/// does not.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, TREQ_SEL: "0x0 to 0x3a
/// -> select DREQ n as TREQ".
fn a_channel_paced_by_another_peripherals_dreq_is_not_modelled(kind: Kind) {
    let mut chip = chip_of(kind);
    set_up(&mut chip, 0, FROM, TO, 1, COPY);
    ch_write(&mut chip, 0, AL1_CTRL, EN | treq(kind.pick(DREQ_XIP_STREAM, 49)) | COPY);
    let written = try_write(&mut chip, AL3_READ_ADDR_TRIG, FROM);
    assert_eq!(written, Err(unmodelled(kind, "a DMA channel paced by DREQ_XIP_STREAM")));

    let mut chip = chip_of(kind);
    set_up(&mut chip, 0, FROM, TO, 1, COPY);
    ch_write(&mut chip, 0, AL1_CTRL, EN | treq(0x3A) | COPY);
    let written = try_write(&mut chip, MULTI_CHAN_TRIGGER, 1);
    assert_eq!(
        written,
        Err(unmodelled(kind, "a DMA channel paced by a DREQ the chip does not have"))
    );
}

/// A channel chained to by another starts in the DMA's own time: what has
/// no model then stops the run.
fn a_chained_channel_that_is_paced_by_another_peripheral_stops_the_run(kind: Kind) {
    let mut chip = chip_of(kind);
    ch_write(&mut chip, 1, TRANS_COUNT, 1);
    ch_write(&mut chip, 1, AL1_CTRL, EN | treq(kind.pick(DREQ_XIP_STREAM, 49)) | COPY);
    set_up(&mut chip, 0, FROM, TO, 1, COPY);
    ch_write(&mut chip, 0, CTRL_TRIG, EN | PERMANENT | COPY | chain_to(1));
    let stopped = chip.advance_to(chip.time_of_cycle(START + 6));
    assert_eq!(stopped, Err(unmodelled(kind, "a DMA channel paced by DREQ_XIP_STREAM")));
}

/// DATA_SIZE 3 is none of the sizes table 125 gives.
fn data_size_3_is_not_modelled(kind: Kind) {
    let mut chip = chip_of(kind);
    let written = try_write(&mut chip, AL1_CTRL, 3 << 2);
    assert_eq!(written, Err(unmodelled(kind, "a DMA channel with DATA_SIZE 3")));
}

/// "READ_ADDR and WRITE_ADDR must always be aligned to the current
/// transfer size": what the DMA does otherwise, the datasheet does not
/// say.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.1.1.
fn an_unaligned_transfer_is_not_modelled(kind: Kind) {
    let mut chip = chip_of(kind);
    start(&mut chip, 0, FROM + 2, TO, 1, COPY);
    let stopped = chip.advance_to(chip.time_of_cycle(START + 5));
    assert_eq!(stopped, Err(unmodelled(kind, "a DMA transfer at an unaligned address")));
}

/// A channel that starts with no transfers completes without one: it raises its
/// interrupt and starts the channel that it chains to.
///
/// The datasheet does not say so. Measured on an RP2040 B1.
fn a_sequence_of_no_transfers_completes_and_chains(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[1, 2]);
    set_up(&mut chip, 1, FROM, TO, 2, COPY);
    start(&mut chip, 0, FROM + 0x100, TO + 0x100, 0, COPY | chain_to(1));
    at(&mut chip, START + 20);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    assert_eq!(ch_read(&mut chip, 0, READ_ADDR), FROM + 0x100);
    assert_eq!(read(&mut chip, INTR), 0b11);
    assert_eq!(words(&mut chip, TO, 2), [1, 2]);
    assert_eq!(words(&mut chip, TO + 0x100, 1), [0]);
}

/// Two channels with no transfers that chain to each other keep doing so, and
/// another copies next to them.
/// That a channel completes so a cycle after it starts is the model's choice.
fn channels_of_no_transfers_that_chain_to_each_other_do_not_stop_the_others(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[1, 2, 3]);
    ch_write(&mut chip, 1, AL1_CTRL, EN | PERMANENT | COPY | chain_to(0));
    start(&mut chip, 0, FROM, TO, 0, COPY | chain_to(1));
    start(&mut chip, 2, FROM, TO, 3, COPY);
    at(&mut chip, START + 50);
    assert_eq!(words(&mut chip, TO, 3), [1, 2, 3]);
}

/// FIFO_LEVELS has no model.
fn fifo_levels_is_not_modelled(kind: Kind) {
    let mut chip = chip_of(kind);
    let offset = kind.pick(FIFO_LEVELS, 0x460);
    let register = Some("FIFO_LEVELS".into());
    let fault = ComponentFault::Peripheral {
        peripheral: "DMA".into(),
        fault: PeripheralFault::NoModel { register, offset },
    };
    assert_eq!(try_read(&mut chip, FIFO_LEVELS), Err(kind.fault(fault)));
}

// ---- the sniffer ----

// The fields of SNIFF_CTRL (table 147).
const SNIFFER_EN: u32 = 1 << 0;
const SNIFFER_BSWAP: u32 = 1 << 9;
const OUT_REV: u32 = 1 << 10;
const OUT_INV: u32 = 1 << 11;
const CRC32: u32 = 0 << 5;
const CRC32R: u32 = 1 << 5;
const CRC16: u32 = 2 << 5;
const CRC16R: u32 = 3 << 5;
const EVEN: u32 = 14 << 5;
const SUM: u32 = 15 << 5;

/// DMACH, the channel the sniffer observes.
fn dmach(channel: u32) -> u32 {
    channel << 1
}

/// Where the tests of the sniffer have their data.
const DATA: u32 = SRAM + 0x1000;

/// Copy `count` transfers from [`DATA`] through channel 0, with `ctrl` for
/// the channel besides SNIFF_EN, and give SNIFF_DATA after them, from `seed`
/// and with `sniff` for SNIFF_CTRL.
fn sniffed(chip: &mut Chip, count: u32, ctrl: u32, seed: u32, sniff: u32) -> u32 {
    write(chip, SNIFF_DATA, seed);
    write(chip, SNIFF_CTRL, SNIFFER_EN | dmach(0) | sniff);
    start(chip, 0, DATA, TO, count, INCR_READ | INCR_WRITE | SNIFF_EN | ctrl);
    // A cycle more, as the channel before can have written at this one.
    let done = chip.cycles() + u64::from(count) + 4;
    at(chip, done);
    assert_eq!(ch_read(chip, 0, TRANS_COUNT), 0);
    read(chip, SNIFF_DATA)
}

/// Put `bytes` at [`DATA`].
fn data(chip: &mut Chip, bytes: &[u8]) {
    for (addr, &byte) in (DATA..).zip(bytes) {
        chip.write(addr, Size::Byte, byte.into()).unwrap();
    }
}

/// The sniffer calculates the published CRCs of "123456789", a byte a
/// transfer.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 147: "Calculate a CRC-32
/// (IEEE802.3 polynomial)", "Calculate a CRC-16-CCITT", and each "with bit
/// reversed data". The check values are those of the catalogue of
/// parametrised CRC algorithms: CRC-32/MPEG-2 and CRC-16/IBM-3740 take the
/// bits from the highest, and CRC-32/ISO-HDLC and CRC-16/IBM-SDLC from the
/// lowest and reverse and invert the result. The reversal is of all 32 bits,
/// so that a CRC-16 ends up in the upper half.
fn the_sniffer_calculates_the_published_crcs(kind: Kind) {
    let mut chip = chip_of(kind);
    data(&mut chip, b"123456789");
    let reflected = OUT_REV | OUT_INV;
    assert_eq!(sniffed(&mut chip, 9, SIZE_BYTE, !0, CRC32), 0x0376_E6E7);
    assert_eq!(sniffed(&mut chip, 9, SIZE_BYTE, !0, CRC32R | reflected), 0xCBF4_3926);
    assert_eq!(sniffed(&mut chip, 9, SIZE_BYTE, 0xFFFF, CRC16), 0x29B1);
    assert_eq!(sniffed(&mut chip, 9, SIZE_BYTE, 0xFFFF, CRC16R | reflected) >> 16, 0x906E);
}

/// Halfwords and words give the checksum of their bytes, the lowest first, in
/// every mode but the sum.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 147, CALC, does not say in which
/// order the bits of a word are taken. The values were measured on an RP2040
/// B1, with the same 16 bytes.
fn a_crc_of_words_is_that_of_their_bytes(kind: Kind) {
    let mut chip = chip_of(kind);
    data(&mut chip, &MEASURED);
    for (calc, seed, result) in [
        (CRC32, !0, 0x05D1_6FE1),
        (CRC32R, !0, 0xAAA1_FD52),
        (CRC16, 0xFFFF, 0x1FE3),
        (CRC16R, 0xFFFF, 0x2675),
        (EVEN, 0, 0),
    ] {
        for (count, size) in [(16, SIZE_BYTE), (8, SIZE_HALFWORD), (4, SIZE_WORD)] {
            assert_eq!(sniffed(&mut chip, count, size, seed, calc), result, "{calc:#x}");
        }
    }
}

/// The bytes that the values measured on the chip are of.
const MEASURED: [u8; 16] = [
    0x01, 0x82, 0x43, 0xC4, 0x25, 0xA6, 0x67, 0xE8, 0x19, 0x9A, 0x5B, 0xDC, 0x3D, 0xBE, 0x7F, 0xF0,
];

/// The sum extends bytes and halfwords with zeros.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 147, SUM, does not say so. The
/// values were measured on an RP2040 B1.
fn a_sum_extends_narrow_data_with_zeros(kind: Kind) {
    let mut chip = chip_of(kind);
    data(&mut chip, &MEASURED);
    assert_eq!(sniffed(&mut chip, 16, SIZE_BYTE, 0, SUM), 0x7F8);
    assert_eq!(sniffed(&mut chip, 8, SIZE_HALFWORD, 0, SUM), 0x0005_FA00);
    assert_eq!(sniffed(&mut chip, 4, SIZE_WORD, 0, SUM), 0x7986_807C);
}

/// A CRC-16 and a parity ignore the bits of the seed above their result.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 148 has a seed of 32 bits for all
/// modes. The values were measured on an RP2040 B1.
fn a_narrow_checksum_ignores_the_upper_bits_of_the_seed(kind: Kind) {
    let mut chip = chip_of(kind);
    data(&mut chip, &MEASURED);
    for (calc, seed, result) in [
        (CRC16, 0x0001_0000, 0xE2D9),
        (CRC16, 0xABCD_1234, 0x0D73),
        (CRC16R, 0x8000_0000, 0x9392),
        (CRC16R, 0xABCD_1234, 0x7C38),
        (EVEN, 0xFFFF_FFFE, 1),
        (EVEN, 0xABCD_0000, 1),
    ] {
        assert_eq!(sniffed(&mut chip, 1, SIZE_WORD, seed, calc), result, "{calc:#x}");
    }
}

/// The sniffer sees the data after the channel's BSWAP, which its own
/// BSWAP undoes. The sniffer's does not change what is written.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 147: "if channel CTRL_BSWAP and
/// SNIFF_CTRL_BSWAP are both enabled, their effects cancel from the sniffer's
/// point of view". Section 2.5.5.2: "the data is not altered by this
/// hardware, only observed".
fn the_byte_swaps_of_the_channel_and_the_sniffer_cancel(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, DATA, &[0x0102_0304]);
    assert_eq!(sniffed(&mut chip, 1, SIZE_WORD, 0, SUM), 0x0102_0304);
    assert_eq!(sniffed(&mut chip, 1, SIZE_WORD | BSWAP, 0, SUM), 0x0403_0201);
    assert_eq!(sniffed(&mut chip, 1, SIZE_WORD | BSWAP, 0, SUM | SNIFFER_BSWAP), 0x0102_0304);
    assert_eq!(sniffed(&mut chip, 1, SIZE_WORD, 0, SUM | SNIFFER_BSWAP), 0x0403_0201);
    assert_eq!(words(&mut chip, TO, 1), [0x0102_0304]);
    // One halfword, the lower: 0x0304.
    assert_eq!(sniffed(&mut chip, 1, SIZE_HALFWORD, 0, SUM | SNIFFER_BSWAP), 0x0403);
    assert_eq!(sniffed(&mut chip, 1, SIZE_BYTE, 0, SUM | SNIFFER_BSWAP), 0x04);
}

/// The sum is of 32 bits and wraps, from the seed.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 147, SUM: "addition with a 32
/// bit accumulator".
fn the_sniffer_adds_up_the_data(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, DATA, &[0xFFFF_FFFF, 3]);
    assert_eq!(sniffed(&mut chip, 2, SIZE_WORD, 0x10, SUM), 0x12);
    assert_eq!(sniffed(&mut chip, 4, SIZE_BYTE, 0, SUM), 4 * 0xFF);
}

/// The parity is 1 if the data has an odd number of ones.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 147, EVEN: "XOR reduction over
/// all data. == 1 if the total 1 population count is odd".
fn the_sniffer_calculates_the_parity_of_the_data(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, DATA, &[0x8000_0001, 0x0001_0000]);
    assert_eq!(sniffed(&mut chip, 1, SIZE_WORD, 0, EVEN), 0);
    assert_eq!(sniffed(&mut chip, 2, SIZE_WORD, 0, EVEN), 1);
}

/// OUT_REV and OUT_INV change how the result reads, and not the result.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 147: "If set, the result appears
/// bit-reversed when read. This does not affect the way the checksum is
/// calculated", and the same of the complement.
fn the_output_options_change_only_how_the_result_reads(kind: Kind) {
    let mut chip = chip_of(kind);
    write(&mut chip, SNIFF_DATA, 0x8000_0010);
    for (options, reads) in [
        (OUT_REV, 0x0800_0001),
        (OUT_INV, 0x7FFF_FFEF),
        (OUT_REV | OUT_INV, 0xF7FF_FFFE),
        (0, 0x8000_0010),
    ] {
        write(&mut chip, SNIFF_CTRL, options);
        assert_eq!(read(&mut chip, SNIFF_DATA), reads, "{options:#x}");
    }
    // The seed is the result before them.
    write(&mut chip, SNIFF_CTRL, OUT_INV);
    write(&mut chip, SNIFF_DATA, 1);
    assert_eq!(read(&mut chip, SNIFF_DATA), !1);
}

/// The sniffer sees a channel only with its EN, the channel's SNIFF_EN and
/// the channel in DMACH.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, SNIFF_EN: "This only applies
/// if the sniff hardware is enabled, and has this channel selected".
fn the_sniffer_sees_only_the_channel_it_selects(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, DATA, &[5]);
    for (sniff, ctrl, sum) in [
        (SNIFFER_EN | dmach(3), SNIFF_EN, 5),
        (dmach(3), SNIFF_EN, 0),
        (SNIFFER_EN | dmach(3), 0, 0),
        (SNIFFER_EN | dmach(2), SNIFF_EN, 0),
    ] {
        write(&mut chip, SNIFF_DATA, 0);
        write(&mut chip, SNIFF_CTRL, SUM | sniff);
        start(&mut chip, 3, DATA, TO, 1, SIZE_WORD | ctrl);
        let done = chip.cycles() + 2;
        at(&mut chip, done);
        assert_eq!(read(&mut chip, SNIFF_DATA), sum, "{sniff:#x} {ctrl:#x}");
    }
}

/// SNIFF_CTRL holds its bits 11 to 0, and a reset of the DMA clears both
/// registers.
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 147 and 148: bits 31 to 12 are
/// reserved, and all others reset to 0.
fn the_sniffers_registers_hold_their_bits_until_a_reset(kind: Kind) {
    let mut chip = chip_of(kind);
    write(&mut chip, SNIFF_CTRL, 0xFFFF_FFFE);
    assert_eq!(read(&mut chip, SNIFF_CTRL), 0xFFE);
    write(&mut chip, SNIFF_CTRL, SUM | dmach(11) | SNIFFER_EN);
    assert_eq!(read(&mut chip, SNIFF_CTRL), 0x1F7);
    write(&mut chip, SNIFF_DATA, 7);
    chip.hold("DMA");
    release(&mut chip, "DMA");
    assert_eq!(read(&mut chip, SNIFF_CTRL), 0);
    assert_eq!(read(&mut chip, SNIFF_DATA), 0);
}

/// Enabling the sniffer with a CALC that is not listed, or for a channel
/// that does not exist, faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 147 lists CALC 0 to 3, 14 and 15.
/// Section 2.5: the DMA has 12 channels.
fn a_reserved_setting_of_the_sniffer_is_not_modelled(kind: Kind) {
    let mut chip = chip_of(kind);
    for calc in 4..14 {
        let written = try_write(&mut chip, SNIFF_CTRL, SNIFFER_EN | calc << 5);
        assert_eq!(
            written,
            Err(unmodelled(kind, "the DMA sniffer with a reserved CALC")),
            "{calc}"
        );
    }
    // The RP2350 has all that DMACH can name.
    if !kind.is_rp2350() {
        let written = try_write(&mut chip, SNIFF_CTRL, SNIFFER_EN | dmach(12));
        assert_eq!(written, Err(unmodelled(kind, "sniffing a DMA channel the DMA does not have")));
    }
}

// ---- pacing ----

/// A pacing timer requests X/Y times a cycle, and a channel paced by it
/// transfers once for each request.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 145: "The pacing timer
/// produces TREQ assertions at a rate set by ((X/Y) * sys_clk)". Section
/// 2.5.3.2: a request counts at the cycle after it, and "the counter is
/// decremented when the transfer is issued". The datasheet does not say
/// when the first request comes. On an RP2040 B1 the first write is Y/X + 5
/// cycles after the write of TIMERn.
fn a_pacing_timer_paces_a_channel_at_x_over_y_transfers_a_cycle(kind: Kind) {
    let mut chip = chip_of(kind);
    write(&mut chip, TIMER0, timer(1, 4));
    fill(&mut chip, FROM, &[1, 2, 3, 4]);
    set_up(&mut chip, 0, FROM, TO, 4, COPY);
    ch_write(&mut chip, 0, CTRL_TRIG, EN | treq(TREQ_TIMER0) | chain_to(0) | COPY);
    for cycle in START..START + 23 {
        at(&mut chip, cycle);
        let written = ((cycle - START).saturating_sub(5) / 4).min(4) as u32;
        assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), 4 - written, "{cycle}");
    }
    assert_eq!(words(&mut chip, TO, 5), [1, 2, 3, 4, 0]);
}

/// A pacing timer with X equal to Y requests every cycle, as fast as a
/// permanent request.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 145: it "can only generate
/// TREQs at a rate of 1 per sys_clk (i.e. permanent TREQ) or less".
fn a_pacing_timer_of_x_equal_to_y_requests_every_cycle(kind: Kind) {
    let mut chip = chip_of(kind);
    write(&mut chip, TIMER1, timer(3, 3));
    set_up(&mut chip, 0, FROM, TO, 8, COPY);
    ch_write(&mut chip, 0, CTRL_TRIG, EN | treq(TREQ_TIMER1) | chain_to(0) | COPY);
    at(&mut chip, START + 6);
    assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), 7);
    at(&mut chip, START + 13);
    assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), 0);
}

/// TIMERn holds X and Y.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 145: X in bits 31 to 16 and
/// Y in bits 15 to 0, both read-write.
fn timern_holds_x_and_y(kind: Kind) {
    let mut chip = chip_of(kind);
    for (index, value) in [0x0001_0002, 0xFFFF_FFFF, 0x1234_5678, 0].into_iter().enumerate() {
        write(&mut chip, TIMER0 + 4 * index as u32, value);
    }
    for (index, value) in [0x0001_0002, 0xFFFF_FFFF, 0x1234_5678, 0].into_iter().enumerate() {
        assert_eq!(read(&mut chip, TIMER0 + 4 * index as u32), value);
    }
}

/// A channel counts the requests of its timer that it has not served, up
/// to 63, and DBG_CTDREQ reads the count. A paused channel serves none.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.3.2: "Each 1-clock
/// pulse on the dreq signal will increment this counter (saturating)".
/// Table 152: DBG_CTDREQ has six bits. The datasheet does not say whether
/// a channel counts while it is not busy. On an RP2040 B1 it does not. It
/// counts from the cycle it starts, a cycle after each request.
fn a_channel_counts_the_requests_it_has_not_served_up_to_63(kind: Kind) {
    let mut chip = chip_of(kind);
    write(&mut chip, TIMER0, timer(1, 1));
    set_up(&mut chip, 0, FROM, TO, 100, COPY);
    ch_write(&mut chip, 0, CTRL_TRIG, EN | treq(TREQ_TIMER0) | chain_to(0) | COPY);
    ch_write(&mut chip, 0, AL1_CTRL, treq(TREQ_TIMER0) | chain_to(0) | COPY);
    assert_eq!(read(&mut chip, CH0_DBG_CTDREQ), 0);
    at(&mut chip, START + 11);
    assert_eq!(read(&mut chip, CH0_DBG_CTDREQ), 10);
    assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), 100, "paused");
    at(&mut chip, START + 100);
    assert_eq!(read(&mut chip, CH0_DBG_CTDREQ), 63);
    // Aborted and started again, it counts from 0.
    write(&mut chip, CHAN_ABORT, 1);
    ch_write(&mut chip, 0, CTRL_TRIG, EN | treq(TREQ_TIMER0) | chain_to(0) | COPY);
    assert_eq!(read(&mut chip, CH0_DBG_CTDREQ), 0);
}

/// A channel paced by a TX FIFO's DREQ fills the FIFO and no further, and
/// one paced by an RX FIFO's DREQ empties it and no further, however
/// slowly the state machine runs. Here a state machine copies each word
/// from its TX FIFO to its RX FIFO, at a quarter of the system clock, and
/// one channel feeds it while another collects.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.3.5: the FIFOs'
/// DREQs "allow a system DMA controller to pace its reads/writes based on
/// the presence of data in an RX FIFO, or space for new data in a TX
/// FIFO". Section 2.5.3.2: the credits give "no possibility of overflow or
/// underflow". Table 379: FDEBUG's TXOVER and RXUNDER.
fn channels_paced_by_a_pio_blocks_dreqs_neither_overfill_nor_underrun_its_fifos(kind: Kind) {
    let mut chip = chip_of(kind);
    release(&mut chip, "PIO0");
    let program = pio_asm!(
        "
        .wrap_target
            pull
            mov isr, osr
            push
        .wrap
        "
    );
    load(&mut chip, &program.instructions);
    pio(&mut chip, SM0_EXECCTRL, wrap(program.wrap_bottom, program.wrap_top));
    pio(&mut chip, SM0_CLKDIV, 4 << 16);
    let data: Vec<u32> = (1..=16).map(|word| word * 0x0101_0101).collect();
    fill(&mut chip, FROM, &data);
    set_up(&mut chip, 0, FROM, PIO0 + TXF0, 16, SIZE_WORD | INCR_READ);
    set_up(&mut chip, 1, PIO0 + RXF0, TO, 16, SIZE_WORD | INCR_WRITE);
    let paced = |channel, dreq, incr| EN | treq(dreq) | chain_to(channel) | SIZE_WORD | incr;
    ch_write(&mut chip, 0, AL1_CTRL, paced(0, DREQ_PIO0_TX0, INCR_READ));
    ch_write(&mut chip, 1, AL1_CTRL, paced(1, DREQ_PIO0_RX0, INCR_WRITE));
    write(&mut chip, MULTI_CHAN_TRIGGER, 0b11);
    at(&mut chip, START + 20);
    assert_eq!(pio_read(&mut chip, FLEVEL) & 0xF, 4, "the TX FIFO is full, the SM stalled");
    assert_ne!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    pio(&mut chip, CTRL, 1);
    // Three instructions a word, each in four cycles.
    at(&mut chip, START + 20 + 16 * 3 * 4 + 40);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    assert_eq!(ch_read(&mut chip, 1, AL1_CTRL) & BUSY, 0);
    assert_eq!(words(&mut chip, TO, 17), [&data[..], &[0]].concat());
    assert_eq!(pio_read(&mut chip, FDEBUG) & (TXOVER | RXUNDER), 0);
}

/// A channel paced by a TX FIFO's DREQ fills the empty FIFO one word a
/// cycle, and one paced by an RX FIFO's DREQ empties the full FIFO one
/// word a cycle: the credits keep the DMA at its rate.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.3.2: the scheme
/// "enables full bus throughput (1 word per clock) through an 8-deep
/// peripheral FIFO with no possibility of overflow or underflow". The first
/// write comes six cycles after the trigger on an RP2040 B1, two more than
/// without pacing.
fn a_channel_paced_by_a_dreq_moves_a_word_a_cycle(kind: Kind) {
    let mut chip = chip_of(kind);
    release(&mut chip, "PIO0");
    set_up(&mut chip, 0, FROM, PIO0 + TXF0, 10, SIZE_WORD | INCR_READ);
    let ctrl = EN | treq(DREQ_PIO0_TX0) | chain_to(0) | SIZE_WORD | INCR_READ;
    ch_write(&mut chip, 0, CTRL_TRIG, ctrl);
    for (cycle, count) in (START + 5..).zip([10, 9, 8, 7, 6, 6, 6]) {
        at(&mut chip, cycle);
        assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), count, "{cycle}");
    }

    let mut chip = chip_of(kind);
    release(&mut chip, "PIO0");
    // Four PUSHes from the disabled state machine, one a cycle.
    for cycle in START..START + 4 {
        at(&mut chip, cycle);
        pio(&mut chip, SM0_INSTR, pio_asm!("push").instructions[0].into());
    }
    at(&mut chip, START + 5);
    assert_eq!(pio_read(&mut chip, FLEVEL), 4 << 4, "the RX FIFO is full");
    set_up(&mut chip, 0, PIO0 + RXF0, TO, 10, SIZE_WORD | INCR_WRITE);
    let ctrl = EN | treq(DREQ_PIO0_RX0) | chain_to(0) | SIZE_WORD | INCR_WRITE;
    ch_write(&mut chip, 0, CTRL_TRIG, ctrl);
    for (cycle, count) in (START + 10..).zip([10, 9, 8, 7, 6, 6, 6]) {
        at(&mut chip, cycle);
        assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), count, "{cycle}");
    }
}

/// A channel paced by a full TX FIFO writes again as soon as it sees room:
/// six cycles after the one in which the room is made, as on an RP2040 B1, and
/// five on an RP2350.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.3.2 and figure 13,
/// where the counter follows each pulse by a cycle and a transfer is
/// issued while it is not 0. RP2350 datasheet build f6dffdf503a8 section
/// 11.1.1: "Reduced DMA request (DREQ) latency by one cycle vs RP2040."
fn a_channel_refills_a_tx_fifo_once_it_sees_room(kind: Kind) {
    let mut chip = chip_of(kind);
    release(&mut chip, "PIO0");
    for word in 0..4 {
        pio(&mut chip, TXF0, word);
    }
    at(&mut chip, START + 1);
    set_up(&mut chip, 0, FROM, PIO0 + TXF0, 10, SIZE_WORD);
    ch_write(&mut chip, 0, CTRL_TRIG, EN | treq(DREQ_PIO0_TX0) | chain_to(0) | SIZE_WORD);
    at(&mut chip, START + 2);
    pio(&mut chip, SM0_INSTR, pio_asm!("pull").instructions[0].into());
    let counts = kind.pick([10, 10, 10, 10, 10, 10, 9, 9, 9], [10, 10, 10, 10, 10, 9, 9, 9, 9]);
    for (cycle, count) in (START + 2..).zip(counts) {
        at(&mut chip, cycle);
        assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), count, "{cycle}");
    }
    assert_eq!(pio_read(&mut chip, FLEVEL) & 0xF, 4);
    assert_eq!(pio_read(&mut chip, FDEBUG) & TXOVER, 0);
}

/// The datasheet's UART TX program, fed by a channel paced by its TX
/// FIFO's DREQ, as the datasheet's channel_irq example feeds a state
/// machine: more characters than the joined FIFO holds go out on the pin
/// in well-formed frames, none lost.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.6.3: the program "will
/// transmit well-formed UART serial frames, whenever data is pushed to the
/// TX FIFO either by software or the system DMA", with "the state
/// machine's clock divider ... configured to run at 8 times the desired
/// baud rate", here one bit in 8 cycles. Section 2.5.6.1: the channel
/// writes TXF0 "paced by the data request signal from that peripheral".
fn a_pio_uart_fed_by_the_dma_sends_every_character(kind: Kind) {
    let mut chip = chip_of(kind);
    for name in ["IO_BANK0", "PADS_BANK0", "PIO0"] {
        release(&mut chip, name);
    }
    // GPIO0 has PIO0 as its function, and its pad no pulls (tables 286
    // and 346).
    chip.write(kind.pick(0x4001_4000, 0x4002_8000) + 4, Size::Word, 6).unwrap();
    chip.write(kind.pick(0x4001_C000, 0x4003_8000) + 4, Size::Word, 0x52).unwrap();
    let program = pio_asm!(
        "
        .side_set 1 opt
            pull       side 1 [7]
            set x, 7   side 0 [7]
        bitloop:
            out pins, 1
            jmp x-- bitloop [6]
        "
    );
    load(&mut chip, &program.instructions);
    // OUT, SET and side-set on GPIO0 (table 395).
    pio(&mut chip, SM0_PINCTRL, u32::from(program.sideset_count) << 29 | 1 << 26 | 1 << 20);
    pio(&mut chip, SM0_EXECCTRL, wrap(program.wrap_bottom, program.wrap_top) | SIDE_EN);
    // OUT shifts right, and the FIFOs are joined into one for TX of eight
    // words (table 392).
    pio(&mut chip, SM0_SHIFTCTRL, FJOIN_TX | OUT_SHIFTDIR);
    // SET PINDIRS, 1, without a side-set.
    pio(&mut chip, SM0_INSTR, 0xE081);
    pio(&mut chip, CTRL, 1);
    let text = b"Hello, DMA and PIO!";
    let data: Vec<u32> = text.iter().map(|&byte| byte.into()).collect();
    fill(&mut chip, FROM, &data);
    set_up(&mut chip, 0, FROM, PIO0 + TXF0, data.len() as u32, SIZE_WORD | INCR_READ);
    let ctrl = EN | treq(DREQ_PIO0_TX0) | chain_to(0) | SIZE_WORD | INCR_READ;
    ch_write(&mut chip, 0, CTRL_TRIG, ctrl);
    let end = START + 80 * data.len() as u64 + 100;
    at(&mut chip, end);
    assert_eq!(uart(&chip, 0, START, end), String::from_utf8_lossy(text));
    assert_eq!(pio_read(&mut chip, FDEBUG) & TXOVER, 0);
}

/// DBG_CTDREQ of a busy channel paced by a PIO block's DREQ reads the
/// transfers the DMA expects it can make: the words the TX FIFO has room
/// for. Here the FIFO is full when the channel starts, and a PULL makes
/// room for one word. A channel that is not busy reads 0, as after reset.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 152: "get channel DREQ
/// counter (i.e. how many accesses the DMA expects it can perform on the
/// peripheral without overflow/ underflow", which resets to 0. The
/// datasheet does not say whether a channel counts while it is not busy:
/// in the model it does not.
fn dbg_ctdreq_of_a_channel_paced_by_a_dreq_reads_the_room_in_the_fifo(kind: Kind) {
    let mut chip = chip_of(kind);
    release(&mut chip, "PIO0");
    for word in 0..4 {
        pio(&mut chip, TXF0, word);
    }
    set_up(&mut chip, 0, FROM, PIO0 + TXF0, 10, SIZE_WORD);
    let ctrl = treq(DREQ_PIO0_TX0) | chain_to(0) | SIZE_WORD;
    assert_eq!(read(&mut chip, CH0_DBG_CTDREQ), 0);
    // Started with nothing to issue, as the DMA sees the full FIFO from
    // the edge after the writes, and paused.
    at(&mut chip, START + 1);
    ch_write(&mut chip, 0, CTRL_TRIG, EN | ctrl);
    ch_write(&mut chip, 0, AL1_CTRL, ctrl);
    at(&mut chip, START + 2);
    assert_eq!(read(&mut chip, CH0_DBG_CTDREQ), 0);
    pio(&mut chip, SM0_INSTR, pio_asm!("pull").instructions[0].into());
    // The PULL executes in this cycle, and the DMA sees the room from the
    // edge after the next.
    at(&mut chip, START + 4);
    assert_eq!(read(&mut chip, CH0_DBG_CTDREQ), 1);
    assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), 10, "paused");
}

/// What DBG_CTDREQ reads for a busy channel with a permanent request, the
/// datasheet does not say. A write to it restarts the DREQ handshake,
/// which the model of the DREQs does not have.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 152: "Write any value:
/// clears the counter, and cause channel to re-initiate DREQ handshake".
fn dbg_ctdreq_of_an_unpaced_channel_and_a_write_to_it_are_not_modelled(kind: Kind) {
    let mut chip = chip_of(kind);
    start(&mut chip, 0, FROM, TO, 100, COPY);
    let read = try_read(&mut chip, CH0_DBG_CTDREQ);
    assert_eq!(read, Err(unmodelled(kind, "DBG_CTDREQ of a DMA channel with a permanent request")));
    let written = try_write(&mut chip, CH0_DBG_CTDREQ, 0);
    assert_eq!(
        written,
        Err(unmodelled(kind, "a write to DBG_CTDREQ, which restarts the DREQ handshake"))
    );
}

/// Two busy channels paced by one DREQ have no model: "multiple channels
/// should not be connected to the same DREQ".
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.3.2.
fn two_busy_channels_paced_by_one_dreq_are_not_modelled(kind: Kind) {
    let mut chip = chip_of(kind);
    release(&mut chip, "PIO0");
    for channel in 0..2 {
        set_up(&mut chip, channel, FROM, PIO0 + TXF0, 10, SIZE_WORD);
        ch_write(&mut chip, channel, AL1_CTRL, EN | treq(DREQ_PIO0_TX0) | SIZE_WORD);
    }
    write(&mut chip, MULTI_CHAN_TRIGGER, 1);
    let written = try_write(&mut chip, MULTI_CHAN_TRIGGER, 2);
    assert_eq!(written, Err(unmodelled(kind, "two busy DMA channels paced by one DREQ")));
}

/// A core's access to a FIFO whose DREQ paces a busy channel has no model:
/// "the user must not access a FIFO which is currently being serviced by
/// the DMA. This causes the channel and peripheral to become
/// desynchronised".
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.3.2.
fn a_cores_access_to_a_fifo_the_dma_serves_is_not_modelled(kind: Kind) {
    // Wait for a word at the start of SRAM, and write it to the address
    // it gives.
    let code = microsim_asm::thumb_asm!(
        "
            ldr r0, 2f
        1:  ldr r1, [r0]
            cmp r1, #0
            beq 1b
            str r1, [r1]
            b .
            .p2align 2
        2:  .word 0x20000000
        "
    );
    let code = crate::both::code(code);
    let mut chip = kind.chip_running(&code);
    for name in ["DMA", "PIO0"] {
        release(&mut chip, name);
    }
    set_up(&mut chip, 0, FROM, PIO0 + TXF0, 10, SIZE_WORD);
    ch_write(&mut chip, 0, CTRL_TRIG, EN | treq(DREQ_PIO0_TX0) | SIZE_WORD);
    chip.write(SRAM, Size::Word, PIO0 + TXF0).unwrap();
    let cycle = chip.cycles();
    let stopped = chip.advance_to(chip.time_of_cycle(cycle + 20));
    let what = "a core's access to a PIO FIFO that the DMA serves";
    assert_eq!(
        stopped,
        Err(kind.fault(ComponentFault::Peripheral {
            peripheral: "PIO0".into(),
            fault: PeripheralFault::Unmodelled { what }
        }))
    );
}

/// A pacing timer whose rate the datasheet does not give has no model: X
/// greater than Y, also with Y 0, which would request more than once a
/// cycle. A channel paced by one faults when it starts, and a timer that
/// paces a busy channel when it is written so. One that paces none may
/// hold anything.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 145: the timer "can only
/// generate TREQs at a rate of 1 per sys_clk (i.e. permanent TREQ) or
/// less".
fn a_pacing_timer_without_a_rate_is_not_modelled(kind: Kind) {
    let mut chip = chip_of(kind);
    set_up(&mut chip, 0, FROM, TO, 10, COPY);
    let ctrl = EN | treq(TREQ_TIMER0) | COPY;
    write(&mut chip, TIMER0, timer(2, 1));
    let written = try_write(&mut chip, CTRL_TRIG, ctrl);
    assert_eq!(written, Err(unmodelled(kind, "a DMA pacing timer with X greater than Y")));

    let mut chip = chip_of(kind);
    write(&mut chip, TIMER0, timer(1, 100));
    set_up(&mut chip, 0, FROM, TO, 10, COPY);
    ch_write(&mut chip, 0, CTRL_TRIG, ctrl);
    write(&mut chip, TIMER1, timer(5, 0));
    let written = try_write(&mut chip, TIMER0, timer(5, 0));
    assert_eq!(written, Err(unmodelled(kind, "a DMA pacing timer with X greater than Y")));
}

/// A pacing timer never requests before it is written. The first write of the
/// channel that waits for it comes Y/X and 5 cycles after that.
///
/// TIMER0 resets to 0 (RP2040-datasheet build 4c5ccacb2c2f table 145). The rest
/// the datasheet does not say. Measured on an RP2040 B1.
fn a_channel_waits_for_a_pacing_timer_to_be_written(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[1]);
    set_up(&mut chip, 0, FROM, TO, 1, COPY);
    ch_write(&mut chip, 0, CTRL_TRIG, EN | treq(TREQ_TIMER0) | COPY);
    at(&mut chip, START + 100);
    assert_ne!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    write(&mut chip, TIMER0, timer(1, 4));
    let written = START + 100;
    at(&mut chip, written + 8);
    assert_eq!(words(&mut chip, TO, 1), [0]);
    at(&mut chip, written + 9);
    assert_eq!(words(&mut chip, TO, 1), [1]);
}

/// What a busy channel does when its TREQ_SEL changes, the datasheet does
/// not say.
fn a_change_of_a_busy_channels_treq_sel_is_not_modelled(kind: Kind) {
    let mut chip = chip_of(kind);
    write(&mut chip, TIMER0, timer(1, 100));
    set_up(&mut chip, 0, FROM, TO, 10, COPY);
    ch_write(&mut chip, 0, CTRL_TRIG, EN | treq(TREQ_TIMER0) | COPY);
    let written = try_write(&mut chip, AL1_CTRL, EN | treq(TREQ_TIMER1) | COPY);
    assert_eq!(written, Err(unmodelled(kind, "a change of a busy DMA channel's TREQ_SEL")));
}

// ---- PIO0 and the pins ----

const PIO0: u32 = 0x5020_0000;
// PIO0's registers (table 376).
const CTRL: u32 = 0x000;
const FDEBUG: u32 = 0x008;
const FLEVEL: u32 = 0x00C;
const TXF0: u32 = 0x010;
const RXF0: u32 = 0x020;
const INSTR_MEM0: u32 = 0x048;
const SM0_CLKDIV: u32 = 0x0C8;
const SM0_EXECCTRL: u32 = 0x0CC;
const SM0_SHIFTCTRL: u32 = 0x0D0;
const SM0_INSTR: u32 = 0x0D8;
const SM0_PINCTRL: u32 = 0x0DC;
/// TXOVER and RXUNDER of SM0 in FDEBUG (table 379).
const TXOVER: u32 = 1 << 16;
const RXUNDER: u32 = 1 << 8;
/// SIDE_EN in EXECCTRL (table 391).
const SIDE_EN: u32 = 1 << 30;
/// FJOIN_TX and OUT_SHIFTDIR in SHIFTCTRL (table 392).
const FJOIN_TX: u32 = 1 << 30;
const OUT_SHIFTDIR: u32 = 1 << 19;

fn pio(chip: &mut Chip, register: u32, value: u32) {
    chip.write(PIO0 + register, Size::Word, value).unwrap();
}

fn pio_read(chip: &mut Chip, register: u32) -> u32 {
    chip.read(PIO0 + register, Size::Word).unwrap()
}

/// Put `instructions` into PIO0's instruction memory from address 0.
fn load(chip: &mut Chip, instructions: &[u16]) {
    for (address, &instruction) in (0..).zip(instructions) {
        pio(chip, INSTR_MEM0 + 4 * address, u32::from(instruction));
    }
}

/// EXECCTRL with the wrap from `bottom` to `top` (table 391).
fn wrap(bottom: u8, top: u8) -> u32 {
    u32::from(top) << 12 | u32::from(bottom) << 7
}

/// The characters of the 8n1 frames, of 8 cycles a bit, on GPIO `pin`
/// from the edge `from` to the edge `to`: each from a falling edge,
/// sampled in the middle of its bits. A frame whose stop bit is not high
/// gives `?`.
fn uart(chip: &Chip, pin: u32, from: u64, to: u64) -> String {
    let net = chip.pad(&format!("GPIO{pin}"));
    let high = |cycle| chip.nets().level_at(net, chip.time_of_cycle(cycle)) == Level::High;
    let (mut text, mut cycle) = (String::new(), from + 1);
    while cycle + 80 <= to {
        if high(cycle - 1) && !high(cycle) {
            let bit = |index: u64| high(cycle + 8 * index + 4);
            let byte = (1..=8).fold(0u8, |byte, index| byte | u8::from(bit(index)) << (index - 1));
            text.push(if bit(9) { byte.into() } else { '?' });
            cycle += 8 * 9 + 4;
        } else {
            cycle += 1;
        }
    }
    text
}

// ---- the RP2350's own ----
//
// Sections and tables from here on are those of the RP2350 datasheet, build
// f6dffdf503a8.

/// TRIGGER_SELF and ENDLESS of MODE in TRANS_COUNT (table 1258).
const TRIGGER_SELF: u32 = 1 << 28;
const ENDLESS: u32 = 15 << 28;

/// CTRL for a word transfer that increments both addresses and chains to
/// `channel`.
fn copy_to_chain(channel: u32) -> u32 {
    EN | PERMANENT | COPY | chain_to(channel)
}

/// An address "increments by transfer size times -1, 0, 1 or 2", as INCR and
/// REV of it say: both for -1, and REV alone for 2.
///
/// Section 12.6.2.1.1 and table 1259, INCR_READ_REV and INCR_WRITE_REV.
fn an_address_steps_down_or_by_two(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[1, 2, 3, 4, 5]);
    start(&mut chip, 0, FROM + 8, TO, 3, SIZE_WORD | INCR_READ | INCR_READ_REV | INCR_WRITE);
    at(&mut chip, START + 6);
    assert_eq!(words(&mut chip, TO, 4), [3, 2, 1, 0]);
    assert_eq!(ch_read(&mut chip, 0, READ_ADDR), FROM - 4);
    start(&mut chip, 1, FROM, TO + 0x20, 3, SIZE_WORD | INCR_READ_REV | INCR_WRITE);
    start(&mut chip, 2, FROM, TO + 0x48, 3, SIZE_WORD | INCR_READ | INCR_WRITE | INCR_WRITE_REV);
    start(&mut chip, 3, FROM, TO + 0x60, 3, SIZE_HALFWORD | INCR_READ | INCR_WRITE_REV);
    at(&mut chip, START + 19);
    assert_eq!(words(&mut chip, TO + 0x20, 3), [1, 3, 5]);
    assert_eq!(words(&mut chip, TO + 0x40, 3), [3, 2, 1]);
    assert_eq!(words(&mut chip, TO + 0x60, 3), [1, 0, 2]);
    assert_eq!(ch_read(&mut chip, 3, WRITE_ADDR), TO + 0x6C);
}

/// A ring wraps an address that steps down too: "only the lower n bits of the
/// address will change".
///
/// Table 1259, RING_SIZE.
fn a_ring_wraps_an_address_that_steps_down(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[1, 2, 3, 4]);
    let ctrl = SIZE_WORD | INCR_READ | INCR_READ_REV | INCR_WRITE | ring(4);
    start(&mut chip, 0, FROM + 4, TO, 5, ctrl);
    at(&mut chip, START + 8);
    assert_eq!(words(&mut chip, TO, 5), [2, 1, 4, 3, 2]);
}

/// "The logic that adjusts values read from WRITE_ADDR and READ_ADDR according
/// to the number of in-flight transfers is disabled for address-wrapping and
/// non-incrementing transfers (erratum RP2040-E12)."
///
/// Section 12.6.1.
fn a_fixed_or_wrapped_address_reads_right_with_transfers_in_flight(kind: Kind) {
    let mut chip = chip_of(kind);
    start(&mut chip, 0, FROM, TO, 4, SIZE_WORD | INCR_WRITE);
    at(&mut chip, START + 5);
    assert_eq!(ch_read(&mut chip, 0, READ_ADDR), FROM);
    assert_eq!(ch_read(&mut chip, 0, WRITE_ADDR), TO + 8, "two are in flight");

    let mut chip = chip_of(kind);
    start(&mut chip, 0, FROM, TO, 8, COPY | ring(3));
    at(&mut chip, START + 1);
    // Two are in flight, and the address wraps to the start of the ring.
    assert_eq!(ch_read(&mut chip, 0, READ_ADDR), FROM);
}

/// TRIGGER_SELF: "rather than halting upon completion, the channel immediately
/// re-triggers itself", "TRANS_COUNT is reloaded, and the channel resumes from
/// the current READ_ADDR and WRITE_ADDR addresses. A completion interrupt is
/// still raised (if CTRL.IRQ_QUIET is not set) and the specified CHAIN_TO
/// operation is still performed."
///
/// Section 12.6.2.2.1.
fn a_channel_that_triggers_itself_starts_again(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[1, 2, 3, 4, 5, 6]);
    set_up(&mut chip, 1, FROM, TO + 0x100, 1, COPY);
    set_up(&mut chip, 0, FROM, TO, TRIGGER_SELF | 3, COPY);
    ch_write(&mut chip, 0, CTRL_TRIG, copy_to_chain(1));
    at(&mut chip, START + 5);
    assert_eq!(read(&mut chip, INTR), 0);
    assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), TRIGGER_SELF | 1);
    at(&mut chip, START + 6);
    assert_eq!(read(&mut chip, INTR), 1);
    assert_ne!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    assert_ne!(ch_read(&mut chip, 1, AL1_CTRL) & BUSY, 0);
    assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), TRIGGER_SELF | 3);
    // The next sequence is the last, as MODE is that of the one after.
    ch_write(&mut chip, 0, TRANS_COUNT, 1);
    at(&mut chip, START + 20);
    assert_eq!(words(&mut chip, TO, 8), [1, 2, 3, 4, 5, 6, 0, 0]);
    assert_eq!(ch_read(&mut chip, 0, WRITE_ADDR), TO + 28, "three, three and one");
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
}

/// ENDLESS: "the transfer count does not decrement. The DMA channel performs an
/// endless sequence of transfers, never triggering other channels or raising
/// interrupts, until an ABORT is raised."
///
/// Table 1258, MODE.
fn an_endless_channel_runs_until_it_is_aborted(kind: Kind) {
    let mut chip = chip_of(kind);
    set_up(&mut chip, 0, FROM, TO, ENDLESS | 2, COPY);
    ch_write(&mut chip, 0, CTRL_TRIG, copy_to_chain(1));
    at(&mut chip, START + 20);
    assert_eq!(ch_read(&mut chip, 0, WRITE_ADDR), TO + 4 * 17);
    assert_eq!(ch_read(&mut chip, 0, TRANS_COUNT), ENDLESS | 2);
    assert_eq!(read(&mut chip, INTR), 0);
    write(&mut chip, CHAN_ABORT, 1);
    at(&mut chip, START + 24);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    assert_eq!(read(&mut chip, INTR), 0);
}

/// All modes but three "are reserved for future use and their effect is
/// unspecified", and what an endless channel or one that triggers itself does
/// with a COUNT of 0 besides halting the datasheet does not say.
///
/// Section 12.6.2.2.1.
fn a_reserved_mode_or_one_without_a_count_is_not_modelled(kind: Kind) {
    let reserved = "a DMA channel with a reserved MODE";
    let empty = "starting an endless or self-triggering DMA channel with COUNT 0";
    for (count, what) in [(2 << 28 | 1, reserved), (ENDLESS, empty), (TRIGGER_SELF, empty)] {
        let mut chip = chip_of(kind);
        set_up(&mut chip, 0, FROM, TO, count, COPY);
        let written = try_write(&mut chip, CTRL_TRIG, EN | PERMANENT | COPY);
        assert_eq!(written, Err(unmodelled(kind, what)), "{count:#x}");
    }
}

/// A channel started with a count of 0 "completes on the cycle immediately
/// after the trigger without performing any bus accesses". Its CHAIN_TO "will
/// fire if and only if that channel is the last channel to have completed a
/// write transfer".
///
/// Erratum RP2350-E8.
fn a_sequence_of_no_transfers_chains_only_after_a_write_of_the_channel(kind: Kind) {
    let mut chip = chip_of(kind);
    set_up(&mut chip, 2, FROM, TO + 0x100, 1, COPY);
    set_up(&mut chip, 1, FROM, TO, 0, COPY);
    ch_write(&mut chip, 1, CTRL_TRIG, copy_to_chain(2));
    assert_ne!(ch_read(&mut chip, 1, AL1_CTRL) & BUSY, 0);
    at(&mut chip, START + 1);
    assert_eq!(ch_read(&mut chip, 1, AL1_CTRL) & BUSY, 0);
    assert_eq!(read(&mut chip, INTR), 1 << 1);
    assert_eq!(ch_read(&mut chip, 2, AL1_CTRL) & BUSY, 0, "no write came before");

    // One that wrote last chains, here to channel 3.
    start(&mut chip, 1, FROM, TO, 1, COPY);
    at(&mut chip, START + 5);
    set_up(&mut chip, 3, FROM, TO + 0x100, 2, COPY);
    ch_write(&mut chip, 1, TRANS_COUNT, 0);
    ch_write(&mut chip, 1, CTRL_TRIG, copy_to_chain(3));
    at(&mut chip, START + 6);
    assert_ne!(ch_read(&mut chip, 3, AL1_CTRL) & BUSY, 0);
    at(&mut chip, START + 11);

    // And not once another has written since.
    ch_write(&mut chip, 1, CTRL_TRIG, copy_to_chain(3));
    at(&mut chip, START + 12);
    assert_eq!(ch_read(&mut chip, 3, AL1_CTRL) & BUSY, 0);
}

/// "the DMA refuses to restart the offending channel until its error status is
/// cleared by writing 1 to the relevant error flag", and "A channel which
/// encounters a bus error does not CHAIN_TO other channels."
///
/// Section 12.6.7.1.
fn a_channel_with_an_error_does_not_start(kind: Kind) {
    let mut chip = chip_of(kind);
    set_up(&mut chip, 1, FROM, TO, 1, COPY);
    set_up(&mut chip, 0, 0x3000_0000, TO, 1, COPY);
    ch_write(&mut chip, 0, CTRL_TRIG, copy_to_chain(1));
    at(&mut chip, START + 3);
    assert_ne!(ch_read(&mut chip, 0, AL1_CTRL) & READ_ERROR, 0);
    assert_eq!(ch_read(&mut chip, 1, AL1_CTRL) & BUSY, 0);

    ch_write(&mut chip, 0, AL3_READ_ADDR_TRIG, FROM);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    write(&mut chip, MULTI_CHAN_TRIGGER, 1);
    assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    // The write that clears the flag can start it too.
    ch_write(&mut chip, 0, CTRL_TRIG, copy_to_chain(0) | READ_ERROR);
    assert_ne!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
}

/// A bit of CHAN_ABORT "will remain high until any in- flight transfers have
/// been flushed through the address and data FIFOs", and so does BUSY. The
/// channel does not complete.
///
/// Table 1290 and section 12.6.8.3. That "You can now poll the ABORT register"
/// fixes erratum RP2040-E13 (section 12.6.1), with which a channel raised its
/// interrupt then. Erratum RP2350-E5 has what it chains to.
fn chan_abort_reads_as_one_until_the_transfers_in_flight_are_over(kind: Kind) {
    let mut chip = chip_of(kind);
    fill(&mut chip, FROM, &[1, 2, 3, 4]);
    start(&mut chip, 3, FROM, TO, 4, COPY);
    at(&mut chip, START + 1);
    write(&mut chip, CHAN_ABORT, 1 << 3);
    at(&mut chip, START + 4);
    assert_eq!(read(&mut chip, CHAN_ABORT), 1 << 3);
    assert_ne!(ch_read(&mut chip, 3, AL1_CTRL) & BUSY, 0);
    at(&mut chip, START + 5);
    assert_eq!(read(&mut chip, CHAN_ABORT), 0);
    assert_eq!(ch_read(&mut chip, 3, AL1_CTRL) & BUSY, 0);
    assert_eq!(read(&mut chip, INTR), 0);
    assert_eq!(words(&mut chip, TO, 3), [1, 2, 0]);
}

/// "aborting a channel will cause its CHAIN_TO to fire, if and only if the
/// aborted channel is the last channel to have completed a write transfer".
/// Clearing EN of the one it chains to prevents it, as the workaround has it.
///
/// Erratum RP2350-E5.
fn an_aborted_channel_chains_if_it_wrote_last(kind: Kind) {
    for (other_wrote, enabled, chains) in
        [(false, true, true), (true, true, false), (false, false, false)]
    {
        let mut chip = chip_of(kind);
        set_up(&mut chip, 1, FROM, TO + 0x100, 1, COPY);
        if !enabled {
            ch_write(&mut chip, 1, AL1_CTRL, PERMANENT | COPY);
        }
        set_up(&mut chip, 0, FROM, TO, 8, COPY);
        ch_write(&mut chip, 0, CTRL_TRIG, copy_to_chain(1));
        at(&mut chip, START + 2);
        // Paused, so that nothing is in flight.
        ch_write(&mut chip, 0, AL1_CTRL, copy_to_chain(1) & !EN);
        at(&mut chip, START + 6);
        if other_wrote {
            start(&mut chip, 2, FROM, TO + 0x200, 1, COPY);
        }
        at(&mut chip, START + 11);
        write(&mut chip, CHAN_ABORT, 1);
        let busy = ch_read(&mut chip, 1, AL1_CTRL) & BUSY != 0;
        assert_eq!(busy, chains, "{other_wrote} {enabled}");
        assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    }
}

/// One with a transfer in flight is the last to write when that is over, so it
/// chains then. One that is not active has nothing to abort, and does not.
///
/// Erratum RP2350-E5, "Interactions between CHAIN_TO and ABORT of active
/// channels".
fn only_an_active_channel_chains_when_it_is_aborted(kind: Kind) {
    let mut chip = chip_of(kind);
    set_up(&mut chip, 1, FROM, TO + 0x100, 1, COPY);
    set_up(&mut chip, 0, FROM, TO, 8, COPY);
    ch_write(&mut chip, 0, CTRL_TRIG, copy_to_chain(1));
    at(&mut chip, START + 2);
    write(&mut chip, CHAN_ABORT, 1);
    at(&mut chip, START + 5);
    assert_eq!(ch_read(&mut chip, 1, AL1_CTRL) & BUSY, 0);
    at(&mut chip, START + 6);
    assert_ne!(ch_read(&mut chip, 1, AL1_CTRL) & BUSY, 0);

    let mut chip = chip_of(kind);
    set_up(&mut chip, 1, FROM, TO + 0x100, 1, COPY);
    start(&mut chip, 0, FROM, TO, 1, COPY);
    at(&mut chip, START + 4);
    ch_write(&mut chip, 0, AL1_CTRL, copy_to_chain(1));
    write(&mut chip, CHAN_ABORT, 1);
    assert_eq!(ch_read(&mut chip, 1, AL1_CTRL) & BUSY, 0);
}

/// An abort is over too when the transfer in flight ends in a bus error.
///
/// Table 1290: the bit "will remain high until any in- flight transfers have
/// been flushed". Section 12.6.7.1.
fn a_bus_error_ends_an_abort(kind: Kind) {
    let mut chip = chip_of(kind);
    // The third word goes beyond the SRAM's 520 kB.
    start(&mut chip, 0, FROM, 0x2008_1FF8, 4, COPY);
    at(&mut chip, START + 2);
    write(&mut chip, CHAN_ABORT, 1);
    at(&mut chip, START + 5);
    assert_eq!(read(&mut chip, CHAN_ABORT), 1);
    at(&mut chip, START + 6);
    assert_eq!(read(&mut chip, CHAN_ABORT), 0);
    assert_ne!(ch_read(&mut chip, 0, AL1_CTRL) & WRITE_ERROR, 0);
}

/// "a channel undergoing an ABORT is susceptible to be re-triggered", which
/// depends on a cycle that the model does not claim to have. Two that chain to
/// one another and are aborted at once may do it.
///
/// Erratum RP2350-E5, and table 1290: "Until this point, it is unsafe to
/// restart the channel."
fn starting_a_channel_that_is_being_aborted_is_not_modelled(kind: Kind) {
    let fault = Err(unmodelled(kind, "starting a DMA channel that is being aborted"));
    let mut chip = chip_of(kind);
    start(&mut chip, 0, FROM, TO, 4, COPY);
    at(&mut chip, START + 1);
    write(&mut chip, CHAN_ABORT, 1);
    assert_eq!(try_write(&mut chip, MULTI_CHAN_TRIGGER, 1), fault);

    for (first, second) in [(0, 1), (1, 0)] {
        let mut chip = chip_of(kind);
        set_up(&mut chip, second, FROM, TO, 1, COPY);
        set_up(&mut chip, first, FROM, TO, 8, COPY);
        ch_write(&mut chip, first, CTRL_TRIG, copy_to_chain(second));
        at(&mut chip, START + 2);
        ch_write(&mut chip, first, AL1_CTRL, copy_to_chain(second) & !EN);
        at(&mut chip, START + 6);
        assert_eq!(try_write(&mut chip, CHAN_ABORT, 0b11), fault, "{first}");
    }
}

/// "ACCESSCTRL forbids DMA access to the addressed region, irrespective of
/// privilege": after reset for the peripherals "with DMA access forbidden by
/// default", and for writes to ACCESSCTRL itself. Others are open to it.
///
/// Sections 12.6.7, 10.6.2.1 and 10.6.
fn the_dma_does_not_reach_what_accessctrl_closes_to_it(kind: Kind) {
    // POWMAN, TRNG, CLOCKS, XOSC, ROSC, SYSCFG, PLL_SYS, PLL_USB, TICKS,
    // WATCHDOG, PSM, XIP_CTRL, QMI and ACCESSCTRL (table 13).
    let closed = [
        0x4010_0000,
        0x400F_0000,
        0x4001_0000,
        0x4004_8000,
        0x400E_8000,
        0x4000_8000,
        0x4005_0000,
        0x4005_8000,
        0x4010_8000,
        0x400D_8000,
        0x4001_8000,
        0x400C_8000,
        0x400D_0000,
        0x4006_0000,
    ];
    for addr in closed {
        let mut chip = chip_of(kind);
        start(&mut chip, 0, addr, TO, 1, COPY);
        start(&mut chip, 1, FROM, addr, 1, COPY);
        at(&mut chip, START + 5);
        let errors = [0, 1].map(|channel| ch_read(&mut chip, channel, AL1_CTRL) >> 29);
        assert_eq!(errors, [0b110, 0b101], "{addr:#x}");
    }
    // RESET_DONE of RESETS, and the boot ROM.
    for addr in [0x4002_0008, 0x0000_0000] {
        let mut chip = chip_of(kind);
        start(&mut chip, 0, addr, TO, 1, COPY);
        at(&mut chip, START + 4);
        assert_eq!(ch_read(&mut chip, 0, AL1_CTRL) >> 29, 0, "{addr:#x}");
    }
}

/// The registers that assign security levels have no model, nor do those of the
/// DMA's memory protection unit. 0x410 and 0x420 are not in the list of
/// registers.
///
/// Section 12.6.10.
fn the_security_registers_are_not_modelled(kind: Kind) {
    let registers = [
        (Some("SECCFG_CH0"), 0x480),
        (Some("SECCFG_IRQ3"), 0x4CC),
        (Some("SECCFG_MISC"), 0x4D0),
        (Some("MPU_CTRL"), 0x500),
        (Some("MPU_LAR7"), 0x540),
        (None, 0x410),
        (None, 0x420),
    ];
    for (register, offset) in registers {
        let mut chip = chip_of(kind);
        let fault = PeripheralFault::NoModel { register: register.map(Into::into), offset };
        let fault = kind.fault(ComponentFault::Peripheral { peripheral: "DMA".into(), fault });
        assert_eq!(chip.read(DMA + offset, Size::Word), Err(fault));
    }
}

/// A busy channel serves the DREQ that TREQ_SEL names, which a net inside the
/// chip says, and no other.
///
/// Table 1254.
fn each_dreq_has_its_number(kind: Kind) {
    let pairs = ["SPI0", "SPI1", "UART0", "UART1"].map(|name| [("TX", name), ("RX", name)]);
    let mut dreqs: Vec<(u32, String)> = Vec::new();
    for (block, first) in (0..3).zip((0..).step_by(8)) {
        dreqs.extend((0..4).map(|sm| (first + sm, format!("PIO{block}_TX{sm}"))));
        dreqs.extend((0..4).map(|sm| (first + 4 + sm, format!("PIO{block}_RX{sm}"))));
    }
    dreqs.extend((24..).zip(pairs.as_flattened()).map(|(n, (to, of))| (n, format!("{of}_{to}"))));
    dreqs.extend((0..12).map(|slice| (32 + slice, format!("PWM_WRAP{slice}"))));
    let i2cs = ["I2C0_TX", "I2C0_RX", "I2C1_TX", "I2C1_RX", "ADC"];
    dreqs.extend((44..).zip(i2cs.map(Into::into)));
    dreqs.push((54, "SHA256".into()));
    for (number, _) in &dreqs {
        let mut chip = chip_of(kind);
        start(&mut chip, 0, FROM, TO, 1, COPY);
        at(&mut chip, START + 4);
        ch_write(&mut chip, 0, CTRL_TRIG, EN | treq(*number) | chain_to(0) | COPY);
        let served = |name: &str| {
            let net = chip.nets().find(&format!("DREQ_{name}_SERVED")).unwrap();
            chip.nets().level(net) == Level::High
        };
        for (other, name) in &dreqs {
            assert_eq!(served(name), number == other, "{number} {name}");
        }
    }
}

/// The DREQs of peripherals without one in a model, and those that no
/// peripheral has.
///
/// Table 1254.
fn a_dreq_without_a_model_says_which_it_is(kind: Kind) {
    let missing = [
        (49, "a DMA channel paced by DREQ_XIP_STREAM"),
        (50, "a DMA channel paced by DREQ_XIP_QMITX"),
        (51, "a DMA channel paced by DREQ_XIP_QMIRX"),
        (52, "a DMA channel paced by DREQ_HSTX"),
        (53, "a DMA channel paced by DREQ_CORESIGHT"),
        (55, "a DMA channel paced by a DREQ the chip does not have"),
    ];
    for (dreq, what) in missing {
        let mut chip = chip_of(kind);
        set_up(&mut chip, 0, FROM, TO, 1, COPY);
        let written = try_write(&mut chip, CTRL_TRIG, EN | treq(dreq) | COPY);
        assert_eq!(written, Err(unmodelled(kind, what)), "{dreq}");
    }
}

on_both!(
    both: [
        a_channel_copies_a_word_a_cycle,
        a_channel_is_busy_until_its_last_transfer_has_written,
        the_registers_of_a_running_channel_show_its_progress,
        an_address_increments_only_if_the_channel_says_so,
        bytes_and_halfwords_move_the_addresses_by_their_size,
        bswap_reverses_the_bytes_of_each_transfer,
        a_ring_wraps_an_address_on_its_boundary,
        a_channel_writes_the_registers_of_a_peripheral,
        the_aliases_show_the_registers_in_their_orders,
        a_write_to_a_trigger_register_starts_the_channel,
        trans_count_sets_the_length_of_the_next_sequence,
        a_trigger_at_trans_count_starts_a_sequence_of_the_value_written,
        a_trigger_does_not_start_a_disabled_or_running_channel,
        multi_chan_trigger_starts_the_channels_it_names,
        a_null_trigger_starts_nothing_and_raises_the_interrupt_of_a_quiet_channel,
        a_channel_that_completes_starts_the_channel_chain_to_names,
        a_channel_that_chains_to_itself_chains_to_nothing,
        a_channels_chain_to_resets_to_channel_0,
        a_channel_runs_another_from_a_list_of_control_blocks,
        channels_that_run_at_once_take_turns,
        high_priority_channels_go_first_in_each_round,
        clearing_en_pauses_a_channel,
        chan_abort_ends_a_paused_channels_sequence,
        a_bus_error_halts_the_channel_with_its_interrupt,
        an_access_to_the_sio_is_a_bus_error,
        writing_one_clears_an_error_flag,
        an_atomic_write_of_ctrl_clears_only_the_error_flags_it_names,
        a_channel_raises_its_interrupt_when_it_completes,
        an_atomic_clear_clears_the_channels_interrupts_it_names,
        intf_forces_an_interrupt,
        the_dma_requests_its_interrupts,
        the_dma_has_its_channels,
        a_reset_stops_the_channels,
        a_channel_paced_by_another_peripherals_dreq_is_not_modelled,
        a_chained_channel_that_is_paced_by_another_peripheral_stops_the_run,
        data_size_3_is_not_modelled,
        an_unaligned_transfer_is_not_modelled,
        fifo_levels_is_not_modelled,
        the_sniffer_calculates_the_published_crcs,
        a_crc_of_words_is_that_of_their_bytes,
        a_sum_extends_narrow_data_with_zeros,
        a_narrow_checksum_ignores_the_upper_bits_of_the_seed,
        the_byte_swaps_of_the_channel_and_the_sniffer_cancel,
        the_sniffer_adds_up_the_data,
        the_sniffer_calculates_the_parity_of_the_data,
        the_output_options_change_only_how_the_result_reads,
        the_sniffer_sees_only_the_channel_it_selects,
        the_sniffers_registers_hold_their_bits_until_a_reset,
        a_reserved_setting_of_the_sniffer_is_not_modelled,
        a_pacing_timer_paces_a_channel_at_x_over_y_transfers_a_cycle,
        a_pacing_timer_of_x_equal_to_y_requests_every_cycle,
        timern_holds_x_and_y,
        a_channel_counts_the_requests_it_has_not_served_up_to_63,
        dbg_ctdreq_of_an_unpaced_channel_and_a_write_to_it_are_not_modelled,
        a_pacing_timer_without_a_rate_is_not_modelled,
        a_channel_waits_for_a_pacing_timer_to_be_written,
        a_change_of_a_busy_channels_treq_sel_is_not_modelled,
        channels_paced_by_a_pio_blocks_dreqs_neither_overfill_nor_underrun_its_fifos,
        a_channel_paced_by_a_dreq_moves_a_word_a_cycle,
        a_channel_refills_a_tx_fifo_once_it_sees_room,
        a_pio_uart_fed_by_the_dma_sends_every_character,
        dbg_ctdreq_of_a_channel_paced_by_a_dreq_reads_the_room_in_the_fifo,
        two_busy_channels_paced_by_one_dreq_are_not_modelled,
        a_cores_access_to_a_fifo_the_dma_serves_is_not_modelled,
    ],
    rp2040: [
        a_channel_waits_for_the_apb,
        an_address_that_does_not_increment_reads_wrong_while_a_transfer_is_in_flight,
        an_aborted_channel_completes_with_its_transfers_in_flight,
        a_sequence_of_no_transfers_completes_and_chains,
        channels_of_no_transfers_that_chain_to_each_other_do_not_stop_the_others,
    ],
    rp2350: [
        an_address_steps_down_or_by_two,
        a_ring_wraps_an_address_that_steps_down,
        a_fixed_or_wrapped_address_reads_right_with_transfers_in_flight,
        a_channel_that_triggers_itself_starts_again,
        an_endless_channel_runs_until_it_is_aborted,
        a_reserved_mode_or_one_without_a_count_is_not_modelled,
        a_sequence_of_no_transfers_chains_only_after_a_write_of_the_channel,
        a_channel_with_an_error_does_not_start,
        chan_abort_reads_as_one_until_the_transfers_in_flight_are_over,
        an_aborted_channel_chains_if_it_wrote_last,
        only_an_active_channel_chains_when_it_is_aborted,
        a_bus_error_ends_an_abort,
        starting_a_channel_that_is_being_aborted_is_not_modelled,
        the_dma_does_not_reach_what_accessctrl_closes_to_it,
        the_security_registers_are_not_modelled,
        each_dreq_has_its_number,
        a_dreq_without_a_model_says_which_it_is,
    ],
);
