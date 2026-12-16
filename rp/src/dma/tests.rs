//! Tests of the DMA, which copies between SRAM and the registers of
//! peripherals, its own included.
//!
//! The core sleeps in WFI, so that a test can look at the DMA's registers
//! at the cycle it chooses: [`at`] runs to it.

use microsim_arm::mcu::Standalone;
use microsim_arm::scs::exception::IRQ0;
use microsim_core::Fault;
use microsim_core::peripheral::Size;

use crate::rp2040::{self, Config};
use crate::tests::{release, rom_with};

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
const MULTI_CHAN_TRIGGER: u32 = 0x430;
const SNIFF_CTRL: u32 = 0x434;
const CHAN_ABORT: u32 = 0x444;
const N_CHANNELS: u32 = 0x448;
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
const BUSY: u32 = 1 << 24;
const WRITE_ERROR: u32 = 1 << 29;
const READ_ERROR: u32 = 1 << 30;
const AHB_ERROR: u32 = 1 << 31;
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

/// The cycle the tests start at, with the core asleep.
const START: u64 = 10;

/// A chip whose ROM sleeps, at [`START`], with the DMA out of reset.
fn chip() -> Standalone {
    // wfi, and a branch back to it.
    let rom = rom_with(&[0x30, 0xBF, 0xFD, 0xE7]);
    let mut chip = rp2040::standalone(Config::new(&rom)).unwrap();
    release(&mut chip, "DMA");
    at(&mut chip, START);
    chip
}

/// Run to `cycle`. A register read then reads what it was at that cycle.
fn at(chip: &mut Standalone, cycle: u64) {
    chip.run_to(chip.time_of_cycle(cycle)).unwrap();
    assert_eq!(chip.cycles(), cycle, "the core sleeps");
}

fn write(chip: &mut Standalone, register: u32, value: u32) {
    chip.write(DMA + register, Size::Word, value).unwrap();
}

fn read(chip: &mut Standalone, register: u32) -> u32 {
    chip.read(DMA + register, Size::Word).unwrap()
}

/// Write a register of channel `channel`.
fn write_ch(chip: &mut Standalone, channel: u32, register: u32, value: u32) {
    write(chip, CHANNEL * channel + register, value);
}

fn read_ch(chip: &mut Standalone, channel: u32, register: u32) -> u32 {
    read(chip, CHANNEL * channel + register)
}

/// Put `words` into SRAM from `addr` up.
fn fill(chip: &mut Standalone, addr: u32, words: &[u32]) {
    for (addr, &word) in (addr..).step_by(4).zip(words) {
        chip.write(addr, Size::Word, word).unwrap();
    }
}

/// `count` words of SRAM from `addr` up.
fn words(chip: &mut Standalone, addr: u32, count: usize) -> Vec<u32> {
    (addr..).step_by(4).take(count).map(|addr| chip.read(addr, Size::Word).unwrap()).collect()
}

/// Set up channel `channel` to transfer `count` times from `from` to `to`,
/// unpaced and chaining to nothing, with `ctrl` besides, without starting
/// it.
fn set_up(chip: &mut Standalone, channel: u32, from: u32, to: u32, count: u32, ctrl: u32) {
    write_ch(chip, channel, READ_ADDR, from);
    write_ch(chip, channel, WRITE_ADDR, to);
    write_ch(chip, channel, TRANS_COUNT, count);
    write_ch(chip, channel, AL1_CTRL, EN | PERMANENT | chain_to(channel) | ctrl);
}

/// [`set_up`], and start the channel with a write to CTRL_TRIG.
fn start(chip: &mut Standalone, channel: u32, from: u32, to: u32, count: u32, ctrl: u32) {
    set_up(chip, channel, from, to, count, ctrl);
    write_ch(chip, channel, CTRL_TRIG, EN | PERMANENT | chain_to(channel) | ctrl);
}

/// Words, copied from one buffer to another, incrementing both addresses.
const COPY: u32 = SIZE_WORD | INCR_READ | INCR_WRITE;
const FROM: u32 = SRAM + 0x1000;
const TO: u32 = SRAM + 0x2000;

/// The DMA's fault for `what`.
fn unmodelled(what: &'static str) -> Fault {
    Fault::UnmodelledIn { peripheral: "DMA".into(), what }
}

// ---- transfers ----

/// A channel copies one word a cycle, as the DMA "can perform one read
/// access and one write access, up to 32 bits in size, every clock cycle".
/// A transfer reads at one cycle and writes at the next.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5. The datasheet does not
/// give the cycles from the trigger to the first read, nor from a read to
/// its write: those are the model's.
#[test]
fn a_channel_copies_a_word_a_cycle() {
    let mut chip = chip();
    fill(&mut chip, FROM, &[1, 2, 3, 4, 5, 6, 7, 8]);
    start(&mut chip, 0, FROM, TO, 8, COPY);
    for written in 0..=8 {
        at(&mut chip, START + written);
        assert_eq!(read_ch(&mut chip, 0, TRANS_COUNT), 8 - written as u32, "{written}");
    }
    assert_eq!(words(&mut chip, TO, 9), [1, 2, 3, 4, 5, 6, 7, 8, 0]);
}

/// BUSY "goes high when the channel starts a new transfer sequence, and
/// low when the last transfer of that sequence completes".
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, BUSY.
#[test]
fn a_channel_is_busy_until_its_last_transfer_has_written() {
    let mut chip = chip();
    assert_eq!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    start(&mut chip, 0, FROM, TO, 3, COPY);
    assert_ne!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    at(&mut chip, START + 2);
    assert_ne!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    at(&mut chip, START + 3);
    assert_eq!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0);
}

/// READ_ADDR and WRITE_ADDR are "the next address to be read" and
/// written, and TRANS_COUNT "the number of transfers remaining". They read
/// less a transfer that has read and not written: erratum RP2040-E12 says
/// the value "is adjusted downward by the number of in-flight transfers".
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 122 to 124 and appendix
/// B.3.1.
#[test]
fn the_registers_of_a_running_channel_show_its_progress() {
    let mut chip = chip();
    start(&mut chip, 0, FROM, TO, 4, COPY);
    at(&mut chip, START + 2);
    // Two transfers have written, and the third has read.
    assert_eq!(read_ch(&mut chip, 0, READ_ADDR), FROM + 8);
    assert_eq!(read_ch(&mut chip, 0, WRITE_ADDR), TO + 8);
    assert_eq!(read_ch(&mut chip, 0, TRANS_COUNT), 2);
    at(&mut chip, START + 4);
    assert_eq!(read_ch(&mut chip, 0, READ_ADDR), FROM + 16);
    assert_eq!(read_ch(&mut chip, 0, WRITE_ADDR), TO + 16);
}

/// Where an address does not increment, it still reads less a transfer
/// while one is in flight: erratum RP2040-E12, "This logic does not take
/// into account that READ_ADDR and WRITE_ADDR do not increment linearly
/// for some transfer modes".
///
/// RP2040-datasheet build 4c5ccacb2c2f appendix B.3.1.
#[test]
fn an_address_that_does_not_increment_reads_wrong_while_a_transfer_is_in_flight() {
    let mut chip = chip();
    start(&mut chip, 0, FROM, TO, 4, SIZE_WORD);
    at(&mut chip, START + 2);
    assert_eq!(read_ch(&mut chip, 0, READ_ADDR), FROM - 4);
    assert_eq!(read_ch(&mut chip, 0, WRITE_ADDR), TO - 4);
    at(&mut chip, START + 4);
    assert_eq!(read_ch(&mut chip, 0, READ_ADDR), FROM);
}

/// Without INCR_READ every read is "directed to the same, initial
/// address", and without INCR_WRITE every write.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, INCR_WRITE and
/// INCR_READ.
#[test]
fn an_address_increments_only_if_the_channel_says_so() {
    let mut chip = chip();
    fill(&mut chip, FROM, &[1, 2, 3]);
    start(&mut chip, 0, FROM, TO, 3, SIZE_WORD | INCR_READ);
    at(&mut chip, START + 3);
    assert_eq!(words(&mut chip, TO, 2), [3, 0], "each read wrote the same word");
    at(&mut chip, START + 5);
    start(&mut chip, 1, FROM, TO + 0x10, 3, SIZE_WORD | INCR_WRITE);
    at(&mut chip, START + 8);
    assert_eq!(words(&mut chip, TO + 0x10, 4), [1, 1, 1, 0], "each write read the same word");
}

/// DATA_SIZE sets "the size of each bus transfer (byte/halfword/word).
/// READ_ADDR and WRITE_ADDR advance by this amount (1/2/4 bytes) with each
/// transfer".
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, DATA_SIZE.
#[test]
fn bytes_and_halfwords_move_the_addresses_by_their_size() {
    let mut chip = chip();
    fill(&mut chip, FROM, &[0x4433_2211, 0x8877_6655]);
    start(&mut chip, 0, FROM, TO, 3, SIZE_BYTE | INCR_READ | INCR_WRITE);
    start(&mut chip, 1, FROM, TO + 0x10, 3, SIZE_HALFWORD | INCR_READ | INCR_WRITE);
    at(&mut chip, START + 7);
    assert_eq!(words(&mut chip, TO, 1), [0x0033_2211]);
    assert_eq!(words(&mut chip, TO + 0x10, 2), [0x4433_2211, 0x6655]);
    assert_eq!(read_ch(&mut chip, 0, READ_ADDR), FROM + 3);
    assert_eq!(read_ch(&mut chip, 1, WRITE_ADDR), TO + 0x16);
}

/// BSWAP: "For byte data, this has no effect. For halfword data, the two
/// bytes of each halfword are swapped. For word data, the four bytes of
/// each word are swapped to reverse order."
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, BSWAP.
#[test]
fn bswap_reverses_the_bytes_of_each_transfer() {
    let mut chip = chip();
    fill(&mut chip, FROM, &[0x4433_2211]);
    start(&mut chip, 0, FROM, TO, 1, COPY | BSWAP);
    start(&mut chip, 1, FROM, TO + 4, 2, SIZE_HALFWORD | INCR_READ | INCR_WRITE | BSWAP);
    start(&mut chip, 2, FROM, TO + 8, 1, SIZE_BYTE | BSWAP);
    at(&mut chip, START + 5);
    assert_eq!(words(&mut chip, TO, 3), [0x1122_3344, 0x3344_1122, 0x11]);
}

/// With RING_SIZE n, "only the lower n bits of the address will change",
/// of the read address with RING_SEL 0 and of the write address with 1.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, RING_SEL and RING_SIZE.
#[test]
fn a_ring_wraps_an_address_on_its_boundary() {
    let mut chip = chip();
    fill(&mut chip, FROM, &[1, 2, 3, 4]);
    // An 8-byte ring of the read address: 1, 2, 1, 2, 1.
    start(&mut chip, 0, FROM, TO, 5, COPY | ring(3));
    at(&mut chip, START + 5);
    assert_eq!(words(&mut chip, TO, 6), [1, 2, 1, 2, 1, 0]);
    // An 8-byte ring of the write address: 4 words onto 2.
    at(&mut chip, START + 8);
    start(&mut chip, 1, FROM, TO + 0x20, 4, COPY | ring(3) | RING_SEL);
    at(&mut chip, START + 12);
    assert_eq!(words(&mut chip, TO + 0x20, 3), [3, 4, 0]);
    assert_eq!(read_ch(&mut chip, 1, WRITE_ADDR), TO + 0x20);
}

/// The DMA writes to the registers of a peripheral as to memory: here to
/// its own, as a channel that loads control blocks does.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.2.2: "Channel A is
/// configured to perform a wrapped transfer from memory to channel B’s
/// control registers".
#[test]
fn a_channel_writes_the_registers_of_a_peripheral() {
    let mut chip = chip();
    fill(&mut chip, FROM, &[0x1234_5678, 0x9ABC_DEF0]);
    start(&mut chip, 0, FROM, DMA + CHANNEL * 5 + READ_ADDR, 2, COPY);
    at(&mut chip, START + 2);
    assert_eq!(read_ch(&mut chip, 5, READ_ADDR), 0x1234_5678);
    assert_eq!(read_ch(&mut chip, 5, WRITE_ADDR), 0x9ABC_DEF0);
}

// ---- aliases and triggers ----

/// "Each alias ... exposes the same four physical registers, but in a
/// different order."
///
/// RP2040-datasheet build 4c5ccacb2c2f table 119.
#[test]
fn the_aliases_show_the_registers_in_their_orders() {
    let mut chip = chip();
    write_ch(&mut chip, 3, AL1_READ_ADDR, FROM);
    write_ch(&mut chip, 3, AL2_TRANS_COUNT, 7);
    write_ch(&mut chip, 3, AL3_WRITE_ADDR, TO);
    write_ch(&mut chip, 3, AL2_CTRL, SIZE_HALFWORD);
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
        assert_eq!(read_ch(&mut chip, 3, register), value, "{register:#x}");
    }
    assert_eq!(read(&mut chip, CH0_DBG_TCR + 3 * CHANNEL), 7);
}

/// "Writing to the trigger register starts the channel", the last of each
/// alias. A write to any other register does not.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.2.1.
#[test]
fn a_write_to_a_trigger_register_starts_the_channel() {
    let triggers = [
        (CTRL_TRIG, EN | PERMANENT | COPY),
        (AL1_TRANS_COUNT_TRIG, 2),
        (AL2_WRITE_ADDR_TRIG, TO),
        (AL3_READ_ADDR_TRIG, FROM),
    ];
    for (trigger, value) in triggers {
        let mut chip = chip();
        set_up(&mut chip, 0, FROM, TO, 2, COPY);
        write_ch(&mut chip, 0, AL1_CTRL, EN | PERMANENT | COPY);
        for (register, value) in [(READ_ADDR, FROM), (WRITE_ADDR, TO), (TRANS_COUNT, 2)] {
            write_ch(&mut chip, 0, register, value);
        }
        assert_eq!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0, "not a trigger");
        write_ch(&mut chip, 0, trigger, value);
        assert_ne!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0, "{trigger:#x}");
    }
}

/// Writing TRANS_COUNT "sets the RELOAD value", copied into the live
/// counter each time the channel is triggered, and shown by DBG_TCR. A
/// write while the channel runs does not change its sequence.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 124 and table 153.
#[test]
fn trans_count_sets_the_length_of_the_next_sequence() {
    let mut chip = chip();
    start(&mut chip, 0, FROM, TO, 4, COPY);
    write_ch(&mut chip, 0, TRANS_COUNT, 2);
    assert_eq!(read(&mut chip, CH0_DBG_TCR), 2);
    at(&mut chip, START + 1);
    assert_eq!(read_ch(&mut chip, 0, TRANS_COUNT), 3, "the sequence in progress goes on");
    at(&mut chip, START + 4);
    assert_eq!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    write_ch(&mut chip, 0, AL3_READ_ADDR_TRIG, FROM);
    assert_eq!(read_ch(&mut chip, 0, TRANS_COUNT), 2, "the next is as long as written");
    assert_eq!(read(&mut chip, CH0_DBG_TCR), 2, "and so is the one after");
}

/// "If TRANS_COUNT is the channel trigger ..., the channel will start
/// immediately, and the value just written will be used".
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.1.2.
#[test]
fn a_trigger_at_trans_count_starts_a_sequence_of_the_value_written() {
    let mut chip = chip();
    set_up(&mut chip, 0, FROM, TO, 9, COPY);
    write_ch(&mut chip, 0, AL1_TRANS_COUNT_TRIG, 3);
    assert_eq!(read_ch(&mut chip, 0, TRANS_COUNT), 3);
    at(&mut chip, START + 3);
    assert_eq!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0);
}

/// A trigger does not start a channel that is disabled, with CTRL_TRIG's
/// "just-written value of EN" if that is the trigger, nor one that is
/// running already.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.2.1, and section 2.5.2:
/// "Triggering a channel which is already running has no effect."
#[test]
fn a_trigger_does_not_start_a_disabled_or_running_channel() {
    let mut chip = chip();
    set_up(&mut chip, 0, FROM, TO, 4, COPY);
    write_ch(&mut chip, 0, CTRL_TRIG, PERMANENT | COPY);
    assert_eq!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0, "disabled by the trigger");
    write_ch(&mut chip, 0, AL1_CTRL, PERMANENT | COPY);
    write_ch(&mut chip, 0, AL3_READ_ADDR_TRIG, FROM);
    assert_eq!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0, "disabled before");

    write_ch(&mut chip, 0, CTRL_TRIG, EN | PERMANENT | COPY);
    at(&mut chip, START + 2);
    write_ch(&mut chip, 0, AL1_TRANS_COUNT_TRIG, 4);
    assert_eq!(read_ch(&mut chip, 0, TRANS_COUNT), 2, "the count is not reloaded");
    at(&mut chip, START + 4);
    assert_eq!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0);
}

/// MULTI_CHAN_TRIGGER: "Writing a 1 to the relevant bit is the same as
/// writing to that channel's trigger register". It reads as 0.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 146.
#[test]
fn multi_chan_trigger_starts_the_channels_it_names() {
    let mut chip = chip();
    for channel in [1, 4, 6] {
        set_up(&mut chip, channel, FROM, TO + 0x10 * channel, 1, COPY);
    }
    write(&mut chip, MULTI_CHAN_TRIGGER, 1 << 1 | 1 << 6);
    let busy = [1, 4, 6].map(|channel| read_ch(&mut chip, channel, AL1_CTRL) & BUSY != 0);
    assert_eq!(busy, [true, false, true]);
    assert_eq!(read(&mut chip, MULTI_CHAN_TRIGGER), 0);
}

/// "writing all-zeroes to a trigger register does not start the channel",
/// and with IRQ_QUIET raises its interrupt.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.2.3.
#[test]
fn a_null_trigger_starts_nothing_and_raises_the_interrupt_of_a_quiet_channel() {
    let mut chip = chip();
    set_up(&mut chip, 0, FROM, TO, 4, COPY);
    set_up(&mut chip, 1, FROM, TO, 4, COPY | IRQ_QUIET);
    write_ch(&mut chip, 0, AL3_READ_ADDR_TRIG, 0);
    write_ch(&mut chip, 1, AL3_READ_ADDR_TRIG, 0);
    for channel in [0, 1] {
        assert_eq!(read_ch(&mut chip, channel, AL1_CTRL) & BUSY, 0);
    }
    assert_eq!(read(&mut chip, INTR), 1 << 1);
}

// ---- chaining ----

/// "When a channel completes, it can name a different channel to
/// immediately be triggered", which starts the sequence its TRANS_COUNT
/// was last written with.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.2.2.
#[test]
fn a_channel_that_completes_starts_the_channel_chain_to_names() {
    let mut chip = chip();
    fill(&mut chip, FROM, &[1, 2, 3, 4]);
    set_up(&mut chip, 7, FROM + 8, TO + 8, 2, COPY);
    write_ch(&mut chip, 7, TRANS_COUNT, 2);
    write_ch(&mut chip, 2, READ_ADDR, FROM);
    write_ch(&mut chip, 2, WRITE_ADDR, TO);
    write_ch(&mut chip, 2, TRANS_COUNT, 2);
    write_ch(&mut chip, 2, CTRL_TRIG, EN | PERMANENT | COPY | chain_to(7));
    at(&mut chip, START + 2);
    assert_ne!(read_ch(&mut chip, 7, AL1_CTRL) & BUSY, 0, "started as 2 completed");
    at(&mut chip, START + 4);
    assert_eq!(words(&mut chip, TO, 4), [1, 2, 3, 4]);
    assert_eq!(read_ch(&mut chip, 7, AL1_CTRL) & BUSY, 0);
}

/// "Setting CHAIN_TO to a channel’s own index means no chaining will take
/// place", and a channel's CHAIN_TO names itself after reset.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.2.2. The reset value is
/// rp2040.svd's, version 0.1: table 125 gives 0 for every channel.
#[test]
fn a_channel_that_chains_to_itself_chains_to_nothing() {
    let mut chip = chip();
    for channel in 0..12 {
        assert_eq!(read_ch(&mut chip, channel, AL1_CTRL), chain_to(channel), "{channel}");
    }
    write_ch(&mut chip, 3, TRANS_COUNT, 1);
    let ctrl = read_ch(&mut chip, 3, AL1_CTRL) | EN | PERMANENT | COPY;
    write_ch(&mut chip, 3, CTRL_TRIG, ctrl);
    at(&mut chip, START + 4);
    assert_eq!(read_ch(&mut chip, 3, AL1_CTRL) & BUSY, 0);
    assert_eq!(read_ch(&mut chip, 3, TRANS_COUNT), 0);
}

/// Control blocks: one channel loads TRANS_COUNT and READ_ADDR_TRIG of
/// another from a list, through alias 3, with a ring of 8 bytes on its
/// write address. The other chains back to it, and stops at the null
/// trigger that ends the list, which with IRQ_QUIET raises its interrupt.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.6.2, as in its example
/// `dma/control_blocks/control_blocks.c`.
#[test]
fn a_channel_runs_another_from_a_list_of_control_blocks() {
    let mut chip = chip();
    let (control, data) = (0, 1);
    let text = SRAM + 0x3000;
    fill(&mut chip, text, &[0x6463_6261, 0x6867_6665]);
    let blocks = [3, text, 4, text + 3, 1, text + 7, 0, 0];
    fill(&mut chip, FROM, &blocks);
    let registers = DMA + CHANNEL * data + AL3_TRANS_COUNT;
    set_up(&mut chip, control, FROM, registers, 2, COPY | ring(3) | RING_SEL | IRQ_QUIET);
    let ctrl = SIZE_BYTE | INCR_READ | INCR_WRITE | IRQ_QUIET | chain_to(control);
    write_ch(&mut chip, data, WRITE_ADDR, TO);
    write_ch(&mut chip, data, AL1_CTRL, EN | PERMANENT | ctrl);
    write(&mut chip, MULTI_CHAN_TRIGGER, 1 << control);
    at(&mut chip, START + 40);
    let copied: Vec<u8> = words(&mut chip, TO, 2).iter().flat_map(|w| w.to_le_bytes()).collect();
    assert_eq!(&copied, b"abcdefgh");
    assert_eq!(read(&mut chip, INTR), 1 << data, "only the null trigger raised it");
    assert_eq!(read_ch(&mut chip, control, READ_ADDR), FROM + 32);
}

// ---- scheduling ----

/// "When multiple channels are active at the same time, the DMA shares
/// bandwidth evenly between the channels, with round-robin over all
/// channels which are currently requesting data transfers."
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.
#[test]
fn channels_that_run_at_once_take_turns() {
    let mut chip = chip();
    for channel in 0..3 {
        set_up(&mut chip, channel, FROM, TO + 0x100 * channel, 4, COPY);
    }
    write(&mut chip, MULTI_CHAN_TRIGGER, 0b111);
    at(&mut chip, START + 6);
    let counts = [0, 1, 2].map(|channel| read_ch(&mut chip, channel, TRANS_COUNT));
    assert_eq!(counts, [2, 2, 2]);
}

/// HIGH_PRIORITY: "in each scheduling round, all high priority channels
/// are considered first, and then only a single low priority channel,
/// before returning to the high priority channels". Here channels 1 and 2
/// have it: the order is 1, 2, 0, 1, 2, 3.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, HIGH_PRIORITY.
#[test]
fn high_priority_channels_go_first_in_each_round() {
    let mut chip = chip();
    for channel in 0..4 {
        let priority = if channel == 1 || channel == 2 { HIGH_PRIORITY } else { 0 };
        set_up(&mut chip, channel, FROM, TO + 0x100 * channel, 4, COPY | priority);
    }
    write(&mut chip, MULTI_CHAN_TRIGGER, 0b1111);
    at(&mut chip, START + 6);
    let counts = [0, 1, 2, 3].map(|channel| read_ch(&mut chip, channel, TRANS_COUNT));
    assert_eq!(counts, [3, 2, 2, 3]);
}

// ---- pausing and aborting ----

/// "Clearing EN while BUSY is high pauses the channel, and BUSY will stay
/// high while paused." Setting EN again goes on with the sequence.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, BUSY and EN.
#[test]
fn clearing_en_pauses_a_channel() {
    let mut chip = chip();
    start(&mut chip, 0, FROM, TO, 6, COPY);
    at(&mut chip, START + 2);
    write_ch(&mut chip, 0, AL1_CTRL, PERMANENT | COPY);
    at(&mut chip, START + 10);
    // The transfer that had read at START + 2 wrote at START + 3.
    assert_eq!(read_ch(&mut chip, 0, TRANS_COUNT), 3);
    assert_ne!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    write_ch(&mut chip, 0, AL1_CTRL, EN | PERMANENT | COPY);
    at(&mut chip, START + 13);
    assert_eq!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    assert_eq!(read_ch(&mut chip, 0, WRITE_ADDR), TO + 24);
}

/// CHAN_ABORT "clears the transfer counter and forces the channel into an
/// inactive state". It reads as 0 at once: erratum RP2040-E13, "the ABORT
/// bit does not wait for these in-flight transfers to complete before
/// clearing". A channel with nothing in flight raises no interrupt.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.5.3, table 150 and
/// appendix B.3.2.
#[test]
fn chan_abort_ends_a_paused_channels_sequence() {
    let mut chip = chip();
    start(&mut chip, 0, FROM, TO, 6, COPY);
    write_ch(&mut chip, 0, AL1_CTRL, PERMANENT | COPY);
    at(&mut chip, START + 4);
    write(&mut chip, CHAN_ABORT, 1);
    assert_eq!(read(&mut chip, CHAN_ABORT), 0);
    assert_eq!(read_ch(&mut chip, 0, TRANS_COUNT), 0);
    assert_eq!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    assert_eq!(read(&mut chip, INTR), 0);
}

/// A transfer in flight when its channel is aborted "cannot be revoked":
/// the channel stays BUSY until it has written, and then completes as
/// normal, raising its interrupt, as erratum RP2040-E13 has it.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.5.3 and appendix B.3.2.
#[test]
fn an_aborted_channel_completes_with_its_transfer_in_flight() {
    let mut chip = chip();
    fill(&mut chip, FROM, &[1, 2, 3, 4]);
    start(&mut chip, 0, FROM, TO, 4, COPY);
    at(&mut chip, START + 1);
    write(&mut chip, CHAN_ABORT, 1);
    assert_ne!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    at(&mut chip, START + 2);
    assert_eq!(read_ch(&mut chip, 0, AL1_CTRL) & BUSY, 0);
    assert_eq!(read(&mut chip, INTR), 1);
    assert_eq!(words(&mut chip, TO, 3), [1, 2, 0]);
}

// ---- bus errors ----

/// An address that nothing has is a bus error. The channel "halts when it
/// encounters any bus error, and always raises its channel IRQ flag":
/// READ_ERROR for a read, WRITE_ERROR for a write, and AHB_ERROR for
/// either. The address register shows where.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125, AHB_ERROR, READ_ERROR
/// and WRITE_ERROR.
#[test]
fn a_bus_error_halts_the_channel_with_its_interrupt() {
    const NOWHERE: u32 = 0x3000_0000;
    let mut chip = chip();
    start(&mut chip, 0, NOWHERE, TO, 4, COPY | IRQ_QUIET);
    start(&mut chip, 1, FROM, NOWHERE, 4, COPY | IRQ_QUIET);
    at(&mut chip, START + 4);
    assert_eq!(read_ch(&mut chip, 0, AL1_CTRL) & !0xFF_FFFF, AHB_ERROR | READ_ERROR);
    assert_eq!(read_ch(&mut chip, 1, AL1_CTRL) & !0xFF_FFFF, AHB_ERROR | WRITE_ERROR);
    assert_eq!(read_ch(&mut chip, 0, READ_ADDR), NOWHERE);
    assert_eq!(read_ch(&mut chip, 1, WRITE_ADDR), NOWHERE);
    assert_eq!(read(&mut chip, INTR), 0b11);
}

/// READ_ERROR and WRITE_ERROR: "Write one to clear."
///
/// RP2040-datasheet build 4c5ccacb2c2f table 125.
#[test]
fn writing_one_clears_an_error_flag() {
    let mut chip = chip();
    start(&mut chip, 0, 0x3000_0000, TO, 1, COPY);
    at(&mut chip, START + 2);
    let ctrl = read_ch(&mut chip, 0, AL1_CTRL);
    write_ch(&mut chip, 0, AL1_CTRL, ctrl & !READ_ERROR);
    assert_ne!(read_ch(&mut chip, 0, AL1_CTRL) & READ_ERROR, 0, "writing 0 keeps it");
    write_ch(&mut chip, 0, AL1_CTRL, ctrl);
    assert_eq!(read_ch(&mut chip, 0, AL1_CTRL) & (READ_ERROR | AHB_ERROR), 0);
}

// ---- interrupts ----

/// A channel raises its interrupt "On the completion of each transfer
/// sequence, if CTRL.IRQ_QUIET is disabled". INTS0 and INTS1 show those
/// that INTE0 and INTE1 pass, and writing a bit mask to INTR, INTS0 or
/// INTS1 clears them.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.4 and tables 138 to
/// 144.
#[test]
fn a_channel_raises_its_interrupt_when_it_completes() {
    let mut chip = chip();
    start(&mut chip, 0, FROM, TO, 1, COPY);
    start(&mut chip, 1, FROM, TO, 1, COPY);
    start(&mut chip, 2, FROM, TO, 1, COPY | IRQ_QUIET);
    write(&mut chip, INTE0, 1 << 1);
    write(&mut chip, INTE1, 1 << 0 | 1 << 1);
    at(&mut chip, START + 4);
    assert_eq!(read(&mut chip, INTR), 0b011);
    assert_eq!(read(&mut chip, INTS0), 0b010);
    assert_eq!(read(&mut chip, INTS1), 0b011);
    write(&mut chip, INTS0, 0b010);
    assert_eq!(read(&mut chip, INTR), 0b001);
    write(&mut chip, INTR, 0b001);
    assert_eq!(read(&mut chip, INTS1), 0);
}

/// INTF0 forces IRQ 0's status until it is cleared.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 140.
#[test]
fn intf_forces_an_interrupt() {
    let mut chip = chip();
    write(&mut chip, INTF0, 1 << 5);
    assert_eq!(read(&mut chip, INTS0), 1 << 5);
    assert_eq!(read(&mut chip, INTR), 0, "INTR ignores forcing");
    write(&mut chip, INTF0, 0);
    assert_eq!(read(&mut chip, INTS0), 0);
}

/// The DMA's IRQ_0 and IRQ_1 are interrupts 11 and 12, requested from the
/// cycle after the one the channel completes at.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 81: DMA_IRQ_0 is 11 and
/// DMA_IRQ_1 is 12.
#[test]
fn the_dma_requests_interrupts_11_and_12() {
    let mut chip = chip();
    start(&mut chip, 0, FROM, TO, 2, COPY);
    write(&mut chip, INTE0, 1);
    write(&mut chip, INTE1, 1);
    at(&mut chip, START + 2);
    let lines = |cycle| chip.chip.io.interrupts(cycle);
    assert_eq!((lines(START + 2), lines(START + 3)), (0, 1 << 11 | 1 << 12));
    at(&mut chip, START + 6);
    let pending: Vec<u32> = (0..26).filter(|&n| chip.cpu.scs.is_pending(IRQ0 + n)).collect();
    assert_eq!(pending, [11, 12]);
}

// ---- other registers ----

/// N_CHANNELS: "The number of channels this DMA instance is equipped
/// with", 12 on the RP2040. It is read-only.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 151 and section 2.5.
#[test]
fn the_dma_has_12_channels() {
    let mut chip = chip();
    assert_eq!(read(&mut chip, N_CHANNELS), 12);
    let written = chip.write(DMA + N_CHANNELS, Size::Word, 0);
    assert_eq!(written, Err(unmodelled("a write to a read-only register")));
}

/// RESETS puts the DMA into reset, which stops a channel and brings back
/// the registers' reset values.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.14 (RESETS).
#[test]
fn a_reset_stops_the_channels() {
    let mut chip = chip();
    start(&mut chip, 0, FROM, TO, 100, COPY);
    write(&mut chip, INTE0, 1);
    at(&mut chip, START + 2);
    chip.write(0x4000_C000 + 0x2000, Size::Word, crate::resets::bit("DMA").unwrap()).unwrap();
    release(&mut chip, "DMA");
    assert_eq!(read_ch(&mut chip, 0, AL1_CTRL), 0);
    assert_eq!(read_ch(&mut chip, 0, TRANS_COUNT), 0);
    assert_eq!(read(&mut chip, INTE0), 0);
    let copied = words(&mut chip, TO, 4);
    at(&mut chip, START + 20);
    assert_eq!(words(&mut chip, TO, 4), copied, "nothing more was copied");
}

// ---- what has no model ----

/// A channel paced by a DREQ or a pacing timer has no model yet: it
/// faults when it starts. One set up so and not started does not.
#[test]
fn a_paced_channel_is_not_modelled() {
    let mut chip = chip();
    set_up(&mut chip, 0, FROM, TO, 1, COPY);
    write_ch(&mut chip, 0, AL1_CTRL, EN | treq(0) | COPY);
    let written = chip.write(DMA + AL3_READ_ADDR_TRIG, Size::Word, FROM);
    assert_eq!(written, Err(unmodelled("a DMA channel paced by a DREQ")));

    let mut chip = self::chip();
    set_up(&mut chip, 0, FROM, TO, 1, COPY);
    write_ch(&mut chip, 0, AL1_CTRL, EN | treq(59) | COPY);
    let written = chip.write(DMA + MULTI_CHAN_TRIGGER, Size::Word, 1);
    assert_eq!(written, Err(unmodelled("a DMA channel paced by a pacing timer")));
}

/// A channel chained to by another starts in the DMA's own time: what has
/// no model then stops the run.
#[test]
fn a_chained_channel_that_is_paced_stops_the_run() {
    let mut chip = chip();
    write_ch(&mut chip, 1, TRANS_COUNT, 1);
    write_ch(&mut chip, 1, AL1_CTRL, EN | treq(4) | COPY);
    set_up(&mut chip, 0, FROM, TO, 1, COPY);
    write_ch(&mut chip, 0, CTRL_TRIG, EN | PERMANENT | COPY | chain_to(1));
    let stopped = chip.run_to(chip.time_of_cycle(START + 4));
    assert_eq!(stopped, Err(unmodelled("a DMA channel paced by a DREQ")));
}

/// DATA_SIZE 3 is none of the sizes table 125 gives.
#[test]
fn data_size_3_is_not_modelled() {
    let mut chip = chip();
    let written = chip.write(DMA + AL1_CTRL, Size::Word, 3 << 2);
    assert_eq!(written, Err(unmodelled("a DMA channel with DATA_SIZE 3")));
}

/// "READ_ADDR and WRITE_ADDR must always be aligned to the current
/// transfer size": what the DMA does otherwise, the datasheet does not
/// say.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.1.1.
#[test]
fn an_unaligned_transfer_is_not_modelled() {
    let mut chip = chip();
    start(&mut chip, 0, FROM + 2, TO, 1, COPY);
    let stopped = chip.run_to(chip.time_of_cycle(START + 2));
    assert_eq!(stopped, Err(unmodelled("a DMA transfer at an unaligned address")));
}

/// What a channel started with no transfers does, the datasheet does not
/// say.
#[test]
fn a_sequence_of_no_transfers_is_not_modelled() {
    let mut chip = chip();
    set_up(&mut chip, 0, FROM, TO, 0, COPY);
    let written = chip.write(DMA + CTRL_TRIG, Size::Word, EN | PERMANENT | COPY);
    assert_eq!(written, Err(unmodelled("starting a DMA channel with no transfers")));
}

/// The sniffer, the pacing timers and the DREQ counters have no model yet.
#[test]
fn the_sniffer_timers_and_dreq_counters_are_not_modelled() {
    let mut chip = chip();
    for (offset, register) in
        [(SNIFF_CTRL, "SNIFF_CTRL"), (TIMER0, "TIMER0"), (CH0_DBG_CTDREQ, "CH0_DBG_CTDREQ")]
    {
        let read = chip.read(DMA + offset, Size::Word);
        let fault =
            Fault::NoModel { peripheral: "DMA".into(), register: Some(register.into()), offset };
        assert_eq!(read, Err(fault));
    }
}
