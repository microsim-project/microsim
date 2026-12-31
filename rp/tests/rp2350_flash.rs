//! The RP2350's QMI, and the XIP cache in front of it, with a W25Q16JV on the
//! pins of the QSPI bank.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8.

use microsim_core::peripheral::Reset;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::sim::{Sim, Time};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_parts::memory::w25q16jv::{self, Part, Pins, Timing};
use microsim_riscv::Size::{Byte, Half, Word};
use microsim_rp::rp2350::{Config, Mcu, QSPI, Standalone, Stop};

use crate::rp2350::{CLR, SET, asm, config, fault, in_peripheral, unmodelled};
use crate::rp2350_gpio::host_add;

const RESETS: u32 = 0x4002_0000;
const IO_QSPI: u32 = 0x4003_0000;
const PADS_QSPI: u32 = 0x4004_0000;

const QMI: u32 = 0x400D_0000;
const DIRECT_CSR: u32 = QMI;
const DIRECT_TX: u32 = QMI + 0x04;
const DIRECT_RX: u32 = QMI + 0x08;
const M0_TIMING: u32 = QMI + 0x0C;
const M0_RFMT: u32 = QMI + 0x10;
const M0_RCMD: u32 = QMI + 0x14;
const ATRANS0: u32 = QMI + 0x34;

const XIP_CTRL: u32 = 0x400C_8000;

const CACHED: u32 = 0x1000_0000;
const UNCACHED: u32 = 0x1400_0000;
const MAINTENANCE: u32 = 0x1800_0000;
const UNTRANSLATED: u32 = 0x1C00_0000;

/// DIRECT_CSR's bits (table 1403).
const EN: u32 = 1 << 0;
const BUSY: u32 = 1 << 1;
const ASSERT_CS0N: u32 = 1 << 2;
const AUTO_CS0N: u32 = 1 << 6;
const TXFULL: u32 = 1 << 10;
const TXEMPTY: u32 = 1 << 11;
const RXEMPTY: u32 = 1 << 16;
const RXFULL: u32 = 1 << 17;
const CLKDIV_6: u32 = 6 << 22;

/// DIRECT_TX's bits (table 1404).
const QUAD: u32 = 2 << 16;
const DWIDTH: u32 = 1 << 18;
const OE: u32 = 1 << 19;
const NOPUSH: u32 = 1 << 20;

/// M0_TIMING's fields (table 1406).
const COOLDOWN: u32 = 1 << 30;
const PAGEBREAK_256: u32 = 1 << 28;
const SELECT_SETUP: u32 = 1 << 25;
const SELECT_HOLD: u32 = 23;
const MAX_SELECT: u32 = 17;
const MIN_DESELECT: u32 = 12;
const RXDELAY: u32 = 8;

/// The maintenance operations of section 4.4.1.1.
const INVALIDATE_BY_SET_WAY: u32 = 0;
const CLEAN_BY_ADDRESS: u32 = 3;
const INVALIDATE_BY_ADDRESS: u32 = 2;
const PIN: u32 = 7;

/// Where [`program`] has its accesses, and what they gave.
const SCRIPT: u32 = 0x2000_1000;
const RESULTS: u32 = 0x2000_2000;

/// The causes of a load and a store access fault in mcause.
const LOAD_FAULT: u32 = 5;
const STORE_FAULT: u32 = 7;

/// An access by the core.
#[derive(Clone, Copy)]
enum Op {
    Read(u32),
    ReadHalf(u32),
    ReadByte(u32),
    Write(u32, u32),
    WriteByte(u32, u32),
    /// Do nothing for about twice so many cycles.
    Wait(u32),
    /// Read until the value has none of the bits, and give the last.
    Poll(u32, u32),
}

use Op::{Poll, Read, ReadByte, ReadHalf, Wait, Write, WriteByte};

impl Op {
    fn words(self) -> [u32; 3] {
        match self {
            Read(addr) => [1, addr, 0],
            ReadHalf(addr) => [2, addr, 0],
            ReadByte(addr) => [3, addr, 0],
            Write(addr, value) => [4, addr, value],
            WriteByte(addr, value) => [5, addr, value],
            Wait(count) => [6, 0, count],
            Poll(addr, bits) => [7, addr, bits],
        }
    }
}

/// Makes the accesses of [`SCRIPT`] in turn. For each it stores what it read at
/// [`RESULTS`], and the cause of its trap.
fn program() -> &'static [u8] {
    asm!(
        "
        .option norvc
        la t0, trap
        csrw mtvec, t0
        li s0, 0x20001000
        li s1, 0x20002000
    each:
        lw t1, 0(s0)
        lw t2, 4(s0)
        lw t3, 8(s0)
        addi s0, s0, 12
        li a0, 0
        li a1, 0
        beqz t1, end
        la t4, table
        slli t1, t1, 3
        add t4, t4, t1
        jr t4
    table:
        nop
        nop
        lw a0, 0(t2)
        j done
        lhu a0, 0(t2)
        j done
        lbu a0, 0(t2)
        j done
        sw t3, 0(t2)
        j done
        sb t3, 0(t2)
        j done
        j wait
        nop
        lw a0, 0(t2)
        and t5, a0, t3
        bnez t5, .-8
    done:
        sw a0, 0(s1)
        sw a1, 4(s1)
        addi s1, s1, 8
        j each
    wait:
        addi t3, t3, -1
        bnez t3, wait
        j done
    end:
        j .
        .p2align 2
    trap:
        csrr a1, mcause
        csrr t4, mepc
        addi t4, t4, 4
        csrw mepc, t4
        mret
        "
    )
}

/// A flash image in which each byte tells its address.
fn image() -> Vec<u8> {
    (0..0x1_0000u32).map(|address| (address ^ address >> 8 ^ 0x5A) as u8).collect()
}

/// The word that [`image`] has at `offset`, as the core reads it.
fn word(offset: u32) -> u32 {
    let offset = offset as usize;
    u32::from_le_bytes(image()[offset..offset + 4].try_into().unwrap())
}

/// The chip that `config` describes on a board with a flash that holds `image`.
pub(crate) fn board_of(config: Config, image: &[u8]) -> Standalone {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let nets = QSPI.map(|name| sim.net_add(name));
    let [clk, cs, di, r#do, wp, hold] = nets;
    let pins = Pins { cs, clk, di, r#do, wp, hold };
    let u2 = sim.component_add("U2", Some("W25Q16JV"));
    sim.rails_set(u2, rails);
    w25q16jv::add(&mut sim.build(u2), pins, Part::Iq, Timing::MAX_3V0, image);
    let mut chip = Mcu::builder("U1", config);
    for (name, net) in QSPI.into_iter().zip(nets) {
        chip = chip.pad(name, net);
    }
    let id = chip.rails(rails).build(&mut sim).unwrap();
    Standalone { sim, id, rails }
}

/// A chip on a board with a flash that holds `image`, with `elf` in its SRAM
/// and its pins still as after reset.
fn board(image: &[u8], elf: &[u8]) -> Standalone {
    let mut mcu = board_of(config(), image);
    mcu.load(&elf_parse(elf, EM_RISCV).unwrap()).unwrap();
    mcu
}

/// Give the pins of the QSPI bank to the QMI, as the boot ROM does, and
/// invalidate the cache.
fn set_up(mcu: &mut Standalone) {
    let released = 1 << 7 | 1 << 10;
    mcu.write(RESETS + CLR, Word, released).unwrap();
    for pin in 0..6 {
        mcu.write(IO_QSPI + 0x14 + 8 * pin, Word, 0).unwrap();
        // ISO.
        mcu.write(PADS_QSPI + 4 + 4 * pin + CLR, Word, 1 << 8).unwrap();
    }
    invalidate(mcu);
}

fn invalidate(mcu: &mut Standalone) {
    for line in 0..2048 {
        mcu.write(MAINTENANCE + 8 * line + INVALIDATE_BY_SET_WAY, Byte, 0).unwrap();
    }
}

/// The board with [`image`] in its flash, set up, and `ops` for the core to do.
fn with(ops: &[Op]) -> Standalone {
    let mut mcu = board(&image(), program());
    set_up(&mut mcu);
    script(&mut mcu, ops);
    mcu
}

fn script(mcu: &mut Standalone, ops: &[Op]) {
    let words = ops.iter().flat_map(|op| op.words()).chain([0; 3]);
    for (addr, word) in (SCRIPT..).step_by(4).zip(words) {
        mcu.write(addr, Word, word).unwrap();
    }
}

/// What the first `count` accesses of `mcu` gave: what each read, and the cause
/// of its trap.
fn results(mcu: &mut Standalone, count: usize) -> Vec<(u32, u32)> {
    let read = |addr| mcu.read(addr, Word).unwrap();
    let words: Vec<_> = (RESULTS..).step_by(4).take(2 * count).map(read).collect();
    words.chunks(2).map(|pair| (pair[0], pair[1])).collect()
}

/// Have the core do `ops` after the registers have been written as `writes`
/// say. Returns the chip after it, and what each read.
fn run_with(writes: &[(u32, u32)], ops: &[Op]) -> (Standalone, Vec<u32>) {
    let mut mcu = with(ops);
    for &(addr, value) in writes {
        mcu.write(addr, Word, value).unwrap();
    }
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
    let results = results(&mut mcu, ops.len());
    assert!(results.iter().all(|&(_, cause)| cause == 0), "{results:x?}");
    (mcu, results.into_iter().map(|(value, _)| value).collect())
}

fn run(ops: &[Op]) -> (Standalone, Vec<u32>) {
    run_with(&[], ops)
}

/// The changes of `pin` to `level`, in halves of a cycle of the system clock,
/// which runs at the ring oscillator's 11 MHz.
fn halves(mcu: &Standalone, pin: &str, level: Level) -> Vec<u64> {
    let history = mcu.nets().history(mcu.pad(pin).unwrap());
    let changes = history.iter().skip(1).filter(|&&(_, to)| to == level);
    changes.map(|&(time, _)| (time.as_ps() * 22 + 500_000) / 1_000_000).collect()
}

/// The changes of `pin` to `level`, in cycles.
fn cycles(mcu: &Standalone, pin: &str, level: Level) -> Vec<u64> {
    let halves = halves(mcu, pin, level).into_iter();
    halves.map(|half| if half % 2 == 0 { half / 2 } else { panic!("{half} halves") }).collect()
}

fn selects(mcu: &Standalone) -> Vec<u64> {
    cycles(mcu, "QSPI_SS", Level::Low)
}

fn deselects(mcu: &Standalone) -> Vec<u64> {
    cycles(mcu, "QSPI_SS", Level::High)
}

fn rises(mcu: &Standalone) -> Vec<u64> {
    cycles(mcu, "QSPI_SCLK", Level::High)
}

fn falls(mcu: &Standalone) -> Vec<u64> {
    cycles(mcu, "QSPI_SCLK", Level::Low)
}

/// The clocks of a read of `bytes` with the format after reset: 03h, the
/// address and the data, on one line each.
fn serial_clocks(bytes: usize) -> usize {
    8 + 24 + 8 * bytes
}

/// Tables 1407 and 1408: the reset value is "configured to support a basic 03h
/// serial read transfer with no additional configuration".
#[test]
fn a_read_from_the_window_reads_the_flash() {
    let addresses = [CACHED, CACHED + 0x124, UNCACHED + 0x7FFC, UNTRANSLATED + 0x2468];
    let (_, read) = run(&addresses.map(Read));
    assert_eq!(read, addresses.map(|address| word(address & 0xFF_FFFF)));
}

/// Section 12.14.2: "higher byte addresses correspond to higher numerical
/// significance", and "an uncached one-byte read by a processor will fetch
/// exactly one byte" (section 12.14.1).
#[test]
fn an_uncached_read_fetches_as_many_bytes_as_it_has() {
    let image = image();
    for (op, bytes) in [
        (ReadByte(UNCACHED + 0x103), 1),
        (ReadHalf(UNCACHED + 0x102), 2),
        (Read(UNCACHED + 0x100), 4),
    ] {
        let at = 0x104 - bytes;
        let (mcu, read) = run(&[op]);
        let expected =
            image[at..at + bytes].iter().rev().fold(0, |all, &byte| all << 8 | u32::from(byte));
        assert_eq!(read, [expected]);
        assert_eq!(rises(&mcu).len(), serial_clocks(bytes));
    }
}

/// Section 12.14.1: "Cache misses are always issued as 64-bit QSPI transfers."
/// Section 4.4.1: the lines are of 8 bytes, and a hit takes a cycle.
#[test]
fn a_miss_fills_a_line_of_the_cache() {
    let (mcu, read) = run(&[
        Read(CACHED + 0x44),
        Read(CACHED + 0x40),
        ReadHalf(CACHED + 0x46),
        ReadByte(CACHED + 0x41),
    ]);
    let (low, high) = (word(0x40), word(0x44));
    assert_eq!(read, [high, low, high >> 16, low >> 8 & 0xFF]);
    assert_eq!(rises(&mcu).len(), serial_clocks(8));
}

/// The formats of the boot ROM's `varm_generic_flash.c`, and those without a
/// prefix of continuous read. Section 12.14.2 has the phases, and their clocks
/// are those of figures 134 to 138.
#[test]
fn a_read_has_the_phases_that_the_format_has() {
    let format = |prefix: u32, suffix: u32, dummy: u32, address: u32, data: u32| {
        prefix << 12 | suffix << 14 | dummy << 16 | data << 8 | (address * 0b10101) << 2
    };
    for (name, rfmt, rcmd, clocks) in [
        ("03h", format(1, 0, 0, 0, 0), 0x03, 8 + 24 + 32),
        ("0Bh", format(1, 0, 2, 0, 0), 0x0B, 8 + 24 + 8 + 32),
        ("BBh", format(1, 2, 0, 1, 1), 0x00BB, 8 + 12 + 4 + 16),
        ("EBh", format(1, 2, 4, 2, 2), 0x00EB, 8 + 6 + 2 + 4 + 8),
        ("EBh, continuous", format(1, 2, 4, 2, 2), 0xA0EB, 8 + 6 + 2 + 4 + 8),
    ] {
        let writes = [(M0_TIMING, 4), (M0_RFMT, rfmt), (M0_RCMD, rcmd)];
        let (mcu, read) = run_with(&writes, &[Read(UNCACHED + 0x1238)]);
        assert_eq!(read, [word(0x1238)], "{name}");
        // The last pulse is suppressed.
        assert_eq!(rises(&mcu).len(), clocks - 1, "{name}");
    }
    let quad = |prefix| format(prefix, 2, 4, 2, 2);
    let ops = [
        Read(UNCACHED + 0x1238),
        Write(M0_RFMT, quad(0)),
        Read(UNCACHED + 0x4560),
        Read(UNCACHED + 0x10),
    ];
    let writes = [(M0_TIMING, 4), (M0_RFMT, quad(1)), (M0_RCMD, 0xA0EB)];
    let (mcu, read) = run_with(&writes, &ops);
    assert_eq!(read, [word(0x1238), 0, word(0x4560), word(0x10)]);
    assert_eq!(rises(&mcu).len(), 8 + 3 * (6 + 2 + 4 + 8 - 1));
}

/// Table 1406: a transfer goes on from the last one if it "follow[s]
/// sequentially the address of the last transfer" within 64 cycles times
/// COOLDOWN and half a period of the serial clock. If not, the chip select
/// rises.
#[test]
fn a_read_that_follows_goes_on_from_the_last_transfer() {
    let (mcu, read) = run(&[
        Read(UNCACHED + 0x100),
        ReadHalf(UNCACHED + 0x104),
        ReadHalf(UNCACHED + 0x106),
        Read(UNCACHED + 0x108),
        // It does not follow.
        Read(UNCACHED + 0x110),
    ]);
    let halves = [word(0x104) & 0xFFFF, word(0x104) >> 16];
    assert_eq!(read, [word(0x100), halves[0], halves[1], word(0x108), word(0x110)]);
    assert_eq!(selects(&mcu).len(), 2);
    assert_eq!(rises(&mcu).len(), serial_clocks(12) + serial_clocks(4));

    // It comes too late.
    let (mcu, read) = run(&[Read(UNCACHED + 0x100), Wait(100), Read(UNCACHED + 0x104)]);
    assert_eq!(read, [word(0x100), 0, word(0x104)]);
    assert_eq!(selects(&mcu).len(), 2);
}

/// Table 1406: "When a memory transfer finishes, the chip select remains
/// asserted for 64 x COOLDOWN system clock cycles, plus half an SCK clock
/// period (rounded up for odd SCK divisors)." Without COOLDOWN it rises "one
/// half SCK period after the transfer finishes", after a last period without
/// its pulse.
#[test]
fn the_chip_select_stays_low_for_the_cooldown() {
    for (cooldown, clkdiv) in [(1, 4), (2, 6), (3, 5)] {
        let (mut mcu, _) =
            run_with(&[(M0_TIMING, (cooldown * COOLDOWN) | clkdiv)], &[Read(UNCACHED), Wait(200)]);
        mcu.advance_to(mcu.now() + Time::from_us(1)).unwrap();
        let end = falls(&mcu).pop().unwrap();
        assert_eq!(deselects(&mcu), [end + u64::from(64 * cooldown + clkdiv.div_ceil(2))]);
    }
    let (mcu, _) = run_with(&[(M0_TIMING, 8)], &[Read(UNCACHED), Wait(200)]);
    assert_eq!(rises(&mcu).len(), serial_clocks(4) - 1);
    let end = falls(&mcu).pop().unwrap() + 8;
    assert_eq!(deselects(&mcu), [end + 4]);
}

/// Table 1406, PAGEBREAK: "The next access will always begin a new read/write
/// SPI burst, even if the address of the next access follows in sequence with
/// the last access before the page boundary."
#[test]
fn a_page_break_ends_a_transfer() {
    for (field, page) in [(1, 256), (2, 1024), (3, 4096)] {
        let ops = [Read(UNCACHED + page - 4), Read(UNCACHED + page)];
        let timing = COOLDOWN | (field * PAGEBREAK_256) | 4;
        let (mcu, read) = run_with(&[(M0_TIMING, timing)], &ops);
        assert_eq!(read, [word(page - 4), word(page)]);
        assert_eq!(selects(&mcu).len(), 2, "{page}");
        // The last pulse before the boundary is suppressed.
        assert_eq!(rises(&mcu).len(), 2 * serial_clocks(4) - 1);
        let (mcu, _) = run_with(&[(M0_TIMING, COOLDOWN | 4)], &ops);
        assert_eq!(selects(&mcu).len(), 1, "{page}");
    }
}

/// Table 1406, MAX_SELECT: "a maximum assertion duration for this window's chip
/// select, in units of 64 system clock cycles". "If a memory access is in
/// progress at the time MAX_SELECT is reached, the QMI will wait for the access
/// to complete".
#[test]
fn the_chip_select_is_low_for_no_longer_than_max_select() {
    let timing = (3 * COOLDOWN) | 5 << MAX_SELECT | 4;
    let (mcu, _) = run_with(&[(M0_TIMING, timing)], &[Read(UNCACHED), Wait(200)]);
    assert_eq!(deselects(&mcu)[0] - selects(&mcu)[0], 5 * 64);
    // The first transfer takes 256 cycles.
    let timing = (3 * COOLDOWN) | 3 << MAX_SELECT | 4;
    let ops = [Read(UNCACHED), Read(UNCACHED + 4)];
    let (mcu, _) = run_with(&[(M0_TIMING, timing)], &ops);
    assert_eq!(selects(&mcu).len(), 2);
    assert_eq!(deselects(&mcu)[0] - selects(&mcu)[0], 256 + 2);
}

/// Table 1406, CLKDIV: "Defines the SCK clock period in units of 1 system clock
/// cycle." Section 12.14.3.2: "QMI asserts chip select one half SCK period
/// before the first rising edge of SCK", and with SELECT_SETUP a cycle earlier.
///
/// With an odd divisor, the model has the rising edge half a cycle late, as it
/// drives the pins at whole cycles.
#[test]
fn the_serial_clock_has_the_period_of_its_divisor() {
    for (clkdiv, period) in [(2, 2), (3, 3), (4, 4), (12, 12), (255, 255), (0, 256)] {
        for setup in [0, 1] {
            let timing = (setup * SELECT_SETUP) | clkdiv;
            let (mcu, read) = run_with(&[(M0_TIMING, timing)], &[Read(UNCACHED + 0x20)]);
            assert_eq!(read, [word(0x20)], "{clkdiv}");
            let (rises, falls) = (rises(&mcu), falls(&mcu));
            let start = selects(&mcu)[0] + u64::from(setup);
            for (clock, (rise, fall)) in (0..).zip(rises.into_iter().zip(falls)) {
                assert_eq!(rise, start + period * clock + u64::div_ceil(period, 2), "{clkdiv}");
                assert_eq!(fall, start + period * (clock + 1), "{clkdiv}");
            }
        }
    }
}

/// Table 1406, SELECT_HOLD: "The default hold time is one system clock cycle",
/// after "the last falling edge of SCK", or "two cycles after the last RX data
/// sample" if that is later. The field adds up to three.
#[test]
fn the_chip_select_is_held_after_the_transfer() {
    // The read at 0x100 ends the transfer. With a divisor of 2 and an RXDELAY
    // of 2 the last sample is at the last falling edge.
    for (hold, timing, expected) in
        [(0, 4 << 8 | 12, 1), (3, 4 << 8 | 12, 4), (0, 2 << 8 | 2, 3), (2, 2 << 8 | 2, 5)]
    {
        let timing = COOLDOWN | hold << SELECT_HOLD | timing;
        let ops = [ReadByte(UNCACHED), Read(UNCACHED + 0x100)];
        let (mcu, _) = run_with(&[(M0_TIMING, timing)], &ops);
        let first = falls(&mcu)[serial_clocks(1) - 1];
        // The core comes with the next read a few cycles later.
        let held = deselects(&mcu)[0] - first;
        assert!(held >= expected, "{held} for {expected}");
    }
}

/// Table 1406: the chip select "remains deasserted for half an SCK cycle
/// (rounded up to an integer number of system clock cycles), plus MIN_DESELECT
/// additional system clock cycles".
#[test]
fn the_chip_select_stays_high_for_the_minimum() {
    for (deselect, clkdiv) in [(0, 40), (31, 40), (31, 5)] {
        let timing = COOLDOWN | deselect << MIN_DESELECT | clkdiv;
        let ops = [Read(UNCACHED), Read(UNCACHED + 0x100)];
        let (mcu, _) = run_with(&[(M0_TIMING, timing)], &ops);
        let high = selects(&mcu)[1] - deselects(&mcu)[0];
        assert_eq!(high, u64::from(deselect + clkdiv.div_ceil(2)));
    }
}

/// Table 1406, RXDELAY: "Delay the read data sample timing, in units of one
/// half of a system clock cycle", from "the rising edge of SCK".
///
/// Without a flash, the board has SD1 rise just before the sample or just after
/// it.
#[test]
fn the_data_is_sampled_rxdelay_half_cycles_after_the_rising_edge() {
    let started = |timing: u32| {
        let mut mcu = with(&[ReadByte(UNCACHED)]);
        mcu.write(M0_TIMING, Word, timing).unwrap();
        mcu
    };
    for (clkdiv, delay) in [(6, 0), (6, 1), (6, 4), (6, 6), (5, 0), (5, 1), (2, 1), (2, 2)] {
        let timing = delay << RXDELAY | clkdiv;
        let mut first = started(timing);
        assert_eq!(first.run(100_000), Ok(Stop::Halted));
        // Where the first bit of the data is sampled, in halves of a cycle.
        let start = 2 * u64::from(clkdiv) * 32 + 2 * selects(&first)[0];
        let sample = start + u64::from(clkdiv + delay);
        let sample = sample * 1_000_000 / 22;
        // What it gives if the line rises at `rise`.
        let bit = |rise: u64| {
            let mut mcu = no_flash(timing);
            let host = host_add(&mut mcu, "QSPI_SD1");
            mcu.driver_schedule(host, Drive::Low, Time::ZERO);
            mcu.driver_schedule(host, Drive::High, Time::from_ps(rise));
            assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
            results(&mut mcu, 1)[0].0 >> 7
        };
        assert_eq!((bit(sample - 100), bit(sample + 100)), (1, 0), "{clkdiv}, {delay}");
    }
}

/// The chip without a flash, that reads a byte with `timing`.
fn no_flash(timing: u32) -> Standalone {
    let mut mcu = crate::rp2350::with(program());
    set_up(&mut mcu);
    script(&mut mcu, &[ReadByte(UNCACHED)]);
    mcu.write(M0_TIMING, Word, timing).unwrap();
    mcu
}

/// Table 1416: "BASE is added to bits 23:12", and "Offsets greater than SIZE
/// return a bus error, and do not cause a QSPI access". Section 12.14.4: "A
/// SIZE of 0 means that no address within this virtual address pane is
/// accessible."
#[test]
fn an_address_is_translated_by_its_pane() {
    let writes = [
        // 4 MB on, the pane of ATRANS1 has the flash from 0x3000 on, 8 kB of
        // it.
        (ATRANS0 + 4, 2 << 16 | 3),
        (ATRANS0 + 8, 0),
        // It wraps after 16 MB.
        (ATRANS0 + 12, 0x400 << 16 | 0xFFF),
    ];
    let mut mcu = with(&[
        Read(CACHED + 0x40_0010),
        Read(UNCACHED + 0x40_1FFC),
        Read(UNCACHED + 0x40_2000),
        Read(CACHED + 0x80_0000),
        Read(UNCACHED + 0xC0_1100),
        Read(CACHED + 0x10),
        // The untranslated window has none of it.
        Read(UNTRANSLATED + 0x2000),
        Write(CACHED + 0x80_0000, 0),
    ]);
    for (addr, value) in writes {
        mcu.write(addr, Word, value).unwrap();
    }
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    let expected = [
        (word(0x3010), 0),
        (word(0x4FFC), 0),
        (0, LOAD_FAULT),
        (0, LOAD_FAULT),
        (word(0x100), 0),
        (word(0x10), 0),
        (word(0x2000), 0),
        (0, STORE_FAULT),
    ];
    assert_eq!(results(&mut mcu, 8), expected);
    assert_eq!(selects(&mcu).len(), 5);
}

/// Section 4.4.1: the cache is "two-way set-associative", with "8 kB" to each
/// way. "Cache eviction policy is random", so which of two lines a third evicts
/// is the model's choice.
#[test]
fn two_lines_8_kb_apart_fit_in_the_cache_and_a_third_evicts_one() {
    let [first, second, third] = [CACHED + 0x40, CACHED + 0x2040, CACHED + 0x4040];
    let transfers = |addresses: &[u32]| {
        let ops: Vec<_> = addresses.iter().map(|&address| Read(address)).collect();
        let (mcu, read) = run(&ops);
        let expected: Vec<_> = addresses.iter().map(|address| word(address & 0xFFFF)).collect();
        assert_eq!(read, expected);
        selects(&mcu).len()
    };
    assert_eq!(transfers(&[first, second, first, second]), 2);
    assert_eq!(transfers(&[first, second, third, third]), 3);
    let evicted = [first, second].map(|then| transfers(&[first, second, third, then]) - 3);
    assert_eq!(evicted.iter().sum::<usize>(), 1);
}

/// Section 4.4.1: at 0x14 the access is uncached, and "Accesses to the uncached
/// (addr\[26\] == 1) window will never query the cache" (table 450). With the
/// cache disabled no access does.
#[test]
fn an_uncached_read_leaves_the_cache_alone() {
    let count = |writes: &[(u32, u32)], ops: &[Op]| selects(&run_with(writes, ops).0).len();
    let cached = Read(CACHED + 0x40);
    assert_eq!(count(&[], &[cached, Read(UNCACHED + 0x40), cached]), 2);
    assert_eq!(count(&[], &[Read(UNCACHED + 0x40), cached, cached]), 2);
    assert_eq!(count(&[(XIP_CTRL + CLR, 3)], &[cached, cached]), 2);
    // Table 450, POWER_DOWN: "Writing 1 to this bit forces CTRL_EN_SECURE and
    // CTRL_EN_NONSECURE to 0".
    let power = [cached, Write(XIP_CTRL + SET, 1 << 3), cached, Read(XIP_CTRL)];
    let (mcu, read) = run(&power);
    assert_eq!((read[3], selects(&mcu).len()), (0x88, 2));
    // "They retain state".
    let power = [
        cached,
        Write(XIP_CTRL + SET, 1 << 3),
        Write(XIP_CTRL + CLR, 1 << 3),
        Write(XIP_CTRL + SET, 3),
        cached,
    ];
    assert_eq!(count(&[], &power), 1);
}

/// Table 450: with NO_UNCACHED_SEC and NO_UNTRANSLATED_SEC, "Secure accesses
/// to" the window "will generate a bus error".
#[test]
fn xip_ctrl_can_refuse_the_uncached_windows() {
    let reads = [Read(CACHED), Read(UNCACHED), Read(UNTRANSLATED), Write(UNCACHED, 0)];
    for (bits, expected) in [(0x30, [0, LOAD_FAULT, 0, STORE_FAULT]), (0x40, [0, 0, LOAD_FAULT, 0])]
    {
        let mut mcu = with(&reads);
        mcu.write(XIP_CTRL + SET, Word, bits).unwrap();
        assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
        let causes: Vec<_> = results(&mut mcu, 4).into_iter().map(|(_, cause)| cause).collect();
        assert_eq!(causes, expected);
    }
}

/// Table 450: "the read-only behaviour is implemented by downgrading writes to
/// reads, so writes will still cause allocation of an address, but have no
/// other effect."
#[test]
fn a_write_to_the_flash_only_fills_the_cache() {
    let (mcu, read) = run(&[
        Write(CACHED + 0x40, 0x1234_5678),
        Read(CACHED + 0x44),
        Write(CACHED + 0x40, 0x1234_5678),
        Read(CACHED + 0x40),
        Write(UNCACHED + 0x40, 0x1234_5678),
        Read(UNCACHED + 0x40),
    ]);
    assert_eq!(read, [0, word(0x44), 0, word(0x40), 0, word(0x40)]);
    assert_eq!(selects(&mcu).len(), 3);
}

/// Section 4.4.1.2: "Initially, the state of all cache lines is undefined."
/// Section 4.4.1.3: it does "not change on reset".
#[test]
fn the_cache_has_to_be_invalidated_once() {
    let what = "the XIP cache before its lines have been invalidated";
    let mut mcu = board(&image(), program());
    script(&mut mcu, &[Read(CACHED)]);
    assert_eq!(unmodelled(mcu.run(100_000)), ("QMI".into(), what));
    // One way of the set alone is not enough.
    let mut mcu = board(&image(), program());
    mcu.write(MAINTENANCE, Byte, 0).unwrap();
    script(&mut mcu, &[Read(CACHED)]);
    assert_eq!(unmodelled(mcu.run(100_000)), ("QMI".into(), what));

    let (mut mcu, _) = run(&[Read(CACHED + 0x40)]);
    mcu.reset(Reset::External).unwrap();
    script(&mut mcu, &[Read(CACHED + 0x40)]);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!(results(&mut mcu, 1), [(word(0x40), 0)]);
    assert_eq!(selects(&mcu).len(), 1);
}

/// Section 4.4.1.1: "Invalidate" has "the next access to the same address"
/// "miss the cache", for the line of a set and way or for that of an address.
/// "Clean" leaves a line that is not dirty.
#[test]
fn a_line_can_be_invalidated() {
    let transfers = |operation: u32| {
        let read = Read(CACHED + 0x40);
        let (mcu, _) = run(&[read, Write(MAINTENANCE + operation - operation % 4, 0), read]);
        let aligned = selects(&mcu).len();
        let (mcu, _) = run(&[read, WriteByte(MAINTENANCE + operation, 0), read]);
        (aligned, selects(&mcu).len())
    };
    // The first line goes into way 0, as both are invalid.
    assert_eq!(transfers(0x40 + INVALIDATE_BY_SET_WAY), (2, 2));
    assert_eq!(transfers(0x2040 + INVALIDATE_BY_SET_WAY), (1, 1));
    assert_eq!(transfers(0x48 + INVALIDATE_BY_SET_WAY), (1, 1));
    assert_eq!(transfers(0x40 + INVALIDATE_BY_ADDRESS).1, 2);
    assert_eq!(transfers(0x2040 + INVALIDATE_BY_ADDRESS).1, 1);
    assert_eq!(transfers(0x40 + CLEAN_BY_ADDRESS).1, 1);
    assert_eq!(transfers(0x41).1, 1);
}

/// Section 4.4.1.3: "you can pin cache lines outside of the QMI address range
/// (e.g. at the top of the XIP space)", which then hold what is written: "Pin
/// the entire cache at some address range to use the entire cache as SRAM".
#[test]
fn pinned_lines_are_a_ram() {
    let ram = CACHED + 0x3FF_C000;
    let mut mcu = with(&[
        Write(ram, 0x1122_3344),
        WriteByte(ram + 5, 0xAB),
        Write(ram + 0x3FF8, 0x5566_7788),
        Read(ram),
        Read(ram + 4),
        Read(ram + 0x3FF8),
        // It finds no line that it could have.
        Read(CACHED + 0x40),
        Read(CACHED + 0x40),
    ]);
    for line in 0..2048 {
        mcu.write(MAINTENANCE + 0x3FF_C000 + 8 * line + PIN, Byte, 0).unwrap();
    }
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    let read: Vec<_> = results(&mut mcu, 8).into_iter().map(|(value, _)| value).collect();
    let flash = word(0x40);
    assert_eq!(read[3..], [0x1122_3344, 0xAB00, 0x5566_7788, flash, flash]);
    // "the access is demoted to an uncached access".
    assert_eq!(rises(&mcu).len(), 2 * serial_clocks(4));
    // "exit only by an invalidate maintenance operation".
    mcu.write(MAINTENANCE + 0x3FF_C000, Byte, 0).unwrap();
    let what = "the upper half of the external memory's space, where only the cache is";
    script(&mut mcu, &[Read(ram)]);
    mcu.reset(Reset::External).unwrap();
    assert_eq!(unmodelled(mcu.run(100_000)), ("QMI".into(), what));
}

/// Section 4.4.1.3: pinning a line invalidates its address first, and "does not
/// perform any copying of data".
#[test]
fn a_line_that_is_pinned_to_the_flash_keeps_its_data() {
    let (mcu, read) = run(&[
        Read(CACHED + 0x2040),
        // Way 0 has it, and way 1 is pinned.
        WriteByte(MAINTENANCE + 0x2040 + PIN, 0),
        Read(CACHED + 0x2040),
        // The other way is free.
        Read(CACHED + 0x40),
        Read(CACHED + 0x40),
    ]);
    assert_eq!(read, [word(0x2040), 0, 0, word(0x40), word(0x40)]);
    assert_eq!(selects(&mcu).len(), 2);
}

/// Section 12.14.5: "For each push to DIRECT_TX, QMI will issue 8 or 16 bits",
/// and "the same number of bits are simultaneously sampled and returned in
/// DIRECT_RX". W25Q16JV datasheet, revision H, page 19: 9Fh gives EFh, 40h,
/// 15h.
#[test]
fn the_direct_mode_exchanges_bytes_with_the_flash() {
    let csr = CLKDIV_6 | EN | ASSERT_CS0N;
    let (mcu, read) = run(&[
        // It starts once the direct mode is enabled.
        Write(DIRECT_TX, NOPUSH | 0x9F),
        Read(DIRECT_CSR),
        Write(DIRECT_CSR, csr),
        Write(DIRECT_TX, 0),
        Write(DIRECT_TX, DWIDTH),
        Poll(DIRECT_CSR, BUSY),
        Read(DIRECT_RX),
        Read(DIRECT_RX),
        Read(DIRECT_CSR),
        Write(DIRECT_CSR, CLKDIV_6),
    ]);
    assert_eq!(read[1], CLKDIV_6 | RXEMPTY | 1 << 12);
    assert_eq!(read[5], csr | TXEMPTY | 2 << 18);
    // "The least-significant byte is the first one received."
    assert_eq!(read[6..9], [0xEF, 0x1540, csr | TXEMPTY | RXEMPTY]);
    assert_eq!((selects(&mcu).len(), deselects(&mcu).len()), (1, 1));
    assert_eq!(rises(&mcu).len(), 32);
}

/// Table 1404: "For 16-bit data, the least-significant byte is transmitted
/// first." At quad width all four lines carry the data, and OE enables them.
#[test]
fn a_record_has_its_width() {
    // 0Bh, the address 0x000120, eight clocks, and four bytes. Then the same
    // with 6Bh, which has its data on four lines.
    let address = NOPUSH | DWIDTH | 0x2001;
    // For that the dummy clocks have to leave the lines to the flash.
    let quad_dummy = NOPUSH | DWIDTH | QUAD;
    for (command, dummy, data, clocks) in
        [(0x0B, [NOPUSH; 1].as_slice(), 0, 40 + 32), (0x6B, &[quad_dummy; 2], QUAD, 40 + 8)]
    {
        let mut ops = vec![
            Write(DIRECT_CSR, CLKDIV_6 | EN | ASSERT_CS0N),
            Write(DIRECT_TX, NOPUSH | DWIDTH | command),
            Write(DIRECT_TX, address),
        ];
        ops.extend(dummy.iter().map(|&dummy| Write(DIRECT_TX, dummy)));
        ops.extend([
            Poll(DIRECT_CSR, BUSY),
            Write(DIRECT_TX, data | DWIDTH),
            Write(DIRECT_TX, data | DWIDTH),
            Poll(DIRECT_CSR, BUSY),
            Read(DIRECT_RX),
            Read(DIRECT_RX),
        ]);
        let (mcu, read) = run(&ops);
        let [low, high] = read[read.len() - 2..] else { unreachable!() };
        assert_eq!(low | high << 16, word(0x120), "{command:#x}");
        assert_eq!(rises(&mcu).len(), clocks);
    }
    // EBh sends its address and its mode bits on four lines.
    let quad = NOPUSH | DWIDTH | OE | QUAD;
    let (_, read) = run(&[
        Write(DIRECT_CSR, CLKDIV_6 | EN | ASSERT_CS0N),
        Write(DIRECT_TX, NOPUSH | 0xEB),
        Write(DIRECT_TX, quad | 0x0100),
        Write(DIRECT_TX, quad | 0xF020),
        Write(DIRECT_TX, NOPUSH | DWIDTH | QUAD),
        Poll(DIRECT_CSR, BUSY),
        Write(DIRECT_TX, DWIDTH | QUAD),
        Poll(DIRECT_CSR, BUSY),
        Read(DIRECT_RX),
    ]);
    assert_eq!(read[8], word(0x120) & 0xFFFF);
}

/// Section 12.14.5: "QMI will never push to a full RX FIFO, or drop data as a
/// result of the FIFO being full – instead, the interface is paused until the
/// system pops DIRECT_RX". Table 1403: with DIRECT_TX full, "that data will be
/// ignored".
#[test]
fn the_direct_mode_waits_for_room() {
    // 03h, an address of 0, and data for as long as there are clocks.
    let push = Write(DIRECT_TX, DWIDTH);
    let mut ops = vec![Write(DIRECT_TX, DWIDTH | 0x03), push, push, push];
    ops.push(Read(DIRECT_CSR));
    // It is ignored.
    ops.push(Write(DIRECT_TX, 0xFF));
    ops.push(Write(DIRECT_CSR, CLKDIV_6 | EN | ASSERT_CS0N));
    ops.extend([Wait(600), push, Wait(200), Read(DIRECT_CSR)]);
    ops.extend([Read(DIRECT_RX), Poll(DIRECT_CSR, BUSY)]);
    ops.extend([Read(DIRECT_RX); 4]);
    let (mcu, read) = run(&ops);
    assert_eq!(read[4], CLKDIV_6 | RXEMPTY | TXFULL | 4 << 12);
    let stalled = CLKDIV_6 | EN | ASSERT_CS0N | BUSY | RXFULL | 4 << 18 | 1 << 12;
    assert_eq!(read[10], stalled);
    let [low, high, next] = read[14..] else { unreachable!() };
    assert_eq!((low | high << 16, next), (word(0), word(4) & 0xFFFF));
    assert_eq!(rises(&mcu).len(), 80);
}

/// Section 12.14.5: "The BUSY flag stays high for half an SCK period after the
/// transfer finishes", and AUTO_CS0N has the chip select low for as long. "The
/// first output data launches simultaneously with the assertion of the chip
/// select", half a period before the first rising edge (section 12.14.3).
#[test]
fn the_chip_select_can_follow_busy() {
    let (mcu, _) = run(&[
        Write(DIRECT_CSR, 12 << 22 | EN | AUTO_CS0N),
        Write(DIRECT_TX, 0xAB),
        Poll(DIRECT_CSR, BUSY),
        Wait(50),
    ]);
    let (rises, falls) = (rises(&mcu), falls(&mcu));
    assert_eq!((selects(&mcu), deselects(&mcu)), (vec![rises[0] - 6], vec![falls[7] + 6]));
}

/// Table 1403: ASSERT_CS0N "applies even when DIRECT_CSR_EN is 0."
#[test]
fn the_chip_select_can_be_asserted_without_the_direct_mode() {
    let (mcu, _) = run(&[
        Write(DIRECT_CSR, CLKDIV_6 | ASSERT_CS0N),
        Wait(10),
        Write(DIRECT_CSR, CLKDIV_6),
        Wait(10),
    ]);
    assert_eq!((selects(&mcu).len(), deselects(&mcu).len()), (1, 1));
}

/// Table 1403: "Memory-mapped accesses will generate bus errors when direct
/// serial mode is enabled." The cache still answers, as "XIP accesses first
/// query the cache" (figure 16). A transfer that was under way ends first, and
/// has BUSY set until then.
#[test]
fn the_window_is_a_bus_error_in_direct_mode() {
    let mut mcu = with(&[
        Read(CACHED + 0x40),
        Write(DIRECT_CSR, CLKDIV_6 | EN),
        Read(DIRECT_CSR),
        Poll(DIRECT_CSR, BUSY),
        Read(CACHED + 0x40),
        Read(CACHED + 0x48),
        Read(UNCACHED + 0x40),
        Write(DIRECT_CSR, CLKDIV_6),
        Read(CACHED + 0x48),
    ]);
    // With a hold that takes a while.
    mcu.write(M0_TIMING, Word, COOLDOWN | 3 << SELECT_HOLD | 4).unwrap();
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    let results = results(&mut mcu, 9);
    let flags = TXEMPTY | RXEMPTY | CLKDIV_6 | EN;
    assert_eq!((results[3], results[4]), ((flags, 0), (word(0x40), 0)));
    assert_eq!(results[5..7], [(0, LOAD_FAULT); 2]);
    assert_eq!(results[8], (word(0x48), 0));
}

/// Table 1403, RXEMPTY: "If the processor attempts to read more data, the FIFO
/// state is not affected, but the value returned to the processor is
/// undefined."
#[test]
fn a_read_of_the_empty_fifo_is_a_finding() {
    let mut mcu = with(&[Read(DIRECT_RX)]);
    match fault(mcu.run(10_000)) {
        ComponentFault::Finding { kind: FindingKind::UndefinedRegister, .. } => {}
        other => panic!("{other:?}"),
    }
}

/// Section 4.4: "This enables you to execute code as-is from the external
/// memory".
#[test]
fn the_core_runs_code_from_the_flash() {
    let elf = microsim_asm::riscv_asm!(
        base = "0x10000100",
        "
        li a0, 0
        li a1, 10
    1:  add a0, a0, a1
        addi a1, a1, -1
        bnez a1, 1b
        j .
        "
    );
    let code = elf_parse(elf, EM_RISCV).unwrap().remove(0).data;
    let mut image = vec![0xFF; 0x100];
    image.extend(code);
    let mut mcu = board(&image, asm!("li a0, 0x10000100\njr a0"));
    set_up(&mut mcu);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.x(10), 55);
    // In direct mode the fetch is a bus error, which the core takes as an
    // instruction access fault, here at the default trap vector in the ROM.
    let mut mcu = board(
        &image,
        asm!(
            "la a0, trap\ncsrw mtvec, a0\nli a0, 0x10000100\njr a0\n.p2align 2\ntrap: csrr a1, mcause\nj ."
        ),
    );
    set_up(&mut mcu);
    mcu.write(DIRECT_CSR, Word, CLKDIV_6 | EN).unwrap();
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.x(11), 1);
}

/// Table 450: "Non-secure accesses to the cache maintenance address window"
/// "will generate a bus error" after reset, and so do those "to the uncached,
/// untranslated window". U-mode's accesses are Non-secure (section 10.6).
#[test]
fn u_mode_does_not_reach_the_maintenance_and_the_untranslated_window() {
    let mut mcu = board(
        &image(),
        asm!(
            "
            .option norvc
            la t0, trap
            csrw mtvec, t0
            # Let U-mode reach everything: PMP entry 0 is NAPOT for all.
            li t0, -1
            csrw pmpaddr0, t0
            li t0, 0x1F
            csrw pmpcfg0, t0
            li t0, 0x1800
            csrc mstatus, t0
            la t0, user
            csrw mepc, t0
            li a1, 0x14000040
            li a2, 0x18000040
            li a3, 0x1C000040
            mret
        user:
            lw s0, 0(a1)
            sw zero, 0(a2)
            lw s1, 0(a3)
            jr a3
        trap:
            slli a0, a0, 4
            csrr t0, mcause
            or a0, a0, t0
            csrr t1, mepc
            addi t1, t1, 4
            csrw mepc, t1
            li t2, 1
            beq t0, t2, .
            mret
            "
        ),
    );
    set_up(&mut mcu);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.x(8), mcu.cpu.x(10)), (word(0x40), 0x751));
}

#[test]
fn what_the_qmi_has_no_model_of_stops_the_run() {
    let mut mcu = with(&[]);
    for (addr, value, what) in [
        (DIRECT_CSR, 1 << 3, "the QMI's second chip select"),
        (DIRECT_CSR, 1 << 7, "the QMI's second chip select"),
        (DIRECT_CSR, 1 << 22, "a serial clock as fast as the system clock"),
        (
            DIRECT_CSR,
            3 << 30 | 2 << 22,
            "an RXDELAY of more than half a period of the serial clock",
        ),
        (DIRECT_TX, 3 << 16, "an IWIDTH of 3, which is none"),
        (M0_TIMING, 1, "a serial clock as fast as the system clock"),
        (M0_TIMING, 7 << 8 | 6, "an RXDELAY of more than half a period of the serial clock"),
        (M0_RFMT, 1 << 28, "double transfer rate"),
        (M0_RFMT, 1 << 14, "a suffix of 4 or 12 bits"),
        (M0_RFMT, 3 << 8, "a transfer width of 3, which is none"),
    ] {
        assert_eq!(unmodelled(mcu.write(addr, Word, value)), ("QMI".into(), what));
    }
    for (value, what) in [
        (1 << 10, "writes to the external memory (WRITABLE_M0 and M1)"),
        (1 << 11, "writes to the external memory (WRITABLE_M0 and M1)"),
        (1 << 9, "a way of the cache for each security (SPLIT_WAYS)"),
        (1 << 8, "a setting of XIP_CTRL for Non-secure accesses alone"),
        (1 << 5, "a setting of XIP_CTRL for Non-secure accesses alone"),
    ] {
        assert_eq!(unmodelled(mcu.write(XIP_CTRL + SET, Word, value)), ("XIP_CTRL".into(), what));
    }
    for bits in [1, 2, 1 << 7] {
        let what = "a setting of XIP_CTRL for Non-secure accesses alone";
        assert_eq!(unmodelled(mcu.write(XIP_CTRL + CLR, Word, bits)), ("XIP_CTRL".into(), what));
    }
    let counter = PeripheralFault::NoModel { register: Some("CTR_HIT".into()), offset: 0x0C };
    assert_eq!(in_peripheral(mcu.read(XIP_CTRL + 0x0C, Word)), ("XIP_CTRL".into(), counter));
    for (op, what) in [
        (Read(CACHED + 0x100_0000), "the QMI's second chip select"),
        (Read(MAINTENANCE), "a read of the cache maintenance window"),
        (WriteByte(MAINTENANCE + 5, 0), "a cache maintenance operation of 4, 5 or 6"),
    ] {
        let mut mcu = with(&[op]);
        assert_eq!(unmodelled(mcu.run(10_000)), ("QMI".into(), what));
    }
    let mut mcu = with(&[]);
    mcu.write(XIP_CTRL + SET, Word, 1 << 3).unwrap();
    let what = "cache maintenance while the cache is powered down";
    assert_eq!(unmodelled(mcu.write(MAINTENANCE, Byte, 0)), ("QMI".into(), what));
}

/// Tables 1403 and 1406 to 1423: the bits that are not reserved hold what is
/// written.
#[test]
fn the_registers_hold_what_is_written() {
    let mut mcu = with(&[]);
    for (window, base) in [(0, M0_TIMING), (1, M0_TIMING + 0x14)] {
        for (register, value) in
            [(0, 0xF3FF_F7FF), (1, 0x0007_92AA), (2, 0xFFFF), (3, 0x0007_92AA), (4, 0xFFFF)]
        {
            let addr = base + 4 * register;
            mcu.write(addr, Word, value | !0xF3FF_F7FF & 0x0C00_0800).unwrap();
            assert_eq!(mcu.read(addr, Word), Ok(value), "{window}, {register}");
        }
    }
    for pane in 0..8 {
        mcu.write(ATRANS0 + 4 * pane, Word, !0).unwrap();
        assert_eq!(mcu.read(ATRANS0 + 4 * pane, Word), Ok(0x07FF_0FFF));
    }
    mcu.write(DIRECT_CSR, Word, 3 << 30 | 0xFF << 22 | AUTO_CS0N).unwrap();
    let held = 3 << 30 | 0xFF << 22 | AUTO_CS0N | TXEMPTY | RXEMPTY;
    assert_eq!(mcu.read(DIRECT_CSR, Word), Ok(held));
    mcu.reset(Reset::External).unwrap();
    assert_eq!(mcu.read(DIRECT_CSR, Word), Ok(CLKDIV_6 | TXEMPTY | RXEMPTY));
    assert_eq!(mcu.read(M0_TIMING, Word), Ok(0x4000_0004));
    assert_eq!(mcu.read(ATRANS0 + 12, Word), Ok(0x0400_0C00));
    assert_eq!(mcu.read(0x400D_0000 + 0x0C, Half), Ok(4));
}
