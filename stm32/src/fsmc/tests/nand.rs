//! Tests of the NAND flash controller: RM0456 rev 7 section 27.7.

use microsim_parts::memory::w29n01hv::{self, Flash, PAGE};

use super::super::nand::*;
use super::*;
use crate::rcc::u5::pll_tests::to_160_mhz;

/// The sections of the common memory space, and where the attribute one is.
const DATA_SECTION: u32 = NAND_WINDOW;
const COMMAND: u32 = NAND_WINDOW + 0x1_0000;
const ADDRESSES: u32 = NAND_WINDOW + 0x2_0000;
const TO_ATTRIBUTE: u32 = 0x0800_0000;

/// Eight bits, enabled.
const ON: u32 = PTYP | PBKEN;

/// FMC_PMEM or FMC_PATT.
const fn phases(set: u32, wait: u32, hold: u32, high_z: u32) -> u32 {
    set | wait << 8 | hold << 16 | high_z << 24
}

/// Those of the figures of DS13086 rev 10, section 5.3.33.
const TIMES: u32 = phases(1, 3, 2, 1);

fn with_nand(pcr: u32, pmem: u32, patt: u32) -> Bench {
    let mut b = bench();
    nand_start(&mut b, pcr, pmem, patt);
    b
}

fn nand_start(b: &mut Bench, pcr: u32, pmem: u32, patt: u32) {
    b.poke(FMC + reg::PCR, pcr).poke(FMC + reg::PMEM, pmem).poke(FMC + reg::PATT, patt);
    b.or(FMC + reg::BCR1, FMCEN);
}

/// The times at which a pad fell and rose after `from`.
fn edges(b: &Bench, pad: &str, from: Time) -> Vec<(u64, Level)> {
    let history = b.mcu.nets().history(b.net(pad)).iter();
    let after = history.filter(|&&(time, _)| time > from);
    let first = b.start(1, from);
    after.map(|&(time, level)| ((time - first).as_ps() / CYCLE.as_ps(), level)).collect()
}

/// Figure 139: MEMSET + 1 cycles, MEMWAIT + 1, and MEMHOLD. The data come
/// MEMHIZ + 1 after the beginning. Table 216 has ALE and CLE.
#[test]
fn a_write_has_the_phases_of_figure_139() {
    let mut b = with_nand(ON, TIMES, SPACE_RESET);
    let from = b.now();
    b.run(&[Write(Size::Byte, COMMAND, 0x5A)]);
    let start = b.start(1, from);
    assert_eq!(b.wave(NCE, start, 9), "000000001");
    assert_eq!(b.wave(NWE, start, 9), "110000111");
    assert_eq!(b.wave(NOE, start, 9), "111111111");
    assert_eq!(b.bus(&DATA[..8], start, 9), "z z 5a 5a 5a 5a 5a 5a z");
    assert_eq!(b.wave(CLE, start, 9), "111111111");
    assert_eq!(b.wave(ALE, start, 9), "000000000");
    let from = b.now();
    b.run(&[Write(Size::Byte, ADDRESSES, 0x5A)]);
    let start = b.start(1, from);
    assert_eq!((b.wave(CLE, start, 1), b.wave(ALE, start, 1)), ("0".into(), "1".into()));
}

/// Figure 139, whose note 2 has a hold phase of MEMHOLD + 2 for a read.
#[test]
fn a_read_has_the_phases_of_figure_139() {
    let mut b = with_nand(ON, TIMES, SPACE_RESET);
    b.answer = Some(0xA5);
    let from = b.now();
    assert_eq!(b.run(&[Read(Size::Byte, DATA_SECTION)]), [0xA5]);
    let start = b.start(1, from);
    assert_eq!(b.wave(NCE, start, 11), "00000000001");
    assert_eq!(b.wave(NOE, start, 11), "11000011111");
    assert_eq!(b.wave(NWE, start, 11), "11111111111");
    assert_eq!(b.findings(), []);
}

/// Table 215: the attribute memory space has the times of FMC_PATT.
#[test]
fn the_attribute_space_has_times_of_its_own() {
    let mut b = with_nand(ON, TIMES, phases(0, 1, 4, 0));
    let from = b.now();
    b.run(&[Write(Size::Byte, COMMAND + TO_ATTRIBUTE, 1)]);
    let start = b.start(1, from);
    assert_eq!(b.wave(NCE, start, 8), "00000001");
    assert_eq!(b.wave(NWE, start, 8), "10011111");
    assert_eq!(b.bus(&DATA[..8], start, 8), "z 1 1 1 1 1 1 z");
}

/// The data can come after NWE falls, and before it rises.
#[test]
fn the_data_can_come_late() {
    let mut b = with_nand(ON, phases(1, 3, 2, 3), SPACE_RESET);
    let from = b.now();
    b.run(&[Write(Size::Byte, COMMAND, 7)]);
    let start = b.start(1, from);
    assert_eq!(b.wave(NWE, start, 9), "110000111");
    assert_eq!(b.bus(&DATA[..8], start, 9), "z z z z 7 7 7 7 z");
}

/// Table 246: a word is "Split into 4 FMC accesses" for 8 bits, and into 2 for
/// 16.
#[test]
fn an_access_wider_than_the_memory_is_split() {
    for (pwid, answer, expected, count) in [(0, 0x12, 0x1212_1212, 4), (1, 0x1234, 0x1234_1234, 2)]
    {
        let mut b = with_nand(ON | pwid << 4, TIMES, SPACE_RESET);
        b.answer = Some(answer);
        let from = b.now();
        let write = Write(Size::Word, DATA_SECTION, 0x7654_3210);
        assert_eq!(b.run(&[Read(Size::Word, DATA_SECTION), write])[0], expected);
        for pad in [NOE, NWE] {
            let edges = edges(&b, pad, from);
            assert_eq!(edges.iter().filter(|edge| edge.1 == Level::Low).count(), count);
        }
        let (rises, _) =
            *b.mcu.nets().history(b.net(NWE)).iter().rfind(|edge| edge.1 == Level::High).unwrap();
        let last = b.bus(&DATA[..8 << pwid], rises - CYCLE, 1);
        assert_eq!(last, if pwid == 0 { "76" } else { "7654" });
    }
}

/// Section 27.7.7: "t_ar = (TAR + SET + 2) × THCLK" from ALE low to RE low, and
/// the same with TCLR from CLE low.
#[test]
fn tar_and_tclr_put_off_a_read() {
    for (section, pcr, cycles) in [
        (ADDRESSES, 4 << 13 | 9 << 9, 7),
        (COMMAND, 4 << 13 | 9 << 9, 12),
        (ADDRESSES, 0, 3),
        (DATA_SECTION, 4 << 13 | 9 << 9, 2),
    ] {
        let mut b = with_nand(ON | pcr, TIMES, SPACE_RESET);
        b.answer = Some(0);
        b.run(&[Write(Size::Byte, section, 1)]);
        let from = b.now();
        b.run(&[Read(Size::Byte, DATA_SECTION)]);
        let falls = edges(&b, NOE, from);
        assert_eq!(falls[0], (cycles, Level::Low), "{section:#x} {pcr:#x}");
    }
}

/// Drive NWAIT low from `since` halves of a cycle after NCE falls to `until`.
fn low_between(b: &mut Bench, since: u64, until: u64) {
    let nce = b.net(NCE);
    let (nwait, rails) = (b.nwait, b.mcu.rails);
    let mut bench = b.mcu.sim.component_build("timer", None).on(rails);
    bench.spawn(move |cx| async move {
        while cx.level(nce) != Level::Low {
            cx.changed(nce).await;
        }
        let began = cx.now();
        cx.until(began + HALF * since).await;
        cx.drive(nwait, Drive::Low);
        cx.until(began + HALF * until).await;
        cx.drive(nwait, Drive::High);
    });
}

/// FMC_PMEM's MEMWAIT: "The duration of command assertion is extended if the
/// wait signal (NWAIT) is active (low) at the end of the programmed value".
/// Section 27.7.4, step 4: "While waiting, the controller holds the NCE signal
/// active (low)."
#[test]
fn nwait_extends_an_access_or_holds_nce() {
    for (pwaiten, since, until, low, selected) in
        [(PWAITEN, 2, 17, 7, 11), (PWAITEN, 13, 39, 4, 20), (0, 2, 17, 4, 8), (0, 13, 39, 4, 8)]
    {
        let mut b = with_nand(ON | pwaiten, TIMES, SPACE_RESET);
        b.mcu.sim.drive(b.nwait, Drive::High);
        b.pass(CYCLE);
        low_between(&mut b, since, until);
        let from = b.now();
        b.run(&[Write(Size::Byte, COMMAND, 1)]);
        let nwe = edges(&b, NWE, from);
        assert_eq!(nwe, [(2, Level::Low), (2 + low, Level::High)], "{since}");
        assert_eq!(edges(&b, NCE, from)[1], (selected, Level::High), "{since}");
    }
}

/// ES0499 rev 12 section 2.5.2, with a read that waits while the memory is
/// busy. "Either configure MEMSET timing to a value greater than 0x00 or
/// ATTHOLD timing to a value greater than 0x01."
#[test]
fn a_read_that_waits_for_a_busy_memory_can_be_wrong() {
    let by =
        "a read of a busy NAND flash with a short MEMSET and ATTHOLD (ES0499 rev 12 section 2.5.2)";
    for (set, hold, is_found) in [(0, 1, true), (1, 1, false), (0, 2, false)] {
        let mut b = with_nand(ON | PWAITEN, phases(set, 3, 2, 0), phases(1, 3, hold, 1));
        b.mcu.sim.allow(FindingKind::Erratum);
        b.answer = Some(0);
        b.mcu.sim.drive(b.nwait, Drive::High);
        b.pass(CYCLE);
        low_between(&mut b, 13, 121);
        b.run(&[Write(Size::Byte, ADDRESSES + TO_ATTRIBUTE, 1), Read(Size::Byte, DATA_SECTION)]);
        assert_eq!(b.findings(), [(FindingKind::Erratum, by)][..usize::from(is_found)]);
    }
}

/// The ECC of `bytes`, of each bit of the address of a bit two parities: table
/// 247 for how many.
fn code(bytes: &[u8]) -> u32 {
    let bits = bytes.len().trailing_zeros() + 3;
    let parity = |line: u32, side: usize| {
        let places = (0..8 * bytes.len()).filter(|place| place >> line & 1 == side);
        places.filter(|place| bytes[place / 8] >> (place % 8) & 1 != 0).count() as u32 & 1
    };
    (0..bits).fold(0, |code, line| code | (parity(line, 0) | parity(line, 1) << 1) << (2 * line))
}

/// Section 27.7.6 and table 247. The commands and addresses are "not taken into
/// account".
#[test]
fn the_ecc_is_of_the_data_written() {
    let bytes: Vec<u8> = (0..256_u32).map(|index| (index * 37 + 5) as u8).collect();
    for pwid in [0, 1] {
        let mut b = with_nand(ON | pwid << 4 | ECCEN, TIMES, SPACE_RESET);
        b.run(&[Write(Size::Half, COMMAND, 0x80), Write(Size::Half, ADDRESSES, 0x55)]);
        for chunk in bytes.chunks(64) {
            let words: Vec<Op> = chunk
                .chunks(4)
                .map(|word| {
                    let word = u32::from_le_bytes(word.try_into().unwrap());
                    Write(Size::Word, DATA_SECTION, word)
                })
                .collect();
            b.run(&words);
            b.pass(CYCLE * 1000);
        }
        let ecc = b.peek(FMC + reg::ECCR);
        assert_eq!(ecc, code(&bytes), "{pwid}");
        assert_eq!(ecc >> 22, 0);
        // "They must be cleared by resetting the ECCEN bit to '0'."
        b.poke(FMC + reg::PCR, ON | pwid << 4);
        assert_eq!(b.peek(FMC + reg::ECCR), 0);
    }
}

/// "1-bit error correction": with a bit that reads wrong, one of each pair of
/// the difference of the codes is set, and the second ones have its address.
#[test]
fn the_difference_of_two_codes_names_the_wrong_bit() {
    let mut ecc = [tests_ecc(&[0x5A; 512], 1), 0];
    let mut wrong = [0x5A; 512];
    wrong[0x123] ^= 1 << 5;
    ecc[1] = tests_ecc(&wrong, 1);
    let difference = ecc[0] ^ ecc[1];
    let bits = (0..12).fold(0, |bits, line| {
        let pair = difference >> (2 * line) & 0b11;
        assert!(pair == 1 || pair == 2, "{difference:#x}");
        bits | (pair >> 1) << line
    });
    assert_eq!(bits, 0x123 << 3 | 5);
}

/// What is no ECC of a page: more bytes than ECCPS has, and before the FIFO is
/// empty.
#[test]
fn an_ecc_of_too_much_or_too_soon_is_undefined() {
    let mut b = with_nand(ON | ECCEN, phases(0, 1, 1, 0), SPACE_RESET);
    for _ in 0..4 {
        b.run(&[Write(Size::Word, DATA_SECTION, 0x1234_5678); 16]);
        b.pass(CYCLE * 1000);
    }
    b.peek(FMC + reg::ECCR);
    b.run(&[Write(Size::Byte, DATA_SECTION, 0)]);
    let fault = b.mcu.read(FMC + reg::ECCR, Size::Word).unwrap_err().to_string();
    assert!(fault.contains("more bytes"), "{fault}");

    let mut b = with_nand(ON | ECCEN, TIMES, SPACE_RESET);
    b.ops_write(&[Write(Size::Word, DATA_SECTION, 0)]);
    while b.peek(FMC + reg::SR) & FEMPT != 0 {
        b.step();
    }
    let fault = b.mcu.read(FMC + reg::ECCR, Size::Word).unwrap_err().to_string();
    assert!(fault.contains("in the FIFO"), "{fault}");
}

/// FMC_SR, section 27.7.7: the flags of the edges and the level of INT, which
/// are "reset by software", and the interrupt, number 75 (table 186).
#[test]
fn int_sets_the_flags_and_requests_the_interrupt() {
    let mut b = bench();
    let (int, rails) = (b.net(INT), b.mcu.rails);
    let int = b.mcu.sim.component_build("busy", None).on(rails).driver_add(int, INTERNAL);
    let sr = FMC + reg::SR;
    b.mcu.sim.drive(int, Drive::Low);
    b.pass(CYCLE).poke(sr, 0);
    // The level had set ILS again before INT fell.
    for (drive, set) in [(Drive::High, IRS | ILS), (Drive::Low, IFS | ILS)] {
        b.mcu.sim.drive(int, drive);
        b.pass(CYCLE * 2);
        assert_eq!(b.peek(sr), FEMPT | set);
        b.poke(sr, set);
        assert_eq!(b.peek(sr), FEMPT | set, "written as 1");
        b.poke(sr, 0);
        let level = if drive == Drive::High { ILS } else { 0 };
        assert_eq!(b.peek(sr), FEMPT | level, "the level sets ILS again");
        b.poke(sr, 0);
    }
    let pending = |b: &Bench| b.mcu.chip.io.interrupts(b.mcu.cycles()).contains(75);
    for (enable, flag) in [(IREN, IRS), (IFEN, IFS)] {
        b.poke(sr, flag);
        b.pass(CYCLE * 4);
        assert!(!pending(&b));
        b.poke(sr, flag | enable);
        b.pass(CYCLE * 4);
        assert!(pending(&b), "{enable:#x}");
        b.poke(sr, 0);
        assert!(!pending(&b));
    }
    let fault = b.mcu.write(sr, Size::Word, ILS).unwrap_err().to_string();
    assert!(fault.contains("ILS"), "{fault}");
}

/// Section 27.7.7: the registers hold what is written, and the reserved values
/// are refused.
#[test]
fn the_nand_registers_hold_what_is_written() {
    let mut b = bench();
    let pcr = ON | 1 << 4 | PWAITEN | ECCEN | TCLR | TAR | 5 << 17;
    for (offset, value) in [(reg::PCR, pcr), (reg::PMEM, 0x1234_5678), (reg::PATT, 0x9ABC_DEF0)] {
        assert_eq!(b.poke(FMC + offset, value).peek(FMC + offset), value);
    }
    for value in [PBKEN, PTYP | 2 << 4, PTYP | 6 << 17, PTYP | 1, PTYP | 1 << 20] {
        assert!(b.mcu.write(FMC + reg::PCR, Size::Word, value).is_err(), "{value:#x}");
    }
    assert!(b.mcu.write(FMC + reg::SR, Size::Word, 1 << 7).is_err());
}

/// "Accessing a disabled memory bank causes an ERROR on AHB bus". Table 246
/// does not allow a byte write to 16 bits. The times have values that are
/// reserved, and the sections end after 256 Kbytes.
#[test]
fn what_the_nand_flash_does_not_take_is_a_fault() {
    let wide = ON | 1 << 4;
    let read = Read(Size::Byte, DATA_SECTION);
    let write = Write(Size::Byte, DATA_SECTION, 0);
    for (pcr, pmem, op, what) in [
        (PTYP, TIMES, read, "0x80000000"),
        (ON, TIMES, Read(Size::Byte, 0x8400_0000), "0x84000000"),
        (ON, TIMES, Read(Size::Byte, 0x8004_0000), "past its sections"),
        (wide, TIMES, write, "a byte write"),
        (wide | ECCEN, TIMES, read, "with the ECC"),
        (ON, phases(1, 0, 1, 1), read, "a reserved time"),
        (ON, phases(1, 1, 0, 1), read, "a reserved time"),
        (ON, phases(0xFF, 1, 1, 1), read, "a reserved time"),
        (ON, phases(1, 1, 1, 0xFF), write, "a reserved time"),
        (ON, phases(1, 1, 1, 3), write, "without its data"),
    ] {
        let mut b = with_nand(pcr, pmem, SPACE_RESET);
        let fault = b.stops(op);
        assert!(fault.contains(what), "{what}: {fault}");
    }
}

/// Table 28 of DS13086 rev 10 has NCE on the pads of NE1 and NE2, and no
/// document says how they are told apart.
#[test]
fn a_memory_on_ne1_next_to_a_nand_flash_is_a_fault() {
    for (addr, is_refused) in [(WINDOW, true), (WINDOW + 2 * BANK_SIZE, false)] {
        let mut b = with_nand(ON, TIMES, SPACE_RESET);
        for bank in [1, 3] {
            b.bank(bank, bcr(SRAM), times([1, 1, 1, 0], 0), TIMES_RESET);
        }
        b.run(&[Write(Size::Byte, COMMAND, 1)]);
        let op = Write(Size::Half, addr, 1);
        if is_refused {
            let fault = b.stops(op);
            assert!(fault.contains("next to a memory"), "{fault}");
        } else {
            b.run(&[op]);
        }
    }
}

/// A W29N01HV at an HCLK of 160 MHz, with RY/#BY and a pull-up on NWAIT and
/// INT. Its memory holds `image`.
fn with_flash(pcr: u32, pmem: u32, patt: u32, image: &[u8]) -> (Bench, Flash) {
    let mut b = bench();
    b.mcu = to_160_mhz(b.mcu);
    let pins = w29n01hv::Pins {
        io: std::array::from_fn(|bit| b.net(DATA[bit])),
        cle: b.net(CLE),
        ale: b.net(ALE),
        ce: b.net(NCE),
        we: b.net(NWE),
        re: b.net(NOE),
        wp: b.net("PB0"),
        ready: b.net(NWAIT),
    };
    let rails = b.mcu.rails;
    let pull_up = Electrical { pull_up: 1_000.0, ..INTERNAL };
    let mut part = b.mcu.sim.component_build("R1", None).on(rails);
    let pulls = [pins.ready, pins.wp].map(|net| part.driver_add(net, pull_up));
    drop(part);
    for pull in pulls {
        b.mcu.sim.drive(pull, Drive::PullUp);
    }
    let mut part = b.mcu.sim.component_build("U2", Some("W29N01HV")).on(rails);
    let flash = w29n01hv::add(&mut part, pins, w29n01hv::Timing::MAX, image);
    drop(part);
    nand_start(&mut b, pcr, pmem, patt);
    b.pass(Time::from_ms(6));
    (b, flash)
}

/// At 6.25 ns a cycle: tRHW of 100 ns from a read to a write, with a hold phase
/// of two more, and tWHR of 60 ns with TCLR, and tADL with TAR.
const SLOW: u32 = phases(9, 4, 5, 0);
/// The last write before the chip is busy holds NCE for tWB, 100 ns.
const LAST: u32 = phases(9, 4, 17, 0);

fn place(page: u32, column: u32) -> Vec<Op> {
    [column & 0xFF, column >> 8, page & 0xFF, page >> 8]
        .map(|address| Write(Size::Byte, ADDRESSES, address))
        .into()
}

/// A page is programmed and read back, with the prewait functionality of
/// section 27.7.5, in which PWAITEN has the controller wait for RY/#BY, and the
/// ECC of both.
#[test]
fn a_w29n01hv_keeps_a_page() {
    let (mut b, flash) = with_flash(ON | PWAITEN | 15 << 9, SLOW, LAST, &[]);
    let command = |command| Write(Size::Byte, COMMAND, command);
    let last = |command| Write(Size::Byte, COMMAND + TO_ATTRIBUTE, command);
    let bytes: Vec<u8> = (0..256_u32).map(|index| (index * 29 + 3) as u8).collect();
    b.or(FMC + reg::PCR, ECCEN);
    b.run(&[&[command(0x80)], &place(64, 0)[..]].concat());
    for chunk in bytes.chunks(64) {
        let words = chunk.chunks(4).map(|word| u32::from_le_bytes(word.try_into().unwrap()));
        let ops: Vec<Op> = words.map(|word| Write(Size::Word, DATA_SECTION, word)).collect();
        b.run(&ops);
    }
    b.pass(Time::from_us(20));
    let written = b.peek(FMC + reg::ECCR);
    assert_eq!(written, code(&bytes));
    b.run(&[last(0x10), command(0x70), Read(Size::Byte, DATA_SECTION)]);
    b.pass(Time::from_us(800));
    assert_eq!(b.peek(MAILBOX + 24 + 24), 0xE0, "after the program");
    let page = flash.page(&mut b.mcu.sim, 64);
    assert_eq!(
        page[..257],
        [&bytes[..], &[0xFF]].concat().iter().copied().map(Some).collect::<Vec<_>>()
    );

    let pcr = b.peek(FMC + reg::PCR);
    b.poke(FMC + reg::PCR, pcr & !ECCEN);
    b.run(&[&[command(0x00)], &place(64, 0)[..], &[last(0x30)]].concat());
    b.pass(Time::from_us(30));
    b.poke(FMC + reg::PCR, pcr);
    let mut read = Vec::new();
    for _ in 0..4 {
        let words = b.run(&[Read(Size::Word, DATA_SECTION); 16]);
        read.extend(words.into_iter().flat_map(u32::to_le_bytes));
    }
    assert_eq!(read, bytes);
    assert_eq!(b.peek(FMC + reg::ECCR), written);
    assert_eq!(b.findings(), []);
}

/// The ID of table 9.1 of the W29N01HV's datasheet, revision C.
#[test]
fn a_w29n01hv_shows_its_id() {
    let (mut b, _) = with_flash(ON | 15 << 9 | 15 << 13, SLOW, LAST, &[0; PAGE]);
    let ops = [
        Write(Size::Byte, COMMAND, 0x90),
        Write(Size::Byte, ADDRESSES, 0),
        Read(Size::Word, DATA_SECTION),
    ];
    assert_eq!(b.run(&ops)[2], 0x9500_F1EF);
    assert_eq!(b.findings(), []);
}

/// Section 27.2 has "ECCEN and PBKEN bits in the FMC_PCR register" change on
/// the fly. The ECC would be of a part of the data in the FIFO.
#[test]
fn the_bank_can_be_disabled_with_writes_in_the_fifo() {
    let slow = phases(1, 200, 200, 0);
    for (section, bits, is_taken) in [
        (COMMAND, PBKEN, true),
        (COMMAND, ECCEN, true),
        (COMMAND, PWAITEN, false),
        (DATA_SECTION, PBKEN, true),
        (DATA_SECTION, ECCEN, false),
    ] {
        let mut b = with_nand(ON, slow, SPACE_RESET);
        b.ops_write(&[Write(Size::Byte, section, 1)]);
        b.pass(CYCLE * 100);
        let result = b.mcu.write(FMC + reg::PCR, Size::Word, ON ^ bits);
        assert_eq!(result.is_ok(), is_taken, "{section:#x} {bits:#x}");
        b.pass(CYCLE * 600);
        assert_eq!(b.mcu.nets().history(b.net(NWE)).last().unwrap().1, Level::High);
    }
}
