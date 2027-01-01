//! Tests of the phases of each mode at the pins: figures 121 to 135 of RM0456
//! rev 7, in cycles of HCLK from the first change.

use super::*;

const SRAM_1: u32 = WINDOW + 0x2468;

/// The waves of an access to `address` of bank 1 on a memory of 16 bits.
#[derive(Debug, PartialEq, Eq)]
struct Waves {
    ne: String,
    nbl: [String; 2],
    nl: String,
    noe: String,
    nwe: String,
    data: String,
}

impl Bench {
    fn waves(&mut self, op: Op, cycles: u64) -> Waves {
        let before = self.now();
        self.run(&[op]);
        let from = self.start(1, before);
        Waves {
            ne: self.wave(NE[0], from, cycles),
            nbl: NBL.map(|pad| self.wave(pad, from, cycles)),
            nl: self.wave(NL, from, cycles),
            noe: self.wave(NOE, from, cycles),
            nwe: self.wave(NWE, from, cycles),
            data: self.bus(&DATA, from, cycles),
        }
    }
}

fn waves(ne: &str, nbl: &str, nl: &str, noe: &str, nwe: &str, data: &str) -> Waves {
    let [ne, nbl, nl, noe, nwe, data] = [ne, nbl, nl, noe, nwe, data].map(str::to_owned);
    Waves { ne, nbl: [nbl.clone(), nbl], nl, noe, nwe, data }
}

/// A bench whose memory answers 0xBEEF.
fn answering(bcr: u32, btr: u32, bwtr: u32) -> Bench {
    let mut b = bench();
    b.answer = Some(0xBEEF);
    b.bank(1, bcr, btr, bwtr);
    b
}

const READ: Op = Read(Size::Half, SRAM_1);
const WRITE: Op = Write(Size::Half, SRAM_1, 0x1234);

/// The phases that [`times`] gets for most of these tests: ADDSET, ADDHLD,
/// DATAST and DATAHLD.
const PHASES: [u32; 4] = [2, 3, 4, 1];
/// NBLSET.
const LANES: u32 = 2 << 22;

/// DS13086 rev 10 table 128: with ADDSET, NBLSET, DATAST and DATAHLD at 1,
/// tw(NE) is 3 × tHCLK, tw(NOE) 2 × tHCLK, tv(NOE_NE) 0 and th(NE_NOE) tHCLK.
#[test]
fn a_read_has_the_times_of_the_datasheet() {
    let mut b = answering(bcr(SRAM) | 1 << 22, times([1, 1, 1, 1], 0), TIMES_RESET);
    let seen = b.waves(READ, 6);
    assert_eq!(seen, waves("100011", "000011", "111111", "100111", "111111", "z beef beef z z z"));
    assert_eq!(b.findings(), []);
}

/// DS13086 rev 10 table 130: with DATAHLD at 0, tw(NE) is 3 × tHCLK, tv(NWE_NE)
/// tHCLK, tw(NWE) tHCLK, th(NE_NWE) and th(Data_NWE) tHCLK.
#[test]
fn a_write_has_the_times_of_the_datasheet() {
    let mut b = answering(bcr(SRAM) | 1 << 22, times([1, 1, 1, 0], 0), TIMES_RESET);
    let seen = b.waves(WRITE, 6);
    assert_eq!(seen, waves("100011", "000011", "111111", "111111", "110111", "z z 1234 1234 z z"));
    assert_eq!(b.findings(), []);
}

/// Figures 121 and 122.
#[test]
fn mode_1_reads_with_noe_as_long_as_ne_and_writes_in_the_data_phase() {
    let btr = times(PHASES, 0);
    let mut b = answering(bcr(SRAM) | LANES, btr, TIMES_RESET);
    let read = waves(
        "11000000011",
        "00000000011",
        "11111111111",
        "11000000111",
        "11111111111",
        "z z beef beef beef beef beef beef z z z",
    );
    assert_eq!(b.waves(READ, 11), read);
    let write = waves(
        "110000000011",
        "000000000011",
        "111111111111",
        "111111111111",
        "111100001111",
        "z z z z 1234 1234 1234 1234 1234 1234 z z",
    );
    assert_eq!(b.waves(WRITE, 12), write);
    assert_eq!(b.findings(), []);
}

/// Figures 123 and 124: NOE falls after ADDSET, and a write has the times of
/// FMC_BWTR1.
#[test]
fn mode_a_toggles_noe_and_has_times_of_its_own_for_writes() {
    let bwtr = times([1, 15, 2, 0], 0);
    let mut b = answering(bcr(PSRAM) | EXTMOD | LANES, times(PHASES, 0), bwtr);
    let read = waves(
        "11000000011",
        "00000000011",
        "11111111111",
        "11110000111",
        "11111111111",
        "z z z z beef beef beef beef z z z",
    );
    assert_eq!(b.waves(READ, 11), read);
    let write = waves(
        "11000011",
        "00000011",
        "11111111",
        "11111111",
        "11100111",
        "z z z 1234 1234 1234 z z",
    );
    assert_eq!(b.waves(WRITE, 8), write);
}

/// Figures 125 and 126: NADV is low in the address setup phase. A NOR flash has
/// no byte lanes, and NBLSET is "Don't care" (table 228).
#[test]
fn mode_2_marks_the_address_with_nadv() {
    let mut b = answering(bcr(NOR) | LANES, times(PHASES, 0), TIMES_RESET);
    let read = waves(
        "000000011",
        "111111111",
        "001111111",
        "000000111",
        "111111111",
        "beef beef beef beef beef beef z z z",
    );
    assert_eq!(b.waves(READ, 9), read);
    let write = waves(
        "0000000011",
        "1111111111",
        "0011111111",
        "1111111111",
        "1100001111",
        "z z 1234 1234 1234 1234 1234 1234 z z",
    );
    assert_eq!(b.waves(WRITE, 10), write);
}

/// Figures 125 and 127: NWE falls with NE.
#[test]
fn mode_b_writes_with_nwe_from_the_start() {
    let access = 1 << 28;
    let (btr, bwtr) = (times(PHASES, 0) | access, times([2, 15, 3, 0], 0) | access);
    let mut b = answering(bcr(NOR) | EXTMOD, btr, bwtr);
    let read = waves(
        "000000011",
        "111111111",
        "001111111",
        "000000111",
        "111111111",
        "beef beef beef beef beef beef z z z",
    );
    assert_eq!(b.waves(READ, 9), read);
    let write = waves(
        "00000011",
        "11111111",
        "00111111",
        "11111111",
        "00000111",
        "z z 1234 1234 1234 1234 z z",
    );
    assert_eq!(b.waves(WRITE, 8), write);
}

/// Figures 128 and 129.
#[test]
fn mode_c_toggles_noe_after_nadv() {
    let access = 2 << 28;
    let (btr, bwtr) = (times(PHASES, 0) | access, times([2, 15, 3, 0], 0) | access);
    let mut b = answering(bcr(NOR) | EXTMOD, btr, bwtr);
    let read = waves(
        "000000011",
        "111111111",
        "001111111",
        "110000111",
        "111111111",
        "z z beef beef beef beef z z z",
    );
    assert_eq!(b.waves(READ, 9), read);
    let write = waves(
        "00000011",
        "11111111",
        "00111111",
        "11111111",
        "11000111",
        "z z 1234 1234 1234 1234 z z",
    );
    assert_eq!(b.waves(WRITE, 8), write);
}

/// Figures 130 and 131: ADDHLD is between NADV and the strobe.
#[test]
fn mode_d_holds_the_address_after_nadv() {
    let access = 3 << 28;
    let (btr, bwtr) = (times(PHASES, 0) | access, times([1, 2, 3, 0], 0) | access);
    let mut b = answering(bcr(SRAM) | EXTMOD | LANES, btr, bwtr);
    let read = waves(
        "11000000000011",
        "00000000000011",
        "11001111111111",
        "11111110000111",
        "11111111111111",
        "z z z z z z z beef beef beef beef z z z",
    );
    assert_eq!(b.waves(READ, 14), read);
    let write = waves(
        "11000000011",
        "00000000011",
        "11011111111",
        "11111111111",
        "11111000111",
        "z z z z z 1234 1234 1234 1234 z z",
    );
    assert_eq!(b.waves(WRITE, 11), write);
    assert_eq!(b.findings(), []);
}

/// Figures 132 and 133: D0 to D15 have the lower half of the address, which is
/// that of a halfword, until the data. NWE falls with the end of ADDSET.
#[test]
fn the_multiplexed_mode_has_the_lower_address_on_the_data_bus() {
    let mut b = answering(bcr(PSRAM) | MUXEN | LANES, times(PHASES, 0), TIMES_RESET);
    let read = waves(
        "11000000000011",
        "00000000000011",
        "11001111111111",
        "11111110000111",
        "11111111111111",
        "z z 1234 1234 1234 1234 1234 beef beef beef beef z z z",
    );
    assert_eq!(b.waves(READ, 14), read);
    let write = waves(
        "110000000000011",
        "000000000000011",
        "110011111111111",
        "111111111111111",
        "111100000001111",
        "z z 1234 1234 1234 1234 1234 5678 5678 5678 5678 5678 5678 z z",
    );
    assert_eq!(b.waves(Write(Size::Half, SRAM_1, 0x5678), 15), write);
    // A16 to A25 are on pins of their own (table 221).
    let before = b.now();
    b.run(&[Read(Size::Half, WINDOW + 0x12_2468)]);
    let from = b.start(1, before);
    assert_eq!(b.bus(&ADDRESS[16..], from, 2), "9 9");
    assert_eq!(b.findings(), []);
}

/// Table 217: the phases have up to 15, 255, 3 and 3 cycles, and DATAHLD one
/// more in a write.
#[test]
fn the_phases_go_up_to_their_longest() {
    let mut b = answering(bcr(SRAM) | 3 << 22, times([15, 15, 255, 3], 0), TIMES_RESET);
    for (op, strobe, low, whole) in [(READ, NOE, 15 + 255, 273), (WRITE, NWE, 255, 274)] {
        let before = b.now();
        b.run(&[op]);
        let from = b.start(1, before);
        let count = |pad| b.wave(pad, from, 300).matches('0').count();
        assert_eq!((count(strobe), count(NE[0]), count(NBL[0])), (low, whole, whole + 3));
    }
}

/// An ADDSET of 0 has no phase, in those modes that take it.
#[test]
fn the_address_phase_can_be_left_out() {
    let mut b = answering(bcr(SRAM) | EXTMOD, times([0, 15, 1, 0], 0), times([0, 15, 1, 0], 0));
    assert_eq!(b.waves(READ, 3), waves("011", "011", "111", "011", "111", "beef z z"));
    assert_eq!(b.waves(WRITE, 4), waves("0011", "0011", "1111", "1111", "0111", "1234 1234 z z"));
}

/// Table 224 has an ADDSET of 0 for mode 1, which section 27.6.6 takes from
/// PSRAM alone.
#[test]
fn mode_1_of_an_sram_needs_no_address_phase() {
    let mut b = answering(bcr(SRAM), times([0, 15, 1, 0], 0), TIMES_RESET);
    assert_eq!(b.waves(READ, 3), waves("011", "011", "111", "011", "111", "beef z z"));
}

/// NBL1 is for D8 to D15, which a memory of 8 bits does not have.
#[test]
fn a_memory_of_8_bits_uses_nbl0_alone() {
    let mut b = answering(bcr(SRAM) & !MWID, times([1, 1, 1, 0], 0), TIMES_RESET);
    let seen = b.waves(Read(Size::Byte, SRAM_1), 3);
    assert_eq!(seen.nbl, ["001", "111"]);
}

/// Section 27.5.1 and table 214: a memory of 16 bits gets HADDR[25:1], and one
/// of 8 bits HADDR[25:0].
#[test]
fn the_address_is_that_of_the_memorys_words() {
    let mut b = bench();
    b.answer = Some(0);
    let address = 0x3A5_A5A6;
    for (width, place) in [(1 << 4, address / 2), (0, address)] {
        b.bank(1, bcr(SRAM) & !MWID | width, times([1, 1, 1, 0], 0), TIMES_RESET);
        let before = b.now();
        b.run(&[Read(Size::Byte, WINDOW + address)]);
        let from = b.start(1, before);
        assert_eq!(b.bus(&ADDRESS, from, 1), format!("{:x}", place & 0xFF_FFFF));
        let high = ["FMC_A24", "FMC_A25"].map(|name| b.mcu.nets().find(name).unwrap());
        let high = high.map(|net| b.letter(net, from + HALF) == '1');
        assert_eq!(high, [place >> 24 & 1 != 0, place >> 25 & 1 != 0]);
    }
}

/// Table 213: HADDR[27:26] select the bank, which has its own NE, times and
/// type.
#[test]
fn each_bank_has_its_chip_select_and_its_times() {
    let mut b = bench();
    b.answer = Some(0x55AA);
    for bank in 1..=4 {
        b.bank(bank, bcr(SRAM), times([1, 1, bank, 0], 0), TIMES_RESET);
    }
    for bank in 1..=4 {
        let before = b.now();
        let read = b.run(&[Read(Size::Half, WINDOW + (bank - 1) * BANK_SIZE)]);
        assert_eq!(read, [0x55AA]);
        let from = b.start(bank as usize, before);
        for other in 1..=4 {
            let low = b.wave(NE[other - 1], from, 10).matches('0').count();
            let expected = if other == bank as usize { 1 + other } else { 0 };
            assert_eq!(low, expected, "bank {bank}, NE{other}");
        }
    }
}

/// Section 27.4.1: "Bytes to be written are addressed by NBL[1:0]", and "All
/// memory bytes are read (NBL[1:0] are driven low during read transaction) and
/// the useless ones are discarded."
#[test]
fn a_byte_has_its_byte_lane() {
    let mut b = answering(bcr(SRAM), times([1, 1, 1, 0], 0), TIMES_RESET);
    for (offset, nbl, data) in [(0, ["0", "1"], "5a"), (1, ["1", "0"], "5a")] {
        let op = Write(Size::Byte, SRAM_1 + offset, 0x5A);
        let before = b.now();
        b.run(&[op]);
        let from = b.start(1, before) + CYCLE;
        assert_eq!(NBL.map(|pad| b.wave(pad, from, 1)), nbl);
        let half = 8 * offset as usize;
        assert_eq!(b.bus(&DATA[half..half + 8], from, 1), data);
        // Nobody knows what the other half has.
        assert_eq!(b.bus(&DATA[8 - half..16 - half], from, 1), "?");
        let before = b.now();
        let read = b.run(&[Read(Size::Byte, SRAM_1 + offset)]);
        assert_eq!(read, [[0xEF, 0xBE][offset as usize]]);
        let from = b.start(1, before);
        assert_eq!(NBL.map(|pad| b.wave(pad, from, 1)), ["0", "0"]);
    }
}

/// Section 27.4: "32-bit wide transactions on the AHB are split into
/// consecutive 16- or 8-bit accesses. The FMC chip select (FMC_NEx) does not
/// toggle between the consecutive accesses except in case of Access mode D".
/// Section 27.4.1: it toggles too if "the bus turnaround timings is configured
/// to any other value than 0".
#[test]
fn a_word_is_split_into_accesses_of_the_memorys_width() {
    let word = Write(Size::Word, SRAM_1, 0x7654_3210);
    let d = 3 << 28;
    for (bcr, times, ne, nwe) in [
        (bcr(SRAM), times([1, 1, 1, 0], 0), "000000111", "101101111"),
        (bcr(SRAM), times([1, 1, 1, 0], 1), "000110001", "101111011"),
        (bcr(SRAM) | EXTMOD, times([1, 1, 1, 0], 0) | d, "000010000", "110111101"),
    ] {
        let mut b = bench();
        b.bank(1, bcr, times, times);
        let seen = b.waves(word, 9);
        assert_eq!((&seen.ne[..], &seen.nwe[..]), (ne, nwe));
        let second = nwe.rfind('0').unwrap() as u64;
        let from = b.now();
        b.run(&[word]);
        let from = b.start(1, from);
        let first = nwe.find('0').unwrap() as u64;
        assert_eq!(b.bus(&DATA, from + CYCLE * first, 1), "3210");
        assert_eq!(b.bus(&DATA, from + CYCLE * second, 1), "7654");
        assert_eq!(b.bus(&ADDRESS, from + CYCLE * first, 1), "1234");
        assert_eq!(b.bus(&ADDRESS, from + CYCLE * second, 1), "1235");
    }
}

/// A memory of 8 bits takes four accesses for a word, and has D0 to D7.
#[test]
fn a_memory_of_8_bits_has_a_byte_at_each_address() {
    let mut b = bench();
    b.bank(1, bcr(SRAM) & !MWID, times([1, 1, 1, 0], 0), TIMES_RESET);
    let before = b.now();
    b.run(&[Write(Size::Word, WINDOW + 4, 0x7654_3210)]);
    let from = b.start(1, before);
    assert_eq!(b.wave(NE[0], from, 13), "0000000000001");
    let data: Vec<_> = (0..4).map(|n| b.bus(&DATA[..8], from + CYCLE * (3 * n + 1), 1)).collect();
    assert_eq!(data, ["10", "32", "54", "76"]);
    let places: Vec<_> = (0..4).map(|n| b.bus(&ADDRESS, from + CYCLE * (3 * n), 1)).collect();
    assert_eq!(places, ["4", "5", "6", "7"]);
    assert_eq!(b.bus(&DATA[8..], from, 12), ["z"; 12].join(" "));
    b.answer = Some(0xFF5A);
    assert_eq!(b.run(&[Read(Size::Word, WINDOW)]), [0x5A5A_5A5A]);
}

/// Section 27.6.6: "BUSTURN phase duration = 1 HCLK clock cycle added" for 0,
/// "to next transaction on the same bank".
#[test]
fn ne_stays_high_for_busturn_between_accesses() {
    for busturn in [0, 5, 15] {
        let mut b = bench();
        // Long enough for both to be in the FIFO.
        b.bank(1, bcr(SRAM), times([1, 1, 30, 0], busturn), TIMES_RESET);
        b.bank(2, bcr(SRAM), times([1, 1, 30, 0], busturn), TIMES_RESET);
        let write = |offset| Write(Size::Half, WINDOW + offset, 0);
        let before = b.now();
        b.run(&[write(0), write(2), write(BANK_SIZE)]);
        let from = b.start(1, before);
        let gap = u64::from(busturn) + 1;
        let [first, second] = [1, 2].map(|bank| b.wave(NE[bank - 1], from, 120));
        let low = "0".repeat(32);
        assert!(first.starts_with(&format!("{low}{}{low}1", "1".repeat(gap as usize))));
        // Another bank need not wait for that.
        assert_eq!(second.find('0'), Some(32 + gap as usize + 32 + 1));
    }
}

/// DS13086 rev 10 tables 129 and 131, with DATAST at 5 and a pulse of NWAIT of
/// a cycle: tw(NE) is 8 × tHCLK, tw(NOE) 7 × tHCLK and tw(NWE) 6 × tHCLK.
/// tsu(NWAIT_NE) has NWAIT active 5 cycles before NE rises.
#[test]
fn nwait_extends_the_data_phase_by_its_length() {
    for is_high in [false, true] {
        let polarity = if is_high { WAITPOL } else { 0 };
        let [active, idle] = [is_high, !is_high].map(level);
        for (op, hold, strobe, expected) in
            [(READ, 1, NOE, "000000011"), (WRITE, 0, NWE, "100000011")]
        {
            // The core waits for a write too, so that the test can stop between
            // the edges.
            let settings = bcr(SRAM) | ASYNCWAIT | WFDIS | polarity;
            let mut b = answering(settings, times([1, 1, 5, hold], 0), TIMES_RESET);
            let nwait = b.nwait;
            b.mcu.sim.drive(nwait, idle);
            b.ops_write(&[op]);
            let ne = b.net(NE[0]);
            while b.mcu.nets().level(ne) != Level::Low {
                b.step();
            }
            let from = b.mcu.nets().history(ne).last().unwrap().0;
            // Before the third cycle, and before the fourth.
            for (cycles, drive) in [(3, active), (4, idle)] {
                b.pass(from + CYCLE * cycles - QUARTER - b.now());
                b.mcu.sim.drive(nwait, drive);
            }
            for _ in 0..40 {
                b.step();
            }

            assert_eq!(b.wave(NE[0], from, 9), "000000001");
            assert_eq!(b.wave(strobe, from, 9), expected);
            assert_eq!(b.findings(), []);
        }
    }
}

fn level(is_high: bool) -> Drive {
    if is_high { Drive::High } else { Drive::Low }
}

/// Without ASYNCWAIT, "NWAIT signal is not taken in to account".
#[test]
fn nwait_has_no_effect_without_asyncwait() {
    for (wait, low) in [(ASYNCWAIT, 7), (0, 7)] {
        let mut b = answering(bcr(SRAM) | wait, times([1, 1, 5, 1], 0), TIMES_RESET);
        let nwait = b.nwait;
        // Floating, or not active.
        if wait != 0 {
            b.mcu.sim.drive(nwait, Drive::High);
        }
        assert_eq!(b.waves(READ, 20).ne.matches('0').count(), low);
        assert_eq!(b.findings(), []);
    }
}

/// A floating NWAIT is a finding, as the FSMC reads it.
#[test]
fn a_floating_nwait_is_a_finding() {
    let mut b = answering(bcr(SRAM) | ASYNCWAIT, times([1, 1, 5, 1], 0), TIMES_RESET);
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.run(&[READ]);
    assert_eq!(b.findings(), [(FindingKind::FloatingInput, "FMC_NWAIT")]);
}

/// The pins after a reset and between the accesses, which RM0456 does not have.
#[test]
fn the_pins_rest_between_accesses() {
    let mut b = answering(bcr(SRAM), times([1, 1, 1, 0], 0), TIMES_RESET);
    let check = |b: &Bench, address: &str| {
        let now = b.now();
        for pad in NE.into_iter().chain(NBL).chain([NOE, NWE, NL]) {
            assert_eq!(b.wave(pad, now - CYCLE, 1), "1", "{pad}");
        }
        assert_eq!(b.bus(&DATA, now - CYCLE, 1), "z");
        assert_eq!(b.bus(&ADDRESS, now - CYCLE, 1), address);
    };
    b.pass(CYCLE * 2);
    check(&b, "0");
    b.run(&[READ]);
    check(&b, "1234");
}
