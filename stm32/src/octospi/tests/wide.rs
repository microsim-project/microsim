//! Tests of eight lines, double transfer rate and DQS, with a stand-in for an
//! octal memory.

use super::octal::*;
use super::*;
use crate::rcc::u5::pll_tests::to_160_mhz;

const QUAD_DOUBLE: Kind = Kind {
    lines: [1, 4, 4],
    doubles: [false, true, true],
    bytes: [1, 3],
    strobes: false,
    ..DOUBLE
};

/// Indirect writes and reads on one to eight lines, at single and double
/// transfer rate in each phase, in both orders of the bytes.
///
/// RM0456 rev 7 sections 28.4.4 and 28.4.5, and figures 147 to 157.
#[test]
fn the_memory_is_written_and_read_in_every_format() {
    let bytes: Vec<u8> = (0..70).map(|n| (n * 37 + 5) as u8).collect();
    for kind in [
        SINGLE,
        DOUBLE,
        Kind { is_reversed: true, ..DOUBLE },
        // Without DQS, only for the order that figure 157 has.
        Kind { strobes: false, ..DOUBLE },
        QUAD_DOUBLE,
        Kind { lines: [1, 2, 2], ..QUAD_DOUBLE },
        Kind { lines: [1, 1, 1], ..QUAD_DOUBLE },
        Kind { lines: [2, 2, 2], doubles: [true, true, false], ..QUAD_DOUBLE },
        Kind { lines: [8, 8, 8], doubles: [false, true, true], bytes: [1, 4], ..DOUBLE },
        Kind { lines: [1, 8, 8], doubles: [false, false, true], bytes: [1, 4], ..DOUBLE },
    ] {
        let mut b = octal(kind);
        b.indirect_write(0x120, &bytes);
        assert_eq!(b.held(0x120, 70), bytes, "{kind:?}");
        assert_eq!(b.held(0x190 - 0x2A, 1), [first_byte(0x166)]);
        assert_eq!(b.indirect_read(0x110, 90)[16..86], bytes, "{kind:?}");
        b.clean();
        let instructions = [WRITE, READ].map(|instruction| b.instruction(instruction));
        let seen: Vec<_> = b.seen().iter().map(|&(ir, address, _)| (ir, address)).collect();
        assert_eq!(seen, [(instructions[0], 0x120), (instructions[1], 0x110)]);
    }
}

/// The core reads the memory in its window from any address, whose command is
/// from an even one: RM0456 rev 7 table 256 has no constraint there.
#[test]
fn the_core_reads_an_octal_memory_in_its_window() {
    for kind in [SINGLE, DOUBLE, Kind { is_reversed: true, ..DOUBLE }] {
        for (size, addresses) in [
            (Size::Byte, [0x101, 0x102, 0x2003, 0x33, 0xFFFF]),
            (Size::Half, [0x102, 0x104, 0x2006, 0x30, 0xFFFE]),
            (Size::Word, [0x104, 0x108, 0x2004, 0x30, 0xFFFC]),
        ] {
            let mut b = octal(kind);
            b.map_all(0);
            let value = |address: u32| {
                let bytes = (address..address + size.bytes()).map(first_byte);
                bytes.rev().fold(0, |value, byte| value << 8 | u32::from(byte))
            };
            assert_eq!(b.reads(size, &addresses), addresses.map(value), "{kind:?}");
            b.clean();
        }
    }
}

/// At double transfer rate a line has a bit at each edge of CLK, the first at
/// the rising one. It holds for thr(OUT) after an edge and has the next bit
/// tvr(OUT) after it, or a quarter of a cycle later with DHQC.
///
/// RM0456 rev 7 figure 150 and DS14216 rev 5 tables 129 and 130, in range 4 and
/// at 2 MHz. The times with DHQC are those of range 1, as the tables have no
/// others.
#[test]
fn the_outputs_change_after_the_edges_at_double_rate() {
    let quarter = 500_000 / 4;
    for (tcr, strobes, hold, valid) in [
        (0, false, 8_000, 19_750),
        (0, true, 7_750, 19_500),
        (DHQC, false, quarter - 500, quarter + 1_500),
        (DHQC, true, quarter - 500, quarter + 1_250),
    ] {
        let mut b = octal(DOUBLE);
        // Four bytes that change every line at every edge.
        let dqse = if strobes { DQSE } else { 0 };
        let ccr = b.ccr(false) & !DQSE | dqse;
        b.mode(INDIRECT_WRITE).set(reg::DLR, 3).format(ccr, tcr | 4);
        b.set(reg::IR, WRITE).set(reg::AR, 0x40);
        let from = b.now();
        if !strobes {
            b.pull_dqs();
        }
        b.poke(OCTOSPI1 + reg::DR, 0x00FF_00FF).complete();
        let clk = b.mcu.nets().history(b.clk).iter().filter(|edge| edge.0 > from);
        let clk: Vec<_> = clk.collect();
        // The instruction, the address, the dummy cycles, and then the data.
        let first = 2 * (1 + 2 + 4);
        for (n, edge) in clk[first..first + 3].iter().enumerate() {
            let after = |ps| b.mcu.nets().level_at(b.lines[3], edge.0 + Time::from_ps(ps));
            let (is, next) =
                if n % 2 == 0 { (Level::High, Level::Low) } else { (Level::Low, Level::High) };
            assert_eq!([after(0), after(hold - 1)], [is; 2], "{n}");
            assert_eq!([after(hold + 1), after(valid - 1)], [Level::Unknown; 2], "{n}");
            assert_eq!(after(valid + 1), next, "{n}");
        }
        b.clean();
    }
}

/// Write four bytes and read them back with CLK at 80 MHz, and `tcr` in
/// OCTOSPI_TCR.
fn at_80_mhz(tcr: u32) {
    let mut b = octal_on(DOUBLE, to_160_mhz(chip(READER)));
    let ccr = b.ccr(false);
    b.mode(INDIRECT_WRITE).set(reg::DLR, 3).format(ccr, tcr | 4);
    b.set(reg::IR, WRITE).set(reg::AR, 0x40).set(reg::DR, 0x4433_2211).complete();
    assert_eq!(b.held(0x40, 4), [0x11, 0x22, 0x33, 0x44]);
    let ccr = b.ccr(true);
    b.mode(INDIRECT_READ).format(ccr, tcr | 6).set(reg::IR, READ).set(reg::AR, 0x40);
    assert_eq!(b.data_take(4), [0x11, 0x22, 0x33, 0x44]);
    b.clean();
}

/// With CLK at 80 MHz, the memory takes the data at its edges with DHQC.
///
/// DS14216 rev 5 table 130: "Activating DHQC is mandatory to reach this
/// frequency".
#[test]
fn a_fast_clock_has_the_outputs_a_quarter_of_a_cycle_late() {
    at_80_mhz(DHQC);
}

/// Without DHQC, they are not valid in time: half a cycle is 6.25 ns and
/// tvr(OUT) up to 9.5 ns.
#[test]
#[should_panic(expected = "the memory reads Unknown")]
fn a_fast_clock_without_dhqc_has_the_outputs_too_late() {
    at_80_mhz(0);
}

/// Without DQSE nothing drives DQS, and without a mask the data are of an even
/// number of bytes from an even address.
///
/// RM0456 rev 7 table 256: "ADDR[0] is set to 0" and "DLR[0] is set to 1". A
/// read has them so with DQS too.
#[test]
fn data_without_a_mask_are_of_whole_cycles() {
    for strobes in [false, true] {
        let mut b = octal(Kind { strobes, ..DOUBLE });
        let expected: Vec<u8> = (0x204..0x208).map(first_byte).collect();
        b.indirect_read(0x205, 3);
        b.until(TCF);
        b.data_take(1);
        assert_eq!(b.get(reg::SR), TCF);
        assert_eq!(b.indirect_read(0x205, 4), expected);
        b.clean();
    }
    let mut b = octal(DOUBLE);
    let ccr = b.ccr(false) & !DQSE;
    b.write_start(0x304, 3);
    b.set(reg::CCR, ccr).set(reg::AR, 0x305);
    b.pull_dqs();
    b.pass(Time::from_us(1));
    let (dqs, from) = (b.dqs, b.now());
    b.data_send(&[1, 2, 3]).pass(Time::from_us(50));
    // The fourth byte is missing.
    assert_eq!(b.get(reg::SR) & (BUSY | TCF), BUSY);
    b.data_send(&[4]).complete();
    assert_eq!(b.held(0x303, 6), [first_byte(0x303), 1, 2, 3, 4, first_byte(0x308)]);
    assert!(b.edges(dqs, from).is_empty());
}

/// With DQSE, the memory leaves out a byte before an odd address and one after
/// an odd end: DQS is high for them.
///
/// RM0456 rev 7 table 256 has no constraint for a memory with a write mask.
#[test]
fn dqs_masks_the_odd_ends_of_a_write() {
    for is_reversed in [false, true] {
        let mut b = octal(Kind { is_reversed, ..DOUBLE });
        let expected = |address: u32, bytes: &[u8]| {
            let mut all: Vec<_> = (address - 1..address + 7).map(first_byte).collect();
            all[1..=bytes.len()].copy_from_slice(bytes);
            all
        };
        for (address, count) in [(0x401, 1), (0x411, 2), (0x420, 3), (0x431, 4), (0x440, 1)] {
            let bytes = &[0xA1, 0xB2, 0xC3, 0xD4][..count];
            b.indirect_write(address, bytes);
            assert_eq!(b.held(address - 1, 8), expected(address, bytes), "{address:#x}");
            assert_eq!(b.seen(), [(WRITE, address & !1, count)]);
        }
        b.clean();
    }
}

/// The status is read from an even address in whole cycles too.
#[test]
fn polling_reads_on_eight_lines() {
    for kind in [SINGLE, DOUBLE, Kind { is_reversed: true, ..DOUBLE }] {
        let mut b = octal(kind);
        let status = u32::from(first_byte(0x80)) | u32::from(first_byte(0x81)) << 8;
        b.mode(POLLING).set(reg::DLR, 1).set(reg::PIR, 0x10);
        b.set(reg::PSMKR, 0xFFFF).set(reg::PSMAR, status);
        let (ccr, ir) = (b.ccr(true), b.instruction(READ));
        b.or(OCTOSPI1 + reg::CR, APMS);
        b.format(ccr, 6).set(reg::IR, ir).set(reg::AR, 0x80).until(SMF);
        assert_eq!(b.get(reg::DR), status);
        b.clean();
    }
}

/// A read with DQSE needs the memory to strobe it, and takes the data as long
/// after CLK as they come.
#[test]
fn a_read_waits_for_dqs() {
    let mut b = octal(Kind { delay: Time::from_ns(80), ..DOUBLE });
    let expected: Vec<u8> = (0x100..0x120).map(first_byte).collect();
    assert_eq!(b.indirect_read(0x100, 32), expected);
    b.clean();
    let mut b = octal(Kind { strobes: false, ..DOUBLE });
    let ccr = b.ccr(true) | DQSE;
    b.mode(INDIRECT_READ).set(reg::DLR, 3).format(ccr, 6).set(reg::IR, READ);
    b.pull_dqs();
    b.set(reg::AR, 0);
    let what = what(b.stops(Time::from_us(100)));
    assert!(what.contains("does not strobe"), "{what}");
}

/// The data have to be there no later than 0.25 ns after an edge of DQS in
/// range 1, and with it in range 4.
///
/// DS14216 rev 5 table 130, tsr(DQ) and tsf(DQ).
#[test]
fn data_after_their_strobe_are_a_finding() {
    let mut b = octal(Kind { skew: Time::from_ps(1), ..DOUBLE });
    b.mode(INDIRECT_READ).set(reg::DLR, 3);
    let ccr = b.ccr(true);
    b.format(ccr, 6).set(reg::IR, READ).set(reg::AR, 0);
    let (kind, by) = finding(b.stops(Time::from_us(100)));
    assert_eq!(kind, FindingKind::SetupTime);
    assert!(by.contains("DQS"), "{by}");
    let at_80_mhz = |skew| {
        let kind = Kind { skew: Time::from_ps(skew), ..DOUBLE };
        let mut b = octal_on(kind, to_160_mhz(chip(READER)));
        b.mode(INDIRECT_READ).set(reg::DLR, 3);
        let ccr = b.ccr(true);
        b.format(ccr, DHQC | 6).set(reg::IR, READ).set(reg::AR, 0);
        b
    };
    let expected: Vec<u8> = (0..4).map(first_byte).collect();
    let mut b = at_80_mhz(250);
    assert_eq!(b.data_take(4), expected);
    b.clean();
    let (kind, _) = finding(at_80_mhz(251).stops(Time::from_us(100)));
    assert_eq!(kind, FindingKind::SetupTime);
}

/// The STM32U585 takes them later: 0.5 ns after the edge in range 1, and 0.25
/// ns in range 4. The STM32U595 is as the STM32U545.
///
/// DS13086 rev 10 table 144 and DS13633 rev 3 table 139, tsr(DQ) and tsf(DQ).
#[test]
fn the_stm32u585_takes_data_later_after_their_strobe() {
    let (u585, u595) = (crate::stm32u585::device(), crate::stm32u595::device());
    for (device, is_fast, latest) in [(u585, true, 500), (u585, false, 250), (u595, true, 250)] {
        for skew in [latest, latest + 1] {
            let mut mcu = chip_of(device, READER);
            // The OCTOSPIM.
            let enr = mcu.read(AHB2ENR1, Size::Word).unwrap();
            mcu.write(AHB2ENR1, Size::Word, enr | 1 << 21).unwrap();
            let kind = Kind { skew: Time::from_ps(skew), ..DOUBLE };
            let mut b = octal_on(kind, if is_fast { to_160_mhz(mcu) } else { mcu });
            b.mode(INDIRECT_READ).set(reg::DLR, 3);
            let ccr = b.ccr(true);
            let tcr = if is_fast { DHQC | 6 } else { 6 };
            b.format(ccr, tcr).set(reg::IR, READ).set(reg::AR, 0);
            if skew == latest {
                let expected: Vec<u8> = (0..4).map(first_byte).collect();
                assert_eq!(b.data_take(4), expected);
                b.clean();
            } else {
                let (kind, _) = finding(b.stops(Time::from_us(100)));
                assert_eq!(kind, FindingKind::SetupTime);
            }
        }
    }
}

/// In clock mode 3, a command at double transfer rate ends with CLK low as NCS
/// rises, and CLK rises half a cycle later.
///
/// RM0456 rev 7 section 28.4.20 and figure 161: "Because the DTR operations
/// must finish with a falling edge, CLK is low when NCS rises, and CLK rises
/// back up one half of a CLK cycle afterwards."
#[test]
fn clock_mode_3_ends_a_double_rate_command_with_the_clock_low() {
    let mut b = octal(DOUBLE);
    let dcr1 = b.get(reg::DCR1);
    b.set(reg::DCR1, dcr1 | CKMODE).set(reg::DCR2, 3).pass(Time::from_us(1));
    let from = b.now();
    b.indirect_write(0x10, &[1, 2, 3, 4]);
    b.pass(Time::from_us(5));
    assert_eq!(b.held(0x10, 4), [1, 2, 3, 4]);
    let (clk, ncs) = (b.edges(b.clk, from), b.edges(b.ncs, from));
    let rises = ncs[1].0;
    assert_eq!(clk[clk.len() - 2..], [(rises - 2, Level::Low), (rises + 2, Level::High)]);
    assert_eq!(b.indirect_read(0x10, 4), [1, 2, 3, 4]);
    b.clean();
    // ES0587 rev 6 section 2.3.2 has a split read lose a byte at single
    // transfer rate only.
    b.complete().set(reg::DCR3, 3 << 16);
    assert_eq!(b.indirect_read(0x10, 16)[..4], [1, 2, 3, 4]);
    // The write, the first read, and two for the 16 bytes.
    assert_eq!(b.seen().len(), 4);
    b.clean();
}

/// ES0587 rev 6 section 2.3.3: an odd address in OCTOSPI_AR that starts no
/// indirect write, with DQSE set at double transfer rate, corrupts what is
/// written next.
#[test]
fn a_misaligned_address_that_starts_nothing_is_an_erratum() {
    // An aligned one after it.
    let mut b = octal(DOUBLE);
    b.write_start(0x101, 4);
    b.set(reg::AR, 0x100);
    let fault = b.mcu.write(OCTOSPI1 + reg::DR, Size::Word, 0).unwrap_err();
    let (kind, by) = finding(fault);
    assert_eq!(kind, FindingKind::Erratum);
    assert!(by.contains("2.3.3"), "{by}");
    // Memory-mapped mode after it.
    for writes in [false, true] {
        let mut b = octal(DOUBLE);
        b.write_start(0x101, 4);
        b.map_all(0);
        let fault = if writes {
            b.mcu.write(WINDOW, Size::Word, 0).unwrap_err()
        } else {
            b.reads_start(Size::Word, &[0]);
            b.stops(Time::from_us(50))
        };
        assert_eq!(finding(fault).0, FindingKind::Erratum);
    }
    // The write starts, or DQSE is clear.
    let mut b = octal(DOUBLE);
    b.indirect_write(0x101, &[1, 2]);
    b.indirect_write(0x100, &[1, 2]);
    b.clean();
    let mut b = octal(SINGLE);
    b.write_start(0x101, 4);
    b.set(reg::AR, 0x100).data_send(&[1, 2, 3, 4]).complete();
    b.clean();
    // The address is one for a read, with OCTOSPI1 off.
    let mut b = octal(DOUBLE);
    let ccr = b.ccr(true);
    b.set(reg::CR, INDIRECT_READ << 28).set(reg::CCR, ccr).set(reg::AR, 0x101);
    b.map_all(0);
    b.reads(Size::Word, &[0]);
    b.clean();
}

impl Octal {
    /// Have DQS low while nothing drives it.
    fn pull_dqs(&mut self) {
        let dqs = self.dqs;
        let bench = self.bench;
        let pull = self.mcu.sim.build(bench).driver_add(dqs, INTERNAL);
        self.mcu.sim.drive(pull, Drive::PullDown);
    }
}
