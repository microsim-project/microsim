//! The Flexcomm interfaces of the LPC55S69 with the SPI function, against the
//! user manual, UM11126 rev 2.8, and the data sheet, LPC55S6x rev 2.5.

use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};

use crate::bench::{ANACTRL, Bench, SYSCON};
use crate::dma::{BYTES, DMA0, DSTINC, FROM, INTA, SRCINC, TO};

const PRESETCTRLSET1: u32 = SYSCON + 0x124;
const PRESETCTRLCLR1: u32 = SYSCON + 0x144;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLSET1: u32 = SYSCON + 0x224;
const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const HSLSPICLKSEL: u32 = SYSCON + 0x2D0;
const FCCLKSEL0: u32 = SYSCON + 0x2B0;
const FROHFDIV: u32 = SYSCON + 0x388;
const FC0_BIT: u32 = 1 << 11;
const HS_SPI_BIT: u32 = 1 << 28;

const FC0: u32 = 0x4008_6000;
const FC8: u32 = 0x4009_F000;
const CFG: u32 = FC0 + 0x400;
const DLY: u32 = FC0 + 0x404;
const STAT: u32 = FC0 + 0x408;
const INTENSET: u32 = FC0 + 0x40C;
const INTENCLR: u32 = FC0 + 0x410;
const DIV: u32 = FC0 + 0x424;
const INTSTAT: u32 = FC0 + 0x428;
const FIFOCFG: u32 = FC0 + 0xE00;
const FIFOSTAT: u32 = FC0 + 0xE04;
const FIFOTRIG: u32 = FC0 + 0xE08;
const FIFOINTENSET: u32 = FC0 + 0xE10;
const FIFOINTENCLR: u32 = FC0 + 0xE14;
const FIFOINTSTAT: u32 = FC0 + 0xE18;
const FIFOWR: u32 = FC0 + 0xE20;
const FIFORD: u32 = FC0 + 0xE30;
const FIFORDNOPOP: u32 = FC0 + 0xE40;
const FIFOSIZE: u32 = FC0 + 0xE48;
const PSELID: u32 = FC0 + 0xFF8;
const PID: u32 = FC0 + 0xFFC;

/// CFG (table 655).
const ENABLE: u32 = 1;
const MASTER: u32 = 1 << 2;
const LSBF: u32 = 1 << 3;
const CPHA: u32 = 1 << 4;
const CPOL: u32 = 1 << 5;
const LOOP: u32 = 1 << 7;
const SPOL0: u32 = 1 << 8;

/// STAT (table 657).
const SSA: u32 = 1 << 4;
const SSD: u32 = 1 << 5;
const STALLED: u32 = 1 << 6;
const ENDTRANSFER: u32 = 1 << 7;
const MSTIDLE: u32 = 1 << 8;

/// FIFOSTAT (table 663).
const TXERR: u32 = 1;
const RXERR: u32 = 1 << 1;
const RXNOTEMPTY: u32 = 1 << 6;

/// FIFOWR (table 668): SSEL0 alone, and the others.
const SSEL0: u32 = 0xE << 16;
const SSEL1: u32 = 0xD << 16;
const EOT: u32 = 1 << 20;
const EOF: u32 = 1 << 21;
const RXIGNORE: u32 = 1 << 22;
const TXIGNORE: u32 = 1 << 23;
const EIGHT: u32 = 7 << 24;

/// FIFORD (table 669).
const SOT: u32 = 1 << 20;

const SCK_PIN: &str = "PIO0_28";
const MOSI_PIN: &str = "PIO0_29";
const MISO_PIN: &str = "PIO0_30";
const SSEL0_PIN: &str = "PIO0_31";
const SSEL1_PIN: &str = "PIO1_0";
const DIGIMODE: u32 = 1 << 8;

/// A DIV with which half a period of SCK is 5 us of the 12 MHz FRO.
const SLOW: u32 = 119;
const HALF_US: u64 = 5;

/// `count` halves of a period of SCK.
fn halves(count: u64) -> Time {
    Time::from_us(count * HALF_US)
}

/// A chip whose Flexcomm 0 is an SPI with its clocks, from the 12 MHz FRO, and
/// pins, both FIFOs, `cfg` in CFG and [`SLOW`] in DIV. It is disabled.
fn disabled(cfg: u32) -> Bench {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET0, 1 << 13);
    b.write(AHBCLKCTRLSET1, FC0_BIT);
    b.write(FCCLKSEL0, 2);
    for pin in [28, 29, 30, 31, 32] {
        b.write(0x4000_1000 + 4 * pin, DIGIMODE | 1);
    }
    b.write(PSELID, 2);
    b.write(FIFOCFG, 3);
    b.write(DIV, SLOW);
    b.write(CFG, cfg);
    b
}

/// A master, and the driver of its MISO, which is low.
fn master(cfg: u32) -> (Bench, DriverId) {
    let mut b = disabled(cfg | MASTER);
    let miso = b.driver_add(MISO_PIN);
    b.drive(miso, Drive::Low);
    b.write(CFG, cfg | MASTER | ENABLE);
    b.wait(Time::from_us(10)).unwrap();
    (b, miso)
}

/// The changes of `pad` from `start` on, each with the halves of a period of
/// SCK from `start` to it.
fn changes(b: &Bench, pad: &str, start: Time) -> Vec<(u64, Level)> {
    let net = b.0.pad(pad).unwrap();
    let changes = b.0.sim.nets().changes_in(net, start..);
    let half = halves(1).as_ps();
    changes
        .map(|change| {
            let after = (change.time - start).as_ps();
            assert!((after + 1000) % half < 2000, "{pad} changes {after} ps after the start");
            ((after + 1000) / half, change.to)
        })
        .collect()
}

/// When SSEL0 was last asserted.
fn start_of(b: &Bench) -> Time {
    let net = b.0.pad(SSEL0_PIN).unwrap();
    let mut changes = b.0.sim.nets().changes_in(net, Time::ZERO..);
    changes.rfind(|change| change.to == Low).expect("SSEL0 was asserted").time
}

/// The halves at which SCK changes, from when SSEL0 was asserted.
fn sck(b: &Bench) -> Vec<u64> {
    changes(b, SCK_PIN, start_of(b)).into_iter().map(|(at, _)| at).collect()
}

/// When SSEL0 is released.
fn released(b: &Bench) -> u64 {
    let changes = changes(b, SSEL0_PIN, start_of(b));
    changes.into_iter().find(|&(_, to)| to == High).expect("it is released").0
}

use Level::{High, Low, Unknown};

/// Tables 598 and 599, 654 and 662.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET1, FC0_BIT);
    b.write(PSELID, 2);
    for (register, value) in [
        (PSELID, 0x0010_20F2),
        (PID, 0xE020_1200),
        (CFG, 0),
        (DLY, 0),
        (STAT, MSTIDLE),
        (INTENSET, 0),
        (DIV, 0),
        (INTSTAT, 0),
        // "FIFO is configured as 8 entries of 16 bits."
        (FIFOCFG, 0x10),
        (FIFOSTAT, 0x30),
        (FIFOTRIG, 0),
        (FIFOINTENSET, 0),
        (FIFOINTENCLR, 0),
        (FIFOINTSTAT, 0),
        (FIFOSIZE, 8),
    ] {
        assert_eq!(b.read(register), value, "{register:#x}");
    }
}

/// Figure 115 and table 673: with CPHA 0, MOSI has the first bit from the
/// assertion of the select on, SCK has its first edge a period later, and MOSI
/// changes at the edges back to rest. The select is released half a period
/// after the last.
#[test]
fn a_frame_goes_out_as_the_mode_says() {
    for (cfg, active, rest) in [(0, High, Low), (CPOL, Low, High)] {
        let (mut b, _) = master(cfg);
        assert_eq!((b.level(SCK_PIN), b.level(SSEL0_PIN)), (rest, High));
        b.write(FIFOWR, EIGHT | EOT | SSEL0 | 0xA6);
        b.wait(halves(30)).unwrap();
        let start = start_of(&b);
        let clock: Vec<_> = (2..18).map(|n| (n, if n % 2 == 0 { active } else { rest })).collect();
        assert_eq!(changes(&b, SCK_PIN, start), clock);
        // 1010_0110.
        let data = [(0, High), (3, Low), (5, High), (7, Low), (11, High), (15, Low), (17, Unknown)];
        assert_eq!(changes(&b, MOSI_PIN, start), data);
        assert_eq!(released(&b), 18);
        assert_eq!(b.findings(), []);
    }
}

/// Figure 115 and table 673: with CPHA 1, MOSI changes at the edges away from
/// rest.
#[test]
fn with_cpha_a_frame_changes_at_the_leading_edges() {
    for (cfg, active, rest) in [(CPHA, High, Low), (CPHA | CPOL, Low, High)] {
        let (mut b, _) = master(cfg);
        b.write(FIFOWR, EIGHT | EOT | SSEL0 | 0xA6);
        b.wait(halves(30)).unwrap();
        let start = start_of(&b);
        let clock: Vec<_> = (2..18).map(|n| (n, if n % 2 == 0 { active } else { rest })).collect();
        assert_eq!(changes(&b, SCK_PIN, start), clock);
        let data = [(2, High), (4, Low), (6, High), (8, Low), (12, High), (16, Low), (18, Unknown)];
        assert_eq!(changes(&b, MOSI_PIN, start), data);
        assert_eq!(released(&b), 18);
    }
}

/// Table 655, LSBF, and table 668, LEN: "0x3 = Data transfer is 4 bits in
/// length", up to 16.
#[test]
fn a_frame_has_the_length_and_the_order_that_are_set() {
    for (cfg, bits, data, sent) in [
        (0, 4, 0xFFF5, "0101"),
        (LSBF, 4, 0xFFF5, "1010"),
        (0, 16, 0xA501, "1010010100000001"),
        (LSBF, 16, 0xA501, "1000000010100101"),
        (LSBF, 9, 0x101, "100000001"),
    ] {
        let (mut b, _) = master(cfg | LOOP);
        b.write(FIFOWR, (bits - 1) << 24 | EOT | SSEL0 | data);
        b.wait(halves(40)).unwrap();
        let (start, net) = (start_of(&b), b.0.pad(MOSI_PIN).unwrap());
        // At the edges that capture it.
        let level = |n: u64| b.0.sim.nets().level_at(net, start + halves(2 + 2 * n));
        let seen: String =
            (0..u64::from(bits)).map(|n| if level(n) == High { '1' } else { '0' }).collect();
        assert_eq!(seen, sent);
        assert_eq!(sck(&b).len(), 2 * bits as usize);
        // Loopback: "connects transmit and receive data connected together".
        assert_eq!(b.read(FIFORD) & 0xFFFF, data & ((1 << bits) - 1));
    }
}

/// Table 660: "the value 0 results in FCLK/1, the value 1 results in FCLK/2",
/// with an even duty also where the divider is odd.
#[test]
fn sck_runs_at_the_function_clock_by_div_and_1() {
    for div in [0, 1, 2, 11] {
        let (mut b, _) = master(0);
        b.write(DIV, div);
        b.write(FIFOWR, EIGHT | EOT | SSEL0);
        b.wait(Time::from_us(50)).unwrap();
        let net = b.0.pad(SCK_PIN).unwrap();
        let edges: Vec<_> =
            b.0.sim.nets().changes_in(net, start_of(&b)..).map(|edge| edge.time).collect();
        assert_eq!(edges.len(), 16);
        let half = u64::from(div + 1) * 1_000_000_000_000 / 24_000_000;
        for two in edges.windows(2) {
            assert!((two[1] - two[0]).as_ps().abs_diff(half) < 100, "DIV of {div}");
        }
    }
}

/// Table 673: the data is captured at the leading edge, or with CPHA at the one
/// that follows. Table 669.
#[test]
fn a_master_captures_miso_at_the_edge_of_its_mode() {
    for (cfg, capture) in [(0, 2), (CPHA, 3)] {
        let (mut b, miso) = master(cfg);
        b.write(FIFOWR, EIGHT | EOT | SSEL0);
        // 1100_1010, each bit for a tenth around the edge that captures it.
        let start = b.0.now();
        for (n, bit) in [1, 1, 0, 0, 1, 0, 1, 0].into_iter().enumerate() {
            let edge = start + halves(capture + 2 * n as u64);
            b.0.advance_to(edge - Time::from_ns(500)).unwrap();
            b.drive(miso, if bit == 1 { Drive::High } else { Drive::Low });
            b.0.advance_to(edge + Time::from_ns(500)).unwrap();
            b.drive(miso, if bit == 1 { Drive::Low } else { Drive::High });
            // It is there from the edge that captures its last bit.
            assert_eq!(b.read(FIFOSTAT) & RXNOTEMPTY != 0, n == 7);
        }
        // Only SSEL0 was asserted, and it is the first data of the transfer.
        assert_eq!(b.read(FIFORDNOPOP), SOT | SSEL0 | 0xCA);
        assert_eq!(b.read(FIFORD), SOT | SSEL0 | 0xCA);
        assert_eq!(b.read(FIFOSTAT) & RXNOTEMPTY, 0);
        assert_eq!(b.findings(), []);
    }
}

/// Table 668, EOT, and section 34.7.7: frames without it follow each other with
/// the select asserted. SOT is only with the first (table 669).
#[test]
fn frames_follow_each_other_until_the_end_of_the_transfer() {
    for cfg in [0, CPHA] {
        let (mut b, _) = master(cfg | LOOP);
        for data in [0x12, 0x34, EOT | 0x56] {
            b.write(FIFOWR, EIGHT | SSEL0 | data);
        }
        b.wait(halves(80)).unwrap();
        assert_eq!(sck(&b), (2..50).collect::<Vec<_>>());
        assert_eq!(released(&b), 50);
        for data in [SOT | 0x12, 0x34, 0x56] {
            assert_eq!(b.read(FIFORD), SSEL0 | data);
        }
    }
}

/// Figures 116 to 118 and table 656, for both phases.
#[test]
fn the_delays_are_periods_of_sck() {
    for cfg in [0, CPHA] {
        // PRE_DELAY 2 and POST_DELAY 1.
        let (mut b, _) = master(cfg);
        b.write(DLY, 1 << 4 | 2);
        b.write(FIFOWR, EIGHT | EOT | RXIGNORE | SSEL0);
        b.wait(halves(40)).unwrap();
        assert_eq!(sck(&b), (6..22).collect::<Vec<_>>());
        assert_eq!(released(&b), 24);
        // FRAME_DELAY 2, with EOF also before the release of the select.
        let (mut b, _) = master(cfg);
        b.write(DLY, 2 << 8);
        b.write(FIFOWR, EIGHT | EOF | RXIGNORE | SSEL0);
        b.write(FIFOWR, EIGHT | EOF | EOT | RXIGNORE | SSEL0);
        b.wait(halves(60)).unwrap();
        assert_eq!(sck(&b), (2..18).chain(22..38).collect::<Vec<_>>());
        assert_eq!(released(&b), 42);
        // And without EOF, there is none.
        b.write(FIFOWR, EIGHT | RXIGNORE | SSEL0);
        b.write(FIFOWR, EIGHT | EOT | RXIGNORE | SSEL0);
        b.wait(halves(60)).unwrap();
        assert_eq!(released(&b), 34);
        // "The minimum time that SSEL is de-asserted is" TRANSFER_DELAY + 1.
        for delay in [0, 1, 15] {
            let (mut b, _) = master(cfg);
            b.write(DLY, delay << 12);
            let start = b.0.now();
            b.write(FIFOWR, EIGHT | EOT | RXIGNORE | SSEL0);
            b.write(FIFOWR, EIGHT | EOT | RXIGNORE | SSEL0);
            b.wait(halves(80)).unwrap();
            let net = b.0.pad(SSEL0_PIN).unwrap();
            let edges: Vec<_> =
                b.0.sim.nets().changes_in(net, start..).map(|edge| edge.time).collect();
            assert_eq!(edges.len(), 4);
            let high = (edges[2] - edges[1]).as_ps();
            assert!(high.abs_diff(halves(2 * u64::from(delay + 1)).as_ps()) < 1000);
        }
    }
}

/// Section 34.7.8: "A stall for master transmit data can happen in modes 0 and
/// 2 when SCK cannot be returned to the rest state until the MSB of the next
/// data frame can be driven on MOSI", figure 119, and table 657.
#[test]
fn a_master_without_more_data_stalls_before_the_last_edge() {
    let (mut b, _) = master(0);
    b.write(FIFOWR, EIGHT | RXIGNORE | SSEL0 | 0xFE);
    b.wait(halves(16)).unwrap();
    assert_eq!(b.read(STAT) & (STALLED | MSTIDLE), 0);
    b.wait(halves(14)).unwrap();
    assert_eq!(b.read(STAT) & (STALLED | MSTIDLE), STALLED);
    assert_eq!((b.level(SCK_PIN), b.level(MOSI_PIN), b.level(SSEL0_PIN)), (High, Low, Low));
    b.write(FIFOWR, EIGHT | EOT | RXIGNORE | SSEL0 | 0x80);
    b.wait(Time::from_ns(200)).unwrap();
    assert_eq!((b.level(SCK_PIN), b.level(MOSI_PIN)), (Low, High));
    assert_eq!(b.read(STAT) & STALLED, 0);
    b.wait(halves(40)).unwrap();
    assert_eq!(b.level(SSEL0_PIN), High);
    let net = b.0.pad(SCK_PIN).unwrap();
    assert_eq!(b.0.sim.nets().changes_in(net, start_of(&b)..).count(), 32);
    assert_eq!(b.read(STAT) & MSTIDLE, MSTIDLE);
}

/// Section 34.7.8: "a transmitter stall will not happen in modes 1 and 3".
#[test]
fn with_cpha_a_master_without_more_data_ends_the_frame() {
    let (mut b, _) = master(CPHA);
    b.write(FIFOWR, EIGHT | SSEL0 | 0xFE);
    b.wait(halves(30)).unwrap();
    assert_eq!(b.read(STAT) & (STALLED | MSTIDLE), MSTIDLE);
    assert_eq!((b.level(SCK_PIN), b.level(MOSI_PIN), b.level(SSEL0_PIN)), (Low, Low, Low));
    assert_eq!(b.read(FIFORD), SOT | SSEL0);
    b.write(FIFOWR, EIGHT | EOT | SSEL0 | 0x80);
    b.wait(halves(40)).unwrap();
    assert_eq!(b.read(FIFORD), SSEL0);
    assert_eq!(b.level(SSEL0_PIN), High);
}

/// Section 34.7.8: a full receive FIFO stalls the master before the edge that
/// captures the last bit. "Use the RXIGNORE control bit setting to avoid the
/// need to read the received data."
#[test]
fn a_full_receive_fifo_stalls_the_master() {
    for (cfg, edges, rests) in [(0, 14, Low), (CPHA, 15, High)] {
        let (mut b, _) = master(cfg | LOOP);
        for data in 0..8 {
            b.write(FIFOWR, EIGHT | SSEL0 | data);
        }
        b.wait(halves(40)).unwrap();
        b.write(FIFOWR, EIGHT | EOT | SSEL0 | 8);
        b.wait(halves(200)).unwrap();
        assert_eq!(b.read(FIFOSTAT) >> 16, 8);
        assert_eq!((b.read(STAT) & STALLED, b.level(SCK_PIN)), (STALLED, rests));
        assert_eq!(sck(&b).len(), 8 * 16 + edges);
        assert_eq!(b.read(FIFORD), SOT | SSEL0);
        b.wait(halves(20)).unwrap();
        assert_eq!(b.read(STAT) & STALLED, 0);
        for data in 1..9 {
            assert_eq!(b.read(FIFORD) & 0xFF, data);
        }
        assert_eq!((b.read(FIFOSTAT) & RXERR, b.level(SSEL0_PIN)), (0, High));
    }
    let (mut b, _) = master(0);
    for _ in 0..3 {
        for _ in 0..8 {
            b.write(FIFOWR, EIGHT | EOT | RXIGNORE | SSEL0);
        }
        b.wait(halves(200)).unwrap();
    }
    assert_eq!((b.read(FIFOSTAT), b.read(STAT) & MSTIDLE), (0x30, MSTIDLE));
    // SOT is for "the first data after the SSELs went from de-asserted to
    // asserted" (table 669).
    b.write(FIFOWR, EIGHT | RXIGNORE | SSEL0);
    b.write(FIFOWR, EIGHT | EOT | SSEL0);
    b.wait(halves(60)).unwrap();
    assert_eq!(b.read(FIFORD), SSEL0);
}

/// Table 657, ENDTRANSFER: "as if the EOT flag had been set prior to the last
/// transmission". "The bit is cleared when the transmitter becomes idle".
#[test]
fn endtransfer_ends_a_transfer() {
    for cfg in [0, CPHA] {
        let (mut b, _) = master(cfg);
        // Outside of a transfer there is nothing to end.
        b.write(STAT, ENDTRANSFER);
        assert_eq!(b.read(STAT), MSTIDLE);
        b.write(DLY, 1 << 8);
        b.write(FIFOWR, EIGHT | RXIGNORE | SSEL0);
        b.wait(halves(30)).unwrap();
        assert_eq!(b.level(SSEL0_PIN), Low);
        b.write(STAT, ENDTRANSFER);
        assert_eq!(b.read(STAT) & ENDTRANSFER, ENDTRANSFER);
        // The last edge, half a period and FRAME_DELAY.
        b.wait(halves(2)).unwrap();
        assert_eq!(b.level(SSEL0_PIN), Low);
        b.wait(halves(2)).unwrap();
        assert_eq!(b.level(SSEL0_PIN), High);
        b.wait(halves(4)).unwrap();
        assert_eq!(b.read(STAT) & (ENDTRANSFER | MSTIDLE), MSTIDLE);
        // In a frame it waits for the end of that.
        b.write(FIFOWR, EIGHT | RXIGNORE | SSEL0);
        b.write(FIFOWR, EIGHT | EOT | RXIGNORE | SSEL0);
        b.wait(halves(5)).unwrap();
        b.write(STAT, ENDTRANSFER);
        b.wait(halves(60)).unwrap();
        assert_eq!(sck(&b).len(), 16);
        assert_eq!(b.read(FIFOSTAT), 0x30);
    }
}

/// Table 657, SSA and SSD, tables 658 to 661.
#[test]
fn the_selects_and_the_idle_master_request_interrupts() {
    let (mut b, _) = master(0);
    assert_eq!(b.read(STAT), MSTIDLE);
    b.write(INTENSET, SSA);
    b.write(INTENSET, SSD);
    assert_eq!((b.read(INTENSET), b.read(INTSTAT)), (SSA | SSD, 0));
    b.write(FIFOWR, EIGHT | EOT | RXIGNORE | SSEL0);
    assert_eq!(b.read(STAT) & MSTIDLE, 0);
    b.wait(halves(2)).unwrap();
    // PERINT.
    assert_eq!((b.read(FIFOSTAT) & 1 << 3, b.read(FIFOINTSTAT)), (1 << 3, 1 << 4));
    // "Reading the register clears the bits."
    assert_eq!((b.read(INTSTAT), b.read(INTSTAT)), (SSA, 0));
    b.wait(halves(30)).unwrap();
    assert_eq!(b.read(STAT), SSD | MSTIDLE);
    b.write(INTENCLR, SSD);
    assert_eq!((b.read(INTSTAT), b.read(FIFOINTSTAT)), (0, 0));
    b.write(STAT, SSD);
    assert_eq!(b.read(STAT), MSTIDLE);
    b.write(INTENSET, MSTIDLE);
    assert_eq!((b.read(INTSTAT), b.read(FIFOINTSTAT)), (MSTIDLE, 1 << 4));
}

/// Tables 664 to 667.
#[test]
fn the_fifo_levels_request_interrupts() {
    let (mut b, _) = master(LOOP);
    // TXLVL at 1 and RXLVL at 1.
    b.write(FIFOTRIG, 1 << 16 | 1 << 8 | 3);
    b.write(FIFOINTENSET, 0xC);
    assert_eq!(b.read(FIFOINTSTAT), 1 << 2);
    for _ in 0..4 {
        b.write(FIFOWR, EIGHT | SSEL0);
    }
    b.wait(halves(10)).unwrap();
    // One is on its way out.
    assert_eq!((b.read(FIFOSTAT) >> 8 & 0x1F, b.read(FIFOINTSTAT)), (3, 0));
    b.wait(halves(16)).unwrap();
    assert_eq!(b.read(FIFOINTSTAT), 0);
    b.wait(halves(14)).unwrap();
    assert_eq!(b.read(FIFOINTSTAT), 1 << 3 | 1 << 2);
}

/// Section 34.6.15: "half-word writes to just the control bits (offset 0xE22)
/// and does not push anything". "Word writes with the upper half-word of 0,
/// byte writes or half-word writes to FIFOWR will push the data and the current
/// control bits".
#[test]
fn fifowr_takes_data_and_control_bits_apart() {
    let (mut b, _) = master(LOOP);
    b.0.write(FIFOWR + 2, Size::Half, (EIGHT | SSEL0) >> 16).unwrap();
    assert_eq!(b.read(FIFOSTAT), 0x30);
    b.0.write(FIFOWR, Size::Byte, 0x12).unwrap();
    b.0.write(FIFOWR, Size::Half, 0x34).unwrap();
    // "A 0 written to the upper half-word will not modify the control
    // settings."
    b.0.write(FIFOWR + 2, Size::Half, 0).unwrap();
    b.write(FIFOWR, 0x56);
    b.0.write(FIFOWR + 2, Size::Half, (11 << 24 | EOT | SSEL0) >> 16).unwrap();
    b.0.write(FIFOWR, Size::Half, 0x789).unwrap();
    b.wait(halves(90)).unwrap();
    assert_eq!(sck(&b).len(), 3 * 16 + 24);
    for data in [SOT | 0x12, 0x34, 0x56, 0x789] {
        assert_eq!(b.read(FIFORD), SSEL0 | data);
    }
}

/// Tables 655 and 668: each select has its own pin and polarity.
#[test]
fn the_control_bits_choose_the_select() {
    let (mut b, _) = master(SPOL0);
    assert_eq!((b.level(SSEL0_PIN), b.level(SSEL1_PIN)), (Low, High));
    b.write(FIFOWR, EIGHT | EOT | RXIGNORE | SSEL0);
    b.wait(halves(5)).unwrap();
    assert_eq!((b.level(SSEL0_PIN), b.level(SSEL1_PIN)), (High, High));
    b.wait(halves(30)).unwrap();
    b.write(FIFOWR, EIGHT | EOT | SSEL1);
    b.wait(halves(5)).unwrap();
    assert_eq!((b.level(SSEL0_PIN), b.level(SSEL1_PIN)), (Low, Low));
    b.wait(halves(30)).unwrap();
    // "Representation of the 4 SSELs in a register is always active low"
    // (section 34.7.5).
    assert_eq!(b.read(FIFORD), SOT | SSEL1);
    assert_eq!((b.level(SSEL0_PIN), b.level(SSEL1_PIN)), (Low, High));
}

/// Table 652: SCK, MOSI and the selects are "driven whenever the master bit in
/// CFG equals 1, regardless of the state of the enable bit". Table 655, ENABLE.
#[test]
fn a_master_drives_its_lines_while_it_is_disabled() {
    let mut b = disabled(0);
    assert_eq!([SCK_PIN, SSEL0_PIN, MISO_PIN].map(|pin| b.level(pin)), [Level::Floating; 3]);
    b.write(CFG, MASTER | CPOL);
    assert_eq!([SCK_PIN, SSEL0_PIN].map(|pin| b.level(pin)), [High; 2]);
    // What is written waits.
    b.write(FIFOWR, EIGHT | RXIGNORE | SSEL0);
    b.wait(halves(10)).unwrap();
    assert_eq!(b.level(SSEL0_PIN), High);
    b.write(CFG, MASTER | CPOL | ENABLE);
    b.wait(halves(5)).unwrap();
    assert_eq!(b.level(SSEL0_PIN), Low);
    // "The internal state machine and counters are reset."
    b.write(CFG, MASTER | CPOL);
    b.wait(Time::from_us(1)).unwrap();
    assert_eq!([SCK_PIN, SSEL0_PIN].map(|pin| b.level(pin)), [High; 2]);
    assert_eq!(b.read(STAT) & (MSTIDLE | STALLED), MSTIDLE);
}

/// Table 652: SCK, MOSI, MISO and the selects have a pin.
#[test]
fn a_reset_of_the_interface_releases_its_lines() {
    let (mut b, miso) = master(CPOL);
    b.write(FIFOWR, EIGHT | SSEL0);
    b.wait(halves(5)).unwrap();
    b.drive(miso, Drive::HighZ);
    b.write(PRESETCTRLSET1, FC0_BIT);
    b.write(PRESETCTRLCLR1, FC0_BIT);
    b.wait(halves(5)).unwrap();
    for pin in [SCK_PIN, MOSI_PIN, SSEL0_PIN] {
        assert_eq!(b.level(pin), Level::Floating, "{pin}");
    }
    // The USART is there with the function clock as it is, not twice.
    let rxd = b.driver_add(MOSI_PIN);
    b.drive(rxd, Drive::High);
    b.write(PSELID, 1);
    b.write(FC0 + 0x20, 11);
    b.write(FC0 + 0x28, 9);
    b.write(FIFOCFG, 3);
    b.write(FC0, 1 << 2 | 1);
    let start = b.0.now();
    b.write(FIFOWR, 0x55);
    b.wait(Time::from_us(200)).unwrap();
    let net = b.0.pad(MISO_PIN).unwrap();
    let edges: Vec<_> = b.0.sim.nets().changes_in(net, start..).map(|edge| edge.time).collect();
    // The first is that of the pin, which had floated.
    let bit = (edges[2] - edges[1]).as_ps();
    assert!(bit.abs_diff(10_000_000) < 1000, "{bit} ps");
}

/// Table 662: DMATX, "Generate a DMA request for the transmit function if the
/// FIFO is not full", and DMARX, "if the FIFO is not empty". Unlike table 632
/// of the USART, table 655 does not have ENABLE turn the requests off.
#[test]
fn the_dma_fills_and_empties_the_fifos() {
    let mut b = disabled(MASTER | LOOP);
    b.dma_on();
    for n in 0..5 {
        b.write(FROM + 4 * n, 0x0403_0201 + 0x0404_0404 * n);
    }
    b.0.write(FIFOWR + 2, Size::Half, (EIGHT | SSEL0) >> 16).unwrap();
    // The channels of the requests of Flexcomm 0 (table 415).
    let (rx, tx) = (4, 5);
    b.requests_serve(tx, [FROM + 19, FIFOWR], BYTES | SRCINC, 20);
    b.requests_serve(rx, [FIFORD, TO + 19], BYTES | DSTINC, 20);
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!((b.transfers_left(tx), b.transfers_left(rx)), (20, 20));
    b.write(FIFOCFG, 3 | 1 << 12 | 1 << 13);
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!((b.transfers_left(tx), b.transfers_left(rx)), (12, 20));
    b.write(CFG, MASTER | LOOP | ENABLE);
    b.wait(halves(20 * 17)).unwrap();
    assert_eq!(b.read(DMA0 + INTA), 1 << tx | 1 << rx);
    for n in 0..5 {
        assert_eq!(b.read(TO + 4 * n), 0x0403_0201 + 0x0404_0404 * n);
    }
}

/// Table 652 and section 34.7.5: the slave selects of a master, and table 668
/// and section 34.6.2, for what the model does not have.
#[test]
fn what_the_manual_leaves_open_is_a_fault() {
    let run = |cfg: u32, writes: &[(u32, u32)]| {
        let (mut b, _) = master(cfg);
        for &(register, value) in writes {
            if let Err(fault) = b.0.write(register, Size::Word, value) {
                return fault.to_string();
            }
        }
        b.wait(halves(60)).unwrap_err().to_string()
    };
    let frame = EIGHT | EOT | RXIGNORE | SSEL0;
    for (writes, why) in [
        (&[(FIFOWR, 0x12)][..], "before any control bits"),
        (&[(FIFOWR, 2 << 24 | SSEL0)], "a reserved LEN"),
        (&[(FIFOWR, frame | 1 << 28)], "reserved bit"),
        (&[(FIFOWR, frame | TXIGNORE)], "not of the upper half"),
        (&[(FIFOWR, EIGHT | EOT | 0xF << 16)], "asserts no slave select"),
        (&[(FIFOWR, EIGHT | RXIGNORE | SSEL0), (FIFOWR, EIGHT | SSEL1)], "without EOT"),
        (&[(FIFOWR, frame), (FIFOCFG, 1), (FIFOWR, EIGHT | EOT | SSEL0)], "ENABLERX"),
        (&[(FIFOCFG, 2), (FIFOWR, frame)], "ENABLETX"),
        (&[(FIFORD, 0)], "only read"),
        (&[(FIFOCFG, 1 << 14 | 3)], "WAKETX"),
        (&[(FIFOCFG, 1 << 15 | 3)], "WAKERX"),
        (&[(CFG, MASTER | ENABLE | 1 << 6)], "reserved bit"),
        (&[(DIV, 1 << 16)], "reserved bit"),
    ] {
        let fault = run(0, writes);
        assert!(fault.contains(why), "{fault}, not {why}");
    }
    // During a transfer.
    for (register, value, why) in [(CFG, MASTER | ENABLE | LSBF, "CFG"), (DIV, 1, "DLY or DIV")] {
        let (mut b, _) = master(0);
        b.write(FIFOWR, frame);
        b.wait(halves(5)).unwrap();
        let fault = b.refusal(register, value);
        assert!(fault.contains(why), "{fault}");
    }
    let (mut b, _) = master(0);
    assert!(b.0.read(FIFORD, Size::Word).unwrap_err().to_string().contains("no data"));
    assert!(b.0.write(CFG, Size::Byte, 1).unwrap_err().to_string().contains("less than a word"));
}

/// LPC55S6x rev 2.5 table 36: tDS of 5 ns.
#[test]
fn miso_that_changes_just_before_its_capture_is_a_finding() {
    for (early, findings) in [(2, 1), (7, 0)] {
        let (mut b, miso) = master(0);
        b.0.sim.allow(FindingKind::SetupTime);
        b.write(FIFOWR, EIGHT | EOT | SSEL0);
        b.wait(halves(1)).unwrap();
        let edge = start_of(&b) + halves(2);
        b.0.advance_to(edge - Time::from_us(1)).unwrap();
        b.drive_at(miso, vec![(edge - Time::from_ns(early), Drive::High)]);
        b.wait(halves(30)).unwrap();
        assert_eq!(b.findings().len(), findings);
        assert_eq!(b.read(FIFORD) & 0xFF, 0xFF);
    }
}

/// A MISO that nothing drives has no level, and is only a finding for a frame
/// that keeps what it receives.
#[test]
fn a_master_that_reads_a_floating_miso_is_a_finding() {
    let mut b = disabled(MASTER);
    b.write(CFG, MASTER | ENABLE);
    b.wait(Time::from_us(1)).unwrap();
    b.write(FIFOWR, EIGHT | EOT | RXIGNORE | SSEL0);
    b.wait(halves(40)).unwrap();
    b.write(FIFOWR, EIGHT | EOT | SSEL0);
    assert!(b.wait(halves(40)).is_err());
    assert_eq!(b.findings(), [(FindingKind::FloatingInput, "SPI0")]);
}

/// Table 335, DIGIMODE: the lines that a slave needs to read.
#[test]
fn a_slave_with_a_pin_that_does_not_read_is_a_finding() {
    for (pin, selects) in [(31, false), (28, true), (29, true)] {
        let (mut b, master) = slave(0);
        b.0.sim.allow(FindingKind::InputDisabled);
        b.write(0x4000_1000 + 4 * pin, 1);
        b.write(FIFOWR, EIGHT | SSEL0);
        assert_eq!(b.findings().is_empty(), selects);
        master.select(&mut b, true);
        master.bits(&mut b, 0, 8);
        assert_eq!(b.findings()[0], (FindingKind::InputDisabled, "SPI0"));
    }
}

/// Sections 34.3 and 7.15.5 of the manual and the data sheet: 32 Mbit/s for a
/// master, and 50 Mbit/s for the high-speed one (sections 11.11 and 11.12).
#[test]
fn a_clock_above_the_limit_is_a_finding() {
    // 96 MHz by 2 for Flexcomm 0, and the main clock of 12 MHz for the other.
    let (mut b, _) = master(0);
    b.write(AHBCLKCTRLSET2, 1 << 27);
    b.write(ANACTRL + 0x10, 0x0080_D01A | 1 << 30);
    b.write(FROHFDIV, 1);
    b.write(FCCLKSEL0, 3);
    b.write(DIV, 1);
    b.write(FIFOWR, EIGHT | EOT | RXIGNORE | SSEL0);
    b.wait(halves(40)).unwrap();
    assert_eq!(b.findings(), []);
    b.write(DIV, 0);
    b.write(FIFOWR, EIGHT | EOT | RXIGNORE | SSEL0);
    assert!(b.wait(halves(40)).is_err());
    assert_eq!(b.findings(), [(FindingKind::SpeedGrade, "the clock of an SPI")]);

    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET2, HS_SPI_BIT | 1 << 27);
    b.write(ANACTRL + 0x10, 0x0080_D01A | 1 << 30);
    b.write(FROHFDIV, 1);
    b.write(HSLSPICLKSEL, 3);
    high_speed_on(&mut b);
    b.wait(halves(1)).unwrap();
    b.write(FC8 + 0xE20, EIGHT | EOT | RXIGNORE | SSEL0);
    b.wait(halves(40)).unwrap();
    assert_eq!(b.findings(), []);
    b.write(FROHFDIV, 0);
    b.write(FC8 + 0xE20, EIGHT | EOT | RXIGNORE | SSEL0);
    assert!(b.wait(halves(40)).is_err());
    assert_eq!(b.findings(), [(FindingKind::SpeedGrade, "the clock of the high-speed SPI")]);
}

/// Have Flexcomm 8 be a master with both FIFOs, at the rate of its function
/// clock.
fn high_speed_on(b: &mut Bench) {
    b.write(FC8 + 0xFF8, 2);
    b.write(FC8 + 0xE00, 3);
    b.write(FC8 + 0x400, MASTER | ENABLE);
}

/// Table 654: SPI8 is the high-speed SPI. Section 34.4 names its pins.
#[test]
fn the_high_speed_spi_has_pins_of_its_own() {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET0, 1 << 13);
    b.write(AHBCLKCTRLSET2, HS_SPI_BIT);
    b.write(HSLSPICLKSEL, 2);
    // HS_SPI_SCK, MISO, SSEL1 and MOSI.
    for (pin, function) in [(32 + 2, 6), (32 + 3, 6), (32 + 1, 5), (26, 9)] {
        b.write(0x4000_1000 + 4 * pin, DIGIMODE | function);
    }
    high_speed_on(&mut b);
    b.wait(Time::from_us(1)).unwrap();
    b.write(FC8 + 0x400, 0);
    b.write(FC8 + 0x400, MASTER | LOOP | ENABLE);
    b.write(FC8 + 0xE20, EIGHT | EOT | SSEL1 | 0x9A);
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!(b.read(FC8 + 0xE30), SOT | SSEL1 | 0x9A);
    let edges = |pad: &str| b.0.sim.nets().changes_in(b.0.pad(pad).unwrap(), Time::ZERO..).count();
    assert_eq!((edges("PIO1_2"), edges("PIO1_1")), (16, 2));
    // 1001_1010, between unknown levels.
    assert_eq!(edges("PIO0_26"), 7);
}

/// A master that is given a frame without a function clock.
#[test]
fn a_master_without_a_function_clock_is_a_finding() {
    let (mut b, _) = master(0);
    b.write(FCCLKSEL0, 7);
    b.0.sim.allow(FindingKind::ClockStopped);
    b.write(FIFOWR, EIGHT | EOT | RXIGNORE | SSEL0);
    b.wait(halves(40)).unwrap();
    assert_eq!(b.level(SSEL0_PIN), High);
    assert_eq!(b.findings(), [(FindingKind::ClockStopped, "SPI0")]);
}

/// The lines of a slave, as a master on the board drives them.
struct Master {
    sck: DriverId,
    mosi: DriverId,
    ssel: DriverId,
    ssel1: DriverId,
    cfg: u32,
    half: Time,
}

/// A slave with `cfg`, which is not selected, and its master.
fn slave(cfg: u32) -> (Bench, Master) {
    let mut b = disabled(cfg);
    let [sck, mosi, ssel] = [SCK_PIN, MOSI_PIN, SSEL0_PIN].map(|pin| b.driver_add(pin));
    let ssel1 = b.driver_add(SSEL1_PIN);
    let master = Master { sck, mosi, ssel, ssel1, cfg, half: Time::from_us(1) };
    b.drive(sck, master.level(cfg & CPOL != 0));
    b.drive(mosi, Drive::Low);
    b.drive(ssel, master.level(cfg & SPOL0 == 0));
    b.drive(ssel1, Drive::High);
    b.write(CFG, cfg | ENABLE);
    b.wait(Time::from_us(1)).unwrap();
    (b, master)
}

impl Master {
    fn level(&self, high: bool) -> Drive {
        if high { Drive::High } else { Drive::Low }
    }

    fn select(&self, b: &mut Bench, on: bool) {
        b.drive(self.ssel, self.level(on != (self.cfg & SPOL0 == 0)));
        b.wait(self.half).unwrap();
    }

    /// Send the `count` lowest bits of `data`, the highest first, and return
    /// those of MISO.
    fn bits(&self, b: &mut Bench, data: u32, count: u32) -> Vec<Level> {
        let clock = |on: bool| self.level(on != (self.cfg & CPOL != 0));
        let mut seen = Vec::new();
        for n in (0..count).rev() {
            let bit = self.level(data >> n & 1 != 0);
            if self.cfg & CPHA == 0 {
                b.drive(self.mosi, bit);
                b.wait(self.half).unwrap();
                seen.push(b.level(MISO_PIN));
                b.drive(self.sck, clock(true));
                b.wait(self.half).unwrap();
                b.drive(self.sck, clock(false));
            } else {
                b.drive(self.sck, clock(true));
                b.drive(self.mosi, bit);
                b.wait(self.half).unwrap();
                seen.push(b.level(MISO_PIN));
                b.drive(self.sck, clock(false));
                b.wait(self.half).unwrap();
            }
        }
        b.wait(self.half).unwrap();
        seen
    }
}

/// The levels of the `count` lowest bits of `data`, the highest first.
fn levels(data: u32, count: u32) -> Vec<Level> {
    (0..count).rev().map(|n| if data >> n & 1 != 0 { High } else { Low }).collect()
}

/// Tables 652, 655 and 673: a slave answers in all modes and orders, without a
/// function clock (section 34.7.4.1). MISO is only driven while it is selected.
#[test]
fn a_slave_exchanges_frames_with_a_master() {
    for cfg in [0, CPHA, CPOL, CPHA | CPOL, SPOL0, LSBF | CPHA] {
        let (mut b, master) = slave(cfg);
        b.write(FCCLKSEL0, 7);
        b.write(FIFOWR, EIGHT | SSEL0 | 0xA6);
        b.write(FIFOWR, 9 << 24 | SSEL0 | 0x23C);
        assert_eq!(b.level(MISO_PIN), Level::Floating);
        master.select(&mut b, true);
        let order = |data: u32, count: u32| match cfg & LSBF {
            0 => data,
            _ => data.reverse_bits() >> (32 - count),
        };
        assert_eq!(master.bits(&mut b, order(0x35, 8), 8), levels(order(0xA6, 8), 8));
        assert_eq!(master.bits(&mut b, order(0x1C3, 10), 10), levels(order(0x23C, 10), 10));
        master.select(&mut b, false);
        assert_eq!(b.level(MISO_PIN), Level::Floating);
        assert_eq!((b.read(FIFORD), b.read(FIFORD)), (SOT | SSEL0 | 0x35, SSEL0 | 0x1C3));
        assert_eq!(b.read(STAT) & (SSA | SSD), SSA | SSD);
        assert_eq!((b.read(FIFOSTAT), b.findings()), (0x30, vec![]));
    }
}

/// Section 34.7.5: "any asserted SSEL that is connected to a pin will activate
/// the SPI", and "the state of all four SSELs is saved along with received
/// data".
#[test]
fn a_slave_notes_which_select_was_asserted() {
    let (mut b, mut master) = slave(0);
    let first = std::mem::replace(&mut master.ssel, master.ssel1);
    b.write(FIFOWR, EIGHT | SSEL0 | 1);
    master.select(&mut b, true);
    assert_eq!(b.read(STAT) & (SSA | SSD), SSA);
    assert_eq!(master.bits(&mut b, 0x35, 8), levels(1, 8));
    assert_eq!(b.read(FIFORD), SOT | SSEL1 | 0x35);
    // Another select is no new transfer.
    b.write(FIFOWR, EIGHT | SSEL0);
    b.drive(first, Drive::Low);
    b.wait(Time::from_us(1)).unwrap();
    master.bits(&mut b, 0x36, 8);
    assert_eq!(b.read(FIFORD), 0xC << 16 | 0x36);
}

/// Table 663, TXERR, and table 668, TXIGNORE: "In slave mode, an underrun error
/// occurs if transmit data is not provided before needed in a data frame."
#[test]
fn a_slave_without_data_has_an_underrun() {
    for cfg in [0, CPHA] {
        let (mut b, master) = slave(cfg);
        b.write(FIFOWR, EIGHT | SSEL0 | 0x11);
        master.select(&mut b, true);
        master.bits(&mut b, 0x35, 8);
        assert_eq!(b.read(FIFOSTAT) & TXERR, 0);
        assert_eq!(master.bits(&mut b, 0x36, 8), [Unknown; 8]);
        assert_eq!(b.read(FIFOSTAT) & TXERR, TXERR);
        assert_eq!((b.read(FIFORD) & 0xFF, b.read(FIFORD) & 0xFF), (0x35, 0x36));
        b.write(FIFOSTAT, TXERR);
        assert_eq!(b.read(FIFOSTAT) & TXERR, 0);
        // In time for the next frame, of which CPHA 1 does not show the first
        // bit before SCK does.
        b.write(FIFOWR, EIGHT | SSEL0 | 0xC3);
        b.wait(Time::from_us(1)).unwrap();
        assert_eq!(b.level(MISO_PIN), if cfg == 0 { High } else { Unknown });
        assert_eq!(master.bits(&mut b, 0, 8), levels(0xC3, 8));
    }
}

/// Table 668, TXIGNORE: "Data can be received without transmitting data (after
/// FIFOWR has been initialized to set TXIGNORE)", and "the slave will set the
/// data to always 0". Section 34.6.15: "at least one write to the FIFOWR data
/// bits must be done to make the control bits active".
#[test]
fn a_slave_that_only_receives_sends_zeros() {
    let (mut b, master) = slave(0);
    b.0.write(FIFOWR + 2, Size::Half, (EIGHT | TXIGNORE | SSEL0) >> 16).unwrap();
    b.0.write(FIFOWR, Size::Half, 0xFF).unwrap();
    master.select(&mut b, true);
    for data in [0x35, 0x36, 0x37] {
        assert_eq!(master.bits(&mut b, data, 8), [Low; 8]);
        assert_eq!(b.read(FIFORD) & 0xFF, data);
    }
    assert_eq!(b.read(FIFOSTAT) & TXERR, 0);
}

/// Table 663, RXERR, and table 668, RXIGNORE: "In slave mode, an overrun error
/// will occur if received data is not read before new data is received."
#[test]
fn a_slave_with_a_full_receive_fifo_has_an_overrun() {
    let (mut b, master) = slave(0);
    master.select(&mut b, true);
    for data in 0..9 {
        assert_eq!(b.read(FIFOSTAT) & RXERR, 0);
        b.write(FIFOWR, EIGHT | SSEL0);
        master.bits(&mut b, data, 8);
    }
    assert_eq!(b.read(FIFOSTAT) & RXERR, RXERR);
    for data in 0..8 {
        assert_eq!(b.read(FIFORD) & 0xFF, data);
    }
    b.write(FIFOWR, EIGHT | RXIGNORE | SSEL0);
    master.bits(&mut b, 0xFF, 8);
    assert_eq!(b.read(FIFOSTAT) & RXNOTEMPTY, 0);
}

/// What a slave does then is not in the manual.
#[test]
fn a_slave_whose_master_breaks_the_protocol_is_a_fault() {
    let fault = |b: &mut Bench| b.wait(Time::from_us(1)).unwrap_err().to_string();
    let (mut b, master) = slave(0);
    b.write(FIFOWR, EIGHT | SSEL0);
    master.select(&mut b, true);
    master.bits(&mut b, 0, 3);
    b.drive(master.ssel, Drive::High);
    assert!(fault(&mut b).contains("ends within a frame"));
    // SCK rests at the wrong level.
    let (mut b, master) = slave(0);
    b.drive(master.sck, Drive::High);
    b.wait(Time::from_us(1)).unwrap();
    b.drive(master.ssel, Drive::Low);
    assert!(fault(&mut b).contains("CPOL"));
    // The slave does not know how long a frame is.
    let (mut b, master) = slave(0);
    master.select(&mut b, true);
    b.drive(master.sck, Drive::High);
    assert!(fault(&mut b).contains("without control bits"));
}

/// LPC55S6x rev 2.5 section 11.11: "for slave transmit mode is 16 Mbit/s", and
/// 50 Mbit/s for a slave that only receives. The high-speed one has 25 Mbit/s.
#[test]
fn a_master_that_is_too_fast_for_the_slave_is_a_finding() {
    for (half_ns, ignore, found) in [(32, 0, 0), (30, 0, 1), (30, TXIGNORE, 0), (9, TXIGNORE, 1)] {
        let (mut b, master) = slave(0);
        b.0.sim.allow(FindingKind::ClockFrequency);
        b.0.write(FIFOWR + 2, Size::Half, (3 << 24 | ignore | SSEL0) >> 16).unwrap();
        b.0.write(FIFOWR, Size::Half, 0).unwrap();
        master.select(&mut b, true);
        let start = b.0.now() + Time::from_us(1);
        let clock = |n: u64| if n.is_multiple_of(2) { Drive::High } else { Drive::Low };
        let edges = (0..8).map(|n| (start + Time::from_ns(n * half_ns), clock(n)));
        b.drive_at(master.sck, edges.collect());
        b.wait(Time::from_us(3)).unwrap();
        assert_eq!(b.findings().len().min(1), found, "{half_ns} ns");
        assert_eq!(b.read(FIFOSTAT) >> 16, 1);
    }
}
