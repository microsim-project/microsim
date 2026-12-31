//! Tests of transfers to the card: section 31.5.4.

use super::*;

const WRITE: u32 = 24 | SHORT | CMDTRANS;
const ERRORS: u32 = DCRCFAIL | DTIMEOUT | TXUNDERR | DABORT;

impl Bench {
    /// Start to send blocks of 2 to the power of `size` bytes to the card.
    fn write_start(&mut self, bytes: usize, size: u32, verdicts: &[Verdict]) -> &mut Self {
        self.card().block = 1 << size;
        self.card().verdicts.extend(verdicts);
        self.transfer(bytes as u32, size << 4).command(WRITE, short(24, 0x900));
        self.until(DPSMACT);
        self
    }

    /// The edges of SDMMC_CK after `from` until D0 is low.
    fn starts(&self, from: Time) -> Option<usize> {
        self.sampled(self.data[0], from).iter().position(|&level| level == Level::Low)
    }
}

/// Table 284, on one, four and eight lines. The card checks the CRC. Table 285:
/// DATAEND is "Set at the end of the complete data transfer when the CRC is OK
/// and busy has finished".
#[test]
fn a_block_is_sent_on_one_four_or_eight_lines() {
    for width in [0, WIDE_4, WIDE_8] {
        let mut b = bench_with(width | HWFC_EN);
        let bytes = counted(512);
        b.write_start(512, 9, &[Verdict { busy: 40, ..GOOD }]).give(&words(&bytes));
        let star = b.until(DATAEND | ERRORS);
        assert_eq!(star & (DATAEND | ERRORS | DPSMACT), DATAEND);
        assert_eq!(b.card().received, [bytes]);
        assert_eq!(b.mcu.nets().level(b.data[0]), Level::High, "after busy");
        b.clean();
    }
}

/// The transfer starts at the end of the response. "The DPSM remains in the
/// Wait_S state for at least two clock periods to meet the NWR timing
/// requirements".
#[test]
fn the_first_block_waits_for_two_cycles() {
    let mut b = bench_with(HWFC_EN);
    let from = b.now();
    b.write_start(8, 3, &[]);
    assert_eq!(b.star() & (CMDREND | TXFIFOE), CMDREND | TXFIFOE);
    let end = b.rises(from).len();
    b.give(&[1, 2]).until(DATAEND);
    let start = b.starts(from).unwrap();
    assert!((2..=4).contains(&(start - end)), "{end} {start}");
    // And for its data.
    let mut b = bench();
    b.write_start(4, 2, &[]);
    let from = b.now();
    b.cycles(50);
    assert_eq!(b.starts(from), None);
    b.give(&[0x1234_5678]).until(DATAEND);
    assert_eq!(b.card().received, [[0x78, 0x56, 0x34, 0x12]]);
    b.clean();
}

/// Without a response that is right nothing is sent.
#[test]
fn a_wrong_response_starts_no_transfer() {
    let mut b = bench();
    let mut reply = short(24, 0);
    reply.cmd[20] = reply.cmd[20].map(|level| !level);
    b.transfer(8, 3 << 4).command(WRITE, reply).until(CCRCFAIL);
    b.cycles(5);
    assert_eq!(b.star(), CCRCFAIL);
}

/// Each block has its CRC status and waits until the card is not busy. The last
/// 1 to 3 bytes of a multibyte transfer are in a word.
#[test]
fn several_blocks_and_odd_lengths_are_sent() {
    let mut b = bench_with(WIDE_4 | HWFC_EN);
    let bytes = counted(96);
    let busy = Verdict { busy: 10, ..GOOD };
    b.write_start(96, 5, &[busy, GOOD, busy]).give(&words(&bytes));
    let star = b.until(DATAEND | ERRORS);
    assert_eq!(star & (DATAEND | ERRORS), DATAEND);
    assert_eq!(b.card().received.concat(), bytes);
    for count in [1, 3, 6] {
        let mut b = bench();
        let bytes = counted(count);
        b.card().block = count;
        b.transfer(count as u32, MULTIBYTE).command(WRITE, short(24, 0)).until(DPSMACT);
        b.give(&words(&bytes)).until(DATAEND);
        assert_eq!(b.card().received, [bytes]);
        b.clean();
    }
    // Blocks of two bytes share a word.
    let mut b = bench();
    let bytes = counted(6);
    b.write_start(6, 1, &[]).give(&words(&bytes)).until(DATAEND);
    assert_eq!(b.card().received.concat(), bytes);
}

/// Table 288, for a FIFO of 16 words.
#[test]
fn the_transmit_fifo_has_its_flags() {
    let mut b = bench();
    b.write_start(512, 9, &[]);
    let flags = RXFIFOE | RXFIFOHF | RXFIFOF | TXFIFOE | TXFIFOHE | TXFIFOF;
    assert_eq!(b.star() & flags, TXFIFOE | TXFIFOHE);
    let after: Vec<_> = (0..16)
        .map(|word| {
            b.set(reg::FIFOR, word);
            b.star() & flags
        })
        .collect();
    let expected = (1..=16).map(|words| match words {
        1..=8 => TXFIFOHE,
        16 => TXFIFOF,
        _ => 0,
    });
    assert_eq!(after, expected.collect::<Vec<_>>());
}

/// Table 286: an underrun is an empty FIFO. TXUNDERR is set, and the path waits
/// for an abort. The abort ends the block on the lines, and DABORT comes when
/// the card is not busy.
#[test]
fn an_empty_fifo_underruns_without_flow_control() {
    let mut b = bench();
    b.write_start(512, 9, &[]).give(&[1, 2]);
    let star = b.until(DATAEND | ERRORS);
    assert_eq!(star & (DATAEND | ERRORS | DPSMACT), TXUNDERR | DPSMACT);
    b.cycles(100);
    assert_eq!(b.star() & DPSMACT, DPSMACT);
    b.card().block = 0;
    b.set(reg::DCTRL, 9 << 4 | FIFORST);
    b.command(12 | SHORT | CMDSTOP, short(12, 0)).until(DABORT);
    assert_eq!(b.star() & DPSMACT, 0);
    assert_eq!(b.mcu.nets().level(b.data[0]), Level::High);
}

/// Section 31.7: SDMMC_CK stops, and the transfer "remains stalled until the
/// transmit FIFO is half full or all data according DATALENGTH has been
/// stored".
#[test]
fn flow_control_stops_the_clock_while_the_fifo_is_empty() {
    let mut b = bench_with(HWFC_EN);
    let bytes = counted(64);
    let words = words(&bytes);
    b.write_start(64, 6, &[]).give(&words[..2]).cycles(200);
    let from = b.now();
    b.give(&words[2..9]).cycles(20);
    assert_eq!(b.rises(from), []);
    b.give(&words[9..10]).cycles(20);
    assert!(!b.rises(from).is_empty());
    // Six are left, fewer than half of the FIFO.
    b.cycles(400);
    let from = b.now();
    b.give(&words[10..15]).cycles(20);
    assert_eq!(b.rises(from), []);
    b.give(&words[15..]).until(DATAEND);
    assert_eq!(b.card().received, [bytes]);
    b.clean();
}

/// A CRC status of 101 is an "erroneous transmission". "When all data has been
/// send (DATACOUNT = 0). The DPSM waits for not busy after which the CRC fail
/// status flag (DCRCFAIL) is set and the DPSM moves to the Idle state."
#[test]
fn a_bad_crc_status_of_the_last_block_ends_the_transfer() {
    let mut b = bench();
    b.write_start(8, 3, &[Verdict { status: Some(0b101), busy: 60 }]).give(&[1, 2]);
    b.cycles(64 + 18 + 10 + 20);
    assert_eq!(b.star() & (DCRCFAIL | DPSMACT), DPSMACT, "while it is busy");
    let star = b.until(DATAEND | ERRORS);
    assert_eq!(star & (DATAEND | ERRORS | DPSMACT), DCRCFAIL);
    b.clean();
}

/// With data left "the DPSM stays in the Busy state" until an abort.
#[test]
fn a_bad_crc_status_before_the_last_block_waits_for_an_abort() {
    let mut b = bench();
    b.write_start(16, 3, &[Verdict { status: Some(0b101), busy: 0 }]).give(&[1, 2, 3, 4]);
    let star = b.until(DATAEND | ERRORS);
    assert_eq!(star & (DATAEND | ERRORS | DPSMACT), DCRCFAIL | DPSMACT);
    b.cycles(100);
    assert_eq!(b.card().received.len(), 1);
    b.set(reg::DCTRL, 3 << 4 | FIFORST);
    b.command(12 | SHORT | CMDSTOP, short(12, 0)).until(DABORT);
    b.clean();
}

/// Section 31.5.4: "when a CRC status is expected and no start bit is received
/// withing 8 SDMMC_CK cycles, the DTIMEOUT flag is set."
#[test]
fn a_missing_crc_status_is_a_timeout() {
    let mut b = bench();
    b.write_start(8, 3, &[Verdict { status: None, busy: 0 }]);
    let from = b.now();
    b.give(&[1, 2]);
    let star = b.until(DATAEND | ERRORS);
    assert_eq!(star & (DATAEND | ERRORS | DPSMACT), DTIMEOUT | DPSMACT);
    let count = b.rises(from).len() - b.starts(from).unwrap();
    assert!((82 + 8..82 + 11).contains(&count), "{count}");
}

/// "when the Busy state takes longer than the programmed timeout period., the
/// DTIMEOUT flag is set", 2 cycles after the end bit of the status with
/// DATATIME at 0.
#[test]
fn a_card_that_is_busy_for_too_long_is_a_timeout() {
    for datatime in [0, 25] {
        for (late, flag) in [(0, DATAEND), (1, DTIMEOUT)] {
            let mut b = bench();
            let busy = datatime + 1 + late;
            b.write_start(8, 3, &[Verdict { busy, ..GOOD }]);
            // SDMMC_DTIMER takes no change now.
            assert!(b.refused(reg::DTIMER, 7).contains("DPSMACT"));
            let mut b = bench();
            b.card().block = 8;
            b.card().verdicts.push_back(Verdict { busy, ..GOOD });
            b.transfer(8, 3 << 4).set(reg::DTIMER, datatime as u32);
            b.command(WRITE, short(24, 0)).until(DPSMACT);
            b.give(&[1, 2]);
            let star = b.until(DATAEND | ERRORS);
            assert_eq!(star & (DATAEND | ERRORS), flag, "{datatime} {late}");
        }
    }
}

/// "The DPSM sends a last data bit followed by an end bit", and "waits for not
/// busy before moving to the Idle state and the DABORT flag is set."
#[test]
fn an_abort_ends_the_block_on_the_lines() {
    let mut b = bench();
    b.write_start(64, 6, &[]).give(&[0; 16]).cycles(10);
    b.card().block = 0;
    let reply = short(12, 0);
    let end = reply.end();
    // The card is busy from two cycles after the command on.
    let busy = [vec![None; 4], vec![Some((1, 0)); end + 20]].concat();
    let from = b.now();
    b.command(12 | SHORT | CMDSTOP, reply.with(busy)).cycles(48 + 60);
    let d0 = b.sampled(b.data[0], from);
    let start = b.sampled(b.cmd, from).iter().position(|&level| level == Level::Low).unwrap();
    let stop = start + 47;
    // The bit at the end of the command, the last one, and the end bit.
    assert_eq!(d0[stop..stop + 3], [Level::Low, Level::Low, Level::High]);
    assert_eq!(b.star() & (DABORT | DPSMACT), DPSMACT, "while the card is busy");
    let star = b.until(DABORT);
    assert_eq!(star & (DPSMACT | DATAEND), 0);
    b.clean();
}

/// "If the CPSM Abort signal is received before the 2 last bits of the data
/// with DATACOUNT = 0, the transfer is aborted, wait for the FIFO to be empty
/// and when IDMAEN = 0 reset with FIFORST": here in the wait for data.
#[test]
fn an_abort_before_the_data_needs_the_fifo_reset() {
    let mut b = bench();
    b.write_start(64, 6, &[]);
    b.cycles(10).command(12 | SHORT | CMDSTOP, short(12, 0)).cycles(150);
    assert_eq!(b.star() & (DABORT | DPSMACT), DPSMACT);
    b.set(reg::DCTRL, 6 << 4 | FIFORST).until(DABORT);
    b.clean();
}

/// FIFORST lets a transfer go on that hardware flow control has stopped, which
/// then ends as one without data.
#[test]
fn fiforst_ends_a_stall() {
    let mut b = bench_with(HWFC_EN);
    b.card().block = 512;
    b.transfer(512, 9 << 4).command(WRITE, short(24, 0)).until(CMDREND);
    b.give(&[1; 2]).cycles(200);
    let from = b.now();
    b.cycles(20);
    assert_eq!(b.rises(from), []);
    b.set(reg::DCTRL, 9 << 4 | FIFORST);
    assert_eq!(b.until(ERRORS) & ERRORS, TXUNDERR);
}
