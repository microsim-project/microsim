//! Tests of transfers from the card: section 31.5.4.

use super::*;

/// SDMMC_CMDR of a read command, and its index.
const READ: u32 = 17 | SHORT | CMDTRANS;
const BLOCK_512: u32 = 9 << 4 | DTDIR;
const ERRORS: u32 = DCRCFAIL | DTIMEOUT | RXOVERR | DABORT;

/// The response to a read command, and the blocks from it on.
fn read(blocks: &[&[u8]], lines: usize) -> Reply {
    let reply = short(17, 0x900);
    let data = blocks.iter().flat_map(|bytes| block_of(bytes, lines, 6)).collect();
    reply.with(data)
}

/// Flip the level of the lines `lanes` in the cycle `at` of the data.
fn flip(mut reply: Reply, at: usize, lanes: u8) -> Reply {
    let (_, bits) = reply.data[at].as_mut().unwrap();
    *bits ^= lanes;
    reply
}

/// Table 284: a block has a start bit, the data, a CRC16 for each line and an
/// end bit. Table 285: DATAEND is "Set at the end of the complete data transfer
/// when the CRC is OK and all data has been read". The bytes go into the words
/// from the lowest one up.
#[test]
fn a_block_is_received_on_one_four_or_eight_lines() {
    for (width, lines) in [(0, 1), (WIDE_4, 4), (WIDE_8, 8)] {
        let mut b = bench_with(width);
        let bytes = counted(512);
        b.transfer(512, BLOCK_512).command(READ, read(&[&bytes], lines));
        assert_eq!(b.take(128), words(&bytes), "{lines}");
        let star = b.until(DATAEND | ERRORS);
        assert_eq!(star, DATAEND | CMDREND, "{lines}");
        assert_eq!(b.get(reg::DCNTR), 0);
        b.clean();
    }
}

/// Section 31.5.4: in block mode, the path waits for the next start bit until
/// the counter is 0. Section 31.10.10: SDMMC_DCNTR has the "number of remaining
/// data bytes to be transferred".
#[test]
fn several_blocks_are_received() {
    let mut b = bench_with(WIDE_4);
    let bytes = counted(3 * 64);
    let blocks: Vec<_> = bytes.chunks(64).collect();
    b.transfer(192, 6 << 4 | DTDIR).command(READ, read(&blocks, 4));
    assert_eq!(b.get(reg::DCNTR), 0);
    assert_eq!(b.take(16), words(&bytes[..64]));
    assert_eq!(b.get(reg::DCNTR), 128);
    assert_eq!(b.take(32), words(&bytes[64..]));
    assert_eq!(b.until(DATAEND | ERRORS), DATAEND | CMDREND);
    b.clean();
}

/// Section 31.5.5: "the last remaining data (1, 2 or 3 bytes) are read with a
/// word transfer padded with 0 value bytes." Section 31.10.9: an SDIO multibyte
/// transfer is a block of DATALENGTH bytes.
#[test]
fn a_multibyte_transfer_ends_with_a_padded_word() {
    for count in [1, 2, 3, 5, 512] {
        let mut b = bench_with(WIDE_4);
        let bytes = counted(count);
        b.transfer(count as u32, MULTIBYTE | DTDIR).command(READ, read(&[&bytes], 4));
        assert_eq!(b.take(count.div_ceil(4)), words(&bytes), "{count}");
        assert_eq!(b.until(DATAEND | ERRORS) & (DATAEND | ERRORS), DATAEND, "{count}");
        b.clean();
    }
}

/// Blocks shorter than a word share one: "Data are read from the FIFO in words
/// (32-bits) until all data according DATALENGTH has been transfered."
#[test]
fn short_blocks_share_a_word() {
    let mut b = bench();
    let bytes = counted(6);
    let blocks: Vec<_> = bytes.chunks(2).collect();
    b.transfer(6, 1 << 4 | DTDIR).command(READ, read(&blocks, 1));
    assert_eq!(b.take(2), words(&bytes));
    assert_eq!(b.until(DATAEND | ERRORS), DATAEND | CMDREND);
    b.clean();
}

/// Section 31.10.9: "the transfered data is truncated at a multiple of
/// DBLOCKSIZE."
#[test]
fn a_length_is_truncated_to_whole_blocks() {
    let mut b = bench();
    let bytes = counted(8);
    b.transfer(15, 3 << 4 | DTDIR).command(READ, read(&[&bytes], 1));
    assert_eq!(b.take(2), words(&bytes));
    assert_eq!(b.until(DATAEND | ERRORS), DATAEND | CMDREND);
}

/// Table 289, for a FIFO of 16 words.
#[test]
fn the_receive_fifo_has_its_flags() {
    let mut b = bench_with(WIDE_8);
    let flags = RXFIFOE | RXFIFOHF | RXFIFOF | TXFIFOE | TXFIFOHE | TXFIFOF;
    let bytes = counted(64);
    b.transfer(64, 6 << 4 | DTDIR);
    assert_eq!(b.star() & flags, 0, "idle");
    b.command(READ, read(&[&bytes], 8)).cycles(52);
    assert_eq!(b.star() & flags, RXFIFOE);
    b.pass(Time::from_us(100));
    assert_eq!(b.star(), RXFIFOF | RXFIFOHF | DPSMACT | CMDREND);
    let read: Vec<_> = (0..16).map(|_| (b.get(reg::FIFOR + 0x3C), b.star() & flags)).collect();
    let expected = words(&bytes).into_iter().zip(1..).map(|(word, taken)| {
        (
            word,
            match taken {
                1..=8 => RXFIFOHF,
                16 => RXFIFOE,
                _ => 0,
            },
        )
    });
    assert_eq!(read, expected.collect::<Vec<_>>());
    assert_eq!(b.until(DATAEND | ERRORS), DATAEND | CMDREND);
}

/// Table 285: DCRCFAIL is "Set at the end of the CRC when FAIL and FIFO is
/// empty", and the path is idle after it if that was the last block. A line of
/// the four is enough, or a low end bit.
#[test]
fn a_wrong_crc_of_the_last_block_ends_the_transfer() {
    // After the 6 idle cycles and the start bit: a bit of the data, one of the
    // CRC and the end bit.
    for at in [6 + 1 + 100, 6 + 1 + 128 + 15, 6 + 1 + 128 + 16] {
        let mut b = bench_with(WIDE_4);
        let bytes = counted(64);
        b.transfer(64, 6 << 4 | DTDIR);
        b.command(READ, flip(read(&[&bytes], 4), at, 0b0100)).cycles(400);
        assert_eq!(b.star() & (DCRCFAIL | DATAEND | DPSMACT), DPSMACT, "{at}");
        b.take(16);
        let star = b.until(DATAEND | ERRORS);
        assert_eq!(star & (DATAEND | ERRORS | DPSMACT), DCRCFAIL, "{at}");
        b.clean();
    }
}

/// With data left, DCRCFAIL comes at once: "any further data reception is
/// prevented", and the path stays active until the abort of a command with
/// CMDSTOP. DABORT is set once the firmware has reset the FIFO.
#[test]
fn a_wrong_crc_before_the_last_block_waits_for_an_abort() {
    let mut b = bench_with(WIDE_4);
    let bytes = counted(64);
    b.transfer(64, 5 << 4 | DTDIR);
    b.command(READ, flip(read(&[&bytes[..32], &bytes[32..]], 4), 20, 1));
    let star = b.until(DATAEND | ERRORS);
    assert_eq!(star & (DATAEND | ERRORS | DPSMACT), DCRCFAIL | DPSMACT);
    assert_eq!(b.get(reg::DCNTR), 32);
    b.cycles(300);
    assert_eq!(b.get(reg::DCNTR), 32, "no further data");
    b.command(12 | SHORT | CMDSTOP, short(12, 0)).cycles(200);
    assert_eq!(b.star() & (DABORT | DPSMACT), DPSMACT, "before the FIFO is reset");
    b.set(reg::DCTRL, 5 << 4 | DTDIR | FIFORST);
    let star = b.until(DABORT);
    assert_eq!(star & (DPSMACT | DATAEND), 0);
    b.cycles(1);
    assert_eq!(b.get(reg::DCTRL), 5 << 4 | DTDIR);
    b.clean();
}

/// Section 31.5.4: "when there is still data to be received DATACOUNT > 0 and
/// no start bit is received before the programmed timeout period, the DTIMEOUT
/// flag is set." The timer starts "2 cycles after the data block end bit, or
/// data read command end bit", so that with DATATIME at 0 "the start bit must
/// be present 2 cycles after".
#[test]
fn a_start_bit_that_is_late_is_a_timeout() {
    for datatime in [0, 1, 30] {
        for (late, flag) in [(0, DATAEND), (1, DTIMEOUT)] {
            let mut b = bench();
            let bytes = counted(4);
            let after = datatime + 1 + late;
            let gap = |bytes| block_of(bytes, 1, after);
            // The second block starts that late too.
            let data = [block_of(&bytes[..2], 1, 1), gap(&bytes[2..])].concat();
            b.transfer(4, 1 << 4 | DTDIR).set(reg::DTIMER, datatime as u32);
            b.command(READ, short(17, 0).with(data)).cycles(150);
            assert_eq!(b.star() & RXFIFOE, if flag == DATAEND { 0 } else { RXFIFOE });
            if flag == DATAEND {
                assert_eq!(b.take(1), words(&bytes));
            }
            let star = b.until(DATAEND | ERRORS);
            assert_eq!(star & (DATAEND | ERRORS), flag, "{datatime} {late}");
        }
    }
}

/// Section 31.5.4: "waits for a start bit on SDMMC_D[n:0]", so a card that
/// sends on one line only does not start four.
#[test]
fn a_start_bit_is_on_all_lines() {
    let mut b = bench_with(WIDE_4);
    b.transfer(8, 3 << 4 | DTDIR).command(READ, read(&[&counted(8)], 1));
    let star = b.until(DATAEND | ERRORS);
    assert_eq!(star & (DATAEND | ERRORS | DPSMACT), DTIMEOUT | DPSMACT);
}

/// Table 286: an overrun is a full FIFO, after which RXOVERR is set and the
/// path waits for an abort.
#[test]
fn a_full_fifo_overruns_without_flow_control() {
    let mut b = bench_with(WIDE_8);
    let bytes = counted(128);
    b.transfer(128, 7 << 4 | DTDIR).command(READ, read(&[&bytes], 8));
    let star = b.until(DATAEND | ERRORS);
    assert_eq!(star & (DATAEND | ERRORS | DPSMACT), RXOVERR | DPSMACT);
    assert_eq!(b.get(reg::DCNTR), 128 - 68);
    assert_eq!(b.take(16), words(&bytes[..64]));
    b.set(reg::DCTRL, 7 << 4 | DTDIR | FIFORST);
    b.command(12 | SHORT | CMDSTOP, short(12, 0)).until(DABORT);
}

/// Section 31.7: hardware flow control stops SDMMC_CK, and "remains stalled
/// [...] until the receive FIFO is half empty".
#[test]
fn flow_control_stops_the_clock_while_the_fifo_is_full() {
    let mut b = bench_with(WIDE_4 | HWFC_EN);
    let bytes = counted(256);
    let blocks: Vec<_> = bytes.chunks(128).collect();
    b.transfer(256, 7 << 4 | DTDIR).command(READ, read(&blocks, 4)).until(RXFIFOF);
    b.cycles(2);
    let from = b.now();
    b.cycles(100);
    assert_eq!(b.rises(from), []);
    assert_eq!(b.mcu.nets().level(b.ck), Level::Low);
    let mut taken = b.take(7);
    b.cycles(20);
    assert_eq!(b.rises(from), []);
    taken.extend(b.take(1));
    b.cycles(20);
    assert!(!b.rises(from).is_empty());
    taken.extend(b.take(56));
    assert_eq!(taken, words(&bytes));
    assert_eq!(b.until(DATAEND | ERRORS), DATAEND | CMDREND);
    b.clean();
}

/// A block that just fits does not stall, as the FIFO has to take no more. The
/// start bit of the next one does.
#[test]
fn flow_control_lets_a_block_end() {
    let mut b = bench_with(WIDE_4 | HWFC_EN);
    let bytes = counted(128);
    let blocks: Vec<_> = bytes.chunks(64).collect();
    b.transfer(128, 6 << 4 | DTDIR).command(READ, read(&blocks, 4)).until(RXFIFOF);
    let from = b.now();
    b.cycles(200);
    // The CRC, the end bit, the idle cycles and the start bit.
    assert_eq!(b.rises(from).len(), 16 + 1 + 6 + 1);
    assert_eq!(b.take(32), words(&bytes));
    assert_eq!(b.until(DATAEND | ERRORS), DATAEND | CMDREND);
    b.clean();
}

/// Section 31.5.4: an abort in a transfer writes "the remaining data in the
/// shift register" to the FIFO, and sets DABORT once that is reset.
#[test]
fn an_abort_ends_a_reception() {
    let mut b = bench();
    let bytes = counted(512);
    b.transfer(512, BLOCK_512).command(READ, read(&[&bytes], 1)).until(CMDREND);
    b.cycles(20).command(12 | SHORT | CMDSTOP, short(12, 0)).cycles(200);
    let count = 512 - b.get(reg::DCNTR) as usize;
    assert!(count < 32 && !count.is_multiple_of(4), "{count}");
    let taken = b.take(count.div_ceil(4));
    assert_eq!(taken, words(&bytes[..count]));
    assert_eq!(b.star() & (RXFIFOE | DPSMACT), RXFIFOE | DPSMACT);
    b.set(reg::DCTRL, BLOCK_512 | FIFORST).cycles(4);
    assert_eq!(b.star() & (DABORT | DPSMACT | DATAEND | RXFIFOE), DABORT);
    b.clean();
}

/// What does not fit into the FIFO then is lost, without an overrun.
#[test]
fn an_abort_with_a_full_fifo_is_no_overrun() {
    let mut b = bench();
    b.transfer(512, BLOCK_512).command(READ, read(&[&counted(512)], 1)).until(RXFIFOHF);
    // The FIFO is full 256 cycles later, and overruns 32 after that.
    b.cycles(256 - 48 + 14).command(12 | SHORT | CMDSTOP, short(12, 0)).cycles(100);
    assert_eq!(b.star() & (RXFIFOF | RXOVERR), RXFIFOF);
    let left = b.get(reg::DCNTR);
    assert!((512 - 67..512 - 64).contains(&left), "{left}");
    b.set(reg::DCTRL, BLOCK_512 | FIFORST).until(DABORT);
    b.clean();
}

/// The FIFO stays reset until the path is idle, as FIFORST is "automatically
/// cleared to 0 by hardware when DPSM gets inactive".
#[test]
fn fiforst_drops_what_follows() {
    let mut b = bench();
    b.transfer(512, BLOCK_512).command(READ, read(&[&counted(512)], 1)).until(RXFIFOHF);
    b.set(reg::DCTRL, BLOCK_512 | FIFORST).cycles(100);
    assert_eq!(b.star() & (RXFIFOE | DPSMACT), RXFIFOE | DPSMACT);
}

/// "If the CPSM Abort signal is received during or after the 2 last bits of the
/// transfer with DATACOUNT = 0, the transfer is completed normally."
#[test]
fn an_abort_in_the_last_two_bits_comes_too_late() {
    // The end of the command with CMDSTOP, in cycles after the last data bit.
    for (after, flag) in [(-2, DABORT), (-1, DATAEND), (0, DATAEND), (5, DATAEND)] {
        let mut b = bench();
        let bytes = counted(64);
        b.transfer(64, 6 << 4 | DTDIR);
        let from = b.now();
        b.command(READ, short(17, 0).with(block_of(&bytes, 1, 60))).until(CMDREND);
        // The edges of the command's start, the last data bit, and the start of
        // the command that aborts.
        let cmd = b.sampled(b.cmd, from);
        let first = cmd.iter().position(|&level| level == Level::Low).unwrap() as i64;
        let last = first + 47 + 60 + 1 + 512;
        let stop = last + after - 47;
        while (b.rises(from).len() as i64) < stop - 1 {
            b.pass(Time::from_ns(250));
        }
        b.card().replies.push_back(short(12, 0));
        b.set(reg::CMDR, 12 | SHORT | CMDSTOP | CPSMEN);
        b.cycles(100);
        let star = b.star();
        let cmd = b.sampled(b.cmd, from);
        let begun = cmd.iter().enumerate().skip(stop as usize).find(|at| *at.1 == Level::Low);
        assert_eq!(begun.unwrap().0 as i64, stop, "{after}");
        if flag == DABORT {
            assert_ne!(star & DPSMACT, 0, "{after}");
            b.set(reg::DCTRL, 6 << 4 | DTDIR | FIFORST).cycles(3);
        } else {
            b.take(16);
        }
        assert_eq!(b.until(DATAEND | ERRORS) & (DATAEND | ERRORS), flag, "{after}");
    }
}

/// Section 31.10.9: DTEN starts a transfer without a command. "When DPSM has
/// been started with DTEN, after an error [...] the DPSM moves to the Idle
/// state when the FIFO is empty and when IDMAEN = 0 reset with FIFORST."
#[test]
fn dten_starts_a_transfer_that_ends_with_an_error() {
    let mut b = bench();
    let bytes = counted(8);
    b.transfer(8, 3 << 4 | DTDIR | DTEN);
    assert_eq!(b.star(), DPSMACT | RXFIFOE);
    b.command(51 | SHORT, read(&[&bytes], 1));
    assert_eq!(b.take(2), words(&bytes));
    assert_eq!(b.until(DATAEND | ERRORS), DATAEND | CMDREND);
    assert_eq!(b.get(reg::DCTRL), 3 << 4 | DTDIR, "DTEN is cleared");
    b.set(reg::ICR, STATIC).transfer(8, 3 << 4 | DTDIR | DTEN).until(DTIMEOUT);
    b.cycles(20);
    assert_eq!(b.star() & DPSMACT, DPSMACT);
    b.set(reg::DCTRL, 3 << 4 | DTDIR | DTEN | FIFORST).cycles(3);
    assert_eq!(b.star(), DTIMEOUT);
    b.clean();
}
