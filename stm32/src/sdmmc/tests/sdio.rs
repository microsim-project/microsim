//! Tests of what SDIO cards need: section 31.6.1.

use super::*;
use crate::dlyb::{LNGF, SEN};

const READ: u32 = 53 | SHORT | CMDTRANS;
const WRITE: u32 = 53 | SHORT | CMDTRANS;
const SUSPEND: u32 = 52 | SHORT | CMDSUSPEND;
const RESUME: u32 = SUSPEND | CMDTRANS;
const BLOCK_64: u32 = 6 << 4;
const ENDS: u32 = DATAEND | DHOLD | DCRCFAIL | DTIMEOUT | TXUNDERR | RXOVERR | DABORT;
const FIFO_FLAGS: u32 = TXFIFOHE | TXFIFOE | TXFIFOF | RXFIFOHF | RXFIFOE | RXFIFOF;

/// The first buffer of a linked list.
const BUFFER: u32 = idma::BUFFERS[0];

/// A cycle of SDMMC_CK for [`Bench::trace`], which is long enough for what it
/// does in one.
const SLOW: Time = Time::from_ns(5_500);

/// The board with SDMMC1 on, SDMMC_CK slow and `clkcr` in SDMMC_CLKCR.
fn slow(clkcr: u32) -> Bench {
    let mut b = bench_with(clkcr | 11);
    b.pass(SLOW * 80);
    b
}

/// What [`Bench::trace`] has for a cycle.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Cycle {
    /// Whether an interrupt is taken.
    is_taken: bool,
    /// The commands that the card has received.
    commands: usize,
    /// The cycles of data that the card is yet to send.
    to_come: usize,
}

impl Bench {
    /// Have the card pull D1 low, wherever nobody drives it, or not.
    fn irq(&mut self, is_low: bool) -> &mut Self {
        let pull = self.pulls[2];
        self.mcu.sim.drive(pull, if is_low { Drive::PullDown } else { Drive::PullUp });
        self
    }

    fn irq_clear(&mut self) -> &mut Self {
        self.set(reg::ICR, SDIOIT)
    }

    /// What each of `count` slow cycles has, from the next one on.
    fn trace(&mut self, count: usize) -> Vec<Cycle> {
        let from = self.now();
        while self.rises(from).is_empty() {
            self.pass(Time::from_ns(50));
        }
        self.irq_clear();
        let start = self.now();
        let cycle = |n| {
            // Each access takes some time too.
            self.pass(start + SLOW * (n as u64 + 1) - self.now());
            let is_taken = self.star() & SDIOIT != 0;
            self.irq_clear();
            let card = self.card();
            Cycle { is_taken, commands: card.commands.len(), to_come: card.data_out.len() }
        };
        (0..count).map(cycle).collect()
    }

    /// Wait for the end of a transfer, and return the flags but for those of
    /// the FIFO.
    fn outcome(&mut self) -> u32 {
        self.until(ENDS) & !FIFO_FLAGS
    }
}

/// Which cycles have an interrupt, as (first, count).
fn runs(cycles: &[Cycle]) -> Vec<(usize, usize)> {
    let mut runs: Vec<(usize, usize)> = Vec::new();
    for (at, _) in cycles.iter().enumerate().filter(|(_, cycle)| cycle.is_taken) {
        match runs.last_mut() {
            Some((first, count)) if *first + *count == at => *count += 1,
            _ => runs.push((at, 1)),
        }
    }
    runs
}

/// The blocks that the card sends on four lines.
fn blocks(bytes: &[u8]) -> Vec<Lanes> {
    bytes.chunks(64).flat_map(|bytes| block_of(bytes, 4, 8)).collect()
}

/// "In SD 1-bit mode pin 8 is dedicated to the interrupt function (IRQ), and
/// there are no timing constraints on interrupts."
#[test]
fn with_one_line_an_interrupt_may_come_at_any_time() {
    let mut b = bench();
    b.irq(true).cycles(5);
    assert_eq!(b.star(), 0, "without SDIOEN");
    b.irq(false).set(reg::MASKR, SDIOIT);
    b.transfer(64, BLOCK_64 | DTDIR | SDIOEN).cycles(5);
    assert_eq!(b.star(), 0);
    assert!(!b.interrupt());
    b.irq(true).cycles(2);
    assert_eq!(b.star(), SDIOIT);
    assert!(b.interrupt());

    let mut b = slow(0);
    b.idma(SRAM).irq(true).transfer(64, BLOCK_64 | DTDIR | SDIOEN);
    b.command(READ, short(53, 0).with(block_of(&counted(64), 1, 8)));
    let trace = b.trace(800);
    assert_eq!(trace.last().unwrap().to_come, 0);
    assert!(trace.iter().all(|cycle| cycle.is_taken));
    assert_eq!(b.star() & ENDS, DATAEND);
}

/// "The SD I/O interrupt is level-sensitive": the flag comes again for as long
/// as the line is low.
#[test]
fn an_interrupt_is_level_sensitive() {
    for width in [0, WIDE_4, WIDE_8] {
        let mut b = bench_with(width);
        b.set(reg::DCTRL, SDIOEN).irq(true).cycles(2);
        assert_eq!(b.star(), SDIOIT);
        b.irq_clear().cycles(2);
        assert_eq!(b.star(), SDIOIT);
        b.irq(false).cycles(2);
        assert_eq!(b.star(), SDIOIT, "the flag stays");
        b.irq_clear().cycles(5);
        assert_eq!(b.star(), 0);
        b.clean();
    }
}

/// "The interrupt period ends at the next clock from the end bit of a command
/// that transfers data block(s)", "resumes 2 SDMMC_CK after the completion of
/// the data block" and "At the data block gap the interrupt period is limited
/// to 2 SDMMC_CK cycles."
#[test]
fn with_four_lines_an_interrupt_has_its_period() {
    let mut b = slow(WIDE_4);
    b.idma(SRAM).irq(true).transfer(192, BLOCK_64 | DTDIR | SDIOEN);
    b.command(READ, short(53, 0).with(blocks(&counted(192))));
    let trace = b.trace(700);
    let command = trace.iter().position(|cycle| cycle.commands == 1).unwrap();
    // The end bits of the blocks.
    let block = blocks(&counted(64)).len();
    let ends = [2 * block, block, 0]
        .map(|left| trace.iter().skip(command).position(|c| c.to_come == left).unwrap() + command);
    let last = trace.len() - ends[2] - 2;
    assert_eq!(
        runs(&trace),
        [(0, command + 1), (ends[0] + 2, 2), (ends[1] + 2, 2), (ends[2] + 2, last)]
    );
    assert_eq!(b.star() & ENDS, DATAEND);
    b.clean();
}

/// The same for a transfer to the card: figure 204. The block ends with its end
/// bit, and D1 is free from there on.
#[test]
fn a_block_that_is_sent_has_the_period_after_it() {
    let mut b = slow(WIDE_4);
    b.card().block = 64;
    b.memory_fill(SRAM, &[0; 128]).idma(SRAM).irq(true);
    b.transfer(128, BLOCK_64 | SDIOEN).command(WRITE, short(53, 0));
    let trace = b.trace(600);
    let command = trace.iter().position(|cycle| cycle.commands == 1).unwrap();
    // The card has its CRC status two cycles after the end bit, for five.
    let status: Vec<_> = (1..trace.len())
        .filter(|&at| trace[at].to_come > 0 && trace[at - 1].to_come == 0)
        .collect();
    assert_eq!(status.len(), 2);
    let runs = runs(&trace);
    assert_eq!(runs[0], (0, command + 1));
    assert_eq!(runs[1..].iter().map(|run| run.1).collect::<Vec<_>>(), [2, trace.len() - runs[2].0]);
    assert_eq!(runs[2].0 - runs[1].0, status[1] - status[0]);
    assert!(runs[1].0.abs_diff(status[0]) <= 2, "{runs:?} {status:?}");
    assert_eq!(b.star() & ENDS, DATAEND);
}

/// "using DTMODE "block data transfer ending with STOP_TRANSMISSION command",
/// the SDMMC masks the interrupt period after the last data block until the end
/// of the CMD12".
#[test]
fn an_open_ended_transfer_has_no_interrupt_until_cmd12() {
    let mut b = slow(WIDE_4);
    b.idma(SRAM).irq(true).transfer(64, BLOCK_64 | DTDIR | STOPPED | SDIOEN);
    b.command(READ, short(53, 0).with(blocks(&counted(64))));
    assert_eq!(b.outcome() & ENDS, DATAEND);
    b.irq_clear().pass(SLOW * 20);
    assert_eq!(b.star() & SDIOIT, 0);
    b.set(reg::ICR, STATIC).command(12 | SHORT | CMDSTOP, short(12, 0));
    let trace = b.trace(80);
    let command = trace.iter().position(|cycle| cycle.commands == 2).unwrap();
    let runs = runs(&trace);
    assert_eq!(runs.len(), 1);
    assert!((1..=2).contains(&(runs[0].0 - command)), "{runs:?} {command}");
}

/// A command that stops a transfer within a block ends its data too, after
/// which "The interrupt period resumes".
#[test]
fn an_aborted_transfer_has_interrupts_again() {
    let mut b = bench_with(WIDE_4);
    b.idma(SRAM).irq(true).transfer(128, BLOCK_64 | DTDIR | SDIOEN).set(reg::DTIMER, 1000);
    b.command(READ, short(53, 0)).until(CMDREND);
    b.cycles(5).irq_clear().cycles(5);
    assert_eq!(b.star() & SDIOIT, 0);
    b.set(reg::ICR, STATIC).command(12 | SHORT | CMDSTOP, short(12, 0));
    assert_eq!(b.outcome() & ENDS, DABORT);
    b.cycles(5);
    assert_eq!(b.star() & SDIOIT, SDIOIT);
}

/// Table 292: a start bit has D3 low, and an interrupt has it high.
#[test]
fn a_start_bit_is_no_interrupt() {
    let mut b = bench_with(WIDE_4);
    b.idma(SRAM).transfer(64, BLOCK_64 | DTDIR | SDIOEN);
    b.command(READ, short(53, 0).with(blocks(&[0; 128])));
    // The second block comes when the transfer is over, in an open period.
    b.cycles(700);
    assert_eq!(b.card().data_out.len(), 0);
    assert_eq!(b.star() & SDIOIT, 0);
}

/// "Asynchronous interrupt, can be generated when the SDMMC_CK is stopped",
/// here by power saving.
#[test]
fn an_interrupt_comes_with_the_clock_stopped() {
    for width in [0, WIDE_4] {
        let mut b = bench_with(width | PWRSAV);
        b.set(reg::DCTRL, SDIOEN).cycles(50);
        let from = b.now();
        b.cycles(10);
        assert_eq!(b.star(), 0);
        b.irq(true).pass(Time::from_ns(100));
        assert_eq!(b.star(), SDIOIT);
        b.irq_clear().pass(Time::from_ns(300));
        assert_eq!(b.star(), SDIOIT, "level-sensitive");
        b.irq(false).pass(Time::from_ns(100));
        b.irq_clear().cycles(5);
        assert_eq!(b.star(), 0);
        assert_eq!(b.rises(from), []);
        // The clock goes on for a command.
        b.command(13 | SHORT, short(13, 0)).until(CMDREND);
        b.clean();
    }
}

/// "the DPSM drives SDMMC_D2 after the end bit of the current received data
/// block CRC", and after RWSTOP "drive SDMMC_D2 to 1 for one clock cycle".
/// Commands can be sent meanwhile.
#[test]
fn read_wait_holds_the_card_with_d2() {
    let mut b = bench_with(WIDE_4);
    let bytes = counted(128);
    b.idma(SRAM).transfer(128, BLOCK_64 | DTDIR | SDIOEN | RWSTART);
    b.command(READ, short(53, 0).with(blocks(&bytes[..64])));
    b.until(DBCKEND);
    b.set(reg::ICR, STATIC).cycles(3);
    let from = b.now();
    // Longer than the timeout.
    b.cycles(150);
    let d2 = b.data[2];
    assert!(b.sampled(d2, from).iter().all(|&level| level == Level::Low));
    assert_eq!(b.star() & !FIFO_FLAGS, DPSMACT);
    b.irq(true).cycles(2);
    assert_eq!(b.star() & SDIOIT, SDIOIT);
    b.irq(false).irq_clear();
    b.command(52 | SHORT, short(52, 0x77)).until(CMDREND);
    assert_eq!(b.get(reg::RESP1R), 0x77);
    assert_eq!(b.mcu.nets().level(d2), Level::Low);

    // Only a pull-down holds the line when it is released.
    let pull = b.pulls[3];
    b.mcu.sim.drive(pull, Drive::PullDown);
    let from = b.now();
    let dctrl = b.get(reg::DCTRL);
    b.set(reg::DCTRL, dctrl & !RWSTART | RWSTOP).cycles(6);
    assert_eq!(b.get(reg::DCTRL) & (RWSTART | RWSTOP), 0, "cleared by the hardware");
    let highs = b.sampled(d2, from).iter().filter(|&&level| level == Level::High).count();
    assert_eq!(highs, 1);
    assert_eq!(b.mcu.nets().level(d2), Level::Low, "released");
    b.mcu.sim.drive(pull, Drive::PullUp);
    b.card().data_out.extend(blocks(&bytes[64..]));
    assert_eq!(b.outcome() & ENDS, DATAEND);
    assert_eq!(b.memory(SRAM, 128), bytes);
    b.clean();
}

/// "the DSPM stops the clock after the end bit of the current received data
/// block CRC. The clock start again after writing 1 to the RWSTOP bit". "no
/// command can be issued to the card", and "the SDMMC can still detect SDIO
/// interrupts".
#[test]
fn read_wait_holds_the_card_without_a_clock() {
    for width in [WIDE_4, WIDE_8] {
        let mut b = bench_with(width);
        let lines = if width == WIDE_4 { 4 } else { 8 };
        let bytes = counted(128);
        b.poke(DLYBSD1, SEN).pass(Time::from_us(1));
        assert_eq!(b.peek(DLYBSD1 + 4) & LNGF, LNGF);
        b.idma(SRAM).transfer(128, BLOCK_64 | DTDIR | SDIOEN | RWSTART | RWMOD);
        b.command(READ, short(53, 0).with(block_of(&bytes[..64], lines, 8)));
        while b.card().data_out.len() != 1 {
            b.pass(Time::from_ns(250));
        }
        // At the falling edge before that with the end bit.
        let from = b.now();
        b.until(DBCKEND);
        b.set(reg::ICR, STATIC).cycles(150);
        assert!((3..=5).contains(&b.rises(from).len()), "{}", b.rises(from).len());
        assert_eq!(b.star() & !FIFO_FLAGS, DPSMACT);
        b.irq(true).pass(Time::from_ns(100));
        assert_eq!(b.star() & SDIOIT, SDIOIT);
        b.irq(false).pass(Time::from_ns(100)).irq_clear();
        // The register keeps CPSMEN at 0.
        b.set(reg::CMDR, 52 | SHORT | CPSMEN);
        assert_eq!(b.get(reg::CMDR) & CPSMEN, 0);
        let from = b.now();
        b.cycles(50);
        assert_eq!(b.rises(from), []);
        assert_eq!(b.card().commands.len(), 1);
        assert_eq!(b.peek(DLYBSD1 + 4) & LNGF, 0, "nor has the delay block a clock");

        let dctrl = b.get(reg::DCTRL);
        b.card().data_out.extend(block_of(&bytes[64..], lines, 8));
        b.set(reg::DCTRL, dctrl & !RWSTART | RWSTOP);
        assert_eq!(b.outcome() & ENDS, DATAEND);
        assert_eq!(b.get(reg::DCTRL) & RWSTOP, 0);
        assert_eq!(b.memory(SRAM, 128), bytes);
        b.clean();
    }
}

/// The state R_W is only entered with DATACOUNT above 0: after the last block
/// there is nothing to wait for.
#[test]
fn the_last_block_has_no_read_wait() {
    let mut b = bench_with(WIDE_4);
    b.idma(SRAM).transfer(64, BLOCK_64 | DTDIR | RWSTART);
    b.command(READ, short(53, 0).with(blocks(&counted(64))));
    let from = b.now();
    assert_eq!(b.outcome(), DATAEND | CMDREND);
    b.cycles(10);
    assert_eq!(b.sampled(b.data[2], from).last(), Some(&Level::High));
    b.clean();
}

/// An abort ends a Read Wait on D2, and releases the line.
#[test]
fn a_read_wait_can_be_aborted() {
    let mut b = bench_with(WIDE_4);
    b.idma(SRAM).transfer(128, BLOCK_64 | DTDIR | RWSTART);
    b.command(READ, short(53, 0).with(blocks(&counted(64)))).until(DBCKEND);
    b.cycles(5).set(reg::ICR, STATIC);
    b.command(12 | SHORT | CMDSTOP, short(12, 0));
    assert_eq!(b.outcome() & ENDS, DABORT);
    b.cycles(3);
    assert_eq!(b.mcu.nets().level(b.data[2]), Level::High);
    assert_eq!(b.star() & DPSMACT, 0);
    b.clean();
}

/// It "is defined only for the SD 1-bit and 4-bit modes".
#[test]
fn read_wait_on_d2_needs_four_lines_at_most() {
    let mut b = bench_with(WIDE_8);
    b.idma(SRAM).transfer(128, BLOCK_64 | DTDIR | RWSTART);
    b.command(READ, short(53, 0).with(block_of(&counted(64), 8, 8)));
    assert!(what(b.stops(Time::from_ms(1))).contains("Read Wait on D2"));
}

/// To suspend a read: "The normal receive process must be stopped by setting
/// DTHOLD bit", "the FIFO must be reset with FIFORST" and "that the suspend is
/// completed is indicated by the DHOLD flag." The timeout is disabled
/// meanwhile, and DATACOUNT has what remains.
#[test]
fn a_reception_is_held_after_a_block() {
    let mut b = bench_with(WIDE_4);
    let bytes = counted(192);
    b.transfer(192, BLOCK_64 | DTDIR).command(READ, short(53, 0).with(blocks(&bytes[..64])));
    b.until(RXFIFOHF);
    let cmdr = b.get(reg::CMDR);
    b.set(reg::CMDR, cmdr & !CPSMEN | DTHOLD);
    assert_eq!(b.take(16), words(&bytes[..64]));
    b.cycles(300);
    assert_eq!(b.star(), DPSMACT | CMDREND | RXFIFOE);
    let dctrl = b.get(reg::DCTRL);
    b.set(reg::DCTRL, dctrl | FIFORST);
    assert_eq!(b.outcome(), DHOLD | CMDREND);
    assert_eq!(b.get(reg::DCNTR), 128);

    // The rest follows after a resume.
    b.set(reg::ICR, STATIC).transfer(128, BLOCK_64 | DTDIR);
    b.command(RESUME, short(52, 0x80).with(blocks(&bytes[64..])));
    assert_eq!(b.take(32), words(&bytes[64..]));
    assert_eq!(b.outcome() & ENDS, DATAEND);
    b.clean();
}

/// "When holding the timeout is disabled." It starts anew for a transfer that
/// is let go on.
#[test]
fn a_hold_can_be_taken_back() {
    let mut b = bench_with(WIDE_4);
    let bytes = counted(64);
    b.transfer(64, BLOCK_64 | DTDIR).command(READ | DTHOLD, short(53, 0)).until(CMDREND);
    b.cycles(150);
    let cmdr = b.get(reg::CMDR);
    b.set(reg::CMDR, cmdr & !(CPSMEN | DTHOLD)).cycles(10);
    b.card().data_out.extend(blocks(&bytes));
    assert_eq!(b.take(16), words(&bytes));
    assert_eq!(b.outcome() & ENDS, DATAEND);
    b.clean();
}

/// "when IDMAEN = 0 reset with FIFORST": the IDMA empties the FIFO itself, also
/// of less than a burst.
#[test]
fn a_reception_by_the_idma_is_held_when_all_is_stored() {
    let mut b = bench_with(WIDE_4);
    let bytes = counted(48);
    let sent: Vec<_> = bytes[..16].chunks(16).flat_map(|b| block_of(b, 4, 8)).collect();
    b.idma(SRAM).transfer(48, 4 << 4 | DTDIR);
    b.command(READ | DTHOLD, short(53, 0).with(sent));
    // It is held before the first block.
    assert_eq!(b.outcome() & ENDS, DHOLD);
    assert_eq!(b.get(reg::DCNTR), 48);

    for is_list in [false, true] {
        let mut b = bench_with(WIDE_4);
        if is_list {
            b.linked(64, 0, &[]);
        } else {
            b.idma(BUFFER);
        }
        b.transfer(48, 4 << 4 | DTDIR);
        b.command(READ, short(53, 0).with(block_of(&bytes[..16], 4, 8))).cycles(75);
        assert_eq!(b.star() & DPSMACT, DPSMACT);
        let cmdr = b.get(reg::CMDR);
        b.set(reg::CMDR, cmdr | DTHOLD);
        assert_eq!(b.outcome() & ENDS, DHOLD);
        assert_eq!(b.get(reg::DCNTR), 32);
        assert_eq!(b.memory(BUFFER, 16), bytes[..16]);
        b.clean();
    }
}

/// To suspend a write: "When receiving the DBCKEND flag the data transfer is
/// stopped. Firmware can stop filling the FIFO, after which the FIFO must be
/// reset with FIFORST", and DHOLD follows. DHOLD waits for the end of busy.
#[test]
fn a_transmission_is_held_after_a_block() {
    let mut b = bench_with(WIDE_4);
    b.card().block = 64;
    b.card().verdicts.push_back(Verdict { busy: 30, ..GOOD });
    let bytes = counted(192);
    b.transfer(192, BLOCK_64).command(WRITE, short(53, 0)).until(DPSMACT);
    b.give(&words(&bytes[..68]));
    let cmdr = b.get(reg::CMDR);
    b.set(reg::CMDR, cmdr & !CPSMEN | DTHOLD);
    let star = b.until(DBCKEND | ENDS);
    assert_eq!(star & (DBCKEND | ENDS), DBCKEND);
    assert_eq!(b.mcu.nets().level(b.data[0]), Level::High, "not busy");
    b.set(reg::ICR, DBCKEND).cycles(200);
    assert_eq!(b.star() & (ENDS | DBCKEND | DPSMACT), DPSMACT);
    let dctrl = b.get(reg::DCTRL);
    b.set(reg::DCTRL, dctrl | FIFORST);
    assert_eq!(b.outcome(), DHOLD | CMDREND);
    assert_eq!(b.get(reg::DCNTR), 128);
    assert_eq!(b.card().received, [&bytes[..64]]);
    b.clean();
}

/// Table 285 has DBCKEND only "When DTHOLD = 1 and IDMAEN = 0", as section
/// 31.6.1 does, but the Wait_S state in section 31.5.4 sets it "When IDMA is
/// enabled" too.
#[test]
fn a_transmission_by_the_idma_is_held_with_dhold_alone() {
    let mut b = bench_with(WIDE_4);
    b.card().block = 64;
    let bytes = counted(192);
    b.memory_fill(SRAM, &bytes).idma(SRAM).transfer(192, BLOCK_64);
    b.command(WRITE, short(53, 0)).until(DPSMACT);
    let cmdr = b.get(reg::CMDR);
    b.set(reg::CMDR, cmdr & !CPSMEN | DTHOLD);
    assert_eq!(b.outcome(), DHOLD | CMDREND);
    assert_eq!(b.get(reg::DCNTR), 192);
    assert_eq!(b.star() & DPSMACT, 0);

    // The rest follows, while the card is still busy at first: "or goes to the
    // Busy state when busy is signaled".
    b.set(reg::ICR, STATIC).idma(SRAM).transfer(192, BLOCK_64);
    let from = b.now();
    let busy = vec![Some((1, 0)); 90];
    b.command(RESUME, short(52, 0x80).with(busy));
    assert_eq!(b.outcome() & ENDS, DATAEND);
    assert_eq!(b.card().received.concat(), bytes);
    let d3 = b.sampled(b.data[3], from);
    let start = d3.iter().position(|&level| level == Level::Low).unwrap();
    assert!(start > 48 + 90, "{start}");
    b.clean();
}

/// Table 285: DTIMEOUT comes for a card that stays busy.
#[test]
fn a_card_that_resumes_may_not_stay_busy() {
    let mut b = bench_with(WIDE_4);
    b.memory_fill(SRAM, &[0; 64]).idma(SRAM).transfer(64, BLOCK_64);
    b.command(RESUME, short(52, 0x80).with(vec![Some((1, 0)); 400]));
    assert_eq!(b.outcome() & ENDS, DTIMEOUT);
    b.clean();
}

/// Table 285: DATAEND needs DTHOLD = 0, and DHOLD comes "at the end of data
/// block transfer when the CRC is OK and busy has finished". The DPSM's Wait_S
/// state in section 31.5.4 has the last block "completed normally".
#[test]
fn a_hold_in_the_last_block_ends_with_dhold() {
    let mut b = bench_with(WIDE_4);
    b.card().block = 64;
    b.transfer(64, BLOCK_64).command(WRITE, short(53, 0)).until(DPSMACT);
    b.give(&[0; 16]).cycles(20);
    let cmdr = b.get(reg::CMDR);
    b.set(reg::CMDR, cmdr & !CPSMEN | DTHOLD);
    assert_eq!(b.outcome() & ENDS, DHOLD);
    assert_eq!(b.get(reg::DCNTR), 0);
}

/// Table 286: an abort ends a transfer that is held too.
#[test]
fn a_held_transfer_can_be_aborted() {
    for dctrl in [BLOCK_64 | DTDIR, BLOCK_64] {
        let mut b = bench_with(WIDE_4);
        b.transfer(128, dctrl).command(READ | DTHOLD, short(53, 0)).until(CMDREND);
        b.set(reg::ICR, STATIC);
        if dctrl & DTDIR != 0 {
            // The FIFO has not been reset.
            b.cycles(50);
            assert_eq!(b.star() & ENDS, 0);
        }
        b.command(12 | SHORT | CMDSTOP | DTHOLD, short(12, 0)).until(CMDREND);
        let dctrl = b.get(reg::DCTRL);
        b.set(reg::DCTRL, dctrl | FIFORST);
        assert_eq!(b.outcome() & ENDS, DABORT, "{dctrl:#x}");
        b.clean();
    }
}

/// "When the CMDSUSPEND bit is set and the SDIO Response bit BS = 0 (response
/// bit [39]), the interrupt period is started after the response", and "When
/// the CMDTRANS bit is set and the CMDSUSPEND bit is set and the SDIO Response
/// bit DF= 1 (response bit [32]) the interrupt period is terminated after the
/// response."
#[test]
fn suspend_and_resume_start_and_end_the_interrupt_period() {
    for (bs, starts) in [(1, false), (0, true), (0x80, true)] {
        let mut b = bench_with(WIDE_4);
        b.idma(SRAM).irq(true).transfer(128, BLOCK_64 | DTDIR | SDIOEN);
        b.command(READ | DTHOLD, short(53, 0));
        assert_eq!(b.outcome() & ENDS, DHOLD);
        b.cycles(100).set(reg::ICR, STATIC).cycles(5);
        assert_eq!(b.star(), 0, "closed by the command");
        b.command(SUSPEND, short(52, bs)).until(CMDREND);
        b.cycles(3);
        assert_eq!(b.star() & SDIOIT != 0, starts);
    }
    for (df, ends) in [(0x00, false), (0x80, true)] {
        let mut b = bench_with(WIDE_4);
        b.irq(true).transfer(128, BLOCK_64 | DTDIR | SDIOEN);
        b.command(RESUME, short(52, df)).until(CMDREND);
        b.irq_clear().cycles(3);
        assert_eq!(b.star() & SDIOIT == 0, ends);
    }
}
