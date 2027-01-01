//! Tests of the write FIFO: RM0456 rev 7 section 27.2.

use super::*;

/// A word to a memory of 8 bits takes more than a thousand cycles, in which
/// the core makes all its accesses.
fn slow(settings: u32) -> Bench {
    let mut b = bench();
    b.bank(1, bcr(SRAM) & !MWID | settings, times([15, 15, 255, 3], 15), TIMES_RESET);
    b
}

/// The cycles of such an access, and the ones that NE stays high.
const ACCESS: u64 = 4 * (15 + 255 + 4) + 3 * 16;
const TURN: u64 = 16;

impl Bench {
    /// Carry out `ops`, and return how many cycles after the first fall of NE1
    /// the core is through with them, and when NE1 rose last.
    fn through(&mut self, ops: &[Op]) -> (u64, u64) {
        let before = self.now();
        self.ops_write(ops);
        while self.peek(MAILBOX) != 0 {
            self.step();
        }
        let done = self.now();
        self.pass(CYCLE * (18 * (ACCESS + TURN)));
        let from = self.start(1, before);
        let ne = self.net(NE[0]);
        let rose = self.mcu.nets().history(ne).last().unwrap().0;
        let cycles = |time: Time| (time.max(from) - from).as_ps() / CYCLE.as_ps();
        (cycles(done), cycles(rose))
    }
}

fn writes(count: u32) -> Vec<Op> {
    (0..count).map(|n| Write(Size::Word, WINDOW + 4 * n, n)).collect()
}

/// "Write FIFO with 16 x32-bit depth": the core goes on while the FIFO takes
/// its writes. The seventeenth waits for the end of the first.
#[test]
fn the_fifo_takes_16_writes() {
    let (done, rose) = slow(0).through(&writes(16));
    assert!(done < ACCESS, "{done}");
    assert_eq!(rose, 16 * ACCESS + 15 * TURN);
    let (done, _) = slow(0).through(&writes(17));
    assert!((ACCESS..ACCESS + 60).contains(&done), "{done}");
}

/// WFDIS: without the FIFO, a write is over when it is through.
#[test]
fn a_write_without_the_fifo_takes_its_time() {
    let (done, rose) = slow(WFDIS).through(&writes(2));
    assert!(done >= rose, "{done} {rose}");
    assert!(rose > 2 * ACCESS);
}

/// A read comes after the writes that were before it, also of another bank.
#[test]
fn a_read_waits_for_the_writes() {
    for bank in [1, 2] {
        let mut b = slow(0);
        b.answer = Some(0x1234);
        b.bank(2, bcr(SRAM), times([1, 15, 1, 0], 0), TIMES_RESET);
        let mut ops = writes(2);
        ops.push(Read(Size::Half, WINDOW + (bank - 1) * BANK_SIZE));
        b.through(&ops);
        assert_eq!(b.peek(MAILBOX + 24 + 24), if bank == 1 { 0x3434 } else { 0x1234 });
        let edges = |pad| b.mcu.nets().history(b.net(pad)).to_vec();
        let wrote = edges(NWE).last().copied().unwrap();
        let reads = edges(NOE).into_iter().find(|edge| edge.1 == Level::Low).unwrap();
        assert!(wrote.1 == Level::High && reads.0 > wrote.0);
    }
}

/// The settings of a bank may not change under its writes. Those of another
/// bank may.
#[test]
fn the_settings_of_a_bank_do_not_change_during_an_access() {
    let mut b = slow(0);
    b.ops_write(&writes(1));
    b.pass(CYCLE * 100);
    b.bank(2, bcr(SRAM), times([1, 15, 1, 0], 0), TIMES_RESET);
    let old = b.peek(FMC + reg::BCR1);
    // A write that changes nothing is none.
    b.poke(FMC + reg::BCR1, old);
    for (offset, value) in [
        (reg::BCR1, old & !WREN),
        (reg::BCR1, old & !FMCEN),
        (reg::BTR1, TIMES_RESET),
        (reg::BWTR1, TIMES_RESET ^ 1),
    ] {
        let fault = b.mcu.write(FMC + offset, Size::Word, value).unwrap_err().to_string();
        assert!(fault.contains("a change of the settings of a bank"), "{fault}");
    }
    b.pass(CYCLE * (ACCESS + 100));
    b.poke(FMC + reg::BTR1, TIMES_RESET);
}

/// FMC_BCR1 alone has FMCEN and WFDIS, for all the banks: they do not change
/// under the writes of another one.
#[test]
fn fmcen_does_not_change_during_an_access_to_any_bank() {
    let mut b = bench();
    b.bank(1, bcr(SRAM), times([1, 15, 1, 0], 0), TIMES_RESET);
    b.bank(2, bcr(SRAM), times([15, 15, 255, 0], 0), TIMES_RESET);
    b.ops_write(&[Write(Size::Half, WINDOW + BANK_SIZE, 1)]);
    b.pass(CYCLE * 100);
    b.poke(FMC + reg::BCR1, bcr(SRAM) & !WREN);
    for bits in [FMCEN, WFDIS] {
        let value = bcr(SRAM) & !WREN ^ bits;
        assert!(b.mcu.write(FMC + reg::BCR1, Size::Word, value).is_err());
    }
}
