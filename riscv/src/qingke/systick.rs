//! SysTick, the QingKe V2A's system timer: a 32-bit counter that counts up.
//!
//! QingKeV2_Processor_Manual V1.3, chapter 4, and CH32V003RM V1.9, section
//! 6.5.4. It requests its interrupt while STIE and CNTIF are set, and the
//! software interrupt while SWIE is.
//
// It lives in the core rather than as a peripheral on the chip's bus, as its
// interrupts go to the core's own interrupt controller and it is plain
// arithmetic on the core's cycle count.

use microsim_core::ComponentFault;

use super::pfic;

/// The registers' addresses. Table 4-1.
const STK_CTLR: u32 = 0xE000_F000;
const STK_SR: u32 = 0xE000_F004;
const STK_CNTR: u32 = 0xE000_F008;
const STK_CMPR: u32 = 0xE000_F010;

/// The bits of STK_CTLR. Table 4-2.
const STE: u32 = 1 << 0;
const STIE: u32 = 1 << 1;
const STCLK: u32 = 1 << 2;
const STRE: u32 = 1 << 3;
const SWIE: u32 = 1 << 31;

/// The core's cycles in a tick with STCLK clear: "HCLK/8 for time base".
// TODO: on hardware, check how these ticks line up with the core's cycles. The
// model takes every 8th cycle, counting from power-on.
const DIVIDER: u64 = 8;

/// The counts of a counter that goes through all its values.
const ALL: u64 = 1 << 32;

/// The timer. Its count is computed from the ticks since a register was last
/// written, so it needs no work per cycle.
#[derive(Clone, Debug, Default)]
pub(super) struct SysTick {
    control: u32,
    compare: u32,
    /// The count at cycle `anchor`.
    count: u32,
    anchor: u64,
    /// CNTIF, as of cycle `anchor`.
    reached: bool,
    /// The cycle at which CNTIF is set next, if it is clear and the counter
    /// runs.
    due: Option<u64>,
}

impl SysTick {
    /// Stop its clock at `cycle`. The registers hold until it starts again,
    /// and nothing reads or writes them meanwhile.
    pub(super) fn stop(&mut self, cycle: u64) {
        self.sync(cycle);
        self.due = None;
    }

    /// Start its clock again at `cycle`.
    pub(super) fn start(&mut self, cycle: u64) {
        self.anchor = cycle;
        self.due = self.due_find();
    }

    /// Read the register at `addr` at `cycle`.
    pub(super) fn read(&mut self, addr: u32, cycle: u64) -> Result<u32, ComponentFault> {
        self.sync(cycle);
        match addr {
            STK_CTLR => Ok(self.control),
            STK_SR => Ok(u32::from(self.reached)),
            STK_CNTR => Ok(self.count),
            STK_CMPR => Ok(self.compare),
            _ => Err(NO_REGISTER),
        }
    }

    /// Write the register at `addr`, taking effect at `cycle`.
    pub(super) fn write(
        &mut self,
        addr: u32,
        value: u32,
        cycle: u64,
    ) -> Result<(), ComponentFault> {
        self.sync(cycle);
        match addr {
            // The other bits are read-only.
            STK_CTLR => self.control = value & (STE | STIE | STCLK | STRE | SWIE),
            // "write 0 clear, write 1 invalid".
            STK_SR => self.reached &= value & 1 != 0,
            STK_CNTR => self.count = value,
            STK_CMPR => self.compare = value,
            _ => return Err(NO_REGISTER),
        }
        self.due = self.due_find();
        Ok(())
    }

    /// The interrupts that SysTick requests at `cycle`, bit n for number n: its
    /// own and the software interrupt.
    pub(super) fn requests(&self, cycle: u64) -> u64 {
        if self.control & (STIE | SWIE) == 0 {
            return 0;
        }
        let reached = self.reached || self.due.is_some_and(|due| due <= cycle);
        u64::from(self.control & STIE != 0 && reached) << pfic::SYSTICK
            | u64::from(self.control & SWIE != 0) << pfic::SOFTWARE
    }

    /// The cycle at which it requests its interrupt next, if it will.
    pub(super) fn next_event(&self) -> Option<u64> {
        self.due.filter(|_| self.control & STIE != 0)
    }

    /// The cycle at which CNTIF is set next, with the count as of `anchor`.
    fn due_find(&self) -> Option<u64> {
        if self.control & STE == 0 || self.reached {
            return None;
        }
        let ticks = self.ticks_to_reach();
        Some(if self.control & STCLK != 0 {
            self.anchor + ticks
        } else {
            (self.anchor / DIVIDER + ticks) * DIVIDER
        })
    }

    /// Bring the count and CNTIF up to `cycle`.
    fn sync(&mut self, cycle: u64) {
        let ticks = if self.control & STE == 0 {
            0
        } else if self.control & STCLK != 0 {
            cycle - self.anchor
        } else {
            cycle / DIVIDER - self.anchor / DIVIDER
        };
        (self.count, self.reached) = (self.count_after(ticks), self.reached_after(ticks));
        self.anchor = cycle;
    }

    /// The ticks to the comparison value, which is none if the count is there.
    fn ticks_to_compare(&self) -> u64 {
        u64::from(self.compare.wrapping_sub(self.count))
    }

    /// The count after `ticks`. With STRE it goes from the comparison value to
    /// 0: "Count up to the comparison value and start counting from 0 again".
    /// Without, it goes on. For that CH32V003RM V1.9, section 6.5.4.1, also
    /// has "count down to 0 and start counting down again from the maximum
    /// value", but the counter only counts up.
    fn count_after(&self, ticks: u64) -> u32 {
        let first = self.ticks_to_compare();
        if self.control & STRE == 0 || ticks <= first {
            return self.count.wrapping_add(ticks as u32);
        }
        ((ticks - first - 1) % (u64::from(self.compare) + 1)) as u32
    }

    /// The ticks until the count comes to the comparison value. If it is there
    /// already, it takes a round to come back.
    fn ticks_to_reach(&self) -> u64 {
        match self.ticks_to_compare() {
            0 if self.control & STRE != 0 => u64::from(self.compare) + 1,
            0 => ALL,
            first => first,
        }
    }

    /// Whether the count has come to the comparison value, within `ticks` or
    /// before.
    fn reached_after(&self, ticks: u64) -> bool {
        self.reached || ticks >= self.ticks_to_reach()
    }
}

const NO_REGISTER: ComponentFault =
    ComponentFault::Unmodelled { what: "an address of SysTick's that has no register" };

#[cfg(test)]
mod tests {
    use super::*;

    /// The count and CNTIF tick by tick, as chapter 4 describes them.
    fn tick(systick: &mut SysTick) {
        let restarts = systick.control & STRE != 0 && systick.count == systick.compare;
        systick.count = if restarts { 0 } else { systick.count.wrapping_add(1) };
        systick.reached |= systick.count == systick.compare;
    }

    /// The closed form gives what counting tick by tick does, also where the
    /// count starts past the comparison value and wraps at its last value.
    #[test]
    fn the_arithmetic_matches_counting_tick_by_tick() {
        for count in [0, 1, 4, 5, 9, u32::MAX - 2] {
            for compare in [0, 1, 5, u32::MAX] {
                for control in [STE | STCLK, STE | STCLK | STRE] {
                    let start = SysTick { control, compare, count, ..SysTick::default() };
                    let mut slow = start.clone();
                    for cycle in 0..40 {
                        let mut fast = start.clone();
                        fast.sync(cycle);
                        let expected = (slow.count, slow.reached);
                        assert_eq!((fast.count, fast.reached), expected, "{start:?} at {cycle}");
                        tick(&mut slow);
                    }
                }
            }
        }
    }

    /// QingKeV2_Processor_Manual V1.3, table 4-2: "0: HCLK/8 for time base".
    #[test]
    fn without_stclk_it_counts_every_8th_cycle() {
        let mut systick = SysTick::default();
        systick.write(STK_CTLR, STE, 5).unwrap();
        assert_eq!(systick.read(STK_CNTR, 7), Ok(0));
        assert_eq!(systick.read(STK_CNTR, 8), Ok(1));
        assert_eq!(systick.read(STK_CNTR, 8 * 100), Ok(100));
    }

    /// QingKeV2_Processor_Manual V1.3, table 4-2: "0: Turn off the system
    /// counter STK and the counter stops counting".
    #[test]
    fn a_stopped_counter_holds_its_count() {
        let mut systick = SysTick::default();
        assert_eq!(systick.read(STK_CNTR, 50), Ok(0));
        systick.write(STK_CTLR, STE | STCLK, 50).unwrap();
        systick.write(STK_CTLR, 0, 60).unwrap();
        assert_eq!(systick.read(STK_CNTR, 1000), Ok(10));
    }

    /// QingKeV2_Processor_Manual V1.3, table 4-3: "write 0 clear, write 1
    /// invalid".
    #[test]
    fn cntif_stays_until_a_zero_is_written() {
        let mut systick = SysTick::default();
        systick.write(STK_CMPR, 10, 0).unwrap();
        systick.write(STK_CTLR, STE | STCLK, 0).unwrap();
        assert_eq!(systick.read(STK_SR, 9), Ok(0));
        assert_eq!(systick.read(STK_SR, 10), Ok(1));
        systick.write(STK_SR, 1, 20).unwrap();
        assert_eq!(systick.read(STK_SR, 21), Ok(1));
        systick.write(STK_SR, 0, 30).unwrap();
        assert_eq!(systick.read(STK_SR, 31), Ok(0));
        // Writing 1 does not set it.
        systick.write(STK_SR, 1, 40).unwrap();
        assert_eq!(systick.read(STK_SR, 41), Ok(0));
    }

    /// QingKeV2_Processor_Manual V1.3, table 4-2: bits 30 to 4 are reserved and
    /// read-only.
    #[test]
    fn the_reserved_bits_of_stk_ctlr_read_as_zero() {
        let mut systick = SysTick::default();
        systick.write(STK_CTLR, u32::MAX, 0).unwrap();
        assert_eq!(systick.read(STK_CTLR, 1), Ok(STE | STIE | STCLK | STRE | SWIE));
    }

    /// The count holds while the clock is stopped, and the interrupt comes as
    /// much later. The time between is no multiple of STCLK's 8 cycles.
    #[test]
    fn a_stopped_clock_holds_the_count_and_the_interrupt() {
        for (clock, due) in [(STCLK, 1006), (0, 1072)] {
            let mut systick = SysTick::default();
            systick.write(STK_CMPR, 10, 0).unwrap();
            systick.write(STK_CTLR, STE | STIE | clock, 0).unwrap();
            systick.stop(8);
            assert_eq!((systick.next_event(), systick.requests(999)), (None, 0));
            systick.start(1004);
            assert_eq!(systick.next_event(), Some(due));
            assert_eq!(systick.read(STK_CNTR, 1004), Ok(if clock == 0 { 1 } else { 8 }));
        }
    }

    /// The interrupt is requested from the cycle at which CNTIF is set until
    /// software clears it, and only with STIE.
    ///
    /// QingKeV2_Processor_Manual V1.3, tables 4-2 and 4-3.
    #[test]
    fn it_requests_its_interrupt_while_cntif_is_set() {
        for (clock, due) in [(STCLK, 13), (0, 80)] {
            let mut systick = SysTick::default();
            systick.write(STK_CMPR, 10, 3).unwrap();
            systick.write(STK_CTLR, STE | clock, 3).unwrap();
            assert_eq!((systick.next_event(), systick.requests(due)), (None, 0));
            systick.write(STK_CTLR, STE | STIE | clock, 3).unwrap();
            assert_eq!(systick.next_event(), Some(due));
            assert_eq!(systick.requests(due - 1), 0);
            assert_eq!(systick.requests(due), 1 << 12);
            assert_eq!(systick.read(STK_SR, due), Ok(1));
            assert_eq!(systick.requests(due + 1), 1 << 12);
            systick.write(STK_SR, 0, due + 5).unwrap();
            assert_eq!(systick.requests(due + 5), 0);
        }
    }

    /// With STRE the count is at the comparison value once in each round.
    ///
    /// QingKeV2_Processor_Manual V1.3, table 4-2: "1: Count up to the
    /// comparison value and start counting from 0 again".
    #[test]
    fn with_stre_the_interrupt_comes_every_round() {
        let mut systick = SysTick::default();
        systick.write(STK_CMPR, 9, 0).unwrap();
        systick.write(STK_CTLR, STE | STIE | STCLK | STRE, 0).unwrap();
        assert_eq!(systick.next_event(), Some(9));
        systick.write(STK_SR, 0, 9).unwrap();
        assert_eq!(systick.next_event(), Some(19));
        systick.write(STK_SR, 0, 21).unwrap();
        assert_eq!(systick.next_event(), Some(29));
    }

    /// QingKeV2_Processor_Manual V1.3, table 4-2: "After entering software
    /// interrupt, software clear 0 is required, otherwise it is continuously
    /// triggered."
    #[test]
    fn swie_requests_the_software_interrupt_until_it_is_cleared() {
        let mut systick = SysTick::default();
        systick.write(STK_CTLR, SWIE, 0).unwrap();
        assert_eq!(systick.read(STK_CTLR, 1), Ok(SWIE));
        assert_eq!(systick.requests(1000), 1 << 14);
        systick.write(STK_CTLR, 0, 1000).unwrap();
        assert_eq!(systick.requests(1000), 0);
    }

    /// Table 4-1 has no register at 0xE000F00C.
    #[test]
    fn an_address_without_a_register_stops_the_run() {
        assert_eq!(SysTick::default().read(0xE000_F00C, 0), Err(NO_REGISTER));
        assert_eq!(SysTick::default().write(0xE000_F014, 0, 0), Err(NO_REGISTER));
    }
}
