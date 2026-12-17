//! Timer/Counter0 of the ATmega328P, in its non-PWM modes.
//!
//! The timer is not stepped every cycle. It records the cycle up to which it
//! has counted, catches up when a register is accessed, and can say at which
//! cycle it will next raise an interrupt flag. Its `async` function waits
//! for that cycle. All times here are CPU clock cycles since reset.
//!
//! Modelled: normal and CTC mode, the internal prescaler, the three
//! interrupt flags. Not modelled, and reported as a fault when selected: the
//! PWM modes, the output-compare pins, and the external clock input.
//!
//! Timing rules, from the datasheet's timing diagrams:
//! - The prescaler runs freely from reset. The timer counts at the cycles that
//!   are multiples of the selected division, so the first count after enabling
//!   the timer can come sooner than a full prescaler period.
//! - The overflow flag is raised by the count that takes the counter from 0xFF
//!   to 0. A compare flag is raised by the count that follows a match.
//! - Writing TCNT0 blocks any compare match on the following count.
//!
//! Where the datasheet says nothing, the model follows Microchip's simulator
//! core for the ATmega168P, which is compiled from Microchip's hardware
//! description (see the `microsim-mchp` crate):
//! - Reset blocks a compare match on the first count, as a write to TCNT0 does.
//!   With OCR0A and OCR0B at their reset value of 0, starting the timer raises
//!   no compare flag until the counter comes round to 0 again. Stopping and
//!   restarting the timer does not block one.
// TODO: confirm on hardware.

use std::iter;

use crate::layout::{Layout, ModelledRegister};
use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;

// Data-space addresses.
pub const TIFR0: u16 = 0x35;
pub const TCCR0A: u16 = 0x44;
pub const TCCR0B: u16 = 0x45;
pub const TCNT0: u16 = 0x46;
pub const OCR0A: u16 = 0x47;
pub const OCR0B: u16 = 0x48;
pub const TIMSK0: u16 = 0x6E;

// Bits of TIFR0 and TIMSK0.
pub const TOV: u8 = 1 << 0;
pub const OCFA: u8 = 1 << 1;
pub const OCFB: u8 = 1 << 2;
const FLAGS: u8 = TOV | OCFA | OCFB;

// Interrupt vector numbers on the ATmega328P.
pub const VECTOR_COMPA: u32 = 14;
pub const VECTOR_COMPB: u32 = 15;
pub const VECTOR_OVF: u32 = 16;

/// The registers the model implements.
pub const REGISTERS: [ModelledRegister; 7] = [
    ModelledRegister { name: "TIFR0", bytes: &[TIFR0], reset: Some(0) },
    ModelledRegister { name: "TCCR0A", bytes: &[TCCR0A], reset: Some(0) },
    ModelledRegister { name: "TCCR0B", bytes: &[TCCR0B], reset: Some(0) },
    ModelledRegister { name: "TCNT0", bytes: &[TCNT0], reset: Some(0) },
    ModelledRegister { name: "OCR0A", bytes: &[OCR0A], reset: Some(0) },
    ModelledRegister { name: "OCR0B", bytes: &[OCR0B], reset: Some(0) },
    ModelledRegister { name: "TIMSK0", bytes: &[TIMSK0], reset: Some(0) },
];

/// The interrupt vector numbers of the timer on a device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vectors {
    pub compa: u32,
    pub compb: u32,
    pub ovf: u32,
}

impl Vectors {
    /// The vectors by their names in the description's tc8 kind.
    pub const NAMES: [&str; 3] = ["COMPA", "COMPB", "OVF"];
}

impl Default for Vectors {
    /// The vectors on the ATmega328P.
    fn default() -> Self {
        Vectors { compa: VECTOR_COMPA, compb: VECTOR_COMPB, ovf: VECTOR_OVF }
    }
}

const WGM01: u8 = 1 << 1;
const WGM00: u8 = 1 << 0;
const WGM02: u8 = 1 << 3;

/// The counter itself, separate from the bookkeeping, so that the same code
/// advances the real timer and predicts its future.
#[derive(Clone, Copy, Debug)]
struct Counter {
    tcnt: u8,
    ocr_a: u8,
    ocr_b: u8,
    /// Clear the counter on a match with OCR0A.
    ctc: bool,
    /// TCNT0 was written, so the next count ignores compare matches.
    block_compare: bool,
}

impl Counter {
    /// Count once and return the flags this count raises.
    fn tick(&mut self) -> u8 {
        let value = self.tcnt;
        let compare = !std::mem::take(&mut self.block_compare);
        let mut raised = 0;
        if compare && value == self.ocr_a {
            raised |= OCFA;
        }
        if compare && value == self.ocr_b {
            raised |= OCFB;
        }
        if value == 0xFF {
            raised |= TOV;
        }
        self.tcnt =
            if compare && self.ctc && value == self.ocr_a { 0 } else { value.wrapping_add(1) };
        raised
    }

    /// Count `ticks` times, calling `raise(flags, n)` for the n-th count
    /// (starting at 1) whenever it raises flags. Stops early when `raise`
    /// returns false. Runs of counts where nothing happens are skipped in
    /// one step.
    fn advance(&mut self, ticks: u64, mut raise: impl FnMut(u8, u64) -> bool) {
        let mut done = 0;
        while done < ticks {
            let value = self.tcnt;
            // How many counts until the counter holds a value at which the
            // following count does something other than add one.
            let mut quiet = 0xFF - value;
            if !self.block_compare {
                for compare in [self.ocr_a, self.ocr_b] {
                    if compare >= value {
                        quiet = quiet.min(compare - value);
                    }
                }
            } else {
                quiet = 0;
            }
            if quiet > 0 {
                let skip = u64::from(quiet).min(ticks - done);
                self.tcnt = value + skip as u8;
                done += skip;
            } else {
                let raised = self.tick();
                done += 1;
                if raised != 0 && !raise(raised, done) {
                    return;
                }
            }
        }
    }
}

#[derive(Clone, Debug)]
pub struct Timer0 {
    counter: Counter,
    tccr0a: u8,
    tccr0b: u8,
    timsk: u8,
    tifr: u8,
    /// For each flag, the cycle at which it was raised.
    raised_at: [u64; 3],
    /// The cycle up to which the counter has been advanced.
    synced: u64,
    layout: Layout,
    vectors: Vectors,
}

impl Default for Timer0 {
    fn default() -> Self {
        Self::new()
    }
}

impl Timer0 {
    /// A timer as on the ATmega328P.
    pub fn new() -> Self {
        Timer0::placed(Layout::as_on_the_atmega328p(), Vectors::default())
    }

    /// A timer with its registers and vectors where a device has them.
    pub fn placed(layout: Layout, vectors: Vectors) -> Self {
        Timer0 {
            counter: Counter { tcnt: 0, ocr_a: 0, ocr_b: 0, ctc: false, block_compare: true },
            tccr0a: 0,
            tccr0b: 0,
            timsk: 0,
            tifr: 0,
            raised_at: [0; 3],
            synced: 0,
            layout,
            vectors,
        }
    }

    /// CPU cycles per count, or `None` while the timer is stopped.
    fn division(&self) -> Option<u64> {
        match self.tccr0b & 7 {
            1 => Some(1),
            2 => Some(8),
            3 => Some(64),
            4 => Some(256),
            5 => Some(1024),
            _ => None,
        }
    }

    /// The cycle up to which the counter has been advanced.
    pub fn synced(&self) -> u64 {
        self.synced
    }

    /// Catch up with every count at or before `cycle`.
    pub fn sync(&mut self, cycle: u64) {
        debug_assert!(cycle >= self.synced, "timer asked to go backwards");
        if let Some(division) = self.division() {
            let first = self.synced / division;
            let ticks = cycle / division - first;
            let (tifr, raised_at) = (&mut self.tifr, &mut self.raised_at);
            self.counter.advance(ticks, |raised, n| {
                for (bit, raised_at) in raised_at.iter_mut().enumerate() {
                    if raised & !*tifr & (1 << bit) != 0 {
                        *raised_at = (first + n) * division;
                    }
                }
                *tifr |= raised;
                true
            });
        }
        self.synced = cycle;
    }

    /// The cycle at which a flag in `wanted` is next raised, assuming no
    /// register is written before then.
    fn next_raise(&self, wanted: u8) -> Option<u64> {
        let division = self.division()?;
        if wanted == 0 {
            return None;
        }
        let mut counter = self.counter;
        let mut found = None;
        // Any flag that can be raised at all is raised within two trips
        // around the counter.
        counter.advance(2 * 256, |raised, n| {
            if raised & wanted != 0 {
                found = Some((self.synced / division + n) * division);
            }
            found.is_none()
        });
        found
    }

    /// Interrupt requests visible to the CPU at the instruction boundary at
    /// `cycle`, as a bit mask of vector numbers.
    ///
    /// A flag raised at one clock edge is seen by the interrupt logic from
    /// the next edge on.
    // TODO: the one-cycle delay follows from the logic being synchronous but
    // is not stated in the datasheet. Measure it on hardware.
    pub fn interrupts(&self, cycle: u64) -> u64 {
        let mut vectors = 0;
        let Vectors { compa, compb, ovf } = self.vectors;
        for (bit, vector) in [(0, ovf), (1, compa), (2, compb)] {
            if self.tifr & self.timsk & (1 << bit) != 0 && self.raised_at[bit] < cycle {
                vectors |= 1 << vector;
            }
        }
        vectors
    }

    /// The next cycle after `cycle` at which [`Timer0::interrupts`] can
    /// change without a register access. The timer must be synced to `cycle`.
    fn next_wake(&self, cycle: u64) -> Option<u64> {
        debug_assert_eq!(self.synced, cycle);
        let enabled = self.timsk & FLAGS;
        // Flags already raised but not yet visible.
        let pending = (0..3)
            .filter(|&bit| self.tifr & enabled & (1 << bit) != 0 && self.raised_at[bit] >= cycle)
            .map(|bit| self.raised_at[bit] + 1)
            .min();
        let upcoming = self.next_raise(enabled & !self.tifr).map(|raised| raised + 1);
        match (pending, upcoming) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    /// The CPU has started the handler for `vector`, which clears its flag.
    pub fn acknowledge(&mut self, vector: u32) {
        let Vectors { compa, compb, ovf } = self.vectors;
        match vector {
            _ if vector == ovf => self.tifr &= !TOV,
            _ if vector == compa => self.tifr &= !OCFA,
            _ if vector == compb => self.tifr &= !OCFB,
            _ => {}
        }
    }

    /// Read the register at `addr` during `cycle`.
    pub fn read(&mut self, addr: u16, cycle: u64) -> u8 {
        self.sync(cycle);
        match self.layout.model(addr) {
            TIFR0 => self.tifr,
            TCCR0A => self.tccr0a,
            TCCR0B => self.tccr0b,
            TCNT0 => self.counter.tcnt,
            OCR0A => self.counter.ocr_a,
            OCR0B => self.counter.ocr_b,
            TIMSK0 => self.timsk,
            _ => unreachable!("not a Timer0 register: {addr:#x}"),
        }
    }

    /// Write a register. The new value takes effect at the clock edge
    /// `cycle`. A count at that same edge still sees the old value, and a
    /// write to TCNT0 wins over it.
    pub fn write(&mut self, addr: u16, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        self.sync(cycle);
        match self.layout.model(addr) {
            // Flags are cleared by writing 1 to them.
            TIFR0 => self.tifr &= !(value & FLAGS),
            TCCR0A => {
                if value & 0xF0 != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "Timer0 output-compare pins (COM0A/COM0B)",
                    });
                }
                self.set_mode(value & 0x03, self.tccr0b)?;
            }
            TCCR0B => {
                if value & 7 > 5 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "Timer0 external clock on pin T0",
                    });
                }
                // The force-compare strobes only act on the output pins,
                // which are disconnected here, and always read as zero.
                self.set_mode(self.tccr0a, value & 0x0F)?;
            }
            TCNT0 => {
                self.counter.tcnt = value;
                self.counter.block_compare = true;
            }
            OCR0A => self.counter.ocr_a = value,
            OCR0B => self.counter.ocr_b = value,
            TIMSK0 => self.timsk = value & FLAGS,
            _ => unreachable!("not a Timer0 register: {addr:#x}"),
        }
        Ok(())
    }

    /// SBI or CBI on a register. Only TIFR0 is in range of those
    /// instructions, and there only setting a bit does anything.
    pub fn write_bit(
        &mut self,
        addr: u16,
        bit: u8,
        value: bool,
        cycle: u64,
    ) -> Result<(), PeripheralFault> {
        if self.layout.model(addr) == TIFR0 {
            return self.write(addr, if value { 1 << bit } else { 0 }, cycle);
        }
        let old = self.read(addr, cycle);
        let new = if value { old | 1 << bit } else { old & !(1 << bit) };
        self.write(addr, new, cycle)
    }

    fn set_mode(&mut self, tccr0a: u8, tccr0b: u8) -> Result<(), PeripheralFault> {
        let wgm = (tccr0a & (WGM01 | WGM00)) | (tccr0b & WGM02) >> 1;
        self.counter.ctc = match wgm {
            0 => false,
            2 => true,
            _ => return Err(PeripheralFault::Unmodelled { what: "Timer0 PWM modes" }),
        };
        self.tccr0a = tccr0a;
        self.tccr0b = tccr0b;
        Ok(())
    }
}

/// Timer/Counter0 with its registers and vectors where a device has them.
pub fn placed(layout: Layout, vectors: Vectors) -> Async<Timer0> {
    Async::new(Timer0::placed(layout, vectors), behaviour)
}

/// Catch up, and again whenever an interrupt request can change: at the
/// cycle a flag that is enabled becomes visible, and after a write or a
/// handler entry, which can move that cycle.
///
/// The counting itself is in [`Timer0::sync`], which the registers also
/// run before each access, as an access comes before this runs.
async fn behaviour(cx: Cx<Timer0>) {
    loop {
        let now = cx.now();
        let wake = cx.regs(|timer| {
            let cycle = now.max(timer.synced);
            timer.sync(cycle);
            timer.next_wake(cycle)
        });
        first(iter::once(cx.written()).chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

impl MemoryMapped for Timer0 {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(u32::from(Timer0::read(self, addr as u16, cx.cycle)))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Timer0::write(self, addr as u16, value as u8, cx.cycle)
    }

    fn write_bit(
        &mut self,
        addr: u32,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        Timer0::write_bit(self, addr as u16, bit, value, cx.cycle)
    }
}

impl Registers for Timer0 {
    fn interrupts(&self, cycle: u64) -> u64 {
        Timer0::interrupts(self, cycle)
    }

    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> bool {
        self.sync(cx.cycle.max(self.synced));
        let before = self.tifr;
        Timer0::acknowledge(self, vector);
        self.tifr != before
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A timer with the given TCCR0B clock select, started at cycle 0.
    fn running(clock_select: u8) -> Timer0 {
        let mut timer = Timer0::new();
        timer.write(TCCR0B, clock_select, 0).unwrap();
        timer
    }

    /// Reference: count one tick at a time.
    fn tick_by_tick(timer: &Timer0, ticks: u64) -> (u8, u8) {
        let mut counter = timer.counter;
        let mut flags = timer.tifr;
        for _ in 0..ticks {
            flags |= counter.tick();
        }
        (counter.tcnt, flags)
    }

    /// Without prescaling the timer counts every cycle, and overflows as it
    /// wraps to 0.
    ///
    /// DS40002061B table 15-9: CS0 = 1 is clkI/O with no prescaling. Section
    /// 15.7.1: TOV0 is set "in the same timer clock cycle as the TCNT0 becomes
    /// zero" (figure 15-8). That reset blocks the first compare match is
    /// Microchip's simulator core's, see the module doc.
    #[test]
    fn counts_every_cycle_without_prescaling() {
        let mut timer = running(1);
        assert_eq!(timer.read(TCNT0, 0), 0);
        assert_eq!(timer.read(TCNT0, 1), 1);
        assert_eq!(timer.read(TCNT0, 255), 255);
        // Reset blocked the match with OCR = 0 at the first count.
        assert_eq!(timer.read(TIFR0, 255), 0);
        assert_eq!(timer.read(TCNT0, 256), 0);
        assert_eq!(timer.read(TIFR0, 256), TOV);
        // The next time round, it matches.
        assert_eq!(timer.read(TIFR0, 257), TOV | OCFA | OCFB);
        assert_eq!(timer.raised_at, [256, 257, 257]);
    }

    /// The prescaler runs from reset, so the timer counts at multiples of its
    /// division, whenever it was started.
    ///
    /// DS40002061B section 17.2: the prescaler "is free running", and the first
    /// count comes "from 1 to N+1 system clock cycles" after the timer is
    /// enabled. Table 15-9 gives the divisions.
    #[test]
    fn prescaler_counts_at_multiples_of_the_division_since_reset() {
        // Enabled at cycle 1000 with clk/64: the first count is at 1024, not
        // 1064, because the prescaler has been running since reset.
        let mut timer = Timer0::new();
        timer.write(TCCR0B, 3, 1000).unwrap();
        assert_eq!(timer.read(TCNT0, 1023), 0);
        assert_eq!(timer.read(TCNT0, 1024), 1);
        assert_eq!(timer.read(TCNT0, 1087), 1);
        assert_eq!(timer.read(TCNT0, 1088), 2);
        for (select, division) in [(2, 8), (4, 256), (5, 1024)] {
            let mut timer = running(select);
            assert_eq!(timer.read(TCNT0, 10 * division - 1), 9);
            assert_eq!(timer.read(TCNT0, 10 * division), 10);
        }
    }

    /// A timer with no clock source keeps its count until it is started again.
    ///
    /// DS40002061B section 15.4: with CS02:0 = 0 "the timer is stopped".
    #[test]
    fn a_stopped_timer_keeps_its_count() {
        let mut timer = running(1);
        timer.write(TCCR0B, 0, 100).unwrap();
        assert_eq!(timer.read(TCNT0, 5000), 100);
        timer.write(TCCR0B, 1, 6000).unwrap();
        assert_eq!(timer.read(TCNT0, 6005), 105);
    }

    /// In CTC mode the count after a match with OCR0A clears the counter and
    /// raises OCF0A, so the counter never overflows.
    ///
    /// DS40002061B section 15.7.2: "the counter is cleared to zero when the
    /// counter value (TCNT0) matches the OCR0A". Figure 15-11 has the flag set
    /// at the count that clears it.
    #[test]
    fn ctc_mode_clears_on_compare_and_never_overflows() {
        let mut timer = Timer0::new();
        timer.write(OCR0A, 9, 0).unwrap();
        timer.write(OCR0B, 200, 0).unwrap(); // above the top: never matches
        timer.write(TCCR0A, WGM01, 0).unwrap();
        timer.write(TCCR0B, 1, 0).unwrap();
        assert_eq!(timer.read(TCNT0, 9), 9);
        assert_eq!(timer.read(TIFR0, 9), 0);
        // The count after the match clears the counter and raises the flag.
        assert_eq!(timer.read(TCNT0, 10), 0);
        assert_eq!(timer.read(TIFR0, 10), OCFA);
        assert_eq!(timer.read(TCNT0, 25), 5);
        assert_eq!(timer.read(TIFR0, 100_000), OCFA);
        assert_eq!(timer.raised_at[1], 10);
    }

    /// A write to TCNT0 blocks a compare match at the next count, and in CTC
    /// mode the counter then runs on to 0xFF.
    ///
    /// DS40002061B section 15.5.2: a write blocks "any compare match that occur
    /// in the next timer clock cycle". Section 15.7.2: a counter that misses
    /// the match has "to count to its maximum value (0xFF) and wrap around
    /// starting at 0x00".
    #[test]
    fn writing_the_counter_blocks_the_next_compare_match() {
        let mut timer = Timer0::new();
        timer.write(OCR0A, 9, 0).unwrap();
        timer.write(OCR0B, 200, 0).unwrap();
        timer.write(TCCR0A, WGM01, 0).unwrap();
        timer.write(TCCR0B, 1, 0).unwrap();
        // Writing the compare value itself: the match is missed, so in CTC
        // mode the counter runs on to 0xFF and overflows.
        timer.write(TCNT0, 9, 5).unwrap();
        assert_eq!(timer.read(TCNT0, 6), 10);
        assert_eq!(timer.read(TIFR0, 6), 0);
        assert_eq!(timer.read(TCNT0, 5 + 246), 255);
        assert_eq!(timer.read(TCNT0, 5 + 247), 0);
        // On the way it also passed OCR0B, which is normally out of reach.
        assert_eq!(timer.read(TIFR0, 5 + 247), TOV | OCFB);
        // The next time around the match happens normally.
        assert_eq!(timer.read(TCNT0, 5 + 247 + 10), 0);
        assert_eq!(timer.read(TIFR0, 5 + 247 + 10), TOV | OCFB | OCFA);
    }

    /// A flag clears when a one is written to it, or when its vector is taken.
    ///
    /// DS40002061B section 15.9.7: each flag "is cleared by hardware when
    /// executing the corresponding interrupt handling vector. Alternatively,
    /// ... by writing a logic one to the flag." Section 8.5: SBI and CBI "will
    /// only operate on the specified bit".
    #[test]
    fn flags_clear_by_writing_one_and_by_acknowledge() {
        let mut timer = running(1);
        assert_eq!(timer.read(TIFR0, 300), TOV | OCFA | OCFB);
        timer.write(TIFR0, OCFA, 300).unwrap();
        assert_eq!(timer.read(TIFR0, 300), TOV | OCFB);
        // SBI clears just that flag. CBI does nothing.
        timer.write_bit(TIFR0, 2, true, 300).unwrap();
        timer.write_bit(TIFR0, 0, false, 300).unwrap();
        assert_eq!(timer.read(TIFR0, 300), TOV);
        timer.acknowledge(VECTOR_OVF);
        assert_eq!(timer.read(TIFR0, 300), 0);
    }

    /// A flag requests its interrupt from the cycle after the one that raises
    /// it.
    ///
    /// That cycle is the first of the response's "four clock cycles minimum"
    /// (DS40002061B section 7.7.1). Microchip's simulator core agrees, see
    /// `UNSEEN` in `mega.rs`.
    #[test]
    fn interrupts_become_visible_one_cycle_after_the_flag() {
        let mut timer = running(1);
        timer.write(TIMSK0, TOV, 0).unwrap();
        assert_eq!(timer.next_wake(0), Some(257));
        timer.sync(256);
        assert_eq!(timer.read(TIFR0, 256) & TOV, TOV);
        assert_eq!(timer.interrupts(256), 0);
        assert_eq!(timer.next_wake(256), Some(257));
        timer.sync(257);
        assert_eq!(timer.interrupts(257), 1 << VECTOR_OVF);
        // A set flag whose interrupt is disabled requests nothing.
        assert_eq!(timer.read(TIFR0, 257) & OCFA, OCFA);
        // While the flag stays set, the next overflow changes nothing.
        assert_eq!(timer.next_wake(257), None);
        timer.acknowledge(VECTOR_OVF);
        assert_eq!(timer.interrupts(257), 0);
        assert_eq!(timer.next_wake(257), Some(513));
    }

    /// The timer says when it next requests an interrupt: never while stopped,
    /// or when no request can come.
    #[test]
    fn next_wake_covers_compare_interrupts_and_stopped_timers() {
        let mut timer = Timer0::new();
        timer.write(OCR0A, 100, 0).unwrap();
        timer.write(OCR0B, 40, 0).unwrap();
        timer.write(TIMSK0, OCFA | OCFB, 0).unwrap();
        assert_eq!(timer.next_wake(0), None, "stopped");
        timer.write(TCCR0B, 2, 0).unwrap(); // clk/8
        assert_eq!(timer.next_wake(0), Some(41 * 8 + 1));
        timer.sync(41 * 8 + 1);
        assert_eq!(timer.interrupts(41 * 8 + 1), 1 << VECTOR_COMPB);
        assert_eq!(timer.next_wake(41 * 8 + 1), Some(101 * 8 + 1));
        // An interrupt that can never happen: CTC below the compare value.
        let mut timer = Timer0::new();
        timer.write(OCR0A, 10, 0).unwrap();
        timer.write(OCR0B, 20, 0).unwrap();
        timer.write(TCCR0A, WGM01, 0).unwrap();
        timer.write(TIMSK0, OCFB | TOV, 0).unwrap();
        timer.write(TCCR0B, 1, 0).unwrap();
        assert_eq!(timer.next_wake(0), None);
    }

    /// Counting many ticks at once gives what counting them one by one does.
    #[test]
    fn skipping_ahead_matches_counting_tick_by_tick() {
        let mut seed = 0x2545_F491_4F6C_DD1Du64;
        let mut random = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 24) as u32
        };
        for _ in 0..3000 {
            let mut timer = Timer0::new();
            timer.counter = Counter {
                tcnt: random() as u8,
                ocr_a: random() as u8,
                ocr_b: random() as u8,
                ctc: random() % 2 == 0,
                block_compare: random() % 4 == 0,
            };
            timer.tccr0b = 1;
            let ticks = u64::from(random() % 700);
            let want = tick_by_tick(&timer, ticks);
            // In two steps, to exercise resuming.
            let split = u64::from(random()) % (ticks + 1);
            timer.sync(split);
            timer.sync(ticks);
            assert_eq!(
                (timer.counter.tcnt, timer.tifr),
                want,
                "{:?} for {ticks} ticks",
                timer.counter
            );
        }
    }

    /// The function waits for the cycle after the one that raises a flag
    /// whose interrupt is enabled, which is when the request starts. A
    /// timer that will request nothing waits for a write alone.
    #[test]
    fn the_function_waits_for_the_cycle_a_request_starts() {
        use microsim_core::peripheral::{MemoryMapped, Waits};
        use microsim_core::sim::Clock;
        use microsim_core::sim::net::Nets;

        let mut timer = placed(Layout::as_on_the_atmega328p(), Vectors::default());
        let (nets, clock, mut effects) = (Nets::new(), Clock::new(16_000_000), Vec::new());
        let mut cx = BusCx::new(0, &nets, &clock, &mut effects);
        let mut waits = Waits::default();
        let mut wake_after = |addr: u16, value: u8| {
            timer.write(u32::from(addr), Size::Byte, u32::from(value), &mut cx).unwrap();
            waits.poll(&mut timer, &mut cx);
            waits.next_cycle()
        };
        assert_eq!(wake_after(TCCR0B, 1), None, "counting, with no interrupt enabled");
        // The count at cycle 256 takes the counter from 0xFF to 0.
        assert_eq!(wake_after(TIMSK0, TOV), Some(257));
        assert_eq!(wake_after(TCCR0B, 0), None, "stopped");
    }

    /// Selecting a mode or clock the model does not have is a fault.
    ///
    /// The PWM modes, the output-compare pins and the external clock on T0
    /// (DS40002061B tables 15-2, 15-8 and 15-9) are not modelled.
    #[test]
    fn unmodelled_configurations_are_faults() {
        let mut timer = Timer0::new();
        assert!(matches!(timer.write(TCCR0A, 0x03, 0), Err(PeripheralFault::Unmodelled { .. }))); // fast PWM
        assert!(matches!(timer.write(TCCR0A, 0x80, 0), Err(PeripheralFault::Unmodelled { .. }))); // OC0A pin
        assert!(matches!(timer.write(TCCR0B, 0x07, 0), Err(PeripheralFault::Unmodelled { .. }))); // T0 pin
        assert!(matches!(timer.write(TCCR0B, 0x08, 0), Err(PeripheralFault::Unmodelled { .. }))); // WGM02
        // Nothing was changed by the rejected writes.
        assert_eq!((timer.read(TCCR0A, 0), timer.read(TCCR0B, 0)), (0, 0));
    }
}
