//! The core's fetch unit, where the memory it fetches from has wait states.
//!
//! The Cortex-M4 fetches words ahead of the instruction that it executes.
//! 100166 0001-04 does not say how far, or when. The rules here are fitted to
//! the cycles of 720 short programs on an STM32F411RET6, at 0 to 3 wait states,
//! with its prefetch and caches on and off:
//!
//! - The unit asks for a word once the one before it has come, and holds three.
//!   A word that comes in cycle F lets its instruction decode in F + 1 and
//!   execute in F + 2.
//! - A word leaves the unit as the last instruction in it decodes. If that
//!   waits to execute, or follows a NOP that overlaps with a load or comes
//!   after a store, the word leaves as it executes.
//! - B, `B<cond>` and BL ask for their target as they decode, and other
//!   branches 3 cycles before the instruction there could execute, which for
//!   ISB is as it executes. A conditional branch starts no read of the flash
//!   until it executes.
//! - A conditional branch that is not taken takes one of the unit's cycles, and
//!   two if its target would have to be read from the flash.
//! - Where the memory keeps an address ([`WaitStates::keeps_address`]), a
//!   branch does not take back the fetch of the next word if the unit had space
//!   for it a cycle before, and while the last one came. The target follows it.
//!   An untaken conditional branch has its target fetched too, but not after
//!   such a word, unless on the system bus. CBZ and CBNZ ask for theirs as they
//!   execute. These rules are fitted to 792 programs on an nRF52840-QIAA-D.
//! - A load or store pipelines with a load only if it had come by the time the
//!   load executed.
//!
//! Where nothing waits, that comes to the cycles that the rest of the model
//! has. Of 610 programs that the rules were not fitted to, 91 % take the cycles
//! that they do on the chip, and all together take 0.4 % less.
//
// TODO: measure on hardware:
// - Untaken conditional branches while the flash is prefetched, some of which
//   take a cycle or two more or less on the chip. The rule for them is not
//   known.
// - 32-bit instructions that cross a word after a load or store, some of which
//   take a cycle more on the chip.
// - Exception entries and returns with wait states. The model has them take the
//   cycles they do without, and the first instruction wait for its own fetch.

use crate::wait_states::WaitStates;

/// The words that the unit holds.
const DEPTH: u32 = 3;

/// The words whose cycles are kept: those that the unit holds, and those that
/// the instruction being executed is in.
const KEPT: usize = 8;

/// The first address that the core fetches from over the system bus.
const SYSTEM_BUS: u32 = 0x2000_0000;

/// How far ahead of the first instruction the core asks for its word, where
/// that is not in the cycles of the branch: so that it has it, and the next, in
/// time.
const AHEAD: i64 = 4;

/// The same for a branch: the target is asked for, it comes and it decodes.
pub(super) const REFILL: i64 = 3;

/// What an instruction did that the fetch unit has to know.
pub(super) struct Executed {
    /// The cycle in which it executed, or started to.
    pub at: i64,
    /// The address of the instruction after it in memory.
    pub end: u32,
    /// It is a NOP that overlapped with a load.
    pub overlapped: bool,
    /// It is a NOP that did not, right after a store of 1 cycle.
    pub nop_after_store: bool,
}

/// Where a branch went: see [`FetchUnit::branch`].
#[derive(Clone, Copy, Debug)]
pub(super) enum Asked {
    /// The target is asked for as the branch decodes.
    Decode,
    /// The same, for a conditional branch.
    DecodeConditional,
    /// The target is asked for in this cycle.
    At(i64),
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct FetchUnit {
    /// The unit follows the code. It does not while that runs elsewhere.
    active: bool,
    /// The address of the instruction it expects next.
    next: u32,
    /// The first word since the last branch.
    first: u32,
    /// The first word that has not left the unit.
    held: u32,
    /// The word to ask for next.
    ahead: u32,
    /// The cycle from which it can be asked for, as the last one has come.
    free: i64,
    /// The cycle in which the last one was asked for.
    asked: i64,
    /// When the words came and left, by their addresses.
    came: [i64; KEPT],
    left: [i64; KEPT],
    /// When the instruction being executed had come, and when it decoded.
    fetched: i64,
    decoded: i64,
    /// It had come as the one before it decoded.
    folds: bool,
    /// When the one before it executed.
    executed: i64,
    /// The one before it is a NOP that overlapped, or followed a store.
    after_nop: bool,
    /// The length of the last instruction, if it branched to itself, and
    /// whether the time before it took as long.
    looped: Option<(u32, i64)>,
    steady: bool,
}

/// Where the cycles of the word at `addr` are kept.
fn slot(addr: u32) -> usize {
    (addr >> 2) as usize % KEPT
}

impl FetchUnit {
    /// Stop following the code, as it runs elsewhere.
    pub fn stop(&mut self) {
        self.active = false;
    }

    /// Whether the unit expects the instruction at `at` next.
    pub fn follows(&self, at: u32) -> bool {
        self.active && self.next == at
    }

    /// Whether the last instruction branches to itself and takes as long each
    /// time. `None` if the unit does not follow the code.
    pub fn is_steady(&self) -> Option<bool> {
        self.active.then_some(self.steady)
    }

    /// Start again at `target`, asked for in cycle `at`.
    fn restart(&mut self, target: u32, at: i64, earliest: i64, waits: &mut dyn WaitStates) {
        let word = target & !3;
        self.active = true;
        self.next = target;
        self.first = word;
        self.held = word;
        self.free = waits.fetch(word, at, earliest);
        self.asked = at;
        self.came[slot(word)] = self.free;
        self.ahead = word.wrapping_add(4);
    }

    /// The cycle from which there is space for the next word. `None` if the
    /// unit is full until an instruction that has not executed yet.
    fn space(&self) -> Option<i64> {
        let oldest = self.ahead.wrapping_sub(4 * DEPTH);
        if self.ahead.wrapping_sub(self.first) < 4 * DEPTH {
            return Some(i64::MIN);
        }
        (oldest < self.held).then(|| self.left[slot(oldest)])
    }

    /// The cycle in which the next word can be asked for. `None` as for
    /// [`FetchUnit::space`].
    fn room(&self) -> Option<i64> {
        self.space().map(|from| from.max(self.free))
    }

    /// Ask for the next word in cycle `at`.
    fn ask(&mut self, at: i64, waits: &mut dyn WaitStates) {
        self.free = waits.fetch(self.ahead, at, at);
        self.asked = at;
        self.came[slot(self.ahead)] = self.free;
        self.ahead = self.ahead.wrapping_add(4);
    }

    /// Ask for the word whose address is on the bus by cycle `at`, if there is
    /// one, where the memory keeps that: see [`WaitStates::keeps_address`].
    fn ask_kept(&mut self, at: i64, waits: &mut dyn WaitStates) -> bool {
        if self.free < at || !waits.keeps_address() {
            return false;
        }
        let kept = self.space().is_some_and(|from| from.max(self.asked + 1) < at);
        if kept {
            self.ask(self.free, waits);
        }
        kept
    }

    /// Ask for what the unit does before cycle `until`.
    fn run_until(&mut self, until: i64, waits: &mut dyn WaitStates) {
        while let Some(at) = self.room().filter(|&at| at < until) {
            self.ask(at, waits);
        }
    }

    /// Get the instruction of `len` bytes at `at`, which without wait states
    /// would execute in cycle `now`. `landed` if a branch from elsewhere went
    /// there. Returns the cycles it has to wait for its words.
    #[inline]
    pub fn get(
        &mut self,
        at: u32,
        len: u32,
        now: i64,
        landed: bool,
        waits: &mut dyn WaitStates,
    ) -> u32 {
        if !self.active || at != self.next {
            let asked = now - if landed { REFILL } else { AHEAD };
            self.restart(at, asked, asked, waits);
            self.executed = now - 1;
            self.decoded = asked;
            self.after_nop = false;
            self.looped = None;
            self.steady = false;
        }
        let last = at.wrapping_add(len - 2) & !3;
        while self.ahead.wrapping_sub(last) as i32 <= 0 {
            let at = self.room().unwrap_or(self.free);
            self.ask(at, waits);
        }
        self.fetched = self.came[slot(last)];
        self.folds = self.fetched < self.decoded;
        self.decoded = self.executed.max(self.fetched + 1);
        (self.decoded + 1 - now).max(0) as u32
    }

    /// Whether the instruction had come as the one before it executed, so that
    /// it can overlap with that.
    pub fn is_in_time(&self) -> bool {
        self.fetched < self.executed
    }

    /// Whether the instruction had come as the one before it decoded, so that
    /// it can fold onto that.
    pub fn can_fold(&self) -> bool {
        self.folds
    }

    /// The instruction executed, as `what` says.
    #[inline]
    pub fn execute(&mut self, what: &Executed) {
        let held = what.at > self.decoded + 1
            || what.overlapped
            || self.after_nop && self.fetched < self.executed;
        let left = if held { what.at } else { self.decoded };
        while self.held < what.end & !3 {
            self.left[slot(self.held)] = left;
            self.held += 4;
        }
        self.after_nop = what.overlapped || what.nop_after_store;
        self.executed = what.at;
        self.next = what.end;
    }

    /// The instruction read data at `addr` in cycle `at`. Returns the cycle in
    /// which that came.
    pub fn read(&mut self, addr: u32, at: i64, waits: &mut dyn WaitStates) -> i64 {
        if !self.active {
            return waits.read(addr, at).arrives;
        }
        self.run_until(at, waits);
        let read = waits.read(addr, at);
        self.free += read.delays_fetch;
        self.came[slot(self.ahead.wrapping_sub(4))] += read.delays_fetch;
        read.arrives
    }

    /// The instruction branched to `target`, which `asked` says when it asked
    /// for.
    pub fn branch(&mut self, target: u32, asked: Asked, waits: &mut dyn WaitStates) {
        let at = match asked {
            Asked::Decode | Asked::DecodeConditional => self.decoded,
            Asked::At(at) => at,
        };
        self.run_until(at, waits);
        self.ask_kept(at, waits);
        let at = at.max(self.free);
        let earliest = match asked {
            Asked::DecodeConditional => at.max(self.decoded + 1),
            _ => at,
        };
        self.restart(target, at, earliest, waits);
    }

    /// The instruction is a conditional branch to `target` that was not taken.
    pub fn branch_not_taken(&mut self, target: u32, waits: &mut dyn WaitStates) {
        self.run_until(self.decoded, waits);
        if waits.keeps_address() {
            let kept = self.ask_kept(self.decoded, waits);
            if !kept || self.decoded < self.free && target >= SYSTEM_BUS {
                self.asked = self.free.max(self.decoded);
                self.free = waits.fetch(target & !3, self.asked, self.asked);
            }
        } else if self.free <= self.decoded {
            self.free = self.decoded + 1 + i64::from(waits.misses(target));
        }
    }

    /// The instruction at `at` took `cycles`: see [`FetchUnit::is_steady`].
    pub fn took(&mut self, at: u32, cycles: i64) {
        let looped = (self.next == at).then_some((at, cycles));
        self.steady = looped.is_some() && looped == self.looped;
        self.looped = looped;
    }

    /// The core went round a loop for `cycles`, which nobody ran.
    pub fn skip(&mut self, cycles: i64) {
        for cycle in self.came.iter_mut().chain(&mut self.left).chain([
            &mut self.free,
            &mut self.asked,
            &mut self.fetched,
            &mut self.decoded,
            &mut self.executed,
        ]) {
            *cycle += cycles;
        }
    }
}
