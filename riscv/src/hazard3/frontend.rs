//! Hazard3's frontend: the instruction fetch, its FIFO, the current
//! instruction register and the branch target buffer, cycle by cycle.
//!
//! The RP2350 datasheet f6dffdf503a8, section 3.8.7, gives the cycles of
//! taken branches and of jumps, and section 3.8.7.10 describes the branch
//! predictor. How a loop's instructions line up with the fetched words
//! changes those cycles in ways the datasheet does not describe, so this
//! follows Hazard3's hdl/hazard3_frontend.v at commit 86fc4e3, which the
//! datasheet's section 3.8.1.1 points to, signal for signal. The
//! differential tests against that RTL check it.
//!
//! The bus answers every fetch in the cycle after its address phase, with
//! no wait states. A word that has no fetch behind it reads as the last
//! one fetched, as the tracer's bus holds its data. A fetch the bus fails
//! takes two cycles, as AHB's error response does, and holds up the
//! address phase behind it.
//!
//! A word that the bus cannot return at once is missing from the frontend,
//! which fetches on behind it. The core asks for the word once it needs an
//! instruction from it. On the chip the fetch goes out at once, and holds up
//! everything behind it.

use microsim_core::ComponentFault;

use super::Bus;
use crate::Answer;

/// FENCE.I, which clears the branch target buffer while it is in the
/// current instruction register, whether or not it executes.
///
/// Hazard3's hdl/hazard3_decode.v at commit 86fc4e3 decodes it from
/// whatever the register holds, and hdl/hazard3_core.v clears the buffer
/// on it.
const FENCE_I: u32 = 0x0000_100F;

/// The branch target buffer's one entry: a taken backward branch.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Btb {
    /// The branch's address.
    pub src: u32,
    /// The branch is 32 bits.
    pub wide: bool,
    /// Where it goes.
    pub target: u32,
}

/// How a fetch went.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Fetched {
    #[default]
    Done,
    /// The bus could not return the word at once.
    Missing,
    Failed,
}

/// A word in the FIFO, or on the bus.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Word {
    data: u32,
    fetched: Fetched,
    /// The halfwords marked as part of a branch predicted taken: bit 0 for
    /// the low one.
    predicted: u8,
    /// The halfwords that are part of the program's path: bit 0 for the
    /// low one. None marks an empty FIFO entry.
    valid: u8,
}

/// A halfword in the instruction buffer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Half {
    data: u16,
    fetched: Fetched,
    predicted: bool,
}

/// What the rest of the core asks of the frontend in a cycle.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Inputs {
    /// Fetch from here on: a jump, branch or trap.
    pub jump: Option<u32>,
    /// Keep the instruction in the current instruction register through
    /// the jump, and fill in behind it, as for cm.popret's return.
    pub flush_behind: bool,
    /// The halfwords the instruction that leaves stage 2 takes from the
    /// register.
    pub used: u8,
    /// Set the branch target buffer.
    pub btb_set: Option<Btb>,
    /// Clear the branch target buffer. It wins over setting it.
    pub btb_clear: bool,
}

/// Hazard3's frontend, as hdl/hazard3_frontend.v at commit 86fc4e3 has it
/// with FIFO_DEPTH 2, the C extension and the branch predictor.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct Frontend {
    /// The next word to fetch in sequence.
    fetch_addr: u32,
    /// The last fetch was the first word of a 32-bit predicted branch
    /// that spans two words, so the next fetch goes to its target.
    start_of_overhanging: bool,
    /// The word whose data phase is this cycle.
    data_phase: Option<u32>,
    /// The data phase is in the second cycle of an error response.
    failing: bool,
    /// The address phase at `fetch_addr` waits for the data phase before
    /// it, and has to stay as it is.
    held: bool,
    /// What the data phase brings back is from before a jump.
    flushing: bool,
    /// The last word the bus returned, which it holds.
    bus_data: u32,
    /// Which halfwords of the word in the data phase are valid.
    data_valid: u8,
    /// Which halfwords of the word in the address phase are valid.
    aph_valid: u8,
    /// Which halfwords of the word in the data phase are of a predicted
    /// branch.
    data_predicted: u8,
    fifo: [Word; 2],
    /// The halfwords in the instruction buffer: 0 to 3.
    level: u8,
    /// The instruction buffer: the current instruction register, then
    /// one more halfword. Past `level` it holds what was there before.
    buf: [Half; 3],
    btb: Btb,
    btb_valid: bool,
}

impl Frontend {
    /// A frontend that has just started fetching at `pc`, as after a jump.
    pub fn new<B: Bus>(bus: &mut B, pc: u32) -> Frontend {
        let mut frontend = Frontend::default();
        frontend.restart(bus, pc);
        frontend
    }

    /// Throw away what has been fetched and start again at `pc`, keeping
    /// the branch target buffer, and wait for the first instruction.
    pub fn restart<B: Bus>(&mut self, bus: &mut B, pc: u32) {
        *self = Frontend { btb: self.btb, btb_valid: self.btb_valid, ..Frontend::default() };
        self.cycle(bus, Inputs { jump: Some(pc), ..Inputs::default() });
        while !self.ready() {
            self.cycle(bus, Inputs::default());
        }
    }

    /// Whether the current instruction register holds a whole instruction.
    pub fn ready(&self) -> bool {
        match self.level {
            0 => false,
            1 => !is_wide(self.buf[0].data),
            _ => true,
        }
    }

    /// The instruction in the current instruction register: its low and
    /// high halfword, the high one meaningful only for a 32-bit one.
    pub fn instruction(&self) -> (u16, u16) {
        (self.buf[0].data, self.buf[1].data)
    }

    /// Whether fetching the halfwords of the instruction failed: the low
    /// one, and the high one.
    pub fn errors(&self) -> (bool, bool) {
        (self.buf[0].fetched == Fetched::Failed, self.buf[1].fetched == Fetched::Failed)
    }

    /// The first halfword of the instruction that is missing, if one is: 0 for
    /// the low one, or 1. Without the low one, the instruction's length is not
    /// known.
    pub fn missing(&self) -> Option<u32> {
        let [low, high, _] = &self.buf;
        if low.fetched == Fetched::Missing {
            Some(0)
        } else if high.fetched == Fetched::Missing && is_wide(low.data) {
            Some(1)
        } else {
            None
        }
    }

    /// Put in what was fetched for the instruction's missing halfword `place`,
    /// or None if its fetch failed.
    pub fn fill(&mut self, place: u32, data: Option<u16>) {
        let half = &mut self.buf[place as usize];
        let fetched = if data.is_some() { Fetched::Done } else { Fetched::Failed };
        *half = Half { data: data.unwrap_or(0), fetched, ..*half };
    }

    /// Which halfwords of the instruction are marked as a branch predicted
    /// taken: the low one, and the high one.
    pub fn predicted(&self) -> (bool, bool) {
        (self.buf[0].predicted, self.buf[1].predicted)
    }

    /// The branch target buffer's target, whether or not it is valid.
    pub fn btb_target(&self) -> u32 {
        self.btb.target
    }

    /// Whether a jump goes out in this cycle, rather than having to wait for
    /// an address phase that the bus has not taken yet.
    pub fn takes_jump(&self) -> bool {
        !self.held
    }

    /// Run until nothing changes but time, or for `cycles`, as while the
    /// core waits.
    pub fn idle<B: Bus>(&mut self, bus: &mut B, cycles: u64) {
        for _ in 0..cycles {
            let before = self.clone();
            self.cycle(bus, Inputs::default());
            if *self == before {
                break;
            }
        }
    }

    /// Run one clock cycle.
    ///
    /// A jump only comes in a cycle that [`Frontend::takes_jump`].
    #[expect(
        clippy::too_many_lines,
        reason = "one clock cycle of Hazard3's frontend, in the order of its RTL"
    )]
    pub fn cycle<B: Bus>(&mut self, bus: &mut B, inputs: Inputs) {
        let jump_now = inputs.jump.is_some();

        // The data phase.
        let mut fetched = Fetched::Done;
        let mut bus_err = false;
        if let Some(addr) = self.data_phase {
            // A fetch outside memory reads 0, as on the tracer's bus. It
            // matters only if it executes, and then the core reports it.
            let mut half = |addr: u32| match bus.fetch(addr) {
                Ok(Answer::Now(half)) => half,
                Ok(Answer::Io(_)) => {
                    fetched = Fetched::Missing;
                    0
                }
                Err(fault) => {
                    fetched = Fetched::Failed;
                    bus_err |= matches!(fault, ComponentFault::BadProgramAddress { .. });
                    0
                }
            };
            let (low, high) = (half(addr), half(addr.wrapping_add(2)));
            self.bus_data = u32::from(high) << 16 | u32::from(low);
        }
        // The first cycle of an error response has HREADY low, and the second
        // has it high. The bus takes an address phase only with HREADY high.
        let bus_ready = !bus_err || self.failing;
        let data_vld = self.data_phase.is_some() && bus_ready && !self.flushing;
        let mem = Word {
            data: self.bus_data,
            fetched,
            predicted: self.data_predicted,
            valid: self.data_valid,
        };

        // The branch target buffer's match on the word in the address
        // phase.
        let btb = self.btb;
        let match_word = self.btb_valid && self.fetch_addr >> 2 == btb.src >> 2;
        let overhanging = btb.wide && btb.src & 2 != 0;
        let jumped_beyond = !btb.wide && btb.src & 2 == 0 && self.aph_valid & 1 == 0;
        let match_current = match_word && !overhanging && !jumped_beyond;
        let match_next = match_word && overhanging;
        let match_now = match_current || self.start_of_overhanging;

        // The address phase.
        let fifo_valid = [self.fifo[0].valid != 0, self.fifo[1].valid != 0];
        let fifo_empty = !fifo_valid[0];
        let fetch_stall = fifo_valid[1] || fifo_valid[0] && self.data_phase.is_some();
        let aph = match inputs.jump {
            Some(target) => Some(target & !3),
            None => (self.held || !fetch_stall).then_some(self.fetch_addr),
        };

        // Into the instruction buffer.
        let fetch = if fifo_empty { mem } else { self.fifo[0] };
        let fetch_vld = !fifo_empty || data_vld;
        let left = self.level - inputs.used;
        let room = left <= if fetch.valid == 3 { 1 } else { 2 };
        let fifo_push = data_vld && !(room && fifo_empty);
        let fifo_pop = room && !fifo_empty;
        let half = |n: u32| Half {
            data: (fetch.data >> (16 * n)) as u16,
            fetched: fetch.fetched,
            predicted: fetch.predicted >> n & 1 != 0,
        };
        let aligned = if fetch.valid & 1 != 0 { [half(0), half(1)] } else { [half(1), half(1)] };
        let b = self.buf;
        let shifted = match inputs.used {
            2 => [b[2], b[1], b[2]],
            1 => [b[1], b[2], b[2]],
            _ => b,
        };
        let buf = if !room {
            shifted
        } else {
            match left {
                2 => [shifted[0], shifted[1], aligned[0]],
                1 => [shifted[0], aligned[0], aligned[1]],
                _ => [aligned[0], aligned[1], shifted[2]],
            }
        };
        let fill = match (room && fetch_vld, fetch.valid == 3) {
            (false, _) => 0,
            (true, true) => 2,
            (true, false) => 1,
        };
        let level = match (jump_now, inputs.flush_behind) {
            (true, true) => 1 + u8::from(is_wide(self.buf[0].data)),
            (true, false) => 0,
            (false, _) => left + fill,
        };

        // The clock edge.
        let mut fifo = self.fifo;
        for i in 0..2 {
            let next = if i == 0 { self.fifo[1] } else { Word::default() };
            let next_valid = i == 0 && fifo_valid[1];
            if fifo_pop || fifo_push && !fifo_valid[i] {
                let from = if next_valid { next } else { mem };
                fifo[i] = Word { valid: fifo[i].valid, ..from };
            }
            fifo[i].valid = if jump_now {
                0
            } else if next_valid && fifo_pop {
                next.valid
            } else if fifo_valid[i] && fifo_pop {
                if fifo_push { self.data_valid } else { 0 }
            } else if fifo_valid[i] {
                self.fifo[i].valid
            } else if fifo_push && !fifo_pop && (i == 0 || fifo_valid[i - 1]) {
                self.data_valid
            } else {
                0
            };
        }
        self.fifo = fifo;

        if inputs.btb_clear
            || u32::from(self.buf[1].data) << 16 | u32::from(self.buf[0].data) == FENCE_I
        {
            self.btb_valid = false;
        } else if let Some(set) = inputs.btb_set {
            self.btb = set;
            self.btb_valid = true;
        }

        if let Some(target) = inputs.jump {
            let valid = if target & 2 != 0 { 2 } else { 3 };
            self.start_of_overhanging = false;
            self.data_predicted = 0;
            if bus_ready {
                self.fetch_addr = (target & !3).wrapping_add(4);
                self.aph_valid = 3;
                self.data_valid = valid;
            } else {
                // The target's address phase is held until the bus takes it.
                self.fetch_addr = target & !3;
                self.aph_valid = valid;
            }
        } else if aph.is_some() && bus_ready {
            let start_of_overhanging = self.start_of_overhanging;
            self.fetch_addr =
                if match_now { btb.target & !3 } else { self.fetch_addr.wrapping_add(4) };
            self.start_of_overhanging = match_next;
            self.data_valid = if match_now && (btb.src & 2 != 0) == btb.wide {
                self.aph_valid & 1
            } else {
                self.aph_valid
            };
            self.aph_valid = if match_now && btb.target & 2 != 0 { 2 } else { 3 };
            self.data_predicted = if match_word {
                match (btb.src & 2 != 0, btb.wide) {
                    (true, _) => 2,
                    (false, true) => 3,
                    (false, false) => 1,
                }
            } else if start_of_overhanging {
                1
            } else {
                0
            };
        }
        self.held = aph.is_some() && !bus_ready;
        self.failing = !bus_ready;
        if bus_ready {
            self.data_phase = aph;
            self.flushing = false;
        } else {
            self.flushing |= jump_now;
        }
        self.level = level;
        self.buf = buf;
    }
}

/// Whether the halfword `low` starts a 32-bit instruction.
fn is_wide(low: u16) -> bool {
    low & 3 == 3
}
