//! A state machine of a PIO block: RP2040 datasheet sections 3.2 and 3.4.
//!
//! [`StateMachine::step`] executes one cycle. What the state machine does
//! to the rest of its block, the pins and the IRQ flags, it returns as
//! [`Effects`], for the block to apply once every state machine has had
//! its cycle.

/// The size of the instruction memory: "Each PIO instance has a 32-slot
/// instruction memory" (section 3.2.2).
pub(super) const INSTRUCTIONS: usize = 32;

/// The depth of a FIFO, and of the two joined: "a pair of 4-word deep
/// FIFOs" (section 3.2.3.5), which "SHIFTCTRL_FJOIN can merge [...] into
/// a single 8-entry FIFO" (section 3.5.3).
pub(super) const DEPTH: usize = 4;
const JOINED: usize = 2 * DEPTH;

/// The GPIOs a PIO block sees on the RP2040: "If fewer than 32 GPIOs are
/// present, the PIO input is padded with zeroes up to 32 bits" (section
/// 3.5.6.2).
pub(super) const GPIOS: u32 = 30;

// Fields of SMx_EXECCTRL (table 391).
const SIDE_EN: u32 = 1 << 30;
const SIDE_PINDIR: u32 = 1 << 29;
const OUT_EN_SEL: u32 = 19;
const INLINE_OUT_EN: u32 = 1 << 18;
const OUT_STICKY: u32 = 1 << 17;
const WRAP_TOP: u32 = 12;
const WRAP_BOTTOM: u32 = 7;
const JMP_PIN: u32 = 24;
const STATUS_SEL: u32 = 1 << 4;
const STATUS_N: u32 = 0xF;
// Fields of SMx_SHIFTCTRL (table 392).
pub(super) const FJOIN_RX: u32 = 1 << 31;
pub(super) const FJOIN_TX: u32 = 1 << 30;
const PULL_THRESH: u32 = 25;
const PUSH_THRESH: u32 = 20;
const OUT_SHIFTDIR: u32 = 1 << 19;
const IN_SHIFTDIR: u32 = 1 << 18;
const AUTOPULL: u32 = 1 << 17;
const AUTOPUSH: u32 = 1 << 16;
// Fields of SMx_PINCTRL (table 395).
const SIDESET_COUNT: u32 = 29;
const SET_COUNT: u32 = 26;
const OUT_COUNT: u32 = 20;
const IN_BASE: u32 = 15;
const SIDESET_BASE: u32 = 10;
const SET_BASE: u32 = 5;
const OUT_BASE: u32 = 0;

/// SMx_CLKDIV, SMx_EXECCTRL, SMx_SHIFTCTRL and SMx_PINCTRL after reset
/// (tables 390 to 392 and 395).
pub(super) const CLKDIV_RESET: u32 = 0x0001_0000;
pub(super) const EXECCTRL_RESET: u32 = 0x0001_F000;
pub(super) const SHIFTCTRL_RESET: u32 = 0x000C_0000;
pub(super) const PINCTRL_RESET: u32 = 0x1400_0000;

/// A FIFO of up to [`JOINED`] words.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) struct Fifo {
    words: [u32; JOINED],
    len: u8,
}

impl Fifo {
    pub fn len(&self) -> usize {
        usize::from(self.len)
    }

    pub fn push(&mut self, word: u32) {
        self.words[self.len()] = word;
        self.len += 1;
    }

    pub fn pop(&mut self) -> Option<u32> {
        let word = (self.len > 0).then_some(self.words[0])?;
        let len = self.len();
        self.words.copy_within(1..len, 0);
        self.len -= 1;
        Some(word)
    }
}

/// What the state machines see of the pins.
pub(super) trait Pins {
    /// Whether GPIO `pin` was high when it was sampled at the clock edge
    /// `edge`: the level just before it.
    fn sample(&mut self, pin: u32, edge: u64) -> bool;
}

/// What a state machine sees of its block while it executes a cycle.
pub(super) struct Env<'a> {
    pub instructions: &'a [u16; INSTRUCTIONS],
    /// The IRQ flags at the start of the cycle.
    pub irq: u8,
    /// INPUT_SYNC_BYPASS.
    pub bypass: u32,
    /// The cycle being executed.
    pub cycle: u64,
    pub pins: &'a mut dyn Pins,
}

impl Env<'_> {
    /// The level of GPIO `pin` as the state machine sees it.
    ///
    /// "There is [...] a register stage between the input mapping logic
    /// and each state machine" (section 3.5.6.1): the state machine sees
    /// what was sampled at the edge that begins its cycle. Each GPIO has "a
    /// standard 2-flipflop synchroniser", which "adds two cycles of
    /// latency" unless INPUT_SYNC_BYPASS bypasses it (section 3.5.6.3).
    fn input(&mut self, pin: u32) -> bool {
        if pin >= GPIOS {
            return false;
        }
        let edge = match self.bypass >> pin & 1 {
            1 => self.cycle,
            _ => self.cycle.saturating_sub(2),
        };
        self.pins.sample(pin, edge)
    }

    /// The IN data bus: "a right-rotate of the GPIO input values, by
    /// PINCTRL_IN_BASE" (section 3.5.6.2). Only its `count` low bits are
    /// sampled, the others are 0.
    fn inputs(&mut self, base: u32, count: u32) -> u32 {
        (0..count).fold(0, |data, bit| data | u32::from(self.input((base + bit) % 32)) << bit)
    }
}

/// A write to the output levels or the output enables of the pins: a mask
/// and the levels in it.
pub(super) type Write = Option<(u32, u32)>;

/// What a state machine did in a cycle to its block besides itself.
#[derive(Default)]
pub(super) struct Effects {
    pub out: Write,
    pub oe: Write,
    pub irq_set: u8,
    pub irq_clear: u8,
    /// The bits of FDEBUG it set.
    pub fdebug: u32,
}

/// What came of executing an instruction.
enum Outcome {
    Stalled,
    /// It completed, jumping if it gave an address, and handing on an
    /// instruction to execute in the next cycle, by OUT EXEC or MOV EXEC.
    Done {
        jump: Option<u8>,
        exec: Option<u16>,
    },
}

const DONE: Outcome = Outcome::Done { jump: None, exec: None };

/// Why an instruction or a forced instruction has no model.
type Unmodelled = &'static str;

/// A state machine, with its configuration and its FIFOs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct StateMachine {
    /// 0 to 3, for relative IRQ indices and the bits of FDEBUG.
    index: u8,
    pub clkdiv: u32,
    pub execctrl: u32,
    pub shiftctrl: u32,
    pub pinctrl: u32,
    pub pc: u8,
    x: u32,
    y: u32,
    isr: u32,
    osr: u32,
    /// The input and output shift counts, 0 to 32.
    isr_count: u8,
    osr_count: u8,
    /// The delay cycles left before the next instruction.
    delay: u8,
    /// The instruction being executed stalled in the last cycle, so that
    /// this cycle is not its first.
    stalled: bool,
    /// The latest write of an OUT, SET or MOV to the pins or the pin
    /// directions, which OUT_STICKY asserts again.
    latest: (Write, Write),
    /// An instruction written to SMx_INSTR, which the next cycle executes.
    pub forced: Option<u16>,
    /// The instruction latch: the instruction of an OUT EXEC or MOV EXEC,
    /// or one written to SMx_INSTR that stalled (section 3.5.7).
    latch: Option<u16>,
    /// The latch holds an instruction written to SMx_INSTR: EXEC_STALLED.
    pub exec_stalled: bool,
    /// An IRQ WAIT has set its flag and waits for it to clear.
    irq_waiting: bool,
    pub tx: Fifo,
    pub rx: Fifo,
    /// The cycle of the last read of RXFn, in which its room is not seen yet.
    pub rx_read: Option<u64>,
}

impl StateMachine {
    /// State machine `index` after reset.
    ///
    /// "On PIO reset [...] the input shift counter is cleared to 0
    /// (nothing yet shifted in), and the output shift counter is
    /// initialised to 32 (nothing remaining to be shifted out; fully
    /// exhausted)" (section 3.2.3.3).
    pub fn new(index: u8) -> StateMachine {
        StateMachine {
            index,
            clkdiv: CLKDIV_RESET,
            execctrl: EXECCTRL_RESET,
            shiftctrl: SHIFTCTRL_RESET,
            pinctrl: PINCTRL_RESET,
            pc: 0,
            x: 0,
            y: 0,
            isr: 0,
            osr: 0,
            isr_count: 0,
            osr_count: 32,
            delay: 0,
            stalled: false,
            latest: (None, None),
            forced: None,
            latch: None,
            exec_stalled: false,
            irq_waiting: false,
            tx: Fifo::default(),
            rx: Fifo::default(),
            rx_read: None,
        }
    }

    /// SM_RESTART: "the following are cleared: input and output shift
    /// counters; the contents of the input shift register; the delay
    /// counter; the waiting-on-IRQ state; any stalled instruction written
    /// to SMx_INSTR or run by OUT/MOV EXEC; any pin write left asserted due
    /// to OUT_STICKY. The program counter, the contents of the output shift
    /// register and the X/Y scratch registers are not affected" (table
    /// 377). The output shift counter restarts at 32, as after reset
    /// (section 3.2.3.3).
    pub fn restart(&mut self) {
        self.isr = 0;
        (self.isr_count, self.osr_count) = (0, 32);
        self.delay = 0;
        self.latest = (None, None);
        self.latch_clear();
    }

    /// Drop the instruction in the latch, and that it stalled.
    fn latch_clear(&mut self) {
        (self.latch, self.exec_stalled) = (None, false);
        (self.stalled, self.irq_waiting) = (false, false);
    }

    /// The depths of the TX FIFO and the RX FIFO, as SHIFTCTRL joins them
    /// (section 3.5.3).
    pub fn depths(&self) -> (usize, usize) {
        match (self.shiftctrl & FJOIN_TX != 0, self.shiftctrl & FJOIN_RX != 0) {
            (false, false) => (DEPTH, DEPTH),
            (true, false) => (JOINED, 0),
            (false, true) => (0, JOINED),
            (true, true) => (0, 0),
        }
    }

    /// Whether OUT_STICKY has the state machine write the pins in every cycle.
    pub fn is_sticky(&self) -> bool {
        self.execctrl & OUT_STICKY != 0 && self.latest != (None, None)
    }

    /// Whether a push in `cycle` meets a full RX FIFO.
    fn rx_full(&self, cycle: u64) -> bool {
        self.rx.len() + usize::from(self.rx_read == Some(cycle)) >= self.depths().1
    }

    fn pull_thresh(&self) -> u8 {
        threshold(self.shiftctrl >> PULL_THRESH)
    }

    fn push_thresh(&self) -> u8 {
        threshold(self.shiftctrl >> PUSH_THRESH)
    }

    /// Execute a cycle, `enabled` or not.
    ///
    /// An instruction written to SMx_INSTR executes even on a disabled
    /// state machine, ignores its delay and does not advance the program
    /// counter. One that stalls is latched until it completes, or another is
    /// written to SMx_INSTR (section 3.5.7). Otherwise a cycle runs down the
    /// delay, or executes the latched instruction, or the one at the program
    /// counter. After that the program counter moves on to the next
    /// instruction, or from WRAP_TOP to WRAP_BOTTOM, unless the instruction
    /// jumped: "If the instruction is a jump, and the jump condition is true,
    /// the jump takes priority" (table 391). An instruction executed from the
    /// latch does not move it on.
    ///
    /// The side-set of an instruction "is not affected by stalls, and
    /// always takes place on the first cycle of the attached instruction"
    /// (section 3.2.4), including one written to SMx_INSTR. An instruction of
    /// the program that stalls begins anew after one written to SMx_INSTR, and
    /// side-sets again, as measured on an RP2040 B1. A cycle that does not
    /// execute an OUT may autopull (section 3.5.4.2).
    ///
    /// `pulse` says whether the clock divider pulses. Without it, only an
    /// instruction written to SMx_INSTR executes.
    pub fn step(
        &mut self,
        enabled: bool,
        pulse: bool,
        env: &mut Env,
    ) -> Result<Effects, Unmodelled> {
        let mut fx = Effects::default();
        if let Some(instruction) = self.forced.take() {
            if self.exec_stalled {
                self.latch_clear();
            }
            if self.latch.is_some() {
                return Err("an instruction written to SMx_INSTR while one of OUT EXEC or MOV \
                            EXEC waits in the instruction latch");
            }
            if enabled && self.delay > 0 {
                return Err("an instruction written to SMx_INSTR during a delay");
            }
            match self.execute(instruction, env, &mut fx)? {
                Outcome::Stalled if !enabled => {
                    return Err("an instruction written to SMx_INSTR of a disabled state \
                                machine that stalls");
                }
                Outcome::Stalled => {
                    (self.latch, self.exec_stalled) = (Some(instruction), true);
                    self.stalled = true;
                }
                Outcome::Done { jump, exec } => {
                    self.pc = jump.unwrap_or(self.pc);
                    self.latch = exec;
                    self.stalled = false;
                }
            }
            self.pins_write(Some(instruction), &mut fx);
            if enabled && pulse && !is_out(instruction) {
                self.autopull();
            }
            return Ok(fx);
        }
        if !enabled {
            self.pins_write(None, &mut fx);
            return Ok(fx);
        }
        if self.delay > 0 {
            self.delay -= 1;
            self.pins_write(None, &mut fx);
            self.autopull();
            return Ok(fx);
        }
        let (instruction, latched) = match self.latch {
            Some(instruction) => (instruction, true),
            None => (env.instructions[usize::from(self.pc)], false),
        };
        let first = !self.stalled;
        let outcome = self.execute(instruction, env, &mut fx)?;
        self.stalled = matches!(outcome, Outcome::Stalled);
        if let Outcome::Done { jump, exec } = outcome {
            // "Delay cycles are ignored on instructions written to the
            // INSTR register", and "Delay cycles on the initial OUT are
            // ignored, but the executee may insert delay cycles as normal"
            // (sections 3.5.7 and 3.4.5.2).
            let forced = self.exec_stalled;
            self.delay = if forced || exec.is_some() { 0 } else { self.delay_of(instruction) };
            (self.latch, self.exec_stalled) = (exec, false);
            self.pc = match jump {
                Some(address) => address,
                None if latched => self.pc,
                None if u32::from(self.pc) == self.execctrl >> WRAP_TOP & 0x1F => {
                    (self.execctrl >> WRAP_BOTTOM & 0x1F) as u8
                }
                None => (self.pc + 1) % INSTRUCTIONS as u8,
            };
        }
        self.pins_write(first.then_some(instruction), &mut fx);
        if !is_out(instruction) {
            self.autopull();
        }
        Ok(fx)
    }

    /// Complete the writes of a cycle to the pins with OUT_STICKY and the
    /// side-set of `side`, given the OUT, SET or MOV write in `fx`.
    ///
    /// OUT_STICKY: "Continuously assert the most recent OUT/SET to the
    /// pins" (table 391). A disabled state machine does so too, as measured on
    /// an RP2040 B1.
    /// "If a side-set overlaps with an OUT / SET performed by that state
    /// machine on the same cycle, the side-set takes precedence in the
    /// overlapping region" (section 3.5.6).
    fn pins_write(&mut self, side: Option<u16>, fx: &mut Effects) {
        if fx.out.is_some() || fx.oe.is_some() {
            self.latest = (fx.out, fx.oe);
        } else if self.is_sticky() {
            (fx.out, fx.oe) = self.latest;
        }
        if let Some((mask, levels)) = side.and_then(|instruction| self.side_set(instruction)) {
            let write = if self.execctrl & SIDE_PINDIR != 0 { &mut fx.oe } else { &mut fx.out };
            let (under, beneath) = write.unwrap_or_default();
            *write = Some((under | mask, beneath & !mask | levels));
        }
    }

    /// The side-set of `instruction`: the pins it writes and their levels,
    /// or None if it has none.
    ///
    /// "Up to 5 MSBs, set by SIDESET_COUNT, encode a side-set" (section
    /// 3.4.1). With SIDE_EN, "the MSB of the Delay/Side-set instruction
    /// field is used as side-set enable", and SIDESET_COUNT "is inclusive
    /// of this enable bit" (table 391). "The least-significant bit of
    /// side-set data is mapped to PINCTRL_SIDESET_BASE, continuing for
    /// PINCTRL_SIDESET_COUNT pins, minus one if EXECCTRL_SIDE_EN is set"
    /// (section 3.5.6).
    fn side_set(&self, instruction: u16) -> Write {
        let mut count = self.pinctrl >> SIDESET_COUNT;
        if count == 0 {
            return None;
        }
        let bits = u32::from(instruction >> 8 & 0x1F) >> (5 - count);
        if self.execctrl & SIDE_EN != 0 {
            count -= 1;
            if bits >> count & 1 == 0 {
                return None;
            }
        }
        Some(map(self.pinctrl >> SIDESET_BASE & 0x1F, count, bits))
    }

    /// The delay of `instruction`: "Up to 5 LSBs (5 minus SIDESET_COUNT)
    /// encode a number of idle cycles inserted between this instruction and
    /// the next" (section 3.4.1).
    fn delay_of(&self, instruction: u16) -> u8 {
        (u32::from(instruction >> 8) & mask(5 - (self.pinctrl >> SIDESET_COUNT))) as u8
    }

    /// Whether autopull is due: it is enabled, and the output shift count
    /// has reached PULL_THRESH (section 3.5.4.2).
    fn autopull_due(&self) -> bool {
        self.shiftctrl & AUTOPULL != 0 && self.osr_count >= self.pull_thresh()
    }

    /// Autopull on a cycle that does not execute an OUT: "if osr count >=
    /// threshold: if tx fifo not empty: osr = pull(); osr count = 0"
    /// (section 3.5.4.2).
    fn autopull(&mut self) {
        if self.autopull_due() {
            self.refill();
        }
    }

    /// Pull a word from the TX FIFO into the OSR, if it has one, and say
    /// whether it had.
    fn refill(&mut self) -> bool {
        let word = self.tx.pop();
        if let Some(word) = word {
            (self.osr, self.osr_count) = (word, 0);
        }
        word.is_some()
    }

    /// Execute `instruction` (section 3.4).
    #[expect(clippy::too_many_lines, reason = "one match over the PIO instructions")]
    fn execute(
        &mut self,
        instruction: u16,
        env: &mut Env,
        fx: &mut Effects,
    ) -> Result<Outcome, Unmodelled> {
        let arg = u32::from(instruction & 0xFF);
        let count = || match arg & 0x1F {
            0 => 32,
            count => count,
        };
        match instruction >> 13 {
            0 => {
                let taken = match arg >> 5 {
                    0 => true,
                    1 => self.x == 0,
                    2 => {
                        let taken = self.x != 0;
                        self.x = self.x.wrapping_sub(1);
                        taken
                    }
                    3 => self.y == 0,
                    4 => {
                        let taken = self.y != 0;
                        self.y = self.y.wrapping_sub(1);
                        taken
                    }
                    5 => self.x != self.y,
                    6 => env.input(self.execctrl >> JMP_PIN & 0x1F),
                    _ => self.osr_count < self.pull_thresh(),
                };
                let jump = taken.then_some((arg & 0x1F) as u8);
                Ok(Outcome::Done { jump, exec: None })
            }
            1 => {
                let (polarity, index) = (arg >> 7 == 1, arg & 0x1F);
                let met = match arg >> 5 & 3 {
                    0 => env.input(index) == polarity,
                    1 => env.input(((self.pinctrl >> IN_BASE) + index) & 0x1F) == polarity,
                    2 => {
                        let flag = self.irq_flag(index)?;
                        let met = (env.irq & flag != 0) == polarity;
                        // "If Polarity is 1, the selected IRQ flag is
                        // cleared by the state machine upon the wait
                        // condition being met."
                        if met && polarity {
                            fx.irq_clear |= flag;
                        }
                        met
                    }
                    _ => return Err("WAIT with the reserved source 11"),
                };
                Ok(if met { DONE } else { Outcome::Stalled })
            }
            2 => {
                let count = count();
                let data = match arg >> 5 {
                    0 => env.inputs(self.pinctrl >> IN_BASE & 0x1F, count),
                    1 => self.x,
                    2 => self.y,
                    3 => 0,
                    6 => self.isr,
                    7 => self.osr,
                    _ => return Err("IN with a reserved source"),
                };
                Ok(self.shift_in(data, count, self.rx_full(env.cycle), fx))
            }
            3 => {
                // "if osr count >= threshold: if tx fifo not empty: osr =
                // pull(); osr count = 0; stall" (section 3.5.4.2). TXSTALL
                // is for "an OUT with autopull enabled" that "stalled on
                // empty TX FIFO" (table 379).
                if self.autopull_due() {
                    if !self.refill() {
                        fx.fdebug |= TXSTALL << self.index;
                    }
                    return Ok(Outcome::Stalled);
                }
                let count = count();
                let data = self.shift_out(count);
                if self.autopull_due() {
                    self.refill();
                }
                // INLINE_OUT_EN: "If 1, use a bit of OUT data as an
                // auxiliary write enable. When used in conjunction with
                // OUT_STICKY, writes with an enable of 0 will deassert the
                // latest pin write" (table 391).
                let write = self.writes_pins(data);
                match arg >> 5 {
                    0 | 4 if !write => self.latest = (None, None),
                    0 => fx.out = Some(self.out_pins(data)),
                    1 => self.x = data,
                    2 => self.y = data,
                    3 => {}
                    4 => fx.oe = Some(self.out_pins(data)),
                    5 => return Ok(Outcome::Done { jump: Some(address(data)?), exec: None }),
                    6 => (self.isr, self.isr_count) = (data, count as u8),
                    _ => return Ok(Outcome::Done { jump: None, exec: Some(exec(data)?) }),
                }
                Ok(DONE)
            }
            4 => {
                if arg & 0x1F != 0 {
                    return Err("PUSH or PULL with bits 4 to 0 not 0");
                }
                Ok(if arg >> 7 == 0 {
                    self.push(arg, self.rx_full(env.cycle), fx)
                } else {
                    self.pull(arg, fx)
                })
            }
            5 => self.mov(arg, env, fx),
            6 => {
                if arg >> 7 != 0 {
                    return Err("IRQ with bit 7 set");
                }
                let flag = self.irq_flag(arg & 0x1F)?;
                if arg >> 6 & 1 != 0 {
                    // "If Clear is set, the Wait bit has no effect."
                    fx.irq_clear |= flag;
                    return Ok(DONE);
                }
                if self.irq_waiting {
                    // "Wait: if 1, halt until the raised flag is lowered
                    // again."
                    if env.irq & flag != 0 {
                        return Ok(Outcome::Stalled);
                    }
                    self.irq_waiting = false;
                    return Ok(DONE);
                }
                fx.irq_set |= flag;
                if arg >> 5 & 1 != 0 {
                    self.irq_waiting = true;
                    return Ok(Outcome::Stalled);
                }
                Ok(DONE)
            }
            _ => {
                // INLINE_OUT_EN does not stop a SET, as measured on an
                // RP2040 B1.
                let data = arg & 0x1F;
                match arg >> 5 {
                    0 => fx.out = Some(self.pins_set(data)),
                    1 => self.x = data,
                    2 => self.y = data,
                    4 => fx.oe = Some(self.pins_set(data)),
                    _ => return Err("SET with a reserved destination"),
                }
                Ok(DONE)
            }
        }
    }

    /// The flag an IRQ or WAIT IRQ index selects, as a mask.
    ///
    /// "The 3 LSBs specify an IRQ index from 0-7 [...] If the MSB is set,
    /// the state machine ID (0…3) is added to the IRQ index, by way of
    /// modulo-4 addition on the two LSBs" (section 3.4.9.2). Bit 3 has no
    /// meaning given.
    fn irq_flag(&self, index: u32) -> Result<u8, Unmodelled> {
        if index & 8 != 0 {
            return Err("an IRQ index with bit 3 set");
        }
        let mut flag = index & 7;
        if index & 0x10 != 0 {
            flag = (flag & 4) | ((flag + u32::from(self.index)) & 3);
        }
        Ok(1 << flag)
    }

    /// Shift `count` bits of `data` into the ISR: "First the ISR is shifted
    /// to the left or right to make room for the new input data, then the
    /// input data is copied into the gap this leaves" (section 3.4.4.2).
    ///
    /// Autopush: "if isr count >= threshold: if rx fifo is full: stall
    /// else: push(isr); isr = 0; isr count = 0" (section 3.5.4.1). RXSTALL
    /// is for "an IN with autopush enabled" that "stalled on full RX FIFO"
    /// (table 379). A stalled IN shifts nothing: it executes again in the
    /// next cycle (section 3.2.4), and samples its source again. An RP2040 B1
    /// pushes the last sample too.
    fn shift_in(&mut self, data: u32, count: u32, full: bool, fx: &mut Effects) -> Outcome {
        let data = data & mask(count);
        let isr = match (count, self.shiftctrl & IN_SHIFTDIR != 0) {
            (32, _) => data,
            (_, true) => self.isr >> count | data << (32 - count),
            (_, false) => self.isr << count | data,
        };
        let isr_count = (u32::from(self.isr_count) + count).min(32) as u8;
        if self.shiftctrl & AUTOPUSH == 0 || isr_count < self.push_thresh() {
            (self.isr, self.isr_count) = (isr, isr_count);
        } else if full {
            fx.fdebug |= RXSTALL << self.index;
            return Outcome::Stalled;
        } else {
            self.rx.push(isr);
            (self.isr, self.isr_count) = (0, 0);
        }
        DONE
    }

    /// Shift `count` bits out of the OSR: "the least significant Bit count
    /// bits of the OSR if SHIFTCTRL_OUT_SHIFTDIR is to the right,
    /// otherwise it is the most significant bits" (section 3.4.5.2).
    fn shift_out(&mut self, count: u32) -> u32 {
        let right = self.shiftctrl & OUT_SHIFTDIR != 0;
        let (data, osr) = match (count, right) {
            (32, _) => (self.osr, 0),
            (_, true) => (self.osr & mask(count), self.osr >> count),
            (_, false) => (self.osr >> (32 - count), self.osr << count),
        };
        self.osr = osr;
        self.osr_count = (u32::from(self.osr_count) + count).min(32) as u8;
        data
    }

    /// PUSH (section 3.4.6.2).
    fn push(&mut self, arg: u32, full: bool, fx: &mut Effects) -> Outcome {
        let (if_full, block) = (arg >> 6 & 1 != 0, arg >> 5 & 1 != 0);
        if if_full && self.isr_count < self.push_thresh() {
            return DONE;
        }
        if full {
            fx.fdebug |= RXSTALL << self.index;
            if block {
                return Outcome::Stalled;
            }
            // "The ISR is still cleared to all-zeroes". The datasheet
            // does not say what becomes of the shift count, which an RP2040 B1
            // clears as a PUSH that takes place does.
        } else {
            self.rx.push(self.isr);
        }
        (self.isr, self.isr_count) = (0, 0);
        DONE
    }

    /// PULL (section 3.4.7.2). "A nonblocking PULL on an empty FIFO has
    /// the same effect as MOV OSR, X".
    ///
    /// "When autopull is enabled, the behaviour of 'PULL' is altered: it
    /// becomes a no-op if the OSR is full" (section 3.5.4.2), with an OSR
    /// count of 0 (figure 44, "OSR Count (0=full)").
    fn pull(&mut self, arg: u32, fx: &mut Effects) -> Outcome {
        let (if_empty, block) = (arg >> 6 & 1 != 0, arg >> 5 & 1 != 0);
        if self.shiftctrl & AUTOPULL != 0 && self.osr_count == 0 {
            return DONE;
        }
        if if_empty && self.osr_count < self.pull_thresh() {
            return DONE;
        }
        let word = match self.tx.pop() {
            Some(word) => word,
            None if block => {
                fx.fdebug |= TXSTALL << self.index;
                return Outcome::Stalled;
            }
            None => self.x,
        };
        (self.osr, self.osr_count) = (word, 0);
        DONE
    }

    /// MOV (section 3.4.8.2).
    fn mov(&mut self, arg: u32, env: &mut Env, fx: &mut Effects) -> Result<Outcome, Unmodelled> {
        let data = match arg & 7 {
            0 => env.inputs(self.pinctrl >> IN_BASE & 0x1F, 32),
            1 => self.x,
            2 => self.y,
            3 => 0,
            // "The STATUS source has a value of all-ones or all-zeroes,
            // depending on some state machine status such as FIFO
            // full/empty, configured by EXECCTRL_STATUS_SEL": "All-ones if
            // TX FIFO level < N" or "RX FIFO level < N" (table 391).
            5 => {
                let fifo = if self.execctrl & STATUS_SEL == 0 { self.tx } else { self.rx };
                if (fifo.len() as u32) < self.execctrl & STATUS_N { !0 } else { 0 }
            }
            6 => self.isr,
            // "Note that a 'MOV' from the OSR is undefined whilst autopull
            // is enabled" (section 3.5.4.2).
            7 if self.shiftctrl & AUTOPULL != 0 => {
                return Err("MOV from the OSR with autopull, which is undefined");
            }
            7 => self.osr,
            _ => return Err("MOV with the reserved source 100"),
        };
        let data = match arg >> 3 & 3 {
            0 => data,
            1 => !data,
            2 => data.reverse_bits(),
            _ => return Err("MOV with the reserved operation 11"),
        };
        match arg >> 5 {
            // INLINE_OUT_EN, whose description has only OUT, holds for a MOV
            // too, as measured on an RP2040 B1.
            0 if !self.writes_pins(data) => self.latest = (None, None),
            0 => fx.out = Some(self.out_pins(data)),
            1 => self.x = data,
            2 => self.y = data,
            4 => return Ok(Outcome::Done { jump: None, exec: Some(exec(data)?) }),
            5 => return Ok(Outcome::Done { jump: Some(address(data)?), exec: None }),
            6 => (self.isr, self.isr_count) = (data, 0),
            7 => (self.osr, self.osr_count) = (data, 0),
            _ => return Err("MOV with the reserved destination 011"),
        }
        Ok(DONE)
    }

    /// Whether an OUT or MOV of `data` writes the pins, as INLINE_OUT_EN has
    /// it.
    fn writes_pins(&self, data: u32) -> bool {
        self.execctrl & INLINE_OUT_EN == 0 || data >> (self.execctrl >> OUT_EN_SEL & 0x1F) & 1 != 0
    }

    /// The pins an OUT or MOV writes `data` to: "The least-significant bit
    /// of OUT data is mapped to PINCTRL_OUT_BASE, and this mapping
    /// continues for PINCTRL_OUT_COUNT bits, wrapping after GPIO31"
    /// (section 3.5.6).
    fn out_pins(&self, data: u32) -> (u32, u32) {
        map(self.pinctrl >> OUT_BASE & 0x1F, self.pinctrl >> OUT_COUNT & 0x3F, data)
    }

    /// The pins a SET writes `data` to, mapped as an OUT's are, with
    /// SET_BASE and SET_COUNT.
    fn pins_set(&self, data: u32) -> (u32, u32) {
        map(self.pinctrl >> SET_BASE & 0x1F, self.pinctrl >> SET_COUNT & 7, data)
    }
}

/// TXSTALL and RXSTALL of state machine 0 in FDEBUG (table 379).
pub(super) const TXSTALL: u32 = 1 << 24;
pub(super) const RXSTALL: u32 = 1 << 0;

/// Whether `instruction` is an OUT.
fn is_out(instruction: u16) -> bool {
    instruction >> 13 == 3
}

/// A shift threshold, in which "0 for value of 32" (table 392).
fn threshold(field: u32) -> u8 {
    match field & 0x1F {
        0 => 32,
        bits => bits as u8,
    }
}

/// The `count` low bits.
fn mask(count: u32) -> u32 {
    if count >= 32 { !0 } else { (1 << count) - 1 }
}

/// The pins from `base` up, `count` of them and wrapping after GPIO31,
/// as a mask, and the bits of `data` from bit 0 up on them.
fn map(base: u32, count: u32, data: u32) -> (u32, u32) {
    let mask = mask(count).rotate_left(base);
    (mask, data.rotate_left(base) & mask)
}

/// The address of an OUT PC or MOV PC.
///
/// The datasheet does not say what an address above 31 does.
fn address(data: u32) -> Result<u8, Unmodelled> {
    u8::try_from(data)
        .ok()
        .filter(|&address| usize::from(address) < INSTRUCTIONS)
        .ok_or("a jump of OUT PC or MOV PC to an address above the instruction memory")
}

/// The instruction of an OUT EXEC or MOV EXEC.
///
/// The datasheet does not say what bits above 15 do.
fn exec(data: u32) -> Result<u16, Unmodelled> {
    u16::try_from(data).map_err(|_| "OUT EXEC or MOV EXEC of data with bits above 15 set")
}
