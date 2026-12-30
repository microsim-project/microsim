//! The phases of a command, as the registers of an OCTOSPI give them, and the
//! pins that carry them out.

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::{Finding, PeripheralFault};

use super::{
    ABDTR, ABMODE, ABSIZE, ADDTR, ADMODE, ADSIZE, BY, CKMODE, CSHT, DCYC, DDTR, DHQC, DMM, DMODE,
    DQSE, IDTR, IMODE, INDIRECT_WRITE, ISIZE, MSEL, MTYP, PRESCALER, Pins, Regs, SSHIFT, Stop,
    WRAPSIZE, field, refused, reg, undefined,
};
use crate::{Shared, supply};

/// What goes out before the data: `bytes` bytes of `value` on `lines` lines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Phase {
    pub lines: u32,
    pub bytes: u32,
    pub value: u32,
}

/// The format of a command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Format {
    pub instruction: Option<Phase>,
    /// Without its value.
    pub address: Option<Phase>,
    pub alternate: Option<Phase>,
    /// The dummy cycles.
    pub dummy: u32,
    /// The lines of the data, or 0 without a data phase.
    pub data: u32,
    pub reads: bool,
}

/// The lines of a phase whose mode is `mode`.
fn lines(mode: u32) -> Result<u32, PeripheralFault> {
    match mode {
        0..=2 => Ok(mode),
        3 => Ok(4),
        4 => refused("a phase of an OCTOSPI's command on eight lines"),
        _ => refused("a reserved mode of a phase in OCTOSPI_CCR"),
    }
}

impl Regs {
    /// The format of the command that the registers have.
    pub(super) fn format(&self) -> Result<Format, PeripheralFault> {
        let [ccr, tcr] = [reg::CCR, reg::TCR].map(|offset| self.get(offset));
        self.settings_check(ccr, tcr)?;
        let phase = |mode: u32, size: u32, value: u32| -> Result<_, PeripheralFault> {
            let (lines, bytes) = (lines(field(ccr, mode))?, field(ccr, size) + 1);
            Ok((lines > 0).then_some(Phase { lines, bytes, value }))
        };
        let format = Format {
            instruction: phase(IMODE, ISIZE, self.get(reg::IR))?,
            address: phase(ADMODE, ADSIZE, 0)?,
            alternate: phase(ABMODE, ABSIZE, self.get(reg::ABR))?,
            dummy: tcr & DCYC,
            data: lines(field(ccr, DMODE))?,
            reads: self.mode() != INDIRECT_WRITE,
        };
        let others = [format.address.is_some(), format.alternate.is_some(), format.data > 0];
        let others = others.into_iter().filter(|&other| other).count();
        if format.instruction.is_none() && others < 2 {
            // Section 28.4.4: "in case of single-phase command, the only use
            // case supported is instruction-phase-only."
            return undefined("an OCTOSPI's command of a single phase that is no instruction");
        }
        if format.reads && format.data > 1 && format.dummy == 0 {
            // Section 28.4.4: "there must be at least one dummy cycle when
            // using the dual-SPI, the quad-SPI, or the octal-SPI mode, to
            // receive data".
            return undefined("an OCTOSPI's read on two or four lines without a dummy cycle");
        }
        Ok(format)
    }

    /// Refuse what has no model, whatever the phases are.
    fn settings_check(&self, ccr: u32, tcr: u32) -> Result<(), PeripheralFault> {
        // Memory types 0 to 2 differ on eight lines alone (section 28.4.14).
        match field(self.get(reg::DCR1), MTYP) {
            0..=2 => {}
            3 => return refused("an OCTOSPI's Macronix RAM mode (OCTOSPI_DCR1 MTYP)"),
            4 | 5 => return refused("the HyperBus protocol (OCTOSPI_DCR1 MTYP)"),
            _ => return refused("a reserved memory type (OCTOSPI_DCR1 MTYP)"),
        }
        if self.cr & DMM != 0 {
            return refused("an OCTOSPI with two memories (OCTOSPI_CR DMM)");
        }
        if self.cr & MSEL != 0 {
            return refused("an OCTOSPI with a memory on IO4 to IO7 (OCTOSPI_CR MSEL)");
        }
        if ccr & (IDTR | ADDTR | ABDTR | DDTR) != 0 {
            return refused("an OCTOSPI's double transfer rate (OCTOSPI_CCR)");
        }
        if ccr & DQSE != 0 {
            return refused("an OCTOSPI's data strobe (OCTOSPI_CCR DQSE)");
        }
        if tcr & DHQC != 0 {
            return refused("an OCTOSPI's hold of a quarter cycle (OCTOSPI_TCR DHQC)");
        }
        let dcr2 = self.get(reg::DCR2);
        if dcr2 & PRESCALER == 0 {
            return refused(
                "an OCTOSPI's PRESCALER at 0, for a kernel clock whose high time the model does \
                 not follow",
            );
        }
        if dcr2 & WRAPSIZE != 0 {
            return refused("an OCTOSPI's wrapped reads (OCTOSPI_DCR2 WRAPSIZE)");
        }
        if self.get(reg::DCR4) != 0 {
            return refused("an OCTOSPI's REFRESH (OCTOSPI_DCR4)");
        }
        Ok(())
    }
}

/// The interface was stopped, by ABORT or EN.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Stopped;

/// What IO0 to IO3 are driven to.
type Outputs = [Drive; 4];

fn drive(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// IO0 to IO3 with the lowest of `bits` on the data lines, of which there are
/// `lines`: section 28.4.5.
fn outputs(lines: u32, bits: u32) -> Outputs {
    let bit = |line: u32| drive(bits >> line & 1 != 0);
    match lines {
        4 => [bit(0), bit(1), bit(2), bit(3)],
        2 => [bit(0), bit(1), Drive::Low, Drive::High],
        _ => [bit(0), Drive::HighZ, Drive::Low, Drive::High],
    }
}

/// The same in the dummy cycles before data on `lines` lines, and as it comes
/// in.
///
/// Section 28.4.5: the data lines "are in a high-impedance state during read
/// transactions, and are forced to either high or low levels during write
/// transactions", which are unknown levels here. So is IO0 on a single line.
fn dummy_outputs(lines: u32, reads: bool) -> Outputs {
    let data = if reads { Drive::HighZ } else { Drive::Unknown };
    match lines {
        4 => [data; 4],
        2 => [data, data, Drive::Low, Drive::High],
        _ => [Drive::Unknown, Drive::HighZ, Drive::Low, Drive::High],
    }
}

/// The pins during a job, with the settings that BUSY protects.
///
/// All times are cycles of the kernel clock. A cycle of CLK begins with its
/// falling edge, where the outputs change.
pub(super) struct Wires<'a> {
    pub cx: &'a Cx<Regs>,
    pins: Pins,
    /// Where the next cycle of CLK begins.
    next: u64,
    /// How long CLK is low and high.
    low: u64,
    high: u64,
    /// CLK is high between commands: clock mode 3.
    rests_high: bool,
    /// The inputs are sampled at the falling edge.
    is_shifted: bool,
    /// How long NCS stays high.
    deselected: u64,
    /// CLK is held low after its last cycle.
    is_stalled: bool,
}

impl<'a> Wires<'a> {
    pub(super) fn new(cx: &'a Cx<Regs>) -> Self {
        cx.regs(|regs| {
            let [dcr1, dcr2] = [reg::DCR1, reg::DCR2].map(|offset| regs.get(offset));
            let period = u64::from(dcr2 & PRESCALER) + 1;
            Wires {
                cx,
                pins: regs.pins,
                next: 0,
                // Section 28.7.3: "The clock signal remains low one cycle
                // longer than it stays high."
                low: period.div_ceil(2),
                high: period / 2,
                rests_high: dcr1 & CKMODE != 0,
                is_shifted: regs.get(reg::TCR) & SSHIFT != 0,
                deselected: (u64::from(field(dcr1, CSHT)) + 1) * period,
                is_stalled: false,
            }
        })
    }

    /// A cycle of CLK.
    pub(super) fn period(&self) -> u64 {
        self.low + self.high
    }

    pub(super) fn rests_high(&self) -> bool {
        self.rests_high
    }

    /// Refuse to go on once the interface is stopped.
    pub(super) fn check(&self) -> Result<(), Stopped> {
        let stopping: Option<Stop> = self.cx.regs(|regs| regs.stopping);
        if stopping.is_none() { Ok(()) } else { Err(Stopped) }
    }

    /// Have NCS fall, one cycle of CLK before that rises for the first time
    /// (section 28.4.20).
    pub(super) async fn select(&mut self) {
        let start = self.cx.regs(|regs| regs.free_at).max(self.cx.now() + 1);
        self.cx.until(start).await;
        self.frequency_check();
        self.cx.drive(self.pins.ncs, Drive::Low);
        // Section 28.4.5: "IO4 to IO7 are in output mode and forced to 0."
        self.pins.io[4..].iter().for_each(|&line| self.cx.drive(line, Drive::Low));
        self.next = start + self.high;
    }

    /// Have NCS rise, one cycle of CLK after that rose for the last time, or at
    /// once if it is stalled (section 28.4.20).
    pub(super) async fn deselect(&mut self) {
        let is_stalled = std::mem::take(&mut self.is_stalled);
        if !self.rests_high {
            self.cx.until(self.next).await;
            self.cx.drive(self.pins.clk, Drive::Low);
        }
        self.cx.until(self.next + self.low).await;
        self.cx.drive(self.pins.ncs, Drive::High);
        self.pins.io.iter().for_each(|&line| self.cx.drive(line, Drive::HighZ));
        let now = self.cx.now();
        self.cx.regs(|regs| regs.free_at = now + self.deselected);
        if is_stalled && self.rests_high {
            // Figure 162: "then CLK rises one half of a CLK cycle later".
            self.cx.until(now + self.high).await;
            self.cx.drive(self.pins.clk, Drive::High);
        }
    }

    /// Hold CLK low from the end of its last cycle.
    pub(super) async fn stall(&mut self) {
        self.cx.until(self.next).await;
        self.cx.drive(self.pins.clk, Drive::Low);
        self.is_stalled = true;
    }

    /// Go on after a stall.
    pub(super) fn resume(&mut self) {
        self.is_stalled = false;
        self.next = self.next.max(self.cx.now());
    }

    /// A cycle of CLK with `outputs`. Returns what comes in on IO0 to IO3 at
    /// its rising edge, or with SSHIFT half a cycle later, if it `samples`
    /// some.
    async fn clock(&mut self, outputs: Outputs, samples: &[usize]) -> Result<u32, Stopped> {
        self.cx.until(self.next).await;
        self.check()?;
        self.cx.drive(self.pins.clk, Drive::Low);
        for (&line, drive) in self.pins.io.iter().zip(outputs) {
            self.cx.drive(line, drive);
        }
        self.cx.until(self.next + self.low).await;
        let sampled = if self.is_shifted { 0 } else { self.sample(samples) };
        self.cx.drive(self.pins.clk, Drive::High);
        self.next += self.period();
        if self.is_shifted && !samples.is_empty() {
            self.cx.until(self.next).await;
            return Ok(self.sample(samples));
        }
        Ok(sampled)
    }

    /// The levels of `lines`, the first the lowest bit. One that floats, or is
    /// at a level nobody knows, is a finding, and reads as 0 if it is allowed.
    fn sample(&self, lines: &[usize]) -> u32 {
        lines.iter().enumerate().fold(0, |bits, (index, &line)| {
            let net = self.pins.inputs[line];
            let level = self.cx.level(net);
            let time = self.cx.nets(|_, clock| clock.time_of_edge(self.cx.now()));
            if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
                self.cx.report(finding);
            }
            bits | u32::from(level == Level::High) << index
        })
    }

    /// Send `byte` on `lines` lines, its highest bits first.
    pub(super) async fn byte_out(&mut self, byte: u8, lines: u32) -> Result<(), Stopped> {
        for shift in (0..8).step_by(lines as usize).rev() {
            self.clock(outputs(lines, u32::from(byte) >> shift), &[]).await?;
        }
        Ok(())
    }

    /// Take a byte from `lines` lines: IO1 on a single one.
    pub(super) async fn byte_in(&mut self, lines: u32) -> Result<u8, Stopped> {
        let samples: &[usize] = match lines {
            4 => &[0, 1, 2, 3],
            2 => &[0, 1],
            _ => &[1],
        };
        let mut byte = 0;
        for _ in 0..8 / lines {
            byte = byte << lines | self.clock(dummy_outputs(lines, true), samples).await?;
        }
        Ok(byte as u8)
    }

    /// Send what comes before the data of a command to `address`, with its
    /// instruction if it `instructs`.
    pub(super) async fn phases(
        &mut self,
        format: &Format,
        address: Option<u32>,
        instructs: bool,
    ) -> Result<(), Stopped> {
        let address = format.address.zip(address).map(|(phase, value)| Phase { value, ..phase });
        let instruction = format.instruction.filter(|_| instructs);
        for phase in [instruction, address, format.alternate].into_iter().flatten() {
            let bytes = phase.value.to_le_bytes();
            for &byte in bytes[..phase.bytes as usize].iter().rev() {
                self.byte_out(byte, phase.lines).await?;
            }
        }
        for _ in 0..format.dummy {
            self.clock(dummy_outputs(format.data, format.reads), &[]).await?;
        }
        Ok(())
    }

    /// Report a CLK that is faster than DS14216 rev 5 table 128 allows.
    fn frequency_check(&self) {
        let fastest = self.cx.access(|_, bus| {
            let range = bus.shared::<Shared>().clocks.range();
            fastest(range, supply::vdd(bus))
        });
        let time = self.cx.nets(|_, clock| {
            let is_too_fast = clock.hz() > fastest * self.period();
            is_too_fast.then(|| clock.time_of_edge(self.cx.now()))
        });
        if let Some(time) = time {
            self.cx.report(Finding::clock_frequency(self.pins.clk_out, time, BY));
        }
    }
}

/// The fastest CLK in the voltage range `range` with VDD at `microvolts`:
/// DS14216 rev 5 table 128.
///
/// The table has ranges 1 and 4 alone. The model takes the limit of range 1 for
/// 2 and 3, and the lower one of range 1 for a VDD between the two that it has.
pub(super) fn fastest(range: usize, microvolts: Option<i64>) -> u64 {
    match (range, microvolts) {
        (4, _) => 25_000_000,
        (_, Some(..2_700_000)) => 93_000_000,
        _ => 100_000_000,
    }
}
