//! The phases of a command, as the registers of an OCTOSPI give them, and the
//! pins that carry them out.

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use super::strobe::Strobe;
use super::{
    ABDTR, ABMODE, ABSIZE, ADDTR, ADMODE, ADSIZE, BY, CKMODE, CSHT, DCYC, DDTR, DHQC, DLYBYP, DMM,
    DMODE, DQSE, FRCK, IDTR, IMODE, INDIRECT_WRITE, ISIZE, LM, MAXTRAN, MSEL, MTYP, POLLING,
    PRESCALER, Pins, Regs, SSHIFT, Stop, TACC, TRWR, WZL, field, refused, reg, undefined,
};
use crate::dlyb::Input;
use crate::late::Delay;
use crate::octospim::{self, Bus};
use crate::{Shared, supply};

/// Memory type 1, which has the second byte of each two first.
const REVERSED: u32 = 1;
/// The memory types of HyperBus: its memory space and its register space.
const HYPER_MEMORY: u32 = 4;
const HYPER_REGISTERS: u32 = 5;

/// What goes out before the data: `bytes` bytes of `value` on `lines` lines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Phase {
    pub lines: u32,
    /// At double transfer rate.
    pub is_double: bool,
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
    /// The data are at double transfer rate.
    pub is_double: bool,
    /// DQS strobes the data of a read, and masks those of a write.
    pub has_strobe: bool,
    /// The second byte of each two comes first.
    pub is_reversed: bool,
    pub reads: bool,
    /// What a transaction on HyperBus has instead of the phases.
    pub hyper: Option<Hyper>,
}

/// A transaction on HyperBus, section 28.4.6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Hyper {
    /// It is to the registers of the memory.
    is_register: bool,
    /// The access time in cycles of CLK, or None for a write without a latency.
    access: Option<u32>,
    /// The access time comes twice, whatever the memory asks for.
    is_fixed: bool,
}

impl Hyper {
    /// The command and address of figure 151 and table 254, for the byte at
    /// `address`. The burst is linear.
    fn command(self, reads: bool, address: u32) -> [u8; 6] {
        let word = u64::from(address >> 1);
        let kind = u64::from(reads) << 47 | u64::from(self.is_register) << 46 | 1 << 45;
        let [_, _, bytes @ ..] = (kind | word >> 3 << 16 | word & 0b111).to_be_bytes();
        bytes
    }
}

impl Format {
    /// How many bytes of data a cycle of CLK has at least.
    pub fn unit(&self) -> usize {
        if self.data == 8 && self.is_double { 2 } else { 1 }
    }

    /// Whether a command leaves out single bytes of two with DQS.
    pub fn masks(&self) -> bool {
        // Section 28.4.6: "Memory drives DQS but master ignores" in a write
        // without a latency.
        let has_mask = self.hyper.is_none_or(|hyper| hyper.access.is_some());
        self.has_strobe && !self.reads && has_mask
    }

    fn phases(&self) -> impl Iterator<Item = Phase> {
        [self.instruction, self.address, self.alternate].into_iter().flatten()
    }
}

/// The lines of a phase whose mode is `mode`.
fn lines(mode: u32) -> Result<u32, PeripheralFault> {
    match mode {
        0..=2 => Ok(mode),
        3 => Ok(4),
        4 => Ok(8),
        _ => refused("a reserved mode of a phase in OCTOSPI_CCR"),
    }
}

/// The registers that a command's format is in: OCTOSPI_CCR and those like it.
struct Source {
    ccr: u32,
    tcr: u32,
    ir: u32,
    abr: u32,
}

impl Regs {
    /// The format of the command that the registers have.
    pub(super) fn format(&self) -> Result<Format, PeripheralFault> {
        let [ccr, tcr, ir, abr] =
            [reg::CCR, reg::TCR, reg::IR, reg::ABR].map(|offset| self.get(offset));
        self.format_of(&Source { ccr, tcr, ir, abr }, self.mode() != INDIRECT_WRITE)
    }

    /// The format of a write to the memory in its window.
    pub(super) fn write_format(&self) -> Result<Format, PeripheralFault> {
        let [ccr, tcr, ir, abr] =
            [reg::WCCR, reg::WTCR, reg::WIR, reg::WABR].map(|offset| self.get(offset));
        self.format_of(&Source { ccr, tcr, ir, abr }, false)
    }

    fn format_of(&self, source: &Source, reads: bool) -> Result<Format, PeripheralFault> {
        let &Source { ccr, tcr, ir, abr } = source;
        self.settings_check()?;
        if matches!(field(self.get(reg::DCR1), MTYP), HYPER_MEMORY | HYPER_REGISTERS) {
            return self.hyper_format(ccr, reads);
        }
        let phase = |mode: u32, double: u32, size: u32, value: u32| {
            let (lines, bytes) = (lines(field(ccr, mode))?, field(ccr, size) + 1);
            let phase = Phase { lines, is_double: ccr & double != 0, bytes, value };
            if phase.lines == 8 && phase.is_double && bytes % 2 != 0 {
                return undefined(
                    "a phase of an OCTOSPI's command of an odd number of bytes on eight lines at \
                     double transfer rate, which ends in the middle of a clock cycle",
                );
            }
            Ok((lines > 0).then_some(phase))
        };
        let format = Format {
            instruction: phase(IMODE, IDTR, ISIZE, ir)?,
            address: phase(ADMODE, ADDTR, ADSIZE, 0)?,
            alternate: phase(ABMODE, ABDTR, ABSIZE, abr)?,
            dummy: tcr & DCYC,
            data: lines(field(ccr, DMODE))?,
            is_double: ccr & DDTR != 0,
            has_strobe: ccr & DQSE != 0,
            is_reversed: field(self.get(reg::DCR1), MTYP) == REVERSED,
            reads,
            hyper: None,
        };
        let others = [format.address.is_some(), format.alternate.is_some(), format.data > 0];
        let others = others.into_iter().filter(|&other| other).count();
        if format.instruction.is_none() && others < 2 {
            // Section 28.4.4: "in case of single-phase command, the only use
            // case supported is instruction-phase-only."
            return undefined("an OCTOSPI's command of a single phase that is no instruction");
        }
        if reads {
            self.read_check(&format)?;
        }
        Ok(format)
    }

    /// The format of a transaction on HyperBus, with `ccr` in OCTOSPI_CCR or
    /// the register like it: section 28.4.6. The latencies are in OCTOSPI_HLCR,
    /// and OCTOSPI_TCR's DCYC has no effect.
    ///
    /// Section 28.4.16 only asks for an ADMODE. ST's HAL_OSPI_HyperbusCmd sets
    /// eight lines at double transfer rate for the address and the data, and
    /// nothing says what other settings do.
    fn hyper_format(&self, ccr: u32, reads: bool) -> Result<Format, PeripheralFault> {
        const EIGHT: u32 = 4 << 8 | ADDTR | 4 << 24 | DDTR;
        if self.mode() == POLLING {
            // Section 28.4.10.
            return undefined("an OCTOSPI's automatic status-polling mode on HyperBus");
        }
        if ccr & (IMODE | ADMODE | ADDTR | ABMODE | DMODE | DDTR) != EIGHT {
            return undefined(
                "a transaction of an OCTOSPI on HyperBus without an address and data on eight \
                 lines at double transfer rate alone (OCTOSPI_CCR)",
            );
        }
        if ccr & DQSE == 0 {
            return refused("an OCTOSPI on HyperBus without DQS (OCTOSPI_CCR DQSE)");
        }
        let hlcr = self.get(reg::HLCR);
        let access = field(hlcr, TACC);
        let has_latency = reads || hlcr & WZL == 0;
        if reads && access < 6 {
            return undefined(
                "a read of an OCTOSPI on HyperBus with an access time (OCTOSPI_HLCR TACC) below 6, \
                 which is a deadlock (ES0587 rev 6 section 2.3.5)",
            );
        }
        if has_latency && access == 0 {
            return undefined("a write of an OCTOSPI on HyperBus with a TACC of 0 (OCTOSPI_HLCR)");
        }
        Ok(Format {
            instruction: None,
            address: Some(Phase { lines: 8, is_double: true, bytes: 4, value: 0 }),
            alternate: None,
            dummy: 0,
            data: 8,
            is_double: true,
            has_strobe: true,
            is_reversed: false,
            reads,
            hyper: Some(Hyper {
                is_register: field(self.get(reg::DCR1), MTYP) == HYPER_REGISTERS,
                access: has_latency.then_some(access),
                is_fixed: hlcr & LM != 0,
            }),
        })
    }

    /// Check the data phase of a read.
    fn read_check(&self, format: &Format) -> Result<(), PeripheralFault> {
        if format.data > 1 && format.dummy == 0 {
            // Section 28.4.4: "there must be at least one dummy cycle when
            // using the dual-SPI, the quad-SPI, or the octal-SPI mode, to
            // receive data".
            return undefined("an OCTOSPI's read on several lines without a dummy cycle");
        }
        if format.is_double && self.get(reg::TCR) & SSHIFT != 0 {
            // Section 28.7.15.
            return undefined("an OCTOSPI's SSHIFT with data at double transfer rate");
        }
        if format.has_strobe && format.unit() == 1 {
            return refused(
                "an OCTOSPI's read with DQS (OCTOSPI_CCR DQSE) that is not on eight lines at \
                 double transfer rate, of which RM0456 has no figure",
            );
        }
        if format.unit() == 2 && format.is_reversed && !format.has_strobe {
            // Figure 148 has the first byte half a cycle later than figure 157,
            // and nothing says when it is sampled without DQS.
            return refused(
                "an OCTOSPI's read on eight lines at double transfer rate from a memory of type 1 \
                 (OCTOSPI_DCR1 MTYP) without DQS",
            );
        }
        Ok(())
    }

    /// Refuse what has no model, whatever the phases are.
    fn settings_check(&self) -> Result<(), PeripheralFault> {
        match field(self.get(reg::DCR1), MTYP) {
            0..=2 | HYPER_MEMORY | HYPER_REGISTERS => {}
            3 => return refused("an OCTOSPI's Macronix RAM mode (OCTOSPI_DCR1 MTYP)"),
            _ => return refused("a reserved memory type (OCTOSPI_DCR1 MTYP)"),
        }
        if self.get(reg::DCR1) & FRCK != 0 {
            // Section 28.7.2: "No memory or other device access is possible".
            return undefined("a command of an OCTOSPI with FRCK set (OCTOSPI_DCR1)");
        }
        self.prescaler_check()?;
        if self.cr & DMM != 0 {
            return refused("an OCTOSPI with two memories (OCTOSPI_CR DMM)");
        }
        if self.cr & MSEL != 0 {
            return refused("an OCTOSPI with a memory on IO4 to IO7 (OCTOSPI_CR MSEL)");
        }
        Ok(())
    }

    pub(super) fn prescaler_check(&self) -> Result<(), PeripheralFault> {
        if self.get(reg::DCR2) & PRESCALER != 0 {
            return Ok(());
        }
        refused(
            "an OCTOSPI's PRESCALER at 0, for a kernel clock whose high time the model does not \
             follow",
        )
    }
}

/// The interface was stopped, by ABORT or EN.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Stopped;

/// What IO0 to IO7 are driven to.
type Outputs = [Drive; 8];

/// IO4 to IO7 are "in output mode and forced to 0" but for a phase on eight
/// lines, IO3 is high and IO2 low on one line or two, and IO1 is an input on
/// one: section 28.4.5.
const RESTING: Outputs = [
    Drive::Unknown,
    Drive::HighZ,
    Drive::Low,
    Drive::High,
    Drive::Low,
    Drive::Low,
    Drive::Low,
    Drive::Low,
];

fn drive(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// IO0 to IO7 with the lowest of `bits` on the data lines, of which there are
/// `lines`.
fn outputs(lines: u32, bits: u32) -> Outputs {
    let mut outputs = RESTING;
    for (line, output) in (0..lines).zip(&mut outputs) {
        *output = drive(bits >> line & 1 != 0);
    }
    outputs
}

/// The same in the dummy cycles before data on `lines` lines, and as it comes
/// in.
///
/// Section 28.4.5: the data lines "are in a high-impedance state during read
/// transactions, and are forced to either high or low levels during write
/// transactions", which are unknown levels here. So is IO0 on a single line.
fn dummy_outputs(lines: u32, reads: bool) -> Outputs {
    let mut outputs = RESTING;
    if lines > 1 {
        outputs[..lines as usize].fill(if reads { Drive::HighZ } else { Drive::Unknown });
    }
    outputs
}

/// The lines that data on `lines` lines come in on: IO1 for a single one.
fn inputs(lines: u32) -> std::ops::Range<usize> {
    if lines == 1 { 1..2 } else { 0..lines as usize }
}

/// The most cycles of CLK that a read waits for DQS after the dummy cycles.
const MOST_WAIT: u32 = 64;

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
    /// The outputs hold for a quarter of a cycle.
    holds: bool,
    /// How long NCS stays high.
    deselected: u64,
    /// The cycles of CLK that OCTOSPI_DCR4's REFRESH has, unless it is 0.
    refresh: Option<u64>,
    /// When the command has to be over for that.
    refresh_at: Option<u64>,
    /// The same for OCTOSPI_DCR3's MAXTRAN, if the other OCTOSPI waits for the
    /// bus.
    most: Option<u64>,
    leaves_at: Option<u64>,
    /// CLK is held low after its last cycle.
    is_stalled: bool,
    /// The outputs of this command change between the edges of the kernel
    /// clock: see [`crate::late`].
    is_late: bool,
    /// The data of a read that DQS strobes.
    strobe: Option<Strobe>,
    /// How much later the delay block has a read sampled.
    sampling: Time,
}

impl<'a> Wires<'a> {
    pub(super) fn new(cx: &'a Cx<Regs>) -> Self {
        cx.regs(|regs| {
            let [dcr1, dcr2, dcr3, dcr4, tcr, hlcr] =
                [reg::DCR1, reg::DCR2, reg::DCR3, reg::DCR4, reg::TCR, reg::HLCR]
                    .map(|offset| regs.get(offset));
            let period = u64::from(dcr2 & PRESCALER) + 1;
            // Section 28.4.6: OCTOSPI_HLCR's TRWR is from NCS rising to where
            // the access time begins, which is the second falling edge of CLK
            // (figure 151), and so between two and three cycles after NCS
            // falls.
            let recovery = match field(dcr1, MTYP) {
                HYPER_MEMORY | HYPER_REGISTERS => u64::from(field(hlcr, TRWR)).saturating_sub(2),
                _ => 0,
            };
            Wires {
                cx,
                pins: regs.pins.clone(),
                next: 0,
                // Section 28.7.3: "The clock signal remains low one cycle
                // longer than it stays high."
                low: period.div_ceil(2),
                high: period / 2,
                rests_high: dcr1 & CKMODE != 0,
                is_shifted: tcr & SSHIFT != 0,
                holds: tcr & DHQC != 0,
                deselected: (u64::from(field(dcr1, CSHT)) + 1).max(recovery) * period,
                refresh: (dcr4 != 0).then_some(dcr4.into()),
                refresh_at: None,
                most: (dcr3 & MAXTRAN != 0).then_some((dcr3 & MAXTRAN).into()),
                leaves_at: None,
                is_stalled: false,
                is_late: false,
                strobe: None,
                sampling: Time::ZERO,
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

    /// The time of the cycle of the kernel clock that is processed.
    fn time(&self) -> Time {
        self.cx.nets(|_, clock| clock.time_of_edge(self.cx.now()))
    }

    /// Have NCS fall for a command of `format`, one cycle of CLK before that
    /// rises for the first time (section 28.4.20). If the OCTOSPIs share a bus,
    /// it has to be free for that.
    pub(super) async fn select(&mut self, format: &Format) -> Result<(), Stopped> {
        let start = self.cx.regs(|regs| regs.free_at).max(self.cx.now() + 1);
        self.cx.until(start).await;
        self.bus_take().await?;
        let start = self.cx.now();
        let range = self.frequency_check();
        self.strobe = None;
        self.is_late =
            self.holds || format.is_double || format.phases().any(|phase| phase.is_double);
        if self.is_late {
            let delay = self.delay(range, format.has_strobe);
            self.pins.delay.set(delay);
        }
        self.cx.drive(self.pins.ncs, Drive::Low);
        // Section 28.4.5: "IO4 to IO7 are in output mode and forced to 0."
        (4..8).for_each(|line| self.output(line, Drive::Low));
        self.next = start + self.high;
        // Section 28.7.5: "The NCS is released every REFRESH + 1 clock cycles
        // for writes, and REFRESH + 4 clock cycles for reads."
        let more = if format.reads { 4 } else { 1 };
        self.refresh_at = self.refresh.map(|cycles| self.next + (cycles + more) * self.period());
        self.leaves_at = self.most.map(|cycles| self.next + (cycles + 1) * self.period());
        Ok(())
    }

    /// Have the bus for a command, once no other OCTOSPI has it.
    async fn bus_take(&mut self) -> Result<(), Stopped> {
        let cx = self.cx;
        if let Some(what) = self.bus_check() {
            cx.fault(PeripheralFault::Undefined { what });
            return Err(Stopped);
        }
        loop {
            if let Err(stopped) = self.check() {
                cx.access(|regs, bus| octospim::bus_leave(regs.index, bus));
                return Err(stopped);
            }
            let period =
                cx.nets(|_, clock| clock.time_of_edge(cx.now() + 1) - clock.time_of_edge(cx.now()));
            let wait = match cx.access(|regs, bus| octospim::bus_take(regs.index, period, bus)) {
                Bus::Taken => return Ok(()),
                Bus::Busy => None,
                Bus::Switching(cycles) => Some(cx.until(cx.now() + cycles)),
            };
            let changed = cx.regs(|regs| regs.bus_changed).map(|net| cx.changed(net));
            first(wait.into_iter().chain(changed).chain([cx.written()])).await;
        }
    }

    /// What is wrong with the settings for a bus that the OCTOSPIs share.
    fn bus_check(&self) -> Option<&'static str> {
        if !self.cx.access(|_, bus| octospim::is_muxed(bus)) {
            return None;
        }
        if self.rests_high {
            // Section 29.4.4: "only clock mode 0 is supported". ES0499 rev 12
            // section 2.6.3 has the data of a read corrupted otherwise.
            return Some("an OCTOSPI in clock mode 3 (CKMODE) in the OCTOSPIM's multiplexed mode");
        }
        // Section 29.4.4: "either the fairness counter or the refresh timeout
        // counter of both OCTOSPI interfaces must be activated."
        (self.most.is_none() && self.refresh.is_none()).then_some(
            "an OCTOSPI in the OCTOSPIM's multiplexed mode with neither MAXTRAN nor REFRESH \
             (OCTOSPI_DCR3, OCTOSPI_DCR4)",
        )
    }

    /// When a stalled command has to end for the refresh of the memory, or for
    /// the other OCTOSPI if that waits.
    pub(super) fn cut_at(&self) -> Option<u64> {
        let leaves_at = self.leaves_at.filter(|_| self.is_bus_wanted());
        self.refresh_at.into_iter().chain(leaves_at).min()
    }

    fn is_bus_wanted(&self) -> bool {
        self.cx.access(|regs, bus| octospim::is_wanted(regs.index, bus))
    }

    /// Whether the next data come too late for the refresh of the memory, or
    /// the other OCTOSPI has waited for long enough, and the command has to end
    /// first.
    ///
    /// Section 28.4.7: "If the number of clock cycles reaches the MAXTRAN + 1
    /// value, and if the second OCTOSPI requests access, the NCS is released".
    pub(super) fn is_cut(&self, format: &Format) -> bool {
        let cycles = if format.unit() == 2 {
            1
        } else {
            u64::from(8 / format.data.max(1)).div_ceil(if format.is_double { 2 } else { 1 })
        };
        let begins = self.next.max(self.cx.now());
        self.refresh_at.is_some_and(|at| begins + cycles * self.period() > at)
            || self.leaves_at.is_some_and(|at| begins >= at) && self.is_bus_wanted()
    }

    /// When the outputs change after an edge of CLK, in the voltage range
    /// `range`: DS14216 rev 5 table 129, and 130 for a command with DQS.
    ///
    /// The tables have DHQC in range 1 alone. The model takes that for the
    /// other ranges too, and range 1 without it for ranges 2 and 3.
    fn delay(&self, range: usize, has_strobe: bool) -> Delay {
        if self.holds {
            let hz = self.cx.nets(|_, clock| clock.hz());
            let quarter = self.period() * 1_000_000_000_000 / hz / 4;
            let late = if has_strobe { 1_250 } else { 1_500 };
            let hold = Time::from_ps(quarter.saturating_sub(500));
            return Delay { hold, valid: Time::from_ps(quarter + late) };
        }
        let [hold, valid] = match (range, has_strobe) {
            (4, false) => [8_000, 19_750],
            (4, true) => [7_750, 19_500],
            (_, false) => [4_000, 9_250],
            (_, true) => [4_000, 9_500],
        };
        Delay { hold: Time::from_ps(hold), valid: Time::from_ps(valid) }
    }

    /// Drive one of IO0 to IO7.
    fn output(&self, line: usize, drive: Drive) {
        let drivers = if self.is_late { &self.pins.late } else { &self.pins.io };
        self.cx.drive(drivers[line], drive);
    }

    fn outputs(&self, outputs: Outputs) {
        (0..).zip(outputs).for_each(|(line, drive)| self.output(line, drive));
    }

    /// Drive DQS.
    fn mask(&self, drive: Drive) {
        let driver = if self.is_late { self.pins.dqs_late } else { self.pins.dqs };
        self.cx.drive(driver, drive);
    }

    /// Have NCS rise, one cycle of CLK after that rose for the last time, or at
    /// once if it is stalled (section 28.4.20).
    pub(super) async fn deselect(&mut self, format: &Format) {
        // "Because the DTR operations must finish with a falling edge, CLK is
        // low when NCS rises".
        let ends_low = format.is_double && format.data > 0;
        let is_stalled = std::mem::take(&mut self.is_stalled) || ends_low;
        if !self.rests_high || ends_low {
            self.cx.until(self.next).await;
            self.cx.drive(self.pins.clk, Drive::Low);
        }
        self.cx.until(self.next + self.low).await;
        self.cx.drive(self.pins.ncs, Drive::High);
        self.outputs([Drive::HighZ; 8]);
        self.mask(Drive::HighZ);
        self.cx.access(|regs, bus| octospim::bus_leave(regs.index, bus));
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

    /// Go on after a stall, from an edge of the kernel clock: the write that
    /// ends it may come between two.
    pub(super) fn resume(&mut self) {
        self.is_stalled = false;
        self.next = self.next.max(self.cx.now() + 1);
    }

    /// Begin a cycle of CLK with `outputs`.
    async fn fall(&mut self, outputs: Outputs) -> Result<(), Stopped> {
        self.cx.until(self.next).await;
        self.check()?;
        self.cx.drive(self.pins.clk, Drive::Low);
        self.outputs(outputs);
        self.cx.until(self.next + self.low).await;
        Ok(())
    }

    /// Have CLK rise in its cycle.
    fn rise(&mut self) {
        self.cx.drive(self.pins.clk, Drive::High);
        self.next += self.period();
    }

    /// A cycle of CLK with `outputs`. Returns what comes in on `samples` at its
    /// rising edge, or with SSHIFT half a cycle later, if there are any.
    async fn clock(
        &mut self,
        outputs: Outputs,
        samples: std::ops::Range<usize>,
    ) -> Result<u32, Stopped> {
        self.fall(outputs).await?;
        if self.sampling != Time::ZERO && !samples.is_empty() {
            // Within the high phase, as `sampling_set` checks.
            let time = self.time() + self.sampling;
            self.rise();
            self.cx.until(self.next).await;
            return Ok(self.sample_at(time, samples));
        }
        let sampled = if self.is_shifted { 0 } else { self.sample(samples.clone()) };
        self.rise();
        if self.is_shifted && !samples.is_empty() {
            self.cx.until(self.next).await;
            return Ok(self.sample(samples));
        }
        Ok(sampled)
    }

    /// A cycle of CLK at double transfer rate, with `first` from its falling
    /// edge and `second` from its rising edge on.
    async fn clock_double(
        &mut self,
        [first, second]: [Outputs; 2],
        masks: [Option<Drive>; 2],
    ) -> Result<(), Stopped> {
        self.cx.until(self.next).await;
        self.check()?;
        if let [Some(mask), _] = masks {
            self.mask(mask);
        }
        self.fall(first).await?;
        self.outputs(second);
        if let [_, Some(mask)] = masks {
            self.mask(mask);
        }
        self.rise();
        Ok(())
    }

    /// The levels of `lines`, the first the lowest bit. One that floats, or is
    /// at a level nobody knows, is a finding, and reads as 0 if it is allowed.
    fn sample(&self, lines: std::ops::Range<usize>) -> u32 {
        self.sample_at(self.time(), lines)
    }

    /// The same at `time`, which is now or before.
    fn sample_at(&self, time: Time, lines: std::ops::Range<usize>) -> u32 {
        (0..).zip(&self.pins.inputs[lines]).fold(0, |bits, (index, &net)| {
            let level = self.cx.nets(|nets, _| nets.level_at(net, time));
            if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
                self.cx.report(finding);
            }
            bits | u32::from(level == Level::High) << index
        })
    }

    /// Send `bytes` on `lines` lines, the highest bits of each first. At double
    /// transfer rate they end with a cycle of CLK.
    async fn send(&mut self, bytes: &[u8], lines: u32, is_double: bool) -> Result<(), Stopped> {
        let mut first = None;
        for &byte in bytes {
            for shift in (0..8).step_by(lines as usize).rev() {
                let outputs = outputs(lines, u32::from(byte) >> shift);
                if !is_double {
                    self.clock(outputs, 0..0).await?;
                } else if let Some(first) = first.take() {
                    self.clock_double([first, outputs], [None; 2]).await?;
                } else {
                    first = Some(outputs);
                }
            }
        }
        Ok(())
    }

    /// Send the data of a [`Format::unit`], with None for a byte that DQS has
    /// the memory leave out.
    pub(super) async fn data_out(
        &mut self,
        format: &Format,
        bytes: [Option<u8>; 2],
    ) -> Result<(), Stopped> {
        if format.unit() == 1 {
            if format.has_strobe {
                self.cx.until(self.next).await;
                self.mask(Drive::Low);
            }
            let byte = bytes[0].expect("a single byte is not masked");
            return self.send(&[byte], format.data, format.is_double).await;
        }
        let [first, second] = if format.is_reversed { [bytes[1], bytes[0]] } else { bytes };
        if !format.masks() && (first.is_none() || second.is_none()) {
            self.cx.fault(PeripheralFault::Undefined {
                what: "a write of an OCTOSPI on HyperBus without a latency (OCTOSPI_HLCR WZL) of a \
                       single byte of two, which has no mask",
            });
            return Err(Stopped);
        }
        let masks = [first, second].map(|byte| format.masks().then_some(drive(byte.is_none())));
        let levels = [first, second].map(|byte| match byte {
            Some(byte) => outputs(8, byte.into()),
            None => [Drive::Unknown; 8],
        });
        self.clock_double(levels, masks).await
    }

    /// Take the data of a [`Format::unit`], one byte or two.
    pub(super) async fn data_in(&mut self, format: &Format) -> Result<[Option<u8>; 2], Stopped> {
        if format.unit() == 1 {
            let (lines, samples) = (format.data, inputs(format.data));
            let resting = dummy_outputs(lines, true);
            let mut byte = 0;
            if format.is_double {
                for _ in 0..4 / lines {
                    let [first, second] = self.double_in(resting, samples.clone()).await?;
                    byte = byte << (2 * lines) | first << lines | second;
                }
            } else {
                for _ in 0..8 / lines {
                    byte = byte << lines | self.clock(resting, samples.clone()).await?;
                }
            }
            return Ok([Some(byte as u8), None]);
        }
        let [first, second] = if format.has_strobe {
            self.strobed_in().await?
        } else {
            self.double_in(dummy_outputs(8, true), 0..8).await?.map(|byte| byte as u8)
        };
        let bytes = if format.is_reversed { [second, first] } else { [first, second] };
        Ok(bytes.map(Some))
    }

    /// A cycle of CLK at double transfer rate in which `samples` come in, at
    /// its rising edge and the falling one after it: section 28.4.5, "on the
    /// following, opposite edge".
    async fn double_in(
        &mut self,
        outputs: Outputs,
        samples: std::ops::Range<usize>,
    ) -> Result<[u32; 2], Stopped> {
        self.fall(outputs).await?;
        let first = self.sample(samples.clone());
        self.rise();
        self.cx.until(self.next).await;
        Ok([first, self.sample(samples)])
    }

    /// The next two bytes that DQS strobes, with cycles of CLK until they are
    /// there.
    async fn strobed_in(&mut self) -> Result<[u8; 2], Stopped> {
        for _ in 0..MOST_WAIT {
            let now = self.time();
            let strobe = self.strobe.as_mut().expect("begun with the dummy cycles");
            let findings = self.cx.nets(|nets, _| strobe.follow(nets, now));
            let bytes = strobe.next();
            findings.into_iter().for_each(|finding| self.cx.report(finding));
            if let Some(bytes) = bytes {
                return Ok(bytes);
            }
            self.clock(dummy_outputs(8, true), 0..0).await?;
        }
        self.cx.fault(PeripheralFault::Undefined {
            what: "an OCTOSPI's read with DQS (OCTOSPI_CCR DQSE) from a memory that does not \
                   strobe it",
        });
        Err(Stopped)
    }

    /// Send what comes before the data of a command to `address`, with its
    /// instruction if it `instructs`.
    pub(super) async fn phases(
        &mut self,
        format: &Format,
        address: Option<u32>,
        instructs: bool,
    ) -> Result<(), Stopped> {
        if format.reads {
            self.sampling_set(format)?;
        }
        if let Some(hyper) = format.hyper {
            let address = address.expect("a transaction on HyperBus has an address");
            return self.hyper_phases(hyper, format.reads, address).await;
        }
        let address = format.address.zip(address).map(|(phase, value)| Phase { value, ..phase });
        let instruction = format.instruction.filter(|_| instructs);
        for phase in [instruction, address, format.alternate].into_iter().flatten() {
            let bytes = phase.value.to_be_bytes();
            let bytes = &bytes[4 - phase.bytes as usize..];
            self.send(bytes, phase.lines, phase.is_double).await?;
        }
        if format.reads && format.has_strobe {
            self.strobe_begin().await;
        }
        for _ in 0..format.dummy {
            self.clock(dummy_outputs(format.data, format.reads), 0..0).await?;
        }
        Ok(())
    }

    /// Take the delay of the delay block for a read of `format`.
    ///
    /// Section 28.7.2: without DLYBYP, "the internal sampling clock (called
    /// feedback clock) or the DQS data strobe external signal is delayed by the
    /// delay block".
    fn sampling_set(&mut self, format: &Format) -> Result<(), Stopped> {
        let is_bypassed = self.cx.regs(|regs| regs.get(reg::DCR1) & DLYBYP != 0);
        let link =
            self.cx.access(|regs, bus| bus.shared::<Shared>().u5.delay_blocks.octospis[regs.index]);
        let delay = if is_bypassed { Some(Time::ZERO) } else { link.delay() };
        let Some(delay) = delay else {
            self.cx.fault(PeripheralFault::Undefined {
                what: "an OCTOSPI's read with the output of its delay block off (DLYB_CR SEN)",
            });
            return Err(Stopped);
        };
        self.sampling = delay;
        let [now, falls] = [0, self.high].map(|cycles| self.cx.now() + cycles);
        let high = self.cx.nets(|_, clock| clock.time_of_edge(falls) - clock.time_of_edge(now));
        let is_late = delay > high || self.is_shifted || format.is_double;
        if delay != Time::ZERO && !format.has_strobe && is_late {
            self.cx.fault(PeripheralFault::Unmodelled {
                what: "an OCTOSPI's read without DQS that its delay block has sampled at the next \
                       edge of CLK or beyond, at double transfer rate or with SSHIFT",
            });
            return Err(Stopped);
        }
        Ok(())
    }

    /// Have CLK run on for the delay block, with NCS high, until the interface
    /// is stopped: section 28.7.2.
    pub(super) async fn run_free(&mut self) -> Result<(), Stopped> {
        self.bus_take().await?;
        self.frequency_check();
        let [now, falls, end] = [0, self.high, self.period()].map(|cycles| self.cx.now() + cycles);
        let [edge, falls, end] =
            self.cx.nets(|_, clock| [now, falls, end].map(|cycle| clock.time_of_edge(cycle)));
        let input = Input { edge, period: end - edge, high: falls - edge };
        self.cx.access(|regs, bus| {
            bus.shared_mut::<Shared>().u5.delay_blocks.octospis[regs.index].input = Some(input);
        });
        self.next = now;
        while self.check().is_ok() {
            self.cx.drive(self.pins.clk, Drive::High);
            self.cx.until(self.next + self.high).await;
            self.cx.drive(self.pins.clk, Drive::Low);
            self.next += self.period();
            self.cx.until(self.next).await;
        }
        self.cx.access(|regs, bus| {
            bus.shared_mut::<Shared>().u5.delay_blocks.octospis[regs.index].input = None;
            regs.rest(bus);
            octospim::bus_leave(regs.index, bus);
        });
        Err(Stopped)
    }

    /// Follow DQS from the end of the last cycle of CLK on.
    async fn strobe_begin(&mut self) {
        self.cx.until(self.next).await;
        let window = self.cx.regs(|regs| regs.limits.strobe)[usize::from(self.range() == 4)];
        let (time, pins) = (self.time(), &self.pins);
        let new = self.cx.nets(|nets, _| {
            Strobe::new(pins.dqs_in, pins.inputs, window, self.sampling, nets, time)
        });
        self.strobe = Some(new);
    }

    /// Send the command and address of a transaction on HyperBus, and let the
    /// latency pass: section 28.4.6.
    async fn hyper_phases(
        &mut self,
        hyper: Hyper,
        reads: bool,
        address: u32,
    ) -> Result<(), Stopped> {
        self.send(&hyper.command(reads, address), 8, true).await?;
        let Some(access) = hyper.access else { return Ok(()) };
        // The third rising edge of CLK, three cycles after NCS fell: DS14216
        // rev 5 table 130 has DQS valid by then (tv(RWDS)).
        let is_twice = hyper.is_fixed || self.is_dqs_high();
        if reads {
            self.strobe_begin().await;
        }
        // The access time begins a cycle before the address is through (figure
        // 151).
        let cycles = access * if is_twice { 2 } else { 1 } - 1;
        for left in (0..cycles).rev() {
            if !reads && left == 0 {
                // Figure 152: DQS is low before the first byte.
                self.cx.until(self.next).await;
                self.mask(Drive::Low);
            }
            self.clock(dummy_outputs(8, true), 0..0).await?;
        }
        Ok(())
    }

    /// Whether the memory drives DQS high. A level that is not clear is a
    /// finding, and low if it is allowed.
    fn is_dqs_high(&self) -> bool {
        let net = self.pins.dqs_in;
        let level = self.cx.level(net);
        if let Some(finding) = Finding::unclear_input(level, net, self.time(), BY) {
            self.cx.report(finding);
        }
        level == Level::High
    }

    /// The voltage range that the chip is in.
    fn range(&self) -> usize {
        self.cx.access(|_, bus| bus.shared::<Shared>().clocks.range())
    }

    /// Report a CLK that is faster than the chip's [`Limits`] allow.
    /// Returns the voltage range.
    fn frequency_check(&self) -> usize {
        let range = self.range();
        let fastest = self.cx.access(|regs, bus| fastest(regs.limits, range, supply::vdd(bus)));
        let is_too_fast = self.cx.nets(|_, clock| clock.hz() > fastest * self.period());
        if is_too_fast {
            self.cx.report(Finding::clock_frequency(self.pins.clk_out, self.time(), BY));
        }
        range
    }
}

/// The limits that differ by chip, in the order of voltage ranges 1 and 4.
#[derive(Clone, Copy, Debug)]
pub(super) struct Limits {
    /// The fastest CLK in range 4, in Hz.
    slow: u64,
    /// From where and until where after an edge of DQS its data may not change,
    /// in ps: -tsr(DQ) and thr(DQ).
    pub strobe: [[u64; 2]; 2],
}

/// DS14216 rev 5 tables 128 to 130, and DS14217 rev 5 has the same.
pub(super) const U545: Limits = Limits { slow: 25_000_000, strobe: [[250, 1_250], [0, 1_750]] };

/// DS13086 rev 10 tables 142 to 144, and DS13737 rev 10 tables 140 to 142.
pub(super) const U585: Limits = Limits { slow: 24_000_000, strobe: [[500, 1_500], [250, 1_750]] };

/// DS13633 rev 3 tables 138 to 140.
pub(super) const U595: Limits = U545;

/// The fastest CLK in the voltage range `range` with VDD at `microvolts`. The
/// tables of [`Limits`] agree on it.
///
/// They have ranges 1 and 4 alone. The model takes the limit of range 1
/// for 2 and 3, and the lower one of range 1 for a VDD between the two that it
/// has.
pub(super) fn fastest(limits: &Limits, range: usize, microvolts: Option<i64>) -> u64 {
    match (range, microvolts) {
        (4, _) => limits.slow,
        (_, Some(..2_700_000)) => 93_000_000,
        _ => 100_000_000,
    }
}
