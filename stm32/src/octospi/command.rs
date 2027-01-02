//! The phases of a command, as the registers of an OCTOSPI give them, and the
//! pins that carry them out.

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use super::strobe::Strobe;
use super::timeline::Output;
use super::{
    ABDTR, ABMODE, ABSIZE, ADDTR, ADMODE, ADSIZE, BY, CKMODE, CSHT, DCYC, DDTR, DHQC, DLYBYP, DMM,
    DMODE, DQSE, FRCK, IDTR, IMODE, INDIRECT_WRITE, ISIZE, LM, MAXTRAN, MSEL, MTYP, POLLING,
    PRESCALER, Pins, Regs, SSHIFT, Stop, TACC, TRWR, WZL, field, hspi, refused, reg, undefined,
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
/// The HSPI's memory type for AP Memory.
const AP_MEMORY: u32 = 6;

/// The bytes that one or more edges of CLK have, of which DQS may have the
/// memory leave some out: see [`Format::unit`].
pub(super) type Unit = [Option<u8>; 4];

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
        if self.is_strobed() { self.data as usize / 4 } else { 1 }
    }

    /// Whether the data have a byte or two at each edge of CLK, which DQS may
    /// strobe.
    pub fn is_strobed(&self) -> bool {
        self.data >= 8 && self.is_double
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
        _ => refused("a reserved mode of a phase in an OCTOSPI's or HSPI's CCR"),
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
                    "a phase of an OCTOSPI's or HSPI's command of an odd number of bytes on eight \
                     lines at double transfer rate, which ends in the middle of a clock cycle",
                );
            }
            Ok((lines > 0).then_some(phase))
        };
        let format = Format {
            instruction: phase(IMODE, IDTR, ISIZE, ir)?,
            address: phase(ADMODE, ADDTR, ADSIZE, 0)?,
            alternate: phase(ABMODE, ABDTR, ABSIZE, abr)?,
            dummy: tcr & DCYC,
            data: self.data_lines(field(ccr, DMODE))?,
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
            return undefined(
                "an OCTOSPI's or HSPI's command of a single phase that is no instruction",
            );
        }
        if format.data == 16 {
            self.wide_check(&format)?;
        }
        if reads {
            self.read_check(&format)?;
        }
        Ok(format)
    }

    /// The lines of the data. Those of the HSPI may have 16.
    fn data_lines(&self, mode: u32) -> Result<u32, PeripheralFault> {
        if mode == 5 && self.hspi.is_some() { Ok(16) } else { lines(mode) }
    }

    /// Check a command with data on 16 lines: section 30.7.2 says for AP
    /// Memory's alone which address it has.
    fn wide_check(&self, format: &Format) -> Result<(), PeripheralFault> {
        if field(self.get(reg::DCR1), MTYP) != AP_MEMORY {
            return refused(
                "an HSPI's data on 16 lines (CCR DMODE) with a memory type other than AP Memory's \
                 (DCR1 MTYP)",
            );
        }
        if !format.is_double {
            return refused("an HSPI's data on 16 lines at single transfer rate (CCR DDTR)");
        }
        Ok(())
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
            return undefined("an OCTOSPI's or HSPI's automatic status-polling mode on HyperBus");
        }
        if self.data_lines(field(ccr, DMODE)) == Ok(16) {
            return refused("an HSPI on HyperBus with data on 16 lines (CCR DMODE)");
        }
        if ccr & (IMODE | ADMODE | ADDTR | ABMODE | DMODE | DDTR) != EIGHT {
            return undefined(
                "a transaction of an OCTOSPI or HSPI on HyperBus without an address and data on \
                 eight lines at double transfer rate alone (CCR)",
            );
        }
        if ccr & DQSE == 0 {
            return refused("an OCTOSPI or HSPI on HyperBus without DQS (CCR DQSE)");
        }
        let hlcr = self.get(reg::HLCR);
        let access = field(hlcr, TACC);
        let has_latency = reads || hlcr & WZL == 0;
        if reads && access < 6 {
            return undefined(
                "a read of an OCTOSPI or HSPI on HyperBus with an access time (HLCR TACC) below 6, \
                 which is a deadlock (ES0587 rev 6 section 2.3.5)",
            );
        }
        if has_latency && access == 0 {
            return undefined("a write of an OCTOSPI or HSPI on HyperBus with a TACC of 0 (HLCR)");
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
            return undefined("an OCTOSPI's or HSPI's read on several lines without a dummy cycle");
        }
        if format.is_double && self.get(reg::TCR) & SSHIFT != 0 {
            // Section 28.7.15.
            return undefined("an OCTOSPI's or HSPI's SSHIFT with data at double transfer rate");
        }
        if format.has_strobe && !format.is_strobed() {
            return refused(
                "an OCTOSPI's or HSPI's read with DQS (CCR DQSE) that is not on eight lines at \
                 double transfer rate, of which RM0456 has no figure",
            );
        }
        if self.hspi.is_some() && format.is_double && !format.has_strobe {
            // Section 30.4.18: "This delay needs to be adjusted by the
            // application itself".
            return refused(
                "an HSPI's read at double transfer rate without DQS, which CALMR delays by units \
                 that no document gives",
            );
        }
        if format.is_strobed() && format.is_reversed && !format.has_strobe {
            // Figure 148 has the first byte half a cycle later than figure 157,
            // and nothing says when it is sampled without DQS.
            return refused(
                "an OCTOSPI's or HSPI's read on eight lines at double transfer rate from a memory \
                 of type 1 (DCR1 MTYP) without DQS",
            );
        }
        Ok(())
    }

    /// Refuse what has no model, whatever the phases are.
    fn settings_check(&self) -> Result<(), PeripheralFault> {
        match field(self.get(reg::DCR1), MTYP) {
            0..=2 | HYPER_MEMORY | HYPER_REGISTERS => {}
            AP_MEMORY if self.hspi.is_some() => {}
            3 => return refused("an OCTOSPI's or HSPI's Macronix RAM mode (DCR1 MTYP)"),
            _ => return refused("an OCTOSPI's or HSPI's reserved memory type (DCR1 MTYP)"),
        }
        if self.get(reg::DCR1) & FRCK != 0 {
            // Section 28.7.2: "No memory or other device access is possible".
            return undefined("a command of an OCTOSPI or HSPI with FRCK set (DCR1)");
        }
        self.prescaler_check()?;
        if self.cr & DMM != 0 {
            return refused("an OCTOSPI or HSPI with two memories (CR DMM)");
        }
        if self.cr & (MSEL | 1 << 31) != 0 {
            return refused("an OCTOSPI or HSPI with a memory on other lines (CR MSEL)");
        }
        Ok(())
    }

    pub(super) fn prescaler_check(&self) -> Result<(), PeripheralFault> {
        if self.get(reg::DCR2) & PRESCALER != 0 || self.hspi.is_some() {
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

/// What IO0 to IO7, or of the HSPI to IO15, are driven to.
type Outputs = [Drive; 16];

/// IO4 to IO7 are "in output mode and forced to 0" but for a phase on eight
/// lines, IO3 is high and IO2 low on one line or two, and IO1 is an input on
/// one: section 28.4.5. So are IO8 to IO15 but for data on 16 lines: section
/// 30.4.5.
const RESTING: Outputs = {
    let mut outputs = [Drive::Low; 16];
    (outputs[0], outputs[1], outputs[3]) = (Drive::Unknown, Drive::HighZ, Drive::High);
    outputs
};

fn drive(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// The lines with the lowest of `bits` on the data lines, of which there are
/// `lines`.
fn outputs(lines: u32, bits: u32) -> Outputs {
    let mut outputs = RESTING;
    for (line, output) in (0..lines).zip(&mut outputs) {
        *output = drive(bits >> line & 1 != 0);
    }
    outputs
}

/// The lines with a byte each on eight of them, or an unknown level for one
/// that is left out.
fn byte_outputs(bytes: &[Option<u8>]) -> Outputs {
    let mut outputs = RESTING;
    for (byte, lines) in bytes.iter().zip(outputs.chunks_mut(8)) {
        for (bit, output) in lines.iter_mut().enumerate() {
            *output = byte.map_or(Drive::Unknown, |byte| drive(byte >> bit & 1 != 0));
        }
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
    /// How long CLK is low and high. With a PRESCALER of 0 it is low for none
    /// and high for one, and what follows its low time `lag`s.
    low: u64,
    high: u64,
    /// Half a cycle of the kernel clock with a PRESCALER of 0. The model takes
    /// it for one with a duty cycle of 50 %, as section 30.4.18 asks for.
    lag: Time,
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
    /// The data of a read that DQS strobes, eight lines each.
    strobes: Vec<Strobe>,
    /// How much later the delay block has a read sampled.
    sampling: Time,
    /// What is wrong with the last data that came in, by the byte of their
    /// [`Unit`].
    wrong: Vec<(usize, Finding<()>)>,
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
                low: if period == 1 { 0 } else { period.div_ceil(2) },
                high: if period == 1 { 1 } else { period / 2 },
                lag: Time::ZERO,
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
                strobes: Vec::new(),
                sampling: Time::ZERO,
                wrong: Vec::new(),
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
        self.clock_check()?;
        let start = self.cx.now();
        let range = self.frequency_check();
        self.lag_set();
        self.strobes.clear();
        self.is_late =
            self.holds || format.is_double || format.phases().any(|phase| phase.is_double);
        if self.is_late {
            let delay = self.delay(range, format.has_strobe);
            self.pins.delay.set(delay);
        }
        self.drive(Output::Ncs, Drive::Low, self.lag);
        // Section 28.4.5: "IO4 to IO7 are in output mode and forced to 0."
        let lines = self.pins.inputs.len();
        (4..lines).for_each(|line| self.drive(Output::Io(line), Drive::Low, self.lag));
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
        if !self.cx.access(|regs, bus| octospim::is_muxed(regs.index, bus)) {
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
        let cycles = if format.is_strobed() {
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
        if let Some(valid) = self.cx.regs(|regs| regs.hspi.as_ref().map(|hspi| hspi.valid)) {
            return hspi::delay(range, self.clk_period(), self.is_undivided(), valid);
        }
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

    /// Whether PRESCALER is 0.
    fn is_undivided(&self) -> bool {
        self.low == 0
    }

    /// A cycle of CLK.
    fn clk_period(&self) -> Time {
        let hz = self.cx.nets(|_, clock| clock.hz());
        Time::from_ps(self.period() * 1_000_000_000_000 / hz)
    }

    fn lag_set(&mut self) {
        if self.is_undivided() {
            self.lag = Time::from_ps(self.clk_period().as_ps() / 2);
        }
    }

    /// Drive an output from `after` the cycle that is processed on, and the
    /// data lines and DQS later if the command has them so.
    fn drive(&self, output: Output, drive: Drive, after: Time) {
        let is_late = self.is_late && matches!(output, Output::Io(_) | Output::Dqs(_));
        self.cx.access(|regs, bus| regs.pins.drive(output, drive, is_late, after, bus));
    }

    /// Drive the data lines, as CLK falls or `after` it.
    fn outputs(&self, outputs: Outputs, after: Time) {
        let lines = (0..self.pins.inputs.len()).zip(outputs);
        lines.for_each(|(line, drive)| self.drive(Output::Io(line), drive, after));
    }

    /// Drive DQS, or the HSPI's DQS0 and DQS1, as CLK falls or `after` it.
    fn mask(&self, masks: [Drive; 2], after: Time) {
        let strobes = (0..self.pins.strobes.len()).zip(masks);
        strobes.for_each(|(strobe, drive)| self.drive(Output::Dqs(strobe), drive, after));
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
            self.drive(Output::Clk, Drive::Low, Time::ZERO);
        }
        self.cx.until(self.next + self.low).await;
        self.drive(Output::Ncs, Drive::High, self.lag);
        self.outputs([Drive::HighZ; 16], self.lag);
        self.mask([Drive::HighZ; 2], self.lag);
        self.cx.access(|regs, bus| octospim::bus_leave(regs.index, bus));
        let now = self.cx.now();
        self.cx.regs(|regs| regs.free_at = now + self.deselected);
        if is_stalled && self.rests_high {
            // Figure 162: "then CLK rises one half of a CLK cycle later".
            self.cx.until(now + self.high).await;
            self.drive(Output::Clk, Drive::High, Time::ZERO);
        }
    }

    /// Hold CLK low from the end of its last cycle.
    pub(super) async fn stall(&mut self) {
        self.cx.until(self.next).await;
        self.drive(Output::Clk, Drive::Low, Time::ZERO);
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
        self.drive(Output::Clk, Drive::Low, Time::ZERO);
        self.outputs(outputs, Time::ZERO);
        self.cx.until(self.next + self.low).await;
        Ok(())
    }

    /// Have CLK rise in its cycle.
    fn rise(&mut self) {
        self.drive(Output::Clk, Drive::High, self.lag);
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
        let after = self.lag + self.sampling;
        if after != Time::ZERO && !self.is_shifted && !samples.is_empty() {
            // Within the high phase, as `sampling_set` checks.
            let time = self.time() + after;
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
        masks: Option<[[Drive; 2]; 2]>,
    ) -> Result<(), Stopped> {
        self.cx.until(self.next).await;
        self.check()?;
        if let Some([mask, _]) = masks {
            self.mask(mask, Time::ZERO);
        }
        self.fall(first).await?;
        self.outputs(second, self.lag);
        if let Some([_, mask]) = masks {
            self.mask(mask, self.lag);
        }
        self.rise();
        Ok(())
    }

    /// The levels of `lines`, the first the lowest bit. One that floats, or is
    /// at a level nobody knows, is wrong, and reads as 0 if that is allowed.
    fn sample(&mut self, lines: std::ops::Range<usize>) -> u32 {
        self.sample_at(self.time(), lines)
    }

    /// The same at `time`, which is now or before.
    fn sample_at(&mut self, time: Time, lines: std::ops::Range<usize>) -> u32 {
        let (cx, wrong) = (self.cx, &mut self.wrong);
        (0..).zip(&self.pins.inputs[lines]).fold(0, |bits, (index, &net)| {
            let level = cx.nets(|nets, _| nets.level_at(net, time));
            wrong.extend(Finding::unclear_input(level, net, time, BY).map(|finding| (0, finding)));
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
                    self.clock_double([first, outputs], None).await?;
                } else {
                    first = Some(outputs);
                }
            }
        }
        Ok(())
    }

    /// Send the data of a [`Format::unit`], with None for a byte that DQS has
    /// the memory leave out.
    pub(super) async fn data_out(&mut self, format: &Format, bytes: Unit) -> Result<(), Stopped> {
        if !format.is_strobed() {
            if format.has_strobe {
                self.cx.until(self.next).await;
                self.mask([Drive::Low; 2], Time::ZERO);
            }
            let byte = bytes[0].expect("a single byte is not masked");
            return self.send(&[byte], format.data, format.is_double).await;
        }
        let (first, second) = bytes[..format.unit()].split_at(format.unit() / 2);
        let edges = if format.is_reversed { [second, first] } else { [first, second] };
        if !format.masks() && edges.into_iter().flatten().any(Option::is_none) {
            self.cx.fault(PeripheralFault::Undefined {
                what: "a write of an OCTOSPI or HSPI on HyperBus without a latency (HLCR WZL) of a \
                       single byte of two, which has no mask",
            });
            return Err(Stopped);
        }
        let masks = edges.map(|bytes| {
            let mask = |lane: usize| {
                bytes.get(lane).map_or(Drive::Low, |byte: &Option<u8>| drive(byte.is_none()))
            };
            [mask(0), mask(1)]
        });
        self.clock_double(edges.map(byte_outputs), format.masks().then_some(masks)).await
    }

    /// Take the data of a [`Format::unit`], and report what is wrong with them.
    pub(super) async fn data_in(&mut self, format: &Format) -> Result<Unit, Stopped> {
        let (unit, wrong) = self.data_ahead(format).await?;
        wrong.into_iter().for_each(|(_, finding)| self.cx.report(finding));
        Ok(unit)
    }

    /// Take the data of a [`Format::unit`], which nobody may have asked for
    /// yet. Returns what is wrong with them too, by the byte.
    pub(super) async fn data_ahead(
        &mut self,
        format: &Format,
    ) -> Result<(Unit, Vec<(usize, Finding<()>)>), Stopped> {
        self.wrong.clear();
        let unit = self.unit_in(format).await?;
        Ok((unit, std::mem::take(&mut self.wrong)))
    }

    async fn unit_in(&mut self, format: &Format) -> Result<Unit, Stopped> {
        if !format.is_strobed() {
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
            return Ok([Some(byte as u8), None, None, None]);
        }
        if format.has_strobe {
            return self.strobed_in(format).await;
        }
        let bytes = self.double_in(dummy_outputs(8, true), 0..8).await?;
        let [first, second] = bytes.map(|byte| Some(byte as u8));
        Ok([first, second, None, None])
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
        let known = self.wrong.len();
        self.rise();
        self.cx.until(self.next).await;
        let second = self.sample(samples.clone());
        if samples.len() == 8 {
            self.wrong[known..].iter_mut().for_each(|(byte, _)| *byte = 1);
        }
        Ok([first, second])
    }

    /// The next data that DQS strobes, with cycles of CLK until they are there.
    async fn strobed_in(&mut self, format: &Format) -> Result<Unit, Stopped> {
        let half = format.unit() / 2;
        for _ in 0..MOST_WAIT {
            let now = self.time();
            let strobes = &mut self.strobes;
            let findings: Vec<_> = self
                .cx
                .nets(|nets, _| strobes.iter_mut().flat_map(|it| it.follow(nets, now)).collect());
            findings.into_iter().for_each(|finding| self.cx.report(finding));
            if self.strobes.iter().all(Strobe::has_next) {
                let mut unit = Unit::default();
                for (lane, strobe) in self.strobes.iter_mut().enumerate() {
                    let edges = if format.is_reversed { [half, 0] } else { [0, half] };
                    for (edge, (byte, wrong)) in edges.into_iter().zip(strobe.next()) {
                        unit[edge + lane] = Some(byte);
                        self.wrong.extend(wrong.into_iter().map(|it| (edge + lane, it)));
                    }
                }
                return Ok(unit);
            }
            self.clock(dummy_outputs(format.data, true), 0..0).await?;
        }
        self.cx.fault(PeripheralFault::Undefined {
            what: "an OCTOSPI's or HSPI's read with DQS (CCR DQSE) from a memory that does not \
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
        let address = address.map(|address| match format.data {
            16 => hspi::word_address(address),
            _ => address,
        });
        let address = format.address.zip(address).map(|(phase, value)| Phase { value, ..phase });
        let instruction = format.instruction.filter(|_| instructs);
        for phase in [instruction, address, format.alternate].into_iter().flatten() {
            let bytes = phase.value.to_be_bytes();
            let bytes = &bytes[4 - phase.bytes as usize..];
            self.send(bytes, phase.lines, phase.is_double).await?;
        }
        if format.reads && format.has_strobe {
            self.strobe_begin(format.data).await;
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
        let Some(index) = self.cx.regs(|regs| regs.index) else { return Ok(()) };
        let is_bypassed = self.cx.regs(|regs| regs.get(reg::DCR1) & DLYBYP != 0);
        let link = self.cx.access(|_, bus| bus.shared::<Shared>().u5.delay_blocks.octospis[index]);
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
        self.clock_check()?;
        self.frequency_check();
        self.lag_set();
        let [now, falls, end] = [0, self.high, self.period()].map(|cycles| self.cx.now() + cycles);
        let [edge, falls, end] =
            self.cx.nets(|_, clock| [now, falls, end].map(|cycle| clock.time_of_edge(cycle)));
        let input = Input { edge, period: end - edge, high: falls - edge };
        self.cx.access(|regs, bus| regs.calibrate(Some(input), bus));
        self.next = now;
        while self.check().is_ok() {
            self.drive(Output::Clk, Drive::High, Time::ZERO);
            if !self.is_undivided() {
                self.cx.until(self.next + self.high).await;
            }
            self.drive(Output::Clk, Drive::Low, self.lag);
            self.next += self.period();
            self.cx.until(self.next).await;
        }
        self.cx.access(|regs, bus| {
            regs.calibrate(None, bus);
            regs.rest(bus);
            octospim::bus_leave(regs.index, bus);
        });
        Err(Stopped)
    }

    /// Follow DQS for data on `lines` lines from the end of the last cycle of
    /// CLK on.
    async fn strobe_begin(&mut self, lines: u32) {
        self.cx.until(self.next).await;
        let range = self.range();
        let window = match self.cx.regs(|regs| regs.limits) {
            Some(limits) => limits.strobe[usize::from(range == 4)],
            None => hspi::strobe(range, self.clk_period(), self.is_undivided()),
        };
        let (time, pins, sampling) = (self.time(), &self.pins, self.sampling);
        self.strobes = self.cx.nets(|nets, _| {
            let lanes = pins.strobes.iter().zip(pins.inputs.chunks(8)).take(lines as usize / 8);
            let strobe = |(&dqs, lines): (&_, &[_])| {
                let lines = lines.try_into().expect("eight lines");
                Strobe::new(dqs, lines, window, sampling, nets, time)
            };
            lanes.map(strobe).collect()
        });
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
            self.strobe_begin(8).await;
        }
        // The access time begins a cycle before the address is through (figure
        // 151).
        let cycles = access * if is_twice { 2 } else { 1 } - 1;
        for left in (0..cycles).rev() {
            if !reads && left == 0 {
                // Figure 152: DQS is low before the first byte.
                self.cx.until(self.next).await;
                self.mask([Drive::Low; 2], Time::ZERO);
            }
            self.clock(dummy_outputs(8, true), 0..0).await?;
        }
        Ok(())
    }

    /// Whether the memory drives DQS high. A level that is not clear is a
    /// finding, and low if it is allowed.
    fn is_dqs_high(&self) -> bool {
        let net = self.pins.strobes[0];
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

    /// Refuse an HSPI whose CLK is faster than HCLK. Section 30.4.18: "the
    /// system clock (AHB clock) must be at least as fast as the SPI clock".
    fn clock_check(&self) -> Result<(), Stopped> {
        let clk = self.cx.nets(|_, clock| clock.hz()) / self.period();
        let hclk = self.cx.access(|_, bus| bus.shared::<Shared>().clocks.rate().hz);
        // Each is rounded to the hertz.
        if clk <= hclk + 1 || self.cx.regs(|regs| regs.hspi.is_none()) {
            return Ok(());
        }
        self.cx.fault(PeripheralFault::Undefined { what: "an HSPI with a CLK faster than HCLK" });
        Err(Stopped)
    }

    /// Report a CLK that is faster than the chip's [`Limits`] allow.
    /// Returns the voltage range.
    fn frequency_check(&self) -> usize {
        let range = self.range();
        let fastest = self.cx.access(|regs, bus| match regs.limits {
            Some(limits) => fastest(limits, range, supply::vdd(bus)),
            None => hspi::fastest(range),
        });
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
