//! The clock controller, CLK. RM0016 rev 14, chapter 9.
//!
//! The master clock, fMASTER, is the HSI RC oscillator of 16 MHz divided
//! by CLK_CKDIVR's HSIDIV, 8 after reset (sections 9.1.2 and 9.2.1), the
//! HSE crystal oscillator, or the LSI RC oscillator of 128 kHz. It clocks
//! the peripherals, and the CPU through CPUDIV (section 9.4). The chip's
//! clock is fMASTER: a write to HSIDIV changes its frequency from the cycle
//! of the write, if the HSI is the master clock.
//!
//! # fCPU
//!
//! fCPU, fMASTER divided by CLK_CKDIVR's CPUDIV, "is the clock for both
//! the CPU and the window watchdog" (section 9.4), and the other
//! peripherals keep fMASTER (section 10.1.1). It is [`CpuClock`], in what
//! the peripherals share: the core takes its divider before each
//! instruction (see [`crate::cpu`]), and the WWDG counts its edges (see
//! [`crate::wwdg`]). A new CPUDIV holds from the end of the instruction
//! that writes it. Its edges are in the cycles of fMASTER's clock domain,
//! which stop in Halt and Active-halt mode, so that the WWDG counts them in
//! its own cycles across a Halt.
//!
//! TODO: measure on hardware where fCPU's edges fall after a change of
//! CPUDIV. The model starts them at the end of the instruction that
//! writes it.
//!
//! # The HSI and the LSI
//!
//! HSIEN in CLK_ICKR starts the HSI, and so does a switch to it. HSIRDY is
//! set after tsu(HSI). Clearing HSIEN switches the HSI off, unless it is
//! the master clock or the target of a switch, which section 9.9.1 says it
//! cannot be cleared for.
//!
//! The LSI is [`crate::lsi`]'s, which the clock controller is a user of.
//! LSIEN starts it, and is set by a switch to it. LSIRDY is set once it is
//! stable. LSIEN reads set too while another user, such as the beeper,
//! needs the LSI, as hardware sets it "whenever the LSI oscillator is
//! required" (section 9.9.1). The LSI can be the master clock only with
//! OPT3's LSI_EN set, which the clock controller reads as it starts, and
//! the chip's edges are then the LSI's.
//!
//! The old master clock is not switched off by a switch (section 9.2.2):
//! the firmware does that with HSIEN, LSIEN or HSEEN.
//!
//! # The HSE
//!
//! The crystal is a part of the board, between the nets of OSCIN and OSCOUT.
//! HSEEN in CLK_ECKR starts the oscillator, and so does a switch to it: it then
//! looks for the crystal with [`crystal_circuit`], and takes its frequency from
//! it. A circuit that is not a crystal's faults, and so does a crystal outside
//! what the chip's [`Kind`] allows, naming the part. What changes on the board
//! while the oscillator runs is not looked at.
//!
//! HSERDY is set once the oscillator is stable: after tSU(HSE), the crystal's
//! start-up time or else [`TYPICAL_START_UP`], and then the HSE cycles that
//! OPT5's HSECNT gives, which the FLASH loads (see [`crate::flash`]). DS6120
//! rev 15 table 33 has tSU(HSE) "measured from the moment it is enabled (by
//! software) to a stabilized 16 MHz oscillation", and RM0016 rev 14 section
//! 9.1.1 has the HSECNT cycles "inserted before the clock signal is released",
//! so the model counts them after it.
//!
//! With OPT4's EXTCLK set, which the FLASH loads too, the HSE runs from a clock
//! that the board drives into OSCIN: its frequency, and as the master clock its
//! edges. It is looked for as the crystal is, again as the chip wakes from Halt
//! mode, and one that is not there, or that stops or changes while the HSE
//! runs, faults.
// TODO: measure on hardware when HSERDY rises with EXTCLK set. RM0016 rev 14
// section 9.1.1 has HSECNT's delay for the crystal, and says nothing of it for a
// clock. The model has HSERDY rise with the clock's next rising edge.
//!
//! The crystal takes OSCIN and OSCOUT, which a port has as PA1 and PA2. A
//! port output or pull-up on either while the HSE runs faults, see
//! [`crate::gpio`]. The documents do not say what a pull-up there does. With a
//! clock on OSCIN, OSCOUT stays the port's.
//!
//! The load capacitors, and whether the amplifier's gm suffices for the crystal
//! (DS6120 rev 15 figure 18), are not checked.
//!
//! # Switching the master clock
//!
//! A write of a source to CLK_SWR starts a switch, as section 9.2.2 and
//! figures 22 and 23 have it: SWBSY is set and the target oscillator starts.
//! Once it is ready, with SWEN set, the switch happens: CLK_CMSR takes the
//! source, SWBSY clears and SWIF is set. With SWEN clear, SWIF is set
//! instead, for the target being ready, and the switch happens when the
//! firmware sets SWEN, without setting SWIF again (figure 23). SWIF with
//! SWIEN requests the interrupt. Clearing SWBSY ends a switch, and puts
//! CLK_SWR back to the master clock. CLK_SWR is write-protected while
//! SWBSY is set.
//!
//! TODO: measure on hardware how many cycles a switch takes once the target
//! is ready. The model switches at the first edge of the old clock at or
//! after it.
//!
//! # Halt and Active-halt mode
//!
//! fMASTER stops in both modes, and with it the peripherals it clocks
//! (sections 10.2.2 and 10.2.3): CLK closes its clock domain as the chip
//! halts, and opens it as the chip wakes, each from the chip's next edge.
//! See [`crate::gate`].
//!
//! The HSE stops in both modes, and the LSI in Halt mode, unless another
//! user needs it (section 10.2). The datasheets give the wakeup time only
//! with the HSI as the clock after wakeup, so the model needs FHWU in
//! CLK_ICKR if the master clock is not the HSI: the chip then wakes on the
//! HSI (section 9.1.2), and the HSE and the LSI start again if HSEEN or
//! LSIEN is set.
//!
//! TODO: test on hardware whether LSIEN alone keeps the LSI running in Halt
//! mode, and whether the HSE starts again on wakeup with HSEEN set.
//!
//! # The clock output
//!
//! CLK_CCOR puts a clock on the pin CLK_CCO: see [`output`].
//!
//! # Peripheral clock gates
//!
//! CLK_PCKENR1 and CLK_PCKENR2 are in what the peripherals share (section
//! 9.5, see [`crate::gate`]). Clearing a bit stops its peripheral's clock
//! from the chip's next edge, and setting it starts it again. Closing the
//! gate of a peripheral at work is a finding, and of one that does what the
//! model cannot stop a fault.
//!
//! # Not modelled
//!
//! What is not modelled faults: changing CPUDIV while the WWDG runs, a
//! master clock above 16 MHz, which needs the flash wait state of OPT7 (DS5839
//! rev 13 table 13), which the FLASH refuses, Halt and Active-halt mode
//! during a switch, with the clock output on, or with FHWU clear and the HSE or
//! the LSI the master clock, the HSE on a board without a crystal or its clock,
//! switching it off during a switch to it, the clock security system, trimming
//! the HSI and the SWIM clock. A write to a bit that RM0016 marks reserved
//! faults too, and switching to the LSI with LSI_EN clear is undefined.

use microsim_core::PeripheralFault;
use microsim_core::chip::oscillator::{crystal_circuit, external_clock};
use microsim_core::finding::Finding;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, PeekCx, Size};
use microsim_core::sim::net::{Crystal, InputId, NetId, Square};
use microsim_core::sim::{Time, first};

use crate::description::{ModelledRegister, OptionBit};
use crate::gate::{Gate, Hold};
use crate::halt;
use crate::lsi::{self, User};
use crate::shared::Shared;

pub mod output;

use output::{Next, Output};

/// The registers the model implements. RM0016 rev 14, table 19. CLK_SWCR
/// resets to 0xXX, so that reading it before a write faults, and
/// CLK_SWIMCCR to 0bXXXX_XXX0.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ICKR", offset: ICKR, reset: Some(0x01) },
    ModelledRegister { name: "ECKR", offset: ECKR, reset: Some(0x00) },
    ModelledRegister { name: "CMSR", offset: CMSR, reset: Some(HSI) },
    ModelledRegister { name: "SWR", offset: SWR, reset: Some(HSI) },
    ModelledRegister { name: "SWCR", offset: SWCR, reset: None },
    ModelledRegister { name: "CKDIVR", offset: CKDIVR, reset: Some(0x18) },
    ModelledRegister { name: "PCKENR1", offset: PCKENR1, reset: Some(0xFF) },
    ModelledRegister { name: "CSSR", offset: CSSR, reset: Some(0x00) },
    ModelledRegister { name: "CCOR", offset: CCOR, reset: Some(0x00) },
    ModelledRegister { name: "PCKENR2", offset: PCKENR2, reset: Some(0xFF) },
    ModelledRegister { name: "HSITRIMR", offset: HSITRIMR, reset: Some(0x00) },
    ModelledRegister { name: "SWIMCCR", offset: SWIMCCR, reset: Some(0x00) },
];

const ICKR: u32 = 0x00;
const ECKR: u32 = 0x01;
const CMSR: u32 = 0x03;
const SWR: u32 = 0x04;
const SWCR: u32 = 0x05;
const CKDIVR: u32 = 0x06;
const PCKENR1: u32 = 0x07;
const CSSR: u32 = 0x08;
const CCOR: u32 = 0x09;
const PCKENR2: u32 = 0x0A;
const HSITRIMR: u32 = 0x0C;
const SWIMCCR: u32 = 0x0D;

/// The frequency of the HSI RC oscillator. DS6120 rev 15 and DS7147 rev
/// 10, table 34.
pub const HSI_HZ: u64 = 16_000_000;

/// The fastest master clock without the flash wait state of OPT7: "1 wait
/// state is required if fCPU > 16 MHz" (DS5839 rev 13 table 13).
const NO_WAIT_STATE_HZ: u64 = 16_000_000;

/// CLK_CMSR and CLK_SWR's values for the HSI, the LSI and the HSE. RM0016
/// rev 14, sections 9.9.3 and 9.9.4.
const HSI: u8 = 0xE1;
const LSI: u8 = 0xD2;
const HSE: u8 = 0xB4;

// CLK_ICKR's bits. RM0016 rev 14, section 9.9.1.
const REGAH: u8 = 1 << 5;
const LSIRDY: u8 = 1 << 4;
const LSIEN: u8 = 1 << 3;
const FHWU: u8 = 1 << 2;
const HSIRDY: u8 = 1 << 1;
const HSIEN: u8 = 1 << 0;
/// CLK_ICKR's bits that are not reserved.
const ICKR_BITS: u8 = REGAH | LSIRDY | LSIEN | FHWU | HSIRDY | HSIEN;

/// CLK_ECKR's HSERDY and HSEEN, the bits that are not reserved. Section
/// 9.9.2.
const HSERDY: u8 = 1 << 1;
const HSEEN: u8 = 1 << 0;

// CLK_SWCR's bits, the bits that are not reserved. Section 9.9.5.
const SWIF: u8 = 1 << 3;
const SWIEN: u8 = 1 << 2;
const SWEN: u8 = 1 << 1;
const SWBSY: u8 = 1 << 0;

/// CLK_CKDIVR's fields. Section 9.9.6.
const HSIDIV: u8 = 0b11 << 3;
const CPUDIV: u8 = 0b111;

/// CLK_CSSR's CSSDIE and CSSEN, and the bits that are not reserved.
/// Section 9.9.9.
const CSSDIE: u8 = 1 << 2;
const CSSEN: u8 = 1 << 0;
const CSSR_BITS: u8 = 0x0F;

/// CLK_CCOR's CCOSEL and CCOEN. Section 9.9.10.
const CCOSEL: u8 = 0b1111 << 1;
const CCOEN: u8 = 1 << 0;
const CCOR_BITS: u8 = 0x7F;

/// CLK_HSITRIMR's HSITRIM, the bits that are not reserved. Section 9.9.11.
const HSITRIM: u8 = 0x0F;

/// The clock controllers of the STM8S, which differ in the fastest HSE
/// crystal they take.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Up to 16 MHz, as on the STM8S103, STM8S003 and STM8S105 (DS6120 rev
    /// 15 table 33, DS7147 rev 10 table 33 and DS5855 rev 16 table 32).
    Hse16Mhz,
    /// Up to 24 MHz, as on the STM8S207 (DS5839 rev 13 table 32).
    Hse24Mhz,
}

impl Kind {
    /// The kind that the kind file's variant `variant` names.
    pub fn of(variant: Option<&str>) -> Option<Kind> {
        match variant {
            Some("hse_16_mhz") => Some(Kind::Hse16Mhz),
            Some("hse_24_mhz") => Some(Kind::Hse24Mhz),
            _ => None,
        }
    }

    /// The fastest crystal, fHSE's maximum, and the fastest clock on OSCIN,
    /// fHSE_ext's.
    ///
    /// The latter is in DS6120 rev 15 and DS7147 rev 10 table 32, and DS5855
    /// rev 16 and DS5839 rev 13 table 31.
    pub fn max_crystal_hz(self) -> u64 {
        match self {
            Kind::Hse16Mhz => 16_000_000,
            Kind::Hse24Mhz => 24_000_000,
        }
    }

    /// What a crystal that the chip does not take is.
    fn refused_crystal(self) -> &'static str {
        match self {
            Kind::Hse16Mhz => "a crystal outside the 1 to 16 MHz of the chip's datasheet",
            Kind::Hse24Mhz => "a crystal outside the 1 to 24 MHz of the chip's datasheet",
        }
    }
}

/// The slowest crystal, fHSE's minimum in each of the datasheets.
pub const MIN_CRYSTAL_HZ: u64 = 1_000_000;

/// The typical tSU(HSE), from HSEEN to a stable oscillation, for a crystal that
/// does not say its own.
///
/// It is 1 ms in each of the datasheets, and "can vary significantly with the
/// crystal manufacturer" (DS6120 rev 15 table 33 note 4).
pub const TYPICAL_START_UP: Time = Time::from_ms(1);

/// The HSE cycles of HSECNT, OPT5, in halves of a cycle, if the datasheets
/// give the value. DS6120 rev 15 table 12, DS7147 rev 10 table 13, DS5855
/// rev 16 table 12 and DS5839 rev 13 table 13.
pub fn stabilisation_halves(hsecnt: u8) -> Option<u64> {
    match hsecnt {
        0x00 => Some(2 * 2048),
        0xB4 => Some(2 * 128),
        0xD2 => Some(2 * 8),
        0xE1 => Some(1),
        _ => None,
    }
}

/// fCPU, the clock of the CPU and the WWDG: fMASTER divided by CPUDIV
/// (section 9.4), as the cycles of fMASTER's clock domain that its edges
/// fall on. See [`crate::gate`].
///
/// Each divider holds from a cycle on, and fCPU's edges fall on that cycle
/// and every `divider` cycles after it. The edges of a divider that no
/// longer holds keep their cycles.
#[derive(Clone, Debug)]
pub struct CpuClock {
    /// Never empty. Later segments start at later cycles.
    segments: Vec<CpuSegment>,
}

/// A stretch of fCPU at one divider.
#[derive(Clone, Copy, Debug)]
struct CpuSegment {
    /// The cycle the divider holds from, and fCPU's edges before it.
    cycle: u64,
    edges: u64,
    divider: u64,
}

impl CpuClock {
    /// fCPU as after reset, fMASTER itself: CPUDIV is 0 (section 9.9.6).
    pub fn new() -> CpuClock {
        CpuClock { segments: vec![CpuSegment { cycle: 0, edges: 0, divider: 1 }] }
    }

    /// The segment that holds at `cycle`.
    fn at(&self, cycle: u64) -> CpuSegment {
        let segment = self.segments.iter().rev().find(|segment| segment.cycle <= cycle);
        *segment.expect("the first segment starts at cycle 0")
    }

    /// The cycles of fMASTER that an fCPU cycle at `cycle` takes.
    pub fn divider_at(&self, cycle: u64) -> u64 {
        self.at(cycle).divider
    }

    /// The divider written last.
    pub fn divider(&self) -> u64 {
        self.segments[self.segments.len() - 1].divider
    }

    /// The first cycle from `cycle` on that an edge of fCPU falls on, with the
    /// divider written last.
    pub fn next_edge(&self, cycle: u64) -> u64 {
        let last = self.segments[self.segments.len() - 1];
        last.cycle + cycle.saturating_sub(last.cycle).next_multiple_of(last.divider)
    }

    /// The edges of fCPU before cycle `cycle` of fMASTER.
    pub fn edges_before(&self, cycle: u64) -> u64 {
        let segment = self.at(cycle);
        segment.edges + (cycle - segment.cycle).div_ceil(segment.divider)
    }

    /// The cycle of fMASTER that fCPU's edge `edge` falls on.
    pub fn cycle_of(&self, edge: u64) -> u64 {
        let segment = self.segments.iter().rev().find(|segment| segment.edges <= edge);
        let segment = segment.expect("the first segment starts at edge 0");
        segment.cycle + (edge - segment.edges) * segment.divider
    }

    /// Divide fMASTER by `divider` from `cycle` on.
    pub fn set_divider(&mut self, cycle: u64, divider: u64) {
        let last = self.segments[self.segments.len() - 1];
        assert!(cycle >= last.cycle, "fCPU's past cannot be changed");
        let edges = self.edges_before(cycle);
        if cycle == last.cycle {
            self.segments.pop();
        }
        self.segments.push(CpuSegment { cycle, edges, divider });
    }
}

impl Default for CpuClock {
    fn default() -> CpuClock {
        CpuClock::new()
    }
}

/// tsu(HSI), the HSI's wakeup time, 1 µs at most in DS6120 rev 15 table
/// 34, DS7147 rev 10 table 34, DS5855 rev 16 table 33 and DS5839 rev 13
/// table 33, which give no typical value.
const HSI_START_UP: Time = Time::from_us(1);

/// A source of the master clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Source {
    Hsi,
    Lsi,
    Hse,
}

impl Source {
    /// Its value in CLK_CMSR and CLK_SWR.
    fn code(self) -> u8 {
        match self {
            Source::Hsi => HSI,
            Source::Lsi => LSI,
            Source::Hse => HSE,
        }
    }
}

/// What the HSE runs from.
#[derive(Clone, Copy, Debug)]
enum HseSource {
    Crystal(Crystal),
    /// The clock that the input on OSCIN's net reads, of `hz`.
    Clock {
        net: NetId,
        input: InputId,
        clock: Square,
        hz: u64,
    },
}

impl HseSource {
    fn hz(self) -> u64 {
        match self {
            HseSource::Crystal(crystal) => crystal.frequency.as_hz(),
            HseSource::Clock { hz, .. } => hz,
        }
    }
}

/// The registers and the oscillators.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    irq: u32,
    kind: Kind,
    /// OPT3's LSI_EN, which lets the LSI be the master clock, if the chip
    /// has it.
    lsi_en: Option<OptionBit>,
    /// LSI_EN is set, as the task reads it as the chip leaves reset.
    lsi_allowed: bool,
    /// CLK_ICKR's REGAH and FHWU, which matter only in Halt and Active-halt
    /// mode.
    ickr: u8,
    /// When the HSI is ready, while it is on.
    hsi: Option<Time>,
    /// CLK_ICKR's LSIEN, as the firmware wrote it or as a switch to the LSI
    /// set it.
    lsien: bool,
    /// The clock controller holds the LSI on, for LSIEN.
    lsi_held: bool,
    /// What the HSE runs from while CLK_ECKR's HSEEN is set.
    source: Option<HseSource>,
    /// When the HSE is ready, while it runs, which it does not in Halt mode.
    hse: Option<Time>,
    /// The master clock, CLK_CMSR.
    master: Source,
    /// The source a switch is to, while SWBSY is set, which CLK_SWR reads.
    target: Option<Source>,
    /// The target of the switch under way is ready, and SWIF has said so.
    ready: bool,
    /// CLK_SWCR has been written, so that its reserved bits are defined.
    swcr_written: bool,
    swif: bool,
    swien: bool,
    swen: bool,
    ckdivr: u8,
    /// CLK_CSSR's CSSDIE, which nothing raises a request for.
    cssr: u8,
    /// CLK_CCOR's CCOSEL and CCOEN.
    ccor: u8,
    /// The clock that is output.
    output: Option<Output>,
}

pub type Clk = Async<Regs>;

/// The clock controller of kind `kind` at `base`, requesting IRQ `irq`, with
/// `lsi_en` the option bit that lets the LSI be the master clock and its clock
/// output on `cco`, as after reset.
pub fn new(base: u32, irq: u32, kind: Kind, lsi_en: Option<OptionBit>, cco: output::Pin) -> Clk {
    let regs = Regs {
        base,
        irq,
        kind,
        lsi_en,
        lsi_allowed: false,
        ickr: 0,
        hsi: Some(Time::ZERO),
        lsien: false,
        lsi_held: false,
        source: None,
        hse: None,
        master: Source::Hsi,
        target: None,
        ready: false,
        swcr_written: false,
        swif: false,
        swien: false,
        swen: false,
        ckdivr: 0x18,
        cssr: 0,
        ccor: 0,
        output: None,
    };
    Async::new(regs, move |cx| behaviour(cx, cco))
}

/// Read LSI_EN as the chip leaves reset, carry a switch on as its target
/// becomes ready, and have the clock output on `cco` follow its registers. Wake
/// for that, after each write, and when the chip's clock changes, which moves
/// the cycle at which the target is ready.
async fn behaviour(cx: Cx<Regs>, cco: output::Pin) {
    if let Some(bit) = cx.regs(|regs| regs.lsi_en) {
        let opt3 = cx.bus_read(bit.addr, Size::Byte).await;
        let allowed = opt3.expect("the CLK reads the option bytes") as u8 & bit.mask != 0;
        cx.regs(|regs| regs.lsi_allowed = allowed);
    }
    loop {
        let wake = match cx.access(Regs::switch) {
            Ok(wake) => wake,
            Err(fault) => {
                cx.fault(fault);
                None
            }
        };
        if let Err(fault) = cx.access(|regs, bus| regs.check_clock(bus)) {
            cx.fault(fault);
        }
        let output = match cx.access(|regs, bus| regs.follow_output(cco, bus)) {
            Next::Change => None,
            Next::Ready(cycle) => Some(cx.until(cycle)),
            Next::Fall => Some(cx.changed(cco.net)),
        };
        let waits = [cx.written(), cx.clock_changed()].into_iter().chain(output);
        let waits = waits.chain(wake.map(|cycle| cx.until(cycle)));
        let clock = cx.regs(|regs| regs.running_clock()).map(|(net, ..)| cx.wave_changed(net));
        first(waits.chain(clock)).await;
    }
}

/// A write that sets a reserved bit.
const RESERVED: PeripheralFault =
    PeripheralFault::Unmodelled { what: "setting a reserved bit of a CLK register" };

/// CLK_SWIMCCR, which only SWIM uses.
const SWIM_CLOCK: PeripheralFault =
    PeripheralFault::Unmodelled { what: "the SWIM clock (CLK_SWIMCCR)" };

impl Regs {
    /// Whether the main voltage regulator is off in Active-halt mode,
    /// CLK_ICKR's REGAH. Section 9.9.1.
    pub fn regulator_off_in_active_halt(&self) -> bool {
        self.ickr & REGAH != 0
    }

    /// The frequency of `source`.
    fn hz(&self, source: Source, shared: &Shared) -> u64 {
        match source {
            Source::Hsi => HSI_HZ >> ((self.ckdivr & HSIDIV) >> 3),
            Source::Lsi => shared.lsi.hz(),
            Source::Hse => self.source.expect("the HSE runs from something").hz(),
        }
    }

    /// When `source` is ready: it runs, as a switch to it or the clock output
    /// starts it.
    fn ready_at(&self, source: Source, shared: &Shared) -> Time {
        let ready = match source {
            Source::Hsi => self.hsi,
            Source::Lsi => shared.lsi.ready_at(),
            Source::Hse => self.hse,
        };
        ready.expect("what needs an oscillator starts it")
    }

    /// Switch if the target is ready by the cycle being processed and SWEN
    /// is set, or say that it is ready, or give the cycle at which it is.
    fn switch(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        let Some(target) = self.target else { return Ok(None) };
        let ready = self.ready_at(target, cx.shared::<Shared>());
        if ready > cx.clock.time_of_edge(cx.cycle) {
            return Ok(Some(cx.clock.edge_at_or_after(ready)));
        }
        if !self.swen {
            self.swif |= !std::mem::replace(&mut self.ready, true);
            return Ok(None);
        }
        let hz = self.hz(target, cx.shared::<Shared>());
        if hz > NO_WAIT_STATE_HZ {
            return Err(PeripheralFault::Unmodelled {
                what: "a master clock above 16 MHz, which needs the flash wait state of OPT7",
            });
        }
        // SWIF says that the switch happened, unless it said that the
        // target was ready (figures 22 and 23).
        self.swif |= !self.ready;
        (self.master, self.target, self.ready) = (target, None, false);
        match target {
            // The chip's edges become the LSI's, which the IWDG, the AWU
            // and the beeper count: the cycle under way stretches to the
            // LSI's next edge.
            Source::Lsi => cx.switch_clock(cx.cycle + 1, hz, ready),
            // The same for a clock on OSCIN, whose edges the board sees.
            Source::Hse if matches!(self.source, Some(HseSource::Clock { .. })) => {
                cx.switch_clock(cx.cycle + 1, hz, ready);
            }
            _ if hz != cx.clock.hz() => cx.set_frequency(cx.cycle, hz),
            _ => {}
        }
        self.hold_lsi(cx);
        Ok(None)
    }

    /// Hold the LSI on while LSIEN is set, and let it go once it is not.
    fn hold_lsi(&mut self, cx: &mut BusCx) {
        let needed = self.lsien;
        if needed != self.lsi_held {
            self.lsi_held = needed;
            match needed {
                true => lsi::hold(cx, User::Clk),
                false => lsi::release(cx, User::Clk),
            }
        }
    }

    /// Start the HSI, unless it runs: it is ready after tsu(HSI). HSIEN "is
    /// set by hardware whenever the HSI oscillator is required" (section
    /// 9.9.1).
    fn start_hsi(&mut self, cx: &BusCx) {
        if self.hsi.is_none() {
            self.hsi = Some(cx.clock.time_of_edge(cx.cycle) + HSI_START_UP);
        }
    }

    /// Start the HSE, unless it runs, from the crystal or the clock that OPT4's
    /// EXTCLK selects.
    fn start_hse(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.source.is_some() {
            return Ok(());
        }
        match cx.shared::<Shared>().extclk {
            true => self.run_from_clock(cx)?,
            false => {
                let crystal = self.find_crystal(cx)?;
                self.source = Some(HseSource::Crystal(crystal));
                self.run_from_crystal(crystal, cx);
            }
        }
        cx.shared_mut::<Shared>().hse_on = true;
        Ok(())
    }

    /// Run the HSE from the clock on OSCIN, which is ready with its next rising
    /// edge.
    fn run_from_clock(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared::<Shared>();
        if shared.oscillator_pins_driven {
            return Err(PeripheralFault::Unmodelled {
                what: "the HSE from a clock on OSCIN while a port drives or pulls it up",
            });
        }
        let pin = shared.oscillator.map(|pins| pins.input).zip(shared.oscin);
        let found =
            pin.and_then(|(net, input)| Some((net, input, external_clock(cx.nets, input)?)));
        let Some((net, input, external)) = found else {
            return Err(PeripheralFault::Unmodelled {
                what: "the HSE without a clock on OSCIN, which OPT4.EXTCLK selects",
            });
        };
        let Some(hz) = external.clock.hz() else {
            return Err(PeripheralFault::Unmodelled {
                what: "a clock on OSCIN that is not a whole number of hertz",
            });
        };
        if hz > self.kind.max_crystal_hz() {
            return Err(PeripheralFault::Undefined {
                what: "a clock on OSCIN above the fHSE_ext of the chip's datasheet",
            });
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        if let Some(finding) = external.check_levels(net, now, "the HSE") {
            cx.report(finding);
        }
        self.source = Some(HseSource::Clock { net, input, clock: external.clock, hz });
        self.hse = external.clock.rise_at_or_after(now);
        Ok(())
    }

    /// The clock on OSCIN that the HSE runs from, if it does: the pin's net,
    /// its input and the clock. The HSE does not run in Halt mode.
    fn running_clock(&self) -> Option<(NetId, InputId, Square)> {
        match self.source {
            Some(HseSource::Clock { net, input, clock, .. }) if self.hse.is_some() => {
                Some((net, input, clock))
            }
            _ => None,
        }
    }

    /// Refuse a change of the clock that the HSE runs from.
    fn check_clock(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let Some((_, input, clock)) = self.running_clock() else { return Ok(()) };
        match external_clock(cx.nets, input) {
            Some(external) if external.clock == clock => Ok(()),
            _ => Err(PeripheralFault::Unmodelled {
                what: "a change of the clock on OSCIN while the HSE runs from it",
            }),
        }
    }

    /// The crystal on the board between OSCIN and OSCOUT.
    ///
    /// DS6120 rev 15 figure 18 has a capacitor from either end of it to ground.
    /// One that is not there is a finding.
    fn find_crystal(&self, cx: &mut BusCx) -> Result<Crystal, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        if shared.oscillator_pins_driven {
            return Err(PeripheralFault::Unmodelled {
                what: "the HSE while a port drives or pulls up OSCIN or OSCOUT",
            });
        }
        let circuit = match shared.oscillator {
            Some(pins) => crystal_circuit(cx.nets, pins)?.map(|circuit| (pins, circuit)),
            None => None,
        };
        let Some((pins, circuit)) = circuit else {
            return Err(PeripheralFault::Unmodelled {
                what: "the HSE on a board without a crystal (CLK_ECKR.HSEEN)",
            });
        };
        let allowed = MIN_CRYSTAL_HZ..=self.kind.max_crystal_hz();
        if !allowed.contains(&circuit.crystal.frequency.as_hz()) {
            let what = self.kind.refused_crystal();
            return Err(PeripheralFault::Circuit { part: circuit.component, what });
        }
        for finding in circuit.missing_capacitors(pins, cx.time(), "the HSE") {
            cx.report(finding);
        }
        Ok(circuit.crystal)
    }

    /// Run the HSE from `crystal`, which is ready after its start-up time and
    /// HSECNT's cycles.
    fn run_from_crystal(&mut self, crystal: Crystal, cx: &BusCx) {
        let hsecnt = cx.shared::<Shared>().hsecnt;
        let halves = stabilisation_halves(hsecnt).expect("the FLASH loads a defined HSECNT");
        let stabilisation = Time::from_ps(halves * 500_000_000_000 / crystal.frequency.as_hz());
        let now = cx.clock.time_of_edge(cx.cycle);
        self.hse = Some(now + crystal.start_up.unwrap_or(TYPICAL_START_UP) + stabilisation);
    }

    /// Stop the HSE, as HSEEN cleared does, unless it cannot be.
    fn stop_hse(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.target == Some(Source::Hse) {
            return Err(PeripheralFault::Unmodelled {
                what: "clearing CLK_ECKR.HSEEN during a switch to the HSE",
            });
        }
        // HSEEN "cannot be cleared when HSE is selected as clock master [...]
        // or as the active CCO source" (section 9.9.2).
        let needed = self.master == Source::Hse || self.outputs(Source::Hse);
        if !needed && self.source.take().is_some() {
            self.hse = None;
            cx.shared_mut::<Shared>().hse_on = false;
        }
        Ok(())
    }

    fn offset(&self, addr: u32, size: Size) -> Result<u32, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled { what: "an access to CLK wider than a byte" });
        }
        Ok(addr - self.base)
    }

    /// The register at `offset`, as the core reads it at `now`.
    fn value(&self, offset: u32, now: Time, shared: &Shared) -> Result<u8, PeripheralFault> {
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        let ready = |at: Option<Time>| at.is_some_and(|at| at <= now);
        Ok(match offset {
            // The HSI is ready after reset: the master clock is released
            // only once it is, section 9.1.2. The reset value 0x01 is from
            // before that. LSIEN is set while the LSI runs, as hardware
            // sets it "whenever the LSI oscillator is required", such as
            // for the beeper (section 9.9.1).
            ICKR => {
                let lsi = shared.lsi.ready_at();
                self.ickr
                    | bit(lsi.is_some(), LSIEN)
                    | bit(ready(lsi), LSIRDY)
                    | bit(self.hsi.is_some(), HSIEN)
                    | bit(ready(self.hsi), HSIRDY)
            }
            ECKR => bit(self.source.is_some(), HSEEN) | bit(ready(self.hse), HSERDY),
            CMSR => self.master.code(),
            SWR => self.target.unwrap_or(self.master).code(),
            SWCR if !self.swcr_written => {
                return Err(PeripheralFault::Undefined {
                    what: "CLK_SWCR before it is written, as RM0016 rev 14 resets it to 0xXX",
                });
            }
            SWCR => {
                bit(self.swif, SWIF)
                    | bit(self.swien, SWIEN)
                    | bit(self.swen, SWEN)
                    | bit(self.target.is_some(), SWBSY)
            }
            CKDIVR => self.ckdivr,
            PCKENR1 => shared.gates[0],
            PCKENR2 => shared.gates[1],
            CSSR => self.cssr,
            CCOR => self.ccor(),
            HSITRIMR => 0,
            SWIMCCR => return Err(SWIM_CLOCK),
            _ => return Err(PeripheralFault::BadDataAddress { addr: self.base + offset }),
        })
    }

    /// CLK_CKDIVR: HSIDIV divides the HSI, and CPUDIV fMASTER for fCPU
    /// (section 9.9.6).
    ///
    /// The core writes in the last fCPU cycle of an instruction, so the new
    /// CPUDIV holds from the cycle after it, for the instructions after.
    fn write_ckdivr(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let divider = 1 << (value & CPUDIV);
        let shared = cx.shared::<Shared>();
        let cycle = shared.domains.master.map_or(cx.cycle, |master| cx.cycle_of(master));
        let old = shared.cpu_clock.divider_at(cycle);
        if divider != old {
            if shared.wwdg_running {
                return Err(PeripheralFault::Unmodelled {
                    what: "changing CLK_CKDIVR.CPUDIV while the WWDG runs on fCPU",
                });
            }
            let from = cycle + old;
            cx.shared_mut::<Shared>().cpu_clock.set_divider(from, divider);
        }
        self.ckdivr = value;
        let hz = self.hz(self.master, cx.shared::<Shared>());
        if self.master == Source::Hsi && hz != cx.clock.hz() {
            cx.set_frequency(cx.cycle, hz);
        }
        Ok(())
    }

    /// Start a switch to the source `value` selects, unless one is under
    /// way, as CLK_SWR is then write-protected (section 9.9.4).
    fn write_swr(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.target.is_some() {
            return Ok(());
        }
        let target = match value {
            HSI => Source::Hsi,
            HSE => Source::Hse,
            // "only if LSI_EN option bit is set" (section 9.9.4).
            LSI if self.lsi_allowed => Source::Lsi,
            LSI => {
                return Err(PeripheralFault::Undefined {
                    what: "switching the master clock to the LSI with OPT3.LSI_EN clear",
                });
            }
            _ => {
                return Err(PeripheralFault::Undefined {
                    what: "a value of CLK_SWR that selects no clock",
                });
            }
        };
        match target {
            Source::Hsi => self.start_hsi(cx),
            // LSIEN "is set by hardware whenever the LSI oscillator is
            // required", such as "When switching to the LSI clock" (section
            // 9.9.1).
            Source::Lsi => self.lsien = true,
            Source::Hse => self.start_hse(cx)?,
        }
        (self.target, self.ready) = (Some(target), false);
        self.hold_lsi(cx);
        Ok(())
    }

    /// CLK_SWCR, whose reserved bits are clear in `value`.
    fn write_swcr(&mut self, value: u8, cx: &mut BusCx) {
        self.swcr_written = true;
        // SWIF is cleared by writing 0, section 9.9.5.
        self.swif &= value & SWIF != 0;
        self.swien = value & SWIEN != 0;
        self.swen = value & SWEN != 0;
        // Clearing SWBSY ends the switch, and "will restore the CLK_SWR
        // register to its previous content" (section 9.2.2). Setting it
        // does nothing.
        if value & SWBSY == 0 {
            (self.target, self.ready) = (None, false);
            self.hold_lsi(cx);
        }
    }

    /// CLK_ICKR, whose reserved bits are clear in `value`.
    fn write_ickr(&mut self, value: u8, cx: &mut BusCx) {
        // HSIEN "cannot be cleared when HSI is selected as clock master
        // (CLK_CMSR register), as active CCO source", and is set while a switch
        // to it needs it (section 9.9.1).
        let needed =
            |source| self.master == source || self.target == Some(source) || self.outputs(source);
        let (hsi, lsi) = (needed(Source::Hsi), needed(Source::Lsi));
        if value & HSIEN != 0 {
            self.start_hsi(cx);
        } else if !hsi {
            self.hsi = None;
        }
        // LSIEN "cannot be cleared when LSI is selected as master clock
        // source (CLK_CMSR register), as active CCO source", nor while another
        // user needs it, which the LSI's users see to. The ready flags are
        // read-only.
        self.lsien = value & LSIEN != 0 || lsi;
        self.hold_lsi(cx);
        self.ickr = value & (REGAH | FHWU);
    }

    /// Stop the oscillators that Halt or Active-halt mode `mode` stops,
    /// unless the model cannot say how the chip wakes.
    fn halt(&mut self, mode: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.target.is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "Halt or Active-halt mode during a clock switch",
            });
        }
        if self.output_busy() {
            return Err(PeripheralFault::Unmodelled {
                what: "Halt or Active-halt mode with the clock output on (CLK_CCOR.CCOEN), \
                       which RM0016 rev 14 does not describe",
            });
        }
        if self.master != Source::Hsi && self.ickr & FHWU == 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "Halt or Active-halt mode with the HSE or the LSI as master clock and \
                       CLK_ICKR.FHWU clear, whose wakeup time the datasheets do not give",
            });
        }
        // The HSE stops, and the LSI too in Halt mode: "Only the LSI RC or
        // HSE oscillators are running to drive the AWU counters" in
        // Active-halt mode (section 10.2.3), and the AWU on the HSE faults.
        self.hse = None;
        if mode == halt::HALT && std::mem::take(&mut self.lsi_held) {
            lsi::release(cx, User::Clk);
        }
        Ok(())
    }

    /// Wake from Halt or Active-halt mode: with FHWU, the HSI is the master
    /// clock (section 9.1.2), and the oscillators that are enabled start
    /// again.
    fn wake(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.master != Source::Hsi {
            self.master = Source::Hsi;
            self.hsi = Some(cx.clock.time_of_edge(cx.cycle));
            let hz = self.hz(Source::Hsi, cx.shared::<Shared>());
            cx.set_frequency(cx.cycle, hz);
        }
        match self.source {
            Some(HseSource::Crystal(crystal)) => self.run_from_crystal(crystal, cx),
            Some(HseSource::Clock { .. }) => self.run_from_clock(cx)?,
            None => {}
        }
        self.hold_lsi(cx);
        Ok(())
    }

    fn write_register(
        &mut self,
        offset: u32,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let reserved = |bits: u8| if value & !bits != 0 { Err(RESERVED) } else { Ok(()) };
        match offset {
            ICKR => {
                reserved(ICKR_BITS)?;
                self.write_ickr(value, cx);
            }
            ECKR => {
                // HSERDY is read-only.
                reserved(HSERDY | HSEEN)?;
                match value & HSEEN != 0 {
                    true => self.start_hse(cx)?,
                    false => self.stop_hse(cx)?,
                }
            }
            // Read-only, section 9.9.3.
            CMSR => {}
            SWR => self.write_swr(value, cx)?,
            SWCR => {
                reserved(SWIF | SWIEN | SWEN | SWBSY)?;
                self.write_swcr(value, cx);
            }
            CKDIVR => {
                reserved(HSIDIV | CPUDIV)?;
                self.write_ckdivr(value, cx)?;
            }
            PCKENR1 => set_gates(cx, 0, value)?,
            PCKENR2 => set_gates(cx, 1, value)?,
            CSSR => {
                reserved(CSSR_BITS)?;
                if value & CSSEN != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the clock security system (CLK_CSSR.CSSEN)",
                    });
                }
                // CSSD is cleared by writing 0 and is never set, as the CSS
                // is off, and AUX is read-only.
                self.cssr = value & CSSDIE;
            }
            CCOR => self.write_ccor(value, cx)?,
            HSITRIMR => {
                reserved(HSITRIM)?;
                if value != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "trimming the HSI (CLK_HSITRIMR)",
                    });
                }
            }
            SWIMCCR => return Err(SWIM_CLOCK),
            _ => return Err(PeripheralFault::BadDataAddress { addr: self.base + offset }),
        }
        Ok(())
    }
}

/// Set the gates of CLK_PCKENR1, `register` 0, or CLK_PCKENR2, 1.
fn set_gates(cx: &mut BusCx, register: usize, value: u8) -> Result<(), PeripheralFault> {
    let shared = cx.shared::<Shared>();
    let closing = shared.gates[register] & !value;
    let mut working = Vec::new();
    for bit in (0..8).filter(|bit| closing & 1 << bit != 0) {
        match shared.holds[register][bit] {
            Hold::Idle => {}
            Hold::Working(name) => working.push(name),
            Hold::Unstoppable(what) => return Err(PeripheralFault::Unmodelled { what }),
        }
    }
    let time = cx.time();
    for name in working {
        cx.report(Finding::clock_stopped(time, name));
    }
    let shared = cx.shared::<Shared>();
    let changed = shared.gates[register] ^ value;
    if changed == 0 {
        return Ok(());
    }
    let domains = shared.domains;
    cx.shared_mut::<Shared>().gates[register] = value;
    for bit in (0..8).filter(|bit| changed & 1 << bit != 0) {
        let gate = Gate { register, bit };
        if let Some(domain) = domains.of(gate) {
            cx.gate(domain, value & gate.mask() != 0);
        }
    }
    Ok(())
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.offset(addr, size)?;
        let now = cx.clock.time_of_edge(cx.cycle);
        self.value(offset, now, cx.shared::<Shared>()).map(u32::from)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.offset(addr, size)?;
        self.write_register(offset, value as u8, cx)
    }

    /// The ready flags depend on the time, which a peek does not have.
    fn peek(&self, addr: u32, size: Size, cx: &PeekCx) -> Option<u32> {
        let offset = self.offset(addr, size).ok()?;
        if offset == ICKR || offset == ECKR {
            return None;
        }
        self.value(offset, Time::ZERO, cx.shared::<Shared>()).ok().map(u32::from)
    }
}

impl Registers for Regs {
    /// SWIF with SWIEN requests the interrupt. Section 9.8.
    fn interrupts(&self, _cycle: u64) -> u64 {
        if self.swif && self.swien { 1 << self.irq } else { 0 }
    }

    /// Halt and Active-halt mode stop fMASTER and the oscillators (RM0016
    /// rev 14 sections 10.2.2 and 10.2.3), and they start again as the
    /// chip wakes.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        match mode {
            Some(mode) => self.halt(mode, cx)?,
            None => self.wake(cx)?,
        }
        if let Some(master) = cx.shared::<Shared>().domains.master {
            cx.gate(master, mode.is_none());
        }
        Ok(true)
    }
}

#[cfg(test)]
mod tests;
