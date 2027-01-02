//! A processor socket of the RP2350, which "can be occupied either by a
//! Cortex-M33 processor" "or by a Hazard3 processor": section 3.9 of its
//! datasheet.
//!
//! ARCHSEL of the OTP chooses, and "RP2350 only samples the ARCHSEL register
//! when a processor is reset". "The unused processor is held in reset
//! indefinitely, with its clock inputs gated."
//!
//! Of the Cortex-M33 the chip adds to the core here: the IDAU (section 10.2.2),
//! the mask of the interrupts that are its NMI too (section 3.2.1), the NMI
//! that an RCP fault of either core requests (section 3.6.3.4), a reset
//! that the core asks for, which is its own alone (table 209), and what
//! ACCESSCTRL makes of an access (section 10.6).
//!
//! Each core has interrupts of its own besides those that both have. See
//! [`core_line`].
//!
//! An event that one core sends wakes the other, whichever processors the two
//! are. Sections 3.3 and 3.4 have that for two of a kind, and do not say it of
//! an Arm and a RISC-V core.
// TODO: check on hardware that SEV ends an h3.block of the other core, and
// h3.unblock a WFE.

use std::ops::RangeInclusive;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};

use microsim_arm::nvic::NMI_LINE;
use microsim_arm::v8m::{self, Attribute, GlobalMonitor, Idau, Purpose};
use microsim_core::chip::layout::Memory;
use microsim_core::chip::{BuildError, Chip, Core, Machine, Request, Step, SupplyPin, Wiring};
use microsim_core::peripheral::Rights;
use microsim_core::{ComponentFault, Lines, PeripheralFault, sim};
use microsim_desc::Armv8mCore;
use microsim_riscv::hazard3;
use microsim_riscv::hazard3::mcu::Hart;

use crate::accessctrl::Filter;
use crate::coprocessors::{self, rcp};
use crate::rp2350::Config;

/// The architecture of a processor.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Architecture {
    /// That of the Cortex-M33, with which the chip starts by default.
    #[default]
    Arm,
    /// That of the Hazard3.
    RiscV,
}

/// The interrupts that each core has for itself (section 3.2), one bit each:
/// those of IO_BANK0, IO_QSPI, the SIO's FIFOs and doorbells, and the platform
/// timer.
const OWN: u64 = 0x1FF << 21;
/// The interrupts of the chip (table 95).
const SYSTEM: u64 = (1 << 52) - 1;
/// How far the line of core 1's is from that of core 0's: to those past the
/// chip's last.
const CORE_1_OWN: u32 = 31;

/// The chip's line that the interrupt `number` of `core` is on.
///
/// # Panics
///
/// If it is not one that each core has for itself.
pub(crate) fn core_line(core: usize, number: u32) -> u32 {
    assert!(OWN >> number & 1 != 0, "both cores have interrupt {number}");
    number + core as u32 * CORE_1_OWN
}

/// The interrupt of the platform timer, which a Hazard3 has as mip.MTIP too
/// (section 3.1.8).
const MTIMECMP: u32 = 29;

/// The chip's line of the software interrupt of `core`, which only a Hazard3
/// has, as mip.MSIP: it "is not routed to a normal system-level interrupt line"
/// (table 79). It is past those of [`core_line`].
pub(crate) fn software_line(core: usize) -> u32 {
    61 + core as u32
}

/// What the processors share with each other and with the chip's registers.
#[derive(Debug)]
pub(crate) struct Socket {
    /// ARCHSEL and ARCHSEL_STATUS: bit 0 for core 0 and bit 1 for core 1, each
    /// 1 for RISC-V (tables 1474 and 1475).
    archsel: AtomicU32,
    archsel_status: AtomicU32,
    /// NMI_MASK0 and NMI_MASK1 of each core, which "is reset by a warm reset of
    /// that core".
    nmi_mask: [AtomicU64; 2],
    rcp: Arc<rcp::Link>,
    /// The next event of each core only has it look at its NMI, which an RCP
    /// fault of the other requests.
    faults_only: [AtomicBool; 2],
}

/// CORE0 and CORE1 of ARCHSEL and ARCHSEL_STATUS.
const CORES: u32 = 0b11;

impl Architecture {
    /// What ARCHSEL holds with it for both cores.
    pub(crate) fn archsel(self) -> u32 {
        match self {
            Architecture::Arm => 0,
            Architecture::RiscV => CORES,
        }
    }
}

impl Socket {
    /// The sockets of a chip that starts with `architecture`.
    pub(crate) fn new(architecture: Architecture) -> Socket {
        let archsel = architecture.archsel();
        Socket {
            archsel: archsel.into(),
            archsel_status: archsel.into(),
            nmi_mask: Default::default(),
            rcp: Arc::default(),
            faults_only: Default::default(),
        }
    }

    pub(crate) fn archsel(&self) -> u32 {
        self.archsel.load(Ordering::Relaxed)
    }

    pub(crate) fn archsel_set(&self, value: u32) {
        self.archsel.store(value, Ordering::Relaxed);
    }

    pub(crate) fn archsel_status(&self) -> u32 {
        self.archsel_status.load(Ordering::Relaxed)
    }

    /// The architecture of `core`.
    pub(crate) fn architecture(&self, core: usize) -> Architecture {
        match self.archsel_status() >> core & 1 {
            0 => Architecture::Arm,
            _ => Architecture::RiscV,
        }
    }

    pub(crate) fn nmi_mask(&self, core: usize) -> u64 {
        self.nmi_mask[core].load(Ordering::Relaxed)
    }

    pub(crate) fn nmi_mask_set(&self, core: usize, mask: u64) {
        self.nmi_mask[core].store(mask, Ordering::Relaxed);
    }

    /// The chip is reset, and the events that were on their way with it.
    fn chip_reset(&self) {
        self.rcp.chip_reset();
        for faults_only in &self.faults_only {
            faults_only.store(false, Ordering::Relaxed);
        }
    }

    /// `core` comes out of reset: the cores "sample the current value of the
    /// ARCHSEL register when their warm reset is released" (table 1475).
    fn core_reset(&self, core: usize) {
        let bit = 1 << core;
        let status = self.archsel_status() & !bit | self.archsel() & bit;
        self.archsel_status.store(status, Ordering::Relaxed);
        self.nmi_mask_set(core, 0);
        self.rcp.core_reset(core);
        if self.architecture(0) == Architecture::RiscV {
            self.rcp.core_1_salt_force();
        }
    }
}

/// What both processors of the socket are made from.
#[derive(Clone, Debug)]
pub(crate) struct Setup {
    pub(crate) arm: v8m::Config,
    pub(crate) hazard3: hazard3::mcu::Config,
    pub(crate) socket: Arc<Socket>,
    pub(crate) filter: Filter,
}

/// A core of the chip, a Cortex-M33 or a Hazard3.
pub struct Processor {
    /// Which it is: 0 or 1.
    core: usize,
    arm: v8m::Cpu,
    hazard3: Hart,
    architecture: Architecture,
    socket: Arc<Socket>,
    filter: Filter,
}

impl Processor {
    /// The core numbered `core`.
    fn new(core: usize, setup: Setup) -> Processor {
        let Setup { arm, mut hazard3, socket, filter } = setup;
        let architecture = socket.architecture(core);
        let ports = coprocessors::ports(core, socket.rcp.clone());
        let arm = v8m::Cpu::with_coprocessors(arm, ports);
        // "Each core has a unique" number (section 3.8.9, MHARTID).
        hazard3.core.hart_id = core as u32;
        Processor { core, arm, hazard3: Hart::new(hazard3), architecture, socket, filter }
    }

    /// Which processor is in the socket since the last reset.
    pub fn architecture(&self) -> Architecture {
        self.architecture
    }

    /// The Cortex-M33, if it is in the socket.
    pub fn cortex_m33(&self) -> Option<&v8m::Cpu> {
        (self.architecture == Architecture::Arm).then_some(&self.arm)
    }

    /// The Hazard3, if it is in the socket.
    pub fn hazard3(&self) -> Option<&hazard3::Cpu> {
        (self.architecture == Architecture::RiscV).then_some(&self.hazard3)
    }

    /// The chip's interrupt requests that this core gets: see [`core_line`].
    fn requests(&self, lines: &Lines) -> u64 {
        let lines = lines.low();
        match self.core {
            0 => lines & SYSTEM,
            _ => lines & SYSTEM & !OWN | lines >> CORE_1_OWN & OWN,
        }
    }

    /// The interrupt requests as the Cortex-M33 gets them: "the system IRQ
    /// signals can be routed to the Cortex-M33 non-maskable interrupt (NMI)
    /// input" (section 3.2.1).
    fn arm_lines(&self, lines: &Lines) -> Lines {
        let Socket { rcp, .. } = &*self.socket;
        let requests = self.requests(lines);
        let nmi = requests & self.socket.nmi_mask(self.core) != 0 || rcp.has_faulted(self.core);
        let lines = Lines::from_word(requests, 0);
        if nmi { lines | Lines::line(NMI_LINE) } else { lines }
    }

    /// The requests as the Hazard3 gets them, with its timer and software
    /// interrupts set.
    fn hazard3_lines(&mut self, lines: &Lines) -> Lines {
        let requests = self.requests(lines);
        let software = lines.low() >> software_line(self.core) & 1 != 0;
        self.hazard3.timer_interrupt_set(requests >> MTIMECMP & 1 != 0);
        self.hazard3.software_interrupt_set(software);
        Lines::from_word(requests, 0)
    }

    /// The core is reset, and no more than that. The processor that ARCHSEL
    /// selects starts, and counts on from the other's cycles.
    fn warm_reset(&mut self, mem: &mut Memory) {
        let now = Core::now(self);
        self.socket.core_reset(self.core);
        self.architecture = self.socket.architecture(self.core);
        match self.architecture {
            Architecture::Arm => {
                self.arm.skip_until(now);
                Core::reset(&mut self.arm, mem);
            }
            Architecture::RiscV => {
                // It may have gone round a jump to itself before.
                Core::reset(&mut self.hazard3, mem);
                Core::skip_until(&mut self.hazard3, now);
                Core::reset(&mut self.hazard3, mem);
            }
        }
    }

    /// What is left of a step of the Cortex-M33, once the chip between the core
    /// and the bus has done its part.
    fn arm_step(
        &mut self,
        mut step: Step,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        loop {
            step = match step {
                // SYSRESETREQ "resets only the core on which SYSRESETREQ is
                // asserted, and not the wider system".
                Step::Waiting(_, Request::Reset(_)) => {
                    self.warm_reset(mem);
                    return Ok(Step::Running);
                }
                Step::Waiting(_, Request::AccessAs(access, rights)) if rights != Rights::ALL => {
                    match self.filter.check(access, rights) {
                        Ok(()) => return Ok(step),
                        Err(fault) => Core::resume(&mut self.arm, Err(fault), mem, chip)?,
                    }
                }
                _ => return Ok(step),
            }
        }
    }
}

impl Core for Processor {
    type Memory = Memory;
    type Config = Config;

    fn supplies(config: &Config) -> Vec<SupplyPin> {
        config.supplies()
    }

    fn build(
        sim: &mut sim::Builder,
        config: Config,
        wiring: Wiring,
    ) -> Result<Machine<Processor>, BuildError> {
        let (setup, layout) = config.layout(sim, wiring)?.into_parts();
        let second = Processor::new(1, setup.clone());
        Ok(layout.machine(Processor::new(0, setup), Some(second)))
    }

    fn now(&self) -> u64 {
        match self.architecture {
            Architecture::Arm => self.arm.now(),
            Architecture::RiscV => Core::now(&self.hazard3),
        }
    }

    /// A reset of the chip, or of core 1 alone by the power-on state machine.
    fn reset(&mut self, mem: &mut Memory) {
        // Nothing but a reset of the chip comes here for core 0, and that is
        // the first of the two.
        if self.core == 0 {
            self.socket.chip_reset();
        }
        self.warm_reset(mem);
    }

    fn advance(
        &mut self,
        lines: &Lines,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        match self.architecture {
            Architecture::Arm => {
                let lines = self.arm_lines(lines);
                let step = Core::advance(&mut self.arm, &lines, mem, chip)?;
                self.arm_step(step, mem, chip)
            }
            Architecture::RiscV => {
                let lines = self.hazard3_lines(lines);
                self.hazard3.advance(&lines, mem, chip)
            }
        }
    }

    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        match self.architecture {
            Architecture::Arm => {
                let step = Core::resume(&mut self.arm, answer.map_err(refused), mem, chip)?;
                self.arm_step(step, mem, chip)
            }
            Architecture::RiscV => self.hazard3.resume(answer, mem, chip),
        }
    }

    fn event_receive(&mut self) {
        if self.socket.faults_only[self.core].swap(false, Ordering::Relaxed) {
            return;
        }
        match self.architecture {
            Architecture::Arm => Core::event_receive(&mut self.arm),
            Architecture::RiscV => Core::event_receive(&mut self.hazard3),
        }
    }

    /// An RCP fault of this core has the other look at its NMI, which it does
    /// not by itself while it sleeps.
    fn event_sent_take(&mut self) -> bool {
        let sent = match self.architecture {
            Architecture::Arm => Core::event_sent_take(&mut self.arm),
            Architecture::RiscV => Core::event_sent_take(&mut self.hazard3),
        };
        let faulted = self.socket.rcp.news_take();
        if faulted && !sent {
            self.socket.faults_only[1 - self.core].store(true, Ordering::Relaxed);
        }
        sent || faulted
    }

    fn has_work(&mut self, lines: &Lines) -> bool {
        match self.architecture {
            Architecture::Arm => {
                let lines = self.arm_lines(lines);
                Core::has_work(&mut self.arm, &lines)
            }
            Architecture::RiscV => {
                let lines = self.hazard3_lines(lines);
                Core::has_work(&mut self.hazard3, &lines)
            }
        }
    }

    fn next_event(&self) -> Option<u64> {
        match self.architecture {
            Architecture::Arm => Core::next_event(&self.arm),
            Architecture::RiscV => Core::next_event(&self.hazard3),
        }
    }

    fn skip_until(&mut self, cycle: u64) {
        match self.architecture {
            Architecture::Arm => Core::skip_until(&mut self.arm, cycle),
            Architecture::RiscV => Core::skip_until(&mut self.hazard3, cycle),
        }
    }
}

/// A bus error of a peripheral as the Cortex-M33 takes it, with a BusFault.
///
/// The Hazard3 takes one of any address as an exception.
fn refused(fault: ComponentFault) -> ComponentFault {
    match fault {
        ComponentFault::Peripheral {
            peripheral,
            fault: PeripheralFault::BadDataAddress { addr },
        } => {
            let fault = PeripheralFault::Refused { addr };
            ComponentFault::Peripheral { peripheral, fault }
        }
        fault => fault,
    }
}

/// The Cortex-M33 that `core` describes, as Raspberry Pi built it into the chip
/// of the silicon revision `revision`: section 3.7.2.
pub(crate) fn arm_config(
    core: &Armv8mCore,
    revision: &str,
    sram: &RangeInclusive<u32>,
) -> v8m::Config {
    let idau = match revision {
        "A2" => idau::<WATERMARK_A2>,
        "A3" => idau::<WATERMARK_A3>,
        _ => idau::<WATERMARK_A4>,
    };
    let sau_regions = core.security.as_ref().map_or(0, |security| security.sau_regions);
    v8m::Config {
        irq_count: core.interrupts,
        cpuid: core.cpuid,
        priority_bits: core.priority_bits,
        // Section 5.4.1: the boot ROM has the vector table at its start.
        init_vtor: 0,
        // The reference is a tick from TICKS, which has no model.
        systick_divider: None,
        systick_calib: SYST_CALIB,
        // The SVD has 0x73741824, which is this in decimal, written as
        // hexadecimal.
        dwt_ctrl: Some(0x4000_0000),
        dsp: core.dsp,
        fpu: core.fpu,
        mpu_regions: core.mpu_regions,
        security: v8m::Security::Secure { sau_regions, idau },
        // Each core gets its own. See [`coprocessors::ports`].
        coprocessors: Vec::new,
        // Section 2.1.6.
        global_monitor: Some(GlobalMonitor {
            first: *sram.start(),
            last: *sram.end(),
            granule: 16,
        }),
        stop_on_hard_fault: false,
        // Section 6.5.2: with both cores asleep, in either way, SLEEP_EN0 and
        // SLEEP_EN1 say which clocks run on.
        // TODO: check on hardware how long the core takes to wake, and whether
        // SysTick counts on in deep sleep, as the RP2040's does.
        deep_sleep: true,
        hears_sleep: true,
    }
}

/// SYST_CALIB has "the hardwired value of 100,000" by section 8.5, and NOREF
/// clear. The table of the register in section 3.7.5 has TENMS 0 after reset.
// TODO: read it on hardware.
const SYST_CALIB: u32 = 100_000;

/// Where the part of the boot ROM starts that is Non-secure for a fetch, for
/// each revision.
///
/// Table 943 has 0x4300, and "may vary depending on ROM revision". These are
/// from the ROM of each, which puts region 7 of the SAU there as it starts.
/// What is below has to run in Secure state after it has put that region over
/// the whole ROM, and from 0x4300 on it would not.
// TODO: measure it on hardware.
const WATERMARK_A2: u32 = 0x46A0;
const WATERMARK_A3: u32 = 0x4760;
const WATERMARK_A4: u32 = 0x4780;

/// The number of the region of the ROM's last 512 bytes, which the ROMs of A3
/// and A4 compare with what TT gives. The datasheet has no numbers, and the
/// other addresses are in no region here. TT gives none for an exempt one.
// TODO: read the numbers of the external flash and the SRAM on hardware.
const REGION_CALLABLE: u8 = 2;

/// The attribution unit of the chip (table 943), on the revision whose ROM has
/// its Non-secure part from `WATERMARK` on.
///
/// "In these ranges, the ROM's IDAU map is mirrored every 32 kB up to
/// 0x0fffffff. The remaining addresses in the IDAU are Non-secure."
fn idau<const WATERMARK: u32>(addr: u32, purpose: Purpose) -> Idau {
    let (attribute, region) = match addr >> 28 {
        0 => match (addr % 0x8000, purpose) {
            (0x7E00.., _) => (Attribute::NonSecureCallable, Some(REGION_CALLABLE)),
            (offset, Purpose::Fetch) if offset >= WATERMARK => (Attribute::NonSecure, None),
            _ => (Attribute::Exempt, None),
        },
        4 | 5 | 0xD => (Attribute::Exempt, None),
        _ => (Attribute::NonSecure, None),
    };
    Idau { attribute, region }
}

#[cfg(test)]
mod tests {
    use microsim_desc::Core;

    use super::*;
    use crate::rp2350::device;

    /// Table 943, by the first and the last 32 bytes of each range. Where the
    /// Non-secure part of the ROM starts is from the ROMs, see
    /// [`WATERMARK_A2`].
    #[test]
    fn the_idau_has_the_address_map_of_the_datasheet() {
        use Attribute::{Exempt, NonSecure, NonSecureCallable};
        let map = [
            (0x0000_0000, 0x0000_4680, Exempt, Exempt),
            (0x0000_46A0, 0x0000_7DE0, NonSecure, Exempt),
            (0x0000_7E00, 0x0000_7FE0, NonSecureCallable, NonSecureCallable),
            (0x1000_0000, 0x1FFF_FFE0, NonSecure, NonSecure),
            (0x2000_0000, 0x2008_1FE0, NonSecure, NonSecure),
            (0x4000_0000, 0x4FFF_FFE0, Exempt, Exempt),
            (0x5000_0000, 0x5FFF_FFE0, Exempt, Exempt),
            (0xD000_0000, 0xDFFF_FFE0, Exempt, Exempt),
            // The mirrors of the ROM, and what is in no range.
            (0x0FFF_8000, 0x0FFF_C680, Exempt, Exempt),
            (0x0FFF_FE00, 0x0FFF_FFE0, NonSecureCallable, NonSecureCallable),
            (0x3000_0000, 0x3FFF_FFE0, NonSecure, NonSecure),
            (0x6000_0000, 0xCFFF_FFE0, NonSecure, NonSecure),
        ];
        for (first, last, fetch, data) in map {
            for addr in [first, last] {
                let of = |purpose| idau::<WATERMARK_A2>(addr, purpose).attribute;
                assert_eq!((of(Purpose::Fetch), of(Purpose::Data)), (fetch, data), "{addr:#x}");
            }
        }
    }

    /// The ROM of each revision starts with a TT in its Secure Gateways, and
    /// A4's compares the result with 0x02CE0700: IREGION 2 and IRVALID.
    #[test]
    fn the_secure_gateways_of_the_rom_are_region_2() {
        let region = |addr| idau::<WATERMARK_A4>(addr, Purpose::Data).region;
        assert_eq!([0x7DE0, 0x7E00, 0x7FE0].map(region), [None, Some(2), Some(2)]);
    }

    /// The boundary of each ROM's own: see [`WATERMARK_A2`].
    #[test]
    fn the_non_secure_part_of_the_rom_starts_where_each_revisions_rom_has_it() {
        for (revision, start) in [("A2", 0x46A0), ("A3", 0x4760), ("A4", 0x4780)] {
            let Core::Armv8m(core) = &device().core else { panic!("not an ARMv8-M core") };
            let v8m::Security::Secure { idau, .. } = arm_config(core, revision, &(0..=0)).security
            else {
                panic!("no Security Extension")
            };
            let of = |addr| idau(addr, Purpose::Fetch).attribute;
            let around = [of(start - 0x20), of(start)];
            assert_eq!(around, [Attribute::Exempt, Attribute::NonSecure], "{revision}");
        }
    }
}
