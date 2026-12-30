//! A bench for the crate's tests: a whole PY32F030 whose core sleeps while the
//! test reads and writes one peripheral's registers at chosen cycles, as a
//! debugger would.
//!
//! HCLK and PCLK run at the 8 MHz after reset. The chip's parameters are
//! typical, so the LSI has 32.768 kHz and a start-up of 150 µs (PY32F030
//! Datasheet V1.8 table 5-16): its first edge is 1200 cycles after it starts,
//! and its period 244.14 cycles.

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::chip::oscillator::{self, Pins};
use microsim_core::param::Param;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Crystal, NetId};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::units::{Capacitance, Frequency};
use microsim_loader::{EM_ARM, elf_parse};

use crate::py32f030::{Config, Standalone, device};

pub(crate) const RCC_CFGR: u32 = 0x4002_1008;
pub(crate) const RCC_AHBENR: u32 = 0x4002_1038;
pub(crate) const RCC_APBENR1: u32 = 0x4002_103C;
pub(crate) const RCC_CCIPR: u32 = 0x4002_1054;
pub(crate) const RCC_CSR: u32 = 0x4002_1060;

/// The pads of the HSE's pins, and of the LSE's: PY32F030 Datasheet V1.8 table
/// 3-2.
pub(crate) const HSE_PADS: [&str; 2] = ["PF0", "PF1"];
pub(crate) const LSE_PADS: [&str; 2] = ["PA10", "PA9"];

/// Put Y1 on the nets `ends`: a crystal of `hz`, which may give its start-up
/// time, with a load capacitor from either end to `ground`.
pub(crate) fn crystal_add(
    sim: &mut Sim,
    [input, output]: [NetId; 2],
    ground: NetId,
    hz: u64,
    start_up: Option<Time>,
) {
    let pins = Pins { input, output, ground };
    let crystal = Crystal { start_up, ..Crystal::new(Frequency::from_hz(hz)) };
    let mut y1 = sim.component_build("Y1", None);
    oscillator::crystal_add(&mut y1, pins, crystal, Capacitance::from_pf(10));
}

/// Goes into Stop mode, and drives PA5 high once it is awake: for the
/// PY32F002B, the PY32F002B-C and the PY32L020.
pub(crate) const STOP: &[u8] = thumb_asm!(
    "
        .word 0x20000400, main
        .thumb_func
    main:
        cpsid i
        ldr r0, =0xE000E100   @ NVIC_ISER
        ldr r1, =0x21020      @ EXTI0_1, ADC_COMP and LPTIM
        str r1, [r0]
        ldr r0, =0xE000ED10   @ SCR
        movs r1, #4           @ SLEEPDEEP
        str r1, [r0]
        ldr r0, =0x50000018   @ GPIOA_BSRR
        movs r1, #0x20        @ PA5
        wfi
        str r1, [r0]
        b .
        .ltorg
    "
);

pub(crate) struct Bench {
    pub mcu: Standalone,
    /// The peripheral under test.
    base: u32,
}

/// The cycle of the LSI's edge `k`, after it was started at cycle `start`.
pub(crate) fn lsi_edge(start: u64, k: u64) -> u64 {
    start + 1200 + (k * 8_000_000).div_ceil(32_768)
}

impl Bench {
    /// The PY32F030 as shipped, for a test of the peripheral at `base`.
    pub fn new(base: u32) -> Bench {
        Bench::with(Config::new(device()), base)
    }

    pub fn with(config: Config, base: u32) -> Bench {
        Bench::within(Sim::new(), config, base)
    }

    /// The same in `sim`, for a config with something of it.
    pub fn within(sim: Sim, config: Config, base: u32) -> Bench {
        let config = config.params(Param::Typical).skip_start_up();
        let mut mcu = Standalone::within(sim, config, |_, _, chip| chip).unwrap();
        let elf = thumb_asm!(
            "
                .word 0x20001000, main
                .thumb_func
            main:
                wfi
                b main
            "
        );
        mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
        Bench { mcu, base }
    }

    /// Set the bits `bits` of the register at `address`.
    #[track_caller]
    pub fn enable(mut self, address: u32, bits: u32) -> Bench {
        self.or(address, bits);
        self
    }

    #[track_caller]
    pub fn or(&mut self, address: u32, bits: u32) -> &mut Self {
        let old = self.mcu.read(address, Size::Word).unwrap();
        self.mcu.write(address, Size::Word, old | bits).unwrap();
        self
    }

    /// Let the chip run up to `cycle`.
    #[track_caller]
    pub fn at(&mut self, cycle: u64) -> &mut Self {
        assert!(!self.reset_at(cycle), "running at {cycle}");
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    /// Whether the chip is held in reset at `cycle`, running up to it.
    #[track_caller]
    pub fn reset_at(&mut self, cycle: u64) -> bool {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        self.mcu.chip.held_in_reset()
    }

    /// The chip is reset at `cycle`, and not before. The reset flags that this
    /// sets in RCC_CSR, of its bits 25 to 30, besides power-on's PWRRSTF.
    #[track_caller]
    pub fn resets_at(&mut self, cycle: u64) -> u32 {
        assert!(!self.reset_at(cycle - 1), "running at {}", cycle - 1);
        assert!(self.reset_at(cycle), "reset at {cycle}");
        let later = self.mcu.now() + Time::from_ms(10);
        assert_eq!(self.mcu.advance_to(later), Ok(Stop::Deadline));
        self.mcu.read(RCC_CSR, Size::Word).unwrap() & 0x7600_0000
    }

    /// Reset the chip as software does, and let it start again.
    #[track_caller]
    pub fn system_reset(&mut self) {
        self.mcu.reset(Reset::Software).unwrap();
        let later = self.mcu.now() + Time::from_ms(10);
        assert_eq!(self.mcu.advance_to(later), Ok(Stop::Deadline));
        let sftrstf = 1 << 28;
        assert_ne!(self.mcu.read(RCC_CSR, Size::Word).unwrap() & sftrstf, 0);
    }

    #[track_caller]
    pub fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.mcu.write(self.base + offset, Size::Word, value).unwrap();
        self
    }

    #[track_caller]
    pub fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(self.base + offset, Size::Word).unwrap()
    }

    /// The text of the fault that a write raises.
    #[track_caller]
    pub fn refused(&mut self, offset: u32, value: u32) -> String {
        self.mcu.write(self.base + offset, Size::Word, value).unwrap_err().to_string()
    }

    /// The text of the fault that a read raises.
    #[track_caller]
    pub fn unreadable(&mut self, offset: u32) -> String {
        self.mcu.read(self.base + offset, Size::Word).unwrap_err().to_string()
    }

    /// Have the RCC enable register at `address` hold `bits` alone, after the
    /// edge of `cycle`. Returns the text of the fault that this raises.
    #[track_caller]
    pub fn clocks(&mut self, address: u32, bits: u32, cycle: u64) -> Result<(), String> {
        self.at(cycle).mcu.write(address, Size::Word, bits).map_err(|fault| fault.to_string())
    }

    /// What each finding that a clock was stopped names.
    pub fn stopped(&self) -> Vec<&'static str> {
        let findings = self.mcu.sim.findings().iter();
        findings.filter(|f| f.kind == FindingKind::ClockStopped).map(|f| f.by).collect()
    }

    /// Whether interrupt `irq` is requested at the cycle the chip is at.
    pub fn requests(&self, irq: u32) -> bool {
        self.mcu.chip.io.interrupts(self.mcu.cycles()).low() >> irq & 1 != 0
    }
}
