//! Tests of SYSCFG on the STM32F303xE, on its own: RM0316 rev 10 chapter 12.

use microsim_arm::fp_flags::{DZC, IDC, IOC, IXC, OFC, UFC};
use microsim_arm::mcu::Builder;
use microsim_arm::v7m::Config;
use microsim_core::sim::{Clock, Sim};

use super::*;
use crate::stm32f303::device;

/// SYSCFG refusing something it does not model.
fn refusal<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

const EXTICR2: u32 = EXTICR1 + 4;

struct Bench {
    sim: Sim,
    syscfg: Syscfg,
    clock: Clock,
    shared: Shared,
}

/// SYSCFG of the STM32F303xE, with its clock on.
fn bench() -> Bench {
    let device = device();
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let mut builder = Builder::new("TEST", Config::cortex_m4f(), device.reset_hz);
    let mut chip = sim.component_build("U1", None).on(rails);
    let oscillators = (crate::hsi::TEST, crate::lsi::TEST);
    let mut cx = Context::new(&mut chip, &mut builder, device.family, &device.gates, oscillators);
    // The chip numbers a model's interrupts from the first of its lines.
    let mut description = device.peripheral("SYSCFG").unwrap().clone();
    description.interrupts = vec![0];
    let mut syscfg = Syscfg::new(&description, device, &mut cx);
    syscfg.gate = Gate::ALWAYS_ON;
    let shared = cx.shared;
    Bench { sim, syscfg, clock: Clock::new(device.reset_hz), shared }
}

impl Bench {
    fn read_sized(&mut self, offset: u32, size: Size) -> Result<u32, PeripheralFault> {
        let mut effects = vec![];
        let mut cx =
            BusCx::new(1, self.sim.nets(), &self.clock, &mut effects).with_shared(&mut self.shared);
        self.syscfg.read(self.syscfg.base + offset, size, &mut cx)
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.read_sized(offset, Size::Word).unwrap()
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        let mut effects = vec![];
        let mut cx =
            BusCx::new(1, self.sim.nets(), &self.clock, &mut effects).with_shared(&mut self.shared);
        self.syscfg.write(self.syscfg.base + offset, Size::Word, value, &mut cx)
    }

    fn reset(&mut self, cause: Reset) {
        let mut effects = vec![];
        let mut cx =
            BusCx::new(1, self.sim.nets(), &self.clock, &mut effects).with_shared(&mut self.shared);
        self.syscfg.reset(cause, &mut cx).unwrap();
    }

    /// Have the core tell SYSCFG that FPSCR's flags are `flags`.
    fn tell(&mut self, flags: u32) {
        let mut effects = vec![];
        let mut cx =
            BusCx::new(1, self.sim.nets(), &self.clock, &mut effects).with_shared(&mut self.shared);
        let signal = Signal { number: fp_flags::FP_FLAGS, data: [flags, 0] };
        self.syscfg.signal(signal, &mut cx).unwrap();
    }

    /// Whether SYSCFG requests the FPU interrupt, its only one, which the
    /// chip places at IRQ 81 (RM0316 rev 10 table 82).
    fn requests(&self) -> bool {
        match self.syscfg.interrupts(1) {
            0 => false,
            1 => true,
            lines => panic!("SYSCFG requests {lines:#x}"),
        }
    }

    fn reset_alone(&mut self) -> Result<(), PeripheralFault> {
        let mut effects = vec![];
        let mut cx =
            BusCx::new(1, self.sim.nets(), &self.clock, &mut effects).with_shared(&mut self.shared);
        self.syscfg.reset_alone(&mut cx)
    }
}

/// RM0316 rev 10 section 12.1.1: SYSCFG_CFGR1 resets to 0x7C00_000X, with
/// MEM_MODE the boot mode, here the main flash. Sections 12.1.2 to 12.1.9:
/// the others reset to 0.
#[test]
fn the_registers_start_with_their_reset_values() {
    let mut b = bench();
    assert_eq!(b.read(CFGR1), 0x7C00_0000);
    for offset in [RCR, EXTICR1, EXTICR2, EXTICR1 + 8, EXTICR4, CFGR2, CFGR4] {
        assert_eq!(b.read(offset), 0, "{offset:#x}");
    }
}

/// SYSCFG takes word accesses, as the manual says nothing of others.
#[test]
fn an_access_narrower_than_a_word_is_refused() {
    let mut b = bench();
    let what = "an access to SYSCFG narrower than a word";
    assert_eq!(b.read_sized(CFGR1, Size::Byte), refusal(what));
    assert_eq!(b.read_sized(EXTICR1, Size::Half), refusal(what));
}

/// RM0316 rev 10 sections 12.1.3 to 12.1.6: four bits a line select its port,
/// x000 port A to x110 port G, and x111 port H for lines 0 to 2 only. EXTI
/// reads them.
#[test]
fn exticr_selects_the_port_of_each_line() {
    let mut b = bench();
    b.write(EXTICR1, 0x0721).unwrap();
    assert_eq!(b.read(EXTICR1), 0x0721);
    assert_eq!(b.shared.exticr, [0x0721, 0, 0, 0]);
    let ports: Vec<_> = (0..4).map(|line| port(port_value(&b.shared.exticr, line), line)).collect();
    assert_eq!(ports, [Some('B'), Some('C'), Some('H'), Some('A')]);
    assert_eq!(port(0b1010, 13), Some('C'), "bit 3 is x");
    let reserved = refusal("a reserved value of SYSCFG_EXTICRx");
    assert_eq!(b.write(EXTICR1, 0x7000), reserved, "PH3");
    assert_eq!(b.write(EXTICR2, 0x0007), reserved, "PH4");
    assert_eq!(b.write(EXTICR1, 1 << 16), refusal("setting a reserved bit of SYSCFG_EXTICRx"));
    assert_eq!(b.read(EXTICR1), 0x0721, "a refused write changes nothing");
}

/// A line that EXTI watches may not move, as neither RM0316 nor ES0261 says
/// whether the move is an edge.
#[test]
fn a_line_that_exti_watches_may_not_move() {
    let mut b = bench();
    b.write(EXTICR4, 0x0020).unwrap(); // PC13
    b.shared.exti_watched = 1 << 13;
    let what =
        "moving an unmasked EXTI line with an edge selected to another port (SYSCFG_EXTICRx)";
    assert_eq!(b.write(EXTICR4, 0x0000), refusal(what));
    assert_eq!(b.write(EXTICR4, 0x1120), Ok(()), "lines 12, 14 and 15 move");
    assert_eq!(b.reset_alone(), refusal(what), "SYSCFGRST would move it too");
}

/// RM0316 rev 10 section 12.1.2: SYSCFG_RCR's bits "can be cleared only by
/// system reset". ES0261 rev 5 section 2.1.4: only a power-on reset clears
/// them.
#[test]
fn rcr_is_set_only_and_kept_through_a_system_reset() {
    let mut b = bench();
    b.write(RCR, 0x8001).unwrap();
    b.write(RCR, 0x0002).unwrap();
    assert_eq!(b.read(RCR), 0x8003);
    b.reset(Reset::External);
    assert_eq!(b.read(RCR), 0x8003);
    b.reset_alone().unwrap();
    assert_eq!(b.read(RCR), 0x8003);
    b.reset(Reset::PowerOn);
    assert_eq!(b.read(RCR), 0);
    assert_eq!(b.write(RCR, 1 << 16), refusal("setting a reserved bit of SYSCFG_RCR"));
}

/// RM0316 rev 10 section 12.1.7: the locks are "set by software and cleared
/// by a system reset", and SRAM_PEF is cleared by writing 1.
#[test]
fn the_locks_of_cfgr2_are_set_only() {
    let mut b = bench();
    b.write(CFGR2, LOCKUP_LOCK | BYP_ADDR_PAR).unwrap();
    b.write(CFGR2, SRAM_PARITY_LOCK | SRAM_PEF).unwrap();
    assert_eq!(b.read(CFGR2), 0x13);
    b.reset(Reset::Software);
    assert_eq!(b.read(CFGR2), 0);
    let what = "locking the PVD, which has no model (SYSCFG_CFGR2 PVD_LOCK)";
    assert_eq!(b.write(CFGR2, PVD_LOCK), refusal(what));
    assert_eq!(b.write(CFGR2, 1 << 3), refusal("setting a reserved bit of SYSCFG_CFGR2"));
}

/// RM0316 rev 10 section 12.1.1: FPU_IE and the Fm+ bits are read/write.
/// I2C2_FMP, bit 21, is the STM32F303xB/C's only.
#[test]
fn cfgr1_keeps_fpu_ie_and_the_fm_plus_bits() {
    let mut b = bench();
    let value = 0xFC00_0000 | 0b1_0001_1111 << 16;
    b.write(CFGR1, value).unwrap();
    assert_eq!(b.read(CFGR1), value);
    b.reset(Reset::External);
    assert_eq!(b.read(CFGR1), 0x7C00_0000);
    let reserved = refusal("setting a reserved bit of SYSCFG_CFGR1");
    assert_eq!(b.write(CFGR1, 1 << 21), reserved, "I2C2_FMP");
    assert_eq!(b.write(CFGR1, 1 << 25), reserved);
}

/// RM0316 rev 10 section 12.1.1: MEM_MODE, the remaps and ENCODER_MODE, and
/// section 12.1.9: SYSCFG_CFGR4's remaps of the ADCs' triggers.
#[test]
fn what_needs_other_models_is_refused() {
    let mut b = bench();
    let what = "the system memory at address 0 (SYSCFG_CFGR1 MEM_MODE)";
    assert_eq!(b.write(CFGR1, 0x7C00_0001), refusal(what));
    let what = "a bank of the FMC at address 0 (SYSCFG_CFGR1 MEM_MODE)";
    assert_eq!(b.write(CFGR1, 0x7C00_0004), refusal(what));
    let remap = refusal("a remap of SYSCFG_CFGR1, whose peripherals have no model");
    assert_eq!(b.write(CFGR1, 0x7C00_0020), remap, "USB_IT_RMP");
    assert_eq!(b.write(CFGR1, 0x7C00_0800), remap, "TIM16_DMA_RMP");
    let what = "TIM15's inputs from another timer (SYSCFG_CFGR1 ENCODER_MODE)";
    assert_eq!(b.write(CFGR1, 0x7C40_0000), refusal(what));
    assert_eq!(b.write(CFGR4, 1), refusal("an ADC trigger remap (SYSCFG_CFGR4)"));
    assert_eq!(b.read(CFGR1), 0x7C00_0000);
}

/// RM0316 rev 10 table 74: SYSCFG_CFGR2 at 0x18 is followed by COMP's
/// registers, which are not SYSCFG's.
#[test]
fn an_offset_without_a_register_of_syscfg_names_none() {
    let mut b = bench();
    let fault = b.read_sized(0x1C, Size::Word);
    assert!(matches!(fault, Err(PeripheralFault::NoModel { offset: 0x1C, .. })), "{fault:?}");
}

/// RM0316 rev 10 section 12.1.1: FPU_IE[5] enables the inexact interrupt,
/// FPU_IE[4] the input denormal one ("Input normal"), and FPU_IE[3] to
/// FPU_IE[0] the overflow, underflow, divide-by-zero and invalid operation
/// ones. Each requests IRQ 81 (table 82) while its flag in FPSCR is set.
#[test]
fn fpu_ie_enables_each_of_fpscr_s_flags_onto_the_fpu_interrupt() {
    let mut b = bench();
    let flags = [IOC, DZC, UFC, OFC, IDC, IXC];
    for (bit, flag) in flags.into_iter().enumerate() {
        b.write(CFGR1, 1 << (26 + bit)).unwrap();
        b.tell(fp_flags::FLAGS & !flag);
        assert!(!b.requests(), "FPU_IE[{bit}] with the other flags");
        b.tell(flag);
        assert!(b.requests(), "FPU_IE[{bit}]");
    }
    b.write(CFGR1, 0).unwrap();
    b.tell(fp_flags::FLAGS);
    assert!(!b.requests(), "FPU_IE clear");
}

/// The FPU interrupt is a level: it lasts as long as the flag. A revision Y
/// STM32F303RET6 pends it again after its handler returns while the flag
/// stays set.
#[test]
fn the_fpu_interrupt_lasts_while_its_flag_is_set() {
    let mut b = bench();
    b.tell(DZC);
    assert!(b.requests());
    b.tell(DZC | OFC);
    assert!(b.requests());
    b.tell(0);
    assert!(!b.requests());
}

/// RM0316 rev 10 section 12.1.1: FPU_IE resets to 0x1F, all but the inexact
/// interrupt.
#[test]
fn an_inexact_result_requests_nothing_after_reset() {
    let mut b = bench();
    b.tell(IXC);
    assert!(!b.requests());
    b.tell(IXC | UFC);
    assert!(b.requests());
}

/// A reset clears FPSCR's flags, as the core's are, and SYSCFGRST leaves
/// them, as they are the core's.
#[test]
fn a_reset_clears_the_flags_and_syscfgrst_keeps_them() {
    let mut b = bench();
    b.tell(DZC);
    b.reset_alone().unwrap();
    assert!(b.requests(), "SYSCFGRST");
    b.reset(Reset::External);
    assert!(!b.requests(), "a system reset");
}
