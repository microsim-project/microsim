//! EXTI tests, on a whole STM32F303RE whose core sleeps while the test reads
//! and writes registers at chosen cycles, as a debugger would, and drives
//! pins.
//!
//! PA0 and PC13 are inputs, each driven by a part outside the chip that starts
//! high. A pin that changes at the edge of cycle c sets its pending bit at
//! c + 1, which requests the interrupt from c + 2.

use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::{Component, ComponentFault, Fault};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::stm32f303::{Config, PART, Standalone, device};
use crate::testing::{WFE, WFI, boot0_low, patched};

const EXTI: u32 = 0x4001_0400;
const SYSCFG_EXTICR4: u32 = 0x4001_0014;
const RCC_AHBENR: u32 = 0x4002_1014;
const RCC_APB2ENR: u32 = 0x4002_1018;
/// RCC_AHBENR's reset value, SRAM and FLITF, with IOPAEN and IOPCEN. RM0316
/// rev 10 section 9.4.6.
const AHBENR: u32 = 0x14 | 1 << 17 | 1 << 19;

/// The vectors of lines 0 and 2, of lines 5 to 9, of lines 10 to 15 and of
/// the PVD's line 16. RM0316 rev 10 table 82.
const EXTI0: u32 = 6;
const EXTI2_TSC: u32 = 8;
const EXTI9_5: u32 = 23;
const EXTI15_10: u32 = 40;
const PVD: u32 = 1;

/// The fault `fault` in U1, the STM32F303RE under test.
fn in_u1(fault: ComponentFault) -> Fault {
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    Fault::Component { component, fault }
}

/// `peripheral` refusing something it does not model.
fn refused_by<T>(peripheral: &str, what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: peripheral.into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

/// EXTI refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    refused_by("EXTI", what)
}

struct Bench {
    mcu: Standalone,
    pa0: DriverId,
    pc13: DriverId,
}

/// A WFI loop.
const SLEEPER: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
);

/// An F303 sleeping in a WFI loop, with GPIOA, GPIOC and SYSCFG clocked, and
/// PA0 and PC13 inputs, as they reset, driven high from outside.
fn bench() -> Bench {
    bench_running(SLEEPER)
}

/// The chip of [`bench`] running `elf`.
fn bench_running(elf: &[u8]) -> Bench {
    let mut mcu = boot0_low(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu.write(RCC_AHBENR, Size::Word, AHBENR).unwrap();
    mcu.write(RCC_APB2ENR, Size::Word, 1).unwrap(); // SYSCFGEN
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = |mcu: &mut Standalone, pin: &str| {
        let net = mcu.pad(pin).unwrap();
        let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
        mcu.drive(driver, Drive::High);
        driver
    };
    let (pa0, pc13) = (driver(&mut mcu, "PA0"), driver(&mut mcu, "PC13"));
    // SYSCFG_EXTICR4: line 13 on port C.
    mcu.write(SYSCFG_EXTICR4, Size::Word, 0b010 << 4).unwrap();
    Bench { mcu, pa0, pc13 }
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(EXTI + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(EXTI + offset, Size::Word).unwrap()
    }

    /// Unmask `lines` of the first set, as well as the internal ones.
    fn unmask(&mut self, lines: u32) -> &mut Self {
        self.set(reg::IMR1, IMR1_RESET | lines)
    }

    /// Drive a pin from outside at the edge of `cycle`.
    fn drive(&mut self, driver: DriverId, drive: Drive, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        self.mcu.driver_schedule(driver, drive, time);
        self
    }

    /// Whether interrupt `irq` is requested at `cycle`.
    fn requests(&self, irq: u32, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle).low() >> irq & 1 != 0
    }
}

/// RM0316 rev 10 sections 14.3.1 to 14.3.12: IMR1 resets to 0x1F80_0000, and
/// the registers but IMR2 to 0. Section 14.3.7 gives IMR2 0xFFFF_FFFC, but a
/// revision Y STM32F303RET6 on a NUCLEO-F303RE reads 0x0000_000C: the internal
/// lines 34 and 35 unmasked, and the reserved bits 0.
#[test]
fn the_registers_reset_with_the_internal_lines_unmasked() {
    let mut b = bench();
    assert_eq!(b.read(reg::IMR1), 0x1F80_0000);
    assert_eq!(b.read(reg::IMR2), 0x0000_000C);
    for offset in [0x04, 0x08, 0x0C, 0x10, 0x14, 0x24, 0x28, 0x2C, 0x30, 0x34] {
        assert_eq!(b.read(offset), 0, "at {offset:#04X}");
    }
}

/// RM0316 rev 10 sections 14.3.7 and 14.3.13: EXTI_IMR2 is at 0x20, past a
/// gap after EXTI_PR1 at 0x14. ST's SVD, version 1.8, has it at 0x18. A
/// revision Y STM32F303RET6 on a NUCLEO-F303RE keeps the four bits written at
/// 0x20, and reads 0x18 as 0.
#[test]
fn the_second_set_of_registers_starts_at_0x20() {
    let mut b = bench();
    b.set(reg::IMR2, 0xF);
    assert_eq!(b.read(reg::IMR2), 0xF);
    let fault = PeripheralFault::NoModel { register: None, offset: 0x18 };
    let fault = ComponentFault::Peripheral { peripheral: "EXTI".into(), fault };
    assert_eq!(b.mcu.read(EXTI + 0x18, Size::Word), Err(in_u1(fault)));
}

/// RM0316 rev 10 section 14.3: "The peripheral registers have to be accessed
/// by words (32-bit)."
#[test]
fn an_access_narrower_than_a_word_is_refused() {
    let mut b = bench();
    let what = "an access to EXTI narrower than a word";
    assert_eq!(b.mcu.read(EXTI + reg::IMR1, Size::Half), refused(what));
    assert_eq!(b.mcu.write(EXTI + reg::PR1, Size::Byte, 1), refused(what));
}

/// RM0316 rev 10 sections 14.3.4 and 14.3.6: a falling edge that FTSR1
/// selects sets PR1's bit of the line, and table 82 has lines 10 to 15 request
/// EXTI15_10. PC13 is the button of the NUCLEO-F303RE.
#[test]
fn a_falling_edge_on_pc13_sets_its_pending_bit_and_requests_exti15_10() {
    let mut b = bench();
    let pc13 = b.pc13;
    b.unmask(1 << 13).set(reg::FTSR1, 1 << 13).drive(pc13, Drive::Low, 100);
    assert_eq!(b.at(100).read(reg::PR1), 0);
    assert_eq!(b.at(101).read(reg::PR1), 1 << 13);
    assert!(!b.requests(EXTI15_10, 101));
    assert!(b.requests(EXTI15_10, 102));
}

/// RM0316 rev 10 section 14.3.3: a rising edge that RTSR1 does not select
/// sets nothing.
#[test]
fn an_edge_that_is_not_selected_sets_nothing() {
    let mut b = bench();
    let pa0 = b.pa0;
    b.unmask(1).set(reg::FTSR1, 1);
    b.drive(pa0, Drive::Low, 100).drive(pa0, Drive::High, 200);
    assert_eq!(b.at(150).read(reg::PR1), 1);
    b.set(reg::PR1, 1);
    assert_eq!(b.at(250).read(reg::PR1), 0, "the rising edge is not selected");
}

/// RM0316 rev 10 figure 50 has the interrupt mask register before the pending
/// request register, and section 14.3.5 has a software trigger set the
/// pending bit only "If the interrupt is enabled on this line in the
/// EXTI_IMR".
#[test]
fn an_edge_on_a_masked_line_sets_no_pending_bit() {
    let mut b = bench();
    let pa0 = b.pa0;
    b.set(reg::FTSR1, 1).drive(pa0, Drive::Low, 100);
    assert_eq!(b.at(150).read(reg::PR1), 0);
    assert!(!b.requests(EXTI0, 150));
}

/// RM0316 rev 10 section 14.3.6: the pending bit "is cleared by writing a ‘1’
/// to the bit", and writing 0 leaves it.
#[test]
fn writing_1_to_a_pending_bit_clears_it() {
    let mut b = bench();
    let pa0 = b.pa0;
    b.unmask(1).set(reg::FTSR1, 1).drive(pa0, Drive::Low, 100).at(150);
    b.set(reg::PR1, 0);
    assert_eq!(b.read(reg::PR1), 1);
    b.set(reg::PR1, 1);
    assert_eq!(b.read(reg::PR1), 0);
    assert!(!b.requests(EXTI0, 151));
}

/// RM0316 rev 10 section 14.3.5: writing 1 to a bit of SWIER1 at 0 sets the
/// pending bit of an unmasked line, and "This bit is cleared by clearing the
/// corresponding bit in the EXTI_PR register". Lines 0 to 4 each have a
/// vector of their own, and lines 5 to 9 share EXTI9_5 (table 82).
#[test]
fn a_software_trigger_sets_the_pending_bit_until_it_is_cleared() {
    let mut b = bench();
    b.unmask(1 << 2 | 1 << 7).at(100).set(reg::SWIER1, 1 << 2 | 1 << 7);
    assert_eq!(b.read(reg::SWIER1), 1 << 2 | 1 << 7);
    assert_eq!(b.read(reg::PR1), 1 << 2 | 1 << 7);
    assert!(b.requests(EXTI2_TSC, 101) && b.requests(EXTI9_5, 101));
    assert!(!b.requests(EXTI0, 101));
    b.set(reg::PR1, 1 << 2);
    assert_eq!(b.read(reg::SWIER1), 1 << 7);
    assert_eq!(b.read(reg::PR1), 1 << 7);
}

/// RM0316 rev 10 section 14.3.5 has a software trigger set the pending bit
/// "If the interrupt is enabled on this line in the EXTI_IMR". A revision Y
/// STM32F303RET6 on a NUCLEO-F303RE sets the bit of SWIER1 of a masked line,
/// but not its pending bit, unmasking the line later sets none, and writing 1
/// to PR1 clears the bit of SWIER1.
#[test]
fn a_software_trigger_of_a_masked_line_sets_no_pending_bit() {
    let mut b = bench();
    b.at(100).set(reg::SWIER1, 1);
    assert_eq!((b.read(reg::SWIER1), b.read(reg::PR1)), (1, 0));
    b.unmask(1).set(reg::SWIER1, 1);
    assert_eq!((b.read(reg::SWIER1), b.read(reg::PR1)), (1, 0));
    assert!(!b.requests(EXTI0, 102));
    b.set(reg::PR1, 1);
    assert_eq!((b.read(reg::SWIER1), b.read(reg::PR1)), (0, 0));
}

/// RM0316 rev 10 section 14.2.6: line 16 is the PVD's output, whose vector
/// table 82 gives EXTI. Software can trigger it, though the PVD has no model.
#[test]
fn a_software_trigger_of_line_16_requests_the_pvd_interrupt() {
    let mut b = bench();
    b.unmask(1 << 16).at(100).set(reg::SWIER1, 1 << 16);
    assert!(b.requests(PVD, 101));
}

/// RM0316 rev 10 section 27.5 and table 82: lines 17, 19 and 20 are the
/// RTC's, whose vectors RTC_Alarm, TAMP_STAMP and RTC_WKUP are reached through
/// EXTI. Software can trigger them, as section 14.2.5 has it for every line.
#[test]
fn a_software_trigger_of_an_rtc_line_requests_its_vector() {
    let mut b = bench();
    b.unmask(0b1101 << 17).at(100).set(reg::SWIER1, 1 << 17);
    assert!(b.requests(41, 101));
    b.set(reg::SWIER1, 1 << 19);
    assert!(b.requests(2, 102));
    b.set(reg::SWIER1, 1 << 20);
    assert!(b.requests(3, 103));
}

/// RM0316 rev 10 section 14.2.6 and table 82: line 18 is USB's, whose vector
/// is USB's, and the comparators' lines are in COMP1_2_3, COMP4_5_6 and
/// COMP7, vectors 64 to 66, past the 64 lines from the PVD's, 1, that EXTI
/// requests.
#[test]
fn a_software_trigger_of_a_line_whose_vector_is_not_modelled_is_refused() {
    let mut b = bench();
    b.set(reg::IMR1, u32::MAX).set(reg::IMR2, 0xF);
    let foreign = "a software trigger of EXTI line 18, whose vector USB has";
    let comp = "a software trigger of a comparator's EXTI line, past EXTI's 64 vectors";
    assert_eq!(b.write(reg::SWIER1, 1 << 18), refused(foreign));
    assert_eq!(b.write(reg::SWIER1, 1 << 22), refused(comp));
    assert_eq!(b.write(reg::SWIER1, 1 << 29), refused(comp));
    assert_eq!(b.write(reg::SWIER2, 0b10), refused(comp));
    assert_eq!(b.read(reg::PR1) | b.read(reg::PR2), 0);
}

/// RM0316 rev 10 section 14.2.6: lines 16, 18, 21, 22 and 29 to 33 are the
/// PVD's, USB's and the comparators', none of which has a model.
#[test]
fn an_edge_of_a_source_without_a_model_is_refused() {
    let mut b = bench();
    let pvd = "an edge of the PVD's output, on EXTI line 16";
    let foreign = "an edge of USB's wake-up, on EXTI line 18";
    let comp = "an edge of a comparator's output, on EXTI lines 21, 22 and 29 to 33";
    assert_eq!(b.write(reg::RTSR1, 1 << 16), refused(pvd));
    assert_eq!(b.write(reg::FTSR1, 1 << 18), refused(foreign));
    assert_eq!(b.write(reg::RTSR1, 1 << 31), refused(comp));
    assert_eq!(b.write(reg::FTSR2, 1), refused(comp));
}

/// RM0316 rev 10 sections 14.3.3 and 14.3.7: bits 23 to 28 of RTSR1 and bits
/// 4 to 31 of IMR2 are reserved, "must be kept at reset value", which is 0 for
/// IMR2's on a revision Y STM32F303RET6 on a NUCLEO-F303RE.
#[test]
fn a_reserved_bit_is_refused() {
    let mut b = bench();
    assert_eq!(b.write(reg::RTSR1, 1 << 23), refused("a reserved bit of EXTI_RTSRx"));
    assert_eq!(b.write(reg::PR2, 1 << 2), refused("a reserved bit of EXTI_PRx"));
    assert_eq!(b.write(reg::IMR2, 0xFFFF_FFFC), refused("a reserved bit of EXTI_IMR2"));
}

/// RM0316 rev 10 sections 14.3.2 and 14.3.8: EMR1 has every line of the first
/// set, and EMR2 lines 32 to 35, all masked after reset.
#[test]
fn events_can_be_unmasked_for_every_line() {
    let mut b = bench();
    assert_eq!((b.read(reg::EMR1), b.read(reg::EMR2)), (0, 0));
    b.set(reg::EMR1, u32::MAX).set(reg::EMR2, 0xF);
    assert_eq!((b.read(reg::EMR1), b.read(reg::EMR2)), (u32::MAX, 0xF));
    assert_eq!(b.write(reg::EMR2, 0x10), refused("a reserved bit of EXTI_EMRx"));
}

/// An edge or a software trigger on a line that only EXTI_EMR1 unmasks ends WFE
/// and sets no pending bit. A masked line does not end it.
///
/// RM0316 rev 10 section 14.2.5: "When the selected edge occurs on the event
/// line, an event pulse is generated. The pending bit corresponding to the
/// event line is not set." It has software generate an "interrupt/event
/// request" too.
#[test]
fn an_event_ends_wfe_and_leaves_no_pending_bit() {
    // WFE in place of WFI, and then B to itself.
    let program = patched(SLEEPER, &[(WFI, WFE), (0xE7FD, 0xE7FE)]);
    for (unmasked, software) in [(true, false), (true, true), (false, false), (false, true)] {
        let mut b = bench_running(&program);
        let pc13 = b.pc13;
        b.set(reg::FTSR1, 1 << 13).set(reg::EMR1, u32::from(unmasked) << 13);
        b.at(1000);
        assert!(b.mcu.cpu.sleeping());
        if software {
            b.set(reg::SWIER1, 1 << 13);
        } else {
            b.drive(pc13, Drive::Low, 1000);
        }
        let time = b.mcu.time_of_cycle(1100);
        assert_eq!(b.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(b.mcu.cpu.sleeping(), !unmasked, "software: {software}");
        assert_eq!(b.read(reg::PR1), 0);
    }
}

/// The line of a pin is that which SYSCFG_EXTICRx selects (RM0316 rev 10
/// section 12.1.6), and SYSCFG may not move a line that EXTI watches.
#[test]
fn a_line_sees_the_port_that_syscfg_selects_and_keeps_it_while_watched() {
    let mut b = bench();
    let pc13 = b.pc13;
    b.unmask(1 << 13).set(reg::FTSR1, 1 << 13);
    assert_eq!(
        b.mcu.write(SYSCFG_EXTICR4, Size::Word, 0),
        refused_by(
            "SYSCFG",
            "moving an unmasked EXTI line with an edge selected to another port (SYSCFG_EXTICRx)"
        )
    );
    b.drive(pc13, Drive::Low, 100);
    assert_eq!(b.at(150).read(reg::PR1), 1 << 13);
    b.set(reg::FTSR1, 0);
    b.mcu.write(SYSCFG_EXTICR4, Size::Word, 0).unwrap();
}

/// A program that waits for the button on PC13 and takes EXTI15_10 when it
/// is pressed: RM0316 rev 10 chapter 14 and section 12.1.6.
#[test]
fn a_program_takes_exti15_10_when_pc13_falls() {
    let mut b = bench_running(thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20001000, main
            .org 4 * (16 + 40)
            .word handler
            .thumb_func
        main:
            ldr r0, =0x40010400
            ldr r1, =0x1F802000
            str r1, [r0]
            mov r1, #0x2000
            str r1, [r0, #0x0C]
            ldr r0, =0xE000E104
            mov r1, #0x100
            str r1, [r0]
        wait:
            wfi
            b wait
            .thumb_func
        handler:
            ldr r0, =0x40010414
            mov r1, #0x2000
            str r1, [r0]
            add r5, r5, #1
            bx lr
        "
    ));
    let pc13 = b.pc13;
    b.drive(pc13, Drive::Low, 1000);
    let mut run_to = |cycle| {
        let time = b.mcu.time_of_cycle(cycle);
        assert_eq!(b.mcu.advance_to(time), Ok(Stop::Deadline));
        b.mcu.cpu.r[5]
    };
    assert_eq!(run_to(500), 0);
    assert_eq!(run_to(2000), 1);
    assert_eq!(b.read(reg::PR1), 0);
}
