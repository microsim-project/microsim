//! EXTI tests, on a whole STM32G071 whose core sleeps while the test reads and
//! writes registers at chosen cycles, as a debugger would, and drives a pin.
//!
//! What the G0's EXTI shares with the C0's is tested on the STM32C031.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, Electrical};
use microsim_core::{Component, ComponentFault, Fault};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::stm32g071::{PART, device};

const EXTI: u32 = 0x4002_1800;
/// RM0444 rev 6 section 5.4.13.
const RCC_IOPENR: u32 = 0x4002_1034;
const GPIOC: u32 = 0x5000_0800;

/// The interrupts of EXTI's configurable lines: PVD, EXTI0_1, EXTI2_3,
/// EXTI4_15 and ADC/COMP. RM0444 rev 6 table 61.
const IRQS: u64 = 1 << 1 | 1 << 5 | 1 << 6 | 1 << 7 | 1 << 12;

const RESERVED_PORT: &str = "an EXTI_EXTICRx value of no port of the chip";

/// EXTI refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(Fault::Component {
        component: Component { reference: "U1".into(), value: Some(PART.into()) },
        fault: ComponentFault::Peripheral {
            peripheral: "EXTI".into(),
            fault: PeripheralFault::Unmodelled { what },
        },
    })
}

struct Bench(Standalone);

/// A G071 sleeping in a WFI loop.
fn bench() -> Bench {
    let elf = thumb_asm!(
        "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
    );
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    Bench(mcu)
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.0.time_of_cycle(cycle);
        assert_eq!(self.0.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.0.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.0.write(EXTI + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.0.read(EXTI + offset, Size::Word).unwrap()
    }

    /// The interrupts of EXTI's lines that are requested at `cycle`.
    fn requested(&self, cycle: u64) -> u64 {
        self.0.chip.io.interrupts(cycle).low() & IRQS
    }
}

/// RM0444 rev 6 table 61: line 16 has vector 1, the PVD's, lines 0 and 1
/// vector 5, 2 and 3 vector 6, 4 to 15 vector 7, and 17 and 18 vector 12,
/// which the comparators share with the ADC.
///
/// Section 13.5.3: SWIER1 "triggers a rising edge event on the corresponding
/// line x, resulting in an interrupt, independently of EXTI_RTSR1 and
/// EXTI_FTSR1 settings". A pending bit requests the interrupt from the cycle
/// after it is set.
#[test]
fn every_configurable_line_requests_its_interrupt() {
    for line in 0..19 {
        let irq = match line {
            0 | 1 => 5,
            2 | 3 => 6,
            4..=15 => 7,
            16 => 1,
            _ => 12,
        };
        let mut b = bench();
        b.at(100).set(reg::IMR1, IMR_RESET | 1 << line).set(reg::SWIER1, 1 << line);
        assert_eq!(b.read(reg::RPR1), 1 << line);
        assert_eq!(b.requested(100), 0, "line {line}");
        assert_eq!(b.requested(101), 1 << irq, "line {line}");
        b.set(reg::RPR1, 1 << line);
        assert_eq!((b.read(reg::RPR1), b.requested(101)), (0, 0), "line {line}");
    }
}

/// RM0444 rev 6 section 13.3.1: "The pending register is only set for an
/// unmasked interrupt", and IMR1 resets with the configurable lines masked
/// (section 13.5.12).
#[test]
fn the_lines_past_the_pins_are_masked_after_reset() {
    let mut b = bench();
    b.at(100).set(reg::SWIER1, PVD_LINE | COMP_LINES);
    assert_eq!((b.read(reg::RPR1), b.requested(101)), (0, 0));
}

/// RM0444 rev 6 section 13.5.11: EXTI_EXTICR4 selects line 13's port, 0x02 for
/// port C. PC13 is the button of the NUCLEO-G071RB.
#[test]
fn an_edge_on_a_pin_requests_its_lines_interrupt() {
    let mut b = bench();
    let mcu = &mut b.0;
    mcu.write(RCC_IOPENR, Size::Word, 1 << 2).unwrap();
    let driver = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(driver, mcu.rails);
    let net = mcu.pad("PC13").unwrap();
    let button = mcu.nets_mut().driver_add(net, driver, Electrical::PLACEHOLDER);
    mcu.drive(button, Drive::High);
    let moder = mcu.read(GPIOC, Size::Word).unwrap();
    mcu.write(GPIOC, Size::Word, moder & !(0b11 << 26)).unwrap();
    let press = mcu.time_of_cycle(100);
    mcu.driver_schedule(button, Drive::Low, press);

    b.set(reg::EXTICR4, 0x02 << 8).set(reg::FTSR1, 1 << 13).set(reg::IMR1, IMR_RESET | 1 << 13);
    assert_eq!(b.at(100).read(reg::FPR1), 0);
    assert_eq!(b.at(101).read(reg::FPR1), 1 << 13);
    assert_eq!(b.at(102).requested(102), 1 << 7);
}

/// The PVD and the comparators have no model, so an edge of theirs would
/// never come.
///
/// RM0444 rev 6 table 65: line 16 is the PVD's output, and lines 17 and 18
/// those of COMP1 and COMP2.
#[test]
fn an_edge_of_the_pvd_or_a_comparator_is_refused() {
    let mut b = bench();
    for offset in [reg::RTSR1, reg::FTSR1] {
        b.set(offset, 1);
        let pvd = refused("an edge of the PVD's output, on EXTI line 16");
        assert_eq!(b.write(offset, 1 << 16), pvd);
        let comparator = refused("an edge of a comparator's output, on EXTI line 17 or 18");
        assert_eq!(b.write(offset, 1 << 17), comparator);
        assert_eq!(b.write(offset, 1 << 18), comparator);
        assert_eq!(b.read(offset), 1, "a refused write changes nothing");
    }
}

/// RM0444 rev 6 sections 13.5.1 to 13.5.5: bits 19 and 21 to 31 are reserved,
/// and bit 20 is "only available in STM32G0B1xx and STM32G0C1xx".
#[test]
fn the_reserved_configurable_lines_are_refused() {
    let mut b = bench();
    for (offset, what) in [
        (reg::RTSR1, "a reserved bit of EXTI_RTSR1"),
        (reg::FTSR1, "a reserved bit of EXTI_FTSR1"),
        (reg::SWIER1, "a reserved bit of EXTI_SWIER1"),
        (reg::RPR1, "a reserved bit of EXTI_RPR1"),
        (reg::FPR1, "a reserved bit of EXTI_FPR1"),
    ] {
        for bit in 19..32 {
            assert_eq!(b.write(offset, 1 << bit), refused(what), "bit {bit}");
        }
    }
}

/// RM0444 rev 6 section 13.5.12: IMR1 resets to 0xFFF8_0000, and "the IM24,
/// IM22 and IM20 bits are only available in STM32G0B1xx and STM32G0C1xx", so
/// they stay 1.
///
/// A revision B STM32G071 on a NUCLEO-G071RB takes a write of every bit of
/// IMR1, these three too (ENG-1147, 2026-12-22). The manual reserves them,
/// so a write that changes one is still refused.
#[test]
fn every_line_but_20_22_and_24_can_be_masked() {
    let mut b = bench();
    assert_eq!(b.read(reg::IMR1), 0xFFF8_0000);
    for line in 0..32 {
        let flipped = 0xFFF8_0000 ^ 1 << line;
        if [20, 22, 24].contains(&line) {
            assert_eq!(b.write(reg::IMR1, flipped), refused("a reserved bit of EXTI_IMR1"));
        } else {
            b.set(reg::IMR1, flipped);
            assert_eq!(b.read(reg::IMR1), flipped);
        }
    }
}

/// IMR2 resets to 0x3, and only bits 0 and 1, lines 32 and 33, can change.
/// The others "must be kept at reset value".
///
/// Sources disagree on the reset value. RM0444 rev 6 section 13.5.14 gives
/// "0x0x0000 001B", which sets bits 3 and 4, reserved on the STM32G071. ST's
/// SVD gives 0xFFFF_FFFF. A revision B STM32G071 on a NUCLEO-G071RB, halted
/// at its reset vector, reads 0x3, and takes only bits 0 and 1 (ENG-1147,
/// 2026-12-22). The hardware decides.
#[test]
fn lines_32_and_33_can_be_masked() {
    let mut b = bench();
    assert_eq!(b.read(reg::IMR2), 0x3);
    for bit in 0..32 {
        let flipped = 0x3 ^ 1 << bit;
        if bit < 2 {
            b.set(reg::IMR2, flipped);
            assert_eq!(b.read(reg::IMR2), flipped);
        } else {
            assert_eq!(b.write(reg::IMR2, flipped), refused("a reserved bit of EXTI_IMR2"));
        }
    }
    b.set(reg::IMR2, 0x3);
    b.0.write(EXTI + reg::IMR2, Size::Byte, 0x2).unwrap();
    b.0.write(EXTI + reg::IMR2 + 1, Size::Byte, 0).unwrap();
    assert_eq!(b.read(reg::IMR2), 0x2, "a byte leaves the others alone");
}

/// RM0444 rev 6 sections 13.5.13 and 13.5.15: EXTI_EMR1 has every line of the
/// STM32G071 but 20, 22 and 24, and EXTI_EMR2 lines 32 and 33, all masked after
/// reset. Of the direct lines (table 65), the model has the events of the RTC,
/// TAMP and the LPTIMs.
#[test]
fn events_can_be_unmasked_for_the_lines_whose_sources_send_them() {
    let mut b = bench();
    assert_eq!((b.read(reg::EMR1), b.read(reg::EMR2)), (0, 0));
    for line in 0..32 {
        let written = b.write(reg::EMR1, 1 << line);
        match line {
            20 | 22 | 24 => assert_eq!(written, refused("a reserved bit of EXTI_EMR1")),
            0..=19 | 21 | 29 | 30 => assert_eq!((written, b.read(reg::EMR1)), (Ok(()), 1 << line)),
            _ => assert_eq!(written, refused(NO_EVENTS)),
        }
        let what = if line < 2 { NO_EVENTS } else { "a reserved bit of EXTI_EMR2" };
        assert_eq!(b.write(reg::EMR2, 1 << line), refused(what));
    }
    assert_eq!(b.read(reg::EMR2), 0);
}

/// RM0444 rev 6 section 13.5.11: 0x04 is port E, which table 1 gives the
/// STM32G0B1 and G0C1 only, and values from 0x06 are reserved.
#[test]
fn a_port_the_g071_does_not_have_is_refused() {
    let mut b = bench();
    assert_eq!(b.write(reg::EXTICR1, 0x04), refused(RESERVED_PORT));
    assert_eq!(b.write(reg::EXTICR4, 0x06 << 24), refused(RESERVED_PORT));
    b.set(reg::EXTICR1, 0x0503_0201);
    assert_eq!(b.read(reg::EXTICR1), 0x0503_0201);
}

/// RM0444 rev 6 section 13.5: "All the registers can be accessed with word
/// (32-bit), half-word (16-bit) and byte (8-bit) access."
#[test]
fn the_registers_take_bytes_and_halfwords() {
    let mut b = bench();
    b.set(reg::IMR1, IMR_RESET | 0x0007_0001).set(reg::SWIER1, 0x0007_0001);
    b.0.write(EXTI + reg::RPR1 + 2, Size::Byte, 0b010).unwrap();
    assert_eq!(b.read(reg::RPR1), 0x0005_0001);
    b.0.write(EXTI + reg::RPR1 + 2, Size::Half, 0b100).unwrap();
    assert_eq!(b.read(reg::RPR1), 0x0001_0001);
}
