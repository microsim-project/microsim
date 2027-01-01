//! EXTI tests against the PY32F030 Reference Manual V1.6 ("RM"), on a whole
//! PY32F030 whose core sleeps while the test reads and writes registers at
//! chosen cycles, as a debugger would, and drives pins.
//!
//! PA0, PB0, PF0 and PA12 are inputs, driven low from outside at first. A pin
//! that changes at the edge of cycle c sets its pending bit at c + 1, which
//! requests the interrupt from c + 2.

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::py32f030::{Config, Standalone, device};

const EXTI: u32 = 0x4002_1800;

struct Bench {
    mcu: Standalone,
    drivers: [DriverId; 4],
}

const PA0: usize = 0;
const PB0: usize = 1;
const PF0: usize = 2;
const PA12: usize = 3;

/// A chip sleeping in a WFI loop.
fn sleeping(device: &'static Description) -> Standalone {
    let mut mcu = Standalone::new(Config::new(device).skip_start_up()).unwrap();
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
    mcu
}

/// A PY32F030 with the ports clocked.
fn bench() -> Bench {
    let mut mcu = sleeping(device());
    for (addr, value) in [
        (0x4002_1034, 0x23),        // RCC_IOPENR: GPIOA, GPIOB and GPIOF
        (0x5000_0000, 0xE8FF_FFFC), // GPIOA_MODER: PA0 and PA12 inputs
        (0x5000_0400, 0xFFFF_FFFC), // GPIOB_MODER: PB0 an input
        (0x5000_1400, 0xFFFF_FCFC), // GPIOF_MODER: PF0 an input
    ] {
        mcu.write(addr, Size::Word, value).unwrap();
    }
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let drivers = ["PA0", "PB0", "PF0", "PA12"].map(|pin| {
        let net = mcu.pad(pin).unwrap();
        let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
        mcu.drive(driver, Drive::Low);
        driver
    });
    Bench { mcu, drivers }
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.mcu.write(EXTI + offset, Size::Word, value).unwrap();
        self
    }

    /// The text of the fault that a write raises.
    #[track_caller]
    fn refused(&mut self, offset: u32, value: u32) -> String {
        self.mcu.write(EXTI + offset, Size::Word, value).unwrap_err().to_string()
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(EXTI + offset, Size::Word).unwrap()
    }

    /// Unmask `lines`, with the edges that `rtsr` and `ftsr` select.
    fn lines(&mut self, lines: u32, rtsr: u32, ftsr: u32) -> &mut Self {
        self.set(reg::RTSR, rtsr).set(reg::FTSR, ftsr).set(reg::IMR, IMR_RESET | lines)
    }

    /// Drive a pin from outside at the edge of `cycle`.
    fn drive(&mut self, pin: usize, drive: Drive, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        self.mcu.driver_schedule(self.drivers[pin], drive, time);
        self
    }

    /// The interrupts of EXTI that are requested at `cycle`.
    fn requested(&self, cycle: u64) -> Vec<u32> {
        let requests = self.mcu.chip.io.interrupts(cycle).low();
        [1, 5, 6, 7, 12].into_iter().filter(|irq| requests >> irq & 1 != 0).collect()
    }
}

/// RM sections 12.3.1, 12.3.2 and 12.3.4: the edges that EXTI_RTSR and
/// EXTI_FTSR select set the line's bit in EXTI_PR, and "both edges will
/// generate a trigger condition" if both are.
#[test]
fn the_selected_edges_set_the_pending_bit() {
    for (rtsr, ftsr, after_rise, after_fall) in [(1, 0, 1, 0), (0, 1, 0, 1), (1, 1, 1, 1)] {
        let mut b = bench();
        b.lines(1, rtsr, ftsr).drive(PA0, Drive::High, 100).drive(PA0, Drive::Low, 200);
        assert_eq!(b.at(100).read(reg::PR), 0);
        assert_eq!(b.at(101).read(reg::PR), after_rise);
        b.set(reg::PR, 1);
        assert_eq!(b.at(200).read(reg::PR), 0);
        assert_eq!(b.at(201).read(reg::PR), after_fall);
    }
}

/// A pin that changes right after an access at the same edge has changed after
/// it, and its edge counts like any other, once.
#[test]
fn an_edge_at_the_instant_of_an_access_is_not_lost() {
    let mut b = bench();
    b.lines(1, 1, 0).at(100).set(reg::PR, 1);
    let driver = b.drivers[PA0];
    b.mcu.drive(driver, Drive::High);
    assert_eq!(b.read(reg::PR), 0);
    assert_eq!(b.at(101).read(reg::PR), 1);
    b.set(reg::PR, 1);
    assert_eq!(b.at(110).read(reg::PR), 0);
}

/// RM section 12.2.4: "The pending register is only set when the CPU Interrupt
/// Mask Register (EXTI_IMR) is configured as unmasked."
#[test]
fn a_masked_line_sets_no_pending_bit() {
    let mut b = bench();
    b.lines(0, 1, 0).drive(PA0, Drive::High, 100);
    b.at(110).set(reg::SWIER, 1);
    assert_eq!(b.at(120).read(reg::PR), 0);
}

/// RM section 12.2.4: "The event generated to the CPU after the event is
/// enabled", while EXTI_PR "is only set when the CPU Interrupt Mask Register
/// (EXTI_IMR) is configured as unmasked".
#[test]
fn an_event_leaves_no_pending_bit() {
    let mut b = bench();
    b.lines(0, 1, 0).set(reg::EMR, 1).drive(PA0, Drive::High, 100);
    assert_eq!(b.at(110).read(reg::PR), 0);
    b.set(reg::SWIER, 1);
    assert_eq!((b.read(reg::PR), b.read(reg::EMR)), (0, 1));
    // Both masks may let the edge through.
    b.set(reg::IMR, 1).set(reg::SWIER, 1);
    assert_eq!(b.read(reg::PR), 1);
}

/// RM section 12.1.3: the interrupts are PVD at position 1 for line 16, EXTI0_1
/// at 5, EXTI2_3 at 6, EXTI4_15 at 7, and at 12 the comparators' lines 17 and
/// 18. Section 12.3.3: EXTI_SWIER triggers any configurable line, and reads as
/// 0 after.
#[test]
fn software_triggers_every_configurable_line_and_its_interrupt() {
    for line in 0..=18 {
        let mut b = bench();
        b.set(reg::IMR, IMR_RESET | 1 << line).at(100).set(reg::SWIER, 1 << line);
        assert_eq!((b.read(reg::PR), b.read(reg::SWIER)), (1 << line, 0));
        let irq = match line {
            0..=1 => 5,
            2..=3 => 6,
            4..=15 => 7,
            16 => 1,
            _ => 12,
        };
        assert_eq!(b.requested(100), [], "line {line}");
        assert_eq!(b.requested(101), [irq], "line {line}");
        b.set(reg::PR, 1 << line);
        assert_eq!(b.requested(101), [], "line {line}");
    }
}

/// An edge requests the interrupt from the cycle after its pending bit.
#[test]
fn an_edge_requests_the_interrupt() {
    let mut b = bench();
    b.lines(1, 1, 0).drive(PA0, Drive::High, 100);
    assert_eq!(b.at(101).requested(101), []);
    assert_eq!(b.at(102).requested(102), [5]);
}

/// RM section 12.3.5: EXTI0 is "00: PA[0] pin", "01: PB[0] pin" and "10: PF[0]
/// pin".
#[test]
fn exticr_selects_the_port() {
    for (port, pin) in [(0, PA0), (1, PB0), (2, PF0)] {
        let mut b = bench();
        b.set(reg::EXTICR1, port).lines(1, 1, 0);
        for other in [PA0, PB0, PF0].into_iter().filter(|&other| other != pin) {
            b.drive(other, Drive::High, 100);
        }
        b.drive(pin, Drive::High, 200);
        assert_eq!(b.at(150).read(reg::PR), 0);
        assert_eq!(b.at(210).read(reg::PR), 1);
    }
}

/// RM section 12.3.7: EXTI_EXTICR3 has a field for line 8 only, so lines 9 to
/// 15 are on port A (figure 12-2). Puya's HAL
/// writes 0 to a fourth EXTI_EXTICRx for lines 12 to 15.
#[test]
fn line_12_is_on_pa12() {
    let mut b = bench();
    assert_eq!(b.read(reg::EXTICR4), 0);
    b.set(reg::EXTICR4, 0).lines(1 << 12, 1 << 12, 0).drive(PA12, Drive::High, 100);
    assert_eq!(b.at(110).read(reg::PR), 1 << 12);
}

/// RM section 9.3.12: in analog mode, "The output of Schmitt trigger is forced
/// to '0'".
#[test]
fn a_pin_in_analog_mode_raises_nothing() {
    let mut b = bench();
    b.mcu.write(0x5000_0000, Size::Word, 0xEBFF_FFFF).unwrap();
    b.lines(1, 1, 0).drive(PA0, Drive::High, 100);
    assert_eq!(b.at(110).read(reg::PR), 0);
}

/// A line on a pin that nobody drives reads noise on hardware.
#[test]
fn a_line_on_a_floating_pin_is_a_finding() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.lines(1, 1, 0).drive(PA0, Drive::HighZ, 100).at(110);
    assert_eq!(b.mcu.sim.findings().len(), 1);
}

/// RM section 12.3: the registers take bytes and half-words.
#[test]
fn registers_take_bytes_and_halfwords() {
    let mut b = bench();
    b.mcu.write(EXTI + reg::FTSR + 1, Size::Byte, 0x80).unwrap();
    assert_eq!(b.read(reg::FTSR), 0x8000);
    assert_eq!(b.mcu.read(EXTI + reg::IMR + 2, Size::Half), Ok(0x2008));
}

/// RM sections 12.3.1, 12.3.2 and 12.3.4 reserve bit 19, as the RTC's line is
/// direct, but Puya's HAL sets it for an alarm.
#[test]
fn the_rtcs_line_has_no_edges_to_select() {
    let mut b = bench();
    for offset in [reg::RTSR, reg::FTSR, reg::PR] {
        b.set(offset, 1 << 19);
        assert_eq!(b.read(offset), 0);
    }
}

/// RM sections 12.3.5 to 12.3.9: what has no model or is reserved is refused by
/// name.
#[test]
fn what_is_not_modelled_is_refused() {
    for (offset, value, what) in [
        (reg::EMR, 1 << 20, "EXTI_EMR"),
        (reg::EXTICR1, 3, "reserved port"),
        (reg::EXTICR1, 1 << 2, "reserved port"),
        (reg::EXTICR2, 2 << 8, "reserved port"),
        (reg::EXTICR3, 1 << 8, "reserved port"),
        (reg::EXTICR4, 1, "lines 12 to 15"),
        (reg::RTSR, 1 << 20, "EXTI_RTSR"),
        (reg::IMR, 1 << 20, "EXTI_IMR"),
    ] {
        let text = bench().refused(offset, value);
        assert!(text.contains(what), "{text}");
    }
}

/// RM section 7.1.3: as the reset pin, "the PF2 function of the GPIO is
/// invalid".
#[test]
fn a_line_on_the_nrst_pin_is_a_fault() {
    let mut b = bench();
    b.set(reg::EXTICR1, 2 << 16).set(reg::RTSR, 1 << 2);
    assert!(b.refused(reg::IMR, IMR_RESET | 1 << 2).contains("the NRST pin"));
    assert_eq!(b.read(reg::IMR), IMR_RESET, "the line stays masked");
}

/// The pins of ports A, B, C and F that the tests of the PY32F040 use.
const F040_PINS: [&str; 6] = ["PA5", "PB5", "PC5", "PF5", "PA12", "PC13"];

/// A PY32F040 with [`F040_PINS`] as inputs, driven low from outside.
fn f040() -> (Standalone, [DriverId; 6]) {
    let mut mcu = sleeping(crate::py32f040::device());
    mcu.write(0x4002_1034, Size::Word, 0x27).unwrap(); // RCC_IOPENR
    for (port, pins) in [(0, 1 << 5 | 1 << 12), (1, 1 << 5), (2, 1 << 5 | 1 << 13), (5, 1 << 5)] {
        let moder = 0x5000_0000 + 0x400 * port;
        let analog = mcu.read(moder, Size::Word).unwrap();
        let inputs = each(pins).fold(analog, |moder, pin| moder & !(0b11 << (2 * pin)));
        mcu.write(moder, Size::Word, inputs).unwrap();
    }
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let drivers = F040_PINS.map(|pin| {
        let net = mcu.pad(pin).unwrap();
        let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
        mcu.drive(driver, Drive::Low);
        driver
    });
    (mcu, drivers)
}

/// PY32F040 Reference Manual V0.2 sections 12.3.6 to 12.3.8: 00 is port A, 01
/// port B, 10 port C and 11 port F, and lines 12 to 15 have EXTI_EXTICR4.
#[test]
fn every_line_of_the_py32f040_selects_among_four_ports() {
    for (register, port, line, pin) in [
        (reg::EXTICR2, 0, 5, 0),
        (reg::EXTICR2, 1, 5, 1),
        (reg::EXTICR2, 2, 5, 2),
        (reg::EXTICR2, 3, 5, 3),
        (reg::EXTICR4, 0, 12, 4),
        (reg::EXTICR4, 2, 13, 5),
    ] {
        let (mut mcu, drivers) = f040();
        for (offset, value) in [
            (register, port << (8 * (line % 4))),
            (reg::RTSR, 1 << line),
            (reg::IMR, IMR_RESET | 1 << line),
        ] {
            mcu.write(EXTI + offset, Size::Word, value).unwrap();
            assert_eq!(mcu.read(EXTI + offset, Size::Word), Ok(value));
        }
        let mut pending_after = |raised: &[DriverId]| {
            raised.iter().for_each(|&driver| mcu.drive(driver, Drive::High));
            mcu.advance_to(mcu.now() + Time::from_us(1)).unwrap();
            mcu.read(EXTI + reg::PR, Size::Word).unwrap()
        };
        let others: Vec<_> = drivers.into_iter().filter(|&other| other != drivers[pin]).collect();
        assert_eq!(pending_after(&others), 0, "{}", F040_PINS[pin]);
        assert_eq!(pending_after(&[drivers[pin]]), 1 << line, "{}", F040_PINS[pin]);
    }
}

/// PY32F040 Reference Manual V0.2 sections 12.3.7 and 12.3.8: 11 is reserved
/// for lines 10 to 15, as port F has pins 0 to 9. Section 12.2.6 has nothing on
/// line 20, for which sections 12.3.1 to 12.3.4 have a bit.
#[test]
fn a_port_without_the_pin_and_line_20_are_refused_on_the_py32f040() {
    let (mut mcu, _) = f040();
    mcu.write(EXTI + reg::EXTICR3, Size::Word, 0x0202_0303).unwrap();
    for (offset, value, what) in [
        (reg::EXTICR3, 3 << 16, "reserved port"),
        (reg::EXTICR4, 3, "reserved port"),
        (reg::RTSR, 1 << 20, "EXTI_RTSR"),
        (reg::SWIER, 1 << 20, "EXTI_SWIER"),
    ] {
        let text = mcu.write(EXTI + offset, Size::Word, value).unwrap_err().to_string();
        assert!(text.contains(what), "{text}");
    }
}

/// Firmware that sleeps until a button pulls PB0 low: EXTI line 0 on the
/// falling edge, whose handler clears the pending bit and toggles PA5.
const BUTTON: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .fill 19, 4, 0
        .word exti0_1 @ IRQ 5
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR: GPIOA and GPIOB
        movs r1, #3
        str r1, [r0]
        ldr r0, =0x50000400 @ GPIOB: PB0 an input, pulled up
        movs r1, #1
        str r1, [r0, #0x0C]
        ldr r1, =0xFFFFFFFC
        str r1, [r0]
        ldr r0, =0x50000000 @ GPIOA_MODER: PA5 an output
        ldr r1, =0xEBFFF7FF
        str r1, [r0]
        ldr r0, =0x40021800 @ EXTI
        movs r1, #1
        str r1, [r0, #0x60] @ EXTICR1: port B for line 0
        str r1, [r0, #0x04] @ FTSR: line 0 falling
        movs r2, #0x80
        ldr r3, [r0, r2]
        orrs r3, r1
        str r3, [r0, r2]    @ IMR: line 0 unmasked
        ldr r0, =0xE000E100 @ NVIC_ISER
        movs r1, #0x20
        str r1, [r0]
    spin:
        wfi
        b spin
        .thumb_func
    exti0_1:
        ldr r0, =0x4002180C @ EXTI_PR
        movs r1, #1
        str r1, [r0]
        ldr r0, =0x50000014 @ GPIOA_ODR
        ldr r1, [r0]
        movs r2, #0x20
        eors r1, r2
        str r1, [r0]
        bx lr
    "
);

/// A button press wakes the firmware from WFI into the EXTI0_1 handler, which
/// toggles PA5. Releasing the button does nothing, as only the falling edge is
/// selected. RM sections 12.1.3 and 12.3.2.
#[test]
fn a_button_wakes_firmware_through_exti() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&elf_parse(BUTTON, EM_ARM).unwrap()).unwrap();
    let (pb0, pa5) = (mcu.pad("PB0").unwrap(), mcu.pad("PA5").unwrap());
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let button = mcu.nets_mut().driver_add(pb0, bench, Electrical::PLACEHOLDER);
    let at = |step: u64| Time::from_us(1_000 + step * 100);
    for (step, drive) in [(1, Drive::Low), (2, Drive::HighZ), (3, Drive::Low), (4, Drive::HighZ)] {
        mcu.driver_schedule(button, drive, at(step));
    }
    assert!(mcu.run_until(at(5)).is_ok());
    let history = mcu.nets().history(pa5);
    let toggles: Vec<_> = history.iter().filter(|&&(time, _)| time > at(0)).collect();
    let [&(up, Level::High), &(down, Level::Low)] = toggles[..] else { panic!("{history:?}") };
    assert!(up > at(1) && up < at(1) + Time::from_us(10), "{up}");
    assert!(down > at(3) && down < at(3) + Time::from_us(10), "{down}");
}

/// A line sees an edge as the voltage of its pin passes VIH, 0.7 VCC (DS table
/// 5-22), also where a source holds the pin against its pull-down.
#[test]
fn a_line_sees_an_edge_as_the_voltage_of_its_pin_passes_vih() {
    let mut b = bench();
    b.mcu.volts_set(3.0);
    b.mcu.write(0x5000_000C, Size::Word, 0x2400_0008).unwrap(); // GPIOA_PUPDR: PA1 down
    b.mcu.write(0x5000_0000, Size::Word, 0xE8FF_FFF0).unwrap(); // GPIOA_MODER: PA1 an input
    let (net, gnd) = (b.mcu.pad("PA1").unwrap(), b.mcu.rails.gnd);
    let source = b.mcu.sim.source_add(net, gnd, 0.9);
    b.lines(0b10, 0b10, 0).at(100);
    assert_eq!(b.read(reg::PR), 0);
    b.mcu.sim.source_set(source, 2.1);
    assert_eq!(b.at(102).read(reg::PR), 0b10);
}

/// PY32F031 Reference Manual V0.6 sections 12.3.5 to 12.3.8: lines 0 to 11 have
/// 00 for port A, 01 for port B and 10 for port F, and lines 12 to 15 a bit for
/// port A or B.
#[test]
fn a_line_of_the_py32f031_selects_among_the_ports_with_its_pin() {
    let config = Config::new(crate::py32f031::device()).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    for (offset, most) in [
        (reg::EXTICR1, 0x0202_0202),
        (reg::EXTICR2, 0x0202_0202),
        (reg::EXTICR3, 0x0202_0202),
        (reg::EXTICR4, 0x0101_0101),
    ] {
        for value in [0x0101_0101, most] {
            mcu.write(EXTI + offset, Size::Word, value).unwrap();
            assert_eq!(mcu.read(EXTI + offset, Size::Word), Ok(value));
        }
        for field in [0, 8, 16, 24] {
            let value = ((most >> field & 0xFF) + 1) << field;
            assert!(mcu.write(EXTI + offset, Size::Word, value).is_err(), "{offset:#x} {field}");
        }
    }
}

// ---- the PY32F032 ----

/// A PY32F032 with its ports clocked, PA5, PB5 and PF4 inputs, and those that
/// are not `pin` held low from outside.
fn f032(pin: &str) -> (Standalone, DriverId) {
    let mut mcu = sleeping(crate::py32f032::device());
    for (addr, value) in [
        (0x4002_1034, 0x23),        // RCC_IOPENR: GPIOA, GPIOB and GPIOF
        (0x5000_0000, 0xEBFF_F3FF), // GPIOA_MODER: PA5 an input
        (0x5000_0400, 0x0003_F0FF), // GPIOB_MODER: PB4 and PB5 inputs
        (0x5000_1400, 0x0000_00FC), // GPIOF_MODER: PF0 and PF4 inputs
    ] {
        mcu.write(addr, Size::Word, value).unwrap();
    }
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let net = mcu.pad(pin).unwrap();
    let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    (mcu, driver)
}

/// PY32F032 Reference Manual (Chinese) V0.3 sections 12.3.1 to 12.3.8: the
/// registers after reset. EXTI_IMR and EXTI_EMR have the direct lines 20, 22,
/// 24 and 27 of section 12.2.7 unmasked.
#[test]
fn the_py32f032s_registers_reset_to_the_manuals_values() {
    let mut mcu = sleeping(crate::py32f032::device());
    let values: Vec<_> =
        (0..0x20).step_by(4).map(|at| mcu.read(EXTI + at, Size::Word).unwrap()).collect();
    assert_eq!(values, [0, 0, 0, 0, 0, 0, 0x0950_0000, 0x0950_0000]);
    // The others' EXTI_EXTICR1 and EXTI_IMR are not there.
    for offset in [reg::EXTICR1, reg::IMR, reg::EMR] {
        assert!(mcu.read(EXTI + offset, Size::Word).is_err(), "{offset:#x}");
    }
}

/// PY32F032 Reference Manual (Chinese) V0.3 sections 12.3.1 to 12.3.4: lines 0
/// to 18 are configurable, and bits 31 to 19 reserved. Sections 12.3.7 and
/// 12.3.8 have the direct lines besides.
#[test]
fn the_py32f032_has_19_configurable_lines_and_four_direct_ones() {
    let direct = 1 << 20 | 1 << 22 | 1 << 24 | 1 << 27;
    for (offset, lines) in [
        (reg::RTSR, 0x7_FFFF),
        (reg::FTSR, 0x7_FFFF),
        (reg::SWIER, 0x7_FFFF),
        (reg::PR, 0x7_FFFF),
        (reg::F032_IMR, 0x7_FFFF | direct),
        (reg::F032_EMR, 0x7_FFFF | direct),
    ] {
        for bit in 0..32 {
            let mut mcu = sleeping(crate::py32f032::device());
            // The ports' lines are on pins that the debugger and the reset
            // have, which matters to an unmasked line with an edge alone.
            let written = mcu.write(EXTI + offset, Size::Word, 1 << bit);
            assert_eq!(written.is_ok(), lines >> bit & 1 != 0, "{offset:#x} bit {bit}");
        }
    }
}

/// PY32F032 Reference Manual (Chinese) V0.3 sections 12.3.5 and 12.3.6:
/// EXTI_IOSEL1 has the ports of lines 0 to 7 in fields of four bits, and
/// EXTI_IOSEL2 those of lines 8 to 15. 00 is port A, 01 port B, for lines 0 to
/// 8, and 10 port F, for lines 0 to 4.
#[test]
fn the_py32f032_selects_the_ports_of_eight_lines_in_a_register() {
    let mut mcu = sleeping(crate::py32f032::device());
    for line in 0..16 {
        let (at, shift) = (EXTI + reg::IOSEL1 + line / 8 * 4, line % 8 * 4);
        for value in 1..16 {
            let exists = value == 1 && line <= 8 || value == 2 && line <= 4;
            let written = mcu.write(at, Size::Word, value << shift);
            assert_eq!(written.is_ok(), exists, "line {line} at {value}");
            if exists {
                assert_eq!(mcu.read(at, Size::Word), Ok(value << shift));
            }
        }
        mcu.write(at, Size::Word, 0).unwrap();
    }
    mcu.write(EXTI + reg::IOSEL1, Size::Word, 0x1112_2210).unwrap();
    assert_eq!(mcu.read(EXTI + reg::IOSEL1, Size::Word), Ok(0x1112_2210));
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 12.2.6, figure 12-2, and
/// section 12.1.3: a line sees the pin of the port that EXTI_IOSEL1 selects,
/// and requests the interrupt that it shares.
#[test]
fn a_line_of_the_py32f032_sees_the_pin_of_its_port() {
    for (pin, line, port, irq) in
        [("PA5", 5, 0, 7), ("PB5", 5, 1, 7), ("PB4", 4, 1, 7), ("PF4", 4, 2, 7), ("PF0", 0, 2, 5)]
    {
        let (mut mcu, driver) = f032(pin);
        mcu.write(EXTI + reg::IOSEL1, Size::Word, port << (4 * line)).unwrap();
        mcu.write(EXTI + reg::RTSR, Size::Word, 1 << line).unwrap();
        mcu.write(EXTI + reg::F032_IMR, Size::Word, 1 << line).unwrap();
        mcu.driver_schedule(driver, Drive::High, mcu.time_of_cycle(200));
        for (cycle, pending) in [(200, 0), (201, 1 << line)] {
            mcu.advance_to(mcu.time_of_cycle(cycle)).unwrap();
            assert_eq!(mcu.read(EXTI + reg::PR, Size::Word), Ok(pending), "{pin} at {cycle}");
        }
        mcu.advance_to(mcu.time_of_cycle(202)).unwrap();
        assert_eq!(mcu.chip.io.interrupts(202).low() & (1 << irq | 1 << 1), 1 << irq, "{pin}");
    }
}

// ---- the PY32L090 ----

/// Where the PY32L090 has EXTI: PY32L090 Reference Manual (Chinese) V0.2
/// section 3.1.1.3.
const L090_EXTI: u32 = 0x4001_0400;

/// A PY32L090 with its ports clocked, pin 5 of each and PD13 to PD11 inputs,
/// and `pin` held low from outside.
fn l090(pin: &str) -> (Standalone, DriverId) {
    let mut mcu = sleeping(crate::py32l090::device());
    for (addr, value) in [
        (0x4002_1034, 0xF),         // RCC_IOPENR: GPIOA to GPIOD
        (0x5000_0000, 0xFFFF_F2FF), // GPIOA_MODER: PA5 an input
        (0x5000_0400, 0xFFFF_F3FF), // GPIOB_MODER: PB5 an input
        (0x5000_0800, 0xFFFF_F3FF), // GPIOC_MODER: PC5 an input
        (0x5000_0C00, 0x0C3C_F3FF), // GPIOD_MODER: PD5, PD11 and PD12 inputs
    ] {
        mcu.write(addr, Size::Word, value).unwrap();
    }
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let net = mcu.pad(pin).unwrap();
    let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    (mcu, driver)
}

/// PY32L090 Reference Manual (Chinese) V0.2 sections 10.3.1 to 10.3.8: the
/// registers after reset. EXTI_IMR and EXTI_EMR have bits 20 to 29 set.
#[test]
fn the_py32l090s_registers_reset_to_the_manuals_values() {
    let mut mcu = sleeping(crate::py32l090::device());
    let values: Vec<_> =
        (0..0x20).step_by(4).map(|at| mcu.read(L090_EXTI + at, Size::Word).unwrap()).collect();
    assert_eq!(values, [0, 0, 0, 0, 0, 0, 0x3FF0_0000, 0x3FF0_0000]);
}

/// PY32L090 Reference Manual (Chinese) V0.2 sections 10.3.5 and 10.3.6:
/// EXTI_IOSELR1 has the ports of lines 0 to 7 in fields of four bits, and
/// EXTI_IOSELR2 those of lines 8 to 15. 00 to 11 are the ports A to D, and
/// there is no PD14 or PD15.
#[test]
fn every_line_of_the_py32l090_has_four_ports() {
    let mut mcu = sleeping(crate::py32l090::device());
    for line in 0..16 {
        let (at, shift) = (L090_EXTI + reg::IOSEL1 + line / 8 * 4, line % 8 * 4);
        for value in 0..16 {
            let exists = value < 3 || value == 3 && line < 14;
            let written = mcu.write(at, Size::Word, value << shift);
            assert_eq!(written.is_ok(), exists, "line {line} at {value}");
            if exists {
                assert_eq!(mcu.read(at, Size::Word), Ok(value << shift));
            }
        }
        mcu.write(at, Size::Word, 0).unwrap();
    }
}

/// PY32L090 Reference Manual (Chinese) V0.2 figure 10-2 and section 10.1.3: a
/// line sees the pin of the port that EXTI_IOSELRx selects, and lines 4 to 15
/// request interrupt 7.
#[test]
fn a_line_of_the_py32l090_sees_the_pin_of_its_port() {
    for (pin, line, port) in
        [("PA5", 5, 0), ("PB5", 5, 1), ("PC5", 5, 2), ("PD5", 5, 3), ("PD12", 12, 3)]
    {
        let (mut mcu, driver) = l090(pin);
        let (at, shift) = (L090_EXTI + reg::IOSEL1 + line / 8 * 4, line % 8 * 4);
        mcu.write(at, Size::Word, port << shift).unwrap();
        mcu.write(L090_EXTI + reg::RTSR, Size::Word, 1 << line).unwrap();
        mcu.write(L090_EXTI + reg::F032_IMR, Size::Word, 1 << line).unwrap();
        mcu.driver_schedule(driver, Drive::High, mcu.time_of_cycle(200));
        for (cycle, pending) in [(200, 0), (201, 1 << line)] {
            mcu.advance_to(mcu.time_of_cycle(cycle)).unwrap();
            assert_eq!(mcu.read(L090_EXTI + reg::PR, Size::Word), Ok(pending), "{pin} {cycle}");
        }
        mcu.advance_to(mcu.time_of_cycle(202)).unwrap();
        assert_eq!(mcu.chip.io.interrupts(202).low(), 1 << 7, "{pin}");
    }
}

/// PY32L090 Reference Manual (Chinese) V0.2 section 10.2.7: line 16 is the
/// voltage detector's, and line 20 the RTC's.
#[test]
fn the_rtc_has_line_20_of_the_py32l090() {
    assert_eq!(rtc_line(crate::py32l090::device()), 20);
}
