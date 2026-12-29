//! EXTI tests, on a whole STM32C031 whose core sleeps while the test reads and
//! writes registers at chosen cycles, as a debugger would, and drives pins.
//!
//! PA0 and PB0 are inputs, each driven by a part outside the chip that starts
//! low. A pin that changes at the edge of cycle c sets its pending bit at
//! c + 1, which requests the interrupt from c + 2.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::stm32c031::device;
use crate::testing::in_u1;

const EXTI: u32 = 0x4002_1800;
/// EXTI0_1, EXTI2_3 and EXTI4_15. RM0490 rev 6 table 56.
const IRQS: [u32; 3] = [5, 6, 7];
const GPIOA: u32 = 0x5000_0000;
const GPIOB: u32 = 0x5000_0400;

/// EXTI refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "EXTI".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

struct Bench {
    mcu: Standalone,
    pa0: DriverId,
    pb0: DriverId,
}

/// A C031 sleeping in a WFI loop, with GPIOA and GPIOB clocked and PA0 and
/// PB0 inputs, driven low from outside.
fn bench() -> Bench {
    let mut mcu = Standalone::new(device()).unwrap();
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
    mcu.write(0x4002_1034, Size::Word, 0b11).unwrap(); // IOPENR: GPIOA, GPIOB
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = |mcu: &mut Standalone, pin: &str| {
        let net = mcu.pad(pin).unwrap();
        let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
        mcu.drive(driver, Drive::Low);
        driver
    };
    let (pa0, pb0) = (driver(&mut mcu, "PA0"), driver(&mut mcu, "PB0"));
    for port in [GPIOA, GPIOB] {
        let moder = mcu.read(port, Size::Word).unwrap();
        mcu.write(port, Size::Word, moder & !0b11).unwrap();
    }
    Bench { mcu, pa0, pb0 }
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

    /// The rising and falling pending bits.
    fn pending(&mut self) -> (u32, u32) {
        (self.read(reg::RPR1), self.read(reg::FPR1))
    }

    /// Line 0 with the edges `rtsr` and `ftsr` select, unmasked.
    fn line0(&mut self, rtsr: u32, ftsr: u32) -> &mut Self {
        self.set(reg::RTSR1, rtsr).set(reg::FTSR1, ftsr).set(reg::IMR1, IMR_RESET | 1)
    }

    /// Drive a pin from outside at the edge of `cycle`.
    fn drive(&mut self, driver: DriverId, drive: Drive, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        self.mcu.driver_schedule(driver, drive, time);
        self
    }

    /// The EXTI interrupts requested at `cycle`, as a mask of 5, 6 and 7.
    fn requested(&self, cycle: u64) -> u64 {
        self.mcu.chip.io.interrupts(cycle).low() & 0b111 << 5
    }
}

/// RM0490 rev 6 section 14.5.4: RPIF "is set upon a rising edge event", which
/// RTSR1 enables (section 14.5.1).
#[test]
fn a_rising_edge_sets_the_rising_pending_bit() {
    let mut b = bench();
    let pa0 = b.pa0;
    b.line0(1, 0).drive(pa0, Drive::High, 100);
    assert_eq!(b.at(100).pending(), (0, 0));
    assert_eq!(b.at(101).pending(), (1, 0));
    b.drive(pa0, Drive::Low, 200);
    assert_eq!(b.at(210).pending(), (1, 0), "the falling edge is not selected");
}

/// A pin that changes right after an access at the same edge has changed after
/// it, and its edge counts like any other, once.
#[test]
fn an_edge_at_the_instant_of_an_access_is_not_lost() {
    let mut b = bench();
    b.line0(1, 0).at(100).set(reg::RPR1, 1);
    let pa0 = b.pa0;
    b.mcu.drive(pa0, Drive::High);
    assert_eq!(b.pending(), (0, 0));
    assert_eq!(b.at(101).pending(), (1, 0));
    b.set(reg::RPR1, 1);
    assert_eq!(b.at(110).pending(), (0, 0));
}

/// So does one right after the write that unmasks the line.
#[test]
fn an_edge_at_the_instant_that_unmasks_its_line_counts() {
    let mut b = bench();
    b.at(100).line0(1, 0);
    let pa0 = b.pa0;
    b.mcu.drive(pa0, Drive::High);
    assert_eq!(b.at(101).pending(), (1, 0));
}

/// RM0490 rev 6 section 14.5.5: FPIF "is set upon a falling edge event", which
/// FTSR1 enables (section 14.5.2).
#[test]
fn a_falling_edge_sets_the_falling_pending_bit() {
    let mut b = bench();
    let pa0 = b.pa0;
    b.line0(0, 1).drive(pa0, Drive::High, 100).drive(pa0, Drive::Low, 200);
    assert_eq!(b.at(200).pending(), (0, 0));
    assert_eq!(b.at(201).pending(), (0, 1));
}

/// RM0490 rev 6 section 14.5.1: "Rising edge trigger can be set for a line
/// with falling edge trigger enabled. In this case, both edges generate a
/// trigger."
#[test]
fn both_edges_trigger_when_both_are_selected() {
    let mut b = bench();
    let pa0 = b.pa0;
    b.line0(1, 1).drive(pa0, Drive::High, 100).drive(pa0, Drive::Low, 200);
    assert_eq!(b.at(150).pending(), (1, 0));
    assert_eq!(b.at(250).pending(), (1, 1));
}

/// RM0490 rev 6 section 14.3.1: "The pending register is only set for an
/// unmasked interrupt", and table 61.
#[test]
fn a_masked_line_sets_no_pending_bit() {
    let mut b = bench();
    let pa0 = b.pa0;
    b.set(reg::RTSR1, 1).drive(pa0, Drive::High, 100);
    assert_eq!(b.at(150).pending(), (0, 0));
    b.set(reg::IMR1, IMR_RESET | 1);
    assert_eq!(b.at(160).pending(), (0, 0), "the edge before is gone");
}

/// RM0490 rev 6 section 14.4, table 61: with EXTI_EMR1 alone, no pending bit is
/// latched, and with both masks set, one is. Section 14.5.3: EXTI_SWIER1 is a
/// rising edge.
#[test]
fn an_event_leaves_no_pending_bit() {
    let mut b = bench();
    let pa0 = b.pa0;
    b.set(reg::RTSR1, 1).set(reg::EMR1, 1).drive(pa0, Drive::High, 100);
    assert_eq!(b.at(110).pending(), (0, 0));
    b.set(reg::SWIER1, 1);
    assert_eq!((b.pending(), b.read(reg::EMR1)), ((0, 0), 1));
    b.set(reg::IMR1, IMR_RESET | 1).set(reg::SWIER1, 1);
    assert_eq!(b.pending(), (1, 0));
}

/// RM0490 rev 6 section 14.5.13: EXTI_EMR1 has lines 0 to 15, 19, 23, 25 and
/// 31, all masked after reset. The model has no source for the events of the
/// last three, which table 60 gives I2C1, USART1 and the LSE's security system.
#[test]
fn events_can_be_unmasked_for_the_pins_and_the_rtc() {
    let mut b = bench();
    assert_eq!(b.read(reg::EMR1), 0);
    for line in 0..32 {
        let written = b.write(reg::EMR1, 1 << line);
        match line {
            0..=15 | 19 => assert_eq!((written, b.read(reg::EMR1)), (Ok(()), 1 << line)),
            23 | 25 | 31 => assert_eq!(written, refused(NO_EVENTS)),
            _ => assert_eq!(written, refused("a reserved bit of EXTI_EMR1")),
        }
    }
}

/// RM0490 rev 6 section 14.5.4: a pending bit "is cleared by writing 1 into
/// it", and the other bits stay.
#[test]
fn writing_1_clears_a_pending_bit() {
    let mut b = bench();
    let pa0 = b.pa0;
    b.line0(1, 1).set(reg::IMR1, IMR_RESET | 0b11).set(reg::RTSR1, 0b11);
    b.drive(pa0, Drive::High, 100).drive(pa0, Drive::Low, 200).at(250);
    b.set(reg::SWIER1, 0b10);
    assert_eq!(b.pending(), (0b11, 1));
    b.set(reg::RPR1, 1);
    assert_eq!(b.pending(), (0b10, 1));
    b.set(reg::FPR1, 0);
    assert_eq!(b.pending(), (0b10, 1), "writing 0 does nothing");
    b.set(reg::FPR1, 1).set(reg::RPR1, 0b10);
    assert_eq!(b.pending(), (0, 0));
}

/// RM0490 rev 6 section 14.5.3: setting a bit of SWIER1 "triggers a rising
/// edge event on the corresponding line x, resulting in an interrupt,
/// independently of EXTI_RTSR1 and EXTI_FTSR1 settings", and the bits read
/// as 0. Table 61: only for an unmasked line.
#[test]
fn swier_is_a_rising_edge_whatever_rtsr_says() {
    let mut b = bench();
    b.set(reg::IMR1, IMR_RESET | 1 << 9).set(reg::SWIER1, 1 << 9 | 1 << 8);
    assert_eq!(b.pending(), (1 << 9, 0), "line 8 is masked");
    assert_eq!(b.read(reg::SWIER1), 0);
}

/// RM0490 rev 6 table 56: lines 0 and 1 share EXTI0_1 at 5, lines 2 and 3
/// EXTI2_3 at 6, and lines 4 to 15 EXTI4_15 at 7. A pending bit requests the
/// interrupt from the cycle after it is set.
#[test]
fn the_lines_share_three_interrupts() {
    for (line, irq) in [(0, IRQS[0]), (1, IRQS[0]), (2, IRQS[1]), (3, IRQS[1]), (4, IRQS[2])]
        .into_iter()
        .chain([(15, IRQS[2])])
    {
        let mut b = bench();
        b.at(100).set(reg::IMR1, IMR_RESET | 1 << line).set(reg::SWIER1, 1 << line);
        assert_eq!(b.requested(100), 0, "line {line}");
        assert_eq!(b.requested(101), 1 << irq, "line {line}");
        b.set(reg::RPR1, 1 << line);
        assert_eq!(b.requested(101), 0, "line {line}");
    }
}

/// An edge on a pin requests the interrupt from the cycle after its pending
/// bit is set.
#[test]
fn an_edge_requests_the_interrupt() {
    let mut b = bench();
    let pa0 = b.pa0;
    b.line0(1, 0).drive(pa0, Drive::High, 100).at(101);
    assert_eq!(b.requested(101), 0);
    assert_eq!(b.at(102).requested(102), 1 << IRQS[0]);
}

/// RM0490 rev 6 section 14.5.11: EXTI_EXTICR1 selects line 0's port, 0x00 for
/// port A and 0x01 for port B.
#[test]
fn exticr_selects_the_port() {
    let mut b = bench();
    let (pa0, pb0) = (b.pa0, b.pb0);
    b.set(reg::EXTICR1, 0x01).line0(1, 0);
    b.drive(pa0, Drive::High, 100).at(150);
    assert_eq!(b.pending(), (0, 0), "PA0 is not selected");
    b.drive(pb0, Drive::High, 200).at(250);
    assert_eq!(b.pending(), (1, 0));
}

/// RM0490 rev 6 section 8.3.12: in analog mode the input is off, and reads
/// as 0, so its pin's edges do not reach EXTI.
#[test]
fn a_pin_in_analog_mode_raises_nothing() {
    let mut b = bench();
    let pa0 = b.pa0;
    let moder = b.mcu.read(GPIOA, Size::Word).unwrap();
    b.mcu.write(GPIOA, Size::Word, moder | 0b11).unwrap();
    b.line0(1, 1).drive(pa0, Drive::High, 100).at(150);
    assert_eq!(b.pending(), (0, 0));
}

/// A line whose pin floats raises an interrupt or not by chance: a finding,
/// when the line starts watching it and when it starts floating.
#[test]
fn a_floating_line_is_a_finding() {
    let mut b = bench();
    let pa0 = b.pa0;
    b.line0(1, 0).drive(pa0, Drive::HighZ, 100);
    let result = b.mcu.advance_to(b.mcu.time_of_cycle(150));
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, by, .. }, .. }) = result
    else {
        panic!("no finding")
    };
    assert_eq!((kind, net.as_deref(), by), (FindingKind::FloatingInput, Some("PA0"), BY));

    let mut b = bench();
    b.mcu.drive(b.pb0, Drive::HighZ);
    b.set(reg::EXTICR1, 0x01).set(reg::RTSR1, 1);
    let result = b.write(reg::IMR1, IMR_RESET | 1);
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, .. }, .. }) = result
    else {
        panic!("no finding")
    };
    assert_eq!((kind, net.as_deref()), (FindingKind::FloatingInput, Some("PB0")));
}

/// RM0490 rev 6 section 14.5: "All the registers can be accessed with word
/// (32-bit), half-word (16-bit) and byte (8-bit) access." A byte written to a
/// pending register clears only its own bits.
#[test]
fn registers_take_bytes_and_halfwords() {
    let mut b = bench();
    b.set(reg::IMR1, IMR_RESET | 0x0101).set(reg::SWIER1, 0x0101);
    b.mcu.write(EXTI + reg::RPR1 + 1, Size::Byte, 1).unwrap();
    assert_eq!(b.pending(), (1, 0));
    b.mcu.write(EXTI + reg::FTSR1 + 1, Size::Byte, 0x80).unwrap();
    assert_eq!(b.read(reg::FTSR1), 0x8000);
    assert_eq!(b.mcu.read(EXTI + reg::IMR1 + 2, Size::Half), Ok(0xFFF8));
}

#[test]
fn unmodelled_settings_are_faults() {
    let mut b = bench();
    assert_eq!(
        b.write(reg::EXTICR1, 0x04),
        refused("an EXTI_EXTICRx value of no port of the chip")
    );
    assert_eq!(
        b.write(reg::EXTICR1 + 4, 0x06 << 8),
        refused("an EXTI_EXTICRx value of no port of the chip")
    );
    assert_eq!(b.write(reg::RTSR1, 1 << 16), refused("a reserved bit of EXTI_RTSR1"));
    assert_eq!(b.write(reg::IMR1, IMR_RESET | 1 << 16), refused("a reserved bit of EXTI_IMR1"));
    assert_eq!(b.write(reg::IMR1, 0), refused("a reserved bit of EXTI_IMR1"), "bit 20 is 1");
    assert_eq!(b.read(reg::IMR1), IMR_RESET, "a refused write changes nothing");
}

/// RM0490 rev 6 section 14.5 has no EXTI_IMR2 or EXTI_EMR2.
#[test]
fn the_c0_has_no_masks_for_lines_32_and_up() {
    let mut b = bench();
    for offset in [reg::IMR2, reg::EMR2] {
        assert!(b.mcu.read(EXTI + offset, Size::Word).is_err());
        assert!(b.write(offset, 0).is_err());
    }
}

/// PF2 is the NRST pin unless the option bytes make it a GPIO pin. RM0490 rev
/// 6 section 6.1.2: as the reset pin, "The GPIO functionality (PF2) is not
/// available."
#[test]
fn a_line_on_the_nrst_pin_is_a_fault() {
    let mut b = bench();
    b.set(reg::EXTICR1, 0x05 << 16).set(reg::RTSR1, 1 << 2);
    let refusal = refused("an EXTI line on a pin that the option bytes make the NRST pin");
    assert_eq!(b.write(reg::IMR1, IMR_RESET | 1 << 2), refusal);
    assert_eq!(b.read(reg::IMR1), IMR_RESET, "the line stays masked");
}

/// Firmware that sleeps until a button pulls PA0 low: EXTI line 0 on the
/// falling edge, whose handler clears the pending bit and toggles PA5.
const BUTTON: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .fill 19, 4, 0
        .word exti0_1 @ IRQ 5
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR: GPIOA
        movs r1, #1
        str r1, [r0]
        ldr r0, =0x5000000C @ GPIOA_PUPDR: PA0 pulled up
        ldr r1, =0x24000001
        str r1, [r0]
        ldr r0, =0x50000000 @ GPIOA_MODER: PA0 an input, PA5 an output
        ldr r1, =0xEBFFF7FC
        str r1, [r0]
        ldr r0, =0x40021800 @ EXTI
        movs r1, #1
        str r1, [r0, #0x04] @ FTSR1: line 0 falling
        ldr r2, =0x80
        ldr r3, [r0, r2]
        orrs r3, r1
        str r3, [r0, r2] @ IMR1: line 0 unmasked
        ldr r0, =0xE000E100 @ NVIC_ISER
        movs r1, #0x20
        str r1, [r0]
    spin:
        wfi
        b spin
        .thumb_func
    exti0_1:
        ldr r0, =0x40021810 @ EXTI_FPR1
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

/// A button press, PA0 falling, wakes the firmware from WFI into the EXTI0_1
/// handler, which toggles PA5. Releasing the button does nothing, as only the
/// falling edge is selected.
///
/// RM0490 rev 6 sections 14.5.2 and 14.5.5, and table 56.
#[test]
fn a_button_wakes_firmware_through_exti() {
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&elf_parse(BUTTON, EM_ARM).unwrap()).unwrap();
    let (pa0, pa5) = (mcu.pad("PA0").unwrap(), mcu.pad("PA5").unwrap());
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let button = mcu.nets_mut().driver_add(pa0, bench, Electrical::PLACEHOLDER);
    let at = |ms: u64| Time::from_ms(1) + Time::from_us(ms * 100);
    for (step, drive) in [(1, Drive::Low), (2, Drive::HighZ), (3, Drive::Low), (4, Drive::HighZ)] {
        mcu.driver_schedule(button, drive, at(step));
    }
    assert!(mcu.run_until(at(5)).is_ok());
    let history = mcu.nets().history(pa5);
    let toggles: Vec<_> = history.iter().filter(|&&(time, _)| time > at(0)).collect();
    assert_eq!(toggles.len(), 2, "{history:?}");
    for (toggle, press) in toggles.iter().zip([at(1), at(3)]) {
        assert!(toggle.0 > press && toggle.0 < press + Time::from_us(5), "{toggle:?}");
    }
    assert_eq!(toggles[0].1, Level::High);
    assert_eq!(toggles[1].1, Level::Low);
}
