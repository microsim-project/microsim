//! Tests of the registers of the DCMI and the PSSI, and of what the two share.

use super::capture::{CM, CROP, FRAME, JPEG, LINE, LSM, VSYNC};
use super::*;

/// RM0456 rev 7 sections 41.5 and 42.5.
#[test]
fn the_registers_take_their_bits() {
    let mut b = bench();
    for (offset, bits) in [
        (reg::CR, 0x001F_0FFE),
        (reg::IER, 0x1F),
        (reg::ESCR, u32::MAX),
        (reg::ESUR, u32::MAX),
        (reg::CWSTRT, 0x1FFF_3FFF),
        (reg::CWSIZE, 0x3FFF_3FFF),
    ] {
        b.set(DCMI + offset, bits);
        assert_eq!(b.get(DCMI + offset), bits);
        b.set(DCMI + offset, 0);
    }
    for (offset, bit) in [(reg::CR, 13), (reg::IER, 5), (reg::ICR, 5), (reg::CWSTRT, 14)] {
        let what = "setting a reserved bit in a DCMI register";
        assert_eq!(b.refused(DCMI + offset, 1 << bit), what);
    }
    b.set(PSSI + pssi::reg::CR, 0xC01C_0D60).set(PSSI + pssi::reg::IER, 2);
    assert_eq!(b.get(PSSI + pssi::reg::CR), 0xC01C_0D60);
    assert_eq!(b.get(PSSI + pssi::reg::IER), 2);
    for (offset, bit) in [(pssi::reg::CR, 7), (pssi::reg::IER, 0), (pssi::reg::ICR, 2)] {
        let what = "setting a reserved bit in a PSSI register";
        assert_eq!(b.refused(PSSI + offset, 1 << bit), what);
    }
}

/// Section 41.5: "All DCMI registers must be accessed as 32-bit words,
/// otherwise a bus error occurs."
#[test]
fn the_dcmi_takes_words() {
    for size in [Size::Byte, Size::Half] {
        let mut b = bench();
        let what_is = "an access to a register of a DCMI that is not of a word, which is a bus \
                       error,";
        assert_eq!(what(b.mcu.write(DCMI + reg::CR, size, 0).unwrap_err()), what_is);
    }
}

#[test]
fn a_read_of_an_empty_fifo_is_refused() {
    let mut b = bench();
    let fault = b.mcu.read(DCMI + reg::DR, Size::Word).unwrap_err();
    assert_eq!(what(fault), "a read of DCMI_DR with the FIFO empty");
}

/// Section 41.5.1, CAPTURE: the configuration "must be programmed correctly
/// before enabling this bit".
#[test]
fn the_configuration_stays_during_a_capture() {
    let what = "a change of the configuration of a DCMI while it captures (DCMI_CR CAPTURE)";
    for (offset, value) in [
        (reg::CR, CAMERA | CAPTURE | CM),
        (reg::ESCR, 1),
        (reg::ESUR, 1),
        (reg::CWSTRT, 1),
        (reg::CWSIZE, 1),
    ] {
        let mut b = bench();
        b.set(DCMI + reg::CR, CAMERA | CAPTURE);
        assert_eq!(b.refused(DCMI + offset, value), what, "{offset:#x}");
        // ST's HAL writes CM and CROP with ENABLE set.
        b.set(DCMI + reg::CR, CAMERA).set(DCMI + offset, value);
    }
    let mut b = bench();
    b.set(DCMI + reg::CR, CAMERA | CROP | JPEG | LSM).set(DCMI + reg::CR, CAMERA);
}

/// Clearing ENABLE empties the FIFO, and is refused during a frame.
#[test]
fn the_dcmi_is_disabled_between_frames() {
    let mut b = bench();
    b.drive(Line::Vsync, true).drive(Line::Hsync, true).pass(HALF);
    b.set(DCMI + reg::CR, CAMERA | CAPTURE).blank().line(&[1; 4]);
    let what = "clearing ENABLE of a DCMI during a frame (DCMI_CR)";
    assert_eq!(b.refused(DCMI + reg::CR, CAMERA & !ENABLE), what);
    b.pixel(true, true, 0).set(DCMI + reg::CR, CAMERA & !ENABLE | CAPTURE);
    assert_eq!(b.get(DCMI + reg::CR), CAMERA & !ENABLE);
    assert_eq!(b.get(DCMI + reg::SR) & FNE, 0);
    assert_eq!(b.get(DCMI + reg::RIS), LINE | VSYNC | FRAME);
}

/// Chapter 42: "when using the PSSI, the DCMI registers cannot be accessed, and
/// vice-versa."
#[test]
fn only_one_of_them_is_in_use() {
    let mut b = bench();
    b.set(DCMI + reg::CR, ENABLE);
    let what_is = "an access to the PSSI while the DCMI is enabled";
    assert_eq!(b.refused(PSSI + pssi::reg::CR, 0), what_is);
    b.set(DCMI + reg::CR, 0).set(PSSI + pssi::reg::CR, pssi::ENABLE);
    let what_is = "an access to the DCMI while the PSSI is enabled";
    assert_eq!(b.refused(DCMI + reg::CR, 0), what_is);
    b.set(PSSI + pssi::reg::CR, 0).set(DCMI + reg::CR, ENABLE);
}

/// Section 42.4: "When the PSSI ENABLE bit [...] is set to 1, these interrupts
/// are triggered by the PSSI. Otherwise, they are controlled by the DCMI."
#[test]
fn the_pssi_does_not_take_an_interrupt_of_the_dcmi_over() {
    let mut b = bench();
    b.drive(Line::Vsync, false).drive(Line::Hsync, false).pass(HALF);
    b.set(DCMI + reg::CR, CAMERA).pixel(false, false, 0).pixel(true, false, 0);
    b.set(DCMI + reg::IER, VSYNC).set(DCMI + reg::CR, 0);
    assert!(b.interrupt());
    let what = "enabling a PSSI while the DCMI requests the interrupt that they share";
    assert_eq!(b.refused(PSSI + pssi::reg::CR, pssi::ENABLE), what);
    b.set(DCMI + reg::ICR, VSYNC).set(PSSI + pssi::reg::CR, pssi::ENABLE);
}

/// Section 11.8.20: DCMI_PSSIRST resets both.
#[test]
fn rcc_resets_both() {
    let mut b = bench();
    for (addr, enable, reset) in [(DCMI, ENABLE, 0), (PSSI, pssi::ENABLE, pssi::DMAEN)] {
        b.set(addr + reg::IER, 2).set(addr + reg::CR, enable);
        write(&mut b.mcu, AHB2RSTR1, CLOCK).unwrap();
        write(&mut b.mcu, AHB2RSTR1, 0).unwrap();
        for base in [DCMI, PSSI] {
            assert_eq!(b.get(base + reg::IER), 0);
        }
        assert_eq!(b.get(addr + reg::CR), reset);
        // Nothing holds the clock any more.
        let enr = read(&mut b.mcu, rcc::AHB2ENR1);
        write(&mut b.mcu, rcc::AHB2ENR1, enr & !CLOCK).unwrap();
        write(&mut b.mcu, rcc::AHB2ENR1, enr).unwrap();
    }
}

#[test]
fn the_clock_stays_while_one_is_enabled() {
    for (base, name) in [(DCMI, "a DCMI"), (PSSI, "a PSSI")] {
        let mut b = bench();
        b.set(base + reg::CR, ENABLE);
        let enr = read(&mut b.mcu, rcc::AHB2ENR1);
        let fault = write(&mut b.mcu, rcc::AHB2ENR1, enr & !CLOCK).unwrap_err();
        assert_eq!(what(fault), format!("stopping the clock of {name} that is enabled"));
        b.set(base + reg::CR, 0);
        write(&mut b.mcu, rcc::AHB2ENR1, enr & !CLOCK).unwrap();
        let what_is = format!("{name} with its clock disabled in RCC");
        assert_eq!(b.refused(base + reg::CR, 0), what_is);
    }
}

/// A system reset ends what either has shared.
#[test]
fn a_system_reset_disables_both() {
    for (base, other) in [(DCMI, PSSI), (PSSI, DCMI)] {
        let mut b = bench();
        b.set(base + reg::CR, ENABLE);
        let (rails, net) = (b.mcu.rails, b.mcu.pad("NRST").unwrap());
        let mut button = b.mcu.sim.component_build("S1", None).on(rails);
        let driver = button.driver_add(net, Electrical::PLACEHOLDER);
        drop(button);
        for drive in [Drive::Low, Drive::HighZ] {
            b.mcu.sim.drive(driver, drive);
            b.pass(Time::from_ms(1));
        }
        let ports = read(&mut b.mcu, rcc::AHB2ENR1);
        assert_eq!(ports & CLOCK, 0, "the chip has been reset");
        write(&mut b.mcu, rcc::AHB2ENR1, ports | CLOCK).unwrap();
        b.set(other + reg::CR, ENABLE).set(other + reg::CR, 0);
        b.set(base + reg::CR, ENABLE);
    }
}
