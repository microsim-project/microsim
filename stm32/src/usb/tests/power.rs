//! Suspend, resume and the low-power modes: section 71.5.6.

use super::*;

const CR1: u32 = 0x00;
const CR2: u32 = 0x04;
const PRAMPDS: u32 = 1 << 11;

/// A device that is suspended by the host, and by SUSPEN.
fn suspended() -> Bench {
    let mut b = Bench::ready();
    suspend(&mut b);
    b
}

fn suspend(b: &mut Bench) {
    b.pass(Time::from_ms(2)).run(async |mut host| host.suspend().await);
    b.pass(Time::from_ms(5));
    assert_eq!(b.read(reg::ISTR) & SUSP, SUSP);
    b.set(reg::CNTR, SUSPEN).set(reg::ISTR, 0);
}

/// Section 71.6.1: SUSPRDY is set "as soon as the suspend state entered through
/// the SUSPEN control gets internally effective".
#[test]
fn susprdy_follows_suspen() {
    let mut b = suspended();
    assert_eq!(b.read(reg::CNTR), SUSPEN);
    b.pass(Time::from_us(1));
    assert_eq!(b.read(reg::CNTR), SUSPEN | SUSPRDY);
    b.set(reg::CNTR, 0);
    assert_eq!(b.read(reg::CNTR), 0);
}

/// Section 71.6.1 of SUSPEN: "This bit is cleared by hardware simultaneous with
/// the WAKEUP flag set."
#[test]
fn a_resume_by_the_host_wakes_the_device() {
    let mut b = suspended();
    b.set(reg::CNTR, SUSPEN | WKUP).pass(Time::from_us(1));
    assert!(!b.requests());
    b.run(async |mut host| host.resume().await);
    assert_eq!(b.read(reg::CNTR), WKUP);
    assert_eq!(b.read(reg::ISTR) & WKUP, WKUP);
    assert!(b.requests());
    // The frames start again, and the device answers.
    b.set(reg::ISTR, 0).pass(Time::from_ms(3));
    assert_eq!(b.read(reg::ISTR) & (SOF | SUSP), SOF);
    b.chep_set(1, BULK | tx(NAK) | 1);
    assert_eq!(b.r#in(&mut Pipe::new(0, 1)), Err(Failure::Nak));
    // It is no longer suspended: it may not wake the host, and needs its clock.
    assert!(b.refused(reg::CNTR, L2RES).contains("not suspended"));
    let mut b = suspended();
    b.run(async |mut host| host.resume().await);
    b.modify(RCC + rcc::CR, HSI48ON, 0);
    assert!(b.try_pass(Time::from_ms(3)).unwrap_err().contains("without USB_ker_ck"));
}

/// Section 71.6.1: L2RES drives a resume for 1 to 15 ms, after which the host
/// goes on with it.
#[test]
fn l2res_wakes_the_host() {
    let mut b = suspended();
    b.pass(Time::from_ms(3)).set(reg::CNTR, L2RES).pass(Time::from_us(5));
    assert_eq!((b.level("PA12"), b.level("PA11")), (Level::Low, Level::High));
    // The missing SOFs time it.
    b.set(reg::ISTR, 0).pass(Time::from_us(1_100));
    assert_eq!(b.read(reg::ISTR) & ESOF, ESOF);
    b.set(reg::CNTR, 0);
    b.run(async |mut host| host.resumed().await);
    b.set(reg::ISTR, 0).pass(Time::from_ms(3));
    assert_eq!(b.read(reg::ISTR) & (SOF | SUSP), SOF);
    assert_eq!(b.mcu.sim.findings(), []);
}

/// Only a suspended device may wake the host (USB 2.0 section 7.1.7.7).
#[test]
fn l2res_on_a_device_that_was_not_suspended_is_a_fault() {
    let mut b = Bench::ready();
    let refused = b.refused(reg::CNTR, L2RES);
    assert!(refused.contains("not suspended"), "{refused}");
    let mut b = suspended();
    b.modify(RCC + rcc::CR, HSI48ON, 0).pass(Time::from_ms(3));
    let refused = b.refused(reg::CNTR, L2RES);
    assert!(refused.contains("without USB_ker_ck"), "{refused}");
}

/// Section 71.5.6: a suspended device wakes "asynchronously", without its
/// clock.
#[test]
fn a_suspended_device_needs_no_clock_until_it_wakes() {
    let mut b = suspended();
    b.set(reg::CNTR, SUSPEN | WKUP).modify(RCC + rcc::CR, HSI48ON, 0).pass(Time::from_ms(5));
    let mut host = b.host.clone().unwrap();
    b.mcu.sim.component_build("a script", None).spawn(move |_| async move { host.resume().await });
    while b.read(reg::ISTR) & WKUP == 0 {
        b.pass(Time::from_us(1));
    }
    assert!(b.requests());
    assert_eq!(b.read(reg::CNTR), WKUP);
    b.modify(RCC + rcc::CR, 0, HSI48ON).pass(Time::from_ms(30));
    assert_eq!(b.read(reg::ISTR) & (SOF | ESOF), SOF | ESOF);
    // From here on it does.
    b.modify(RCC + rcc::CR, HSI48ON, 0);
    assert!(b.try_pass(Time::from_ms(2)).unwrap_err().contains("without USB_ker_ck"));
}

/// Once the word at 0x2000_0100 is set, the core enters the mode of LPMS, and
/// then counts there. Its interrupts are masked, so that one only wakes it.
pub(super) const STOP: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        cpsid i
        ldr r0, =0xE000E108     @ NVIC_ISER2
        ldr r1, =0x200          @ the USB's interrupt, 73
        str r1, [r0]
        ldr r0, =0x20000100
    1:
        ldr r1, [r0]
        cmp r1, #0
        beq 1b
        ldr r2, =0xE000ED10     @ SCR
        movs r1, #4             @ SLEEPDEEP
        str r1, [r2]
        wfi
        movs r1, #2
        str r1, [r0]
        b .
    "
);

pub(super) const FLAG: u32 = 0x2000_0100;

/// The chip with that program, before its USB is clocked.
fn stopping() -> Bench {
    let mut mcu = Standalone::new(config()).unwrap();
    mcu.load(&elf_parse(STOP, EM_ARM).unwrap()).unwrap();
    mcu.write(FLAG, Size::Word, 0).unwrap();
    Bench::on(mcu)
}

/// Have the core enter Stop mode `lpms`, from range 4.
pub(super) fn stop(b: &mut Bench, lpms: u32) -> Result<(), String> {
    b.modify(PWR + VOSR, 0b11 << 16, 0).modify(PWR + CR1, 0b111, lpms);
    b.mcu.write(FLAG, Size::Word, 1).unwrap();
    b.try_pass(Time::from_us(100))
}

/// Table 100: the USB wakes the chip from Stop 0 and Stop 1 modes, in which the
/// HSI48 is off, and has no function in the others.
#[test]
fn a_resume_by_the_host_wakes_the_chip_from_stop_mode() {
    for lpms in [0, 1] {
        let mut b = stopping();
        b.attach().host_reset();
        suspend(&mut b);
        b.set(reg::CNTR, SUSPEN | WKUP).pass(Time::from_us(1));
        stop(&mut b, lpms).unwrap();
        b.pass(Time::from_ms(5));
        assert_eq!(b.mcu.read(FLAG, Size::Word), Ok(1));
        let mut host = b.host.clone().unwrap();
        let mut part = b.mcu.sim.component_build("a script", None);
        part.spawn(move |_| async move { host.resume().await });
        b.pass(Time::from_us(300));
        assert_eq!(b.mcu.read(FLAG, Size::Word), Ok(2));
        assert_eq!((b.read(reg::CNTR), b.read(reg::ISTR) & WKUP), (WKUP, WKUP));
    }
}

#[test]
fn stop_mode_with_the_device_attached_and_not_suspended_is_a_fault() {
    let mut b = stopping();
    b.attach();
    let fault = stop(&mut b, 0).unwrap_err();
    assert!(fault.contains("SUSPRDY of USB_CNTR clear"), "{fault}");
    // Without its clock it never gets there.
    let mut b = stopping();
    b.attach().modify(RCC + rcc::CR, HSI48ON, 0).set(reg::CNTR, SUSPEN).pass(Time::from_us(10));
    assert_eq!(b.read(reg::CNTR), SUSPEN);
    let fault = stop(&mut b, 0).unwrap_err();
    assert!(fault.contains("SUSPRDY of USB_CNTR clear"), "{fault}");
    let mut b = stopping();
    b.attach().host_reset();
    suspend(&mut b);
    b.pass(Time::from_us(1));
    let fault = stop(&mut b, 2).unwrap_err();
    assert!(fault.contains("in which the USB has no function"), "{fault}");
    // Not attached, it has no part in it.
    stop(&mut stopping(), 2).unwrap();
}

/// PRAMPDS of PWR_CR2 has the memory lose what it holds in Stop mode: section
/// 10.10.2.
#[test]
fn the_memory_without_power_in_stop_mode_is_lost() {
    for (off, value) in [(0, 7), (PRAMPDS, 0)] {
        let mut b = stopping();
        b.set(reg::SRAM + 4, 7).modify(PWR + CR2, 0, off);
        stop(&mut b, 0).unwrap();
        assert_eq!(b.read(reg::SRAM + 4), value);
    }
}
