//! Suspend, resume and the low-power modes: sections 72.6.2 and 72.9.

use super::*;

const CR1: u32 = 0x00;
const CR2: u32 = 0x04;
const PRAMPDS: u32 = 1 << 11;

/// A device that is suspended by the host, with its clock stopped.
fn suspended() -> Bench {
    let mut b = Bench::ready();
    suspend(&mut b);
    b
}

pub fn suspend(b: &mut Bench) {
    b.pass(Time::from_ms(2)).run(async |mut host| host.suspend().await);
    b.pass(Time::from_ms(7));
    assert_eq!(b.read(reg::GINTSTS) & USBSUSP, USBSUSP);
    b.set(reg::PCGCCTL, STPPCLK).set(reg::GINTSTS, u32::MAX);
}

/// Section 72.6.2: "After counting 3 ms of USB idleness, the early suspend
/// interrupt [...] is issued, and confirmed 3 ms later, if appropriate, by the
/// suspend interrupt". Section 72.15.35 has SUSPSTS after 3 ms in all.
#[test]
fn an_idle_bus_suspends_the_device_in_two_steps() {
    const BOTH: u32 = ESUSP | USBSUSP;
    let mut b = Bench::attached();
    for (ms, flags, status) in [(2, 0, 0), (2, ESUSP, 0), (3, BOTH, SUSPSTS)] {
        b.pass(Time::from_ms(ms));
        assert_eq!(b.read(reg::GINTSTS) & BOTH, flags);
        assert_eq!(b.read(reg::DSTS) & SUSPSTS, status);
    }
    // The frames of the host keep it awake.
    let mut b = Bench::ready();
    b.pass(Time::from_ms(10));
    assert_eq!(b.read(reg::GINTSTS) & BOTH, 0);
}

/// "When a resume signaling is detected from the host, the resume interrupt
/// (WKUPINT bit in OTG_GINTSTS) is generated and the device suspend bit is
/// automatically cleared."
#[test]
fn a_resume_by_the_host_wakes_the_device() {
    let mut b = suspended();
    assert_eq!(b.read(reg::PCGCCTL), STPPCLK | PHYSUSP);
    b.set(reg::GINTMSK, WKUPINT).set(reg::GAHBCFG, GINTMSK).pass(Time::from_us(1));
    assert!(!b.requests());
    let host = b.host.clone();
    let mut part = b.mcu.sim.component_build("a script", None);
    let _ = part.spawn(async move |_| {
        let mut host = host;
        host.resume().await;
    });
    b.pass(Time::from_us(10));
    assert_eq!(b.read(reg::GINTSTS) & WKUPINT, WKUPINT);
    assert_eq!(b.read(reg::DSTS) & SUSPSTS, 0);
    assert!(b.requests());
    b.set(reg::PCGCCTL, 0).set(reg::GINTSTS, u32::MAX).pass(Time::from_ms(30));
    // The resume itself is not idle time, and the frames go on.
    assert_eq!(b.read(reg::GINTSTS) & (SOF | ESUSP | USBSUSP | WKUPINT), SOF);
    b.set(ins(0, 0), CNAK);
    assert_eq!(b.r#in(&mut Pipe::new(0, 0)), Err(Failure::Nak));
    assert!(b.refused(reg::DCTL, RWUSIG).contains("not suspended"));
}

/// With the clock stopped the device hears nothing (section 72.15.54).
#[test]
fn a_device_that_keeps_its_clock_stopped_is_deaf() {
    let mut b = suspended();
    b.run(async |mut host| host.resume().await);
    b.pass(Time::from_ms(3));
    assert_eq!(b.read(reg::GINTSTS) & SOF, 0);
    assert_eq!(b.r#in(&mut Pipe::new(0, 0)), Err(Failure::Timeout));
}

/// A reset of a suspended device wakes it, and is one once it has its clock.
#[test]
fn a_reset_wakes_the_device() {
    let mut b = suspended();
    let host = b.host.clone();
    let mut part = b.mcu.sim.component_build("a script", None);
    let _ = part.spawn(async move |_| {
        let mut host = host;
        host.reset().await;
    });
    b.pass(Time::from_ms(1));
    assert_eq!(b.read(reg::GINTSTS) & (WKUPINT | USBRST), WKUPINT);
    b.set(reg::PCGCCTL, 0).pass(Time::from_us(10));
    assert_eq!(b.read(reg::GINTSTS) & (WKUPINT | USBRST), WKUPINT | USBRST);
    b.pass(Time::from_ms(60));
    assert_eq!(b.read(reg::GINTSTS) & ENUMDNE, ENUMDNE);
}

/// Section 72.15.34: RWUSIG signals a remote wake-up, for 1 to 15 ms, after
/// which the host goes on with it. WKUPINT is the host's.
#[test]
fn rwusig_wakes_the_host() {
    let mut b = suspended();
    assert!(b.refused(reg::DCTL, RWUSIG).contains("without the clock"));
    let mut b = suspended();
    b.set(reg::PCGCCTL, 0);
    let host = b.host.clone();
    let mut part = b.mcu.sim.component_build("a script", None);
    let task = part.spawn(async move |_| {
        let mut host = host;
        host.resumed().await;
    });
    b.set(reg::DCTL, RWUSIG).pass(Time::from_us(10));
    assert_eq!(b.read(reg::DSTS) & (SUSPSTS | 0b11 << 22), 1 << 22);
    b.pass(Time::from_ms(5)).set(reg::DCTL, 0).pass(Time::from_ms(40));
    assert!(b.mcu.sim.result_take(&task).is_some());
    assert_eq!(b.read(reg::GINTSTS) & (SOF | WKUPINT), SOF);
    b.set(ins(0, 0), CNAK);
    assert_eq!(b.r#in(&mut Pipe::new(0, 0)), Err(Failure::Nak));
}

/// Once the word at [`FLAG`] is set, the core enters the mode of LPMS, and then
/// counts there. Its interrupts are masked, so that one only wakes it.
pub const STOP: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        cpsid i
        ldr r0, =0xE000E108     @ NVIC_ISER2
        ldr r1, =0x200          @ the OTG_FS's interrupt, 73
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

pub const FLAG: u32 = 0x2000_0100;

/// The chip with that program, and its device attached.
fn stopping() -> Bench {
    let mut mcu = Standalone::new(config()).unwrap();
    mcu.load(&elf_parse(STOP, EM_ARM).unwrap()).unwrap();
    mcu.write(FLAG, Size::Word, 0).unwrap();
    let mut b = Bench::on(mcu);
    b.attach().host_reset();
    b.set_up();
    b
}

/// Have the core enter Stop mode `lpms`, from range 4.
pub fn stop(b: &mut Bench, lpms: u32) -> Result<(), String> {
    b.modify(PWR + VOSR, 0b11 << 16, 0).modify(PWR + CR1, 0b111, lpms);
    b.mcu.write(FLAG, Size::Word, 1).unwrap();
    b.try_pass(Time::from_us(100))
}

/// Section 72.9, table 752: Stop mode is for a USB "in suspend state", here
/// with the PHY's clock stopped, and the end of the suspend wakes the chip.
/// Table 100 has Stop 0 and Stop 1 for it.
#[test]
fn stop_0_and_1_are_for_a_suspended_device() {
    for lpms in [0, 1] {
        let fault = stop(&mut stopping(), lpms).unwrap_err();
        assert!(fault.contains("STPPCLK of OTG_PCGCCTL clear"), "{fault}");
        let mut b = stopping();
        b.set(reg::GINTMSK, WKUPINT).set(reg::GAHBCFG, GINTMSK);
        suspend(&mut b);
        stop(&mut b, lpms).unwrap();
        assert_eq!(b.mcu.read(FLAG, Size::Word), Ok(1));
        let host = b.host.clone();
        let mut part = b.mcu.sim.component_build("a script", None);
        let _ = part.spawn(async move |_| {
            let mut host = host;
            host.resume().await;
        });
        b.pass(Time::from_us(300));
        assert_eq!(b.mcu.read(FLAG, Size::Word), Ok(2), "{lpms}");
        assert_eq!(b.read(reg::GINTSTS) & WKUPINT, WKUPINT);
    }
}

#[test]
fn stop_2_while_attached_is_a_fault() {
    let mut b = stopping();
    suspend(&mut b);
    let fault = stop(&mut b, 2).unwrap_err();
    assert!(fault.contains("Stop 2 or Stop 3"), "{fault}");
    let mut b = stopping();
    b.set(reg::DCTL, SDIS);
    stop(&mut b, 2).unwrap();
}

/// Section 10.10.2 of PRAMPDS: "USB/OTG_FS/OTG_HS SRAM content lost in Stop
/// modes".
#[test]
fn losing_the_ram_of_the_fifos_with_data_in_them_is_a_fault() {
    for is_full in [false, true] {
        let mut b = stopping();
        b.modify(PWR + CR2, 0, PRAMPDS).in_open(1, BULK);
        if is_full {
            b.in_start(1, &[1]);
        }
        suspend(&mut b);
        stop(&mut b, 0).unwrap();
        let read = b.mcu.read(OTG + reg::GINTSTS, Size::Word).map_err(|fault| fault.to_string());
        assert_eq!(read.is_err(), is_full);
        assert!(read.err().is_none_or(|fault| fault.contains("PRAMPDS had switched off")));
    }
}
