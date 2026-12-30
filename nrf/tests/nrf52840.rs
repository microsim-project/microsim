//! The nRF52840 running small programs, against the product specification,
//! 4413_417 v1.11.

use microsim_asm::thumb_asm;
use microsim_core::Fault;
use microsim_core::chip::BuildError;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_nrf::nrf52840::{Config, Standalone, Stop, device};

fn chip() -> Standalone {
    Standalone::new(Config::new(device()).part("nRF52840-QIAA-F")).unwrap()
}

/// The chip after it ran `program` for 20 µs.
fn run(program: &[u8]) -> (Standalone, Result<Stop, Fault>) {
    let mut mcu = chip();
    mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    let stop = mcu.advance_to(Time::from_us(20));
    (mcu, stop)
}

/// The word at `addr` in the RAM.
fn word(mcu: &Standalone, addr: u32) -> u32 {
    mcu.mem.peek(addr, Size::Word).unwrap()
}

/// Section 4.2: "The same physical RAM is mapped to both the Data RAM region
/// and the Code RAM region." Figures 2 and 3 have them at 0x2000_0000 and
/// 0x0080_0000, 256 kB each.
///
/// The program copies a function to the end of the Data RAM and calls it in
/// the Code RAM, where it writes back to the start.
#[test]
fn code_written_to_the_data_ram_runs_from_the_code_ram() {
    let (mcu, stop) = run(thumb_asm!(
        cpu = "cortex-m4",
        base = "0x0",
        "
            .word 0x20040000, main
            .thumb_func
        main:
            ldr r0, =0x2003F000
            ldr r1, =function
            bic r1, #1
            ldmia r1, {r2, r3}
            stmia r0, {r2, r3}
            ldr r1, =0x00800000
            ldr r4, =0x0083F001
            blx r4
            b .
            .balign 4
            .thumb_func
        function:
            movw r0, #0x1234
            str r0, [r1]
            bx lr
        "
    ));
    assert_eq!(stop, Ok(Stop::Deadline));
    assert_eq!(word(&mcu, 0x2000_0000), 0x1234);
}

/// Section 5.4.1: "HCLK64M: 64 MHz CPU clock".
#[test]
fn the_core_runs_at_64_mhz() {
    let (mcu, _) = run(thumb_asm!(
        cpu = "cortex-m4",
        base = "0x0",
        "
            .word 0x20040000, main
            .thumb_func
        main:
            b .
        "
    ));
    assert_eq!(mcu.chip.clock().hz(), 64_000_000);
}

/// Section 4.2.4: UART0 and UARTE0 share ID 2 and its addresses. Their register
/// PSEL.TXD is at 0x50C (sections 6.33.10 and 6.34.9).
#[test]
fn touching_a_peripheral_names_it_and_the_register() {
    let (_, stop) = run(thumb_asm!(
        cpu = "cortex-m4",
        base = "0x0",
        "
            .word 0x20040000, main
            .thumb_func
        main:
            ldr r0, =0x4000250C
            movs r1, #6
            str r1, [r0]
            b .
        "
    ));
    let text = stop.unwrap_err().to_string();
    assert!(text.contains("UART0/UARTE0: PSEL_TXD is not modelled yet"), "{text}");
}

/// Section 6.9.2: P1's registers are in P0's block of 4 kB, with OUT, its
/// first, at 0x5000_0804. P0's last, PIN_CNF[31], is at 0x5000_077C.
#[test]
fn the_registers_of_both_ports_are_told_apart() {
    let (_, stop) = run(thumb_asm!(
        cpu = "cortex-m4",
        base = "0x0",
        "
            .word 0x20040000, main
            .thumb_func
        main:
            ldr r0, =0x50000804
            ldr r1, [r0]
            b .
        "
    ));
    let text = stop.unwrap_err().to_string();
    assert!(text.contains("P1: OUT is not modelled yet"), "{text}");
    let (_, stop) = run(thumb_asm!(
        cpu = "cortex-m4",
        base = "0x0",
        "
            .word 0x20040000, main
            .thumb_func
        main:
            ldr r0, =0x5000077C
            ldr r1, [r0]
            b .
        "
    ));
    let text = stop.unwrap_err().to_string();
    assert!(text.contains("P0: PIN_CNF31 is not modelled yet"), "{text}");
}

/// Section 4.1.1: "The floating point unit (FPU) may generate exceptions when
/// used due to e.g. overflow or underflow, which in turn will trigger the FPU
/// interrupt", number 38 (section 4.2.4). "To clear the IRQ (interrupt request)
/// line when an exception has occurred, the relevant exception bit within the
/// floating-point status and control register (FPSCR) needs to be cleared."
///
/// 4413_679 v1.4 section 3.7: it is pending without being enabled, as "there
/// are no INTENSET, INTENCLR registers".
///
/// The program divides by zero, and stores ISPR1, then ISPR1 after clearing it
/// with the flag set, and then with the flag cleared before.
#[test]
fn an_fpu_exception_pends_interrupt_38_until_its_flag_is_cleared() {
    let (mcu, stop) = run(thumb_asm!(
        cpu = "cortex-m4",
        base = "0x0",
        "
            .fpu fpv4-sp-d16
            .word 0x20040000, main
            .thumb_func
        main:
            ldr r0, =0xE000ED88
            mov r1, #0xF00000
            str r1, [r0]
            dsb
            isb
            ldr r4, =0x20000000
            ldr r5, =0xE000E204 @ NVIC_ISPR1
            ldr r6, =0xE000E284 @ NVIC_ICPR1
            mov r7, #0x40
            ldr r0, [r5]
            str r0, [r4]
            vmov.f32 s0, #1.0
            vsub.f32 s1, s0, s0
            vdiv.f32 s2, s0, s1
            vmrs r0, fpscr
            ldr r0, [r5]
            str r0, [r4, #4]
            str r7, [r6]
            dsb
            ldr r0, [r5]
            str r0, [r4, #8]
            movs r0, #0
            vmsr fpscr, r0
            vmrs r0, fpscr
            str r7, [r6]
            dsb
            ldr r0, [r5]
            str r0, [r4, #12]
            b .
        "
    ));
    assert_eq!(stop, Ok(Stop::Deadline));
    let pending = [0, 4, 8, 12].map(|at| word(&mcu, 0x2000_0000 + at));
    assert_eq!(pending, [0, 0x40, 0x40, 0]);
}

/// Section 4.2.3: between the RAM and the peripherals there is nothing, and so
/// is there after the flash.
#[test]
fn the_memories_end_where_section_4_2_has_their_ends() {
    let mcu = chip();
    let has = |addr| mcu.mem.peek(addr, Size::Word).is_some();
    for (first, last) in [(0, 0x000F_FFFC), (0x0080_0000, 0x0083_FFFC), (0x2000_0000, 0x2003_FFFC)]
    {
        assert!(has(first) && has(last) && !has(last + 4), "{first:#X}");
    }
}

/// Section 6.9.2: PIN_CNF[n] is 0x0000_0002 after reset, an input without a
/// pull, whose buffer is disconnected.
#[test]
fn nothing_drives_the_pins_after_reset() {
    let mcu = chip();
    let nets = ["P0.13", "P1.15"].map(|pad| mcu.pad(pad).unwrap());
    assert_eq!(nets.map(|net| mcu.nets().level(net)), [Level::Floating; 2]);
}

/// Table 62: the QFN48 does not have P1.01, which the aQFN73 has.
#[test]
fn a_part_has_the_pads_of_its_package() {
    let qfn = Standalone::new(Config::new(device()).part("nRF52840-QFAA-F")).unwrap();
    assert!(qfn.pad("P1.00").is_ok() && qfn.pad("P1.01").is_err());
    assert!(chip().pad("P1.01").is_ok());
}

#[test]
fn a_chip_without_a_part_is_not_built() {
    let error = Standalone::new(Config::new(device())).err().unwrap();
    let BuildError::Config { why, .. } = error else { panic!("{error}") };
    assert!(why.starts_with("its part decides its pins"), "{why}");
    let error = Standalone::new(Config::new(device()).part("nRF52840")).err().unwrap();
    let BuildError::Config { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "it has no part nRF52840");
}

/// Section 4.5: the UICR is flash that a programmer writes. It has no model, so
/// firmware that brings its contents is refused rather than left without them.
#[test]
fn firmware_with_a_segment_for_the_uicr_does_not_load() {
    let mut mcu = chip();
    let segment = microsim_loader::Segment { addr: 0x1000_1200, data: vec![18, 0, 0, 0] };
    assert!(mcu.load(&[segment]).is_err());
}
