//! What an ATtiny1614 does to its non-volatile memories. The time that an
//! operation takes is that of table 36-38. Section numbers are DS40002204A's.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;

use crate::xt::chip::Config;
use crate::xt::testing::{Bench, assert_fault, config, config_of_32_kb, of_u1};

const CTRLB: u32 = 0x1001;
const STATUS: u32 = 0x1002;
const INTCTRL: u32 = 0x1003;
const INTFLAGS: u32 = 0x1004;
const DATA: u32 = 0x1006;
const ADDR: u32 = 0x1008;

const WRERROR: u8 = 1 << 2;
const EEBUSY: u8 = 1 << 1;

/// A chip whose program starts in a boot section of 1 KB, with a section for
/// code of 1 KB after it.
fn divided() -> Config {
    config().fuse("SUT", 0).fuse("BOOTEND", 4).fuse("APPEND", 8)
}

fn status(mcu: &mut Bench) -> u8 {
    mcu.get(STATUS)
}

/// Run until the program sets GPIOR0 to `mark`.
#[track_caller]
fn run_to_mark(mcu: &mut Bench, mark: u8) {
    for _ in 0..200_000 {
        if mcu.get(0x1C) == mark {
            return;
        }
        mcu.run_for(1);
    }
    panic!("the program does not get there");
}

/// Sections 9.3.2.2 and 9.3.2.4.3: ERWP puts the page buffer into the page of
/// flash that was stored to, with 0xFF where nothing was. The CPU is halted for
/// the 4 ms.
#[test]
fn a_page_of_flash_is_erased_and_written_while_the_cpu_is_halted() {
    let mut mcu = Bench::with(
        divided(),
        avr_asm!(
            mcu = "attiny1614",
            "
                ldi r16, 0x12
                sts 0x8440, r16
                ldi r16, 0x34
                sts 0x847F, r16
                ldi r17, 0x9D
                ldi r16, 3
                out 0x34, r17
                sts 0x1000, r16
                out 0x1C, r16
                rjmp .-2
            .org 0x440
                .byte 1, 2, 3, 4
            "
        ),
    );
    assert_eq!(mcu.mem.peek(0x8441), Some(2));
    run_to_mark(&mut mcu, 3);
    let took = mcu.now().as_ps() / 1_000_000;
    assert!((4000..4010).contains(&took), "{took} us");
    let page: Vec<u8> = (0x8440..0x8480).map(|addr| mcu.mem.peek(addr).unwrap()).collect();
    let mut expected = [0xFF; 64];
    (expected[0], expected[63]) = (0x12, 0x34);
    assert_eq!(page, expected);
    assert_eq!((status(&mut mcu), mcu.get(ADDR), mcu.get(ADDR + 1)), (0, 0x7F, 0x84));
}

/// Section 9.3.2.3: flash can be erased and written by two commands, each of
/// which takes 2 ms. A write alone to a page that is not erased "will corrupt
/// its content", which faults.
#[test]
fn a_page_is_erased_before_it_is_written() {
    let program = avr_asm!(
        mcu = "attiny1614",
        "
            ldi r17, 0x9D
            ldi r16, 0x55
            ldi r18, 2
            ldi r19, 1
            sts 0x8400, r16
            in r20, 0x1D
            tst r20
            brne write
            out 0x34, r17
            sts 0x1000, r18
            sts 0x8400, r16
        write:
            out 0x34, r17
            sts 0x1000, r19
            out 0x1C, r19
            rjmp .-2
        .org 0x400
            .byte 0xF0
        "
    );
    let mut mcu = Bench::with(divided(), program);
    run_to_mark(&mut mcu, 1);
    let took = mcu.now().as_ps() / 1_000_000;
    assert!((4000..4020).contains(&took), "{took} us");
    assert_eq!(mcu.mem.peek(0x8400), Some(0x55));

    let mut unerased = Bench::with(divided(), program);
    unerased.put(0x1D, 1).unwrap();
    let fault = unerased.fault();
    assert!(matches!(fault, ComponentFault::Undefined { .. }), "{fault}");
}

/// Section 9.3.1.2: in the EEPROM only the bytes that were stored are changed.
/// Section 9.3.2.4.1: "the CPU can continue executing code while the operation
/// is ongoing". Section 9.3.2.1: a read waits for it.
#[test]
fn the_eeprom_is_written_by_the_byte_while_the_program_runs_on() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "
            ldi r16, 0x5A
            sts 0x1421, r16
            ldi r17, 0x9D
            ldi r16, 3
            out 0x34, r17
            sts 0x1000, r16
            lds r18, 0x1002
            out 0x1C, r16
            lds r19, 0x1421
            out 0x1C, r17
            rjmp .-2
        .section .eeprom, \"a\", @progbits
            .org 0x20
            .byte 0x11, 0x22, 0x33
        "
    ));
    run_to_mark(&mut mcu, 3);
    assert!(mcu.now() < Time::from_us(20));
    assert_eq!(mcu.r(18), EEBUSY);
    assert_eq!((mcu.mem.peek(0x1421), mcu.get(INTFLAGS)), (Some(0x22), 0));
    run_to_mark(&mut mcu, 0x9D);
    let took = mcu.now().as_ps() / 1_000_000;
    assert!((4000..4020).contains(&took), "{took} us");
    assert_eq!(mcu.r(19), 0x5A);
    let bytes = [0x1420, 0x1421, 0x1422].map(|addr| mcu.mem.peek(addr).unwrap());
    assert_eq!(bytes, [0x11, 0x5A, 0x33]);
    assert_eq!((status(&mut mcu), mcu.get(INTFLAGS)), (0, 1));
}

/// Section 9.3.1.3: "The User Row is written as normal EEPROM". Section
/// 9.3.2.2: two stores to a byte leave the AND of them.
#[test]
fn the_user_row_is_written_as_the_eeprom_is() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "
            ldi r16, 0xF1
            sts 0x1305, r16
            ldi r16, 0x3F
            sts 0x1305, r16
            ldi r17, 0x9D
            ldi r16, 1
            out 0x34, r17
            sts 0x1000, r16
            lds r19, 0x1305
            out 0x1C, r17
            rjmp .-2
        "
    ));
    run_to_mark(&mut mcu, 0x9D);
    assert_eq!((mcu.r(19), mcu.mem.peek(0x1304)), (0x31, Some(0xFF)));
}

/// Section 9.3.2.4.4: PBC clears the page buffer and halts the CPU for seven
/// cycles. Section 9.3.2.4.2: without a byte in it, ER does nothing.
#[test]
fn the_page_buffer_is_cleared_by_a_command() {
    let program = avr_asm!(
        mcu = "attiny1614",
        "
            ldi r16, 0
            ldi r17, 0x9D
            in r18, 0x1D
            ldi r19, 2
            sts 0x1400, r16
            out 0x34, r17
            sts 0x1000, r18
            out 0x1C, r17
            out 0x34, r17
            sts 0x1000, r19
            lds r20, 0x1002
            out 0x1C, r19
            rjmp .-2
        "
    );
    let run = |command| {
        let mut mcu = Bench::new(program);
        mcu.put(0x1D, command).unwrap();
        run_to_mark(&mut mcu, 0x9D);
        let cycles = mcu.cycles();
        run_to_mark(&mut mcu, 2);
        (cycles, mcu.r(20))
    };
    let (none, clear) = (run(0), run(4));
    assert_eq!((clear.0 - none.0, none.1, clear.1), (7, EEBUSY, 0));
}

/// Section 9.3.2.4.6: EEER erases the EEPROM with the CPU halted, 4 ms, and not
/// the user row.
#[test]
fn the_eeprom_is_erased_at_once() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "
            ldi r17, 0x9D
            ldi r16, 6
            out 0x34, r17
            sts 0x1000, r16
            out 0x1C, r16
            rjmp .-2
        .section .eeprom, \"a\", @progbits
            .byte 0x11
            .org 0xFF
            .byte 0x33
        "
    ));
    run_to_mark(&mut mcu, 6);
    assert!(mcu.now() > Time::from_ms(4));
    assert_eq!((mcu.mem.peek(0x1400), mcu.mem.peek(0x14FF)), (Some(0xFF), Some(0xFF)));
}

/// Table 9-3: a command takes the signature SPM, not IOREG, before it.
#[test]
fn a_command_takes_the_signature_of_self_programming() {
    for (signature, busy) in [(0x9D, EEBUSY), (0xD8, 0), (0, 0)] {
        let mut mcu = Bench::new(avr_asm!(
            mcu = "attiny1614",
            "
                in r17, 0x1D
                tst r17
                breq .-6
                ldi r16, 3
                sts 0x1400, r16
                out 0x34, r17
                sts 0x1000, r16
                lds r18, 0x1002
                rjmp .-2
            "
        ));
        mcu.put(0x1D, if signature == 0 { 1 } else { signature }).unwrap();
        mcu.run_for(60);
        assert_eq!(mcu.r(18), busy, "{signature:#x}");
    }
}

/// Section 9.3.1.1: code in the boot section writes those after it, and never
/// its own. A command against that sets WRERROR, and so does one after stores
/// to two sections (section 9.5.3).
#[test]
fn the_boot_section_writes_the_sections_after_it() {
    let program = avr_asm!(
        mcu = "attiny1614",
        "
            ldi r16, 0x55
            in r28, 0x1D
            ldi r29, 0x80
            or r29, r28
            clr r28
            in r30, 0x1E
            ldi r31, 0x80
            or r31, r30
            clr r30
            st Z, r16
            st Y, r16
            ldi r17, 0x9D
            ldi r16, 3
            out 0x34, r17
            sts 0x1000, r16
            out 0x1C, r17
            rjmp .-2
        "
    );
    // The high bytes of what is stored to first and then, less 0x80.
    for (first, then, error) in
        [(0x08, 0x08, 0), (0x04, 0x04, 0), (0, 0, WRERROR), (0x04, 0x08, WRERROR)]
    {
        let mut mcu = Bench::with(divided(), program);
        mcu.put(0x1D, then).unwrap();
        mcu.put(0x1E, first).unwrap();
        run_to_mark(&mut mcu, 0x9D);
        assert_eq!(status(&mut mcu), error, "{first:#x}, {then:#x}");
        let written = mcu.mem.peek(0x8000 + u16::from(then) * 256);
        assert_eq!(written == Some(0x55), error == 0, "{first:#x}, {then:#x}");
    }
    // As shipped, all of flash is the boot section.
    let mut shipped = Bench::new(program);
    shipped.put(0x1D, 0x20).unwrap();
    shipped.put(0x1E, 0x20).unwrap();
    run_to_mark(&mut shipped, 0x9D);
    assert_eq!(status(&mut shipped), WRERROR);
}

/// Section 9.5.2: APCWP keeps the section for code from further writes, until a
/// reset.
#[test]
fn the_section_for_code_can_be_protected_from_writes() {
    let program = avr_asm!(
        mcu = "attiny1614",
        "
            ldi r16, 0x55
            sts 0x8400, r16
            ldi r17, 0x9D
            ldi r16, 3
            out 0x34, r17
            sts 0x1000, r16
            out 0x1C, r17
            rjmp .-2
        "
    );
    let mut mcu = Bench::with(divided(), program);
    mcu.put(CTRLB, 1).unwrap();
    mcu.put(CTRLB, 0).unwrap();
    assert_eq!(mcu.get(CTRLB), 1);
    run_to_mark(&mut mcu, 0x9D);
    assert_eq!((status(&mut mcu), mcu.mem.peek(0x8400)), (WRERROR, Some(0xFF)));
    mcu.reset(Reset::External).unwrap();
    assert_eq!(mcu.get(CTRLB), 0);
}

/// Section 9.3.1.1: "The code in APPCODE can write to APPDATA", and "The code
/// in APPDATA cannot write to Flash or EEPROM".
#[test]
fn code_writes_only_to_a_section_after_its_own() {
    let program = avr_asm!(
        mcu = "attiny1614",
        "
            in r30, 0x1D
            ldi r31, 0
            lsr r31
            ror r30
            mov r31, r30
            clr r30
            ijmp
        .macro change
            ldi r16, 0x55
            in r28, 0x1E
            mov r29, r28
            clr r28
            st Y, r16
            ldi r17, 0x9D
            ldi r16, 3
            out 0x34, r17
            sts 0x1000, r16
            out 0x1C, r17
            rjmp .-2
        .endm
        .org 0x400
            change
        .org 0x800
            change
        "
    );
    // From the high byte of an address in flash, to one in the data space.
    for (from, to, error) in [
        (0x04, 0x90, 0),
        (0x04, 0x86, WRERROR),
        (0x04, 0x14, 0),
        (0x08, 0x90, WRERROR),
        (0x08, 0x86, WRERROR),
        (0x08, 0x14, WRERROR),
        (0x08, 0x13, WRERROR),
    ] {
        let mut mcu = Bench::with(divided(), program);
        mcu.put(0x1D, from).unwrap();
        mcu.put(0x1E, to).unwrap();
        run_to_mark(&mut mcu, 0x9D);
        assert_eq!(status(&mut mcu) & WRERROR, error, "{from:#x}, {to:#x}");
    }
}

/// Section 9.5.2: with BOOTLOCK, "a read from the boot section will return
/// '0'", once "the boot section is left the first time after the bit is
/// written". A reset ends that.
#[test]
fn the_boot_section_can_be_locked_as_it_is_left() {
    let mut mcu = Bench::with(
        divided(),
        avr_asm!(
            mcu = "attiny1614",
            "
                ldi r16, 2
                sts 0x1001, r16
                lds r17, 0x8000
                jmp 0x400
            .org 0x400
                lds r18, 0x8000
                clr r30
                clr r31
                lpm r19, Z
                lds r20, 0x8401
                rjmp .-2
            "
        ),
    );
    mcu.halt();
    assert_ne!(mcu.r(17), 0);
    assert_eq!((mcu.r(18), mcu.r(19)), (0, 0));
    assert_ne!(mcu.r(20), 0);
    mcu.reset(Reset::External).unwrap();
    assert_ne!(mcu.mem.peek(0x8000), Some(0));
}

/// Section 9.5.4: the interrupt is requested while the EEPROM is ready. Table
/// 11-1: it wakes the chip from idle mode.
#[test]
fn the_eeprom_requests_an_interrupt_once_it_is_ready() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "
        .org 0
            jmp main
        .org 120
            jmp ready
        main:
            clr r20
            ldi r16, 0x55
            sts 0x1400, r16
            ldi r17, 0x9D
            ldi r16, 3
            out 0x34, r17
            sts 0x1000, r16
            ldi r16, 1
            sts 0x1003, r16
            sts 0x50, r16
            sei
        loop:
            sleep
            rjmp loop
        ready:
            inc r20
            clr r16
            sts 0x1003, r16
            reti
        "
    ));
    assert!(mcu.advance_to(Time::from_us(3990)).is_ok());
    assert!(mcu.sleeps());
    assert_eq!(mcu.r(20), 0);
    assert!(mcu.advance_to(Time::from_us(4020)).is_ok());
    assert_eq!((mcu.r(20), mcu.mem.peek(0x1400)), (1, Some(0x55)));
}

/// Section 9.3.5: "the NVM block, the NVM Controller, and the system clock will
/// remain ON until the write is finished", in power-down mode too, so a timer
/// on the main clock would run on. The chip then sleeps.
#[test]
fn a_write_of_the_eeprom_goes_on_in_power_down_mode() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "
        .org 0
            jmp main
        .org 28
            jmp pit
        main:
            clr r20
            ldi r16, 1
            sts 0x152, r16
            ldi r16, (7 << 3) | 1
            sts 0x150, r16
            ldi r16, 0x55
            sts 0x1400, r16
            ldi r17, 0x9D
            ldi r16, 3
            out 0x34, r17
            sts 0x1000, r16
            ldi r16, 5
            sts 0x50, r16
            sei
        loop:
            sleep
            rjmp loop
        pit:
            inc r20
            ldi r16, 1
            sts 0x153, r16
            reti
        "
    ));
    // The PIT wakes the chip 130 of its clock's cycles in, 3.97 ms, and each
    // 7.8 ms after.
    assert!(mcu.advance_to(Time::from_us(3900)).is_ok());
    assert!(mcu.sleeps());
    assert_eq!((mcu.r(20), mcu.mem.peek(0x1400)), (0, Some(0xFF)));
    assert!(mcu.advance_to(Time::from_us(4100)).is_ok());
    assert_eq!((mcu.r(20), mcu.mem.peek(0x1400)), (1, Some(0x55)));
    assert!(mcu.sleeps());
    assert!(mcu.advance_to(Time::from_us(12_000)).is_ok());
    assert_eq!(mcu.r(20), 2);
}

/// Section 9.3.2.2: the page buffer is erased by "a device wake-up from any
/// Sleep mode".
#[test]
fn sleep_clears_the_page_buffer() {
    let program = avr_asm!(
        mcu = "attiny1614",
        "
        .org 0
            jmp main
        .org 28
            jmp pit
        main:
            ldi r16, 1
            sts 0x152, r16
            ldi r16, (4 << 3) | 1
            sts 0x150, r16
            ldi r17, 0x9D
            ldi r18, 2
            sts 0x1400, r16
            in r16, 0x1D
            sts 0x50, r16
            sei
            sleep
            out 0x34, r17
            sts 0x1000, r18
            lds r20, 0x1002
            out 0x1C, r17
            rjmp .-2
        pit:
            sts 0x150, r1
            ldi r16, 1
            sts 0x153, r16
            reti
        "
    );
    // Without SEN, in idle mode and in power-down mode.
    for (sleep, busy) in [(0, EEBUSY), (1, 0), (5, 0)] {
        let mut mcu = Bench::new(program);
        mcu.put(0x1D, sleep).unwrap();
        run_to_mark(&mut mcu, 0x9D);
        assert_eq!(mcu.r(20), busy, "SLPCTRL.CTRLA {sleep}");
    }
}

/// Section 9.5.6: DATA is for UPDI, and holds what is written to it.
#[test]
fn the_data_register_holds_what_is_written() {
    let mut mcu = Bench::new(avr_asm!(mcu = "attiny1614", "rjmp .-2"));
    mcu.put(DATA, 0x34).unwrap();
    mcu.put(DATA + 1, 0x12).unwrap();
    assert_eq!((mcu.get(DATA), mcu.get(DATA + 1)), (0x34, 0x12));
}

#[test]
fn what_the_program_must_not_do_faults() {
    let program = avr_asm!(
        mcu = "attiny1614",
        "
            ldi r17, 0x9D
            in r18, 0x1D
            ldi r16, 3
            sts 0x1400, r16
            out 0x34, r17
            sts 0x1000, r18
            in r18, 0x1E
            cpi r18, 0
            breq store
            out 0x34, r17
            sts 0x1000, r18
        store:
            sts 0x1400, r16
            rjmp .-2
        "
    );
    for (first, then, text) in [
        (5, 0, "chip erase"),
        (7, 0, "UPDI"),
        (3, 3, "a command while the EEPROM is busy"),
        (3, 0, "a store to flash, the EEPROM or the user row while"),
    ] {
        let mut mcu = Bench::new(program);
        mcu.put(0x1D, first).unwrap();
        mcu.put(0x1E, then).unwrap();
        assert_fault(&mcu.fault(), "NVMCTRL", text);
    }
    let mut mcu = Bench::new(program);
    assert_fault(&mcu.put(INTCTRL, 1).unwrap_err(), "NVMCTRL", "before any command");
    mcu.put(0x1D, 3).unwrap();
    mcu.put(0x1E, 0).unwrap();
    mcu.run_for(12);
    assert_eq!(status(&mut mcu), EEBUSY);
    let fault = mcu.reset(Reset::External).and_then(|()| mcu.advance_to(Time::from_ms(1)));
    assert_fault(&of_u1(fault.unwrap_err()), "NVMCTRL", "a reset while");
}

/// DS40002345B tables 7-1 and 7-3: a page of an ATtiny3227's flash is 128
/// bytes.
#[test]
fn a_page_of_the_flash_of_32_kb_is_128_bytes() {
    let program = avr_asm!(
        mcu = "attiny3227",
        "
            ldi r16, 0x55
            sts 0x8400, r16
            sts 0x847F, r16
            ldi r17, 0x9D
            ldi r16, 3
            out 0x34, r17
            sts 0x1000, r16
            nop
            out 0x1C, r17
            rjmp .-2
        .org 0x3FF
            .fill 130, 1, 0
        "
    );
    let config = config_of_32_kb().fuse("SUT", 0).fuse("BOOTEND", 4).fuse("APPEND", 8);
    let mut mcu = Bench::with(config, program);
    run_to_mark(&mut mcu, 0x9D);
    let bytes = [0x83FF, 0x8400, 0x8401, 0x847E, 0x847F, 0x8480].map(|at| mcu.mem.peek(at));
    assert_eq!(bytes, [0, 0x55, 0xFF, 0xFF, 0x55, 0].map(Some));
}

/// DS40002345B table 7-3: a page of an ATtiny3227's EEPROM is 64 bytes. Its
/// user row has 32, half of one.
#[test]
fn a_page_of_the_eeprom_of_a_chip_of_32_kb_is_64_bytes() {
    let program = avr_asm!(
        mcu = "attiny3227",
        "
            lds r26, 0x1D
            lds r27, 0x1E
            ldi r16, 0x5A
            st X, r16
            lds r26, 0x1F
            st X, r16
            ldi r17, 0x9D
            ldi r16, 3
            out 0x34, r17
            sts 0x1000, r16
            nop
        1:  lds r18, 0x1002
            andi r18, 2
            brne 1b
            out 0x1C, r17
            rjmp .-2
        "
    );
    for (high, first, last) in [(0x14, 0x40, 0x7F), (0x13, 0x00, 0x1F)] {
        let mut mcu = Bench::with(config_of_32_kb(), program);
        mcu.set(&[(0x1D, first), (0x1E, high), (0x1F, last)]);
        run_to_mark(&mut mcu, 0x9D);
        for low in [first, last] {
            let addr = u16::from_be_bytes([high, low]);
            assert_eq!(mcu.mem.peek(addr), Some(0x5A), "{addr:#x}");
        }
    }
}

/// DS80000902F section 2.5.1: "In some cases, the reset value of NVMCTRL.CTRLA
/// will not be '0'." A program can only read it after a write. DS80000886C does
/// not have the erratum.
#[test]
fn with_the_erratum_a_read_of_ctrla_before_the_first_command_is_a_finding() {
    let read = avr_asm!(mcu = "attiny1627", "lds r18, 0x1000\n rjmp .-2");
    let error = Bench::two(read).run(100).unwrap_err().to_string();
    assert!(error.contains("erratum"), "{error}");
    let written = avr_asm!(
        mcu = "attiny1627",
        "ldi r16, 0x9D
        ldi r17, 4
        out 0x34, r16
        sts 0x1000, r17
        lds r18, 0x1000
        rjmp .-2"
    );
    let mut mcu = Bench::two(written);
    mcu.halt();
    assert_eq!(mcu.r(18), 4);
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert!(mcu.read(0x1000, Size::Byte).is_err(), "a reset has it anew");

    let mut mcu = Bench::new(avr_asm!(mcu = "attiny1614", "lds r18, 0x1000\n rjmp .-2"));
    mcu.halt();
    assert_eq!(mcu.r(18), 0);
}
