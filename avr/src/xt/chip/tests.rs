//! The ATtiny1614 as a whole: its memories, the protected registers, its
//! interrupts, sleep modes and resets. Section numbers are DS40002204A's.

use microsim_asm::avr_asm;
use microsim_core::chip::BuildError;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, Level};
use microsim_loader::{LoadError, Segment};

use super::*;
use crate::attiny1614;
use crate::xt::testing::{Bench, MAX_CYCLES, assert_fault, config, of_u1};

const IDLE: &[u8] = avr_asm!(mcu = "attiny1614", "rjmp .-2");

/// Toggle PB0 every 304 cycles.
const BLINK: &[u8] = avr_asm!(
    mcu = "attiny1614",
    "
        ldi r16, 1
        sts PORTB_DIRSET, r16
    blink:
        sts PORTB_OUTTGL, r16
        ldi r17, 100
    wait:
        dec r17
        brne wait
        rjmp blink
    "
);

/// A loop round of `DEC` and `BRNE` takes three cycles and the last one two,
/// and `STS`, `LDI` and `RJMP` take 2, 1 and 2: DS40002198B table 5-1.
#[test]
fn a_blinking_pin_has_the_period_of_its_loop() {
    let mut mcu = Bench::new(BLINK);
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
    let edges = mcu.edges("PB0");
    let toggles: Vec<_> = edges[edges.len() - 3..].windows(2).map(|e| e[1] - e[0]).collect();
    assert_eq!(toggles, [304, 304]);
}

/// Table 10-1: the oscillator runs at 20 MHz as shipped, and the prescaler
/// divides by 6. Section 6.10.4.3: FREQSEL chooses 16 MHz.
#[test]
fn the_chip_starts_at_the_oscillators_frequency_divided_by_6() {
    for (freqsel, hz) in [(2, 3_333_333), (1, 2_666_667)] {
        let mcu = Bench::with(config().fuse("FREQSEL", freqsel), IDLE);
        assert!(mcu.chip.clock().hz().abs_diff(hz) <= 1, "{}", mcu.chip.clock().hz());
    }
}

// ---- memories ----

/// Figure 6-1: SRAM ends at 0x3FFF, where the stack starts (section 8.7.2).
#[test]
fn the_stack_starts_at_the_end_of_sram() {
    let mut mcu = Bench::new(avr_asm!(mcu = "attiny1614", "ldi r16, 0x42\n push r16\n rjmp .-2"));
    mcu.halt();
    assert_eq!(mcu.mem.peek(0x3FFF), Some(0x42));
    assert_eq!(mcu.cpu.cpu.sp, 0x3FFE);
}

#[test]
fn a_read_of_sram_that_nothing_has_written_is_a_finding() {
    let program = avr_asm!(mcu = "attiny1614", "lds r16, 0x3800\n rjmp .-2");
    let fault = Bench::new(program).fault();
    let ComponentFault::Finding { kind, by, .. } = fault else { panic!("{fault}") };
    assert_eq!((kind, by), (FindingKind::UnwrittenMemory, BY));
    let mut mcu = Bench::new(program);
    mcu.sim.allow(FindingKind::UnwrittenMemory);
    mcu.halt();
}

/// Section 6.3: "The entire Flash memory is mapped in the memory space", from
/// 0x8000 (figure 6-1). An erased byte reads as 0xFF.
#[test]
fn flash_is_in_the_data_space_from_0x8000() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "lds r16, 0x8000 + value\n lds r17, 0xBFFF\n rjmp .-2\n value: .byte 0x5A, 0"
    ));
    mcu.halt();
    assert_eq!((mcu.r(16), mcu.r(17)), (0x5A, 0xFF));
}

#[test]
fn an_address_that_nothing_has_faults() {
    for (program, addr) in [
        (avr_asm!(mcu = "attiny1614", "lds r16, 0x37FF\n rjmp .-2"), 0x37FF),
        (avr_asm!(mcu = "attiny1614", "lds r16, 0x7FFF\n rjmp .-2"), 0x7FFF),
        (avr_asm!(mcu = "attiny1614", "lds r16, 0xC000\n rjmp .-2"), 0xC000),
    ] {
        assert_eq!(Bench::new(program).fault(), ComponentFault::BadDataAddress { addr });
    }
}

/// Section 6.10.4: the fuses from 0x1280 as shipped, and the lock byte after
/// them at 0x128A. Tables 6-9 to 6-17.
#[test]
fn the_program_reads_the_fuses_as_shipped() {
    let mut mcu = Bench::new(IDLE);
    let fuses = [0, 1, 2, 4, 5, 6, 7, 8, 0xA].map(|offset| mcu.get(0x1280 + offset));
    assert_eq!(fuses, [0x00, 0x00, 0x02, 0x00, 0xC4, 0x07, 0x00, 0x00, 0xC5]);
}

#[test]
fn a_read_of_a_reserved_fuse_faults() {
    let mut mcu = Bench::new(avr_asm!(mcu = "attiny1614", "lds r16, 0x1283\n rjmp .-2"));
    assert_eq!(mcu.fault(), ComponentFault::Undefined { what: "a read of a reserved fuse" });
}

/// Section 6.10.3: the fuses "can only be programmed or cleared by the UPDI".
#[test]
fn a_write_to_a_fuse_faults() {
    let mut fuse = Bench::new(avr_asm!(mcu = "attiny1614", "sts 0x1280, r16\n rjmp .-2"));
    assert!(matches!(fuse.fault(), ComponentFault::Undefined { .. }));
}

/// Where avr-gcc links the sections. The signature is that of section 6.10.2.1
/// in the order of `<avr/signature.h>`. The linker script has a region for the
/// user row, and leaves it to the linker's caller to put a section there.
#[test]
fn an_elf_file_puts_its_sections_into_their_memories() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "
            .section .eeprom, \"a\", @progbits
            .byte 0x11, 0x22
            .section .lock, \"a\", @progbits
            .byte 0x5C
            .section .signature, \"a\", @progbits
            .byte SIGNATURE_2, SIGNATURE_1, SIGNATURE_0
            .text
            rjmp .-2
        "
    ));
    mcu.load(&[Segment { addr: 0x85_0000, data: vec![0x33] }]).unwrap();
    let read = [0x1400, 0x1401, 0x1402, 0x1300, 0x128A].map(|addr| mcu.get(addr));
    assert_eq!(read, [0x11, 0x22, 0xFF, 0x33, 0x5C]);
}

/// The fuses of a chip come from its config. An ELF file with others is
/// refused, and nothing of it is loaded. The bits that no fuse has do not
/// count.
#[test]
fn an_elf_file_whose_fuses_differ_from_the_chips_is_refused() {
    let segment = |addr, data: &[u8]| Segment { addr, data: data.to_vec() };
    let mut mcu = Standalone::new(config()).unwrap();
    // OSCCFG is 0x02 as shipped, and its bits 2 to 6 are reserved.
    assert_eq!(mcu.load(&[segment(0x82_0002, &[0x7E])]), Ok(()));
    let refused = mcu.load(&[segment(0, &[1, 2]), segment(0x82_0002, &[0x01])]).unwrap_err();
    assert!(refused.to_string().contains("fuse OSCCFG is 0x01"), "{refused}");
    assert_eq!(mcu.mem.peek(0x8000), Some(0xFF));
    let other = mcu.load(&[segment(0x84_0000, &[0x0F, 0x95, 0x1E])]).unwrap_err();
    assert!(other.to_string().contains("0F 95 1E"), "{other}");
    for (addr, len) in [(0x4000, 1), (0x81_00FF, 2), (0x82_000A, 2), (0x83_0000, 2), (0x86_0000, 1)]
    {
        assert_eq!(
            mcu.load(&[segment(addr, &vec![0; len])]),
            Err(LoadError::OutOfRange { addr, len })
        );
    }
}

/// DS80000887C section 2.2.2: "An ST/STD/STS instruction to address ≥ 64
/// followed by an ST/STD instruction to address < 64 or SLPCTRL.CTRLA register
/// will cause loss of the last write". A NOP or OUT is the way around it.
#[test]
fn a_store_to_a_low_address_right_after_another_is_lost() {
    // Each stores to SRAM at Z and then r16 to GPIOR0 or SLPCTRL.CTRLA.
    let second = |elf: &[u8], addr, erratum| {
        let config = if erratum { config().with(Erratum::LostWrite) } else { config() };
        let mut mcu = Bench::with(config, elf);
        let first = mcu.run(MAX_CYCLES);
        mcu.sim.allow(FindingKind::Erratum);
        mcu.halt();
        (first.is_ok(), mcu.get(addr))
    };
    let st = avr_asm!(
        mcu = "attiny1614",
        "ldi r16, 5\n ldi r30, 0\n ldi r31, 0x39\n ldi r28, 0x1C\n ldi r29, 0
        st Z, r16\n st Y, r16\n rjmp .-2"
    );
    let std = avr_asm!(
        mcu = "attiny1614",
        "ldi r16, 5\n ldi r28, 0x1C\n ldi r29, 0
        sts 0x3900, r16\n std Y+0x34, r16\n rjmp .-2"
    );
    for (elf, addr) in [(st, 0x1C), (std, 0x50)] {
        assert_eq!(second(elf, addr, false), (true, 5));
        assert_eq!(second(elf, addr, true), (false, 0));
    }
    let nop = avr_asm!(
        mcu = "attiny1614",
        "ldi r16, 5\n ldi r30, 0\n ldi r31, 0x39\n ldi r28, 0x1C\n ldi r29, 0
        st Z, r16\n nop\n st Y, r16\n rjmp .-2"
    );
    let out =
        avr_asm!(mcu = "attiny1614", "ldi r16, 5\n sts 0x3900, r16\n out 0x1C, r16\n rjmp .-2");
    let sts =
        avr_asm!(mcu = "attiny1614", "ldi r16, 5\n sts 0x3900, r16\n sts 0x1C, r16\n rjmp .-2");
    for elf in [nop, out, sts] {
        assert_eq!(second(elf, 0x1C, true), (true, 5));
    }
}

// ---- identity ----

/// Sections 6.10.2.1 and 7.3.2.1: the device ID, and the revision, which is
/// 0x01 for B. DS80000886C has the revisions A and B.
#[test]
fn the_chip_reads_its_identity() {
    let mut mcu = Bench::with(config().unique_id(b"0123456789").unwrap(), IDLE);
    let read: Vec<_> = (0x1100..0x110D).map(|addr| mcu.get(addr)).collect();
    assert_eq!(read[..3], [0x1E, 0x94, 0x22]);
    assert_eq!(&read[3..], b"0123456789");
    assert_eq!(mcu.get(0x0F01), 1);
    let mut old = Bench::with(config().revision("A").unwrap(), IDLE);
    assert_eq!(old.get(0x0F01), 0);
    assert_eq!(old.get(0x1103), SERIAL[0]);
}

/// Section 6.10.1: what production measured of the oscillators and the supply
/// is different in every chip. So is the calibration of the temperature
/// sensor, but the model has one.
#[test]
fn a_calibration_value_in_the_signature_row_faults() {
    let program = avr_asm!(mcu = "attiny1614", "lds r16, SIGROW_OSC20ERR3V\n rjmp .-2");
    assert_fault(&Bench::new(program).fault(), "SIGROW", "what production measured");
}

#[test]
fn a_config_refuses_what_the_part_does_not_have() {
    let text = |error: SetupError| error.to_string();
    let new = || Config::new(attiny1614::device());
    assert!(text(new().revision("C").unwrap_err()).contains("ATtiny1614-SSN"));
    assert!(text(new().unique_id(&[0; 12]).unwrap_err()).contains("10 bytes, not 12"));
    assert!(text(new().fuse_set("CKDIV8", 0).unwrap_err()).contains("CKDIV8"));
    assert!(text(new().fuse_set("SUT", 8).unwrap_err()).contains("SUT"));
    assert!(new().param("tWUP", Param::Typical).is_err());
}

/// Section 6.10.4: SUT is in SYSCFG1's bits 2 to 0, and reads as 7 when
/// shipped.
#[test]
fn a_fuse_is_set_by_its_name_or_with_its_byte() {
    let config = config().fuse("SUT", 3);
    assert_eq!((config.fuse_value("SYSCFG1"), config.fuse_value("SUT")), (3, 3));
    let config = config.fuse("SYSCFG0", 0xC5).fuse("RSTPINCFG", 2);
    assert_eq!(config.fuse_value("SYSCFG0"), 0xC9);
}

/// Section 6.8: the general purpose I/O registers hold what is written to them.
#[test]
fn the_general_purpose_registers_hold_what_is_written() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "ldi r16, 0x5A\n out GPIOR2, r16\n sbi GPIOR2, 0\n in r17, GPIOR2\n rjmp .-2"
    ));
    mcu.halt();
    assert_eq!(mcu.r(17), 0x5B);
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(mcu.get(0x1E), 0);
}

/// Section 15.3: PORTMUX holds the pins of the peripherals and the event
/// outputs.
#[test]
fn portmux_holds_its_settings() {
    let mut mcu = Bench::new(IDLE);
    for (offset, value) in [(0, 0x37), (1, 0x15), (2, 0x3F), (3, 0x03)] {
        mcu.put(0x0200 + offset, value).unwrap();
        assert_eq!(mcu.get(0x0200 + offset), value);
    }
}

// ---- configuration change protection ----

/// Section 10.3.5: a write "without following the appropriate CCP unlock
/// sequence leaves the protected register unchanged". The sequence allows a
/// write "within four CPU instructions".
#[test]
fn a_protected_register_changes_only_after_ccp() {
    let unprotected =
        avr_asm!(mcu = "attiny1614", "ldi r17, 0\n sts CLKCTRL_MCLKCTRLB, r17\n rjmp .-2");
    let in_time = avr_asm!(
        mcu = "attiny1614",
        "ldi r16, 0xD8\n ldi r17, 0\n out CCP, r16\n nop\n nop\n nop\n\
         sts CLKCTRL_MCLKCTRLB, r17\n rjmp .-2"
    );
    let late = avr_asm!(
        mcu = "attiny1614",
        "ldi r16, 0xD8\n ldi r17, 0\n out CCP, r16\n nop\n nop\n nop\n nop\n\
         sts CLKCTRL_MCLKCTRLB, r17\n rjmp .-2"
    );
    let program_memory = avr_asm!(
        mcu = "attiny1614",
        "ldi r16, 0x9D\n ldi r17, 0\n out CCP, r16\n sts CLKCTRL_MCLKCTRLB, r17\n rjmp .-2"
    );
    for (program, expected) in
        [(unprotected, 0x11), (in_time, 0x00), (late, 0x11), (program_memory, 0x11)]
    {
        let mut mcu = Bench::new(program);
        mcu.halt();
        assert_eq!(mcu.get(0x0061), expected);
    }
}

/// Table 13-3: of CPUINT.CTRLA, CCP protects IVSEL and CVT. LVL0RR changes
/// without it.
#[test]
fn ccp_protects_two_bits_of_the_interrupt_controllers_control_register() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "ldi r17, 0x41\n sts CPUINT_CTRLA, r17\n lds r18, CPUINT_CTRLA\n\
         ldi r16, 0xD8\n ldi r17, 0x40\n out CCP, r16\n sts CPUINT_CTRLA, r17\n\
         lds r19, CPUINT_CTRLA\n ldi r17, 0\n sts CPUINT_CTRLA, r17\n lds r20, CPUINT_CTRLA\n\
         rjmp .-2"
    ));
    mcu.halt();
    assert_eq!([18, 19, 20].map(|register| mcu.r(register)), [0x01, 0x40, 0x40]);
}

/// Section 12.3.2.1.3: "The Reset will take place immediately after the bit is
/// written". Section 12.5.1: SWRF tells of it, beside PORF, which stays.
#[test]
fn a_software_reset_restarts_the_program() {
    let program = avr_asm!(
        mcu = "attiny1614",
        "
            lds r18, RSTCTRL_RSTFR
            sbrc r18, 4
            rjmp .-2
            ldi r16, 0xD8
            ldi r17, 1
            out CCP, r16
            sts RSTCTRL_SWRR, r17
            ldi r19, 1
            rjmp .-2
        "
    );
    let mut mcu = Bench::with(config().fuse("SUT", 0), program);
    mcu.sim.allow(FindingKind::UnwrittenMemory);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!(mcu.r(18), 0x11);
    assert_eq!(mcu.chip.last_reset().map(|(cause, _)| cause), Some(Reset::Software));
}

// ---- interrupts ----

/// A program that takes PORTA's interrupt, vector 3 of table 7-2, for both
/// edges of PA1, and sets PB0 in its handler.
const ON_PA1: &[u8] = avr_asm!(
    mcu = "attiny1614",
    "
        jmp start
        .org 12
        jmp handler
        .org 0x80
    start:
        ldi r16, 1
        sts PORTA_PIN1CTRL, r16
        out VPORTB_DIR, r16
        sei
        .rept 200
        nop
        .endr
        rjmp .-2
    handler:
        sbi VPORTB_OUT, 0
        ldi r16, 0xFF
        out VPORTA_INTFLAGS, r16
        reti
    "
);

/// Table 13-1: "Finish ongoing instruction" takes one cycle at least, "Store PC
/// to stack" two and "Jump to interrupt handler" three.
///
/// The edge is before the clock edge e, which samples it. IN has it in cycle e
/// + 1 and the flag is set in e + 2, so SBI runs in e + 8 and its edge is e +
/// 9.
#[test]
fn an_interrupt_handler_starts_six_cycles_after_the_flag() {
    let mut mcu = Bench::new(ON_PA1);
    mcu.pin("PA1", Drive::Low);
    let edge = 101;
    // Just before the edge.
    let time = mcu.time_of_cycle(edge) - Time::from_ns(1);
    mcu.pin_from("PA1", Drive::High, time);
    mcu.halt();
    assert_eq!(mcu.edges("PB0").last(), Some(&(edge + 9)));
}

/// Section 13.3.2.2: entering a handler leaves I as it is, so the handler's
/// RETI is what lets the next in: STATUS.LVL0EX is set while it runs.
#[test]
fn a_handler_runs_with_i_set_and_its_level_in_status() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "
            jmp start
            .org 12
            jmp handler
            .org 0x80
        start:
            ldi r16, 5
            sts PORTA_PIN1CTRL, r16
            sei
            nop
            nop
            nop
            nop
            nop
            nop
            lds r20, CPUINT_STATUS
            rjmp .-2
        handler:
            in r17, SREG
            lds r18, CPUINT_STATUS
            ldi r16, 0
            sts PORTA_PIN1CTRL, r16
            reti
        "
    ));
    mcu.pin("PA1", Drive::Low);
    mcu.halt();
    assert_eq!((mcu.r(17) >> 7, mcu.r(18), mcu.r(20)), (1, 1, 0));
}

/// Section 13.3.2.5: after a reset the vectors are where the application
/// section starts, which BOOTEND puts at 256 bytes a step (section 6.10.4.8),
/// and with IVSEL at the start of the boot section.
#[test]
fn the_vectors_are_where_the_application_section_starts() {
    let program = avr_asm!(
        mcu = "attiny1614",
        "
            jmp start
            .org 12
            ldi r20, 1
            rjmp .-2
            .org 0x80
        start:
            ldi r16, 0xD8
            out CCP, r16
            sts CPUINT_CTRLA, r0
            ldi r16, 5
            sts PORTA_PIN1CTRL, r16
            sei
            rjmp .-2
            .org 0x200 + 12
            ldi r20, 2
            rjmp .-2
        "
    );
    for (ivsel, expected) in [(0x00, 2), (0x40, 1)] {
        let mut mcu = Bench::with(config().fuse("BOOTEND", 2), program);
        let id = mcu.id;
        mcu.sim.get_mut(id).cpu.cpu.r[0] = ivsel;
        mcu.pin("PA1", Drive::Low);
        mcu.halt();
        assert_eq!(mcu.r(20), expected);
    }
}

// ---- sleep ----

/// Sleep in the mode that r0 has for SLPCTRL.CTRLA, until an edge of PA2, a
/// fully asynchronous pin, and mark the wake-up on PB0 in the handler and on
/// PB1 after SLEEP.
const SLEEPER: &[u8] = avr_asm!(
    mcu = "attiny1614",
    "
        jmp start
        .org 12
        jmp handler
        .org 0x80
    start:
        ldi r16, 1
        sts PORTA_PIN2CTRL, r16
        ldi r16, 3
        out VPORTB_DIR, r16
        sts SLPCTRL_CTRLA, r0
        sei
        sleep
        sbi VPORTB_OUT, 1
        rjmp .-2
    handler:
        sbi VPORTB_OUT, 0
        ldi r16, 0xFF
        out VPORTA_INTFLAGS, r16
        reti
    "
);

/// The [`SLEEPER`] of `config` in the mode of `ctrla`, asleep, with PA2 to rise
/// at the cycle 1000.
fn sleeper(config: Config, ctrla: u8) -> Bench {
    let mut mcu = Bench::with(config, SLEEPER);
    let id = mcu.id;
    mcu.sim.get_mut(id).cpu.cpu.r[0] = ctrla;
    mcu.pin("PA2", Drive::Low);
    mcu.pin_at("PA2", Drive::High, 1000);
    mcu.run_to(990);
    mcu
}

/// How often the pin `name` went high.
fn high(mcu: &Bench, name: &str) -> usize {
    let history = mcu.nets().history(mcu.pad(name).unwrap());
    history.iter().filter(|(_, level)| *level == Level::High).count()
}

/// Section 11.3.2.1: in idle mode the peripherals run on. Section 13.3.2.3:
/// "the interrupt execution response time is increased by five clock cycles".
/// The edge is in the clock's edge 1000, which 1001 is the first to sample, so
/// awake SBI's edge would be 1010.
#[test]
fn an_interrupt_from_idle_mode_takes_five_cycles_more() {
    let mut mcu = sleeper(config(), 0x01);
    assert!(mcu.sleeps());
    mcu.halt();
    assert_eq!(mcu.edges("PB0").last(), Some(&(1010 + 5)));
    assert_eq!(high(&mcu, "PB1"), 1);
}

/// Section 11.5.1: without SEN, SLEEP does nothing.
#[test]
fn sleep_without_sen_goes_on() {
    let mcu = sleeper(config(), 0x04);
    assert!(!mcu.sleeps());
    assert_eq!(high(&mcu, "PB1"), 1);
}

/// Section 11.3.2.2: the start-up time of the main clock's oscillator, tSTART
/// (table 36-13) with four of its cycles (section 10.3.4.1.1), comes before the
/// interrupt response of six cycles and the jump.
#[test]
fn a_wake_up_from_standby_and_power_down_mode_starts_the_oscillator() {
    for ctrla in [0x03, 0x05] {
        let mut mcu = sleeper(config(), ctrla);
        assert!(mcu.sleeps());
        mcu.halt();
        let clock = mcu.chip.clock();
        let start_up = mcu.changed("PB0") - clock.time_of_edge(1000);
        // The oscillator takes 8 us and 4 of its cycles, and the edge of the
        // clock after that is at most 300 ns later.
        let response = clock.time_of_edge(1000 + 11) - clock.time_of_edge(1000);
        let ready = Time::from_ns(8_200);
        assert!(start_up >= ready + response, "{start_up:?}");
        assert!(start_up <= ready + response + Time::from_ns(601), "{start_up:?}");
    }
}

/// Section 17.5.1: with ACTIVE at 3, "Execution is halted at wake-up until BOD
/// is running", 40 us (table 36-10).
#[test]
fn the_wake_up_waits_for_the_brown_out_detector_if_told() {
    let config = config().fuse("ACTIVE", 3).fuse("LVL", 0);
    let mut mcu = sleeper(config, 0x05);
    mcu.halt();
    let woke = mcu.changed("PB0");
    let after = woke - mcu.time_of_cycle(1000);
    assert!(after > Time::from_us(40) && after < Time::from_us(43), "{after:?}");
}

/// No document says whether an interrupt that the CPU cannot take wakes it.
#[test]
fn a_wake_up_with_interrupts_disabled_faults() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "ldi r16, 5\n sts PORTA_PIN1CTRL, r16\n ldi r16, 1\n sts SLPCTRL_CTRLA, r16\n sleep\n\
         rjmp .-2"
    ));
    mcu.pin("PA1", Drive::Low);
    let ComponentFault::Unmodelled { what } = mcu.fault() else { panic!() };
    assert!(what.contains("I is clear"), "{what}");
}

/// Section 11.5.1: SMODE's value 3 is reserved.
#[test]
fn a_reserved_sleep_mode_faults() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "ldi r16, 7\n sts SLPCTRL_CTRLA, r16\n sleep\n rjmp .-2"
    ));
    assert_fault(&mcu.fault(), "SLPCTRL", "SMODE");
}

// ---- resets ----

/// Table 36-6: tWAKEUP is 200 us. Section 6.10.4.6: SUT adds 0 to 64 ms.
#[test]
fn the_chip_starts_after_t_wakeup_and_sut() {
    for (sut, ms) in [(0, 0), (1, 1), (2, 2), (3, 4), (4, 8), (5, 16), (6, 32), (7, 64)] {
        let config = Config::new(attiny1614::device()).params(Param::Typical).fuse("SUT", sut);
        let program = avr_asm!(mcu = "attiny1614", "sbi VPORTB_DIR, 0\n rjmp .-2");
        let mut mcu = Bench::with(config, program);
        assert_eq!(mcu.run_until(Time::from_ms(100)), Ok(Stop::Halted));
        let history = mcu.nets().history(mcu.pad("PB0").unwrap());
        let started = history.iter().find(|(_, level)| *level == Level::Low).unwrap().0;
        let expected = Time::from_us(200) + Time::from_ms(ms);
        assert!(started >= expected, "SUT {sut}: {started:?}");
        assert!(started - expected < Time::from_us(1), "SUT {sut}: {started:?}");
    }
}

/// Section 6.10.4.5: RSTPINCFG = 2 makes PA0 the RESET pin. Section 12.3.2.1.4:
/// "The device will stay in Reset until RESET is high again."
#[test]
fn the_reset_pin_resets_the_chip_if_the_fuse_says_so() {
    let program = avr_asm!(mcu = "attiny1614", "lds r18, RSTCTRL_RSTFR\n rjmp .-2");
    let config = Config::new(attiny1614::device()).params(Param::Typical);
    let config = config.fuse("SUT", 0).fuse("RSTPINCFG", 2);
    let mut mcu = Bench::with(config, program);
    mcu.pin_from("PA0", Drive::Low, Time::from_ms(1));
    mcu.pin_from("PA0", Drive::HighZ, Time::from_ms(2));
    assert_eq!(mcu.advance_to(Time::from_us(1500)), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset());
    // Its pull-up takes it high. It stays in reset for tWAKEUP from there.
    assert_eq!(mcu.advance_to(Time::from_us(2199)), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcu.advance_to(Time::from_us(2300)), Ok(Stop::Deadline));
    assert_eq!(mcu.r(18), 0x05);
}

/// Section 12.5.1: after a power-on reset "only the POR flag is set", and
/// writing 1 to a flag clears it.
#[test]
fn the_reset_flags_tell_the_causes_and_clear() {
    let mut mcu = Bench::new(IDLE);
    mcu.halt();
    assert_eq!(mcu.get(0x40), 0x01);
    mcu.put(0x40, 0x01).unwrap();
    assert_eq!(mcu.get(0x40), 0x00);
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(mcu.get(0x40), 0x04);
}

/// Section 12.3.2.1.2: the brown-out detector holds the chip in reset while VDD
/// is below its level, 2.6 V with LVL = 2 (table 36-10).
#[test]
fn a_brown_out_resets_the_chip() {
    let program = avr_asm!(mcu = "attiny1614", "lds r18, RSTCTRL_RSTFR\n rjmp .-2");
    let config = config().fuse("SUT", 0).fuse("ACTIVE", 1).fuse("LVL", 2);
    let mut mcu = Bench::with(config, program);
    mcu.halt();
    assert_eq!(mcu.r(18), 0x01);
    mcu.volts_set(2.4);
    assert_eq!(mcu.advance_to(Time::from_ms(1)), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset());
    mcu.volts_set(3.3);
    assert_eq!(mcu.advance_to(Time::from_ms(2)), Ok(Stop::Deadline));
    assert_eq!(mcu.r(18), 0x03);
}

// ---- what is not built ----

/// The fuses that ask for what is not modelled, or is reserved.
#[test]
fn a_chip_whose_fuses_cannot_run_is_not_built() {
    for (fuse, value, why) in [
        ("WDTCFG", 0x0C, "reserved"),
        ("FREQSEL", 0, "reserved"),
        ("RSTPINCFG", 3, "reserved"),
        ("LVL", 1, "reserved"),
        ("SLEEP", 3, "reserved"),
        ("ACTIVE", 2, "sampled"),
        ("SLEEP", 2, "sampled"),
        ("SLEEP", 1, "in sleep alone"),
        // DS80000886C section 2.2.1.
        ("OSCLOCK", 1, "uncalibrated"),
    ] {
        let Err(error) = Standalone::new(config().fuse(fuse, value)) else { panic!("{fuse}") };
        let BuildError::Config { why: found, .. } = &error else { panic!("{error}") };
        assert!(found.contains(why), "{fuse} = {value}: {found}");
    }
}

#[test]
fn a_debugger_writes_sram_and_no_other_memory() {
    let mut mcu = Bench::new(IDLE);
    assert_eq!(mcu.write(0x3800, Size::Half, 0x1234), Ok(()));
    assert_eq!((mcu.get(0x3800), mcu.get(0x3801)), (0x34, 0x12));
    let fault = of_u1(mcu.write(0x8000, Size::Byte, 0).unwrap_err());
    assert!(matches!(fault, ComponentFault::Unmodelled { .. }));
}
