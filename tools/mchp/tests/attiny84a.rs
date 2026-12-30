//! Microsim's ATtiny84A against Microchip's simulator core for it: both run
//! the same program, and after every instruction the CPU state and the cycle
//! count must agree. At the end, so must SRAM.
//!
//! A disagreement is a mistake on one side. The datasheet, DS40002269A, decides
//! which.

use microsim_asm::avr_asm;
use microsim_avr::attiny84a::{Config, Standalone, device};
use microsim_core::FindingKind;
use microsim_core::param::Param;
use microsim_loader::{EM_AVR, elf_parse};
use microsim_mchp::{Model, Space};

/// `rjmp .`, which ends a program when interrupts are off.
const HALT: u16 = 0xCFFF;

/// DS40002269A figure 5-2: SRAM.
const RAM: std::ops::RangeInclusive<u16> = 0x0060..=0x025F;

#[derive(Debug, PartialEq, Eq)]
struct State {
    pc: u32,
    cycle: u64,
    sp: u16,
    sreg: u8,
    r: [u8; 32],
}

fn ours(mcu: &Standalone) -> State {
    State { pc: mcu.cpu.pc, cycle: mcu.cycles(), sp: mcu.cpu.sp, sreg: mcu.cpu.sreg, r: mcu.cpu.r }
}

fn theirs(model: &Model, offset: u64) -> State {
    State {
        pc: model.pc(),
        cycle: model.cycles().wrapping_sub(offset),
        sp: model.sp(),
        sreg: model.sreg(),
        r: model.registers(),
    }
}

/// Run the program `elf` on both until it halts, comparing after every step:
/// one instruction or one interrupt entry, once the side that is behind has
/// caught up. PA0 is at 2 V and PA1 at 1 V on ours, as Microchip's core has no
/// pins, and `r` sets registers before the start on both. Returns what the
/// first disagreement is, if there is one.
fn compare(elf: &[u8], r: &[(u8, u8)]) -> Result<(), String> {
    let segments = elf_parse(elf, EM_AVR).unwrap();
    let config = Config::new(device()).unprogram("CKDIV8").skip_start_up().params(Param::Typical);
    let mut mcu = Standalone::new(config).unwrap();
    for (pin, volts) in [("PA0", 2.0), ("PA1", 1.0)] {
        let (net, gnd) = (mcu.pad(pin).unwrap(), mcu.rails.gnd);
        mcu.sim.source_add(net, gnd, volts);
    }
    // The programs convert faster than a differential channel may, to be short.
    mcu.sim.allow(FindingKind::ClockFrequency);
    mcu.load(&segments).unwrap();
    let mut model = Model::attiny84a().unwrap();
    for segment in &segments {
        model.flash_load(segment.addr, &segment.data);
    }
    model.reset();
    for &(register, value) in r {
        mcu.cpu.r[usize::from(register)] = value;
        model.poke(Space::Data, register.into(), value);
    }
    let offset = model.cycles();
    let mut steps = 0;
    let mut before = ours(&mcu);
    loop {
        let (ours, theirs) = (ours(&mcu), theirs(&model, offset));
        if ours != theirs {
            return Err(format!(
                "step {steps} disagrees\nbefore:    {before:02x?}\nmicrosim:  {ours:02x?}\nmicrochip: {theirs:02x?}"
            ));
        }
        let opcode = mcu.mem.flash_word(ours.pc).unwrap();
        if opcode == HALT && ours.sreg & 0x80 == 0 {
            break;
        }
        before = ours;
        mcu.step().unwrap_or_else(|fault| panic!("step {steps}: Microsim faulted: {fault}"));
        // Microchip's core enters an interrupt in the same step as the
        // instruction before it. Whichever side is behind catches up.
        for _ in 0..1_000 {
            let theirs = model.cycles().wrapping_sub(offset);
            if theirs < mcu.cycles() {
                model.step();
            } else if mcu.cycles() < theirs {
                mcu.step().unwrap_or_else(|fault| panic!("step {steps}: {fault}"));
            } else {
                break;
            }
        }
        steps += 1;
    }
    for addr in RAM {
        let (ours, theirs) = (mcu.mem.peek(addr).unwrap(), model.peek(Space::Data, addr.into()));
        if ours != theirs {
            return Err(format!("SRAM differs at {addr:#06x}: {ours:#04x}, {theirs:#04x}"));
        }
    }
    Ok(())
}

/// Convert three times with ADMUX from r17 and ADPS 3, each r18 loops of 3
/// cycles after the one before, and poll ADSC.
const CONVERT: &[u8] = avr_asm!(
    mcu = "attiny84a",
    "
        ldi r16, 1 << ADEN | 3
        out ADCSRA, r16
        ldi r20, 3
    again:
        mov r19, r18
    wait:
        dec r19
        brne wait
        out ADMUX, r17
        sbi ADCSRA, ADSC
    poll:
        sbic ADCSRA, ADSC
        rjmp poll
        dec r20
        brne again
    halt:
        rjmp halt
    "
);

/// Table 16-1: conversions, single ended and differential, take the same cycles
/// whenever they start.
#[test]
fn conversions_take_as_long_as_in_microchips_core() {
    for admux in [0b10_0000, 0b00_1000] {
        for wait in 1..=24 {
            let result = compare(CONVERT, &[(17, admux), (18, wait)]);
            result.unwrap_or_else(|why| panic!("ADMUX {admux:#04x}, r18 {wait}: {why}"));
        }
    }
}

/// Section 16.13.1 has the conversion after a change of REFS take 25 cycles of
/// the ADC's clock. Microchip's core has it take 13, as any other.
#[test]
fn known_disagreement_the_conversion_after_a_change_of_refs() {
    let program = avr_asm!(
        mcu = "attiny84a",
        "
            ldi r16, 1 << MUX5
            out ADMUX, r16
            ldi r16, 1 << ADEN | 1 << ADSC | 3
            out ADCSRA, r16
        first:
            sbic ADCSRA, ADSC
            rjmp first
            ldi r16, 1 << REFS0 | 1 << MUX5
            out ADMUX, r16
            sbi ADCSRA, ADSC
        second:
            sbic ADCSRA, ADSC
            rjmp second
        halt:
            rjmp halt
        "
    );
    assert!(compare(program, &[]).is_err());
}

/// Timer/Counter0 in CTC mode and Timer/Counter1 in fast PWM mode, with their
/// interrupts, whose vectors are a word each (table 9-1).
#[test]
fn the_timers_interrupt_as_in_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny84a",
        "
            rjmp main
            .rept 5
            reti
            .endr
            rjmp tim1_compa
            reti
            rjmp tim1_ovf
            rjmp tim0_compa
            .rept 7
            reti
            .endr
        tim1_compa:
            inc r21
            in r24, TCNT0
            st X+, r24
            reti
        tim1_ovf:
            inc r22
            in r24, TCNT1L
            in r25, TCNT1H
            st X+, r24
            reti
        tim0_compa:
            inc r23
            in r24, TCNT0
            reti
        main:
            ldi r26, 0x60
            ldi r27, 0
            ldi r16, 37
            out OCR0A, r16
            ldi r16, 1 << WGM01
            out TCCR0A, r16
            ldi r16, 1 << OCIE0A
            sts TIMSK0, r16
            ldi r16, 1 << CS00
            out TCCR0B, r16
            ldi r16, 1 << WGM11
            out TCCR1A, r16
            ldi r16, 1 << WGM13 | 1 << WGM12
            out TCCR1B, r16
            ldi r16, 0
            out ICR1H, r16
            out OCR1AH, r16
            ldi r16, 200
            out ICR1L, r16
            ldi r16, 90
            out OCR1AL, r16
            ldi r16, 1 << OCIE1A | 1 << TOIE1
            out TIMSK1, r16
            ldi r16, 1 << WGM13 | 1 << WGM12 | 1 << CS10
            out TCCR1B, r16
            sei
        loop:
            in r18, TIFR0
            in r19, TIFR1
            cpi r22, 10
            brlo loop
            cli
        halt:
            rjmp halt
        "
    );
    compare(program, &[]).unwrap_or_else(|why| panic!("{why}"));
}

/// Section 18.9.1: SPMEN clears if no SPM comes "within four clock cycles", as
/// it does on the ATmega2560. Microchip's core has it read as set for a cycle
/// more.
#[test]
fn known_disagreement_spmen_reads_as_set_for_five_cycles() {
    let program = avr_asm!(
        mcu = "attiny84a",
        "
            ldi r16, 1 << SPMEN
            out SPMCSR, r16
            in r17, SPMCSR
            in r18, SPMCSR
            in r19, SPMCSR
            in r20, SPMCSR
            in r21, SPMCSR
        halt:
            rjmp halt
        "
    );
    let why = compare(program, &[]).unwrap_err();
    assert!(why.starts_with("step 7 disagrees"), "{why}");
}

/// Toggle USCK with PINA, 1 to 4 cycles apart, with PORTA6 on DI, and read
/// USISR and USIDR in the cycles after. Writes of both come at the cycle of a
/// clock too, and around it.
const EDGES: &[u8] = avr_asm!(
    mcu = "attiny84a",
    "
        ldi r16, 1 << 4 | 1 << 5 | 1 << 6
        out DDRA, r16
        out USICR, r17
        ldi r16, 0xA5
        out USIDR, r16
        ldi r16, 0x7D
        out USISR, r16
        ldi r16, 1 << 4
        ldi r18, 1 << 4 | 1 << 6
        out PINA, r18
        in r0, USISR
        in r1, USISR
        in r2, USISR
        in r3, USISR
        out PINA, r16
        in r4, USIDR
        in r5, USIDR
        in r6, USIDR
        in r7, USIDR
        out PINA, r16
        out PINA, r18
        in r8, USISR
        in r9, USIDR
        in r10, USISR
        in r11, USIDR
        out PINA, r16
        out USIDR, r16
        in r12, USIDR
        in r13, USISR
        out PINA, r16
        nop
        out USIDR, r16
        in r14, USIDR
        in r15, USISR
        out PINA, r16
        out USISR, r16
        in r19, USIDR
        in r20, USISR
        out PINA, r16
        nop
        out USISR, r16
        in r21, USISR
        in r22, USISR
    halt:
        rjmp halt
    "
);

/// An edge of USCK shifts, counts and sets its flags in the same cycle, also
/// where a write comes in that cycle.
#[test]
fn the_usi_follows_an_edge_of_usck_in_the_same_cycle_as_in_microchips_core() {
    for usicr in [0x18, 0x1C, 0x08, 0x0C] {
        let result = compare(EDGES, &[(17, usicr)]);
        result.unwrap_or_else(|why| panic!("USICR {usicr:#04x}: {why}"));
    }
}

/// Section 14.3.2's master as fast as it goes, with PORTA6 on DI.
const MASTER: &[u8] = avr_asm!(
    mcu = "attiny84a",
    "
        ldi r16, 1 << 4 | 1 << 5 | 1 << 6
        out DDRA, r16
        ldi r16, 0xA5
        out USIDR, r16
        ldi r16, 0xF0
        out USISR, r16
        out USICR, r17
        out USICR, r17
        out USICR, r17
        out USICR, r17
        sbi PORTA, 6
        out USICR, r17
        out USICR, r17
        out USICR, r17
        out USICR, r17
        out USICR, r17
        out USICR, r17
        out USICR, r17
        out USICR, r17
        cbi PORTA, 6
        out USICR, r17
        out USICR, r17
        out USICR, r17
        out USICR, r17
        in r1, USIDR
        in r2, USIDR
        in r3, USIDR
        in r4, USIDR
        in r5, PORTA
    halt:
        rjmp halt
    "
);

/// USITC toggles PORTA4 and counts at once, and the shift comes through the
/// pin.
#[test]
fn a_master_with_usitc_takes_as_long_as_in_microchips_core() {
    for usicr in [0b0001_1011, 0b0001_1111, 0b0001_1001] {
        let result = compare(MASTER, &[(17, usicr)]);
        result.unwrap_or_else(|why| panic!("USICR {usicr:#010b}: {why}"));
    }
}

/// Strobe with USICLK, with PORTA6 on DI, and read USIDR after each. r20 counts
/// the bits set of USISR but for USISIF.
const STROBES: &[u8] = avr_asm!(
    mcu = "attiny84a",
    "
        ldi r16, 1 << 6
        out DDRA, r16
        ldi r16, 0x7D
        out USISR, r16
        ldi r16, 1 << 4 | 1 << 1
        ldi r17, 1 << 6
        out USICR, r16
        in r0, USIDR
        out PINA, r17
        out USICR, r16
        in r1, USIDR
        out PINA, r17
        nop
        out USICR, r16
        in r2, USIDR
        sbic USISR, 0
        inc r20
        out PINA, r17
        nop
        nop
        out USICR, r16
        out USICR, r16
        in r3, USIDR
        sbic USISR, 0
        inc r20
        sbic USISR, 6
        inc r20
        sbi USICR, 1
        in r4, USIDR
        sbic USISR, 0
        inc r20
        in r5, USIBR
    halt:
        rjmp halt
    "
);

/// Section 14.5.1: the strobe shifts "during the same instruction cycle", with
/// DI "sampled the previous instruction cycle".
#[test]
fn usiclk_strobes_shift_as_in_microchips_core() {
    compare(STROBES, &[]).unwrap_or_else(|why| panic!("{why}"));
}

/// Shift by the compare matches A of Timer/Counter0 in CTC mode, with OCR0A
/// from r18 and CS02:0 from r19, reading USIDR and USISR without USISIF, and
/// take the overflow's interrupt.
const MATCHES: &[u8] = avr_asm!(
    mcu = "attiny84a",
    "
        rjmp start
        .org 16 * 2
        rjmp overflow
    start:
        ldi r16, lo8(0x025F)
        out SPL, r16
        ldi r16, hi8(0x025F)
        out SPH, r16
        ldi r20, 1 << 6
        out DDRA, r20
        ldi r16, 0x71
        out USIDR, r16
        out OCR0A, r18
        ldi r16, 1 << WGM01
        out TCCR0A, r16
        ldi r16, 0x78
        out USISR, r16
        ldi r16, 1 << 6 | 1 << 4 | 1 << 2
        out USICR, r16
        ldi r16, 1 << CS00
        out TCCR0B, r16
        sei
        in r0, USIDR
        in r1, USIDR
        in r2, USIDR
        in r3, USIDR
        in r4, USIDR
        in r5, USIDR
        out PINA, r20
        in r6, USIDR
        in r7, USIDR
        in r8, USIDR
        out PINA, r20
        in r9, USIDR
        in r10, USIDR
        sbic USISR, 0
        inc r23
        sbic USISR, 0
        inc r23
        sbic USISR, 1
        inc r23
    wait:
        sbrs r21, 0
        rjmp wait
        out TCCR0B, r24
        in r11, USIDR
        sbic USISR, 0
        inc r23
        in r13, USIDR
        in r14, USIBR
        cli
    halt:
        rjmp halt
    overflow:
        ldi r21, 1
        in r15, TCNT0
        in r22, USIDR
        out USISR, r20
        reti
    "
);

/// The matches clock the USI at the cycle OCF0A rises, whether it was set or
/// not.
#[test]
fn compare_matches_clock_the_usi_as_in_microchips_core() {
    for ocr0a in [1, 2, 3, 4, 7, 12] {
        let result = compare(MATCHES, &[(18, ocr0a)]);
        result.unwrap_or_else(|why| panic!("OCR0A {ocr0a}: {why}"));
    }
}

/// Read USIDR in a program that sets USICS1 and USICLK, and look at USICR.
const USICLK_READ: &[u8] = avr_asm!(
    mcu = "attiny84a",
    "
        ldi r16, 0x1A
        out USICR, r16
        in r0, USICR
    halt:
        rjmp halt
    "
);

/// Section 14.5.1 has USICLK "read as zero". In Microchip's core it reads as 1
/// once it selects the counter's clock.
#[test]
fn known_disagreement_usiclk_reads_as_zero() {
    let why = compare(USICLK_READ, &[]).unwrap_err();
    assert!(why.contains("r: [18,") && why.contains("r: [1a,"), "{why}");
}

/// Overflow the counter, read USIBR, and read USISR without USISIF.
const BUFFER_READ: &[u8] = avr_asm!(
    mcu = "attiny84a",
    "
        ldi r16, 0x0F
        out USISR, r16
        ldi r16, 1 << 1
        out USICR, r16
        in r0, USIBR
        in r16, USISR
        andi r16, 0x7F
    halt:
        rjmp halt
    "
);

/// Section 14.5.2: USIOIF "will only be cleared if a one is written to the
/// USIOIF bit". In Microchip's core a read of USIBR clears it too.
#[test]
fn known_disagreement_a_read_of_usibr_leaves_usioif_set() {
    let why = compare(BUFFER_READ, &[]).unwrap_err();
    assert!(why.contains("step 6 disagrees"), "{why}");
}

/// DS40002269A section 4.5: with a small data space "the SPH Register will not
/// be present", and section 5.5.2 has EEAR7 "always read zero" on the
/// ATtiny24A. In the core SPH reads as 0 and EEAR7 as written. Microsim faults
/// on SPH and has EEAR7 read as 0 (`avr/src/attiny24a_family/tests.rs`).
///
/// The core has EEAR8 read as 0 on the ATtiny44A and the bits of SP that its
/// SRAM does not need, which Microsim keeps as written.
#[test]
fn known_disagreement_registers_that_the_smaller_chips_do_not_have() {
    let chips = [
        (Model::attiny24a as fn() -> _, 0x00DF, 0x00FF, 0x00FF),
        (Model::attiny44a, 0x015F, 0x01FF, 0x00FF),
        (Model::attiny84a, 0x025F, 0x03FF, 0x01FF),
    ];
    for (model, ram_end, sp, eear) in chips {
        let mut model = model().unwrap();
        // ldi r16, 0xFF; out SPH, r16; out SPL, r16; out EEARH, r16;
        // out EEARL, r16; in r0, EEARL; in r1, EEARH; rjmp .
        let words = [0xEF0Fu16, 0xBF0E, 0xBF0D, 0xBB0F, 0xBB0E, 0xB20E, 0xB21F, HALT];
        let bytes: Vec<u8> = words.iter().flat_map(|word| word.to_le_bytes()).collect();
        model.flash_load(0, &bytes);
        model.reset();
        assert_eq!(model.sp(), ram_end);
        while model.pc() < 7 {
            model.step();
        }
        let r = [0, 1].map(|at| model.peek(Space::Data, at));
        assert_eq!((model.sp(), u16::from_le_bytes(r)), (sp, eear));
    }
}
