//! DIDR0, DIDR1 and DIDR2 on the chips that have them, with the pins held high
//! by their pull-ups.

use microsim_asm::avr_asm;
use microsim_core::peripheral::Reset;
use microsim_core::{Fault, PeripheralFault};

use crate::testing::{
    Board, crystal_for, elf_load, elf_load_for, in_peripheral, in_u1, run_to_halt,
};
use crate::{atmega16u2, atmega2560};

/// Write DIDR0, DIDR1 and DIDR2 from r16 to r18 with the pull-ups of PF, PK,
/// PE2 and PE3 on. Read them back into r3 to r5, and PINF, PINE and PINK into
/// r0 to r2. Then clear them and read the pins into r6 to r8.
const ATMEGA2560: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        ldi r20, 0xFF
        out PORTF, r20
        sts PORTK, r20
        ldi r20, 0x0C
        out PORTE, r20
        nop
        sts DIDR0, r16
        sts DIDR1, r17
        sts DIDR2, r18
        nop
        in r0, PINF
        in r1, PINE
        lds r2, PINK
        lds r3, DIDR0
        lds r4, DIDR1
        lds r5, DIDR2
        ldi r20, 0
        sts DIDR0, r20
        sts DIDR1, r20
        sts DIDR2, r20
        nop
        in r6, PINF
        in r7, PINE
        lds r8, PINK
    halt:
        rjmp halt
    "
);

/// The pins with their DIDRn as `didr`, what the registers read as, and the
/// pins once they are clear.
fn on_the_atmega2560(didr: [u8; 3]) -> [[u8; 3]; 3] {
    let board = crystal_for(atmega2560::device(), 16_000_000).unprogram("JTAGEN");
    let mut mcu = elf_load_for(board, ATMEGA2560);
    mcu.cpu.r[16..19].copy_from_slice(&didr);
    run_to_halt(&mut mcu);
    let r = &mcu.cpu.r;
    [[r[0], r[1], r[2]], [r[3], r[4], r[5]], [r[6], r[7], r[8]]]
}

fn atmega16u2() -> Board {
    let board = Board::new(atmega16u2::device()).crystal(16_000_000).unprogram("CKDIV8");
    board.fuse("CKSEL", 0b1111).fuse("SUT", 0b11).skip_start_up()
}

/// DS40002211A sections 26.8.6, 25.2.3 and 26.8.7: "The corresponding PIN
/// Register bit will always read as zero when this bit is set." DIDR0 has ADC0
/// to ADC7 on port F, DIDR1 AIN0 and AIN1 on PE2 and PE3, and DIDR2 ADC8 to
/// ADC15 on port K. Each bit reads back, and disables its own pin alone.
#[test]
fn a_pin_whose_digital_input_is_disabled_reads_as_zero() {
    let high = [0xFF, 0x0C, 0xFF];
    for bit in (0..8).map(|bit| 1 << bit) {
        let expected = [[!bit, 0x0C, 0xFF], [bit, 0, 0], high];
        assert_eq!(on_the_atmega2560([bit, 0, 0]), expected, "DIDR0 {bit:#x}");
        let expected = [[0xFF, 0x0C, !bit], [0, 0, bit], high];
        assert_eq!(on_the_atmega2560([0, 0, bit]), expected, "DIDR2 {bit:#x}");
    }
    assert_eq!(on_the_atmega2560([0, 1, 0]), [[0xFF, 0x08, 0xFF], [0, 1, 0], high]);
    assert_eq!(on_the_atmega2560([0, 2, 0]), [[0xFF, 0x04, 0xFF], [0, 2, 0], high]);
}

/// DS40002211A section 25.2.3: bits 7 to 2 of DIDR1 are "unused bits in the
/// ATmega640/1280/1281/2560/2561, and will always read as zero".
#[test]
fn the_reserved_bits_of_didr1_read_as_zero() {
    let [pins, registers, _] = on_the_atmega2560([0, 0xFF, 0]);
    assert_eq!((pins, registers), ([0xFF, 0, 0xFF], [0, 3, 0]));
}

/// DS40002061B sections 24.9.5 and 23.3.3: DIDR0 has ADC0 to ADC5, on port C,
/// and its bits 7 and 6 only read as zero. DIDR1 has AIN0 on PD6 and AIN1 on
/// PD7.
#[test]
fn the_atmega328p_disables_adc0_to_adc5_and_ain0_and_ain1() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r20, 0xFF
            out PORTC, r20
            out PORTD, r20
            nop
            sts DIDR0, r20
            nop
            in r0, PINC
            in r1, PIND
            sts DIDR1, r20
            nop
            in r2, PIND
            lds r3, DIDR0
            lds r4, DIDR1
        halt:
            rjmp halt
        "
    ));
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[..5], [0, 0xFF, 0x3F, 0x3F, 0x03]);
}

/// Atmel-7799E section 22.2.3: DIDR1 has AIN0 to AIN6, which are PD1, PD2, PC2
/// and PD4 to PD7 (figure 1-1).
#[test]
fn the_atmega16u2_disables_ain0_to_ain6() {
    let program = avr_asm!(
        mcu = "atmega16u2",
        "
            ldi r20, 0xFF
            out PORTC, r20
            out PORTD, r20
            nop
            sts DIDR1, r16
            nop
            in r0, PINC
            in r1, PIND
            lds r2, DIDR1
        halt:
            rjmp halt
        "
    );
    let read = |didr1| {
        let mut mcu = elf_load_for(atmega16u2(), program);
        mcu.cpu.r[16] = didr1;
        run_to_halt(&mut mcu);
        [mcu.cpu.r[0] & 1 << 2, mcu.cpu.r[1], mcu.cpu.r[2]]
    };
    let on_port_d = [1, 2, 4, 5, 6, 7].map(|bit| !(1_u8 << bit));
    for (didr1, pind) in [0, 1, 3, 4, 5, 6].into_iter().zip(on_port_d) {
        assert_eq!(read(1 << didr1), [1 << 2, pind, 1 << didr1]);
    }
    assert_eq!(read(1 << 2), [0, 0xFF, 1 << 2], "PC2");
    assert_eq!(read(0xFF), [0, 0b1001, 0x7F], "bit 7 is reserved");
}

/// Atmel-7799E section 22.2.3: the digital input buffer is disabled, not PINx
/// alone. T0 is on PD7 with AIN6, and does not count what the pin does.
#[test]
fn a_timer_does_not_count_on_a_disabled_input() {
    let program = avr_asm!(
        mcu = "atmega16u2",
        "
            sbi DDRD, 7
            sts DIDR1, r16
            ldi r20, (1 << CS02) | (1 << CS01) | (1 << CS00)
            out TCCR0B, r20
            .rept 6
            sbi PIND, 7
            nop
            nop
            nop
            .endr
            nop
            nop
            in r24, TCNT0
        halt:
            rjmp halt
        "
    );
    for (didr1, count) in [(0, 3), (1 << 6, 0)] {
        let mut mcu = elf_load_for(atmega16u2(), program);
        mcu.cpu.r[16] = didr1;
        run_to_halt(&mut mcu);
        assert_eq!(mcu.cpu.r[24], count);
    }
}

/// DS40002061B table 14-7: SCL and SDA are analog inputs, as ADC5 and ADC4
/// are. With those disabled as digital inputs the TWI still sees the bus free
/// and sends a START, with status 0x08 (table 22-2).
#[test]
fn the_twi_reads_its_pins_with_their_digital_inputs_disabled() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, 0x30
            out PORTC, r16
            sts DIDR0, r16
            ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
            sts TWCR, r16
            ldi r18, 200
        1:  lds r24, TWCR
            sbrc r24, TWINT
            rjmp 2f
            dec r18
            brne 1b
        2:  lds r25, TWSR
            in r26, PINC
        halt:
            rjmp halt
        "
    ));
    run_to_halt(&mut mcu);
    assert_eq!((mcu.cpu.r[25] & 0xF8, mcu.cpu.r[26] & 0x30), (0x08, 0));
}

/// DS40002061B section 24.9.5: DIDR0's initial value is 0, so a reset enables
/// the inputs again.
#[test]
fn a_reset_enables_the_digital_inputs() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, 0x3F
            out PORTC, r16
            nop
            in r0, PINC
            lds r1, DIDR0
            sts DIDR0, r16
            nop
            in r2, PINC
        halt:
            rjmp halt
        "
    ));
    for run in ["first", "after a reset"] {
        run_to_halt(&mut mcu);
        assert_eq!(mcu.cpu.r[..3], [0x3F, 0, 0], "{run}");
        mcu.reset(Reset::External).unwrap();
        mcu.cpu.r[..3].fill(0xAA);
    }
}

const CONFLICT: PeripheralFault = PeripheralFault::Undefined {
    what: "an external interrupt on a pin whose digital input is disabled (DIDRn)",
};

/// With the pull-up of PK0 on, set ADC8D, PCINT16 and PCIE2 one by one and
/// read PINK into r0 to r2. Then, with PCIE2 set and again clear, clear and
/// set ADC8D, reading PCIFR after each into r3 to r6.
const PIN_CHANGES: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        ldi r20, 1
        ldi r21, 1 << PCIE2
        clr r22
        sts PORTK, r20
        sts DIDR2, r20
        nop
        lds r0, PINK
        sts PCMSK2, r20
        nop
        lds r1, PINK
        sts PCICR, r21
        nop
        lds r2, PINK
        out PCIFR, r21
        sts DIDR2, r22
        nop
        nop
        nop
        in r3, PCIFR
        out PCIFR, r21
        sts DIDR2, r20
        nop
        nop
        nop
        in r4, PCIFR
        sts PCICR, r22
        out PCIFR, r21
        sts DIDR2, r22
        nop
        nop
        nop
        in r5, PCIFR
        out PCIFR, r21
        sts DIDR2, r20
        nop
        nop
        nop
        in r6, PCIFR
    halt:
        rjmp halt
    "
);

/// DS40002061B table 14-8 has an enabled pin change interrupt keep the digital
/// input on: DIEOE is PCINTn • PCIE1 + ADCnD, and DIEOV is PCINTn • PCIE1. So
/// does an ATmega2560 on an Elegoo Mega 2560 board
/// (`tests/firmware/analog-edges.c`), whose PINK0 reads 0 with ADC8D set, and
/// with PCINT16 too, but 1 once PCIE2 is set as well.
#[test]
fn an_enabled_pin_change_interrupt_keeps_a_disabled_input_on() {
    let board = crystal_for(atmega2560::device(), 16_000_000);
    let mut mcu = elf_load_for(board, PIN_CHANGES);
    run_to_halt(&mut mcu);
    let pink: Vec<u8> = mcu.cpu.r[..3].iter().map(|pink| pink & 1).collect();
    assert_eq!(pink, [0, 0, 1]);
}

/// The ATmega2560 on the board sets PCIF2 as ADC8D switches the input of the
/// high PK0 that PCINT16 selects, off or on, while PCIE2 is clear. With PCIE2
/// set the input stays on, and neither sets it.
#[test]
fn the_pin_change_logic_sees_a_disabled_input_as_zero() {
    const PCIF2: u8 = 1 << 2;
    let board = crystal_for(atmega2560::device(), 16_000_000);
    let mut mcu = elf_load_for(board, PIN_CHANGES);
    run_to_halt(&mut mcu);
    let pcifr: Vec<u8> = mcu.cpu.r[3..7].iter().map(|pcifr| pcifr & PCIF2).collect();
    assert_eq!(pcifr, [0, 0, PCIF2, PCIF2]);
}

/// Atmel-7799E table 12-10 has an enabled INT6 keep the input of PD6 on, which
/// AIN5D of section 22.2.3 disables.
#[test]
fn an_external_interrupt_on_a_disabled_input_faults() {
    let program = avr_asm!(
        mcu = "atmega16u2",
        "
            ldi r16, 1 << AIN5D
            sts DIDR1, r16
            out EIMSK, r17
        halt:
            rjmp halt
        "
    );
    let run = |eimsk| {
        let mut mcu = elf_load_for(atmega16u2(), program);
        mcu.cpu.r[17] = eimsk;
        mcu.run(1000).map(drop)
    };
    let fault: Fault = in_u1("ATmega16U2-AU", in_peripheral("EXINT", CONFLICT));
    assert_eq!((run(1 << 6), run(1 << 1)), (Err(fault), Ok(())));
}
