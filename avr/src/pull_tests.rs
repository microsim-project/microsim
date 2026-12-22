//! What the I/O pins and RESET pull up through, measured at the pins.

use microsim_asm::avr_asm;
use microsim_core::param::{Limits, Param};
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Element, Level};
use microsim_core::units::Resistance;
use microsim_desc::Parameter;

use crate::atmega328p::Standalone;
use crate::mega::Stop;
use crate::testing::{Board, build_for, crystal, crystal_for, load_elf, load_elf_for, run_to_halt};
use crate::{atmega16u2, atmega32u4, atmega168p, atmega328p, atmega2560};

/// The resistance in ohms, rounded, that `pin` of `mcu` has to VCC: a resistor
/// to GND makes a divider with it.
fn measured(mcu: &mut Standalone, pin: &str) -> f64 {
    let (net, rails) = (mcu.pin(pin).unwrap(), mcu.rails);
    let resistance = Resistance::from_ohms(40_000);
    let ends = [net, rails.gnd];
    let mut r1 = mcu.sim.build_component("R1", None).on(rails);
    r1.add_element(Element::Resistor { ends, resistance });
    let [across_r1, vcc] = [net, rails.vcc].map(|net| mcu.sim.voltage(net, rails.gnd).unwrap());
    (40_000.0 * (vcc - across_r1) / across_r1).round()
}

/// What PD2 of the ATmega328P on `board` pulls up through, as an input with its
/// bit in PORTD, at I/O address 0x0B, set.
fn pd2(board: Board) -> f64 {
    let mut mcu = build_for(board, |a| {
        a.sbi(0x0B, 2).halt();
    });
    run_to_halt(&mut mcu);
    measured(&mut mcu, "PD2")
}

/// DS40002061B table 30-1: RPU is from 20 to 50 kΩ, and has no typical value.
#[test]
fn a_pin_pulls_up_through_the_resistance_of_the_datasheet() {
    let board = || crystal(16_000_000);
    assert_eq!(pd2(board().params(Param::Minimum)), 20e3);
    assert_eq!(pd2(board().params(Param::Maximum)), 50e3);
}

#[test]
fn a_test_sets_the_pull_up_of_every_pin_or_of_one() {
    let board = || crystal(16_000_000).param("RPU", "25 kohm").unwrap();
    assert_eq!(pd2(board()), 25e3);
    assert_eq!(pd2(board().param("RPU(PD2)", "45 kohm").unwrap()), 45e3);
    assert_eq!(pd2(board().param("RPU(PD3)", "45 kohm").unwrap()), 25e3);
}

/// DS40002061B table 30-1: RRST is from 30 to 60 kΩ.
#[test]
fn reset_has_a_pull_up_of_its_own() {
    let reset = |param| {
        let board = crystal(16_000_000).params(param).param("RPU", "25 kohm").unwrap();
        measured(&mut board.build().unwrap(), "PC6")
    };
    assert_eq!(reset(Param::Minimum), 30e3);
    assert_eq!(reset(Param::Maximum), 60e3);
}

/// DS40002061B table 30-1, Atmel-7799E and Atmel-7766J's DC characteristics,
/// DS40002211A section 31.1 and DS40002065A section 29.2.
#[test]
fn every_chip_has_the_pull_ups_of_its_datasheet() {
    let kohm = |kohm: u64| Some(Resistance::from_ohms(1_000 * kohm));
    let limits = |minimum, typical: Option<u64>, maximum| {
        let typical = typical.and_then(kohm);
        Some(Limits { minimum: kohm(minimum), typical, maximum: kohm(maximum) })
    };
    for device in [
        atmega168p::device(),
        atmega328p::device(),
        atmega2560::device(),
        atmega16u2::device(),
        atmega32u4::device(),
    ] {
        let given = |symbol| {
            let parameter = device.parameters.iter().find(|other| other.symbol == symbol);
            parameter.and_then(Parameter::resistance)
        };
        assert_eq!(given("RPU"), limits(20, None, 50), "{}", device.name);
        assert_eq!(given("RRST"), limits(30, None, 60), "{}", device.name);
    }
}

/// Set PUD, with PB0 an input with its pull-up, PB1 an input without, PB2 an
/// output that is low and PB3 one that is high. Then clear it.
const PUD: &[u8] = avr_asm!(
    "
        ldi r16, 0b1100
        out DDRB, r16
        ldi r16, 0b1001
        out PORTB, r16
        nop                     ; PUD clear
        ldi r17, 1 << PUD
        out MCUCR, r17
        in r18, MCUCR
        nop                     ; PUD set
        ldi r17, 0
        out MCUCR, r17
        in r19, MCUCR
    done:
        rjmp done
    "
);

/// The levels of PB0 to PB3.
fn port_b(mcu: &Standalone) -> [Level; 4] {
    ["PB0", "PB1", "PB2", "PB3"].map(|name| mcu.nets().level(mcu.pin(name).unwrap()))
}

fn steps(mcu: &mut Standalone, steps: u32) {
    (0..steps).for_each(|_| mcu.step().unwrap());
}

/// DS40002061B table 14-1, DS40002065A table 14-1, DS40002211A table 13-1,
/// Atmel-7766J table 10-1 and Atmel-7799E table 12-1: with PUD set, an input
/// with its bit in PORTx set is "Tri-state (Hi-Z)", and what the others are
/// does not depend on PUD.
#[test]
fn pud_disables_the_pull_ups_of_inputs_and_nothing_else() {
    for device in [
        atmega168p::device(),
        atmega328p::device(),
        atmega2560::device(),
        atmega16u2::device(),
        atmega32u4::device(),
    ] {
        // CKSEL 1111 is a crystal of 8 to 16 MHz on every chip.
        let board = crystal_for(device, 16_000_000).fuse("CKSEL", 0b1111).fuse("SUT", 0b11);
        let mut mcu = load_elf_for(board, PUD);
        let enabled = [Level::High, Level::Floating, Level::Low, Level::High];
        let disabled = [Level::Floating, Level::Floating, Level::Low, Level::High];
        steps(&mut mcu, 5);
        assert_eq!(port_b(&mcu), enabled, "{}: PUD clear", device.name);
        steps(&mut mcu, 4);
        assert_eq!(port_b(&mcu), disabled, "{}: PUD set", device.name);
        run_to_halt(&mut mcu);
        assert_eq!(port_b(&mcu), enabled, "{}: PUD clear again", device.name);
        assert_eq!((mcu.cpu.r[18], mcu.cpu.r[19]), (0x10, 0), "{}: MCUCR", device.name);
    }
}

/// DS40002061B section 14.4.1: PUD disables the pull-ups "in the I/O ports",
/// each of them. Its initial value is 0, so a reset enables them again.
#[test]
fn pud_reaches_every_port_until_a_reset() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 1
            out PORTB, r16
            out PORTC, r16
            out PORTD, r16
            sbrc r20, 0
            rjmp done
            ldi r17, 1 << PUD
            out MCUCR, r17
        done:
            rjmp done
        "
    ));
    let pins = |mcu: &Standalone| {
        ["PB0", "PC0", "PD0"].map(|name| mcu.nets().level(mcu.pin(name).unwrap()))
    };
    run_to_halt(&mut mcu);
    assert_eq!(pins(&mcu), [Level::Floating; 3]);
    mcu.reset(Reset::External).unwrap();
    assert_eq!(mcu.read(0x55, Size::Byte), Ok(0));
    // This time PUD stays clear.
    mcu.cpu.r[20] = 1;
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(pins(&mcu), [Level::High; 3]);
}

/// DS40002061B tables 14-7 and 14-11: with TWEN set, PUOV is "PORTC5 and not
/// PUD" for SCL, and with RXEN0 set "PORTD0 and not PUD" for RXD.
#[test]
fn pud_disables_the_pull_ups_of_pins_that_the_twi_and_the_usart_have_taken() {
    let program = avr_asm!(
        "
            ldi r16, 1 << TWEN
            sts TWCR, r16
            ldi r16, 1 << RXEN0
            sts UCSR0B, r16
            sbi PORTC, 5
            sbi PORTC, 4
            sbi PORTD, 0
            out MCUCR, r17
        done:
            rjmp done
        "
    );
    for (mcucr, expected) in [(0, Level::High), (0x10, Level::Floating)] {
        let mut mcu = load_elf(program);
        mcu.cpu.r[17] = mcucr;
        run_to_halt(&mut mcu);
        for pin in ["PC5", "PC4", "PD0"] {
            let level = mcu.nets().level(mcu.pin(pin).unwrap());
            assert_eq!(level, expected, "{pin} with MCUCR at {mcucr:#04x}");
        }
    }
}

/// Atmel-7766J table 10-14: with JTAGEN, PUOE is set and PUOV 1 for TDI, TMS
/// and TCK, "regardless of the setting of the DDxn, PORTxn, and PUD Register
/// bits" (table 10-2).
#[test]
fn pud_leaves_the_pull_ups_of_the_jtag_interface() {
    let board = crystal_for(atmega32u4::device(), 16_000_000)
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .program("JTAGEN");
    let mut mcu = load_elf_for(
        board,
        avr_asm!(
            mcu = "atmega32u4",
            "
                ldi r16, 0xF3
                out PORTF, r16
                ldi r17, 1 << PUD
                out MCUCR, r17
            done:
                rjmp done
            "
        ),
    );
    run_to_halt(&mut mcu);
    let levels =
        ["PF4", "PF5", "PF7", "PF6", "PF0"].map(|name| mcu.nets().level(mcu.pin(name).unwrap()));
    let (high, floating) = (Level::High, Level::Floating);
    assert_eq!(levels, [high, high, high, floating, floating], "TCK, TMS, TDI, TDO and PF0");
}

/// DS40002061B figure 11-1 has the pull-up of RESET apart from the ports, and
/// table 14-7 has it there whatever PUD says, with PUOV 1 for PC6.
#[test]
fn pud_leaves_the_pull_up_of_reset() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r17, 1 << PUD
            out MCUCR, r17
        done:
            rjmp done
        "
    ));
    run_to_halt(&mut mcu);
    assert_eq!(mcu.nets().level(mcu.pin("PC6").unwrap()), Level::High);
}
