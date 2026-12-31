//! The ATmega16U2's comparator. What it shares with the ADC's is tested there,
//! but for its unknown inputs, on the ATmega328P.

use microsim_asm::avr_asm;
use microsim_core::sim::net::SourceId;
use microsim_core::units::Voltage;
use microsim_core::{Fault, FindingKind};

use super::*;
use crate::atmega16u2::{Standalone, device};
use crate::testing::{Board, elf_load_for, in_peripheral, in_u1, label};

/// ACIS's rising edge (table 22-1).
const RISING: u8 = 0b11;

/// The pins of AIN0 to AIN6 (figure 1-1).
const PINS: [&str; 7] = ["PD1", "PD2", "PC2", "PD4", "PD5", "PD6", "PD7"];

/// Write ACMUX, at 0x7D, from r17, DIDR1 from r18 and ACSR from r19, and read
/// ACMUX into r23 and ACSR into r24 a little later. Then sleep in idle mode.
/// The comparator's interrupt counts in r20.
const COMPARE: &[u8] = avr_asm!(
    mcu = "atmega16u2",
    "
        jmp main
        .org 4 * ANALOG_COMP_vect_num, 0xff
        jmp isr
        .org _VECTORS_SIZE, 0xff
    main:
        sts 0x7D, r17
        sts DIDR1, r18
        out ACSR, r19
        ldi r16, 1 << SE
        out SMCR, r16
        sei
        .rept 20
        nop
        .endr
        lds r23, 0x7D
        in r24, ACSR
    halt:
        sleep
        rjmp halt
    isr:
        inc r20
        reti
    "
);

/// The parameters pinned to their typical values, with tBG at its maximum.
/// `bodlevel` is 0b111 to disable the brown-out detector (table 26-4).
fn board(bodlevel: u8) -> Board {
    Board::new(device())
        .crystal(16_000_000)
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .unprogram("CKDIV8")
        .fuse("BODLEVEL", bodlevel)
        .skip_start_up()
        .param("VBG", Voltage::from_mv(1100))
        .unwrap()
        .param("tBG", Time::from_us(70))
        .unwrap()
}

/// A chip that runs [`COMPARE`] with ACMUX at `acmux` and ACSR at `acsr`, and
/// AIN0 to AIN6 at `volts`. Findings of tBG do not stop it.
fn comparing(board: Board, acmux: u8, acsr: u8, volts: [f64; 7]) -> (Standalone, [SourceId; 7]) {
    let mut mcu = elf_load_for(board, COMPARE);
    mcu.volts_set(5.0);
    mcu.sim.allow(FindingKind::SetupTime);
    (mcu.cpu.r[17], mcu.cpu.r[18], mcu.cpu.r[19]) = (acmux, 0, acsr);
    let gnd = mcu.rails.gnd;
    let sources = std::array::from_fn(|input| {
        let net = mcu.pad(PINS[input]).unwrap();
        mcu.sim.source_add(net, gnd, volts[input])
    });
    (mcu, sources)
}

/// Step until the program sleeps.
fn settle(mcu: &mut Standalone) {
    let halt = u32::from(label(COMPARE, "halt"));
    for _ in 0..1000 {
        if mcu.cpu.pc == halt {
            return;
        }
        mcu.step().unwrap();
    }
    panic!("never reached halt");
}

/// ACO as the program read it.
fn aco((mut mcu, _): (Standalone, [SourceId; 7])) -> bool {
    settle(&mut mcu);
    mcu.cpu.r[24] & ACO != 0
}

/// The fault the program stops with.
fn fault_of(acmux: u8, didr1: u8, acsr: u8) -> Fault {
    let (mut mcu, _) = comparing(board(0b100), acmux, acsr, [0.0; 7]);
    mcu.cpu.r[18] = didr1;
    mcu.run(1000).unwrap_err()
}

fn in_ac(fault: PeripheralFault) -> Fault {
    in_u1("ATmega16U2-AU", in_peripheral("AC", fault))
}

/// Atmel-7799E section 22.1: "When the voltage on the positive pin AIN0 is
/// higher than the voltage on the negative pin AIN1, the Analog Comparator
/// output, ACO, is set."
#[test]
fn aco_is_set_while_ain0_is_above_ain1() {
    for (ain0, ain1, set) in [(2.0, 1.0, true), (1.0, 2.0, false)] {
        let volts = [ain0, ain1, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert_eq!(aco(comparing(board(0b100), 0, 0, volts)), set, "{ain0} V and {ain1} V");
    }
}

/// Atmel-7799E table 22-2: CMUX2:0 select AIN1 to AIN6.
#[test]
fn acmux_selects_the_negative_input() {
    for cmux in 0..6 {
        for (selected, others, set) in [(1.0, 3.0, true), (3.0, 1.0, false)] {
            let mut volts = [others; 7];
            volts[0] = 2.0;
            volts[usize::from(cmux) + 1] = selected;
            let set_up = comparing(board(0b100), cmux, 0, volts);
            assert_eq!(aco(set_up), set, "CMUX {cmux} at {selected} V");
        }
    }
}

/// Atmel-7799E section 22.2.2: ACMUX can be read, and is 0 after reset.
#[test]
fn acmux_reads_as_written() {
    let (mut mcu, _) = comparing(board(0b100), 5, 0, [0.0; 7]);
    assert_eq!(mcu.read(ACMUX.into(), Size::Byte), Ok(0));
    settle(&mut mcu);
    assert_eq!(mcu.cpu.r[23], 5);
}

/// Atmel-7799E section 22.2.1: with ACBG "a fixed bandgap reference voltage
/// replaces the positive input". It is VBG, of table 26-3. ACMUX goes on
/// selecting the negative input.
#[test]
fn acbg_compares_the_bandgap_with_the_selected_input() {
    for (ain3, set) in [(1.0, true), (1.2, false)] {
        let volts = [0.0, 5.0, 5.0, ain3, 5.0, 5.0, 5.0];
        assert_eq!(aco(comparing(board(0b100), 2, ACBG, volts)), set, "{ain3} V");
    }
}

/// Atmel-7799E section 10.3.1: "when the BOD is not enabled, after setting the
/// ACBG bit, the user must always allow the reference to start up before the
/// output from the Analog Comparator is used".
#[test]
fn reading_aco_within_tbg_of_acbg_is_a_finding_without_the_brown_out_detector() {
    for (bodlevel, expected) in [(0b111, &[FindingKind::SetupTime][..]), (0b100, &[])] {
        let (mut mcu, _) = comparing(board(bodlevel), 0, ACBG, [0.0; 7]);
        settle(&mut mcu);
        let kinds: Vec<_> = mcu.sim.findings().iter().map(|finding| finding.kind).collect();
        assert_eq!(kinds, expected, "BODLEVEL {bodlevel:#b}");
    }
}

/// Atmel-7799E table 22-1 has ACIS select the edges of ACO that set ACI, and
/// section 9.3 has the comparator run in idle mode and its interrupt wake the
/// chip. Entering the handler clears ACI (section 22.2.1), so that it runs once
/// for each.
#[test]
fn the_interrupt_wakes_the_chip_from_idle_mode_at_the_selected_edges() {
    for (acis, interrupts) in [(TOGGLE, [1, 2]), (FALLING, [1, 1]), (RISING, [0, 1])] {
        let volts = [2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        let (mut mcu, sources) = comparing(board(0b100), 5, ACIE | acis, volts);
        settle(&mut mcu);
        let mut counted = Vec::new();
        for ain6 in [3.0, 1.0] {
            mcu.sim.source_set(sources[6], ain6);
            mcu.advance_to(mcu.sim.now() + Time::from_us(10)).unwrap();
            counted.push(mcu.cpu.r[20]);
        }
        assert_eq!(counted, interrupts, "ACIS {acis:#b}");
    }
}

/// Atmel-7799E table 22-2: CMUX2:0 of 6 and 7 are reserved.
#[test]
fn the_reserved_inputs_fault() {
    let what = "a reserved input of the analog comparator (CMUX2:0)";
    for cmux in [6, 7] {
        assert_eq!(fault_of(cmux, 0, 0), in_ac(PeripheralFault::Undefined { what }));
    }
}

/// Atmel-7799E section 22.2.2 names no bits of ACMUX above CMUX2.
#[test]
fn the_reserved_bits_of_acmux_fault() {
    let what = "the reserved bits of ACMUX";
    assert_eq!(fault_of(1 << 3, 0, 0), in_ac(PeripheralFault::Undefined { what }));
}

/// Atmel-7799E section 22.2.3 disables "the digital input buffer" alone: the
/// comparator goes on comparing the pins.
#[test]
fn pins_with_their_digital_inputs_disabled_are_still_compared() {
    for (ain0, set) in [(2.0, true), (1.0, false)] {
        let volts = [ain0, 1.5, 0.0, 0.0, 0.0, 0.0, 0.0];
        let (mut mcu, _) = comparing(board(0b100), 0, 0, volts);
        mcu.cpu.r[18] = 0b11;
        mcu.run(1000).unwrap();
        assert_eq!(mcu.cpu.r[24] & ACO != 0, set, "AIN0 at {ain0} V");
    }
}

/// Atmel-7799E section 22.2.1: ACIC has Timer/Counter1's input capture
/// follow the comparator, and section 16.6.1 has "changing trigger source"
/// trigger a capture. With ICP1, on PC7, high and ACO low, setting ACIC makes
/// the falling edge that ICES1 clear captures, and ICF1 is set.
#[test]
fn acic_has_timer_counter1_capture_the_comparator() {
    let volts = [1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let (mut mcu, _) = comparing(board(0b100), 0, ACIC, volts);
    let (pc7, gnd) = (mcu.pad("PC7").unwrap(), mcu.rails.gnd);
    mcu.sim.source_add(pc7, gnd, 5.0);
    settle(&mut mcu);
    assert_eq!(mcu.cpu.r[24] & ACIC, ACIC, "ACIC reads as written");
    let icf1 = 1 << 5;
    assert_eq!(mcu.read(0x36, Size::Byte).unwrap() as u8 & icf1, icf1, "TIFR1");
}

/// What an ATmega328P finds as it runs, with `drive` on AIN0, PD6, and `writes`
/// made to its registers, of which the last is read again if `reads`.
fn found(drive: Drive, writes: &[(u16, u8)], reads: bool) -> Vec<FindingKind> {
    use microsim_core::sim::net::Electrical;

    let mut mcu = crate::testing::build(|a| {
        for &(addr, value) in writes {
            a.ldi(16, value).sts(addr, 16);
            if reads {
                a.lds(17, addr);
            }
        }
        (0..20).for_each(|_| _ = a.nop());
        a.halt();
    });
    let net = mcu.pad("PD6").unwrap();
    let mut part = mcu.sim.component_build("U2", None).on(mcu.rails);
    let driver = part.driver_add(net, Electrical::PLACEHOLDER);
    mcu.drive(driver, drive);
    mcu.sim.allow(FindingKind::FloatingInput);
    mcu.sim.allow(FindingKind::UnknownInput);
    assert_eq!(mcu.run(1000), Ok(crate::chip::Stop::Halted));
    mcu.sim.findings().iter().map(|finding| finding.kind).collect()
}

/// DS40002061B section 23.3.2: ACD is 0 after reset, so that the comparator is
/// on in a program that does not use it. A pin of it on a wire that nothing
/// drives is a finding only where the program reads ACO, or has ACI interrupt,
/// Timer/Counter1 capture ACO or ACI trigger the ADC.
#[test]
fn an_unknown_input_is_a_finding_where_the_comparison_is_used() {
    const ADCSRA: u16 = 0x7A;
    const ADCSRB: u16 = 0x7B;
    let (aden, adate) = (1 << 7, 1 << 5);
    for (drive, kind) in
        [(Drive::HighZ, FindingKind::FloatingInput), (Drive::Unknown, FindingKind::UnknownInput)]
    {
        assert_eq!(found(drive, &[], false), []);
        assert_eq!(found(drive, &[(ACSR, RISING)], false), []);
        assert_eq!(found(drive, &[(ACSR, ACD)], true), []);
        assert_eq!(found(drive, &[(ACSR, RISING)], true), [kind]);
        assert_eq!(found(drive, &[(ACSR, ACIE)], false), [kind]);
        assert_eq!(found(drive, &[(ACSR, ACIC)], false), [kind]);
        assert_eq!(found(drive, &[(ADCSRB, 1), (ADCSRA, aden | adate)], false), [kind]);
        assert_eq!(found(drive, &[(ADCSRB, 1), (ADCSRA, aden)], false), []);
        // Once, however often the program reads it.
        assert_eq!(found(drive, &[(ACSR, 0), (ACSR, RISING)], true), [kind]);
    }
    assert_eq!(found(Drive::Low, &[(ACSR, ACIE)], true), []);
}
