//! The external interrupts, from DS40002061B section 13, and where it says
//! nothing, from measurements on Microchip's simulator core for the
//! ATmega168P. `mchp` runs the same behaviour against the core
//! step by step, in `external_interrupts_arrive_as_in_microchips_core`.

use microsim_asm::avr_asm;
use microsim_core::peripheral::{MemoryMapped, Waits};
use microsim_core::sim::net::{
    Drive, DriverId, Electrical, Nets, Rails, Square, Threshold, Thresholds,
};
use microsim_core::sim::{Clock, Sim, Time};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, ComponentId, Fault, FindingKind};

use super::*;
use crate::Shared;
use crate::chip::{Standalone, Stop};
use crate::testing::{build, elf_load, label, part_on, step_to};

// The programs start with a jump over the vector table, as firmware does,
// and leave the vectors they do not use erased, so that a stray interrupt
// faults. The handlers count in r20.

/// A driver of `bench` on a pin, low from the start.
fn driver(mcu: &mut Standalone, bench: ComponentId, pin: &str) -> DriverId {
    let net = mcu.pad(pin).unwrap();
    let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    driver
}

/// The index of the first of r0..r15 with any of `bits` set.
fn first_with(mcu: &Standalone, bits: u8) -> Option<usize> {
    mcu.cpu.r[..16].iter().position(|&value| value & bits != 0)
}

/// INTF0 is set one edge after the synchroniser has a new level, and PCIF2
/// two edges after.
///
/// DS40002061B section 13.1, figure 13-1, has PCIFx set two edges after the
/// synchroniser. INTFn comes one edge earlier in Microchip's simulator core.
/// The datasheet does not give it.
#[test]
fn the_flags_follow_the_synchroniser_one_and_two_edges_later() {
    let mut seen = Vec::new();
    let programs = [
        avr_asm!(
            "
            jmp main
            .org _VECTORS_SIZE, 0xff
        main:
            ldi r16, (1 << ISC01) | (1 << ISC00)
            sts EICRA, r16          ; INT0 rising
            ldi r16, 1 << PCINT18
            sts PCMSK2, r16         ; PCINT18, also PD2
        reads:                      ; one read a cycle into r0 to r15
            .irp d, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15
            in r\\d, PIND
            .endr
        done:
            rjmp done
        "
        ),
        avr_asm!(
            "
            jmp main
            .org _VECTORS_SIZE, 0xff
        main:
            ldi r16, (1 << ISC01) | (1 << ISC00)
            sts EICRA, r16          ; INT0 rising
            ldi r16, 1 << PCINT18
            sts PCMSK2, r16         ; PCINT18, also PD2
        reads:                      ; one read a cycle into r0 to r15
            .irp d, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15
            in r\\d, EIFR
            .endr
        done:
            rjmp done
        "
        ),
        avr_asm!(
            "
            jmp main
            .org _VECTORS_SIZE, 0xff
        main:
            ldi r16, (1 << ISC01) | (1 << ISC00)
            sts EICRA, r16          ; INT0 rising
            ldi r16, 1 << PCINT18
            sts PCMSK2, r16         ; PCINT18, also PD2
        reads:                      ; one read a cycle into r0 to r15
            .irp d, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15
            in r\\d, PCIFR
            .endr
        done:
            rjmp done
        "
        ),
    ];
    for elf in programs {
        let mut mcu = elf_load(elf);
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let pd2 = driver(&mut mcu, bench, "PD2");
        let start = step_to(&mut mcu, label(elf, "reads"));
        mcu.driver_schedule(pd2, Drive::High, mcu.time_of_cycle(start + 2));
        assert_eq!(mcu.run(1000), Ok(Stop::Halted));
        seen.push(first_with(&mcu, 0x04 | 0x01));
    }
    // Changed at the edge that starts the read in r2, so the synchroniser
    // has it for the read in r3.
    assert_eq!(seen, [Some(3), Some(4), Some(5)], "PIND, then EIFR, then PCIFR");
}

/// Each sense mode sets INTF0 on its own edges.
///
/// DS40002061B section 13.2.1, table 13-2.
#[test]
#[expect(clippy::too_many_lines, reason = "a table of the sense modes, each with its program")]
fn each_sense_mode_sets_intf0_on_its_edges() {
    let modes = [
        (
            1,
            avr_asm!(
                "
            jmp main
            .org _VECTORS_SIZE, 0xff
        main:
            ldi r16, 1 << ISC00
            sts EICRA, r16
            .rept 20
            nop
            .endr
            in r20, EIFR            ; after the rise
            sbi EIFR, INTF0         ; then clear
            .rept 20
            nop
            .endr
            in r21, EIFR            ; after the fall
        done:
            rjmp done
        "
            ),
            true,
            true,
        ),
        (
            2,
            avr_asm!(
                "
            jmp main
            .org _VECTORS_SIZE, 0xff
        main:
            ldi r16, 1 << ISC01
            sts EICRA, r16
            .rept 20
            nop
            .endr
            in r20, EIFR            ; after the rise
            sbi EIFR, INTF0         ; then clear
            .rept 20
            nop
            .endr
            in r21, EIFR            ; after the fall
        done:
            rjmp done
        "
            ),
            false,
            true,
        ),
        (
            3,
            avr_asm!(
                "
            jmp main
            .org _VECTORS_SIZE, 0xff
        main:
            ldi r16, (1 << ISC01) | (1 << ISC00)
            sts EICRA, r16
            .rept 20
            nop
            .endr
            in r20, EIFR            ; after the rise
            sbi EIFR, INTF0         ; then clear
            .rept 20
            nop
            .endr
            in r21, EIFR            ; after the fall
        done:
            rjmp done
        "
            ),
            true,
            false,
        ),
    ];
    for (mode, program, after_rise, after_fall) in modes {
        let mut mcu = elf_load(program);
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let pd2 = driver(&mut mcu, bench, "PD2");
        mcu.start().unwrap();
        mcu.driver_schedule(pd2, Drive::High, mcu.time_of_cycle(10));
        mcu.driver_schedule(pd2, Drive::Low, mcu.time_of_cycle(35));
        assert_eq!(mcu.run(1000), Ok(Stop::Halted));
        assert_eq!(
            (mcu.cpu.r[20] == 1, mcu.cpu.r[21] == 1),
            (after_rise, after_fall),
            "mode {mode}"
        );
    }
}

/// A change on a pin that PCMSKx enables sets PCIFx, and a change on another
/// pin does not.
///
/// DS40002061B section 13.2.5: PCIFx is set when "a logic change on any
/// PCINT ... pin triggers an interrupt request". In Microchip's simulator
/// core the flag does not need PCICR, only the interrupt does.
#[test]
fn a_pin_change_flag_needs_its_mask_bit_but_not_pcicr() {
    let mut mcu = elf_load(avr_asm!(
        "
            jmp main
            .org _VECTORS_SIZE, 0xff
        main:
            ldi r16, 1 << PCINT20
            sts PCMSK2, r16         ; PCINT20 (PD4) only
            .rept 20
            nop
            .endr
            in r20, PCIFR
            ldi r16, 1 << PCINT0
            sts PCMSK0, r16         ; PCINT0 (PB0)
            .rept 20
            nop
            .endr
            in r21, PCIFR
        done:
            rjmp done
        "
    ));
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let (pd2, pb0) = (driver(&mut mcu, bench, "PD2"), driver(&mut mcu, bench, "PB0"));
    mcu.start().unwrap();
    mcu.driver_schedule(pd2, Drive::High, mcu.time_of_cycle(10)); // not enabled
    mcu.driver_schedule(pb0, Drive::High, mcu.time_of_cycle(40));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0x00, 0x01));
}

/// A low level on INT0 requests the interrupt while it lasts, and INTF0
/// reads as zero.
///
/// DS40002061B section 13: "the interrupt will trigger as long as the pin is
/// held low". Section 13.2.3: INTF0 "is always cleared when INT0 is
/// configured as a level interrupt".
#[test]
fn a_low_level_requests_the_interrupt_while_it_lasts() {
    let mut mcu = elf_load(avr_asm!(
        "
            jmp main
            .org 4 * INT0_vect_num, 0xff
            jmp count
            .org _VECTORS_SIZE, 0xff
        count:
            inc r20
            reti
        main:
            ldi r16, 1 << INT0
            out EIMSK, r16          ; INT0, low level
            sei
            .rept 200
            nop
            .endr
            cli
            in r21, EIFR
        done:
            rjmp done
        "
    ));
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let pd2 = driver(&mut mcu, bench, "PD2");
    mcu.drive(pd2, Drive::High);
    mcu.start().unwrap();
    mcu.driver_schedule(pd2, Drive::Low, mcu.time_of_cycle(50));
    mcu.driver_schedule(pd2, Drive::High, mcu.time_of_cycle(100));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    // Each round is the entry (3 cycles after the boundary), the jmp (3),
    // inc (1), reti (4), and the one instruction that runs after reti:
    // 12 cycles, for the 50 cycles the level is low.
    assert_eq!(mcu.cpu.r[20], 5);
    assert_eq!(mcu.cpu.r[21], 0);
}

/// SBI on EIFR clears its own flag and leaves the other.
///
/// DS40002061B section 13.2.3: a flag "can be cleared by writing a logical
/// one to it". Section 8.5: SBI and CBI "will only operate on the specified
/// bit".
#[test]
fn sbi_clears_only_its_own_flag() {
    let mut mcu = elf_load(avr_asm!(
        "
            jmp main
            .org _VECTORS_SIZE, 0xff
        main:
            ldi r16, (1 << ISC11) | (1 << ISC10) | (1 << ISC01) | (1 << ISC00)
            sts EICRA, r16          ; INT0 and INT1 rising
            .rept 20
            nop
            .endr
            in r20, EIFR
            sbi EIFR, INTF0
            in r21, EIFR
        done:
            rjmp done
        "
    ));
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let (pd2, pd3) = (driver(&mut mcu, bench, "PD2"), driver(&mut mcu, bench, "PD3"));
    mcu.start().unwrap();
    mcu.driver_schedule(pd2, Drive::High, mcu.time_of_cycle(5));
    mcu.driver_schedule(pd3, Drive::High, mcu.time_of_cycle(5));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0x03, 0x02));
}

/// A change of sense mode can show in INTF0 an edge from before it.
///
/// DS40002061B does not say. In Microchip's simulator core INTFn shows a
/// record of rises and falls that every mode keeps, as the mode selects.
/// Writing a one to INTF0 clears the record whether it shows or not.
#[test]
fn a_change_of_sense_mode_shows_an_earlier_edge() {
    let mut mcu = elf_load(avr_asm!(
        "
            jmp main
            .org _VECTORS_SIZE, 0xff
        main:
            .rept 10
            nop
            .endr                   ; PD2 rises: low-level mode
            ldi r16, (1 << ISC01) | (1 << ISC00)
            sts EICRA, r16          ; rising: shows the rise
            nop
            nop
            in r20, EIFR
            ldi r16, 1 << ISC01
            sts EICRA, r16          ; falling: does not
            nop
            nop
            in r21, EIFR
            ldi r16, (1 << ISC01) | (1 << ISC00)
            sts EICRA, r16          ; rising again: shows it again
            nop
            nop
            in r22, EIFR
            sbi EIFR, INTF0         ; cleared
            nop
            in r23, EIFR
            ldi r16, 1 << ISC00
            sts EICRA, r16          ; any change: nothing left
            nop
            nop
            in r24, EIFR
        done:
            rjmp done
        "
    ));
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let pd2 = driver(&mut mcu, bench, "PD2");
    mcu.start().unwrap();
    mcu.driver_schedule(pd2, Drive::High, mcu.time_of_cycle(3));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20..25], [1, 0, 1, 0, 0]);
}

/// A pin change wakes the CPU from idle sleep, and entering the handler
/// clears PCIF2.
///
/// DS40002061B section 10.1, table 10-1: a pin change is a wake-up source in
/// idle mode. Section 13.2.5: PCIF2 "is cleared when the interrupt routine
/// is executed".
#[test]
fn a_pin_change_wakes_the_cpu_from_idle_sleep() {
    let elf = avr_asm!(
        "
            jmp main
            .org 4 * PCINT2_vect_num, 0xff
        pcint2_vector:
            jmp count
            .org _VECTORS_SIZE, 0xff
        count:
            inc r20
            reti
        main:
            ldi r16, 1 << PCINT20
            sts PCMSK2, r16         ; PD4
            ldi r16, 1 << PCIE2
            sts PCICR, r16
            ldi r16, 1 << SE
            out SMCR, r16           ; idle mode, sleep enabled
            sei
            sleep
            cli
            in r21, PCIFR
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load(elf);
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let pd4 = driver(&mut mcu, bench, "PD4");
    mcu.start().unwrap();
    mcu.driver_schedule(pd4, Drive::High, mcu.time_of_cycle(1000));
    let vector = step_to(&mut mcu, label(elf, "pcint2_vector"));
    // The synchroniser has the change at 1001 and PCIF2 goes up at 1003.
    // Four cycles from the flag to the vector (DS40002061B section 7.7.1),
    // and five to wake up (`Cpu::perform`).
    assert_eq!(vector, 1003 + 4 + 5);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (1, 0));
}

/// The chip can interrupt itself by driving an output pin.
///
/// DS40002061B section 13: "the interrupts will trigger even if the INT0 and
/// INT1 or PCINT23...0 pins are configured as outputs".
#[test]
fn the_chip_can_interrupt_itself_through_an_output_pin() {
    let mut mcu = elf_load(avr_asm!(
        "
            jmp main
            .org 4 * INT0_vect_num, 0xff
            jmp count
            .org _VECTORS_SIZE, 0xff
        count:
            inc r20
            reti
        main:
            ldi r16, 1 << ISC00
            sts EICRA, r16          ; INT0, any change
            out EIMSK, r16          ; and enabled: INT0 is bit 0 too
            sei
            sbi DDRD, DDD2          ; PD2 an output, driven high
            sbi PORTD, PORTD2
            .rept 20
            nop
            .endr
            sbi PIND, PIND2         ; toggled low
            .rept 20
            nop
            .endr
            cli
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 2);
}

/// A pulse shorter than a clock period that falls between two samples is
/// missed.
///
/// DS40002061B section 13.2.1: "pulses that last longer than one clock
/// period will generate an interrupt. Shorter pulses are not ensured to".
/// The model sees a pin as the synchroniser samples it, half a clock period
/// before each edge.
#[test]
fn a_pulse_between_two_samples_is_missed() {
    let program = avr_asm!(
        "
            jmp main
            .org _VECTORS_SIZE, 0xff
        main:
            ldi r16, 1 << ISC00
            sts EICRA, r16          ; INT0, any change
            .rept 200
            nop
            .endr
            in r20, EIFR
        done:
            rjmp done
        "
    );
    for (from, to, seen) in [(100.0, 101.0, true), (100.0, 100.4, false), (100.4, 100.6, true)] {
        let mut mcu = elf_load(program);
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let pd2 = driver(&mut mcu, bench, "PD2");
        mcu.start().unwrap();
        let at = |cycle: f64| {
            let period = mcu.time_of_cycle(1).as_ps();
            Time::from_ps((cycle * period as f64) as u64)
        };
        let (rise, fall) = (at(from), at(to));
        mcu.driver_schedule(pd2, Drive::High, rise);
        mcu.driver_schedule(pd2, Drive::Low, fall);
        assert_eq!(mcu.run(1000), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[20] == 1, seen, "high from cycle {from} to {to}");
    }
}

/// A floating pin whose interrupt is enabled is a finding.
///
/// It reads as noise on hardware.
#[test]
fn an_enabled_interrupt_on_a_floating_pin_is_a_finding() {
    let mut mcu = elf_load(avr_asm!(
        "
            jmp main
            .org _VECTORS_SIZE, 0xff
        main:
            ldi r16, 1 << INT0
            out EIMSK, r16          ; INT0, low level
            .rept 20
            nop
            .endr
        done:
            rjmp done
        "
    ));
    let pd2 = mcu.pad("PD2").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let button = mcu.nets_mut().driver_add(pd2, bench, Electrical::PLACEHOLDER);
    mcu.drive(button, Drive::Low);
    mcu.start().unwrap();
    mcu.driver_schedule(button, Drive::HighZ, mcu.time_of_cycle(5));
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, by, .. }, .. }) =
        mcu.run(1000)
    else {
        panic!("no finding")
    };
    assert_eq!(
        (kind, net.as_deref(), by),
        (FindingKind::FloatingInput, Some("PD2"), "an external interrupt")
    );
}

/// The program that enables INT0 at a low level and then waits.
const INT0_LOW_LEVEL: &[u8] = avr_asm!(
    "
        jmp main
        .org _VECTORS_SIZE, 0xff
    main:
        ldi r16, 1 << INT0
        out EIMSK, r16          ; INT0, low level
    done:
        rjmp done
    "
);

/// The finding of a run that ends in one, and its time.
fn finding(run: Result<Stop, Fault>) -> ((FindingKind, Option<String>, &'static str), Time) {
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, by, time }, .. }) = run
    else {
        panic!("no finding: {run:?}")
    };
    ((kind, net, by), time)
}

/// INT0 reads its pin by its voltage against the thresholds of the port
/// pins: high from a part on 3.3 V on a chip on 5 V, but neither low nor
/// high from one on 2.5 V, which is a finding while the interrupt is
/// enabled.
///
/// DS40002061B table 30-1: from a VCC of 2.4 V, VIH is 0.6 VCC, 3 V at 5 V.
#[test]
fn int0_reads_high_from_0v6_of_vcc() {
    for (part, unknown) in [(3.3, false), (2.5, true)] {
        let mut mcu = elf_load(INT0_LOW_LEVEL);
        let (button, _) = part_on(&mut mcu, 5.0, part, "PD2");
        mcu.start().unwrap();
        mcu.driver_schedule(button, Drive::High, mcu.time_of_cycle(10));
        let run = mcu.run(1000);
        if unknown {
            let expected = (FindingKind::UnknownInput, Some("PD2".into()), "an external interrupt");
            assert_eq!(finding(run).0, expected, "{part} V");
        } else {
            assert_eq!(run, Ok(Stop::Halted), "{part} V");
        }
    }
}

/// A supply that falls below what VIH needs wakes INT0 with no change of
/// the pin's drive, and its pin is a finding from then on.
///
/// DS40002061B table 30-1: from a VCC of 2.4 V, VIH is 0.6 VCC, 3 V at 5 V.
#[test]
fn a_falling_supply_of_what_drives_int0_is_a_finding_at_once() {
    let mut mcu = elf_load(INT0_LOW_LEVEL);
    let (button, supply) = part_on(&mut mcu, 5.0, 5.0, "PD2");
    mcu.drive(button, Drive::High);
    mcu.start().unwrap();
    let fell = mcu.time_of_cycle(100);
    assert_eq!(mcu.advance_to(fell), Ok(Stop::Deadline));
    mcu.sim.source_set(supply, 2.5);
    let (found, at) = finding(mcu.run(1000));
    let expected = (FindingKind::UnknownInput, Some("PD2".into()), "an external interrupt");
    assert_eq!(found, expected);
    // The synchroniser's next sample sees it.
    assert!(at >= fell && at <= fell + mcu.time_of_cycle(1), "{at} after {fell}");
}

/// An edge from before its interrupt is enabled is served once it is.
///
/// The flags do not need their interrupt to be enabled, as in Microchip's
/// simulator core. The pin is not watched until then, and its edge is not
/// lost.
#[test]
fn an_edge_from_before_its_interrupt_is_enabled_is_served_once_it_is() {
    let programs = [
        (
            "INT0",
            avr_asm!(
                "
            jmp main
            .org 4 * INT0_vect_num, 0xff
            jmp count
            .org _VECTORS_SIZE, 0xff
        count:
            inc r20
            reti
        main:
            ldi r16, (1 << ISC01) | (1 << ISC00)
            sts EICRA, r16          ; INT0 rising
            ldi r16, 1 << PCINT18
            sts PCMSK2, r16         ; PCINT18, also PD2
            sei
            .rept 40
            nop
            .endr
            in r21, EIFR
            in r22, PCIFR
            ldi r16, 1 << INT0
            sts EIMSK + 0x20, r16
            .rept 10
            nop
            .endr
        done:
            rjmp done
        "
            ),
        ),
        (
            "PCINT2",
            avr_asm!(
                "
            jmp main
            .org 4 * PCINT2_vect_num, 0xff
            jmp count
            .org _VECTORS_SIZE, 0xff
        count:
            inc r20
            reti
        main:
            ldi r16, (1 << ISC01) | (1 << ISC00)
            sts EICRA, r16          ; INT0 rising
            ldi r16, 1 << PCINT18
            sts PCMSK2, r16         ; PCINT18, also PD2
            sei
            .rept 40
            nop
            .endr
            in r21, EIFR
            in r22, PCIFR
            ldi r16, 1 << PCIE2
            sts PCICR, r16
            .rept 10
            nop
            .endr
        done:
            rjmp done
        "
            ),
        ),
    ];
    for (vector, program) in programs {
        let mut mcu = elf_load(program);
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let pd2 = driver(&mut mcu, bench, "PD2");
        mcu.start().unwrap();
        mcu.driver_schedule(pd2, Drive::High, mcu.time_of_cycle(20));
        assert_eq!(mcu.run(1000), Ok(Stop::Halted));
        assert_eq!((mcu.cpu.r[21], mcu.cpu.r[22]), (0x01, 0x04), "the flags before");
        assert_eq!(mcu.cpu.r[20], 1, "vector {vector}");
    }
}

/// Only the pins whose interrupt is enabled are watched.
///
/// Only those can change a request: INTn with its bit in EIMSK, and a pin
/// with its bit in PCMSKx once PCICR enables the group.
#[test]
fn only_the_pins_with_an_enabled_interrupt_are_watched() {
    let mut nets = Nets::new();
    let rails = Rails { vcc: nets.add("VCC"), gnd: nets.add("GND") };
    let cmos = Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.6) };
    let mut net = |name: &str| {
        let net = nets.add(name);
        (net, nets.input_add(net, rails, cmos.always().to_vec(), Time::ZERO))
    };
    let (pd2, pd3, pb0, pb1) = (net("PD2"), net("PD3"), net("PB0"), net("PB1"));
    let mut pcint = [[None; 8]; GROUPS];
    (pcint[0][0], pcint[0][1]) = (Some(pb0.1), Some(pb1.1));
    (pcint[2][2], pcint[2][3]) = (Some(pd2.1), Some(pd3.1));
    let mut int = [None; INTS];
    (int[0], int[1]) = (Some(pd2.1), Some(pd3.1));
    let (pd3, pb0, pb1) = (pd3.0, pb0.0, pb1.0);
    let pins = Pins { int, pcint, clock: [None; 2], clocked: [None; 2] };
    let vectors = Vectors::default();
    let (layout, general) = (Layout::as_on_the_atmega328p(), General::of(&vectors));
    let mut exint = placed(pins, layout, vectors, 0, general, Triggers::default());
    let clock = Clock::new(16_000_000);
    let mut effects = Vec::new();
    let mut shared = Shared::default();
    let mut cx = BusCx::new(0, &nets, &clock, &mut effects).with_shared(&mut shared);
    let mut waits = Waits::default();
    let mut watched = |addr: u16, value: u8| {
        exint.write(u32::from(addr), Size::Byte, u32::from(value), &mut cx).unwrap();
        waits.poll(&mut exint, &mut cx);
        waits.nets()
    };
    assert_eq!(watched(PCMSK0, 0x02), [], "PCICR does not enable the group");
    assert_eq!(watched(PCICR, 0x01), [pb1]);
    assert_eq!(watched(EIMSK, 0x02), [pd3, pb1]);
    assert_eq!(watched(PCMSK0, 0x01), [pd3, pb0], "PB1 is no longer watched");
}

/// A pin is compared with its last sample, also when its bit in PCMSKx was
/// clear then. So setting the bit does not make a change of a pin that has been
/// high for long, and the pin's next change is one.
#[test]
fn setting_a_mask_bit_is_no_pin_change() {
    let mut mcu = build(|p| {
        let nops = |p: &mut crate::asm::Asm| (0..20).for_each(|_| _ = p.nop());
        nops(p);
        p.ldi(16, 1 << 4).sts(PCMSK2, 16); // PCINT20 (PD4)
        nops(p);
        p.input(20, PCIFR - 0x20);
        nops(p);
        p.input(21, PCIFR - 0x20).halt();
    });
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let pd4 = driver(&mut mcu, bench, "PD4");
    mcu.start().unwrap();
    mcu.driver_schedule(pd4, Drive::High, mcu.time_of_cycle(8));
    mcu.driver_schedule(pd4, Drive::Low, mcu.time_of_cycle(50));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0, 1 << 2), "PCIFR");
}

/// With a clock on an enabled INT0, the edges to come do not wake the logic:
/// only one that it has yet to see does.
#[test]
fn a_clock_on_int0_wakes_the_logic_only_for_its_edges() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let nets = sim.nets_mut();
    let pd2 = nets.add("PD2");
    let cmos = Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.6) };
    let input = nets.input_add(pd2, rails, cmos.always().to_vec(), Time::ZERO);
    let driver = nets.driver_add(pd2, bench, Electrical::PLACEHOLDER);
    let square = Square::new(Frequency::from_hz(1_000_000), Time::ZERO);
    nets.drive(driver, Drive::Clock(square), Time::ZERO);
    let mut int = [None; INTS];
    int[0] = Some(input);
    let pins = Pins { int, pcint: [[None; 8]; GROUPS], clock: [None; 2], clocked: [None; 2] };
    let mut vectors = Vectors { int: [None; INTS], pcint: [None; GROUPS] };
    vectors.int[0] = Some(1);
    let mut exint = Exint::placed(pins, Layout::as_on_the_atmega328p(), vectors);
    let clock = Clock::new(16_000_000);
    let mut effects = Vec::new();
    // The clock has an edge every 8 cycles, at the CPU's own, which the
    // synchroniser sees a cycle later.
    let mut wake = |cycle| {
        let mut cx = BusCx::new(cycle, nets, &clock, &mut effects);
        exint.catch_up(cycle, &mut cx);
        exint.next_wake(cycle, &cx)
    };
    assert_eq!([wake(12), wake(16), wake(20)], [None, Some(17), None]);
}
