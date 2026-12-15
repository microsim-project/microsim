//! The external interrupts, from DS40002061B section 13, and where it says
//! nothing, from measurements on Microchip's simulator core for the
//! ATmega168P (see `microchip/mchp`, whose `external_interrupts` comparison
//! runs the same behaviour against the core step by step).

use super::*;
use crate::asm::Asm;
use crate::mega::{Standalone, Stop};
use crate::testing::{self, step_to};
use microsim_core::peripheral::{MemoryMapped, Waits};
use microsim_core::sim::Clock;
use microsim_core::sim::net::{Drive, DriverId, Nets};
use microsim_core::{Fault, FindingKind};

// I/O addresses, for IN, OUT, SBI and friends.
const PIND_IO: u16 = 0x09;
const DDRD_IO: u16 = 0x0A;
const PORTD_IO: u16 = 0x0B;
const PCIFR_IO: u16 = 0x1B;
const EIFR_IO: u16 = 0x1C;
const EIMSK_IO: u16 = 0x1D;
const SMCR_IO: u16 = 0x33;

/// Where `build` puts the code.
const MAIN: u16 = 0x80;
const HANDLERS: u16 = 0x40;

/// A vector and the code that handles it.
type Handler = (u32, fn(&mut Asm));

/// A program with `main` at [`MAIN`] and a handler for each vector given,
/// eight words each from [`HANDLERS`] on.
fn build(handlers: &[Handler], main: impl FnOnce(&mut Asm)) -> Standalone {
    testing::build(|p| lay_out(p, handlers, main))
}

fn lay_out(p: &mut Asm, handlers: &[Handler], main: impl FnOnce(&mut Asm)) {
    p.jmp(MAIN);
    let mut code = Vec::new();
    for (index, &(vector, handler)) in handlers.iter().enumerate() {
        let at = HANDLERS + 8 * index as u16;
        while p.here() < 2 * vector as u16 {
            p.word(0xFFFF);
        }
        p.jmp(at);
        code.push((at, handler));
    }
    for (at, handler) in code {
        while p.here() < at {
            p.word(0xFFFF);
        }
        handler(p);
        assert!(p.here() <= at + 8, "handler too long");
    }
    while p.here() < MAIN {
        p.word(0xFFFF);
    }
    main(p);
}

/// A driver on a pin, low from the start.
fn driver(mcu: &mut Standalone, pin: &str) -> DriverId {
    let net = mcu.pin(pin).unwrap();
    let driver = mcu.nets_mut().add_driver(net);
    mcu.drive(driver, Drive::Low);
    driver
}

/// `in r0..r15, io`: one read a cycle.
fn read_row(p: &mut Asm, io: u16) {
    for d in 0..16 {
        p.input(d, io);
    }
}

/// The index of the first of r0..r15 with any of `bits` set.
fn first_with(mcu: &Standalone, bits: u8) -> Option<usize> {
    mcu.cpu.r[..16].iter().position(|&value| value & bits != 0)
}

/// Rising edges on INT0 and on PCINT18, which are both PD2.
fn rising_on_pd2(p: &mut Asm) {
    p.ldi(16, 0x03).sts(EICRA, 16); // INT0 rising
    p.ldi(16, 0x04).sts(PCMSK2, 16); // PCINT18
}

/// Figure 13-1 of section 13.1: a pin change raises PCIFx two edges after
/// the synchroniser has the new level. INTFn comes one edge earlier, as in
/// Microchip's core, which the datasheet does not give.
#[test]
fn the_flags_follow_the_synchroniser_one_and_two_edges_later() {
    let mut seen = Vec::new();
    for io in [PIND_IO, EIFR_IO, PCIFR_IO] {
        let mut mcu = build(&[], |p| {
            rising_on_pd2(p);
            read_row(p, io);
            p.halt();
        });
        let pd2 = driver(&mut mcu, "PD2");
        let start = step_to(&mut mcu, MAIN + 6);
        mcu.schedule_drive(pd2, Drive::High, mcu.time_of_cycle(start + 2));
        assert_eq!(mcu.run(1000), Ok(Stop::Halted));
        seen.push(first_with(&mcu, 0x04 | 0x01));
    }
    // Changed at the edge that starts the read in r2, so the synchroniser
    // has it for the read in r3.
    assert_eq!(seen, [Some(3), Some(4), Some(5)], "PIND, then EIFR, then PCIFR");
}

/// Table 13-2: which edges each sense mode reacts to.
#[test]
fn each_sense_mode_sets_intf0_on_its_edges() {
    for (mode, after_rise, after_fall) in [(1, true, true), (2, false, true), (3, true, false)] {
        let mut mcu = build(&[], |p| {
            p.ldi(16, mode).sts(EICRA, 16);
            for _ in 0..20 {
                p.nop();
            }
            p.input(20, EIFR_IO).sbi(EIFR_IO, 0); // after the rise, then clear
            for _ in 0..20 {
                p.nop();
            }
            p.input(21, EIFR_IO).halt(); // after the fall
        });
        let pd2 = driver(&mut mcu, "PD2");
        mcu.schedule_drive(pd2, Drive::High, mcu.time_of_cycle(10));
        mcu.schedule_drive(pd2, Drive::Low, mcu.time_of_cycle(35));
        assert_eq!(mcu.run(1000), Ok(Stop::Halted));
        assert_eq!(
            (mcu.cpu.r[20] == 1, mcu.cpu.r[21] == 1),
            (after_rise, after_fall),
            "mode {mode}"
        );
    }
}

/// Section 13.2.5: a change on a pin that PCMSKx enables raises PCIFx, a
/// change on another does not. In Microchip's core the flag does not need
/// PCICR, only the interrupt does.
#[test]
fn a_pin_change_flag_needs_its_mask_bit_but_not_pcicr() {
    let mut mcu = build(&[], |p| {
        p.ldi(16, 0x10).sts(PCMSK2, 16); // PCINT20 (PD4) only
        for _ in 0..20 {
            p.nop();
        }
        p.input(20, PCIFR_IO);
        p.ldi(16, 0x01).sts(PCMSK0, 16); // PCINT0 (PB0)
        for _ in 0..20 {
            p.nop();
        }
        p.input(21, PCIFR_IO).halt();
    });
    let (pd2, pb0) = (driver(&mut mcu, "PD2"), driver(&mut mcu, "PB0"));
    mcu.schedule_drive(pd2, Drive::High, mcu.time_of_cycle(10)); // not enabled
    mcu.schedule_drive(pb0, Drive::High, mcu.time_of_cycle(40));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0x00, 0x01));
}

fn count_in_r20(p: &mut Asm) {
    p.inc(20).reti();
}

/// Section 13: "the interrupt will trigger as long as the pin is held low".
/// INTF0 reads as 0 in low-level mode (section 13.2.3).
#[test]
fn a_low_level_requests_the_interrupt_while_it_lasts() {
    let mut mcu = build(&[(1, count_in_r20)], |p| {
        p.ldi(16, 0x01).out(EIMSK_IO, 16).sei(); // INT0, low level
        for _ in 0..200 {
            p.nop();
        }
        p.cli().input(21, EIFR_IO).halt();
    });
    let pd2 = driver(&mut mcu, "PD2");
    mcu.drive(pd2, Drive::High);
    mcu.schedule_drive(pd2, Drive::Low, mcu.time_of_cycle(50));
    mcu.schedule_drive(pd2, Drive::High, mcu.time_of_cycle(100));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    // Each round is the entry (3 cycles after the boundary), the jmp (3),
    // inc (1), reti (4), and the one instruction that runs after reti:
    // 12 cycles, for the 50 cycles the level is low.
    assert_eq!(mcu.cpu.r[20], 5);
    assert_eq!(mcu.cpu.r[21], 0);
}

/// Section 13.2.3: a flag is cleared by writing 1 to it. SBI on EIFR
/// writes only that bit, so the other flag stays.
#[test]
fn sbi_clears_only_its_own_flag() {
    let mut mcu = build(&[], |p| {
        p.ldi(16, 0x0F).sts(EICRA, 16); // INT0 and INT1 rising
        for _ in 0..20 {
            p.nop();
        }
        p.input(20, EIFR_IO).sbi(EIFR_IO, 0).input(21, EIFR_IO).halt();
    });
    let (pd2, pd3) = (driver(&mut mcu, "PD2"), driver(&mut mcu, "PD3"));
    mcu.schedule_drive(pd2, Drive::High, mcu.time_of_cycle(5));
    mcu.schedule_drive(pd3, Drive::High, mcu.time_of_cycle(5));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0x03, 0x02));
}

/// In Microchip's core INTFn shows a record of rises and falls that every
/// mode keeps, as the mode selects. A change of mode can show an edge from
/// before it, and writing 1 to INTF0 clears the record whether it shows or
/// not.
#[test]
fn a_change_of_sense_mode_shows_an_earlier_edge() {
    let mut mcu = build(&[], |p| {
        let mode = |p: &mut Asm, mode: u8, into: u16| {
            p.ldi(16, mode).sts(EICRA, 16);
            p.nop().nop().input(into, EIFR_IO);
        };
        p.nop().nop().nop().nop().nop().nop().nop().nop().nop().nop(); // PD2 rises: low-level mode
        mode(p, 0x03, 20); // rising: shows the rise
        mode(p, 0x02, 21); // falling: does not
        mode(p, 0x03, 22); // rising again: shows it again
        p.sbi(EIFR_IO, 0).nop().input(23, EIFR_IO); // cleared
        mode(p, 0x01, 24); // any change: nothing left
        p.halt();
    });
    let pd2 = driver(&mut mcu, "PD2");
    mcu.schedule_drive(pd2, Drive::High, mcu.time_of_cycle(3));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20..25], [1, 0, 1, 0, 0]);
}

/// Section 13.2.4 and 13.2.5: PCI2 wakes the CPU from idle sleep, and
/// entering the handler clears PCIF2.
#[test]
fn a_pin_change_wakes_the_cpu_from_idle_sleep() {
    let mut mcu = build(&[(5, count_in_r20)], |p| {
        p.ldi(16, 0x10).sts(PCMSK2, 16).ldi(16, 0x04).sts(PCICR, 16); // PD4
        p.ldi(16, 0x01).out(SMCR_IO, 16).sei(); // idle mode, sleep enabled
        p.word(0x9588); // sleep
        p.cli().input(21, PCIFR_IO).halt();
    });
    let pd4 = driver(&mut mcu, "PD4");
    mcu.schedule_drive(pd4, Drive::High, mcu.time_of_cycle(1000));
    let vector = step_to(&mut mcu, 2 * 5);
    // The synchroniser has the change at 1001 and PCIF2 goes up at 1003.
    // Four cycles from the flag to the vector, and four to wake up
    // (DS40002061B section 7.7.1).
    assert_eq!(vector, 1003 + 4 + 4);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (1, 0));
}

/// Section 13: "the interrupts will trigger even if the INT0 and INT1 or
/// PCINT23...0 pins are configured as outputs", a way to make a software
/// interrupt.
#[test]
fn the_chip_can_interrupt_itself_through_an_output_pin() {
    let mut mcu = build(&[(1, count_in_r20)], |p| {
        p.ldi(16, 0x01).sts(EICRA, 16).out(EIMSK_IO, 16).sei(); // INT0, any change
        p.sbi(DDRD_IO, 2).sbi(PORTD_IO, 2); // PD2 an output, driven high
        for _ in 0..20 {
            p.nop();
        }
        p.sbi(PIND_IO, 2); // toggled low
        for _ in 0..20 {
            p.nop();
        }
        p.cli().halt();
    });
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 2);
}

/// Sections 13.2.1: "pulses that last longer than one clock period will
/// generate an interrupt. Shorter pulses are not ensured to". The model
/// sees a pin as the synchroniser samples it, half a clock period before
/// each edge, so a shorter pulse that falls between two samples is lost.
#[test]
fn a_pulse_between_two_samples_is_missed() {
    for (from, to, seen) in [(100.0, 101.0, true), (100.0, 100.4, false), (100.4, 100.6, true)] {
        let mut mcu = build(&[], |p| {
            p.ldi(16, 0x01).sts(EICRA, 16); // INT0, any change
            for _ in 0..200 {
                p.nop();
            }
            p.input(20, EIFR_IO).halt();
        });
        let pd2 = driver(&mut mcu, "PD2");
        let at = |cycle: f64| {
            let period = mcu.time_of_cycle(1).as_ps();
            microsim_core::sim::Time::from_ps((cycle * period as f64) as u64)
        };
        let (rise, fall) = (at(from), at(to));
        mcu.schedule_drive(pd2, Drive::High, rise);
        mcu.schedule_drive(pd2, Drive::Low, fall);
        assert_eq!(mcu.run(1000), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[20] == 1, seen, "high from cycle {from} to {to}");
    }
}

/// A floating pin whose interrupt is enabled reads as noise on hardware.
#[test]
fn an_enabled_interrupt_on_a_floating_pin_is_a_finding() {
    let mut mcu = build(&[], |p| {
        p.ldi(16, 0x01).out(EIMSK_IO, 16); // INT0, low level
        for _ in 0..20 {
            p.nop();
        }
        p.halt();
    });
    let pd2 = mcu.pin("PD2").unwrap();
    let button = mcu.nets_mut().add_driver(pd2);
    mcu.drive(button, Drive::Low);
    mcu.schedule_drive(button, Drive::HighZ, mcu.time_of_cycle(5));
    let Err(Fault::Finding { kind, net, by, .. }) = mcu.run(1000) else { panic!("no finding") };
    assert_eq!(
        (kind, net.as_str(), by),
        (FindingKind::FloatingInput, "PD2", "an external interrupt")
    );
}

/// The flags do not need their interrupt to be enabled, as in Microchip's
/// core. So an edge from before the interrupt is enabled is served once
/// it is: the pin is not watched until then, and its edge is not lost.
#[test]
fn an_edge_from_before_its_interrupt_is_enabled_is_served_once_it_is() {
    for (enable, vector) in [(EIMSK, 1), (PCICR, 5)] {
        let mut mcu = build(&[(vector, count_in_r20)], |p| {
            rising_on_pd2(p);
            p.sei();
            for _ in 0..40 {
                p.nop();
            }
            p.input(21, EIFR_IO).input(22, PCIFR_IO);
            p.ldi(16, if enable == EIMSK { 0x01 } else { 0x04 }).sts(enable, 16);
            for _ in 0..10 {
                p.nop();
            }
            p.halt();
        });
        let pd2 = driver(&mut mcu, "PD2");
        mcu.schedule_drive(pd2, Drive::High, mcu.time_of_cycle(20));
        assert_eq!(mcu.run(1000), Ok(Stop::Halted));
        assert_eq!((mcu.cpu.r[21], mcu.cpu.r[22]), (0x01, 0x04), "the flags before");
        assert_eq!(mcu.cpu.r[20], 1, "vector {vector}");
    }
}

/// Only a pin whose interrupt is enabled can change a request, so only
/// those are watched: INTn with its bit in EIMSK, and a pin with its bit
/// in PCMSKx once PCICR enables the group.
#[test]
fn only_the_pins_with_an_enabled_interrupt_are_watched() {
    let mut nets = Nets::new();
    let mut net = |name: &str| nets.add(name);
    let (pd2, pd3, pb0, pb1) = (net("PD2"), net("PD3"), net("PB0"), net("PB1"));
    let mut pcint = [[None; 8]; GROUPS];
    (pcint[0][0], pcint[0][1]) = (Some(pb0), Some(pb1));
    (pcint[2][2], pcint[2][3]) = (Some(pd2), Some(pd3));
    let pins = Pins { int: [pd2, pd3], pcint };
    let mut exint = placed(pins, Layout::as_on_the_atmega328p(), Vectors::default());
    let clock = Clock::new(16_000_000);
    let mut effects = Vec::new();
    let mut cx = BusCx::new(0, &nets, &clock, &mut effects);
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
