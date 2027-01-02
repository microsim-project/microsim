//! The watchdog, DS40002061B sections 11.8 and 11.9.2.

use microsim_core::param::Param;
use microsim_core::sim::net::{Drive, Electrical};

use super::*;
use crate::asm::Asm;
use crate::chip::{Standalone, Stop};
use crate::system::{CLKPR, MCUSR, MCUSR_EXTRF, MCUSR_PORF, MCUSR_WDRF, SMCR};
use crate::testing::{
    Board, build_for, crystal, crystal_for, in_atmega328p, in_peripheral, without_watchdog,
};
use crate::{atmega32u4, atmega168p, atmega2560};

mod early_warning;

/// The shortest time-out, 2048 cycles at 128 kHz: table 11-2.
const MS_16: Time = Time::from_ms(16);

/// A cycle of the chip, at 16 MHz.
const CYCLE: Time = Time::from_ps(62_500);

/// A cycle of the oscillator at 128 kHz, by which a write that enables the
/// watchdog starts its count later than WDR does, as on an ATmega2560 on an
/// Elegoo Mega 2560 board (`tests/firmware/watchdog.c`).
const ENABLED: Time = Time::from_ps(7_812_500);

/// Three cycles of the oscillator at 128 kHz, by which the reset comes after
/// its time-out on that board.
const RESET: Time = Time::from_ps(3 * 7_812_500);

/// More than an instruction takes, by which a run may go past its deadline.
const MARGIN: Time = Time::from_ps(62_500 * 4);

/// Where the programs have the handler that every vector jumps to. It
/// counts in r20.
const HANDLER: u16 = 128;

/// Write `value` to WDTCSR by the timed sequence of section 11.8.2.
fn set(a: &mut Asm, value: u8) {
    a.ldi(16, WDCE | WDE).ldi(17, value).sts(WDTCSR, 16).sts(WDTCSR, 17);
}

/// A program that counts its starts in r21, does what `setup` writes and
/// spins. Its handler counts in r20.
fn program(a: &mut Asm, setup: impl FnOnce(&mut Asm)) {
    a.jmp(HANDLER + 4);
    while a.here() < HANDLER {
        a.jmp(HANDLER);
    }
    a.subi(20, 0xFF).reti().nop().nop();
    a.subi(21, 0xFF);
    setup(a);
    a.halt();
}

/// An ATmega328P at 16 MHz with [`program`], which is out of reset 19 CK
/// after it: DS80000855C section 3.1.2.
fn chip(setup: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(crystal(16_000_000).fuse("SUT", 0b01), |a| program(a, setup))
}

fn wdtcsr(mcu: &mut Standalone) -> u8 {
    mcu.read(u32::from(WDTCSR), Size::Byte).unwrap() as u8
}

fn mcusr(mcu: &mut Standalone) -> u8 {
    mcu.read(u32::from(MCUSR), Size::Byte).unwrap() as u8
}

fn run_to(mcu: &mut Standalone, time: Time) {
    let stop = mcu.advance_to(time);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    assert_eq!(mcu.advance_to(time), Ok(Stop::Deadline));
}

/// Run `mcu` until it spins, and return the cycles then. The run never halts
/// while the watchdog counts.
fn run_to_spin(mcu: &mut Standalone) -> u64 {
    const SPIN: u16 = 0xCFFF;
    while mcu.mem.flash_word(mcu.cpu.pc) != Some(SPIN) {
        mcu.step().unwrap();
    }
    mcu.cycles()
}

/// Run `mcu` up to just before `time` and just after: whether WDIF is set
/// then.
fn wdif_around(mcu: &mut Standalone, time: Time) -> [bool; 2] {
    [time - MARGIN, time + MARGIN].map(|time| {
        run_to(mcu, time);
        wdtcsr(mcu) & WDIF != 0
    })
}

/// Table 11-2: WDP3:0 select 2K cycles of the oscillator, 16 ms, to 1024K,
/// 8 s, each twice as long as the one before. The table rounds from 0.125 s
/// on.
#[test]
fn the_time_outs_are_those_of_table_11_2() {
    for wdp in 0..=9 {
        let bits = if wdp & 8 != 0 { WDP3 } else { 0 } | wdp & 7;
        let mut mcu = chip(|a| set(a, WDIE | bits));
        let time_out = MS_16 * (1 << wdp) + ENABLED;
        assert_eq!(wdif_around(&mut mcu, time_out), [false, true], "WDP = {wdp}");
        assert_eq!(wdtcsr(&mut mcu), WDIF | WDIE | bits);
    }
}

/// Table 11-2: WDP3:0 from 10 are reserved.
#[test]
fn a_reserved_time_out_is_not_modelled() {
    let what = "a reserved watchdog time-out (WDTCSR WDP3:0)";
    let fault = in_atmega328p(in_peripheral("WDT", PeripheralFault::Unmodelled { what }));
    for wdp in 2..=7 {
        let mut mcu = chip(|a| set(a, WDIE | WDP3 | wdp));
        assert_eq!(mcu.run(1_000), Err(fault.clone()), "{wdp}");
    }
}

/// Table 11-1: with WDE and WDIE clear the watchdog is stopped, as after a
/// power-on reset.
#[test]
fn the_watchdog_is_stopped_after_power_on() {
    let mut mcu = chip(|_| {});
    run_to(&mut mcu, Time::from_ms(10_000));
    assert_eq!((wdtcsr(&mut mcu), mcusr(&mut mcu), mcu.cpu.r[21]), (0, MCUSR_PORF, 1));
}

/// Table 11-1: with WDE set, a time-out resets the chip, which sets WDRF
/// (section 11.9.1). The chip starts again after a pulse of one CK (section
/// 11.6) and the start-up time.
#[test]
fn a_time_out_with_wde_set_resets_the_chip() {
    let mut mcu = chip(|a| set(a, WDE | 1));
    let reset = MS_16 * 2 + ENABLED + RESET;
    run_to(&mut mcu, reset - MARGIN);
    assert_eq!((mcu.cpu.r[21], mcusr(&mut mcu)), (1, MCUSR_PORF));
    run_to(&mut mcu, reset + CYCLE * 19);
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF | MCUSR_WDRF);
    run_to(&mut mcu, reset + CYCLE * 35);
    // Four cycles of the oscillator are 500 of the chip.
    assert_eq!(mcu.chip.running_since(), Some(2 * 256_000 + 500 + 20));
    assert_eq!(mcu.cpu.r[21], 2);
}

/// Section 11.8.2: after a reset by the watchdog, "the device will be reset
/// and the Watchdog Timer will stay enabled". "WDE is always set when WDRF is
/// set" (section 11.9.2), and WDP3:0 are 0, so that it resets the chip again
/// after 16 ms unless the program sees to it.
#[test]
fn the_watchdog_goes_on_with_the_shortest_time_out_after_its_reset() {
    let mut mcu = chip(|a| {
        // Only the first time round.
        a.cpi(21, 1);
        let skip = a.here() + 7;
        a.brne(skip);
        set(a, WDE | 1);
    });
    run_to(&mut mcu, MS_16 * 2 + ENABLED + RESET + CYCLE * 100);
    assert_eq!((mcu.cpu.r[21], wdtcsr(&mut mcu)), (2, WDE));
    // The count starts at the oscillator's last edge as the chip leaves
    // reset.
    let reset = MS_16 * 3 + ENABLED + RESET * 2;
    run_to(&mut mcu, reset - MARGIN);
    assert!(!mcu.chip.held_in_reset());
    run_to(&mut mcu, reset + MARGIN);
    assert!(mcu.chip.held_in_reset());
}

/// Section 11.9.2: "To clear WDE, WDRF must be cleared first." The routine
/// of section 11.8.2 that turns the watchdog off does so.
#[test]
fn wde_stays_set_until_wdrf_is_cleared() {
    let after_a_reset = |setup: fn(&mut Asm)| {
        let mut mcu = chip(setup);
        assert_eq!(mcu.reset(Reset::Watchdog), Ok(()));
        run_to(&mut mcu, Time::from_us(100));
        wdtcsr(&mut mcu)
    };
    assert_eq!(after_a_reset(|a| set(a, 0)), WDE);
    let clear = |a: &mut Asm| {
        a.ldi(16, 0).sts(MCUSR, 16);
    };
    assert_eq!(after_a_reset(clear), WDE);
    assert_eq!(
        after_a_reset(|a| {
            a.wdr().ldi(16, 0).sts(MCUSR, 16);
            set(a, 0);
        }),
        0
    );
}

/// An external reset stops the watchdog, unless WDRF is still set from
/// before, which keeps WDE set: sections 11.9.1 and 11.9.2.
#[test]
fn an_external_reset_stops_the_watchdog_unless_wdrf_is_set() {
    let mut mcu = chip(|_| {});
    mcu.write(u32::from(WDTCSR), Size::Byte, (WDE | WDIE).into()).unwrap();
    assert_eq!(wdtcsr(&mut mcu), WDE | WDIE);
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(wdtcsr(&mut mcu), 0);
    assert_eq!(mcu.reset(Reset::Watchdog), Ok(()));
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    run_to(&mut mcu, Time::from_us(100));
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF | MCUSR_EXTRF | MCUSR_WDRF);
    assert_eq!(wdtcsr(&mut mcu), WDE);
}

/// Table 11-1: with WDTON programmed the watchdog is in the system reset mode
/// whatever WDE and WDIE are. "The System Reset mode bit (WDE) and Interrupt
/// mode bit (WDIE) are locked to 1 and 0 respectively" (section 11.8.2). It
/// runs from power-on.
#[test]
fn with_wdton_programmed_the_watchdog_always_resets_the_chip() {
    let config = || crystal(16_000_000).fuse("SUT", 0b01).program("WDTON");
    let mut mcu = build_for(config(), |a| program(a, |_| {}));
    assert_eq!(wdtcsr(&mut mcu), WDE);
    run_to(&mut mcu, MS_16 + RESET - MARGIN);
    assert!(!mcu.chip.held_in_reset());
    run_to(&mut mcu, MS_16 + RESET + MARGIN);
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF | MCUSR_WDRF);

    // The program tries to turn it off, which only changes the time-out.
    let mut mcu = build_for(config(), |a| {
        program(a, |a| {
            set(a, WDIE | 1);
            a.sei();
        });
    });
    run_to(&mut mcu, MS_16 * 2 + RESET - MARGIN);
    assert_eq!((wdtcsr(&mut mcu), mcu.cpu.r[20]), (WDE | 1, 0));
    run_to(&mut mcu, MS_16 * 2 + RESET + MARGIN);
    assert!(mcu.chip.held_in_reset());
}

/// Table 11-1: with WDIE alone set, each time-out requests the interrupt
/// and nothing resets the chip. The vector clears WDIF. WDIE stays set, as
/// in Microchip's simulator core for the ATmega168P: section 11.9.2 has the
/// vector clear it in the interrupt and system reset mode.
#[test]
fn the_interrupt_mode_interrupts_at_every_time_out() {
    let mut mcu = chip(|a| {
        set(a, WDIE);
        a.sei();
    });
    for count in 1..=5 {
        run_to(&mut mcu, MS_16 * u64::from(count) + ENABLED - MARGIN);
        assert_eq!(mcu.cpu.r[20], count - 1);
        run_to(&mut mcu, MS_16 * u64::from(count) + ENABLED + CYCLE * 20);
        assert_eq!((mcu.cpu.r[20], wdtcsr(&mut mcu)), (count, WDIE));
    }
    assert_eq!((mcu.cpu.r[21], mcusr(&mut mcu)), (1, MCUSR_PORF));
}

/// Section 11.9.2: with WDIE and WDE set, "the first time-out in the
/// Watchdog Timer will set WDIF. Executing the corresponding interrupt
/// vector will clear WDIE and WDIF automatically by hardware (the Watchdog
/// goes to System Reset Mode)".
#[test]
fn the_interrupt_and_system_reset_mode_interrupts_and_then_resets() {
    let mut mcu = chip(|a| {
        set(a, WDE | WDIE);
        a.sei();
    });
    run_to(&mut mcu, MS_16 + ENABLED + CYCLE * 20);
    assert_eq!((mcu.cpu.r[20], wdtcsr(&mut mcu)), (1, WDE));
    run_to(&mut mcu, MS_16 * 2 + ENABLED + RESET - MARGIN);
    assert!(!mcu.chip.held_in_reset());
    run_to(&mut mcu, MS_16 * 2 + ENABLED + RESET + MARGIN);
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF | MCUSR_WDRF);
}

/// Section 11.9.2: it is the watchdog's own vector that clears WDIE and WDIF.
/// The overflows of Timer/Counter0 leave them alone.
#[test]
fn the_handler_of_another_interrupt_leaves_wdie_and_wdif_set() {
    const TCCR0B: u16 = 0x45;
    const TIMSK0: u16 = 0x6E;
    let mut mcu = chip(|a| {
        a.ldi(18, 1).sts(TIMSK0, 18).sts(TCCR0B, 18);
        set(a, WDE | WDIE);
        a.sei();
    });
    run_to(&mut mcu, MS_16 - MARGIN);
    assert_ne!(mcu.cpu.r[20], 0);
    assert_eq!(wdtcsr(&mut mcu), WDE | WDIE);
    run_to(&mut mcu, MS_16 * 2 - MARGIN);
    assert_eq!((mcu.cpu.r[21], wdtcsr(&mut mcu)), (1, WDE));
}

/// Section 11.9.2: "To stay in Interrupt and System Reset Mode, WDIE must be
/// set after each interrupt." Any write sets it.
#[test]
fn setting_wdie_after_each_interrupt_puts_the_reset_off() {
    let mut mcu = chip(|a| {
        set(a, WDE | WDIE);
        a.sei();
    });
    for count in 1..=4 {
        run_to(&mut mcu, MS_16 * count + ENABLED + CYCLE * 20);
        assert_eq!((u64::from(mcu.cpu.r[20]), wdtcsr(&mut mcu)), (count, WDE));
        mcu.write(u32::from(WDTCSR), Size::Byte, (WDE | WDIE).into()).unwrap();
    }
    assert_eq!(mcu.cpu.r[21], 1);
}

/// Section 11.9.2: "If the interrupt is not executed before the next
/// time-out, a System Reset will be applied."
#[test]
fn an_interrupt_not_taken_before_the_next_time_out_resets_the_chip() {
    let mut mcu = chip(|a| set(a, WDE | WDIE));
    assert_eq!(wdif_around(&mut mcu, MS_16 + ENABLED), [false, true]);
    run_to(&mut mcu, MS_16 * 2 + ENABLED + RESET - MARGIN);
    assert!(!mcu.chip.held_in_reset());
    run_to(&mut mcu, MS_16 * 2 + ENABLED + RESET + MARGIN);
    assert!(mcu.chip.held_in_reset());
}

/// Section 11.9.2: "WDIF is cleared by writing a logic one to the flag", and
/// a zero leaves it.
#[test]
fn wdif_is_cleared_by_writing_a_one() {
    let mut mcu = chip(|a| set(a, WDIE));
    run_to(&mut mcu, MS_16 + ENABLED + MARGIN);
    let addr = u32::from(WDTCSR);
    mcu.write(addr, Size::Byte, WDIE.into()).unwrap();
    assert_eq!(wdtcsr(&mut mcu), WDIF | WDIE);
    mcu.write(addr, Size::Byte, (WDIF | WDIE).into()).unwrap();
    assert_eq!(wdtcsr(&mut mcu), WDIE);
}

/// Section 11.8.2: WDR is used "to restart the counter before the time-out
/// value is reached".
#[test]
fn wdr_starts_the_count_again() {
    // At 10 ms: 40 000 turns of 4 cycles.
    let mut mcu = chip(|a| {
        set(a, WDE);
        a.ldi(24, 0x40).ldi(25, 0x9C);
        let wait = a.here();
        a.sbiw(24, 1).brne(wait).wdr();
    });
    // The WDR is a few cycles after 10 ms, which is an edge of the
    // oscillator.
    run_to(&mut mcu, Time::from_ms(26) + RESET - MARGIN);
    assert!(!mcu.chip.held_in_reset());
    run_to(&mut mcu, Time::from_ms(26) + RESET + MARGIN);
    assert!(mcu.chip.held_in_reset());
}

/// On an ATmega2560 on an Elegoo Mega 2560 board (`tests/firmware/watchdog.c`)
/// the first time-out after a write enables the watchdog comes a cycle of the
/// oscillator later than one after WDR, which counts from the oscillator's
/// last edge.
#[test]
fn an_enabling_write_counts_from_an_edge_of_the_oscillator_later_than_wdr() {
    let mut mcu = chip(|a| set(a, WDIE));
    assert_eq!(wdif_around(&mut mcu, MS_16 + ENABLED), [false, true]);
    let mut mcu = chip(|a| {
        set(a, WDIE);
        a.wdr();
    });
    assert_eq!(wdif_around(&mut mcu, MS_16), [false, true]);
}

/// On that board a WDR just before the write that enables the watchdog has it
/// count from the oscillator's last edge (`tests/firmware/sleep.c`), as after
/// a WDR while it runs.
// TODO: measure on hardware whether a WDR long before the write does so too.
#[test]
fn a_wdr_while_stopped_has_the_enabling_write_count_from_the_last_edge() {
    let mut mcu = chip(|a| {
        a.wdr();
        set(a, WDIE);
    });
    assert_eq!(wdif_around(&mut mcu, MS_16), [false, true]);
}

/// On an ATmega2560 on an Elegoo Mega 2560 board (`tests/firmware/watchdog.c`)
/// the chip runs for three cycles of the oscillator after the time-out that
/// resets it.
#[test]
fn the_reset_comes_three_cycles_of_the_oscillator_after_its_time_out() {
    let mut mcu = chip(|a| {
        set(a, WDE);
        a.wdr();
    });
    run_to(&mut mcu, MS_16 + MARGIN);
    assert_eq!((mcu.chip.held_in_reset(), mcusr(&mut mcu)), (false, MCUSR_PORF));
    run_to(&mut mcu, MS_16 + RESET - MARGIN);
    assert!(!mcu.chip.held_in_reset());
    run_to(&mut mcu, MS_16 + RESET + MARGIN);
    assert!(mcu.chip.held_in_reset());
}

/// WDR takes one cycle, DS40002198B table 6-123, with the watchdog stopped
/// or not.
#[test]
fn wdr_takes_one_cycle() {
    let cycles = |setup: fn(&mut Asm)| run_to_spin(&mut chip(setup));
    let stopped = |a: &mut Asm| {
        a.wdr();
    };
    assert_eq!(cycles(stopped), cycles(|_| {}) + 1);
    let running = |a: &mut Asm| {
        set(a, WDE);
        a.wdr();
    };
    assert_eq!(cycles(running), cycles(|a| set(a, WDE)) + 1);
}

/// WDTCSR after a timed sequence for WDIE and WDP3:0 = 3 whose second write
/// comes `nops` cycles later than it could, which is two cycles after the
/// first.
fn sequence_with(nops: usize) -> u8 {
    let mut mcu = chip(|a| {
        a.ldi(16, WDCE | WDE).ldi(17, WDIE | 3).sts(WDTCSR, 16);
        for _ in 0..nops {
            a.nop();
        }
        a.sts(WDTCSR, 17);
    });
    run_to_spin(&mut mcu);
    wdtcsr(&mut mcu)
}

/// Section 11.8.2: "Within the next four clock cycles, write the WDE and
/// Watchdog prescaler bits (WDP) as desired". Microchip's simulator core for
/// the ATmega168P takes the write in the fourth cycle and not in the fifth
/// too. WDIE needs no sequence.
#[test]
fn the_settings_change_only_within_four_cycles_of_wdce() {
    assert_eq!([0, 1, 2].map(sequence_with), [WDIE | 3; 3]);
    assert_eq!([3, 4].map(sequence_with), [WDE | WDIE; 2]);
}

/// Section 11.9.2: "Once written to one, hardware will clear WDCE after four
/// clock cycles." An LDS after the STS reads in its second cycle.
#[test]
fn wdce_reads_as_one_for_four_cycles() {
    let read_after = |nops| {
        let mut mcu = chip(|a| {
            a.ldi(16, WDCE | WDE).sts(WDTCSR, 16);
            for _ in 0..nops {
                a.nop();
            }
            a.lds(18, WDTCSR);
        });
        run_to_spin(&mut mcu);
        mcu.cpu.r[18]
    };
    assert_eq!([0, 1, 2].map(read_after), [WDCE | WDE; 3]);
    assert_eq!([3, 4].map(read_after), [WDE; 2]);
}

/// Section 11.9.2: "To clear the WDE bit, and/or change the prescaler bits,
/// WDCE must be set." Setting WDE needs no sequence, and WDCE is not set
/// without WDE (section 11.8.2).
#[test]
fn without_the_sequence_wde_is_only_set_and_the_time_out_kept() {
    let mut mcu = chip(|_| {});
    for (value, reads) in
        [(WDIE | 7, WDIE), (WDCE | WDIE, WDIE), (WDE | WDP3, WDE), (0, WDE), (WDIE, WDE | WDIE)]
    {
        mcu.write(u32::from(WDTCSR), Size::Byte, value.into()).unwrap();
        assert_eq!(wdtcsr(&mut mcu), reads, "{value:#010b}");
    }
}

/// Section 11.8.2 has the second write of the sequence "with the WDCE bit
/// cleared". On an ATmega2560 on an Elegoo Mega 2560 board
/// (`tests/firmware/watchdog.c`) one with WDCE set changes the settings too,
/// and one with WDCE and WDE set starts the sequence again besides. A write
/// that changes them and does not start it ends it.
#[test]
fn a_write_with_wdce_set_changes_the_settings_too() {
    // Three writes, two cycles apart, and WDTCSR just after them and 10 cycles
    // later, as the firmware has them.
    let writes = |values: [u8; 3]| {
        let mut mcu = chip(|a| {
            a.ldi(16, values[0]).ldi(17, values[1]).ldi(18, values[2]);
            a.sts(WDTCSR, 16).sts(WDTCSR, 17).sts(WDTCSR, 18).lds(19, WDTCSR);
            for _ in 0..8 {
                a.nop();
            }
            a.lds(20, WDTCSR);
        });
        run_to_spin(&mut mcu);
        [mcu.cpu.r[19], mcu.cpu.r[20]]
    };
    assert_eq!(writes([0x19, 0x19, 0x19]), [0x19, 0x09]);
    assert_eq!(writes([0x18, 0x18, 0x41]), [0x41, 0x41]);
    assert_eq!(writes([0x18, 0x11, 0x11]), [0x01, 0x01]);
    assert_eq!(writes([0x18, 0x19, 0x08]), [0x08, 0x08]);
    assert_eq!(writes([0x18, 0x10, 0x10]), [0x00, 0x00]);
    assert_eq!(writes([0x18, 0x11, 0x42]), [0x41, 0x41]);
}

/// Section 11.8.2: "a change in the WDP bits can result in a time-out when
/// switching to a shorter time-out period". It does so at once if as much has
/// been counted, as in Microchip's simulator core for the ATmega168P.
#[test]
fn a_shorter_time_out_that_has_passed_already_times_out_at_once() {
    let mut mcu = chip(|a| set(a, WDIE | 1));
    let shorten = |mcu: &mut Standalone| {
        for value in [WDCE | WDE, WDIE] {
            mcu.write(u32::from(WDTCSR), Size::Byte, value.into()).unwrap();
        }
    };
    run_to(&mut mcu, Time::from_ms(24));
    shorten(&mut mcu);
    run_to(&mut mcu, Time::from_ms(24) + MARGIN);
    assert_eq!(wdtcsr(&mut mcu), WDIF | WDIE);

    let mut mcu = chip(|a| set(a, WDIE | 1));
    run_to(&mut mcu, Time::from_ms(8));
    shorten(&mut mcu);
    assert_eq!(wdif_around(&mut mcu, MS_16 + ENABLED), [false, true]);
}

/// Enabled again, the watchdog counts from zero without a WDR, as in
/// Microchip's simulator core for the ATmega168P, and from the oscillator's
/// next edge, as on an ATmega2560 on an Elegoo Mega 2560 board
/// (`tests/firmware/watchdog.c`). The datasheet does not say.
#[test]
fn the_count_starts_from_zero_when_the_watchdog_is_enabled() {
    let mut mcu = chip(|a| set(a, WDIE));
    let addr = u32::from(WDTCSR);
    run_to(&mut mcu, Time::from_ms(10));
    mcu.write(addr, Size::Byte, 0).unwrap();
    run_to(&mut mcu, Time::from_ms(30));
    assert_eq!(wdtcsr(&mut mcu), 0);
    mcu.write(addr, Size::Byte, WDIE.into()).unwrap();
    assert_eq!(wdif_around(&mut mcu, Time::from_ms(46) + ENABLED), [false, true]);
}

/// Section 11.8.2: the watchdog counts "cycles of a separate on-chip 128kHz
/// oscillator". Slowing the chip's clock leaves the time-out as it is.
#[test]
fn the_time_out_does_not_follow_the_chips_clock() {
    let mut mcu = chip(|a| {
        set(a, WDIE);
        a.ldi(16, 0x80).ldi(17, 8).sts(CLKPR, 16).sts(CLKPR, 17);
    });
    run_to(&mut mcu, Time::from_us(15_980));
    assert_eq!(mcu.chip.clock().hz(), 62_500);
    assert_eq!(wdtcsr(&mut mcu), WDIE);
    // A cycle is 16 µs now.
    run_to(&mut mcu, Time::from_us(16_020));
    assert_eq!(wdtcsr(&mut mcu), WDIF | WDIE);
}

/// Table 11-2 gives the time-outs in cycles of the oscillator, whose
/// frequency is the parameter fWDT: 2048 cycles at 100 kHz are 20.48 ms.
#[test]
fn the_time_out_follows_the_oscillators_frequency() {
    let config = crystal(16_000_000).fuse("SUT", 0b01).param("fWDT", "100 kHz").unwrap();
    let mut mcu = build_for(config, |a| program(a, |a| set(a, WDIE)));
    // A cycle of the oscillator is 10 µs.
    assert_eq!(wdif_around(&mut mcu, Time::from_us(20_490)), [false, true]);
    assert_eq!(wdif_around(&mut mcu, Time::from_us(40_970)), [true, true]);
}

/// SMCR for power-down mode, with SE: DS40002061B table 10-2.
const POWER_DOWN: u8 = 0b010 << 1 | 1;

/// Table 10-1: the watchdog wakes the chip from power-down mode by its
/// interrupt, and the program goes on. Section 10.5: "the Watchdog
/// continue[s] operating (if enabled)".
#[test]
fn the_interrupt_wakes_the_chip_from_power_down_mode() {
    let mut mcu = chip(|a| {
        set(a, WDIE);
        a.ldi(16, POWER_DOWN).sts(SMCR, 16).sei().sleep().ldi(22, 1);
    });
    run_to(&mut mcu, MS_16 - MARGIN);
    assert!(mcu.cpu.sleeping);
    // 16K CK of start-up time from power-down: table 9-6.
    run_to(&mut mcu, MS_16 + ENABLED + CYCLE * (16 * 1024));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[22]), (0, 0));
    run_to(&mut mcu, MS_16 + ENABLED + CYCLE * (16 * 1024 + 30));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[22], mcu.cpu.r[21]), (1, 1, 1));
}

/// Section 10.5: "a Watchdog System Reset" wakes the chip from power-down
/// mode, and it starts from the reset vector.
#[test]
fn a_reset_by_the_watchdog_ends_power_down_mode() {
    let mut mcu = chip(|a| {
        a.cpi(21, 1);
        let skip = a.here() + 12;
        a.brne(skip);
        set(a, WDE);
        a.ldi(16, POWER_DOWN).sts(SMCR, 16).sei().sleep().nop();
    });
    run_to(&mut mcu, MS_16 + ENABLED + RESET - MARGIN);
    assert!(mcu.cpu.sleeping);
    run_to(&mut mcu, MS_16 + ENABLED + RESET + CYCLE * 35);
    assert_eq!((mcu.cpu.sleeping, mcu.cpu.r[21]), (false, 2));
}

/// The ATmega168P, ATmega2560 and ATmega32U4 have the same watchdog:
/// DS40002065A section 11.9.2, DS40002211A section 12.5.2 and Atmel-7766J
/// section 8.11.1.
#[test]
fn the_other_chips_have_the_same_watchdog() {
    let hz_16m = |device| crystal_for(device, 16_000_000);
    let atmega2560 = hz_16m(atmega2560::device()).fuse("CKSEL", 0b1111).unprogram("JTAGEN");
    let atmega32u4 = hz_16m(atmega32u4::device()).fuse("CKSEL", 0b1111).unprogram("JTAGEN");
    for config in [hz_16m(atmega168p::device()), atmega2560, atmega32u4] {
        let name = config.config.device.name.clone();
        let config = config.param("fWDT", Param::Typical).unwrap();
        let mut mcu = build_for(config, |a| {
            program(a, |a| {
                set(a, WDE | WDIE);
                a.sei();
            });
        });
        run_to(&mut mcu, MS_16 + ENABLED + CYCLE * 20);
        assert_eq!((mcu.cpu.r[20], wdtcsr(&mut mcu)), (1, WDE), "{name}");
        run_to(&mut mcu, MS_16 * 2 + ENABLED + RESET + MARGIN);
        assert_eq!(mcusr(&mut mcu), MCUSR_PORF | MCUSR_WDRF, "{name}");
    }
}

/// A watchdog that the chip's description does not have cannot run, and WDR
/// does nothing.
#[test]
fn wdr_does_nothing_without_a_model_of_the_watchdog() {
    let mut mcu = build_for(Board::new(without_watchdog()).skip_start_up(), |a| {
        a.wdr().halt();
    });
    assert_eq!(run_to_spin(&mut mcu), 1);
}

/// The count starts as the chip leaves reset, here when a low RESET pin lets
/// it go. tTOUT is timed by the same oscillator, and may be longer than the
/// shortest time-out: DS40002061B table 9-2.
#[test]
fn the_watchdog_does_not_run_while_the_chip_is_in_reset() {
    let mut mcu = chip(|_| {});
    let net = mcu.pad("PC6").unwrap();
    let mut part = mcu.sim.component_build("SW1", None).on(mcu.rails);
    let button = part.driver_add(net, Electrical::PLACEHOLDER);
    assert_eq!(mcu.reset(Reset::Watchdog), Ok(()));
    mcu.driver_schedule(button, Drive::Low, Time::from_us(10));
    mcu.driver_schedule(button, Drive::HighZ, Time::from_ms(100));
    run_to(&mut mcu, Time::from_ms(116) + RESET - MARGIN);
    assert!(!mcu.chip.held_in_reset());
    run_to(&mut mcu, Time::from_ms(116) + RESET + MARGIN);
    assert!(mcu.chip.held_in_reset());
}
