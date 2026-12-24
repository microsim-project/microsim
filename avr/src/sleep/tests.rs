//! The sleep modes other than idle, DS40002061B chapter 10 and what the
//! other chips' datasheets say of them.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Crystal, Drive, DriverId, Electrical, Level, Square};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};

use super::*;
use crate::asm::Asm;
use crate::mega::{Standalone, Stop};
use crate::testing::{Board, build_for, crystal, crystal_for, in_peripheral, in_u1, step_to};
use crate::{
    atmega16u2, atmega32u4, atmega168p, atmega2560, clock_switch, exint, pll, spi, system, timer8,
    timer10, timer16, usart,
};

/// SE in SMCR, DS40002061B section 10.11.1, with SM2:0 above it.
const SE: u8 = 1;
/// SMCR for idle mode.
const IDLE: u8 = SE;

/// SMCR to enter `mode`.
fn smcr(mode: Mode) -> u8 {
    (mode.code() as u8) << 1 | SE
}

/// Where the programs have the handler that every vector jumps to. It
/// counts in r20 and reads TCNT0 into r22.
const HANDLER: u16 = 128;

/// A chip of `config` that does what `setup` writes, goes to sleep with
/// `smcr` in SMCR, and then sets r21 to 1.
fn sleeper(config: Board, smcr: u8, setup: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(config, |a| {
        a.jmp(HANDLER + 6);
        while a.here() < HANDLER {
            a.jmp(HANDLER);
        }
        a.lds(22, timer8::TCNT0).subi(20, 0xFF).reti().nop().nop();
        setup(a);
        a.ldi(16, smcr).sts(system::SMCR, 16);
        a.sei().sleep().ldi(21, 1).halt();
    })
}

/// Have the program set up INT0, on PD2 of the ATmega328P, with ISC01:0 =
/// `sense`: 0 for the low level, 2 for the falling edge.
fn int0(a: &mut Asm, sense: u8) {
    a.ldi(16, sense).sts(exint::EICRA, 16).ldi(16, 1).sts(exint::EIMSK, 16);
}

/// A driver on `pin`, high.
fn held_high(mcu: &mut Standalone, pin: &str) -> DriverId {
    let net = mcu.pad(pin).unwrap();
    let mut part = mcu.sim.build_component("SW1", None).on(mcu.rails);
    let driver = part.add_driver(net, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::High);
    driver
}

/// The cycles from pulling INT0 low, `asleep` cycles into the run, to the
/// chip being in the handler, and the chip then. `setup` comes first.
fn wake_by_int0(
    config: Board,
    smcr: u8,
    asleep: u64,
    setup: impl FnOnce(&mut Asm),
) -> (u64, Standalone) {
    let mut mcu = sleeper(config, smcr, |a| {
        int0(a, 0);
        setup(a);
    });
    let pin = held_high(&mut mcu, "PD2");
    mcu.start().unwrap();
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(asleep)), Ok(Stop::Deadline));
    assert!(mcu.cpu.sleeping);
    mcu.drive(pin, Drive::Low);
    let entered = step_to(&mut mcu, HANDLER);
    (entered - asleep, mcu)
}

/// The start-up time that the chip of `config` takes to wake with `smcr`,
/// which is what it takes longer than from idle mode, in cycles.
fn start_up_cycles(config: &Board, smcr: u8) -> u64 {
    let latency = |smcr| wake_by_int0(config.clone(), smcr, 1000, |_| {}).0;
    latency(smcr) - latency(IDLE)
}

/// Power-down and power-save mode stop the oscillator (DS40002211A table
/// 11-1), so a crystal has to oscillate again before the start-up time counts
/// its cycles. An ATmega2560 on an Elegoo Mega 2560 board
/// (`tests/firmware/sleep.c`) wakes later by that. The standby modes keep the
/// oscillator running.
#[test]
fn a_crystals_start_up_adds_to_the_wake_up_from_power_down_and_power_save() {
    let plain = crystal(16_000_000);
    let mut slow = plain.clone();
    let start_up = Some(Time::from_us(2));
    slow.crystal = Some(Crystal { start_up, ..slow.crystal.expect("a crystal") });
    for mode in Mode::ALL {
        let more = start_up_cycles(&slow, smcr(mode)) - start_up_cycles(&plain, smcr(mode));
        let stopped = matches!(mode, Mode::PowerDown | Mode::PowerSave);
        assert_eq!(more, if stopped { 32 } else { 0 }, "{mode:?}");
    }
}

/// From power-down and power-save mode the chip wakes after the start-up
/// time that CKSEL and SUT select: DS40002061B table 9-6 for the full
/// swing crystal oscillator, 9-4 for the low power one, 9-10 for the
/// low-frequency one, 9-12 for the calibrated RC oscillator and 9-16 for an
/// external clock.
#[test]
fn power_down_and_power_save_mode_end_after_the_start_up_time() {
    let mhz_16 = crystal(16_000_000);
    let external = mhz_16.clone().external_clock(16_000_000).fuse("CKSEL", 0b0000);
    let watch = mhz_16.clone().crystal(32_768);
    let cases = [
        (mhz_16.clone().fuse("CKSEL", 0b0110).fuse("SUT", 0b00), 258),
        (mhz_16.clone().fuse("CKSEL", 0b0110).fuse("SUT", 0b01), 258),
        (mhz_16.clone().fuse("CKSEL", 0b0110).fuse("SUT", 0b10), 1024),
        (mhz_16.clone().fuse("CKSEL", 0b0110).fuse("SUT", 0b11), 1024),
        (mhz_16.clone().fuse("CKSEL", 0b0111).fuse("SUT", 0b00), 1024),
        (mhz_16.clone().fuse("CKSEL", 0b0111).fuse("SUT", 0b01), 16 * 1024),
        (mhz_16.clone().fuse("CKSEL", 0b0111).fuse("SUT", 0b11), 16 * 1024),
        (mhz_16.clone().fuse("CKSEL", 0b1110).fuse("SUT", 0b01), 258),
        (mhz_16.clone().fuse("CKSEL", 0b1111).fuse("SUT", 0b11), 16 * 1024),
        (watch.clone().fuse("CKSEL", 0b0100).fuse("SUT", 0b00), 1024),
        (watch.fuse("CKSEL", 0b0101).fuse("SUT", 0b00), 32 * 1024),
        (mhz_16.fuse("CKSEL", 0b0010), 6),
        (external, 6),
    ];
    for (config, cycles) in cases {
        let fuses = (config.config.fuse_value("CKSEL"), config.config.fuse_value("SUT"));
        for mode in [Mode::PowerDown, Mode::PowerSave] {
            assert_eq!(start_up_cycles(&config, smcr(mode)), cycles, "{mode:?}, {fuses:?}");
        }
    }
}

/// The start-up time counts the clock source, CK, not the divided clock:
/// as the ATmega328P is shipped, its six cycles at 8 MHz are less than one
/// at 1 MHz.
#[test]
fn the_start_up_time_counts_the_undivided_clock() {
    let shipped = Board::new(crate::atmega328p::device()).skip_start_up();
    assert_eq!(start_up_cycles(&shipped, smcr(Mode::PowerDown)), 1);
}

/// DS40002061B sections 10.7 and 10.8: from the standby modes, "the device
/// wakes up in six clock cycles". ADC noise reduction mode stops no clock
/// source, so that there is no start-up time.
#[test]
fn the_standby_modes_end_in_six_cycles_and_adc_noise_reduction_mode_at_once() {
    let config = crystal(16_000_000);
    for mode in [Mode::Standby, Mode::ExtendedStandby] {
        assert_eq!(start_up_cycles(&config, smcr(mode)), 6, "{mode:?}");
    }
    assert_eq!(start_up_cycles(&config, smcr(Mode::AdcNoiseReduction)), 0);
}

/// Section 10.1: awake, the MCU "executes the interrupt routine, and
/// resumes execution from the instruction following SLEEP".
#[test]
fn the_cpu_goes_on_after_sleep_once_the_handler_returns() {
    for mode in Mode::ALL {
        let mut mcu = sleeper(crystal(16_000_000), smcr(mode), |a| int0(a, 2));
        let pin = held_high(&mut mcu, "PD2");
        assert_eq!(mcu.run(1000), Ok(Stop::Halted), "nothing is left to happen");
        assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0, 0), "{mode:?}");
        mcu.drive(pin, Drive::Low);
        assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
        assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (1, 1), "{mode:?}");
        assert!(!mcu.cpu.sleeping);
    }
}

/// Section 10.5: "If the level disappears before the end of the Start-up
/// Time, the MCU will still wake up, but no interrupt will be generated."
#[test]
fn a_level_that_goes_away_in_the_start_up_time_wakes_the_chip_without_an_interrupt() {
    let mut mcu = sleeper(crystal(16_000_000), smcr(Mode::PowerDown), |a| int0(a, 0));
    let pin = held_high(&mut mcu, "PD2");
    mcu.start().unwrap();
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(1000)), Ok(Stop::Deadline));
    mcu.drive(pin, Drive::Low);
    mcu.schedule_drive(pin, Drive::High, mcu.time_of_cycle(2000));
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0, 1));
    assert!(mcu.cycles() > 1000 + 16 * 1024, "awake after the start-up time");
}

/// Asleep with interrupts off, nothing can wake the CPU, as in idle mode.
/// A request that is there as it goes to sleep wakes it at once.
#[test]
fn a_request_wakes_the_chip_only_with_interrupts_enabled() {
    let program = |enable: bool| {
        build_for(crystal(16_000_000), move |a| {
            a.jmp(HANDLER + 6);
            while a.here() < HANDLER {
                a.jmp(HANDLER);
            }
            // The handler turns INT0 off, whose level stays.
            a.ldi(16, 0).sts(exint::EIMSK, 16).reti().nop().nop();
            int0(a, 0);
            a.ldi(16, smcr(Mode::PowerDown)).sts(system::SMCR, 16);
            if enable {
                a.sei();
            }
            a.sleep().ldi(21, 1).halt();
        })
    };
    for (enable, woken) in [(false, 0), (true, 1)] {
        let mut mcu = program(enable);
        let pin = held_high(&mut mcu, "PD2");
        mcu.drive(pin, Drive::Low);
        assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
        assert_eq!((mcu.cpu.r[21], mcu.cpu.sleeping), (woken, !enable));
    }
}

/// Table 10-1: the modes stop clkI/O, and with it Timer/Counter0, which
/// holds its count however long the chip sleeps. In idle mode it counts on.
#[test]
fn a_timer_holds_its_count_while_clkio_is_stopped() {
    let count = |smcr, asleep| {
        let start = |a: &mut Asm| {
            a.ldi(16, 1).sts(timer8::TCCR0B, 16);
        };
        let (_, mut mcu) = wake_by_int0(crystal(16_000_000), smcr, asleep, start);
        step_to(&mut mcu, HANDLER + 2);
        mcu.cpu.r[22]
    };
    for mode in Mode::ALL {
        let held = count(smcr(mode), 1000);
        assert_eq!(count(smcr(mode), 1100), held, "{mode:?}");
        // The count starts with the STS of TCCR0B. LDI, STS, SEI and SLEEP
        // take 5 cycles after it. Once awake, waking takes 5, of which clkI/O
        // misses the first 2 (`mega::CLOCKS_LATER`), the response 3 besides
        // the one before the CPU sees the request, the JMP in the vector 3,
        // and LDS reads in its second cycle.
        assert_eq!(held, 5 + 3 + 3 + 3 + 1, "{mode:?}");
    }
    assert_eq!(count(IDLE, 1100), count(IDLE, 1000).wrapping_add(100));
}

/// A frame that the USART is sending stops where it is, and goes on as the
/// chip wakes.
#[test]
fn a_usart_goes_on_with_its_frame_after_the_sleep() {
    // The handler turns INT0 off, and the program then waits for TXC0.
    let sent_after = |asleep: u64| {
        let mut mcu = build_for(crystal(16_000_000), |a| {
            a.jmp(HANDLER + 6);
            while a.here() < HANDLER {
                a.jmp(HANDLER);
            }
            a.ldi(16, 0).sts(exint::EIMSK, 16).reti().nop().nop();
            // TXEN0, and UBRR0 = 0: 16 cycles a bit. The byte 0 has a low
            // for nine bits.
            a.ldi(16, 1 << 3).sts(usart::UCSR0B, 16).ldi(16, 0).sts(usart::UDR0, 16);
            int0(a, 0);
            a.ldi(16, smcr(Mode::PowerDown)).sts(system::SMCR, 16);
            a.sei().sleep().halt();
        });
        let pin = held_high(&mut mcu, "PD2");
        let txd = mcu.pad("PD1").unwrap();
        mcu.start().unwrap();
        assert_eq!(mcu.advance_to(mcu.time_of_cycle(asleep)), Ok(Stop::Deadline));
        assert_eq!(mcu.read(u32::from(usart::UCSR0A), Size::Byte), Ok(0x20), "TXC0 is clear");
        assert_eq!(mcu.nets().level(txd), Level::Low, "TXD holds");
        mcu.drive(pin, Drive::Low);
        assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
        assert_eq!(mcu.read(u32::from(usart::UCSR0A), Size::Byte), Ok(0x60), "TXC0 is set");
        let history = mcu.nets().history(txd);
        let rose = history.last().unwrap().0;
        rose - mcu.time_of_cycle(asleep)
    };
    // The start-up time, waking, the handler and what is left of the frame.
    let after = sent_after(1000);
    assert_eq!(sent_after(5000), after);
    assert!(after > Time::from_ns(16 * 1024 * 1000 / 16), "after the start-up time");
}

/// An edge on INT0 wakes the ATmega328P, as "low level interrupts and the
/// edge interrupt on INT2:0 are detected asynchronously" (DS40002061B
/// chapter 13). It does not wake the ATmega168P, for which note 3 of
/// DS40002065A table 10-1 has "for INT1 and INT0, only level interrupt",
/// nor does one on the ATmega2560's INT4, by note 3 of DS40002211A table
/// 11-1. On its INT0 it does.
#[test]
fn an_edge_wakes_the_chip_only_where_it_is_detected_asynchronously() {
    let mhz_16 = |device| crystal_for(device, 16_000_000);
    let cases = [
        (crystal(16_000_000), "PD2", exint::EICRA, 0, true),
        (mhz_16(atmega168p::device()), "PD2", exint::EICRA, 0, false),
        (mhz_16(atmega2560::device()).unprogram("JTAGEN"), "PD0", exint::EICRA, 0, true),
        (mhz_16(atmega2560::device()).unprogram("JTAGEN"), "PE4", exint::EICRB, 4, false),
    ];
    for (config, pin, eicr, n, wakes) in cases {
        for (sense, wakes) in [(0, true), (1, wakes), (2, wakes)] {
            for mode in Mode::ALL {
                let mut mcu = sleeper(config.clone(), smcr(mode), |a| {
                    // The pin rose from its level at power-on, which set INTFn.
                    a.ldi(16, sense).sts(eicr, 16).ldi(16, 1 << n);
                    a.sts(exint::EIFR, 16).sts(exint::EIMSK, 16);
                });
                let driver = held_high(&mut mcu, pin);
                mcu.start().unwrap();
                assert_eq!(mcu.advance_to(mcu.time_of_cycle(1000)), Ok(Stop::Deadline));
                mcu.drive(driver, Drive::Low);
                assert!(mcu.run(40_000).is_ok());
                assert_eq!(mcu.cpu.sleeping, !wakes, "{pin}, ISC{n} = {sense}, {mode:?}");
            }
        }
    }
}

/// An INT0 of the ATmega168P whose pin changed while clkI/O was stopped has
/// its edge once clkI/O runs again, for another reason: here PCINT0.
#[test]
fn an_edge_that_needs_clkio_is_seen_as_the_chip_wakes() {
    let config = crystal_for(atmega168p::device(), 16_000_000);
    let mut mcu = sleeper(config, smcr(Mode::PowerDown), |a| {
        int0(a, 2);
        a.ldi(16, 1).sts(exint::PCMSK0, 16).sts(exint::PCICR, 16);
    });
    let (int0, pb0) = (held_high(&mut mcu, "PD2"), held_high(&mut mcu, "PB0"));
    mcu.start().unwrap();
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(1000)), Ok(Stop::Deadline));
    mcu.drive(int0, Drive::Low);
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(2000)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(u32::from(exint::EIFR), Size::Byte), Ok(0));
    mcu.drive(pb0, Drive::Low);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (2, 1), "PCINT0's interrupt, then INT0's");
}

/// EIFR and PCIFR as the chip of `config` reads them after a sleep in
/// `mode` that PCINT0 ends. `setup` comes first, with every pin of `high`
/// high, and the flags are clear as the chip goes to sleep.
fn flags_after_sleep(
    config: Board,
    mode: Mode,
    high: &[&str],
    setup: impl FnOnce(&mut Asm),
) -> (u8, u8) {
    let mut mcu = sleeper(config, smcr(mode), |a| {
        a.ldi(16, 1).sts(exint::PCMSK0, 16).sts(exint::PCICR, 16);
        setup(a);
        a.nop().nop().nop().ldi(16, 0xFF).sts(exint::EIFR, 16).sts(exint::PCIFR, 16);
    });
    for pin in high {
        held_high(&mut mcu, pin);
    }
    let pb0 = held_high(&mut mcu, "PB0");
    mcu.start().unwrap();
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(1000)), Ok(Stop::Deadline));
    assert!(mcu.cpu.sleeping);
    mcu.drive(pb0, Drive::Low);
    assert!(mcu.run(100_000).is_ok());
    assert_eq!(mcu.cpu.r[21], 1);
    let mut read = |addr| mcu.read(u32::from(addr), Size::Byte).unwrap() as u8;
    (read(exint::EIFR), read(exint::PCIFR))
}

/// DS40002061B section 14.2.5: "If a logic high level is present on an
/// asynchronous external interrupt pin configured as Interrupt on Rising
/// Edge, Falling Edge, or Any Logic Change on Pin while the external
/// interrupt is not enabled, the corresponding External Interrupt Flag will
/// be set when resuming", as the pin is clamped to ground. ADC noise
/// reduction mode does not clamp it.
#[test]
fn a_high_pin_of_an_interrupt_that_is_not_enabled_sets_its_flag_as_the_chip_wakes() {
    for mode in Mode::ALL {
        for sense in 1..=3 {
            let config = crystal(16_000_000);
            let set_up = |a: &mut Asm| {
                a.ldi(16, sense).sts(exint::EICRA, 16);
            };
            let clamps = u8::from(mode != Mode::AdcNoiseReduction);
            let (high, _) = flags_after_sleep(config.clone(), mode, &["PD2"], set_up);
            assert_eq!(high, clamps, "{mode:?}, ISC0 = {sense}, high");
            let (low, _) = flags_after_sleep(config, mode, &[], set_up);
            assert_eq!(low, 0, "{mode:?}, ISC0 = {sense}, not high");
        }
    }
}

/// Section 14.2.5: the clamping "is overridden for port pins enabled as
/// external interrupt pins", by EIMSK (DS40002211A table 13-14, INT0
/// ENABLE) or by PCMSKx and PCICR together (DS40002061B table 14-11, PCINTn
/// • PCIEx), whichever interrupt of the pin that is.
#[test]
fn a_pin_enabled_for_an_interrupt_is_not_clamped_in_sleep() {
    let config = || crystal(16_000_000);
    // INT0 enabled: nothing happens to its flag, nor to that of PCINT18,
    // on the same pin, whose group is not enabled.
    let enabled = |a: &mut Asm| {
        a.ldi(16, 2).sts(exint::EICRA, 16).ldi(16, 1).sts(exint::EIMSK, 16);
        a.ldi(16, 1 << 2).sts(exint::PCMSK2, 16);
    };
    assert_eq!(flags_after_sleep(config(), Mode::PowerDown, &["PD2"], enabled), (0, 0));
    // INT0 not enabled, but PCINT18 is.
    let pcint = |a: &mut Asm| {
        a.ldi(16, 2).sts(exint::EICRA, 16);
        a.ldi(16, 1 << 2).sts(exint::PCMSK2, 16).ldi(16, 0b101).sts(exint::PCICR, 16);
    };
    assert_eq!(flags_after_sleep(config(), Mode::PowerDown, &["PD2"], pcint), (0, 0));
    // Neither: INT0's flag is set, and PCINT18's is not
    // (`a_clamped_pin_sets_no_pin_change_flag`).
    let neither = |a: &mut Asm| {
        a.ldi(16, 2).sts(exint::EICRA, 16).ldi(16, 1 << 2).sts(exint::PCMSK2, 16);
    };
    assert_eq!(flags_after_sleep(config(), Mode::PowerDown, &["PD2"], neither), (1, 0));
}

/// Section 14.2.5 has the clamping set the flag of an INTn, and says nothing
/// of PCIFx. An ATmega2560 on an Elegoo Mega 2560 board
/// (`tests/firmware/sleep.c`) sets no PCIF0 in any mode for a high pin in
/// PCMSK0 while PCICR does not enable its group.
#[test]
fn a_clamped_pin_sets_no_pin_change_flag() {
    let pcint18 = |a: &mut Asm| {
        a.ldi(16, 1 << 2).sts(exint::PCMSK2, 16);
    };
    for mode in Mode::ALL {
        let flags = flags_after_sleep(crystal(16_000_000), mode, &["PD2"], pcint18);
        assert_eq!(flags, (0, 0), "{mode:?}");
    }
}

/// The clamping makes no edge on a pin whose edges only clkI/O detects, as
/// it stops with it: the ATmega168P's INT0.
#[test]
fn clamping_a_pin_sets_no_flag_that_needs_clkio() {
    let config = crystal_for(atmega168p::device(), 16_000_000);
    let falling = |a: &mut Asm| {
        a.ldi(16, 2).sts(exint::EICRA, 16);
    };
    assert_eq!(flags_after_sleep(config, Mode::PowerDown, &["PD2"], falling), (0, 0));
}

/// A pin change wakes the chip from every mode, table 10-1.
#[test]
fn a_pin_change_wakes_the_chip() {
    for mode in Mode::ALL {
        let mut mcu = sleeper(crystal(16_000_000), smcr(mode), |a| {
            a.ldi(16, 1).sts(exint::PCMSK0, 16).sts(exint::PCICR, 16);
        });
        let pb0 = held_high(&mut mcu, "PB0");
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        mcu.drive(pb0, Drive::Low);
        assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
        assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (1, 1), "{mode:?}");
    }
}

/// Section 10.1: "If a reset occurs during sleep mode, the MCU wakes up and
/// executes from the Reset Vector." clkI/O runs again.
#[test]
fn a_reset_wakes_the_chip_and_starts_its_clocks() {
    let mut mcu = sleeper(crystal(16_000_000), smcr(Mode::PowerDown), |a| {
        a.ldi(16, 1).sts(timer8::TCCR0B, 16);
    });
    let reset = held_high(&mut mcu, "PC6");
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert!(mcu.cpu.sleeping);
    let time = mcu.time_of_cycle(2000);
    mcu.schedule_drive(reset, Drive::Low, time);
    mcu.schedule_drive(reset, Drive::High, time + Time::from_us(5));
    step_to(&mut mcu, HANDLER + 6);
    assert!(!mcu.cpu.sleeping);
    // LDI and STS start the timer, and it counts two cycles of NOP and LDI.
    for _ in 0..3 {
        mcu.step().unwrap();
    }
    let count = |mcu: &mut Standalone| mcu.read(u32::from(timer8::TCNT0), Size::Byte).unwrap();
    let before = count(&mut mcu);
    mcu.step().unwrap();
    assert!(count(&mut mcu) > before);
}

/// DS40002061B section 29.3 has 4 MHz as the most at 1.8 V. Once a mode
/// has stopped the clock, a supply that sags is no finding, until the chip
/// wakes. ADC noise reduction mode leaves the main clock running.
#[test]
fn a_low_supply_is_no_finding_while_the_clock_is_stopped() {
    for mode in Mode::ALL {
        let mut mcu = sleeper(crystal(16_000_000), smcr(mode), |a| int0(a, 0));
        mcu.sim.allow(FindingKind::SpeedGrade);
        let pin = held_high(&mut mcu, "PD2");
        mcu.start().unwrap();
        assert_eq!(mcu.advance_to(mcu.time_of_cycle(1000)), Ok(Stop::Deadline));
        let found = |mcu: &Standalone| {
            mcu.sim.findings().iter().any(|finding| finding.kind == FindingKind::SpeedGrade)
        };
        mcu.set_volts(2.0);
        assert_eq!(mcu.advance_to(mcu.time_of_cycle(2000)), Ok(Stop::Deadline));
        assert_eq!(found(&mcu), !mode.stops_main_clock(), "{mode:?}, asleep");
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, HANDLER);
        assert!(found(&mcu), "{mode:?}, awake");
    }
}

/// What the chip of `config`, named `chip`, faults with as it goes to sleep
/// with `smcr` after `setup`.
fn assert_faults(
    (chip, config): (&str, Board),
    smcr: u8,
    fault: ComponentFault,
    setup: impl FnOnce(&mut Asm),
) {
    let mut mcu = sleeper(config, smcr, setup);
    assert_eq!(mcu.run(200_000), Err(in_u1(chip, fault)));
}

fn unmodelled(peripheral: &str, what: &'static str) -> ComponentFault {
    in_peripheral(peripheral, PeripheralFault::Unmodelled { what })
}

fn undefined(peripheral: &str, what: &'static str) -> ComponentFault {
    in_peripheral(peripheral, PeripheralFault::Undefined { what })
}

fn mega328() -> (&'static str, Board) {
    ("ATmega328P", crystal(16_000_000))
}

/// An ATmega32U4 on a 16 MHz crystal.
fn mega32u4() -> (&'static str, Board) {
    let config = Board::new(atmega32u4::device()).crystal(16_000_000).fuse("CKSEL", 0b1111);
    let config = config.fuse("SUT", 0b01).unprogram("CKDIV8").unprogram("JTAGEN");
    ("ATmega32U4", config.unprogram("HWBE").skip_start_up())
}

/// DS40002061B table 10-2 has SM2:0 = 100 and 101 reserved, and Atmel-7799E
/// table 9-2 also 001, as the ATmega16U2 has no ADC.
#[test]
fn a_reserved_sleep_mode_is_undefined() {
    let reserved = || undefined("SYSTEM", "SLEEP with a reserved sleep mode (SMCR SM2:0)");
    for sm in [0b100, 0b101] {
        assert_faults(mega328(), sm << 1 | SE, reserved(), |_| {});
    }
    let config = Board::new(atmega16u2::device()).crystal(8_000_000).skip_start_up();
    let mega16u2 = ("ATmega16U2", config);
    assert_faults(mega16u2, smcr(Mode::AdcNoiseReduction), reserved(), |_| {});
}

/// Section 10.7 gives the standby modes for when "an external
/// crystal/resonator clock option is selected".
#[test]
fn a_standby_mode_without_a_crystal_is_undefined() {
    let what = "a standby mode without a crystal or resonator as the clock source";
    let rc = || ("ATmega328P", Board::new(crate::atmega328p::device()).skip_start_up());
    for mode in [Mode::Standby, Mode::ExtendedStandby] {
        assert_faults(rc(), smcr(mode), undefined("SYSTEM", what), |_| {});
    }
}

/// Have the program raise the flags of Timer/Counter0's two compare matches
/// and its overflow, with their interrupts enabled, and stop it.
fn timer0_pending(a: &mut Asm) {
    // The flags rise as the count comes round to 0.
    a.ldi(16, 1).sts(timer8::TCCR0B, 16).ldi(16, 0b111).sts(timer8::TIMSK0, 16);
    for _ in 0..300 {
        a.nop();
    }
    a.ldi(16, 0).sts(timer8::TCCR0B, 16);
}

/// Table 10-1 does not have Timer/Counter0 wake the chip from ADC noise
/// reduction mode, and the datasheet does not say what its flag does if it is
/// set already. An Elegoo Mega 2560 (`tests/firmware/sleep.c`) takes the
/// interrupt at once: the three handlers run and the chip goes on after SLEEP.
#[test]
fn adc_noise_reduction_mode_takes_a_pending_interrupt_at_once() {
    let mut mcu = sleeper(mega328().1, smcr(Mode::AdcNoiseReduction), timer0_pending);
    assert_eq!(mcu.run(2_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (3, 1));
}

/// The modes that stop clkI/O do not wake for a pending interrupt that table
/// 10-1 does not have wake the chip. An Elegoo Mega 2560
/// (`tests/firmware/sleep.c`) sleeps on until one that does, and then takes
/// that one first and the pending ones after it, as their priorities have
/// it.
#[test]
fn a_pending_interrupt_that_does_not_wake_the_chip_waits_for_one_that_does() {
    for mode in Mode::ALL.into_iter().filter(|&mode| mode != Mode::AdcNoiseReduction) {
        let mut mcu = sleeper(mega328().1, smcr(mode), |a| {
            int0(a, 2);
            timer0_pending(a);
        });
        let pin = held_high(&mut mcu, "PD2");
        // Asleep with nothing to come, the run stops.
        assert_eq!(mcu.run(100_000), Ok(Stop::Halted), "{mode:?}");
        assert_eq!((mcu.cpu.r[20], mcu.cpu.sleeping), (0, true), "{mode:?}");
        mcu.drive(pin, Drive::Low);
        assert_eq!(mcu.run(100_000), Ok(Stop::Halted), "{mode:?}");
        assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (4, 1), "{mode:?}");
    }
}

/// DS40002061B section 10.6: Timer/Counter2 "will keep running during
/// sleep" in power-save mode. In the others it stops, as it "will only keep
/// running in asynchronous mode" in ADC noise reduction mode (section
/// 10.4).
#[test]
fn timer2_running_through_power_save_mode_is_unmodelled() {
    // TCCR2B, DS40002061B section 18.11.2.
    let start = |a: &mut Asm| {
        a.ldi(16, 1).sts(0xB1, 16);
    };
    let what = "Timer/Counter2 running synchronously in power-save or extended standby mode";
    for mode in Mode::ALL {
        if mode.runs_timer2() {
            assert_faults(mega328(), smcr(mode), unmodelled("TC2", what), start);
        } else {
            let mut mcu = sleeper(crystal(16_000_000), smcr(mode), start);
            assert_eq!(mcu.run(1000), Ok(Stop::Halted), "{mode:?}");
        }
    }
}

/// The chip of `config` counting the rising edges of T0, which starts at
/// `level`, asleep in `mode` from before cycle 1000. A low level of `int0`
/// wakes it, and its handler reads TCNT0 into r22. The drivers are those of T0
/// and of INT0.
fn counting_t0(
    config: Board,
    [t0, int0]: [&str; 2],
    mode: Mode,
    level: Drive,
) -> (Standalone, [DriverId; 2]) {
    let mut mcu = sleeper(config, smcr(mode), |a| {
        a.ldi(16, 0b111).sts(timer8::TCCR0B, 16).ldi(16, 0).sts(exint::EICRA, 16);
        a.ldi(16, 1).sts(exint::EIMSK, 16);
        (0..8).for_each(|_| _ = a.nop());
    });
    let drivers = [held_high(&mut mcu, t0), held_high(&mut mcu, int0)];
    mcu.drive(drivers[0], level);
    mcu.start().unwrap();
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(1000)), Ok(Stop::Deadline));
    assert!(mcu.cpu.sleeping);
    (mcu, drivers)
}

/// Wake `mcu` with `int0`, and return TCNT0 well after, once the edge detector
/// has seen Tn.
fn tcnt0_after_the_wake(mcu: &mut Standalone, int0: DriverId) -> u32 {
    mcu.drive(int0, Drive::Low);
    step_to(mcu, HANDLER);
    mcu.drive(int0, Drive::High);
    mcu.run(100).unwrap();
    mcu.read(timer8::TCNT0.into(), Size::Byte).unwrap()
}

/// DS40002061B section 17.3: Tn "is sampled once every system clock cycle by
/// the pin synchronization logic", whose registers, and the edge detector's,
/// "are clocked at the positive edge of the internal system clock (clkI/O)". In
/// the modes that stop clkI/O (table 10-1) no edge counts, and the first sample
/// after the wake is compared with the last one before the sleep. DS40002211A
/// section 18.3, Atmel-7766J section 12.3 and Atmel-7799E section 14.4 say the
/// same.
#[test]
fn a_timer_sees_tn_again_as_the_chip_wakes() {
    let levels = [Drive::Low, Drive::High];
    for mode in Mode::ALL {
        for (before, after) in levels.into_iter().flat_map(|b| levels.map(|a| (b, a))) {
            let pins = ["PD4", "PD2"];
            let (mut mcu, [t0, int0]) = counting_t0(crystal(16_000_000), pins, mode, before);
            mcu.drive(t0, after);
            assert_eq!(mcu.advance_to(mcu.time_of_cycle(2000)), Ok(Stop::Deadline));
            let rose = (before, after) == (Drive::Low, Drive::High);
            let count = tcnt0_after_the_wake(&mut mcu, int0);
            assert_eq!(count, u32::from(rose), "{mode:?}, {before:?} to {after:?}");
            assert_eq!(mcu.sim.findings(), [], "{mode:?}, {before:?} to {after:?}");
        }
    }
}

/// A pulse on Tn that comes and goes while clkI/O is stopped is shorter than
/// the "one system clock cycle" that section 17.3 asks for, and is not counted.
/// However many come in a sleep, they are one finding. The next edge counts.
#[test]
fn pulses_on_tn_while_clkio_is_stopped_are_lost_and_a_finding() {
    let (mut mcu, [t0, int0]) =
        counting_t0(crystal(16_000_000), ["PD4", "PD2"], Mode::PowerDown, Drive::Low);
    mcu.sim.allow(FindingKind::PulseDuration);
    let net = mcu.pad("PD4").unwrap();
    let from = mcu.time_of_cycle(1000);
    for pulse in 1..=3 {
        for (us, level) in [(0, Drive::High), (5, Drive::Low)] {
            let time = from + Time::from_us(pulse * 10 + us);
            assert_eq!(mcu.advance_to(time), Ok(Stop::Deadline));
            mcu.drive(t0, level);
        }
    }
    assert_eq!(tcnt0_after_the_wake(&mut mcu, int0), 0);
    let found: Vec<_> = mcu.sim.findings().iter().map(|f| (f.kind, f.net, f.time)).collect();
    let lost = from + Time::from_us(15);
    assert_eq!(found, [(FindingKind::PulseDuration, Some(net), lost)]);
    mcu.drive(t0, Drive::High);
    mcu.run(100).unwrap();
    assert_eq!(mcu.read(timer8::TCNT0.into(), Size::Byte), Ok(1));
    assert_eq!(mcu.sim.findings().len(), 1);
}

/// A clock on T1 counts again after the wake, as if each of its edges were
/// driven on its own, and the edges lost in the sleep are one finding.
#[test]
fn a_clock_on_tn_counts_on_after_the_wake() {
    let counted = |whole: bool| {
        let mut mcu = sleeper(crystal(16_000_000), smcr(Mode::PowerDown), |a| {
            a.ldi(16, 0b111).sts(timer16::TCCR1B, 16);
            int0(a, 0);
        });
        mcu.sim.allow(FindingKind::PulseDuration);
        let (t1, int0) = (held_high(&mut mcu, "PD5"), held_high(&mut mcu, "PD2"));
        mcu.start().unwrap();
        // 500 kHz, with a rise at 1 us, once the chip sleeps.
        let rise = Time::from_us(1);
        if whole {
            let clock = Square::new(Frequency::from_khz(500), rise);
            mcu.schedule_drive(t1, Drive::Clock(clock), Time::from_ps(1));
        } else {
            mcu.schedule_drive(t1, Drive::Low, Time::from_ps(1));
            for edge in 0..3000 {
                let level = if edge % 2 == 0 { Drive::High } else { Drive::Low };
                mcu.schedule_drive(t1, level, rise + Time::from_us(edge));
            }
        }
        mcu.schedule_drive(int0, Drive::Low, Time::from_us(500));
        mcu.schedule_drive(int0, Drive::High, Time::from_us(1524) + Time::from_ns(700));
        let mut counts = Vec::new();
        for us in [1600, 1700, 2500] {
            mcu.advance_to(Time::from_us(us)).unwrap();
            // Reading TCNT1L latches TCNT1H.
            let count = [timer16::TCNT1L, timer16::TCNT1H]
                .map(|addr| mcu.read(addr.into(), Size::Byte).unwrap());
            counts.push(count[1] << 8 | count[0]);
        }
        let findings: Vec<_> = mcu.sim.findings().iter().map(|f| (f.kind, f.time)).collect();
        (counts, findings)
    };
    let (counts, findings) = counted(true);
    assert_eq!((counts.clone(), findings.clone()), counted(false));
    assert_eq!([counts[1] - counts[0], counts[2] - counts[1]], [50, 400]);
    assert!(counts[0] < 50, "{counts:?}");
    assert_eq!(findings.len(), 1, "{findings:?}");
}

/// The SPI as a slave, with SS high.
#[test]
fn the_spi_as_a_slave_in_a_sleep_mode_that_stops_clkio_is_unmodelled() {
    let what = "a sleep mode that stops clkI/O with the SPI a slave (SPCR SPE, MSTR)";
    for (spcr, faults) in [(1 << 6, true), (1 << 6 | 1 << 4, false)] {
        let mut mcu = sleeper(crystal(16_000_000), smcr(Mode::PowerDown), |a| {
            a.ldi(16, spcr).sts(spi::SPCR, 16);
        });
        for pin in ["PB2", "PB3", "PB5"] {
            held_high(&mut mcu, pin);
        }
        let fault = in_u1("ATmega328P", unmodelled("SPI", what));
        assert_eq!(mcu.run(1000), if faults { Err(fault) } else { Ok(Stop::Halted) });
    }
}

/// Idle mode stops clkCPU and clkFLASH alone (table 10-1), so what runs on
/// clkI/O or the PLL goes on: a timer counting Tn, the SPI as a slave and
/// Timer/Counter4 on the PLL's clock are no fault.
#[test]
fn idle_mode_leaves_what_runs_on_clkio_running() {
    let mut mcu = sleeper(crystal(16_000_000), IDLE, |a| {
        a.ldi(16, 0b111).sts(timer8::TCCR0B, 16);
        a.ldi(16, 1 << 6).sts(spi::SPCR, 16);
    });
    for pin in ["PD4", "PB2", "PB3", "PB5"] {
        held_high(&mut mcu, pin);
    }
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert!(mcu.cpu.sleeping);
    let (_, config) = mega32u4();
    let mut mcu = sleeper(config, IDLE, |a| {
        a.ldi(16, 0b0001_0100).sts(pll::PLLFRQ, 16);
        a.ldi(16, 1 << 4 | 1 << 1).sts(pll::PLLCSR, 16);
        let poll = a.here();
        a.lds(17, pll::PLLCSR).word(0xFF10).rjmp(poll);
        a.ldi(16, 1).sts(timer10::TCCR4B, 16);
    });
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert!(mcu.cpu.sleeping);
}

/// An edge of the ATmega168P's INT0, which clkI/O detects, wakes the chip
/// from idle mode, which leaves clkI/O running (DS40002065A table 10-1).
#[test]
fn an_edge_that_needs_clkio_wakes_the_chip_from_idle_mode() {
    let config = crystal_for(atmega168p::device(), 16_000_000);
    let mut mcu = sleeper(config, IDLE, |a| int0(a, 2));
    let pin = held_high(&mut mcu, "PD2");
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    mcu.drive(pin, Drive::Low);
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (1, 1));
}

/// PLLCSR's PINDIV and PLLE, for the PLL on a 16 MHz crystal.
const PLL_ON: u8 = 1 << 4 | 1 << 1;

/// What of the ATmega32U4's clocks the datasheet leaves open in the modes that
/// stop the main clock: whether the PLL runs in standby mode, from an
/// oscillator that does, or in power-down mode from the RC oscillator, which it
/// keeps running (Atmel-7766J section 6.11.5).
#[test]
fn what_still_needs_the_main_clock_of_the_atmega32u4_as_it_stops_is_unmodelled() {
    let what = "a standby mode with the PLL enabled (PLLCSR PLLE)";
    for mode in [Mode::Standby, Mode::ExtendedStandby] {
        assert_faults(mega32u4(), smcr(mode), unmodelled("SYSTEM", what), |a| {
            a.ldi(16, PLL_ON).sts(pll::PLLCSR, 16);
        });
    }
    let down = smcr(Mode::PowerDown);
    let what = "a sleep mode that stops the main clock with the PLL on the RC oscillator, which \
                it keeps running (PLLCSR PLLE, PLLFRQ PINMUX)";
    assert_faults(mega32u4(), down, unmodelled("SYSTEM", what), |a| {
        a.ldi(16, 1 << 7 | 0b0100).sts(pll::PLLFRQ, 16);
        a.ldi(16, 1 << 1).sts(pll::PLLCSR, 16);
    });
}

/// Atmel-7766J section 6.11.5: "The PLL must be disabled before entering Power
/// down mode". One that is not is a finding, and as the mode stops the crystal
/// (table 7-1), the PLL has to lock again after the wake: PLOCK is clear until
/// 1 ms later. Timer/Counter4, stopped, takes the PLL's clock up again.
#[test]
fn a_pll_left_on_in_power_down_mode_is_a_finding_and_locks_again() {
    for mode in [Mode::PowerDown, Mode::PowerSave] {
        let (_, config) = mega32u4();
        let mut mcu = sleeper(config, smcr(mode), |a| {
            a.ldi(16, 0b0001_0100).sts(pll::PLLFRQ, 16).ldi(16, PLL_ON).sts(pll::PLLCSR, 16);
            int0(a, 0);
        });
        mcu.sim.allow(FindingKind::ClockStopped);
        let pin = held_high(&mut mcu, "PD0");
        assert_eq!(mcu.advance_to(Time::from_ms(5)), Ok(Stop::Deadline));
        assert!(mcu.cpu.sleeping);
        let found: Vec<_> = mcu.sim.findings().iter().map(|found| (found.kind, found.by)).collect();
        assert_eq!(found, [(FindingKind::ClockStopped, "an enabled PLL")], "{mode:?}");
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, HANDLER);
        mcu.drive(pin, Drive::High);
        let woken = mcu.now();
        let pllcsr = |mcu: &mut Standalone, us| {
            assert_eq!(mcu.advance_to(woken + Time::from_us(us)), Ok(Stop::Deadline));
            mcu.read(pll::PLLCSR.into(), Size::Byte)
        };
        assert_eq!(pllcsr(&mut mcu, 990), Ok(PLL_ON.into()), "{mode:?}");
        assert_eq!(pllcsr(&mut mcu, 1_000), Ok(u32::from(PLL_ON | 1)), "{mode:?}");
        mcu.write(timer10::TCCR4B.into(), Size::Byte, 1).unwrap();
        assert_eq!(mcu.advance_to(woken + Time::from_us(1_010)), Ok(Stop::Deadline));
        assert_ne!(mcu.read(timer10::TCNT4.into(), Size::Byte), Ok(0), "{mode:?}");
    }
}

/// Timer/Counter4 on the PLL's clock is not on clkI/O.
#[test]
fn timer4_running_from_the_pll_in_a_sleep_mode_is_unmodelled() {
    let what = "a sleep mode with Timer/Counter4 running from the PLL (PLLFRQ PLLTM)";
    let fault = unmodelled("TC4", what);
    assert_faults(mega32u4(), smcr(Mode::AdcNoiseReduction), fault, |a| {
        // PLLTM = 01 and PDIV as after a reset, then PINDIV and PLLE.
        a.ldi(16, 0b0001_0100).sts(pll::PLLFRQ, 16);
        a.ldi(16, 1 << 4 | 1 << 1).sts(pll::PLLCSR, 16);
        let poll = a.here();
        a.lds(17, pll::PLLCSR).word(0xFF10).rjmp(poll);
        a.ldi(16, 1).sts(timer10::TCCR4B, 16);
    });
}

/// The chip of the clock switch starts up as the source selected at the
/// time does, not as the fuses' does: Atmel-7766J table 6-8, six cycles of
/// the RC oscillator, here 12 of the 16 MHz the crystal had.
#[test]
fn the_start_up_time_is_that_of_the_clock_source_selected() {
    let run = |smcr| {
        let (_, config) = mega32u4();
        let mut mcu = sleeper(config, smcr, |a| {
            // RCE beside EXTE and CLKS, a wait for RCON, then CLKS clear and
            // EXTE clear: section 6.7.
            a.ldi(16, 0b0001_1101).sts(clock_switch::CLKSEL0, 16);
            let poll = a.here();
            a.lds(17, clock_switch::CLKSTA).word(0xFF11).rjmp(poll);
            a.ldi(16, 0b0001_1100).sts(clock_switch::CLKSEL0, 16);
            a.ldi(16, 0b0001_1000).sts(clock_switch::CLKSEL0, 16);
            a.ldi(16, 0).sts(exint::EICRA, 16).ldi(16, 1).sts(exint::EIMSK, 16);
        });
        let pin = held_high(&mut mcu, "PD0");
        assert_eq!(mcu.advance_to(Time::from_ms(1)), Ok(Stop::Deadline));
        assert!(mcu.cpu.sleeping);
        assert_eq!(mcu.chip.clock().hz(), 8_000_000);
        mcu.drive(pin, Drive::Low);
        let before = mcu.cycles();
        step_to(&mut mcu, HANDLER) - before
    };
    assert_eq!(run(smcr(Mode::PowerDown)) - run(IDLE), 6);
}

/// Atmel-7766J sections 7.3 and 7.5: power-down mode "basically halts all
/// generated clocks", and standby mode all but the crystal's oscillator. So a
/// clock source that the clock switch does not select stops too, and CLKSTA
/// shows it once it has started again. Atmel-7799E sections 9.4 and 9.6 say the
/// same. The RC oscillator takes 6 CK, and the crystal 16K CK (tables 6-4 and
/// 6-8, 8-4 and 8-5).
#[test]
fn the_clock_source_not_selected_starts_again_after_the_wake() {
    let boards = || {
        let fused = |device| Board::new(device).crystal(16_000_000).fuse("CKSEL", 0b1111);
        let mega32u4 = fused(atmega32u4::device()).unprogram("JTAGEN");
        [mega32u4, fused(atmega16u2::device())].map(|config| {
            let config = config.fuse("SUT", 0b01).unprogram("CKDIV8").unprogram("HWBE");
            config.skip_start_up()
        })
    };
    // RCE, EXTE and EXSUT of 01, with CLKS clear.
    const BOTH: u8 = 0b0001_1100;
    const RCON: u32 = 1 << 1;
    const EXTON: u32 = 1 << 0;
    // The addresses of CLKSEL0 and CLKSTA are the chip's own.
    let registers = [(0xC5, 0xC7), (0xD0, 0xD2)];
    for (config, (clksel0, clksta)) in boards().into_iter().zip(registers) {
        let mut mcu = sleeper(config, smcr(Mode::PowerDown), |a| {
            a.ldi(16, BOTH | 1).sts(clksel0, 16);
            let poll = a.here();
            a.lds(17, clksta).word(0xFF11).rjmp(poll);
            a.ldi(16, BOTH).sts(clksel0, 16);
            a.ldi(16, 0).sts(exint::EICRA, 16).ldi(16, 1).sts(exint::EIMSK, 16);
        });
        let running = |mcu: &mut Standalone| mcu.read(clksta.into(), Size::Byte);
        let pin = held_high(&mut mcu, "PD0");
        let woken = Time::from_ms(1);
        assert_eq!(mcu.advance_to(woken), Ok(Stop::Deadline));
        assert!(mcu.cpu.sleeping, "{clksel0:#x}");
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, HANDLER);
        mcu.drive(pin, Drive::High);
        assert_eq!(running(&mut mcu), Ok(RCON), "{clksel0:#x}");
        // The crystal's 16K CK are 1024 us, from a few cycles after the pin
        // fell.
        assert_eq!(mcu.advance_to(woken + Time::from_us(1024)), Ok(Stop::Deadline));
        assert_eq!(running(&mut mcu), Ok(RCON), "{clksel0:#x}");
        assert_eq!(mcu.advance_to(woken + Time::from_us(1025)), Ok(Stop::Deadline));
        assert_eq!(running(&mut mcu), Ok(RCON | EXTON), "{clksel0:#x}");
    }
}
