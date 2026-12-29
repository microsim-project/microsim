//! The ATmega16U2's watchdog, Atmel-7799E sections 10.4 and 10.5.

use super::*;
use crate::atmega16u2;
use crate::testing::in_u1;

/// An ATmega16U2 at 16 MHz with [`program`], which starts at power-on.
fn atmega16u2(setup: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(config(), |a| program(a, setup))
}

fn config() -> Board {
    let board = Board::new(atmega16u2::device()).crystal(16_000_000).fuse("SUT", 0b01);
    board.unprogram("CKDIV8").unprogram("HWBE").skip_start_up()
}

/// Load `value` into WDTCKD by the timed sequence of section 10.4.2, and wait
/// until WDCE is clear.
fn divider_set(a: &mut Asm, value: u8) {
    a.ldi(16, WDCE | WDE).ldi(17, value).sts(WDTCSR, 16).sts(WDTCKD, 17).nop().nop().nop();
}

fn wdtckd(mcu: &mut Standalone) -> u8 {
    mcu.read(u32::from(WDTCKD), Size::Byte).unwrap() as u8
}

/// Run `mcu` up to just before `time` and just after: WDEWIF and WDIF then.
fn flags_around(mcu: &mut Standalone, time: Time) -> [(bool, bool); 2] {
    [time - MARGIN, time + MARGIN].map(|time| {
        run_to(mcu, time);
        (wdtckd(mcu) & WDEWIF != 0, wdtcsr(mcu) & WDIF != 0)
    })
}

const NONE: (bool, bool) = (false, false);
const WARNED: (bool, bool) = (true, false);
const BOTH: (bool, bool) = (true, true);

/// Table 10-3: the early warning comes after 2K cycles of the oscillator, 16
/// ms, to 1024K, 8 s, and the interrupt after twice as long.
#[test]
fn the_warning_and_the_interrupt_come_at_the_times_of_table_10_3() {
    for wdp in 0..=9 {
        let bits = if wdp & 8 != 0 { WDP3 } else { 0 } | wdp & 7;
        let mut mcu = atmega16u2(|a| {
            set(a, WDIE | bits);
            a.ldi(16, WDEWIE).sts(WDTCKD, 16);
        });
        let warning = MS_16 * (1 << wdp);
        assert_eq!(flags_around(&mut mcu, warning), [NONE, WARNED], "WDP = {wdp}");
        assert_eq!(flags_around(&mut mcu, warning * 2), [WARNED, BOTH], "WDP = {wdp}");
    }
}

/// Table 10-2 and tables 10-4 to 10-6: WCLKD1:0 divide the oscillator by 1, 3,
/// 5 and 7. The divider is loaded before the prescaler, by the steps of
/// section 10.4.2.
#[test]
fn the_divider_makes_the_time_outs_those_of_tables_10_4_to_10_6() {
    for (wclkd, ms) in [(0, 16), (1, 48), (2, 80), (3, 112)] {
        for wdp in [0, 2] {
            let mut mcu = atmega16u2(|a| {
                divider_set(a, WDEWIE | wclkd);
                set(a, WDIE | wdp);
            });
            let warning = Time::from_ms(ms << wdp);
            assert_eq!(flags_around(&mut mcu, warning), [NONE, WARNED], "{wclkd} {wdp}");
            assert_eq!(flags_around(&mut mcu, warning * 2), [WARNED, BOTH], "{wclkd} {wdp}");
            assert_eq!(wdtckd(&mut mcu), WDEWIF | WDEWIE | wclkd);
        }
    }
}

/// Table 10-2 has WCLKD2 divide by 9 to 15, but tables 10-7 to 10-10 give half
/// the time-outs that makes: 72 ms and not 144 ms for 2048 cycles of a ninth of
/// 128 kHz.
#[test]
fn the_dividers_above_7_are_not_modelled() {
    let what = "a watchdog clock divider above 7 (WDTCKD WCLKD2)";
    let fault = in_u1("ATmega16U2-AU", in_peripheral("WDT", PeripheralFault::Unmodelled { what }));
    for wclkd in 0..=3 {
        let mut mcu = atmega16u2(|a| divider_set(a, WCLKD2 | wclkd));
        assert_eq!(mcu.run(1_000), Err(fault.clone()));
    }
}

/// Section 10.4.2: WDE and WDCE are set, "and then four cycles are available
/// to load the new divider value". "After this operation WDE will still be
/// set." WDEWIE and WDEWIFCM need no sequence.
#[test]
fn the_divider_changes_only_within_four_cycles_of_wdce() {
    let loaded_after = |nops| {
        let mut mcu = atmega16u2(|a| {
            a.ldi(16, WDCE | WDE).ldi(17, WDEWIFCM | WDEWIE | 3).sts(WDTCSR, 16);
            for _ in 0..nops {
                a.nop();
            }
            a.sts(WDTCKD, 17);
        });
        run_to_spin(&mut mcu);
        assert_eq!(wdtcsr(&mut mcu) & WDE, WDE);
        wdtckd(&mut mcu)
    };
    assert_eq!([0, 1, 2].map(loaded_after), [WDEWIFCM | WDEWIE | 3; 3]);
    assert_eq!([3, 4].map(loaded_after), [WDEWIFCM | WDEWIE; 2]);
}

/// Section 10.5.3: bits 7 and 6 "are reserved and will always read as zero",
/// and the register is 0 after reset.
#[test]
fn wdtckd_is_0_after_reset_and_its_reserved_bits_read_as_zero() {
    let mut mcu = atmega16u2(|_| {});
    assert_eq!(wdtckd(&mut mcu), 0);
    mcu.write(u32::from(WDTCKD), Size::Byte, 0b1110_0100).unwrap();
    assert_eq!(wdtckd(&mut mcu), WDEWIFCM | WDEWIE);
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(wdtckd(&mut mcu), 0);
}

/// Section 10.5.3: WDEWIF "is set when a first time-out occurs in the Watchdog
/// Timer and if the WDEWIE bit is enabled".
#[test]
fn without_wdewie_there_is_no_early_warning() {
    let mut mcu = atmega16u2(|a| set(a, WDIE));
    assert_eq!(flags_around(&mut mcu, MS_16), [NONE, NONE]);
    // Enabled after the first time-out, it is for the next one.
    mcu.write(u32::from(WDTCKD), Size::Byte, WDEWIE.into()).unwrap();
    assert_eq!(flags_around(&mut mcu, MS_16 * 2), [NONE, (false, true)]);
    assert_eq!(flags_around(&mut mcu, MS_16 * 3), [(false, true), BOTH]);
}

/// Table 10-1: with WDE and WDIE clear the watchdog is stopped, whatever WDEWIE
/// is.
#[test]
fn wdewie_does_not_start_the_watchdog() {
    let mut mcu = atmega16u2(|a| {
        a.ldi(16, WDEWIE).sts(WDTCKD, 16);
    });
    run_to(&mut mcu, Time::from_ms(100));
    assert_eq!((wdtckd(&mut mcu), wdtcsr(&mut mcu)), (WDEWIE, 0));
}

/// Section 10.4.2: "In Interrupt mode, the WDT gives an interrupt when the
/// timer expires two times", and the early warning is on the same vector
/// (section 10.5.3). Its handler clears WDEWIF.
#[test]
fn the_interrupt_mode_interrupts_at_the_warning_and_at_the_second_time_out() {
    let mut mcu = atmega16u2(|a| {
        set(a, WDIE);
        a.ldi(16, WDEWIE).sts(WDTCKD, 16).sei();
    });
    for count in 1..=6 {
        run_to(&mut mcu, MS_16 * u64::from(count) - MARGIN);
        assert_eq!(mcu.cpu.r[20], count - 1);
        run_to(&mut mcu, MS_16 * u64::from(count) + CYCLE * 20);
        assert_eq!(mcu.cpu.r[20], count);
        assert_eq!((wdtcsr(&mut mcu), wdtckd(&mut mcu)), (WDIE, WDEWIE));
    }
    assert_eq!(mcu.cpu.r[21], 1);
}

/// Section 10.4.2: "In System Reset mode, the WDT gives a reset when the timer
/// expires two times", and the early warning comes before it.
#[test]
fn the_system_reset_mode_resets_at_the_second_time_out() {
    let mut mcu = atmega16u2(|a| {
        set(a, WDE);
        a.ldi(16, WDEWIE).sts(WDTCKD, 16).sei();
    });
    run_to(&mut mcu, MS_16 + CYCLE * 20);
    assert_eq!((mcu.cpu.r[20], wdtcsr(&mut mcu), wdtckd(&mut mcu)), (1, WDE, WDEWIE));
    run_to(&mut mcu, MS_16 * 2 - MARGIN);
    assert!(!mcu.chip.held_in_reset());
    run_to(&mut mcu, MS_16 * 2 + MARGIN);
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF | MCUSR_WDRF);
}

/// Section 10.5.2: with WDE and WDIE set, "two consecutives times-out in the
/// Watchdog Timer will set WDIF. Executing the corresponding interrupt vector
/// will clear WDIE and WDIF". The reset then comes "when the timer expires two
/// times" again (section 10.4.2).
#[test]
fn the_interrupt_and_system_reset_mode_resets_two_time_outs_after_its_interrupt() {
    for taken in [true, false] {
        let mut mcu = atmega16u2(|a| {
            set(a, WDE | WDIE);
            if taken {
                a.sei();
            }
        });
        run_to(&mut mcu, MS_16 * 2 - MARGIN);
        assert_eq!((mcu.cpu.r[20], wdtcsr(&mut mcu)), (0, WDE | WDIE));
        run_to(&mut mcu, MS_16 * 2 + CYCLE * 20);
        let after = if taken { (1, WDE) } else { (0, WDIF | WDE | WDIE) };
        assert_eq!((mcu.cpu.r[20], wdtcsr(&mut mcu)), after);
        run_to(&mut mcu, MS_16 * 4 - MARGIN);
        assert!(!mcu.chip.held_in_reset());
        run_to(&mut mcu, MS_16 * 4 + MARGIN);
        assert!(mcu.chip.held_in_reset());
    }
}

/// Section 10.5.2 has the vector of WDIF clear WDIE, and does not say whether
/// the early warning's, which is the same, does.
#[test]
fn the_warnings_handler_in_the_interrupt_and_system_reset_mode_is_not_modelled() {
    let mut mcu = atmega16u2(|a| {
        set(a, WDE | WDIE);
        a.ldi(16, WDEWIE).sts(WDTCKD, 16).sei();
    });
    run_to(&mut mcu, MS_16 - MARGIN);
    let what = "the early warning's handler with WDE and WDIE set (WDTCKD WDEWIE)";
    let fault = in_u1("ATmega16U2-AU", in_peripheral("WDT", PeripheralFault::Unmodelled { what }));
    assert_eq!(mcu.advance_to(MS_16 + CYCLE * 20), Err(fault));
}

/// Section 10.5.3: with WDEWIFCM set, WDEWIF "is not cleared by hardware when
/// entering the Watchdog Interrupt subroutine (it has to be cleared by software
/// by writing a logic one to the flag)". Until then the handler runs again.
#[test]
fn with_wdewifcm_set_only_software_clears_wdewif() {
    let mut mcu = atmega16u2(|a| {
        set(a, WDIE);
        a.ldi(16, WDEWIFCM | WDEWIE).sts(WDTCKD, 16).sei();
    });
    run_to(&mut mcu, MS_16 + CYCLE * 100);
    assert!(mcu.cpu.r[20] > 1, "{}", mcu.cpu.r[20]);
    assert_eq!(wdtckd(&mut mcu), WDEWIFCM | WDEWIF | WDEWIE);
    // A zero leaves it set.
    let addr = u32::from(WDTCKD);
    mcu.write(addr, Size::Byte, (WDEWIFCM | WDEWIE).into()).unwrap();
    assert_eq!(wdtckd(&mut mcu), WDEWIFCM | WDEWIF | WDEWIE);
    mcu.write(addr, Size::Byte, (WDEWIFCM | WDEWIF | WDEWIE).into()).unwrap();
    assert_eq!(wdtckd(&mut mcu), WDEWIFCM | WDEWIE);
    run_to(&mut mcu, MS_16 + CYCLE * 200);
    let count = mcu.cpu.r[20];
    run_to(&mut mcu, MS_16 * 2 - MARGIN);
    assert_eq!(mcu.cpu.r[20], count);
}

/// Section 10.4.2: WDR restarts the counter, so that the next time-out is the
/// first of two again.
#[test]
fn wdr_after_the_warning_starts_with_the_first_time_out_again() {
    // The handler of the first warning does not return: at 24 ms, 32 000
    // turns of 4 cycles later, it restarts the watchdog.
    let mut mcu = atmega16u2(|a| {
        set(a, WDE);
        a.ldi(16, WDEWIE).sts(WDTCKD, 16).ldi(24, 0x00).ldi(25, 0x7D);
        let wait = a.here();
        a.sbiw(24, 1).brne(wait).ldi(24, 0x00).ldi(25, 0xFA);
        let wait = a.here();
        a.sbiw(24, 1).brne(wait).wdr().ldi(16, WDEWIF | WDEWIE).sts(WDTCKD, 16);
    });
    // 32 000 and 64 000 turns of 4 cycles are 24 ms.
    assert_eq!(flags_around(&mut mcu, MS_16), [NONE, WARNED]);
    assert_eq!(flags_around(&mut mcu, Time::from_ms(40)), [NONE, WARNED]);
    run_to(&mut mcu, Time::from_ms(56) - MARGIN);
    assert!(!mcu.chip.held_in_reset());
    run_to(&mut mcu, Time::from_ms(56) + MARGIN);
    assert!(mcu.chip.held_in_reset());
}

/// A new divider goes on from what has been counted. The datasheet does not
/// say.
#[test]
fn a_new_divider_goes_on_from_the_count() {
    let mut mcu = atmega16u2(|a| {
        set(a, WDIE);
        a.ldi(16, WDEWIE).sts(WDTCKD, 16);
    });
    run_to(&mut mcu, Time::from_ms(8));
    mcu.write(u32::from(WDTCSR), Size::Byte, (WDCE | WDE | WDIE).into()).unwrap();
    mcu.write(u32::from(WDTCKD), Size::Byte, (WDEWIE | 1).into()).unwrap();
    // The other half of the 16 ms takes three times as long.
    assert_eq!(flags_around(&mut mcu, Time::from_ms(32)), [NONE, WARNED]);
    assert_eq!(flags_around(&mut mcu, Time::from_ms(80)), [WARNED, BOTH]);
}

/// Table 10-1: with WDTON programmed the watchdog resets the chip at the second
/// time-out, whatever WDE and WDIE are.
#[test]
fn with_wdton_programmed_the_second_time_out_resets_the_chip() {
    let mut mcu = build_for(config().program("WDTON"), |a| program(a, |a| set(a, WDIE)));
    run_to(&mut mcu, MS_16 * 2 - MARGIN);
    assert_eq!(wdtcsr(&mut mcu), WDE);
    assert!(!mcu.chip.held_in_reset());
    run_to(&mut mcu, MS_16 * 2 + MARGIN);
    assert!(mcu.chip.held_in_reset());
}

/// Section 10.4.2's routine turns the watchdog off after its reset, as
/// firmware does first of all.
#[test]
fn the_watchdog_is_turned_off_after_its_reset() {
    let mut mcu = atmega16u2(|a| {
        a.wdr().ldi(16, 0).sts(MCUSR, 16);
        set(a, 0);
    });
    assert_eq!(mcu.reset(Reset::Watchdog), Ok(()));
    run_to(&mut mcu, Time::from_ms(100));
    assert_eq!((wdtcsr(&mut mcu), mcusr(&mut mcu), mcu.cpu.r[21]), (0, 0, 1));
}

/// Table 9-1: the watchdog's interrupt wakes the chip from power-down mode, and
/// so the early warning, on the same vector, does.
#[test]
fn the_early_warning_wakes_the_chip_from_power_down_mode() {
    let mut mcu = atmega16u2(|a| {
        set(a, WDIE);
        a.ldi(16, WDEWIE).sts(WDTCKD, 16);
        a.ldi(16, POWER_DOWN).sts(SMCR, 16).sei().sleep().ldi(22, 1);
    });
    run_to(&mut mcu, MS_16 - MARGIN);
    assert!(mcu.cpu.sleeping);
    run_to(&mut mcu, MS_16 + CYCLE * (16 * 1024 + 30));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[22], mcu.cpu.r[21]), (1, 1, 1));
}
