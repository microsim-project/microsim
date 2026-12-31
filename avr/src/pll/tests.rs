//! The PLL, Atmel-7766J sections 6.9 and 6.11.5 to 6.11.6.

use microsim_core::peripheral::{Reset, Size};

use super::*;
use crate::atmega32u4;
use crate::chip::{Standalone, Stop};
use crate::clock_switch::{CLKSEL0, CLKSTA, Fused, RCCTRL};
use crate::fuses::RC_HZ;
use crate::testing::{Board, build_for, crystal_board, in_peripheral, in_u1};

/// CLKSTA's RCON, section 6.11.3.
const RCON: u8 = 1 << 1;

/// The clock switch running from a crystal of `hz`, the low power crystal
/// oscillator, as after a reset.
fn on_a_crystal(hz: u64) -> ClockSwitch {
    let cksel = if hz > 8_000_000 { 0b1111 } else { 0b1101 };
    ClockSwitch::new(Fused {
        cksel,
        sut: 0b01,
        source: hz.into(),
        rc: RC_HZ.into(),
        ulp: None,
        watchdog: Rate::from(128_000),
        clocks: atmega32u4::device().clocks,
        external: None,
        xtal1: None,
        xtal: crystal_board(hz).1,
        crystal_start: Time::ZERO,
        timer: [None; 2],
    })
}

/// A PLL after a reset, and a clock switch on a 16 MHz crystal.
fn pll() -> (Pll, ClockSwitch) {
    (Pll::new(Kind::Frequency), on_a_crystal(16_000_000))
}

fn at_us(us: u64) -> Time {
    Time::from_us(us)
}

/// Sections 6.11.5 and 6.11.6: PLLCSR is 0 after a reset, and PLLFRQ
/// 0000 0100, PDIV for 48 MHz.
#[test]
fn after_a_reset_the_pll_is_off_and_set_for_48_mhz() {
    let (pll, _) = pll();
    assert_eq!(pll.read(PLLCSR, Time::ZERO), 0);
    assert_eq!(pll.read(PLLFRQ, Time::ZERO), 0b0000_0100);
    assert_eq!(output_hz(0b0100), Some(48_000_000));
}

/// PLOCK is set 1 ms after PLLE.
///
/// Section 6.11.5: "After the PLL is enabled, it takes about several ms for
/// the PLL to lock." Section 15.3.1 has firmware wait 100 µs and then poll
/// PLOCK. Neither gives a number to test against: the model takes 1 ms.
#[test]
fn plock_is_set_1_ms_after_plle() {
    let (mut pll, mut switch) = pll();
    let enable = PLLCSR_PINDIV | PLLCSR_PLLE;
    assert_eq!(pll.write(PLLCSR, enable, at_us(10), &mut switch), Ok(()));
    assert_eq!(pll.read(PLLCSR, at_us(10)), enable);
    assert_eq!(pll.read(PLLCSR, at_us(1_010) - Time::from_ps(1)), enable);
    assert_eq!(pll.read(PLLCSR, at_us(1_010)), enable | PLLCSR_PLOCK);
}

/// The datasheets do not say what PLOCK reads after a sleep mode that stops the
/// PLL's input. On an ATmega32U4 on a Pro Micro board it reads 1 as soon as the
/// CPU runs again after power-down mode. A PLL that had yet to lock starts
/// over.
#[test]
fn a_locked_pll_has_its_lock_as_the_chip_wakes() {
    let enable = PLLCSR_PINDIV | PLLCSR_PLLE;
    for (slept_at, locked_at) in [(2_000, 9_000), (500, 10_000)] {
        let (mut pll, mut switch) = pll();
        pll.write(PLLCSR, enable, Time::ZERO, &mut switch).unwrap();
        assert_eq!(pll.halt(false, at_us(slept_at)), Ok(true));
        assert_eq!(pll.read(PLLCSR, at_us(8_000)), enable);
        assert_eq!(pll.usb_clock(), UsbClock::Stopped);
        assert!(pll.resume(at_us(9_000)));
        assert_eq!(pll.read(PLLCSR, at_us(locked_at)), enable | PLLCSR_PLOCK);
        assert_eq!(pll.read(PLLCSR, at_us(locked_at - 1)), enable);
    }
}

/// Section 6.11.5: "To clear PLOCK, clear PLLE."
#[test]
fn clearing_plle_clears_plock() {
    let (mut pll, mut switch) = pll();
    let enable = PLLCSR_PINDIV | PLLCSR_PLLE;
    assert_eq!(pll.write(PLLCSR, enable, Time::ZERO, &mut switch), Ok(()));
    assert_eq!(pll.write(PLLCSR, PLLCSR_PINDIV, at_us(2_000), &mut switch), Ok(()));
    assert_eq!(pll.read(PLLCSR, at_us(2_000)), PLLCSR_PINDIV);
    // Enabled again, it locks anew.
    assert_eq!(pll.write(PLLCSR, enable, at_us(3_000), &mut switch), Ok(()));
    assert_eq!(pll.read(PLLCSR, at_us(3_999)), enable);
    assert_eq!(pll.read(PLLCSR, at_us(4_000)), enable | PLLCSR_PLOCK);
}

/// Section 6.11.5: bits 7 to 5, 3 and 2 are reserved and "always read as
/// zero", and PLOCK is read-only.
#[test]
fn pllcsrs_reserved_bits_and_plock_are_read_only() {
    let (mut pll, mut switch) = pll();
    assert_eq!(pll.write(PLLCSR, 0b1111_1111, Time::ZERO, &mut switch), Ok(()));
    assert_eq!(pll.read(PLLCSR, Time::ZERO), PLLCSR_PINDIV | PLLCSR_PLLE);
}

/// The PLL takes an 8 MHz input: from a 16 MHz source with PINDIV set, and
/// from an 8 MHz one with it clear. Any other is a fault.
///
/// Section 6.11.5: PINDIV "must be set to 0" for an 8 MHz clock source and
/// "must be set to 1" for a 16 MHz one. Section 6.1.5: "The PLL requires a
/// 8MHz input."
#[test]
fn the_pll_takes_an_8_mhz_input_through_pindiv() {
    let enable = |hz: u64, pindiv: u8| {
        let mut switch = on_a_crystal(hz);
        Pll::new(Kind::Frequency).write(PLLCSR, pindiv | PLLCSR_PLLE, Time::ZERO, &mut switch)
    };
    let fault = PeripheralFault::Undefined {
        what: "a PLL input that is not 8 MHz (PLLCSR PINDIV, PLLFRQ PINMUX)",
    };
    assert_eq!(enable(16_000_000, PLLCSR_PINDIV), Ok(()));
    assert_eq!(enable(8_000_000, 0), Ok(()));
    assert_eq!(enable(16_000_000, 0), Err(fault.clone()));
    assert_eq!(enable(8_000_000, PLLCSR_PINDIV), Err(fault.clone()));
    assert_eq!(enable(12_000_000, PLLCSR_PINDIV), Err(fault));
}

/// With PINMUX set, the PLL runs from the RC oscillator, which it starts
/// and holds running while PLLE is set.
///
/// Section 6.11.6: with PINMUX set, "the PLL input is directly connected to
/// the Internal Calibrated 8MHz RC Oscillator". Section 6.11.5: the RC
/// oscillator "is automatically enabled when the PLLE bit is set and with
/// PINMUX ... is set".
#[test]
fn with_pinmux_the_pll_runs_from_the_rc_oscillator_and_holds_it_running() {
    let (mut pll, mut switch) = pll();
    assert_eq!(pll.write(PLLFRQ, PLLFRQ_PINMUX | 0b0100, Time::ZERO, &mut switch), Ok(()));
    assert_eq!(pll.write(PLLCSR, PLLCSR_PLLE, Time::ZERO, &mut switch), Ok(()));
    assert_eq!(switch.read(CLKSTA, at_us(1)).unwrap() & RCON, RCON);
    // RCE is clear: clearing PLLE lets the RC oscillator stop.
    assert_eq!(pll.write(PLLCSR, 0, at_us(2), &mut switch), Ok(()));
    assert_eq!(switch.read(CLKSTA, at_us(2)).unwrap() & RCON, 0);
}

/// The PLL multiplies the frequency that the RC oscillator has: one that is 1 %
/// fast, as Atmel-7766J section 6.5 allows, is still an 8 MHz input, and makes
/// 96.96 MHz with PDIV at 96 MHz.
#[test]
fn from_the_rc_oscillator_the_plls_output_is_off_by_the_same_factor() {
    let on_a_crystal = on_a_crystal(16_000_000);
    let rc = Rate { hz: 8_080_000, nominal_hz: RC_HZ };
    let mut switch = ClockSwitch::new(Fused { rc, ..on_a_crystal.fused() });
    let mut pll = Pll::new(Kind::Frequency);
    let pllfrq = PLLFRQ_PINMUX | 1 << PLLFRQ_PLLTM_SHIFT | 0b1010;
    pll.write(PLLFRQ, pllfrq, Time::ZERO, &mut switch).unwrap();
    pll.write(PLLCSR, PLLCSR_PLLE, Time::ZERO, &mut switch).unwrap();
    let TimerClock::Pll(Some(pck)) = pll.timer_clock() else { panic!("PCK runs") };
    assert_eq!(pck.output, Rate { hz: 96_960_000, nominal_hz: 96_000_000 });
    assert_eq!(pck.edges_by(pck.from + at_us(100)), 9_696);
}

/// With PINMUX set, the RC oscillator at 1 MHz, as RCFREQ selects, is not
/// an input the PLL takes.
#[test]
fn the_rc_oscillator_at_1_mhz_is_no_input_for_the_pll() {
    let (mut pll, mut switch) = pll();
    assert_eq!(switch.write(RCCTRL, 1, Time::ZERO, crystal_board(1).0.nets()), Ok(()));
    assert_eq!(pll.write(PLLFRQ, PLLFRQ_PINMUX | 0b0100, Time::ZERO, &mut switch), Ok(()));
    let fault = PeripheralFault::Undefined {
        what: "a PLL input that is not 8 MHz (PLLCSR PINDIV, PLLFRQ PINMUX)",
    };
    assert_eq!(pll.write(PLLCSR, PLLCSR_PLLE, Time::ZERO, &mut switch), Err(fault));
}

/// Section 6.11.6: PDIV selects 40, 48, 56, 72, 80, 88 or 96 MHz. The
/// other values are "Not allowed", and enabling the PLL with one is a
/// fault.
#[test]
fn pdiv_selects_the_frequencies_the_table_allows() {
    let allowed = [(0b0011, 40), (0b0100, 48), (0b0101, 56), (0b0111, 72)].into_iter().chain([
        (0b1000, 80),
        (0b1001, 88),
        (0b1010, 96),
    ]);
    for (pdiv, mhz) in allowed {
        assert_eq!(output_hz(pdiv), Some(mhz * 1_000_000), "PDIV {pdiv:04b}");
    }
    let fault = PeripheralFault::Undefined {
        what: "a PLL output frequency that is not allowed (PLLFRQ PDIV)",
    };
    for pdiv in [0b0000, 0b0001, 0b0010, 0b0110, 0b1011, 0b1100, 0b1101, 0b1110, 0b1111] {
        let (mut pll, mut switch) = pll();
        // Writing it with the PLL off is fine.
        assert_eq!(pll.write(PLLFRQ, pdiv, Time::ZERO, &mut switch), Ok(()));
        let enable = PLLCSR_PINDIV | PLLCSR_PLLE;
        let result = pll.write(PLLCSR, enable, Time::ZERO, &mut switch);
        assert_eq!(result, Err(fault.clone()), "PDIV {pdiv:04b}");
    }
}

/// Changing PINDIV, PINMUX or PDIV while the PLL runs is not modelled. The
/// postscaler for USB, PLLUSB, changes freely.
///
/// Sections 6.11.5 and 6.11.6 say to set the input up before enabling the
/// PLL, and not what changing it after does.
#[test]
fn changing_the_plls_input_or_frequency_while_it_runs_is_unmodelled() {
    let fault = PeripheralFault::Unmodelled {
        what: "changing the PLL's input or frequency while it runs (PLLCSR, PLLFRQ)",
    };
    let running = || {
        let (mut pll, mut switch) = pll();
        pll.write(PLLCSR, PLLCSR_PINDIV | PLLCSR_PLLE, Time::ZERO, &mut switch).unwrap();
        (pll, switch)
    };
    let (mut pll, mut switch) = running();
    assert_eq!(pll.write(PLLCSR, PLLCSR_PLLE, Time::ZERO, &mut switch), Err(fault.clone()));
    for pllfrq in [0b1000_0100, 0b0000_1010] {
        let (mut pll, mut switch) = running();
        assert_eq!(pll.write(PLLFRQ, pllfrq, Time::ZERO, &mut switch), Err(fault.clone()));
    }
    let (mut pll, mut switch) = running();
    assert_eq!(pll.write(PLLFRQ, 0b0100_0100, Time::ZERO, &mut switch), Ok(()));
    assert_eq!(pll.read(PLLFRQ, Time::ZERO), 0b0100_0100);
}

/// Section 6.11.6: PLLTM1:0 at 0 leaves Timer/Counter4 disconnected from
/// the PLL, on the system clock (section 15.3), and 1, 2 and 3 divide the
/// PLL's output by 1, 1.5 and 2 for it: 96 MHz gives 96, 64 and 48 MHz.
#[test]
fn plltm_divides_the_plls_output_for_timer_counter4() {
    let (mut pll, mut switch) = pll();
    assert_eq!(pll.timer_clock(), TimerClock::System);
    pll.write(PLLFRQ, 0b1010, Time::ZERO, &mut switch).unwrap();
    pll.write(PLLCSR, PLLCSR_PINDIV | PLLCSR_PLLE, Time::ZERO, &mut switch).unwrap();
    for (plltm, mhz) in [(1, 96), (2, 64), (3, 48)] {
        let at = LOCK_TIME + at_us(plltm);
        pll.write(PLLFRQ, (plltm as u8) << 4 | 0b1010, at, &mut switch).unwrap();
        let TimerClock::Pll(Some(pck)) = pll.timer_clock() else { panic!("PCK runs") };
        assert_eq!(pck.from, at, "PLLTM = {plltm}");
        assert_eq!(pck.edges_by(at + at_us(1)), mhz, "PLLTM = {plltm}");
    }
}

/// Section 21.2 has the USB controller take 48 MHz, which the PLL gives it from
/// its lock on. Section 6.11.6: PLLUSB divides the output by 2, for 96 MHz.
/// Section 21.4 has it run from the RC oscillator too, for low speed only.
#[test]
fn the_usb_controller_gets_48_mhz_from_the_lock_on() {
    let clock = |pllfrq, pllcsr| {
        let (mut pll, mut switch) = pll();
        pll.write(PLLFRQ, pllfrq, Time::ZERO, &mut switch).unwrap();
        assert_eq!(pll.usb_clock(), UsbClock::Stopped);
        pll.write(PLLCSR, pllcsr, at_us(5), &mut switch).unwrap();
        pll.usb_clock()
    };
    let enable = PLLCSR_PINDIV | PLLCSR_PLLE;
    let runs = |is_rc| UsbClock::Runs { hz: 48_000_000, from: at_us(5) + LOCK_TIME, is_rc };
    assert_eq!(clock(0b0100, enable), runs(false));
    assert_eq!(clock(PLLFRQ_PLLUSB | 0b1010, enable), runs(false));
    assert_eq!(clock(PLLFRQ_PINMUX | 0b0100, PLLCSR_PLLE), runs(true));
    let wrong = UsbClock::Unusable("a USB clock that is not 48 MHz (PLLFRQ PDIV, PLLUSB)");
    assert_eq!(clock(0b1010, enable), wrong);
    assert_eq!(clock(PLLFRQ_PLLUSB | 0b0100, enable), wrong);
}

/// Section 6.11.5: the PLL takes time to lock, and section 15.3.1 has
/// firmware poll PLOCK before it selects PCK. The datasheet does not say
/// what PCK does before then. The model starts it at the lock.
#[test]
fn pck_starts_as_the_pll_locks() {
    let (mut pll, mut switch) = pll();
    pll.write(PLLFRQ, 0b10 << 4 | 0b1010, Time::ZERO, &mut switch).unwrap();
    assert_eq!(pll.timer_clock(), TimerClock::Pll(None), "the PLL is disabled");
    pll.write(PLLCSR, PLLCSR_PINDIV | PLLCSR_PLLE, at_us(5), &mut switch).unwrap();
    let TimerClock::Pll(Some(pck)) = pll.timer_clock() else { panic!("PCK runs") };
    assert_eq!(pck.from, at_us(5) + LOCK_TIME);
    pll.write(PLLCSR, PLLCSR_PINDIV, at_us(10), &mut switch).unwrap();
    assert_eq!(pll.timer_clock(), TimerClock::Pll(None));
}

// ---- on the chip ----

/// An ATmega32U4 on a 16 MHz crystal, undivided, with what `program`
/// writes.
fn chip(program: impl FnOnce(&mut crate::asm::Asm)) -> Standalone {
    let config = Board::new(atmega32u4::device())
        .crystal(16_000_000)
        .unprogram("CKDIV8")
        .unprogram("JTAGEN")
        .unprogram("HWBE")
        .skip_start_up();
    build_for(config, program)
}

/// Section 6.10.1 disables the PLL before switching away from the clock it
/// runs on. Switching with the PLL running is not modelled, nor is changing
/// the RC oscillator's frequency while the PLL runs from it.
#[test]
fn changing_the_plls_input_through_the_clock_switch_is_unmodelled() {
    let fault = PeripheralFault::Unmodelled {
        what: "changing the PLL's input while it runs (CLKSEL0, RCCTRL)",
    };
    // From the crystal to the RC oscillator.
    let mut mcu = chip(|p| {
        p.ldi(16, PLLCSR_PINDIV | PLLCSR_PLLE).sts(PLLCSR, 16);
        p.ldi(16, 0b0001_1101).sts(CLKSEL0, 16);
        let wait = p.here();
        p.lds(17, CLKSTA).cpi(17, 0b11).brne(wait);
        p.ldi(16, 0b0001_1100).sts(CLKSEL0, 16).halt();
    });
    let in_system = |fault| Err(in_u1("ATmega32U4-AU", in_peripheral("SYSTEM", fault)));
    assert_eq!(mcu.run(1000), in_system(fault.clone()));
    // RCFREQ with PINMUX.
    let mut mcu = chip(|p| {
        p.ldi(16, PLLFRQ_PINMUX | 0b0100).sts(PLLFRQ, 16);
        p.ldi(16, PLLCSR_PLLE).sts(PLLCSR, 16);
        p.ldi(16, 1).sts(RCCTRL, 16).halt();
    });
    assert_eq!(mcu.run(1000), in_system(fault));
}

/// Firmware that enables the PLL and polls PLOCK, as section 21.12 has it,
/// waits for the lock time.
#[test]
fn firmware_that_polls_plock_waits_for_the_lock() {
    let mut mcu = chip(|p| {
        p.ldi(16, PLLCSR_PINDIV | PLLCSR_PLLE).sts(PLLCSR, 16);
        let wait = p.here();
        p.lds(17, PLLCSR).cpi(17, PLLCSR_PINDIV | PLLCSR_PLLE | PLLCSR_PLOCK).brne(wait);
        p.halt();
    });
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    let now = mcu.now();
    assert!(now >= LOCK_TIME && now < LOCK_TIME + Time::from_us(1), "{now}");
}

/// A reset disables the PLL, section 6.11.5.
#[test]
fn a_reset_disables_the_pll() {
    let mut mcu = chip(|p| {
        p.ldi(16, PLLCSR_PINDIV | PLLCSR_PLLE).sts(PLLCSR, 16).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.read(u32::from(PLLCSR), Size::Byte), Ok(u32::from(PLLCSR_PINDIV | PLLCSR_PLLE)));
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(mcu.read(u32::from(PLLCSR), Size::Byte), Ok(0));
    assert_eq!(mcu.chip.clock().hz(), 16_000_000);
}

// ---- the ATmega16U2's PLL, Atmel-7799E sections 8.10 and 8.11.6 ----

/// The ATmega16U2's clock switch, as after a reset, running from a crystal
/// of `hz` on the low power crystal oscillator, or from the RC oscillator
/// if `hz` is `None`.
fn atmega16u2_on(hz: Option<u64>) -> ClockSwitch {
    let (cksel, source_hz) = match hz {
        Some(hz) if hz > 8_000_000 => (0b1111, hz),
        Some(hz) => (0b1101, hz),
        None => (0b0010, RC_HZ),
    };
    ClockSwitch::new(Fused {
        cksel,
        sut: 0b01,
        source: source_hz.into(),
        rc: RC_HZ.into(),
        ulp: None,
        watchdog: Rate::from(128_000),
        clocks: crate::atmega16u2::device().clocks,
        external: None,
        xtal1: None,
        xtal: crystal_board(source_hz).1,
        crystal_start: Time::ZERO,
        timer: [None; 2],
    })
}

const PLLP0: u8 = 1 << 2;

/// Section 8.11.6: PLLCSR is 0 after reset.
#[test]
fn the_atmega16u2s_pll_is_off_after_a_reset() {
    assert_eq!(Pll::new(Kind::Prescaled).read(PLLCSR, Time::ZERO), 0);
}

/// PLLP 000 passes an 8 MHz source to the PLL, and 001 divides a 16 MHz one
/// by 2. Any other input is a fault.
///
/// Section 8.10.1: the PLL multiplies "nominally 8 MHz input", which the
/// prescaler makes. Section 8.11.6: bit 2 is to be clear for an 8 MHz source
/// and set for a 16 MHz one. Atmel-7707 table 6-10 gives PLLP 000 as 1 and
/// 001 as 2.
#[test]
fn pllp_divides_the_atmega16u2s_source_to_8_mhz() {
    let enable = |hz: u64, pllp: u8| {
        let mut switch = atmega16u2_on(Some(hz));
        Pll::new(Kind::Prescaled).write(PLLCSR, pllp | PLLCSR_PLLE, Time::ZERO, &mut switch)
    };
    let fault = PeripheralFault::Undefined { what: "a PLL input that is not 8 MHz (PLLCSR PLLP)" };
    assert_eq!(enable(8_000_000, 0), Ok(()));
    assert_eq!(enable(16_000_000, PLLP0), Ok(()));
    assert_eq!(enable(16_000_000, 0), Err(fault.clone()));
    assert_eq!(enable(8_000_000, PLLP0), Err(fault.clone()));
    assert_eq!(enable(12_000_000, PLLP0), Err(fault));
}

/// Atmel-7707 table 6-10: PLLP 010 to 111 are reserved.
#[test]
fn a_reserved_pllp_is_a_fault() {
    let fault = PeripheralFault::Undefined { what: "a reserved PLL prescaler (PLLCSR PLLP)" };
    for pllp in 0b010..=0b111 {
        let mut switch = atmega16u2_on(Some(16_000_000));
        let mut pll = Pll::new(Kind::Prescaled);
        assert_eq!(pll.write(PLLCSR, pllp << 2, Time::ZERO, &mut switch), Err(fault.clone()));
        assert_eq!(pll.read(PLLCSR, Time::ZERO), 0);
    }
}

/// Section 8.11.6: bits 7 to 5 are reserved and "always read as zero", and
/// PLOCK is read-only. PLOCK is set 1 ms after PLLE: the section says "it
/// takes about several ms for the PLL to lock", and gives no number to test
/// against.
#[test]
fn the_atmega16u2s_pll_locks_1_ms_after_plle() {
    let mut switch = atmega16u2_on(Some(16_000_000));
    let mut pll = Pll::new(Kind::Prescaled);
    assert_eq!(pll.write(PLLCSR, 0b1110_0111, at_us(10), &mut switch), Ok(()));
    let enable = PLLP0 | PLLCSR_PLLE;
    assert_eq!(pll.read(PLLCSR, at_us(1_010) - Time::from_ps(1)), enable);
    assert_eq!(pll.read(PLLCSR, at_us(1_010)), enable | PLLCSR_PLOCK);
    // Section 8.11.6: "To clear PLOCK, clear PLLE."
    assert_eq!(pll.write(PLLCSR, PLLP0, at_us(2_000), &mut switch), Ok(()));
    assert_eq!(pll.read(PLLCSR, at_us(2_000)), PLLP0);
}

/// Section 8.10 has the PLL's input from "the crystal oscillator or external
/// clock input pin from XTAL1". Atmel-7707 figure 6-6 has it from the clock
/// switch, which can select the RC oscillator. The PLL from the RC oscillator
/// is not modelled.
#[test]
fn the_atmega16u2s_pll_from_the_rc_oscillator_is_not_modelled() {
    let mut switch = atmega16u2_on(None);
    let mut pll = Pll::new(Kind::Prescaled);
    let fault =
        PeripheralFault::Unmodelled { what: "the PLL from the RC oscillator (PLLCSR PLLE)" };
    assert_eq!(pll.write(PLLCSR, PLLCSR_PLLE, Time::ZERO, &mut switch), Err(fault));
}

/// Section 8.10: the PLL makes the clock "for USB interface". Chapter 28
/// gives no PLLFRQ, so Timer/Counter1 never runs from it.
#[test]
fn the_atmega16u2s_pll_clocks_no_timer() {
    let mut switch = atmega16u2_on(Some(16_000_000));
    let mut pll = Pll::new(Kind::Prescaled);
    assert_eq!(pll.write(PLLCSR, PLLP0 | PLLCSR_PLLE, Time::ZERO, &mut switch), Ok(()));
    assert_eq!(pll.timer_clock(), TimerClock::System);
}

/// Section 8.11.6 has PLLP set "before enabling PLL", and does not say what
/// changing it while the PLL runs does.
#[test]
fn changing_pllp_while_the_atmega16u2s_pll_runs_is_not_modelled() {
    let mut switch = atmega16u2_on(Some(16_000_000));
    let mut pll = Pll::new(Kind::Prescaled);
    assert_eq!(pll.write(PLLCSR, PLLP0 | PLLCSR_PLLE, Time::ZERO, &mut switch), Ok(()));
    let fault = PeripheralFault::Unmodelled {
        what: "changing the PLL's input or frequency while it runs (PLLCSR, PLLFRQ)",
    };
    assert_eq!(pll.write(PLLCSR, PLLCSR_PLLE, at_us(1), &mut switch), Err(fault));
}
