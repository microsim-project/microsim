//! The brown-out detector, by the chip's supply: DS40002061B section 11.5.

use microsim_asm::avr_asm;
use microsim_core::FindingKind;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::Clock;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::units::Voltage;

use super::*;
use crate::atmega328p::{self, Standalone, Stop};
use crate::chip::{Config, Mcu};
use crate::device::Device;
use crate::sleep::Mode;
use crate::system::{MCUSR, MCUSR_BORF, MCUSR_EXTRF, MCUSR_PORF};
use crate::testing::{
    Board, build_for, crystal_for, elf_load_for, in_atmega328p, in_peripheral, step_to,
};
use crate::{atmega16u2, atmega32u4, atmega168p, atmega2560, exint, system};

/// Counts its runs in SRAM at 0x0200, and spins.
const COUNTS: &[u8] = avr_asm!(
    "
        lds r16, 0x0200
        inc r16
        sts 0x0200, r16
    spin:
        rjmp spin
    "
);

/// BODLEVEL at 101, 2.7 V on the ATmega328P.
const AT_2V7: u8 = 0b101;

fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// `device` with every parameter typical and BODLEVEL at `bodlevel`, on its
/// RC oscillator at 8 MHz with a start-up time of 19 CK. A chip with an HWB pin
/// leaves it alone.
fn board(device: &'static Device, bodlevel: u8) -> Board {
    let board = Board::new(device).params(Param::Typical).unprogram("CKDIV8");
    let has_hwb = crate::fuses::find(device, "HWBE").is_some();
    let board = if has_hwb { board.unprogram("HWBE") } else { board };
    board.fuse("CKSEL", 0b0010).fuse("SUT", 0b00).fuse("BODLEVEL", bodlevel)
}

/// Let `mcu` run on a supply too low for it, on which RESET has no level.
fn low_supply_allow(mcu: &mut Standalone) {
    for kind in [FindingKind::SupplyRange, FindingKind::SpeedGrade, FindingKind::UnknownInput] {
        mcu.sim.allow(kind);
    }
}

/// The chip of `board` running [`COUNTS`] at 100 µs, on 5 V.
fn running(board: Board) -> Standalone {
    let mut mcu = elf_load_for(board, COUNTS);
    mcu.volts_set(5.0);
    low_supply_allow(&mut mcu);
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
    assert!(!mcu.chip.held_in_reset());
    mcu
}

fn atmega328p(bodlevel: u8) -> Standalone {
    running(board(atmega328p::device(), bodlevel))
}

/// Put `mcu` on `volts` and run it for `time`. Whether it is held in reset
/// then.
fn held_at(mcu: &mut Standalone, volts: f64, time: Time) -> bool {
    mcu.volts_set(volts);
    let end = mcu.sim.now() + time;
    assert_eq!(mcu.advance_to(end), Ok(Stop::Deadline));
    mcu.chip.held_in_reset()
}

fn mcusr(mcu: &mut Standalone) -> u8 {
    mcu.read(u32::from(MCUSR), Size::Byte).unwrap() as u8
}

/// How often [`COUNTS`] has started since SRAM lost its supply.
fn runs(mcu: &Standalone) -> Option<u8> {
    mcu.mem.peek(0x0200)
}

/// Tables 29-12 of DS40002061B, 29-4 of DS40002065A, 31-6 of DS40002211A, 8-1
/// of Atmel-7766J and 26-4 of Atmel-7799E: VBOT in millivolts by BODLEVEL. "The
/// hysteresis on the detection level should be interpreted as VBOT+ = VBOT +
/// VHYST/2 and VBOT- = VBOT - VHYST/2", with VHYST at 50 mV.
#[test]
fn bodlevel_selects_the_level_of_the_brown_out_detector() {
    let mega = [(0b110, 1800), (0b101, 2700), (0b100, 4300)];
    let u4 = [
        (0b110, 2000),
        (0b101, 2200),
        (0b100, 2400),
        (0b011, 2600),
        (0b010, 3400),
        (0b001, 3500),
        (0b000, 4300),
    ];
    let u2 = [(0b110, 2700), (0b100, 3000), (0b011, 3500), (0b001, 4000), (0b000, 4300)];
    let chips: [(&'static Device, &[(u8, u32)]); 5] = [
        (atmega328p::device(), &mega),
        (atmega168p::device(), &mega),
        (atmega2560::device(), &mega),
        (atmega32u4::device(), &u4),
        (atmega16u2::device(), &u2),
    ];
    for (device, levels) in chips {
        for &(bodlevel, vbot) in levels {
            let mut mcu = running(board(device, bodlevel));
            let volts = |mv: i32| (f64::from(vbot) + f64::from(mv)) / 1000.0;
            let name = &device.name;
            assert!(!held_at(&mut mcu, volts(-24), us(50)), "{name} {bodlevel:03b}");
            assert!(held_at(&mut mcu, volts(-26), us(50)), "{name} {bodlevel:03b}");
            assert!(held_at(&mut mcu, volts(24), us(50)), "{name} {bodlevel:03b}");
            assert!(!held_at(&mut mcu, volts(26), us(50)), "{name} {bodlevel:03b}");
        }
    }
}

/// DS40002061B table 29-12: VBOT at BODLEVEL 101 is 2.5 to 2.9 V.
#[test]
fn the_level_is_between_the_datasheets_limits() {
    for (param, vbot) in [(Param::Minimum, 2.5), (Param::Maximum, 2.9)] {
        let board = board(atmega328p::device(), AT_2V7).param("VBOT(101)", param).unwrap();
        let mut mcu = running(board);
        assert!(!held_at(&mut mcu, vbot, us(50)));
        assert!(held_at(&mut mcu, vbot - 0.03, us(50)));
    }
    let too_high = Voltage::from_mv(3000);
    assert!(board(atmega328p::device(), AT_2V7).param("VBOT(101)", too_high).is_err());
}

/// DS40002061B table 29-12: BODLEVEL 111 disables the detector. The chip is
/// shipped so (table 28-6).
#[test]
fn a_chip_with_bodlevel_unprogrammed_has_no_brown_out_reset() {
    let mut mcu = atmega328p(0b111);
    assert!(!held_at(&mut mcu, 1.5, us(100)));
    assert_eq!((runs(&mcu), mcusr(&mut mcu)), (Some(1), MCUSR_PORF));
}

/// Atmel-7766J table 28-3 has BODLEVEL2 programmed as shipped, and Atmel-7799E
/// table 25-3 BODLEVEL1 and BODLEVEL0: 2.6 V and 3.0 V.
#[test]
fn the_usb_chips_are_shipped_with_the_brown_out_detector_on() {
    for (device, low) in [(atmega32u4::device(), 2.5), (atmega16u2::device(), 2.9)] {
        let shipped = Board::new(device).params(Param::Typical).crystal(8_000_000);
        let mut mcu = running(shipped.skip_start_up());
        assert!(!held_at(&mut mcu, low + 0.1, us(100)));
        assert!(held_at(&mut mcu, low, us(100)));
    }
}

/// DS40002061B table 29-12: BODLEVEL 000 to 011 are reserved. Atmel-7799E table
/// 26-4: 010 and 101.
#[test]
fn a_reserved_bodlevel_is_refused() {
    let refused = |device, value: u8| {
        let why = format!("BODLEVEL = {value:03b} is reserved");
        assert_eq!(board(device, value).starts_at(), Err(why));
    };
    for device in [atmega328p::device(), atmega168p::device(), atmega2560::device()] {
        (0b000..=0b011).for_each(|value| refused(device, value));
    }
    refused(atmega16u2::device(), 0b010);
    refused(atmega16u2::device(), 0b101);
}

/// DS40002061B section 11.5: "The BOD circuit will only detect a drop in VCC if
/// the voltage stays below the trigger level for longer than tBOD", 2 µs in
/// table 29-11. The last drop falls between two cycles of 8 MHz.
#[test]
fn a_drop_shorter_than_tbod_does_not_reset_the_chip() {
    for (from, length, resets) in [
        (us(150), us(2) - Time::from_ns(10), false),
        (us(150), us(2) + Time::from_ns(125), true),
        (us(150) + Time::from_ns(10), us(2) + Time::from_ns(20), true),
    ] {
        let mut mcu = atmega328p(AT_2V7);
        assert_eq!(mcu.advance_to(from), Ok(Stop::Deadline));
        held_at(&mut mcu, 2.0, length);
        assert!(!held_at(&mut mcu, 5.0, us(100)));
        let flags = MCUSR_PORF | if resets { MCUSR_BORF } else { 0 };
        assert_eq!((runs(&mcu), mcusr(&mut mcu)), (Some(1 + u8::from(resets)), flags));
    }
}

/// Two drops that are each too short, with VCC back above the level between
/// them, are not one long one.
#[test]
fn short_drops_do_not_add_up() {
    let mut mcu = atmega328p(AT_2V7);
    for _ in 0..4 {
        held_at(&mut mcu, 2.0, Time::from_ns(1_500));
        held_at(&mut mcu, 5.0, Time::from_ns(500));
    }
    assert!(!held_at(&mut mcu, 5.0, us(100)));
    assert_eq!((runs(&mcu), mcusr(&mut mcu)), (Some(1), MCUSR_PORF));
}

/// DS40002061B section 11.5: the reset "is immediately activated", which is
/// once tBOD, 2 µs, has passed.
#[test]
fn a_drop_resets_the_chip_once_tbod_has_passed() {
    let mut mcu = atmega328p(AT_2V7);
    assert!(!held_at(&mut mcu, 2.0, us(2) - Time::from_ns(1)));
    assert!(held_at(&mut mcu, 2.0, Time::from_ns(1)));
}

/// Atmel-7766J table 8-2 and Atmel-7799E table 26-3 leave tBOD out: the reset
/// "is immediately activated".
#[test]
fn a_drop_resets_the_usb_chips_at_once() {
    for (device, bodlevel) in [(atmega32u4::device(), 0b011), (atmega16u2::device(), 0b100)] {
        let mut mcu = running(board(device, bodlevel));
        assert!(held_at(&mut mcu, 2.0, Time::from_ns(125)));
        assert!(!held_at(&mut mcu, 5.0, us(100)));
        assert_eq!((runs(&mcu), mcusr(&mut mcu)), (Some(2), MCUSR_PORF | MCUSR_BORF));
    }
}

/// DS40002061B section 11.5: "When VCC increases above the trigger level (VBOT+
/// ...), the delay counter starts the MCU after the Time-out period tTOUT has
/// expired." DS80000855C section 3.1.4: SUT 01 is 19 CK and 4 ms, 512 cycles of
/// the watchdog oscillator at 128 kHz, 4 ms.
#[test]
fn the_start_up_time_follows_the_rise_of_vcc() {
    let board = board(atmega328p::device(), AT_2V7).fuse("SUT", 0b01).skip_start_up();
    let mut mcu = running(board);
    assert!(held_at(&mut mcu, 2.0, Time::from_ms(10)));
    let start_up = Time::from_ms(4) + Clock::new(8_000_000).time_of_edge(19);
    assert!(held_at(&mut mcu, 5.0, start_up - Time::from_ns(1)));
    assert!(!held_at(&mut mcu, 5.0, Time::from_ns(1)));
}

/// A drop during the start-up time starts it over once VCC is back.
#[test]
fn a_drop_during_the_start_up_time_starts_it_over() {
    let board = board(atmega328p::device(), AT_2V7).fuse("SUT", 0b01).skip_start_up();
    let mut mcu = running(board);
    assert!(held_at(&mut mcu, 2.0, us(100)));
    assert!(held_at(&mut mcu, 5.0, Time::from_ms(3)));
    assert!(held_at(&mut mcu, 2.0, us(100)));
    assert!(held_at(&mut mcu, 5.0, Time::from_ms(4)));
    assert!(!held_at(&mut mcu, 5.0, Time::from_ns(2_500)));
    assert_eq!(runs(&mcu), Some(1), "SRAM is kept, and nothing has run yet");
    assert!(!held_at(&mut mcu, 5.0, us(10)));
    assert_eq!(runs(&mcu), Some(2));
}

/// DS40002061B section 11.9.1: BORF "is set if a Brown-out Reset occurs. The
/// bit is reset by a Power-on Reset, or by writing a logic zero to the flag."
#[test]
fn a_brown_out_reset_sets_borf_which_a_zero_or_a_power_on_reset_clears() {
    let brown_out = |mcu: &mut Standalone| {
        assert!(held_at(mcu, 2.0, us(10)));
        assert!(!held_at(mcu, 5.0, us(100)));
        mcusr(mcu)
    };
    let mut mcu = atmega328p(AT_2V7);
    assert_eq!(brown_out(&mut mcu), MCUSR_PORF | MCUSR_BORF);
    mcu.write(u32::from(MCUSR), Size::Byte, 0).unwrap();
    assert_eq!(mcusr(&mut mcu), 0);
    assert_eq!(brown_out(&mut mcu), MCUSR_BORF);
    mcu.sim.allow(FindingKind::Unpowered);
    held_at(&mut mcu, 0.0, us(100));
    assert!(!held_at(&mut mcu, 5.0, us(100)));
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF);
}

/// A chip that powers on with too low a VCC stays in reset until it is above
/// VBOT+, 2.725 V, and has both flags. See the module's documentation.
#[test]
fn a_chip_that_powers_on_too_low_waits_for_vcc() {
    for board in
        [board(atmega328p::device(), AT_2V7), board(atmega328p::device(), AT_2V7).skip_start_up()]
    {
        let mut mcu = elf_load_for(board, COUNTS);
        low_supply_allow(&mut mcu);
        assert!(held_at(&mut mcu, 1.5, us(100)));
        assert!(held_at(&mut mcu, 2.7, us(100)));
        assert_eq!(runs(&mcu), Some(0));
        assert!(!held_at(&mut mcu, 2.75, us(100)));
        assert_eq!((runs(&mcu), mcusr(&mut mcu)), (Some(1), MCUSR_PORF | MCUSR_BORF));
    }
}

/// DS40002061B section 11.1: the delay counter starts "After all reset sources
/// have gone inactive". RESET, low from before the drop until after it, holds
/// the chip after VCC is back.
#[test]
fn a_low_reset_pin_holds_the_chip_after_a_brown_out() {
    let mut mcu = atmega328p(AT_2V7);
    let pc6 = mcu.pad("PC6").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let button = mcu.nets_mut().driver_add(pc6, bench, Electrical::PLACEHOLDER);
    mcu.drive(button, Drive::Low);
    assert!(held_at(&mut mcu, 5.0, us(50)));
    assert!(held_at(&mut mcu, 2.0, us(50)));
    assert!(held_at(&mut mcu, 5.0, us(50)));
    mcu.drive(button, Drive::HighZ);
    assert!(!held_at(&mut mcu, 5.0, us(50)));
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF | MCUSR_EXTRF | MCUSR_BORF);
}

/// Sleeps in power-down mode.
const POWER_DOWN: &[u8] = avr_asm!(
    "
        lds r16, 0x0200
        inc r16
        sts 0x0200, r16
        ldi r16, (1 << SM1) | (1 << SE)
        out SMCR, r16
        sleep
    spin:
        rjmp spin
    "
);

/// DS40002061B section 10.5 has a brown-out reset among what wakes the chip
/// from power-down mode. Section 10.10.3: an enabled detector "will be enabled
/// in all sleep modes".
#[test]
fn a_brown_out_resets_a_chip_in_power_down_mode() {
    let mut mcu = elf_load_for(board(atmega328p::device(), AT_2V7), POWER_DOWN);
    low_supply_allow(&mut mcu);
    assert!(!held_at(&mut mcu, 5.0, us(100)));
    assert!(held_at(&mut mcu, 2.0, us(10)));
    assert!(!held_at(&mut mcu, 5.0, us(100)));
    assert_eq!((runs(&mcu), mcusr(&mut mcu)), (Some(2), MCUSR_PORF | MCUSR_BORF));
}

/// The detector cannot tell what a VCC without a known voltage does.
#[test]
fn a_vcc_without_a_known_voltage_is_unmodelled_with_the_detector_on() {
    let config = Config::new(atmega328p::device()).fuse("BODLEVEL", AT_2V7).skip_start_up();
    let mut sim = microsim_core::sim::Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    Mcu::builder("U1", config).rails(rails).build(&mut sim).unwrap();
    sim.allow(FindingKind::UnknownVoltage);
    let what = "the brown-out detector with no voltage known for VCC";
    let fault = in_peripheral("RESET", PeripheralFault::Unmodelled { what });
    assert_eq!(sim.advance_to(us(10)).map(|_| ()), Err(in_atmega328p(fault)));
}

/// A chip on `board` that goes to sleep with `smcr` in SMCR, `nops` cycles
/// after it set BODS, or without setting it. A low level on INT0 wakes it, and
/// the handler writes 1 to SRAM at 0x0201.
fn sleeper(board: Board, smcr: u8, nops: Option<u32>) -> Standalone {
    let mut mcu = build_for(board, |a| {
        a.jmp(0x40).jmp(0x60);
        while a.here() < 0x40 {
            a.nop();
        }
        a.lds(16, 0x0200).subi(16, 0xFF).sts(0x0200, 16);
        a.ldi(16, 0).sts(exint::EICRA, 16).ldi(16, 1).sts(exint::EIMSK, 16);
        a.ldi(17, smcr).sts(system::SMCR, 17).sei();
        if let Some(nops) = nops {
            a.ldi(16, 0x60).ldi(18, 0x40);
            // `out MCUCR, r16` and `out MCUCR, r18`.
            a.word(0xBF05).word(0xBF25);
            (0..nops).for_each(|_| _ = a.nop());
        }
        a.sleep();
        a.halt();
        while a.here() < 0x60 {
            a.nop();
        }
        a.ldi(16, 0).sts(exint::EIMSK, 16).ldi(19, 1).sts(0x0201, 19).reti();
    });
    mcu.volts_set(5.0);
    low_supply_allow(&mut mcu);
    mcu
}

/// A driver on PD2, INT0, which it holds high.
fn int0(mcu: &mut Standalone) -> DriverId {
    let pd2 = mcu.pad("PD2").unwrap();
    let mut switch = mcu.sim.component_build("SW1", None).on(mcu.rails);
    let driver = switch.driver_add(pd2, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::High);
    driver
}

/// A crystal of 16 MHz and the detector at `bodlevel`, with a start-up time of
/// 16K CK, 1.024 ms.
fn on_crystal(device: &'static Device, bodlevel: u8) -> Board {
    crystal_for(device, 16_000_000).params(Param::Typical).fuse("BODLEVEL", bodlevel)
}

fn smcr(mode: Mode) -> u8 {
    (mode.code() as u8) << 1 | 1
}

/// Whether a drop of VCC resets the chip in the sleep mode `mode`, which it
/// goes to `nops` cycles after it set BODS, if it did.
fn resets_in(device: &'static Device, mode: Mode, nops: Option<u32>) -> bool {
    let mut mcu = sleeper(on_crystal(device, AT_2V7), smcr(mode), nops);
    int0(&mut mcu);
    assert!(!held_at(&mut mcu, 5.0, us(100)));
    assert!(mcu.cpu.sleeping);
    held_at(&mut mcu, 2.0, us(100))
}

/// DS40002061B table 10-1 and DS40002065A table 10-1, "Software BOD Disable":
/// in power-down, power-save, standby and extended standby mode, and not in
/// idle or ADC noise reduction mode.
#[test]
fn bods_turns_the_detector_off_in_the_modes_that_stop_the_main_clock() {
    for device in [atmega328p::device(), atmega168p::device()] {
        for mode in [Mode::PowerDown, Mode::PowerSave, Mode::Standby, Mode::ExtendedStandby] {
            assert!(!resets_in(device, mode, Some(0)), "{} {mode:?}", device.name);
            assert!(resets_in(device, mode, None), "{} {mode:?}, without BODS", device.name);
        }
        for mode in [Mode::Idle, Mode::AdcNoiseReduction] {
            assert!(resets_in(device, mode, Some(0)), "{} {mode:?}", device.name);
        }
    }
}

/// DS40002061B section 10.11.2: "A sleep instruction must be executed while
/// BODS is active in order to turn off the BOD for the actual sleep mode",
/// which is for three cycles.
#[test]
fn a_sleep_after_bods_has_cleared_leaves_the_detector_on() {
    let device = atmega328p::device();
    assert!(!resets_in(device, Mode::PowerDown, Some(2)));
    assert!(resets_in(device, Mode::PowerDown, Some(3)));
}

/// DS40002061B section 10.2: "Upon wake-up from sleep, BOD is automatically
/// enabled again. This ensures safe operation in case the VCC level has dropped
/// during the sleep period." So the handler does not run.
#[test]
fn a_chip_that_wakes_on_too_low_a_supply_is_reset() {
    let mut mcu = sleeper(on_crystal(atmega328p::device(), AT_2V7), smcr(Mode::Standby), Some(0));
    let pin = int0(&mut mcu);
    assert!(!held_at(&mut mcu, 5.0, us(100)));
    // High enough that INT0 has a level, and too low for the detector.
    assert!(!held_at(&mut mcu, 2.5, us(100)));
    mcu.drive(pin, Drive::Low);
    assert!(!held_at(&mut mcu, 2.5, us(59)));
    assert!(held_at(&mut mcu, 2.5, us(5)));
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF | MCUSR_BORF);
    assert_eq!(mcu.mem.peek(0x0201), Some(0));
}

/// A drop that is over before the chip wakes does nothing, and one after it has
/// woken resets the chip, as the detector is on again.
#[test]
fn the_detector_is_on_again_after_the_sleep() {
    let mut mcu = sleeper(on_crystal(atmega328p::device(), AT_2V7), smcr(Mode::Standby), Some(0));
    let pin = int0(&mut mcu);
    assert!(!held_at(&mut mcu, 5.0, us(100)));
    assert!(!held_at(&mut mcu, 2.5, us(100)));
    assert!(!held_at(&mut mcu, 5.0, us(100)));
    mcu.drive(pin, Drive::Low);
    assert!(!held_at(&mut mcu, 5.0, us(100)));
    assert_eq!((mcu.mem.peek(0x0201), mcusr(&mut mcu)), (Some(1), MCUSR_PORF));
    assert!(held_at(&mut mcu, 2.5, us(10)));
}

/// BODS turns off the brown-out detector alone. A drop below VPOT is a power-on
/// reset in every sleep mode: DS40002061B section 11.3, "The POR is activated
/// whenever VCC is below the detection level."
#[test]
fn a_drop_below_vpot_resets_a_chip_that_sleeps_with_the_detector_off() {
    let board = on_crystal(atmega328p::device(), AT_2V7);
    let mut mcu = sleeper(board, smcr(Mode::PowerDown), Some(0));
    int0(&mut mcu);
    assert!(!held_at(&mut mcu, 5.0, us(100)));
    assert!(!held_at(&mut mcu, 1.5, us(100)));
    assert!(held_at(&mut mcu, 1.0, us(100)));
    assert!(!held_at(&mut mcu, 5.0, us(1100)));
    assert_eq!((runs(&mcu), mcusr(&mut mcu)), (Some(2), MCUSR_PORF));
}

/// How long the chip on `board` takes from INT0 falling to the handler.
fn wake_up(board: Board, mode: Mode, nops: Option<u32>) -> Time {
    let mut mcu = sleeper(board, smcr(mode), nops);
    let pin = int0(&mut mcu);
    assert!(!held_at(&mut mcu, 5.0, us(100)));
    mcu.drive(pin, Drive::Low);
    let fell = mcu.sim.now();
    step_to(&mut mcu, 0x60);
    mcu.now() - fell
}

/// DS40002061B section 10.2: "When the BOD has been disabled, the wake-up time
/// from sleep mode will be approximately 60 µs". From standby mode it is six
/// cycles otherwise, 375 ns. A start-up time of 16K CK, 1.024 ms, is longer
/// already. With the detector disabled by the fuses, there is none to wait for.
#[test]
fn a_chip_with_its_detector_off_takes_60_us_to_wake() {
    let device = atmega328p::device();
    let longer = |bodlevel, mode| {
        let board = on_crystal(device, bodlevel);
        wake_up(board.clone(), mode, Some(0)) - wake_up(board, mode, None)
    };
    assert_eq!(longer(AT_2V7, Mode::Standby), us(60) - Time::from_ns(375));
    assert_eq!(longer(AT_2V7, Mode::PowerDown), Time::ZERO);
    assert_eq!(longer(0b111, Mode::Standby), Time::ZERO);
}
