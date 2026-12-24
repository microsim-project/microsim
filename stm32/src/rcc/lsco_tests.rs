//! Tests of LSCO on whole chips, whose registers the test reads and writes, as
//! a debugger would. PA2 carries it: table 12 of DS13867 rev 4 and DS12232
//! rev 5.
//!
//! Those of Standby are with the others of that mode, in `pwr`.

use microsim_arm::mcu::Standalone;
use microsim_core::Fault;
use microsim_core::param::Param;
use microsim_core::sim::net::{Level, Wave};
use microsim_loader::Segment;

use super::*;
use crate::testing::place_crystal;
use crate::{Config, Description, stm32c031, stm32g071};

const RCC: u32 = 0x4002_1000;
const RCC_IOPENR: u32 = RCC + 0x34;
const RCC_APBENR1: u32 = RCC + 0x3C;
const RCC_CSR1: u32 = RCC + CSR1;
const RCC_CSR2: u32 = RCC + CSR2;
const PWR_CR1: u32 = 0x4000_7000;
const GPIOA_MODER: u32 = 0x5000_0000;
const GPIOA_PUPDR: u32 = GPIOA_MODER + 0x0C;
const GPIOA_IDR: u32 = GPIOA_MODER + 0x10;
const GPIOA_ODR: u32 = GPIOA_MODER + 0x14;
const EXTI_RTSR1: u32 = 0x4002_1800;
const EXTI_IMR1: u32 = 0x4002_1880;

/// `b .`
const LOOP: &[u32] = &[0xE7FE_E7FE];

/// Waits in a loop while the first word of the SRAM is 0, then sets SLEEPDEEP
/// in the SCR and sleeps: `movs r2, #0x20`, `lsls r2, #24`, `ldr r1, [r2]`,
/// `cmp r1, #0`, `beq` to the load, `ldr r0, =0xE000ED10`, `movs r1, #4`,
/// `str r1, [r0]`, `wfi`, `b` to the WFI.
const DEEP_SLEEP: &[u32] =
    &[0x0612_2220, 0x2900_6811, 0x4802_D0FC, 0x6001_2104, 0xE7FD_BF30, 0xE000_ED10];
/// The word it waits for.
const GO: u32 = 0x2000_0000;

const LSI: Option<u64> = Some(32_000);
const LSE: Option<u64> = Some(32_768);

const fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// Both chips.
fn devices() -> [&'static Description; 2] {
    [stm32c031::device(), stm32g071::device()]
}

/// `device` running the instructions of `code`, two to a word, with GPIOA's
/// clock on. The pins are in analog mode, as after reset.
fn running(device: &'static Description, code: &[u32]) -> Standalone {
    let config = Config::new(device).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    // The stack's top and the reset vector.
    let words = [&[0x2000_0400, 0x0800_0009], code].concat();
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    set(&mut mcu, RCC_IOPENR, 1);
    // PWREN and DBP, for the G0's RCC_BDCR.
    set(&mut mcu, RCC_APBENR1, 1 << 28);
    if device.name == stm32g071::device().name {
        set(&mut mcu, PWR_CR1, 1 << 8);
    }
    mcu
}

/// [`running`] an endless loop, with the LSI on and ready.
fn with_lsi(device: &'static Description) -> Standalone {
    let mut mcu = running(device, LOOP);
    set(&mut mcu, RCC_CSR2, LSION);
    wait(&mut mcu, us(200));
    mcu
}

/// [`with_lsi`], with the LSE on and ready too.
fn with_both(device: &'static Description) -> Standalone {
    let mut mcu = with_lsi(device);
    place_crystal(&mut mcu, ["PC14", "PC15"], 32_768, us(100));
    set(&mut mcu, RCC_CSR1, LSEON);
    wait(&mut mcu, Time::from_ms(200));
    assert_ne!(read(&mut mcu, RCC_CSR1) & LSERDY, 0);
    mcu
}

#[track_caller]
fn read(mcu: &mut Standalone, address: u32) -> u32 {
    mcu.read(address, Size::Word).unwrap()
}

fn modify(mcu: &mut Standalone, address: u32, clear: u32, set: u32) -> Result<(), Fault> {
    let old = mcu.read(address, Size::Word)?;
    mcu.write(address, Size::Word, old & !clear | set)
}

#[track_caller]
fn set(mcu: &mut Standalone, address: u32, bits: u32) {
    modify(mcu, address, 0, bits).unwrap();
}

#[track_caller]
fn clear(mcu: &mut Standalone, address: u32, bits: u32) {
    modify(mcu, address, bits, 0).unwrap();
}

/// Check that a change of a register is a fault that says `what`.
#[track_caller]
fn refuses(mcu: &mut Standalone, address: u32, clear: u32, set: u32, what: &str) {
    let fault = modify(mcu, address, clear, set).unwrap_err().to_string();
    assert!(fault.contains(what), "{fault}");
}

/// Let `time` pass.
#[track_caller]
fn wait(mcu: &mut Standalone, time: Time) {
    let until = mcu.now() + time;
    mcu.advance_to(until).unwrap();
}

fn wave(mcu: &Standalone) -> Wave {
    mcu.nets().wave(mcu.pad("PA2").unwrap())
}

/// The frequency on PA2, if it carries a clock.
fn hz(mcu: &Standalone) -> Option<u64> {
    let clock = wave(mcu).clock()?;
    assert_eq!(clock.divider(), 1);
    Some(clock.frequency().as_hz())
}

/// LSCOSEL selects the LSI at 0 and the LSE at 1, and LSCOEN puts it on PA2.
///
/// RM0490 rev 6 section 6.4.22 and RM0444 rev 6 section 5.4.23.
#[test]
fn lscosel_selects_the_clock_on_pa2() {
    for device in devices() {
        let mut mcu = with_both(device);
        assert_eq!(wave(&mcu), Wave::Steady(Level::Floating));
        set(&mut mcu, RCC_CSR1, LSCOEN);
        wait(&mut mcu, us(100));
        assert_eq!(hz(&mcu), LSI, "{}", device.name);
        set(&mut mcu, RCC_CSR1, LSCOSEL);
        wait(&mut mcu, us(100));
        assert_eq!(hz(&mcu), LSE, "{}", device.name);
        assert_eq!(read(&mut mcu, RCC_CSR1) & (LSCOEN | LSCOSEL), LSCOEN | LSCOSEL);
        clear(&mut mcu, RCC_CSR1, LSCOEN);
        wait(&mut mcu, us(1));
        assert_eq!(wave(&mcu), Wave::Steady(Level::Floating), "{}", device.name);
    }
}

/// LSCO has the pin in any mode in which the port leaves it alone.
///
/// Sources disagree. RM0490 rev 6 section 6.2.13 has the port "programmed in
/// alternate function mode". Section 8.3.1 of it has additional functions work
/// "regardless of the GPIOx_MODER register setting", and DS13867 rev 4 table 12
/// and RM0444 rev 6 section 5.2.15 have LSCO as one.
#[test]
fn lsco_has_its_pin_in_input_and_in_analog_mode() {
    for device in devices() {
        for moder in [0b00, 0b11] {
            let mut mcu = with_lsi(device);
            modify(&mut mcu, GPIOA_MODER, 0b11 << 4, moder << 4).unwrap();
            set(&mut mcu, RCC_CSR1, LSCOEN);
            wait(&mut mcu, us(100));
            assert_eq!(hz(&mcu), LSI, "{} {moder:#b}", device.name);
        }
    }
}

/// A port that drives or pulls the pin has no part in the documents' LSCO.
#[test]
fn lsco_on_a_pin_that_the_port_drives_or_pulls_is_refused() {
    let what = "LSCO (LSCOEN) while a GPIO port drives or pulls its pin";
    let mut mcu = with_lsi(stm32c031::device());
    modify(&mut mcu, GPIOA_MODER, 0b11 << 4, 0b01 << 4).unwrap();
    refuses(&mut mcu, RCC_CSR1, 0, LSCOEN, what);
    let mut mcu = with_lsi(stm32c031::device());
    modify(&mut mcu, GPIOA_MODER, 0b11 << 4, 0).unwrap();
    set(&mut mcu, GPIOA_PUPDR, 0b01 << 4);
    refuses(&mut mcu, RCC_CSR1, 0, LSCOEN, what);
}

/// The port leaves the pin alone while LSCO is on, and has it back after.
#[test]
fn a_change_of_the_pin_while_lsco_is_on_is_refused() {
    let mut mcu = with_lsi(stm32c031::device());
    set(&mut mcu, RCC_CSR1, LSCOEN);
    // Another pin is free.
    clear(&mut mcu, GPIOA_MODER, 0b11);
    clear(&mut mcu, RCC_CSR1, LSCOEN);
    clear(&mut mcu, GPIOA_MODER, 0b11 << 4);
    set(&mut mcu, RCC_CSR1, LSCOEN);
    let what = "a change of a GPIO pin that LSCO has while it is on";
    refuses(&mut mcu, GPIOA_MODER, 0, 0b01 << 4, what);
}

/// The pin's input buffer is off, so an EXTI line cannot see the clock.
///
/// RM0444 rev 6 section 5.2.15.
#[test]
fn an_exti_line_on_the_pin_is_refused() {
    let mut mcu = with_lsi(stm32g071::device());
    clear(&mut mcu, GPIOA_MODER, 0b11 << 4);
    set(&mut mcu, RCC_CSR1, LSCOEN);
    let result = modify(&mut mcu, EXTI_RTSR1, 0, 1 << 2)
        .and_then(|()| modify(&mut mcu, EXTI_IMR1, 0, 1 << 2))
        .and_then(|()| mcu.advance_to(mcu.now() + us(100)).map(drop));
    let fault = result.unwrap_err().to_string();
    assert!(fault.contains("an EXTI line on a pin that LSCO has while it is on"), "{fault}");
}

/// On the C0 the input data register reads the pin as 0, and no finding comes
/// of it, as RM0444 rev 6 section 5.2.15 has it for the G0: "When this
/// additional function is activated on a GPIO, its input buffer is disabled by
/// hardware." RM0490 does not say.
#[test]
fn the_c0s_pin_reads_as_0() {
    let mut mcu = with_lsi(stm32c031::device());
    clear(&mut mcu, GPIOA_MODER, 0b11 << 4);
    set(&mut mcu, RCC_CSR1, LSCOEN);
    let mut was_high = false;
    for _ in 0..20 {
        wait(&mut mcu, us(7));
        was_high |= mcu.nets().level_at(mcu.pad("PA2").unwrap(), mcu.now()) == Level::High;
        assert_eq!(read(&mut mcu, GPIOA_IDR) & 1 << 2, 0);
    }
    assert!(was_high, "the pin was high at some of them");
}

/// A revision B STM32G071 on a NUCLEO-G071RB has GPIOA_IDR bit 2 follow LSCO
/// in input mode, against RM0444 rev 6 section 5.2.15's "its input buffer is
/// disabled by hardware".
#[test]
fn the_g0s_pin_reads_the_clock() {
    let mut mcu = with_lsi(stm32g071::device());
    clear(&mut mcu, GPIOA_MODER, 0b11 << 4);
    set(&mut mcu, RCC_CSR1, LSCOEN);
    let mut read_high = false;
    for _ in 0..20 {
        wait(&mut mcu, us(7));
        let high = mcu.nets().level_at(mcu.pad("PA2").unwrap(), mcu.now()) == Level::High;
        assert_eq!(read(&mut mcu, GPIOA_IDR) & 1 << 2 != 0, high);
        read_high |= high;
    }
    assert!(read_high, "the pin was high at some of them");
}

/// A revision B STM32G071 on a NUCLEO-G071RB has LSCO on PA2, or PA2 low
/// without its clock, with the port in input mode with either pull, in output
/// mode driving high or low, in analog mode and on AF0. RM0444 rev 6 section
/// 5.2.15 does not say. The port has the pin back as LSCO goes off.
#[test]
fn the_g0s_port_does_not_act_on_lscos_pin() {
    let setups =
        [(0b00, 0b01, 0), (0b00, 0b10, 0), (0b01, 0, 1), (0b01, 0, 0), (0b11, 0, 0), (0b10, 0, 0)];
    for (moder, pupdr, odr) in setups {
        let mut mcu = running(stm32g071::device(), LOOP);
        modify(&mut mcu, GPIOA_MODER, 0b11 << 4, moder << 4).unwrap();
        modify(&mut mcu, GPIOA_PUPDR, 0b11 << 4, pupdr << 4).unwrap();
        modify(&mut mcu, GPIOA_ODR, 1 << 2, odr << 2).unwrap();
        set(&mut mcu, RCC_CSR1, LSCOEN);
        wait(&mut mcu, us(100));
        assert_eq!(wave(&mcu), Wave::Steady(Level::Low), "{moder:#b} {pupdr:#b} {odr}");
        set(&mut mcu, RCC_CSR2, LSION);
        wait(&mut mcu, us(200));
        assert_eq!(hz(&mcu), LSI, "{moder:#b} {pupdr:#b} {odr}");
        // Changes of the setup are free too.
        modify(&mut mcu, GPIOA_MODER, 0b11 << 4, 0b01 << 4).unwrap();
        modify(&mut mcu, GPIOA_ODR, 0, 1 << 2).unwrap();
        wait(&mut mcu, us(100));
        assert_eq!(hz(&mcu), LSI, "{moder:#b} {pupdr:#b} {odr}");
        clear(&mut mcu, RCC_CSR1, LSCOEN);
        wait(&mut mcu, us(100));
        assert_eq!(wave(&mcu), Wave::Steady(Level::High), "the port drives it again");
    }
}

/// LSCO needs its clock on the C0: RM0490 does not say what the pin does
/// without one.
#[test]
fn lsco_of_a_clock_that_is_off_is_refused_on_the_c0() {
    let what = "the clock output LSCO (LSCOEN) of a clock that is off";
    let mut mcu = running(stm32c031::device(), LOOP);
    refuses(&mut mcu, RCC_CSR1, 0, LSCOEN, what);
    let mut mcu = with_lsi(stm32c031::device());
    // The bit alone does nothing.
    set(&mut mcu, RCC_CSR1, LSCOSEL);
    refuses(&mut mcu, RCC_CSR1, 0, LSCOEN, what);
}

#[test]
fn stopping_the_clock_that_lsco_puts_out_is_refused_on_the_c0() {
    let what = "the clock output LSCO (LSCOEN) of a clock that is off";
    let mut mcu = with_lsi(stm32c031::device());
    set(&mut mcu, RCC_CSR1, LSCOEN);
    refuses(&mut mcu, RCC_CSR2, LSION, 0, what);
    let mut mcu = with_both(stm32c031::device());
    set(&mut mcu, RCC_CSR1, LSCOEN | LSCOSEL);
    // The LSI is free to stop.
    clear(&mut mcu, RCC_CSR2, LSION);
    refuses(&mut mcu, RCC_CSR1, LSEON, 0, what);
}

/// A revision B STM32G071 on a NUCLEO-G071RB drives PA2 low with LSCOSEL at
/// the LSI and LSION clear, which LSCO does not set. Setting LSION puts the LSI
/// on the pin, and clearing it stops the LSI and takes it off the pin. RM0444
/// rev 6 section 5.2.15 says neither.
#[test]
fn the_g0s_lsco_of_a_clock_that_is_off_is_low() {
    let mut mcu = running(stm32g071::device(), LOOP);
    set(&mut mcu, RCC_CSR1, LSCOEN);
    wait(&mut mcu, us(1_000));
    assert_eq!(wave(&mcu), Wave::Steady(Level::Low));
    assert_eq!(read(&mut mcu, RCC_CSR2) & (LSION | LSIRDY), 0);
    set(&mut mcu, RCC_CSR2, LSION);
    wait(&mut mcu, us(200));
    assert_eq!(hz(&mcu), LSI);
    clear(&mut mcu, RCC_CSR2, LSION);
    wait(&mut mcu, us(100));
    assert_eq!(wave(&mcu), Wave::Steady(Level::Low));
    assert_eq!(read(&mut mcu, RCC_CSR2) & LSIRDY, 0);
    // The LSE alike, which the board was not tried with.
    let mut mcu = with_both(stm32g071::device());
    set(&mut mcu, RCC_CSR1, LSCOEN | LSCOSEL);
    wait(&mut mcu, us(100));
    assert_eq!(hz(&mcu), LSE);
    clear(&mut mcu, RCC_CSR1, LSEON);
    wait(&mut mcu, us(100));
    assert_eq!(wave(&mcu), Wave::Steady(Level::Low));
}

/// On the C0, a change of the clock lets the high half it falls into end. The
/// low half after it has any length, as the two clocks have nothing to do with
/// each other.
#[test]
fn a_change_of_the_c0s_clock_cuts_no_high_pulse_short() {
    let mut mcu = with_both(stm32c031::device());
    set(&mut mcu, RCC_CSR1, LSCOEN);
    let from = mcu.now();
    for change in 0..20 {
        wait(&mut mcu, us(303));
        modify(&mut mcu, RCC_CSR1, LSCOSEL, (change % 2) * LSCOSEL).unwrap();
    }
    let pin = mcu.pad("PA2").unwrap();
    let changes: Vec<_> = mcu.nets().changes_in(pin, from..mcu.now()).collect();
    let highs = changes.windows(2).filter(|pair| pair[0].to == Level::High);
    let lengths: Vec<_> = highs.map(|pair| pair[1].time - pair[0].time).collect();
    assert!(lengths.len() > 180, "about ten in each of the 20 stretches");
    // Half a period of the LSE is 15.26 µs, and of the LSI 15.63 µs.
    let halves = Time::from_ns(15_258)..=Time::from_ns(15_626);
    assert!(lengths.iter().all(|length| halves.contains(length)), "{lengths:?}");
}

/// A revision B STM32G071 on a NUCLEO-G071RB changes LSCO to the LSE at once,
/// in the middle of a high half of the LSI. To the LSI it holds PA2 low for one
/// to two periods of the LSI: the model until its second rising edge.
#[test]
fn the_g0s_lsco_changes_to_the_lse_at_once_and_waits_for_the_lsi() {
    let mut mcu = with_both(stm32g071::device());
    let pin = mcu.pad("PA2").unwrap();
    set(&mut mcu, RCC_CSR1, LSCOEN);
    wait(&mut mcu, us(100));
    while mcu.nets().level(pin) != Level::High {
        wait(&mut mcu, us(1));
    }
    wait(&mut mcu, us(5));
    set(&mut mcu, RCC_CSR1, LSCOSEL);
    wait(&mut mcu, Time::from_ns(100));
    assert_eq!(hz(&mcu), LSE);
    wait(&mut mcu, us(200));
    let from = mcu.now();
    clear(&mut mcu, RCC_CSR1, LSCOSEL);
    wait(&mut mcu, us(200));
    assert_eq!(hz(&mcu), LSI);
    let changes: Vec<_> = mcu.nets().changes_in(pin, from..mcu.now()).collect();
    let first = changes.iter().position(|change| change.to == Level::High).unwrap();
    assert!(changes[..first].iter().all(|change| change.to == Level::Low));
    let period = Time::from_ns(31_250);
    let wait = changes[first].time - from;
    assert!((period..=period + period).contains(&wait), "{wait:?}");
}

/// RM0490 rev 6 section 6.2.13: "This function remains available in Stop
/// mode", and RM0444 rev 6 section 5.2.15 of the G0's Stop 0.
#[test]
fn lsco_goes_on_in_stop_mode() {
    for device in devices() {
        let mut mcu = running(device, DEEP_SLEEP);
        set(&mut mcu, RCC_CSR2, LSION);
        wait(&mut mcu, us(200));
        set(&mut mcu, RCC_CSR1, LSCOEN);
        wait(&mut mcu, us(100));
        mcu.write(GO, Size::Word, 1).unwrap();
        wait(&mut mcu, us(100));
        let from = mcu.now();
        wait(&mut mcu, us(1_000));
        let gated = mcu.chip.shared::<Shared>().stopped.unwrap();
        assert!(!mcu.chip.domains().running(gated), "the chip is in Stop mode");
        assert_eq!(hz(&mcu), LSI, "{}", device.name);
        let changes = mcu.nets().changes_in(mcu.pad("PA2").unwrap(), from..mcu.now());
        assert!((63..=65).contains(&changes.count()), "32 periods in 1 ms");
    }
}

/// RM0490 rev 6 section 6.4.22 and RM0444 rev 6 section 5.4.23: LSCOEN and
/// LSCOSEL "are only reset upon RTC domain power-on reset".
#[test]
fn a_system_reset_keeps_lsco_on() {
    for device in devices() {
        let mut mcu = with_both(device);
        set(&mut mcu, RCC_CSR1, LSCOEN | LSCOSEL);
        wait(&mut mcu, us(100));
        mcu.reset(Reset::External).unwrap();
        wait(&mut mcu, us(100));
        assert_eq!(hz(&mcu), LSE, "{}", device.name);
        assert_eq!(read(&mut mcu, RCC_CSR1) & (LSCOEN | LSCOSEL), LSCOEN | LSCOSEL);
        set(&mut mcu, RCC_IOPENR, 1);
        // The C0's port may not change the pin, which the G0's may.
        if device.name == stm32c031::device().name {
            let what = "a change of a GPIO pin that LSCO has while it is on";
            refuses(&mut mcu, GPIOA_MODER, 0b11 << 4, 0b01 << 4, what);
        } else {
            set(&mut mcu, GPIOA_MODER, 0b01 << 4);
            wait(&mut mcu, us(100));
            assert_eq!(hz(&mcu), LSE);
        }
    }
}

/// A system reset clears LSION (RM0490 rev 6 section 6.4.23), which leaves LSCO
/// without its clock until the firmware sets it again.
#[test]
fn a_system_reset_stops_the_lsi_on_lsco() {
    for device in devices() {
        let mut mcu = with_lsi(device);
        set(&mut mcu, RCC_CSR1, LSCOEN);
        wait(&mut mcu, us(100));
        mcu.reset(Reset::External).unwrap();
        wait(&mut mcu, us(100));
        // Low on the G0, as without a clock before.
        let idle =
            if device.name == stm32g071::device().name { Level::Low } else { Level::Unknown };
        assert_eq!(wave(&mcu), Wave::Steady(idle), "{}", device.name);
        // Other registers of RCC are free to change.
        set(&mut mcu, RCC_IOPENR, 1);
        set(&mut mcu, RCC_CSR2, LSION);
        wait(&mut mcu, us(200));
        assert_eq!(hz(&mcu), LSI, "{}", device.name);
    }
}

/// RM0490 rev 6 section 6.4.22 and RM0444 rev 6 section 5.4.23.
#[test]
fn a_power_on_reset_switches_lsco_off() {
    for device in devices() {
        let mut mcu = with_lsi(device);
        set(&mut mcu, RCC_CSR1, LSCOEN);
        wait(&mut mcu, us(100));
        mcu.reset(Reset::PowerOn).unwrap();
        wait(&mut mcu, us(100));
        assert_eq!(wave(&mcu), Wave::Steady(Level::Floating), "{}", device.name);
        assert_eq!(read(&mut mcu, RCC_CSR1), 0);
        set(&mut mcu, RCC_IOPENR, 1);
        clear(&mut mcu, GPIOA_MODER, 0b11 << 4);
    }
}

/// The RTC domain's software reset leaves LSCO on.
///
/// RM0490 rev 6 section 6.4.22 and RM0444 rev 6 section 5.4.23: LSCOSEL, LSCOEN
/// and the reset bit "are only reset upon RTC domain power-on reset".
#[test]
fn a_reset_of_the_rtc_domain_keeps_lsco_on() {
    for device in devices() {
        let mut mcu = with_lsi(device);
        set(&mut mcu, RCC_CSR1, LSCOEN);
        set(&mut mcu, RCC_CSR1, RTCRST);
        clear(&mut mcu, RCC_CSR1, RTCRST);
        wait(&mut mcu, us(100));
        assert_eq!(hz(&mcu), LSI, "{}", device.name);
        assert_eq!(read(&mut mcu, RCC_CSR1), LSCOEN);
    }
}
