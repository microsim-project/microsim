//! Wake-up pin tests, on a whole STM32C031 or STM32G071 whose core sleeps
//! while the test drives the pins, and reads and writes registers as a
//! debugger would.
//!
//! No test sets the pins' GPIOs up, so that they are in analog mode, as after
//! reset, unless it says otherwise.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::{Config, stm32c031, stm32g071};

const PWR: u32 = 0x4000_7000;
const RCC_APBRSTR1: u32 = 0x4002_102C;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_APBENR1: u32 = 0x4002_103C;
const GPIOA_MODER: u32 = 0x5000_0000;
const GPIOA_BSRR: u32 = 0x5000_0018;
/// PWREN of RCC_APBENR1 and PWRRST of RCC_APBRSTR1.
const PWR_BIT: u32 = 1 << 28;

/// The wake-up pins of the 48-pin STM32C031, by number. DS13867 rev 4 table 12.
const C031: [(u32, &str); 5] = [(1, "PA0"), (2, "PC13"), (3, "PB6"), (4, "PA2"), (6, "PB5")];
/// Those of the 64-pin STM32G071. DS12232 rev 5 table 12.
const G071: [(u32, &str); 5] = [(1, "PA0"), (2, "PC13"), (4, "PA2"), (5, "PC5"), (6, "PB5")];

struct Bench {
    mcu: Standalone,
}

/// `part`, sleeping in a WFI loop, with PWR's clock enabled.
fn bench(part: &'static Description) -> Bench {
    let elf = thumb_asm!(
        "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
    );
    let mut mcu = Standalone::new(Config::new(part).skip_start_up()).unwrap();
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    let mut b = Bench { mcu };
    b.clock();
    b
}

fn c031(part: &str) -> &'static Description {
    Box::leak(Box::new(stm32c031::part(part).unwrap()))
}

fn g071(part: &str) -> &'static Description {
    Box::leak(Box::new(stm32g071::part(part).unwrap()))
}

/// The 48-pin STM32C031 and the 64-pin STM32G071 with their wake-up pins.
fn both() -> [(&'static Description, [(u32, &'static str); 5]); 2] {
    [(c031("STM32C031C6T"), C031), (g071("STM32G071RBT"), G071)]
}

/// The STM32C031 with PA0 driven to `level`.
fn with_pa0(level: Drive) -> (Bench, DriverId) {
    let mut b = bench(stm32c031::device());
    let pa0 = b.drive("PA0", level);
    (b, pa0)
}

impl Bench {
    /// Enable PWR's clock, which a reset disables.
    fn clock(&mut self) {
        self.mcu.write(RCC_APBENR1, Size::Word, PWR_BIT).unwrap();
    }

    fn drive(&mut self, pin: &str, level: Drive) -> DriverId {
        let part = self.mcu.sim.add_component("bench", None);
        self.mcu.sim.set_rails(part, self.mcu.rails);
        let net = self.mcu.pad(pin).unwrap();
        let driver = self.mcu.nets_mut().add_driver(net, part, Electrical::PLACEHOLDER);
        self.set(driver, level);
        driver
    }

    /// Drive a pin to `level`, and run for a microsecond.
    #[track_caller]
    fn set(&mut self, driver: DriverId, level: Drive) {
        self.mcu.drive(driver, level);
        self.run();
    }

    #[track_caller]
    fn run(&mut self) {
        let end = self.mcu.now() + Time::from_us(1);
        self.mcu.advance_to(end).unwrap();
    }

    #[track_caller]
    fn put(&mut self, offset: u32, value: u32) -> &mut Self {
        self.mcu.write(PWR + offset, Size::Word, value).unwrap();
        self
    }

    #[track_caller]
    fn get(&mut self, offset: u32) -> u32 {
        self.mcu.read(PWR + offset, Size::Word).unwrap()
    }

    #[track_caller]
    fn flags(&mut self) -> u32 {
        self.get(reg::SR1)
    }
}

/// Each enabled pin sets its own flag, on the rising edge with WPx clear and
/// on the falling edge with it set, and CWUFx clears it.
///
/// RM0490 rev 6 sections 5.4.3 to 5.4.5 and 5.4.7, and DS13867 rev 4 table
/// 12. RM0444 rev 6 sections 4.4.3 to 4.4.5 and 4.4.7, and DS12232 rev 5
/// table 12.
#[test]
fn each_wake_up_pin_sets_its_flag_on_the_edge_that_its_polarity_selects() {
    for (part, pins) in both() {
        for (number, pin) in pins {
            let (bit, name) = (1 << (number - 1), format!("{} WKUP{number}", part.name));
            for (polarity, idle, active) in
                [(0, Drive::Low, Drive::High), (bit, Drive::High, Drive::Low)]
            {
                let mut b = bench(part);
                let driver = b.drive(pin, idle);
                b.put(reg::CR4, polarity).put(reg::CR3, bit);
                assert_eq!(b.flags(), 0, "{name} enabled");
                b.set(driver, active);
                assert_eq!(b.flags(), bit, "{name} at its active level");
                b.set(driver, idle);
                assert_eq!(b.flags(), bit, "{name} back");
                b.put(reg::SCR, bit);
                assert_eq!(b.flags(), 0, "{name} cleared");
            }
        }
    }
}

/// Both edges of a pulse can come between two accesses.
///
/// RM0490 rev 6 section 5.4.5.
#[test]
fn a_flag_stays_set_after_a_pulse() {
    let (mut b, pa0) = with_pa0(Drive::Low);
    b.put(reg::CR3, 1);
    b.set(pa0, Drive::High);
    b.set(pa0, Drive::Low);
    b.run();
    assert_eq!(b.flags(), 1);
}

/// RM0490 rev 6 section 5.4.3, EWUPx: "When this bit is set, the WKUP1
/// external wake-up pin is enabled".
#[test]
fn a_pin_that_is_not_enabled_sets_no_flag() {
    let (mut b, pa0) = with_pa0(Drive::Low);
    b.drive("PA2", Drive::Low);
    b.put(reg::CR3, 1 << 3);
    b.set(pa0, Drive::High);
    assert_eq!(b.flags(), 0);
    b.set(pa0, Drive::Low);
    b.put(reg::CR3, 1).put(reg::CR3, 0);
    b.set(pa0, Drive::High);
    assert_eq!(b.flags(), 0, "disabled again");
}

/// A flag outlives the enable of its pin: only CWUFx clears it.
///
/// RM0490 rev 6 section 5.4.5, WUF1: "It is cleared by setting the CWUF1 bit
/// of the PWR_SCR register."
#[test]
fn disabling_a_pin_leaves_its_flag() {
    let (mut b, pa0) = with_pa0(Drive::Low);
    b.put(reg::CR3, 1);
    b.set(pa0, Drive::High);
    b.put(reg::CR3, 0);
    assert_eq!(b.flags(), 1);
}

/// Clearing one flag leaves the others.
///
/// RM0490 rev 6 section 5.4.7.
#[test]
fn a_clear_bit_clears_its_own_flag_only() {
    let (mut b, pa0) = with_pa0(Drive::Low);
    let pa2 = b.drive("PA2", Drive::Low);
    b.put(reg::CR3, 0b1001);
    b.set(pa0, Drive::High);
    b.set(pa2, Drive::High);
    assert_eq!(b.flags(), 0b1001);
    b.put(reg::SCR, CSBF | 1);
    assert_eq!(b.flags(), 0b1000);
}

/// Enabling a pin at its active level sets its flag, and so does selecting
/// the level it is at.
///
/// ES0418 rev 6 section 2.2.2, of the STM32G071: "Upon configuring a wakeup
/// pin (WKUPx), the corresponding wakeup flag (WUFx) might spuriously go high
/// depending on the state and configuration of the wakeup pin". On a revision
/// B STM32G071 on a NUCLEO-G071RB, enabling WKUP2 at its active level set WUF2
/// in each of 32 trials, at either polarity, and so did selecting the
/// polarity that PC13 was at. Not settled: ES0568 rev 4, of the STM32C031, has
/// no such erratum. RM0490 rev 6 section 5.4.4 has WP1 at 0 as "High level or
/// rising edge", which the model reads the same way.
#[test]
fn configuring_a_pin_at_its_active_level_sets_its_flag() {
    for (part, _) in both() {
        let mut b = bench(part);
        b.drive("PA0", Drive::High);
        b.put(reg::CR3, 1);
        assert_eq!(b.flags(), 1, "{} enabled", part.name);

        let mut b = bench(part);
        b.drive("PA0", Drive::Low);
        b.put(reg::CR3, 1);
        assert_eq!(b.flags(), 0, "{}", part.name);
        b.put(reg::CR4, 1);
        assert_eq!(b.flags(), 1, "{} polarity changed", part.name);
    }
}

/// A flag that is cleared while its pin stays at the active level stays
/// clear until the next edge.
///
/// ES0418 rev 6 section 2.2.2 has clearing WUFx after the configuration as
/// the workaround for the flag that it set. On a revision B STM32G071 on a
/// NUCLEO-G071RB, WUF2 stayed clear for the 0.5 ms it was read after CWUF2,
/// with PC13 held high.
#[test]
fn a_flag_cleared_at_the_active_level_stays_clear_until_the_next_edge() {
    let (mut b, pa0) = with_pa0(Drive::High);
    b.put(reg::CR3, 1).put(reg::SCR, 1);
    b.run();
    assert_eq!(b.flags(), 0);
    b.put(reg::CR3, 1 | EIWUL);
    assert_eq!(b.flags(), 0, "the pin was enabled already");
    b.set(pa0, Drive::Low);
    assert_eq!(b.flags(), 0);
    b.set(pa0, Drive::High);
    assert_eq!(b.flags(), 1);
}

/// A polarity that changes acts on the level that the pin has by then, not
/// on the one it was enabled at.
///
/// RM0490 rev 6 section 5.4.4.
#[test]
fn a_new_polarity_acts_on_the_level_the_pin_has() {
    let (mut b, pa0) = with_pa0(Drive::Low);
    b.put(reg::CR3, 1);
    b.set(pa0, Drive::High);
    b.put(reg::SCR, 1).put(reg::CR4, 1);
    assert_eq!(b.flags(), 0, "high is not the active level now");
    b.put(reg::CR4, 0);
    assert_eq!(b.flags(), 1);
}

/// A pin at its active low level that is let go reads as low still: the
/// finding says that it floats, and no edge is made up.
#[test]
fn a_low_pin_that_starts_to_float_makes_no_edge() {
    let (mut b, pa0) = with_pa0(Drive::Low);
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.put(reg::CR4, 1).put(reg::CR3, 1).put(reg::SCR, 1);
    b.set(pa0, Drive::HighZ);
    assert_eq!(b.flags(), 0);
}

/// WKUPx is one of the functions that "have priority over the configuration
/// through the standard GPIO registers", so an output's own level sets the
/// flag as well.
///
/// RM0490 rev 6 section 8.3.2.
#[test]
fn a_pin_the_chip_drives_itself_sets_its_flag() {
    let mut b = bench(stm32c031::device());
    b.mcu.write(RCC_IOPENR, Size::Word, 1).unwrap();
    let moder = b.mcu.read(GPIOA_MODER, Size::Word).unwrap();
    b.mcu.write(GPIOA_MODER, Size::Word, moder & !0b11 | 0b01).unwrap();
    b.run();
    b.put(reg::CR3, 1);
    assert_eq!(b.flags(), 0);
    b.mcu.write(GPIOA_BSRR, Size::Word, 1).unwrap();
    b.run();
    assert_eq!(b.flags(), 1);
}

/// WKUP2 is on PC13 where the package has a pin for PC13 alone, and on PA4
/// otherwise.
///
/// DS13867 rev 4 table 12 and DS12232 rev 5 table 12, whose rows of PA4 with
/// WKUP2 are those of the smaller packages. On the STM32G071's, PA4 and PC13
/// share a pin.
#[test]
fn wkup2_is_on_pc13_or_on_pa4_as_the_package_has_it() {
    for (part, pin, other) in [
        (c031("STM32C031C6T"), "PC13", Some("PA4")),
        (c031("STM32C031F6P"), "PA4", None),
        (g071("STM32G071RBT"), "PC13", Some("PA4")),
        (g071("STM32G071KBT"), "PA4", None),
    ] {
        let mut b = bench(part);
        let wkup2 = b.drive(pin, Drive::Low);
        let other = other.map(|other| b.drive(other, Drive::Low));
        b.put(reg::CR3, 0b10);
        if let Some(other) = other {
            b.set(other, Drive::High);
            assert_eq!(b.flags(), 0, "{} by the other pad", part.name);
        }
        b.set(wkup2, Drive::High);
        assert_eq!(b.flags(), 0b10, "{} by {pin}", part.name);
    }
}

/// The 20-pin STM32C031 has no pin for PB5, which carries WKUP6.
///
/// DS13867 rev 4 table 12.
#[test]
fn a_wake_up_pin_without_a_pin_on_the_package_is_refused() {
    let mut b = bench(c031("STM32C031F6P"));
    b.put(reg::CR4, 1 << 5).put(reg::SCR, 1 << 5);
    let refusal = b.mcu.write(PWR + reg::CR3, Size::Word, 1 << 5).unwrap_err().to_string();
    let what = "a wake-up pin enabled in PWR_CR3 that the package has no pin for";
    assert!(refusal.contains(what), "{refusal}");
}

/// A floating pin reads as noise on hardware, and may wake the chip. It is a
/// finding when it is enabled, and when an enabled one is let go.
#[test]
fn a_floating_wake_up_pin_is_a_finding() {
    let floating = |b: &Bench| {
        let ours = b.mcu.sim.findings().iter().filter(|found| found.by == "a wake-up pin");
        ours.map(|found| found.kind).collect::<Vec<_>>()
    };
    let mut b = bench(stm32c031::device());
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.run();
    assert_eq!(floating(&b), []);
    b.put(reg::CR3, 1);
    b.run();
    assert_eq!(floating(&b), [FindingKind::FloatingInput]);

    let (mut b, pa0) = with_pa0(Drive::Low);
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.put(reg::CR3, 1);
    b.run();
    assert_eq!(floating(&b), []);
    b.set(pa0, Drive::HighZ);
    assert_eq!(floating(&b), [FindingKind::FloatingInput], "no access to PWR needed");
}

/// A system reset clears the flags and disables the pins.
///
/// RM0490 rev 6 section 6.1.2: "System reset sets all registers to their
/// reset values", but for RCC_CSR2 and the RTC domain.
#[test]
fn a_system_reset_clears_the_flags_and_disables_the_pins() {
    for cause in [Reset::PowerOn, Reset::External, Reset::Software, Reset::Watchdog] {
        let (mut b, pa0) = with_pa0(Drive::Low);
        b.put(reg::CR3, 1);
        b.set(pa0, Drive::High);
        assert_eq!(b.flags(), 1);
        b.mcu.reset(cause).unwrap();
        b.clock();
        assert_eq!(b.flags(), 0, "{cause:?}");
        b.set(pa0, Drive::Low);
        b.set(pa0, Drive::High);
        assert_eq!(b.flags(), 0, "{cause:?}");
    }
}

/// PWRRST resets PWR_CR1 and PWR_CR2, and leaves alone PWR_CR3, PWR_CR4,
/// PWR_SR1, the pulls and the backup registers.
///
/// RM0490 rev 6 sections 5.4.3 to 5.4.5 and 5.4.8 to 5.4.18: "The register is
/// not reset when exiting Standby mode and with the PWRRST bit of the RCC APB
/// peripheral reset register 1". RM0444 rev 6 sections 4.4.3 to 4.4.5 and
/// 4.4.8 to 4.4.19 say the same.
#[test]
fn pwrrst_leaves_the_registers_that_standby_keeps() {
    for (part, _) in both() {
        let mut b = bench(part);
        let pa0 = b.drive("PA0", Drive::Low);
        b.put(reg::CR3, 1).put(reg::CR4, 1 << 3);
        b.set(pa0, Drive::High);
        let mut kept = vec![(reg::CR3, 1), (reg::CR4, 1 << 3), (reg::SR1, 1)];
        let mut values = vec![(reg::PUCRA, 1 << 5), (reg::PDCRF, 1 << 1)];
        if part.name.starts_with("STM32C0") {
            values.push((reg::BKP3R, 0x1234));
        }
        for &(offset, value) in &values {
            b.put(offset, value);
        }
        kept.extend(values);
        let scales = part.name.starts_with("STM32G0");
        if scales {
            b.put(reg::CR2, CR2_RESET | PVDRT);
        }
        b.put(reg::CR1, CR1_RESET | LPMS_STANDBY);
        b.mcu.write(RCC_APBRSTR1, Size::Word, PWR_BIT).unwrap();
        b.mcu.write(RCC_APBRSTR1, Size::Word, 0).unwrap();
        assert_eq!(b.get(reg::CR1), CR1_RESET, "{}", part.name);
        if scales {
            assert_eq!(b.get(reg::CR2), CR2_RESET, "{}", part.name);
        }
        for (offset, value) in kept {
            assert_eq!(b.get(offset), value, "{} {offset:#x}", part.name);
        }
        b.put(reg::SCR, 1);
        b.set(pa0, Drive::Low);
        b.set(pa0, Drive::High);
        assert_eq!(b.flags(), 1, "{}: the pin is still enabled", part.name);
    }
}
