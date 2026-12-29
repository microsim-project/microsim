//! Standby tests, on a whole STM32C031 that goes into Standby when the test
//! tells it to, and is woken by a wake-up pin, NRST or the watchdog.
//!
//! The firmware drives PA5 high with its first instructions after each reset,
//! so the pin floats while the chip is in Standby. The test sets the
//! peripherals up from outside, as a debugger would.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Element, Level};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::rcc::{IWDGRSTF, PINRSTF, PWRRSTF};
use crate::rtc::{ALRAE, ALRAIE};
use crate::stm32c031::{Config, device};
use crate::testing::in_u1;

pub(super) const PWR: u32 = 0x4000_7000;
pub(super) const IWDG: u32 = 0x4000_3000;
pub(super) const RTC: u32 = 0x4000_2800;
pub(super) const RCC_CR: u32 = 0x4002_1000;
pub(super) const RCC_APBENR1: u32 = 0x4002_103C;
pub(super) const RCC_CSR1: u32 = 0x4002_105C;
pub(super) const RCC_CSR2: u32 = 0x4002_1060;
const EXTI_SWIER1: u32 = 0x4002_1808;
const EXTI_RTSR1: u32 = 0x4002_1800;
const EXTI_IMR1: u32 = 0x4002_1880;
pub(super) const DBG_CR: u32 = 0x4001_5804;
const USART2_CR1: u32 = 0x4000_4400;
const USART2_BRR: u32 = 0x4000_440C;
const I2C1_CR1: u32 = 0x4000_5400;
pub(super) const GPIOA: u32 = 0x5000_0000;

/// RCC_APBENR1's bits: the RTC, USART2, I2C1, DBG and PWR. RM0490 rev 6
/// section 6.4.14.
pub(super) const APB1: u32 = 1 << 10 | 1 << 17 | 1 << 21 | 1 << 27 | 1 << 28;

/// Two words at the ends of the SRAM: the first has the firmware go into
/// Standby.
pub(super) const GO: u32 = 0x2000_0000;
pub(super) const LAST: u32 = 0x2000_2FFC;

/// Drives PA5 high, and goes into deep sleep once the test sets [`GO`].
const FIRMWARE: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        cpsid i
        ldr r0, =0x40021034   @ RCC_IOPENR
        movs r1, #1
        str r1, [r0]
        ldr r0, =0x50000018   @ GPIOA_BSRR
        movs r1, #0x20        @ PA5
        str r1, [r0]
        ldr r0, =0x50000000   @ GPIOA_MODER: PA5 an output
        ldr r1, =0xEBFFF7FF
        str r1, [r0]
        ldr r0, =0x20000000
        ldr r2, =0xE000ED10   @ SCR
        movs r3, #4           @ SLEEPDEEP
        str r3, [r2]
    wait:
        ldr r1, [r0]
        cmp r1, #0
        beq wait
        wfi
        b wait
    "
);

/// `peripheral` refusing something it does not model.
pub(super) fn refused(peripheral: &str, what: &'static str) -> Result<Stop, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: peripheral.into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

pub(super) struct Bench {
    pub mcu: Standalone,
    pub pa0: DriverId,
    pub nrst: DriverId,
}

/// A C031 whose deep sleep is Standby, with PA0 driven low from outside and
/// enabled as WKUP1, and a driver on NRST that lets it go.
fn bench() -> Bench {
    on(Config::new(device()))
}

/// The chip of `config`, set up as that of [`bench`].
pub(super) fn on(config: Config) -> Bench {
    let config = config.params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(FIRMWARE, EM_ARM).unwrap()).unwrap();
    let part = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(part, mcu.rails);
    let [pa0, nrst] = ["PA0", "PF2"].map(|pin| {
        let net = mcu.pad(pin).unwrap();
        mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER)
    });
    mcu.drive(pa0, Drive::Low);
    let mut b = Bench { mcu, pa0, nrst };
    b.after(Time::from_us(10)).set(RCC_APBENR1, APB1);
    b.set(PWR + reg::CR1, CR1_RESET | LPMS_STANDBY).set(PWR + reg::CR3, EIWUL | 1);
    b
}

impl Bench {
    pub fn read(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    pub fn set(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    pub fn run(&mut self, time: Time) -> Result<Stop, Fault> {
        let end = self.mcu.sim.now() + time;
        self.mcu.advance_to(end)
    }

    pub fn after(&mut self, time: Time) -> &mut Self {
        assert_eq!(self.run(time), Ok(Stop::Deadline));
        self
    }

    /// Have the firmware go into Standby, and run for 10 µs.
    pub fn sleep(&mut self) -> Result<Stop, Fault> {
        self.set(GO, 1).run(Time::from_us(10))
    }

    #[track_caller]
    pub fn standby(&mut self) -> &mut Self {
        assert_eq!(self.sleep(), Ok(Stop::Deadline));
        assert!(self.off(), "the chip is in Standby");
        self
    }

    pub fn level(&self, pin: &str) -> Level {
        self.mcu.nets().level(self.mcu.pad(pin).unwrap())
    }

    /// Whether PA5 is let go: the firmware does not run.
    pub fn off(&self) -> bool {
        self.level("PA5") == Level::Floating
    }

    /// Raise PA0, and return when it rose.
    pub fn press(&mut self) -> Time {
        self.mcu.drive(self.pa0, Drive::High);
        self.mcu.sim.now()
    }

    /// When a pin last went to `level`.
    pub fn went(&self, pin: &str, level: Level) -> Time {
        let history = self.mcu.nets().history(self.mcu.pad(pin).unwrap());
        history.iter().rev().find(|&&(_, to)| to == level).unwrap().0
    }

    /// PWR's register at `offset`, with PWR's clock enabled as a reset leaves
    /// it disabled.
    pub fn pwr(&mut self, offset: u32) -> u32 {
        self.set(RCC_APBENR1, APB1).read(PWR + offset)
    }
}

/// A wake-up pin wakes the chip from Standby in the time that the datasheet
/// gives.
///
/// RM0490 rev 6 table 29. DS13867 rev 4 table 36, tWUSTBY: 23 µs typical and
/// 35 µs at most, "Transiting to Run mode". The firmware's few instructions up
/// to PA5 come on top.
#[test]
fn a_wake_up_pin_wakes_the_chip_in_the_time_the_datasheet_gives() {
    let mut b = bench();
    b.standby().after(Time::from_ms(5));
    assert!(b.off(), "nothing woke the chip");
    let pressed = b.press();
    b.after(Time::from_us(50));
    let took = b.went("PA5", Level::High) - pressed;
    assert!((Time::from_us(23)..=Time::from_us(35)).contains(&took), "{took:?}");
}

/// tWUSTBY is a parameter of the chip.
///
/// DS13867 rev 4 table 36: at most 35 µs. The firmware's few instructions up to
/// PA5 come on top.
#[test]
fn a_slow_chip_takes_the_longest_time_to_wake() {
    let mut b = on(Config::new(device()).param("tWUSTBY", Param::Maximum).unwrap());
    b.standby().after(Time::from_ms(5));
    let pressed = b.press();
    b.after(Time::from_us(60));
    let took = b.went("PA5", Level::High) - pressed;
    assert!((Time::from_us(35)..=Time::from_us(40)).contains(&took), "{took:?}");
}

/// The chip goes on "in the same way as upon a reset", with its registers at
/// their reset values: HSISYS is HSI48 divided by four again.
///
/// RM0490 rev 6 section 5.3.2 and table 29, HSIDIV 010.
#[test]
fn the_registers_are_as_after_a_reset() {
    let mut b = bench();
    let cr = b.read(RCC_CR);
    b.set(RCC_CR, cr | 1 << 11).set(GPIOA + 0x0C, 1 << 4).set(DBG_CR, 1 << 1);
    b.set(RCC_CSR1, 1 << 15 | 0b10 << 8);
    b.standby().press();
    b.after(Time::from_us(50));
    assert_eq!(b.read(RCC_CR), cr);
    assert_eq!(b.read(GPIOA + 0x0C), 0x2400_0000, "GPIOA_PUPDR");
    assert_eq!(b.pwr(reg::CR1), CR1_RESET);
    assert_eq!(b.read(DBG_CR), 0);
    assert_eq!(b.read(RCC_CSR1), 0, "the RTC has no supply");
}

/// RM0490 rev 6 section 5.3.2: "the SRAM and register contents lost".
#[test]
fn the_sram_is_lost() {
    let mut b = bench();
    b.set(LAST, 0x1234_5678).standby().press();
    b.after(Time::from_us(50));
    assert_eq!((b.read(GO), b.read(LAST)), (0, 0));
}

/// PWR keeps the wake-up pins, their flags, the pulls and the backup
/// registers, and sets SBF, which CSBF clears.
///
/// RM0490 rev 6 sections 5.4.3 to 5.4.5 and 5.4.7 to 5.4.18.
#[test]
fn pwr_keeps_what_the_manual_says_and_sets_sbf() {
    let mut b = bench();
    let kept = [(reg::CR4, 1 << 3), (reg::PUCRB, 1 << 7), (reg::BKP0R, 0xCAFE)];
    for (offset, value) in kept {
        b.set(PWR + offset, value);
    }
    assert_eq!(b.pwr(reg::SR1), 0);
    b.standby().press();
    b.after(Time::from_us(50));
    assert_eq!(b.pwr(reg::SR1), SBF | 1);
    assert_eq!(b.pwr(reg::CR3), EIWUL | 1);
    for (offset, value) in kept {
        assert_eq!(b.pwr(offset), value, "{offset:#x}");
    }
    b.set(PWR + reg::SCR, CSBF);
    assert_eq!(b.pwr(reg::SR1), 1);
}

/// The chip can go into Standby again after it woke, and wake again.
#[test]
fn the_chip_goes_into_standby_and_wakes_again_and_again() {
    let mut b = bench();
    for round in 0..3 {
        b.standby().press();
        b.after(Time::from_us(50));
        assert!(!b.off(), "round {round}");
        b.mcu.drive(b.pa0, Drive::Low);
        b.after(Time::from_us(1)).set(RCC_APBENR1, APB1).set(PWR + reg::SCR, 1);
        b.set(PWR + reg::CR1, CR1_RESET | LPMS_STANDBY);
    }
}

/// The pins are in analog mode, without the pulls that the debug port's pins
/// have after a reset, until the chip runs again.
///
/// RM0490 rev 6 table 39: "GPIO's are set to analog mode by hardware."
#[test]
fn the_pins_are_let_go_in_standby() {
    let mut b = bench();
    let levels = |b: &Bench| ["PA5", "PA13", "PA14"].map(|pin| b.level(pin));
    assert_eq!(levels(&b), [Level::High, Level::High, Level::Low]);
    b.standby();
    assert_eq!(levels(&b), [Level::Floating; 3]);
    b.press();
    b.after(Time::from_us(50));
    assert_eq!(levels(&b), [Level::High, Level::High, Level::Low]);
}

/// Standby switches LSCO off, as RCC_CSR1 is reset with the RTC domain, which
/// has no supply.
///
/// RM0490 rev 6 sections 6.1.1 and 6.2.13, which has LSCO in Stop mode only.
/// DS13867 rev 4 section 3.9 has it "in all low-power modes".
#[test]
fn standby_switches_lsco_off() {
    const LSCOEN: u32 = 1 << 24;
    let mut b = bench();
    b.set(RCC_CSR2, 1).after(Time::from_us(200)).set(RCC_CSR1, LSCOEN);
    b.after(Time::from_us(100));
    assert!(b.mcu.nets().wave(b.mcu.pad("PA2").unwrap()).clock().is_some());
    b.standby().after(Time::from_us(100));
    assert_eq!(b.level("PA2"), Level::Floating);
    b.press();
    b.after(Time::from_ms(1));
    assert_eq!((b.level("PA2"), b.read(RCC_CSR1)), (Level::Floating, 0));
}

/// PWR's pulls hold the pins in Standby, and as the chip runs again, without a
/// gap. The other pins float in Standby.
///
/// RM0490 rev 6 section 5.3, note 10 of table 27: "This configuration is kept
/// when exiting Standby mode". Table 39: a pull "can individually be enabled
/// through the PWR_PUCRx and PWR_PDCRx registers [...] to keep the I/Os at
/// defined levels".
#[test]
fn the_pulls_of_pwr_hold_the_pins_through_standby() {
    let mut b = bench();
    b.set(PWR + reg::PUCRA, 1 << 6).set(PWR + reg::PDCRB, 1 << 7);
    b.set(PWR + reg::CR3, APC | EIWUL | 1).after(Time::from_us(1));
    let set = b.mcu.sim.now();
    let levels = |b: &Bench| ["PA6", "PB7", "PA7"].map(|pin| b.level(pin));
    b.standby();
    assert_eq!(levels(&b), [Level::High, Level::Low, Level::Floating]);
    b.press();
    b.after(Time::from_us(50));
    assert!(!b.off());
    assert_eq!(levels(&b), [Level::High, Level::Low, Level::Floating]);
    assert!(b.went("PA6", Level::High) < set && b.went("PB7", Level::Low) < set);
    let cr3 = b.pwr(reg::CR3);
    assert_eq!(cr3, APC | EIWUL | 1);
    b.set(PWR + reg::CR3, cr3 & !APC);
    assert_eq!(levels(&b), [Level::Floating; 3]);
}

/// NRST ends the pulls with Standby.
///
/// RM0490 rev 6 section 6.1.2: "System reset sets all registers to their reset
/// values".
#[test]
fn nrst_ends_the_pulls_of_pwr() {
    let mut b = bench();
    b.set(PWR + reg::PUCRA, 1 << 6).set(PWR + reg::CR3, APC | EIWUL).standby();
    assert_eq!(b.level("PA6"), Level::High);
    b.mcu.drive(b.nrst, Drive::Low);
    b.after(Time::from_us(5));
    assert_eq!(b.level("PA6"), Level::Floating);
}

/// A button to ground wakes the chip with no other pull-up than PWR's: the pin
/// does not float as the chip goes into Standby.
///
/// RM0490 rev 6 sections 5.4.3, 5.4.4 and 5.4.8.
#[test]
fn a_button_wakes_the_chip_through_the_pull_up_of_pwr() {
    let mut b = bench();
    b.set(PWR + reg::CR3, 0);
    b.mcu.drive(b.pa0, Drive::HighZ);
    b.set(PWR + reg::PUCRA, 1).set(PWR + reg::CR3, APC).set(PWR + reg::CR4, 1);
    b.after(Time::from_us(1)).set(PWR + reg::CR3, APC | 1);
    b.standby().after(Time::from_ms(1));
    assert!(b.off());
    b.mcu.drive(b.pa0, Drive::Low);
    b.after(Time::from_us(50));
    assert!(!b.off());
    assert_eq!(b.pwr(reg::SR1), SBF | 1);
}

/// NRST keeps its pull-up in Standby. The chip drives it low as it wakes, and
/// lets it go as it starts.
///
/// RM0490 rev 6 section 6.1.2: "Upon power reset or wake-up from Standby or
/// Shutdown mode, the NRST pin is configured as Reset input/output and driven
/// low by the system until it is reconfigured to the expected mode".
#[test]
fn nrst_is_driven_low_while_the_chip_wakes() {
    for mode in [0b01, 0b10, 0b11] {
        let mut b = on(Config::new(device()).option("NRST_MODE", mode));
        b.standby();
        let idle = if mode == 0b10 { Level::Floating } else { Level::High };
        assert_eq!(b.level("PF2"), idle, "{mode:#b}");
        let pressed = b.press();
        b.after(Time::from_us(15));
        assert_eq!(b.level("PF2"), Level::Low, "{mode:#b}");
        assert!(b.went("PF2", Level::Low) - pressed < Time::from_us(1));
        b.after(Time::from_us(30));
        assert_eq!(b.level("PF2"), idle, "{mode:#b}");
        assert!(!b.off(), "{mode:#b}");
    }
}

/// A board that holds NRST low as the chip wakes keeps it in reset, in every
/// mode of the pin.
///
/// RM0490 rev 6 section 6.1.2, as for
/// [`nrst_is_driven_low_while_the_chip_wakes`].
#[test]
fn nrst_held_low_as_the_chip_wakes_holds_it() {
    for mode in [0b01, 0b10, 0b11] {
        let mut b = on(Config::new(device()).option("NRST_MODE", mode));
        b.standby().press();
        b.after(Time::from_us(10));
        b.mcu.drive(b.nrst, Drive::Low);
        b.after(Time::from_us(100));
        assert!(b.off(), "{mode:#b}");
        b.mcu.drive(b.nrst, Drive::HighZ);
        b.after(Time::from_us(5));
        assert!(!b.off(), "{mode:#b}");
        assert_eq!(b.pwr(reg::SR1), SBF | 1, "{mode:#b}: it woke from Standby");
    }
}

/// NRST that a resistor pulls down against the chip's pull-up still reads low
/// as the chip lets it go, and holds the chip.
///
/// RM0490 rev 6 section 6.1.2, as for
/// [`nrst_is_driven_low_while_the_chip_wakes`].
#[test]
fn nrst_pulled_down_as_the_chip_wakes_holds_it() {
    let mut b = on(Config::new(device()).option("NRST_MODE", 0b10));
    let ends = [b.mcu.pad("PF2").unwrap(), b.mcu.rails.gnd];
    let resistance = Resistance::from_ohms(1_000);
    let mut r1 = b.mcu.sim.component_build("R1", None);
    r1.element_add(Element::Resistor { ends, resistance });
    b.standby().press();
    b.after(Time::from_us(100));
    assert!(b.off());
    b.mcu.drive(b.nrst, Drive::High);
    b.after(Time::from_us(5));
    assert!(!b.off());
}

/// NRST wakes the chip with a system reset, which leaves only SBF.
///
/// RM0490 rev 6 section 5.3.2: "The device exits any low-power mode upon
/// external reset on NRST pin." Section 5.4.5, SBF: "It is not cleared by the
/// system reset."
#[test]
fn nrst_wakes_the_chip_with_a_system_reset() {
    let mut b = bench();
    b.set(PWR + reg::BKP0R, 0xCAFE).standby();
    b.mcu.drive(b.nrst, Drive::Low);
    b.after(Time::from_us(100));
    assert!(b.off(), "NRST holds it");
    b.mcu.drive(b.nrst, Drive::HighZ);
    b.after(Time::from_us(10));
    assert!(!b.off());
    assert_eq!(b.pwr(reg::SR1), SBF);
    assert_eq!((b.pwr(reg::CR3), b.pwr(reg::BKP0R)), (CR3_RESET, 0));
    assert_eq!(b.read(RCC_CSR2) >> 25, PINRSTF >> 25);
}

/// As a GPIO pin, PF2 does not wake the chip.
///
/// RM0490 rev 6 section 6.1.2: "The reset function of the pin is not
/// available."
#[test]
fn pf2_as_a_gpio_pin_does_not_wake_the_chip() {
    let mut b = on(Config::new(device()).option("NRST_MODE", 0b10));
    b.standby();
    b.mcu.drive(b.nrst, Drive::Low);
    b.after(Time::from_us(100));
    b.mcu.drive(b.nrst, Drive::HighZ);
    b.after(Time::from_us(100));
    assert!(b.off());
}

/// A power-on reset clears SBF, and no other reset does.
///
/// RM0490 rev 6 section 5.4.5.
#[test]
fn only_a_power_on_reset_clears_sbf() {
    let mut b = bench();
    b.standby().press();
    b.after(Time::from_us(50));
    for cause in [Reset::External, Reset::Software, Reset::Watchdog] {
        b.mcu.reset(cause).unwrap();
        assert_eq!(b.pwr(reg::SR1), SBF, "{cause:?}");
        b.after(Time::from_us(30));
    }
    b.mcu.reset(Reset::PowerOn).unwrap();
    assert_eq!(b.pwr(reg::SR1), 0);
}

/// Leaving Standby clears RCC's reset flags and sets none.
///
/// RM0490 rev 6 section 6.4.23: they are "only reset upon power reset", which
/// leaving Standby is (section 6.1.1). PWRRSTF is for "a BOR or POR/PDR", and
/// PINRSTF for a system reset, neither of which it is.
#[test]
fn leaving_standby_shows_in_no_reset_flag() {
    let mut b = bench();
    assert_eq!(b.read(RCC_CSR2) & (PWRRSTF | PINRSTF), PWRRSTF | PINRSTF);
    b.standby().press();
    b.after(Time::from_us(50));
    assert_eq!(b.read(RCC_CSR2), 0);
}

/// The watchdog counts on in Standby from where it was, on the LSI, and resets
/// the chip.
///
/// RM0490 rev 6 table 27, and section 5.3.2: the chip "exits Sleep, Stop, and
/// Standby modes upon BOR/PDR and IWDG reset". DS13867 rev 4 table 59: 512 ms
/// for a prescaler of 4 and a reload value of 0xFFF, at 32 kHz.
#[test]
fn the_watchdog_runs_on_in_standby_and_wakes_the_chip() {
    let mut b = bench();
    let started = b.mcu.sim.now();
    b.set(IWDG, 0xCCCC).after(Time::from_ms(200)).standby();
    b.after(Time::from_ms(311) - Time::from_us(10));
    assert!(b.off());
    b.after(Time::from_ms(2));
    assert!(!b.off());
    let ran = b.went("PA5", Level::High) - started;
    // The LSI's start-up is 80 µs.
    assert!((Time::from_us(512_080)..Time::from_us(512_200)).contains(&ran), "{ran:?}");
    assert_eq!(b.read(RCC_CSR2) >> 25, (IWDGRSTF | PINRSTF) >> 25);
    assert_eq!(b.pwr(reg::SR1), SBF);
}

/// A wake-up leaves the watchdog running, with its prescaler and its count.
///
/// RM0490 rev 6 section 6.1.1: "Registers outside the VCORE domain (WKUP, IWDG,
/// and Standby/Shutdown mode control) are not impacted."
#[test]
fn the_watchdog_runs_on_after_the_wake_up() {
    let mut b = bench();
    let started = b.mcu.sim.now();
    b.set(IWDG, 0xCCCC).set(IWDG, 0x5555).set(IWDG + 0x04, 1).after(Time::from_ms(2));
    for _ in 0..2 {
        b.standby().press();
        b.after(Time::from_ms(1));
        assert!(!b.off());
        assert_eq!(b.read(IWDG + 0x04), 1);
        b.mcu.drive(b.pa0, Drive::Low);
        b.after(Time::from_us(1)).set(RCC_APBENR1, APB1).set(PWR + reg::SCR, 1);
        b.set(PWR + reg::CR1, CR1_RESET | LPMS_STANDBY);
    }
    // 4096 steps of 8 LSI cycles, but for the few of 4 before the update.
    let end = started + Time::from_ms(1023);
    b.mcu.advance_to(end).unwrap();
    assert_eq!(b.read(RCC_CSR2) & IWDGRSTF, 0);
    b.after(Time::from_ms(2));
    assert_eq!(b.read(RCC_CSR2) & IWDGRSTF, IWDGRSTF);
}

/// A reload or window value that Standby may have reset is refused until it is
/// written again, by a read and a reload of the counter alike.
///
/// Sources disagree. RM0490 rev 6 section 6.1.1: on leaving Standby, the
/// registers of the IWDG "are not impacted". Sections 22.4.3 and 22.4.5:
/// IWDG_RLR and IWDG_WINR are "reset by Standby mode", to 0xFFF.
#[test]
fn the_watchdogs_values_are_in_doubt_after_standby() {
    let reload = "IWDG_RLR as Standby left it, which RM0490 rev 6 sections 6.1.1 and 22.4.3 \
                  disagree on: write it again first";
    let window = "IWDG_WINR as Standby left it, which RM0490 rev 6 sections 6.1.1 and 22.4.5 \
                  disagree on: write it again first";
    for (offset, what) in [(0x08, reload), (0x10, window)] {
        let mut b = bench();
        b.set(IWDG, 0xCCCC).set(IWDG, 0x5555).set(IWDG + offset, 0x7FF).after(Time::from_ms(2));
        assert_eq!(b.read(IWDG + offset), 0x7FF);
        b.standby().press();
        b.after(Time::from_us(50));

        let fault = refused("IWDG", what).map(|_| ());
        assert_eq!(b.mcu.read(IWDG + offset, Size::Word).map(|_| ()), fault);
        assert_eq!(b.mcu.write(IWDG, Size::Word, 0xAAAA), fault);
        if offset == 0x08 {
            // A new window reloads the counter too.
            b.set(IWDG, 0x5555);
            assert_eq!(b.mcu.write(IWDG + 0x10, Size::Word, 0xFFE), fault);
        }

        b.set(IWDG, 0x5555).set(IWDG + offset, 0xFFF).after(Time::from_ms(2));
        assert_eq!(b.read(IWDG + offset), 0xFFF);
        b.set(IWDG, 0xAAAA);
    }
}

/// Standby forgets the key that unlocks the watchdog's registers.
///
/// RM0490 rev 6 section 22.4.1: IWDG_KR is "reset by Standby mode".
#[test]
fn standby_locks_the_watchdogs_registers() {
    let mut b = bench();
    b.set(IWDG, 0xCCCC).after(Time::from_ms(1)).set(IWDG, 0x5555).standby().press();
    b.after(Time::from_us(50)).set(IWDG + 0x04, 1).after(Time::from_ms(2));
    assert_eq!(b.read(IWDG + 0x04), 0);
}

/// Going into Standby or Stop mode while a register of the watchdog is being
/// updated is refused.
///
/// RM0490 rev 6 section 22.4.4: it is "not necessary to wait until RVU or PVU
/// or WVU is reset before continuing code execution except in case of
/// low-power mode entry".
#[test]
fn deep_sleep_during_an_update_of_the_watchdog_is_refused() {
    for cr1 in [CR1_RESET, CR1_RESET | LPMS_STANDBY] {
        let mut b = bench();
        b.set(PWR + reg::CR1, cr1);
        b.set(IWDG, 0xCCCC).set(IWDG, 0x5555).set(IWDG + 0x08, 0x7FF);
        let what = "Stop, Standby or Shutdown mode while IWDG_SR shows an update under way";
        assert_eq!(b.sleep(), refused("IWDG", what));
    }
}

/// A peripheral that Stop mode would leave in a state without a model does not
/// matter to Standby, which resets it.
#[test]
fn peripherals_that_are_on_do_not_keep_the_chip_from_standby() {
    let mut b = bench();
    b.set(USART2_BRR, 104)
        .set(USART2_CR1, 1 << 2 | 1)
        .set(I2C1_CR1, 1)
        .set(DBG_CR, 1 << 1)
        .standby();
}

/// What aborts the entry is refused: a wake-up flag that is set, and an EXTI
/// line that is pending. So is DBG_STANDBY.
///
/// RM0490 rev 6 table 28, and section 30.10.2 for DBG_STANDBY.
#[test]
fn what_aborts_the_entry_is_refused() {
    let mut b = bench();
    b.press();
    b.after(Time::from_us(1));
    let what =
        "Standby or Shutdown mode with a wake-up flag set in PWR_SR1, which aborts the entry";
    assert_eq!(b.sleep(), refused("PWR", what));

    let mut b = bench();
    let imr1 = b.read(EXTI_IMR1);
    b.set(EXTI_IMR1, imr1 | 1).set(EXTI_RTSR1, 1).set(EXTI_SWIER1, 1).after(Time::from_us(1));
    let what = "Stop, Standby or Shutdown mode with a bit of EXTI_RPR1 or EXTI_FPR1 set, which \
                aborts the entry";
    assert_eq!(b.sleep(), refused("EXTI", what));

    let mut b = bench();
    b.set(DBG_CR, 1 << 2);
    let what = "Standby or Shutdown mode with DBG_CR's DBG_STANDBY set, which keeps HCLK running";
    assert_eq!(b.sleep(), refused("DBG", what));
}

/// The RTC's alarm does not wake the chip, as the RTC has no supply in
/// Standby. Its registers and its clock's setting are lost.
///
/// RM0490 rev 6 table 27, "RTC / Auto wake-up".
#[test]
fn the_rtc_is_off_in_standby() {
    let mut b = bench();
    let [icsr, cr, wpr] = [RTC + 0x0C, RTC + 0x18, RTC + 0x24];
    b.set(RCC_CSR2, 1).set(RCC_CSR1, 1 << 15 | 0b10 << 8).after(Time::from_ms(1));
    b.set(wpr, 0xCA).set(wpr, 0x53).set(icsr, 1 << 7).after(Time::from_ms(1));
    // With all its fields masked, the alarm goes off every second.
    b.set(RTC, 0).set(icsr, 0).set(RTC + 0x40, 0x8080_8080);
    b.set(cr, ALRAE | ALRAIE).after(Time::from_ms(1)).standby().after(Time::from_ms(2500));
    assert!(b.off());
    b.press();
    b.after(Time::from_us(50)).set(RCC_APBENR1, APB1);
    assert_eq!((b.read(RCC_CSR1), b.read(cr)), (0, 0));
}

/// A wake-up pin that floats in Standby wakes the chip or not by chance: a
/// finding.
#[test]
fn a_wake_up_pin_that_floats_in_standby_is_a_finding() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.standby();
    assert_eq!(b.mcu.sim.findings().len(), 0);
    b.mcu.drive(b.pa0, Drive::HighZ);
    b.after(Time::from_us(1));
    let found: Vec<_> = b.mcu.sim.findings().iter().map(|found| found.by).collect();
    assert_eq!(found, [wake_up::BY]);
}
