//! Tests of Standby and Shutdown on a whole STM32U545 that goes into the mode
//! when the test tells it to: RM0456 rev 7 and DS14216 rev 5.
//!
//! The firmware drives PA5 high with its first instructions after each reset,
//! so the pin floats while the chip is in either mode. The test sets the
//! peripherals up from outside, as a debugger would.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::{Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::super::{APC, CSSF, DBP, FSTEN, REGSEL, SBF, STOPF, ULPMEN, VOSRDY, reg as pwr};
use super::*;
use crate::crystal::LSE_HZ;
use crate::rcc::u5::tests::{assert_khz, refusal_of};
use crate::rcc::u5::{HSEBYP, MSIRGSEL, RMVF, reg as rcc};
use crate::stm32u545::nrst_tests::nrst_button;
use crate::stm32u545::{Standalone, device};
use crate::testing::crystal_place;
use crate::{Config, Param};

/// RM0456 rev 7 table 6.
const PWR: u32 = 0x4602_0800;
const RCC: u32 = 0x4602_0C00;
const IWDG: u32 = 0x4000_3000;
const USART1: u32 = 0x4001_3800;
const LPTIM1: u32 = 0x4600_4400;
const RTC: u32 = 0x4600_7800;
const TAMP_BKP0R: u32 = 0x4600_7D00;
const DBGMCU_CR: u32 = 0xE004_4004;

// The enable registers, sections 11.8.32 to 11.8.36.
const AHB3ENR: u32 = 0x94;
const APB2ENR: u32 = 0xA4;
const APB3ENR: u32 = 0xA8;
const USART1EN: u32 = 1 << 14;
const LPTIM1EN: u32 = 1 << 11;
const RTCAPBEN: u32 = 1 << 21;

const RRSB1: u32 = 1 << 5;
const RRSB2: u32 = 1 << 6;

// RCC_CSR's flags, section 11.8.50.
const PINRSTF: u32 = 1 << 26;
const BORRSTF: u32 = 1 << 27;
const IWDGRSTF: u32 = 1 << 29;

/// A word of SRAM1 that has the firmware go into deep sleep.
const GO: u32 = 0x2000_0000;

/// Drives PA5 high, and goes into deep sleep once the test sets [`GO`].
const FIRMWARE: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        cpsid i
        ldr r0, =0x46020C8C   @ RCC_AHB2ENR1: GPIOA, and SRAM2 as after a reset
        ldr r1, =0x40000001
        str r1, [r0]
        ldr r1, [r0]
        ldr r0, =0x42020018   @ GPIOA_BSRR
        movs r1, #0x20        @ PA5
        str r1, [r0]
        ldr r0, =0x42020000   @ GPIOA_MODER: PA5 an output
        ldr r1, =0xABFFF7FF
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

struct Bench {
    mcu: Standalone,
    pa0: DriverId,
}

/// A U545 with PA0 driven low from outside and enabled as WKUP1.
fn bench() -> Bench {
    with(Param::Typical)
}

fn with(param: Param) -> Bench {
    on(Config::new(device()).params(param))
}

/// The chip of `config`, set up as that of [`bench`].
fn on(config: Config) -> Bench {
    let config = config.skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(FIRMWARE, EM_ARM).unwrap()).unwrap();
    let part = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(part, mcu.rails);
    let net = mcu.pad("PA0").unwrap();
    let pa0 = mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    mcu.drive(pa0, Drive::Low);
    let mut b = Bench { mcu, pa0 };
    b.after(Time::from_us(30)).clocked().set(PWR + pwr::WUCR1, 1);
    b.set(PWR + pwr::CR3, FSTEN).modify(RCC + rcc::CSR, 0, RMVF);
    b
}

impl Bench {
    fn read(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    fn set(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn modify(&mut self, addr: u32, clear: u32, set: u32) -> &mut Self {
        let value = self.read(addr) & !clear | set;
        self.set(addr, value)
    }

    /// Switch PWR's clock on, which a reset switches off.
    fn clocked(&mut self) -> &mut Self {
        self.modify(RCC + AHB3ENR, 0, 1 << 2)
    }

    fn run(&mut self, time: Time) -> Result<Stop, Fault> {
        let end = self.mcu.sim.now() + time;
        self.mcu.advance_to(end)
    }

    fn after(&mut self, time: Time) -> &mut Self {
        assert_eq!(self.run(time), Ok(Stop::Deadline));
        self
    }

    /// Select `lpms`, have the firmware go into deep sleep, and run on.
    fn sleep(&mut self, lpms: u32) -> Result<Stop, Fault> {
        self.modify(PWR + pwr::CR1, LPMS, lpms).set(GO, 1).run(Time::from_us(50))
    }

    #[track_caller]
    fn enter(&mut self, lpms: u32) -> &mut Self {
        assert_eq!(self.sleep(lpms), Ok(Stop::Deadline));
        assert!(self.off(), "nothing woke the chip");
        self
    }

    fn level(&self, pin: &str) -> Level {
        self.mcu.nets().level(self.mcu.pad(pin).unwrap())
    }

    /// Whether PA5 is let go: the firmware does not run.
    fn off(&self) -> bool {
        self.level("PA5") == Level::Floating
    }

    /// Raise PA0, and return how long the chip takes until its firmware drives
    /// PA5.
    #[track_caller]
    fn press(&mut self) -> Time {
        self.mcu.drive(self.pa0, Drive::High);
        let pressed = self.mcu.sim.now();
        self.after(Time::from_ms(2));
        assert!(!self.off(), "the chip is still off");
        self.clocked().went("PA5", Level::High) - pressed
    }

    /// When `pin` last went to `level`.
    fn went(&self, pin: &str, level: Level) -> Time {
        let history = self.mcu.nets().history(self.mcu.pad(pin).unwrap());
        history.iter().rev().find(|&&(_, to)| to == level).unwrap().0
    }

    /// Have the ranges `msis` and `msik` after Standby.
    fn ranges_after(&mut self, msis: u32, msik: u32) -> &mut Self {
        self.set(RCC + rcc::ICSCR1, 4 << 28 | 4 << 24 | MSIRGSEL);
        self.set(RCC + rcc::CSR, msis << 12 | msik << 8)
    }

    /// Give the RTC the LSE, and have its wakeup timer set WUF7 2.5 ms from
    /// WUTE on: RTCCLK / 16, with a reload value of 4.
    fn wakeup_timer(&mut self) -> &mut Self {
        crystal_place(&mut self.mcu, ["PC14", "PC15"], LSE_HZ, Time::from_ms(1));
        self.modify(RCC + APB3ENR, 0, RTCAPBEN).set(PWR + pwr::DBPR, DBP);
        self.set(RCC + rcc::BDCR, 1 << 15 | 0b01 << 8 | 1).after(Time::from_ms(2));
        self.set(PWR + pwr::WUCR3, 0b11 << 12).set(PWR + pwr::WUCR1, 1 << 6);
        self.set(RTC + 0x24, 0xCA).set(RTC + 0x24, 0x53);
        self.set(RTC + 0x14, 4).set(RTC + 0x18, 1 << 14 | 1 << 10)
    }
}

/// A wake-up pin wakes the chip in the time that the datasheet gives.
///
/// DS14216 rev 5 tables 74 and 75: "Wake-up in FLASH", typical and at most, on
/// the LDO and the SMPS, with MSI at 4 MHz and FSTEN set, at 1 MHz, and at 4
/// MHz with FSTEN clear. RM0456 rev 7 section 11.8.50: range 7 of
/// MSISSRANGE is 1 MHz. The firmware's instructions up to PA5 come on top.
#[test]
fn a_pin_wakes_the_chip_in_the_time_the_datasheet_gives() {
    for (regulator, sram2, [mhz_4, mhz_1, slow]) in [
        (0, 0, [[100.0, 130.0], [210.0, 290.0], [340.0, 420.0]]),
        (0, RRSB1 | RRSB2, [[64.5, 83.0], [155.0, 240.0], [64.5, 110.0]]),
        (0, RRSB2, [[64.5, 83.0], [155.0, 240.0], [64.5, 110.0]]),
        (REGSEL, 0, [[100.0, 130.0], [210.0, 290.0], [340.0, 420.0]]),
        (REGSEL, RRSB1, [[61.5, 80.0], [150.0, 240.0], [61.5, 80.0]]),
    ] {
        for (range, mhz, fsten, times) in
            [(4, 4.0, FSTEN, mhz_4), (7, 1.0, FSTEN, mhz_1), (4, 4.0, 0, slow)]
        {
            for (param, us) in [Param::Typical, Param::Maximum].into_iter().zip(times) {
                let mut b = with(param);
                b.set(PWR + pwr::CR3, regulator | fsten).after(Time::from_us(30));
                b.set(PWR + pwr::CR1, sram2).ranges_after(range, 4);
                let took = b.enter(0b100).press().as_ps() as f64 / 1e6;
                let cycles = (took - us) * mhz;
                assert!(
                    (10.0..60.0).contains(&cycles),
                    "{took} µs at {mhz} MHz, and not {us} µs, CR1 {sram2:#x}"
                );
            }
        }
    }
}

/// On MSIS at another frequency, the wake-up time is on the line through the
/// datasheet's two, in periods of the clock.
///
/// DS14216 rev 5 table 74: 100 µs at 4 MHz, and 210 µs at 1 MHz. That is 63.33
/// µs and 146.67 cycles, so 136.67 µs at 2 MHz. No document has the times
/// between.
#[test]
fn the_wake_up_time_follows_the_range_after_standby() {
    let took = bench().ranges_after(5, 4).enter(0b100).press();
    assert!(Time::from_us(141) < took && took < Time::from_us(167), "{took:?}");
}

/// DS14216 rev 5 table 74, twu(Shutdown): 610 µs, and 710 µs at most.
#[test]
fn a_pin_wakes_the_chip_from_shutdown_in_the_time_the_datasheet_gives() {
    for (param, us) in [(Param::Typical, 610), (Param::Maximum, 710)] {
        for cr3 in [0, FSTEN] {
            let mut b = with(param);
            let took = b.set(PWR + pwr::CR3, cr3).enter(0b110).press();
            assert!(Time::from_us(us + 2) < took && took < Time::from_us(us + 15), "{took:?}");
        }
    }
}

/// RM0456 rev 7 section 10.10.1: LPMS "10x: Standby mode" and "11x: Shutdown
/// mode". Section 10.10.15: SBF shows Standby. Section 11.3.1: leaving Shutdown
/// is a brownout reset.
#[test]
fn lpms_selects_standby_or_shutdown() {
    for (lpms, sr, flags) in
        [(4, SBF, 0), (5, SBF, 0), (6, 0, PINRSTF | BORRSTF), (7, 0, PINRSTF | BORRSTF)]
    {
        let mut b = bench();
        b.enter(lpms).press();
        assert_eq!(b.read(PWR + pwr::SR), sr, "LPMS {lpms}");
        assert_eq!(b.read(RCC + rcc::CSR) >> 25 << 25, flags, "LPMS {lpms}");
    }
}

/// The words at the ends of SRAM1, the two pages of SRAM2, and SRAM4.
const WORDS: [u32; 8] = [
    0x2000_0004,
    0x2002_FFFC,
    0x2003_0000,
    0x2003_1FFC,
    0x2003_2000,
    0x2003_FFFC,
    0x2800_0000,
    0x2800_3FFC,
];

/// Standby keeps the pages of SRAM2 that RRSB1 and RRSB2 select, and no other
/// memory. Shutdown keeps none.
///
/// RM0456 rev 7 section 10.10.1: RRSB1 is for "SRAM2 page 1", the first 8
/// Kbytes, and RRSB2 for page 2, the last 56. Section 10.7.11: "The SRAMs and
/// register contents are lost".
#[test]
fn standby_keeps_the_pages_of_sram2_that_rrsb_selects() {
    for (lpms, rrsb, kept) in [
        (4, 0, 0..0),
        (4, RRSB1, 2..4),
        (4, RRSB2, 4..6),
        (4, RRSB1 | RRSB2, 2..6),
        (6, RRSB1 | RRSB2, 0..0),
    ] {
        let mut b = bench();
        for (value, addr) in (1..).zip(WORDS) {
            b.set(addr, value);
        }
        b.set(PWR + pwr::CR1, rrsb).enter(lpms).press();
        for (index, addr) in WORDS.into_iter().enumerate() {
            let value = if kept.contains(&index) { index as u32 + 1 } else { 0 };
            assert_eq!(b.read(addr), value, "{addr:#x}, LPMS {lpms}, RRSB {rrsb:#x}");
        }
    }
}

/// The ends of the backup SRAM, table 6.
const BACKUP_SRAM: [u32; 2] = [0x4003_6400, 0x4003_6BFC];
const BREN: u32 = 1 << 0;
const BDRST: u32 = 1 << 16;
const LSION: u32 = 1 << 26;

/// Standby keeps the backup SRAM with BREN, RRSB1 or RRSB2, and Shutdown never
/// does. With BREN, LPMS does not select Shutdown. The Stop modes keep it.
///
/// RM0456 rev 7 section 10.10.1, on RRSB1 and RRSB2: "The backup SRAM is also
/// retained when this bit is set." Section 10.7.11: "If BREN = 1, the Standby
/// mode is entered instead of Shutdown mode."
#[test]
fn standby_keeps_the_backup_sram_with_bren_or_rrsb() {
    for (lpms, rrsb, bren, sr, kept) in [
        (4, 0, 0, SBF, false),
        (4, RRSB1, 0, SBF, true),
        (4, RRSB2, 0, SBF, true),
        (4, 0, BREN, SBF, true),
        (5, 0, BREN, SBF, true),
        (6, 0, BREN, SBF, true),
        (7, 0, BREN, SBF, true),
        (6, 0, 0, 0, false),
        (6, RRSB1 | RRSB2, 0, 0, false),
    ] {
        let mut b = bench();
        b.set(PWR + pwr::DBPR, DBP).set(PWR + pwr::BDCR1, bren);
        b.set(BACKUP_SRAM[0], 1).set(BACKUP_SRAM[1], 2);
        b.set(PWR + pwr::CR1, rrsb).enter(lpms).press();
        let mode = format!("LPMS {lpms}, RRSB {rrsb:#x}, BREN {bren}");
        assert_eq!(b.read(PWR + pwr::SR), sr, "{mode}");
        assert_eq!(b.read(PWR + pwr::BDCR1), bren, "{mode}");
        let words = BACKUP_SRAM.map(|addr| b.read(addr));
        assert_eq!(words, if kept { [1, 2] } else { [0, 0] }, "{mode}");
    }
    for lpms in 0..4 {
        let mut b = bench();
        b.set(PWR + pwr::DBPR, DBP).set(BACKUP_SRAM[0], 1).sleep(lpms).unwrap();
        assert_eq!(b.read(BACKUP_SRAM[0]), 1, "LPMS {lpms}");
    }
}

/// SRAM2 and the backup SRAM with ECC keep their check bits with their content.
/// RM0456 rev 7 section 6.3.2: a write of a byte reads the word first, which is
/// a finding if the word has none.
#[test]
fn standby_loses_the_check_bits_of_an_sram_that_it_does_not_keep() {
    for (rrsb, lost) in [(0, 3), (RRSB1, 1), (RRSB1 | RRSB2, 0)] {
        let config = Config::new(device()).params(Param::Typical);
        let config = config.option("SRAM2_ECC", 0).option("BKPRAM_ECC", 0);
        let mut b = on(config);
        b.mcu.sim.allow(FindingKind::UnwrittenMemory);
        b.set(PWR + pwr::DBPR, DBP);
        // The two pages of SRAM2.
        let words = [0x2003_0000, 0x2003_FFFC, BACKUP_SRAM[0]];
        for addr in words {
            b.set(addr, 0x0101_0101);
        }
        b.set(PWR + pwr::CR1, rrsb).enter(4).press();
        b.set(PWR + pwr::DBPR, DBP);
        for addr in words {
            b.after(Time::from_us(1)).mcu.write(addr, Size::Byte, 2).unwrap();
        }
        let findings = b.mcu.sim.findings();
        let count = findings.iter().filter(|it| it.kind == FindingKind::UnwrittenMemory).count();
        assert_eq!(count, lost, "RRSB {rrsb:#x}");
    }
}

/// Without retention the backup SRAM is lost in the second Standby too, though
/// the first kept it.
#[test]
fn bren_holds_over_standby_until_it_is_cleared() {
    let mut b = bench();
    b.set(PWR + pwr::DBPR, DBP).set(BACKUP_SRAM[0], 1).set(PWR + pwr::BDCR1, BREN);
    b.enter(4).press();
    assert_eq!(b.read(BACKUP_SRAM[0]), 1);
    b.set(PWR + pwr::BDCR1, 0);
    let pa0 = b.pa0;
    b.mcu.drive(pa0, Drive::Low);
    b.set(PWR + pwr::WUSCR, 1).enter(4).press();
    assert_eq!(b.read(BACKUP_SRAM[0]), 0);
}

/// With BREN the LSI may run on where LPMS says Shutdown, whichever is written
/// first, and in the next such Standby too.
///
/// RM0456 rev 7 section 10.7.11: "If BREN = 1, the Standby mode is entered
/// instead of Shutdown mode."
#[test]
fn bren_has_the_lsi_run_on_where_lpms_selects_shutdown() {
    for bren_first in [true, false] {
        let mut b = bench();
        b.set(PWR + pwr::DBPR, DBP).set(RCC + rcc::BDCR, LSION);
        if bren_first {
            b.set(PWR + pwr::BDCR1, BREN).modify(PWR + pwr::CR1, LPMS, 6);
        } else {
            b.modify(PWR + pwr::CR1, LPMS, 6).set(PWR + pwr::BDCR1, BREN);
        }
        b.set(GO, 1).after(Time::from_us(50)).press();
        assert_eq!(b.read(PWR + pwr::SR), SBF);
        let pa0 = b.pa0;
        b.mcu.drive(pa0, Drive::Low);
        b.set(PWR + pwr::WUSCR, 1).set(PWR + pwr::SR, CSSF);
        assert_eq!(b.read(PWR + pwr::CR1) & LPMS, 6);
        b.set(GO, 1).after(Time::from_us(50)).press();
        assert_eq!(b.read(PWR + pwr::SR), SBF);
    }
}

/// RM0456 rev 7 section 11.3.3: a backup domain reset affects PWR_BDCR1. The
/// mode that LPMS selects goes back to Shutdown with it.
#[test]
fn a_backup_domain_reset_has_lpms_select_shutdown_again() {
    let mut b = bench();
    b.set(PWR + pwr::DBPR, DBP).set(PWR + pwr::BDCR1, BREN).modify(PWR + pwr::CR1, LPMS, 6);
    b.set(RCC + rcc::BDCR, BDRST).set(RCC + rcc::BDCR, 0);
    b.set(GO, 1).after(Time::from_us(50)).press();
    assert_eq!(b.read(PWR + pwr::SR), 0);
    assert_ne!(b.read(RCC + rcc::CSR) & BORRSTF, 0);

    let mut b = bench();
    b.set(PWR + pwr::DBPR, DBP).set(PWR + pwr::BDCR1, BREN).modify(PWR + pwr::CR1, LPMS, 6);
    b.set(RCC + rcc::BDCR, BDRST).set(RCC + rcc::BDCR, LSION).set(GO, 1);
    let lsi = "Shutdown mode with the LSI on (RCC_BDCR), which stops there";
    assert_eq!(b.run(Time::from_us(50)), refusal_of("RCC", lsi));
}

/// PWR keeps the registers whose descriptions say so.
///
/// Sources disagree. RM0456 rev 7 sections 10.10.1, 10.10.3, 10.10.6 to
/// 10.10.8, 10.10.18 and 10.10.20 to 10.10.40: "not affected when exiting
/// Standby mode". Section 10.7.10: "All registers are reset after wake-up from
/// Standby except for PWR control register 3".
#[test]
fn pwr_keeps_what_the_register_descriptions_say_over_standby() {
    let mut b = bench();
    let kept = [
        (pwr::CR1, RRSB1 | ULPMEN | 0b100),
        (pwr::CR3, REGSEL | FSTEN),
        (pwr::WUCR1, 0b11),
        (pwr::WUCR2, 0b10),
        (pwr::WUCR3, 0b01 << 2),
        (pwr::APCR, APC),
        (pwr::PUCRA, 1 << 1),
    ];
    // WKUP2 on PC13, which stays high.
    let part = b.mcu.sim.component_add("pull-up", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let net = b.mcu.pad("PC13").unwrap();
    let pc13 = b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    b.mcu.drive(pc13, Drive::High);
    b.set(PWR + pwr::WUCR1, 0);
    for (offset, value) in kept.into_iter().rev() {
        b.set(PWR + offset, value);
    }
    b.after(Time::from_us(30)).set(PWR + pwr::VOSR, 0b01 << 16).set(PWR + pwr::SVMCR, 1 << 28);
    b.set(PWR + pwr::DBPR, DBP).after(Time::from_us(100)).enter(0b100).press();
    for (offset, value) in kept {
        assert_eq!(b.read(PWR + offset), value, "{offset:#x}");
    }
    for (offset, value) in
        [(pwr::VOSR, VOSRDY), (pwr::SVMCR, 0), (pwr::DBPR, 0), (pwr::SR, SBF), (pwr::WUSR, 1)]
    {
        assert_eq!(b.read(PWR + offset), value, "{offset:#x}");
    }
}

/// Section 10.7.11: "All registers (except for the ones in the backup domain)
/// are reset after a wake-up from Shutdown". Section 10.10.3 has a power-on
/// reset clear FSTEN.
#[test]
fn shutdown_clears_the_registers_of_pwr() {
    let mut b = bench();
    b.set(PWR + pwr::CR1, RRSB1 | ULPMEN).set(PWR + pwr::CR3, REGSEL | FSTEN);
    b.set(PWR + pwr::APCR, APC).set(PWR + pwr::PUCRA, 1 << 1).after(Time::from_us(30));
    b.enter(0b110).press();
    for offset in [pwr::CR1, pwr::CR3, pwr::WUCR1, pwr::APCR, pwr::PUCRA, pwr::SR, pwr::WUSR] {
        assert_eq!(b.read(PWR + offset), 0, "{offset:#x}");
    }
}

/// Section 10.10.15: SBF is "cleared by writing 1 to the CSSF bit, or by a
/// power-on reset". Shutdown ends with one (section 11.3.1).
#[test]
fn sbf_is_set_until_cssf_or_a_power_on_reset() {
    let standby = || {
        let mut b = bench();
        b.enter(0b100).press();
        assert_eq!(b.read(PWR + pwr::SR), SBF);
        b
    };
    let mut b = standby();
    b.set(PWR + pwr::SR, STOPF);
    assert_eq!(b.read(PWR + pwr::SR), SBF);
    b.set(PWR + pwr::SR, CSSF);
    assert_eq!(b.read(PWR + pwr::SR), 0);
    for (cause, sr) in [(Reset::External, SBF), (Reset::Software, SBF), (Reset::PowerOn, 0)] {
        let mut b = standby();
        b.mcu.reset(cause).unwrap();
        b.after(Time::from_ms(1)).clocked();
        assert_eq!(b.read(PWR + pwr::SR), sr, "{cause:?}");
    }
    let mut b = standby();
    b.mcu.drive(b.pa0, Drive::Low);
    b.set(PWR + pwr::WUSCR, 1).after(Time::from_us(1)).enter(0b110).press();
    assert_eq!(b.read(PWR + pwr::SR), 0);
}

/// PWR_CR1 is kept, so the firmware only clears the flag to go into Standby
/// again.
#[test]
fn the_chip_goes_into_standby_again_and_again() {
    let mut b = bench();
    b.enter(0b100);
    for _ in 0..3 {
        b.press();
        b.mcu.drive(b.pa0, Drive::Low);
        b.after(Time::from_us(1)).set(PWR + pwr::WUSCR, 1).set(GO, 1).after(Time::from_us(50));
        assert!(b.off());
    }
}

/// A falling pin wakes the chip with its WUPPx set.
///
/// RM0456 rev 7 section 10.10.7.
#[test]
fn a_falling_pin_wakes_the_chip() {
    for lpms in [4, 6] {
        let mut b = bench();
        b.mcu.drive(b.pa0, Drive::High);
        b.set(PWR + pwr::WUCR1, 0).set(PWR + pwr::WUCR2, 1).set(PWR + pwr::WUCR1, 1);
        b.enter(lpms).after(Time::from_ms(2));
        assert!(b.off());
        b.mcu.drive(b.pa0, Drive::Low);
        b.after(Time::from_ms(1));
        assert!(!b.off());
    }
}

/// The pins float in both modes, but for the pulls of PWR while APC is set.
/// They stay after Standby, and end with Shutdown.
///
/// RM0456 rev 7 sections 10.7.10 and 10.7.11: "After wake-up from Standby mode,
/// the pull-up/pull-down I/O configuration remains retained", but "is lost when
/// exiting the Shutdown mode due to the power-on reset".
#[test]
fn the_pulls_of_pwr_hold_the_pins() {
    for (lpms, after) in [(4, Level::High), (6, Level::Floating)] {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::FloatingInput);
        b.set(PWR + pwr::PUCRA, 1 << 1).set(PWR + pwr::PUCRA + 4, 1 << 2).enter(lpms);
        assert_eq!((b.level("PA1"), b.level("PA2")), (Level::Floating, Level::Floating));

        let mut b = bench();
        b.set(PWR + pwr::PUCRA, 1 << 1).set(PWR + pwr::APCR, APC).enter(lpms);
        assert_eq!((b.level("PA1"), b.level("PA2")), (Level::High, Level::Floating));
        // The debug pins have no pull of the reset there.
        assert_eq!(b.level("PA13"), Level::Floating);
        b.press();
        assert_eq!((b.level("PA1"), b.level("PA13")), (after, Level::High));
    }
}

/// MSIS and MSIK run in the ranges of RCC_CSR after Standby, until MSIRGSEL is
/// set. After Shutdown or a system reset, they are in range 4.
///
/// RM0456 rev 7 section 11.8.50, MSISSRANGE: "used after exiting Standby mode
/// until MSIRGSEL is set. After a NRST pin or a power-on reset or when exiting
/// Shutdown mode, the range is always 4 MHz." Range 8 is 3.072 MHz there,
/// and typically 3.08 MHz in DS14216 rev 5 table 83.
#[test]
fn msis_runs_in_the_range_of_rcc_csr_after_standby() {
    let mut b = bench();
    b.ranges_after(8, 5);
    assert_khz(&mut b.mcu, 4_000);
    b.enter(0b100).press();
    assert_khz(&mut b.mcu, 3_080);
    assert_eq!(b.read(RCC + rcc::CSR), 0x8500);
    // Those of RCC_ICSCR1 are as after a reset.
    assert_eq!(b.read(RCC + rcc::ICSCR1) >> 23, 0x88);
    b.modify(RCC + rcc::ICSCR1, 0, MSIRGSEL);
    assert_khz(&mut b.mcu, 4_000);

    b.mcu.reset(Reset::External).unwrap();
    assert_khz(&mut b.mcu, 4_000);
    assert_eq!(b.read(RCC + rcc::CSR), 0x4400 | PINRSTF);

    let mut b = bench();
    b.ranges_after(8, 5).enter(0b110).press();
    assert_khz(&mut b.mcu, 4_000);
    assert_eq!(b.read(RCC + rcc::CSR), 0x4400 | PINRSTF | BORRSTF);
}

/// The reset flags stay over Standby. A power-on reset, and with it Shutdown,
/// clears the older ones.
///
/// RM0456 rev 7 section 11.8.50.
// TODO: measure on hardware whether Standby keeps them.
#[test]
fn standby_keeps_the_reset_flags() {
    for (lpms, flags) in [(4, PINRSTF | 1 << 28), (6, PINRSTF | BORRSTF)] {
        let mut b = bench();
        b.mcu.reset(Reset::Software).unwrap();
        b.after(Time::from_us(30)).clocked().set(PWR + pwr::WUCR1, 1).enter(lpms).press();
        assert_eq!(b.read(RCC + rcc::CSR) & !0xFFFF, flags);
    }
}

/// RCC's registers go back to their reset values, HSEBYP too, but the backup
/// domain stays, and the TAMP's backup registers with it.
///
/// RM0456 rev 7 sections 11.3.1 and 11.8.1: Standby ends with a power reset,
/// and HSEBYP is "cleared upon power-on reset".
#[test]
fn only_the_backup_domain_keeps_its_registers() {
    for lpms in [4, 6] {
        let mut b = bench();
        b.wakeup_timer().set(TAMP_BKP0R, 0x1234_5678).modify(RCC + rcc::CR, 0, HSEBYP);
        let bdcr = b.read(RCC + rcc::BDCR);
        b.enter(lpms).after(Time::from_ms(4));
        assert!(!b.off());
        assert_eq!(b.read(RCC + APB3ENR), 0);
        assert_eq!(b.read(RCC + rcc::CR) & HSEBYP, 0);
        assert_eq!(b.read(RCC + rcc::BDCR), bdcr);
        b.modify(RCC + APB3ENR, 0, RTCAPBEN);
        assert_eq!(b.read(TAMP_BKP0R), 0x1234_5678);
        // The wakeup timer is still on.
        assert_eq!(b.read(RTC + 0x18), 1 << 14 | 1 << 10);
    }
}

/// The RTC wakes the chip through WKUP7, and WUF7 stays set after Standby until
/// the RTC's flag is clear.
///
/// RM0456 rev 7 tables 97, 106 and 107.
#[test]
fn the_rtc_wakes_the_chip() {
    for (lpms, wake_up) in [(4, Time::from_us(100)), (6, Time::from_us(610))] {
        let mut b = bench();
        b.wakeup_timer();
        let set = b.mcu.sim.now();
        b.enter(lpms).after(Time::from_ms(4));
        let took = b.went("PA5", Level::High) - set;
        let (first, last) = (Time::from_us(2_350) + wake_up, Time::from_us(2_600) + wake_up);
        assert!(first < took && took < last, "{took:?}");
        if lpms == 4 {
            assert_eq!(b.clocked().read(PWR + pwr::WUSR), 1 << 6);
            b.modify(RCC + APB3ENR, 0, RTCAPBEN).set(PWR + pwr::DBPR, DBP);
            b.set(RTC + 0x24, 0xCA).set(RTC + 0x24, 0x53).set(RTC + 0x18, 0);
            b.set(RTC + 0x5C, 1 << 2).after(Time::from_us(10));
            assert_eq!(b.read(PWR + pwr::WUSR), 0);
        }
    }
}

/// A tamper input wakes the chip through WKUP8, whose flag stays set until
/// TAMP's is clear, and its tamper erases the backup registers.
///
/// RM0456 rev 7 tables 97, 106, 107 and 644.
#[test]
fn a_tamper_wakes_the_chip() {
    const TAMP: u32 = 0x4600_7C00;
    // TAMP_IN5, on PA1.
    const TAMP5: u32 = 1 << 4;
    for lpms in [4, 6] {
        let mut b = bench();
        let part = b.mcu.sim.component_add("tamper", None);
        b.mcu.sim.rails_set(part, b.mcu.rails);
        let net = b.mcu.pad("PA1").unwrap();
        let pa1 = b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
        b.mcu.drive(pa1, Drive::Low);
        b.modify(RCC + APB3ENR, 0, RTCAPBEN).set(PWR + pwr::DBPR, DBP);
        b.set(PWR + pwr::WUCR3, 0b11 << 14).set(PWR + pwr::WUCR1, 1 << 7);
        b.set(TAMP + 0x100, 7).set(TAMP, TAMP5).set(TAMP + 0x2C, TAMP5);
        b.enter(lpms).after(Time::from_ms(1));
        assert!(b.off());
        b.mcu.drive(pa1, Drive::High);
        b.after(Time::from_ms(2));
        assert!(!b.off());
        b.clocked().modify(RCC + APB3ENR, 0, RTCAPBEN).set(PWR + pwr::DBPR, DBP);
        assert_eq!(b.read(TAMP + 0x30), TAMP5);
        if lpms == 4 {
            assert_eq!(b.read(PWR + pwr::WUSR), 1 << 7);
        }
        b.set(TAMP + 0x3C, TAMP5).after(Time::from_us(10));
        assert_eq!((b.read(PWR + pwr::WUSR), b.read(TAMP + 0x100)), (0, 0));
    }
}

/// NRST ends both modes at once, as a system reset, which clears what Standby
/// keeps.
///
/// RM0456 rev 7 tables 106 and 107.
#[test]
fn nrst_ends_both_modes() {
    for (lpms, sr, cr3) in [(4, SBF, FSTEN), (6, 0, 0)] {
        let mut b = bench();
        b.set(PWR + pwr::PUCRA, 1 << 1).set(PWR + pwr::APCR, APC).enter(lpms);
        let button = nrst_button(&mut b.mcu);
        b.mcu.drive(button, Drive::Low);
        b.after(Time::from_us(5));
        b.mcu.drive(button, Drive::HighZ);
        b.after(Time::from_us(30)).clocked();
        assert!(!b.off());
        assert_eq!(b.read(PWR + pwr::SR), sr);
        for (offset, value) in
            [(pwr::CR1, 0), (pwr::CR3, cr3), (pwr::WUCR1, 0), (pwr::APCR, 0), (pwr::PUCRA, 0)]
        {
            assert_eq!(b.read(PWR + offset), value, "{offset:#x}");
        }
        assert_eq!(b.level("PA1"), Level::Floating);
    }
}

/// The IWDG counts on in Standby, and resets the chip out of it. Shutdown stops
/// it.
///
/// RM0456 rev 7 tables 106 and 625, and DS14216 rev 5 table 126: 4096 steps of
/// 4 periods of the LSI are 512 ms at 32 kHz.
#[test]
fn the_iwdg_runs_in_standby_and_not_in_shutdown() {
    let mut b = bench();
    let start = b.mcu.sim.now();
    b.set(IWDG, 0xCCCC).after(Time::from_ms(200)).enter(0b100);
    b.after(Time::from_ms(510) - (b.mcu.sim.now() - start));
    assert!(b.off());
    b.after(Time::from_ms(4));
    assert!(!b.off());
    assert_eq!(b.read(RCC + rcc::CSR) & !0xFFFF, IWDGRSTF | PINRSTF);
    assert_eq!(b.clocked().read(PWR + pwr::SR), SBF);
    b.after(Time::from_ms(600));
    assert!(b.went("PA5", Level::High) - start < Time::from_ms(520), "it was reset again");

    let mut b = bench();
    b.set(IWDG, 0xCCCC).after(Time::from_ms(1)).enter(0b110).after(Time::from_ms(600));
    assert!(b.off());
    b.press();
    b.after(Time::from_ms(600));
    assert_eq!(b.read(RCC + rcc::CSR) & IWDGRSTF, 0);
}

/// A wake-up leaves the watchdog running, with its prescaler, its reload value
/// and its count.
///
/// RM0456 rev 7 section 11.3.1: the registers of the IWDG "are not impacted".
#[test]
fn the_iwdg_runs_on_after_standby() {
    let mut b = bench();
    let start = b.mcu.sim.now();
    b.set(IWDG, 0xCCCC).set(IWDG, 0x5555).set(IWDG + 0x04, 1).set(IWDG + 0x08, 0x7FF);
    b.after(Time::from_ms(2)).set(IWDG, 0xAAAA).after(Time::from_ms(1)).enter(0b100).press();
    assert_eq!((b.read(IWDG + 0x04), b.read(IWDG + 0x08)), (1, 0x7FF));
    // 2048 steps of 8 periods of the LSI are 512 ms.
    b.after(Time::from_ms(505) - (b.mcu.sim.now() - start));
    assert_eq!(b.read(RCC + rcc::CSR) & IWDGRSTF, 0);
    b.after(Time::from_ms(15));
    assert_eq!(b.read(RCC + rcc::CSR) & IWDGRSTF, IWDGRSTF);
}

/// A peripheral that Stop mode refuses does not keep the chip from Standby,
/// which resets it.
#[test]
fn an_lptim_that_runs_does_not_refuse_standby() {
    let mut b = bench();
    b.modify(RCC + APB3ENR, 0, LPTIM1EN).set(LPTIM1 + 0x10, 1).enter(0b100).press();
    b.modify(RCC + APB3ENR, 0, LPTIM1EN);
    assert_eq!(b.read(LPTIM1 + 0x10), 0);
    // Nor the second time, with LPMS as Standby kept it.
    b.mcu.drive(b.pa0, Drive::Low);
    b.set(LPTIM1 + 0x10, 1).set(PWR + pwr::WUSCR, 1).set(GO, 1).after(Time::from_us(50));
    assert!(b.off());
}

/// What sets a chip up for a mode that is refused.
type Prepare = fn(&mut Bench);

/// What the chip would not go into the mode with, or the model does not have.
///
/// RM0456 rev 7 tables 106 and 107, sections 10.7.11 and 75.12.2.
#[test]
fn a_mode_that_the_model_does_not_have_is_refused() {
    let flagged = "Standby or Shutdown mode with a flag of PWR_WUSR set, which the chip leaves at \
                   once";
    let changes = "Standby or Shutdown while the voltage or the regulator still changes";
    let works = "Standby or Shutdown mode with a U(S)ART, an SPI, an I2C or a DMA at work";
    let lsi = "Shutdown mode with the LSI on (RCC_BDCR), which stops there";
    let press: Prepare = |b| {
        b.mcu.drive(b.pa0, Drive::High);
        b.after(Time::from_us(5));
    };
    let cases: [(u32, Prepare, &str, &'static str); 9] = [
        (4, press, "PWR", flagged),
        (6, press, "PWR", flagged),
        (4, |b| _ = b.set(PWR + pwr::VOSR, 0b01 << 16), "PWR", changes),
        (6, |b| _ = b.set(PWR + pwr::CR3, REGSEL), "PWR", changes),
        (
            4,
            |b| {
                b.modify(RCC + APB2ENR, 0, USART1EN);
                // UE and TE, at 9600 baud, and a byte to send.
                b.set(USART1 + 0x0C, 417).set(USART1, 1 << 3 | 1).set(USART1 + 0x28, 0x55);
            },
            "PWR",
            works,
        ),
        // LSION.
        (6, |b| _ = b.set(PWR + pwr::DBPR, DBP).set(RCC + rcc::BDCR, 1 << 26), "RCC", lsi),
        // RTCSEL at the LSI, with RTCEN.
        (
            6,
            |b| _ = b.set(PWR + pwr::DBPR, DBP).set(RCC + rcc::BDCR, 1 << 15 | 0b10 << 8),
            "RCC",
            lsi,
        ),
        (
            4,
            |b| _ = b.set(DBGMCU_CR, 1 << 2),
            "DBGMCU",
            "Standby or Shutdown mode with DBG_CR's DBG_STANDBY set, which keeps HCLK running",
        ),
        (
            4,
            |b| _ = b.set(IWDG, 0xCCCC).set(IWDG, 0x5555).set(IWDG + 0x08, 0x7FF),
            "IWDG",
            "Stop, Standby or Shutdown mode while IWDG_SR shows an update under way",
        ),
    ];
    for (lpms, prepare, peripheral, what) in cases {
        let mut b = bench();
        prepare(&mut b);
        assert_eq!(b.sleep(lpms), refusal_of(peripheral, what));
    }
}

/// The LSI runs on in Standby.
///
/// RM0456 rev 7 section 10.7.10.
#[test]
fn the_lsi_runs_on_in_standby() {
    let mut b = bench();
    b.set(PWR + pwr::DBPR, DBP).set(RCC + rcc::BDCR, 1 << 26).after(Time::from_ms(1));
    b.enter(0b100).press();
    assert_eq!(b.read(RCC + rcc::BDCR), 0b11 << 26, "LSION and LSIRDY");
}

/// LSCO goes on in Standby with the LSI, and in Shutdown with the LSE. The
/// other pins are let go.
///
/// RM0456 rev 7 section 11.4.22: LSCO "remains available in all Stop modes,
/// Standby, and Shutdown modes".
#[test]
fn lsco_goes_on_in_standby_and_shutdown() {
    const LSCOEN: u32 = 1 << 24;
    let lse = LSCOEN | 1 << 25 | 1 << 7 | 1;
    for (lpms, clock, hz) in [(0b100, LSCOEN | 1 << 26, 32_000), (0b110, lse, 32_768)] {
        let mut b = bench();
        crystal_place(&mut b.mcu, ["PC14", "PC15"], 32_768, Time::from_us(100));
        b.set(PWR + pwr::DBPR, DBP);
        for bits in [1 << 26 | 1, 1 << 26 | 1 | 1 << 7, clock] {
            let bits = if clock == lse { bits & !(1 << 26) } else { bits & !(1 << 7 | 1) };
            b.set(RCC + rcc::BDCR, bits).after(Time::from_ms(3));
        }
        b.enter(lpms).after(Time::from_ms(1));
        let on = |b: &Bench| b.mcu.nets().wave(b.mcu.pad("PA2").unwrap()).clock();
        assert_eq!(on(&b).map(|clock| clock.frequency().as_hz()), Some(hz), "{lpms:#b}");
        b.press();
        assert_eq!(on(&b).map(|clock| clock.frequency().as_hz()), Some(hz), "{lpms:#b}");
    }
}

/// A hardware watchdog counts on over Standby, and starts anew only once the
/// chip has left Shutdown.
///
/// RM0456 rev 7 sections 11.3.1 and 61.4.3, and table 625.
#[test]
fn a_hardware_watchdog_runs_on_in_standby_and_starts_after_shutdown() {
    let hardware = || on(Config::new(device()).params(Param::Typical).option("IWDG_SW", 0));
    let mut b = hardware();
    b.after(Time::from_ms(300)).enter(0b100).press();
    let left = Time::from_ms(520) - b.mcu.sim.now();
    b.after(left);
    assert_eq!(b.read(RCC + rcc::CSR) & IWDGRSTF, IWDGRSTF);

    let mut b = hardware();
    b.enter(0b110).after(Time::from_ms(600));
    assert!(b.off());
    b.press();
    b.after(Time::from_ms(500));
    assert_eq!(b.read(RCC + rcc::CSR) & IWDGRSTF, 0);
    b.after(Time::from_ms(20));
    assert_eq!(b.read(RCC + rcc::CSR) & IWDGRSTF, IWDGRSTF);
}

/// The early interrupt of the IWDG does not keep the chip from Standby, nor
/// wake it, and the key is needed anew after it.
///
/// RM0456 rev 7 table 625: "IWDG interrupts do not make the device to exit from
/// Standby mode." No document says whether the registers are locked: the
/// model's choice.
#[test]
fn the_iwdg_does_not_wake_the_chip_by_its_early_interrupt() {
    let mut b = bench();
    // EWIE, and EWIT for 12.5 ms after the start.
    b.set(IWDG, 0xCCCC).set(IWDG, 0x5555).set(IWDG + 0x14, 1 << 15 | 3_995);
    b.after(Time::from_ms(1)).enter(0b100).after(Time::from_ms(50));
    assert!(b.off());
    b.press();
    b.set(IWDG + 0x04, 1).after(Time::from_ms(1));
    assert_eq!(b.read(IWDG + 0x04), 0);
}

/// The LSI of a watchdog that a system reset stopped is off after Standby.
#[test]
fn a_watchdog_that_is_off_does_not_run_the_lsi_after_standby() {
    let mut b = bench();
    b.set(IWDG, 0xCCCC).after(Time::from_ms(1)).mcu.reset(Reset::Software).unwrap();
    b.after(Time::from_us(30)).clocked().set(PWR + pwr::WUCR1, 1).enter(0b100).press();
    assert_eq!(b.read(RCC + rcc::BDCR), 0, "LSIRDY is clear");
}

/// Section 11.8.50: MSIK is in the range of MSIKSRANGE after Standby. LPTIM1
/// counts it (section 11.8.48). Range 5 is 2 MHz.
#[test]
fn msik_runs_in_the_range_of_rcc_csr_after_standby() {
    let mut b = bench();
    b.ranges_after(4, 5).enter(0b100).press();
    b.modify(RCC + APB3ENR, 0, LPTIM1EN).set(LPTIM1 + 0x10, 1).set(LPTIM1 + 0x18, 0xFFFF);
    b.after(Time::from_us(20)).set(LPTIM1 + 0x10, 0b101).after(Time::from_ms(10));
    let count = b.read(LPTIM1 + 0x1C);
    assert!((19_900..20_100).contains(&count), "{count}");
}

/// The chip is in Run mode after NRST has ended Shutdown: a wake-up pin only
/// sets its flag.
#[test]
fn a_wake_up_event_after_nrst_changes_no_register() {
    let mut b = bench();
    b.enter(0b110).mcu.reset(Reset::External).unwrap();
    b.after(Time::from_us(30)).clocked().set(PWR + pwr::WUCR1, 1);
    b.mcu.drive(b.pa0, Drive::High);
    b.after(Time::from_us(10));
    assert_eq!((b.read(PWR + pwr::WUCR1), b.read(PWR + pwr::WUSR)), (1, 1));
}

/// The LDO is on after a reset, though the SMPS had just been selected.
///
/// RM0456 rev 7 section 10.10.16: REGS is 0 after a reset.
#[test]
fn a_reset_ends_a_change_of_the_regulator() {
    let mut b = bench();
    b.set(PWR + pwr::CR3, REGSEL).mcu.reset(Reset::External).unwrap();
    b.clocked();
    assert_eq!(b.read(PWR + pwr::SVMSR) & 1 << 1, 0);
}
