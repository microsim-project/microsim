//! Tests of RCC on the STM32U545, on the whole chip: RM0456 rev 7 chapter 11
//! and DS14216 rev 5.

use microsim_asm::thumb_asm;
use microsim_core::sim::Time;
use microsim_core::{Component, ComponentFault, Fault};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::clocks::TOO_FAST;
use crate::stm32u545::{PART, Standalone, device};
use crate::{Config, Param};

/// RM0456 rev 7 table 6.
const RCC: u32 = 0x4602_0C00;
const FLASH_ACR: u32 = 0x4002_2000;

/// Does nothing, for ever.
pub const SPIN: &[u8] = thumb_asm!(".word 0x20001000, main\n .thumb_func\nmain:\n nop\n b main");

/// The chip, with typical oscillators, spinning.
pub fn chip() -> Standalone {
    with(Param::Typical)
}

/// The chip with the oscillators that `param` gives it, spinning.
pub fn with(param: Param) -> Standalone {
    of(Config::new(device()).params(param).skip_start_up())
}

/// The chip of `config`, spinning.
pub fn of(config: Config) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    spin(&mut mcu);
    mcu
}

/// Load the program that spins.
pub fn spin(mcu: &mut Standalone) {
    mcu.load(&elf_parse(SPIN, EM_ARM).unwrap()).unwrap();
}

/// RCC refusing something it does not model.
pub fn refusal<T>(what: &'static str) -> Result<T, Fault> {
    refusal_of("RCC", what)
}

/// `peripheral` refusing something it does not model.
pub fn refusal_of<T>(peripheral: &str, what: &'static str) -> Result<T, Fault> {
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = PeripheralFault::Unmodelled { what };
    let fault = ComponentFault::Peripheral { peripheral: peripheral.into(), fault };
    Err(Fault::Component { component, fault })
}

pub fn read(mcu: &mut Standalone, offset: u32) -> u32 {
    mcu.read(RCC + offset, Size::Word).unwrap()
}

pub fn write(mcu: &mut Standalone, offset: u32, value: u32) -> Result<(), Fault> {
    mcu.write(RCC + offset, Size::Word, value)
}

/// Run the chip for `time`.
pub fn pass(mcu: &mut Standalone, time: Time) {
    let until = mcu.sim.now() + time;
    mcu.advance_to(until).unwrap();
}

/// The cycles of HCLK in the next millisecond.
fn khz(mcu: &mut Standalone) -> u64 {
    let before = mcu.cpu.now();
    pass(mcu, Time::from_ms(1));
    mcu.cpu.now() - before
}

/// Whether HCLK is `expected` kHz, to a cycle or two in a millisecond.
#[track_caller]
pub fn assert_khz(mcu: &mut Standalone, expected: u64) {
    let khz = khz(mcu);
    assert!(khz.abs_diff(expected) <= 3, "{khz} kHz, not {expected}");
}

/// Give the flash, SRAM1 and SRAM2 the wait state that 25 MHz needs in range 4
/// (RM0456 rev 7 tables 54 and 47).
pub fn one_wait_state(mcu: &mut Standalone) {
    mcu.write(FLASH_ACR, Size::Word, 1).unwrap();
    // RAMCFGEN, section 11.8.29.
    let enabled = read(mcu, reg::AHB1ENR);
    write(mcu, reg::AHB1ENR, enabled | 1 << 17).unwrap();
    for control in [0x4002_6000, 0x4002_6040] {
        mcu.write(control, Size::Word, 1 << 16).unwrap();
    }
}

/// RCC_ICSCR1 with MSIRGSEL and the ranges `msis` and `msik`.
fn ranges(msis: u32, msik: u32) -> u32 {
    msis << 28 | msik << 24 | MSIRGSEL
}

/// RM0456 rev 7 sections 11.8.1 to 11.8.52: the reset values, with the fields
/// that are the chip's own at 0.
#[test]
fn the_registers_start_at_their_reset_values() {
    let mut mcu = chip();
    for (offset, value) in [
        (reg::CR, 0x0000_0035),
        (reg::ICSCR1, 0x4400_0000),
        (reg::ICSCR2, 0x0008_4210),
        (reg::ICSCR3, 0x0010_0000),
        (reg::CFGR1, 0),
        (reg::CFGR2, 0),
        (reg::CFGR3, 0),
        (reg::PLL1DIVR, 0x0101_0280),
        (reg::PLL2CFGR, 0),
        (reg::PLL2DIVR, 0x0101_0280),
        (reg::PLL2FRACR, 0),
        (reg::PLL3CFGR, 0),
        (reg::PLL3DIVR, 0x0101_0280),
        (reg::PLL3FRACR, 0),
        (reg::AHB1ENR, 0xD000_0100),
        (reg::AHB2ENR1, 0x4000_0000),
        (reg::AHB3ENR, 0x8000_0000),
        (reg::AHB1SMENR, 0xFFFF_FFFF),
        (reg::BDCR, 0),
        (reg::CSR, 0x0C00_4400),
    ] {
        assert_eq!(read(&mut mcu, offset), value, "{offset:#x}");
    }
}

/// RM0456 rev 7 table 113: the sixteen ranges of the MSI. DS14216 rev 5 table
/// 83 has the oscillator of ranges 8 to 11 at 3.08 MHz. In voltage range 4, the
/// MSIS is limited to 24 MHz (RM0456 rev 7 table 115).
#[test]
fn the_msi_has_sixteen_ranges() {
    let mut mcu = chip();
    one_wait_state(&mut mcu);
    let khz = [
        24_000, 16_000, 12_000, 4_000, 2_000, 1_333, 1_000, 3_080, 1_540, 1_027, 770, 400, 200,
        133, 100,
    ];
    for (range, khz) in (1..).zip(khz) {
        write(&mut mcu, reg::ICSCR1, ranges(range, 4)).unwrap();
        assert_eq!(read(&mut mcu, reg::ICSCR1), ranges(range, 4));
        assert_khz(&mut mcu, khz);
    }
    let what = "the MSI at 48 MHz in voltage range 4, which allows 24 MHz (RM0456 rev 7 table 115)";
    assert_eq!(write(&mut mcu, reg::ICSCR1, ranges(0, 4)), refusal(what));
    assert_eq!(write(&mut mcu, reg::ICSCR1, ranges(4, 0)), refusal(what), "MSIK too");
}

/// DS14216 rev 5 table 83: a chip's MSI is off by up to 1.5 percent, and each
/// of its four oscillators has limits of its own.
#[test]
fn each_oscillator_of_the_msi_is_off_by_its_own_error() {
    let mut mcu = with(Param::Maximum);
    one_wait_state(&mut mcu);
    for (range, khz) in [(1, 24_350), (4, 4_060), (8, 3_120), (12, 405)] {
        write(&mut mcu, reg::ICSCR1, ranges(range, 4)).unwrap();
        assert_khz(&mut mcu, khz);
    }
}

/// RM0456 rev 7 section 11.8.2: MSIRGSEL at 0 has the ranges from RCC_CSR,
/// which are both 4, and "Write 0 has no effect".
#[test]
fn the_ranges_count_once_msirgsel_is_set() {
    let mut mcu = chip();
    write(&mut mcu, reg::ICSCR1, 0x5400_0000).unwrap();
    assert_khz(&mut mcu, 4_000);
    write(&mut mcu, reg::ICSCR1, ranges(5, 4)).unwrap();
    assert_khz(&mut mcu, 2_000);
    write(&mut mcu, reg::ICSCR1, 0x6400_0000).unwrap();
    assert_eq!(read(&mut mcu, reg::ICSCR1), ranges(6, 4));
    assert_khz(&mut mcu, 1_333);
}

/// RM0456 rev 7 section 11.8.2: "MSIKRANGE must NOT be modified when MSIK is on
/// and NOT ready." DS14216 rev 5 table 83: it starts in 4 cycles of MSIRC1 and
/// 11 of its own, 3.75 us in range 4.
#[test]
fn a_range_may_not_change_while_its_clock_starts() {
    let mut mcu = chip();
    write(&mut mcu, reg::CR, MSISON).unwrap();
    pass(&mut mcu, Time::from_us(2));
    assert_eq!(read(&mut mcu, reg::CR), MSISON | MSISRDY, "MSIKRDY drops after six cycles");
    write(&mut mcu, reg::CR, MSISON | MSIKON).unwrap();
    pass(&mut mcu, Time::from_us(3));
    assert_eq!(read(&mut mcu, reg::CR), MSISON | MSISRDY | MSIKON);
    let what = "a change of the range of MSIS or MSIK before it is ready (RM0456 rev 7 section \
                11.8.2)";
    assert_eq!(write(&mut mcu, reg::ICSCR1, ranges(4, 5)), refusal(what));
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(read(&mut mcu, reg::CR), 0x35);
    write(&mut mcu, reg::ICSCR1, ranges(4, 5)).unwrap();
    assert_eq!(read(&mut mcu, reg::CR), 0x35);
}

/// RM0456 rev 7 section 11.4.9: "A switch from one clock source to another
/// occurs only if the target clock source is ready". Section 11.4.2: the HSI16
/// is 16 MHz, and DS14216 rev 5 table 82 has it start in 2.5 us.
#[test]
fn sysclk_switches_to_the_hsi16_once_it_is_ready() {
    let mut mcu = chip();
    one_wait_state(&mut mcu);
    write(&mut mcu, reg::CFGR1, HSI16).unwrap();
    assert_khz(&mut mcu, 4_000);
    write(&mut mcu, reg::CR, 0x35 | HSION).unwrap();
    pass(&mut mcu, Time::from_us(2));
    assert_eq!(read(&mut mcu, reg::CFGR1), HSI16, "SWS is still MSIS");
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(read(&mut mcu, reg::CR), 0x35 | HSION | HSIRDY);
    assert_eq!(read(&mut mcu, reg::CFGR1), HSI16 << 2 | HSI16);
    assert_khz(&mut mcu, 16_000);
}

/// RM0456 rev 7 table 54: range 4 allows 12 MHz without a wait state.
#[test]
fn a_clock_faster_than_the_flash_allows_is_refused() {
    let mut mcu = chip();
    write(&mut mcu, reg::CR, 0x35 | HSION).unwrap();
    pass(&mut mcu, Time::from_us(4));
    assert_eq!(write(&mut mcu, reg::CFGR1, HSI16), refusal(TOO_FAST));
    assert_eq!(read(&mut mcu, reg::CFGR1), 0, "a refused write changes nothing");
    one_wait_state(&mut mcu);
    write(&mut mcu, reg::CFGR1, HSI16).unwrap();
}

/// RM0456 rev 7 section 11.4.9: "When a clock source is used directly or
/// through the PLL as a system clock, it is not possible to stop it."
#[test]
fn the_system_clock_stays_on_as_its_bit_is_written_0() {
    let mut mcu = chip();
    write(&mut mcu, reg::CR, MSIKON).unwrap();
    assert_eq!(read(&mut mcu, reg::CR), 0x35);
    let what = "switching a clock off that is asked to be SYSCLK";
    one_wait_state(&mut mcu);
    write(&mut mcu, reg::CR, 0x35 | HSION).unwrap();
    write(&mut mcu, reg::CFGR1, HSI16).unwrap();
    assert_eq!(write(&mut mcu, reg::CR, 0x35), refusal(what));
    pass(&mut mcu, Time::from_us(4));
    write(&mut mcu, reg::CR, 0).unwrap();
    pass(&mut mcu, Time::from_us(4));
    assert_eq!(read(&mut mcu, reg::CR), HSION | HSIRDY);
    assert_khz(&mut mcu, 16_000);
}

/// RM0456 rev 7 section 11.8.1: "Once the HSION bit is cleared, HSIRDY goes low
/// after six HSI16 clock cycles", 375 ns. The manual does not say what becomes
/// of an oscillator that is switched on again before that.
#[test]
fn hsirdy_drops_six_cycles_after_hsion() {
    let mut mcu = chip();
    write(&mut mcu, reg::CR, 0x35 | HSION).unwrap();
    pass(&mut mcu, Time::from_us(4));
    write(&mut mcu, reg::CR, 0x35).unwrap();
    assert_eq!(read(&mut mcu, reg::CR), 0x35 | HSIRDY);
    let what = "switching a clock on again before its ready flag in RCC_CR drops";
    assert_eq!(write(&mut mcu, reg::CR, 0x35 | HSION), refusal(what));
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(read(&mut mcu, reg::CR), 0x35);
}

/// DS14216 rev 5 tables 84 and 85: the HSI48 and the SHSI start in 2.5 us, and
/// 6 at most. RM0456 rev 7 section 11.8.1: "Once the SHSION bit is cleared,
/// SHSIRDY goes low after six SHSI clock cycles", 125 ns.
#[test]
fn the_hsi48_and_the_shsi_have_their_ready_flags() {
    let hsi48 = (HSI48ON, HSI48RDY, HSI48RDYF, 0);
    let shsi = (SHSION, SHSIRDY, SHSIRDYF, SHSIRDY);
    for (param, before) in [(Param::Typical, 2_000), (Param::Maximum, 5_500)] {
        for (on, ready, flag, after) in [hsi48, shsi] {
            let mut mcu = with(param);
            write(&mut mcu, reg::CIER, HSI48RDYF | SHSIRDYF).unwrap();
            write(&mut mcu, reg::CR, 0x35 | on).unwrap();
            pass(&mut mcu, Time::from_ns(before));
            assert_eq!((read(&mut mcu, reg::CR), read(&mut mcu, reg::CIFR)), (0x35 | on, 0));
            pass(&mut mcu, Time::from_us(1));
            assert_eq!(read(&mut mcu, reg::CR), 0x35 | on | ready);
            assert_eq!(read(&mut mcu, reg::CIFR), flag);
            write(&mut mcu, reg::CR, 0x35).unwrap();
            assert_eq!(read(&mut mcu, reg::CR), 0x35 | after);
            pass(&mut mcu, Time::from_ns(500));
            assert_eq!(read(&mut mcu, reg::CR), 0x35);
            write(&mut mcu, reg::CR, 0x35 | on).unwrap();
            pass(&mut mcu, Time::from_us(10));
            mcu.reset(Reset::Software).unwrap();
            assert_eq!(read(&mut mcu, reg::CR), 0x35);
        }
    }
}

/// Section 11.8.1 has the same for SHSIRDY.
#[test]
fn the_shsi_may_not_start_again_before_shsirdy_drops() {
    let mut mcu = chip();
    write(&mut mcu, reg::CR, 0x35 | SHSION).unwrap();
    pass(&mut mcu, Time::from_us(4));
    write(&mut mcu, reg::CR, 0x35).unwrap();
    let what = "switching a clock on again before its ready flag in RCC_CR drops";
    assert_eq!(write(&mut mcu, reg::CR, 0x35 | SHSION), refusal(what));
}

/// RM0456 rev 7 section 11.8.7: HPRE divides SYSCLK by 2 to 16 and by 64 to
/// 512.
#[test]
fn the_ahb_prescaler_divides_sysclk() {
    let mut mcu = chip();
    for (hpre, divider) in [
        (0, 1),
        (7, 1),
        (8, 2),
        (9, 4),
        (10, 8),
        (11, 16),
        (12, 64),
        (13, 128),
        (14, 256),
        (15, 512),
    ] {
        write(&mut mcu, reg::CFGR2, hpre).unwrap();
        assert_eq!(read(&mut mcu, reg::CFGR2), hpre);
        assert_khz(&mut mcu, 4_000 / divider);
    }
}

/// RM0456 rev 7 sections 11.8.7 and 11.8.8: PPRE1, PPRE2 and PPRE3 divide HCLK
/// by 1, 2, 4, 8 or 16.
#[test]
fn the_apb_prescalers_divide_hclk() {
    for (ppre, divider) in [(0, 1), (3, 1), (4, 2), (5, 4), (6, 8), (7, 16)] {
        let tree = Tree { cfgr2: ppre << 8 | 4 << 4, cfgr3: ppre << 4, ..Tree::RESET };
        assert_eq!(tree.apb_dividers(), [2, divider, divider], "{ppre}");
    }
    let mut mcu = chip();
    write(&mut mcu, reg::CFGR2, 0x740).unwrap();
    write(&mut mcu, reg::CFGR3, 0x70).unwrap();
    assert_eq!((read(&mut mcu, reg::CFGR2), read(&mut mcu, reg::CFGR3)), (0x740, 0x70));
}

/// RM0456 rev 7 sections 11.8.18 to 11.8.20: HSIRDYF is set "when the HSI16
/// clock becomes stable and HSIRDYIE = 1", and HSIRDYC clears it.
#[test]
fn a_clock_sets_its_flag_when_it_becomes_ready() {
    let mut mcu = chip();
    write(&mut mcu, reg::CIER, HSIRDYF | MSISRDYF).unwrap();
    write(&mut mcu, reg::CR, 0x35 | HSION).unwrap();
    assert_eq!(read(&mut mcu, reg::CIFR), 0, "the MSIS was ready before MSISRDYIE");
    pass(&mut mcu, Time::from_us(4));
    assert_eq!(read(&mut mcu, reg::CIFR), HSIRDYF);
    write(&mut mcu, reg::CICR, MSISRDYF).unwrap();
    assert_eq!(read(&mut mcu, reg::CIFR), HSIRDYF);
    write(&mut mcu, reg::CICR, HSIRDYF).unwrap();
    assert_eq!((read(&mut mcu, reg::CIFR), read(&mut mcu, reg::CICR)), (0, 0));
}

/// RM0456 rev 7 table 186: RCC's interrupt is vector 9.
///
/// The firmware reads NVIC_ISPR0 over and over.
#[test]
fn a_ready_flag_requests_the_interrupt() {
    let poll = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r1, [r0]
            b main
        "
    );
    let mut mcu = chip();
    mcu.load(&elf_parse(poll, EM_ARM).unwrap()).unwrap();
    mcu.cpu.r[0] = 0xE000_E200;
    write(&mut mcu, reg::CIER, HSIRDYF).unwrap();
    write(&mut mcu, reg::CR, 0x35 | HSION).unwrap();
    pass(&mut mcu, Time::from_us(2));
    assert_eq!(mcu.cpu.r[1], 0);
    pass(&mut mcu, Time::from_us(10));
    assert_eq!(mcu.cpu.r[1], 1 << 9);
}

/// RM0456 rev 7 section 11.8.50: RCC_CSR is "Reset by system reset, except
/// reset flags by power reset only". Section 11.3.2: every source of a reset
/// acts on NRST, which PINRSTF tells of.
#[test]
fn a_reset_adds_its_flags_until_rmvf_or_a_power_reset() {
    let mut mcu = chip();
    mcu.reset(Reset::Software).unwrap();
    assert_eq!(read(&mut mcu, reg::CSR), 0x1C00_4400);
    write(&mut mcu, reg::CSR, RMVF | 0x4400).unwrap();
    assert_eq!(read(&mut mcu, reg::CSR), 0x4400);
    mcu.reset(Reset::WindowWatchdog).unwrap();
    assert_eq!(read(&mut mcu, reg::CSR), 0x4400_4400);
    mcu.reset(Reset::Watchdog).unwrap();
    assert_eq!(read(&mut mcu, reg::CSR), 0x6400_4400);
    mcu.reset(Reset::PowerOn).unwrap();
    assert_eq!(read(&mut mcu, reg::CSR), 0x0C00_4400);
}

/// RM0456 rev 7 section 11.3.2: "A system reset sets all registers to their
/// reset values".
#[test]
fn a_reset_puts_the_clocks_back() {
    let mut mcu = chip();
    write(&mut mcu, reg::ICSCR1, ranges(7, 7)).unwrap();
    write(&mut mcu, reg::CFGR2, 8).unwrap();
    write(&mut mcu, reg::AHB2ENR1, 0x4000_0001).unwrap();
    assert_khz(&mut mcu, 500);
    mcu.reset(Reset::Software).unwrap();
    assert_eq!(read(&mut mcu, reg::ICSCR1), 0x4400_0000);
    assert_eq!((read(&mut mcu, reg::CFGR2), read(&mut mcu, reg::AHB2ENR1)), (0, 0x4000_0000));
    assert_khz(&mut mcu, 4_000);
}

/// RM0456 rev 7 section 11.8.50: "MSISSRANGE can be written only when MSIRGSEL
/// = 1", has ranges 4 to 8, and "does not change the current MSIS frequency".
#[test]
fn the_ranges_after_standby_are_kept() {
    let mut mcu = chip();
    let what = "changing RCC_CSR's MSISSRANGE or MSIKSRANGE with RCC_ICSCR1's MSIRGSEL clear";
    assert_eq!(write(&mut mcu, reg::CSR, 0x5400), refusal(what));
    write(&mut mcu, reg::ICSCR1, ranges(4, 4)).unwrap();
    write(&mut mcu, reg::CSR, 0x8500).unwrap();
    assert_eq!(read(&mut mcu, reg::CSR), 0x0C00_8500);
    assert_khz(&mut mcu, 4_000);
    let what = "a reserved value of RCC_CSR's MSISSRANGE or MSIKSRANGE";
    assert_eq!(write(&mut mcu, reg::CSR, 0x9400), refusal(what));
    assert_eq!(write(&mut mcu, reg::CSR, 0x4300), refusal(what));
}

/// RM0456 rev 7 section 11.8.32: PWREN is bit 2 of RCC_AHB3ENR. The flash's
/// clock "can be disabled only when the flash memory is in power-down mode"
/// (section 11.8.29), which has no model.
#[test]
fn the_enable_registers_switch_gates_and_keep_the_memories_on() {
    let mut mcu = chip();
    write(&mut mcu, reg::AHB3ENR, 0x8000_0004).unwrap();
    assert_eq!(read(&mut mcu, reg::AHB3ENR), 0x8000_0004);
    write(&mut mcu, reg::AHB1ENR, 0xC000_0101).unwrap();
    assert_eq!(read(&mut mcu, reg::AHB1ENR), 0xC000_0101, "the backup SRAM's may stop");
    let sram = "switching off the clock of an SRAM";
    assert_eq!(write(&mut mcu, reg::AHB1ENR, 0x4000_0100), refusal(sram));
    assert_eq!(write(&mut mcu, reg::AHB2ENR1, 0), refusal(sram));
    assert_eq!(write(&mut mcu, reg::AHB3ENR, 0), refusal(sram));
    let flash = "switching off the clock of the flash (RCC_AHB1ENR FLASHEN)";
    assert_eq!(write(&mut mcu, reg::AHB1ENR, 0xC000_0000), refusal(flash));
    let what = "setting a reserved bit in an RCC clock enable register";
    assert_eq!(write(&mut mcu, reg::AHB2ENR1, 0x4000_0020), refusal(what), "no port F");
}

/// RM0456 rev 7 sections 11.8.21 to 11.8.28: a reset register has the bit of a
/// peripheral where its enable register has it, 0x28 above. FLASH, GTZC1, the
/// WWDG, PWR and the RTC have none.
#[test]
fn the_reset_registers_have_the_peripherals_bits() {
    let mut mcu = chip();
    for (offset, bits) in [
        (0x60, 0x0003_100F),
        (0x64, 0x089F_14DF),
        (0x68, 0x0000_0010),
        (0x6C, 0x0000_0661),
        (0x74, 0x017C_403F),
        (0x78, 0x0000_0222),
        (0x7C, 0x0127_7800),
        (0x80, 0x0010_F8E2),
    ] {
        write(&mut mcu, offset, bits).unwrap();
        assert_eq!(read(&mut mcu, offset), bits, "{offset:#x}");
        write(&mut mcu, offset, 0).unwrap();
        for bit in (0..32).map(|bit| 1 << bit).filter(|bit| bits & bit == 0) {
            let what = "setting a reserved bit in a peripheral reset register of RCC";
            assert_eq!(write(&mut mcu, offset, bit), refusal(what), "{offset:#x} {bit:#x}");
        }
    }
}

/// ST's `HAL_DeInit` sets the bits of every STM32U5, though RM0456 rev 7
/// section 11.8.21 has of those that the chip lacks: "consider this bit as
/// reserved and keep it at reset value."
#[test]
fn the_reset_of_every_peripheral_by_the_hal_is_taken() {
    let mut mcu = chip();
    for (offset, all, bits) in [
        (0x60, 0x0007_100F, 0x0003_100F),
        (0x64, 0x19BF_55FF, 0x089F_14DF),
        (0x68, 0x0000_0111, 0x0000_0010),
        (0x74, 0x027E_403F, 0x017C_403F & 0x027E_403F),
        (0x78, 0x0080_0222, 0x0000_0222),
        (0x7C, 0x0067_7800, 0x0027_7800),
    ] {
        write(&mut mcu, offset, all).unwrap();
        assert_eq!(read(&mut mcu, offset), bits, "{offset:#x}");
        write(&mut mcu, offset, 0).unwrap();
    }
}

/// RM0456 rev 7 sections 11.8.46 to 11.8.48: the fields of the peripherals that
/// the STM32U545 has. RNGSEL is 1, as 3 is reserved, SAI1SEL,
/// MDF1SEL and ADF1SEL 4, as 5 to 7 are, and ADCDACSEL 5, as 6 and 7 are.
#[test]
fn the_kernel_clock_registers_keep_the_fields_of_the_chip() {
    let mut mcu = chip();
    for (offset, bits) in
        [(reg::CCIPR1, 0xEE00_0000), (reg::CCIPR2, 0x0030_5884), (reg::CCIPR3, 0x0004_D000)]
    {
        write(&mut mcu, offset, bits).unwrap();
        assert_eq!(read(&mut mcu, offset), bits);
    }
    let what = "SysTick on the LSI or the LSE (RCC_CCIPR1 SYSTICKSEL)";
    assert_eq!(write(&mut mcu, reg::CCIPR1, 1 << 22), refusal(what));
    assert_eq!(write(&mut mcu, reg::CCIPR1, 1 << 2), refusal(RESERVED), "no USART2");
}

/// RM0456 rev 7 section 11.8: the registers take "word, half-word, and byte
/// access".
#[test]
fn the_registers_take_bytes_and_half_words() {
    let mut mcu = chip();
    mcu.write(RCC + reg::CR + 1, Size::Byte, HSION >> 8).unwrap();
    assert_eq!(mcu.read(RCC + reg::CR, Size::Half), Ok(0x135));
    mcu.write(RCC + reg::ICSCR1 + 2, Size::Half, ranges(5, 5) >> 16).unwrap();
    assert_khz(&mut mcu, 2_000);
    mcu.write(RCC + reg::CSR + 2, Size::Byte, RMVF >> 16).unwrap();
    assert_eq!(read(&mut mcu, reg::CSR), 0x4400);
}

/// RM0456 rev 7 section 11.8.51: with TZEN = 0, RCC_SECCFGR "is read as 0, and
/// the register write is ignored". Section 11.8.49: RCC_BDCR is write-protected
/// until DBP is set.
#[test]
fn some_registers_ignore_writes() {
    let mut mcu = chip();
    for (offset, value) in
        [(reg::SECCFGR, 0x1FFF), (reg::BDCR, 1), (reg::PRIVCFGR, 1), (reg::CIFR, 0x1FFF)]
    {
        write(&mut mcu, offset, value).unwrap();
        assert_eq!(read(&mut mcu, offset), 0, "{offset:#x}");
    }
}

/// RM0456 rev 7 sections 11.8.7 and 11.8.8: a bus clock may be off "when none
/// of the" bus's "peripherals are used and when their clocks are disabled".
/// The caches, the flash and the SRAMs go on.
#[test]
fn the_clock_of_a_bus_without_peripherals_may_be_off() {
    let mut mcu = chip();
    let used = "switching off the clock of a bus (RCC_CFGR2 or RCC_CFGR3) with a peripheral on it \
                enabled";
    let stopped = "enabling a peripheral on a bus whose clock is off (RCC_CFGR2 or RCC_CFGR3)";
    // CRC, GPIOA, OCTOSPI1, TIM2, I2C4, USART1 and SPI3.
    for (register, bit, enr, enable) in [
        (reg::CFGR2, 1 << 16, reg::AHB1ENR, 1 << 12),
        (reg::CFGR2, 1 << 17, reg::AHB2ENR1, 1),
        (reg::CFGR2, 1 << 18, reg::AHB2ENR2, 1 << 4),
        (reg::CFGR2, 1 << 19, reg::APB1ENR1, 1),
        (reg::CFGR2, 1 << 19, reg::APB1ENR2, 1 << 1),
        (reg::CFGR2, 1 << 20, reg::APB2ENR, 1 << 14),
        (reg::CFGR3, 1 << 17, reg::APB3ENR, 1 << 5),
    ] {
        let old = read(&mut mcu, enr);
        write(&mut mcu, enr, old | enable).unwrap();
        assert_eq!(write(&mut mcu, register, bit), refusal(used), "{enr:#x}");
        write(&mut mcu, enr, old).unwrap();
        write(&mut mcu, register, bit).unwrap();
        assert_eq!(read(&mut mcu, register), bit);
        assert_eq!(write(&mut mcu, enr, old | enable), refusal(stopped), "{enr:#x}");
        write(&mut mcu, enr, old).unwrap();
        write(&mut mcu, register, 0).unwrap();
        write(&mut mcu, enr, old | enable).unwrap();
        write(&mut mcu, enr, old).unwrap();
    }
}

#[test]
fn what_rcc_does_not_model_is_refused() {
    let mut mcu = chip();
    for (offset, value, what) in [
        (reg::PLL1FRACR, 1, RESERVED),
        (reg::PLL3FRACR, 1 << 16, RESERVED),
        (reg::PLL1CFGR, 1 << 5, RESERVED),
        (reg::PLL1CFGR, 9 << 12, "a reserved value of RCC_PLL1CFGR's PLL1MBOOST"),
        (reg::PLL1DIVR, 1 << 31, RESERVED),
        (reg::CR, 0x35 | 1 << 11, RESERVED),
        (reg::ICSCR1, 0x4410_0000, RESERVED),
        (reg::ICSCR2, 1 << 20, RESERVED),
        (reg::ICSCR3, 1 << 21, RESERVED),
        (reg::ICSCR3, 1 << 12, RESERVED),
        (reg::CFGR1, 1 << 8, RESERVED),
        (reg::CFGR2, 1 << 14, RESERVED),
        (reg::CFGR3, 1, RESERVED),
        (reg::CFGR3, 1 << 16, "switching off the clock of AHB3 (RCC_CFGR3 AHB3DIS), RCC's own"),
        (reg::PLL2CFGR, 1 << 12, RESERVED),
        (reg::PLL3CFGR, 1 << 12, RESERVED),
        (reg::PLL3DIVR, 1 << 23, RESERVED),
        (reg::CIER, 1 << 10, RESERVED),
        (reg::AHB1SMENR, 0, SLEEP_CLOCKS),
        (reg::SRDAMR, 1, RESERVED),
        (reg::PRIVCFGR, 4, "setting a reserved bit of RCC_PRIVCFGR or PWR_PRIVCFGR"),
    ] {
        assert_eq!(write(&mut mcu, offset, value), refusal(what), "{offset:#x}");
    }
    // Section 11.8 has nothing at 0x04.
    assert!(mcu.read(RCC + 4, Size::Word).is_err());
}

/// RM0456 rev 7 section 11.8.45: the bits of RCC_SRDAMR that the chip has are
/// kept until a reset.
#[test]
fn srdamr_keeps_the_autonomous_modes_until_a_reset() {
    let mut mcu = chip();
    write(&mut mcu, reg::SRDAMR, 0xBE30_F8E0).unwrap();
    assert_eq!(read(&mut mcu, reg::SRDAMR), 0xBE30_F8E0);
    mcu.reset(Reset::External).unwrap();
    assert_eq!(read(&mut mcu, reg::SRDAMR), 0);
}
