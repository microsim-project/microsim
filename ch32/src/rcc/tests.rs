//! Tests of RCC against the CH32V003 Reference Manual V1.9 ("RM") and the
//! Datasheet V1.8 ("DS").

use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;

use crate::testing::*;

const CTLR: u32 = RCC_CTLR;
const CFGR0: u32 = RCC_CFGR0;
const INTR: u32 = 0x4002_1008;
const APB2PRSTR: u32 = 0x4002_100C;
const APB1PRSTR: u32 = 0x4002_1010;
const AHBPCENR: u32 = 0x4002_1014;
const APB1PCENR: u32 = 0x4002_101C;
const RSTSCKR: u32 = 0x4002_1024;

/// RCC_CTLR after a reset, with HSICAL at 0.
const CTLR_RESET: u32 = 0x83;
const HSION: u32 = 1;
const HSIRDY: u32 = 1 << 1;
const HSEON: u32 = 1 << 16;
const HSERDY: u32 = 1 << 17;
const PLLON: u32 = 1 << 24;
const PLLRDY: u32 = 1 << 25;
const PLLSRC: u32 = 1 << 16;
/// PA1PA2_RM in AFIO_PCFR1.
const PA1PA2_RM: u32 = 1 << 15;

fn device_config() -> crate::Config {
    crate::Config::new(crate::ch32v003::device())
}

/// RM table 3-1.
#[test]
fn the_registers_start_as_the_manual_says() {
    let mut mcu = bare(device_config());
    for (register, value) in [
        (CTLR, CTLR_RESET),
        (CFGR0, 0x20),
        (INTR, 0),
        (APB2PRSTR, 0),
        (APB1PRSTR, 0),
        (AHBPCENR, 0x4),
        (RCC_APB2PCENR, 0),
        (APB1PCENR, 0),
        (RSTSCKR, 0x0C00_0000),
    ] {
        assert_eq!(read(&mut mcu, register), value, "{register:#x}");
    }
}

/// RM section 3.4.2: HPRE is 0010, SYSCLK divided by 3, after a reset. RM
/// section 3.3.2.1: the HSI has 24 MHz.
#[test]
fn the_chip_starts_at_8_mhz() {
    assert_eq!(bare(device_config()).chip.clock().hz(), 8 * MHZ);
}

/// RM section 3.4.2, HPRE.
#[test]
fn hpre_divides_the_system_clock() {
    let mut mcu = chip();
    let dividers = [1, 2, 3, 4, 5, 6, 7, 8, 2, 4, 8, 16, 32, 64, 128, 256];
    for (hpre, divider) in (0..).zip(dividers) {
        if divider == 7 {
            refused(&mut mcu, CFGR0, hpre << 4, "whole number of hertz");
            continue;
        }
        set(&mut mcu, CFGR0, hpre << 4);
        assert_eq!(read(&mut mcu, CFGR0), hpre << 4);
        assert_eq!(mcu.chip.clock().hz(), 24 * MHZ / divider, "{hpre:04b}");
    }
}

/// RM section 3.4.1: PLLRDY is set once the PLL has locked. RM section 3.4.2:
/// SW 10 selects the PLL, which section 3.3.2.3 has double its input, and SWS
/// shows it.
#[test]
fn the_pll_doubles_the_hsi_once_it_has_locked() {
    let mut mcu = chip();
    set(&mut mcu, FLASH_ACTLR, 1);
    set(&mut mcu, CTLR, CTLR_RESET | PLLON);
    assert_eq!(read(&mut mcu, CTLR), CTLR_RESET | PLLON);
    wait(&mut mcu, Time::from_us(101));
    assert_eq!(read(&mut mcu, CTLR), CTLR_RESET | PLLON | PLLRDY);
    set(&mut mcu, CFGR0, 0b10);
    assert_eq!(read(&mut mcu, CFGR0), 0b1010);
    assert_eq!(mcu.chip.clock().hz(), 48 * MHZ);
}

/// RM section 3.3.5.1: "Switching between clock sources must occur only when
/// the target clock source is ready."
#[test]
fn switching_to_a_clock_that_is_not_ready_is_refused() {
    let mut mcu = chip();
    set(&mut mcu, FLASH_ACTLR, 1);
    refused(&mut mcu, CFGR0, 0b01, "not ready");
    refused(&mut mcu, CFGR0, 0b10, "not ready");
    set(&mut mcu, CTLR, CTLR_RESET | PLLON);
    refused(&mut mcu, CFGR0, 0b10, "not ready");
    refused(&mut mcu, CFGR0, 0b11, "SW = 11");
}

/// RM section 16.3.1: LATENCY 0 is for a SYSCLK of up to 24 MHz. It is SYSCLK
/// that counts, and not the HCLK that HPRE makes of it.
#[test]
fn a_system_clock_too_fast_for_the_flash_is_refused_even_with_a_slow_hclk() {
    let mut mcu = chip();
    set(&mut mcu, CTLR, CTLR_RESET | PLLON);
    wait(&mut mcu, Time::from_us(101));
    refused(&mut mcu, CFGR0, 0b0011 << 4 | 0b10, "FLASH_ACTLR LATENCY");
    set(&mut mcu, FLASH_ACTLR, 1);
    set(&mut mcu, CFGR0, 0b0011 << 4 | 0b10);
    assert_eq!(mcu.chip.clock().hz(), 12 * MHZ);
    refused(&mut mcu, FLASH_ACTLR, 0, "FLASH_ACTLR LATENCY");
}

/// DS table 3-10: the HSE starts in 2 ms. RM section 3.4.2: SW 01 selects it,
/// and PLLSRC 1 is the HSE.
#[test]
fn the_hse_runs_the_chip_directly_and_through_the_pll() {
    let mut mcu = chip();
    crystal_add(&mut mcu, 8 * MHZ);
    set(&mut mcu, AFIO_PCFR1, PA1PA2_RM);
    set(&mut mcu, CTLR, CTLR_RESET | HSEON);
    wait(&mut mcu, Time::from_us(1_990));
    assert_eq!(read(&mut mcu, CTLR), CTLR_RESET | HSEON);
    wait(&mut mcu, Time::from_us(20));
    assert_eq!(read(&mut mcu, CTLR), CTLR_RESET | HSEON | HSERDY);
    set(&mut mcu, CFGR0, PLLSRC | 0b01);
    assert_eq!(read(&mut mcu, CFGR0), PLLSRC | 0b0101);
    assert_eq!(mcu.chip.clock().hz(), 8 * MHZ);
    set(&mut mcu, CTLR, CTLR_RESET | HSEON | PLLON);
    wait(&mut mcu, Time::from_us(101));
    set(&mut mcu, CFGR0, PLLSRC | 0b10);
    assert_eq!(mcu.chip.clock().hz(), 16 * MHZ);
}

/// RM section 7.3.2.1: PA1PA2_RM is "set to 1 when connected to an external
/// crystal pin".
#[test]
fn the_hse_needs_its_pins_from_afio_until_it_is_off() {
    let mut mcu = chip();
    crystal_add(&mut mcu, 8 * MHZ);
    refused(&mut mcu, CTLR, CTLR_RESET | HSEON, "PA1PA2_RM");
    set(&mut mcu, AFIO_PCFR1, PA1PA2_RM);
    set(&mut mcu, CTLR, CTLR_RESET | HSEON);
    refused(&mut mcu, AFIO_PCFR1, 0, "while HSEON is set");
    set(&mut mcu, CTLR, CTLR_RESET);
    set(&mut mcu, AFIO_PCFR1, 0);
}

/// DS table 3-10: the HSE takes 4 to 25 MHz.
#[test]
fn the_hse_needs_a_crystal_of_4_to_25_mhz() {
    for (hz, taken) in [(4 * MHZ - 1, false), (4 * MHZ, true), (25 * MHZ, true), (26 * MHZ, false)]
    {
        let mut mcu = chip();
        crystal_add(&mut mcu, hz);
        set(&mut mcu, AFIO_PCFR1, PA1PA2_RM);
        assert_eq!(mcu.write(CTLR, Size::Word, CTLR_RESET | HSEON).is_ok(), taken, "{hz}");
    }
    let mut mcu = chip();
    set(&mut mcu, AFIO_PCFR1, PA1PA2_RM);
    refused(&mut mcu, CTLR, CTLR_RESET | HSEON, "without an HSE crystal");
}

/// RM section 3.4.6: SRAMEN acts in Sleep mode, where only the DMA would
/// notice.
#[test]
fn sramen_can_be_clear_while_the_dma_is_off() {
    let mut mcu = chip();
    set(&mut mcu, AHBPCENR, 0);
    assert_eq!(read(&mut mcu, AHBPCENR), 0);
    refused(&mut mcu, AHBPCENR, 1, "SRAMEN");
    set(&mut mcu, AHBPCENR, 0b101);
    refused(&mut mcu, AHBPCENR, 1, "SRAMEN");
    assert_eq!(read(&mut mcu, AHBPCENR), 0b101);
}

/// RM section 3.4.1: HSIRDY takes 6 cycles of the HSI to clear after HSION is
/// cleared, which are 250 ns. DS table 3-11: the HSI starts in 10 µs.
#[test]
fn hsirdy_drops_6_cycles_after_hsion_and_returns_after_the_start_up() {
    let mut mcu = chip();
    crystal_add(&mut mcu, 24 * MHZ);
    set(&mut mcu, AFIO_PCFR1, PA1PA2_RM);
    set(&mut mcu, CTLR, CTLR_RESET | HSEON);
    wait(&mut mcu, Time::from_us(2_001));
    set(&mut mcu, CFGR0, 0b01);
    let running = CTLR_RESET | HSEON | HSERDY;
    set(&mut mcu, CTLR, running & !HSION);
    assert_eq!(read(&mut mcu, CTLR), running & !HSION);
    refused(&mut mcu, CTLR, running, "before HSIRDY drops");
    wait(&mut mcu, Time::from_ns(500));
    assert_eq!(read(&mut mcu, CTLR), running & !(HSION | HSIRDY));
    set(&mut mcu, CTLR, running);
    wait(&mut mcu, Time::from_us(9));
    assert_eq!(read(&mut mcu, CTLR), running & !HSIRDY);
    wait(&mut mcu, Time::from_us(2));
    assert_eq!(read(&mut mcu, CTLR), running);
}

/// RM section 3.4.1: HSION and PLLON cannot be cleared while the system clock
/// needs them. RM section 3.4.2: PLLSRC "can only be written when the PLL is
/// off".
#[test]
fn a_clock_in_use_cannot_be_turned_off_or_changed() {
    let mut mcu = chip();
    refused(&mut mcu, CTLR, CTLR_RESET & !HSION, "HSION clear");
    set(&mut mcu, FLASH_ACTLR, 1);
    set(&mut mcu, CTLR, CTLR_RESET | PLLON);
    refused(&mut mcu, CFGR0, PLLSRC | 0x20, "PLLSRC");
    wait(&mut mcu, Time::from_us(101));
    set(&mut mcu, CFGR0, 0b10);
    refused(&mut mcu, CTLR, CTLR_RESET, "clearing PLLON");
    refused(&mut mcu, CTLR, CTLR_RESET & !HSION | PLLON, "HSION clear");
    set(&mut mcu, CFGR0, 0);
    set(&mut mcu, CTLR, CTLR_RESET);
    assert_eq!(read(&mut mcu, CTLR), CTLR_RESET, "PLLRDY drops with PLLON");
}

/// RM sections 3.4.1 to 3.4.9.
#[test]
fn what_has_no_model_in_rcc_is_refused_by_name() {
    let mut mcu = chip();
    for (register, value, text) in [
        (CTLR, CTLR_RESET | 1 << 2, "reserved bit in RCC_CTLR"),
        (CTLR, CTLR_RESET | 1 << 18, "HSEBYP"),
        (CTLR, CTLR_RESET ^ 1 << 3, "HSITRIM"),
        (CFGR0, 0x20 | 1 << 8, "reserved bit in RCC_CFGR0"),
        (CFGR0, 0x20 | 0b100 << 24, "MCO"),
        (INTR, 1 << 9, "reserved bit in RCC_INTR"),
        (AHBPCENR, 1, "SRAMEN"),
        (RCC_APB2PCENR, 1 << 1, "reserved bit"),
        (APB1PCENR, 1 << 1, "reserved bit"),
        (RSTSCKR, 1 << 2, "reserved bit in RCC_RSTSCKR"),
        (0x4002_1020, 0, "RCC"),
    ] {
        refused(&mut mcu, register, value, text);
    }
    assert!(mcu.read(CTLR, Size::Half).is_err());
}

/// RM section 3.4.3: writing the clear bits of RCC_INTR clears its flags. WCH's
/// start-up code writes 0x009F_0000, with the reserved bit 17 among them.
#[test]
fn the_start_up_codes_write_to_intr_is_taken() {
    let mut mcu = chip();
    set(&mut mcu, INTR, 0x009F_0000);
    assert_eq!(read(&mut mcu, INTR), 0);
}

/// RM section 3.4.3: a flag is set as its clock becomes ready, if its interrupt
/// is enabled, and its clear bit clears it. The HSI is ready from the reset on,
/// before its enable.
#[test]
fn a_ready_flag_is_set_as_its_clock_becomes_ready() {
    let mut mcu = chip();
    set(&mut mcu, INTR, 0b1_1101 << 8);
    set(&mut mcu, RSTSCKR, 1);
    wait(&mut mcu, Time::from_us(70));
    assert_eq!(read(&mut mcu, INTR), 0b1_1101 << 8);
    wait(&mut mcu, Time::from_us(20));
    assert_eq!(read(&mut mcu, INTR), 0b1_1101 << 8 | 1, "the LSI takes 80 us");
    set(&mut mcu, CTLR, CTLR_RESET | 1 << 24);
    wait(&mut mcu, Time::from_us(110));
    assert_eq!(read(&mut mcu, INTR), 0b1_1101 << 8 | 0b1_0001);
    set(&mut mcu, INTR, 0b1_1101 << 8 | 1 << 16);
    assert_eq!(read(&mut mcu, INTR), 0b1_1101 << 8 | 0b1_0000);
    set(&mut mcu, INTR, 1 << 20);
    assert_eq!(read(&mut mcu, INTR), 0);
}

/// The program sleeps until the PLL has locked, and RCC's interrupt, number 19,
/// wakes it. RM table 6-1 and section 3.4.3.
#[test]
fn the_pll_wakes_the_core_as_it_locks() {
    let mcu = run(asm!(
        "
        li a0, 0x40021000
        lui a2, 0xe000e
        la a1, handler
        csrw mtvec, a1
        lui a1, 0x80
        sw a1, 0x100(a2)
        csrsi mstatus, 8
        li a1, 0x1000
        sw a1, 8(a0)
        lw a1, 0(a0)
        lui a3, 0x1000
        or a1, a1, a3
        sw a1, 0(a0)
        wfi
        lw a5, 0(a0)
        srli a5, a5, 25
        j .
        .balign 4
        handler:
        csrr a4, mcause
        lui a1, 0x100
        sw a1, 8(a0)
        mret
        "
    ));
    assert_eq!((mcu.cpu.x(14), mcu.cpu.x(15)), (0x8000_0013, 1));
}

/// RM section 3.4.7: bit 3 is read-only at 0. ch32fun sets it with the enables
/// of the ports.
#[test]
fn the_clock_of_the_missing_port_b_cannot_be_turned_on() {
    let mut mcu = chip();
    set(&mut mcu, RCC_APB2PCENR, 0b11_1101);
    assert_eq!(read(&mut mcu, RCC_APB2PCENR), 0b11_0101);
}

/// RM section 3.3.6: the clock security system acts when the HSE fails, which a
/// crystal of the model does not. ch32fun sets CSSON in all its programs.
#[test]
fn the_clock_security_system_can_be_turned_on() {
    let mut mcu = chip();
    set(&mut mcu, CTLR, CTLR_RESET | 1 << 19);
    assert_eq!(read(&mut mcu, CTLR), CTLR_RESET | 1 << 19);
}

/// RM section 3.4.2: ADCPRE can be read and written.
#[test]
fn adcpre_reads_back() {
    let mut mcu = chip();
    set(&mut mcu, CFGR0, 0x20 | 0b1_1111 << 11);
    assert_eq!(read(&mut mcu, CFGR0), 0x20 | 0b1_1111 << 11);
}

/// RM section 3.4.9: each cause of a reset has its flag, and RMVF clears them.
/// A power-on reset clears the others.
#[test]
fn rstsckr_says_why_the_chip_was_reset() {
    let mut mcu = chip();
    set(&mut mcu, RSTSCKR, 1 << 24);
    assert_eq!(read(&mut mcu, RSTSCKR), 0);
    for (cause, flags) in
        [(Reset::External, 1 << 26), (Reset::Software, 0b101 << 26), (Reset::PowerOn, 0b11 << 26)]
    {
        mcu.reset(cause).unwrap();
        wait(&mut mcu, Time::from_ms(20));
        assert_eq!(read(&mut mcu, RSTSCKR), flags, "{cause:?}");
    }
}

/// RM sections 6.5.2.6 and 3.4.9: the program resets the chip with RESETSYS in
/// PFIC_CFGR and its key, and finds SFTRSTF set. PORRSTF was cleared.
#[test]
fn the_program_can_reset_the_chip() {
    let mut mcu = run(asm!(
        "
        li a0, 0x40021000
        lw a1, 0x24(a0)
        slli a2, a1, 3
        bltz a2, .
        lui a2, 0x1000
        sw a2, 0x24(a0)
        lui a0, 0xe000e
        li a1, 0xbeef0080
        sw a1, 0x48(a0)
        j .
        "
    ));
    assert_eq!(read(&mut mcu, RSTSCKR) & 0b11 << 27, 0b10 << 27);
}

/// A reset puts the clock back to 8 MHz: RM section 3.4.2.
#[test]
fn a_reset_puts_the_clocks_back() {
    let mut mcu = chip();
    set(&mut mcu, CFGR0, 0);
    assert_eq!(mcu.chip.clock().hz(), 24 * MHZ);
    mcu.reset(Reset::Software).unwrap();
    wait(&mut mcu, Time::from_ms(20));
    assert_eq!(mcu.chip.clock().hz(), 8 * MHZ);
    assert_eq!((read(&mut mcu, CFGR0), read(&mut mcu, RCC_APB2PCENR)), (0x20, 0));
}

/// RM section 3.4.9: LSIRDY is set once the LSI, which LSION turns on, is
/// stable. DS table 3-12: after 80 µs.
#[test]
fn lsirdy_follows_lsion_after_the_start_up() {
    let mut mcu = chip();
    set(&mut mcu, RSTSCKR, 1 << 24 | 1);
    assert_eq!(read(&mut mcu, RSTSCKR), 1);
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(read(&mut mcu, RSTSCKR), 0b11);
}

/// RM section 3.4.4: IOPCRST resets port C.
#[test]
fn a_reset_bit_resets_its_peripheral() {
    let mut mcu = chip();
    pins_set_up(&mut mcu, GPIOC, &[1], 0b0001);
    set(&mut mcu, APB2PRSTR, 1 << 4);
    set(&mut mcu, APB2PRSTR, 0);
    assert_eq!(read(&mut mcu, GPIOC), 0x4444_4444);
}

/// RM section 3.4.7: a peripheral without its clock does not answer.
#[test]
fn a_port_without_its_clock_is_refused() {
    let mut mcu = bare(device_config());
    refused(&mut mcu, GPIOC, 0, "clock disabled in RCC");
    refused(&mut mcu, AFIO_PCFR1, 0, "clock disabled in RCC");
}
