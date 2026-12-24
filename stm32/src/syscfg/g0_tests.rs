//! SYSCFG tests, on a whole STM32G071 whose core sleeps while the test reads
//! and writes registers, as a debugger would.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Stop;
use microsim_core::sim::net::Level;
use microsim_core::{Component, ComponentFault, Fault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32g071::device;

const SYSCFG: u32 = 0x4001_0000;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_APBENR1: u32 = 0x4002_103C;
const RCC_APBENR2: u32 = 0x4002_1040;
const GPIOB_MODER: u32 = 0x5000_0400;
const TIM16: u32 = 0x4001_4400;
const TIM17: u32 = 0x4001_4800;
const USART3: u32 = 0x4000_4800;
const USART4: u32 = 0x4000_4C00;
const LPUART1: u32 = 0x4000_8000;

// RM0444 rev 6 section 22.4: TIMx_CCMR1, TIMx_CCER and TIMx_BDTR, with OC1M's
// forced active, CC1E and MOE.
const TIM_CCMR1: u32 = 0x18;
const TIM_CCER: u32 = 0x20;
const TIM_BDTR: u32 = 0x44;
const FORCED_ACTIVE: u32 = 0b101 << 4;
const CC1E: u32 = 1 << 0;
const MOE: u32 = 1 << 15;

// RM0444 rev 6 sections 33.8.1 and 33.8.5, and 34.7.1 and 34.7.5: USART_CR1
// and USART_BRR, and LPUART_CR1 and LPUART_BRR, with UE, TE and TXEIE.
const USART_CR1: u32 = 0x00;
const USART_BRR: u32 = 0x0C;
const UE: u32 = 1 << 0;
const TE: u32 = 1 << 3;
const TXEIE: u32 = 1 << 7;

/// IR_MOD's 10, USART4 on the STM32G071. RM0444 rev 6 section 8.1.1.
const ENVELOPE_USART4: u32 = 0b10 << 6;

/// Sleeps in a WFI loop.
const SLEEP: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
);

/// SYSCFG refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(Fault::Component {
        component: Component { reference: "U1".into(), value: Some("STM32G071RBT".into()) },
        fault: ComponentFault::Peripheral {
            peripheral: "SYSCFG".into(),
            fault: PeripheralFault::Unmodelled { what },
        },
    })
}

struct Bench {
    mcu: Standalone,
}

/// An STM32G071 in an LQFP64 with SYSCFG clocked.
fn bench() -> Bench {
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&parse_elf(SLEEP, EM_ARM).unwrap()).unwrap();
    let mut b = Bench { mcu };
    b.clock();
    b
}

impl Bench {
    /// Clock SYSCFG: RCC_APBENR2's SYSCFGEN, RM0444 rev 6 section 5.4.16.
    fn clock(&mut self) {
        let apbenr2 = self.mcu.read(RCC_APBENR2, Size::Word).unwrap();
        self.mcu.write(RCC_APBENR2, Size::Word, apbenr2 | 1).unwrap();
    }

    fn read(&mut self, offset: u32) -> Result<u32, Fault> {
        self.mcu.read(SYSCFG + offset, Size::Word)
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(SYSCFG + offset, Size::Word, value)
    }

    fn set(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self.settle()
    }

    /// Set the bits `bits` of the register at `addr`.
    fn enable(&mut self, addr: u32, bits: u32) -> &mut Self {
        let value = self.mcu.read(addr, Size::Word).unwrap();
        self.set(addr, value | bits)
    }

    /// Let the chip run for a few cycles.
    fn settle(&mut self) -> &mut Self {
        let time = self.mcu.time_of_cycle(self.mcu.cycles() + 10);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        self
    }

    fn itline(&mut self, line: u32) -> Result<u32, Fault> {
        self.read(reg::ITLINE0 + 4 * line)
    }

    /// Enable `usart`'s transmitter with TXEIE, so that its TXE, set while
    /// nothing is to be sent, requests its interrupt.
    fn transmitting(&mut self, usart: u32, brr: u32) -> &mut Self {
        self.set(usart + USART_BRR, brr).set(usart + USART_CR1, UE | TE | TXEIE)
    }
}

/// The configuration registers read as 0 after reset, MEM_MODE as main flash,
/// which the chip boots from.
///
/// RM0444 rev 6 sections 8.1.1 and 8.1.2.
#[test]
fn the_configuration_registers_reset_to_0_when_booting_from_main_flash() {
    let mut b = bench();
    assert_eq!(b.read(reg::CFGR1), Ok(0));
    assert_eq!(b.read(reg::CFGR2), Ok(0));
}

/// BOOSTEN, the remaps, IR_POL, IR_MOD and the Fm+ bits of the pins, I2C1 and
/// I2C2 read back as written.
///
/// RM0444 rev 6 section 8.1.1.
#[test]
fn cfgr1_reads_back_what_was_written() {
    let mut b = bench();
    let value = BOOSTEN | PA11_RMP | PA12_RMP | IR_POL | 0b01 << 6 | FMP | I2C2_FMP;
    b.write(reg::CFGR1, value).unwrap();
    assert_eq!(b.read(reg::CFGR1), Ok(value));
}

/// I2C3_FMP, bit 24, is "only significant on devices integrating the
/// corresponding peripheral", which the STM32G071 does not, and the bits
/// above and from 11 to 15 are reserved. So is bit 2.
///
/// RM0444 rev 6 section 8.1.1 and table 1.
#[test]
fn reserved_bits_of_cfgr1_are_refused() {
    let mut b = bench();
    for bit in [2, 11, 15, 24, 25, 31] {
        assert_eq!(
            b.write(reg::CFGR1, 1 << bit),
            refused("a reserved bit of SYSCFG_CFGR1"),
            "bit {bit}"
        );
    }
}

/// The strobes of UCPD's pull-downs act on UCPD, which has no model.
///
/// RM0444 rev 6 section 8.1.1.
#[test]
fn the_strobes_of_ucpd_are_refused() {
    let mut b = bench();
    let what = "the strobe of UCPD's pull-downs (SYSCFG_CFGR1 UCPDx_STROBE), as UCPD has no model";
    assert_eq!(b.write(reg::CFGR1, UCPD1_STROBE), refused(what));
    assert_eq!(b.write(reg::CFGR1, UCPD2_STROBE), refused(what));
}

/// The lock bits are "set by software and cleared by a system reset": writing
/// 0 leaves them set.
///
/// RM0444 rev 6 section 8.1.2.
#[test]
fn the_locks_are_cleared_only_by_a_reset() {
    let mut b = bench();
    let locks = LOCKUP_LOCK | SRAM_PARITY_LOCK | ECC_LOCK;
    b.write(reg::CFGR2, locks).unwrap();
    b.write(reg::CFGR2, 0).unwrap();
    assert_eq!(b.read(reg::CFGR2), Ok(locks));
    b.mcu.reset(Reset::External).unwrap();
    b.clock();
    assert_eq!(b.read(reg::CFGR2), Ok(0));
}

/// SRAM_PEF is set on an SRAM parity error, which the model never has, and
/// cleared by writing 1: it reads 0.
///
/// RM0444 rev 6 section 8.1.2.
#[test]
fn sram_pef_reads_0() {
    let mut b = bench();
    b.write(reg::CFGR2, SRAM_PEF).unwrap();
    assert_eq!(b.read(reg::CFGR2), Ok(0));
}

/// PVD_LOCK locks PWR's PVDE and the PVD's thresholds, and connects the PVD to
/// the timers' break inputs. The PVD has no model.
///
/// RM0444 rev 6 section 8.1.2.
#[test]
fn pvd_lock_is_refused() {
    let mut b = bench();
    let what = "locking the PVD, which has no model (SYSCFG_CFGR2 PVD_LOCK)";
    assert_eq!(b.write(reg::CFGR2, PVD_LOCK), refused(what));
}

/// The clamping diodes' bits are "only significant on devices integrating
/// switchable clamping diodes", which table 1 does not give the STM32G071.
///
/// RM0444 rev 6 section 8.1.2 and table 1.
#[test]
fn reserved_bits_of_cfgr2_are_refused() {
    let mut b = bench();
    for bit in [4, 7, 9, 16, 23, 24, 31] {
        assert_eq!(
            b.write(reg::CFGR2, 1 << bit),
            refused("a reserved bit of SYSCFG_CFGR2"),
            "bit {bit}"
        );
    }
}

/// The STM32G0 has no SYSCFG_CFGR3: RM0444 rev 6 section 8.1.35 has no
/// register at offset 0x3C.
#[test]
fn the_g0_has_no_cfgr3() {
    let mut b = bench();
    assert!(b.read(reg::CFGR3).is_err());
}

/// The STM32G071 has an ITLINE register for each of the 32 lines, also those
/// whose sources it lacks, which read 0.
///
/// RM0444 rev 6 sections 8.1.3 to 8.1.34.
#[test]
fn each_of_the_32_itlines_reads() {
    let mut b = bench();
    for line in 0..32 {
        assert_eq!(b.itline(line), Ok(0), "line {line}");
    }
}

/// GPIO PA11, which PA11_RMP leaves without a pin, reads 0, whatever its own
/// mode, and its output does not reach the pin, which PA9 then has. So for
/// PA12 and PA10 with PA12_RMP.
///
/// RM0444 rev 6 section 8.1.1 leaves it open. A revision B STM32G071 on a
/// NUCLEO-G071RB reads GPIOA_IDR bits 11 and 12 as 0 with PA11 and PA12 as
/// outputs driving high or as inputs with pull-ups, while bits 9 and 10 follow
/// PA9's and PA10's own settings on those pins (ENG-1147, 2026-12-24).
#[test]
fn a_gpio_that_a_remap_leaves_without_its_pin_reads_0() {
    // RM0444 rev 6 sections 5.4.13, 5.4.16, 7.4.1, 7.4.4 and 7.4.6: GPIOAEN,
    // SYSCFGEN, GPIOA_MODER, GPIOA_PUPDR and GPIOA_ODR.
    const GPIOA: u32 = 0x5000_0000;
    for (gpio, pin, remap) in [(11, 9, 1 << 3), (12, 10, 1 << 4)] {
        let mut b = bench();
        b.set(RCC_IOPENR, 1).enable(RCC_APBENR2, 1).set(SYSCFG + reg::CFGR1, remap);
        let moder = b.mcu.read(GPIOA, Size::Word).unwrap();
        // The remapped GPIO an output driving high, the other an input with a
        // pull-down.
        b.set(GPIOA + 0x14, 1 << gpio).set(GPIOA + 0x0C, 0b10 << (2 * pin));
        b.set(GPIOA, moder & !(0b11 << (2 * gpio) | 0b11 << (2 * pin)) | 0b01 << (2 * gpio));
        let idr = b.mcu.read(GPIOA + 0x10, Size::Word).unwrap();
        assert_eq!(idr >> pin & 1, 0, "PA{pin} reads its pull-down");
        assert_eq!(idr >> gpio & 1, 0, "PA{gpio}");
        // The remapped GPIO an input with a pull-up.
        b.set(GPIOA + 0x0C, 0b10 << (2 * pin) | 0b01 << (2 * gpio));
        b.set(GPIOA, moder & !(0b11 << (2 * gpio) | 0b11 << (2 * pin)));
        assert_eq!(b.mcu.read(GPIOA + 0x10, Size::Word).unwrap() >> gpio & 1, 0, "PA{gpio}");
    }
}

/// ITLINE16 shows TIM3's UIF only while UIE is set: setting UIE shows a flag
/// that is set already, and clearing it withdraws the line.
///
/// RM0444 rev 6 section 8.1.19 says only that the bit is "set by hardware when
/// there is corresponding interrupt request pending". A revision B STM32G071 on
/// a NUCLEO-G071RB reads ITLINE16 as 0 with UIF set and UIE clear, 1 with UIE
/// set, and 0 once UIE is cleared again, and NVIC's request goes with it
/// (ENG-1147, 2026-12-24).
#[test]
fn itline16_shows_tim3s_uif_only_while_uie_is_set() {
    // RM0444 rev 6 sections 5.4.15 and 22.4: TIM3EN, TIM3_EGR's UG and
    // TIM3_DIER's UIE.
    const TIM3: u32 = 0x4000_0400;
    let mut b = bench();
    b.enable(RCC_APBENR1, 1 << 1).set(TIM3 + 0x14, 1);
    assert_eq!(b.mcu.read(TIM3 + 0x10, Size::Word), Ok(1), "UIF");
    assert_eq!(b.itline(16), Ok(0));
    b.set(TIM3 + 0x0C, 1);
    assert_eq!(b.itline(16), Ok(1));
    b.set(TIM3 + 0x0C, 0);
    assert_eq!(b.itline(16), Ok(0));
}

/// USART3, USART4 and LPUART1 share line 29, which ITLINE29 shows at bits 0,
/// 1 and 2.
///
/// RM0444 rev 6 section 8.1.32.
#[test]
fn usart3_usart4_and_lpuart1_show_at_bits_0_to_2_of_itline29() {
    // RM0444 rev 6 section 5.4.15: USART3EN, USART4EN and LPUART1EN.
    for (usart, enable, brr, bit) in
        [(USART3, 1 << 18, 0x10, 0), (USART4, 1 << 19, 0x10, 1), (LPUART1, 1 << 20, 0x1000, 2)]
    {
        let mut b = bench();
        b.enable(RCC_APBENR1, enable).transmitting(usart, brr);
        assert_eq!(b.itline(29), Ok(1 << bit), "{usart:#x}");
    }
    let mut b = bench();
    b.enable(RCC_APBENR1, 0b111 << 18);
    b.transmitting(USART4, 0x10).transmitting(LPUART1, 0x1000);
    assert_eq!(b.itline(29), Ok(0b110));
}

/// A timer channel whose CC1E is clear gives the IRTIM a low, so IR_OUT stays
/// high, with SYSCFG clocked or not.
///
/// RM0444 rev 6 chapter 27 leaves both open. A revision B STM32G071 on a
/// NUCLEO-G071RB keeps IR_OUT high with TIM17 in PWM mode and CC1E clear, or
/// with TIM16 forced active and CC1E clear, where both set make IR_OUT follow
/// the carrier. With SYSCFG's clock disabled in RCC_APBENR2, IR_OUT follows a
/// PWM carrier as before (ENG-1147, 2026-12-24).
#[test]
fn a_channel_with_cc1e_clear_gives_the_irtim_a_low() {
    // RM0444 rev 6 sections 5.4.13 and 5.4.16: GPIOBEN, SYSCFGEN, TIM16EN and
    // TIM17EN. PB9 carries IR_OUT at AF0. Section 23.4: ARR, CCR1, PWM mode 1
    // and CEN.
    for (tim16, tim17) in [(CC1E, 0), (0, CC1E)] {
        let mut b = bench();
        b.set(RCC_IOPENR, 1 << 1).enable(RCC_APBENR2, 1 | 0b11 << 17);
        let moder = b.mcu.read(GPIOB_MODER, Size::Word).unwrap();
        b.set(GPIOB_MODER, moder & !(0b11 << 18) | 0b10 << 18);
        b.set(TIM16 + TIM_CCMR1, FORCED_ACTIVE).set(TIM16 + TIM_CCER, tim16);
        b.set(TIM16 + TIM_BDTR, MOE);
        b.set(TIM17 + 0x2C, 9).set(TIM17 + 0x34, 5).set(TIM17 + TIM_CCMR1, 0b110 << 4);
        b.set(TIM17 + TIM_CCER, tim17).set(TIM17 + TIM_BDTR, MOE).set(TIM17, 1);
        let pb9 = b.mcu.pad("PB9").unwrap();
        for _ in 0..20 {
            b.settle();
            assert_eq!(b.mcu.nets().level(pb9), Level::High, "{tim16} {tim17}");
        }
    }
}

/// IR_MOD's 10 selects USART4's TX as the envelope on the STM32G071, and
/// not USART2's, which has no level while its transmitter is off.
///
/// RM0444 rev 6 section 8.1.1: "10: USART4 on STM32G071xx and STM32G081xx",
/// and chapter 27 and figure 278. IR_OUT is low while the carrier, TIM17's
/// CH1, and the envelope are high, as RM0490 rev 6 figure 217 draws it for the
/// STM32C0.
#[test]
fn ir_mod_10_selects_usart4_on_the_g071() {
    let mut b = bench();
    // RM0444 rev 6 sections 5.4.13 to 5.4.16: GPIOBEN, USART4EN, TIM16EN and
    // TIM17EN. PB9 carries IR_OUT at AF0 (DS12232 rev 5 table 14), to which
    // GPIOB_AFRH resets.
    b.set(RCC_IOPENR, 1 << 1).enable(RCC_APBENR1, 1 << 19).enable(RCC_APBENR2, 0b11 << 17);
    let moder = b.mcu.read(GPIOB_MODER, Size::Word).unwrap();
    b.set(GPIOB_MODER, moder & !(0b11 << 18) | 0b10 << 18);
    b.set(TIM17 + TIM_CCMR1, FORCED_ACTIVE).set(TIM17 + TIM_CCER, CC1E).set(TIM17 + TIM_BDTR, MOE);
    b.set(USART4 + USART_BRR, 0x10).set(USART4 + USART_CR1, UE | TE);
    b.set(SYSCFG + reg::CFGR1, ENVELOPE_USART4);
    assert_eq!(b.mcu.nets().level(b.mcu.pad("PB9").unwrap()), Level::Low);
}
