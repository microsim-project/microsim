//! What the STM32U599 and STM32U5A9 have more in Stop mode: the SRAMs of the
//! LTDC and of the GFXMMU. RM0456 rev 7.

use super::*;
use crate::{gfxmmu, ltdc, stm32u599};

const GPRAMPDS: u32 = 1 << 24;
const LTDC: u32 = 0x4001_6800;
const LTDC_GCR: u32 = LTDC + ltdc::reg::GCR;

fn bench() -> Bench {
    running_on(Config::new(stm32u599::device()))
}

/// LTDCEN of RCC_APB2ENR.
const LTDC_CLOCK: u32 = 1 << 26;

/// Clock the LTDC with R of PLL3 at 10 MHz, which voltage range 4 does not
/// have.
fn ltdc_clock(b: &mut Bench) {
    b.set(PWR + pwr::VOSR, VOS).after(Time::from_us(100));
    b.set(RCC + rcc::PLL3CFGR, 1 << 18 | FROM_MSIS);
    b.set(RCC + rcc::PLL3DIVR, 31 << 24 | 0x0001_0200 | 79);
    b.modify(RCC + rcc::CR, 0, PLL3ON).after(Time::from_us(100));
    b.modify(RCC + rcc::APB2ENR, 0, LTDC_CLOCK);
}

/// Section 10.10.2: with GPRAMPDS the "Graphic peripherals SRAM content" is
/// "lost in Stop modes", which the GFXMMU's look-up table is in. An entry that
/// is written again is there again.
#[test]
fn gprampds_has_the_gfxmmu_lose_its_table() {
    const LUT: u32 = 0x4002_C000 + gfxmmu::reg::LUT;
    for (cr2, lpms, is_kept) in
        [(0, 0, true), (0, 2, true), (1 << 10, 1, true), (GPRAMPDS, 0, false), (GPRAMPDS, 2, false)]
    {
        let mut b = bench();
        b.modify(RCC + rcc::AHB1ENR, 0, 1 << 19).set(LUT, 0x0003_0001).set(LUT + 4, 0x10);
        b.set(PWR + pwr::CR2, cr2).stop(lpms).press();
        let kept = b.mcu.read(LUT, Size::Word).ok();
        assert_eq!(kept, is_kept.then_some(0x0003_0001), "{cr2:#x} Stop {lpms}");
        b.set(LUT, 1).set(LUT + 4, 0);
        assert_eq!(b.read(LUT), 1);
    }
}

/// The note there: "LTDC SRAM content is always lost in Stop 2 and Stop 3
/// modes." In the others GPRAMPDS decides. The model has the CLUTs in it.
#[test]
fn the_ltdc_loses_its_cluts_in_stop_2_or_with_gprampds() {
    use ltdc::layer::{CLUTEN, LEN};
    for (cr2, lpms, is_kept) in
        [(0, 0, true), (0, 1, true), (0, 2, false), (GPRAMPDS, 0, false), (GPRAMPDS, 1, false)]
    {
        let mut b = bench();
        ltdc_clock(&mut b);
        b.set(LTDC + 0xC4, 0x0011_2233).modify(RCC + rcc::APB2ENR, LTDC_CLOCK, 0);
        b.modify(RCC + rcc::CR, PLL3ON, 0).set(PWR + pwr::VOSR, 0).after(Time::from_us(100));
        b.set(PWR + pwr::CR2, cr2).stop(lpms).press();
        ltdc_clock(&mut b);
        // One pixel of L8 through the CLUT, with time to fetch it at 4 MHz.
        for (offset, value) in [
            (0x0C, 0),
            (0x10, 1 << 16 | 1),
            (0x14, 19 << 16 | 2),
            (0x84, LEN | CLUTEN),
            (0x88, 1 << 16 | 1),
            (0x8C, 1 << 16 | 1),
            (0x94, 5),
            (0xAC, 0x2002_0000),
            (0xB0, 1 << 16 | 4),
            (0xB4, 1),
            (0x24, 1),
        ] {
            b.set(LTDC + offset, value);
        }
        b.set(LTDC_GCR, 1);
        let later = b.mcu.now() + Time::from_us(10);
        let shown = b.mcu.advance_to(later).map_err(|fault| fault.to_string());
        assert_eq!(shown.is_ok(), is_kept, "{cr2:#x} Stop {lpms}: {shown:?}");
    }
}

/// Stop mode with the display on is not covered by the manual.
#[test]
fn stop_mode_with_the_ltdc_on_is_refused() {
    let mut b = bench();
    ltdc_clock(&mut b);
    b.set(LTDC + 0x10, 1 << 16 | 1).set(LTDC + 0x14, 2 << 16 | 2).set(LTDC_GCR, 1);
    let fault = b.sleep(1).unwrap_err().to_string();
    assert!(fault.contains("LTDCEN"), "{fault}");
}
