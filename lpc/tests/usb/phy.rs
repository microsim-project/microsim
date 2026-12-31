//! USBPHY, the PHY of USB1: chapter 44.

use super::high::{
    CLKGATE, CLR, CTRL, PHY, PLL_EN_USB_CLKS, PLL_POWER, PLL_REG_ENABLE, PLL_SIC, PWD, SET, SFTRST,
    USB1_PHY,
};
use super::*;

const TOG: u32 = 0xC;
const TX: u32 = PHY + 0x10;
const RX: u32 = PHY + 0x20;
const DETECT: u32 = PHY + 0xC0;
const ANALOG: u32 = PHY + 0x100;
const PLL_LOCK: u32 = 1 << 31;

/// A PHY with its clock, as after reset.
fn phy() -> Bench {
    let mut b = Bench::sleeping();
    b.write(AHBCLKCTRLSET2, USB1_PHY);
    b
}

/// Table 832. The registers that set, clear and toggle bits read as the one
/// that they belong to.
#[test]
fn the_registers_reset_to_the_values_of_the_manual() {
    let mut b = phy();
    for (register, value) in [
        (PWD, 0x001E_1C00),
        (TX, 0x0A00_0402),
        (RX, 0),
        (CTRL, 0xC000_0000),
        (PLL_SIC, 0x00D1_2000),
        (ANALOG, 0x0A00_0402),
    ] {
        for other in [0, SET, CLR, TOG] {
            assert_eq!(b.read(register + other), value, "{register:#x}");
        }
    }
}

/// Section 44.6.
#[test]
fn bits_are_set_cleared_and_toggled() {
    let mut b = phy();
    b.write(CTRL + CLR, SFTRST);
    for (register, bits) in [
        (PWD, [1 << 10, 1 << 11]),
        (TX, [1 << 2, 1 << 8]),
        (RX, [1 << 0, 1 << 4]),
        (CTRL, [1 << 14, 1 << 15]),
        (PLL_SIC, [1 << 6, 1 << 5]),
        (ANALOG, [1 << 10, 0]),
    ] {
        let both = bits[0] | bits[1];
        b.write(register + CLR, both);
        let rest = b.read(register);
        assert_eq!(rest & both, 0, "{register:#x}");
        b.write(register + SET, bits[0]);
        assert_eq!(b.read(register), rest | bits[0], "{register:#x}");
        b.write(register + TOG, both);
        assert_eq!(b.read(register), rest | bits[1], "{register:#x}");
        b.write(register, rest | both);
        assert_eq!(b.read(register), rest | both, "{register:#x}");
    }
}

/// Table 845: SFTRST resets PWD, TX, RX and CTRL, and holds them.
#[test]
fn sftrst_resets_the_registers_but_for_the_pll() {
    let mut b = phy();
    b.write(CTRL + CLR, SFTRST | CLKGATE);
    b.write(PWD, 0);
    b.write(TX + SET, 1);
    b.write(RX, 1);
    b.write(PLL_SIC + SET, PLL_REG_ENABLE);
    b.write(CTRL + SET, SFTRST);
    let registers = [PWD, TX, RX, CTRL, PLL_SIC];
    let expected = [0x001E_1C00, 0x0A00_0402, 0, 0xC000_0000, 0x00F1_2000];
    assert_eq!(registers.map(|register| b.read(register)), expected);
    for register in [PWD, TX, RX] {
        let mut b = phy();
        let value = b.read(register);
        assert!(b.refusal(register, value).contains("SFTRST"), "{register:#x}");
    }
}

/// Table 850: PLL_LOCK is 1 while the PLL is locked, which needs the crystal.
#[test]
fn the_pll_locks_on_the_crystal() {
    let mut b = Usb::high();
    assert_eq!(b.read(PLL_SIC), 0x81B0_3040 & !(1 << 23 | 1 << 24) | 6 << 22);
    // XTAL32M.
    b.write(PDRUNCFGSET0, 1 << 8);
    assert_eq!(b.read(PLL_SIC) & PLL_LOCK, 0);

    let mut b = Usb::high();
    b.write(PLL_SIC + CLR, PLL_POWER);
    assert_eq!(b.read(PLL_SIC) & PLL_LOCK, 0);

    let mut b = phy();
    b.write(PLL_SIC, 0x0190_2000);
    b.write(PLL_SIC + SET, PLL_REG_ENABLE);
    b.wait(Time::from_us(15)).unwrap();
    b.write(PLL_SIC + SET, PLL_POWER | PLL_EN_USB_CLKS);
    assert_eq!(b.read(PLL_SIC) & PLL_LOCK, 0);
}

/// Table 850: "SW must set this bit 15 us before settiing PLL_POWER to avoid
/// glitches on PLL output clock."
#[test]
fn the_regulator_of_the_pll_needs_15_us() {
    for (wait, is_ok) in [(14_900, false), (15_000, true)] {
        let mut b = phy();
        b.write(PLL_SIC, 0x0190_2000);
        b.write(PLL_SIC + SET, PLL_REG_ENABLE);
        b.wait(Time::from_ns(wait)).unwrap();
        assert_eq!(b.0.write(PLL_SIC + SET, Size::Word, PLL_POWER).is_ok(), is_ok, "{wait}");
    }
    let mut b = phy();
    b.wait(Time::from_us(20)).unwrap();
    assert!(b.refusal(PLL_SIC, 0x0190_3000).contains("15 µs"));
}

#[test]
fn what_has_no_model_is_a_fault() {
    for (register, value, what) in [
        // Reserved bits, REFBIAS_PWD_SEL and PLL_PREDIV.
        (PWD, 1, "reserved"),
        (TX + SET, 1 << 4, "reserved"),
        (RX, 4, "reserved"),
        (RX, 0x40, "reserved"),
        (CTRL + SET, 1 << 2, "reserved"),
        (PLL_SIC + SET, 1 << 19, "reserved"),
        (PLL_SIC + SET, 1 << 30, "reserved"),
        (ANALOG + SET, 1, "reserved"),
        // CTRL still has CLKGATE set, and PWD its bits.
        (CTRL + SET, 1 << 19, "wake-up"),
        (CTRL + SET, 1 << 20, "wake-up"),
        (DETECT, 0, "model"),
    ] {
        let mut b = phy();
        b.write(CTRL + CLR, SFTRST);
        let fault = b.refusal(register, value);
        assert!(fault.contains(what), "{register:#x} {value:#x}: {fault}");
    }
    // PLL_DIV_SEL is the reserved 3 after reset.
    let mut b = phy();
    b.write(PLL_SIC + SET, PLL_REG_ENABLE);
    b.wait(Time::from_us(20)).unwrap();
    assert!(b.refusal(PLL_SIC + SET, PLL_POWER).contains("reserved value of PLL_DIV_SEL"));
}

/// Table 73, PRESETCTRL2.
#[test]
fn a_reset_of_the_phy_alone_stops_its_clock() {
    let mut b = Usb::high();
    b.write(PRESETCTRLSET2, USB1_PHY);
    b.write(PRESETCTRLCLR2, USB1_PHY);
    let registers = [PWD, CTRL, PLL_SIC];
    let values = registers.map(|register| b.read(register));
    assert_eq!(values, [0x001E_1C00, 0xC000_0000, 0x00D1_2000]);
    assert!(b.refusal(DEVCMDSTAT, ON).contains("power for its PHY"));
}
