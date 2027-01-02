//! The OTG_HS, as a device at full speed, on a whole STM32U595: RM0456 rev 7
//! chapter 73. What it shares with the OTG_FS has its tests there.

use super::*;
use crate::otg::hs::{REGISTERS, UTMI_HZ};
use crate::rcc::u5::{HSEON, pll};
use crate::stm32u595;
use crate::syscfg::u5::PHY_EN;
use crate::testing::crystal_place;

const SYSCFG: u32 = 0x4600_0400;
const OTGHSPHYCR: u32 = SYSCFG + 0x74;
/// OTGHSPHYEN of RCC_AHB2ENR1, section 11.8.30.
const PHY_BIT: u32 = 1 << 15;
/// Section 10.10.4.
pub const USBPWREN: u32 = 1 << 19;
pub const USBBOOSTEN: u32 = 1 << 20;
const VDD11USBDIS: u32 = 1 << 21;
/// CLKSEL of SYSCFG_OTGHSPHYCR for 32 and for 16 MHz, section 15.3.12.
const MHZ_32: u32 = 0b1011 << 2;
const MHZ_16: u32 = 0b0011 << 2;
/// OTG_GUSBCFG with the least TRDT.
pub const TURNAROUND: u32 = 9 << 10;
/// DSPD of OTG_DCFG for full speed, section 73.14.38.
const FULL: u32 = 0b01;

const MS: fn(u64) -> Time = Time::from_ms;
const US: fn(u64) -> Time = Time::from_us;

pub fn config_hs() -> Config {
    Config::new(stm32u595::device()).params(Param::Typical).skip_start_up()
}

/// A chip that runs `program`, and nothing else.
pub fn chip(program: &[u8]) -> Standalone {
    let mut mcu = Standalone::new(config_hs()).unwrap();
    mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    mcu
}

/// `mcu` with what the OTG_HS and its PHY need: the HSE at 32 MHz as SYSCLK and
/// for the PHY, a quarter of it for the booster, and range 1.
pub fn bring_up(mcu: Standalone) -> Bench {
    bring_up_at(mcu, 32_000_000, Host::new)
}

/// The same with a crystal of `hz` and the host that `host` adds.
pub fn bring_up_at(
    mut mcu: Standalone,
    hz: u64,
    host: impl FnOnce(&mut Builder, Pins, &'static str) -> Host,
) -> Bench {
    crystal_place(&mut mcu, ["PH0", "PH1"], hz, US(100));
    let mut b = Bench::around_with(mcu, host);
    b.modify(RCC + rcc::AHB2ENR1, 0, 1).modify(RCC + rcc::AHB3ENR, 0, 1 << 2);
    b.modify(RCC + rcc::APB3ENR, 0, 1 << 1).modify(PWR + VOSR, 0, 0b11 << 16).pass(US(100));
    b.modify(RCC + rcc::CR, 0, HSEON).pass(MS(1));
    // PLL1MBOOST is 2 for a division by 4.
    b.modify(RCC + rcc::PLL1CFGR, 0, pll::FROM_HSE | 2 << 12);
    b.modify(PWR + VOSR, 0, USBPWREN | USBBOOSTEN).modify(PWR + SVMCR, 0, USV).pass(US(100));
    b.modify(FLASH_ACR, 0b1111, 1).modify(RCC + rcc::CFGR1, 0b11, 0b10);
    b.modify(RCC + rcc::AHB2ENR1, 0, OTG_BIT | PHY_BIT);
    b.modify(OTGHSPHYCR, 0, MHZ_32).modify(OTGHSPHYCR, 0, PHY_EN).pass(US(1));
    b
}

fn new() -> Bench {
    of(SLEEP)
}

/// The same with `program`, and with the pull-downs of a host.
fn of(program: &[u8]) -> Bench {
    let mut mcu = chip(program);
    Bench::pulls_add(&mut mcu);
    bring_up(mcu)
}

/// Set up as a device at full speed, but for its session.
fn without_session() -> Bench {
    let mut b = new();
    device_set_up(&mut b);
    b
}

pub fn device_set_up(b: &mut Bench) {
    b.set(reg::GUSBCFG, FDMOD | TURNAROUND).set(reg::DCFG, RSVD_DCFG | FULL);
    b.set(reg::GINTSTS, u32::MAX).set(reg::DCTL, 0);
}

fn attach(b: &mut Bench) {
    device_set_up(b);
    b.set(reg::GOTGCTL, BVALOEN | BVALOVAL).pass(US(5));
}

/// The same after a reset by the host, and with its FIFOs.
fn ready() -> Bench {
    let mut b = new();
    attach(&mut b);
    b.host_reset();
    b.set_up();
    b
}

/// Section 73.14.63, for the registers of device mode. ES0553 rev 6 does not
/// have the erratum of CIDSCHG.
#[test]
fn registers_have_their_reset_values() {
    let mut b = new();
    let is_hosts =
        |offset| matches!(offset, reg::HNPTXSTS | reg::HPTXFSIZ | reg::HCFG..reg::HOST_END);
    for register in REGISTERS.iter().filter(|register| !is_hosts(register.offset)) {
        let value = b.read(register.offset);
        assert_eq!(value, register.reset.unwrap_or(value), "{}", register.name);
    }
    assert_eq!(b.read(reg::GINTSTS), 0x0400_0020);
    assert_eq!(b.read(ins(0, 0)), USBAEP);
    // "01: Full speed" of ENUMSPD, section 73.14.40.
    assert_eq!(b.read(reg::DSTS) & !(0b11 << 22), 0b01 << 1);
}

/// The values of the core that TinyUSB's dwc2_info.md lists for the STM32U5A5.
#[test]
fn the_registers_of_the_core_are_those_that_tinyusb_lists() {
    let mut b = new();
    let core = [0x3C, 0x40, 0x44, 0x48, 0x4C, 0x50].map(|offset| b.read(offset));
    assert_eq!(core, [0x5000, 0x4F54_411A, 0, 0x228F_E052, 0x03B8_82E8, 0xE210_3E30]);
}

/// The fields that the OTG_FS has not, each in its subsection of 73.14.
#[test]
fn registers_keep_the_fields_of_the_otg_hs() {
    let mut b = new();
    for (offset, value) in [
        (reg::GAHBCFG, 0b0111 << 1 | GINTMSK),
        (reg::GUSBCFG, FDMOD | TURNAROUND | PHYLPC),
        (reg::DCFG, RSVD_DCFG | 0b10 << 24 | FULL),
        (reg::DIEPMSK, 1 << 8 | 1 << 2),
        (reg::DOEPMSK, 1 << 14 | 1 << 6 | 1 << 2),
        (reg::DAINTMSK, 0x01FF_01FF),
        (reg::DIEPEMPMSK, 0x01FF),
    ] {
        b.set(offset, value);
        assert_eq!(b.read(offset), value, "{offset:#x}");
    }
    assert_eq!(b.set(reg::DAINTMSK, u32::MAX).read(reg::DAINTMSK), 0x01FF_01FF);
}

/// The registers of the DMA keep 0, which firmware writes for no threshold.
#[test]
fn what_is_not_modelled_is_a_fault_by_name() {
    for (offset, value, why) in [
        (reg::GAHBCFG, 1 << 5, "the DMA of the OTG_HS"),
        (reg::DTHRCTL, 1, "the DMA of the OTG_HS"),
        (ins(8, reg::DMA), 0x2000_0000, "the DMA of the OTG_HS"),
        (outs(0, reg::DMA), 0x2000_0000, "the DMA of the OTG_HS"),
        (reg::PCGCCTL1, 1, "the clock gating of the OTG_HS"),
        (reg::GUSBCFG, 1 << 22, "SRP"),
        (reg::GUSBCFG, PHYSEL, "a reserved bit of OTG_GUSBCFG"),
        (reg::GUSBCFG, HNPCAP, "a reserved bit of OTG_GUSBCFG"),
        (reg::GUSBCFG, SRPCAP, "a reserved bit of OTG_GUSBCFG"),
        (reg::GCCFG, 1 << 16, "battery charging"),
        (reg::GCCFG, 1 << 20, "battery charging"),
        (reg::GCCFG, 1 << 22, "battery charging"),
        (reg::GCCFG, 1 << 26, "a reserved bit of OTG_GCCFG"),
        (reg::GLPMCFG, 1, "link power management"),
    ] {
        let refused = new().refused(offset, value);
        assert!(refused.contains(why), "{offset:#x} {value:#x}: {refused}");
    }
    let mut b = new();
    for offset in [reg::DTHRCTL, ins(8, reg::DMA), outs(8, reg::DMA), reg::PCGCCTL1] {
        assert_eq!(b.set(offset, 0).read(offset), 0, "{offset:#x}");
    }
    // The chip has none of these, which the OTG_FS has.
    for offset in [0x828, 0x82C] {
        assert!(b.mcu.read(OTG + offset, Size::Word).is_err(), "{offset:#x}");
    }
}

/// Section 73.14.38: DSPD is 01 for full speed and 00 for high speed. The
/// others are reserved.
#[test]
fn a_reserved_speed_cannot_be_attached() {
    for (speed, is_ok) in [(0b00, true), (0b10, false), (0b11, false), (FULL, true)] {
        let mut b = without_session();
        b.set(reg::DCFG, RSVD_DCFG | speed);
        let result = b.write(reg::GOTGCTL, BVALOEN | BVALOVAL).map_err(|fault| fault.to_string());
        assert_eq!(result.is_ok(), is_ok, "{speed:#b}");
        assert!(result.err().is_none_or(|fault| fault.contains("DSPD")), "{speed:#b}");
    }
}

/// Section 73.2: nine endpoints in each direction, here the last of them, with
/// a FIFO at the end of the 4 Kbytes of RAM.
#[test]
fn the_last_endpoint_transfers_data_both_ways() {
    let mut b = ready();
    b.set(reg::DIEPMSK, XFRC).set(reg::DOEPMSK, XFRC).set(reg::DAINTMSK, u32::MAX);
    b.set(reg::DIEPTXF1 + 7 * 4, 64 << 16 | 960).in_open(8, BULK).out_open(8, BULK);
    let data: Vec<u8> = (0..64).collect();
    b.in_start(8, &data);
    assert_eq!(b.r#in(&mut Pipe::new(0, 8)), Ok(data.clone()));
    b.out_start(8, 1).out(&mut Pipe::new(0, 8), &data).unwrap();
    assert_eq!(b.pop().1, data);
    b.pop();
    assert_eq!(b.read(reg::DAINT), 1 << 24 | 1 << 8);
    assert!(b.mcu.sim.findings().is_empty());
    // One more word is beyond the RAM.
    let mut b = ready();
    b.set(reg::DIEPTXF1 + 7 * 4, 64 << 16 | 961);
    b.in_open(8, BULK).set(ins(8, reg::TSIZ), size(1, 64));
    let control = b.read(ins(8, 0));
    assert!(b.refused(ins(8, 0), control | EPENA | CNAK).contains("beyond its RAM"));
}

/// Section 73.14.55 of B2BSTUP: "the core has received more than three
/// back-to-back SETUP packets for this particular endpoint", of endpoint 0.
#[test]
fn a_fourth_setup_in_a_row_sets_b2bstup() {
    let (mut b, mut pipe) = (ready(), Pipe::new(0, 0));
    for count in 1..=4 {
        b.setup(&mut pipe, [0x80, 6, 0, 1, 0, 0, 18, 0]).unwrap();
        let flag = if count > 3 { B2BSTUP } else { 0 };
        assert_eq!(b.read(outs(0, reg::INT)) & B2BSTUP, flag, "{count}");
    }
    b.set(outs(0, reg::INT), B2BSTUP);
    assert_eq!(b.read(outs(0, reg::INT)) & B2BSTUP, 0);
}

/// ES0553 rev 6 has none of the errata of the OTG_FS, here 2.25.2 of ES0499.
#[test]
fn an_access_before_the_last_word_of_a_packet_is_no_finding() {
    let mut b = ready();
    b.in_open(1, BULK).set(ins(1, reg::TSIZ), size(2, 128));
    b.add(ins(1, 0), EPENA).push(1, &[0; 60]);
    b.read(ins(2, reg::INT));
    assert!(b.mcu.sim.findings().is_empty());
}

/// What a case does to the bench.
type Change = fn(&mut Bench);

/// Sections 10.4.6, 11.4.19, 15.2.3 and 73.4.3, and for VDDUSB DS13633 rev 3
/// table 151: "ensured down to 3 V".
#[test]
fn attaching_without_what_the_phy_needs_is_a_fault() {
    let cases: [(Change, &str); 10] = [
        (|b| _ = b.modify(PWR + SVMCR, USV, 0), "USV"),
        (|b| _ = b.modify(PWR + VOSR, USBPWREN, 0), "USBPWREN in PWR_VOSR clear"),
        (|b| _ = b.modify(PWR + VOSR, 0, VDD11USBDIS), "VDD11USBDIS in PWR_VOSR set"),
        (|b| _ = b.modify(PWR + VOSR, USBBOOSTEN, 0), "without its booster ready"),
        (|b| b.mcu.volts_set(Voltage::from_mv(2_990)), "below 3.0 V"),
        (|b| _ = b.modify(OTGHSPHYCR, PHY_EN, 0), "EN in SYSCFG_OTGHSPHYCR clear"),
        (
            |b| _ = b.modify(RCC + rcc::AHB2ENR1, PHY_BIT, 0),
            "OTGHSPHYEN of RCC_AHB2ENR1 switches on",
        ),
        (
            |b| {
                b.modify(OTGHSPHYCR, PHY_EN, 0).modify(OTGHSPHYCR, 0b1111 << 2, MHZ_16);
                b.modify(OTGHSPHYCR, 0, PHY_EN);
            },
            "not within 400 ppm",
        ),
        (|b| _ = b.modify(RCC + rcc::CFGR2, 0b1111, 0b1000), "HCLK below 30 MHz"),
        (|b| _ = b.set(reg::PCGCCTL, STPPCLK), "STPPCLK"),
    ];
    for (change, why) in cases {
        let mut b = without_session();
        change(&mut b);
        b.pass(US(10));
        let refused = b.write(reg::GOTGCTL, BVALOEN | BVALOVAL).map_err(|fault| fault.to_string());
        let refused = refused.and_then(|()| b.try_pass(US(10)));
        let refused = refused.and_then(|()| b.try_run(async |mut host| host.reset().await));
        let refused = refused.and_then(|()| b.try_in(&mut Pipe::new(0, 0)));
        let refused = refused.expect_err(why);
        assert!(refused.contains(why), "{refused}");
    }
}

/// Section 11.8.47 of OTGHSSEL: the HSE, PLL1's P and both over 2. "If
/// selecting this option, then only HSE input should be selected in PLL1SRC".
#[test]
fn the_phy_runs_from_each_clock_of_otghssel() {
    for (select, clksel, is_from_hse) in [
        (0, MHZ_32, true),
        (1, MHZ_32, true),
        (2, MHZ_16, true),
        (3, MHZ_16, true),
        (1, MHZ_32, false),
    ] {
        let mut b = without_session();
        b.modify(OTGHSPHYCR, PHY_EN, 0).modify(OTGHSPHYCR, 0b1111 << 2, clksel);
        b.modify(OTGHSPHYCR, 0, PHY_EN);
        // The HSE over 2, or the MSIS at 4 MHz, to 128 MHz, and P over 4.
        let (source, m, n) = if is_from_hse { (pll::FROM_HSE, 1, 8) } else { (1, 0, 32) };
        b.modify(RCC + rcc::PLL1CFGR, 0, pll::PEN | m << 8 | 0b11 << 2);
        if !is_from_hse {
            b.modify(PWR + VOSR, USBBOOSTEN, 0).modify(RCC + rcc::PLL1CFGR, 0xFF0F, source);
            b.modify(PWR + VOSR, 0, USBBOOSTEN);
        }
        b.mcu.write(RCC + rcc::PLL1DIVR, Size::Word, 1 << 24 | 1 << 16 | 3 << 9 | (n - 1)).unwrap();
        b.modify(RCC + rcc::CR, 0, 1 << 24).pass(MS(1));
        b.modify(RCC + rcc::CCIPR2, 0, select << 30).pass(US(10));
        let result = b.write(reg::GOTGCTL, BVALOEN | BVALOVAL).map_err(|fault| fault.to_string());
        assert_eq!(result.is_ok(), is_from_hse, "{select} {result:?}");
        assert!(result.err().is_none_or(|fault| fault.contains("has to run from the HSE")));
    }
}

/// Section 11.4.19: a reference "with an accuracy of ± 400 ppm", here the HSE.
#[test]
fn a_reference_more_than_400_ppm_off_is_a_fault() {
    for (hz, answers) in
        [(31_986_000, false), (31_990_000, true), (32_010_000, true), (32_014_000, false)]
    {
        let mut mcu = chip(SLEEP);
        Bench::pulls_add(&mut mcu);
        let mut b = bring_up_at(mcu, hz, Host::new);
        device_set_up(&mut b);
        let result = b.write(reg::GOTGCTL, BVALOEN | BVALOVAL).map_err(|fault| fault.to_string());
        assert_eq!(result.is_ok(), answers, "{hz} {result:?}");
        assert!(result.err().is_none_or(|fault| fault.contains("400 ppm")));
    }
}

/// Section 73.14.4: "30 - 0x9" of TRDT, at every HCLK.
#[test]
fn a_trdt_below_9_is_a_finding() {
    for (trdt, count) in [(6, 1), (8, 1), (9, 0)] {
        let mut b = ready();
        b.mcu.sim.allow(FindingKind::UndefinedRegister);
        b.set(reg::GUSBCFG, FDMOD | trdt << 10).set(ins(0, 0), CNAK);
        assert_eq!(b.r#in(&mut Pipe::new(0, 0)), Err(Failure::Nak));
        let findings = b.mcu.sim.findings();
        assert_eq!(findings.len(), count, "{trdt} {findings:?}");
        assert!(findings.iter().all(|finding| finding.by.contains("section 73.14.4")));
    }
}

/// Section 73.14.18: VBDEN has the comparators look at VBUS, whose session
/// SESSVLD shows, and VBVALOVEN has VBVALOVAL override them. FSVPLUS is the
/// level of D+. There is no PWRDWN.
#[test]
fn a_session_is_by_vbus_or_by_an_override_in_gccfg() {
    let mut b = without_session();
    let (pad, gnd) = (b.mcu.pad("PA9").unwrap(), b.mcu.rails.gnd);
    b.modify(GPIOA, 0, 0b11 << 18).set(reg::GCCFG, VBDEN);
    let source = b.mcu.sim.source_add(pad, gnd, 0.0);
    for (volts, is_valid) in [(0.0, false), (5.0, true), (0.0, false)] {
        b.mcu.sim.source_set(source, volts);
        b.pass(US(2));
        assert_eq!(b.is_pulled_up(), is_valid, "{volts}");
        let status = if is_valid { SESSVLD | 1 << 1 } else { 0 };
        assert_eq!(b.read(reg::GCCFG), VBDEN | status, "{volts}");
    }
    for (bits, is_valid) in [(VBVALOVAL, false), (VBVALOVEN | VBVALOVAL, true), (VBVALOVEN, false)]
    {
        b.set(reg::GCCFG, bits).pass(US(2));
        assert_eq!(b.is_pulled_up(), is_valid, "{bits:#x}");
        assert_eq!(b.read(reg::GOTGCTL) & BSVLD != 0, is_valid, "{bits:#x}");
    }
}

/// Section 73.14.5: CSRST clears the registers but for FDMOD, FHMOD and PHYLPC,
/// which the OTG_FS does not keep, and what that does.
#[test]
fn a_soft_reset_keeps_the_mode_and_phylpc() {
    let mut b = new();
    b.set(reg::GUSBCFG, FDMOD | PHYLPC | TURNAROUND | 3).set(reg::GCCFG, VBDEN);
    b.set(reg::DCFG, RSVD_DCFG | 5 << 4 | FULL).set(reg::DCTL, 0);
    b.set(reg::GRSTCTL, CSRST).pass(US(1));
    assert_eq!(b.read(reg::GRSTCTL), AHBIDL);
    assert_eq!(b.read(reg::GUSBCFG), 0x1400 | FDMOD | PHYLPC);
    assert_eq!(b.read(reg::GCCFG) & VBDEN, VBDEN);
    assert_eq!((b.read(reg::DCFG), b.read(reg::DCTL)), (RSVD_DCFG | FULL, 0));
    assert_eq!(b.read(reg::GINTSTS), 0x0400_0020);
    // A change of the mode that is under way goes on.
    let mut b = new();
    b.set(reg::GUSBCFG, FHMOD).pass(MS(20)).set(reg::GRSTCTL, CSRST).pass(MS(4));
    assert_eq!(b.read(reg::GINTSTS) & CMOD, 0);
    b.pass(MS(2));
    assert_eq!(b.read(reg::GINTSTS) & CMOD, CMOD);
    b.set(reg::GRSTCTL, CSRST).pass(US(1));
    assert_eq!(b.read(reg::GINTSTS) & CMOD, CMOD);
}

/// Table 563: the SOF of the OTG_HS is ITR11 of TIM2. DS13633 rev 3 table 28
/// has it on AF10 of PA8.
#[test]
fn a_sof_is_on_pa8_and_itr11_of_tim2() {
    const TIM2: u32 = 0x4000_0000;
    let mut b = ready();
    b.modify(GPIOA, 0b11 << 16, 0b10 << 16).modify(GPIOA + 0x24, 0xF, 10);
    b.modify(RCC + rcc::APB1ENR1, 0, 1);
    b.modify(TIM2 + 0x08, 0, 1 << 20 | 0b111 << 4 | 0b111).modify(TIM2, 0, 1);
    let pad = b.mcu.pad("PA8").unwrap();
    let watch = b.mcu.sim.component_build("a watch", None).spawn(async move |cx| {
        for _ in 0..3 {
            while {
                cx.changed(pad).await;
                cx.level(pad) != Level::High
            } {}
        }
    });
    b.pass(MS(4));
    assert!(b.mcu.sim.result_take(&watch).is_some());
    assert!((3..=4).contains(&b.mcu.read(TIM2 + 0x24, Size::Word).unwrap()));
}

/// Put the chip in Stop mode `lpms`. It is in range 4 for that, in which the
/// booster cannot be on, nor an HSE of 32 MHz, and SYSCLK is the MSIS.
fn stop(b: &mut Bench, lpms: u32) -> Result<(), String> {
    b.modify(RCC + rcc::CFGR1, 0b11, 0).modify(PWR + VOSR, USBBOOSTEN, 0);
    b.modify(RCC + rcc::CR, HSEON, 0);
    power::stop(b, lpms)
}

/// Section 10.7.12 has the OTG_HS wake the chip up from Stop 0 and Stop 1.
/// DS13633 rev 3 table 25 note 12 has "OTG_HS cannot wake up from Stop mode 1".
#[test]
fn a_suspended_device_wakes_the_chip_from_stop_0_alone() {
    for lpms in 0..=2 {
        let mut b = of(power::STOP);
        b.mcu.write(power::FLAG, Size::Word, 0).unwrap();
        attach(&mut b);
        b.host_reset();
        b.set_up();
        b.set(reg::GINTMSK, WKUPINT).set(reg::GAHBCFG, GINTMSK);
        power::suspend(&mut b);
        let result = stop(&mut b, lpms);
        if lpms > 0 {
            assert!(result.unwrap_err().contains("the OTG_HS cannot wake up"), "{lpms}");
            continue;
        }
        result.unwrap();
        let host = b.host.clone();
        let mut part = b.mcu.sim.component_build("a script", None);
        let _ = part.spawn(async move |_| {
            let mut host = host;
            host.resume().await;
        });
        b.pass(US(300));
        assert_eq!(b.mcu.read(power::FLAG, Size::Word), Ok(2));
        assert_eq!(b.read(reg::GINTSTS) & WKUPINT, WKUPINT);
    }
}

/// Section 73.14.25: OTG_HFIR resets to a frame of the PHY's clock.
#[test]
fn hfir_resets_to_a_millisecond_of_the_phy() {
    let hfir = REGISTERS.iter().find(|register| register.name == "HFIR").unwrap();
    assert_eq!(hfir.reset.map(u64::from), Some(UTMI_HZ / 1000));
}
