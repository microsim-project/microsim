//! USB1 on a full-speed host, where it does not do as USB0: chapter 43.

use microsim_core::units::Frequency;

use super::*;

const MAINCLKSELA: u32 = SYSCON + 0x280;
const FMCCR: u32 = SYSCON + 0x400;
const AHBCLKCTRLCLR2: u32 = SYSCON + 0x248;
const XO32M_CTRL: u32 = ANACTRL + 0x20;
pub const PHY: u32 = 0x4003_8000;
pub const SET: u32 = 4;
pub const CLR: u32 = 8;
pub const PWD: u32 = PHY;
pub const CTRL: u32 = PHY + 0x30;
pub const PLL_SIC: u32 = PHY + 0xA0;
const PORTMODE: u32 = 0x400A_3000 + 0x50;

/// The bits of AHBCLKCTRL2 for USB1.
const USB1_HOST: u32 = 1 << 4;
const USB1_DEV: u32 = 1 << 5;
const USB1_RAM: u32 = 1 << 6;
pub const USB1_PHY: u32 = 1 << 7;
/// Those of PDRUNCFG0 for the crystal, and for the PHY and its regulator.
const CRYSTAL: u32 = 1 << 20 | 1 << 8;
const PHY_POWER: [u32; 2] = [1 << 12, 1 << 18];
/// XO32M_CTRL after reset with ENABLE_PLL_USB_OUT.
const XO32M: u32 = 0x00A1_428A;

pub const SFTRST: u32 = 1 << 31;
pub const CLKGATE: u32 = 1 << 30;
pub const PLL_EN_USB_CLKS: u32 = 1 << 6;
pub const PLL_POWER: u32 = 1 << 12;
pub const PLL_ENABLE: u32 = 1 << 13;
pub const PLL_BYPASS: u32 = 1 << 16;
pub const PLL_REG_ENABLE: u32 = 1 << 21;
/// PLL_SIC after reset but for PLL_DIV_SEL.
const PLL_REST: u32 = 0x0011_2000;

const DEV_ENABLE: u32 = 1 << 16;
const SW_CTRL_PDCOM: u32 = 1 << 18;
const SW_PDCOM: u32 = 1 << 19;

const FORCE_VBUS: u32 = 1 << 10;
const FORCE_FS: u32 = 1 << 21;
const SPEED: u32 = 3 << 22;
const FULL_SPEED: u32 = 1 << 22;

/// T, whose endpoints are isochronous with RF clear and interrupt ones with it.
const T: u32 = 1 << 26;

const RAM: u32 = 0x4010_0000;
const LIST: u32 = RAM + 0x2000;
const REQUEST: u32 = RAM + 0x2400;
const BUFFER: u32 = RAM + 0x3000;

/// The physical endpoints of endpoint 1.
const OUT: u32 = 2;
const IN: u32 = 3;

/// Endpoint 1, from DATA0 on.
fn pipe() -> Endpoint {
    Endpoint::new(0, 1)
}

/// The word of a buffer at `address` of `length` bytes (table 830).
fn entry(bits: u32, length: u32, address: u32) -> u32 {
    bits | length << 11 | (address - RAM) >> 6
}

fn word_of(number: u32, buffer: u32) -> u32 {
    LIST + 8 * number + 4 * buffer
}

impl Usb {
    /// A chip at 96 MHz on a full-speed host that supplies it, with all that
    /// USB1 needs but DCON, clocked by a crystal of 16 MHz.
    pub fn high() -> Usb {
        Usb::high_on(16_000_000, 6)
    }

    /// The same with a crystal of `hz` and `divider` in PLL_DIV_SEL.
    pub fn high_on(hz: u64, divider: u32) -> Usb {
        Usb::high_with(Bench::sleeping(), hz, divider)
    }

    fn high_with(mut b: Bench, hz: u64, divider: u32) -> Usb {
        b.crystal_add("XTAL32M", hz, Some(Time::from_us(300)));
        let (host, source) = b.usb1_host();
        let gates = USB1_HOST | USB1_DEV | USB1_RAM | USB1_PHY | ANALOG_CTRL;
        b.write(AHBCLKCTRLSET2, gates);
        b.write(FRO192M_CTRL, FRO);
        b.write(FMCCR, 11 << 12 | 0x1A);
        b.write(MAINCLKSELA, 3);
        b.write(PDRUNCFGCLR0, CRYSTAL | PHY_POWER[0] | PHY_POWER[1]);
        b.write(XO32M_CTRL, XO32M);
        b.write(PORTMODE, SW_PDCOM | DEV_ENABLE);
        b.wait(Time::from_us(301)).unwrap();
        b.write(CTRL + CLR, SFTRST);
        b.write(PLL_SIC, PLL_REST | divider << 22);
        b.write(PLL_SIC + SET, PLL_REG_ENABLE);
        b.write(PLL_SIC + CLR, PLL_BYPASS);
        b.wait(Time::from_us(15)).unwrap();
        b.write(PLL_SIC + SET, PLL_POWER);
        b.write(PLL_SIC + SET, PLL_EN_USB_CLKS);
        b.write(CTRL + CLR, CLKGATE);
        b.write(PWD, 0);
        for number in 0..12 {
            b.write(word_of(number, 0), if number < 2 { 0 } else { DISABLED });
            b.write(word_of(number, 1), if number < 2 { 0 } else { DISABLED });
        }
        b.write(word_of(0, 1), entry(0, 0, REQUEST));
        let mut usb = Usb { b, host, supply: Supply::Source(source), offset: 0x1_0000 };
        usb.write(EPLISTSTART, LIST);
        usb.write(DATABUFSTART, 0x4000_0000);
        usb.wait(Time::from_us(1));
        usb
    }

    /// Attached to the host, after its reset.
    pub fn high_attached() -> Usb {
        Usb::high().attach()
    }
}

/// Table 818, and NXP's SVD for DATABUFSTART, which the manual does not have.
/// By table 819 Speed is 01b after reset, which table 818 contradicts.
#[test]
fn the_registers_reset_to_the_values_of_the_manual() {
    let mut b = Bench::sleeping();
    b.write(AHBCLKCTRLSET2, USB1_DEV);
    let registers = [
        (DEVCMDSTAT, 0x800),
        (INFO, 0x0200_0000),
        (EPLISTSTART, 0),
        (DATABUFSTART, 0x4100_0000),
        (LPM, 0),
        (EPSKIP, 0),
        (EPINUSE, 0),
        (EPBUFCFG, 0),
        (INTSTAT, 0),
        (INTEN, 0),
        (INTSETSTAT, 0),
        (EPTOGGLE, 0),
    ];
    for (register, value) in registers {
        assert_eq!(b.read(register + 0x1_0000), value, "{register:#x}");
    }
}

/// Tables 821 to 827: two bits more than USB0 for its sixth endpoint, of which
/// EPINUSE and EPBUFCFG have none for endpoint 0. "The 8 least-significant bits
/// are hard coded to 0."
#[test]
fn the_registers_have_bits_for_six_endpoints() {
    let mut b = Usb::high();
    for (register, value) in
        [(EPINUSE, 0xFFC), (EPBUFCFG, 0xFFC), (INTSETSTAT, 0xFFF), (INTEN, 0xFFF)]
    {
        b.write(register, 0xFFF);
        assert_eq!(b.read(register), value, "{register:#x}");
    }
    b.write(EPLISTSTART, RAM + 0x12FF);
    assert_eq!(b.read(EPLISTSTART), RAM + 0x1200);
    b.write(DEVCMDSTAT, LPM_SUP | FORCE_VBUS | FORCE_FS);
    assert_eq!(b.read(DEVCMDSTAT), LPM_SUP | FORCE_VBUS | FORCE_FS | VBUS_DEBOUNCED);
}

/// Table 754 has the low 22 bits of USB0's register fixed to 0. `lpc55-hal`
/// writes the address of the USB RAM, and transfers go there.
#[test]
fn the_buffers_can_be_given_by_the_address_of_the_usb_ram() {
    let mut b = Usb::high();
    b.write(DATABUFSTART, RAM);
    assert_eq!(b.read(DATABUFSTART), 0x4000_0000);
    let mut b = b.attach();
    b.setup();
    b.assert_clean();
}

#[test]
fn what_has_no_model_is_a_fault() {
    for (register, value, what) in [
        (LPM, 1 << 8, "link power management"),
        (DEVCMDSTAT, 1 << 29, "test mode"),
        (DEVCMDSTAT, 1 << 18, "reserved"),
        (INTEN, 1 << 12, "reserved"),
        (INFO, 0, "only reads"),
        // "Bits 31:20 are hard coded to 0x401."
        (EPLISTSTART, PAGE, "outside the USB RAM"),
        (DATABUFSTART, 0x4040_0000, "DATABUFSTART"),
        (DATABUFSTART, 0x3FFF_FFFF, "DATABUFSTART"),
        (PORTMODE, 1, "more than a device needs"),
    ] {
        let fault = Usb::high().refusal(register, value);
        assert!(fault.contains(what), "{register:#x}: {fault}");
    }
}

/// Table 810: SW_CTRL_PDCOM is 1 after reset. The high-speed host has no other
/// register here.
#[test]
fn portmode_gives_the_port_to_the_device() {
    let mut b = Bench::sleeping();
    b.write(AHBCLKCTRLSET2, USB1_HOST);
    assert_eq!(b.read(PORTMODE), SW_CTRL_PDCOM);
    b.write(PORTMODE, SW_PDCOM | DEV_ENABLE);
    assert_eq!(b.read(PORTMODE), SW_PDCOM | DEV_ENABLE);
    assert!(b.0.read(PORTMODE - 0x50, Size::Word).is_err());
    b.write(PRESETCTRLSET2, USB1_HOST);
    b.write(PRESETCTRLCLR2, USB1_HOST);
    assert_eq!(b.read(PORTMODE), SW_CTRL_PDCOM);
}

/// Table 819: VBUS_DEBOUNCED "raises immediately when VBUS becomes high" and
/// "drops to 0 if VBUS is low for at least 3 ms". Table 854: VBUS_VALID is at
/// 4.4 V after reset.
#[test]
fn the_supply_is_there_from_4_4_v_on() {
    let mut b = Usb::high();
    b.supply_set(4300);
    b.write(DEVCMDSTAT, ON);
    b.wait(Time::from_us(2990));
    assert_eq!(b.read(DEVCMDSTAT), ON | VBUS_DEBOUNCED);
    assert_eq!(b.b.level("USB1_DP"), Level::High);
    b.wait(Time::from_us(20));
    assert_eq!(b.read(DEVCMDSTAT) & !DSUS_C, ON | DCON_C);
    assert_ne!(b.b.level("USB1_DP"), Level::High);
    b.supply_set(4500);
    b.wait(Time::from_us(2));
    assert_eq!(b.b.level("USB1_DP"), Level::High);
    b.assert_clean();
}

/// Table 819: with FORCE_VBUS "the controller will consider the VBUS to be high
/// and signal a connect when indicated by the other bits".
#[test]
fn force_vbus_attaches_the_device_without_a_supply() {
    let mut b = Usb::high();
    b.supply_set(0);
    b.wait(Time::from_ms(4));
    b.write(DEVCMDSTAT, ON);
    b.wait(Time::from_us(1));
    assert_eq!(b.read(DEVCMDSTAT), ON);
    assert_ne!(b.b.level("USB1_DP"), Level::High);
    b.write(DEVCMDSTAT, ON | FORCE_VBUS);
    b.wait(Time::from_us(1));
    assert_eq!(b.b.level("USB1_DP"), Level::High);
    b.assert_clean();
}

/// Sections 43.3 and 44.3, and tables 311, 810, 833, 845 and 850.
#[test]
fn a_device_without_what_it_needs_is_a_fault() {
    let power = "power for its PHY";
    let clock = "clock of 48 MHz from its PHY";
    let mut cases = vec![
        (PORTMODE, SW_PDCOM, "DEV_ENABLE"),
        (PORTMODE, DEV_ENABLE | SW_CTRL_PDCOM | SW_PDCOM, power),
        (PDRUNCFGSET0, PHY_POWER[0], power),
        (PDRUNCFGSET0, PHY_POWER[1], power),
        (PDRUNCFGSET0, 1 << 8, clock),
        (XO32M_CTRL, XO32M & !(1 << 23), clock),
        (CTRL + SET, SFTRST, power),
        (CTRL + SET, CLKGATE, clock),
        // 16 MHz x 15 / 10.
        (PLL_SIC, PLL_REST & !PLL_BYPASS | PLL_REG_ENABLE | PLL_POWER | 1 << 6, clock),
        (PLL_SIC + SET, PLL_BYPASS, clock),
    ];
    // TXPWDFS, TXPWDIBIAS, RXPWD1PT1 and RXPWDRX.
    cases.extend([10, 11, 18, 20].map(|bit| (PWD, 1 << bit, power)));
    let pll = [PLL_EN_USB_CLKS, PLL_POWER, PLL_ENABLE, PLL_REG_ENABLE];
    cases.extend(pll.map(|bit| (PLL_SIC + CLR, bit, clock)));
    for (register, value, what) in cases {
        let mut b = Usb::high();
        b.write(register, value);
        let fault = b.refusal(DEVCMDSTAT, ON);
        assert!(fault.contains(what), "{register:#x} {value:#x}: {fault}");
    }
    // PORTMODE either has software power the PHY down or the hardware. RXPWDENV
    // and RXPWDDIFF are for high speed. TXPWDV2I "does not power-down the
    // circuits" alone.
    for (register, value) in
        [(PORTMODE, DEV_ENABLE | SW_CTRL_PDCOM), (PWD, 1 << 17 | 1 << 19), (PWD, 1 << 12)]
    {
        let mut b = Usb::high();
        b.write(register, value);
        b.write(DEVCMDSTAT, ON);
        b.assert_clean();
    }
}

/// Table 850: PLL_DIV_SEL for each frequency of the crystal gives 480 MHz.
#[test]
fn the_phy_has_a_factor_for_each_crystal() {
    for (hz, divider) in
        [(32_000_000, 0), (30_000_000, 1), (24_000_000, 2), (20_000_000, 4), (19_200_000, 5)]
    {
        let mut b = Usb::high_on(hz, divider).attach();
        b.setup();
        b.assert_clean();
        let fault = Usb::high_on(hz, 7).refusal(DEVCMDSTAT, ON);
        assert!(fault.contains("clock of 48 MHz"), "{fault}");
    }
}

/// The PLL has no clock before the crystal runs.
#[test]
fn the_phy_waits_for_the_crystal() {
    let mut b = Usb::high();
    b.write(PDRUNCFGSET0, CRYSTAL);
    b.write(PDRUNCFGCLR0, CRYSTAL);
    b.wait(Time::from_us(299));
    assert_eq!(b.read(PLL_SIC) >> 31, 0);
    b.wait(Time::from_us(2));
    assert_eq!(b.read(PLL_SIC) >> 31, 1);
    b.write(PDRUNCFGSET0, CRYSTAL);
    b.write(PDRUNCFGCLR0, CRYSTAL);
    let fault = b.refusal(DEVCMDSTAT, ON);
    assert!(fault.contains("clock of 48 MHz"), "{fault}");
}

/// Table 279: USBCLKADJ has "the USB block" adjust the FRO in "full-speed
/// device mode", which is USB0.
#[test]
fn usb1_does_not_adjust_the_fro() {
    let config = config().param("fFRO_HF", Frequency::from_mhz(95)).unwrap();
    let mut b = Usb::high_with(Bench::with(config), 16_000_000, 6);
    b.write(FRO192M_CTRL, FRO | USBCLKADJ);
    let mut b = b.attach();
    b.setup();
    assert_eq!(b.read(FRO192M_CTRL), FRO | USBCLKADJ);
}

/// USB 2.0 section 7.1.11, as for USB0.
#[test]
fn an_answer_by_a_crystal_that_is_off_is_a_finding() {
    let mut b = Usb::high_on(16_100_000, 6);
    b.b.0.sim.allow(FindingKind::Protocol);
    let mut b = b.attach();
    b.setup();
    let by = "USB TFDRATE, the full-speed data rate, by the clock of USB1";
    assert_eq!(b.b.findings(), [(FindingKind::Protocol, by)]);
}

/// Section 43.3: "The minimum frequency of the CPU clock is 60 MHz".
#[test]
fn a_system_clock_below_60_mhz_is_a_fault() {
    let mut b = Usb::high_attached();
    b.write(SYSCON + 0x380, 1);
    let fault = b.try_setup([0; 8]).unwrap_err().to_string();
    assert!(fault.contains("below 60 MHz"), "{fault}");
}

#[test]
fn a_clock_that_stops_while_the_device_is_attached_is_a_finding() {
    let mut b = Usb::high_attached();
    b.b.0.sim.allow(FindingKind::ClockStopped);
    b.write(PLL_SIC + CLR, PLL_ENABLE);
    b.wait(Time::from_us(1));
    assert_eq!(b.b.findings(), [(FindingKind::ClockStopped, "USB1")]);
}

/// The clocks of the registers and of the USB RAM, AHBCLKCTRL2.
#[test]
fn a_packet_without_the_clock_of_the_registers_or_the_ram_is_a_fault() {
    for gate in [USB1_DEV, USB1_RAM] {
        let mut b = Usb::high_attached();
        b.write(AHBCLKCTRLCLR2, gate);
        assert!(b.try_setup([0; 8]).is_err(), "{gate:#x}");
    }
}

/// Table 819: Speed 01b is full speed.
#[test]
fn a_bus_reset_ends_at_full_speed() {
    let mut b = Usb::high();
    b.write(DEVCMDSTAT, ON);
    assert_eq!(b.read(DEVCMDSTAT) & SPEED, 0);
    b.run(async |mut host| host.reset().await);
    assert_eq!(b.read(DEVCMDSTAT) & SPEED, FULL_SPEED);
    // It only reads.
    b.write(DEVCMDSTAT, ON);
    assert_eq!(b.read(DEVCMDSTAT) & SPEED, FULL_SPEED);
}

/// Figure 157 has the buffer of the SETUP, which is at an offset of the USB
/// RAM.
#[test]
fn a_setup_is_stored_in_the_usb_ram() {
    let mut b = Usb::high_attached();
    b.try_setup([1, 2, 3, 4, 5, 6, 7, 8]).unwrap().unwrap();
    assert_eq!(b.ram(REQUEST, 8), [1, 2, 3, 4, 5, 6, 7, 8]);
    assert_eq!((b.status(), b.interrupts()), (SETUP | FULL_SPEED, 1));
    b.assert_clean();
}

/// Section 43.6.3: "Bits 31:20 are hard coded to 0x401", also when EPLISTSTART
/// was never written.
#[test]
fn the_endpoint_list_is_in_the_usb_ram_without_a_write_of_its_address() {
    let mut b = Usb::high();
    b.write(PRESETCTRLSET2, USB1_DEV);
    b.write(PRESETCTRLCLR2, USB1_DEV);
    b.write(RAM + 4, entry(0, 0, REQUEST));
    let mut b = b.attach();
    b.try_setup([9; 8]).unwrap().unwrap();
    assert_eq!(b.ram(REQUEST, 8), [9; 8]);
}

/// Table 816: five endpoints besides endpoint 0, with their words as in figure
/// 157.
#[test]
fn every_endpoint_has_its_words_and_bits() {
    let mut b = Usb::high_attached();
    for number in 1..6 {
        let mut pipe = Endpoint::new(0, number as u8);
        b.write(word_of(2 * number, 0), entry(ACTIVE, 64, BUFFER));
        b.out(&mut pipe, &[number as u8; 3]).unwrap();
        assert_eq!(b.interrupts(), 1 << (2 * number));
        let mut pipe = Endpoint::new(0, number as u8);
        b.write(word_of(2 * number + 1, 0), entry(ACTIVE, 3, BUFFER));
        assert_eq!(b.r#in(&mut pipe).unwrap(), [number as u8; 3]);
        assert_eq!(b.interrupts(), 2 << (2 * number));
    }
    assert_eq!(b.read(EPTOGGLE), 0xFFC);
    assert_eq!(b.r#in(&mut Endpoint::new(0, 6)), Err(Failure::Timeout));
}

/// Table 830: "If a packet of 64 bytes is successfully received, the address
/// offset is incremented by 1. If a packet of less than 64 bytes is received,
/// the address offset is also incremented by 1. If a packet with 0 bytes is
/// received, the address offset is not incremented."
#[test]
fn the_offset_of_an_out_counts_blocks_that_were_started() {
    let mut b = Usb::high_attached();
    b.write(word_of(OUT, 0), entry(ACTIVE, 1200, BUFFER));
    let mut pipe = pipe();
    b.out(&mut pipe, &[1; 64]).unwrap();
    assert_eq!((b.read(word_of(OUT, 0)), b.interrupts()), (entry(ACTIVE, 1136, BUFFER + 64), 0));
    b.out(&mut pipe, &[2; 7]).unwrap();
    assert_eq!(b.read(word_of(OUT, 0)), entry(0, 1129, BUFFER + 128));
    assert_eq!(b.interrupts(), 1 << OUT);
    b.write(word_of(OUT, 0), entry(ACTIVE, 64, BUFFER));
    b.out(&mut pipe, &[]).unwrap();
    assert_eq!(b.read(word_of(OUT, 0)), entry(0, 64, BUFFER));
    b.assert_clean();
}

/// The same for an IN.
#[test]
fn an_in_sends_the_buffer_in_packets() {
    let mut b = Usb::high_attached();
    let data: Vec<u8> = (0..130).collect();
    b.ram_put(BUFFER, &data);
    b.write(word_of(IN, 0), entry(ACTIVE, 130, BUFFER));
    let mut pipe = pipe();
    assert_eq!(b.r#in(&mut pipe).unwrap(), data[..64]);
    assert_eq!((b.read(word_of(IN, 0)), b.interrupts()), (entry(ACTIVE, 66, BUFFER + 64), 0));
    assert_eq!(b.r#in(&mut pipe).unwrap(), data[64..128]);
    assert_eq!(b.r#in(&mut pipe).unwrap(), data[128..]);
    assert_eq!((b.read(word_of(IN, 0)), b.interrupts()), (entry(0, 0, BUFFER + 192), 1 << IN));
    b.assert_clean();
}

/// ES_LPC55S6x rev 2.9 section 3, USB.5: "the device controller always writes 8
/// bytes" of an OUT, also behind what it received. It does not say what.
#[test]
fn an_out_writes_the_memory_in_eight_bytes() {
    for (length, end) in [(0, 0), (1, 8), (8, 8), (13, 16)] {
        let mut b = Usb::high_attached();
        b.ram_put(BUFFER, &[0xAA; 24]);
        b.write(word_of(OUT, 0), entry(ACTIVE, 64, BUFFER));
        b.out(&mut pipe(), &vec![5; length]).unwrap();
        let expected = [vec![5; length], vec![0; end - length], vec![0xAA; 24 - end]].concat();
        assert_eq!(b.ram(BUFFER, 24), expected, "{length}");
    }
}

/// Table 830: T with RF set is an interrupt endpoint, whose "max packet size is
/// determined by the smallest value when comparing NBytes field with 1024", so
/// that a packet of 64 bytes is a short one here. Its toggle alternates, and
/// "can only be reset to 0" by TR.
#[test]
fn an_interrupt_endpoint_takes_one_packet_for_each_buffer() {
    let mut b = Usb::high_attached();
    let mut pipe = pipe();
    b.write(word_of(OUT, 0), entry(ACTIVE | T | RF_TV, 100, BUFFER));
    b.out(&mut pipe, &[1; 64]).unwrap();
    assert_eq!(b.read(word_of(OUT, 0)), entry(T | RF_TV, 36, BUFFER + 64));
    assert_eq!((b.interrupts(), b.read(EPTOGGLE)), (1 << OUT, 1 << OUT));
    b.write(word_of(OUT, 0), entry(ACTIVE | T | RF_TV | TR, 8, BUFFER));
    b.out(&mut self::pipe(), &[2; 8]).unwrap();
    assert_eq!(b.read(word_of(OUT, 0)), entry(T | RF_TV, 0, BUFFER + 64));
    assert_eq!((b.interrupts(), b.read(EPTOGGLE)), (1 << OUT, 1 << OUT));

    // One that is not active is not like an isochronous one.
    assert_eq!(b.out(&mut pipe, &[3]), Err(Failure::Nak));
    let mut pipe = self::pipe();
    b.write(word_of(IN, 0), entry(T | RF_TV, 0, BUFFER));
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    for _ in 0..2 {
        b.write(word_of(IN, 0), entry(ACTIVE | T | RF_TV, 64, BUFFER));
        assert_eq!(b.r#in(&mut pipe).unwrap().len(), 64);
        assert_eq!(b.interrupts(), 1 << IN);
    }
    b.assert_clean();
}

/// Table 830: "This means that the data toggle is fixed to 0 for all data
/// packets. When the interrupt endpoint is in 'rate feedback mode', the TR bit
/// must always be set to 0."
#[test]
fn rate_feedback_mode_always_has_data0() {
    let mut b = Usb::high_attached();
    for _ in 0..2 {
        b.write(word_of(IN, 0), entry(ACTIVE | RF_TV, 3, BUFFER));
        assert_eq!(b.r#in(&mut pipe()).unwrap().len(), 3);
    }
    assert_eq!(b.read(EPTOGGLE), 0);
    b.write(word_of(IN, 0), entry(ACTIVE | RF_TV | TR, 3, BUFFER));
    let fault = b.try_in(&mut pipe()).unwrap_err().to_string();
    assert!(fault.contains("both TR and RF"), "{fault}");
}

/// Table 830: "if a packet of 200 bytes is successfully received, the address
/// offset will be incremented by 4", and of an endpoint that is not active:
/// "Isochronous IN endpoint: empty data packet is sent. Isochronous OUT
/// endpoint: received data is ignored and no handshake is sent."
#[test]
fn an_isochronous_endpoint_takes_one_packet_for_each_buffer() {
    let mut b = Usb::high_attached();
    let iso = || Endpoint { max_packet: 1023, ..pipe() };
    b.write(word_of(OUT, 0), entry(ACTIVE | T, 1000, BUFFER));
    b.run(async move |mut host| host.isochronous_out(&iso(), &[5; 200]).await).unwrap();
    b.wait(Time::from_us(10));
    assert_eq!(b.read(word_of(OUT, 0)), entry(T, 800, BUFFER + 4 * 64));
    assert_eq!((b.interrupts(), b.read(EPTOGGLE)), (1 << OUT, 0));
    b.run(async move |mut host| host.isochronous_out(&iso(), &[6; 200]).await).unwrap();
    b.wait(Time::from_us(10));
    assert_eq!((b.interrupts(), b.ram(BUFFER, 1)), (0, vec![5]));

    b.write(word_of(IN, 0), entry(ACTIVE | T, 150, BUFFER));
    for (length, interrupts) in [(150, 1 << IN), (0, 0)] {
        let data = b.run(async move |mut host| host.isochronous_in(&iso()).await).unwrap();
        b.wait(Time::from_us(10));
        assert_eq!((data.len(), b.interrupts()), (length, interrupts));
    }
    b.assert_clean();
}

/// USB 2.0 sections 5.6.3, 5.7.3 and 5.8.3: at full speed only isochronous
/// packets are longer than 64 bytes, up to 1023.
#[test]
fn a_packet_that_full_speed_does_not_have_is_a_fault() {
    for (kind, length) in [(T | RF_TV, 65), (T, 1024)] {
        let mut b = Usb::high_attached();
        b.write(word_of(IN, 0), entry(ACTIVE | kind, length, BUFFER));
        let fault = b.try_in(&mut pipe()).unwrap_err().to_string();
        assert!(fault.contains("longer than full speed"), "{length}: {fault}");
    }
    for kind in [0, T | RF_TV] {
        let mut b = Usb::high_attached();
        b.write(word_of(OUT, 0), entry(ACTIVE | kind, 200, BUFFER));
        let token = Packet::Token { pid: TokenPid::Out, address: 0, endpoint: 1 };
        let data = Packet::Data { pid: DataPid::Data0, data: vec![0; 65] };
        let steps = [token, data].map(|packet| Exchange::Send(packet.to_bytes()));
        let result = b.try_run(async move |mut host| {
            host.exchange(&steps).await;
            host.exchange(&[Exchange::Receive]).await
        });
        let fault = result.unwrap_err().to_string();
        assert!(fault.contains("longer than full speed"), "{fault}");
    }
}

/// Table 823, and table 73 for the reset of the controller by itself.
#[test]
fn epskip_ends_a_transfer_and_a_reset_ends_all() {
    let mut b = Usb::high_attached();
    b.write(word_of(11, 0), entry(ACTIVE, 64, BUFFER));
    b.write(EPSKIP, 1 << 11);
    b.wait(Time::from_us(1));
    assert_eq!((b.read(EPSKIP), b.read(word_of(11, 0))), (0, entry(0, 64, BUFFER)));
    assert_eq!(b.interrupts(), 1 << 11);
    b.write(PRESETCTRLSET2, USB1_DEV);
    b.write(PRESETCTRLCLR2, USB1_DEV);
    // The start of a frame has gone by.
    b.wait(Time::from_us(10));
    assert_eq!(b.read(DEVCMDSTAT), LPM_SUP | VBUS_DEBOUNCED);
    assert_ne!(b.b.level("USB1_DP"), Level::High);
}
