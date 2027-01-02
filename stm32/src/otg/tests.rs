//! Tests of the OTG_FS on a whole STM32U585, with a USB host on D+ and D-, or
//! in `host` a device: RM0456 rev 7 chapter 72.
//!
//! The test reads and writes registers as a debugger would, while the core
//! sleeps. SYSCLK is the HSI16, and the OTG has the HSI48. Those of the OTG_HS
//! are in `hs`, and as a device at high speed in `high_speed`.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Builder;
use microsim_core::sim::net::Electrical;
use microsim_core::{Fault, FindingKind};
use microsim_devices::usb::Host;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_proto::usb::Pins;
use microsim_proto::usb::transaction::{Endpoint as Pipe, Failure};

use super::endpoint::*;
use super::registers::*;
use super::*;
use crate::ModelledRegister;
use crate::rcc::u5::{HSI48ON, HSION, reg as rcc};
use crate::stm32u585::{Config, Param, Standalone, device};

mod clocks;
mod control;
mod dma;
mod errata;
mod high_speed;
mod host;
mod hs;
mod isochronous;
mod power;
mod session;
mod transfers;

/// RM0456 rev 7 table 6.
const OTG: u32 = 0x4204_0000;
const RCC: u32 = 0x4602_0C00;
const PWR: u32 = 0x4602_0800;
const GPIOA: u32 = 0x4202_0000;
const FLASH_ACR: u32 = 0x4002_2000;
/// OTGEN of RCC_AHB2ENR1 and OTGRST of RCC_AHB2RSTR1, sections 11.8.31 and
/// 11.8.22.
const OTG_BIT: u32 = 1 << 14;
const VOSR: u32 = 0x0C;
const SVMCR: u32 = 0x10;
const USV: u32 = 1 << 28;
/// Table 186.
const IRQ: u32 = 73;

/// The FIFOs that [`Bench::ready`] sets up: 128 words to receive, and 64 each
/// for the endpoints 0 to 2, which is all of the RAM.
const RECEIVE: u32 = 128;
const fn transmit(n: u32) -> u32 {
    64 << 16 | (RECEIVE + 64 * n)
}

/// The core sleeps.
const SLEEP: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
);

struct Bench {
    mcu: Standalone,
    host: Host,
}

fn config() -> Config {
    Config::new(device()).params(Param::Typical).skip_start_up()
}

/// A register of endpoint `n`.
const fn ins(n: u32, register: u32) -> u32 {
    reg::DIEPCTL0 + reg::STRIDE * n + register
}
const fn outs(n: u32, register: u32) -> u32 {
    reg::DOEPCTL0 + reg::STRIDE * n + register
}

/// EPTYP of bulk and interrupt endpoints, section 72.15.44.
const BULK: u32 = 0b10 << 18;
const INTERRUPT: u32 = 0b11 << 18;

/// The value of OTG_DIEPTSIZx and OTG_DOEPTSIZx.
const fn size(packets: u32, bytes: u32) -> u32 {
    packets << 19 | bytes
}

/// What OTG_GRXSTSP has: section 72.15.10.
fn status(status: Status, n: u32, count: u32) -> u32 {
    (status as u32) << 17 | count << 4 | n
}

impl Bench {
    /// A chip whose OTG is clocked, and as after a reset, and a host that
    /// has done nothing yet.
    fn new() -> Bench {
        Bench::of(config())
    }

    fn of(config: Config) -> Bench {
        let mut mcu = Standalone::new(config).unwrap();
        mcu.load(&elf_parse(SLEEP, EM_ARM).unwrap()).unwrap();
        Bench::on(mcu)
    }

    /// The same around `mcu`.
    fn on(mut mcu: Standalone) -> Bench {
        Bench::pulls_add(&mut mcu);
        Bench::open(mcu)
    }

    /// Pull D+ and D- down.
    fn pulls_add(mcu: &mut Standalone) {
        // USB 2.0 section 7.1.5.1: the pull-downs of a host.
        let pulls = Electrical { pull_down: 15_000.0, ..Electrical::PLACEHOLDER };
        let pads = ["PA12", "PA11"].map(|name| mcu.pad(name).unwrap());
        let mut cable = mcu.sim.component_build("the host's port", None).on(mcu.rails);
        for pad in pads {
            let pull_down = cable.driver_add(pad, pulls);
            cable.drive(pull_down, Drive::PullDown);
        }
    }

    /// The bench of `mcu` as it is.
    fn around(mcu: Standalone) -> Bench {
        Bench::around_with(mcu, Host::new)
    }

    /// The same with the host that `host` adds.
    fn around_with(
        mut mcu: Standalone,
        host: impl FnOnce(&mut Builder, Pins, &'static str) -> Host,
    ) -> Bench {
        let pins = Pins { dp: mcu.pad("PA12").unwrap(), dm: mcu.pad("PA11").unwrap() };
        let mut j1 = mcu.sim.component_build("J1", None).on(mcu.rails);
        let host = host(&mut j1, pins, "a USB host");
        Bench { mcu, host }
    }

    /// A chip whose OTG is clocked, with nothing that pulls D+ or D-.
    fn open(mcu: Standalone) -> Bench {
        let mut b = Bench::around(mcu);
        b.modify(RCC + rcc::AHB2ENR1, 0, 1).modify(RCC + rcc::AHB3ENR, 0, 1 << 2);
        // Range 3, a wait state and the HSI16 as SYSCLK.
        b.modify(PWR + VOSR, 0, 1 << 16).pass(Time::from_us(100));
        b.modify(FLASH_ACR, 0b1111, 1).modify(RCC + rcc::CR, 0, HSION | HSI48ON);
        b.pass(Time::from_us(10));
        b.modify(RCC + rcc::CFGR1, 0b11, 0b01).modify(PWR + SVMCR, 0, USV);
        b.modify(RCC + rcc::AHB2ENR1, 0, OTG_BIT).pass(Time::from_us(1));
        b
    }

    /// The same set up as a device, and attached with a session by BVALOVAL.
    fn attached() -> Bench {
        let mut b = Bench::new();
        b.attach();
        b
    }

    fn attach(&mut self) -> &mut Bench {
        // TRDT for 16 MHz, table 758.
        self.set(reg::GUSBCFG, FDMOD | 0xD << 10 | PHYSEL);
        self.set(reg::GCCFG, PWRDWN).set(reg::GOTGCTL, BVALOEN | BVALOVAL);
        self.set(reg::DCFG, RSVD_DCFG | 0b11).set(reg::GINTSTS, u32::MAX);
        self.set(reg::DCTL, 0).pass(Time::from_us(5))
    }

    /// The same after a reset by the host, with the FIFOs set up, and endpoint
    /// 0 ready for a SETUP.
    fn ready() -> Bench {
        let mut b = Bench::attached();
        b.host_reset();
        b.set_up();
        b
    }

    fn set_up(&mut self) -> &mut Bench {
        self.set(reg::GRXFSIZ, RECEIVE).set(reg::DIEPTXF0, transmit(0));
        self.set(reg::DIEPTXF1, transmit(1)).set(reg::DIEPTXF1 + 4, transmit(2));
        self.set(outs(0, reg::TSIZ), 3 << 29)
    }

    fn host_reset(&mut self) {
        self.run(async |mut host| host.reset().await);
        self.pass(Time::from_us(5)).set(reg::GINTSTS, u32::MAX);
    }

    fn modify(&mut self, addr: u32, clear: u32, set: u32) -> &mut Bench {
        let value = self.mcu.read(addr, Size::Word).unwrap() & !clear | set;
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(OTG + offset, Size::Word).unwrap()
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(OTG + offset, Size::Word, value)
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Bench {
        self.write(offset, value).unwrap();
        self
    }

    /// Set bits by a read and a write, as firmware does.
    #[track_caller]
    fn add(&mut self, offset: u32, bits: u32) -> &mut Bench {
        let value = self.read(offset);
        self.set(offset, value | bits)
    }

    /// Why a write is refused.
    #[track_caller]
    fn refused(&mut self, offset: u32, value: u32) -> String {
        self.write(offset, value).unwrap_err().to_string()
    }

    #[track_caller]
    fn pass(&mut self, span: Time) -> &mut Bench {
        self.try_pass(span).unwrap();
        self
    }

    fn try_pass(&mut self, span: Time) -> Result<(), String> {
        let end = self.mcu.now() + span;
        self.mcu.advance_to(end).map(|_| ()).map_err(|fault| fault.to_string())
    }

    fn requests(&self) -> bool {
        let cycle = self.mcu.cycles();
        self.mcu.chip.io.interrupts(cycle).contains(IRQ)
    }

    /// Whether the pull-up holds D+ high, by VIH of USB 2.0 section 7.1.4.1.
    fn is_pulled_up(&self) -> bool {
        let pad = self.mcu.pad("PA12").unwrap();
        self.mcu.sim.voltage(pad, self.mcu.rails.gnd).is_some_and(|volts| volts >= 2.0)
    }

    /// Have the host do `script`, to its end.
    #[track_caller]
    fn run<T: Send + 'static, F>(&mut self, script: impl FnOnce(Host) -> F + Send + 'static) -> T
    where
        F: Future<Output = T> + Send + 'static,
    {
        self.try_run(script).unwrap()
    }

    fn try_run<T: Send + 'static, F>(
        &mut self,
        script: impl FnOnce(Host) -> F + Send + 'static,
    ) -> Result<T, String>
    where
        F: Future<Output = T> + Send + 'static,
    {
        let host = self.host.clone();
        let mut part = self.mcu.sim.component_build("the test's script", None);
        let task = part.spawn(move |_| script(host));
        for _ in 0..20_000 {
            self.try_pass(Time::from_us(5))?;
            if let Some(result) = self.mcu.sim.result_take(&task) {
                return Ok(result);
            }
        }
        panic!("the host is not done after 100 ms");
    }

    // ---- transactions, which keep the host's toggle ----

    #[track_caller]
    fn setup(&mut self, pipe: &mut Pipe, request: [u8; 8]) -> Result<(), Failure> {
        let mut own = *pipe;
        let (after, result) = self.run(async move |mut host| {
            let result = host.setup(&mut own, request).await;
            (own, result)
        });
        *pipe = after;
        result
    }

    fn try_out(&mut self, pipe: &mut Pipe, data: &[u8]) -> Result<Result<(), Failure>, String> {
        let (mut own, data) = (*pipe, data.to_vec());
        let (after, result) = self.try_run(async move |mut host| {
            let result = host.out(&mut own, &data).await;
            (own, result)
        })?;
        *pipe = after;
        Ok(result)
    }

    #[track_caller]
    fn out(&mut self, pipe: &mut Pipe, data: &[u8]) -> Result<(), Failure> {
        self.try_out(pipe, data).unwrap()
    }

    fn try_in(&mut self, pipe: &mut Pipe) -> Result<Result<Vec<u8>, Failure>, String> {
        let mut own = *pipe;
        let (after, result) = self.try_run(async move |mut host| {
            let result = host.r#in(&mut own).await;
            (own, result)
        })?;
        *pipe = after;
        Ok(result)
    }

    #[track_caller]
    fn r#in(&mut self, pipe: &mut Pipe) -> Result<Vec<u8>, Failure> {
        self.try_in(pipe).unwrap()
    }

    // ---- endpoints ----

    /// Activate IN endpoint `n` of `kind` with FIFO `n`, and packets of 64
    /// bytes.
    #[track_caller]
    fn in_open(&mut self, n: u32, kind: u32) -> &mut Bench {
        self.set(ins(n, 0), kind | n << 22 | SET_EVEN | USBAEP | 64)
    }

    #[track_caller]
    fn out_open(&mut self, n: u32, kind: u32) -> &mut Bench {
        self.set(outs(n, 0), kind | SET_EVEN | USBAEP | 64)
    }

    /// Start a transfer of `data` from IN endpoint `n`, and write all of it to
    /// the FIFO.
    #[track_caller]
    fn in_start(&mut self, n: u32, data: &[u8]) -> &mut Bench {
        let packets = data.len().div_ceil(64).max(1) as u32;
        self.set(ins(n, reg::TSIZ), size(packets, data.len() as u32));
        self.add(ins(n, 0), EPENA | CNAK);
        data.chunks(64).for_each(|packet| {
            self.push(n, packet);
        });
        self
    }

    /// Write a packet to the FIFO of IN endpoint `n`.
    #[track_caller]
    fn push(&mut self, n: u32, packet: &[u8]) -> &mut Bench {
        for bytes in packet.chunks(4) {
            let mut word = [0; 4];
            word[..bytes.len()].copy_from_slice(bytes);
            self.set(reg::FIFO * (n + 1), u32::from_le_bytes(word));
        }
        self
    }

    /// Start a transfer of `packets` packets to OUT endpoint `n`.
    #[track_caller]
    fn out_start(&mut self, n: u32, packets: u32) -> &mut Bench {
        let setups = self.read(outs(n, reg::TSIZ)) & 0b11 << 29;
        self.set(outs(n, reg::TSIZ), setups | size(packets, 64 * packets));
        self.add(outs(n, 0), EPENA | CNAK)
    }

    /// Take a status word, and the data that follows it.
    #[track_caller]
    fn pop(&mut self) -> (u32, Vec<u8>) {
        let word = self.read(reg::GRXSTSP);
        let count = (word >> 4 & 0x7FF) as usize;
        let words = (0..count.div_ceil(4)).map(|_| self.read(reg::FIFO).to_le_bytes());
        let mut data: Vec<u8> = words.flatten().collect();
        data.truncate(count);
        // Without the number of the frame.
        (word & 0x1F_FFFF, data)
    }
}

/// The registers that are there in device mode.
fn of_device_mode() -> impl Iterator<Item = &'static ModelledRegister> {
    let is_hosts =
        |offset| matches!(offset, reg::HNPTXSTS | reg::HPTXFSIZ | reg::HCFG..reg::HOST_END);
    REGISTERS.iter().filter(move |register| !is_hosts(register.offset))
}

/// Section 72.15.55, and for OTG_GINTSTS ES0499 rev 12 section 2.25.5.
#[test]
fn registers_have_their_reset_values() {
    let mut b = Bench::new();
    for register in of_device_mode() {
        let value = b.read(register.offset);
        assert_eq!(value, register.reset.unwrap_or(value), "{}", register.name);
    }
    assert_eq!(b.read(reg::GINTSTS), 0x0400_0020 | CIDSCHG);
    // "This bit is always set to 1", section 72.15.43, whose reset value is 0.
    assert_eq!(b.read(ins(0, 0)), USBAEP);
    // ENUMSPD, and DEVLNSTS of the lines, which nothing pulls up yet.
    assert_eq!(b.read(reg::DSTS) & !(0b11 << 22), 0b11 << 1);
}

/// OTG_CID is an "Application-programmable ID field" (section 72.15.16), and
/// the others are the times of the VBUS pulsing, which only SRP uses.
#[test]
fn registers_without_an_effect_keep_their_value() {
    let mut b = Bench::new();
    for (offset, value) in
        [(reg::CID, 0x1234_5678), (reg::DVBUSDIS, 0x1000), (reg::DVBUSPULSE, 0x200)]
    {
        b.set(offset, value);
        assert_eq!(b.read(offset), value, "{offset:#x}");
    }
    assert!(b.refused(reg::GLPMCFG, 1).contains("OTG_GLPMCFG"));
    b.set(reg::GLPMCFG, 0);
    let fault = b.mcu.read(OTG + reg::HNPTXSTS, Size::Word).unwrap_err().to_string();
    assert!(fault.contains("OTG_HNPTXSTS"), "{fault}");
}

/// Section 72.15.35: "Bit [23]: Logic level of D+", and bit 22 that of D-.
#[test]
fn devlnsts_has_the_levels_of_the_lines() {
    let mut b = Bench::new();
    assert_eq!(b.read(reg::DSTS) >> 22, 0);
    b.attach();
    assert_eq!(b.read(reg::DSTS) >> 22, 0b10);
}

/// The values of the core that TinyUSB's dwc2_info.md lists for the STM32F723
/// and the STM32L4P5.
#[test]
fn the_registers_of_the_core_are_those_of_the_same_id() {
    let mut b = Bench::new();
    let core = [0x3C, 0x40, 0x44, 0x48, 0x4C, 0x50].map(|offset| b.read(offset));
    assert_eq!(core, [0x3000, 0x4F54_330A, 0, 0x229E_D520, 0x0200_D1E8, 0x17F0_8030]);
}

#[test]
fn only_words_can_be_accessed() {
    let mut b = Bench::new();
    for offset in [reg::GAHBCFG, reg::FIFO] {
        for size in [Size::Byte, Size::Half] {
            let refused = b.mcu.read(OTG + offset, size).unwrap_err().to_string();
            assert!(refused.contains("not of a word"), "{refused}");
            let refused = b.mcu.write(OTG + offset, size, 0).unwrap_err().to_string();
            assert!(refused.contains("not of a word"), "{refused}");
        }
    }
}

#[test]
fn what_is_not_modelled_is_a_fault_by_name() {
    for (offset, value, why) in [
        (reg::GUSBCFG, FHMOD | FDMOD, "FHMOD and FDMOD"),
        (reg::GUSBCFG, HNPCAP, "HNP or SRP"),
        (reg::GUSBCFG, SRPCAP, "HNP or SRP"),
        (reg::GUSBCFG, 1 << 17, "a reserved bit of OTG_GUSBCFG"),
        (reg::GOTGCTL, 1 << 1, "OTG_GOTGCTL"),
        (reg::GOTGCTL, 1 << 4, "OTG_GOTGCTL"),
        (reg::GAHBCFG, 1 << 5, "a reserved bit of OTG_GAHBCFG"),
        (reg::GRSTCTL, PSRST, "PSRST"),
        (reg::GRSTCTL, FCRST, "FCRST"),
        (reg::GRSTCTL, 1 << 3, "a reserved bit of OTG_GRSTCTL"),
        (reg::GCCFG, 1 << 17, "battery charging"),
        (reg::GCCFG, 1 << 20, "battery charging"),
        (reg::GCCFG, 1 << 22, "a reserved bit of OTG_GCCFG"),
        (reg::GLPMCFG, 1, "link power management"),
        (reg::DCFG, 1 << 13, "a reserved bit of OTG_DCFG"),
        (reg::DCTL, 1 << 4, "test mode"),
        (reg::DCTL, 1 << 18, "link power management"),
        (reg::DCTL, 1 << 12, "a reserved bit of OTG_DCTL"),
        (reg::DIEPMSK, 1 << 8, "a reserved bit of OTG_DIEPMSK"),
        (reg::DOEPMSK, 1 << 6, "a reserved bit of OTG_DOEPMSK"),
        (reg::PCGCCTL, 1 << 5, "a reserved bit of OTG_PCGCCTL"),
        (outs(1, 0), SNPM, "Snoop mode"),
        (ins(1, 0), SNPM, "a reserved bit of OTG_DIEPCTLx"),
        (ins(0, reg::TSIZ), 1 << 7, "a reserved bit of OTG_DIEPTSIZx"),
        (outs(0, reg::TSIZ), 1 << 20, "a reserved bit of OTG_DIEPTSIZx"),
    ] {
        let refused = Bench::new().refused(offset, value);
        assert!(refused.contains(why), "{offset:#x} {value:#x}: {refused}");
    }
    for offset in [0x30, 0x58, 0x104 + 15 * 4, 0x840, 0x9C0, 0xB04, 0xE04] {
        let refused = Bench::new().mcu.read(OTG + offset, Size::Word).unwrap_err().to_string();
        assert!(refused.contains("OTG"), "{offset:#x}: {refused}");
    }
}

/// Section 72.16.5: "NPTXFEM and RXFLVLM in the OTG_GINTMSK register must be
/// cleared".
#[test]
fn the_masks_of_the_hosts_fifos_are_a_fault_in_device_mode() {
    for bit in [NPTXFE, PTXFE] {
        assert!(Bench::new().refused(reg::GINTMSK, bit).contains("in device mode"));
    }
    assert!(Bench::new().mcu.read(OTG + reg::HNPTXSTS, Size::Word).is_err());
}

/// Section 72.15.6 of MMIS: "The register access is completed on the AHB with
/// an OKAY response, but is ignored by the core internally".
#[test]
fn an_access_to_a_register_of_host_mode_sets_mmis() {
    for offset in [reg::HCFG, reg::HFIR, reg::HPRT, 0x500, 0x66C, reg::HPTXFSIZ] {
        let mut b = Bench::new();
        b.set(reg::GINTSTS, u32::MAX).set(offset, 5);
        assert_eq!(b.read(reg::GINTSTS) & MMIS, MMIS, "{offset:#x}");
        b.set(reg::GINTSTS, MMIS);
        // OTG_HPRT is there in both modes (section 72.15.27).
        let flag = if offset == reg::HPRT { 0 } else { MMIS };
        assert_eq!((b.read(offset), b.read(reg::GINTSTS) & MMIS), (0, flag), "{offset:#x}");
    }
    let mut b = Bench::new();
    b.set(reg::HPRT, 0);
    assert_eq!((b.read(reg::HPRT), b.read(reg::GINTSTS) & MMIS), (0, 0));
}

/// What ST's HAL and TinyUSB write for endpoints that there are none of, and to
/// registers that other chips have.
#[test]
fn registers_that_only_other_chips_have_ignore_what_the_hal_writes() {
    let mut b = Bench::new();
    for offset in [0x118, 0x13C, 0x83C, 0x5C, ins(6, reg::INT), outs(14, reg::INT)] {
        assert_eq!(b.set(offset, 0xFB7F).read(offset), 0, "{offset:#x}");
    }
}

/// Section 72.15.5: CSRST clears the registers but for STPPCLK, GATEHCLK, DSPD,
/// SDIS and OTG_GCCFG, and flushes the FIFOs.
#[test]
fn a_soft_reset_keeps_what_the_manual_lists() {
    let mut b = Bench::new();
    b.set(reg::GAHBCFG, GINTMSK).set(reg::GINTMSK, SOF).set(reg::DCFG, RSVD_DCFG | 5 << 4 | 0b11);
    b.set(reg::DAINTMSK, 1).set(reg::DIEPTXF1, transmit(1)).set(reg::GCCFG, PWRDWN);
    b.set(reg::DCTL, SDIS | SGONAK).set(reg::GINTSTS, u32::MAX).set(reg::PCGCCTL, GATEHCLK);
    b.in_open(1, BULK).set(reg::GUSBCFG, FDMOD);
    assert_eq!(b.read(reg::GRXSTSR), status(Status::GlobalNak, 0, 0));
    b.set(reg::GRSTCTL, CSRST);
    assert_eq!(b.read(reg::GRSTCTL), AHBIDL | CSRST);
    b.pass(Time::from_us(1));
    assert_eq!(b.read(reg::GRSTCTL), AHBIDL);
    for register in of_device_mode() {
        let expected = match register.name {
            "DCFG" => RSVD_DCFG | 0b11,
            "GCCFG" => PWRDWN,
            "GINTSTS" => 0x0400_0020 | CIDSCHG,
            "PCGCCTL" => PCGCCTL_RESET | GATEHCLK,
            _ => register.reset.unwrap_or_else(|| b.read(register.offset)),
        };
        assert_eq!(b.read(register.offset), expected, "{}", register.name);
    }
    // SDIS, which the reset value has set too.
    b.set(reg::DCTL, 0).set(reg::GRSTCTL, CSRST);
    assert_eq!(b.read(reg::DCTL), 0);
}

/// Section 72.15.46 has no MCNT, which Embassy writes to it.
#[test]
fn endpoint_0_has_no_mcnt() {
    let mut b = Bench::ready();
    b.set(ins(0, reg::TSIZ), 1 << 29 | 1 << 19 | 64);
    assert_eq!(b.read(ins(0, reg::TSIZ)), 1 << 19 | 64);
}

/// Section 72.15.5: a flush "requires 8 clocks (slowest of PHY or AHB clock) to
/// clear", so none without the clock of the PHY.
#[test]
fn a_reset_or_a_flush_ends_only_with_the_clock() {
    for bit in [CSRST, TXFFLSH | 0x10 << 6, RXFFLSH] {
        let mut b = Bench::new();
        b.set(reg::GRSTCTL, bit);
        assert_eq!(b.read(reg::GRSTCTL), AHBIDL | bit);
        b.pass(Time::from_us(1));
        assert_eq!(b.read(reg::GRSTCTL), AHBIDL);
        b.modify(RCC + rcc::CR, HSI48ON, 0).pass(Time::from_us(1)).set(reg::GRSTCTL, bit);
        b.pass(Time::from_ms(1));
        assert_eq!(b.read(reg::GRSTCTL), AHBIDL | bit);
        b.modify(RCC + rcc::CR, 0, HSI48ON).pass(Time::from_us(5)).read(reg::GRSTCTL);
        b.pass(Time::from_us(1));
        assert_eq!(b.read(reg::GRSTCTL), AHBIDL);
        b.set(reg::PCGCCTL, STPPCLK).set(reg::GRSTCTL, bit).pass(Time::from_ms(1));
        assert_eq!(b.read(reg::GRSTCTL), AHBIDL | bit);
    }
    // 8 cycles of HCLK at 16 MHz are 500 ns.
    let mut b = Bench::new();
    b.set(reg::GRSTCTL, RXFFLSH).pass(Time::from_ns(375));
    assert_eq!(b.read(reg::GRSTCTL), AHBIDL | RXFFLSH);
    b.pass(Time::from_ns(250));
    assert_eq!(b.read(reg::GRSTCTL), AHBIDL);
    assert!(b.refused(reg::GRSTCTL, 6 << 6 | TXFFLSH).contains("has not"));
}

/// GINTMSK of OTG_GAHBCFG is over the masks of OTG_GINTMSK (section 72.15.3),
/// and a flag requests from the next cycle on.
#[test]
fn the_global_mask_is_over_the_others() {
    let mut b = Bench::new();
    b.set(reg::GINTMSK, CIDSCHG).pass(Time::from_us(1));
    assert!(!b.requests());
    b.set(reg::GAHBCFG, GINTMSK);
    assert!(!b.requests());
    b.pass(Time::from_us(1));
    assert!(b.requests());
    b.set(reg::GINTSTS, CIDSCHG).pass(Time::from_us(1));
    assert!(!b.requests());
}

/// Table 563: the SOF of the OTG is ITR11 of TIM2, of a chip that has it.
#[test]
fn tim2_counts_the_frames_by_itr11() {
    const TIM2: u32 = 0x4000_0000;
    let mut b = Bench::attached();
    b.modify(RCC + rcc::APB1ENR1, 0, 1);
    // TS = 01111 and SMS = 0111, external clock mode 1.
    b.modify(TIM2 + 0x08, 0, 1 << 20 | 0b111 << 4 | 0b111).modify(TIM2, 0, 1);
    b.host_reset();
    while b.read(reg::GINTSTS) & SOF == 0 {
        b.pass(Time::from_us(5));
    }
    b.pass(Time::from_us(10));
    let (count, frame) = (b.mcu.read(TIM2 + 0x24, Size::Word).unwrap(), b.read(reg::DSTS) >> 8);
    b.pass(Time::from_ms(10));
    let passed = (b.read(reg::DSTS) >> 8) - frame;
    assert!((9..=10).contains(&passed), "{passed}");
    assert_eq!(b.mcu.read(TIM2 + 0x24, Size::Word).unwrap(), count + passed);
}

/// Section 72.8.2: a pulse "with a width of 20 HCLK cycles" on the pad, here of
/// 62.5 ns, and the same to the CRS. OTG_FS_NOE is low while the device drives.
#[test]
fn a_sof_gives_a_pulse_of_20_cycles() {
    let mut b = Bench::ready();
    b.modify(GPIOA, 0b11 << 16, 0b10 << 16).modify(GPIOA + 0x24, 0xF, 10);
    let pad = b.mcu.pad("PA8").unwrap();
    let watch = b.mcu.sim.component_build("a watch", None).spawn(async move |cx| {
        loop {
            cx.changed(pad).await;
            if cx.level(pad) == Level::High {
                break;
            }
        }
        let start = cx.now();
        cx.changed(pad).await;
        cx.now() - start
    });
    b.pass(Time::from_ms(3));
    let width = b.mcu.sim.result_take(&watch).expect("a pulse");
    assert!((Time::from_ns(1230)..=Time::from_ns(1270)).contains(&width), "{width:?}");
}
