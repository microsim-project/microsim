//! Tests of the USB on a whole STM32U545, with a USB host on D+ and D-: RM0456
//! rev 7 chapter 71.
//!
//! The test reads and writes registers as a debugger would, while the core
//! sleeps. SYSCLK is the HSI16, and the USB has the HSI48.

use microsim_asm::thumb_asm;
use microsim_core::Fault;
use microsim_core::peripheral::Reset;
use microsim_core::sim::net::Electrical;
use microsim_core::units::Voltage;
use microsim_devices::usb::Host;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_proto::usb::Pins;
use microsim_proto::usb::transaction::{Endpoint as Pipe, Failure};

use super::endpoint::*;
use super::*;
use crate::full_speed::PULL_UP;
use crate::rcc::u5::{HSI48ON, HSION, reg as rcc};
use crate::stm32u545::{Config, Param, Standalone, device};

mod clocks;
mod double;
mod frames;
mod host;
mod isochronous;
mod power;
mod transfers;

/// RM0456 rev 7 table 6.
const USB: u32 = 0x4001_6000;
const RCC: u32 = 0x4602_0C00;
const PWR: u32 = 0x4602_0800;
const GPIOA: u32 = 0x4202_0000;
const FLASH_ACR: u32 = 0x4002_2000;
/// Its bit in RCC_APB2ENR and RCC_APB2RSTR, sections 11.8.35 and 11.8.26.
const USB_BIT: u32 = 1 << 24;
const APB2ENR: u32 = 0xA4;
const APB2RSTR: u32 = 0x7C;
const VOSR: u32 = 0x0C;
const SVMCR: u32 = 0x10;
const USV: u32 = 1 << 28;
/// Table 186.
const IRQ: u32 = 73;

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
    /// The host on its bus, if it is a device.
    host: Option<Host>,
}

fn config() -> Config {
    Config::new(device()).params(Param::Typical).skip_start_up()
}

impl Bench {
    /// A chip whose USB is clocked and still in reset, and a host that has done
    /// nothing yet.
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
        let pins = Pins { dp: mcu.pad("PA12").unwrap(), dm: mcu.pad("PA11").unwrap() };
        let mut j1 = mcu.sim.component_build("J1", None).on(mcu.rails);
        // USB 2.0 section 7.1.5.1: the pull-downs of a host.
        let pulls = Electrical { pull_down: 15_000.0, ..Electrical::PLACEHOLDER };
        for net in [pins.dp, pins.dm] {
            let pull_down = j1.driver_add(net, pulls);
            j1.drive(pull_down, Drive::PullDown);
        }
        let host = Host::new(&mut j1, pins, "a USB host");
        drop(j1);
        Bench { host: Some(host), ..Bench::open(mcu) }
    }

    /// The same with nothing on D+ and D-.
    fn open(mcu: Standalone) -> Bench {
        let mut b = Bench { mcu, host: None };
        b.modify(RCC + rcc::AHB2ENR1, 0, 1).modify(RCC + rcc::AHB3ENR, 0, 1 << 2);
        // PA11 and PA12 on AF10.
        b.modify(GPIOA + 0x24, 0, 0xAA << 12).modify(GPIOA, 0b0101 << 22, 0);
        // Range 3, a wait state and the HSI16 as SYSCLK.
        b.modify(PWR + VOSR, 0, 1 << 16).pass(Time::from_us(100));
        b.modify(FLASH_ACR, 0b1111, 1).modify(RCC + rcc::CR, 0, HSION | HSI48ON);
        b.pass(Time::from_us(10));
        b.modify(RCC + rcc::CFGR1, 0b11, 0b01).modify(PWR + SVMCR, 0, USV);
        b.modify(RCC + APB2ENR, 0, USB_BIT).pass(Time::from_us(1));
        b
    }

    /// The same with the transceiver on and the device attached.
    fn attached() -> Bench {
        let mut b = Bench::new();
        b.attach();
        b
    }

    /// As section 71.5.2 has it.
    fn attach(&mut self) -> &mut Bench {
        self.set(reg::CNTR, USBRST).pass(Time::from_us(1));
        self.set(reg::CNTR, 0).set(reg::ISTR, 0).set(reg::BCDR, DPPU_DPD).pass(Time::from_us(5))
    }

    /// The same after a reset by the host, with the address 0 enabled.
    fn ready() -> Bench {
        let mut b = Bench::attached();
        b.host_reset();
        b.set(reg::DADDR, EF);
        b
    }

    fn host_reset(&mut self) {
        self.run(async |mut host| host.reset().await);
        self.pass(Time::from_us(5)).set(reg::ISTR, 0);
    }

    fn modify(&mut self, addr: u32, clear: u32, set: u32) -> &mut Bench {
        let value = self.mcu.read(addr, Size::Word).unwrap() & !clear | set;
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(USB + offset, Size::Word).unwrap()
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(USB + offset, Size::Word, value)
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Bench {
        self.write(offset, value).unwrap();
        self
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

    /// The level of `pad`: of one that is pulled both ways what a receiver of
    /// USB reads, by VIL and VIH of USB 2.0 section 7.1.4.1.
    fn level(&self, pad: &str) -> Level {
        let pad = self.mcu.pad(pad).unwrap();
        match self.mcu.nets().level(pad) {
            Level::Unknown => match self.mcu.sim.voltage(pad, self.mcu.rails.gnd) {
                Some(..=0.8) => Level::Low,
                Some(2.0..) => Level::High,
                _ => Level::Unknown,
            },
            level => level,
        }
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
        let host = self.host.clone().unwrap();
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

    fn try_setup(&mut self, pipe: &mut Pipe, request: [u8; 8]) -> Result<(), Failure> {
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

    fn chep(&mut self, n: u32) -> u32 {
        self.read(reg::CHEP0R + 4 * n)
    }

    /// Write USB_CHEPnR so that it is `value`, whose flags can only be cleared.
    #[track_caller]
    fn chep_set(&mut self, n: u32, value: u32) -> &mut Bench {
        const TOGGLES: u32 = DTOGRX | STATRX | DTOGTX | STATTX;
        let toggles = (self.chep(n) ^ value) & TOGGLES;
        self.set(reg::CHEP0R + 4 * n, value & !TOGGLES | toggles)
    }

    /// Give descriptor `which` of endpoint `n` a buffer of 64 bytes at
    /// [`buffer`], with `count` bytes to send.
    fn describe(&mut self, n: u32, which: u32, count: u32) -> &mut Bench {
        let value = BLOCKS_64 | count << 16 | buffer(n, which);
        self.set(reg::SRAM + 8 * n + 4 * which, value)
    }

    /// The count in descriptor `which` of endpoint `n`.
    fn count(&mut self, n: u32, which: u32) -> u32 {
        self.pass(Time::from_us(1)).read(reg::SRAM + 8 * n + 4 * which) >> 16 & 0x3FF
    }

    fn load(&mut self, n: u32, which: u32, data: &[u8]) -> &mut Bench {
        for (at, bytes) in (0..).step_by(4).zip(data.chunks(4)) {
            let mut word = [0; 4];
            word[..bytes.len()].copy_from_slice(bytes);
            self.set(reg::SRAM + buffer(n, which) + at, u32::from_le_bytes(word));
        }
        self.describe(n, which, data.len() as u32)
    }

    fn unload(&mut self, n: u32, which: u32) -> Vec<u8> {
        let count = self.count(n, which) as usize;
        let words = (0..count.div_ceil(4) as u32)
            .map(|at| self.read(reg::SRAM + buffer(n, which) + 4 * at).to_le_bytes());
        let mut data: Vec<u8> = words.flatten().collect();
        data.truncate(count);
        data
    }
}

/// BLSIZE and NUM_BLOCK for a buffer of 64 bytes: section 71.7.2, table 746.
const BLOCKS_64: u32 = 1 << 31 | 1 << 26;

/// Where the tests have the buffer of descriptor `which` of endpoint `n`.
fn buffer(n: u32, which: u32) -> u32 {
    0x40 + 0x80 * n + 0x40 * which
}

/// STATTX and STATRX at a status.
const fn tx(status: u32) -> u32 {
    status << 4
}
const fn rx(status: u32) -> u32 {
    status << 12
}

/// Section 71.6. FNR's number means nothing, and D- is low and D+ floats.
#[test]
fn registers_have_their_reset_values() {
    let mut b = Bench::new();
    for register in REGISTERS {
        let value = b.read(register.offset);
        assert_eq!(value, register.reset.unwrap_or(0), "{}", register.name);
    }
}

/// Section 71.6: "The peripheral registers can be accessed by words (32-bit)."
/// Section 71.7 has the same of the memory.
#[test]
fn only_words_can_be_accessed() {
    let mut b = Bench::new();
    for offset in [reg::CNTR, reg::SRAM] {
        for size in [Size::Byte, Size::Half] {
            let refused = b.mcu.read(USB + offset, size).unwrap_err().to_string();
            assert!(refused.contains("not of a word"), "{refused}");
            let refused = b.mcu.write(USB + offset, size, 0).unwrap_err().to_string();
            assert!(refused.contains("not of a word"), "{refused}");
        }
    }
}

/// The memory has 2048 bytes, up to 0x4001_6BFF: table 6.
#[test]
fn the_memory_keeps_words_and_ends_after_2048_bytes() {
    let mut b = Bench::new();
    b.set(reg::SRAM, 0x1234_5678).set(reg::SRAM + 0x7FC, 0x9ABC_DEF0);
    assert_eq!([0, 4, 0x7FC].map(|at| b.read(reg::SRAM + at)), [0x1234_5678, 0, 0x9ABC_DEF0]);
    assert!(b.write(reg::SRAM + 0x800, 0).is_err());
}

#[test]
fn what_is_not_modelled_is_a_fault_by_name() {
    for (offset, value, why) in [
        (reg::CNTR, L1RES, "link power management"),
        (reg::CNTR, 1 << 6, RESERVED),
        (reg::CNTR, 1 << 18, RESERVED),
        (reg::LPMCSR, 1, "link power management"),
        (reg::LPMCSR, 2, "link power management"),
        (reg::LPMCSR, 0x100, RESERVED),
        (reg::BCDR, 1, "battery charging"),
        (reg::BCDR, 1 << 3, "battery charging"),
        (reg::BCDR, 1 << 8, RESERVED),
    ] {
        let refused = Bench::new().refused(offset, value);
        assert!(refused.contains(why), "{offset:#x} {value:#x}: {refused}");
    }
    let mut b = Bench::new();
    b.set(reg::CNTR, 0);
    for (offset, value, why) in [
        (reg::DADDR, 0x100, RESERVED),
        (reg::CHEP0R, 1 << 16, "the host's bits"),
        (reg::CHEP0R, 1 << 24, "the host's bits"),
        (reg::CHEP0R, 1 << 31, RESERVED),
    ] {
        let refused = b.refused(offset, value);
        assert!(refused.contains(why), "{offset:#x} {value:#x}: {refused}");
    }
}

/// Section 71.6: what is read-only keeps its value, and LPMCSR's REMWAKE and
/// BESL and BCDR's detection flags too.
#[test]
fn read_only_bits_ignore_writes() {
    let mut b = Bench::new();
    b.set(reg::CNTR, 0).set(reg::ISTR, 0);
    b.set(reg::ISTR, u32::MAX).set(reg::FNR, u32::MAX).set(reg::LPMCSR, 0xFC).set(reg::BCDR, 0xF0);
    b.set(reg::CNTR, SUSPRDY);
    for offset in [reg::ISTR, reg::FNR, reg::LPMCSR, reg::BCDR, reg::CNTR] {
        assert_eq!(b.read(offset), 0, "{offset:#x}");
    }
}

/// Section 71.6.7: STATRX, STATTX, DTOGRX and DTOGTX are toggled by a write of
/// 1, VTRX and VTTX cleared by a write of 0, SETUP is read-only, and the others
/// are written.
#[test]
fn an_endpoints_bits_are_written_toggled_or_cleared() {
    let mut endpoint = Endpoint::default();
    endpoint.value = VTRX | VTTX | SETUP;
    endpoint.write(VTTX | DTOGRX | rx(NAK) | tx(VALID) | CONTROL | EPKIND | 5).unwrap();
    assert_eq!(endpoint.value, VTTX | SETUP | DTOGRX | rx(NAK) | tx(VALID) | CONTROL | EPKIND | 5);
    endpoint.write(DTOGRX | DTOGTX | rx(STALL) | tx(STALL) | VTRX).unwrap();
    assert_eq!(endpoint.value, SETUP | DTOGTX | rx(VALID) | tx(NAK));
}

/// Section 71.5.3: the flow control starts with "The end of the first
/// transaction occurring after having set DBL_BUF".
#[test]
fn setting_dbl_buf_again_starts_the_flow_control_anew() {
    let mut endpoint = Endpoint::default();
    endpoint.write(BULK | EPKIND | DTOGRX | tx(VALID)).unwrap();
    endpoint.ended(Way::Tx);
    assert_eq!(endpoint.status(Way::Tx), NAK);
    endpoint.write(BULK).unwrap();
    endpoint.write(BULK | EPKIND | tx(VALID ^ NAK)).unwrap();
    // Both toggles are at 1.
    assert_eq!(endpoint.answer(Way::Tx), Ok(VALID));
    endpoint.ended(Way::Tx);
    assert_eq!(endpoint.status(Way::Tx), NAK);
}

/// Section 71.6.7 of SETUP: "This bit is kept frozen while VTRX bit is at 1".
#[test]
fn setup_keeps_its_value_while_vtrx_is_set() {
    let mut endpoint = Endpoint::default();
    endpoint.write(CONTROL).unwrap();
    endpoint.set_up();
    endpoint.ended(Way::Rx);
    assert_eq!(endpoint.value & SETUP, SETUP);
    endpoint.write(CONTROL).unwrap();
    endpoint.ended(Way::Rx);
    assert_eq!(endpoint.value & SETUP, 0);
}

/// Section 71.6.1: USBRST resets the USB "exactly as it happens when receiving
/// a RESET signaling on the USB", after which only VTRX and VTTX are kept
/// (section 71.6.7).
#[test]
fn usbrst_resets_the_address_and_the_endpoints() {
    let mut b = Bench::new();
    b.set(reg::CNTR, 0);
    assert_eq!(b.read(reg::ISTR), RST_DCON);
    b.set(reg::DADDR, EF | 9).chep_set(1, rx(VALID) | BULK | 1);
    b.set(reg::CNTR, USBRST | CTR);
    assert_eq!((b.read(reg::DADDR), b.chep(1)), (0, 0));
    for (offset, value) in [(reg::CHEP0R, 1), (reg::DADDR, EF)] {
        assert!(b.refused(offset, value).contains("with USBRST set"));
    }
    assert_eq!(b.read(reg::CNTR), USBRST | CTR);
}

/// Section 71.6.6: DPPU_DPD attaches the pull-up of D+. DS14216 rev 5 table 138
/// has it at 900 to 1575 ohms.
#[test]
fn the_pull_up_is_on_dp_while_dppu_is_set_and_the_transceiver_is_on() {
    let mut b = Bench::attached();
    assert_eq!((b.level("PA12"), b.level("PA11")), (Level::High, Level::Low));
    assert!((900.0..1575.0).contains(&PULL_UP.pull_up));
    assert_eq!(b.read(reg::FNR) & (RXDP | RXDM), RXDP);
    b.set(reg::BCDR, 0).set(reg::ISTR, 0).pass(Time::from_ms(2));
    assert_ne!(b.level("PA12"), Level::High);
    // Without a bus there is no frame to miss.
    assert_eq!(b.read(reg::ISTR), 0);
    b.set(reg::BCDR, DPPU_DPD).pass(Time::from_us(1));
    assert_eq!(b.level("PA12"), Level::High);
    b.set(reg::CNTR, PDWN).pass(Time::from_us(1));
    assert_ne!(b.level("PA12"), Level::High);
    assert_eq!(b.mcu.sim.findings(), []);
}

/// DS14216 rev 5 table 138: tSTARTUP is at most 1 µs.
#[test]
fn attaching_within_the_start_up_time_is_a_fault() {
    for (us, starts) in [(0, false), (1, true)] {
        let mut b = Bench::new();
        b.set(reg::CNTR, 0).pass(Time::from_us(us));
        let result = b.write(reg::BCDR, DPPU_DPD).map_err(|fault| fault.to_string());
        assert_eq!(result.is_ok(), starts, "{result:?}");
        assert!(starts || result.unwrap_err().contains("tSTARTUP"));
    }
}

/// Section 71.6.1: "Reception and transmission are disabled until the RST_DCON
/// bit is cleared." The address and the endpoints are reset.
#[test]
fn a_reset_by_the_host_resets_the_device() {
    let mut b = Bench::attached();
    b.host_reset();
    b.set(reg::DADDR, EF).describe(1, 1, 0).chep_set(1, rx(VALID) | BULK | 1);
    assert_eq!(b.out(&mut Pipe::new(0, 1), &[1]), Ok(()));
    b.chep_set(2, rx(VALID) | BULK | 2).run(async |mut host| host.reset().await);
    b.pass(Time::from_us(5));
    assert_eq!(b.read(reg::ISTR) & RST_DCON, RST_DCON);
    // Section 71.6.7: VTRX and VTTX are kept.
    assert_eq!((b.read(reg::DADDR), b.chep(1), b.chep(2)), (0, VTRX, 0));
    b.set(reg::DADDR, EF).describe(0, 1, 0).chep_set(0, rx(NAK) | CONTROL);
    let mut pipe = Pipe::new(0, 0);
    b.chep_set(1, 0);
    assert_eq!(b.try_setup(&mut pipe, [0; 8]), Err(Failure::Timeout));
    b.set(reg::ISTR, 0);
    assert_eq!(b.try_setup(&mut pipe, [0; 8]), Ok(()));
}

/// RCC's reset takes the registers back and detaches the device.
#[test]
fn a_reset_by_rcc_detaches_the_device() {
    let mut b = Bench::ready();
    b.set(reg::SRAM, 77);
    b.modify(RCC + APB2RSTR, 0, USB_BIT).modify(RCC + APB2RSTR, USB_BIT, 0);
    b.pass(Time::from_us(1));
    assert_ne!(b.level("PA12"), Level::High);
    assert_eq!([reg::CNTR, reg::ISTR, reg::BCDR].map(|at| b.read(at)), [3, 0, 0]);
    // The memory is no register. No document says so of this one.
    assert_eq!(b.read(reg::SRAM), 77);
    b.modify(RCC + APB2ENR, USB_BIT, 0);
}

/// A reset of the chip does too, and the device can be attached again.
#[test]
fn a_reset_of_the_chip_detaches_the_device() {
    let mut b = Bench::ready();
    b.mcu.reset(Reset::External).unwrap();
    b.pass(Time::from_us(1));
    assert_ne!(b.level("PA12"), Level::High);
}
