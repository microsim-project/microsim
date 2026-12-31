//! Tests of the USB device against the PY32F07X Reference Manual V0.2 ("RM"),
//! on [`crate::testing`]'s bench, with a USB host on D+ and D-.
//!
//! SYSCLK is the HSI at 24 MHz, from which the PLL makes 48 MHz. The tests
//! write the registers as Puya's driver does, a byte at a time.

use microsim_devices::usb::Host;
use microsim_proto::usb::transaction::{Endpoint, Failure};

use super::*;
use crate::Param;
use crate::py32f072::{Config, device};
use crate::testing::{Bench, RCC_APBENR1};

mod control;
mod dma;
mod isochronous;
mod pipe;

const USB: u32 = 0x4000_5C00;
const RCC_CR: u32 = 0x4002_1000;
const RCC_ICSCR: u32 = 0x4002_1004;
const RCC_PLLCFGR: u32 = 0x4002_100C;
const RCC_APBRSTR1: u32 = 0x4002_102C;
const FLASH_ACR: u32 = 0x4002_2000;
/// USBEN in RCC_APBENR1, and USBRST in RCC_APBRSTR1.
const USBEN: u32 = 1 << 23;
const HSION: u32 = 1 << 8;
const PLLON: u32 = 1 << 24;
/// RCC_ICSCR with the HSI at 24 MHz by its factory's trim.
const ICSCR: u32 = 0x00FF_9080;
/// RM section 13.1.3.
const IRQ: u32 = 31;

/// The bytes of the registers, as the driver in Puya's firmware package names
/// them.
const ADDR: u32 = reg::CR;
const POWER: u32 = reg::CR + 1;
const INT_USB: u32 = reg::INTR;
const INT_OUT: u32 = reg::INTR + 1;
const INT_IN: u32 = reg::INTR + 2;
const INDEX: u32 = reg::FRAME + 2;
const CSR0: u32 = reg::EP0CSR;
const COUNT0: u32 = reg::EP0CSR + 1;
const IN_CSR2: u32 = reg::INEPX_CSR;
const IN_CSR1: u32 = reg::INEPX_CSR + 1;
const MAX_IN: u32 = reg::INEPX_CSR + 2;
const OUT_CSR2: u32 = reg::OUTEPX_CSR;
const OUT_CSR1: u32 = reg::OUTEPX_CSR + 1;
const MAX_OUT: u32 = reg::OUTEPX_CSR + 2;

struct Bus {
    b: Bench,
    host: Host,
}

impl Bus {
    /// A chip with its PLL on and the clock of its USB device, and a host that
    /// has done nothing yet.
    fn new() -> Bus {
        Bus::with(Param::Typical)
    }

    /// The same with the chip's fHSI at `hsi`.
    fn with(hsi: Param) -> Bus {
        let config = Config::new(device()).param("fHSI", hsi).unwrap();
        let mut b = Bench::with(config, USB).enable(RCC_APBENR1, USBEN);
        b.or(FLASH_ACR, 1);
        for (address, value) in [(RCC_ICSCR, ICSCR), (RCC_PLLCFGR, 0b10), (RCC_CR, HSION | PLLON)] {
            b.mcu.write(address, Size::Word, value).unwrap();
        }
        let pins = Pins { dp: b.mcu.pad("PA12").unwrap(), dm: b.mcu.pad("PA11").unwrap() };
        let mut j1 = b.mcu.sim.component_build("J1", None).on(b.mcu.rails);
        // USB 2.0 section 7.1.5.1: the pull-downs of a host.
        let pulls = Electrical { pull_down: 15_000.0, ..Electrical::PLACEHOLDER };
        for net in [pins.dp, pins.dm] {
            let pull_down = j1.driver_add(net, pulls);
            j1.drive(pull_down, Drive::PullDown);
        }
        let host = Host::new(&mut j1, pins, "a USB host");
        let mut bus = Bus { b, host };
        bus.wait(Time::from_ms(1));
        bus
    }

    /// The same with the device attached, and reset by the host.
    fn attached() -> Bus {
        let mut bus = Bus::new();
        bus.get(INT_USB);
        bus.wait(Time::from_ms(1));
        bus.run(async |mut host| host.reset().await);
        // The host leaves the device this long to recover.
        bus.wait(Time::from_ms(10));
        for register in [INT_USB, INT_OUT, INT_IN] {
            bus.get(register);
        }
        bus
    }

    fn wait(&mut self, span: Time) {
        self.try_wait(span).unwrap();
    }

    fn try_wait(&mut self, span: Time) -> Result<(), String> {
        let end = self.b.mcu.now() + span;
        self.b.mcu.advance_to(end).map(|_| ()).map_err(|fault| fault.to_string())
    }

    fn get(&mut self, offset: u32) -> u8 {
        self.b.mcu.read(USB + offset, Size::Byte).unwrap() as u8
    }

    fn set(&mut self, offset: u32, value: u8) {
        self.b.mcu.write(USB + offset, Size::Byte, value.into()).unwrap();
    }

    /// Why a byte cannot be read, or written.
    fn unreadable(&mut self, offset: u32) -> String {
        self.b.mcu.read(USB + offset, Size::Byte).unwrap_err().to_string()
    }

    fn refused(&mut self, offset: u32, value: u8) -> String {
        self.b.mcu.write(USB + offset, Size::Byte, value.into()).unwrap_err().to_string()
    }

    fn load(&mut self, n: u32, data: &[u8]) {
        for &byte in data {
            self.set(reg::FIFO + 4 * n, byte);
        }
    }

    fn unload(&mut self, n: u32, count: usize) -> Vec<u8> {
        (0..count).map(|_| self.get(reg::FIFO + 4 * n)).collect()
    }

    /// Have the host do `script`, to its end.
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
        let mut part = self.b.mcu.sim.component_build("the test's script", None);
        let task = part.spawn(move |_| script(host));
        for _ in 0..20_000 {
            self.try_wait(Time::from_us(5))?;
            if let Some(result) = self.b.mcu.sim.result_take(&task) {
                return Ok(result);
            }
        }
        panic!("the host is not done after 100 ms");
    }

    fn setup(&mut self, request: [u8; 8]) {
        self.run(async move |mut host| host.setup(&mut Endpoint::new(0, 0), request).await)
            .unwrap();
    }

    /// An OUT to `endpoint`, which keeps its toggle.
    fn out(&mut self, endpoint: &mut Endpoint, data: &[u8]) -> Result<(), Failure> {
        let (mut own, data) = (*endpoint, data.to_vec());
        let (after, result) = self.run(async move |mut host| {
            let result = host.out(&mut own, &data).await;
            (own, result)
        });
        *endpoint = after;
        result
    }

    fn r#in(&mut self, endpoint: &mut Endpoint) -> Result<Vec<u8>, Failure> {
        let mut own = *endpoint;
        let (after, result) = self.run(async move |mut host| {
            let result = host.r#in(&mut own).await;
            (own, result)
        });
        *endpoint = after;
        result
    }
}

/// RM section 34.5. COUNT0 and USB_OUTCOUNT mean nothing without a packet.
#[test]
fn registers_have_their_reset_values() {
    let mut bus = Bus::new();
    for register in REGISTERS {
        for (byte, reset) in (0..).zip(register.reset.unwrap().to_le_bytes()) {
            let offset = register.offset + byte;
            if offset != COUNT0 && offset & !3 != reg::OUTCOUNT {
                assert_eq!(bus.get(offset), reset, "{} byte {byte}", register.name);
            }
        }
    }
}

/// RM section 34.5: "when writing to a USB register you can only operate on a
/// byte (byte) or word (word) basis, and when reading to a USB register you can
/// only operate on a byte (byte) basis."
#[test]
fn the_registers_take_bytes_and_whole_words_and_give_bytes() {
    let mut bus = Bus::new();
    let mcu = &mut bus.b.mcu;
    mcu.write(USB + reg::INTRE, Size::Word, 0x0020_0204).unwrap();
    let fault =
        |result: Result<u32, _>| result.map_err(|fault: microsim_core::Fault| fault.to_string());
    for size in [Size::Half, Size::Word] {
        let refused = fault(mcu.read(USB + reg::INTRE, size)).unwrap_err();
        assert!(refused.contains("a read of more than a byte"), "{refused}");
    }
    assert!(mcu.write(USB + reg::INTRE, Size::Half, 0).is_err());
    let bytes = [0, 1, 2].map(|byte| bus.get(reg::INTRE + byte));
    assert_eq!(bytes, [0x04, 0x02, 0x20]);
}

/// RM section 34.5: writes are "on a byte (byte) or word (word) basis". The
/// Rust crate musb, with which py32-hal runs on a PY32F072, writes INMAXP and
/// OUTMAXP as half-words. The model takes these, and no others.
#[test]
fn a_maximum_packet_size_can_be_written_as_a_half_word() {
    let mut bus = Bus::attached();
    bus.set(reg::FRAME + 2, 1);
    for register in [reg::INEPX_CSR, reg::OUTEPX_CSR] {
        bus.b.mcu.write(USB + register + 2, Size::Half, 8).unwrap();
        assert_eq!(bus.get(register + 2), 8);
        assert!(bus.b.mcu.write(USB + register, Size::Half, 0).is_err());
        assert!(bus.b.mcu.write(USB + register + 2, Size::Half, 0x0108).is_err());
    }
}

/// RM section 34.5.3 reserves the bits of USB_INTRE where endpoints 6 and 7
/// would be. An enable of an interrupt that cannot come has no effect, and the
/// Rust crate musb sets them. The other reserved bits are a fault.
#[test]
fn the_interrupts_of_endpoints_that_are_not_there_can_be_enabled() {
    let mut bus = Bus::new();
    bus.set(reg::INTRE + 1, 0xFE);
    bus.set(reg::INTRE + 2, 0xFF);
    assert_eq!([1, 2].map(|byte| bus.get(reg::INTRE + byte)), [0x3E, 0x3F]);
    for (byte, value) in [(0, 0x10), (1, 0x01), (3, 0x01)] {
        assert!(bus.b.mcu.write(USB + reg::INTRE + byte, Size::Byte, value).is_err());
    }
}

/// AN1033E V1.7 section 15: "The USB 48MHz clock must be turned on first."
#[test]
fn an_access_without_the_plls_clock_is_a_fault() {
    let mut b = Bench::with(Config::new(device()), USB).enable(RCC_APBENR1, USBEN);
    let fault = b.mcu.read(USB, Size::Byte).unwrap_err().to_string();
    assert!(fault.contains("without the PLL's clock"), "{fault}");
}

/// USB 2.0 section 7.1.11: a full-speed device's data rate is within 0.25% of
/// 12 Mb/s. Three times 24 MHz is 72 MHz.
#[test]
fn a_pll_at_another_frequency_than_48_mhz_is_a_fault() {
    let mut b = Bench::with(Config::new(device()).param("fHSI", Param::Typical).unwrap(), USB)
        .enable(RCC_APBENR1, USBEN);
    b.or(FLASH_ACR, 1);
    for (address, value) in [(RCC_ICSCR, ICSCR), (RCC_PLLCFGR, 0b0110), (RCC_CR, HSION | PLLON)] {
        b.mcu.write(address, Size::Word, value).unwrap();
    }
    b.at(24_000);
    let fault = b.mcu.read(USB, Size::Byte).unwrap_err().to_string();
    assert!(fault.contains("the PLL not at 48 MHz"), "{fault}");
}

/// PY32F071-E Datasheet V1.4 table 5-42: the pull-up is in the chip. A
/// full-speed device's is on D+ (USB 2.0 section 7.1.5.1).
#[test]
fn the_device_pulls_dp_up_once_firmware_uses_it() {
    let mut bus = Bus::new();
    let [dp, gnd] = [bus.b.mcu.pad("PA12").unwrap(), bus.b.mcu.rails.gnd];
    // Above VIH of USB 2.0 section 7.1.4.1, against the host's pull-down.
    let is_high = |bus: &Bus| bus.b.mcu.sim.voltage(dp, gnd).unwrap() > 2.0;
    assert!(!is_high(&bus));
    bus.get(INT_USB);
    bus.wait(Time::from_us(1));
    assert!(is_high(&bus));
    // USBRST detaches it.
    for reset in [USBEN, 0] {
        bus.b.mcu.write(RCC_APBRSTR1, Size::Word, reset).unwrap();
    }
    bus.wait(Time::from_us(1));
    assert!(!is_high(&bus));
    bus.b.mcu.write(RCC_APBENR1, Size::Word, 0).unwrap();
}

#[test]
fn the_clock_of_an_attached_device_cannot_be_stopped() {
    let mut bus = Bus::attached();
    let fault = bus.b.mcu.write(RCC_APBENR1, Size::Word, 0).unwrap_err().to_string();
    assert!(fault.contains("a USB device that is attached"), "{fault}");
}

/// RM section 34.4.4: "if the system clock is stopped the USB module will not
/// be able to detect signals on the bus".
#[test]
fn signalling_while_the_pll_is_off_is_a_fault() {
    let mut bus = Bus::attached();
    bus.b.mcu.write(RCC_CR, Size::Word, HSION).unwrap();
    let fault = bus.try_wait(Time::from_ms(2)).unwrap_err();
    assert!(fault.contains("without the PLL's clock"), "{fault}");
}

/// RM section 9.3.2: the SOF can be the CTC's reference, for which the reset
/// value of CTC_CTL1 is. By PY32F072 Datasheet V1.3 table 5-15 the HSI may be 5
/// % off, and USB 2.0 section 7.1.11 has 0.25 % for a device.
#[test]
fn the_ctc_trims_the_hsi_by_the_sof_before_the_device_answers() {
    const CTC: u32 = 0x4000_6C00;
    const CTCEN: u32 = 1 << 27;
    for (hsi, trims) in [(Param::Minimum, true), (Param::Maximum, true), (Param::Maximum, false)] {
        let mut bus = Bus::with(hsi);
        bus.b.or(RCC_APBENR1, CTCEN);
        // AUTOTRIM and CNTEN, with TRIMVALUE as it was.
        let control = if trims { 0b11 << 5 } else { 0 };
        bus.b.mcu.write(CTC, Size::Word, 64 << 8 | control).unwrap();
        bus.get(INT_USB);
        bus.wait(Time::from_ms(1));
        bus.run(async |mut host| host.reset().await);
        bus.wait(Time::from_ms(60));
        assert_eq!(bus.b.mcu.sim.findings().len(), 0);
        let status = [0x80, 0, 0, 0, 0, 0, 2, 0];
        let answer =
            bus.try_run(async move |mut host| host.setup(&mut Endpoint::new(0, 0), status).await);
        match answer {
            Ok(result) => assert!(trims && result.is_ok(), "{result:?}"),
            Err(fault) => assert!(!trims && fault.contains("not within 0.25%"), "{fault}"),
        }
    }
}

/// RM section 34.4.3: what a reset of the bus does, and USB_CR's Reset, which
/// "is set to 1 when there is a reset signal on the USB bus".
#[test]
fn a_reset_of_the_bus_resets_the_device_and_enables_its_interrupts() {
    let mut bus = Bus::new();
    let intre = [(reg::INTRE, 0), (reg::INTRE + 2, 0)];
    for (offset, value) in [(ADDR, 5), (POWER, 1), (INDEX, 1)].into_iter().chain(intre) {
        bus.set(offset, value);
    }
    for (offset, value) in [(MAX_IN, 8), (IN_CSR2, pipe::MODE)] {
        bus.set(offset, value);
    }
    bus.load(1, &[1, 2, 3]);
    bus.set(IN_CSR1, super::pipe::IN_PKT_RDY);
    let mut host = bus.host.clone();
    let mut part = bus.b.mcu.sim.component_build("the test's script", None);
    part.spawn(async move |_| host.reset().await);
    bus.wait(Time::from_ms(1));
    assert_eq!(bus.get(POWER), 0b1001, "Reset and Enable Suspend");
    assert!(bus.b.requests(IRQ));
    assert_eq!((bus.get(INT_USB), bus.get(ADDR), bus.get(INDEX)), (0b100, 0, 0));
    bus.wait(Time::from_us(1));
    assert!(!bus.b.requests(IRQ), "a read has cleared it");
    let enables = [0, 1, 2].map(|byte| bus.get(reg::INTRE + byte));
    assert_eq!(enables, [0x0E, 0x3E, 0x3F], "all but suspend's");
    bus.set(reg::INTRE, 1);
    bus.run(async |mut host| host.reset().await);
    assert_eq!(bus.get(reg::INTRE), 0x0F, "which stays as it was");
    bus.set(INDEX, 1);
    assert_eq!([IN_CSR2, IN_CSR1, MAX_IN].map(|offset| bus.get(offset)), [0; 3]);
    bus.wait(Time::from_ms(60));
    assert_eq!(bus.get(POWER), 1);
}

/// RM section 34.5.4: FRAMENUM is the "Last received frame number", and section
/// 34.5.2: SOF is "set to 1 at the start of each frame".
#[test]
fn a_start_of_frame_gives_the_frame_number() {
    let mut bus = Bus::attached();
    bus.wait(Time::from_ms(1));
    let frame = |bus: &mut Bus| bus.b.mcu.read(USB + reg::FRAME, Size::Half).unwrap();
    let before = frame(&mut bus);
    assert!(before > 0);
    assert_eq!(bus.get(INT_USB), 0b1000);
    bus.wait(Time::from_ms(1));
    assert_eq!((frame(&mut bus), bus.get(INT_USB)), (before + 1, 0b1000));
}

/// RM section 34.4.4: suspend after 3 ms without activity, and section 34.5.1:
/// a read of the interrupt register clears Suspend Mode.
#[test]
fn an_idle_bus_suspends_the_device_and_the_host_resumes_it() {
    let mut bus = Bus::attached();
    bus.set(POWER, 1);
    bus.run(async |mut host| host.suspend().await);
    bus.wait(Time::from_us(2_900));
    assert_eq!((bus.get(POWER), bus.get(INT_USB) & 1), (1, 0));
    bus.wait(Time::from_us(200));
    assert_eq!((bus.get(POWER), bus.get(INT_USB), bus.get(POWER)), (0b11, 1, 1));
    bus.wait(Time::from_ms(5));
    bus.run(async |mut host| host.resume().await);
    assert_eq!(bus.get(INT_USB), 0b10);
}

/// The same section: "forcing the device out of suspend mode by setting the
/// Resume bit in the USB control register by the CPU, in which case the CPU
/// should clear the bit after 10 ms (max. 15 ms)", and "no resume interrupts
/// are generated".
#[test]
fn firmware_wakes_the_host_with_resume() {
    let mut bus = Bus::attached();
    bus.set(POWER, 1);
    bus.run(async |mut host| host.suspend().await);
    bus.wait(Time::from_ms(6));
    assert_eq!(bus.get(INT_USB) & 1, 1);
    bus.set(POWER, 0b101);
    bus.wait(Time::from_ms(10));
    assert_eq!(bus.get(POWER), 0b101);
    bus.set(POWER, 1);
    // The host has taken over, and goes on with its frames.
    bus.run(async |mut host| host.resumed().await);
    bus.wait(Time::from_ms(2));
    assert_eq!((bus.get(POWER), bus.get(INT_USB)), (1, 0b1000));
}

/// The same section: "if the system clock is stopped the USB module will not be
/// able to detect signals on the bus and the user will have to restart the
/// system clock." One of Puya's examples stops both, and starts them again as
/// the host resumes the bus.
#[test]
fn a_suspended_device_can_do_without_its_clock() {
    let mut bus = Bus::attached();
    bus.set(POWER, 1);
    bus.run(async |mut host| host.suspend().await);
    bus.wait(Time::from_ms(4));
    assert_eq!(bus.get(INT_USB) & 1, 1);
    bus.b.mcu.write(RCC_APBENR1, Size::Word, 0).unwrap();
    bus.b.mcu.write(RCC_CR, Size::Word, HSION).unwrap();
    let mut host = bus.host.clone();
    let mut part = bus.b.mcu.sim.component_build("the test's script", None);
    part.spawn(async move |_| host.resume().await);
    bus.wait(Time::from_ms(5));
    bus.b.mcu.write(RCC_APBENR1, Size::Word, USBEN).unwrap();
    bus.b.mcu.write(RCC_CR, Size::Word, HSION | PLLON).unwrap();
    bus.wait(Time::from_ms(1));
    assert_eq!(bus.get(INT_USB), 0b10);
    // Frames go on, and it cannot do without its clock now.
    bus.wait(Time::from_ms(20));
    assert_eq!(bus.get(INT_USB), 0b1000);
    assert!(bus.b.mcu.write(RCC_APBENR1, Size::Word, 0).is_err());
}

/// The same section: "and the enable suspend bit in the USB_CR register has
/// been set to 1".
#[test]
fn without_enable_suspend_an_idle_bus_does_nothing() {
    let mut bus = Bus::attached();
    bus.run(async |mut host| host.suspend().await);
    bus.get(INT_USB);
    bus.wait(Time::from_ms(6));
    bus.run(async |mut host| host.resume().await);
    assert_eq!((bus.get(INT_USB), bus.get(POWER)), (0, 0));
}

/// A device ignores tokens to another address (USB 2.0 section 8.3.2.1).
#[test]
fn a_token_to_another_address_gets_no_answer() {
    let mut bus = Bus::attached();
    let result = bus
        .run(async |mut host| host.setup(&mut Endpoint::new(3, 0), [0, 9, 1, 0, 0, 0, 0, 0]).await);
    assert_eq!((result, bus.get(INT_IN)), (Err(Failure::Timeout), 0));
}

#[test]
fn what_the_device_does_not_do_is_refused() {
    let mut bus = Bus::attached();
    let refused = |fault: String, why: &str| assert!(fault.contains(why), "{fault}");
    refused(bus.refused(POWER, 0b100), "Resume of USB_CR");
    refused(bus.refused(INDEX, 6), "INDEX");
    refused(bus.refused(IN_CSR1, 1), "INDEX at endpoint 0");
    refused(bus.refused(reg::FIFO + 1, 1), "other than the first");
    refused(bus.unreadable(COUNT0), "OutPktRdy clear");
    refused(bus.unreadable(reg::OUTCOUNT), "INDEX at endpoint 0");
    // Puya's driver reads it so before it sends on endpoint 0.
    assert_eq!(bus.get(IN_CSR1), 0);
    bus.set(INDEX, 1);
    refused(bus.unreadable(CSR0), "INDEX at another endpoint");
    refused(bus.refused(OUT_CSR2, 1 << 4), "DMAMode");
    refused(bus.refused(MAX_OUT, 9), "longer than the FIFO");
    refused(bus.unreadable(reg::FIFO + 4 * 6), "no register");
}
