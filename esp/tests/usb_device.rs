//! The USB Serial/JTAG controller, with a USB host on D+ and D-. TRM 1.4
//! chapter 30.

use std::future::Future;

use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::{Fault, FindingKind};
use microsim_devices::usb::cdc::{AcmPort, LineCoding, Parity, StopBits};
use microsim_devices::usb::{ControlError, Host, Stage};
use microsim_esp::esp32c3::Standalone;
use microsim_proto::usb::Pins;
use microsim_proto::usb::packet::{DataPid, Packet, Symbol, TokenPid, encode};
use microsim_proto::usb::transaction::{self, Endpoint, Failure};

use crate::chip::{
    Bus, DRAM, assert_refuses, chip, config, idle, idle_of, iram, level, pll_set, wait,
};

const USB: u32 = 0x6004_3000;
const EP1: u32 = USB;
const EP1_CONF: u32 = USB + 0x04;
const INT_RAW: u32 = USB + 0x08;
const INT_ST: u32 = USB + 0x0C;
const INT_ENA: u32 = USB + 0x10;
const INT_CLR: u32 = USB + 0x14;
const CONF0: u32 = USB + 0x18;
const TEST: u32 = USB + 0x1C;
const JFIFO_ST: u32 = USB + 0x20;
const FRAM_NUM: u32 = USB + 0x24;
const MISC_CONF: u32 = USB + 0x44;
const MEM_CONF: u32 = USB + 0x48;
const DATE: u32 = USB + 0x80;

const WR_DONE: u32 = 1;
const DATA_FREE: u32 = 1 << 1;
const DATA_AVAIL: u32 = 1 << 2;

const SOF: u32 = 1 << 1;
const SERIAL_OUT_RECV_PKT: u32 = 1 << 2;
const SERIAL_IN_EMPTY: u32 = 1 << 3;
const PID_ERR: u32 = 1 << 4;
const CRC5_ERR: u32 = 1 << 5;
const CRC16_ERR: u32 = 1 << 6;
const STUFF_ERR: u32 = 1 << 7;
const IN_TOKEN_REC_IN_EP1: u32 = 1 << 8;
const USB_BUS_RESET: u32 = 1 << 9;
const OUT_EP1_ZERO_PAYLOAD: u32 = 1 << 10;

const CONF0_RESET: u32 = 0x4200;
const USB_PAD_ENABLE: u32 = 1 << 14;
const PAD_PULL_OVERRIDE: u32 = 1 << 8;
const DP_PULLUP: u32 = 1 << 9;

const RTC_CNTL: u32 = 0x6000_8000;
const RESET_STATE: u32 = RTC_CNTL + 0x38;
const OPTIONS0: u32 = RTC_CNTL;
const SYSTEM: u32 = 0x600C_0000;
const PERIP_CLK_EN0: u32 = SYSTEM + 0x10;
const PERIP_RST_EN0: u32 = SYSTEM + 0x18;
const ENABLES: u32 = 0xF9C1_E06F;
const GPIO_ENABLE_W1TS: u32 = 0x6000_4024;

/// A chip whose firmware leaves the USB alone, and a host.
pub struct Bench {
    pub mcu: Standalone,
    pub host: Host,
}

/// Plug a cable into the chip: a host on D+ and D-, which has done nothing yet.
fn pins(mcu: &mut Standalone) -> Pins {
    let [dp, dm] = ["GPIO19", "GPIO18"].map(|pad| mcu.pad(pad).unwrap());
    let mut j1 = mcu.sim.component_build("J1", None).on(mcu.rails);
    // The model's levels take no side between two pulls, so the host has only
    // the pull-down of D-.
    let pull_down = j1.driver_add(dm, Electrical::PLACEHOLDER);
    j1.drive(pull_down, Drive::PullDown);
    Pins { dp, dm }
}

pub fn plug(mcu: Standalone) -> Bench {
    let mut mcu = mcu;
    let pins = pins(&mut mcu);
    let mut part = mcu.sim.component_build("PC", None).on(mcu.rails);
    let host = Host::new(&mut part, pins, "a USB host");
    Bench { mcu, host }
}

impl Bench {
    /// A chip with its PLL on.
    fn new() -> Bench {
        let mut mcu = idle();
        pll_set(&mut mcu, 480);
        plug(mcu)
    }

    /// The same after a reset by the host, and with the device configured.
    fn configured() -> Bench {
        let mut bench = Bench::new();
        bench.run(async |mut host| {
            host.reset().await;
            host.configuration_set(&mut Endpoint::new(0, 0), 1).await.unwrap();
        });
        bench.mcu.set(INT_CLR, u32::MAX);
        bench
    }

    fn try_run<T: Send + 'static, F>(
        &mut self,
        script: impl FnOnce(Host) -> F + Send + 'static,
    ) -> Result<T, Fault>
    where
        F: Future<Output = T> + Send + 'static,
    {
        let host = self.host.clone();
        let mut part = self.mcu.sim.component_build("the test's script", None);
        let task = part.spawn(move |_| script(host));
        for _ in 0..50_000 {
            let end = self.mcu.sim.now() + Time::from_us(10);
            self.mcu.advance_to(end)?;
            if let Some(result) = self.mcu.sim.result_take(&task) {
                return Ok(result);
            }
        }
        panic!("the host is not done after 0.5 s");
    }

    /// Have the host do `script`, to its end.
    pub fn run<T, F>(&mut self, script: impl FnOnce(Host) -> F + Send + 'static) -> T
    where
        T: Send + 'static,
        F: Future<Output = T> + Send + 'static,
    {
        self.try_run(script).unwrap()
    }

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

    /// A request without data.
    fn request(&mut self, request: [u8; 8]) -> Result<(), ControlError> {
        self.run(async move |mut host| {
            host.control_write(&mut Endpoint::new(0, 0), request, &[]).await.map(|_| ())
        })
    }

    fn read(&mut self, request: [u8; 8]) -> Result<Vec<u8>, ControlError> {
        self.run(async move |mut host| host.control_read(&mut Endpoint::new(0, 0), request).await)
    }

    /// SET_CONTROL_LINE_STATE.
    fn lines(&mut self, rts: bool, dtr: bool) -> Result<(), ControlError> {
        let lines = u8::from(rts) << 1 | u8::from(dtr);
        self.request([0x21, 0x22, lines, 0, 0, 0, 0, 0])
    }

    /// The findings about the bus.
    #[track_caller]
    fn assert_clean(&self) {
        let findings = self.mcu.sim.findings();
        let findings: Vec<_> =
            findings.iter().filter(|finding| finding.kind == FindingKind::Protocol).collect();
        assert!(findings.is_empty(), "{findings:?}");
    }
}

/// Write `bytes` into the buffer for the host.
fn write(mcu: &mut Standalone, bytes: &[u8]) {
    for &byte in bytes {
        mcu.set(EP1, byte.into());
    }
}

/// Section 30.5, the registers 30.1 to 30.20.
#[test]
fn the_registers_have_their_reset_values() {
    let mut mcu = idle();
    for (register, value) in [
        (EP1_CONF, 2),
        (INT_RAW, 8),
        (INT_ST, 0),
        (INT_ENA, 0),
        (CONF0, CONF0_RESET),
        (TEST, 0),
        (JFIFO_ST, 0x44),
        (FRAM_NUM, 0),
        (MISC_CONF, 0),
        (MEM_CONF, 2),
        (DATE, 0x0200_7300),
    ] {
        assert_eq!(mcu.get(register), value, "{register:#x}");
    }
}

/// Registers 30.2, 30.4, 30.5 and 30.7.
#[test]
fn the_registers_keep_the_bits_that_they_have() {
    let mut mcu = idle();
    for (register, value, kept) in [
        (MISC_CONF, u32::MAX, 1),
        (MEM_CONF, !1, 2),
        (JFIFO_ST, u32::MAX, 0x344),
        (INT_ENA, u32::MAX, 0xFFF),
        (CONF0, CONF0_RESET | 1 << 13 | 0x8000, CONF0_RESET | 1 << 13),
    ] {
        mcu.set(register, value);
        assert_eq!(mcu.get(register), kept, "{register:#x}");
    }
}

/// Section 30.2: "fixed function device, hardwired for CDC-ACM [...] and JTAG
/// adapter functionality", with "2 OUT Endpoints, 3 IN Endpoints in addition to
/// Control Endpoint 0". The rest is from `lsusb -v` of a chip, as the model
/// says.
#[test]
fn a_host_enumerates_a_serial_port_and_a_jtag_adapter() {
    let mut bench = Bench::new();
    let found = bench.run(async |mut host| host.enumerate(5).await.unwrap());
    let device = &found.device;
    assert_eq!((device.vendor, device.product, device.release), (0x303A, 0x1001, 0x0101));
    assert_eq!((device.class, device.subclass, device.protocol), (0xEF, 2, 1));
    let strings: Vec<&str> = found.strings.values().map(|text| &text[..]).collect();
    assert_eq!(strings, ["Espressif", "USB JTAG/serial debug unit", "02:00:00:00:00:01"]);
    let [configuration] = &found.configurations[..] else { panic!("one configuration") };
    assert_eq!((configuration.attributes, configuration.max_power), (0xC0, 250));
    let endpoints = configuration.interfaces.iter().map(|interface| {
        let endpoints = interface.endpoints.iter();
        let endpoints = endpoints.map(|endpoint| (endpoint.address, endpoint.max_packet));
        (interface.class, endpoints.collect::<Vec<_>>())
    });
    let expected = [
        (0x02, vec![(0x82, 64)]),
        (0x0A, vec![(0x01, 64), (0x81, 64)]),
        (0xFF, vec![(0x02, 64), (0x83, 64)]),
    ];
    assert_eq!(endpoints.collect::<Vec<_>>(), expected);
    bench.assert_clean();
}

/// The dump of the serial number has the MAC address of the chip.
#[test]
fn the_serial_number_is_the_mac_address_of_the_efuses() {
    let config = config().efuse("RD_MAC_SPI_SYS_0", 0x1803_FD4C).unwrap();
    let mut mcu = idle_of(config.efuse("RD_MAC_SPI_SYS_1", 0x3485).unwrap());
    pll_set(&mut mcu, 480);
    let mut bench = plug(mcu);
    let found = bench.run(async |mut host| host.enumerate(5).await.unwrap());
    assert_eq!(found.strings[&3], "34:85:18:03:FD:4C");
}

/// Table 30.3-5.
#[test]
fn the_jtag_capabilities_are_those_of_table_30_3_5() {
    let mut bench = Bench::configured();
    let capabilities = bench.read([0x80, 6, 0, 0x20, 0, 0, 0, 1]).unwrap();
    // 8000 increments of 10 kHz, and divisors from 1 to 255.
    assert_eq!(capabilities, [1, 10, 1, 8, 0x40, 0x1F, 1, 0, 255, 0]);
}

/// Table 30.3-1: GET_LINE_CODING "always returns 9600 baud, no parity, 8
/// databits, 1 stopbit", and SET_LINE_CODING is "accepted but ignored", as is
/// SEND_BREAK.
#[test]
fn the_line_coding_is_always_9600_8n1() {
    let mut bench = Bench::new();
    let host = bench.host.clone();
    let mut part = bench.mcu.sim.component_build("the port", None);
    let mut port = AcmPort::new(&mut part, &host);
    let coding = bench.run(async move |mut host| {
        let found = host.enumerate(5).await.unwrap();
        port.open(&found, LineCoding::new(115_200)).await.unwrap();
        port.line_coding().await.unwrap()
    });
    let expected =
        LineCoding { rate: 9600, stop_bits: StopBits::One, parity: Parity::None, data_bits: 8 };
    assert_eq!(coding, expected);
    bench.assert_clean();
}

#[test]
fn a_break_is_accepted() {
    let mut bench = Bench::configured();
    assert_eq!(bench.request([0x21, 0x23, 0xFF, 0xFF, 0, 0, 0, 0]), Ok(()));
}

/// USB 2.0 section 9.2.7: a request that the device does not support is
/// answered with STALL. Section 9.6.2: a device without high speed has no
/// device qualifier.
#[test]
fn a_request_that_the_device_does_not_have_stalls() {
    let mut bench = Bench::configured();
    let stalled = Err(ControlError::Stall(Stage::Data));
    assert_eq!(bench.read([0x80, 6, 0, 6, 0, 0, 10, 0]), stalled);
    // SET_CONFIGURATION with a configuration that there is not.
    let stalled = Err(ControlError::Stall(Stage::Status));
    assert_eq!(bench.request([0, 9, 2, 0, 0, 0, 0, 0]), stalled);
}

/// USB 2.0 sections 9.4.2, 9.4.4 and 9.4.5.
#[test]
fn the_host_reads_the_state_of_the_device() {
    let mut bench = Bench::configured();
    assert_eq!(bench.read([0x80, 8, 0, 0, 0, 0, 1, 0]).unwrap(), [1]);
    // Self-powered, as the dump of a chip has it.
    assert_eq!(bench.read([0x80, 0, 0, 0, 0, 0, 2, 0]).unwrap(), [1, 0]);
    assert_eq!(bench.read([0x81, 0, 0, 0, 2, 0, 2, 0]).unwrap(), [0, 0]);
    assert_eq!(bench.read([0x81, 10, 0, 0, 1, 0, 1, 0]).unwrap(), [0]);
}

/// USB 2.0 sections 5.8.5 and 9.4.5: a halted endpoint answers STALL, and has
/// DATA0 once it is cleared.
#[test]
fn a_halted_endpoint_stalls_until_it_is_cleared() {
    let mut bench = Bench::configured();
    let mut data = Endpoint::new(0, 1);
    bench.out(&mut data, b"a").unwrap();
    assert_eq!(bench.mcu.get(EP1), u32::from(b'a'));
    bench.request([2, 3, 0, 0, 1, 0, 0, 0]).unwrap();
    assert_eq!(bench.read([0x82, 0, 0, 0, 1, 0, 2, 0]).unwrap(), [1, 0]);
    assert_eq!(bench.out(&mut data, b"b"), Err(Failure::Stall));
    bench.request([2, 1, 0, 0, 1, 0, 0, 0]).unwrap();
    assert_eq!(bench.read([0x82, 0, 0, 0, 1, 0, 2, 0]).unwrap(), [0, 0]);
    assert_eq!(bench.out(&mut Endpoint::new(0, 1), b"c"), Ok(()));
    assert_eq!(bench.mcu.get(EP1), u32::from(b'c'));
}

/// Section 30.3.2: SERIAL_OUT_EP_DATA_AVAIL "will remain set to one as long as
/// there still is unread host data in the buffer", SERIAL_OUT_RECV_PKT_INT
/// tells of it, and "after all data is read, the USB debug device is
/// automatically readied to receive a new data packet".
#[test]
fn firmware_reads_what_the_host_sends_byte_by_byte() {
    let mut bench = Bench::configured();
    let mut data = Endpoint::new(0, 1);
    assert_eq!(bench.mcu.get(EP1_CONF) & DATA_AVAIL, 0);
    bench.out(&mut data, b"hi").unwrap();
    assert_ne!(bench.mcu.get(INT_RAW) & SERIAL_OUT_RECV_PKT, 0);
    assert_ne!(bench.mcu.get(EP1_CONF) & DATA_AVAIL, 0);
    assert_eq!(bench.mcu.get(EP1), u32::from(b'h'));
    assert_ne!(bench.mcu.get(EP1_CONF) & DATA_AVAIL, 0);
    assert_eq!(bench.out(&mut data, b"no"), Err(Failure::Nak));
    assert_eq!(bench.mcu.get(EP1), u32::from(b'i'));
    assert_eq!(bench.mcu.get(EP1_CONF) & DATA_AVAIL, 0);
    assert_eq!(bench.out(&mut data, &[7; 64]), Ok(()));
    let bytes: Vec<u32> = (0..64).map(|_| bench.mcu.get(EP1)).collect();
    assert_eq!(bytes, [7; 64]);
    assert_refuses(bench.mcu.try_get(EP1), "buffer while it is empty");
}

/// Section 30.3.2: a flush "causes the entire buffer to be readied for
/// reception by the USB host at once", and the buffer is not available "until
/// it has been fully read by the host", when SERIAL_IN_EMPTY_INT comes.
#[test]
fn the_host_gets_what_firmware_flushes() {
    let mut bench = Bench::configured();
    let mut data = Endpoint::new(0, 1);
    write(&mut bench.mcu, b"hello");
    assert_eq!(bench.r#in(&mut data), Err(Failure::Nak));
    assert_ne!(bench.mcu.get(EP1_CONF) & DATA_FREE, 0);
    bench.mcu.set(EP1_CONF, WR_DONE);
    assert_eq!(bench.mcu.get(EP1_CONF) & (DATA_FREE | WR_DONE), 0);
    assert_eq!(bench.mcu.get(INT_RAW) & SERIAL_IN_EMPTY, 0);
    assert_eq!(bench.r#in(&mut data).unwrap(), b"hello");
    assert_ne!(bench.mcu.get(EP1_CONF) & DATA_FREE, 0);
    assert_ne!(bench.mcu.get(INT_RAW) & SERIAL_IN_EMPTY, 0);
    assert_eq!(bench.r#in(&mut data), Err(Failure::Nak));
    bench.assert_clean();
}

/// Section 30.3.2: "after the 64th byte is written to the buffer, the USB
/// hardware will automatically flush the buffer to the host."
#[test]
fn the_64th_byte_flushes_the_buffer() {
    let mut bench = Bench::configured();
    let bytes: Vec<u8> = (0..64).collect();
    write(&mut bench.mcu, &bytes[..63]);
    assert_ne!(bench.mcu.get(EP1_CONF) & DATA_FREE, 0);
    write(&mut bench.mcu, &bytes[63..]);
    assert_eq!(bench.mcu.get(EP1_CONF) & DATA_FREE, 0);
    assert_refuses(bench.mcu.try_set(EP1, 0), "buffer while it is the host's");
    assert_eq!(bench.r#in(&mut Endpoint::new(0, 1)).unwrap(), bytes);
}

/// ESP-IDF's driver: "We need to flush again in order to send a 0-byte packet
/// that ends the transaction."
#[test]
fn a_flush_of_the_empty_buffer_sends_a_packet_without_data() {
    let mut bench = Bench::configured();
    bench.mcu.set(EP1_CONF, WR_DONE);
    assert_eq!(bench.r#in(&mut Endpoint::new(0, 1)).unwrap(), []);
}

/// Section 30.4: with no host, "the packets that are flushed to the host will
/// never be picked up and the transmit buffer will never be empty."
#[test]
fn without_a_host_the_buffer_stays_full() {
    let mut mcu = idle();
    mcu.set(EP1, 1);
    mcu.set(EP1_CONF, WR_DONE);
    wait(&mut mcu, Time::from_ms(10));
    assert_eq!(mcu.get(EP1_CONF), 0);
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// Section 30.3.1: a "dummy interrupt endpoint (which will never send any
/// events [...])". Without JTAG commands its IN endpoint has nothing either.
#[test]
fn the_notifications_and_jtag_have_nothing_to_send() {
    let mut bench = Bench::configured();
    for endpoint in [2, 3] {
        assert_eq!(bench.r#in(&mut Endpoint::new(0, endpoint)), Err(Failure::Nak));
    }
}

/// USB 2.0 section 9.1.1.5: "before a USB device's function may be used, the
/// device must be configured."
#[test]
fn the_endpoints_do_not_answer_before_the_device_is_configured() {
    let mut bench = Bench::new();
    bench.run(async |mut host| host.reset().await);
    assert_eq!(bench.r#in(&mut Endpoint::new(0, 1)), Err(Failure::Timeout));
}

/// Registers 30.8 and 30.16.
#[test]
fn a_frame_and_an_in_token_have_an_interrupt_each() {
    let mut bench = Bench::configured();
    let before = bench.mcu.get(FRAM_NUM);
    bench.mcu.set(INT_RAW, u32::MAX);
    wait(&mut bench.mcu, Time::from_ms(3));
    assert_eq!((bench.mcu.get(FRAM_NUM), bench.mcu.get(INT_RAW)), (before + 3, SOF));
    bench.r#in(&mut Endpoint::new(0, 1)).unwrap_err();
    assert_ne!(bench.mcu.get(INT_RAW) & IN_TOKEN_REC_IN_EP1, 0);
}

/// Register 30.16.
#[test]
fn a_reset_of_the_bus_and_a_packet_without_data_have_an_interrupt_each() {
    let mut bench = Bench::new();
    bench.run(async |mut host| host.reset().await);
    assert_eq!(bench.mcu.get(INT_RAW), USB_BUS_RESET | SERIAL_IN_EMPTY);
    let mut bench = Bench::configured();
    bench.out(&mut Endpoint::new(0, 1), &[]).unwrap();
    assert_ne!(bench.mcu.get(INT_RAW) & OUT_EP1_ZERO_PAYLOAD, 0);
    assert_eq!(bench.mcu.get(EP1_CONF) & DATA_AVAIL, 0);
}

/// Register 30.16: an interrupt for an error of each kind.
#[test]
fn a_broken_packet_has_the_interrupt_of_its_error() {
    let token = Packet::Token { pid: TokenPid::Out, address: 0, endpoint: 0 }.to_bytes();
    let data = Packet::Data { pid: DataPid::Data0, data: vec![1, 2] }.to_bytes();
    let broken = |bytes: &[u8], byte: usize| {
        let mut bytes = bytes.to_vec();
        bytes[byte] ^= 1;
        encode(&bytes)
    };
    // Seven ones in a row, from the one at the end of SYNC on.
    let ones = [encode(&[]), vec![Symbol::K; 6]].concat();
    for (packets, interrupt) in [
        (vec![broken(&token, 0)], PID_ERR),
        (vec![broken(&token, 1)], CRC5_ERR),
        (vec![encode(&token), broken(&data, 1)], CRC16_ERR),
        (vec![ones], STUFF_ERR),
    ] {
        let mut mcu = idle();
        pll_set(&mut mcu, 480);
        let pins = pins(&mut mcu);
        mcu.sim.allow(FindingKind::Protocol);
        let mut pc = mcu.sim.component_build("PC", None).on(mcu.rails);
        let mut host = transaction::Host::new(&mut pc, pins, "a USB host");
        pc.spawn(async move |cx| {
            host.reset().await;
            cx.delay(Time::from_ms(1)).await;
            for symbols in packets {
                host.transceiver().symbols_send(&symbols).await;
                // Three bit times.
                cx.delay(Time::from_ns(250)).await;
            }
        });
        wait(&mut mcu, Time::from_ms(70));
        let errors = PID_ERR | CRC5_ERR | CRC16_ERR | STUFF_ERR;
        assert_eq!(mcu.get(INT_RAW) & errors, interrupt, "{:?}", mcu.sim.findings());
    }
}

/// Registers 30.17 to 30.19, and table 8.3-1: the source 26.
#[test]
fn an_interrupt_that_is_enabled_requests_one_of_the_cpu() {
    // INTERRUPT_CORE0_USB_INTR_MAP to 5, a level of priority 1, and WFI.
    let mut mcu = chip(iram!(
        "
        la t0, handler
        ori t0, t0, 1
        csrw mtvec, t0
        lui a0, 0x600C2
        li a1, 5
        sw a1, 0x68(a0)
        li a1, 1 << 5
        sw a1, 0x104(a0)
        li a1, 1
        sw a1, 0x128(a0)
        lui a2, 0x60043
        li a1, 8
        sw a1, 0x10(a2)
        csrsi mstatus, 8
        1: j 1b
        .balign 256
        handler:
        .rept 32
        j taken
        .balign 4
        .endr
        taken:
        lw a3, 0x0C(a2)
        sw a1, 0x14(a2)
        lw a4, 0x0C(a2)
        2: j 2b
        "
    ));
    wait(&mut mcu, Time::from_us(20));
    assert_eq!((mcu.cpu.x(13), mcu.cpu.x(14)), (SERIAL_IN_EMPTY, 0));
    assert_eq!(mcu.get(INT_ST), 0);
}

/// Table 30.3-2: RTS without DTR resets the chip. Table 6.1-1: that is a core
/// reset with the code 0x15. Section 30.3.4: the controller itself is not
/// affected.
#[test]
fn rts_without_dtr_resets_the_chip_and_not_the_usb() {
    let mut bench = Bench::configured();
    bench.mcu.set(DRAM + 0x1000, 0x1234_5678);
    bench.lines(false, false).unwrap();
    bench.lines(true, true).unwrap();
    assert_eq!(bench.mcu.get(RESET_STATE) & 0x3F, 1);
    bench.mcu.set(PERIP_RST_EN0, 1 << 2);
    bench.lines(true, false).unwrap();
    wait(&mut bench.mcu, Time::from_us(10));
    assert_eq!(bench.mcu.get(RESET_STATE) & 0x3F, 0x15);
    assert_eq!(bench.mcu.get(PERIP_RST_EN0), 0);
    assert_eq!(bench.mcu.get(DRAM + 0x1000), 0x1234_5678);
    // The host goes on as before, and the same lines do not reset again.
    bench.mcu.set(PERIP_RST_EN0, 1 << 2);
    bench.lines(true, false).unwrap();
    assert_eq!(bench.mcu.get(PERIP_RST_EN0), 1 << 2);
    assert_eq!(bench.read([0x80, 8, 0, 0, 0, 0, 1, 0]).unwrap(), [1]);
    bench.out(&mut Endpoint::new(0, 1), b"x").unwrap();
    assert_eq!(bench.mcu.get(EP1), u32::from(b'x'));
    bench.assert_clean();
}

/// Table 30.3-2: DTR without RTS sets the "download mode flag", with which the
/// chip "will reboot into download mode", and neither clears it.
#[test]
fn a_reset_into_the_download_mode_has_no_model() {
    let mut bench = Bench::configured();
    bench.lines(false, true).unwrap();
    bench.lines(true, true).unwrap();
    let result = bench.try_run(async |mut host| {
        let request = [0x21, 0x22, 2, 0, 0, 0, 0, 0];
        host.control_write(&mut Endpoint::new(0, 0), request, &[]).await.ok();
    });
    assert_refuses(result, "a reset into the download mode");
    let mut bench = Bench::configured();
    for (rts, dtr) in [(false, true), (false, false), (true, false)] {
        bench.lines(rts, dtr).unwrap();
    }
    wait(&mut bench.mcu, Time::from_us(10));
    assert_eq!(bench.mcu.get(RESET_STATE) & 0x3F, 0x15);
}

/// A reset of the chip has the device start anew: it has no address until the
/// host resets the bus.
#[test]
fn a_reset_of_the_chip_disconnects_the_device() {
    let mut bench = Bench::configured();
    bench.mcu.reset(Reset::External).unwrap();
    pll_set(&mut bench.mcu, 480);
    assert_eq!(bench.r#in(&mut Endpoint::new(0, 1)), Err(Failure::Timeout));
    bench.run(async |mut host| host.enumerate(3).await.unwrap());
}

/// Register 16.5: SYSTEM_USB_DEVICE_RST resets the controller.
#[test]
fn its_bit_in_perip_rst_en0_resets_the_controller() {
    let mut bench = Bench::configured();
    bench.mcu.set(INT_ENA, 1);
    bench.mcu.set(PERIP_RST_EN0, 1 << 23);
    bench.mcu.set(PERIP_RST_EN0, 0);
    assert_eq!((bench.mcu.get(INT_ENA), bench.mcu.get(INT_RAW)), (0, 8));
    assert_eq!(bench.r#in(&mut Endpoint::new(0, 1)), Err(Failure::Timeout));
    bench.run(async |mut host| host.enumerate(3).await.unwrap());
}

/// Section 30.4: "the USB device is dependent on both the PLL for the 48 MHz
/// USB PHY clock, as well as APB_CLK."
#[test]
fn a_transaction_without_the_clocks_is_a_fault() {
    // BB_I2C_FORCE_PD, BBPLL_I2C_FORCE_PD and BBPLL_FORCE_PD.
    let pll_off = 1 << 6 | 1 << 8 | 1 << 10;
    for (register, value, what) in [
        (OPTIONS0, pll_off, "while the PLL does not run"),
        (PERIP_CLK_EN0, ENABLES & !(1 << 23), "while its clock is off"),
    ] {
        let mut bench = Bench::configured();
        bench.mcu.set(register, value);
        let result = bench.try_run(async |mut host| host.r#in(&mut Endpoint::new(0, 1)).await.ok());
        assert_refuses(result, what);
    }
}

/// Table 5.12-1 and register 30.2: D+ has its pull-up after a reset, which
/// PAD_PULL_OVERRIDE gives to DP_PULLUP.
#[test]
fn conf0_has_the_pull_up_of_d_plus() {
    let mut mcu = idle();
    let pull = |mcu: &Standalone| level(mcu, "GPIO19");
    assert_eq!(pull(&mcu), Level::High);
    mcu.set(CONF0, USB_PAD_ENABLE | PAD_PULL_OVERRIDE);
    assert_eq!(pull(&mcu), Level::Floating);
    mcu.set(CONF0, USB_PAD_ENABLE | PAD_PULL_OVERRIDE | DP_PULLUP);
    assert_eq!(pull(&mcu), Level::High);
}

/// Datasheet v2.5 section 2.3: "when the USB function is disabled, USB pins are
/// used as regular GPIOs".
#[test]
fn without_usb_pad_enable_the_pins_are_gpios() {
    let mut mcu = idle();
    assert_refuses(mcu.try_set(GPIO_ENABLE_W1TS, 1 << 18), "which the USB has,");
    let mut mcu = idle();
    mcu.set(CONF0, 0);
    mcu.set(GPIO_ENABLE_W1TS, 1 << 18);
    assert_eq!(level(&mcu, "GPIO18"), Level::Low);
    assert_refuses(mcu.try_set(CONF0, CONF0_RESET), "which the USB has,");
}

/// A device that gives up its pins does not answer.
#[test]
fn without_usb_pad_enable_the_device_does_not_answer() {
    let mut bench = Bench::configured();
    bench.mcu.set(CONF0, DP_PULLUP);
    assert_eq!(bench.r#in(&mut Endpoint::new(0, 1)), Err(Failure::Timeout));
    bench.mcu.set(CONF0, CONF0_RESET);
    assert_eq!(bench.r#in(&mut Endpoint::new(0, 1)), Err(Failure::Nak));
}

#[test]
fn what_has_no_model_is_a_fault() {
    let cases = [
        (CONF0, CONF0_RESET | 1, "an external USB PHY"),
        (CONF0, CONF0_RESET | 3 << 1, "the exchange of D+ and D-"),
        (CONF0, CONF0_RESET | 1 << 7, "other input thresholds"),
        (CONF0, CONF0_RESET | PAD_PULL_OVERRIDE | 1 << 11, "a pull of D-"),
        (TEST, 1, "the test of the USB's pads"),
        (MEM_CONF, 1, "the USB's memory without its power"),
        (INT_ST, 0, "a write to a read-only register"),
    ];
    for (register, value, what) in cases {
        assert_refuses(idle().try_set(register, value), what);
    }
    assert_refuses(idle().try_get(USB + 0x3C), "OUT_EP1_ST is not modelled");
    assert_refuses(idle().try_get(INT_CLR), "a read of a write-only register");
}

/// Section 30.3.3: the JTAG interface has commands and requests.
#[test]
fn jtag_over_usb_is_a_fault() {
    let mut bench = Bench::configured();
    let result = bench.try_run(async |mut host| {
        host.out(&mut Endpoint::new(0, 2), &[0xAA]).await.ok();
        host.r#in(&mut Endpoint::new(0, 3)).await.ok();
    });
    assert_refuses(result, "a JTAG command to the USB Serial/JTAG");
    let mut bench = Bench::configured();
    let result = bench.try_run(async |mut host| {
        let request = [0x40, 0, 2, 0, 2, 0, 0, 0];
        host.control_write(&mut Endpoint::new(0, 0), request, &[]).await.ok();
    });
    assert_refuses(result, "a request to the JTAG");
}

/// A program that echoes as ESP-IDF's driver reads and writes: byte by byte by
/// the flags of EP1_CONF, and a flush once there is no more to read.
#[test]
fn a_program_echoes_on_the_serial_port() {
    let mut mcu = chip(iram!(
        "
        lui a0, 0x60043
        1: lw a1, 4(a0)
        andi a1, a1, 4
        beqz a1, 1b
        2: lw a1, 4(a0)
        andi a1, a1, 2
        beqz a1, 2b
        3: lw a2, 0(a0)
        sw a2, 0(a0)
        lw a1, 4(a0)
        andi a1, a1, 4
        bnez a1, 3b
        li a1, 1
        sw a1, 4(a0)
        j 1b
        "
    ));
    pll_set(&mut mcu, 480);
    let mut bench = plug(mcu);
    let host = bench.host.clone();
    let mut part = bench.mcu.sim.component_build("the port", None);
    let mut port = AcmPort::new(&mut part, &host);
    let text = "hello, usb! ".repeat(12).into_bytes();
    let sent = text.clone();
    let echo = bench.run(async move |mut host| {
        let found = host.enumerate(5).await.unwrap();
        port.open(&found, LineCoding::new(115_200)).await.unwrap();
        port.send(&sent).await;
        let echo = port.bytes_receive(sent.len()).await;
        port.close().await.unwrap();
        echo
    });
    assert_eq!(echo, text);
    assert!(bench.mcu.sim.findings().is_empty(), "{:?}", bench.mcu.sim.findings());
}
