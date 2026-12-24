//! The DMA requests of endpoints 1 to 5: RM sections 11.1.3, 34.4.8, 34.4.9,
//! 34.5.6 and 34.5.7.

use super::super::pipe::*;
use super::*;
use crate::testing::RCC_AHBENR;

const RCC_APBENR2: u32 = 0x4002_1040;
const SYSCFG: u32 = 0x4001_0000;
const DMA: u32 = 0x4002_0000;
const RAM: u32 = 0x2000_0800;

/// Have the DMA's channel 1 move `count` bytes for the USB device's requests:
/// from the RAM to endpoint `n`'s FIFO if `is_in`, or else the other way. RM
/// section 11.1.3: the request is 49.
fn serve(bus: &mut Bus, n: u32, is_in: bool, count: u32) {
    bus.b.or(RCC_AHBENR, 1).or(RCC_APBENR2, 1);
    let mut write = |address, value| bus.b.mcu.write(address, Size::Word, value).unwrap();
    write(SYSCFG + 0x08, 0x3F3F_3F31);
    write(DMA + 0x0C, count);
    write(DMA + 0x10, USB + reg::FIFO + 4 * n);
    write(DMA + 0x14, RAM);
    // Bytes, MINC, DIR and EN.
    write(DMA + 0x08, 1 << 7 | u32::from(is_in) << 4 | 1);
}

/// How many items channel 1 has left.
fn left(bus: &mut Bus) -> u32 {
    bus.b.mcu.read(DMA + 0x0C, Size::Word).unwrap()
}

fn fill(bus: &mut Bus, data: &[u8]) {
    for (address, &byte) in (RAM..).zip(data) {
        bus.b.mcu.write(address, Size::Byte, byte.into()).unwrap();
    }
}

fn filled(bus: &mut Bus, count: u32) -> Vec<u8> {
    let bytes = (RAM..RAM + count).map(|address| bus.b.mcu.read(address, Size::Byte).unwrap());
    bytes.map(|byte| byte as u8).collect()
}

/// RM section 34.4.9.1: "a DMA request will be generated whenever the endpoint
/// is able to receive another packet in its FIFO", which with AutoSet "avoids
/// the need for any processor intervention". Endpoint 1 has room for one packet
/// of 64.
#[test]
fn an_in_endpoint_with_auto_set_takes_its_packets_from_the_dma() {
    let mut bus = Bus::attached();
    let data: Vec<u8> = (0..192).collect();
    fill(&mut bus, &data);
    serve(&mut bus, 1, true, 192);
    bus.set(INDEX, 1);
    bus.set(MAX_IN, 8);
    bus.set(IN_CSR2, MODE | AUTO_SET | IN_DMAE);
    let mut endpoint = Endpoint::new(0, 1);
    for (packet, after) in data.chunks(64).zip([128, 64, 0]) {
        bus.wait(Time::from_us(50));
        assert_eq!(left(&mut bus), after);
        assert_eq!(bus.r#in(&mut endpoint), Ok(packet.to_vec()));
    }
}

/// Without AutoSet the request ends with a packet's last byte, until firmware
/// has set InPktRdy.
#[test]
fn an_in_endpoint_requests_no_more_than_a_packet() {
    let mut bus = Bus::attached();
    fill(&mut bus, &[6; 100]);
    serve(&mut bus, 2, true, 100);
    bus.set(INDEX, 2);
    bus.set(MAX_IN, 8);
    bus.set(IN_CSR2, MODE | ISO | IN_DMAE);
    bus.wait(Time::from_us(50));
    assert_eq!(left(&mut bus), 36);
    // The FIFO of 128 bytes has room for another.
    bus.set(IN_CSR1, IN_PKT_RDY);
    bus.wait(Time::from_us(50));
    assert_eq!(left(&mut bus), 0);
}

/// RM section 34.4.9.2: "a DMA request will be generated whenever there is a
/// packet in the endpoint's FIFO". Section 34.5.7, DMAMode 0: "DMA requests are
/// generated for all received packets and interrupts are generated".
#[test]
fn an_out_endpoint_gives_every_packet_to_the_dma_with_an_interrupt() {
    let mut bus = Bus::attached();
    serve(&mut bus, 1, false, 100);
    bus.set(INDEX, 1);
    bus.set(MAX_OUT, 8);
    bus.set(OUT_CSR2, AUTO_CLEAR | OUT_DMAE);
    let mut endpoint = Endpoint::new(0, 1);
    for (data, status, after) in [(vec![1; 64], 0, 36), (vec![2; 36], FIFO_FULL | OUT_PKT_RDY, 0)] {
        bus.get(INT_OUT);
        assert_eq!(bus.out(&mut endpoint, &data), Ok(()));
        bus.wait(Time::from_us(50));
        // AutoClear is for the packet of OUTMAXP alone.
        assert_eq!((left(&mut bus), bus.get(OUT_CSR1)), (after, status));
        assert_eq!(bus.get(INT_OUT), 1 << 1);
    }
    assert_eq!(filled(&mut bus, 100), [vec![1; 64], vec![2; 36]].concat());
}

/// RM section 34.5.7, DMAMode 1: "DMA requests are generated on receipt of data
/// from OutMaxP with no interrupts; other packet sizes, generate interrupts but
/// not DMA requests".
#[test]
fn with_dma_mode_only_a_short_packet_interrupts_and_it_requests_no_dma() {
    let mut bus = Bus::attached();
    serve(&mut bus, 1, false, 100);
    bus.set(INDEX, 1);
    bus.set(MAX_OUT, 8);
    bus.set(OUT_CSR2, AUTO_CLEAR | OUT_DMAE | DMA_MODE);
    bus.get(INT_OUT);
    let mut endpoint = Endpoint::new(0, 1);
    assert_eq!(bus.out(&mut endpoint, &[1; 64]), Ok(()));
    bus.wait(Time::from_us(50));
    assert_eq!((left(&mut bus), bus.get(OUT_CSR1), bus.get(INT_OUT)), (36, 0, 0));
    assert_eq!(bus.out(&mut endpoint, &[2; 36]), Ok(()));
    bus.wait(Time::from_us(50));
    let status = bus.get(OUT_CSR1);
    assert_eq!((left(&mut bus), status), (36, FIFO_FULL | OUT_PKT_RDY));
    assert_eq!(bus.get(INT_OUT), 1 << 1);
    assert_eq!(bus.unload(1, 36), [2; 36]);
}

/// The endpoints share request 49 of RM section 11.1.3, so a channel for one of
/// them is also asked by the others.
#[test]
fn a_request_of_an_endpoint_that_the_channel_does_not_serve_is_a_fault() {
    let mut bus = Bus::attached();
    serve(&mut bus, 1, false, 100);
    bus.set(INDEX, 2);
    bus.set(MAX_OUT, 8);
    bus.set(OUT_CSR2, OUT_DMAE);
    let mut endpoint = Endpoint::new(0, 2);
    let fault = bus
        .try_run(async move |mut host| host.out(&mut endpoint, &[1]).await)
        .and_then(|_| bus.try_wait(Time::from_us(50)))
        .unwrap_err();
    assert!(fault.contains("past the received data in a USB FIFO"), "{fault}");
}

/// A bus reset leaves the endpoints without their settings, and so without a
/// request (RM section 34.4.3).
#[test]
fn a_reset_of_the_bus_ends_the_dma_request() {
    let mut bus = Bus::attached();
    bus.set(INDEX, 1);
    bus.set(MAX_IN, 8);
    bus.set(IN_CSR2, MODE | IN_DMAE);
    bus.run(async |mut host| host.reset().await);
    serve(&mut bus, 1, true, 4);
    bus.wait(Time::from_us(50));
    assert_eq!(left(&mut bus), 4);
}
