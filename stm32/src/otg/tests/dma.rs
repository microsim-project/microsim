//! The DMA of the OTG_HS as a device: RM0456 rev 7 sections 73.14.3, 73.15.4
//! and 73.15.6.

use microsim_proto::usb::packet::DataPid;

use super::high_speed::{RECEIVES, bulk, isochronous, parity, ready};
use super::*;

const US: fn(u64) -> Time = Time::from_us;

/// Buffers in SRAM1.
const SETUPS: u32 = 0x2000_2000;
pub const BUFFER: u32 = 0x2000_3000;

const RCC_AHB1ENR: u32 = 0x4602_0C88;
const TZSC1_PRIVCFGR3: u32 = 0x4003_2428;
const MPCBB1_PRIVCFGR0: u32 = 0x4003_2E00;

/// INCR4 of HBSTLEN, as ST's HAL has it.
pub const ON: u32 = DMAEN | 0b0011 << 1;
/// SETUPs may come three in a row, each of eight bytes.
const FOR_SETUPS: u32 = 3 << 29 | size(1, 24);

const GET: [u8; 8] = [0x80, 6, 0, 1, 0, 0, 18, 0];
const SET: [u8; 8] = [0x21, 9, 0, 2, 0, 0, 3, 0];

/// A device at high speed with its DMA on, and endpoint 1 for bulk transfers.
fn with_dma() -> Bench {
    let mut b = ready();
    b.set(reg::GAHBCFG, ON).both_open(BULK, 512);
    b
}

/// The same with a buffer for a SETUP.
fn with_buffer() -> Bench {
    let mut b = with_dma();
    b.setup_wait();
    b
}

pub fn pattern(count: usize) -> Vec<u8> {
    (0..count).map(|i| (i % 251) as u8).collect()
}

impl Bench {
    #[track_caller]
    pub fn fill(&mut self, address: u32, data: &[u8]) -> &mut Bench {
        for (at, &byte) in data.iter().enumerate() {
            self.mcu.write(address + at as u32, Size::Byte, byte.into()).unwrap();
        }
        self
    }

    pub fn bytes(&mut self, address: u32, count: usize) -> Vec<u8> {
        (0..count as u32).map(|at| self.mcu.read(address + at, Size::Byte).unwrap() as u8).collect()
    }

    /// Have endpoint 0 take a SETUP, as ST's HAL and TinyUSB do.
    #[track_caller]
    fn setup_wait(&mut self) -> &mut Bench {
        self.set(outs(0, reg::TSIZ), FOR_SETUPS).set(outs(0, reg::DMA), SETUPS);
        self.set(outs(0, 0), EPENA | USBAEP)
    }

    /// Send `data` of `packets` packets from endpoint `n`, from [`BUFFER`].
    #[track_caller]
    fn in_send(&mut self, n: u32, packets: u32, data: &[u8]) -> &mut Bench {
        self.fill(BUFFER, data).set(ins(n, reg::TSIZ), size(packets, data.len() as u32));
        self.set(ins(n, reg::DMA), BUFFER).add(ins(n, 0), EPENA | CNAK)
    }

    fn flags(&mut self, offset: u32) -> u32 {
        // Without the flags that are always set.
        self.read(offset) & !(1 << 7)
    }
}

/// Section 73.15.4: "The OTG host uses the AHB master interface to fetch the
/// transmit packet data (AHB to USB)", from the address in OTG_DIEPDMAx, which
/// "is incremented on every AHB transaction".
#[test]
fn an_in_transfer_comes_from_memory() {
    let (mut b, mut pipe) = (with_dma(), bulk());
    let data = pattern(1034);
    b.in_send(1, 3, &data).pass(US(20));
    for packet in data.chunks(512) {
        assert_eq!(b.read(ins(1, reg::INT)) & XFRC, 0);
        assert_eq!(b.r#in(&mut pipe), Ok(packet.to_vec()));
    }
    assert_eq!(b.read(ins(1, reg::INT)) & XFRC, XFRC);
    assert_eq!(b.read(ins(1, reg::DMA)), BUFFER + 1036);
    assert_eq!((b.read(ins(1, 0)) & EPENA, b.read(ins(1, reg::TSIZ))), (0, 0));
    assert!(b.mcu.sim.findings().is_empty());
}

/// An empty packet needs no memory.
#[test]
fn an_empty_in_transfer_reads_nothing() {
    let (mut b, mut pipe) = (with_dma(), bulk());
    b.set(ins(1, reg::TSIZ), size(1, 0)).set(ins(1, reg::DMA), 1);
    b.add(ins(1, 0), EPENA | CNAK).pass(US(5));
    assert_eq!(b.r#in(&mut pipe), Ok(vec![]));
    assert_eq!(b.read(ins(1, reg::DMA)), 1);
}

/// "And receive the data update (USB to AHB)". Section 73.14.55 of XFRC: "the
/// programmed transfer is complete on the AHB as well as on the USB".
#[test]
fn an_out_transfer_goes_to_memory() {
    let (mut b, mut pipe) = (with_dma(), bulk());
    let data = pattern(522);
    b.set(outs(1, reg::DMA), BUFFER).out_take(3, 512);
    b.out(&mut pipe, &data[..512]).unwrap();
    b.pass(US(10));
    assert_eq!(b.flags(outs(1, reg::INT)) & XFRC, 0);
    b.out(&mut pipe, &data[512..]).unwrap();
    b.pass(US(10));
    assert_eq!(b.flags(outs(1, reg::INT)) & XFRC, XFRC);
    assert_eq!(b.bytes(BUFFER, 522), data);
    // Whole words, and what is left of the size and the packets.
    assert_eq!(b.read(outs(1, reg::DMA)), BUFFER + 524);
    assert_eq!(b.read(outs(1, reg::TSIZ)) & 0x1FFF_FFFF, size(1, 1536 - 522));
    assert_eq!(b.read(outs(1, 0)) & EPENA, 0);
    assert!(b.mcu.sim.findings().is_empty());
}

/// The model's choice: one word for each cycle of HCLK, here at 32 MHz.
#[test]
fn a_packet_takes_a_cycle_of_hclk_for_each_word() {
    let mut b = with_dma();
    let free = b.read(ins(1, reg::DTXFSTS));
    b.in_send(1, 1, &pattern(512)).pass(US(2));
    let taken = free - b.read(ins(1, reg::DTXFSTS));
    assert!((60..=66).contains(&taken), "{taken}");
    b.pass(US(2));
    assert_eq!(b.read(ins(1, reg::DTXFSTS)), free - 128);
}

/// Section 73.14.55 of STPKTRX: "this buffer holds 8 bytes of setup data", and
/// the OTG_HS "disables the corresponding endpoint after SETUP_COMPLETE status
/// is seen in the Rx FIFO", which comes with "the first IN or OUT token after
/// the SETUP packet".
#[test]
fn a_setup_goes_to_memory_and_closes_its_buffer() {
    let (mut b, mut pipe) = (with_buffer(), Pipe::new(0, 0));
    b.setup(&mut pipe, GET).unwrap();
    b.pass(US(5));
    assert_eq!(b.bytes(SETUPS, 8), GET);
    assert_eq!(b.read(outs(0, reg::DMA)), SETUPS + 8);
    assert_eq!(b.flags(outs(0, reg::INT)), 0);
    assert_eq!(b.read(outs(0, 0)) & EPENA, EPENA);
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    b.pass(US(1));
    assert_eq!(b.flags(outs(0, reg::INT)), STUP | STPKTRX);
    assert_eq!(b.read(outs(0, 0)) & EPENA, 0);
}

/// "OTG_HS can receive any number of back to back setup packets and one buffer
/// for every setup packet is used."
#[test]
fn setups_in_a_row_go_to_one_buffer_after_the_other() {
    let (mut b, mut pipe) = (with_buffer(), Pipe::new(0, 0));
    b.setup(&mut pipe, GET).unwrap();
    b.setup(&mut pipe, SET).unwrap();
    b.pass(US(5));
    assert_eq!(b.bytes(SETUPS, 16), [GET, SET].concat());
    assert_eq!(b.read(outs(0, reg::DMA)), SETUPS + 16);
    assert_eq!(b.read(outs(0, reg::TSIZ)) >> 29, 1);
}

/// The model's choice: a SETUP that finds endpoint 0 without EPENA stays in the
/// FIFO until it has a buffer.
#[test]
fn a_setup_without_a_buffer_waits_for_one() {
    let (mut b, mut pipe) = (with_dma(), Pipe::new(0, 0));
    b.fill(SETUPS, &[0; 8]).set(outs(0, reg::DMA), SETUPS);
    b.setup(&mut pipe, GET).unwrap();
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    b.pass(US(10));
    assert_eq!((b.bytes(SETUPS, 8), b.flags(outs(0, reg::INT))), (vec![0; 8], 0));
    b.setup_wait().pass(US(1));
    assert_eq!((b.bytes(SETUPS, 8), b.flags(outs(0, reg::INT))), (GET.to_vec(), STUP | STPKTRX));
}

/// A control read, for whose status stage the buffer of the next SETUP has to
/// make way, as with ST's HAL and TinyUSB.
#[test]
fn a_control_read_works_with_the_dma() {
    let (mut b, mut pipe) = (with_buffer(), Pipe::new(0, 0));
    b.setup(&mut pipe, GET).unwrap();
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    let data = pattern(18);
    b.pass(US(1)).in_send(0, 1, &data).setup_wait().pass(US(2));
    b.set(outs(0, reg::INT), u32::MAX);
    assert_eq!(b.r#in(&mut pipe), Ok(data));
    b.set(outs(0, reg::TSIZ), 3 << 29 | size(1, 64)).add(outs(0, 0), EPENA | CNAK);
    b.out(&mut Pipe { toggle: DataPid::Data1, ..pipe }, &[]).unwrap();
    b.pass(US(1));
    assert_eq!(b.flags(outs(0, reg::INT)) & (XFRC | STUP), XFRC);
    assert_eq!(b.read(outs(0, reg::DMA)), SETUPS);
    // And the next.
    b.setup_wait();
    b.setup(&mut Pipe::new(0, 0), SET).unwrap();
    b.pass(US(1));
    assert_eq!(b.bytes(SETUPS, 8), SET);
    assert!(b.mcu.sim.findings().is_empty());
}

/// A control write, with its data to another buffer.
#[test]
fn a_control_write_works_with_the_dma() {
    let (mut b, mut pipe) = (with_buffer(), Pipe::new(0, 0));
    b.setup(&mut pipe, SET).unwrap();
    assert_eq!(b.out(&mut pipe, &[1, 2, 3]), Err(Failure::Nak));
    b.pass(US(1)).set(outs(0, reg::INT), u32::MAX);
    b.set(outs(0, reg::TSIZ), 3 << 29 | size(1, 64)).set(outs(0, reg::DMA), BUFFER);
    b.add(outs(0, 0), EPENA | CNAK);
    b.out(&mut pipe, &[1, 2, 3]).unwrap();
    b.pass(US(1));
    assert_eq!(b.flags(outs(0, reg::INT)) & XFRC, XFRC);
    assert_eq!(b.bytes(BUFFER, 3), [1, 2, 3]);
    b.set(ins(0, reg::TSIZ), size(1, 0)).add(ins(0, 0), EPENA | CNAK);
    assert_eq!(b.r#in(&mut Pipe { toggle: DataPid::Data1, ..pipe }), Ok(vec![]));
}

/// Three packets of 1024 bytes in a microframe, both ways.
#[test]
fn isochronous_transfers_work_with_the_dma() {
    let mut b = ready();
    b.set(reg::GRXFSIZ, 16).set(reg::DIEPTXF0, 16 << 16 | 16);
    b.set(reg::DIEPTXF1, 800 << 16 | 32).set(reg::GAHBCFG, ON).both_open(ISOCHRONOUS, 1024);
    let data = pattern(3000);
    b.fill(BUFFER, &data).set(ins(1, reg::DMA), BUFFER);
    b.set(ins(1, reg::TSIZ), 3 << 29 | size(3, 3000));
    let next = b.microframe() + 1;
    b.add(ins(1, 0), EPENA | CNAK | parity(next)).pass(US(40));
    let got = b.run(async move |mut host| host.isochronous_in(&isochronous()).await);
    assert_eq!(got.as_ref(), Ok(&data));

    let mut b = ready();
    b.set(reg::GRXFSIZ, 900).set(reg::GAHBCFG, ON).both_open(ISOCHRONOUS, 1024);
    let next = b.set(outs(1, reg::DMA), BUFFER).microframe() + 1;
    b.out_take(3, 1024).add(outs(1, 0), parity(next));
    let sent = data.clone();
    b.run(async move |mut host| host.isochronous_out(&isochronous(), &sent).await).unwrap();
    b.pass(US(40));
    assert_eq!(b.bytes(BUFFER, 3000), data);
}

/// Section 73.14.50 of AHBERR: "The application can read the corresponding
/// endpoint DMA address register to get the error address." The bus goes to the
/// data memories alone, by section 2.1.6.
#[test]
fn an_address_outside_the_memories_sets_ahberr() {
    for address in [0x4202_0000, 0x2F00_0000, 0xE000_E000] {
        let mut b = with_dma();
        b.set(reg::DIEPMSK, AHBERR).set(reg::DAINTMSK, 1 << 1);
        b.set(ins(1, reg::TSIZ), size(1, 64)).set(ins(1, reg::DMA), address);
        b.add(ins(1, 0), EPENA | CNAK).pass(US(1));
        assert_eq!(b.read(ins(1, reg::INT)) & AHBERR, AHBERR, "{address:#x}");
        assert_eq!(b.read(ins(1, reg::DMA)), address);
        assert_eq!(b.read(reg::GINTSTS) & IEPINT, IEPINT);

        let (mut b, mut pipe) = (with_dma(), bulk());
        b.set(outs(1, reg::DMA), address).out_take(1, 512);
        b.out(&mut pipe, &[1; 8]).unwrap();
        b.pass(US(1));
        assert_eq!(b.flags(outs(1, reg::INT)) & (AHBERR | XFRC), AHBERR, "{address:#x}");
    }
}

/// Section 3.5.4: a master has the rights of its bit in the GTZC, which is
/// OTGPRIV of GTZC1_TZSC_PRIVCFGR3 here. GTZC1_MPCBB1 keeps block 24 of SRAM1,
/// with the buffer in it, for privileged accesses.
#[test]
fn the_dma_has_the_rights_of_the_gtzc() {
    for (privilege, expected) in [(0, [0; 8]), (1 << 10, [7; 8])] {
        let (mut b, mut pipe) = (with_dma(), bulk());
        b.modify(RCC_AHB1ENR, 0, 1 << 24).modify(TZSC1_PRIVCFGR3, 0, privilege);
        b.modify(MPCBB1_PRIVCFGR0, 0, 1 << ((BUFFER - 0x2000_0000) / 512));
        b.set(outs(1, reg::DMA), BUFFER).out_take(1, 512);
        b.out(&mut pipe, &[7; 8]).unwrap();
        b.pass(US(5));
        assert_eq!(b.bytes(BUFFER, 8), expected, "{privilege:#x}");
    }
}

/// A transfer that EPDIS ends leaves nothing for the next one.
#[test]
fn a_transfer_after_one_that_was_cut_short_starts_at_its_buffer() {
    let (mut b, mut pipe) = (with_dma(), bulk());
    b.in_send(1, 1, &pattern(512)).pass(US(1));
    b.add(ins(1, 0), SNAK | EPDIS).set(reg::GRSTCTL, 1 << 6 | TXFFLSH).pass(US(2));
    let data = vec![0xA5; 512];
    b.in_send(1, 1, &data).pass(US(5));
    assert_eq!(b.r#in(&mut pipe), Ok(data));
}

/// Firmware keeps its hands off what the DMA does, and the DMA is for words.
#[test]
fn a_wrong_use_of_the_dma_is_a_fault() {
    let mut b = with_dma();
    for offset in [reg::GRXSTSP, reg::FIFO] {
        let fault = b.mcu.read(OTG + offset, Size::Word).unwrap_err().to_string();
        assert!(fault.contains("which its DMA reads"), "{fault}");
    }
    assert!(b.refused(reg::FIFO * 2, 0).contains("which its DMA fills"));
    assert!(ready().refused(reg::GAHBCFG, DMAEN | 0b0010 << 1).contains("HBSTLEN"));
    // Other than with a buffer for a SETUP there is a transfer now.
    b.set(outs(1, reg::DMA), BUFFER).out_take(1, 512);
    assert!(b.refused(reg::GAHBCFG, 0).contains("DMAEN of OTG_GAHBCFG changed"));
    // Section 73.11.3: "the minimum RAM space required for each IN endpoint
    // Transmit FIFO is the maximum packet size".
    let mut b = with_dma();
    b.set(reg::DIEPTXF1, 127 << 16 | (RECEIVES + 64)).set(ins(1, reg::TSIZ), size(1, 512));
    let control = b.read(ins(1, 0));
    assert!(b.refused(ins(1, 0), control | EPENA | CNAK).contains("too small for a packet"));

    let mut b = with_dma();
    b.set(ins(1, reg::TSIZ), size(1, 4)).set(ins(1, reg::DMA), BUFFER + 2);
    b.add(ins(1, 0), EPENA | CNAK);
    assert!(b.try_pass(US(1)).unwrap_err().contains("does not start at a word"));
}
