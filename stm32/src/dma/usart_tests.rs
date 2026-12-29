//! DMA tests with USART2 making the requests, on a whole STM32C031 whose core
//! sleeps while the test reads and writes registers at chosen cycles.
//!
//! USART2 runs at BRR = 16, 16 cycles per bit, and sends on PA2 and receives on
//! PA3 (AF1). Its requests reach the DMA through the DMAMUX: line 52 for RX and
//! 53 for TX (RM0490 rev 6 table 49). A channel that serves a request
//! arbitrates for two cycles, reads at the third and writes after the read,
//! which takes two cycles from SRAM and two PCLK cycles, and one more HCLK
//! cycle with PCLK slower, from a USART register (AN2548 rev 9 sections 5.1.1
//! and 5.1.2).

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::stm32c031::{Config, device};
use crate::testing::in_u1;
use crate::usart;

const DMA: u32 = 0x4002_0000;
const DMAMUX: u32 = 0x4002_0800;
const USART2: u32 = 0x4000_4400;
const BIT: u64 = 16;
/// RM0490 rev 6 table 49.
const USART2_RX: u32 = 52;
const USART2_TX: u32 = 53;

const SOURCE: u32 = 0x2000_0100;
const DESTINATION: u32 = 0x2000_0200;

/// `peripheral` refusing something it does not model.
fn refused<T>(peripheral: &str, what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: peripheral.into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

/// The offset of channel `x`'s register `register`, as `reg` gives it for
/// channel 1.
fn at_channel(x: u32, register: u32) -> u32 {
    register + reg::STRIDE * (x - 1)
}

/// Bytes, one after the other in memory, to or from a USART register.
const SEND: u32 = DIR | MINC;
const RECEIVE: u32 = MINC;

struct Bench {
    mcu: Standalone,
    /// PA2, USART2_TX.
    tx: NetId,
    /// A sender outside the chip, on PA3 (USART2_RX).
    sender: DriverId,
    /// HCLK cycles per bit: BRR = 16 counts PCLK cycles.
    bit: u64,
}

/// A C031 sleeping in a WFI loop, with GPIOA, USART2 and DMA1 clocked,
/// PA2 and PA3 on USART2, and PCLK at HCLK divided by `apb`. The sender
/// holds PA3 high.
fn bench_with(apb: u32) -> Bench {
    let config = Config::new(device()).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let w =
        |mcu: &mut Standalone, addr: u32, value: u32| mcu.write(addr, Size::Word, value).unwrap();
    let ppre = match apb {
        1 => 0,
        2 => 0b100,
        _ => panic!("the tests divide PCLK by 1 or 2"),
    };
    w(&mut mcu, 0x4002_1008, ppre << 12); // RCC_CFGR: PPRE
    w(&mut mcu, 0x4002_1034, 1); // IOPENR: GPIOA
    w(&mut mcu, 0x4002_1038, 1 | 1 << 8); // AHBENR: DMA1, and FLASH as after reset
    w(&mut mcu, 0x4002_103C, 1 << 17); // APBENR1: USART2
    w(&mut mcu, 0x5000_0020, 0x0000_1100); // GPIOA_AFRL: PA2, PA3 AF1
    let moder = mcu.read(0x5000_0000, Size::Word).unwrap();
    w(&mut mcu, 0x5000_0000, moder & !(0xF << 4) | 0xA << 4);
    let tx = mcu.pad("PA2").unwrap();
    let pa3 = mcu.pad("PA3").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let sender = mcu.nets_mut().driver_add(pa3, bench, Electrical::PLACEHOLDER);
    mcu.drive(sender, Drive::High);
    Bench { mcu, tx, sender, bit: BIT * u64::from(apb) }
}

fn bench() -> Bench {
    bench_with(1)
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    fn set(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn read(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    fn usart_isr(&mut self) -> u32 {
        self.read(USART2 + usart::reg::ISR)
    }

    fn ndt(&mut self, x: u32) -> u32 {
        self.read(DMA + at_channel(x, reg::CNDTR))
    }

    fn byte(&mut self, addr: u32) -> u8 {
        self.mcu.read(addr, Size::Byte).unwrap() as u8
    }

    fn fill(&mut self, addr: u32, bytes: &[u8]) -> &mut Self {
        for (i, &byte) in (0..).zip(bytes) {
            self.mcu.write(addr + i, Size::Byte, byte.into()).unwrap();
        }
        self
    }

    /// Route request line `line` to channel `x` through the DMAMUX, and set
    /// the channel up to move `count` bytes between USART2's register
    /// `register` and memory at `memory`, then enable it with `ccr`.
    fn channel(&mut self, x: u32, line: u32, register: u32, memory: u32, count: u32, ccr: u32) {
        self.set(DMAMUX + 4 * (x - 1), line)
            .set(DMA + at_channel(x, reg::CPAR), USART2 + register)
            .set(DMA + at_channel(x, reg::CMAR), memory)
            .set(DMA + at_channel(x, reg::CNDTR), count)
            .set(DMA + at_channel(x, reg::CCR), ccr | EN);
    }

    /// BRR = 16, CR3 with `cr3`, then UE with `cr1`.
    fn usart(&mut self, cr1: u32, cr3: u32) -> &mut Self {
        self.set(USART2 + usart::reg::BRR, 16)
            .set(USART2 + usart::reg::CR3, cr3)
            .set(USART2 + usart::reg::CR1, usart::UE | cr1)
    }

    /// The changes on PA2 after reset, in cycles.
    fn tx_history(&self) -> Vec<(u64, Level)> {
        let clock = self.mcu.chip.clock();
        let history = self.mcu.nets().history(self.tx).iter().skip(1);
        history.map(|&(time, level)| (clock.edge_at_or_after(time), level)).collect()
    }

    /// Put a frame on PA3 from `start`. With `stop` false the line stays low
    /// through the stop bit, and goes high a bit later.
    fn send(&mut self, start: u64, byte: u8, stop: bool) {
        let mut levels = vec![(start, false)];
        let bit = self.bit;
        levels.extend((0..8).map(|index| (start + (index + 1) * bit, byte >> index & 1 != 0)));
        levels.push((start + 9 * bit, stop));
        if !stop {
            levels.push((start + 10 * bit, true));
        }
        for (cycle, high) in levels {
            let time = self.mcu.time_of_cycle(cycle);
            self.mcu.driver_schedule(
                self.sender,
                if high { Drive::High } else { Drive::Low },
                time,
            );
        }
    }

    /// The first cycle from `from` at which USART2's RXNE is set, stepping a
    /// cycle at a time.
    fn rxne_from(&mut self, from: u64) -> u64 {
        (from..from + 2000)
            .find(|&cycle| self.at(cycle).usart_isr() & usart::RXNE != 0)
            .expect("a byte arrives")
    }
}

/// The edges of a frame sent with its start bit at `start`.
fn frame(start: u64, byte: u8) -> Vec<(u64, Level)> {
    let mut edges = vec![(start, Level::Low)];
    let mut level = Level::Low;
    for index in 0..8 {
        let next = if byte >> index & 1 != 0 { Level::High } else { Level::Low };
        if next != level {
            edges.push((start + (index + 1) * BIT, next));
            level = next;
        }
    }
    if level != Level::High {
        edges.push((start + 9 * BIT, Level::High));
    }
    edges
}

/// The DMA writes a block to USART_TDR one byte per TXE, and the USART sends
/// the bytes back to back. DMA_ISR shows TCIF once the last byte is written,
/// and USART_ISR TC once it is sent.
///
/// RM0490 rev 6 section 26.5.19: data are loaded "to the USART_TDR register
/// whenever the TXE flag … is set", and figure 272. TXE is set at cycle 260,
/// when the idle frame that TE sends from 100 ends and the first byte, written
/// at 114, moves to the shift register.
#[test]
fn the_dma_sends_a_block_through_the_usart() {
    let mut b = bench();
    b.fill(SOURCE, b"DMA");
    b.at(100).usart(usart::TE, usart::DMAT);
    b.at(110).channel(1, USART2_TX, usart::reg::TDR, SOURCE, 3, SEND);
    b.at(114);
    assert_eq!(b.usart_isr() & usart::TXE, 0, "the first byte is in TDR");
    b.at(423);
    assert_eq!((b.ndt(1), b.read(DMA + reg::ISR) & TCIF), (1, 0));
    b.at(424);
    assert_eq!((b.ndt(1), b.read(DMA + reg::ISR) & TCIF), (0, TCIF));
    b.at(739);
    assert_eq!(b.usart_isr() & usart::TC, 0);
    b.at(740);
    assert_eq!(b.usart_isr() & usart::TC, usart::TC);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(260, b'D'));
    expected.extend(frame(420, b'M'));
    expected.extend(frame(580, b'A'));
    // Each frame but the first starts low where the last one's stop bit
    // ends: one change less where a frame ends low.
    expected.dedup_by(|later, earlier| later.1 == earlier.1);
    assert_eq!(b.tx_history(), expected);
}

/// After serving a request the channel waits a cycle for the acknowledge, and
/// arbitrates again: a TXE that the write sets again at once is served from
/// the third cycle after the write's last.
///
/// AN2548 rev 9 section 5.2: "a new hardware back-to-back request cannot be
/// handled by the DMA before the completion of the previous one, adding one AHB
/// clock cycle for the final idle phase", and section 5.1.2: the access to the
/// APB takes "two APB clock cycles". RM0490 rev 6 section 26.5.5: a byte
/// written while the shift register is empty moves into it at once.
#[test]
fn the_channel_waits_for_the_acknowledge_before_the_next_request() {
    let mut b = bench();
    b.fill(SOURCE, b"OK");
    b.at(100).usart(usart::TE, usart::DMAT);
    // The idle frame ends at 260. TDR is written at 304 and 305; the next
    // arbitration is at 307 and 308, the read at 309 and the write at 311.
    b.at(300).channel(1, USART2_TX, usart::reg::TDR, SOURCE, 2, SEND);
    b.at(310);
    assert_eq!((b.ndt(1), b.usart_isr() & usart::TXE), (1, usart::TXE));
    b.at(311);
    assert_eq!((b.ndt(1), b.usart_isr() & usart::TXE), (0, 0));
    b.at(700);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(304, b'O'));
    expected.extend(frame(464, b'K'));
    expected.dedup_by(|later, earlier| later.1 == earlier.1);
    assert_eq!(b.tx_history(), expected);
}

/// The DMA reads each byte the USART receives from USART_RDR, which clears
/// RXNE, and writes it to memory: the read two cycles after RXNE rises, and
/// the write two after that.
///
/// RM0490 rev 6 section 26.5.19: "Data are loaded from the USART_RDR register
/// to an SRAM area … whenever a data byte is received", and figure 273: RXNE is
/// "Cleared by DMA read". AN2548 rev 9 section 5.1.2: tRD is "two APB clock
/// cycles".
#[test]
fn the_dma_takes_each_received_byte() {
    let mut b = bench();
    b.at(100).usart(usart::RE, usart::DMAR);
    b.channel(2, USART2_RX, usart::reg::RDR, DESTINATION, 2, RECEIVE);
    b.send(1000, 0xA3, true);
    let rxne = b.rxne_from(1000);
    b.at(rxne + 1);
    assert_eq!(b.usart_isr() & usart::RXNE, usart::RXNE);
    b.at(rxne + 2);
    assert_eq!(b.usart_isr() & usart::RXNE, 0, "the DMA read RDR");
    b.at(rxne + 3);
    assert_eq!((b.byte(DESTINATION), b.ndt(2)), (0, 2));
    b.at(rxne + 4);
    assert_eq!((b.byte(DESTINATION), b.ndt(2)), (0xA3, 1));
    b.send(1200, 0x5C, true);
    b.at(1400);
    assert_eq!((b.byte(DESTINATION + 1), b.ndt(2)), (0x5C, 0));
}

/// With PCLK at half HCLK, a read of a USART register takes two PCLK cycles
/// and one more HCLK cycle: five. USART2 then takes 32 HCLK cycles a bit.
///
/// AN2548 rev 9 section 5.1.2: tRD is "two APB clock cycles as the base
/// minimum, one extra AHB cycle for bridge synchronization if the APB frequency
/// is lower than AHB".
#[test]
fn a_read_from_the_apb_at_half_speed_takes_five_cycles() {
    let mut b = bench_with(2);
    b.at(100).usart(usart::RE, usart::DMAR);
    b.channel(1, USART2_RX, usart::reg::RDR, DESTINATION, 1, RECEIVE);
    b.send(1000, 0x3C, true);
    let rxne = b.rxne_from(1000);
    b.at(rxne + 6);
    assert_eq!(b.byte(DESTINATION), 0);
    b.at(rxne + 7);
    assert_eq!(b.byte(DESTINATION), 0x3C);
}

/// In circular mode the channel starts again at DMA_CMARx with DMA_CNDTRx as
/// programmed, and HTIF and TCIF rise each time round.
///
/// RM0490 rev 6 section 11.4.5: "In circular mode, after the last data
/// transfer, the DMA_CNDTRx register is automatically reloaded with the
/// initially programmed value. The current internal address registers are
/// reloaded with the base address values".
#[test]
fn a_circular_channel_starts_again() {
    let mut b = bench();
    b.at(100).usart(usart::RE, usart::DMAR);
    b.channel(1, USART2_RX, usart::reg::RDR, DESTINATION, 2, RECEIVE | CIRC);
    b.send(1000, 0x11, true);
    b.send(1200, 0x22, true);
    b.at(1390);
    assert_eq!(b.ndt(1), 2, "reloaded");
    assert_eq!(b.read(DMA + reg::ISR), TCIF | HTIF | GIF);
    b.set(DMA + reg::IFCR, GIF);
    b.send(1400, 0x33, true);
    b.at(1590);
    assert_eq!((b.byte(DESTINATION), b.byte(DESTINATION + 1)), (0x33, 0x22));
    assert_eq!((b.ndt(1), b.read(DMA + reg::ISR)), (1, HTIF | GIF));
}

/// With DMAR, a frame with a framing error sets FE but not RXNE, so the DMA
/// does not take it, and takes the next good one.
///
/// RM0490 rev 6 section 26.8.3, DDRE = 0: "The corresponding error flag is set
/// but RXNE is kept 0 preventing from overrun. As a consequence, the DMA
/// request is not asserted, so the erroneous data is not transferred (no DMA
/// request), but next correct received data is transferred".
#[test]
fn a_frame_with_an_error_is_left_out() {
    let mut b = bench();
    b.at(100).usart(usart::RE, usart::DMAR);
    b.channel(1, USART2_RX, usart::reg::RDR, DESTINATION, 2, RECEIVE);
    b.send(1000, 0x77, false);
    b.at(1190);
    assert_eq!(b.usart_isr() & (usart::FE | usart::RXNE), usart::FE);
    assert_eq!((b.byte(DESTINATION), b.ndt(1)), (0, 2));
    b.send(1200, 0x42, true);
    b.at(1390);
    assert_eq!((b.byte(DESTINATION), b.ndt(1)), (0x42, 1));
}

/// Without DMAR, a frame with a framing error sets RXNE as ever.
///
/// RM0490 rev 6 section 26.5.6: on a framing error "the received data is
/// transferred from the Shift register to the USART_RDR register".
#[test]
fn without_dmar_a_frame_with_an_error_sets_rxne() {
    let mut b = bench();
    b.at(100).usart(usart::RE, 0);
    b.send(1000, 0x77, false);
    b.at(1190);
    assert_eq!(b.usart_isr() & (usart::FE | usart::RXNE), usart::FE | usart::RXNE);
}

/// Without DMAT and DMAR, the USART makes no requests, and a channel waiting
/// for them moves nothing.
///
/// RM0490 rev 6 section 26.8.3: DMAT "1: DMA mode is enabled for transmission",
/// DMAR "1: DMA mode is enabled for reception".
#[test]
fn without_dmat_and_dmar_there_are_no_requests() {
    let mut b = bench();
    b.fill(SOURCE, b"X");
    b.at(100).usart(usart::TE | usart::RE, 0);
    b.channel(1, USART2_TX, usart::reg::TDR, SOURCE, 1, SEND);
    b.channel(2, USART2_RX, usart::reg::RDR, DESTINATION, 1, RECEIVE);
    b.send(1000, 0x42, true);
    b.at(1400);
    assert_eq!((b.ndt(1), b.ndt(2)), (1, 1));
    assert_eq!(b.tx_history(), [(100, Level::High)]);
}

/// DMAMUX channel x serves DMA channel x + 1.
///
/// Not settled: RM0490 rev 6 section 12.4.3 says each DMAMUX channel "is
/// connected and dedicated to a single channel of DMA controller", and section
/// 11.3.2 gives no mapping. The model's choice, as the numbering suggests.
#[test]
fn dmamux_channel_x_serves_dma_channel_x_plus_1() {
    let mut b = bench();
    b.at(100).usart(usart::RE, usart::DMAR);
    b.channel(3, USART2_RX, usart::reg::RDR, DESTINATION, 1, RECEIVE);
    b.send(1000, 0x99, true);
    b.at(1200);
    assert_eq!((b.byte(DESTINATION), b.ndt(3)), (0x99, 0));
    let mut b = bench();
    b.at(100).usart(usart::RE, usart::DMAR);
    b.set(DMAMUX, USART2_RX);
    b.channel(2, 0, usart::reg::RDR, DESTINATION, 1, RECEIVE);
    b.send(1000, 0x99, true);
    b.at(1200);
    assert_eq!(b.ndt(2), 1, "DMAMUX channel 0 is channel 1's");
}

/// The request line of an enabled channel cannot change, and two enabled
/// channels cannot serve the same line.
///
/// RM0490 rev 6 section 12.4.3: the DMAMUX channel is set up before "Last,
/// activate the DMA channel". Section 12.4.4: "A same non-null DMAREQ_ID cannot
/// be programmed to different x and y DMAMUX request multiplexer channels".
#[test]
fn routes_stay_while_their_channels_run() {
    let mut b = bench();
    b.at(100).channel(1, USART2_RX, usart::reg::RDR, DESTINATION, 1, RECEIVE);
    assert_eq!(
        b.mcu.write(DMAMUX, Size::Word, USART2_TX),
        refused(
            "DMAMUX",
            "a change of DMAMUX_CxCR's request line while its DMA channel is enabled"
        )
    );
    assert_eq!(b.mcu.write(DMAMUX, Size::Word, USART2_RX | dmamux::SOIE), Ok(()));
    b.set(DMAMUX + 4, USART2_RX).set(DMA + at_channel(2, reg::CNDTR), 1);
    assert_eq!(
        b.mcu.write(DMA + at_channel(2, reg::CCR), Size::Word, RECEIVE | EN),
        refused(
            "DMA1",
            "a DMA channel enabled for a request line that another enabled channel serves"
        )
    );
    b.set(DMA + reg::CCR, RECEIVE).set(DMAMUX, USART2_TX);
    b.set(DMA + at_channel(2, reg::CCR), RECEIVE | EN);
    assert_eq!(
        b.mcu.write(DMAMUX + 4, Size::Word, USART2_TX),
        refused(
            "DMAMUX",
            "a change of DMAMUX_CxCR's request line while its DMA channel is enabled"
        ),
        "and for channel 2"
    );
}

/// Disabling a channel while it serves a request is a fault, and between
/// requests it stops the channel.
///
/// RM0490 rev 6 section 11.4.5: a channel may be stopped if "a DMA data
/// transfer is not occurring at the same time".
#[test]
fn a_channel_stops_between_requests() {
    let mut b = bench();
    b.at(100).usart(usart::RE, usart::DMAR);
    b.channel(1, USART2_RX, usart::reg::RDR, DESTINATION, 2, RECEIVE);
    b.send(1000, 0x12, true);
    let rxne = b.rxne_from(1000);
    b.at(rxne + 1);
    assert_eq!(
        b.mcu.write(DMA + reg::CCR, Size::Word, RECEIVE),
        refused("DMA1", "a DMA channel disabled while it transfers")
    );
    b.at(rxne + 10).set(DMA + reg::CCR, RECEIVE);
    b.send(1200, 0x34, true);
    b.at(1400);
    assert_eq!((b.byte(DESTINATION + 1), b.ndt(1)), (0, 1));
}

/// Sends a string from flash on USART2 with channel 1, and turns the
/// transmitter off once USART_ISR shows TC after DMA_ISR shows TCIF.
///
/// RM0490 rev 6 section 26.5.19 for the procedure: "Software must wait until
/// TC = 1".
#[test]
#[expect(clippy::too_many_lines, reason = "the test's program is inline")]
fn firmware_sends_a_string_with_the_dma() {
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40021000   @ RCC
            movs r1, #1
            str r1, [r0, #0x34]   @ IOPENR: GPIOA
            ldr r1, =0x101
            str r1, [r0, #0x38]   @ AHBENR: DMA1, and FLASH as after reset
            ldr r1, =1 << 17
            str r1, [r0, #0x3C]   @ APBENR1: USART2
            ldr r0, =0x50000000   @ GPIOA
            ldr r1, =0x1100
            str r1, [r0, #0x20]   @ AFRL: PA2 and PA3 AF1
            ldr r1, [r0]
            movs r2, #0xF0
            bics r1, r2
            movs r2, #0xA0
            orrs r1, r2
            str r1, [r0]          @ MODER: PA2 and PA3 alternate function
            ldr r0, =0x40020800   @ DMAMUX
            movs r1, #53
            str r1, [r0]          @ C0CR: usart2_tx_dma
            ldr r0, =0x40020000   @ DMA1
            ldr r1, =0x40004428
            str r1, [r0, #0x10]   @ CPAR1: USART2_TDR
            ldr r1, =text
            str r1, [r0, #0x14]   @ CMAR1
            movs r1, #3
            str r1, [r0, #0x0C]   @ CNDTR1
            ldr r1, =0x91         @ MINC, DIR, EN
            str r1, [r0, #0x08]
            ldr r3, =0x40004400   @ USART2
            movs r1, #16
            str r1, [r3, #0x0C]   @ BRR
            movs r1, #0x80
            str r1, [r3, #0x08]   @ CR3: DMAT
            movs r1, #0x09
            str r1, [r3]          @ CR1: UE, TE
        sending:
            ldr r1, [r0]          @ DMA_ISR
            lsls r1, r1, #30      @ TCIF1
            bpl sending
        draining:
            ldr r1, [r3, #0x1C]   @ USART_ISR
            lsls r1, r1, #25      @ TC
            bpl draining
            movs r1, #0x01
            str r1, [r3]          @ CR1: UE alone
        idle:
            wfi
            b idle

            .ltorg
        text:
            .ascii \"Hi!\"
        "
    );
    let config = Config::new(device()).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let tx = mcu.pad("PA2").unwrap();
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(2000)), Ok(Stop::Deadline));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
    // Decode the frames on PA2, from each falling edge after the line went
    // high: the bits are sampled in their middles.
    let clock = mcu.chip.clock();
    let history = mcu.nets().history(tx).to_vec();
    let level_at = |cycle: u64| {
        let time = clock.time_of_edge(cycle);
        let index = history.partition_point(|&(changed, _)| changed <= time);
        history[index - 1].1
    };
    let mut text = Vec::new();
    let mut cycle = 0;
    while cycle < 2000 && text.len() < 3 {
        if level_at(cycle) == Level::Low && level_at(cycle.saturating_sub(1)) == Level::High {
            let bits = (0..8).map(|n| level_at(cycle + BIT / 2 + (n + 1) * BIT) == Level::High);
            text.push(bits.enumerate().fold(0u8, |byte, (n, bit)| byte | u8::from(bit) << n));
            cycle += 10 * BIT;
        } else {
            cycle += 1;
        }
    }
    assert_eq!(text, b"Hi!");
}

/// A request that comes without the DMA's clock waits, and is served once the
/// clock is back.
///
/// RM0490 rev 6 section 11.4.3: "The peripheral releases its request as soon as
/// it gets the acknowledge from the DMA controller."
#[test]
fn a_request_waits_for_the_dmas_clock() {
    const RCC_AHBENR: u32 = 0x4002_1038;
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.at(100).usart(usart::RE, usart::DMAR);
    b.channel(2, USART2_RX, usart::reg::RDR, DESTINATION, 1, RECEIVE);
    b.set(RCC_AHBENR, 1 << 8);
    b.send(1000, 0xA3, true);
    b.at(1300);
    assert_eq!((b.usart_isr() & usart::RXNE, b.byte(DESTINATION)), (usart::RXNE, 0));
    b.set(RCC_AHBENR, 1 | 1 << 8).at(1320);
    assert_eq!((b.usart_isr() & usart::RXNE, b.byte(DESTINATION)), (0, 0xA3));
}
