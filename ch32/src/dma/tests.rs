//! DMA tests against the CH32V003 Reference Manual V1.9 ("RM"), on a whole chip
//! whose core runs a loop.
//!
//! What the DMA shares with the STM32s' is tested there.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};
use microsim_stm32::dma::*;
use microsim_stm32::timer;
use microsim_stm32::usart::f4 as usart;

use super::*;
use crate::ch32v003::Standalone;
use crate::testing::*;

const DMA1: u32 = 0x4002_0000;
const TIM1: u32 = 0x4001_2C00;
const TIM2: u32 = 0x4000_0000;
const USART1: u32 = 0x4001_3800;
const RCC_AHBPCENR: u32 = 0x4002_1014;
const RCC_APB1PCENR: u32 = 0x4002_101C;

const SOURCE: u32 = 0x2000_0100;
const DESTINATION: u32 = 0x2000_0200;

/// PSIZE and MSIZE at 16 and 32 bits.
const P16: u32 = 1 << 8;
const P32: u32 = 2 << 8;
const M16: u32 = 1 << 10;
const M32: u32 = 2 << 10;

/// A chip with the clocks of the DMA, the timers and the USART on.
fn dma() -> Standalone {
    let mut mcu = chip();
    set(&mut mcu, RCC_AHBPCENR, 1 << 2 | 1);
    set(&mut mcu, RCC_APB2PCENR, 1 << 14 | 1 << 11 | 0b11_0101);
    set(&mut mcu, RCC_APB1PCENR, 1);
    mcu
}

/// The address of channel `x`'s register, from that of channel 1.
fn at(x: u32, register: u32) -> u32 {
    DMA1 + register + reg::STRIDE * (x - 1)
}

/// Set up channel `x` to move `count` items, and enable it.
#[track_caller]
fn channel(mcu: &mut Standalone, x: u32, paddr: u32, maddr: u32, count: u32, cfgr: u32) {
    set(mcu, at(x, reg::CPAR), paddr);
    set(mcu, at(x, reg::CMAR), maddr);
    set(mcu, at(x, reg::CNDTR), count);
    set(mcu, at(x, reg::CCR), cfgr | EN);
}

fn left(mcu: &mut Standalone, x: u32) -> u32 {
    read(mcu, at(x, reg::CNDTR))
}

/// The flags of channel `x` in DMA_INTFR.
fn flags(mcu: &mut Standalone, x: u32) -> u32 {
    read(mcu, DMA1 + reg::ISR) >> (4 * (x - 1)) & 0b1111
}

fn requested(mcu: &Standalone) -> Vec<u32> {
    let requests = mcu.chip.io.interrupts(mcu.cycles());
    (0..39).filter(|bit| requests.low() >> bit & 1 != 0).collect()
}

fn bytes_write(mcu: &mut Standalone, address: u32, bytes: &[u8]) {
    for (address, &byte) in (address..).zip(bytes) {
        mcu.write(address, Size::Byte, byte.into()).unwrap();
    }
}

fn bytes_read(mcu: &mut Standalone, address: u32, count: u32) -> Vec<u32> {
    (address..address + count).map(|address| mcu.read(address, Size::Byte).unwrap()).collect()
}

/// RM table 8-1: a narrower source is extended with zeros, and a wider one
/// gives its low bits. Each address goes up by its own size.
#[test]
fn memory_to_memory_transfers_convert_the_sizes() {
    let sizes = [(1, 0, 0), (2, P16, M16), (4, P32, M32)];
    for (from, psize, _) in sizes {
        for (to, _, msize) in sizes {
            let mut mcu = dma();
            let source: Vec<u8> = (1..=16).collect();
            bytes_write(&mut mcu, SOURCE, &source);
            channel(&mut mcu, 1, SOURCE, DESTINATION, 4, MEM2MEM | PINC | MINC | psize | msize);
            wait(&mut mcu, Time::from_us(10));
            let item = |item: usize| {
                let byte = move |byte: usize| if byte < from { item * from + byte + 1 } else { 0 };
                (0..to).map(move |b| byte(b) as u32)
            };
            let expected: Vec<u32> = (0..4).flat_map(item).collect();
            let moved = bytes_read(&mut mcu, DESTINATION, 4 * to as u32);
            assert_eq!(moved, expected, "{from} to {to} bytes");
        }
    }
}

/// RM table 8-2, for the requests of the timers and the USART: each is served
/// by its channel, and by no other.
#[test]
fn each_request_is_served_by_its_channel() {
    use timer::{CC1G, COMDE, COMG, TDE, TG, UDE, UG, ccde, ccg};
    let timers = [
        (TIM2, ccde(3), ccg(3), 1),
        (TIM1, ccde(1), CC1G, 2),
        (TIM2, UDE, UG, 2),
        (TIM1, ccde(2), ccg(2), 3),
        (TIM1, ccde(4), ccg(4), 4),
        (TIM1, TDE, TG, 4),
        (TIM1, COMDE, COMG, 4),
        (TIM1, UDE, UG, 5),
        (TIM2, ccde(1), CC1G, 5),
        (TIM1, ccde(3), ccg(3), 6),
        (TIM2, ccde(2), ccg(2), 7),
        (TIM2, ccde(4), ccg(4), 7),
    ];
    for (base, enable, event, serving) in timers {
        let mut mcu = dma();
        (1..=7).for_each(|x| channel(&mut mcu, x, SOURCE, DESTINATION, 5, 0));
        if base == TIM1 {
            // COMG is only valid with CCPC.
            set(&mut mcu, base + timer::reg::CR2, timer::CCPC);
        }
        set(&mut mcu, base + timer::reg::DIER, enable);
        wait(&mut mcu, Time::from_us(1));
        set(&mut mcu, base + timer::reg::EGR, event);
        wait(&mut mcu, Time::from_us(10));
        let left: Vec<u32> = (1..=7).map(|x| left(&mut mcu, x)).collect();
        let expected: Vec<u32> = (1..=7).map(|x| if x == serving { 4 } else { 5 }).collect();
        assert_eq!(left, expected, "{base:#x} {enable:#x}");
    }
}

/// RM table 8-2 and section 12.8: with DMAT channel 4 writes USART1's data
/// register each time that TXE is set.
#[test]
fn channel_4_sends_bytes_through_the_usart() {
    let mut mcu = dma();
    pins_set_up(&mut mcu, GPIOD, &[5], 0b1011);
    set(&mut mcu, USART1 + usart::reg::BRR, 160);
    set(&mut mcu, USART1 + usart::reg::CR3, usart::DMAT);
    set(&mut mcu, USART1 + usart::reg::CR1, usart::UE | usart::TE);
    wait(&mut mcu, Time::from_us(240));
    bytes_write(&mut mcu, SOURCE, &[0x55, 0x0F]);
    let start = mcu.now();
    channel(&mut mcu, 4, USART1 + usart::reg::DR, SOURCE, 2, DIR | MINC | TCIE);
    let mut line = 0;
    for bit in 0..20 {
        // The middle of the bit, some cycles after the write.
        let until = start + Time::from_us(20 * bit + 12);
        mcu.advance_to(until).unwrap();
        line |= u32::from(level(&mcu, "PD5") == Level::High) << bit;
    }
    assert_eq!(line, 1 << 19 | 0x0F << 11 | 1 << 9 | 0x55 << 1);
    assert_eq!((flags(&mut mcu, 4), requested(&mcu)), (GIF | TCIF | HTIF, vec![25]));
}

/// RM table 8-2 and section 12.8: with DMAR channel 5 reads each byte that
/// USART1 receives.
#[test]
fn channel_5_stores_what_the_usart_receives() {
    let mut mcu = dma();
    let sender = bench(&mut mcu, "PD6");
    mcu.drive(sender, Drive::High);
    set(&mut mcu, USART1 + usart::reg::BRR, 160);
    set(&mut mcu, USART1 + usart::reg::CR3, usart::DMAR);
    set(&mut mcu, USART1 + usart::reg::CR1, usart::UE | usart::RE);
    channel(&mut mcu, 5, USART1 + usart::reg::DR, DESTINATION, 3, MINC | CIRC);
    wait(&mut mcu, Time::from_us(20));
    for byte in [0x12_u32, 0x34, 0x56, 0x78] {
        for bit in 0..10 {
            let high = (1 << 9 | byte << 1) >> bit & 1 != 0;
            mcu.drive(sender, if high { Drive::High } else { Drive::Low });
            wait(&mut mcu, Time::from_us(20));
        }
    }
    // The fourth byte is over the first, in circular mode.
    assert_eq!(bytes_read(&mut mcu, DESTINATION, 3), [0x78, 0x34, 0x56]);
    assert_eq!(left(&mut mcu, 5), 2);
}

/// ch32fun's example dma_gpio: the updates of a timer move bytes to a port.
#[test]
fn a_timer_has_the_dma_write_bytes_to_a_port() {
    let mut mcu = dma();
    pins_set_up(&mut mcu, GPIOC, &[0], 0b0011);
    bytes_write(&mut mcu, SOURCE, &[1, 0, 1, 1]);
    channel(&mut mcu, 2, GPIOC + 0x0C, SOURCE, 4, DIR | MINC);
    set(&mut mcu, TIM2 + timer::reg::ARR, 79);
    set(&mut mcu, TIM2 + timer::reg::DIER, timer::UDE);
    set(&mut mcu, TIM2 + timer::reg::CR1, timer::CEN);
    let levels = (0..5).map(|_| {
        wait(&mut mcu, Time::from_us(5));
        let level = level(&mcu, "PC0");
        wait(&mut mcu, Time::from_us(5));
        level
    });
    let levels: Vec<Level> = levels.collect();
    assert_eq!(levels, [Level::Low, Level::High, Level::Low, Level::High, Level::High]);
}

/// RM section 8.2.1: HTIF, TCIF and TEIF request the channel's interrupt with
/// HTIE, TCIE and TEIE, and section 6.3 has them from 22 on. DMA_INTFCR clears
/// them, and CGIF all of a channel's.
#[test]
fn the_flags_request_the_interrupt_of_their_channel() {
    for x in 1..=7 {
        for (enable, flag) in [(HTIE, HTIF), (TCIE, TCIF)] {
            let mut mcu = dma();
            channel(&mut mcu, x, SOURCE, DESTINATION, 2, MEM2MEM | enable);
            wait(&mut mcu, Time::from_us(5));
            assert_eq!(flags(&mut mcu, x), GIF | HTIF | TCIF);
            assert_eq!(requested(&mcu), [21 + x]);
            set(&mut mcu, DMA1 + reg::IFCR, flag << (4 * (x - 1)));
            assert_eq!(requested(&mcu), []);
            assert_eq!(flags(&mut mcu, x), GIF | (HTIF | TCIF) & !flag);
            set(&mut mcu, DMA1 + reg::IFCR, GIF << (4 * (x - 1)));
            assert_eq!(flags(&mut mcu, x), 0);
        }
    }
}

/// RM section 8.2.1: "Reading and writing a reserved address area will generate
/// a DMA transfer error", which clears EN.
#[test]
fn a_reserved_address_is_a_transfer_error_that_disables_the_channel() {
    let mut mcu = dma();
    channel(&mut mcu, 3, 0x3000_0000, DESTINATION, 2, MEM2MEM | TEIE);
    wait(&mut mcu, Time::from_us(5));
    assert_eq!((flags(&mut mcu, 3), requested(&mcu)), (GIF | TEIF, vec![24]));
    assert_eq!(read(&mut mcu, at(3, reg::CCR)) & EN, 0);
}

/// RM section 8.2.1: PL picks the channel to serve first, and with the same PL
/// the lower number.
#[test]
fn the_arbiter_goes_by_pl_and_then_by_the_number() {
    for (pl, first) in [(0, 2), (0b01 << 12, 5)] {
        let mut mcu = dma();
        // Both serve updates, TIM1's on channel 5 and TIM2's on channel 2. A
        // copy on channel 1 keeps the bus until both request.
        channel(&mut mcu, 5, SOURCE, DESTINATION, 1, pl);
        channel(&mut mcu, 2, SOURCE, DESTINATION, 1, 0);
        channel(&mut mcu, 1, SOURCE, DESTINATION, 20, MEM2MEM | PL);
        for base in [TIM1, TIM2] {
            set(&mut mcu, base + timer::reg::DIER, timer::UDE);
        }
        set(&mut mcu, TIM1 + timer::reg::EGR, timer::UG);
        set(&mut mcu, TIM2 + timer::reg::EGR, timer::UG);
        while flags(&mut mcu, 2) == 0 && flags(&mut mcu, 5) == 0 {
            wait(&mut mcu, Time::from_ns(125));
        }
        assert_eq!(left(&mut mcu, 1), 0);
        let served = [2, 5].map(|x| flags(&mut mcu, x) != 0);
        assert_eq!(served, [2, 5].map(|x| x == first));
    }
}

/// RM section 8.2.1: the note on what is only written with the channel off, and
/// that memory-to-memory transfers have no circular mode. Section 8.3.3:
/// reserved bits.
#[test]
fn what_is_not_modelled_is_refused_by_name() {
    let mut mcu = dma();
    refused(&mut mcu, at(1, reg::CCR), 1 << 15, "reserved bit");
    refused(&mut mcu, at(1, reg::CCR), MEM2MEM | CIRC | EN, "MEM2MEM and CIRC");
    channel(&mut mcu, 5, SOURCE, DESTINATION, 3, 0);
    for (register, value) in [(reg::CNDTR, 4), (reg::CPAR, 0), (reg::CMAR, 0), (reg::CCR, EN | DIR)]
    {
        refused(&mut mcu, at(5, register), value, "while EN is set");
    }
    assert!(mcu.read(at(1, reg::CCR), Size::Byte).is_err());
}

/// RM section 8.3.2: bits 31:28 of DMA_INTFCR are reserved and read-only.
/// ch32fun's example dma_spi clears every flag with all ones.
#[test]
fn all_ones_clear_every_flag() {
    let mut mcu = dma();
    channel(&mut mcu, 1, SOURCE, DESTINATION, 1, MEM2MEM);
    wait(&mut mcu, Time::from_us(10));
    assert_ne!(flags(&mut mcu, 1), 0);
    set(&mut mcu, DMA1 + reg::IFCR, u32::MAX);
    assert_eq!(flags(&mut mcu, 1), 0);
    refused(&mut mcu, DMA1 + reg::IFCR, 1 << 28, "reserved");
}

/// RM section 3.4.6: DMA1EN in RCC_AHBPCENR enables the clock.
#[test]
fn a_dma_without_its_clock_is_a_fault() {
    let mut mcu = chip();
    refused(&mut mcu, at(1, reg::CCR), 0, "clock");
}
