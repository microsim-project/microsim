//! DMA tests against the PY32F030 Reference Manual V1.6 ("RM"), of what differs
//! from the STM32C0, whose tests cover the rest of the model.
//!
//! They run on a whole PY32F030 whose core sleeps while the test reads and
//! writes registers at chosen cycles, as a debugger would. USART1 sends on PA2
//! and receives on PA3 at 16 cycles per bit.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::dma::{CIRC, DIR, EN, HTIF, MEM2MEM, MINC, PINC, TCIE, TCIF, TEIF, reg};

use super::*;
use crate::py32f030::{Config, Standalone, device};
use crate::usart;

const DMA: u32 = 0x4002_0000;
const CFGR3: u32 = 0x4001_001C;
const USART1: u32 = 0x4001_3800;
const BIT: u64 = 16;
const SOURCE: u32 = 0x2000_0100;
const DESTINATION: u32 = 0x2000_0200;
/// Very high priority.
const PL: u32 = 0b11 << 12;

// RM section 10.1.3.
const USART1_TX: u32 = 0b00101;
const USART1_RX: u32 = 0b00110;

struct Bench {
    mcu: Standalone,
    /// A sender outside the chip, on PA3 (USART1_RX).
    sender: DriverId,
}

/// A PY32F030 sleeping in a WFI loop, with the DMA, SYSCFG, GPIOA and USART1
/// clocked and PA2 and PA3 on USART1. The sender holds PA3 high.
fn bench() -> Bench {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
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
    let pa3 = mcu.pad("PA3").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let sender = mcu.nets_mut().driver_add(pa3, bench, Electrical::PLACEHOLDER);
    mcu.drive(sender, Drive::High);
    let mut bench = Bench { mcu, sender };
    let ahbenr = bench.read(0x4002_1038);
    bench
        .set(0x4002_1038, ahbenr | 1) // RCC_AHBENR: DMA
        .set(0x4002_1034, 1) // RCC_IOPENR: GPIOA
        .set(0x4002_1040, 1 << 14 | 1) // RCC_APBENR2: USART1 and SYSCFG
        .set(0x5000_0020, 0x1100) // GPIOA_AFRL: PA2 and PA3 in AF1
        .set(0x5000_0000, 0xEBFF_FFAF); // GPIOA_MODER: PA2 and PA3 alternate
    bench
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    #[track_caller]
    fn set(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn read(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    /// Set channel `x` up to move `count` items, and write `ccr`.
    fn channel(&mut self, x: u32, cpar: u32, cmar: u32, count: u32, ccr: u32) -> &mut Self {
        let at = DMA + reg::STRIDE * (x - 1);
        self.set(at + reg::CPAR, cpar)
            .set(at + reg::CMAR, cmar)
            .set(at + reg::CNDTR, count)
            .set(at + reg::CCR, ccr)
    }

    /// Channel `x`'s flags, as DMA_ISR has them for channel 1.
    fn flags(&mut self, x: u32) -> u32 {
        self.read(DMA + reg::ISR) >> (4 * (x - 1)) & (TCIF | HTIF | TEIF)
    }

    fn ndt(&mut self, x: u32) -> u32 {
        self.read(DMA + reg::STRIDE * (x - 1) + reg::CNDTR)
    }

    /// BRR = 16, USART_CR3 with `cr3`, then UE with `cr1`.
    fn usart(&mut self, cr1: u32, cr3: u32) -> &mut Self {
        self.set(USART1 + usart::reg::BRR, 16)
            .set(USART1 + usart::reg::CR3, cr3)
            .set(USART1 + usart::reg::CR1, usart::UE | cr1)
    }

    /// Put a frame on PA3 from cycle `start`.
    fn send(&mut self, start: u64, byte: u8) {
        let levels =
            [false].into_iter().chain((0..8).map(|bit| byte >> bit & 1 != 0)).chain([true]);
        for (index, high) in (0..).zip(levels) {
            let time = self.mcu.time_of_cycle(start + index * BIT);
            self.mcu.driver_schedule(
                self.sender,
                if high { Drive::High } else { Drive::Low },
                time,
            );
        }
    }

    /// The bytes that USART1 sent on PA2 from cycle `start` on, back to back.
    fn sent(&self, start: u64, count: u64) -> Vec<u8> {
        let history = self.mcu.nets().history(self.mcu.pad("PA2").unwrap());
        let high = |cycle: u64| {
            let time = self.mcu.time_of_cycle(cycle);
            let index = history.partition_point(|&(changed, _)| changed <= time);
            u8::from(history[index - 1].1 == Level::High)
        };
        let middle = |frame: u64, bit: u64| start + (10 * frame + bit) * BIT + BIT / 2;
        let frames = (0..count).inspect(|&frame| {
            assert_eq!((high(middle(frame, 0)), high(middle(frame, 9))), (0, 1), "a frame");
        });
        frames.map(|n| (0..8).fold(0, |byte, bit| byte | high(middle(n, bit + 1)) << bit)).collect()
    }
}

/// RM section 26.3.10.1: data is loaded "to the USART_DR register whenever the
/// TXE bit is set". Section 11.3.7: any channel can serve USART1_TX.
///
/// The first frame starts after the idle frame, at cycle 260.
#[test]
fn every_channel_sends_a_block_through_the_usart() {
    for x in 1..=3 {
        let mut b = bench();
        b.set(SOURCE, u32::from_le_bytes(*b"PY32"));
        b.set(CFGR3, USART1_TX << (8 * (x - 1)));
        b.at(100).usart(usart::TE, usart::DMAT);
        b.channel(x, USART1 + usart::reg::DR, SOURCE, 4, DIR | MINC | EN);
        b.at(260 + 40 * BIT);
        assert_eq!(b.sent(260, 4), b"PY32", "channel {x}");
        assert_eq!((b.ndt(x), b.flags(x)), (0, TCIF | HTIF));
        assert_eq!(b.read(USART1 + usart::reg::SR) & usart::TC, usart::TC);
    }
}

/// RM section 26.3.10.2: "After each RXNE event, data will be read from this
/// address and transferred to memory." In circular mode the channel starts
/// again at the first address (section 11.3.3).
#[test]
fn a_circular_channel_takes_each_received_byte() {
    let mut b = bench();
    b.set(CFGR3, USART1_RX << 8);
    b.at(100).usart(usart::RE, usart::DMAR);
    b.channel(2, USART1 + usart::reg::DR, DESTINATION, 2, MINC | CIRC | TCIE | EN);
    for (index, byte) in (0..).zip([0xA3, 0x5C, 0x81]) {
        b.send(1000 + 200 * index, byte);
    }
    b.at(1380);
    assert_eq!((b.read(DESTINATION), b.ndt(2)), (0x5CA3, 2));
    // RM section 12.1.3: DMA channels 2 and 3 share position 10.
    assert_ne!(b.mcu.chip.io.interrupts(1380).low() & 1 << 10, 0);
    b.at(1600);
    assert_eq!((b.read(DESTINATION), b.ndt(2)), (0x5C81, 1));
    assert_eq!(b.read(USART1 + usart::reg::SR) & (usart::RXNE | usart::ORE), 0);
}

/// RM section 10.1.3: every channel's request is 0 after reset, the ADC's, so a
/// USART's requests reach none.
#[test]
fn no_channel_serves_a_usart_after_reset() {
    let mut b = bench();
    b.set(CFGR3, USART1_TX);
    b.mcu.reset(Reset::External).unwrap();
    assert_eq!(b.mcu.chip.shared::<microsim_stm32::Shared>().dma.lines, [Some(0); 3]);
}

/// RM section 11.3.3 has a channel serve "the peripheral connected on the
/// channel", and does not say what changing that does while it is enabled.
#[test]
fn an_enabled_channel_keeps_its_request() {
    let mut b = bench();
    b.set(CFGR3, USART1_TX);
    b.channel(1, USART1 + usart::reg::DR, SOURCE, 1, DIR | EN);
    b.set(CFGR3, USART1_TX | USART1_RX << 8);
    let fault = b.mcu.write(CFGR3, Size::Word, USART1_RX).unwrap_err().to_string();
    assert!(fault.contains("while it is enabled"), "{fault}");
}

/// RM section 11.3.6: "When the DMA_CNDTRx register is 1, the HTIFx bit will
/// not be set, and the TCIFx bit will be set when the transfer is complete."
#[test]
fn htif_does_not_rise_for_a_single_item() {
    for (count, flags) in [(1, TCIF), (2, TCIF | HTIF)] {
        let mut b = bench();
        b.at(100).channel(1, SOURCE, DESTINATION, count, MEM2MEM | EN).at(200);
        assert_eq!(b.flags(1), flags);
    }
}

/// RM section 11.3.2: the arbiter manages requests "based on their priority",
/// then by the lowest number. It has no exception for memory-to-memory
/// transfers, which request until their last item.
#[test]
fn a_memory_to_memory_transfer_holds_back_lower_channels() {
    for (first, second, ccr) in [(1, 2, 0), (3, 1, PL)] {
        let mut b = bench();
        let copy = MEM2MEM | PINC | MINC | EN;
        b.at(100).channel(first, SOURCE, DESTINATION, 8, copy | ccr);
        b.channel(second, SOURCE, DESTINATION + 0x40, 8, copy);
        let ends = (100..400).find(|&cycle| b.at(cycle).ndt(first) == 0).unwrap();
        assert_eq!(b.ndt(second), 8, "by cycle {ends}");
        assert_eq!(b.at(400).ndt(second), 0);
    }
}

/// RM section 11.3.5: a transfer error clears EN and sets TEIF. The manual has
/// nothing that keeps firmware from setting EN again.
#[test]
fn a_channel_can_be_enabled_again_after_a_transfer_error() {
    let mut b = bench();
    b.at(100).channel(1, 0x3000_0000, DESTINATION, 1, MEM2MEM | EN).at(200);
    assert_eq!((b.flags(1), b.read(DMA + reg::CCR)), (TEIF, MEM2MEM));
    b.channel(1, SOURCE, DESTINATION, 1, MEM2MEM | EN).at(300);
    assert_eq!((b.flags(1), b.ndt(1)), (TEIF | TCIF, 0));
}

/// RM section 10.1.3 has 27 requests, 10111 and those above 11011 reserved.
#[test]
fn the_requests_are_those_of_syscfg_cfgr3() {
    let known: Vec<_> = (0..32).filter(|number| requests(device()) >> number & 1 != 0).collect();
    assert_eq!(known, (0..=0b11011).filter(|&n| n != 0b10111).collect::<Vec<_>>());
}

/// A PY32F040 with its DMA and SYSCFG clocked, whose core sleeps in WFI.
fn f040() -> Standalone {
    let mut mcu = Standalone::new(Config::new(crate::py32f040::device()).skip_start_up()).unwrap();
    // A stack pointer, a reset vector, WFI and a branch back to it.
    let program = vec![0, 0x10, 0, 0x20, 9, 0, 0, 8, 0x30, 0xBF, 0xFD, 0xE7];
    mcu.load(&[microsim_loader::Segment { addr: 0x0800_0000, data: program }]).unwrap();
    let ahbenr = mcu.read(0x4002_1038, Size::Word).unwrap();
    mcu.write(0x4002_1038, Size::Word, ahbenr | 1).unwrap();
    mcu.write(0x4002_1040, Size::Word, 1).unwrap();
    mcu
}

/// Set channel `x` up to copy `count` words, and enable it with `ccr`.
fn copy(mcu: &mut Standalone, x: u32, from: u32, count: u32, ccr: u32) {
    let at = DMA + reg::STRIDE * (x - 1);
    let ccr = MEM2MEM | PINC | MINC | 0b10 << 8 | 0b10 << 10 | EN | ccr;
    for (register, value) in
        [(reg::CPAR, from), (reg::CMAR, DESTINATION), (reg::CNDTR, count), (reg::CCR, ccr)]
    {
        mcu.write(at + register, Size::Word, value).unwrap();
    }
}

/// PY32F040 Reference Manual V0.2 section 11.2: seven channels. Section 12.1.3:
/// channel 1 has position 9, channels 2 and 3 have 10, and 4 to 7 have 11.
#[test]
fn each_of_the_py32f040s_seven_channels_copies_and_interrupts() {
    for (x, irq) in (1..).zip([9, 10, 10, 11, 11, 11, 11]) {
        let mut mcu = f040();
        mcu.write(SOURCE, Size::Word, 0x1234_5678).unwrap();
        copy(&mut mcu, x, SOURCE, 1, TCIE);
        mcu.advance_to(Time::from_us(10)).unwrap();
        assert_eq!(mcu.read(DESTINATION, Size::Word), Ok(0x1234_5678), "channel {x}");
        let interrupts = mcu.chip.io.interrupts(mcu.cycles()).low() >> 9 & 0b111;
        assert_eq!(interrupts, 1 << (irq - 9), "channel {x}");
    }
}

/// PY32F040 Reference Manual V0.2 section 11.3.6: no HTIF for one item, and
/// otherwise at "(NDT - (NDT/2 (rounded) - 1))", 4 of 5 and 6 of 10, as TCIF
/// is at 1. So that is while the item moves that ends the half.
#[test]
fn the_py32f040s_htif_rises_after_half_of_the_items_rounded_down() {
    for (count, left) in [(1, None), (2, Some(1)), (3, Some(2)), (5, Some(3)), (10, Some(5))] {
        let mut mcu = f040();
        copy(&mut mcu, 7, SOURCE, count, 0);
        let start = mcu.cycles();
        let mut risen = None;
        for cycle in start..start + 100 {
            mcu.advance_to(mcu.time_of_cycle(cycle)).unwrap();
            let isr = mcu.read(DMA + reg::ISR, Size::Word).unwrap() >> 24;
            if risen.is_none() && isr & HTIF != 0 {
                risen = Some(mcu.read(DMA + reg::STRIDE * 6 + reg::CNDTR, Size::Word).unwrap());
            }
        }
        assert_eq!(risen, left, "{count} items");
        assert_ne!(mcu.read(DMA + reg::ISR, Size::Word).unwrap() >> 24 & TCIF, 0);
    }
}

/// No document says what a write to DMA_CCRx that clears EN does to the bits
/// that it changes at the same time. The model takes them, as the Rust crate
/// py32-hal stops a channel so. With EN still set they are a fault.
#[test]
fn a_write_that_disables_a_channel_may_change_its_other_bits() {
    let mut mcu = f040();
    let ccr = DMA + reg::STRIDE * 3 + reg::CCR;
    copy(&mut mcu, 4, SOURCE, 1, 0);
    mcu.advance_to(Time::from_us(10)).unwrap();
    let old = mcu.read(ccr, Size::Word).unwrap();
    assert_eq!(old & EN, EN);
    assert!(mcu.write(ccr, Size::Word, TCIE | EN).is_err());
    mcu.write(ccr, Size::Word, TCIE).unwrap();
    assert_eq!(mcu.read(ccr, Size::Word).unwrap(), TCIE);
}

/// PY32F040 Reference Manual V0.2 section 11.3.5: EN "cannot be set again by
/// software (channel x reactivated) until the TEIFx bit of the DMA_ISR register
/// is cleared".
#[test]
fn a_transfer_error_locks_the_py32f040s_channel_until_teif_is_cleared() {
    let mut mcu = f040();
    let ccr = DMA + reg::STRIDE * 3 + reg::CCR;
    copy(&mut mcu, 4, 0x3000_0000, 1, 0);
    mcu.advance_to(Time::from_us(10)).unwrap();
    assert_eq!(mcu.read(DMA + reg::ISR, Size::Word).unwrap() >> 12 & TEIF, TEIF);
    copy(&mut mcu, 4, SOURCE, 1, 0);
    assert_eq!(mcu.read(ccr, Size::Word).unwrap() & EN, 0);
    mcu.write(DMA + reg::IFCR, Size::Word, TEIF << 12).unwrap();
    copy(&mut mcu, 4, SOURCE, 1, 0);
    assert_eq!(mcu.read(ccr, Size::Word).unwrap() & EN, EN);
}

/// PY32F040 Reference Manual V0.2 section 10.1.3: 49 and those above 50 are
/// reserved, and 1 and 2 in table 11-3 too. On the PY32F07x those two are the
/// DAC's and 49 is the USB device's (PY32F07X Reference Manual V0.2 section
/// 11.1.3). 0x3F is there after reset.
#[test]
fn the_py32f040s_requests_are_those_of_syscfg_cfgr3() {
    for (has, reserved) in [(false, &[1, 2, 49][..]), (true, &[])] {
        let known: Vec<_> =
            (0..64).filter(|&number| f040_request(number, has, has) == Ok(Some(number))).collect();
        let expected: Vec<_> = (0..=50).filter(|number| !reserved.contains(number)).collect();
        assert_eq!(known, expected);
        assert_eq!(f040_request(0x3F, has, has), Ok(None));
    }
    // The first and last of runs that the table lists in order.
    for (number, request) in [(3, ("SPI1", "RX")), (8, ("USART1", "TX")), (25, ("TIM1", "UP"))]
        .into_iter()
        .chain([(31, ("TIM2", "TRGI")), (38, ("TIM6", "UP")), (48, ("TIM17", "UP"))])
    {
        assert_eq!(F040_REQUESTS[number], Some(request), "{number}");
    }
}

/// PY32F031 Reference Manual V0.6 section 10.1.3: 0 to 100000 are requests, and
/// 111111 is what the fields have after reset. The others are reserved.
#[test]
fn the_py32f031s_requests_are_those_of_its_syscfg_cfgr3() {
    assert!((0..=0b10_0000).all(|number| f031_request(number) == Ok(Some(number))));
    assert!((0b10_0001..0b11_1111).all(|number| f031_request(number).is_err()));
    assert_eq!(f031_request(0b11_1111), Ok(None));
}
