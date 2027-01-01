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

// ---- the PY32F032 ----

const CCCFGR: u32 = 0x18;
// The PY32F032's DMA_CCRx: PY32F032 Reference Manual (Chinese) V0.3 section
// 11.4.3.
mod f032_ccr {
    pub const TCIE: u32 = 1 << 1;
    pub const BTCIE: u32 = 1 << 2;
    pub const HBTIE: u32 = 1 << 3;
    pub const TEIE: u32 = 1 << 4;
    pub const DIR: u32 = 1 << 5;
    pub const CIRC: u32 = 1 << 6;
    pub const TRANST: u32 = 1 << 7;
    pub const PINC: u32 = 1 << 8;
    pub const PDEC: u32 = 2 << 8;
    pub const MINC: u32 = 1 << 10;
    pub const MDEC: u32 = 2 << 10;
    pub const PL: u32 = 1 << 16;
    pub const MEM2MEM: u32 = 1 << 19;
    pub const PNORLD: u32 = 1 << 20;
    pub const MNORLD: u32 = 1 << 21;
    pub const BTCSUSP: u32 = 1 << 22;
    pub const M2MARB: u32 = 1 << 23;
}
use f032_ccr as ccr;

// Its flags for channel 1, section 11.4.1.
const ALL_DONE: u32 = 1 << 0;
const BLOCK_DONE: u32 = 1 << 1;
const HALF_DONE: u32 = 1 << 2;
const FAILED: u32 = 1 << 3;

/// A PY32F032 with its DMA and SYSCFG clocked, whose core sleeps, and with the
/// bytes 1 to 16 at [`SOURCE`].
fn f032() -> Standalone {
    let mut mcu = Standalone::new(Config::new(crate::py32f032::device()).skip_start_up()).unwrap();
    let program = vec![0, 0x10, 0, 0x20, 9, 0, 0, 8, 0x30, 0xBF, 0xFD, 0xE7];
    mcu.load(&[microsim_loader::Segment { addr: 0x0800_0000, data: program }]).unwrap();
    let ahbenr = mcu.read(0x4002_1038, Size::Word).unwrap();
    mcu.write(0x4002_1038, Size::Word, ahbenr | 1).unwrap();
    mcu.write(0x4002_1040, Size::Word, 1).unwrap();
    for n in 0..16 {
        mcu.write(SOURCE + n, Size::Byte, n + 1).unwrap();
        mcu.write(DESTINATION + n, Size::Byte, 0).unwrap();
    }
    mcu
}

/// Set channel `x` up for blocks of `ndt` bytes from `from` to `to`, as
/// DMA_CCCFGRx has `cccfgr`, and enable it with `ccr`.
fn blocks(mcu: &mut Standalone, x: u32, [from, to]: [u32; 2], [ndt, cccfgr]: [u32; 2], ccr: u32) {
    let at = DMA + reg::STRIDE * (x - 1);
    for (register, value) in [
        (reg::CPAR, from),
        (reg::CMAR, to),
        (reg::CNDTR, ndt),
        (CCCFGR, cccfgr),
        (reg::CCR, ccr),
        (reg::CCR, ccr | EN),
    ] {
        mcu.write(at + register, Size::Word, value).unwrap();
    }
}

/// The same for channel 1 from memory to memory, until it has long ended.
/// Returns the 16 bytes at [`DESTINATION`].
fn copied(mcu: &mut Standalone, ends: [u32; 2], counts: [u32; 2], bits: u32) -> [u8; 16] {
    blocks(mcu, 1, ends, counts, ccr::MEM2MEM | bits);
    mcu.advance_to(mcu.now() + Time::from_us(50)).unwrap();
    std::array::from_fn(|n| mcu.read(DESTINATION + n as u32, Size::Byte).unwrap() as u8)
}

fn channel_1(mcu: &mut Standalone, offset: u32) -> u32 {
    mcu.read(DMA + offset, Size::Word).unwrap()
}

/// PY32F032 Reference Manual (Chinese) V0.3 sections 11.4.1 and 11.4.3: after
/// the last block HBTIF, BTCIF and TCIF are set, and hardware clears EN.
/// Section 11.4.4: DMA_CNDTRx is 0 then.
#[test]
fn a_single_block_sets_the_three_flags_and_clears_en() {
    let mut mcu = f032();
    let bytes = copied(&mut mcu, [SOURCE, DESTINATION], [4, 0], ccr::PINC | ccr::MINC);
    assert_eq!(bytes[..5], [1, 2, 3, 4, 0]);
    assert_eq!(channel_1(&mut mcu, reg::ISR), ALL_DONE | BLOCK_DONE | HALF_DONE);
    assert_eq!(channel_1(&mut mcu, reg::CCR), ccr::MEM2MEM | ccr::PINC | ccr::MINC);
    assert_eq!(channel_1(&mut mcu, reg::CNDTR), 0);
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 11.4.2: each bit of
/// DMA_IFCR clears one flag, where the PY32F030's lowest clears them all.
#[test]
fn each_bit_of_the_py32f032s_dma_ifcr_clears_one_flag() {
    let mut mcu = f032();
    copied(&mut mcu, [SOURCE, DESTINATION], [4, 0], ccr::PINC | ccr::MINC);
    for (clear, left) in
        [(ALL_DONE, BLOCK_DONE | HALF_DONE), (HALF_DONE, BLOCK_DONE), (BLOCK_DONE, 0)]
    {
        mcu.write(DMA + reg::IFCR, Size::Word, clear).unwrap();
        assert_eq!(channel_1(&mut mcu, reg::ISR), left);
    }
}

/// PY32F032 Reference Manual (Chinese) V0.3 table 11-2: the interrupts of the
/// flags have an enable each. The note below it: HBTIF is not set with
/// DMA_CNDTRx at 1. Section 12.1.3: channels 1 to 3 have positions 9 to 11.
#[test]
fn each_flag_of_the_py32f032s_channels_has_its_enable() {
    for x in 1..=3 {
        for (enable, count, from, requests) in [
            (0, 4, SOURCE, false),
            (ccr::TCIE, 4, SOURCE, true),
            (ccr::BTCIE, 4, SOURCE, true),
            (ccr::HBTIE, 4, SOURCE, true),
            (ccr::HBTIE, 1, SOURCE, false),
            (ccr::TEIE, 4, SOURCE, false),
            (ccr::TEIE, 4, 0x3000_0000, true),
            (ccr::TCIE | ccr::BTCIE | ccr::HBTIE, 4, 0x3000_0000, false),
        ] {
            let mut mcu = f032();
            let bits = ccr::MEM2MEM | ccr::PINC | ccr::MINC | enable;
            blocks(&mut mcu, x, [from, DESTINATION], [count, 0], bits);
            mcu.advance_to(Time::from_us(50)).unwrap();
            let expected = if requests { 1 << (x - 1) } else { 0 };
            let requested = mcu.chip.io.interrupts(mcu.cycles()).low() >> 9 & 0b111;
            assert_eq!(requested, expected, "channel {x}, {enable:#x}, {count}, {from:#x}");
        }
    }
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 11.3.5.3: with NBT blocks
/// of NDT items and then NDTL, "NDT * NBT + NDTL" items move (section 11.4.7).
/// TCIF is set after the last alone, and DMA_CCCFGRx counts down.
#[test]
fn a_finite_circular_transfer_moves_nbt_blocks_and_the_ndtl_items() {
    let bits = ccr::CIRC | ccr::M2MARB | ccr::PINC | ccr::MINC | ccr::PNORLD | ccr::MNORLD;
    for (ndt, nbt, ndtl) in [(4, 2, 3), (3, 4, 0), (2, 1, 1), (5, 1, 0)] {
        let mut mcu = f032();
        let counts = [ndt, ndtl << 16 | nbt];
        let bytes = copied(&mut mcu, [SOURCE, DESTINATION], counts, bits);
        let all = (ndt * nbt + ndtl) as u8;
        let expected = std::array::from_fn(|n| if n < all.into() { n as u8 + 1 } else { 0 });
        assert_eq!(bytes, expected, "{ndt}, {nbt}, {ndtl}");
        assert_eq!(channel_1(&mut mcu, reg::ISR) & (ALL_DONE | BLOCK_DONE), 0b11);
        assert_eq!(channel_1(&mut mcu, reg::CCR) & EN, 0);
        assert_eq!(channel_1(&mut mcu, CCCFGR), 0);
    }
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 11.4.3: with PNORLD and
/// MNORLD at 0, the addresses start again with each block, and at 1 they go on.
#[test]
fn each_address_starts_again_or_goes_on_with_a_block() {
    let bits = ccr::CIRC | ccr::M2MARB | ccr::PINC | ccr::MINC;
    for (keeps, expected) in [
        (0, [1, 2, 0, 0, 0, 0]),
        (ccr::PNORLD, [5, 6, 0, 0, 0, 0]),
        (ccr::MNORLD, [1, 2, 1, 2, 1, 2]),
        (ccr::PNORLD | ccr::MNORLD, [1, 2, 3, 4, 5, 6]),
    ] {
        let mut mcu = f032();
        let bytes = copied(&mut mcu, [SOURCE, DESTINATION], [2, 3], bits | keeps);
        assert_eq!(bytes[..6], expected, "{keeps:#x}");
    }
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 11.4.3: PINC and MINC at 10
/// have the address go down.
#[test]
fn an_address_can_go_down() {
    let ends = [SOURCE + 3, DESTINATION];
    let bytes = copied(&mut f032(), ends, [4, 0], ccr::PDEC | ccr::MINC);
    assert_eq!(bytes[..5], [4, 3, 2, 1, 0]);
    let ends = [SOURCE, DESTINATION + 3];
    let bytes = copied(&mut f032(), ends, [4, 0], ccr::PINC | ccr::MDEC);
    assert_eq!(bytes[..5], [4, 3, 2, 1, 0]);
    // Words go down by four, from the memory to the peripheral's address.
    let words = 2 << 12 | 2 << 14;
    let ends = [DESTINATION + 4, SOURCE];
    let bytes = copied(&mut f032(), ends, [2, 0], words | ccr::DIR | ccr::PDEC | ccr::MINC);
    assert_eq!(bytes[..9], [5, 6, 7, 8, 1, 2, 3, 4, 0]);
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 11.3.5.3: with NBT at 0 a
/// circular transfer has no end, and EN stays. BTCIF is set after each block.
#[test]
fn a_circular_transfer_without_nbt_goes_on() {
    let mut mcu = f032();
    let bits = ccr::CIRC | ccr::M2MARB | ccr::PINC | ccr::MINC;
    copied(&mut mcu, [SOURCE, DESTINATION], [4, 0], bits);
    for _ in 0..3 {
        assert_eq!(channel_1(&mut mcu, reg::ISR), BLOCK_DONE | HALF_DONE);
        assert_eq!(channel_1(&mut mcu, reg::CCR) & EN, EN);
        mcu.write(DMA + reg::IFCR, Size::Word, 0xF).unwrap();
        mcu.advance_to(mcu.now() + Time::from_us(20)).unwrap();
    }
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 11.3.5.6: with BTCSUSP the
/// channel stops after a block, and goes on once software clears BTCIF.
#[test]
fn btcsusp_has_a_channel_wait_until_btcif_is_cleared() {
    let mut mcu = f032();
    let bits = ccr::CIRC | ccr::M2MARB | ccr::PINC | ccr::MINC | ccr::PNORLD | ccr::MNORLD;
    let bits = bits | ccr::BTCSUSP | ccr::BTCIE;
    let mut bytes = copied(&mut mcu, [SOURCE, DESTINATION], [2, 3], bits);
    for done in [2, 4, 6] {
        let moved = bytes.iter().filter(|&&byte| byte != 0).count();
        assert_eq!(moved, done);
        let ended = channel_1(&mut mcu, reg::ISR) & ALL_DONE != 0;
        assert_eq!(ended, done == 6);
        mcu.write(DMA + reg::IFCR, Size::Word, BLOCK_DONE).unwrap();
        mcu.advance_to(mcu.now() + Time::from_us(50)).unwrap();
        bytes =
            std::array::from_fn(|n| mcu.read(DESTINATION + n as u32, Size::Byte).unwrap() as u8);
    }
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 11.3.5.4: a
/// memory-to-memory transfer keeps the bus until its end, or with M2MARB has
/// the arbiter choose after each item. Section 11.3.4: by priority, here
/// channel 1's.
#[test]
fn m2marb_lets_a_channel_of_higher_priority_in() {
    for (arbitrates, comes_first) in [(0, false), (ccr::M2MARB, true)] {
        let mut mcu = f032();
        let bits = ccr::MEM2MEM | ccr::PINC | ccr::MINC;
        blocks(&mut mcu, 2, [SOURCE, DESTINATION], [16, 0], bits | arbitrates);
        mcu.advance_to(mcu.now() + Time::from_us(2)).unwrap();
        assert_ne!(mcu.read(DMA + reg::STRIDE + reg::CNDTR, Size::Word), Ok(0));
        blocks(&mut mcu, 1, [SOURCE, DESTINATION + 16], [1, 0], bits | ccr::PL);
        let mut order = Vec::new();
        for _ in 0..400 {
            mcu.advance_to(mcu.time_of_cycle(mcu.cycles() + 1)).unwrap();
            let isr = channel_1(&mut mcu, reg::ISR);
            for (channel, flag) in [(1, ALL_DONE), (2, ALL_DONE << 4)] {
                if isr & flag != 0 && !order.contains(&channel) {
                    order.push(channel);
                }
            }
        }
        assert_eq!(order, if comes_first { [1, 2] } else { [2, 1] });
    }
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 11.4.3: "in an invalid
/// configuration, such as NDT at 0 with EN at 1, hardware clears EN".
#[test]
fn hardware_clears_en_with_nothing_to_transfer() {
    let mut mcu = f032();
    copied(&mut mcu, [SOURCE, DESTINATION], [0, 0], 0);
    assert_eq!(channel_1(&mut mcu, reg::CCR), ccr::MEM2MEM);
    assert_eq!(channel_1(&mut mcu, reg::ISR), 0);
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 11.3.6: an access to a
/// reserved address clears EN and sets TEIF.
#[test]
fn a_transfer_error_disables_the_py32f032s_channel() {
    let mut mcu = f032();
    copied(&mut mcu, [0x3000_0000, DESTINATION], [4, 0], 0);
    assert_eq!(channel_1(&mut mcu, reg::ISR), FAILED);
    assert_eq!(channel_1(&mut mcu, reg::CCR) & EN, 0);
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 11.4: what is reserved,
/// what only changes with EN at 0, and section 11.3.5.4: a memory-to-memory
/// transfer without M2MARB cannot be circular.
#[test]
fn reserved_settings_of_the_py32f032s_dma_are_refused() {
    let refused = |mcu: &mut Standalone, offset, value| {
        mcu.write(DMA + offset, Size::Word, value).unwrap_err().to_string()
    };
    for (offset, value) in [
        (reg::CCR, 1 << 24),
        (reg::CCR, 0b011 << 16),
        (reg::CCR, 0b11 << 8),
        (reg::CCR, 0b11 << 10),
        (reg::CCR, 0b11 << 12),
        (reg::CCR, 0b11 << 14),
        (CCCFGR, 1 << 8),
        (reg::CNDTR, 1 << 16),
    ] {
        let text = refused(&mut f032(), offset, value);
        assert!(text.contains("reserved"), "{offset:#x} {value:#x}: {text}");
    }
    let mut mcu = f032();
    blocks(&mut mcu, 1, [SOURCE, DESTINATION], [2, 0], ccr::CIRC | ccr::MEM2MEM | ccr::M2MARB);
    for (offset, value) in [(reg::CNDTR, 9), (CCCFGR, 2), (reg::CPAR, 0), (reg::CMAR, 0)] {
        assert!(refused(&mut mcu, offset, value).contains("while EN is set"), "{offset:#x}");
    }
    let mut mcu = f032();
    mcu.write(DMA + reg::CNDTR, Size::Word, 2).unwrap();
    let text = refused(&mut mcu, reg::CCR, ccr::CIRC | ccr::MEM2MEM | EN);
    assert!(text.contains("both MEM2MEM and CIRC"), "{text}");
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 10.1.3: the requests by
/// their numbers, 0x3F for none, and the others reserved.
#[test]
fn the_py32f032s_requests_are_those_of_its_syscfg_cfgr3() {
    let reserved = [0x01, 0x02, 0x09, 0x0A, 0x11, 0x12]
        .into_iter()
        .chain(0x1A..=0x1F)
        .chain(0x26..=0x2C)
        .chain(0x31..=0x3E);
    let reserved: Vec<u32> = reserved.collect();
    for number in 0..0x3F {
        let expected = if reserved.contains(&number) { Err(()) } else { Ok(Some(number)) };
        assert_eq!(f032_request(number), expected, "{number:#x}");
    }
    assert_eq!(f032_request(0x3F), Ok(None));
    for (number, (peripheral, request)) in
        [(4, ("SPI1", "TX")), (0x10, ("I2C1", "TX")), (0x18, ("TIM1", "TRGI"))]
    {
        assert_eq!(f032_request_number(peripheral, request), number);
    }
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 11.4.3, TRANST, bit 7: with
/// it set a request moves a block, and without one item. The requests are
/// TIM1's updates, number 0x19 in section 10.1.3.
#[test]
fn a_bulk_request_moves_a_whole_block() {
    const TIM1: u32 = 0x4001_2C00;
    for (transfer, moved) in [(ccr::TRANST, 4), (0, 1)] {
        let mut mcu = f032();
        for (at, value) in [
            (0x4002_1040, 1 | 1 << 11), // RCC_APBENR2: SYSCFG and TIM1
            (0x4001_0008, 0x3F_3F19),   // SYSCFG_CFGR3: DMA1_MAP
            (TIM1 + 0x0C, 1 << 8),      // TIM1_DIER: UDE
        ] {
            mcu.write(at, Size::Word, value).unwrap();
        }
        let bits = ccr::DIR | ccr::PINC | ccr::MINC | ccr::MNORLD | ccr::PNORLD | ccr::CIRC;
        blocks(&mut mcu, 1, [DESTINATION, SOURCE], [4, 2], bits | transfer);
        for requests in 1..=2 {
            mcu.write(TIM1 + 0x14, Size::Word, 1).unwrap(); // TIM1_EGR: UG
            mcu.advance_to(mcu.now() + Time::from_us(20)).unwrap();
            let bytes =
                (0..16).map(|n| mcu.read(DESTINATION + n, Size::Byte).unwrap()).collect::<Vec<_>>();
            let found = bytes.iter().filter(|&&byte| byte != 0).count();
            assert_eq!(found, requests * moved, "{transfer:#x}");
        }
    }
}

// ---- the PY32L090 ----

/// A PY32L090 with its DMA clocked, whose core sleeps, and with the bytes 1 to
/// 16 at [`SOURCE`].
fn l090() -> Standalone {
    let mut mcu = Standalone::new(Config::new(crate::py32l090::device()).skip_start_up()).unwrap();
    let program = vec![0, 0x10, 0, 0x20, 9, 0, 0, 8, 0x30, 0xBF, 0xFD, 0xE7];
    mcu.load(&[microsim_loader::Segment { addr: 0x0800_0000, data: program }]).unwrap();
    let ahbenr = mcu.read(0x4002_1038, Size::Word).unwrap();
    mcu.write(0x4002_1038, Size::Word, ahbenr | 1).unwrap();
    for n in 0..16 {
        mcu.write(SOURCE + n, Size::Byte, n + 1).unwrap();
    }
    mcu
}

/// PY32L090 Reference Manual (Chinese) V0.2 sections 9.5.1, 9.5.7 and 10.1.3:
/// seven channels 0x14 apart with four flags each, TCIF the lowest, and the
/// interrupts 9 to 11 for channel 1, channels 2 and 3, and the others.
#[test]
fn each_of_the_py32l090s_seven_channels_copies_blocks_and_interrupts() {
    for (x, irq) in [(1, 9), (2, 10), (3, 10), (4, 11), (5, 11), (6, 11), (7, 11)] {
        let mut mcu = l090();
        let bits = ccr::MEM2MEM | ccr::M2MARB | ccr::CIRC | ccr::PINC | ccr::MINC | 1 << 1;
        // Three blocks of four bytes, and two more.
        blocks(&mut mcu, x, [SOURCE, DESTINATION], [4, 2 << 16 | 3], bits);
        mcu.advance_to(mcu.now() + Time::from_us(50)).unwrap();
        let flags = (ALL_DONE | BLOCK_DONE | HALF_DONE) << (4 * (x - 1));
        assert_eq!(mcu.read(DMA + reg::ISR, Size::Word), Ok(flags), "channel {x}");
        assert_eq!(mcu.chip.io.interrupts(mcu.cycles()).low(), 1 << irq, "channel {x}");
        mcu.write(DMA + reg::IFCR, Size::Word, flags).unwrap();
        assert_eq!(mcu.read(DMA + reg::ISR, Size::Word), Ok(0), "channel {x}");
        // Each block starts again at the first address.
        let bytes = [0, 1, 2, 3].map(|n| mcu.read(DESTINATION + n, Size::Byte).unwrap());
        assert_eq!(bytes, [1, 2, 3, 4], "channel {x}");
    }
}

/// PY32L090 Reference Manual (Chinese) V0.2 section 9.3.4: PL has the
/// priorities 0 to 6, the higher first, and of two channels at one level the
/// one with the lower number. Section 9.5.3: 7 is reserved.
#[test]
fn the_py32l090s_channels_have_seven_priorities() {
    let bits = ccr::MEM2MEM | ccr::M2MARB | ccr::PINC | ccr::MINC;
    for (priorities, first) in [([5, 6], 7), ([6, 5], 2), ([3, 4], 7), ([4, 4], 2), ([0, 3], 7)] {
        let mut mcu = l090();
        for (x, priority) in [2, 7].into_iter().zip(priorities) {
            let to = DESTINATION + 16 * x;
            blocks(&mut mcu, x, [SOURCE, to], [16, 0], bits | priority << 16);
        }
        let flags = [(2, ALL_DONE << 4), (7, ALL_DONE << 24)];
        let done = (0..400).find_map(|_| {
            mcu.advance_to(mcu.time_of_cycle(mcu.cycles() + 1)).unwrap();
            let isr = mcu.read(DMA + reg::ISR, Size::Word).unwrap();
            flags.iter().find(|(_, flag)| isr & flag != 0).map(|(x, _)| *x)
        });
        assert_eq!(done, Some(first), "{priorities:?}");
    }
    let text = l090().write(DMA + reg::CCR, Size::Word, 7 << 16).unwrap_err().to_string();
    assert!(text.contains("reserved"), "{text}");
}

/// PY32L090 Reference Manual (Chinese) V0.2 section 8.1.3: the requests by
/// their numbers, 0x3F for none, and the others reserved.
#[test]
fn the_py32l090s_requests_are_those_of_its_syscfg_cfgr3() {
    for number in 0..0x3F {
        let reserved = matches!(number, 0x02 | 0x31 | 0x3B..);
        let expected = if reserved { Err(()) } else { Ok(Some(number)) };
        assert_eq!(l090_request(number), expected, "{number:#x}");
    }
    assert_eq!(l090_request(0x3F), Ok(None));
}
