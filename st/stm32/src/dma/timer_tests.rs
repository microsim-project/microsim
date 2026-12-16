//! DMA tests with the timers making the requests, on a whole STM32C031 whose
//! core sleeps while the test reads and writes registers at chosen cycles.
//!
//! The timers count at HCLK: PSC 0, and an APB prescaler of 1. Their requests
//! reach the DMA through the DMAMUX on the lines of RM0490 rev 6 table 49.
//! A request raised at cycle e is granted, and so acknowledged, at e. The
//! channel reads at e + 2, and writes to SRAM at e + 4 or to a timer's
//! register at e + 4 and e + 5 (AN2548 rev 9 sections 5.1.1 and 5.1.2).

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::sim::Stop;
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32c031::{Config, StartUp, device};
use crate::timer::{self, CC1G, CCDS, CEN, UDE, UG, UIF, URS, ccde};

const DMA: u32 = 0x4002_0000;
const DMAMUX: u32 = 0x4002_0800;
const TIM1: u32 = 0x4001_2C00;
const TIM3: u32 = 0x4000_0400;
const TIM16: u32 = 0x4001_4400;
const TIM17: u32 = 0x4001_4800;
/// RM0490 rev 6 table 49.
const TIM3_CH1: u32 = 32;
const TIM3_UP: u32 = 37;

const SOURCE: u32 = 0x2000_0100;
const DESTINATION: u32 = 0x2000_0200;

/// Half-words, through DMA_CMARx and DMA_CPARx.
const HALVES: u32 = 1 << 10 | 1 << 8;

fn at_channel(x: u32, register: u32) -> u32 {
    register + reg::STRIDE * (x - 1)
}

struct Bench {
    mcu: Standalone,
}

/// A C031 sleeping in a WFI loop, with DMA1, TIM1, TIM3, TIM16 and TIM17
/// clocked.
fn bench() -> Bench {
    let config = Config::new(device()).start_up(StartUp::Skip);
    let mut mcu = crate::Standalone::new(config).unwrap();
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
    );
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    let w =
        |mcu: &mut Standalone, addr: u32, value: u32| mcu.write(addr, Size::Word, value).unwrap();
    w(&mut mcu, 0x4002_1038, 1 | 1 << 8); // AHBENR: DMA1, and FLASH as after reset
    w(&mut mcu, 0x4002_103C, 1 << 1); // APBENR1: TIM3
    w(&mut mcu, 0x4002_1040, 1 << 11 | 1 << 17 | 1 << 18); // APBENR2: TIM1, TIM16, TIM17
    Bench { mcu }
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.run_to(time), Ok(Stop::Deadline));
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

    fn ndt(&mut self, x: u32) -> u32 {
        self.read(DMA + at_channel(x, reg::CNDTR))
    }

    fn halves(&mut self, addr: u32, count: u32) -> Vec<u32> {
        (0..count).map(|i| self.mcu.read(addr + 2 * i, Size::Half).unwrap()).collect()
    }

    fn fill(&mut self, addr: u32, halves: &[u16]) -> &mut Self {
        for (i, &half) in (0..).zip(halves) {
            self.mcu.write(addr + 2 * i, Size::Half, half.into()).unwrap();
        }
        self
    }

    /// Route request line `line` to channel `x` through the DMAMUX, and set
    /// the channel up to move `count` items between `peripheral` and
    /// `memory`, then enable it with `ccr`.
    fn channel(&mut self, x: u32, line: u32, peripheral: u32, memory: u32, count: u32, ccr: u32) {
        self.set(DMAMUX + 4 * (x - 1), line)
            .set(DMA + at_channel(x, reg::CPAR), peripheral)
            .set(DMA + at_channel(x, reg::CMAR), memory)
            .set(DMA + at_channel(x, reg::CNDTR), count)
            .set(DMA + at_channel(x, reg::CCR), ccr | EN);
    }

    /// Step until `flag` is set in TIM3_SR, and return the first cycle at
    /// which it reads so.
    fn until(&mut self, flag: u32) -> u64 {
        for _ in 0..10_000 {
            if self.read(TIM3 + timer::reg::SR) & flag != 0 {
                return self.mcu.cycles();
            }
            let next = self.mcu.cycles() + 1;
            self.at(next);
        }
        panic!("TIM3_SR never has {flag:#x}");
    }
}

/// With UDE, each update event requests the DMA, which writes the next value
/// to TIM3_CCR1 four cycles later. The request is released when the DMA
/// grants it, so the channel waits for the next update event.
///
/// RM0490 rev 6 section 18.4.4, UDE: "Update DMA request enable". Section
/// 11.4.3: "The peripheral releases its request as soon as it gets the
/// acknowledge from the DMA controller."
#[test]
fn each_update_event_requests_a_transfer() {
    let mut b = bench();
    b.fill(SOURCE, &[100, 200, 300]);
    b.set(TIM3 + timer::reg::ARR, 9).set(TIM3 + timer::reg::DIER, UDE);
    b.channel(1, TIM3_UP, TIM3 + timer::reg::CCR1, SOURCE, 3, DIR | MINC | HALVES);
    b.at(100).set(TIM3 + timer::reg::CR1, CEN);
    let update = b.until(UIF);
    assert_eq!(b.at(update + 3).read(TIM3 + timer::reg::CCR1), 0);
    assert_eq!(b.at(update + 4).read(TIM3 + timer::reg::CCR1), 100);
    assert_eq!(b.at(update + 13).ndt(1), 2, "nothing more until the next update event");
    assert_eq!(b.at(update + 14).read(TIM3 + timer::reg::CCR1), 200);
    assert_eq!(b.at(update + 24).read(TIM3 + timer::reg::CCR1), 300);
    assert_eq!(b.ndt(1), 0);
}

/// With CC1DE, the compare event of channel 1 requests the DMA, which reads
/// TIM3_CNT two cycles later: CCR1 + 2. With CCDS, the update event requests
/// it instead, and the DMA reads 2 after the counter wrapped to 0.
///
/// RM0490 rev 6 section 18.4.2, CCDS: "0: CCx DMA request sent when CCx event
/// occurs", "1: CCx DMA requests sent when update event occurs".
#[test]
fn ccds_chooses_the_event_of_a_channels_request() {
    for (cr2, read) in [(0, 7), (CCDS, 2)] {
        let mut b = bench();
        b.set(TIM3 + timer::reg::ARR, 9).set(TIM3 + timer::reg::CCR1, 5);
        b.set(TIM3 + timer::reg::CR2, cr2).set(TIM3 + timer::reg::DIER, ccde(1));
        b.channel(1, TIM3_CH1, TIM3 + timer::reg::CNT, DESTINATION, 2, MINC | HALVES);
        b.at(100).set(TIM3 + timer::reg::CR1, CEN);
        b.at(200);
        assert_eq!(b.halves(DESTINATION, 2), [read, read], "CCDS {cr2:#x}");
        assert_eq!(b.ndt(1), 0);
    }
}

/// UG is an update event, and requests the DMA with UDE, unless URS is set.
/// CC1G is a compare event, and requests it with CC1DE.
///
/// RM0490 rev 6 section 18.4.1, URS: "1: Only counter overflow/underflow
/// generates an update interrupt or DMA request if enabled." Section 18.4.6,
/// CC1G: "CC1IF flag is set, Corresponding interrupt or DMA request is sent if
/// enabled."
#[test]
fn ug_and_ccxg_request_the_dma() {
    let mut b = bench();
    b.set(TIM3 + timer::reg::DIER, UDE).set(TIM3 + timer::reg::CR1, URS);
    b.channel(1, TIM3_UP, TIM3 + timer::reg::CNT, DESTINATION, 1, HALVES);
    b.at(100).set(TIM3 + timer::reg::EGR, UG);
    assert_eq!(b.at(200).ndt(1), 1, "URS keeps UG's request back");
    b.set(TIM3 + timer::reg::CR1, 0).set(TIM3 + timer::reg::EGR, UG);
    assert_eq!(b.at(205).ndt(1), 0);
    b.set(TIM3 + timer::reg::DIER, ccde(1));
    b.channel(2, TIM3_CH1, TIM3 + timer::reg::CNT, DESTINATION, 1, HALVES);
    b.at(300).set(TIM3 + timer::reg::EGR, CC1G);
    assert_eq!(b.at(305).ndt(2), 0);
}

/// Without UDE, an update event makes no request.
///
/// RM0490 rev 6 section 18.4.4, UDE: "0: Update DMA request disabled."
#[test]
fn without_ude_there_is_no_request() {
    let mut b = bench();
    b.channel(1, TIM3_UP, TIM3 + timer::reg::CNT, DESTINATION, 1, HALVES);
    b.at(100).set(TIM3 + timer::reg::EGR, UG);
    assert_eq!(b.at(200).ndt(1), 1);
    assert_eq!(b.read(TIM3 + timer::reg::SR) & UIF, UIF);
}

/// UDE gates the request: an update while it is clear is not requested once
/// it is set, and clearing it withdraws a request that the DMA has not
/// granted.
///
/// RM0490 rev 6 section 18.4.4 says only "0: Update DMA request disabled".
// TODO: measure on hardware: whether setting UDE after an update requests the
// DMA, and whether clearing UDE withdraws a raised request.
#[test]
fn ude_gates_the_request() {
    let mut b = bench();
    b.channel(1, TIM3_UP, TIM3 + timer::reg::CNT, DESTINATION, 1, HALVES);
    b.at(100).set(TIM3 + timer::reg::EGR, UG);
    b.at(150).set(TIM3 + timer::reg::DIER, UDE);
    assert_eq!(b.at(200).ndt(1), 1, "the update came before UDE");

    let mut b = bench();
    b.set(TIM3 + timer::reg::DIER, UDE);
    b.at(100).set(TIM3 + timer::reg::EGR, UG);
    b.at(150).set(TIM3 + timer::reg::DIER, 0);
    b.channel(1, TIM3_UP, TIM3 + timer::reg::CNT, DESTINATION, 1, HALVES);
    assert_eq!(b.at(200).ndt(1), 1, "UDE was cleared before the grant");
}

/// Two enabled channels serve two lines at once, each its own.
///
/// RM0490 rev 6 section 12.4.4 forbids only "A same non-null DMAREQ_ID" on two
/// DMAMUX channels.
#[test]
fn two_channels_serve_two_lines() {
    let mut b = bench();
    b.set(TIM3 + timer::reg::DIER, UDE).set(TIM1 + timer::reg::DIER, UDE);
    b.channel(1, TIM3_UP, TIM3 + timer::reg::CNT, DESTINATION, 1, HALVES);
    b.channel(2, 25, TIM1 + timer::reg::CNT, DESTINATION + 4, 1, HALVES);
    b.at(100).set(TIM3 + timer::reg::EGR, UG);
    assert_eq!(b.at(110).ndt(1), 0);
    assert_eq!(b.ndt(2), 1, "TIM1 made no request yet");
    b.set(TIM1 + timer::reg::EGR, UG);
    assert_eq!(b.at(120).ndt(2), 0);
}

/// A channel that is not enabled leaves its line free: another channel may be
/// enabled for it.
///
/// RM0490 rev 6 section 12.4.4: "A same non-null DMAREQ_ID cannot be programmed
/// to different x and y DMAMUX request multiplexer channels [...], except when
/// the application guarantees that the two connected DMA channels are not
/// simultaneously active."
#[test]
fn a_disabled_channel_leaves_its_line_free() {
    let mut b = bench();
    b.set(TIM3 + timer::reg::DIER, UDE).set(DMAMUX, TIM3_UP);
    b.channel(2, TIM3_UP, TIM3 + timer::reg::CNT, DESTINATION, 1, HALVES);
    b.at(100).set(TIM3 + timer::reg::EGR, UG);
    assert_eq!(b.at(110).ndt(2), 0);
}

/// Each timer with DMA has its update request on its own line: TIM1 on 25,
/// TIM3 on 37, TIM16 on 46 and TIM17 on 49.
///
/// RM0490 rev 6 table 49.
#[test]
fn each_timer_has_its_update_request() {
    for (base, line) in [(TIM1, 25), (TIM3, 37), (TIM16, 46), (TIM17, 49)] {
        let mut b = bench();
        b.set(base + timer::reg::DIER, UDE);
        b.channel(1, line, base + timer::reg::CNT, DESTINATION, 1, HALVES);
        b.at(100).set(base + timer::reg::EGR, UG);
        assert_eq!(b.at(105).ndt(1), 0, "line {line}");
    }
}

/// The channels' requests have lines of their own: TIM1 channel 4 on 23,
/// TIM3 channel 4 on 35, TIM16 channel 1 on 44 and TIM17 channel 1 on 47.
/// CCxG makes the event.
///
/// RM0490 rev 6 table 49.
#[test]
fn each_channel_has_its_request() {
    for (base, n, line) in [(TIM1, 4, 23), (TIM3, 4, 35), (TIM16, 1, 44), (TIM17, 1, 47)] {
        let mut b = bench();
        b.set(base + timer::reg::DIER, ccde(n));
        b.channel(1, line, base + timer::reg::CNT, DESTINATION, 1, HALVES);
        b.at(100).set(base + timer::reg::EGR, 1 << n);
        assert_eq!(b.at(105).ndt(1), 0, "line {line}");
    }
}

/// An update event that comes before the DMA granted the last request is an
/// overrun finding: the DMA is still busy with the request before.
///
/// Not settled: RM0490 rev 6 section 11.4.3 has the peripheral release its
/// request at the acknowledge, and says nothing of an event before it. The
/// model: the event is lost, which the finding reports.
#[test]
fn an_event_before_the_grant_is_an_overrun() {
    let mut b = bench();
    // An update event every two cycles, and an item every seven.
    b.set(TIM3 + timer::reg::ARR, 1).set(TIM3 + timer::reg::DIER, UDE);
    b.channel(1, TIM3_UP, TIM3 + timer::reg::CNT, DESTINATION, 10, MINC | HALVES);
    b.at(100).set(TIM3 + timer::reg::CR1, CEN);
    let result = b.mcu.run_to(b.mcu.time_of_cycle(200));
    let Err(Fault::Finding { kind, net, by, .. }) = result else {
        panic!("{result:?}");
    };
    assert_eq!(kind, FindingKind::Overrun);
    assert_eq!((net.as_deref(), by), (Some("TIM3_UP_DMA"), "a timer's DMA request"));
    b.mcu.sim.allow(FindingKind::Overrun);
    assert_eq!(b.mcu.run_to(b.mcu.time_of_cycle(300)), Ok(Stop::Deadline));
    assert_eq!(b.ndt(1), 0, "the channel goes on with the events it gets");
}

/// After the last item of a block no channel waits for the request, so the
/// events that follow are no overrun. The request stays raised, and a
/// channel enabled again for it serves it at once.
///
/// RM0490 rev 6 figure 272 shows a request after the last item "Ignored by the
/// DMA because the transfer is complete". Section 11.4.3: the peripheral
/// releases its request only "as soon as it gets the acknowledge".
#[test]
fn events_after_the_last_item_are_no_overrun() {
    let mut b = bench();
    b.set(TIM3 + timer::reg::ARR, 9).set(TIM3 + timer::reg::DIER, UDE);
    b.channel(1, TIM3_UP, TIM3 + timer::reg::CNT, DESTINATION, 1, HALVES);
    b.at(100).set(TIM3 + timer::reg::CR1, CEN);
    b.at(300);
    assert_eq!(b.ndt(1), 0);
    b.set(DMA + reg::CCR, HALVES).set(DMA + reg::CNDTR, 1).set(DMA + reg::CCR, HALVES | EN);
    let cnt = b.read(TIM3 + timer::reg::CNT);
    assert_eq!(b.at(304).halves(DESTINATION, 1), [(cnt + 2) % 10], "read at 302");
    assert_eq!(b.ndt(1), 0);
}
