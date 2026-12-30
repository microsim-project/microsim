//! Tests of the DMAs in Stop mode: RM0456 rev 7 sections 10.7.2, 11.4.24,
//! 17.4.17 and 18.4.17.

use super::serial::{Clock, HSI16_START_UP, Serial, serial};
use super::*;
use crate::dma::u5::{BREQ, DINC, DREQ, EN, SINC, SWREQ, TCF, TCIE, reg as dma};
use crate::pwr::u5::SRDRUN;
use crate::usart::{RE, TE};

/// RM0456 rev 7 table 6.
pub(super) const GPDMA1: u32 = 0x4002_0000;
pub(super) const LPDMA1: u32 = 0x4602_5000;
pub(super) const SRAM4: u32 = 0x2800_0000;
/// Above what the firmware uses.
pub(super) const SRAM1: u32 = 0x2000_0800;

const AHB1ENR: u32 = 0x88;
const CFGR3_DMAR: u32 = 1 << 6;
const CFGR3_DMAT: u32 = 1 << 7;
const USART_CR3: u32 = 0x08;
const USART_RDR: u32 = 0x24;
const USART_TDR: u32 = 0x28;

/// RCC_SRDAMR's SRAM4AMEN and LPDMA1AMEN, section 11.8.45.
const SRAM4AMEN: u32 = 1 << 31;
const LPDMA1AMEN: u32 = 1 << 28;

/// Tables 137 and 148: USART1's and LPUART1's requests.
const USART1_RX: u32 = 24;
const USART1_TX: u32 = 25;
const LPUART1_RX: u32 = 0;
const LPUART1_TX: u32 = 1;

/// GPDMA1's and LPDMA1's channel 0, vectors 29 and 114, table 186.
const GPDMA1_IRQ: u32 = 1 << 29;
const LPDMA1_IRQ: u32 = 1 << (114 - 96);

/// CxTR2 for a block from memory to memory on the trigger 0, EXTI's line 0, as
/// that rises (table 139).
const ON_PA0: u32 = 0b01 << 24 | SWREQ;

impl Bench {
    /// Clock both DMAs, with the AMEN bits that LPDMA1 needs, and have the
    /// interrupts of their channels 0 wake the chip.
    pub fn dmas(&mut self) -> &mut Self {
        self.modify(RCC + AHB1ENR, 0, 1).modify(RCC + AHB3ENR, 0, 1 << 9 | 1 << 31);
        self.modify(RCC + rcc::SRDAMR, 0, SRAM4AMEN | LPDMA1AMEN);
        self.modify(ISER, 0, GPDMA1_IRQ).modify(ISER3, 0, LPDMA1_IRQ)
    }

    /// Enable channel 0 of `base` for `bytes` bytes from `from` to `to`, with
    /// `tr1` and `tr2`, and TCIE.
    pub fn channel(&mut self, base: u32, [from, to, bytes]: [u32; 3], tr1: u32, tr2: u32) {
        self.set(base + dma::TR1, tr1).set(base + dma::TR2, tr2).set(base + dma::BR1, bytes);
        self.set(base + dma::SAR, from).set(base + dma::DAR, to).set(base + dma::CR, TCIE | EN);
    }

    pub fn bytes(&mut self, from: u32, count: u32) -> Vec<u8> {
        let byte = |index| self.mcu.read(from + index, Size::Byte).unwrap() as u8;
        (0..count).map(byte).collect()
    }
}

/// USART1 on GPDMA1, or LPUART1 on LPDMA1 with `low_power`, receiving 4 bytes
/// into the SRAM.
fn receiver(low_power: bool, clock: Clock) -> (Serial, u32, u32) {
    let baud = if clock == Clock::Lse { 1024 } else { 9600 };
    let mut s = serial(low_power, clock, baud, RE);
    let (base, sram, request) =
        if low_power { (LPDMA1, SRAM4, LPUART1_RX) } else { (GPDMA1, SRAM1, USART1_RX) };
    s.b.dmas().modify(s.base + USART_CR3, 0, CFGR3_DMAR);
    s.b.channel(base, [s.base + USART_RDR, sram, 4], DINC, request);
    (s, base, sram)
}

/// A DMA takes what a U(S)ART receives while the chip stays in Stop mode, and
/// wakes it once the block is there.
///
/// RM0456 rev 7 section 10.7.2: "DMA transfers supported in Stop mode thanks to
/// the system clock request capability", and table 116 for the modes.
#[test]
fn a_dma_receives_bytes_in_stop_mode_and_wakes_the_chip() {
    for (low_power, clock, lpms, stopwuck) in [
        (false, Clock::Hsi16, 0, 0),
        (false, Clock::Lse, 1, STOPWUCK),
        (true, Clock::Hsi16, 2, STOPWUCK),
        (true, Clock::Msik, 2, 0),
        (true, Clock::Lse, 1, 0),
    ] {
        let (mut s, base, sram) = receiver(low_power, clock);
        s.b.modify(RCC + rcc::CFGR1, 0, stopwuck).stop(lpms);
        s.frames([0x12, 0xA5, 0x5A, 0xFE]);
        s.b.after(s.bit * 39);
        assert!(s.b.stopped(), "{clock:?} at {lpms}");
        s.b.after(s.bit * 2);
        assert!(!s.b.stopped(), "{clock:?} at {lpms}");
        assert_eq!(s.b.bytes(sram, 4), [0x12, 0xA5, 0x5A, 0xFE], "{clock:?} at {lpms}");
        assert_eq!(s.b.read(base + dma::SR) & TCF, TCF);
    }
}

/// A DMA feeds a transmitter in Stop mode, byte by byte.
///
/// RM0456 rev 7 section 10.7.2, as above.
#[test]
fn a_dma_sends_bytes_in_stop_mode() {
    for (low_power, clock, lpms) in
        [(false, Clock::Hsi16, 0), (true, Clock::Hsi16, 2), (true, Clock::Msik, 2)]
    {
        let mut s = serial(low_power, clock, 9600, TE);
        let (base, sram, request, pad) = if low_power {
            (LPDMA1, SRAM4, LPUART1_TX, "PA2")
        } else {
            (GPDMA1, SRAM1, USART1_TX | DREQ, "PA9")
        };
        s.b.dmas().set(sram, 0x5555_5555).modify(s.base + USART_CR3, 0, CFGR3_DMAT);
        let from = s.b.mcu.sim.now();
        s.b.channel(base, [sram, s.base + USART_TDR, 4], SINC, request);
        // The first two bytes go at once.
        s.b.modify(RCC + rcc::CFGR1, 0, STOPKERWUCK).after(Time::from_us(10)).stop(lpms);
        s.b.after(s.bit * 19);
        assert!(s.b.stopped());
        // The last goes into USART_TDR as the third begins.
        s.b.after(s.bit * 2);
        assert!(!s.b.stopped());
        s.b.after(s.bit * 20);
        let history = s.b.mcu.nets().history(s.b.mcu.pad(pad).unwrap());
        let edges = history.iter().filter(|&&(at, _)| at >= from).count();
        // A start bit, and 0x55 with its stop bit.
        assert_eq!(edges, 40);
    }
}

/// A trigger has a DMA copy a block in Stop mode.
///
/// RM0456 rev 7 section 10.7.2: "The DMA transfers from memory to memory can be
/// started by hardware synchronous or asynchronous triggers".
#[test]
fn a_trigger_starts_a_dma_in_stop_mode() {
    for (base, sram, lpms) in [(GPDMA1, SRAM1, 1), (LPDMA1, SRAM4, 2)] {
        let mut b = bench();
        b.dmas().set(EXTI_IMR1, 0).set(sram, 0x1234_5678);
        b.channel(base, [sram, sram + 0x100, 4], SINC | DINC | 0b10 | 0b10 << 16, ON_PA0);
        b.stop(lpms).after(Time::from_ms(1));
        assert_eq!(b.read(sram + 0x100), 0);
        b.mcu.drive(b.pa0, Drive::High);
        b.after(Time::from_ms(1));
        assert!(!b.stopped());
        assert_eq!(b.read(sram + 0x100), 0x1234_5678);
    }
}

/// An LPTIM on the LSI requests a DMA in Stop mode, for a block at each update
/// event, and the core sleeps on.
///
/// RM0456 rev 7 table 614 has the LPTIMs' DMA requests in Stop mode, and
/// section 18.3.4 the requests of a block.
#[test]
fn an_lptim_requests_a_dma_in_stop_mode() {
    let mut b = lptim_bench(0);
    b.dmas().set(ISER3, 0);
    for index in 0..4 {
        b.set(SRAM4 + 4 * index, 0x1111 * (index + 1));
    }
    // LPTIM1's UE.
    let tr2 = 13 | BREQ;
    b.set(LPDMA1 + dma::TR1, SINC | 0b10 | 0b10 << 16).set(LPDMA1 + dma::TR2, tr2);
    b.set(LPDMA1 + dma::BR1, 4).set(LPDMA1 + dma::SAR, SRAM4);
    b.set(LPDMA1 + dma::DAR, SRAM4 + 0x100).set(LPDMA1 + dma::CR, EN);
    // UEDE, and CNTSTRT for a period of 10 ms.
    b.set(LPTIMS[0].0 + 0x08, 1 << 23).after(Time::from_ms(1));
    b.set(LPTIMS[0].0 + 0x10, 1 << 2 | 1).stop(2);
    assert_eq!(b.read(SRAM4 + 0x100), 0);
    b.after(Time::from_ms(11));
    assert!(b.stopped());
    assert_eq!(b.read(SRAM4 + 0x100), 0x1111);
}

/// Have GPDMA1's channel 0 copy `word` from the SRAM to `to` as PA0 rises.
pub(super) fn gpdma_on_pa0(b: &mut Bench, word: u32, to: u32) {
    b.dmas().set(EXTI_IMR1, 0).set(SRAM1, word);
    b.channel(GPDMA1, [SRAM1, to, 4], 0b10 | 0b10 << 16, ON_PA0);
}

/// The bus clocks start with the request, in the start-up time of the
/// oscillator that STOPWUCK selects.
///
/// RM0456 rev 7 section 11.4.24: "either MSI or HSI16 oscillator is woken up,
/// depending on the oscillator selected by STOPWUCK". DS14216 rev 5 table 82
/// has 2.5 µs for the HSI16, and RCC the time of MSIS.
#[test]
fn the_bus_clocks_start_with_the_request() {
    for (stopwuck, cycle) in [(0, Time::from_ns(250)), (STOPWUCK, Time::from_ps(62_500))] {
        let mut b = bench();
        // PA1 an output, and set by GPIOA_BSRR.
        b.modify(GPIOA, 0b11 << 2, 0b01 << 2).modify(RCC + rcc::CFGR1, 0, stopwuck);
        gpdma_on_pa0(&mut b, 1 << 1, GPIOA + 0x18);
        b.stop(1);
        b.mcu.drive(b.pa0, Drive::High);
        let hit = b.mcu.sim.now();
        b.after(Time::from_ms(1));
        let history = b.mcu.nets().history(b.mcu.pad("PA1").unwrap());
        let &(rose, level) = history.last().unwrap();
        assert_eq!(level, Level::High);
        let start_up = if stopwuck == 0 { cycle * (4 + 11) } else { HSI16_START_UP };
        let took = rose - hit - start_up;
        // Reading the SRAM, and writing it to the GPIO.
        assert!(cycle * 4 <= took && took <= cycle * 12, "{took:?}");
    }
}

/// The clocks go to every peripheral of the domain, so a timer counts while
/// the GPDMA is at work, and not for the LPDMA.
///
/// RM0456 rev 7 section 11.4.24: "the system clock is propagated to all
/// peripherals configured with both xxEN = xxSMEN = 1", and for the SmartRun
/// domain, "HCLK3/PCLK3 clocks are propagated to all peripherals of the
/// SmartRun domain".
#[test]
fn a_timer_counts_while_the_gpdma_has_the_clocks() {
    for (base, sram, counts) in [(GPDMA1, SRAM1, true), (LPDMA1, SRAM4, false)] {
        let mut b = bench();
        b.dmas().set(EXTI_IMR1, 0).set(TIM2, 1).set(ISER, 0).set(ISER3, 0);
        let word = SINC | DINC | 0b10 | 0b10 << 16;
        b.channel(base, [sram, sram + 0x100, 0x40], word, ON_PA0);
        // Without TCIE, so that the clocks stop after the block.
        b.set(base + dma::CR, EN).stop(1);
        let before = b.read(TIM2_CNT);
        assert_eq!(b.after(Time::from_ms(1)).read(TIM2_CNT), before);
        b.mcu.drive(b.pa0, Drive::High);
        b.after(Time::from_ms(1));
        assert!(b.stopped());
        let counted = b.read(TIM2_CNT) - before;
        assert_eq!(b.after(Time::from_ms(1)).read(TIM2_CNT), before + counted);
        // 16 words of a read and a write each.
        assert_eq!((32..150).contains(&counted), counts, "{counted}");
        assert_eq!(counted != 0, counts);
    }
}

/// A DMA whose interrupt is requested keeps the clocks on until its flag is
/// cleared, and SRDRUN has none for the CPU domain.
///
/// RM0456 rev 7 section 17.4.17: "If a channel x interrupt was raised, all the
/// flags of the status register that can cause this interrupt, are cleared by a
/// software agent."
#[test]
fn a_pending_interrupt_of_a_dma_keeps_the_clocks_on() {
    let mut b = bench();
    b.modify(PWR + pwr::CR2, 0, SRDRUN).set(TIM2, 1);
    gpdma_on_pa0(&mut b, 1, SRAM1 + 0x100);
    // The NVIC lets no interrupt of the DMA wake the chip.
    b.set(ISER, 0).stop(1);
    let before = b.read(TIM2_CNT);
    assert_eq!(b.after(Time::from_ms(1)).read(TIM2_CNT), before);
    b.mcu.drive(b.pa0, Drive::High);
    b.after(Time::from_ms(1));
    let counted = b.read(TIM2_CNT) - before;
    // 4 MHz, which SRDRUN has running already.
    assert!((3990..=4000).contains(&counted), "{counted}");
    b.set(GPDMA1 + dma::FCR, TCF).after(Time::from_us(10));
    let stands = b.read(TIM2_CNT);
    assert_eq!(b.after(Time::from_ms(1)).read(TIM2_CNT), stands);
}

/// A DMA that writes USART_TDR on a trigger starts the transmitter's clock, and
/// the frame is whole.
///
/// RM0456 rev 7 section 11.4.24: "the internal oscillator (HSI16 or MSI) is
/// woken up if it was off".
#[test]
fn a_dma_starts_a_transmission_in_stop_mode() {
    let mut s = serial(false, Clock::Hsi16, 250_000, TE);
    gpdma_on_pa0(&mut s.b, 0x55, USART1 + USART_TDR);
    s.b.set(GPDMA1 + dma::CR, 0).set(ISER, 0).stop(1);
    s.b.mcu.drive(s.b.pa0, Drive::High);
    let hit = s.b.mcu.sim.now();
    s.b.after(Time::from_ms(1));
    assert!(s.b.stopped());
    let history = s.b.mcu.nets().history(s.b.mcu.pad("PA9").unwrap());
    let edges: Vec<_> = history.iter().map(|&(at, _)| at).filter(|&at| at > hit).collect();
    assert_eq!(edges.len(), 10);
    assert!(edges.windows(2).all(|pair| pair[1] - pair[0] == s.bit), "{edges:?}");
    // MSIS starts for the DMA, and then the HSI16.
    assert!(edges[0] - hit > HSI16_START_UP + Time::from_ns(3_750));
}

/// The LPDMA has its clocks at once with SRDRUN.
///
/// RM0456 rev 7 section 11.4.24: "This allows the LPDMA1 latency to be
/// improved as there is no need to wait for the oscillator wake-up time".
#[test]
fn srdrun_keeps_the_clocks_of_the_smartrun_domain_on() {
    let took = |srdrun| {
        let mut b = bench();
        b.dmas().set(EXTI_IMR1, 0).modify(PWR + pwr::CR2, 0, srdrun);
        b.channel(LPDMA1, [SRAM4, SRAM4 + 0x100, 4], 0b10 | 0b10 << 16, ON_PA0);
        b.stop(2).press()
    };
    let (kept, woken) = (took(SRDRUN), took(0));
    // MSIS takes 15 cycles of 4 MHz to start.
    let saved = (woken - kept).as_ps().div_ceil(250_000);
    assert!((13..=16).contains(&saved), "{saved}");
}

/// A trigger that wakes the chip too has the DMA work once HCLK runs again, and
/// after a reset out of Stop mode the DMAs have their clocks.
///
/// RM0456 rev 7 section 10.7.6.
#[test]
fn the_dmas_work_after_stop_mode() {
    let mut b = bench();
    b.dmas().set(SRAM1, 0xCAFE);
    b.channel(GPDMA1, [SRAM1, SRAM1 + 0x100, 4], 0b10 | 0b10 << 16, SWREQ);
    b.after(Time::from_us(10))
        .set(GPDMA1 + dma::FCR, 0x7F << 8)
        .set(ISER, EXTI0_IRQ)
        .stop(2)
        .press();
    assert_eq!(b.read(SRAM1 + 0x100), 0xCAFE);
    b.set(SRAM1, 0xBEEF);
    b.channel(GPDMA1, [SRAM1, SRAM1 + 0x100, 4], 0b10 | 0b10 << 16, SWREQ);
    assert_eq!(b.after(Time::from_us(10)).read(SRAM1 + 0x100), 0xBEEF);

    let mut b = bench();
    gpdma_on_pa0(&mut b, 0xF00D, SRAM1 + 0x100);
    b.set(EXTI_IMR1, 1).stop(0).press();
    assert_eq!(b.read(SRAM1 + 0x100), 0xF00D);

    // After 512 ms the IWDG resets the chip.
    let mut b = bench();
    b.set(IWDG, 0xCCCC).stop(1).after(Time::from_ms(530));
    b.dmas().set(SRAM1, 0xF00D);
    b.channel(GPDMA1, [SRAM1, SRAM1 + 0x100, 4], 0b10 | 0b10 << 16, SWREQ);
    assert_eq!(b.after(Time::from_us(10)).read(SRAM1 + 0x100), 0xF00D);
}

/// A DMA refuses a Stop mode in which it would not work, one entered while it
/// is at work, and an access of what has no clock there.
///
/// RM0456 rev 7 tables 100 and 116, and sections 10.7.4 and 11.8.45.
#[test]
fn a_dma_that_cannot_work_in_stop_mode_refuses_it() {
    let on_pa0 = |base: u32, from: u32| {
        let mut b = bench();
        b.dmas().set(EXTI_IMR1, 0);
        b.channel(base, [from, SRAM4 + 0x100, 4], 0b10 | 0b10 << 16, ON_PA0);
        b
    };
    let deep = "a Stop mode in which a DMA with a channel enabled has no function: Stop 3, and for \
                the GPDMA Stop 2";
    assert_eq!(on_pa0(GPDMA1, SRAM1).sleep(2), refusal_of("GPDMA1", deep));
    assert_eq!(on_pa0(LPDMA1, SRAM4).sleep(3), refusal_of("LPDMA1", deep));

    // Standby resets them.
    let mut b = on_pa0(LPDMA1, SRAM4);
    assert_eq!(b.sleep(0b100), Ok(Stop::Deadline));

    let mut b = on_pa0(LPDMA1, SRAM4);
    b.set(RCC + rcc::SRDAMR, SRAM4AMEN);
    let what = "Stop mode with a channel of the LPDMA enabled and LPDMA1AMEN in RCC_SRDAMR clear";
    assert_eq!(b.sleep(1), refusal_of("LPDMA1", what));

    // An access of the flash for the GPDMA, and of SRAM4 without its AMEN bit
    // and RCC, which has none, for the LPDMA.
    let cpu = "an access of the GPDMA in Stop mode to other than the SRAMs and the peripherals of \
               the CPU domain";
    let smart_run = "an access of the LPDMA in Stop mode to what has no AMEN bit set in RCC_SRDAMR";
    for (base, from, amen, name, what) in [
        (GPDMA1, 0x0800_0000, SRAM4AMEN, "GPDMA1", cpu),
        (GPDMA1, RCC, SRAM4AMEN, "GPDMA1", cpu),
        (LPDMA1, SRAM4, 0, "LPDMA1", smart_run),
        (LPDMA1, RCC, SRAM4AMEN, "LPDMA1", smart_run),
    ] {
        let mut b = on_pa0(base, from);
        b.set(RCC + rcc::SRDAMR, amen | LPDMA1AMEN).stop(1);
        b.mcu.drive(b.pa0, Drive::High);
        assert_eq!(b.run(Time::from_ms(1)), refusal_of(name, what));
    }

    // A long block from memory to memory.
    let mut b = bench();
    b.dmas();
    b.channel(GPDMA1, [SRAM1, SRAM4, 0x400], SINC | DINC, SWREQ);
    let busy = "Stop mode entered while a DMA asks for its clock, which delays it";
    assert_eq!(b.sleep(0), refusal_of("GPDMA1", busy));
}
