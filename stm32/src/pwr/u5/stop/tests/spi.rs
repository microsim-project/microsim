//! Tests of the SPIs at work in Stop mode: RM0456 rev 7 sections 11.4.24 and
//! 68.4.15.

use microsim_core::ComponentId;

use super::dma::{GPDMA1, LPDMA1, SRAM1, SRAM4};
use super::serial::{Clock, HSI16_START_UP};
use super::*;
use crate::dma::u5::{DINC, DREQ, EN, SINC, SWREQ, reg as dma};
use crate::spi::u5::{
    COMM, CPHA, CSTART, CSUSP, EOT, MASTER, RDIOM, RXDMAEN, RXP, SPE, SSIOP, SSM, SSOE, TRIGEN,
    TXDMAEN, reg as spi,
};

/// RM0456 rev 7 table 6.
const SPI1: u32 = 0x4001_3000;
const SPI3: u32 = 0x4600_2000;
const GPIOB: u32 = 0x4202_0400;
/// SPI1's and SPI3's vectors, 59 and 99, table 186.
const SPI1_IRQ: u32 = 1 << (59 - 32);
const SPI3_IRQ: u32 = 1 << (99 - 96);
/// RCC_SRDAMR's SPI3AMEN, section 11.8.45.
const SPI3AMEN: u32 = 1 << 5;
/// SCK at a 32nd of the kernel clock, CRCSIZE at 7, and frames of a byte.
const CFG1: u32 = 4 << 28 | 7 << 16 | 7;
/// RCC_APB2RSTR, section 11.8.27.
const APB2RSTR: u32 = 0x7C;
/// SSIOP clear and SSI high have a controller with SSM see no other.
const SSI_HIGH: u32 = SSIOP;
/// The period of a target's SCK.
const PERIOD: Time = Time::from_us(10);

struct Spi {
    b: Bench,
    base: u32,
    part: ComponentId,
    nss: DriverId,
    sck: DriverId,
    mosi: DriverId,
    miso: DriverId,
}

/// SPI1, or SPI3 with `smart_run`, on `clock`, with its pins on PA15 (NSS), PB3
/// (SCK), PB4 (MISO) and PB5 (MOSI). NSS and MISO are high from outside, and
/// for a target SCK is low. The clock is on after the wake-up too, as a target
/// asks for it to raise a flag.
fn spi(smart_run: bool, clock: Clock) -> Spi {
    let mut b = bench();
    let (on, sel) = match clock {
        Clock::Hsi16 => (HSION, 0b10),
        Clock::Msik => (MSIKON, 0b11),
        Clock::Lse => unreachable!("no SPI runs from the LSE"),
    };
    b.modify(RCC + rcc::CR, 0, on).after(Time::from_us(50));
    let after = if clock == Clock::Hsi16 { STOPKERWUCK } else { 0 };
    b.modify(RCC + rcc::CFGR1, 0, after).modify(RCC + AHB2ENR1, 0, 0b10);
    let base = if smart_run {
        b.modify(RCC + rcc::CCIPR3, 0, sel << 3).modify(RCC + APB3ENR, 0, 1 << 5);
        b.modify(RCC + rcc::SRDAMR, 0, SPI3AMEN).set(ISER3, SPI3_IRQ);
        SPI3
    } else {
        b.modify(RCC + rcc::CCIPR1, 0, sel << 20).modify(RCC + APB2ENR, 0, 1 << 12);
        b.set(ISER1, SPI1_IRQ);
        SPI1
    };
    let af = if smart_run { 6 } else { 5 };
    for (gpio, pin) in [(GPIOA, 15), (GPIOB, 3), (GPIOB, 4), (GPIOB, 5)] {
        let (afr, shift) = (gpio + 0x20 + pin / 8 * 4, pin % 8 * 4);
        b.modify(afr, 0xF << shift, af << shift);
        b.modify(gpio, 0b11 << (2 * pin), 0b10 << (2 * pin));
    }
    let part = b.mcu.sim.component_add("controller", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let [nss, sck, miso, mosi] = ["PA15", "PB3", "PB4", "PB5"].map(|pad| {
        let net = b.mcu.pad(pad).unwrap();
        b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER)
    });
    Spi { b, base, part, nss, sck, mosi, miso }
}

impl Spi {
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.b.set(self.base + offset, value);
        self
    }

    fn get(&mut self, offset: u32) -> u32 {
        self.b.read(self.base + offset)
    }

    /// Have PA4 an input that is low from outside. It is EXTI's line 4, which
    /// is trigger 4 of both SPIs.
    fn pa4(&mut self) -> DriverId {
        let net = self.b.mcu.pad("PA4").unwrap();
        let pa4 = self.b.mcu.nets_mut().driver_add(net, self.part, Electrical::PLACEHOLDER);
        self.b.mcu.drive(pa4, Drive::Low);
        self.b.modify(GPIOA, 0b11 << 8, 0);
        pa4
    }

    /// Set SPE as a controller of `tsize` bytes, from a MISO that is high.
    fn controller(&mut self, tsize: u32, cfg1: u32, ier: u32) -> &mut Self {
        self.b.mcu.drive(self.miso, Drive::High);
        self.set(spi::CFG1, CFG1 | cfg1).set(spi::CFG2, MASTER | SSOE).set(spi::CR2, tsize);
        self.set(spi::IER, ier).set(spi::CR1, SPE)
    }

    /// Set SPE as a target that receives, with `cfg2` besides.
    fn target(&mut self, tsize: u32, cfg1: u32, cfg2: u32, ier: u32) -> &mut Self {
        self.b.mcu.drive(self.nss, Drive::High);
        self.b.mcu.drive(self.sck, Drive::Low);
        self.b.mcu.drive(self.mosi, Drive::Low);
        self.set(spi::CFG1, CFG1 | cfg1).set(spi::CFG2, 0b10 << 17 | cfg2).set(spi::CR2, tsize);
        self.set(spi::IER, ier).set(spi::CR1, SPE)
    }

    /// Have the controller outside select the target 10 µs from now, and send
    /// `bytes` from 10 µs later on, with SCK at `period`.
    fn frames<const N: usize>(&mut self, bytes: [u8; N], period: Time) {
        let (nss, sck, mosi) = (self.nss, self.sck, self.mosi);
        self.b.mcu.sim.build(self.part).spawn(move |cx| async move {
            let half = Time::from_ps(period.as_ps() / 2);
            cx.delay(Time::from_us(10)).await;
            cx.drive(nss, Drive::Low);
            cx.delay(Time::from_us(10)).await;
            for byte in bytes {
                for index in (0..8).rev() {
                    let high = byte >> index & 1 != 0;
                    cx.drive(mosi, if high { Drive::High } else { Drive::Low });
                    cx.delay(half).await;
                    cx.drive(sck, Drive::High);
                    cx.delay(half).await;
                    cx.drive(sck, Drive::Low);
                }
            }
        });
    }

    /// The rising edges of SCK since `from`.
    fn rises(&self, from: Time) -> Vec<Time> {
        let history = self.b.mcu.nets().history(self.b.mcu.pad("PB3").unwrap());
        let rises = history.iter().filter(|&&(at, to)| at >= from && to == Level::High);
        rises.map(|&(at, _)| at).collect()
    }

    /// Whether SPI1 requests its interrupt.
    fn is_requested(&self) -> bool {
        self.b.mcu.chip.io.interrupts(self.b.mcu.cycles()).contains(59)
    }

    /// Whether the HSI16 runs.
    fn is_clocked(&mut self) -> bool {
        self.b.read(RCC + rcc::CR) & HSIRDY != 0
    }
}

/// A controller's transfer goes on in Stop mode, and EOT wakes the chip, after
/// which its clock is off.
///
/// RM0456 rev 7 section 68.4.15: the SPI "provides the SCK signal for outer
/// slaves until the transfer is complete", from a "kernel clock request
/// provided by the SPI when the device is in Stop mode". Table 116 has SPI1 in
/// Stop 0 and Stop 1, and SPI3 in Stop 2 too.
#[test]
fn a_transfer_goes_on_in_stop_mode_and_eot_wakes_the_chip() {
    for (smart_run, clock, lpms, period) in [
        (false, Clock::Hsi16, 0, Time::from_us(2)),
        (false, Clock::Msik, 1, Time::from_us(8)),
        (true, Clock::Hsi16, 2, Time::from_us(2)),
        (true, Clock::Msik, 2, Time::from_us(8)),
    ] {
        let mut s = spi(smart_run, clock);
        // The FIFO of SPI3 has 8 bytes.
        s.controller(8, 0, EOT);
        s.set(spi::TXDR, 0x5555_5555).set(spi::TXDR, 0x5555_5555);
        let from = s.b.mcu.sim.now();
        s.set(spi::CR1, SPE | CSTART);
        // Into the transfer of 128 µs, or of 512 µs.
        assert_eq!(s.b.sleep(lpms), Ok(Stop::Deadline));
        assert!(s.b.stopped(), "{clock:?}");
        s.b.after(period * 64);
        assert!(!s.b.stopped(), "{clock:?}");
        let rises = s.rises(from);
        assert_eq!(rises.len(), 64);
        for pair in rises.windows(2) {
            assert_eq!(pair[1] - pair[0], period, "{clock:?}");
        }
        assert_eq!(s.get(spi::SR) & EOT, EOT);
        assert_eq!(s.get(spi::RXDR), u32::MAX);
    }
}

/// A trigger starts a transfer in Stop mode, on a kernel clock that starts with
/// it and stops after EOT. Without EOTIE the chip sleeps on.
///
/// RM0456 rev 7 section 68.4.15: "The CSTART bit can be written either by
/// software or by hardware when a synchronous trigger is detected at Run,
/// Sleep, or Stop mode", and "If no interrupt is enabled, the device remains in
/// Stop mode".
#[test]
fn a_trigger_starts_a_transfer_in_stop_mode() {
    for smart_run in [false, true] {
        let mut s = spi(smart_run, Clock::Hsi16);
        let pa4 = s.pa4();
        s.set(spi::AUTOCR, TRIGEN | 4 << 16).controller(1, 0, 0).set(spi::TXDR, 0x55);
        s.b.stop(1).after(Time::from_us(100));
        assert!(!s.is_clocked());
        s.b.mcu.drive(pa4, Drive::High);
        let hit = s.b.mcu.sim.now();
        s.b.after(Time::from_us(10));
        assert!(s.is_clocked());
        s.b.after(Time::from_us(20));
        let rises = s.rises(hit);
        assert_eq!(rises.len(), 8);
        // NSS a cycle after the clock's first edge, and SCK a period later.
        let took = rises[0] - hit - HSI16_START_UP;
        assert!(Time::from_us(2) < took && took < Time::from_ns(2_300), "{took:?}");
        assert!(s.b.stopped());
        assert!(!s.is_clocked());
        assert_eq!(s.get(spi::SR) & EOT, EOT);
        // Half a period after the last edge.
        assert_eq!(s.b.level("PA15"), Level::High);
    }
}

/// The clock stops once the interrupt is requested, though the NVIC has it wake
/// nothing: that of EOT, in each phase and with software NSS, and a target's
/// RXP.
///
/// RM0456 rev 7 section 68.4.15 has the clock requested for "those SPI domains
/// just necessary for handling the data flow".
#[test]
fn the_kernel_clock_stops_after_the_interrupt() {
    for (cfg2, ier) in [(SSOE, 0), (SSOE, EOT), (CPHA | SSM | SSI_HIGH, EOT)] {
        let mut s = spi(false, Clock::Hsi16);
        s.controller(1, 0, ier).set(spi::CR1, 0).set(spi::CFG2, MASTER | cfg2);
        s.b.set(ISER1, 0);
        s.set(spi::CR1, SPE).set(spi::TXDR, 0x55).set(spi::CR1, SPE | CSTART);
        s.b.stop(1);
        assert!(!s.is_clocked(), "{cfg2:#x}");
        assert_eq!(s.is_requested(), ier != 0, "{cfg2:#x}");
    }

    let mut s = spi(false, Clock::Hsi16);
    // The last edge of SCK is the one that captures the last bit.
    s.target(0, 0, CPHA, RXP).b.set(ISER1, 0).stop(1);
    s.frames([0xFF], PERIOD);
    s.b.after(Time::from_us(200));
    assert!(s.b.stopped());
    assert!(!s.is_clocked());
    assert!(s.is_requested());
}

/// An SPI and a DMA send and receive a block at a trigger, while the core
/// sleeps until its end.
///
/// RM0456 rev 7 section 68.4.15: "If DMA requests are enabled, the data are
/// directly transferred to/from the SRAM thanks to the DMA while the device
/// remains in Stop mode."
#[test]
fn an_spi_and_a_dma_move_a_block_in_stop_mode() {
    // Tables 137 and 148 have the requests.
    for (smart_run, base, sram, request, lpms) in
        [(false, GPDMA1, SRAM1, 7 | DREQ, 1), (true, LPDMA1, SRAM4, 3, 2)]
    {
        let mut s = spi(smart_run, Clock::Hsi16);
        let pa4 = s.pa4();
        s.b.dmas();
        for index in 0..5 {
            s.b.set(sram + 4 * index, 0x5555_5555);
        }
        let data = s.base + spi::TXDR;
        s.b.channel(base, [sram, data, 20], SINC, request);
        s.set(spi::AUTOCR, TRIGEN | 4 << 16).controller(20, TXDMAEN, 0);
        // Simplex transmitter.
        s.set(spi::CR1, 0).set(spi::CFG2, MASTER | SSOE | 0b01 << 17).set(spi::CR1, SPE);
        s.b.after(Time::from_us(50)).stop(lpms);
        s.b.mcu.drive(pa4, Drive::High);
        let hit = s.b.mcu.sim.now();
        // The last bytes go into the FIFO well before the end.
        s.b.after(Time::from_us(20));
        assert!(s.b.stopped());
        s.b.after(Time::from_us(400));
        assert!(!s.b.stopped(), "the DMA's TCIE");
        let rises = s.rises(hit);
        assert_eq!(rises.len(), 160);
    }
}

/// A target in Stop mode takes a frame on SCK alone, and RXP wakes the chip.
/// The HSI16 is off until then.
///
/// RM0456 rev 7 section 68.4.15: "All the data flow between the SPI interface
/// and associated FIFOs is handled by an external SCK clock".
#[test]
fn a_target_receives_a_byte_in_stop_mode_and_wakes_the_chip() {
    for (smart_run, lpms, ssm) in [(false, 1, 0), (true, 2, 0), (true, 0, SSM | SSIOP)] {
        let mut s = spi(smart_run, Clock::Hsi16);
        // SSI is low, which SSIOP would have inactive.
        s.target(0, 0, ssm & !SSIOP, RXP);
        s.b.stop(lpms);
        s.frames([0xA5], PERIOD);
        s.b.after(Time::from_us(15) + PERIOD * 8);
        assert!(s.b.stopped());
        assert!(!s.is_clocked());
        s.b.after(Time::from_us(50));
        assert!(!s.b.stopped());
        assert_eq!(s.get(spi::RXDR), 0xA5);
    }
}

/// A target's frames in Stop mode go to the SRAM, while the core sleeps.
///
/// RM0456 rev 7 section 68.4.15, as above.
#[test]
fn a_target_and_a_dma_receive_a_block_in_stop_mode() {
    for (smart_run, base, sram, request, lpms) in
        [(false, GPDMA1, SRAM1, 6, 0), (true, LPDMA1, SRAM4, 2, 2)]
    {
        let mut s = spi(smart_run, Clock::Msik);
        s.b.dmas();
        let data = s.base + spi::RXDR;
        s.b.channel(base, [data, sram, 4], DINC, request);
        s.target(0, RXDMAEN, 0, 0);
        s.b.stop(lpms);
        s.frames([0x12, 0x34, 0x56, 0x78], PERIOD);
        s.b.after(Time::from_us(15) + PERIOD * 32);
        assert!(s.b.stopped());
        s.b.after(Time::from_us(50));
        assert!(!s.b.stopped());
        assert_eq!(s.b.bytes(sram, 4), [0x12, 0x34, 0x56, 0x78]);
    }
}

/// In Stop mode SCK may be faster than a target could follow by its kernel
/// clock, up to what the datasheet allows.
///
/// DS14216 rev 5 table 136: a target that sends has SCK at 35.5 MHz at most
/// from 2.7 V on. One that receives only has more.
#[test]
fn a_target_in_stop_mode_takes_a_fast_sck() {
    for (mhz, sends, found) in [(8, true, 0), (40, true, 1), (40, false, 0)] {
        let mut s = spi(false, Clock::Msik);
        s.b.mcu.sim.allow(FindingKind::ClockFrequency);
        s.target(0, 0, 0, RXP);
        if sends {
            let cfg2 = s.get(spi::CFG2) & !COMM;
            s.set(spi::CR1, 0).set(spi::CFG2, cfg2).set(spi::CR1, SPE).set(spi::TXDR, 0x55);
            s.b.mcu.drive(s.miso, Drive::HighZ);
        }
        s.b.stop(1);
        s.frames([0xA5], Time::from_ps(1_000_000 / mhz));
        s.b.after(Time::from_us(100));
        assert!(!s.b.stopped());
        assert_eq!(s.get(spi::RXDR), 0xA5);
        let findings = s.b.mcu.sim.findings();
        let fast = findings.iter().filter(|it| matches!(it.kind, FindingKind::ClockFrequency));
        assert_eq!(fast.count(), found, "{mhz} MHz");
    }
}

/// A frame that begins before Stop mode is received whole, on a kernel clock
/// that has fewer cycles than SCK needs without those that the mode takes.
///
/// RM0456 rev 7 section 68.4.15, as above.
#[test]
fn a_frame_that_begins_before_stop_mode_is_received_whole() {
    let mut s = spi(false, Clock::Msik);
    // MSIK at 400 kHz.
    s.b.modify(RCC + APB2ENR, 1 << 12, 0).ranges(4, 12).after(Time::from_us(50));
    s.b.modify(RCC + APB2ENR, 0, 1 << 12);
    s.target(0, 0, 0, RXP).frames([0x96], Time::from_us(20));
    s.b.after(Time::from_us(31)).stop(1);
    s.b.after(Time::from_us(200));
    assert!(!s.b.stopped());
    assert_eq!(s.get(spi::RXDR), 0x96);
}

/// A reset by RCC has the SPI no longer work in Stop mode, and Standby resets a
/// target in TI mode.
///
/// RM0456 rev 7 sections 11.8.27 and 10.7.10.
#[test]
fn an_spi_that_is_reset_allows_every_mode() {
    let mut s = on_pclk();
    s.target(0, 0, 0, 0);
    s.b.set(RCC + APB2RSTR, 1 << 12).set(RCC + APB2RSTR, 0).stop(1);

    let mut s = spi(false, Clock::Hsi16);
    s.target(0, 0, 0b001 << 19, 0);
    assert_eq!(s.b.sleep(0b100), Ok(Stop::Deadline));
}

/// An SPI refuses a Stop mode in which it would not work. One with SPE set and
/// no transfer may be on any clock.
///
/// RM0456 rev 7 table 116, and sections 11.8.45 and 68.4.15: "if SPI autonomous
/// mode is enabled at the RCC configuration and the SPI is clocked by an
/// internal oscillator available in Stop mode".
#[test]
fn an_spi_that_cannot_work_in_stop_mode_refuses_it() {
    let deep = "a Stop mode in which a peripheral has no function that is to work there: Stop 3, \
                and Stop 2 but for LPUART1, SPI3, I2C3 and ADF1";
    for (smart_run, lpms) in [(false, 2), (true, 3)] {
        let mut s = spi(smart_run, Clock::Hsi16);
        s.target(0, 0, 0, 0);
        assert_eq!(s.b.sleep(lpms), refusal(deep));
    }

    let mut s = spi(true, Clock::Hsi16);
    s.target(0, 0, 0, 0).b.set(RCC + rcc::SRDAMR, 0);
    let what = "Stop mode with a peripheral of the SmartRun domain that is to work there and its \
                AMEN bit in RCC_SRDAMR clear";
    assert_eq!(s.b.sleep(0), refusal(what));

    let mut s = on_pclk();
    s.target(0, 0, 0, 0);
    let what = "Stop mode with a peripheral that is to work there on PCLK or SYSCLK (RCC_CCIPR), \
                which stop";
    assert_eq!(s.b.sleep(0), refusal(what));
    on_pclk().controller(1, 0, 0).b.stop(1);

    let mut s = spi(false, Clock::Hsi16);
    s.target(0, 0, 0b001 << 19, 0);
    let what = "Stop mode with an SPI target in TI mode, whose clock it stops";
    assert_eq!(s.b.sleep(0), refusal_of("SPI1", what));
}

/// SPI1 on PCLK.
fn on_pclk() -> Spi {
    let mut s = spi(false, Clock::Hsi16);
    s.b.modify(RCC + APB2ENR, 1 << 12, 0).modify(RCC + rcc::CCIPR1, 0b11 << 20, 0);
    s.b.modify(RCC + APB2ENR, 0, 1 << 12);
    s
}

/// A DMA that writes SPI_CR1 in Stop mode starts a transfer, but not one on
/// PCLK, and it cannot suspend one that a trigger started.
///
/// RM0456 rev 7 section 68.4.15 has CSTART from software, and ES0587 rev 6
/// section 2.18.4: "The SPI peripheral is blocked" by "setting the CSUSP bit
/// through the smart DMA in Stop mode" with TRIGEN.
#[test]
fn a_dma_starts_a_transfer_in_stop_mode_but_suspends_none() {
    let by_dma = |s: &mut Spi, cr1: u32| {
        s.b.dmas().set(EXTI_IMR1, 0).set(SRAM1, cr1);
        let on_pa0 = 0b01 << 24 | SWREQ;
        let cr1 = s.base + spi::CR1;
        s.b.channel(GPDMA1, [SRAM1, cr1, 4], 0b10 | 0b10 << 16, on_pa0);
        s.b.set(GPDMA1 + dma::CR, EN).set(ISER, 0).stop(1);
        s.b.mcu.drive(s.b.pa0, Drive::High);
        s.b.mcu.sim.now()
    };
    let mut s = spi(false, Clock::Hsi16);
    s.controller(1, 0, EOT).set(spi::TXDR, 0x55);
    let hit = by_dma(&mut s, SPE | CSTART);
    s.b.after(Time::from_us(100));
    assert_eq!(s.rises(hit).len(), 8);
    assert!(!s.b.stopped());

    let mut s = on_pclk();
    s.controller(1, 0, EOT).set(spi::TXDR, 0x55);
    by_dma(&mut s, SPE | CSTART);
    let what = "Stop mode with a peripheral that is to work there on PCLK or SYSCLK (RCC_CCIPR), \
                which stop";
    assert_eq!(s.b.run(Time::from_us(100)), refusal(what));

    for (autocr, refused) in [(TRIGEN | 4 << 16, true), (0, false)] {
        let mut s = spi(false, Clock::Hsi16);
        s.pa4();
        s.set(spi::AUTOCR, autocr).controller(0, 0, 0);
        s.set(spi::TXDR, 0x55).set(spi::CR1, SPE | CSTART);
        by_dma(&mut s, SPE | CSUSP);
        let what = "an SPI's CSUSP set in Stop mode with TRIGEN, which blocks it (ES0587 rev 6 \
                    section 2.18.4)";
        let end = if refused { refusal_of("SPI1", what) } else { Ok(Stop::Deadline) };
        assert_eq!(s.b.run(Time::from_us(100)), end);
    }
}

/// A target with RDIOM set is a finding in Stop mode.
///
/// ES0587 rev 6 section 2.18.6: it "may stall and never retrieve the Ready
/// state".
#[test]
fn a_target_with_its_ready_signal_is_a_finding_in_stop_mode() {
    for (rdiom, found) in [(0, 0), (RDIOM, 1)] {
        let mut s = spi(false, Clock::Hsi16);
        s.b.mcu.sim.allow(FindingKind::Erratum);
        s.target(0, 0, rdiom, 0);
        s.b.stop(1);
        let findings = s.b.mcu.sim.findings();
        let errata = findings.iter().filter(|it| matches!(it.kind, FindingKind::Erratum));
        assert_eq!(errata.count(), found);
    }
}
