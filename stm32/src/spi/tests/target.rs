//! Tests of SPI1 as a target, with a controller that the test bench plays on
//! NSS, SCK and MOSI. Its SCK runs at fPCLK / 8 unless a test says otherwise.

use microsim_core::sim::net::DriverId;

use super::*;
#[cfg(feature = "stm32g0")]
use crate::stm32g071;

/// The bench with SPI1 as a target and the controller's pins, NSS high.
pub(super) struct Pair {
    pub(super) b: Bench,
    pub(super) nss: DriverId,
    pub(super) sck: DriverId,
    pub(super) mosi: DriverId,
    cr1: u32,
    half: u64,
}

/// SPI1 with `cr2` and then `cr1` and SPE, and SCK idle as CPOL has it.
pub(super) fn pair(cr1: u32, cr2: u32) -> Pair {
    let mut b = board(on_c031(), SLEEP);
    b.set_up();
    let (nss, sck, mosi) = (b.nss, b.sck, b.mosi);
    let [nss, sck, mosi] = [nss, sck, mosi]
        .map(|net| b.mcu.sim.build(b.bench).driver_add(net, Electrical::PLACEHOLDER));
    b.mcu.sim.drive(nss, Drive::High);
    b.mcu.sim.drive(sck, if cr1 & CPOL != 0 { Drive::High } else { Drive::Low });
    let settled = b.now() + 2;
    b.at(settled).set(reg::CR2, cr2).set(reg::CR1, cr1 | SPE);
    Pair { b, nss, sck, mosi, cr1, half: HALF }
}

impl Pair {
    pub(super) fn drive(&mut self, driver: DriverId, high: bool, cycle: u64) {
        let time = self.b.mcu.time_of_cycle(cycle);
        let drive = if high { Drive::High } else { Drive::Low };
        self.b.mcu.driver_schedule(driver, drive, time);
    }

    /// Have NSS fall in 2 cycles, and return the cycle.
    pub(super) fn select(&mut self) -> u64 {
        let cycle = self.b.now() + 2;
        self.drive(self.nss, false, cycle);
        cycle
    }

    /// Have the controller send `bits` from the cycle `start` on, and return
    /// the cycles of the edges of SCK that capture them.
    pub(super) fn clock(&mut self, start: u64, bits: &[u8]) -> Vec<u64> {
        let (idle, cpha) = (self.cr1 & CPOL != 0, self.cr1 & CPHA != 0);
        let half = self.half;
        let mut captures = Vec::new();
        for (&bit, start) in bits.iter().zip((start..).step_by(2 * half as usize)) {
            let (leading, trailing) = (start + half, start + 2 * half);
            self.drive(self.mosi, bit == 1, if cpha { leading } else { start });
            self.drive(self.sck, !idle, leading);
            self.drive(self.sck, idle, trailing);
            captures.push(if cpha { trailing } else { leading });
        }
        captures
    }

    /// What the controller finds on MISO at the edges `captures`.
    pub(super) fn miso(&self, captures: &[u64]) -> Vec<Level> {
        let nets = self.b.mcu.nets();
        let time = |&cycle| self.b.mcu.time_of_cycle(cycle);
        captures.iter().map(|cycle| nets.level_before(self.b.miso, time(cycle))).collect()
    }

    /// Run to `cycle`, where something stops the run, and return why. A fault
    /// stops it a cycle later.
    #[track_caller]
    fn stops(&mut self, cycle: u64) -> String {
        let time = self.b.mcu.time_of_cycle(cycle + 1);
        self.b.mcu.advance_to(time).unwrap_err().to_string()
    }

    pub(super) fn clean(&self) {
        assert!(self.b.mcu.sim.findings().is_empty(), "{:?}", self.b.mcu.sim.findings());
    }
}

pub(super) fn levels(bits: &[u8]) -> Vec<Level> {
    bits.iter().map(|&bit| if bit == 1 { Level::High } else { Level::Low }).collect()
}

/// A target sends and receives a frame in each mode, and has it in RXFIFO at
/// the edge that captures the last bit.
///
/// RM0490 rev 6 section 27.5.2: "data is shifted synchronously on the SCK clock
/// edges provided by the master". Section 27.5.6 has the modes. Section 27.5.9:
/// "When the dedicated frame transaction is finished, the RXNE flag is raised.
/// The last bit is just sampled".
#[test]
fn a_target_exchanges_bytes_in_each_mode() {
    for mode in [0, CPHA, CPOL, CPOL | CPHA] {
        let mut p = pair(mode, BYTES);
        p.b.send(0xA5).send(0x0F);
        let start = p.select() + 8;
        let captures = p.clock(start, &[bits(0x3C), bits(0xC5)].concat());
        assert_eq!(p.b.until(RXNE, true), captures[7], "mode {mode}");
        assert_eq!(p.b.receive(), 0x3C, "mode {mode}");
        assert_eq!(p.b.until(RXNE, true), captures[15], "mode {mode}");
        assert_eq!(p.b.receive(), 0xC5, "mode {mode}");
        let sent = [bits(0xA5), bits(0x0F)].concat();
        assert_eq!(p.miso(&captures), levels(&sent), "mode {mode}");
        p.clean();
    }
}

/// LSBFIRST and DS shape a target's frames as they do a controller's.
///
/// RM0490 rev 6 section 27.5.6: the data frame size "can be set from 4-bit up
/// to 16-bit length and the setting applies for both transmission and
/// reception."
#[test]
fn a_target_takes_16_bits_and_the_lowest_bit_first() {
    let mut p = pair(LSBFIRST, SIXTEEN);
    p.b.set(reg::DR, 0x1234);
    let start = p.select() + 8;
    let mut data = [bits(0xAB), bits(0xCD)].concat();
    data.reverse();
    let captures = p.clock(start, &data);
    assert_eq!(p.b.until(RXNE, true), captures[15]);
    assert_eq!(p.b.read(reg::DR), 0xABCD);
    let mut sent = [bits(0x12), bits(0x34)].concat();
    sent.reverse();
    assert_eq!(p.miso(&captures), levels(&sent));
}

/// MISO is driven while NSS is low, from the edge of HCLK that sees it.
///
/// RM0490 rev 6 section 27.5.9, "Communication diagrams", note 1: "The slave
/// starts to control MISO line as NSS is active and SPI is enabled, and is
/// disconnected from the line when one of them is released." DS13867 rev 4
/// table 62: ta(SO) is 9 to 34 ns, and tdis(SO) 9 to 16 ns, both under a period
/// of HCLK.
#[test]
fn miso_is_driven_while_nss_is_low() {
    let mut p = pair(0, BYTES);
    p.b.send(0x80);
    assert_eq!(p.b.level(p.b.miso), Level::Floating);
    let low = p.select();
    let high = low + 20;
    p.drive(p.nss, true, high);
    p.b.at(high + 10);
    let edges = p.b.edges(p.b.miso, low - 1);
    assert_eq!(edges, [(low, Level::High), (high, Level::Floating)]);
    p.clean();
}

/// BSY is set from the first edge of a frame until the capture of its last bit,
/// and TXFIFO gives its data at that first edge.
///
/// RM0490 rev 6 section 27.5.10: BSY is cleared "In Slave mode, when the BSY
/// flag is set to '0' for at least one SPI clock cycle between each data
/// transfer".
#[test]
fn a_targets_bsy_is_low_between_frames() {
    let mut p = pair(0, BYTES);
    p.b.send(1).send(2);
    let start = p.select() + 8;
    let captures = p.clock(start, &[bits(0), bits(0)].concat());
    p.b.at(captures[0] - 1);
    assert_eq!(p.b.read(reg::SR) & (BSY | FTLVL), 2 << 11);
    p.b.at(captures[0]);
    assert_eq!(p.b.read(reg::SR) & (BSY | FTLVL), BSY | 1 << 11);
    assert_eq!(p.b.until(BSY, false), captures[7]);
    assert_eq!(p.b.until(BSY, true), captures[8]);
    assert_eq!(captures[8] - captures[7], 2 * HALF, "an SPI clock cycle");
    assert_eq!(p.b.until(BSY, false), captures[15]);
}

/// A target without data puts a level nobody knows on MISO, and still receives.
///
/// RM0490 rev 6 section 27.5.9: "there is no underflow error signal for master
/// or slave in SPI mode, and data from the slave is always transacted and
/// processed by the master even if the slave could not prepare it correctly in
/// time".
#[test]
fn a_target_without_data_sends_nobody_knows_what() {
    let mut p = pair(0, BYTES);
    p.b.send(0xFF);
    let start = p.select() + 8;
    let captures = p.clock(start, &[bits(0x11), bits(0x22)].concat());
    p.b.at(captures[15] + 2 * HALF);
    assert_eq!(p.miso(&captures), [[Level::High; 8], [Level::Unknown; 8]].concat());
    assert_eq!((p.b.receive(), p.b.receive()), (0x11, 0x22));
    p.clean();
}

/// A target whose NSS is high ignores SCK and MOSI.
///
/// RM0490 rev 6 section 27.5.5: "In slave mode, the NSS works as a standard
/// 'chip select' input".
#[test]
fn a_target_that_is_not_selected_ignores_the_clock() {
    let mut p = pair(0, BYTES);
    p.b.send(0x55);
    let start = p.b.now() + 8;
    let captures = p.clock(start, &bits(0xFF));
    p.b.at(captures[7] + 2 * HALF);
    assert_eq!(p.b.read(reg::SR) & (RXNE | BSY | FTLVL), 1 << 11);
    assert_eq!(p.miso(&captures), [Level::Floating; 8]);
    p.clean();
}

/// With SSM, SSI selects the target, whatever NSS is.
///
/// RM0490 rev 6 section 27.9.1, SSI: "The value of this bit is forced onto the
/// NSS pin and the I/O value of the NSS pin is ignored."
#[test]
fn ssi_selects_a_target_with_ssm() {
    let mut p = pair(SSM | SSI, BYTES);
    p.b.send(0xFF);
    let later = p.b.now() + 4;
    p.b.at(later);
    assert_eq!(p.b.level(p.b.miso), Level::Floating);
    p.b.set(reg::CR1, SSM | SPE);
    let start = p.b.now() + 2;
    let captures = p.clock(start, &bits(0x5A));
    assert_eq!(p.b.until(RXNE, true), captures[7]);
    assert_eq!(p.b.receive(), 0x5A);
    assert_eq!(p.miso(&captures), [Level::High; 8]);
    p.clean();
}

/// With RXONLY a target receives and leaves MISO alone.
///
/// RM0490 rev 6 section 27.5.2: "In slave configuration, the MISO output is
/// disabled and the pin can be used as a GPIO. The slave continues to receive
/// data from the MOSI pin while its slave select signal is active."
#[test]
fn a_receive_only_target_leaves_miso_alone() {
    let mut p = pair(RXONLY, BYTES);
    let start = p.select() + 8;
    let captures = p.clock(start, &bits(0x96));
    assert_eq!(p.b.until(RXNE, true), captures[7]);
    assert_eq!(p.b.receive(), 0x96);
    assert_eq!(p.miso(&captures), [Level::Floating; 8]);
}

/// In half-duplex mode a target sends and receives on MISO.
///
/// RM0490 rev 6 section 27.9.1, BIDIOE: "In master mode, the MOSI pin is used
/// and in slave mode, the MISO pin is used."
#[test]
fn a_half_duplex_target_uses_miso_both_ways() {
    let mut p = pair(BIDIMODE | BIDIOE, BYTES);
    p.b.send(0xC3);
    let start = p.select() + 8;
    let captures = p.clock(start, &bits(0xFF));
    let end = captures[7] + 4 * HALF;
    p.b.at(end);
    assert_eq!(p.miso(&captures), levels(&bits(0xC3)));
    assert_eq!(p.b.read(reg::SR) & (RXNE | OVR), 0, "a target that sends receives nothing");

    p.b.set(reg::CR1, BIDIMODE | SPE);
    let start = end + 8;
    p.b.answer(p.b.miso, start, &[0x69]);
    let captures = p.clock(start, &bits(0xFF));
    assert_eq!(p.b.until(RXNE, true), captures[7]);
    assert_eq!(p.b.receive(), 0x69);
    p.clean();
}

/// A fifth byte that finds RXFIFO full is lost, and sets OVR.
///
/// RM0490 rev 6 section 27.5.11: "An overrun condition occurs when data is
/// received by a master or slave and the RXFIFO has not enough space".
#[test]
fn a_target_that_is_not_read_overruns() {
    let mut p = pair(RXONLY, BYTES);
    let start = p.select() + 8;
    let captures = p.clock(start, &[1, 2, 3, 4, 5].map(bits).concat());
    p.b.at(captures[39] - 1);
    assert_eq!(p.b.read(reg::SR) & OVR, 0);
    p.b.at(captures[39]);
    assert_eq!(p.b.read(reg::SR) & OVR, OVR);
    assert_eq!([(); 4].map(|()| p.b.receive()), [1, 2, 3, 4]);
}

/// NSS has to fall 4 periods of PCLK before SCK, and rise 2 after it.
///
/// DS13867 rev 4 table 62: tsu(NSS) is 4 TPCLK, and th(NSS) 2 TPCLK.
#[test]
fn nss_too_close_to_sck_is_a_finding() {
    for (gap, fine) in [(3, false), (4, true)] {
        let mut p = pair(RXONLY, BYTES);
        let start = p.select() + gap - HALF.min(gap);
        p.half = HALF.min(gap);
        p.clock(start, &[1]);
        let edge = start + p.half;
        if fine {
            p.b.at(edge);
        } else {
            let text = p.stops(edge);
            assert!(text.contains("SPI1_NSS_IN"), "{text}");
        }
    }
    for (gap, fine) in [(1, false), (2, true)] {
        let mut p = pair(RXONLY, BYTES);
        let start = p.select() + 8;
        let last = p.clock(start, &bits(0))[7] + HALF;
        p.drive(p.nss, true, last + gap);
        if fine {
            p.b.at(last + gap);
        } else {
            let text = p.stops(last + gap);
            assert!(text.contains("SPI1_NSS_IN"), "{text}");
        }
    }
}

/// SCK may be as fast as fPCLK / 2, whatever its phase against HCLK, and a
/// faster one is a finding.
///
/// RM0490 rev 6 section 27.2: "Slave mode frequency up to fPCLK/2".
#[test]
fn an_sck_above_half_of_pclk_is_a_finding() {
    // Half a period of SCK, in quarters of a cycle, and when it starts.
    for (half, start, fine) in [(4, 0, true), (4, 1, true), (4, 3, true), (3, 0, false)] {
        let mut p = pair(RXONLY, BYTES);
        p.b.mcu.sim.drive(p.mosi, Drive::Low);
        let from = p.select() + 8;
        let quarter = Time::from_ps(1_000_000_000_000 / 12_000_000 / 4);
        for edge in 0..16 {
            let high = if edge % 2 == 0 { Drive::High } else { Drive::Low };
            let at = start + half * edge;
            let time = p.b.mcu.time_of_cycle(from + at / 4) + quarter * (at % 4);
            p.b.mcu.driver_schedule(p.sck, high, time);
        }
        let result = p.b.mcu.advance_to(p.b.mcu.time_of_cycle(from + 20));
        if fine {
            assert_eq!(result, Ok(Stop::Deadline), "from {start}");
            assert_eq!(p.b.receive(), 0);
        } else {
            let text = result.unwrap_err().to_string();
            assert!(text.contains("faster than its maximum clock frequency"), "{text}");
        }
    }
}

/// SPE cleared during the last frame that a target sends lets it end, and BSY
/// falls with its last bit.
///
/// ES0568 rev 4 section 2.10.2 and ES0418 rev 6 section 2.14.2: "Disable SPI by
/// clearing the SPE bit mandatorily before the end of the frame transfer. Poll
/// the BSY bit until it becomes low, which signals the end of transfer."
#[test]
fn clearing_spe_in_the_last_frame_of_a_target_lets_it_end() {
    let mut p = pair(0, BYTES);
    p.b.send(0x5A).send(0xC3);
    let start = p.select() + 8;
    let captures = p.clock(start, &[bits(0x11), bits(0x22)].concat());
    assert_eq!(
        p.b.at(captures[2]).write(reg::CR1, 0),
        refused("clearing SPE while a frame is under way or waits in TXFIFO")
    );
    p.b.at(captures[10]).set(reg::CR1, 0);
    assert_eq!(
        p.b.write(reg::CR1, SPE),
        refused("setting SPE before the last frame since it was cleared has ended")
    );
    assert_eq!(p.b.until(BSY, false), captures[15]);
    p.b.at(captures[15] + HALF + 2);
    assert_eq!(p.miso(&captures), levels(&[bits(0x5A), bits(0xC3)].concat()));
    assert_eq!(p.b.level(p.b.miso), Level::Floating);
    assert_eq!((p.b.receive(), p.b.receive()), (0x11, 0x22));
    p.b.set(reg::CR1, SPE);
    p.clean();
}

/// What no document describes is a fault: a frame that NSS cuts short, one that
/// starts away from SCK's idle level, and SPE cleared within one that is only
/// received.
///
/// RM0490 rev 6 section 27.5.8: "The SCK signal must be settled at an idle
/// state level corresponding to the selected polarity before the SPI slave is
/// enabled."
#[test]
fn a_broken_frame_is_a_fault() {
    let mut p = pair(RXONLY, BYTES);
    let start = p.select() + 8;
    let captures = p.clock(start, &bits(0));
    p.drive(p.nss, true, captures[4] + 3);
    let text = p.stops(captures[4] + 3);
    assert!(text.contains("deselected in the middle of a frame"), "{text}");

    let mut p = pair(RXONLY, BYTES);
    p.drive(p.sck, true, p.b.now() + 1);
    let low = p.select();
    p.drive(p.sck, false, low + 8);
    let text = p.stops(low + 8);
    assert!(text.contains("SCK away from its idle level"), "{text}");

    let mut p = pair(RXONLY, BYTES);
    let start = p.select() + 8;
    let captures = p.clock(start, &bits(0));
    assert_eq!(
        p.b.at(captures[4]).write(reg::CR1, RXONLY),
        refused("clearing SPE while a frame is under way or waits in TXFIFO")
    );
    p.b.at(captures[7] + HALF).set(reg::CR1, RXONLY);
}

/// A selected target whose SCK floats, or whose NSS does, is a finding.
///
/// RM0490 rev 6 section 27.5.8, as above.
#[test]
fn a_floating_input_of_a_target_is_a_finding() {
    for (nss, sck, net) in
        [(Drive::Low, Drive::HighZ, "SPI1_SCK_IN"), (Drive::HighZ, Drive::Low, "SPI1_NSS_IN")]
    {
        let mut p = pair(RXONLY, BYTES);
        p.b.mcu.sim.drive(p.sck, sck);
        let later = p.b.now() + 2;
        p.b.at(later).mcu.sim.drive(p.nss, nss);
        let text = p.stops(later + 2);
        assert!(text.contains(net) && text.contains("an SPI target"), "{text}");
    }
}

/// Setting MSTR turns a target that is idle into a controller.
///
/// RM0490 rev 6 section 27.5.4: "both stay at slave mode by default. Once one
/// node wants to overtake control on the bus, it switches itself into master
/// mode".
#[test]
fn a_target_becomes_a_controller_with_mstr() {
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, 2 << 3 | SSM | SSI | SPE);
    let later = b.now() + 2;
    b.at(later);
    assert_eq!(b.level(b.sck), Level::Floating);
    b.set(reg::CR1, CONTROLLER | SPE);
    let start = b.now() + 1;
    b.send(0x42);
    assert_eq!(b.until(RXNE, true), start + 16 * HALF);
    assert_eq!(b.receive(), 0x42);
}

/// A G071 with SPI1 and SPI2 on its pins and connected to each other, SPI1 as
/// the controller, and the address of SPI2. Both have their clocks, and are not
/// set up.
///
/// DS12232 rev 5 table 13: SPI2 is on PA0 with AF0, on PA8 with AF1, on PA9
/// with AF4 and on PA10 with AF0.
#[cfg(feature = "stm32g0")]
pub(super) fn two_spis() -> (Bench, u32) {
    let mut b = board(Config::new(stm32g071::device()).skip_start_up(), SLEEP);
    let pin = |b: &Bench, name| b.mcu.pad(name).unwrap();
    let [sck, nss, miso, mosi] = ["PA0", "PA8", "PA9", "PA10"].map(|name| pin(&b, name));
    let timing = Timing::same(Time::ZERO, Time::ZERO, Time::ZERO);
    for (from, to) in [(b.sck, sck), (b.nss, nss), (b.mosi, mosi), (miso, b.miso)] {
        let mut sim = b.mcu.sim.build(b.bench);
        // NSS idles high.
        let pull = sim.driver_add(from, Electrical::PLACEHOLDER);
        let input = In::new(&sim, from);
        let output = Out::delayed(&mut sim, to, Time::ZERO, Electrical::PLACEHOLDER);
        buffer(&mut sim, input, [], |_| Some(true), output, timing);
        b.mcu.sim.drive(pull, if from == b.nss { Drive::PullUp } else { Drive::PullDown });
    }
    b.set_up();
    b.mcu.write(GPIOA + 0x24, Size::Word, 0x041).unwrap(); // AFRH
    let moder = b.mcu.read(GPIOA, Size::Word).unwrap();
    let af = 0b10 | 0b10_1010 << 16;
    b.mcu.write(GPIOA, Size::Word, moder & !(0b11 | 0b11_1111 << 16) | af).unwrap();
    b.mcu.write(0x4002_103C, Size::Word, 1 << 14).unwrap(); // RCC_APBENR1
    let settled = b.now() + 4;
    b.at(settled);
    (b, 0x4000_3800)
}

/// SPI1 as the controller and SPI2 as the target exchange bytes, with NSS
/// driven by SPI1's SSOE.
///
/// RM0444 rev 6 figure 356, "Full-duplex single master/ single slave
/// application".
#[cfg(feature = "stm32g0")]
#[test]
fn spi1_and_spi2_talk_to_each_other() {
    let (mut b, spi2) = two_spis();
    b.mcu.write(spi2 + reg::CR2, Size::Half, BYTES).unwrap();
    b.mcu.write(spi2 + reg::CR1, Size::Half, SPE).unwrap();
    for byte in [0x9F, 0x01] {
        b.mcu.write(spi2 + reg::DR, Size::Byte, byte).unwrap();
    }
    b.set(reg::CR2, BYTES | SSOE).set(reg::CR1, MSTR | 2 << 3 | SPE);
    let selected = b.now() + 8;
    b.at(selected).send(0x12).send(0xFE);
    b.until(BSY, false);
    assert_eq!((b.receive(), b.receive()), (0x9F, 0x01));
    let mut target = || b.mcu.read(spi2 + reg::DR, Size::Byte).unwrap();
    assert_eq!((target(), target()), (0x12, 0xFE));
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}
