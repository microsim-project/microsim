//! Tests of SPI1 as a target, with a controller that the test bench plays on
//! NSS, SCK and MOSI. Its SCK runs at fPCLK / 8 unless a test says otherwise.

use microsim_core::sim::net::DriverId;

use super::*;

/// The bench with SPI1 as a target and the controller's pins, NSS high.
struct Pair {
    b: Bench,
    nss: DriverId,
    sck: DriverId,
    mosi: DriverId,
    cr1: u32,
    half: u64,
}

/// SPI1 with `cr2` and then `cr1` and SPE, and SCK idle as CPOL has it.
fn pair(cr1: u32, cr2: u32) -> Pair {
    let mut b = board(SLEEP);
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
    fn drive(&mut self, driver: DriverId, high: bool, cycle: u64) {
        let time = self.b.mcu.time_of_cycle(cycle);
        let drive = if high { Drive::High } else { Drive::Low };
        self.b.mcu.driver_schedule(driver, drive, time);
    }

    /// Have NSS fall in 2 cycles, and return the cycle.
    fn select(&mut self) -> u64 {
        let cycle = self.b.now() + 2;
        self.drive(self.nss, false, cycle);
        cycle
    }

    /// Have the controller send `bits` from the cycle `start` on, and return
    /// the cycles of the edges of SCK that capture them.
    fn clock(&mut self, start: u64, bits: &[u8]) -> Vec<u64> {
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
    fn miso(&self, captures: &[u64]) -> Vec<Level> {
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

    fn clean(&self) {
        assert!(self.b.mcu.sim.findings().is_empty(), "{:?}", self.b.mcu.sim.findings());
    }
}

fn levels(bits: &[u8]) -> Vec<Level> {
    bits.iter().map(|&bit| if bit == 1 { Level::High } else { Level::Low }).collect()
}

/// A target sends and receives a frame in each mode, and has it in RXFIFO at
/// the edge that captures the last bit.
///
/// RM section 27.3.2.1: "data is shifted synchronously on the SCK clock edges
/// provided by the master". Section 27.3.6.1 has the modes. Section 27.3.9.2:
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
/// RM section 27.3.6.2: DS "applies to both sending and receiving".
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

/// MISO is driven while NSS is low, and released two periods of PCLK after it
/// rises.
///
/// RM section 27.3.9.7, note 1: "The slave starts to control MISO line as NSS
/// is active and SPI is enabled, and is disconnected from the line when one of
/// them is released." DS table 5-35: ta(SO) is 0 to 3 Tpclk, and tdis(SO) 2
/// Tpclk + 5 ns to 4 Tpclk + 5 ns.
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
    assert_eq!(edges, [(low, Level::High), (high + 2, Level::Floating)]);
    p.clean();
}

/// BSY is set from the first edge of a frame until the capture of its last bit,
/// and TXFIFO gives its data at that first edge.
///
/// RM section 27.3.10.3: BSY is cleared "In Slave mode, when the BSY flag is
/// set to '0' for at least one SPI clock cycle between each data transfer".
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
/// RM section 27.3.9.2: "there is no underflow error signal for master or slave
/// in SPI mode, and data from the slave is always transacted and processed by
/// the master even if the slave could not prepare it correctly in time".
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

/// With CPHA clear, a target that has run out of data and gets more is a
/// finding, unless SPE is toggled first.
///
/// Puya's application note AN1065 V1.6 section 8: the data is wrong "from the
/// second frame on", the first being "the last data of the previous frame",
/// unless SPE is written 0 and then 1 before each.
#[test]
fn a_target_that_sends_again_without_spe_toggled_is_a_finding() {
    for (mode, toggles, findings) in [(0, false, 1), (0, true, 0), (CPHA, false, 0)] {
        let mut p = pair(mode, BYTES);
        p.b.mcu.sim.allow(FindingKind::Erratum);
        // Two bytes in a row are one transfer.
        p.b.send(0xA5).send(0x0F);
        let start = p.select() + 8;
        let captures = p.clock(start, &[bits(0), bits(0)].concat());
        let end = captures[15] + 2 * HALF;
        p.b.at(end);
        p.clean();
        if toggles {
            p.b.set(reg::CR1, mode).set(reg::CR1, mode | SPE);
        }
        p.b.send(0x3C);
        let start = p.b.now() + 8;
        let captures = p.clock(start, &bits(0));
        p.b.at(captures[7] + 2 * HALF);
        assert_eq!(p.miso(&captures), levels(&bits(0x3C)));
        let kinds = p.b.mcu.sim.findings().iter().map(|finding| finding.kind);
        assert_eq!(kinds.collect::<Vec<_>>(), vec![FindingKind::Erratum; findings]);
    }
}

/// A target whose NSS is high ignores SCK and MOSI.
///
/// RM section 27.3.5: "In slave mode, the NSS works as a standard 'chip select'
/// input".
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
/// RM section 27.4.1, SSI: "The value of this bit is forced onto the NSS pin
/// and the I/O value of the NSS pin is ignored."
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
/// RM section 27.3.2.3: "In slave configuration, the MISO output is disabled
/// and the pin can be used as a GPIO. The slave continues to receive data from
/// the MOSI pin while its slave select signal is active."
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
/// RM section 27.4.1, BIDIOE: "In master mode, the MOSI pin is used and in
/// slave mode, the MISO pin is used."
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
/// RM section 27.3.11.2: "An overrun condition occurs when data is received by
/// a master or slave and the RXFIFO has not enough space".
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
/// DS table 5-35: tsu(NSS) is 4 Tpclk, and th(NSS) 2 Tpclk + 10 ns.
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

/// SCK has to be slower than fPCLK / 4, and with SLVFM may be as fast.
///
/// RM section 27.4.2, SLVFM: with 0 "the speed of the slave mode supporting the
/// fastest SPI clock is less than pclk/4", and with 1 it "can support SPI clock
/// speed in slave mode up to pclk/4. Note: When the speed of SPI clock is less
/// than pclk/4, this register bit must not be set."
#[test]
fn sck_faster_than_slvfm_allows_is_a_finding() {
    for (half, slvfm, refused) in [
        (3, 0, None),
        (2, 0, Some("maximum clock frequency")),
        (2, SLVFM, None),
        (1, SLVFM, Some("maximum clock frequency")),
        (3, SLVFM, Some("slave fast mode")),
    ] {
        let mut p = pair(RXONLY, BYTES | slvfm);
        p.half = half;
        let start = p.select() + 8;
        let last = p.clock(start, &bits(0x81))[7];
        match refused {
            None => assert_eq!(p.b.at(last).receive(), 0x81, "half {half}"),
            Some(what) => {
                let text = p.stops(last);
                assert!(text.contains(what), "{half}: {text}");
            }
        }
    }
}

/// What no document describes is a fault: a frame that NSS cuts short, one that
/// starts away from SCK's idle level, and SPE cleared within one.
///
/// RM section 27.3.8: "The SCK signal must be settled at an idle state level
/// corresponding to the selected polarity before the SPI slave is enabled."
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
    let text = p.b.at(captures[4]).refused(reg::CR1, RXONLY);
    assert!(text.contains("clearing SPE while a frame is under way"), "{text}");
    p.b.at(captures[7] + HALF).set(reg::CR1, RXONLY);
}

/// A selected target whose SCK floats, or whose NSS does, is a finding.
///
/// RM section 27.3.8, as above.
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
/// RM section 27.3.4: "both stay at slave mode by default. Once one node wants
/// to overtake control on the bus, it switches itself into master mode".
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

/// SPI1 as the controller and SPI2 as the target exchange bytes over the board,
/// with NSS driven by SPI1's SSOE.
///
/// RM figure 27-2, "Full-duplex single master/slave application". DS tables 3-3
/// and 3-4: SPI2 is on PA0, PA8, PA9 and PA10 with AF0.
#[test]
fn spi1_and_spi2_talk_to_each_other() {
    const SPI2: u32 = 0x4000_3800;
    let mut b = board(SLEEP);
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
    let moder = b.mcu.read(GPIOA, Size::Word).unwrap();
    let af = 0b10 | 0b10_1010 << 16;
    b.mcu.write(GPIOA, Size::Word, moder & !(0b11 | 0b11_1111 << 16) | af).unwrap();
    b.mcu.write(0x4002_103C, Size::Word, 1 << 14).unwrap(); // RCC_APBENR1
    let settled = b.now() + 4;
    b.at(settled);
    b.mcu.write(SPI2 + reg::CR2, Size::Half, BYTES).unwrap();
    b.mcu.write(SPI2 + reg::CR1, Size::Half, SPE).unwrap();
    for byte in [0x9F, 0x01] {
        b.mcu.write(SPI2 + reg::DR, Size::Byte, byte).unwrap();
    }
    b.set(reg::CR2, BYTES | SSOE).set(reg::CR1, MSTR | 2 << 3 | SPE);
    let selected = b.now() + 8;
    b.at(selected).send(0x12).send(0xFE);
    b.until(BSY, false);
    assert_eq!((b.receive(), b.receive()), (0x9F, 0x01));
    let mut target = || b.mcu.read(SPI2 + reg::DR, Size::Byte).unwrap();
    assert_eq!((target(), target()), (0x12, 0xFE));
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}
