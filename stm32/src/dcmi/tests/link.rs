//! Tests of the PSSI, with the other side of the bus.

use super::pssi::{
    CKPOL, DEPOL, DERDYCFG, DMAEN, EDM, ENABLE, OUTEN, OVR, RDYPOL, RTT1B, RTT4B, fastest, reg,
};
use super::*;
use crate::dma::u5::tests::{FIXED_WORDS, GPDMA, channel};
use crate::dma::u5::{DINC, DREQ, SINC};

const PSSI_BY: &str = "a PSSI";

// DERDYCFG, section 42.5.1.
const RDY_ONLY: u32 = 1 << 18;
const DE_ONLY: u32 = 2 << 18;
const BOTH: u32 = 3 << 18;

/// The pads of the data lines, DE and RDY.
const D0: &str = DATA_PADS[0].0;
const DE: &str = HSYNC_PAD.0;
const RDY: &str = VSYNC_PAD.0;

/// A bench with the PSSI enabled with `cr`, and the clock low.
fn enabled(cr: u32) -> Bench {
    enabled_on(bench(), cr)
}

fn enabled_on(mut b: Bench, cr: u32) -> Bench {
    b.set(PSSI + reg::CR, cr).set(PSSI + reg::CR, cr | ENABLE).pass(HALF);
    b
}

impl Bench {
    /// A period of PDCK, with the lines changing as it rises and read as it
    /// falls, as with CKPOL clear. Runs `at_fall` right before it falls.
    #[track_caller]
    fn period<T>(&mut self, at_fall: impl FnOnce(&mut Bench) -> T) -> T {
        self.drive(Line::Clock, true).pass(HALF);
        let result = at_fall(self);
        self.drive(Line::Clock, false).pass(HALF);
        result
    }

    /// Send `value` on `lines` data lines to the PSSI.
    #[track_caller]
    fn put(&mut self, value: u32, lines: usize) -> &mut Self {
        self.data_drive(value, lines).period(|_| {});
        self
    }

    /// What the PSSI has on its `lines` data lines, if they have known levels.
    fn lines(&self, lines: usize) -> Option<u32> {
        let bits = DATA_PADS[..lines].iter().enumerate();
        bits.map(|(bit, pad)| Some(u32::from(self.pad(pad.0).bit()?) << bit)).sum()
    }

    /// The data of the next `count` periods.
    #[track_caller]
    fn sent(&mut self, count: usize, lines: usize) -> Vec<Option<u32>> {
        (0..count).map(|_| self.period(|b| b.lines(lines))).collect()
    }

    fn overrun(&mut self) -> bool {
        let is_set = self.get(PSSI + reg::RIS) == OVR;
        self.set(PSSI + reg::ICR, OVR);
        is_set
    }
}

/// Section 42.3.4 and tables 423 and 424: "The least-significant byte [...]
/// correspond to the first byte transferred".
#[test]
fn received_data_are_packed_into_words() {
    let mut b = enabled(0);
    b.put(0x11, 8).put(0x22, 8).put(0x33, 8).put(0x44, 8);
    assert_eq!(b.get(PSSI + reg::DR), 0x4433_2211);
    let mut b = enabled(EDM);
    b.put(0xA55A, 16).put(0x1234, 16);
    assert_eq!(b.get(PSSI + reg::DR), 0x1234_A55A);
    assert!(!b.overrun());
}

#[test]
fn sent_data_are_taken_from_words() {
    let mut b = enabled(OUTEN);
    b.set(PSSI + reg::DR, 0x4433_2211);
    assert_eq!(b.sent(4, 8), [0x11, 0x22, 0x33, 0x44].map(Some));
    let mut b = enabled(OUTEN | EDM);
    b.set(PSSI + reg::DR, 0x1234_A55A);
    assert_eq!(b.sent(2, 16), [0xA55A, 0x1234].map(Some));
    assert!(!b.overrun());
}

/// Section 42.3.3: with CKPOL clear the inputs are sampled on the falling edge
/// and the outputs driven on the rising one, and with it set the other way.
#[test]
fn ckpol_selects_the_edges() {
    for ckpol in [0, CKPOL] {
        let mut b = bench();
        b.drive(Line::Clock, ckpol != 0).data_drive(1, 8).pass(HALF);
        b.set(PSSI + reg::CR, ckpol | ENABLE);
        b.drive(Line::Clock, ckpol == 0).pass(HALF);
        assert_eq!(b.get(PSSI + reg::SR), 0);
        b.drive(Line::Clock, ckpol != 0).pass(HALF);
        assert_eq!(b.get(PSSI + reg::SR), RTT1B);
        let mut b = bench();
        b.drive(Line::Clock, ckpol == 0).pass(HALF);
        b.set(PSSI + reg::CR, OUTEN | ckpol | ENABLE).set(PSSI + reg::DR, 0x0201);
        b.drive(Line::Clock, ckpol != 0).pass(HALF);
        assert_eq!(b.lines(8), None);
        b.drive(Line::Clock, ckpol == 0).pass(HALF);
        assert_eq!(b.lines(8), Some(1));
    }
}

/// Section 42.3.5: "If PSSI_DE is active, the sampled data is saved in the
/// FIFO. Otherwise, the sampled data is considered invalid and discarded."
#[test]
fn a_receiver_takes_data_while_de_is_active() {
    for (cr, polarity) in [(DE_ONLY, false), (DE_ONLY | DEPOL, true)] {
        let mut b = bench();
        b.drive(Line::Hsync, !polarity).pass(HALF).set(PSSI + reg::CR, cr | ENABLE);
        for (value, is_valid) in [(1, true), (9, false), (2, true), (3, true), (9, false)] {
            b.drive(Line::Hsync, is_valid == polarity).put(value, 8);
        }
        assert_eq!(b.get(PSSI + reg::DR), 0x0003_0201);
    }
}

/// Section 42.3.4: "If the ready signal (PSSI_RDY) is disabled in receive mode,
/// an overrun error is generated when a clock active edge occurs when the FIFO
/// is full. In this case, the input data is lost."
#[test]
fn a_receiver_without_rdy_overruns() {
    let mut b = enabled(0);
    for n in 0..32 {
        b.put(n, 8);
    }
    assert!(!b.overrun());
    b.put(99, 8);
    assert!(b.overrun());
    let words: Vec<_> = (0..8).map(|_| b.get(PSSI + reg::DR)).collect();
    assert_eq!(words, (0..8).map(|n| 0x0302_0100 + 0x0404_0404 * n).collect::<Vec<_>>());
    assert_eq!(b.get(PSSI + reg::SR), 0);
}

/// Section 42.3.5: the PSSI "drives PSSI_RDY one PSSI_PDCK half cycle after it
/// samples the data", active "If the FIFO has enough free space to receive more
/// data". "The transmitting device must repeat the current data".
#[test]
fn a_receiver_says_when_it_is_full() {
    for (cr, polarity) in [(RDY_ONLY, Level::Low), (RDY_ONLY | RDYPOL, Level::High)] {
        let mut b = enabled(cr | EDM);
        assert_eq!(b.pad(RDY), polarity);
        for n in 0..16 {
            assert_eq!(b.data_drive(n, 16).period(|b| b.pad(RDY)), polarity);
        }
        assert_eq!(b.pad(RDY), polarity, "until half a cycle later");
        for _ in 0..2 {
            assert_ne!(b.data_drive(16, 16).period(|b| b.pad(RDY)), polarity);
        }
        assert!(!b.overrun());
        assert_eq!(b.get(PSSI + reg::DR), 0x0001_0000);
        assert_eq!(b.data_drive(16, 16).period(|b| b.pad(RDY)), polarity);
        for _ in 0..7 {
            b.get(PSSI + reg::DR);
        }
        assert_eq!(b.mcu.read(PSSI + reg::DR, Size::Half).unwrap(), 16);
        assert_eq!(b.get(PSSI + reg::SR), 0);
    }
}

/// Section 42.3.5: "If a new 8 or 16-bit data [...] is available [...], this
/// data is output on the data outputs (D[15:0]) and the PSSI_DE output becomes
/// active on the current PSSI_PDCK edge. Otherwise [...], the D[15:0] outputs
/// remains unchanged on the next clock edge and the PSSI_DE output becomes
/// inactive."
#[test]
fn a_sender_says_when_it_has_data() {
    for (cr, polarity) in [(DE_ONLY, Level::Low), (DE_ONLY | DEPOL, Level::High)] {
        let mut b = enabled(OUTEN | cr);
        assert_ne!(b.pad(DE), polarity);
        assert_ne!(b.period(|b| b.pad(DE)), polarity);
        b.mcu.write(PSSI + reg::DR, Size::Byte, 0x5A).unwrap();
        assert_eq!(b.period(|b| (b.pad(DE), b.lines(8))), (polarity, Some(0x5A)));
        let (level, lines) = b.period(|b| (b.pad(DE), b.lines(8)));
        assert!(level != polarity && lines == Some(0x5A));
        assert!(!b.overrun());
    }
}

/// Section 42.3.4: "If the data enable signal (PSSI_DE) is disabled in transmit
/// mode, an underrun error is generated when a clock active edge occurs when
/// the FIFO is empty. In this case, unpredictable data are output."
#[test]
fn a_sender_without_de_underruns() {
    let mut b = enabled(OUTEN);
    b.mcu.write(PSSI + reg::DR, Size::Byte, 0x5A).unwrap();
    assert_eq!(b.sent(1, 8), [Some(0x5A)]);
    assert!(!b.overrun());
    assert_eq!(b.sent(1, 8), [None]);
    assert!(b.overrun());
}

/// Section 42.3.5: "If the PSSI_RDY signal is inactive, the PSSI keeps the same
/// data (D[15:0]) and PSSI_DE signals that valid data are available during the
/// next PSSI_PDCK clock cycle."
#[test]
fn a_sender_repeats_what_was_not_taken() {
    let mut b = bench();
    b.drive(Line::Vsync, true).pass(HALF);
    b.set(PSSI + reg::CR, OUTEN | BOTH | DEPOL | RDYPOL | ENABLE).set(PSSI + reg::DR, 0x0403_0201);
    let mut taken = Vec::new();
    for is_ready in [true, false, false, true, true, true, false, true] {
        let (data, de) =
            b.drive(Line::Vsync, is_ready).period(|b| (b.lines(8).unwrap(), b.pad(DE)));
        taken.push((data, de == Level::High));
    }
    let valid = [1, 2, 2, 2, 3, 4].map(|data| (data, true));
    assert_eq!(taken[..6], valid);
    assert_eq!(taken[6..], [(4, false); 2]);
    assert!(!b.overrun());
}

/// Section 42.5.1, DERDYCFG: RDY mapped to the pin of DE, and DE to that of
/// RDY. "it is still the RDYPOL bit which determines its polarity".
#[test]
fn rdy_and_de_may_swap_their_pins() {
    let mut b = enabled(5 << 18 | RDYPOL);
    assert_eq!((b.pad(DE), b.pad(RDY)), (Level::High, Level::Floating));
    for n in 0..33 {
        b.put(n, 8);
    }
    assert_eq!(b.pad(DE), Level::Low);
    let mut b = enabled(OUTEN | 6 << 18 | DEPOL);
    assert_eq!((b.pad(DE), b.pad(RDY)), (Level::Floating, Level::Low));
    b.set(PSSI + reg::DR, 0);
    assert_eq!(b.period(|b| b.pad(RDY)), Level::High);
}

/// Section 42.3.5: with DERDYCFG at 111 or 100, "If either the sender drives
/// the line low (to indicate that the data is not valid) or the receiver drives
/// the line low [...], then both devices know that the data is not being
/// transferred in the current cycle." The pin is open-drain then.
#[test]
fn de_and_rdy_may_share_a_pin() {
    for (config, pad, port, pin) in [(7, DE, 0x4202_0000, 4), (4, RDY, 0x4202_0400, 7)] {
        let wired = |cr| {
            let mut b = bench();
            b.set(port + 4, 1 << pin);
            // The pull-up resistor of the line.
            let (rails, net) = (b.mcu.rails, b.mcu.pad(pad).unwrap());
            let mut r1 = b.mcu.sim.component_build("R1", None).on(rails);
            let pull = r1.driver_add(net, Electrical::PLACEHOLDER);
            drop(r1);
            b.mcu.sim.drive(pull, Drive::PullUp);
            b.pass(HALF).set(PSSI + reg::CR, cr | config << 18 | DEPOL | RDYPOL | ENABLE);
            b.pass(HALF);
            let other = if config == 7 { Line::Hsync } else { Line::Vsync };
            (b, other)
        };
        let (mut b, other) = wired(0);
        assert_eq!(b.pad(pad), Level::High);
        b.put(1, 8);
        b.put_drive(other, Drive::Low);
        b.put(2, 8);
        b.put_drive(other, Drive::HighZ);
        for n in 3..34 {
            b.put(n, 8);
        }
        b.put(99, 8);
        assert_eq!(b.pad(pad), Level::Low, "the FIFO is full");
        assert!(!b.overrun());
        assert_eq!(b.get(PSSI + reg::DR), 0x0504_0301);
        let (mut b, other) = wired(OUTEN);
        assert_eq!(b.pad(pad), Level::Low, "there are no data");
        b.set(PSSI + reg::DR, 0x0403_0201);
        assert_eq!(b.period(|b| (b.lines(8), b.pad(pad))), (Some(1), Level::High));
        b.put_drive(other, Drive::Low);
        assert_eq!(b.sent(2, 8), [Some(2); 2]);
        b.put_drive(other, Drive::HighZ);
        assert_eq!(b.sent(3, 8), [2, 3, 4].map(Some));
        b.period(|_| {});
        assert_eq!(b.pad(pad), Level::Low);
    }
    let what = "DE and RDY of a PSSI on one pin without DEPOL and RDYPOL (PSSI_CR)";
    assert_eq!(bench().refused(PSSI + reg::CR, DERDYCFG | DEPOL | ENABLE), what);
}

/// Section 42.5.2: RTT1B and RTT4B say whether the FIFO is ready for one byte
/// and for four, valid ones or free ones.
#[test]
fn the_status_says_what_the_fifo_is_ready_for() {
    let mut b = enabled(0);
    for expected in [0, RTT1B, RTT1B, RTT1B, RTT1B | RTT4B] {
        assert_eq!(b.get(PSSI + reg::SR), expected);
        b.put(0, 8);
    }
    let mut b = enabled(OUTEN);
    for _ in 0..7 {
        b.set(PSSI + reg::DR, 0);
    }
    assert_eq!(b.get(PSSI + reg::SR), RTT1B | RTT4B);
    b.mcu.write(PSSI + reg::DR, Size::Byte, 0).unwrap();
    assert_eq!(b.get(PSSI + reg::SR), RTT1B);
    for _ in 0..3 {
        b.mcu.write(PSSI + reg::DR, Size::Byte, 0).unwrap();
    }
    assert_eq!(b.get(PSSI + reg::SR), 0);
    assert_eq!(b.refused(PSSI + reg::DR, 0), "a write to PSSI_DR without room in the FIFO");
}

/// Section 42.5.7: what is an access with an "error response", and "the invalid
/// bytes return zeros".
#[test]
fn the_data_register_has_its_rules() {
    let refusal = |cr, read: Option<Size>, offset, size| {
        let mut b = enabled(cr);
        let addr = PSSI + reg::DR + offset;
        what(match read {
            Some(size) => b.mcu.read(addr, size).unwrap_err(),
            None => b.mcu.write(addr, size, 0).unwrap_err(),
        })
    };
    let direction = "a read of PSSI_DR with OUTEN set, or a write with it clear, which is a bus \
                     error,";
    assert_eq!(refusal(0, None, 0, Size::Word), direction);
    assert_eq!(refusal(OUTEN, Some(Size::Word), 0, Size::Word), direction);
    let bytes = "an access to PSSI_DR without its lowest byte, or to a byte with EDM set, which \
                 is a bus error,";
    assert_eq!(refusal(OUTEN, None, 1, Size::Byte), bytes);
    assert_eq!(refusal(OUTEN, None, 2, Size::Half), bytes);
    assert_eq!(refusal(OUTEN | EDM, None, 0, Size::Byte), bytes);
    assert_eq!(refusal(EDM, Some(Size::Byte), 0, Size::Byte), bytes);
    let mut b = bench();
    let disabled = "an access to PSSI_DR with ENABLE clear, which is a bus error,";
    assert_eq!(what(b.mcu.read(PSSI + reg::DR, Size::Word).unwrap_err()), disabled);
    let narrow = "a write to a register of a PSSI but PSSI_DR that is not of a word, which is a \
                  bus error,";
    assert_eq!(what(b.mcu.write(PSSI + reg::CR, Size::Half, 0).unwrap_err()), narrow);
    let mut b = enabled(0);
    b.put(1, 8).put(2, 8).put(3, 8);
    assert_eq!(b.mcu.read(PSSI + reg::DR, Size::Byte).unwrap(), 1);
    assert_eq!(b.get(PSSI + reg::DR), 0x0302);
}

/// Section 42.5.1, ENABLE: "The contents of the FIFO are flushed when ENABLE is
/// cleared to 0", and "When ENABLE=1, the content of PSSI_CR must not be
/// changed". HAL_PSSI_Abort_DMA clears DMAEN then.
#[test]
fn the_configuration_stays_while_enabled() {
    let mut b = enabled(DMAEN);
    b.put(1, 8).set(PSSI + reg::CR, 0).set(PSSI + reg::CR, ENABLE);
    assert_eq!(b.get(PSSI + reg::SR), 0);
    let what = "a change of PSSI_CR with ENABLE set";
    for bit in [OUTEN, DE_ONLY, EDM, RDYPOL, DEPOL, CKPOL] {
        assert_eq!(b.refused(PSSI + reg::CR, ENABLE | bit), what);
    }
    b.set(PSSI + reg::CR, ENABLE | DMAEN).set(PSSI + reg::CR, ENABLE);
    for edm in [1, 2] {
        let what = "a reserved data width of a PSSI (PSSI_CR EDM)";
        assert_eq!(bench().refused(PSSI + reg::CR, edm << 10 | ENABLE), what);
    }
}

/// The pins are free once the PSSI is disabled.
#[test]
fn a_disabled_pssi_lets_go_of_the_pins() {
    let mut b = enabled(OUTEN | DE_ONLY);
    b.set(PSSI + reg::DR, 0).sent(1, 8);
    assert_eq!((b.pad(D0), b.pad(DE)), (Level::Low, Level::Low));
    b.set(PSSI + reg::CR, OUTEN | DE_ONLY).pass(HALF);
    assert_eq!((b.pad(D0), b.pad(DE)), (Level::Floating, Level::Floating));
}

/// Section 42.4: an overrun requests the interrupt with OVR_IE.
#[test]
fn an_underrun_requests_the_interrupt() {
    let mut b = enabled(OUTEN);
    b.period(|_| {});
    assert_eq!((b.get(PSSI + reg::RIS), b.get(PSSI + reg::MIS)), (OVR, 0));
    assert!(!b.interrupt());
    b.set(PSSI + reg::IER, OVR);
    assert_eq!(b.get(PSSI + reg::MIS), OVR);
    assert!(b.interrupt());
    b.set(PSSI + reg::ICR, OVR);
    assert!(!b.interrupt());
}

/// RM0456 rev 7 table 137: request 86. Section 42.3.4: a transfer is initiated
/// with "four valid bytes in receive mode or four empty bytes in transmit
/// mode".
#[test]
fn the_gpdma_serves_the_fifo() {
    let ram = 0x2000_0000;
    let mut b = bench();
    channel(&mut b.mcu, GPDMA, 0, [FIXED_WORDS | DINC, 86, 8, PSSI + reg::DR, ram]).unwrap();
    b.set(PSSI + reg::CR, DMAEN | ENABLE);
    for n in 1..=7 {
        b.put(n, 8);
    }
    b.pass(Time::from_us(5));
    assert_eq!(b.get(ram), 0x0403_0201);
    b.put(8, 8).pass(Time::from_us(5));
    assert_eq!(b.get(ram + 4), 0x0807_0605);

    let mut b = bench();
    for n in 0..16 {
        b.set(ram + 4 * n, 0x0302_0100 + 0x0404_0404 * n);
    }
    let words = FIXED_WORDS | SINC;
    channel(&mut b.mcu, GPDMA, 0, [words, 86 | DREQ, 64, ram, PSSI + reg::DR]).unwrap();
    b.set(PSSI + reg::CR, OUTEN | DMAEN | ENABLE).pass(Time::from_us(20));
    assert_eq!(b.get(PSSI + reg::SR), 0, "the FIFO is full");
    assert_eq!(b.sent(64, 8), (0..64).map(Some).collect::<Vec<_>>());
    assert!(!b.overrun());

    // With DMAEN clear there are no requests.
    let mut b = bench();
    channel(&mut b.mcu, GPDMA, 0, [words, 86 | DREQ, 64, ram, PSSI + reg::DR]).unwrap();
    b.set(PSSI + reg::CR, OUTEN | ENABLE).pass(Time::from_us(20));
    assert_eq!(b.get(PSSI + reg::SR), RTT1B | RTT4B);
}

/// DS14216 rev 5 table 123: the data are there 14 ns after the edge at the
/// latest, and 21 ns below 2.7 V, and hold for 7 ns. DE has 13.5 ns and 6 ns,
/// and by table 124 RDY 13 ns and 6 ns. In DS13086 rev 10 DE has 12.5 ns, and
/// RDY 12 ns, and DS13633 rev 3 is as DS14216.
#[test]
fn the_outputs_come_after_the_edge() {
    let ps = |ps| Time::from_ps(ps);
    for (volts, valid, line) in [
        (3.3, 14_000, u5::Line::U545),
        (1.8, 21_000, u5::Line::U545),
        (3.3, 14_000, u5::Line::U585),
        (1.8, 21_000, u5::Line::U585),
        (3.3, 14_000, u5::Line::U595),
    ] {
        let mut b = bench_of(config_of(line));
        b.mcu.volts_set(volts);
        b.set(PSSI + reg::CR, OUTEN | DE_ONLY | ENABLE).set(PSSI + reg::DR, 0xFF00).pass(HALF);
        let first = b.mcu.now();
        b.period(|_| {});
        assert_eq!(b.edges(D0, first), [(first + ps(valid), Level::Low)]);
        let de_valid = first + ps(if line == u5::Line::U585 { 12_500 } else { 13_500 });
        let de = [(first + ps(6_000), Level::Unknown), (de_valid, Level::Low)];
        assert_eq!(b.edges(DE, first), de);
        let second = b.mcu.now();
        b.period(|_| {});
        let data = [(second + ps(7_000), Level::Unknown), (second + ps(valid), Level::High)];
        assert_eq!(b.edges(D0, second), data);
    }
    for (chip, valid) in
        [(with_vref(), 13_000), (u585(), 12_000), (config_of(u5::Line::U595), 13_000)]
    {
        let mut b = enabled_on(bench_of(chip), RDY_ONLY);
        for n in 0..32 {
            b.put(n, 8);
        }
        let edge = b.mcu.now();
        b.period(|_| {});
        let rdy = [(edge + ps(6_000), Level::Unknown), (edge + ps(valid), Level::High)];
        assert_eq!(b.edges(RDY, edge), rdy);
    }
}

/// DS14216 rev 5 tables 123 and 124: PDCK runs at up to 64 MHz, or 48.5 MHz to
/// send below 2.7 V. In DS13086 rev 10 and DS13633 rev 3 the latter is 47 MHz.
#[test]
fn pdck_is_slower_to_send_at_a_low_voltage() {
    for (line, slow) in
        [(u5::Line::U545, 48_500_000), (u5::Line::U585, 47_000_000), (u5::Line::U595, 47_000_000)]
    {
        let limits = |sends| [false, true].map(|is_low| fastest(sends, is_low, line));
        assert_eq!(limits(false), [64_000_000; 2]);
        assert_eq!(limits(true), [64_000_000, slow]);
    }
}

/// DS14216 rev 5 table 124: the data need 2 ns before the edge and 2.5 ns after
/// it, and DE 1 ns and 2.5 ns. RDY needs neither (table 123). In DS13086 rev 10
/// the data need 2 and 1.5 ns, and DE 0.5 and 2 ns, and in DS13633 rev 3 table
/// 114 DE 1 and 2 ns.
#[test]
fn the_inputs_have_set_up_and_hold_times() {
    use FindingKind::{HoldTime, SetupTime};
    for (chip, is_data, offset, kind) in [
        (u5::Line::U545, true, -2_000, None),
        (u5::Line::U545, true, -1_999, Some(SetupTime)),
        (u5::Line::U545, true, 2_499, Some(HoldTime)),
        (u5::Line::U545, true, 2_500, None),
        (u5::Line::U545, false, -1_000, None),
        (u5::Line::U545, false, -999, Some(SetupTime)),
        (u5::Line::U545, false, 2_499, Some(HoldTime)),
        (u5::Line::U545, false, 2_500, None),
        (u5::Line::U585, true, -2_000, None),
        (u5::Line::U585, true, -1_999, Some(SetupTime)),
        (u5::Line::U585, true, 1_499, Some(HoldTime)),
        (u5::Line::U585, true, 1_500, None),
        (u5::Line::U585, false, -500, None),
        (u5::Line::U585, false, -499, Some(SetupTime)),
        (u5::Line::U585, false, 1_999, Some(HoldTime)),
        (u5::Line::U585, false, 2_000, None),
        (u5::Line::U595, true, 1_499, Some(HoldTime)),
        (u5::Line::U595, true, 1_500, None),
        (u5::Line::U595, false, -1_000, None),
        (u5::Line::U595, false, -999, Some(SetupTime)),
        (u5::Line::U595, false, 1_999, Some(HoldTime)),
        (u5::Line::U595, false, 2_000, None),
    ] {
        let mut b = bench_of(config_of(chip));
        b.drive(Line::Hsync, true).data_drive(0, 8).pass(HALF);
        b.set(PSSI + reg::CR, DE_ONLY | DEPOL | ENABLE).put(0, 8);
        let edge = b.mcu.now() + HALF + HALF;
        b.drive(Line::Clock, true);
        let (line, drive) =
            if is_data { (Line::Data(3), Drive::High) } else { (Line::Hsync, Drive::Low) };
        let at = Time::from_ps(edge.as_ps().checked_add_signed(offset).unwrap());
        b.schedule(line, drive, at);
        b.schedule(Line::Clock, Drive::Low, edge);
        b.schedule(Line::Clock, Drive::High, edge + HALF);
        let time = HALF + HALF + HALF + HALF;
        match kind {
            Some(kind) => assert_eq!(b.stops(time), (kind, PSSI_BY.into()), "{is_data} {offset}"),
            None => _ = b.pass(time),
        }
    }
}
