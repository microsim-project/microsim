//! The UART mode of USCI_A and eUSCI_A: UCSYNC clear. SLAU144K chapter 15
//! and SLAU445I chapter 22.
//!
//! [`Uart`] is what [`crate::usci_a`] and [`crate::fr2xx::eusci_a`] hand
//! their UART mode to: it works out what the transmitter and the receiver
//! have done from the edges of BRCLK and the level of RXD since they last
//! looked, from the registers that its module keeps, see [`Registers`].
//!
//! # Baud rate
//!
//! The baud rate generator divides BRCLK by UCBRx with the modulation that
//! UCBRSx gives in low-frequency mode, UCOS16 = 0, and by 16 times UCBRx with
//! that of UCBRFx and UCBRSx in oversampling mode, UCOS16 = 1. UCBRSx gives a
//! bit of a character one BRCLK more in low-frequency mode. In oversampling
//! mode it gives USCI's bit a BITCLK16 more, and eUSCI's a BRCLK more. On
//! USCI, a UCBRx of 0 or 1 leaves the first stage out. SLAU144K sections
//! 15.3.9 to 15.3.11, SLAU445I sections 22.3.9 to 22.3.12.
//!
//! BRCLK is a clock of the clock module or the rises at UCLK's pin, which
//! the board may drive with pulses at any time (see [`Counted`]). A bit
//! then lasts until the rise that ends it, and a bit shorter than BITCLK
//! allows is a finding. Half a BRCLK is from a rise to the next fall, or from
//! that fall to the next rise.
//!
//! # Transmitter
//!
//! A write to UCAxTXBUF clears UCTXIFG. The character moves to the shift
//! register at the next edge of BRCLK, or at the end of the last character's
//! stop bit, which sets UCTXIFG again (SLAU144K section 15.3.8, SLAU445I
//! section 22.3.8). The frame is a start bit, seven or eight data bits, LSB
//! or MSB first, a parity bit if UCPEN is set, and one or two stop bits. With
//! UCTXBRK set, the character, which must be 0, goes out as a break, all bits
//! low, and clears UCTXBRK. TXD is high while the transmitter is idle. The
//! end of each frame sets UCTXCPTIFG, whether UCAxTXBUF holds the next
//! character or not, as SLAZ664S USCI42 says the MSP430FR2433 does.
//!
//! # Receiver
//!
//! RXD is the pin that the port gives the module, or TXD with UCLISTEN set.
//! A low pulse shorter than the deglitch time is ignored, and one longer
//! starts a character at the next edge of BRCLK. A majority vote of three
//! samples decides each bit, the start bit too, which must be low or the
//! receiver waits for the next falling edge. A low start bit sets UCSTTIFG.
//! After the last stop bit's samples the character is complete: a low stop
//! bit sets UCFE, a parity bit that does not match UCPE, and a character
//! whose bits are all low UCBRK, with UCRXERR for UCFE and UCPE. The
//! character goes to UCAxRXBUF and sets UCRXIFG unless it has an error and
//! UCRXEIE is clear, or it is a break and UCBRKIE is set, which loads 0.
//! Loading a character that has not been read sets UCOE and UCRXERR. A read
//! of UCAxRXBUF clears UCRXIFG and the error flags. SLAU144K table 15-1 and
//! sections 15.3.6, 15.3.7 and 15.3.12, SLAU445I table 22-1 and sections
//! 22.3.6, 22.3.7 and 22.3.12.
//!
//! A write to UCAxTXBUF while it still holds a character is a finding, as
//! the user's guides say to wait for UCTXIFG, and so is a pulse on RXD
//! within the deglitch time's range, which may or may not start a
//! character. A sample of RXD that has no level the receiver knows is a
//! finding, as is a change of RXD to one.

use std::ops::{Bound, RangeBounds};

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Changes, Drive, Level, NetId, Nets};
use microsim_core::{Finding, PeripheralFault};

use crate::pin_clock::{Counted, Rises};
use crate::port::{self, Pin};

/// UCAxCTL0's bits, eUSCI's UCAxCTLW0's high byte. SLAU144K section 15.4.1,
/// SLAU445I section 22.4.1.
pub mod ctl0 {
    pub const UCPEN: u8 = 0x80;
    pub const UCPAR: u8 = 0x40;
    pub const UCMSB: u8 = 0x20;
    pub const UC7BIT: u8 = 0x10;
    pub const UCSPB: u8 = 0x08;
    pub const UCMODE: u8 = 0x06;
    pub const UCSYNC: u8 = 0x01;
}

/// UCAxCTL1's bits, eUSCI's UCAxCTLW0's low byte. SLAU144K section 15.4.2,
/// SLAU445I section 22.4.1.
pub mod ctl1 {
    pub const UCSSEL: u8 = 0xC0;
    pub const UCSSEL_ACLK: u8 = 0x40;
    pub const UCRXEIE: u8 = 0x20;
    pub const UCBRKIE: u8 = 0x10;
    pub const UCDORM: u8 = 0x08;
    pub const UCTXADDR: u8 = 0x04;
    pub const UCTXBRK: u8 = 0x02;
    pub const UCSWRST: u8 = 0x01;
}

/// UCAxSTAT's bits, eUSCI's UCAxSTATW's. SLAU144K section 15.4.6, SLAU445I
/// section 22.4.5.
pub mod stat {
    pub const UCLISTEN: u8 = 0x80;
    pub const UCFE: u8 = 0x40;
    pub const UCOE: u8 = 0x20;
    pub const UCPE: u8 = 0x10;
    pub const UCBRK: u8 = 0x08;
    pub const UCRXERR: u8 = 0x04;
    pub const UCADDR: u8 = 0x02;
    pub const UCBUSY: u8 = 0x01;
    /// The flags that a read of UCAxRXBUF clears.
    pub const CLEARED_BY_READ: u8 = UCFE | UCOE | UCPE | UCBRK | UCRXERR | UCADDR;
}

/// The interrupt flags that the UART sets and clears, as eUSCI's UCAxIFG
/// has them. SLAU445I section 22.4.11.
pub mod flags {
    pub const RX: u8 = 0x01;
    pub const TX: u8 = 0x02;
    pub const STT: u8 = 0x04;
    pub const TXCPT: u8 = 0x08;
}

/// For each UCBRFx, the BITCLK16 periods of a bit that are a BRCLK longer:
/// bit n for the nth after the bit starts. SLAU144K table 15-3, SLAU445I
/// table 22-3.
const UCBRF: [u16; 16] = [
    0x0000, 0x0002, 0x8002, 0x8006, 0xC006, 0xC00E, 0xE00E, 0xE01E, 0xF01E, 0xF03E, 0xF83E, 0xF87E,
    0xFC7E, 0xFCFE, 0xFEFE, 0xFFFE,
];

/// What findings name as having noticed them.
const BY: &str = "a UART receiver";

/// What names BITCLK in a finding.
const BY_BITCLK: &str = "a UART's BITCLK";

/// Which module's baud rate generator divides BRCLK.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Generator {
    /// USCI's, SLAU144K section 15.3.9.
    Usci,
    /// eUSCI's, SLAU445I section 22.3.9.
    Eusci,
}

impl Generator {
    /// fmax,BITCLK, the most BITCLK may run at: 2 MHz in SLAS735J "USCI (UART
    /// Mode)", and fBITCLK, 5 MHz in SLASE59F table 5-14.
    pub fn bitclk_max(self) -> u64 {
        match self {
            Generator::Usci => 2_000_000,
            Generator::Eusci => 5_000_000,
        }
    }
}

/// The registers of its module that the UART uses, as their bits are in
/// [`ctl0`], [`ctl1`], [`stat`] and [`flags`].
pub struct Registers<'a> {
    pub ctl0: u8,
    /// The transmitter clears UCTXBRK.
    pub ctl1: &'a mut u8,
    /// UCBRx.
    pub br: u16,
    /// The bits of a character that UCBRSx makes longer: bit n for bit n,
    /// the start bit 0.
    pub brs: u8,
    /// UCBRFx.
    pub brf: u8,
    /// UCOS16.
    pub os16: bool,
    pub generator: Generator,
    /// UCAxSTAT, without UCBUSY.
    pub stat: &'a mut u8,
    pub rxbuf: &'a mut u8,
    pub txbuf: u8,
    pub flags: &'a mut u8,
    /// The shortest and the longest deglitch time: a low pulse on RXD
    /// shorter than the first does not start a character, and one between
    /// them may or may not.
    pub deglitch: (Time, Time),
    /// BRCLK is stopped by a low-power mode.
    pub halted: bool,
}

impl Registers<'_> {
    /// The number of data bits.
    fn data_bits(&self) -> usize {
        if self.ctl0 & ctl0::UC7BIT != 0 { 7 } else { 8 }
    }

    /// The number of bits of a frame, from the start bit to the last stop
    /// bit.
    fn frame_bits(&self) -> usize {
        let parity = usize::from(self.ctl0 & ctl0::UCPEN != 0);
        let stops = if self.ctl0 & ctl0::UCSPB != 0 { 2 } else { 1 };
        1 + self.data_bits() + parity + stops
    }

    /// UCBRSx's modulation of bit `i` of a frame, which "wraps around after
    /// 8 bits but restarts with each new start bit". SLAU144K section
    /// 15.3.9.1, SLAU445I section 22.3.9.1.
    fn m_brs(&self, i: usize) -> u64 {
        u64::from(self.brs >> (i % 8) & 1)
    }

    /// UCBRFx's modulation of the `j`th BITCLK16 period of a bit, of which
    /// the table has 16.
    fn m_brf(&self, j: u64) -> u64 {
        let first_stage = self.generator == Generator::Eusci || self.br > 1;
        match j < 16 && first_stage {
            true => u64::from(UCBRF[usize::from(self.brf)] >> j & 1),
            false => 0,
        }
    }

    /// Whether the oversampling mode is on, and the BRCLKs of a BITCLK16
    /// period before its modulation: UCBRx, or 1 where USCI bypasses the
    /// first stage. SLAU144K section 15.3.9.2.
    fn oversampling(&self) -> Option<u64> {
        self.os16.then_some(u64::from(self.br.max(1)))
    }

    /// The BRCLKs from the start of a bit to the end of its `n`th BITCLK16
    /// period, in oversampling mode with `prescale`.
    fn bitclk16s(&self, prescale: u64, n: u64) -> u64 {
        (0..n).map(|j| prescale + self.m_brf(j)).sum()
    }

    /// The BRCLKs that bit `i` of a frame lasts. SLAU144K section 15.3.11,
    /// SLAU445I section 22.3.11.
    fn brclks(&self, i: usize) -> u64 {
        let m = self.m_brs(i);
        match (self.oversampling(), self.generator) {
            (None, _) => u64::from(self.br) + m,
            (Some(prescale), Generator::Usci) => self.bitclk16s(prescale, 16 + m),
            (Some(prescale), Generator::Eusci) => self.bitclk16s(prescale, 16) + m,
        }
    }

    /// When the majority vote samples bit `i` of a frame, in half BRCLKs
    /// from its start: at N/2 and half a BRCLK either side in low-frequency
    /// mode, and a BITCLK16 apart in oversampling mode. SLAU144K sections
    /// 15.3.9 and 15.3.12, SLAU445I sections 22.3.9 and 22.3.12, whose
    /// formula has eUSCI's middle sample at 8 × UCBRx BRCLKs, with UCBRFx's
    /// modulation of the BITCLK16 periods 0 to 7 + m, and m more, where m is
    /// UCBRSx's modulation of the bit.
    fn samples(&self, i: usize) -> [u64; 3] {
        let m = self.m_brs(i);
        match (self.oversampling(), self.generator) {
            (None, _) => {
                let middle = 2 * (u64::from(self.br) / 2 + m);
                [middle - 1, middle, middle + 1]
            }
            (Some(prescale), Generator::Usci) => {
                [7, 8, 9].map(|n| 2 * self.bitclk16s(prescale, n + m))
            }
            (Some(prescale), Generator::Eusci) => [7, 8, 9].map(|n| {
                let modulation: u64 = (0..n + m).map(|j| self.m_brf(j)).sum();
                2 * (n * prescale + modulation + m)
            }),
        }
    }

    /// When each bit of a frame that starts at `start` starts, if that is
    /// known by now.
    fn bit_starts(&self, clock: Counted, start: Time, nets: &Nets) -> Option<Vec<Time>> {
        let mut starts = vec![start];
        for i in 0..self.frame_bits() - 1 {
            let last = starts[i];
            starts.push(clock.nth_after(nets, last, self.brclks(i))?);
        }
        Some(starts)
    }
}

/// The character in the transmit shift register.
#[derive(Clone, Debug)]
struct Sending {
    /// The levels of the frame's bits, from the start bit.
    bits: Vec<bool>,
    /// The bit that is going out.
    bit: usize,
    /// When it started.
    since: Time,
}

/// A character that the receiver is taking in.
#[derive(Clone, Copy, Debug)]
struct Receiving {
    /// The start edge, which the start bit starts at the next edge of BRCLK
    /// from.
    fell: Time,
    /// The start bit's vote has found it low.
    started: bool,
}

/// What the receiver takes RXD from.
#[derive(Clone, Copy)]
enum Rx {
    /// The pin, read by its thresholds.
    Pin(Pin),
    /// TXD inside the chip, with UCLISTEN set.
    Txd(NetId),
}

impl Rx {
    fn net(self) -> NetId {
        match self {
            Rx::Pin(pin) => pin.net,
            Rx::Txd(net) => net,
        }
    }

    /// RXD's level at `time`.
    fn level_at(self, nets: &Nets, time: Time) -> Level {
        match self {
            Rx::Pin(pin) => nets.reading_at(pin.input, time),
            Rx::Txd(net) => nets.level_at(net, time),
        }
    }

    /// RXD's changes at times in `range`.
    fn changes_in(self, nets: &Nets, range: impl RangeBounds<Time>) -> Changes<'_> {
        match self {
            Rx::Pin(pin) => nets.reading_changes_in(pin.input, range),
            Rx::Txd(net) => nets.changes_in(net, range),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Uart {
    /// RXD's name, like `USCI_A0.RXD`, as the port gives its pin.
    input: String,
    /// The pin that carries RXD, if the package bonds one.
    rxd: Option<Pin>,
    /// The net that TXD is driven on.
    txd: NetId,
    /// When UCAxTXBUF was written, while it holds a character that has not
    /// gone to the shift register.
    pending: Option<Time>,
    sending: Option<Sending>,
    receiving: Option<Receiving>,
    /// The time up to which the receiver has looked at RXD.
    seen: Time,
    /// UCAxRXBUF holds a character that has not been read.
    unread: bool,
    /// BRCLK, unless it has no oscillator.
    clock: Option<Counted>,
    /// Running: UCSWRST is clear in UART mode.
    on: bool,
}

impl Uart {
    /// The UART of the module `name`, which receives from the pin `rxd` and
    /// drives TXD on `txd`.
    pub fn new(name: &str, rxd: Option<Pin>, txd: NetId) -> Uart {
        Uart {
            input: format!("{name}.RXD"),
            rxd,
            txd,
            pending: None,
            sending: None,
            receiving: None,
            seen: Time::ZERO,
            unread: false,
            clock: None,
            on: false,
        }
    }

    /// Start at `now`, as UCSWRST is cleared, with BRCLK `clock`.
    pub fn start(&mut self, clock: Option<Counted>, now: Time) {
        self.stop();
        (self.on, self.clock, self.seen) = (true, clock, now);
    }

    /// Stop, as UCSWRST is set.
    pub fn stop(&mut self) {
        (self.pending, self.sending, self.receiving) = (None, None, None);
        (self.unread, self.clock, self.on) = (false, None, false);
    }

    /// Go on with BRCLK `clock`, as it changes between characters.
    pub fn retime(&mut self, clock: Option<Counted>) {
        if self.on {
            self.clock = clock;
        }
    }

    /// Whether a character is being sent or received, or waits to be sent.
    pub fn busy(&self) -> bool {
        self.pending.is_some() || self.sending.is_some() || self.receiving.is_some()
    }

    /// The level that TXD is driven with while the UART runs: the bit that
    /// goes out, and high while the transmitter is idle.
    pub fn drive(&self) -> Drive {
        match &self.sending {
            Some(sending) if !sending.bits[sending.bit] => Drive::Low,
            _ => Drive::High,
        }
    }

    /// BRCLK while it runs.
    fn running(&self, regs: &Registers) -> Option<Counted> {
        self.clock.filter(|_| self.on && !regs.halted)
    }

    /// What the receiver takes RXD from, while it may receive.
    fn rx(&self, regs: &Registers) -> Option<Rx> {
        match *regs.stat & stat::UCLISTEN {
            _ if !self.on => None,
            0 => self.rxd.map(Rx::Pin),
            _ => Some(Rx::Txd(self.txd)),
        }
    }

    /// The net that the receiver takes RXD from, while it may receive.
    pub fn rx_net(&self, regs: &Registers) -> Option<NetId> {
        self.rx(regs).map(Rx::net)
    }

    /// The time of the next step, if it is known yet.
    pub fn next(&self, regs: &Registers, cx: &BusCx) -> Option<Time> {
        [self.next_tx(regs, cx.nets), self.next_rx(regs, cx)].into_iter().flatten().min()
    }

    // ---- transmitter ----

    /// The time of the transmitter's next step, if it is known by now: the
    /// next bit, or the character in UCAxTXBUF going to the shift register.
    fn next_tx(&self, regs: &Registers, nets: &Nets) -> Option<Time> {
        let clock = self.running(regs)?;
        match (&self.sending, self.pending) {
            (Some(sending), _) => clock.nth_after(nets, sending.since, regs.brclks(sending.bit)),
            (None, Some(written)) => clock.nth_after(nets, written, 1),
            (None, None) => None,
        }
    }

    /// Take the transmitter's next step, at `time`.
    fn step_tx(&mut self, time: Time, regs: &mut Registers, cx: &mut BusCx) {
        if let Some(sending) = &mut self.sending {
            if let Some(finding) =
                self.clock.and_then(|clock| bit_check(clock, regs, (sending.since, time)))
            {
                cx.report(finding);
            }
            sending.bit += 1;
            sending.since = time;
            if sending.bit < sending.bits.len() {
                return;
            }
            self.sending = None;
            *regs.flags |= flags::TXCPT;
        }
        if self.pending.is_some() {
            self.load(time, regs);
        }
    }

    /// Move the character in UCAxTXBUF to the shift register at `time`,
    /// which sets UCTXIFG.
    fn load(&mut self, time: Time, regs: &mut Registers) {
        let data = (0..regs.data_bits()).map(|k| regs.txbuf >> k & 1 != 0);
        let mut data: Vec<bool> = data.collect();
        if regs.ctl0 & ctl0::UCMSB != 0 {
            data.reverse();
        }
        let mut bits = vec![false];
        bits.extend(&data);
        if regs.ctl0 & ctl0::UCPEN != 0 {
            let odd = data.iter().filter(|&&bit| bit).count() % 2 == 1;
            let even = regs.ctl0 & ctl0::UCPAR != 0;
            bits.push(odd == even);
        }
        bits.resize(regs.frame_bits(), true);
        if *regs.ctl1 & ctl1::UCTXBRK != 0 {
            bits.fill(false);
            *regs.ctl1 &= !ctl1::UCTXBRK;
        }
        self.sending = Some(Sending { bits, bit: 0, since: time });
        self.pending = None;
        *regs.flags |= flags::TX;
    }

    /// A write to UCAxTXBUF, which clears UCTXIFG.
    pub fn txbuf_write(&mut self, regs: &mut Registers, cx: &mut BusCx) {
        if self.pending.is_some() {
            cx.report(Finding::busy(cx.time(), "a UART transmitter"));
        }
        self.pending = Some(cx.time());
        *regs.flags &= !flags::TX;
    }

    // ---- receiver ----

    /// The first change of RXD after the receiver last looked that matters
    /// to it while idle: a falling edge, or a change to a level it does not
    /// know. With the level before and after.
    fn next_change(&self, regs: &Registers, cx: &BusCx) -> Option<(Time, Level, Level)> {
        let after = (Bound::Excluded(self.seen), Bound::Unbounded);
        let mut changes = self.rx(regs)?.changes_in(cx.nets, after);
        let change = changes.find(|change| {
            matches!((change.from, change.to), (Level::High, Level::Low))
                || matches!(change.to, Level::Floating | Level::Unknown | Level::Conflict)
        })?;
        Some((change.time, change.from, change.to))
    }

    /// The time of the receiver's next step: the start bit's vote, the end
    /// of the character, or the end of the deglitch time after a falling
    /// edge.
    fn next_rx(&self, regs: &Registers, cx: &BusCx) -> Option<Time> {
        let clock = self.clock.filter(|_| self.on)?;
        if let Some(receiving) = self.receiving {
            let nets = cx.nets;
            let start = clock.at_or_after(nets, receiving.fell)?;
            let starts = regs.bit_starts(clock, start, nets)?;
            let i = if receiving.started { starts.len() - 1 } else { 0 };
            return clock.halves_after(nets, starts[i], regs.samples(i)[2]);
        }
        match self.next_change(regs, cx)? {
            (time, _, Level::Low) => Some(time + regs.deglitch.1),
            (time, _, _) => Some(time),
        }
    }

    /// Take the receiver's next step, at `time`.
    fn step_rx<S: port::Shared>(
        &mut self,
        time: Time,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let clock = self.clock.expect("the receiver runs");
        let Some(receiving) = self.receiving else {
            return self.start_edge::<S>(regs, cx);
        };
        let known = "the bits up to the step are known";
        let start = clock.at_or_after(cx.nets, receiving.fell).expect(known);
        let starts = regs.bit_starts(clock, start, cx.nets).expect(known);
        if !receiving.started {
            if self.vote(clock, starts[0], 0, regs, cx) {
                self.receiving = None;
                self.seen = time;
            } else {
                self.receiving = Some(Receiving { started: true, ..receiving });
                *regs.flags |= flags::STT;
            }
            return Ok(());
        }
        let votes = starts.iter().enumerate();
        let bits: Vec<bool> =
            votes.map(|(i, &start)| self.vote(clock, start, i, regs, cx)).collect();
        let ends = starts.iter().skip(1).copied().chain([time]);
        for bit in starts.iter().copied().zip(ends) {
            if let Some(finding) = bit_check(clock, regs, bit) {
                cx.report(finding);
            }
        }
        self.receiving = None;
        self.seen = time;
        self.received(&bits, regs);
        Ok(())
    }

    /// See to the next change of RXD while the receiver is idle: a low pulse
    /// longer than the deglitch time starts a character.
    fn start_edge<S: port::Shared>(
        &mut self,
        regs: &Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let rx = self.rx(regs).expect("the receiver runs");
        let net = rx.net();
        let Some((at, _, level)) = self.next_change(regs, cx) else { return Ok(()) };
        self.seen = at;
        if *regs.stat & stat::UCLISTEN == 0 && !cx.shared::<S>().inputs().contains(&self.input) {
            return Err(PeripheralFault::Unmodelled {
                what: "a change at a UART's RXD pin while its port has not given it to the UART",
            });
        }
        if level != Level::Low {
            if let Some(finding) = Finding::unclear_input(level, net, at, BY) {
                cx.report(finding);
            }
            return Ok(());
        }
        if regs.halted {
            return Err(PeripheralFault::Unmodelled {
                what: "a UART turning on BRCLK, which a low-power mode stops, to receive",
            });
        }
        let next = rx.changes_in(cx.nets, (Bound::Excluded(at), Bound::Unbounded)).next();
        let (shortest, longest) = regs.deglitch;
        match next.map(|change| change.time) {
            Some(rise) if rise < at + shortest => self.seen = rise,
            Some(rise) if rise < at + longest => {
                cx.report(Finding::pulse_duration(net, at, BY));
                self.seen = rise;
            }
            _ => self.receiving = Some(Receiving { fell: at, started: false }),
        }
        Ok(())
    }

    /// The majority vote of the samples of bit `i` of a frame, which starts
    /// at `start`. A sample that has no level the receiver knows is a
    /// finding, and counts as low.
    fn vote(
        &self,
        clock: Counted,
        start: Time,
        i: usize,
        regs: &Registers,
        cx: &mut BusCx,
    ) -> bool {
        let rx = self.rx(regs).expect("the receiver runs");
        let net = rx.net();
        let highs = regs.samples(i).into_iter().filter(|&halves| {
            let time = clock.halves_after(cx.nets, start, halves);
            let time = time.expect("the samples up to the step are known");
            let level = rx.level_at(cx.nets, time);
            if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
                cx.report(finding);
            }
            level == Level::High
        });
        highs.count() >= 2
    }

    /// See to a complete character whose bits, from the start bit, are
    /// `bits`. SLAU144K sections 15.3.6 and 15.3.15.2, SLAU445I sections
    /// 22.3.6 and 22.3.15.2.
    fn received(&mut self, bits: &[bool], regs: &mut Registers) {
        let data_bits = regs.data_bits();
        let mut data = bits[1..=data_bits].to_vec();
        if regs.ctl0 & ctl0::UCMSB != 0 {
            data.reverse();
        }
        let byte = data.iter().rev().fold(0, |byte, &bit| byte << 1 | u8::from(bit));
        let parity = regs.ctl0 & ctl0::UCPEN != 0;
        let stops = &bits[1 + data_bits + usize::from(parity)..];
        let framing = stops.contains(&false);
        let parity = parity && {
            let ones = bits[1..=data_bits + 1].iter().filter(|&&bit| bit).count();
            (ones % 2 == 1) == (regs.ctl0 & ctl0::UCPAR != 0)
        };
        let brk = !bits[1..].contains(&true);
        if framing {
            *regs.stat |= stat::UCFE | stat::UCRXERR;
        }
        if parity {
            *regs.stat |= stat::UCPE | stat::UCRXERR;
        }
        if brk {
            *regs.stat |= stat::UCBRK;
        }
        let kept = match brk && *regs.ctl1 & ctl1::UCBRKIE != 0 {
            true => true,
            false => !(framing || parity) || *regs.ctl1 & ctl1::UCRXEIE != 0,
        };
        if !kept {
            return;
        }
        if self.unread {
            *regs.stat |= stat::UCOE | stat::UCRXERR;
        }
        *regs.rxbuf = byte;
        self.unread = true;
        *regs.flags |= flags::RX;
    }

    /// A read of UCAxRXBUF, which clears UCRXIFG and the error flags.
    /// SLAU144K section 15.4.7, SLAU445I section 22.4.6.
    pub fn rxbuf_read(&mut self, regs: &mut Registers) -> u8 {
        *regs.stat &= !stat::CLEARED_BY_READ;
        self.unread = false;
        *regs.flags &= !flags::RX;
        *regs.rxbuf
    }

    /// Work the transmitter and the receiver out up to `to`, each step in
    /// turn.
    pub fn catch_up<S: port::Shared>(
        &mut self,
        regs: &mut Registers,
        cx: &mut BusCx,
        to: Time,
    ) -> Result<(), PeripheralFault> {
        loop {
            let tx = self.next_tx(regs, cx.nets).filter(|&time| time <= to);
            let rx = self.next_rx(regs, cx).filter(|&time| time <= to);
            match (tx, rx) {
                (Some(tx), Some(rx)) if rx < tx => self.step_rx::<S>(rx, regs, cx)?,
                (Some(tx), _) => self.step_tx(tx, regs, cx),
                (None, Some(rx)) => self.step_rx::<S>(rx, regs, cx)?,
                (None, None) => return Ok(()),
            }
        }
    }
}

/// A finding if the bit from `start` to `end` is shorter than BITCLK allows,
/// as UCLK's pulses may make it. A clock is checked as the module starts to
/// count it.
fn bit_check(clock: Counted, regs: &Registers, (start, end): (Time, Time)) -> Option<Finding<()>> {
    let Rises(pin) = clock.pin()?;
    let shortest = Time::from_ps(1_000_000_000_000 / regs.generator.bitclk_max());
    (end - start < shortest).then(|| Finding::clock_frequency(pin.net, end, BY_BITCLK))
}
