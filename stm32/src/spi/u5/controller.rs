//! The STM32U5's SPI as a controller, which shifts the frames of a transfer.

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::{Finding, PeripheralFault};

use super::{
    BPASS, BY, CPHA, CPOL, Frame, MASRX, MBR, MIDI, MSSI, Pin, Pins, Regs, SSOM, SUSP, refused,
};
use crate::supply;

/// SPE was cleared, so the frames stopped short.
pub(super) struct Disabled;

/// What a controller does next.
enum Next {
    Shift(Frame),
    /// TxFIFO is empty, RxFIFO full with MASRX, or the target not ready.
    Wait,
    /// CSUSP ended the transfer.
    Suspended,
}

/// The controller during a transfer, with the settings that SPE protects.
pub(super) struct Shifter<'a> {
    pub(super) cx: &'a Cx<Regs>,
    /// [`Regs::enabled`] when the transfer began.
    enabled: u64,
    pub(super) pins: Pins,
    out: Pin,
    /// The signal that comes in, if one does.
    input: Option<NetId>,
    /// Half a period of SCK, in cycles of HCLK.
    pub(super) half: u64,
    /// SCK's idle level, CPOL.
    idle: bool,
    cpha: bool,
    ti: bool,
    /// NSS as it is driven active and inactive, if it is, but for TI mode.
    nss: Option<[Drive; 2]>,
    /// MSSI, MIDI and SSOM, in half periods for the first two.
    mssi: u64,
    midi: u64,
    pulses: bool,
    /// The NSS signal, if an active level on it is a mode fault.
    watched: Option<NetId>,
    /// The RDY signal, if it is used.
    rdy: Option<NetId>,
}

impl<'a> Shifter<'a> {
    pub(super) fn new(cx: &'a Cx<Regs>) -> Self {
        cx.regs(|regs| {
            let format = regs.format();
            let field = |field: u32| u64::from((format & field) >> field.trailing_zeros());
            Shifter {
                cx,
                enabled: regs.enabled,
                pins: regs.pins,
                out: regs.out_pin(),
                input: regs.receives().then(|| regs.in_pin().input),
                half: match regs.cfg1 & BPASS {
                    0 => regs.pclk << ((regs.cfg1 & MBR) >> MBR.trailing_zeros()),
                    _ => regs.pclk / 2,
                },
                idle: format & CPOL != 0,
                cpha: format & CPHA != 0,
                ti: regs.is_ti(),
                nss: (regs.drives_nss() && !regs.is_ti())
                    .then(|| [true, false].map(|on| regs.nss_level(on))),
                mssi: 2 * field(MSSI),
                midi: 2 * field(MIDI),
                pulses: format & SSOM != 0,
                watched: regs.watched_nss(),
                rdy: regs.rdy(),
            }
        })
    }

    /// Whether SPE is still set, as when the transfer began.
    fn check(&self) -> Result<(), Disabled> {
        if self.cx.regs(|regs| regs.enabled == self.enabled) { Ok(()) } else { Err(Disabled) }
    }

    /// Wait until `cycle`, or for a write or a change of RDY if there is none.
    async fn until(&self, cycle: Option<u64>) -> Result<(), Disabled> {
        loop {
            self.check()?;
            if cycle.is_some_and(|cycle| self.cx.now() >= cycle) {
                return Ok(());
            }
            // First, as a change of NSS at `cycle` counts.
            let watched = self.watched.map(|net| self.cx.changed(net));
            let due = match cycle {
                Some(cycle) => Some(self.cx.until(cycle)),
                None => self.rdy.map(|net| self.cx.changed(net)),
            };
            let others = [Some(self.cx.written()), due];
            let woken = first(watched.into_iter().chain(others.into_iter().flatten())).await.0;
            if woken == 0 && self.watched.is_some() {
                self.cx.access(Regs::nss_check);
            } else if cycle.is_none() {
                return self.check();
            }
        }
    }

    pub(super) async fn at(&self, cycle: u64) -> Result<(), Disabled> {
        self.until(Some(cycle)).await
    }

    pub(super) fn drive(&self, pin: Pin, high: bool) {
        self.cx.drive(pin.driver, if high { Drive::High } else { Drive::Low });
    }

    fn nss_drive(&self, active: bool) {
        if let Some([on, off]) = self.nss {
            self.cx.drive(self.pins.nss.driver, if active { on } else { off });
        }
    }

    /// `input` as it was at the edge of `cycle`, which has passed. One that
    /// floats, or is at a level nobody knows, is a finding, and reads as 0 if
    /// the finding is allowed.
    fn bit_at(&self, input: NetId, cycle: u64) -> bool {
        let (level, time) = self.cx.nets(|nets, clock| {
            let time = clock.time_of_edge(cycle);
            (nets.level_at(input, time), time)
        });
        if let Some(finding) = Finding::unclear_input(level, input, time, BY) {
            self.cx.report(finding);
        }
        level == Level::High
    }

    /// Report an SCK that is faster than DS14216 rev 5 table 136 allows.
    fn frequency_check(&self) {
        let fastest = self.cx.access(|_, bus| fastest(supply::vdd(bus)));
        let too_fast = self.cx.nets(|_, clock| clock.hz() / (2 * self.half) > fastest);
        if too_fast {
            let time = self.cx.nets(|_, clock| clock.time_of_edge(self.cx.now()));
            self.cx.report(Finding::clock_frequency(self.pins.sck_out, time, BY));
        }
    }

    /// Shift the frames of a transfer, until it ends or CSUSP ends it.
    pub(super) async fn run(&self) -> Result<(), Disabled> {
        self.frequency_check();
        let mut start = self.cx.now() + 1;
        if self.nss.is_some() {
            self.at(start).await?;
            self.nss_drive(true);
            // Figure 853: a period, after those of MSSI, to the first edge that
            // captures or shifts.
            start += (self.mssi + u64::from(!self.cpha)) * self.half;
        }
        // In TI mode, whether the last bit of a frame had the pulse of the
        // next.
        let mut pulsed = false;
        loop {
            self.at(start).await?;
            let next = self.cx.access(|regs, bus| {
                regs.noting(bus, |regs, bus| {
                    let next = regs.next(bus).unwrap_or_else(|fault| {
                        bus.fault(fault);
                        Next::Wait
                    });
                    if matches!(next, Next::Suspended) {
                        regs.over(bus);
                    }
                    next
                })
            });
            let frame = match next {
                Next::Shift(frame) => frame,
                Next::Wait => {
                    self.until(None).await?;
                    start = self.cx.now() + 1;
                    continue;
                }
                Next::Suspended => {
                    self.nss_end(start).await?;
                    break;
                }
            };
            if self.ti && !pulsed {
                start = self.ti_pulse(start).await?;
            }
            pulsed = self.frame(start, frame).await?;
            start += 2 * u64::from(frame.bits) * self.half;
            if self.ti && !pulsed {
                // The last bit has the second half of its period.
                start += self.half;
            }
            let (is_over, suspending) = self.cx.regs(|regs| (regs.is_over, regs.suspending));
            if is_over {
                self.nss_end(start).await?;
                break;
            }
            if self.pulses && self.midi > 2 && self.nss.is_some() && !suspending {
                // Figure 854: "MIDI[3:0] - 1" periods in the middle of MIDI.
                self.at(start + self.half).await?;
                self.nss_drive(false);
                self.at(start + self.midi * self.half - self.half).await?;
                self.nss_drive(true);
            }
            if !suspending {
                start += self.midi * self.half;
            }
        }
        self.cx.access(|regs, bus| regs.noting(bus, |regs, _| regs.closing = false));
        Ok(())
    }

    /// Have NSS inactive half a period after `end`, if it is driven.
    async fn nss_end(&self, end: u64) -> Result<(), Disabled> {
        if self.nss.is_some() {
            self.at(end + self.half).await?;
            self.nss_drive(false);
        }
        Ok(())
    }

    /// Shift one frame, starting at `start`, which is now. Returns at its last
    /// edge, or the cycle after with CPHA, as that edge captures the last bit,
    /// with whether NSS has the pulse of another frame in TI mode.
    async fn frame(&self, start: u64, frame: Frame) -> Result<bool, Disabled> {
        let mut received = 0;
        let mut pulsed = false;
        for index in 0..frame.bits {
            let shift = self.cx.regs(|regs| regs.shift(index, frame.bits));
            let shift_out = || {
                if let Some(out) = frame.out {
                    self.drive(self.out, out >> shift & 1 != 0);
                }
            };
            let leading = start + (2 * u64::from(index) + 1) * self.half;
            let trailing = leading + self.half;
            if !self.cpha {
                // The trailing edge of the bit before shifted this one.
                shift_out();
            }
            self.at(leading).await?;
            self.drive(self.pins.sck, !self.idle);
            if self.ti {
                pulsed = self.ti_nss(index == frame.bits - 1);
            }
            let captured = if self.cpha {
                shift_out();
                self.at(trailing).await?;
                self.drive(self.pins.sck, self.idle);
                trailing
            } else {
                leading
            };
            // MISO at that edge is known once its cycle has passed.
            self.at(captured + 1).await?;
            if self.input.is_some_and(|input| self.bit_at(input, captured)) {
                received |= 1 << shift;
            }
            if index == frame.bits - 1 {
                self.cx.access(|regs, bus| {
                    let received = self.input.map(|_| received);
                    regs.noting(bus, |regs, bus| {
                        regs.frame_end(frame, received, bus);
                        regs.closing = regs.is_over && (!self.cpha || self.nss.is_some());
                    });
                });
            }
            if !self.cpha {
                self.at(trailing).await?;
                self.drive(self.pins.sck, self.idle);
            }
        }
        self.cx.access(|regs, bus| {
            regs.noting(bus, |regs, _| (regs.shifting, regs.pulsed) = (false, pulsed));
        });
        Ok(pulsed)
    }
}

impl Regs {
    /// What a controller does as the next frame can start.
    fn next(&mut self, cx: &mut BusCx) -> Result<Next, PeripheralFault> {
        if self.suspending && !self.pulsed {
            // Section 68.8.1: "the CSTART bit is reset at the end of the
            // current frame and communication is suspended."
            self.flags |= SUSP;
            return Ok(Next::Suspended);
        }
        if !self.is_ready(cx) {
            return Ok(Next::Wait);
        }
        if self.is_crc_next() {
            (self.shifting, self.in_crc) = (true, true);
            return Ok(Next::Shift(self.crc_frame()));
        }
        let is_full = self.receives() && self.rx.len() == self.capacity();
        if self.cr1 & MASRX != 0 && self.flags & SUSP != 0 {
            return Ok(Next::Wait);
        }
        if self.sends() && self.tx.is_empty() {
            return Ok(Next::Wait);
        }
        if self.cr1 & MASRX != 0 && is_full {
            let idle = (self.format() & MIDI) >> MIDI.trailing_zeros();
            if self.bits() + idle < 8 {
                // Section 68.8.1: "not quite reliable when size of data drops
                // below 8 bits".
                return refused("an SPI suspended by MASRX with DSIZE and MIDI below 8 periods");
            }
            self.flags |= SUSP;
            return Ok(Next::Wait);
        }
        self.shifting = true;
        self.count_begun();
        let out = if self.sends() { self.tx.pop_front() } else { None };
        Ok(Next::Shift(Frame { out, bits: self.bits() }))
    }
}

/// 2.7 V in microvolts, which table 136 has the faster SCKs from.
pub(super) const VDD_2V7: i64 = 2_700_000;

/// The fastest SCK of a controller in voltage range 1: DS14216 rev 5 table 136
/// and DS13086 rev 10 table 150.
///
/// Below 2.7 V it is 50 MHz on some pins, which the model does not tell apart.
/// The other ranges have an HCLK that is too slow for more than theirs.
pub(super) fn fastest(vdd: Option<i64>) -> u64 {
    match vdd {
        Some(vdd) if vdd < VDD_2V7 => 75_000_000,
        _ => 80_000_000,
    }
}
