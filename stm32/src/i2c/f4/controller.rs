//! The I2C as a controller, from START to STOP: section 25.3.5 of the PY32F030
//! Reference Manual V1.6.

use microsim_core::sim::first;

use super::bus::{Bus, Holder, Stopped};
use super::{ACK, ADD10, ADDR, AF, ARLO, BERR, BTF, BUSY, MSL, SB, START, STOP, TRA};

const PREVENTED: &str = "a repeated START or a STOP that another device on the I2C bus prevents";

/// What follows a byte.
enum Next {
    Stop,
    RepeatedStart,
}

/// How a high period of SCL ended.
enum High {
    Whole,
    /// Another controller pulled SCL low.
    Cut,
    /// It did not: another device changed SDA in it.
    SdaChanged,
}

/// The controller during one run from START to STOP, with its times in cycles
/// of HCLK.
pub(super) struct Controller<'a, 'b> {
    bus: &'b mut Bus<'a>,
    low: u64,
    high: u64,
    /// From the release of SCL to when the controller looks at it.
    rise: u64,
    /// From SCL's fall to a change of SDA.
    hold: u64,
    /// When the controller last pulled SCL low.
    low_at: u64,
    /// For how many cycles others have held SCL low since START.
    waited: u64,
    /// The transfer has timed out, and only a STOP is left.
    timed_out: bool,
}

impl<'a, 'b> Controller<'a, 'b> {
    pub(super) fn new(bus: &'b mut Bus<'a>) -> Self {
        bus.begin("an I2C controller", Holder::Controller);
        bus.cx.regs(|regs| {
            let (low, high) = regs.clock();
            Controller {
                low: low * regs.pclk,
                high: high * regs.pclk,
                rise: u64::from(regs.rise()) * regs.pclk,
                hold: regs.hold().min(low.saturating_sub(1)) * regs.pclk,
                low_at: 0,
                waited: 0,
                timed_out: false,
                bus,
            }
        })
    }

    fn scl_low(&mut self) {
        self.bus.drive(self.bus.scl, false);
        self.low_at = self.bus.cx.now();
        self.bus.low_since = Some(self.low_at);
    }

    /// Release SCL at the end of the low time, with SDA changed now, and look
    /// at it TRISE later. If a target still holds it low, wait for it to rise.
    /// Returns when the high time ends.
    async fn scl_high(&mut self) -> Result<u64, Stopped> {
        // After a wait for software SDA changes late, and has the same set-up
        // time as without one.
        let released = self.bus.cx.now() + self.low - self.hold;
        self.bus.until(released).await?;
        self.bus.drive(self.bus.scl, true);
        self.bus.until(released + self.rise).await?;
        if self.bus.level(self.bus.scl)? {
            self.bus.low_since = None;
            return Ok(released + self.high);
        }
        // From here on it is another device that holds SCL low.
        let start = self.bus.cx.now();
        while !self.bus.level(self.bus.scl)? {
            let limit = self.waiting_limit(start);
            if limit.is_some_and(|limit| self.bus.cx.now() >= limit) {
                return Err(Stopped::TimedOut);
            }
            let changes = [self.bus.cx.changed(self.bus.scl.input), self.bus.cx.written()];
            let limit = limit.map(|limit| self.bus.cx.until(limit));
            first(changes.into_iter().chain(limit)).await;
            self.bus.check()?;
        }
        self.waited += self.bus.cx.now() - start;
        self.bus.low_since = None;
        Ok(self.bus.cx.now() + self.high - self.rise)
    }

    /// When a wait since `start` for another device to let go of SCL has been
    /// too long.
    fn waiting_limit(&self, start: u64) -> Option<u64> {
        if self.timed_out {
            return None;
        }
        let extended = self.bus.limit(Holder::Other).map(|limit| start + limit - self.waited);
        extended.into_iter().chain(self.bus.low_limit()).min()
    }

    /// Watch the lines until `until`, with SCL released and SDA at `sda` once a
    /// change the controller made to it has come through.
    async fn hold_high(&self, until: u64, sda: bool) -> Result<High, Stopped> {
        loop {
            self.bus.check()?;
            if self.bus.cx.now() >= until {
                return Ok(High::Whole);
            }
            let changes =
                [self.bus.cx.changed(self.bus.scl.input), self.bus.cx.changed(self.bus.sda.input)];
            first(changes.into_iter().chain([self.bus.cx.until(until)])).await;
            self.bus.check()?;
            if !self.bus.level(self.bus.scl)? {
                return Ok(High::Cut);
            }
            if self.bus.level(self.bus.sda)? != sda {
                return Ok(High::SdaChanged);
            }
        }
    }

    /// Release SCL for the set-up time of a START or STOP, with SDA at `sda`.
    ///
    /// The I²C specification has no arbitration between a START or STOP and
    /// other bits (UM10204 rev 7.0 section 3.1.8), and the manual does not say
    /// what the I2C does if another device is in its way.
    async fn set_up(&mut self, sda: bool) -> Result<(), Stopped> {
        let end = self.scl_high().await?;
        let clear = self.bus.level(self.bus.sda)? == sda
            && matches!(self.hold_high(end, sda).await?, High::Whole);
        if clear {
            return Ok(());
        }
        Err(self.bus.fault(PREVENTED))
    }

    /// Change SDA in the low period.
    async fn sda_set(&self, high: bool) -> Result<(), Stopped> {
        self.bus.until(self.low_at + self.hold).await?;
        self.bus.drive(self.bus.sda, high);
        Ok(())
    }

    /// The high period of a clock, once SDA was read as `read`. Ends with SCL
    /// low again.
    ///
    /// Another controller may end it early, as in section 3.1.7 of UM10204 rev
    /// 7.0. A START or STOP in it sets BERR, and "does not affect the current
    /// transmission status" (section 25.3.6.1).
    async fn clock_finish(&mut self, end: u64, read: bool) -> Result<(), Stopped> {
        let mut sda = read;
        while let High::SdaChanged = self.hold_high(end, sda).await? {
            sda = !sda;
            self.bus.change(|state| state.sr1 |= BERR);
        }
        self.scl_low();
        Ok(())
    }

    /// One clock with SDA released, which reads a bit.
    async fn bit_read(&mut self) -> Result<bool, Stopped> {
        self.sda_set(true).await?;
        let end = self.scl_high().await?;
        let read = self.bus.level(self.bus.sda)?;
        self.clock_finish(end, read).await?;
        Ok(read)
    }

    /// One clock that sends a bit. A 1 that reads as 0 is the 0 of another
    /// controller, which has won the bus.
    async fn bit_send(&mut self, bit: bool) -> Result<(), Stopped> {
        self.sda_set(bit).await?;
        let end = self.scl_high().await?;
        if self.bus.level(self.bus.sda)? != bit {
            return Err(Stopped::Lost);
        }
        self.clock_finish(end, bit).await
    }

    /// Send a byte. Returns whether the target acknowledged it.
    async fn send(&mut self, byte: u8) -> Result<bool, Stopped> {
        self.bus.held = 0;
        for index in (0..8).rev() {
            self.bit_send(byte >> index & 1 != 0).await?;
        }
        Ok(!self.bit_read().await?)
    }

    /// Receive the eight bits of a byte.
    async fn receive(&mut self) -> Result<u8, Stopped> {
        self.bus.held = 0;
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.bit_read().await?);
        }
        Ok(byte)
    }

    /// From START to STOP: the transfers that START and repeated STARTs begin.
    pub(super) async fn run(&mut self) -> Result<(), Stopped> {
        if let Some(what) = self.bus.cx.access(|regs, bus| regs.unusable(bus)) {
            return Err(self.bus.fault(what));
        }
        self.bus.risks_report(true);
        match self.transfers().await {
            Err(Stopped::Lost) => {}
            Err(Stopped::TimedOut) => {
                // PY32F040 Reference Manual V0.2 section 28.5.6, TIMEOUT: "when
                // this bit is set in master mode: hardware issues a stop
                // condition".
                self.timed_out = true;
                self.bus.time_out();
                return self.stop().await;
            }
            result => return result,
        }
        // Section 25.3.6.3. SCL and SDA are released. A START or STOP that
        // software has set waits for the bus to be idle.
        self.bus.change(|state| {
            state.transfer_end();
            state.sr1 |= ARLO;
            state.sr2 &= !MSL;
            state.controlling = false;
        });
        self.bus.lost_report();
        Ok(())
    }

    async fn transfers(&mut self) -> Result<(), Stopped> {
        self.start().await?;
        while let Next::RepeatedStart = self.transfer().await? {
            self.repeated_start().await?;
        }
        self.stop().await
    }

    /// A START from an idle bus.
    async fn start(&mut self) -> Result<(), Stopped> {
        // Neither is low, but one may float.
        self.bus.level(self.bus.scl)?;
        self.bus.level(self.bus.sda)?;
        self.bus.cx.regs(|regs| regs.state.pec = 0);
        self.start_condition().await
    }

    /// A repeated START, from SCL low after the ninth clock.
    async fn repeated_start(&mut self) -> Result<(), Stopped> {
        self.sda_set(true).await?;
        self.set_up(true).await?;
        self.start_condition().await
    }

    /// SDA falls while SCL is high, and then SCL. Sets SB.
    async fn start_condition(&mut self) -> Result<(), Stopped> {
        self.bus.drive(self.bus.sda, false);
        self.bus.change(|state| {
            state.sr2 |= BUSY;
            state.controlling = true;
        });
        // Another controller that has sent a START too may be the first to pull
        // SCL low.
        self.hold_high(self.bus.cx.now() + self.high, false).await?;
        self.scl_low();
        self.bus.change(|state| {
            state.transfer_end();
            state.cr1 &= !START;
            state.sr1 |= SB;
            state.sr2 |= MSL;
        });
        Ok(())
    }

    /// A STOP, from SCL low after the ninth clock.
    async fn stop(&mut self) -> Result<(), Stopped> {
        self.sda_set(false).await?;
        self.set_up(false).await?;
        self.bus.drive(self.bus.sda, true);
        self.bus.change(|state| {
            state.transfer_end();
            state.cr1 &= !STOP;
            state.sr1 &= !(SB | ADD10);
            state.sr2 &= !(MSL | BUSY);
            state.controlling = false;
        });
        let now = self.bus.cx.now();
        self.bus.cx.regs(|regs| regs.free_at = now);
        // The controller's own release of SDA is not another device's STOP.
        self.bus.until(now + 1).await?;
        if self.bus.level(self.bus.sda)? { Ok(()) } else { Err(self.bus.fault(PREVENTED)) }
    }

    /// An address byte that software writes for SB or ADD10, or `None` if it
    /// sets STOP instead.
    async fn address(&mut self) -> Result<Option<u8>, Stopped> {
        self.bus.stretch(|state| state.address.is_some() || state.cr1 & STOP != 0).await?;
        Ok(self.bus.change(|state| {
            let address = state.address.take()?;
            state.count(address);
            Some(address)
        }))
    }

    /// The address that software writes for SB, and the bytes after it.
    async fn transfer(&mut self) -> Result<Next, Stopped> {
        let Some(address) = self.address().await? else { return Ok(Next::Stop) };
        if !self.send(address).await? {
            return self.nacked().await;
        }
        if self.bus.cx.regs(|regs| regs.traits.addresses) && address & 0xF9 == 0xF0 {
            // The header of a 10-bit address. PY32F040 Reference Manual V0.2
            // section 28.3.5.3.
            self.bus.change(|state| state.sr1 |= ADD10);
            let Some(low) = self.address().await? else { return Ok(Next::Stop) };
            if !self.send(low).await? {
                return self.nacked().await;
            }
        }
        let read = address & 1 != 0;
        let sends = !read && self.bus.cx.regs(|regs| regs.traits.txe_with_addr);
        self.bus.change(|state| {
            state.sr1 |= ADDR;
            state.sr2 |= if read { 0 } else { TRA };
            state.sending = sends;
        });
        self.bus.stretch(|state| state.sr1 & ADDR == 0).await?;
        let first = self.bus.cx.regs(|regs| regs.traits.acks_first || regs.state.cr1 & ACK != 0);
        if read { self.bytes_receive(first).await } else { self.bytes_send().await }
    }

    /// What START and STOP ask for after a byte, if either is set.
    fn next(&self) -> Result<Option<Next>, Stopped> {
        let (cr1, waiting) = self.bus.cx.regs(|regs| (regs.state.cr1, regs.state.has_byte()));
        let next = if cr1 & STOP != 0 {
            Next::Stop
        } else if cr1 & START != 0 {
            Next::RepeatedStart
        } else {
            return Ok(None);
        };
        if waiting {
            return Err(self.bus.fault("a STOP or START with a byte in I2C_DR still to be sent"));
        }
        Ok(Some(next))
    }

    /// Hold SCL low until START or STOP is set.
    async fn ended(&mut self) -> Result<Next, Stopped> {
        self.bus.stretch(|state| state.cr1 & (START | STOP) != 0).await?;
        Ok(self.next()?.expect("START or STOP is set"))
    }

    /// A NACK received: AF, and what is in I2C_DR does not go out.
    async fn nacked(&mut self) -> Result<Next, Stopped> {
        self.bus.change(|state| {
            state.sr1 |= AF;
            state.sending = false;
            state.tx = None;
        });
        self.ended().await
    }

    async fn bytes_send(&mut self) -> Result<Next, Stopped> {
        self.bus.change(|state| state.sending = true);
        loop {
            self.bus.stretch(|state| state.has_byte() || state.cr1 & (START | STOP) != 0).await?;
            if let Some(next) = self.next()? {
                return Ok(next);
            }
            let byte = self.bus.change(|state| {
                state.sr1 &= !BTF;
                state.next_byte().expect("there is a byte to send")
            });
            if !self.send(byte).await? {
                return self.nacked().await;
            }
            self.bus.change(|state| {
                if !state.has_byte() && state.cr1 & (START | STOP) == 0 {
                    state.sr1 |= BTF;
                }
            });
        }
    }

    /// With POS, `before` is ACK for the first byte, and then what ACK said
    /// when the byte before was answered.
    async fn bytes_receive(&mut self, mut before: bool) -> Result<Next, Stopped> {
        let mut code_next = false;
        loop {
            let byte = self.receive().await?;
            let by_dma = self.bus.cx.access(|regs, bus| regs.code_by_dma(bus));
            let code = self.bus.change(|state| state.check(byte, &mut code_next, by_dma));
            let acknowledge = self.bus.cx.access(|regs, bus| {
                regs.state.acknowledges(&mut before)
                    && code.is_none_or(|right| right && !regs.traits.nacks_code)
                    && !regs.last_by_dma(bus)
            });
            self.bit_send(!acknowledge).await?;
            let full = self.bus.change(|state| state.store(byte));
            if full {
                self.bus
                    .stretch(|state| state.shift.is_none() || state.cr1 & (START | STOP) != 0)
                    .await?;
            }
            if let Some(next) = self.next()? {
                return Ok(next);
            }
            if !acknowledge {
                return self.ended().await;
            }
        }
    }
}
