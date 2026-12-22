//! The I2C as a controller, from START to STOP: section 25.3.5 of the PY32F030
//! Reference Manual V1.6.

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;
use microsim_core::sim::net::Level;

use super::bus::{Bus, Stopped};
use super::{
    ACK, ADDR, AF, BTF, BUSY, CCR, DUTY, FREQ, FS, MSL, PE, POS, RXNE, Regs, SB, START, STOP, TRA,
};

/// What follows a byte.
enum Next {
    Stop,
    RepeatedStart,
}

/// The controller during one run from START to STOP, with its times in cycles
/// of HCLK.
pub(super) struct Controller<'a> {
    bus: Bus<'a>,
    low: u64,
    high: u64,
    /// From the release of SCL to when the controller looks at it.
    rise: u64,
    /// From SCL's fall to a change of SDA.
    hold: u64,
    /// When the controller last pulled SCL low.
    low_at: u64,
}

impl<'a> Controller<'a> {
    pub(super) fn new(cx: &'a Cx<Regs>) -> Self {
        let bus = Bus::new(cx, "an I2C controller");
        cx.regs(|regs| {
            let state = &regs.state;
            let ccr = u64::from(state.ccr & CCR);
            let (low, high) = match (state.ccr & FS != 0, state.ccr & DUTY != 0) {
                (false, _) => (ccr, ccr),
                (true, false) => (2 * ccr, ccr),
                (true, true) => (16 * ccr, 9 * ccr),
            };
            let hold = (u64::from(state.cr2 & FREQ) * 300).div_ceil(1000);
            Controller {
                bus,
                low: low * regs.pclk,
                high: high * regs.pclk,
                rise: u64::from(state.trise) * regs.pclk,
                hold: hold.min(low.saturating_sub(1)) * regs.pclk,
                low_at: 0,
            }
        })
    }

    /// While the bus is idle: a START from another device is a fault, as it may
    /// address this one.
    pub(super) fn watch(&self) -> Result<(), Stopped> {
        let (scl, sda) = self
            .bus
            .cx
            .nets(|nets, _| (nets.level(self.bus.scl.input), nets.level(self.bus.sda.input)));
        let enabled = self.bus.cx.regs(|regs| regs.state.cr1 & PE != 0);
        if enabled && scl == Level::High && sda == Level::Low {
            return Err(self
                .bus
                .fault("I2C target mode: a START from another device while PE is set"));
        }
        Ok(())
    }

    fn scl_low(&mut self) {
        self.bus.drive(self.bus.scl, false);
        self.low_at = self.bus.cx.now();
    }

    /// Release SCL at the end of the low time, with SDA changed now, and look
    /// at it TRISE later. If a target still holds it low, wait for it to rise.
    /// Returns when the high time ends.
    async fn scl_high(&self) -> Result<u64, Stopped> {
        // After a wait for software SDA changes late, and has the same set-up
        // time as without one.
        let released = self.bus.cx.now() + self.low - self.hold;
        self.bus.until(released).await?;
        self.bus.drive(self.bus.scl, true);
        self.bus.until(released + self.rise).await?;
        if self.bus.level(self.bus.scl)? {
            return Ok(released + self.high);
        }
        while !self.bus.level(self.bus.scl)? {
            first([self.bus.cx.changed(self.bus.scl.input), self.bus.cx.written()]).await;
            self.bus.check()?;
        }
        Ok(self.bus.cx.now() + self.high - self.rise)
    }

    /// Keep SCL high until `until`, with SDA at `sda` once a change the
    /// controller made to it has come through, watching that nobody else pulls
    /// SCL low or changes SDA.
    async fn hold_high(&self, until: u64, sda: bool) -> Result<(), Stopped> {
        loop {
            self.bus.check()?;
            if self.bus.cx.now() >= until {
                return Ok(());
            }
            let changes =
                [self.bus.cx.changed(self.bus.scl.input), self.bus.cx.changed(self.bus.sda.input)];
            first(changes.into_iter().chain([self.bus.cx.until(until)])).await;
            self.bus.check()?;
            if !self.bus.level(self.bus.scl)? {
                return Err(self.bus.fault(
                    "another device pulling SCL low in its high period, which only another \
                     I2C controller does",
                ));
            }
            if self.bus.level(self.bus.sda)? != sda {
                return Err(self.bus.fault(
                    "another device changing SDA while SCL is high: a START or STOP, or \
                     arbitration with another I2C controller",
                ));
            }
        }
    }

    /// Change SDA in the low period.
    async fn set_sda(&self, high: bool) -> Result<(), Stopped> {
        self.bus.until(self.low_at + self.hold).await?;
        self.bus.drive(self.bus.sda, high);
        Ok(())
    }

    /// One clock with SDA at `bit`, ending with SCL low again. Returns SDA as
    /// the controller read it.
    async fn clock(&mut self, bit: bool) -> Result<bool, Stopped> {
        self.set_sda(bit).await?;
        let end = self.scl_high().await?;
        let read = self.bus.level(self.bus.sda)?;
        self.hold_high(end, read).await?;
        self.scl_low();
        Ok(read)
    }

    /// Send a byte. Returns whether the target acknowledged it.
    async fn send(&mut self, byte: u8) -> Result<bool, Stopped> {
        for index in (0..8).rev() {
            let bit = byte >> index & 1 != 0;
            let read = self.clock(bit).await?;
            if bit && !read {
                return Err(self.bus.fault(
                    "another device pulling SDA low while the I2C controller sends a 1, which \
                     is arbitration with another controller",
                ));
            }
        }
        Ok(!self.clock(true).await?)
    }

    /// Receive the eight bits of a byte.
    async fn receive(&mut self) -> Result<u8, Stopped> {
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.clock(true).await?);
        }
        Ok(byte)
    }

    /// From START to STOP: the transfers that START and repeated STARTs begin.
    pub(super) async fn run(&mut self) -> Result<(), Stopped> {
        if let Some(what) = self.bus.cx.access(|regs, bus| regs.unusable(bus)) {
            return Err(self.bus.fault(what));
        }
        self.start().await?;
        while let Next::RepeatedStart = self.transfer().await? {
            self.repeated_start().await?;
        }
        self.stop().await
    }

    /// A START from an idle bus, after the bus free time.
    async fn start(&mut self) -> Result<(), Stopped> {
        let free = self.bus.cx.regs(|regs| regs.free_at) + self.low;
        self.bus.until(free).await?;
        if !self.bus.level(self.bus.scl)? || !self.bus.level(self.bus.sda)? {
            return Err(self.bus.fault("a START while another device holds the I2C bus"));
        }
        self.start_condition().await
    }

    /// A repeated START, from SCL low after the ninth clock.
    async fn repeated_start(&mut self) -> Result<(), Stopped> {
        self.set_sda(true).await?;
        let end = self.scl_high().await?;
        self.hold_high(end, true).await?;
        self.start_condition().await
    }

    /// SDA falls while SCL is high, and then SCL. Sets SB.
    async fn start_condition(&mut self) -> Result<(), Stopped> {
        self.bus.drive(self.bus.sda, false);
        self.bus.change(|state| state.sr2 |= BUSY);
        self.hold_high(self.bus.cx.now() + self.high, false).await?;
        self.scl_low();
        self.bus.change(|state| {
            state.end_transfer();
            state.cr1 &= !START;
            state.sr1 |= SB;
            state.sr2 |= MSL;
        });
        Ok(())
    }

    /// A STOP, from SCL low after the ninth clock.
    async fn stop(&mut self) -> Result<(), Stopped> {
        self.set_sda(false).await?;
        let end = self.scl_high().await?;
        self.hold_high(end, false).await?;
        self.bus.drive(self.bus.sda, true);
        self.bus.change(|state| {
            state.end_transfer();
            state.cr1 &= !STOP;
            state.sr1 &= !SB;
            state.sr2 &= !(MSL | BUSY);
        });
        let now = self.bus.cx.now();
        self.bus.cx.regs(|regs| regs.free_at = now);
        // The controller's own release of SDA is no news to `watch`.
        self.bus.until(now + 1).await
    }

    /// The address that software writes for SB, and the bytes after it.
    async fn transfer(&mut self) -> Result<Next, Stopped> {
        self.bus.stretch(|state| state.address.is_some() || state.cr1 & STOP != 0).await?;
        let Some(address) = self.bus.change(|state| state.address.take()) else {
            return Ok(Next::Stop);
        };
        if !self.send(address).await? {
            return self.nacked().await;
        }
        let read = address & 1 != 0;
        self.bus.change(|state| {
            state.sr1 |= ADDR;
            state.sr2 |= if read { 0 } else { TRA };
        });
        self.bus.stretch(|state| state.sr1 & ADDR == 0).await?;
        if read { self.receive_bytes().await } else { self.send_bytes().await }
    }

    /// What START and STOP ask for after a byte, if either is set.
    fn next(&self) -> Result<Option<Next>, Stopped> {
        let (cr1, waiting) = self.bus.cx.regs(|regs| (regs.state.cr1, regs.state.tx.is_some()));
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
    async fn ended(&self) -> Result<Next, Stopped> {
        self.bus.stretch(|state| state.cr1 & (START | STOP) != 0).await?;
        Ok(self.next()?.expect("START or STOP is set"))
    }

    /// A NACK received: AF, and what is in I2C_DR does not go out.
    async fn nacked(&self) -> Result<Next, Stopped> {
        self.bus.change(|state| {
            state.sr1 |= AF;
            state.sending = false;
            state.tx = None;
        });
        self.ended().await
    }

    async fn send_bytes(&mut self) -> Result<Next, Stopped> {
        self.bus.change(|state| state.sending = true);
        loop {
            self.bus.stretch(|state| state.tx.is_some() || state.cr1 & (START | STOP) != 0).await?;
            if let Some(next) = self.next()? {
                return Ok(next);
            }
            let byte = self.bus.change(|state| {
                state.sr1 &= !BTF;
                state.tx.take().expect("I2C_DR has a byte")
            });
            if !self.send(byte).await? {
                return self.nacked().await;
            }
            self.bus.change(|state| {
                if state.tx.is_none() && state.cr1 & (START | STOP) == 0 {
                    state.sr1 |= BTF;
                }
            });
        }
    }

    async fn receive_bytes(&mut self) -> Result<Next, Stopped> {
        // What ACK said when the byte before was answered, for POS.
        let mut before = self.bus.cx.regs(|regs| regs.state.cr1 & ACK != 0);
        loop {
            let byte = self.receive().await?;
            let acknowledge = self.bus.cx.access(|regs, bus| {
                let now = regs.state.cr1 & ACK != 0;
                let ack = if regs.state.cr1 & POS != 0 { before } else { now };
                before = now;
                ack && !regs.last_by_dma(bus)
            });
            self.clock(!acknowledge).await?;
            let full = self.bus.change(|state| {
                if state.sr1 & RXNE == 0 {
                    state.rx = byte;
                    state.sr1 |= RXNE;
                    return false;
                }
                state.shift = Some(byte);
                state.sr1 |= BTF;
                true
            });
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
