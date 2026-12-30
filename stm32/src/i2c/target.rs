//! The I2C as a target: RM0490 rev 6 section 25.4.8.
//!
//! With PE set and an own address on, the I2C follows each START of another
//! controller, and sets BUSY until the STOP. It takes the address on the
//! rising edges of SCL. If it matches OA1, OA2 under OA2MSK, or with GCEN the
//! general call, the target sets ADDR, DIR and ADDCODE after the eighth clock
//! and holds SCL low until ADDRCF clears ADDR. Then it acknowledges the
//! address. Any other transfer it ignores until the next START.
//!
//! As a transmitter it takes a byte from I2C_TXDR as each byte begins, with
//! TXE and TXIS set then, and holds SCL low until there is one. A NACK sets
//! NACKF, and the target lets go of the bus. TXIS does not rise for it.
//!
//! As a receiver it puts each byte in I2C_RXDR after its eighth clock, with
//! RXNE set, holding SCL low before the ninth while RXNE is still set. It
//! acknowledges each byte, but with I2C_CR2's NACK set, which the NACK clears.
//!
//! A STOP after an acknowledged address sets STOPF, and clears NACK. On the
//! STM32U5, ADDRACLR and STOPFACLR keep ADDR and STOPF clear, so that the
//! target acknowledges its address at once (RM0456 rev 7 section 65.9.1). The
//! figures 231 and 234 have the stretches: after the address, before its
//! acknowledge, and before a byte that I2C_TXDR does not have yet, or the
//! acknowledge of one that I2C_RXDR has no room for.
//!
//! Timing (section 25.4.8, "Target with clock stretching"): the target detects
//! an edge of SCL tSYNC after it, as the controller does, and reads SDA then.
//! It changes SDA tSDADEL after it detects SCL low, and holds SCL low until
//! tSCLDEL after that, which makes the "[(SDADEL + SCLDEL + 1) x (PRESC+ 1) +
//! 1] x tI2CCLK" of the section.
//!
//! Not modelled, and a fault: a 10-bit own address, NOSTRETCH, target byte
//! control (SBC) and SMBus. A floating line is a finding, and stops the target.

// TODO: measure on hardware when the target detects the edges of SCL, when it
// changes SDA, and when after ADDRCF, a write of I2C_TXDR or a read of I2C_RXDR
// it lets go of SCL. The model: tSYNC, tSDADEL after detection, and tSCLDEL
// after SDA changed.

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, Level};

use super::{ADDRACLR, DNF, GCEN, Line, NACK, OA_EN, OA1MODE, Regs, STOPFACLR, Stopped};
use crate::gate::is_unclocked;

/// What reads of the lines are reported as.
const BY: &str = "an I2C target";

/// What the bus did, as the target sees it.
enum Event {
    /// SCL rose, with SDA as the target read it.
    Rise(bool),
    Fall,
    Start,
    Stop,
}

/// How a transfer with the target ended.
enum End {
    Start,
    Stop,
}

/// What stopped the target within a byte.
enum Cut {
    End(End),
    Stopped(Stopped),
}

impl From<Stopped> for Cut {
    fn from(stopped: Stopped) -> Cut {
        Cut::Stopped(stopped)
    }
}

/// The target from a START to the STOP, with I2C_TIMINGR's delays in cycles
/// of HCLK.
pub(super) struct Target<'a> {
    cx: &'a Cx<Regs>,
    /// [`Regs::enabled`] when the START came.
    enabled: u64,
    scl: Line,
    sda: Line,
    /// tSYNC, from an edge of SCL to its detection.
    sync: u64,
    sdadel: u64,
    scldel: u64,
    /// The levels of the lines as last seen.
    scl_high: bool,
    sda_high: bool,
    /// When the target last detected SCL low.
    low_at: u64,
}

impl<'a> Target<'a> {
    /// The target, as a START has just come.
    pub(super) fn new(cx: &'a Cx<Regs>) -> Self {
        let (timingr, enabled, scl, sda, i2cclk, dnf) = cx.regs(|regs| {
            (regs.timingr, regs.enabled, regs.scl, regs.sda, regs.i2cclk, (regs.cr1 & DNF) >> 8)
        });
        let field = |shift: u32, mask: u32| u64::from(timingr >> shift & mask);
        let presc = (field(28, 0xF) + 1) * i2cclk;
        Target {
            cx,
            enabled,
            scl,
            sda,
            sync: (3 + u64::from(dnf)) * i2cclk,
            sdadel: field(16, 0xF) * presc + i2cclk,
            scldel: (field(20, 0xF) + 1) * presc,
            scl_high: true,
            sda_high: false,
            low_at: 0,
        }
    }

    fn check(&self) -> Result<(), Stopped> {
        if self.cx.regs(|regs| regs.enabled == self.enabled) {
            Ok(())
        } else {
            Err(Stopped::Disabled)
        }
    }

    /// Change the registers at the cycle being processed, keeping the
    /// interrupt request from before for it, and drive the DMA requests that
    /// the change sets or clears.
    fn change<T>(&self, change: impl FnOnce(&mut Regs) -> T) -> T {
        self.cx.access(|regs, bus| {
            let result = regs.noting(bus.cycle, change);
            regs.drive_requests(bus);
            result
        })
    }

    fn drive(&self, line: Line, high: bool) {
        self.cx.drive(line.driver, if high { Drive::High } else { Drive::Low });
    }

    /// The level of a line now, as a bit. A floating line, or one at a level
    /// nobody knows, is a finding, and stops the target.
    fn level(&self, line: Line) -> Result<bool, Stopped> {
        let (level, time) =
            self.cx.nets(|nets, clock| (nets.level(line.input), clock.time_of_edge(self.cx.now())));
        match Finding::unclear_input(level, line.input, time, BY) {
            Some(finding) => {
                self.cx.report(finding);
                Err(Stopped::Faulted)
            }
            None => Ok(level == Level::High),
        }
    }

    async fn until(&self, cycle: u64) -> Result<(), Stopped> {
        loop {
            self.check()?;
            if self.cx.now() >= cycle {
                return Ok(());
            }
            first([self.cx.until(cycle), self.cx.written()]).await;
        }
    }

    /// Wait until the registers say `done`, holding SCL low meanwhile.
    async fn stretch(&self, done: impl Fn(&Regs) -> bool) -> Result<(), Stopped> {
        self.drive(self.scl, false);
        loop {
            self.check()?;
            if self.cx.regs(|regs| done(regs)) {
                return Ok(());
            }
            self.cx.written().await;
        }
    }

    /// The next thing the bus does. SDA changing while SCL is low is nothing.
    async fn next(&mut self) -> Result<Event, Stopped> {
        loop {
            self.check()?;
            let (scl, sda) = (self.level(self.scl)?, self.level(self.sda)?);
            if scl != self.scl_high {
                self.scl_high = scl;
                if !scl {
                    self.sda_high = sda;
                    self.low_at = self.cx.now() + self.sync;
                    self.until(self.low_at).await?;
                    return Ok(Event::Fall);
                }
                self.until(self.cx.now() + self.sync).await?;
                self.sda_high = self.level(self.sda)?;
                return Ok(Event::Rise(self.sda_high));
            }
            if sda != self.sda_high {
                self.sda_high = sda;
                if scl {
                    return Ok(if sda { Event::Stop } else { Event::Start });
                }
                continue;
            }
            let changes = [self.cx.changed(self.scl.input), self.cx.changed(self.sda.input)];
            first(changes.into_iter().chain([self.cx.written()])).await;
        }
    }

    /// The next rise of SCL, with SDA as read then.
    async fn rise(&mut self) -> Result<bool, Cut> {
        loop {
            match self.next().await? {
                Event::Rise(bit) => return Ok(bit),
                Event::Fall => {}
                Event::Start => return Err(Cut::End(End::Start)),
                Event::Stop => return Err(Cut::End(End::Stop)),
            }
        }
    }

    /// The next fall of SCL.
    async fn fall(&mut self) -> Result<(), Cut> {
        loop {
            match self.next().await? {
                Event::Fall => return Ok(()),
                Event::Rise(_) => {}
                Event::Start => return Err(Cut::End(End::Start)),
                Event::Stop => return Err(Cut::End(End::Stop)),
            }
        }
    }

    /// The eight bits of a byte, up to the fall of SCL after the last.
    async fn receive(&mut self) -> Result<u8, Cut> {
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.rise().await?);
        }
        self.fall().await?;
        Ok(byte)
    }

    /// Put `bit` on SDA, in the low period of SCL, tSDADEL after the target
    /// detected it or now, and let go of SCL tSCLDEL after that.
    async fn put(&mut self, bit: bool) -> Result<(), Stopped> {
        self.drive(self.scl, false);
        self.until(self.low_at + self.sdadel).await?;
        self.drive(self.sda, bit);
        self.until(self.cx.now() + self.scldel).await?;
        self.drive(self.scl, true);
        Ok(())
    }

    /// Let go of SDA tSDADEL after the target detected SCL low, without
    /// holding SCL.
    async fn let_go(&mut self) -> Result<(), Stopped> {
        self.until(self.low_at + self.sdadel).await?;
        self.drive(self.sda, true);
        Ok(())
    }

    /// Let go of both lines.
    fn release(&self) {
        self.drive(self.scl, true);
        self.drive(self.sda, true);
    }

    /// From the START to the STOP, or until PE is cleared.
    pub(super) async fn run(&mut self) -> Result<(), Stopped> {
        self.change(|regs| {
            regs.busy = true;
            regs.following = true;
        });
        self.clock_await().await?;
        let mut addressed = false;
        let end = loop {
            match self.transfer(&mut addressed).await {
                Ok(End::Start) | Err(Cut::End(End::Start)) => continue,
                Ok(End::Stop) | Err(Cut::End(End::Stop)) => break Ok(()),
                Err(Cut::Stopped(stopped)) => break Err(stopped),
            }
        };
        self.release();
        if end.is_ok() {
            self.change(|regs| {
                regs.busy = false;
                regs.following = false;
                regs.sending = false;
                if addressed {
                    regs.stopf = regs.cr1 & STOPFACLR == 0;
                    regs.cr2 &= !NACK;
                }
            });
        }
        end
    }

    /// One transfer from a START, which ends with a START or a STOP.
    async fn transfer(&mut self, addressed: &mut bool) -> Result<End, Cut> {
        let byte = self.receive().await?;
        let Some(code) = self.cx.regs(|regs| regs.matches(byte)) else {
            return self.pass().await;
        };
        *addressed = true;
        let read = byte & 1 != 0;
        self.change(|regs| {
            regs.addr = regs.cr1 & ADDRACLR == 0;
            regs.dir = read;
            regs.addcode = code;
            regs.cr2 &= !NACK;
        });
        self.stretch(|regs| !regs.addr).await?;
        self.acknowledge(true).await?;
        if read { self.send().await } else { self.take().await }
    }

    /// Hold SCL low once the controller pulls it so, while the clock starts in
    /// Stop mode.
    async fn clock_await(&self) -> Result<(), Stopped> {
        // Without its clock in RCC it holds nothing.
        let is_starting = self.cx.access(|regs, bus| {
            let asks = regs.in_stop.asks.is_some() && regs.gate.is_on(bus);
            asks && is_unclocked(bus)
        });
        if !is_starting {
            return Ok(());
        }
        let edge = self.cx.now() + 1;
        while self.cx.now() < edge {
            self.check()?;
            if !self.level(self.scl)? {
                self.drive(self.scl, false);
            }
            let changed = self.cx.changed(self.scl.input);
            first([self.cx.until(edge), changed, self.cx.written()]).await;
        }
        self.drive(self.scl, true);
        Ok(())
    }

    /// Let a transfer to another target pass, until the next START or STOP,
    /// which needs no clock.
    async fn pass(&mut self) -> Result<End, Cut> {
        self.change(|regs| regs.ignoring = true);
        let mut before = self.level(self.sda)?;
        loop {
            let changes = [self.cx.changed(self.scl.input), self.cx.changed(self.sda.input)];
            first(changes.into_iter().chain([self.cx.written()])).await;
            self.check()?;
            let (scl, sda) = (self.level(self.scl)?, self.level(self.sda)?);
            if scl && sda != before {
                self.change(|regs| regs.ignoring = false);
                (self.scl_high, self.sda_high) = (true, sda);
                if sda {
                    return Ok(End::Stop);
                }
                self.clock_await().await?;
                return Ok(End::Start);
            }
            before = sda;
        }
    }

    /// Ignore the bus until the next START or STOP.
    async fn ignore(&mut self) -> Result<End, Cut> {
        loop {
            match self.next().await? {
                Event::Start => return Ok(End::Start),
                Event::Stop => return Ok(End::Stop),
                Event::Rise(_) | Event::Fall => {}
            }
        }
    }

    /// The ninth clock: an ACK, or a NACK, from the target, up to the fall of
    /// SCL after it.
    async fn acknowledge(&mut self, ack: bool) -> Result<(), Cut> {
        self.put(!ack).await?;
        self.rise().await?;
        self.fall().await?;
        Ok(())
    }

    /// Send bytes from I2C_TXDR until the controller answers one with a NACK.
    async fn send(&mut self) -> Result<End, Cut> {
        self.change(|regs| regs.sending = true);
        loop {
            self.stretch(|regs| !regs.txe).await?;
            let byte = self.change(|regs| {
                regs.txe = true;
                regs.txdr
            });
            for index in (0..8).rev() {
                self.put(byte >> index & 1 != 0).await?;
                self.rise().await?;
                self.fall().await?;
            }
            self.put(true).await?;
            let nack = self.rise().await?;
            if nack {
                self.change(|regs| {
                    regs.nackf = true;
                    regs.sending = false;
                });
                self.release();
                return self.ignore().await;
            }
            self.fall().await?;
        }
    }

    /// Take bytes into I2C_RXDR, acknowledging each.
    async fn take(&mut self) -> Result<End, Cut> {
        self.let_go().await?;
        loop {
            let byte = self.receive().await?;
            self.stretch(|regs| !regs.rxne).await?;
            let nack = self.change(|regs| {
                regs.rxdr = byte;
                regs.rxne = true;
                let nack = regs.cr2 & NACK != 0;
                regs.cr2 &= !NACK;
                nack
            });
            self.acknowledge(!nack).await?;
            self.let_go().await?;
        }
    }
}

impl Regs {
    /// The ADDCODE for the address byte `byte`, if it is the target's: OA1,
    /// OA2 with the bits OA2MSK masks, or with GCEN the general call (section
    /// 25.4.8).
    fn matches(&self, byte: u8) -> Option<u8> {
        let address = byte >> 1;
        if self.oar1 & OA_EN != 0
            && self.oar1 & OA1MODE == 0
            && self.oar1 >> 1 & 0x7F == address.into()
        {
            return Some(address);
        }
        if self.oar2 & OA_EN != 0 {
            let mask = self.oar2 >> 8 & 0b111;
            // "When OA2MSK[2:0] is other than 0, the address comparator for OA2
            // excludes the I2C reserved addresses (0000 XXX and 1111 XXX)".
            let reserved = matches!(address >> 3, 0b0000 | 0b1111);
            let own = (self.oar2 >> 1 & 0x7F) >> mask;
            if (mask == 0 || !reserved) && (mask == 7 || u32::from(address) >> mask == own) {
                return Some(address);
            }
        }
        (self.cr1 & GCEN != 0 && byte == 0).then_some(0)
    }
}
