//! The I2C as a target: section 25.3.4 of the PY32F030 Reference Manual V1.6.
//!
//! With PE set the I2C follows each START of another controller. It takes the
//! address on the rising edges of SCL and compares it with I2C_OAR1, and with
//! ENGC with the general call's 00h. If one matches and ACK is set it answers
//! with an ACK. After the ninth clock it sets ADDR, with TRA for a read and
//! GENCALL for a general call. It ignores any other transfer until the next
//! START.
//!
//! Sending (section 25.3.4.1): clearing ADDR sets TxE. A byte in I2C_DR goes
//! out as the clock before it ends, which sets TxE again. If there is none,
//! the target sets BTF, but for the first byte, and holds SCL low until there
//! is. A NACK sets AF, and drops a byte in I2C_DR that did not go out: AN1065
//! V1.6 section 5 has software start again with its first byte.
//!
//! Receiving (section 25.3.4.2): the target answers each byte with an ACK if
//! ACK is set, and puts it in I2C_DR with RxNE set. If the byte before is still
//! there the new one stays in the shift register, and the target sets BTF and
//! holds SCL low until I2C_DR is read.
//!
//! A STOP sets STOPF (section 25.3.4.3), and a STOP or a repeated START clears
//! TRA, GENCALL and BTF. After a NACK, received or sent, the target waits for
//! either, and a STOP does not set STOPF.
//!
//! With NOSTRETCH the target never holds SCL low. A byte that comes while RxNE
//! is set is lost, and one that is not in I2C_DR as SCL rises for its first bit
//! is the one before again. Both set OVR (section 25.3.6.4).
//!
//! A START or STOP that does not come in the first clock after a byte sets BERR
//! (section 25.3.6.1), as long as the target takes part in the transfer. It
//! then acts as any other START or STOP.
//!
//! SDA changes 300 ns after SCL falls, by I2C_CR2's FREQ, and SCL is let go as
//! long after a change of SDA that the target held it low for.
// TODO: check on hardware: that a match with ACK clear does not set ADDR, that
// a NACK that the target sends keeps STOPF clear, as section 25.5.5 suggests
// with "After an acknowledgment (if ACK = 1)", what goes out after an underrun
// of the first byte, whether a START and STOP without a clock between them set
// BERR, and when SDA changes and SCL is let go.

use super::bus::{Bus, Event, Holder, Stopped};
use super::{
    ACK, ADD, ADDMODE, ADDR, AF, ALERT, BERR, BTF, DUALF, ENARP, ENDUAL, ENGC, ENTRIPLE, GENCALL,
    NOSTRETCH, OA2MSK, OVR, SBUSY, SMBALERT, SMBDEFAULT, SMBHOST, SMBTYPE, SMBUS, STOPF, State,
    TRA, TRIPLEF,
};

/// Why a target stopped following a byte.
enum End {
    /// A START or a STOP.
    Start,
    Stop,
    Stopped(Stopped),
}

impl From<Stopped> for End {
    fn from(stopped: Stopped) -> End {
        End::Stopped(stopped)
    }
}

/// The target from a START to a STOP, or to an address that is not its own.
pub(super) struct Target<'a, 'b> {
    bus: &'b mut Bus<'a>,
    /// From SCL's fall to a change of SDA, in cycles of HCLK.
    hold: u64,
    /// When SCL last fell.
    low_at: u64,
    /// The rises of SCL in the byte under way.
    clocks: u32,
    /// The byte under way is the address.
    addressing: bool,
    /// The last address was this target's of 10 bits: it answers the header for
    /// a read next.
    selected: bool,
}

impl<'a, 'b> Target<'a, 'b> {
    pub(super) fn new(bus: &'b mut Bus<'a>) -> Self {
        bus.begin("an I2C target", Holder::Target);
        let hold = bus.cx.regs(|regs| regs.hold() * regs.pclk);
        Target { bus, hold, low_at: 0, clocks: 0, addressing: true, selected: false }
    }

    /// Follow the bus from a START on.
    pub(super) async fn run(&mut self) -> Result<(), Stopped> {
        self.bus.cx.regs(|regs| {
            regs.state.pec = 0;
            regs.state.sr2 |= if regs.traits.extended { SBUSY } else { 0 };
        });
        let result = self.follow().await;
        self.bus.cx.regs(|regs| regs.state.sr2 &= !SBUSY);
        result
    }

    async fn follow(&mut self) -> Result<(), Stopped> {
        loop {
            self.clocks = 0;
            self.addressing = true;
            let stop = match self.transfer().await {
                Ok(()) => return Ok(()),
                Err(End::Stopped(Stopped::TimedOut)) => {
                    // PY32F040 Reference Manual V0.2 section 28.5.6, TIMEOUT:
                    // "the slave device resets communication and the hardware
                    // releases the bus".
                    self.bus.drive(self.bus.sda, true);
                    self.bus.drive(self.bus.scl, true);
                    self.bus.time_out();
                    self.bus.change(State::transfer_end);
                    return Ok(());
                }
                Err(End::Stopped(stopped)) => return Err(stopped),
                Err(End::Start) => false,
                Err(End::Stop) => true,
            };
            let misplaced = self.addressing || self.clocks > 1;
            self.bus.drive(self.bus.sda, true);
            self.bus.change(|state| {
                if misplaced {
                    state.sr1 |= BERR;
                }
                if stop && state.addressed {
                    state.sr1 |= STOPF;
                }
                state.transfer_end();
            });
            if stop {
                return Ok(());
            }
        }
    }

    /// The address, up to the eighth clock of its last byte. Returns the flag
    /// in I2C_SR2 that tells which it is, and whether it is for a read, if the
    /// target answers it.
    /// For an SMBus alert it is SMBALERT in I2C_SR1.
    async fn address(&mut self) -> Result<Option<(u32, bool)>, End> {
        let selected = std::mem::take(&mut self.selected);
        let first = self.receive().await?;
        self.bus.cx.regs(|regs| regs.state.count(first));
        let read = first & 1 != 0;
        if !self.bus.cx.regs(|regs| regs.state.answers_header(first)) {
            let matched = self.bus.cx.regs(|regs| regs.state.answers(first));
            return Ok(matched.map(|matched| (matched, read)));
        }
        if !read {
            self.acknowledge().await?;
            self.sda_set(true).await?;
            let low = self.receive().await?;
            self.bus.cx.regs(|regs| regs.state.count(low));
            self.selected = self
                .bus
                .cx
                .regs(|regs| regs.state.cr1 & ACK != 0 && u32::from(low) == regs.state.oar1 & 0xFF);
            return Ok(self.selected.then_some((0, false)));
        }
        self.selected = selected;
        Ok(selected.then_some((0, true)))
    }

    /// Answer a byte of the address with an ACK, up to the end of its clock.
    async fn acknowledge(&mut self) -> Result<(), End> {
        if let Some(what) = self.bus.cx.access(|regs, bus| regs.wrong_frequency(bus)) {
            return Err(self.bus.fault(what).into());
        }
        self.bus.risks_report(false);
        self.sda_set(false).await?;
        self.rise().await?;
        self.fall().await
    }

    /// The address, and the bytes after it if it is this target's.
    async fn transfer(&mut self) -> Result<(), End> {
        self.fall().await?;
        let Some((matched, read)) = self.address().await? else { return Ok(()) };
        self.acknowledge().await?;
        self.clocks = 0;
        self.addressing = false;
        let held = self.stretches();
        if held {
            self.bus.drive(self.bus.scl, false);
        }
        let sends = read && self.bus.cx.regs(|regs| regs.traits.txe_with_addr);
        self.bus.change(|state| {
            state.addressed = true;
            state.sending = sends;
            let alert = matched & SMBALERT;
            state.sr1 |= ADDR | alert;
            state.sr2 |= if read { TRA } else { 0 } | matched & !alert;
        });
        self.sda_set(true).await?;
        if held {
            self.bus.stretch(|state| state.sr1 & ADDR == 0).await?;
        }
        if read {
            self.bytes_send(held).await
        } else {
            self.bus.drive(self.bus.scl, true);
            self.bytes_receive().await
        }
    }

    /// Whether the target holds SCL low for software.
    fn stretches(&self) -> bool {
        self.bus.cx.regs(|regs| regs.state.cr1 & NOSTRETCH == 0)
    }

    async fn event(&mut self) -> Result<Event, End> {
        self.bus.check()?;
        let event = self.bus.event().await;
        self.bus.check()?;
        Ok(event?)
    }

    /// Wait for SCL to rise, and return SDA.
    async fn rise(&mut self) -> Result<bool, End> {
        while self.event().await? != Event::Rise {}
        self.risen()
    }

    /// SCL has risen: the level of SDA.
    fn risen(&mut self) -> Result<bool, End> {
        self.clocks += 1;
        self.bus.level(self.bus.scl)?;
        Ok(self.bus.level(self.bus.sda)?)
    }

    /// Wait for SCL to fall. A START or STOP before that is the end.
    async fn fall(&mut self) -> Result<(), End> {
        loop {
            match self.event().await? {
                Event::Fall => break,
                Event::Start => return Err(End::Start),
                Event::Stop => return Err(End::Stop),
                Event::Rise | Event::Other => {}
            }
        }
        self.low_at = self.bus.cx.now();
        Ok(())
    }

    /// Change SDA in the low period.
    async fn sda_set(&mut self, high: bool) -> Result<(), End> {
        self.bus.until(self.low_at + self.hold).await?;
        self.bus.drive(self.bus.sda, high);
        Ok(())
    }

    /// Receive the eight bits of a byte.
    async fn receive(&mut self) -> Result<u8, End> {
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.rise().await?);
            self.fall().await?;
        }
        Ok(byte)
    }

    /// Wait for a repeated START or a STOP, after a NACK.
    async fn ended(&mut self) -> Result<(), End> {
        self.bus.change(|state| state.addressed = false);
        loop {
            self.fall().await?;
        }
    }

    async fn bytes_receive(&mut self) -> Result<(), End> {
        // What ACK said when the byte before was answered, for POS.
        let mut before = self.bus.cx.regs(|regs| regs.state.cr1 & ACK != 0);
        let mut code_next = false;
        loop {
            let byte = self.receive().await?;
            let by_dma = self.bus.cx.access(|regs, bus| regs.code_by_dma(bus));
            let code = self.bus.change(|state| state.check(byte, &mut code_next, by_dma));
            let acknowledge = self.bus.cx.regs(|regs| regs.state.acknowledges(&mut before))
                && code != Some(false);
            if acknowledge {
                self.sda_set(false).await?;
            }
            self.rise().await?;
            self.fall().await?;
            self.clocks = 0;
            let stretches = self.stretches();
            let full = self.bus.change(|state| {
                if !stretches && state.is_full() {
                    state.sr1 |= OVR;
                    return false;
                }
                state.store(byte)
            });
            if full {
                self.bus.drive(self.bus.scl, false);
            }
            self.sda_set(true).await?;
            if full {
                self.bus.stretch(|state| state.shift.is_none()).await?;
                self.bus.drive(self.bus.scl, true);
            }
            if !acknowledge {
                return self.ended().await;
            }
        }
    }

    /// Send bytes until a NACK. `held` says that the target holds SCL low.
    async fn bytes_send(&mut self, mut held: bool) -> Result<(), End> {
        loop {
            let byte = self.first_bit(held).await?;
            self.fall().await?;
            for index in (0..7).rev() {
                self.sda_set(byte >> index & 1 != 0).await?;
                self.rise().await?;
                self.fall().await?;
            }
            self.sda_set(true).await?;
            let nack = self.rise().await?;
            self.fall().await?;
            self.clocks = 0;
            if nack {
                self.bus.change(|state| {
                    state.sr1 |= AF;
                    state.sending = false;
                    state.tx = None;
                });
                return self.ended().await;
            }
            held = self.stretches() && self.bus.cx.regs(|regs| !regs.state.has_byte());
            if held {
                self.bus.drive(self.bus.scl, false);
                self.bus.change(|state| state.sr1 |= BTF);
            }
        }
    }

    /// Take the next byte to send, and put its first bit on SDA, up to the rise
    /// of SCL.
    async fn first_bit(&mut self, held: bool) -> Result<u8, End> {
        if held {
            self.bus.stretch(State::has_byte).await?;
        }
        let first = |byte: u8| byte >> 7 != 0;
        // Without a byte SDA already has the bit that goes out if none comes.
        let before = self.bus.cx.regs(|regs| regs.state.sent);
        let mut byte = self.take();
        self.sda_set(first(byte.unwrap_or(before))).await?;
        if held {
            self.bus.until(self.bus.cx.now() + self.hold).await?;
            self.bus.drive(self.bus.scl, true);
        }
        while self.event().await? != Event::Rise {
            if byte.is_none() {
                byte = self.take();
                if let Some(byte) = byte {
                    self.bus.drive(self.bus.sda, first(byte));
                }
            }
        }
        self.risen()?;
        if byte.is_none() {
            self.bus.change(|state| state.sr1 |= OVR);
        }
        Ok(byte.unwrap_or(before))
    }

    /// The byte in I2C_DR, now in the shift register.
    fn take(&self) -> Option<u8> {
        self.bus.change(|state| {
            let byte = state.next_byte()?;
            state.sr1 &= !BTF;
            state.sent = byte;
            Some(byte)
        })
    }
}

impl State {
    /// Whether the target answers this first byte as the header of its 10-bit
    /// address: 11110, ADD[9:8] and the direction. PY32F040 Reference Manual
    /// V0.2 sections 28.3.5.3 and 28.5.3.
    fn answers_header(&self, byte: u8) -> bool {
        let header = 0b1111_0000 | (self.oar1 & ADD) >> 8 << 1;
        self.cr1 & ACK != 0 && self.oar1 & ADDMODE != 0 && u32::from(byte & !1) == header
    }

    /// The flag in I2C_SR2 that tells which address this address byte is, if
    /// the target answers it. I2C_OAR1's has none.
    ///
    /// Section 25.5.1, ENGC: "0: Disable general call. Respond to address 00h
    /// with NACK". PY32F040 Reference Manual V0.2 section 28.5.4, ENDUAL: "In
    /// 7-bit address mode, both OAR1 and OAR2 are recognised", and section
    /// 28.5.7, DUALF: "1: Received address matches OAR2." Section 28.5.3,
    /// ADDMODE: "1: 10-bit slave address (not responding to a 7-bit address)".
    fn answers(&self, address: u8) -> Option<u32> {
        let own = |register: u32| u32::from(address & !1) == register & 0xFE;
        let second = || {
            // PY32F032 Reference Manual (Chinese) V0.3 section 26.4.4.
            let masked = self.oar2 & OA2MSK;
            let ignored = (2 << (masked >> OA2MSK.trailing_zeros())) - 1;
            let reserved = matches!(address >> 4, 0 | 0xF);
            self.oar2 & ENDUAL != 0
                && (u32::from(address) ^ self.oar2) & 0xFF & !ignored == 0
                && !(masked != 0 && reserved)
        };
        let third = || self.oar3 & ENTRIPLE != 0 && own(self.oar3);
        let smbus = |bits: u32| self.cr1 & (bits | SMBUS | SMBTYPE) == bits | SMBUS;
        let matched = match address {
            // The addresses of the SMBus specification 2.0 table 4: the default
            // one of a device, the host's, and the alert response's.
            0xC2 | 0xC3 if smbus(ENARP) => SMBDEFAULT,
            0x10 | 0x11 if smbus(ENARP | SMBTYPE) => SMBHOST,
            0x18 | 0x19 if smbus(ALERT) => SMBALERT,
            0 if self.cr1 & ENGC != 0 => GENCALL,
            0 | 1 => return None,
            _ if self.oar1 & ADDMODE != 0 => return None,
            _ if own(self.oar1) => 0,
            // Where both match, the flags' descriptions have both set.
            _ => match (second(), third()) {
                (false, false) => return None,
                (true, false) => DUALF,
                (false, true) => TRIPLEF,
                (true, true) => DUALF | TRIPLEF,
            },
        };
        (self.cr1 & ACK != 0).then_some(matched)
    }
}
