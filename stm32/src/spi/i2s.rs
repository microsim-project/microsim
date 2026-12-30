//! I2S mode of the SPIs.
//!
//! PY32F040 Reference Manual V0.2 section 29.4 describes it, and RM0490 rev 6
//! section 27.7 the same for the STM32C0 and G0. The sections cited are the
//! PY32F040's. Each SPI model gives what differs: the clock that I2S divides,
//! which is PCLK on the PY32F040 and I2S1's kernel clock on the C0 and G0, the
//! bits of SPI_I2SCFGR, of which the C0 and G0 have ASTRTEN too, and the
//! fastest CK of a target.
//!
//! With I2SMOD in SPI_I2SCFGR the interface moves audio over the SPI's pins: CK
//! on SCK, WS on NSS and SD on MOSI. The pads that have MISO have the clock
//! output MCK too (Datasheet V1.1 tables 3-3 to 3-6), so it goes out there.
//!
//! A frame has a left and then a right channel of 16 bits, or of 32 with CHLEN
//! or a DATLEN of 24 or 32 bits, the MSB first. SPI_DR has half-words: one for
//! 16 bits of data, whose other half is 0 in a channel of 32 bits, and two
//! for 24 and 32 bits (section 29.4.2). With the PCM standard a frame has one
//! channel.
//!
//! SD and WS change as CK falls, and a receiver takes SD as CK rises, whatever
//! CKPOL, which gives the level of CK at rest. WS tells of the channel, one
//! period of CK ahead with the Philips standard, and with it with the other
//! two. PCM has a pulse of one period before the frame, or one of 13 at its
//! start with PCMSYNC (figures 29-11 to 29-32).
//!
//! # As a controller
//!
//! CK has PCLK / (2 * I2SDIV + ODD). With MCKOE that is MCK, which runs while
//! I2SE is set, and CK has an eighth of it for channels of 16 bits and a
//! quarter for those of 32 (section 29.4.3). Table 29-35 has SYSCLK as the
//! source, which is the same without prescalers. Figure 8-1 brings PCLK to the
//! peripherals, and Datasheet V1.1 section 5.3.22.3 gives CK's times for a
//! PCLK.
//!
//! A sender starts with the first half-word in SPI_DR. It moves each to the
//! shift register with its first bit, which sets TXE. With SPI_DR empty at the
//! end of a frame it stops, and BSY is cleared. A receiver starts with I2SE. As
//! that is cleared it stops after the half-word under way, as the ways to
//! switch it off in section 29.4.4 need. BSY stays clear.
//!
//! # As a target
//!
//! It waits for WS to begin a frame, and counts the bits from there. A sender
//! without a half-word in SPI_DR as its first bit is due sets UDR. SD is at a
//! level nobody knows then until I2SE is cleared and set again, as section
//! 29.4.6.4 wants. BSY is clear from the last bit of a half-word to the first
//! of the next. A CK above the fastest of the datasheet is a finding.
//!
//! # Flags
//!
//! CHSIDE has the channel of the next half-word that SPI_DR needs, or of the
//! one it received. A half-word received with RXNE set is lost, with OVR set,
//! and so are those after it until a read of SPI_SR and then of SPI_DR clears
//! OVR. A read of SPI_SR clears UDR. TXE is clear while I2SE is.
// TODO: check on hardware: that an odd divider makes the low half of CK the
// longer, how long after the write of SPI_DR or of I2SE a controller starts, that
// it stops at the end of a frame without data, what SD has before the first
// frame, when BSY is clear between half-words, whether TXE is ever set for a
// receiver, and whether a PCM controller's first long pulse starts a period
// early, as figure 29-29 draws it, but not the others.
//!
//! # Not modelled
//!
//! A fault: SPI_DR empty in the middle of a controller's frame, as "It is not
//! possible to transmit only partial data frames", a WS that does not go with
//! CHLEN, SPE with I2SMOD, a change of the settings while I2SE is set, clearing
//! I2SE while a half-word waits or goes out, and Stop mode or a stopped clock
//! with I2SE set. A write that clears I2SE and I2SMOD can change the settings,
//! and ends I2S at once. The external clock I2S_CKIN is not modelled either, as
//! no document says what selects it.

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::{Cx, Registers};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::{Finding, PeripheralFault};

use super::{BSY, ERRIE, OVR, RXNE, RXNEIE, TXE, TXEIE};

// SPI_I2SCFGR, section 29.5.8.
pub const CHLEN: u32 = 1 << 0;
pub const DATLEN: u32 = 0b11 << 1;
pub const CKPOL: u32 = 1 << 3;
pub const I2SSTD: u32 = 0b11 << 4;
pub const PCMSYNC: u32 = 1 << 7;
/// I2SCFG's low bit: the interface receives.
pub const RECEIVE: u32 = 1 << 8;
/// I2SCFG's high bit: the interface is a controller.
pub const CONTROLLER: u32 = 1 << 9;
pub const I2SE: u32 = 1 << 10;
pub const I2SMOD: u32 = 1 << 11;
/// RM0490 rev 6 section 27.9.8. The PY32F040 lacks it.
pub const ASTRTEN: u32 = 1 << 12;

// SPI_I2SPR, section 29.5.9.
pub const I2SDIV: u32 = 0xFF;
pub const ODD: u32 = 1 << 8;
pub const MCKOE: u32 = 1 << 9;

// SPI_SR, section 29.5.3.
pub const CHSIDE: u32 = 1 << 2;
pub const UDR: u32 = 1 << 3;

const CONTROLLER_BY: &str = "an I2S controller";
const TARGET_BY: &str = "an I2S target";

/// The drivers on the pins that I2S uses, and the signals that read them: CK on
/// SCK, WS on NSS, SD on MOSI and MCK on MISO.
#[derive(Clone, Copy)]
pub(super) struct Pins {
    pub(super) sck: DriverId,
    pub(super) mosi: DriverId,
    pub(super) miso: DriverId,
    pub(super) nss: DriverId,
    pub(super) sck_in: NetId,
    pub(super) mosi_in: NetId,
    pub(super) nss_in: NetId,
}

/// The registers of an SPI model whose interface has I2S mode.
pub(super) trait Host: Registers {
    fn i2s(&self) -> &I2s;
    fn i2s_mut(&mut self) -> &mut I2s;
    fn i2s_pins(&self) -> Pins;
    /// Counts I2SE, and SPE, being set or cleared.
    fn enabled(&self) -> u64;
    /// HCLK cycles per cycle of the clock that I2S divides, as when I2SE was
    /// set.
    fn i2s_clock(&self) -> u64;
    /// Whether the model has I2S mode.
    fn models_i2s(&self) -> bool;
    /// Whether SPE is set, or the SPI ends a frame.
    fn spi_on(&self) -> bool;
    /// The bits of SPI_I2SCFGR.
    fn cfgr_bits(&self) -> u32;
    /// Refuse setting I2SE where the clock that I2S counts does not allow it.
    fn check_start(&self, cx: &BusCx) -> Result<(), PeripheralFault>;
    /// The fastest CK of a target that sends, or receives, in hertz.
    fn fastest_target_ck(&self, sends: bool) -> u64;
    /// Change the flags of I2S now, keeping the interrupt request from before
    /// for this cycle, and drive the DMA requests that the change sets or
    /// clears.
    fn i2s_change<T>(&mut self, cx: &mut BusCx, change: impl FnOnce(&mut I2s) -> T) -> T;
    /// I2SE set, or I2S stopped: hold or release the clock that I2S counts,
    /// take its cycles for [`Host::i2s_clock`], and count the switch.
    fn i2s_clock_hold(&mut self, on: bool, cx: &mut BusCx);
    /// Tell the gate what closing it would do now.
    fn tell_gate(&mut self, cx: &mut BusCx);
}

/// I2SE was cleared, so I2S stopped short.
struct Disabled;

/// What the interface keeps for I2S.
#[derive(Clone)]
pub(super) struct I2s {
    /// SPI_I2SCFGR and SPI_I2SPR.
    pub(super) cfgr: u32,
    pub(super) pr: u32,
    /// The half-word in SPI_DR that is to be sent.
    tx: Option<u16>,
    /// The last half-word received, and whether it was not read.
    rx: Option<u16>,
    rxne: bool,
    /// The flags. CHSIDE is set for the right channel.
    chside: bool,
    udr: bool,
    ovr: bool,
    /// SPI_SR was read with OVR set: a read of SPI_DR clears it.
    ovr_seen: bool,
    /// Bits go out, or come in to a target.
    busy: bool,
    /// A target has run out of data since I2SE was set.
    ran_out: bool,
    /// I2SE was cleared, and a controller's last half-word is under way.
    stopping: bool,
}

/// The standards of I2SSTD.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Standard {
    Philips,
    /// Those aligned to the MSB and the LSB.
    Aligned,
    PcmShort,
    PcmLong,
}

/// What a frame is made of.
#[derive(Clone, Copy)]
struct Format {
    standard: Standard,
    /// The half-words of a channel, each as the bits that its data has: none
    /// for one that SPI_DR does not have.
    halves: &'static [u16],
}

impl Format {
    /// Section 29.4.2.
    fn new(cfgr: u32) -> Format {
        let standard = match ((cfgr & I2SSTD) >> 4, cfgr & PCMSYNC != 0) {
            (0, _) => Standard::Philips,
            (1 | 2, _) => Standard::Aligned,
            (_, false) => Standard::PcmShort,
            (_, true) => Standard::PcmLong,
        };
        let low = (cfgr & I2SSTD) >> 4 == 2;
        let halves: &[u16] = match ((cfgr & DATLEN) >> 1, cfgr & CHLEN != 0) {
            (0, false) => &[0xFFFF],
            (0, true) if low => &[0, 0xFFFF],
            (0, true) => &[0xFFFF, 0],
            (1, _) if low => &[0x00FF, 0xFFFF],
            (1, _) => &[0xFFFF, 0xFF00],
            _ => &[0xFFFF, 0xFFFF],
        };
        Format { standard, halves }
    }

    fn channel_bits(&self) -> usize {
        16 * self.halves.len()
    }

    /// The bits of a frame.
    fn bits(&self) -> usize {
        let channels = match self.standard {
            Standard::Philips | Standard::Aligned => 2,
            Standard::PcmShort | Standard::PcmLong => 1,
        };
        channels * self.channel_bits()
    }

    /// Whether WS begins a frame a period of CK before its first bit.
    fn leads(&self) -> bool {
        matches!(self.standard, Standard::Philips | Standard::PcmShort)
    }

    /// WS while bit `bit` of a frame is on SD, with a frame after this one.
    fn ws(&self, bit: usize) -> bool {
        match self.standard {
            // Low for the left channel.
            Standard::Philips => ((bit + 1) % self.bits()) >= self.channel_bits(),
            Standard::Aligned => bit < self.channel_bits(),
            Standard::PcmShort => bit + 1 == self.bits(),
            Standard::PcmLong => bit < 13,
        }
    }

    /// WS as a frame begins. It is at the other level before.
    fn begins(&self) -> bool {
        self.standard != Standard::Philips
    }

    /// The data that the half-word at `bit` has.
    fn mask(&self, bit: usize) -> u16 {
        self.halves[bit / 16 % self.halves.len()]
    }

    /// Whether the half-word at `bit` is of the right channel.
    fn is_right(&self, bit: usize) -> bool {
        bit % self.bits() >= self.channel_bits()
    }

    /// Whether the next half-word that SPI_DR has after the one at `bit` is of
    /// the right channel.
    fn next_is_right(&self, bit: usize) -> bool {
        let mut next = bit + 16;
        while self.mask(next) == 0 {
            next += 16;
        }
        self.is_right(next)
    }

    /// Whether what SPI_DR has for the half-word at `bit` is over with it.
    fn is_over(&self, bit: usize) -> bool {
        let next = bit + 16;
        next.is_multiple_of(self.channel_bits()) || self.mask(bit) != 0 && self.mask(next) != 0
    }
}

impl I2s {
    pub(super) const RESET: I2s = I2s {
        cfgr: 0,
        pr: 2,
        tx: None,
        rx: None,
        rxne: false,
        chside: false,
        udr: false,
        ovr: false,
        ovr_seen: false,
        busy: false,
        ran_out: false,
        stopping: false,
    };

    /// After reset, with SPI_I2SPR at `pr`.
    pub(super) fn with_pr(pr: u32) -> I2s {
        I2s { pr, ..I2s::RESET }
    }

    /// Whether the interface is in I2S mode, not SPI mode.
    pub(super) fn is_selected(&self) -> bool {
        self.cfgr & I2SMOD != 0
    }

    /// Whether I2SE is set, or a controller still ends a half-word.
    pub(super) fn is_on(&self) -> bool {
        self.is_selected() && self.cfgr & I2SE != 0 || self.stopping
    }

    fn sends(&self) -> bool {
        self.cfgr & RECEIVE == 0
    }

    fn is_controller(&self) -> bool {
        self.cfgr & CONTROLLER != 0
    }

    pub(super) fn txe(&self) -> bool {
        self.cfgr & I2SE != 0 && self.sends() && self.tx.is_none()
    }

    pub(super) fn rxne(&self) -> bool {
        self.rxne
    }

    /// Section 29.4.6.1: it is "always low" for a controller that receives.
    fn bsy(&self) -> bool {
        match (self.is_controller(), self.sends()) {
            (true, true) => self.busy || self.tx.is_some(),
            (true, false) => false,
            (false, _) => self.busy,
        }
    }

    /// FTLVL and FRLVL are "not used in I2S mode" (section 29.5.3).
    pub(super) fn sr(&self) -> u32 {
        let bit = |set: bool, bit: u32| if set { bit } else { 0 };
        bit(self.rxne, RXNE)
            | bit(self.txe(), TXE)
            | bit(self.chside, CHSIDE)
            | bit(self.udr, UDR)
            | bit(self.ovr, OVR)
            | bit(self.bsy(), BSY)
    }

    /// Table 29-2, with SPI_CR2.
    pub(super) fn request(&self, cr2: u32) -> bool {
        let on = |bit: u32| cr2 & bit != 0;
        self.txe() && on(TXEIE) || self.rxne && on(RXNEIE) || (self.ovr || self.udr) && on(ERRIE)
    }

    /// What a read of SPI_SR clears.
    pub(super) fn sr_read(&mut self) {
        self.ovr_seen |= self.ovr;
        self.udr = false;
    }

    /// The last half-word received. `None` if there was none.
    pub(super) fn dr_read(&mut self) -> Option<u16> {
        self.rxne = false;
        if std::mem::take(&mut self.ovr_seen) {
            self.ovr = false;
        }
        self.rx
    }

    pub(super) fn dr_write(&mut self, value: u16) -> Result<(), PeripheralFault> {
        let what = if self.cfgr & I2SE == 0 {
            "writing SPI_DR in I2S mode with I2SE clear"
        } else if !self.sends() {
            "writing SPI_DR as an I2S receiver"
        } else if self.tx.is_some() {
            "writing SPI_DR in I2S mode with TXE clear"
        } else {
            self.tx = Some(value);
            return Ok(());
        };
        Err(PeripheralFault::Unmodelled { what })
    }

    /// Take the half-word at `bit` from SPI_DR, if there is one.
    fn take(&mut self, format: Format, bit: usize) -> Option<u16> {
        let word = self.tx.take()?;
        self.chside = format.next_is_right(bit);
        Some(word & format.mask(bit))
    }

    /// Put the half-word that ended with those after `bit` in SPI_DR, or lose
    /// it.
    fn store(&mut self, word: u16, format: Format, bit: usize) {
        if format.mask(bit) == 0 {
            return;
        }
        if self.rxne || self.ovr {
            self.ovr = true;
            return;
        }
        self.rx = Some(word & format.mask(bit));
        self.rxne = true;
        self.chside = format.is_right(bit);
    }
}

/// Write SPI_I2SCFGR.
pub(super) fn cfgr_write(
    host: &mut impl Host,
    value: u32,
    cx: &mut BusCx,
) -> Result<(), PeripheralFault> {
    let refuse = |what| Err(PeripheralFault::Unmodelled { what });
    let changed = host.i2s().cfgr ^ value;
    if value & !host.cfgr_bits() != 0 {
        return refuse("a reserved bit of SPI_I2SCFGR");
    }
    if value & ASTRTEN != 0 {
        // TODO: check on hardware how a target with ASTRTEN starts. RM0490 rev
        // 6 section 27.7.3 has it enabled "before the WS becomes active", but
        // not what it does if it is not.
        return refuse("an I2S target's asynchronous start (SPI_I2SCFGR ASTRTEN)");
    }
    if value & I2SMOD != 0 && !host.models_i2s() {
        return refuse("the SPI's I2S mode (SPI_I2SCFGR I2SMOD)");
    }
    if changed & I2SMOD != 0 && host.spi_on() {
        return refuse("changing I2SMOD while SPE is set");
    }
    // Puya's drivers clear I2SMOD with I2SE, and the HAL the settings too.
    let leaves = host.i2s().cfgr & I2SE != 0 && value & (I2SE | I2SMOD) == 0;
    if host.i2s().is_on() && changed & !I2SE != 0 && !leaves {
        return refuse("changing SPI_I2SCFGR while I2SE is set");
    }
    if changed & I2SE == 0 {
        host.i2s_mut().cfgr = value;
        return Ok(());
    }
    if value & I2SE == 0 {
        let waits = host.i2s().sends() && !host.i2s().ran_out;
        if waits && (host.i2s().bsy() || host.i2s().tx.is_some()) {
            // Section 29.4.4: "It is recommended to wait for the flag bits
            // TXE=1 and BSY=0".
            return refuse("clearing I2SE while a half-word waits or goes out");
        }
        host.i2s_mut().cfgr = value;
        if !leaves && host.i2s().is_controller() && !host.i2s().sends() {
            host.i2s_mut().stopping = true;
        } else {
            switch(host, false, cx);
        }
        return Ok(());
    }
    if host.i2s().stopping {
        return refuse("setting I2SE before the last half-word has ended");
    }
    if value & I2SMOD == 0 {
        return refuse("setting I2SE without I2SMOD");
    }
    if value & DATLEN == DATLEN {
        return refuse("the DATLEN 11 of SPI_I2SCFGR, which is not allowed");
    }
    if value & CONTROLLER != 0 && host.i2s().pr & I2SDIV < 2 {
        return refuse("an I2SDIV of 0 or 1");
    }
    host.check_start(cx)?;
    host.i2s_mut().cfgr = value;
    switch(host, true, cx);
    Ok(())
}

/// Write SPI_I2SPR.
pub(super) fn pr_write(host: &mut impl Host, value: u32) -> Result<(), PeripheralFault> {
    let what = if value & !(MCKOE | ODD | I2SDIV) != 0 {
        "a reserved bit of SPI_I2SPR"
    } else if host.i2s().is_on() && value != host.i2s().pr {
        "changing SPI_I2SPR while I2SE is set"
    } else {
        host.i2s_mut().pr = value;
        return Ok(());
    };
    Err(PeripheralFault::Unmodelled { what })
}

/// I2SE set, or I2S has stopped: hold the clock, and drive or release the
/// pins.
fn switch(host: &mut impl Host, on: bool, cx: &mut BusCx) {
    host.i2s_clock_hold(on, cx);
    let i2s = host.i2s_mut();
    if on {
        *i2s = I2s { tx: None, chside: false, ran_out: false, ..i2s.clone() };
    }
    i2s.stopping = false;
    i2s.busy = false;
    let (cfgr, pr) = (i2s.cfgr, i2s.pr);
    let controller = on && i2s.is_controller();
    let sends = on && i2s.sends();
    let pins = host.i2s_pins();
    let level = |high: bool| if high { Drive::High } else { Drive::Low };
    let controls = |drive: Drive| if controller { drive } else { Drive::HighZ };
    cx.drive(pins.sck, controls(level(cfgr & CKPOL != 0)));
    cx.drive(pins.nss, controls(level(!Format::new(cfgr).begins())));
    cx.drive(pins.miso, if pr & MCKOE != 0 { controls(Drive::Low) } else { Drive::HighZ });
    cx.drive(pins.mosi, if sends { Drive::Unknown } else { Drive::HighZ });
    host.tell_gate(cx);
}

/// Move audio until I2SE is cleared.
pub(super) async fn run<H: Host>(cx: &Cx<H>) {
    let controls = cx.regs(|regs| regs.i2s().is_controller());
    // Clearing I2SE ends either.
    let _: Result<(), Disabled> =
        if controls { Controller::new(cx).run().await } else { Target::new(cx).run().await };
}

/// What both roles use.
struct Audio<'a, H: Host> {
    cx: &'a Cx<H>,
    /// [`Host::enabled`] when it began.
    enabled: u64,
    pins: Pins,
    format: Format,
    sends: bool,
    by: &'static str,
}

impl<'a, H: Host> Audio<'a, H> {
    fn new(cx: &'a Cx<H>, by: &'static str) -> Self {
        cx.regs(|regs| Audio {
            cx,
            enabled: regs.enabled(),
            pins: regs.i2s_pins(),
            format: Format::new(regs.i2s().cfgr),
            sends: regs.i2s().sends(),
            by,
        })
    }

    fn check(&self) -> Result<(), Disabled> {
        if self.cx.regs(|regs| regs.enabled() == self.enabled) { Ok(()) } else { Err(Disabled) }
    }

    /// Change the flags now, and what depends on them.
    fn change<T>(&self, change: impl FnOnce(&mut I2s) -> T) -> T {
        self.cx.access(|regs, bus| regs.i2s_change(bus, change))
    }

    /// Put bit `bit` of a frame, which has `word` in its half-word, on SD.
    fn send(&self, word: u16, bit: usize) {
        let high = word >> (15 - bit % 16) & 1 != 0;
        self.cx.drive(self.pins.mosi, if high { Drive::High } else { Drive::Low });
    }

    /// Whether `net` was high at the edge of `cycle`, with every change that
    /// reached it then. One that floats, or is at a level nobody knows, is a
    /// finding, and low if that is allowed.
    fn is_high(&self, net: NetId, cycle: u64) -> bool {
        let (level, time) = self.cx.nets(|nets, clock| {
            let time = clock.time_of_edge(cycle);
            (nets.level_at(net, time), time)
        });
        if let Some(finding) = Finding::unclear_input(level, net, time, self.by) {
            self.cx.report(finding);
        }
        level == Level::High
    }

    /// Stop the machine.
    async fn fault(&self, what: &'static str) -> Disabled {
        self.cx.fault(PeripheralFault::Unmodelled { what });
        std::future::pending().await
    }
}

/// The clock output MCK.
struct Mck {
    /// Its high and low times, and the cycle of its next edge.
    times: [u64; 2],
    next: u64,
    is_high: bool,
}

/// The interface as a controller, with its times in cycles of HCLK.
struct Controller<'a, H: Host> {
    audio: Audio<'a, H>,
    mck: Option<Mck>,
    /// The low and the high time of CK.
    low: u64,
    high: u64,
    /// CKPOL.
    idle: bool,
}

impl<'a, H: Host> Controller<'a, H> {
    fn new(cx: &'a Cx<H>) -> Self {
        let audio = Audio::new(cx, CONTROLLER_BY);
        let (cfgr, pr, pclk) = cx.regs(|regs| (regs.i2s().cfgr, regs.i2s().pr, regs.i2s_clock()));
        let high = u64::from(pr & I2SDIV) * pclk;
        let low = high + if pr & ODD != 0 { pclk } else { 0 };
        let mck = (pr & MCKOE != 0).then(|| Mck {
            times: [high, low],
            next: cx.now() + 1,
            is_high: false,
        });
        // The dividers by 8 and by 4 have even halves.
        let half = (low + high) * if audio.format.halves.len() == 1 { 4 } else { 2 };
        let (low, high) = if mck.is_some() { (half, half) } else { (low, high) };
        Controller { audio, mck, low, high, idle: cfgr & CKPOL != 0 }
    }

    /// Drive the edges of MCK up to now, and return when the next comes.
    fn mck(&mut self) -> Option<u64> {
        let mck = self.mck.as_mut()?;
        while mck.next <= self.audio.cx.now() {
            mck.is_high = !mck.is_high;
            mck.next += mck.times[usize::from(!mck.is_high)];
            let drive = if mck.is_high { Drive::High } else { Drive::Low };
            self.audio.cx.drive(self.audio.pins.miso, drive);
        }
        Some(mck.next)
    }

    /// Wait until `cycle`.
    async fn until(&mut self, cycle: u64) -> Result<(), Disabled> {
        loop {
            self.audio.check()?;
            let next = self.mck();
            if self.audio.cx.now() >= cycle {
                return Ok(());
            }
            let next = next.map_or(cycle, |next| next.min(cycle));
            first([self.audio.cx.until(next), self.audio.cx.written()]).await;
        }
    }

    fn ck_drive(&self, high: bool) {
        self.audio.cx.drive(self.audio.pins.sck, if high { Drive::High } else { Drive::Low });
    }

    fn ws_drive(&self, high: bool) {
        self.audio.cx.drive(self.audio.pins.nss, if high { Drive::High } else { Drive::Low });
    }

    async fn run(&mut self) -> Result<(), Disabled> {
        loop {
            self.audio.check()?;
            let next = self.mck();
            if self.audio.cx.regs(|regs| regs.i2s().stopping) {
                self.audio.cx.access(|regs, bus| switch(regs, false, bus));
                return Err(Disabled);
            }
            if !self.audio.sends || self.audio.cx.regs(|regs| regs.i2s().tx.is_some()) {
                self.frames().await?;
                continue;
            }
            let next = next.map(|cycle| self.audio.cx.until(cycle));
            first(next.into_iter().chain([self.audio.cx.written()])).await;
        }
    }

    /// Frames that follow each other, from the cycle after now: until there is
    /// nothing to send, or a receiver is switched off.
    async fn frames(&mut self) -> Result<(), Disabled> {
        let format = self.audio.format;
        self.audio.change(|i2s| i2s.busy = true);
        let mut fall = self.audio.cx.now() + 1;
        if !self.idle {
            // CK has to rise before it can fall.
            self.until(fall).await?;
            self.ck_drive(true);
            fall += self.high;
        }
        if format.leads() {
            self.until(fall).await?;
            self.ck_drive(false);
            self.ws_drive(format.begins());
            self.until(fall + self.low).await?;
            self.ck_drive(true);
            fall += self.low + self.high;
        }
        let mut goes_on = true;
        let mut word = 0;
        while goes_on {
            for bit in 0..format.bits() {
                self.until(fall).await?;
                self.ck_drive(false);
                if self.audio.sends {
                    if bit % 16 == 0 {
                        word = self.next_word(bit).await?;
                    }
                    self.audio.send(word, bit);
                }
                if bit + 1 == format.bits() {
                    goes_on = self.goes_on();
                }
                // After the last frame WS rests, which only the standards that
                // are ahead with it have to know now.
                if goes_on || !format.leads() {
                    self.ws_drive(format.ws(bit));
                }
                let rise = fall + self.low;
                self.until(rise).await?;
                self.ck_drive(true);
                fall = rise + self.high;
                if !self.audio.sends {
                    self.until(rise + 1).await?;
                    word = word << 1 | u16::from(self.audio.is_high(self.audio.pins.mosi_in, rise));
                    if bit % 16 == 15 {
                        self.audio.change(|i2s| i2s.store(word, format, bit - 15));
                        if !self.goes_on() {
                            goes_on = false;
                            break;
                        }
                    }
                }
            }
        }
        self.until(fall).await?;
        self.ck_drive(self.idle);
        self.ws_drive(!format.begins());
        self.audio.change(|i2s| i2s.busy = false);
        Ok(())
    }

    /// Whether there is something to send, or a receiver is still on.
    fn goes_on(&self) -> bool {
        self.audio.cx.regs(|regs| {
            if self.audio.sends { regs.i2s().tx.is_some() } else { !regs.i2s().stopping }
        })
    }

    /// The half-word that goes out from `bit` on.
    async fn next_word(&self, bit: usize) -> Result<u16, Disabled> {
        let format = self.audio.format;
        if format.mask(bit) == 0 {
            return Ok(0);
        }
        match self.audio.change(|i2s| i2s.take(format, bit)) {
            Some(word) => Ok(word),
            None => Err(self
                .audio
                .fault("an I2S controller with nothing in SPI_DR in the middle of a frame")
                .await),
        }
    }
}

/// The interface as a target.
struct Target<'a, H: Host> {
    audio: Audio<'a, H>,
    /// CK and WS as they were last seen, `true` for high.
    ck: bool,
    ws: bool,
}

/// What a target sees.
#[derive(Clone, Copy, Default)]
struct Seen {
    rise: bool,
    fall: bool,
    /// WS has changed to what begins a frame.
    begins: bool,
}

impl<'a, H: Host> Target<'a, H> {
    fn new(cx: &'a Cx<H>) -> Self {
        let audio = Audio::new(cx, TARGET_BY);
        let [ck, ws] = [audio.pins.sck_in, audio.pins.nss_in].map(|net| cx.level(net));
        Target { audio, ck: ck == Level::High, ws: ws == Level::High }
    }

    /// Wait for CK or WS to change.
    async fn event(&mut self) -> Result<Seen, Disabled> {
        loop {
            self.audio.check()?;
            let nets = [self.audio.pins.sck_in, self.audio.pins.nss_in];
            let [ck, ws] = nets.map(|net| self.audio.cx.level(net) == Level::High);
            let seen = Seen {
                rise: ck && !self.ck,
                fall: !ck && self.ck,
                begins: ws != self.ws && ws == self.audio.format.begins(),
            };
            if (ck, ws) != (self.ck, self.ws) {
                (self.ck, self.ws) = (ck, ws);
                // Report a line that floats.
                let now = self.audio.cx.now();
                for net in nets {
                    self.audio.is_high(net, now);
                }
                return Ok(seen);
            }
            let changed = nets.map(|net| self.audio.cx.changed(net));
            first(changed.into_iter().chain([self.audio.cx.written()])).await;
        }
    }

    async fn rise(&mut self) -> Result<(), Disabled> {
        while !self.event().await?.rise {}
        Ok(())
    }

    async fn fall(&mut self) -> Result<(), Disabled> {
        while !self.event().await?.fall {}
        Ok(())
    }

    async fn run(&mut self) -> Result<(), Disabled> {
        let format = self.audio.format;
        loop {
            while !self.event().await?.begins {}
            if format.leads() {
                self.rise().await?;
                self.fall().await?;
            }
            // With the standards that are not ahead, WS begins each frame anew.
            while self.frame().await? && format.leads() {
                self.fall().await?;
            }
        }
    }

    /// A frame, from the fall of CK at its first bit to the rise at its last.
    /// Returns whether WS has begun another by then.
    async fn frame(&mut self) -> Result<bool, Disabled> {
        let format = self.audio.format;
        let mut word = 0;
        let mut started = 0;
        for bit in 0..format.bits() {
            if bit != 0 {
                self.fall().await?;
            }
            if self.audio.sends {
                if bit % 16 == 0 {
                    word = self.next_word(bit).await?;
                }
                self.audio.send(word, bit);
            }
            self.rise().await?;
            let now = self.audio.cx.now();
            if bit == 0 {
                started = now;
            }
            if bit + 1 == format.bits() {
                self.frequency_check(started, now);
            } else if self.ws != format.ws(bit) && self.follows_ws(bit) {
                let what = "an I2S target whose WS does not go with the length of a channel";
                return Err(self.audio.fault(what).await);
            }
            if !self.audio.sends {
                word = word << 1 | u16::from(self.audio.is_high(self.audio.pins.mosi_in, now));
            }
            self.audio.change(|i2s| {
                if bit % 16 == 0 {
                    i2s.busy = true;
                }
                if bit % 16 == 15 {
                    i2s.busy = !format.is_over(bit - 15);
                    if self.audio.sends {
                        return;
                    }
                    i2s.store(word, format, bit - 15);
                }
            });
        }
        Ok(self.ws == format.begins())
    }

    /// Whether the target needs WS to be right at `bit`. With PCM only the
    /// start of a pulse counts, as a controller may have it last longer.
    fn follows_ws(&self, bit: usize) -> bool {
        match self.audio.format.standard {
            Standard::Philips | Standard::Aligned => true,
            Standard::PcmShort => false,
            Standard::PcmLong => bit == 0,
        }
    }

    /// The half-word that goes out from `bit` on. Without one that is the end,
    /// until I2SE is cleared.
    async fn next_word(&self, bit: usize) -> Result<u16, Disabled> {
        let format = self.audio.format;
        if format.mask(bit) == 0 {
            return Ok(0);
        }
        if let Some(word) = self.audio.change(|i2s| i2s.take(format, bit)) {
            return Ok(word);
        }
        self.audio.cx.drive(self.audio.pins.mosi, Drive::Unknown);
        self.audio.change(|i2s| {
            i2s.udr = true;
            i2s.busy = false;
            i2s.ran_out = true;
        });
        loop {
            self.audio.check()?;
            self.audio.cx.written().await;
        }
    }

    /// Report a CK that was too fast from the first to the last bit of a frame.
    /// The GPIO passes each on up to a cycle late.
    fn frequency_check(&self, first: u64, last: u64) {
        let periods = self.audio.format.bits() as u64 - 1;
        let hz = self.audio.cx.nets(|_, clock| clock.hz());
        let fastest = self.audio.cx.regs(|regs| regs.fastest_target_ck(self.audio.sends));
        if (last - first + 1) * fastest < periods * hz {
            let time = self.audio.cx.nets(|_, clock| clock.time_of_edge(last));
            let net = self.audio.pins.sck_in;
            self.audio.cx.report(Finding::clock_frequency(net, time, TARGET_BY));
        }
    }
}
