//! A debug probe on SWIO, the single wire of the debug interface of WCH's
//! QingKe V2 cores, such as the CH32V003's.
//!
//! It is as a WCH-LinkE is to the chip: QingKeV2 Debug Manual V1.0. It reads
//! and writes the registers of the chip's debug module with [`Probe::read`] and
//! [`Probe::write`], and [`Terminal`] takes the text that firmware built with
//! ch32fun prints through them.
//!
//! The probe pulls the wire up, and lets go of it between packets.

use microsim_core::Finding;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time};

/// The electrical characteristics of the model's driver.
// TODO: the values of a WCH-LinkE.
const ELECTRICAL: Electrical = Electrical::PLACEHOLDER;

// The times of a bit, for the normal speed of an interface at 8 MHz, in the
// middle of the ranges of the manual's section 2.2. There a 1 is low for 125 to
// 500 ns, a 0 for 750 ns to 8 us, and both are high for 125 ns to 2 us after
// that. A high level of 2.25 us is a stop bit.
const LOW_1: Time = Time::from_ns(250);
const LOW_0: Time = Time::from_ns(1_250);
const HIGH: Time = Time::from_ns(500);
const STOP: Time = Time::from_us(4);
/// From the start of a bit of a read to when the probe looks at the wire, which
/// it lets go of after [`LOW_1`].
const SAMPLE: Time = Time::from_ns(625);
/// How long the chip may hold the wire low: the longest 0.
const HELD: Time = Time::from_us(8);

/// How long the terminal waits before it looks for text again.
const POLL: Time = Time::from_ms(1);

// The registers that the terminal uses, by the manual's tables 2-1 and 3-1.
const DATA0: u8 = 0x04;
const DATA1: u8 = 0x05;
const DMCONTROL: u8 = 0x10;
const CPBR: u8 = 0x7C;
const CFGR: u8 = 0x7D;
const SHDWCFGR: u8 = 0x7E;
/// The key of CFGR and SHDWCFGR, and the bit that turns on the chip's output.
const OUTPUT_ON: u32 = 0x5AA5_0400;
/// The bit of CPBR that says that the output is on.
const OUTPUT_IS_ON: u32 = 1 << 10;

/// A debug probe. Its methods are for use inside tasks.
#[derive(Clone)]
pub struct Probe {
    cx: TaskCx,
    swio: NetId,
    driver: DriverId,
}

impl Probe {
    /// Attach a probe to the net of the chip's SWIO pin.
    pub fn new(sim: &mut Builder, swio: NetId) -> Probe {
        let driver = sim.driver_add(swio, ELECTRICAL);
        sim.drive(driver, Drive::PullUp);
        Probe { cx: sim.cx(), swio, driver }
    }

    /// Set up the chip's interface and activate its debug module. Returns
    /// whether the chip answers.
    ///
    /// The chip sends nothing before this, so what is read has every bit set.
    pub async fn attach(&self) -> bool {
        self.write(SHDWCFGR, OUTPUT_ON).await;
        self.write(CFGR, OUTPUT_ON).await;
        let answers = |cpbr| cpbr != u32::MAX && cpbr & OUTPUT_IS_ON != 0;
        if !self.read(CPBR).await.is_some_and(answers) {
            return false;
        }
        self.write(DMCONTROL, 1).await;
        true
    }

    /// Write `value` to the register of the debug module, or of the interface,
    /// at `address`.
    pub async fn write(&self, address: u8, value: u32) {
        self.header_send(address, true).await;
        for bit in (0..32).rev() {
            self.bit_send(value >> bit & 1 != 0).await;
        }
        self.stop_send().await;
    }

    /// Read the register at `address`.
    ///
    /// A chip that does not answer, such as in Standby mode, leaves the wire
    /// high, which reads as all ones. Returns `None` if something else holds it
    /// low.
    pub async fn read(&self, address: u8) -> Option<u32> {
        self.header_send(address, false).await;
        let mut value = Some(0);
        for _ in 0..32 {
            let Some(bit) = self.bit_receive().await else {
                value = None;
                break;
            };
            value = value.map(|value| value << 1 | u32::from(bit));
        }
        self.stop_send().await;
        value
    }

    /// Send the start bit of a new packet, the address and whether it `writes`.
    async fn header_send(&self, address: u8, writes: bool) {
        assert!(address < 0x80, "an address on SWIO has 7 bits");
        self.bit_send(true).await;
        for bit in (0..7).rev() {
            self.bit_send(address >> bit & 1 != 0).await;
        }
        self.bit_send(writes).await;
    }

    async fn bit_send(&self, bit: bool) {
        self.cx.drive(self.driver, Drive::Low);
        self.cx.delay(if bit { LOW_1 } else { LOW_0 }).await;
        self.cx.drive(self.driver, Drive::High);
        self.cx.delay(HIGH).await;
    }

    /// Start a bit and see whether the chip holds the wire low. Returns `None`
    /// if that does not end.
    async fn bit_receive(&self) -> Option<bool> {
        let start = self.cx.now();
        self.cx.drive(self.driver, Drive::Low);
        self.cx.delay(LOW_1).await;
        self.cx.drive(self.driver, Drive::PullUp);
        self.cx.until(start + SAMPLE).await;
        let level = self.cx.level(self.swio);
        let finding = Finding::unclear_input(level, self.swio, self.cx.now(), "a debug probe");
        finding.into_iter().for_each(|finding| self.cx.report(finding));
        if level == Level::Low {
            self.cx.within(HELD, self.cx.changed(self.swio)).await?;
        }
        self.cx.delay(HIGH).await;
        Some(level != Level::Low)
    }

    /// Let go of the wire for a stop bit.
    async fn stop_send(&self) {
        self.cx.drive(self.driver, Drive::PullUp);
        self.cx.delay(STOP).await;
    }
}

/// A terminal for the text that firmware prints through the debug module, as
/// ch32fun's printf() does by default and its minichlink shows it.
///
/// The firmware has text in data0 while bit 7 is set. Bits 3:0 then are its
/// length, up to seven bytes, and 4. The text is in the other bytes of data0
/// and in data1, the low byte first. The terminal clears data0 once it has it.
///
/// It looks for text every millisecond. While the chip does not answer, as in
/// Standby mode, it tries to attach again as often.
pub struct Terminal {
    probe: Probe,
    attached: bool,
}

impl Terminal {
    /// Attach a probe with a terminal to the net of the chip's SWIO pin.
    pub fn new(sim: &mut Builder, swio: NetId) -> Terminal {
        Terminal { probe: Probe::new(sim, swio), attached: false }
    }

    /// The next bytes that the firmware prints, up to seven.
    ///
    /// Firmware built with ch32fun waits for its text to be taken, so call this
    /// again soon.
    pub async fn receive(&mut self) -> Vec<u8> {
        loop {
            if self.attached || self.probe.attach().await {
                let text = self.text_take().await;
                self.attached = text.is_some();
                if let Some(text) = text.filter(|text| !text.is_empty()) {
                    return text;
                }
            }
            self.probe.cx.delay(POLL).await;
        }
    }

    /// The text that the firmware has for the terminal, or `None` if the chip
    /// does not answer.
    async fn text_take(&self) -> Option<Vec<u8>> {
        // The firmware never has all bits set: bits 3:0 are 11 at most.
        let data0 = self.probe.read(DATA0).await.filter(|&data0| data0 != u32::MAX)?;
        if data0 & 0x80 == 0 {
            return Some(Vec::new());
        }
        let length = match data0 & 0xF {
            length @ 5..=11 => length as usize - 4,
            // The firmware only asks whether a debugger is there.
            _ => 0,
        };
        let mut text = data0.to_le_bytes()[1..].to_vec();
        if length > 3 {
            text.extend(self.probe.read(DATA1).await?.to_le_bytes());
        }
        text.truncate(length);
        // A chip that goes into Standby mode meanwhile leaves the rest of the
        // bits set, and still has the text when it wakes.
        if self.probe.read(DATA0).await != Some(data0) {
            return None;
        }
        self.probe.write(DATA0, 0).await;
        Some(text)
    }
}

#[cfg(test)]
mod tests;
