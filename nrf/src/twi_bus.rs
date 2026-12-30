//! The two-wire bus as its only master drives it, for the TWI and the TWIM.
//!
//! 4413_417 v1.11 sections 6.29.9 and 6.31.8.
//!
//! # Timing
//!
//! A bit takes a whole number of periods of the 16 MHz clock, which gives the
//! "actual rate" that section 6.29.8.21 has. SCL is low for the first half of
//! it, and for the odd period, as erratum 219 (4413_679 v1.4 section 3.41) has
//! 390 kHz give a low period above 1.3 µs. SDA changes 500 ns after SCL falls,
//! and is read in the middle of SCL's high half.
//!
//! The high half starts once SCL is high, so that a slave can stretch the
//! clock. On the chip the pulse after that "may be shorter than specified".

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;
use microsim_core::sim::net::{InputId, Level, NetId};

use crate::Shared;
use crate::interface::{Block, Refused};
use crate::pads::{input_read, pin_output};
use crate::ppi::PERIOD;
use crate::serial::{Mode, Serial};

/// The signals, in the order of their PSEL registers.
pub(crate) const SCL: usize = 0;
pub(crate) const SDA: usize = 1;

/// tTWI,HD_DAT, 500 ns, in cycles.
pub(crate) const HOLD: u64 = 32;
/// tTWI,SU_DAT, 300 ns, rounded up to a period of the 16 MHz clock.
pub(crate) const SETUP: u64 = 20;

/// FREQUENCY: 100, 250 and 400 kbps. The TWI and the TWIM have different values
/// for the last. The TWIM has 390 kbps too, by the workaround for erratum 219.
const RATES_TWI: [u32; 3] = [0x0198_0000, 0x0400_0000, 0x0668_0000];
const RATES_TWIM: [u32; 4] = [0x0198_0000, 0x0400_0000, 0x0640_0000, 0x0620_0000];

/// tTWI,BUF, the "bus free time between STOP and START conditions", in cycles,
/// for bits of at least as many cycles as the first number.
const FREE: [(u64, u64); 3] = [(640, 372), (256, 173), (0, 135)];

/// A pin of the bus.
#[derive(Clone, Copy)]
struct Wire {
    pin: usize,
    line: (NetId, InputId),
}

type SerialCx = Cx<Block<Serial>>;

/// The bus, which the master holds from a START on until a STOP. SCL is low
/// between bits.
pub(crate) struct TwiBus {
    scl: Wire,
    sda: Wire,
    /// The cycles for which SCL is low and high.
    low: u64,
    high: u64,
    /// tTWI,HD_STA, the hold time of a START condition.
    start_hold: u64,
    /// The cycles for which the bus has to be free.
    pub free: u64,
    /// The cycle at which SCL fell last.
    fell: u64,
}

impl Serial {
    /// Refuse pins that cannot be on a two-wire bus.
    ///
    /// Table 52: "To secure correct signal levels on the pins", their drive
    /// strength is S0D1, which releases the bus for a high level.
    pub fn twi_check(&self, bus: &BusCx) -> Result<(), Refused> {
        for signal in [SCL, SDA] {
            let pin = self.pin(signal).and_then(|pin| bus.shared::<Shared>().pads.pin(pin));
            let Some(pin) = pin.filter(|pin| pin.input().is_some()) else {
                return Err(Refused::Undefined("a two-wire interface without SCL or SDA"));
            };
            if !pin.is_open_drain() {
                return Err(Refused::Undefined("a two-wire interface that drives a high level"));
            }
            if !pin.is_connected() {
                return Err(Refused::Undefined("a two-wire interface without input buffers"));
            }
        }
        Ok(())
    }

    /// The bus as FREQUENCY has it.
    pub fn twi_bus(&self, bus: &BusCx) -> Result<TwiBus, Refused> {
        self.twi_check(bus)?;
        let is_twim = self.mode == Mode::Twim;
        let rates = if is_twim { &RATES_TWIM[..] } else { &RATES_TWI[..] };
        if !rates.contains(&self.frequency) {
            return Err(Refused::Undefined("a FREQUENCY that the document has no rate for"));
        }
        if self.address > 0x7F {
            return Err(Refused::Undefined("an ADDRESS of more than seven bits"));
        }
        let wire = |signal| {
            let pin = self.pin(signal).expect("it was checked");
            Wire { pin, line: self.input(signal, bus).expect("it was checked") }
        };
        // The document has 410.256 kbps as the actual rate for 0x0668_0000,
        // which is 16 MHz divided by this.
        let periods = (1 << 32) / u64::from(self.frequency);
        let bit = periods * PERIOD;
        let high = periods / 2 * PERIOD;
        // The TWIM's is 62.5 ns shorter than a bit. The TWI's is 2500 ns for a
        // bit that is actually shorter.
        let start_hold = if is_twim { bit - PERIOD } else { bit.max(160) };
        let free = FREE.iter().find(|(from, _)| bit >= *from).expect("the last is for all").1;
        let (scl, sda) = (wire(SCL), wire(SDA));
        Ok(TwiBus { scl, sda, low: bit - high, high, start_hold, free, fell: 0 })
    }
}

impl TwiBus {
    fn drive(cx: &SerialCx, wire: Wire, high: bool) {
        cx.access(|_, bus| pin_output(bus, wire.pin, high));
    }

    /// Generate a START condition while SCL is high.
    pub async fn start(&mut self, cx: &SerialCx) {
        TwiBus::drive(cx, self.sda, false);
        cx.clocks(self.start_hold).await;
        TwiBus::drive(cx, self.scl, false);
        self.fell = cx.now();
    }

    /// Generate a repeated START condition.
    pub async fn restart(&mut self, cx: &SerialCx) {
        self.rise(cx, true).await;
        cx.clocks(self.high).await;
        self.start(cx).await;
    }

    /// Generate a STOP condition.
    pub async fn stop(&mut self, cx: &SerialCx) {
        self.rise(cx, false).await;
        // tTWI,SU_STO is half a bit.
        cx.clocks(self.low).await;
        TwiBus::drive(cx, self.sda, true);
    }

    /// Put SDA at `data`, and wait until SCL is high.
    async fn rise(&mut self, cx: &SerialCx, data: bool) {
        cx.until(self.fell + HOLD).await;
        TwiBus::drive(cx, self.sda, data);
        // It has been low for longer if the interface stretched the clock.
        cx.until((self.fell + self.low).max(cx.now() + SETUP)).await;
        TwiBus::drive(cx, self.scl, true);
        let mut waited = false;
        while cx.access(|_, bus| bus.nets.reading_at(self.scl.line.1, bus.time())) != Level::High {
            let changed = cx.changed(self.scl.line.0);
            if waited {
                // A bus without pull-ups reads as neither level.
                cx.access(|_, bus| input_read(bus, self.scl.line, "a two-wire interface's SCL"));
                changed.await;
            } else {
                first([changed, cx.clocks(self.high)]).await;
            }
            waited = true;
        }
    }

    /// Clock a bit with SDA at `data`, or released. Returns what SDA reads.
    pub async fn bit(&mut self, cx: &SerialCx, data: bool) -> bool {
        self.rise(cx, data).await;
        let middle = self.high / 2;
        cx.clocks(middle).await;
        let level =
            cx.access(|_, bus| input_read(bus, self.sda.line, "a two-wire interface's SDA"));
        cx.clocks(self.high - middle).await;
        TwiBus::drive(cx, self.scl, false);
        self.fell = cx.now();
        level != Level::Low
    }

    /// Send `byte`. Returns whether the slave acknowledges it.
    pub async fn byte_send(&mut self, cx: &SerialCx, byte: u8) -> bool {
        for bit in (0..8).rev() {
            self.bit(cx, byte >> bit & 1 != 0).await;
        }
        !self.bit(cx, true).await
    }

    /// Receive a byte, without its acknowledge bit.
    pub async fn byte_receive(&mut self, cx: &SerialCx) -> u8 {
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.bit(cx, true).await);
        }
        byte
    }
}
