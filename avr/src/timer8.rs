//! The 8-bit Timer/Counters, around the counting the timers share.
//!
//! These are Timer/Counter0 (DS40002061B chapter 15, DS40002211A chapter 16)
//! and Timer/Counter2 (DS40002061B chapter 18, DS40002211A chapter 20). The
//! counting is in `timer.rs`.
//!
//! Modelled: every waveform generation mode of table 15-8, with the compare
//! registers buffered in the PWM modes, the internal prescaler, the compare
//! outputs with their forced compares, the external clock on pin Tn, and the
//! interrupt flags. The timing is that of `timer.rs`.
//!
//! Timer/Counter2 is the same timer, with a prescaler of its own that has
//! other divisions (table 18-9), no Tn, and ASSR for its asynchronous
//! operation from TOSC1 (section 18.9). Not modelled, and a fault when
//! selected: that asynchronous operation.
//!
//! A compare output reaches its pin through a net of the chip's own, which
//! the timer drives with OCnx while COMnx connects it and leaves alone
//! otherwise. The port follows it as `gpio::Takeover::PortValue` says.

use std::iter;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{DriverId, InputId, NetId};

use crate::adc::Trigger;
use crate::layout::{Layout, ModelledRegister};
use crate::sleep;
use crate::timer::{CS, Mode, SYNCHRONOUS_CLOCKS, TIMER2_CLOCKS, Timer};
pub use crate::timer::{OCFA, OCFB, TOV};

// Data-space addresses, of Timer/Counter0 on the ATmega328P.
pub const TIFR0: u16 = 0x35;
pub const TCCR0A: u16 = 0x44;
pub const TCCR0B: u16 = 0x45;
pub const TCNT0: u16 = 0x46;
pub const OCR0A: u16 = 0x47;
pub const OCR0B: u16 = 0x48;
pub const TIMSK0: u16 = 0x6E;
/// ASSR, of Timer/Counter2 on the ATmega328P.
pub const ASSR: u16 = 0xB6;

// Bits of TCCRnA and TCCRnB, sections 15.9.1 and 15.9.2.
const COMB: u8 = 0b11 << 4;
const WGM2: u8 = 1 << 3;

/// The registers the model implements, and ASSR for a timer that has it.
pub const REGISTERS: [ModelledRegister; 8] = [
    ModelledRegister { name: "TIFR{n}", bytes: &[TIFR0], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}A", bytes: &[TCCR0A], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}B", bytes: &[TCCR0B], reset: Some(0) },
    ModelledRegister { name: "TCNT{n}", bytes: &[TCNT0], reset: Some(0) },
    ModelledRegister { name: "OCR{n}A", bytes: &[OCR0A], reset: Some(0) },
    ModelledRegister { name: "OCR{n}B", bytes: &[OCR0B], reset: Some(0) },
    ModelledRegister { name: "TIMSK{n}", bytes: &[TIMSK0], reset: Some(0) },
    ModelledRegister { name: "ASSR", bytes: &[ASSR], reset: Some(0) },
];

/// The registers of a timer, with ASSR where it has `asynchronous`
/// operation.
pub fn registers(asynchronous: bool) -> &'static [ModelledRegister] {
    &REGISTERS[..if asynchronous { 8 } else { 7 }]
}

/// The interrupt vector numbers of the timer on a device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vectors {
    pub compa: u32,
    pub compb: u32,
    pub ovf: u32,
}

impl Vectors {
    /// The vectors by their names in the description's tc8 kind.
    pub const NAMES: [&str; 3] = ["COMPA", "COMPB", "OVF"];

    /// The vectors of Timer/Counter0 on the ATmega328P, DS40002061B table
    /// 12-6, counted from 0.
    pub fn as_on_the_atmega328p() -> Self {
        Vectors { compa: 14, compb: 15, ovf: 16 }
    }

    /// Each flag's bit in TIFRn with its vector.
    fn by_flag(self) -> impl Iterator<Item = (u8, u32)> {
        let Vectors { compa, compb, ovf } = self;
        [(TOV, ovf), (OCFA, compa), (OCFB, compb)].into_iter()
    }
}

#[derive(Clone, Debug)]
pub struct Timer8 {
    /// The counter, its clock, flags and outputs.
    base: Timer,
    /// WGMn2 and CSn2:0, the bits of TCCRnB that read back.
    tccrb: u8,
    /// Whether it is Timer/Counter2.
    asynchronous: bool,
    layout: Layout,
    vectors: Vectors,
}

impl Timer8 {
    /// A timer placed where a device has it.
    ///
    /// Its registers and vectors are where `layout` and `vectors` put them.
    /// It is Timer/Counter2, with ASSR and its prescaler, where it has
    /// `asynchronous` operation. It reads its external clock from `tn`,
    /// where it has one, and drives its compare outputs through `outputs`.
    pub fn placed(
        layout: Layout,
        vectors: Vectors,
        asynchronous: bool,
        tn: Option<InputId>,
        outputs: [Option<DriverId>; 2],
    ) -> Self {
        let [a, b] = outputs;
        let clocks = if asynchronous { &TIMER2_CLOCKS } else { &SYNCHRONOUS_CLOCKS };
        let base = Timer::new(0xFF, clocks, 2, false, tn, [a, b, None]);
        let base = if asynchronous { base.with_own_prescaler() } else { base };
        Timer8 { base, tccrb: 0, asynchronous, layout, vectors }
    }

    /// Catch up with every count at or before `cycle`.
    ///
    /// What the datasheet does not cover is a fault, as for the 16-bit
    /// timers: a PWM counter that is past TOP, as after a write to TCNTn,
    /// and wraps from MAX, and a dual-slope counter with TOP at 0.
    pub fn catch_up(&mut self, cycle: u64, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.base.detect_tn(cycle, cx);
        self.base.count(cycle, cx.clock);
        self.base.drive_outputs(cx);
        self.base.drive_triggers(cx);
        self.base.undefined.take().map_or(Ok(()), Err)
    }

    /// Interrupt requests visible to the CPU at the instruction boundary at
    /// `cycle`, one bit per vector.
    pub fn interrupts(&self, cycle: u64) -> u64 {
        self.base.interrupts(cycle, self.vectors.by_flag())
    }

    /// The next cycle after `cycle` at which [`Timer8::interrupts`] or an
    /// output can change without a register access, or at which Tn has a
    /// change still to reach the counter. The timer must have caught up to
    /// `cycle`.
    fn next_wake(&self, cycle: u64, cx: &BusCx) -> Option<u64> {
        self.base.wakes(cycle, cx).into_iter().min()
    }

    /// The CPU has started the handler for `vector`, which clears its flag.
    pub fn acknowledge(&mut self, vector: u32) {
        if let Some((bit, _)) = self.vectors.by_flag().find(|&(_, v)| v == vector) {
            self.base.tifr &= !bit;
        }
    }

    /// Read the register at `addr` during `cx.cycle`.
    pub fn read(&mut self, addr: u16, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        self.catch_up(cx.cycle, cx)?;
        Ok(match self.layout.model(addr) {
            TIFR0 => self.base.tifr,
            TCCR0A => self.base.tccra,
            // FOCnA and FOCnB always read as 0 (section 15.9.2).
            TCCR0B => self.tccrb,
            TCNT0 => self.base.counter.tcnt as u8,
            // In a PWM mode the CPU reads OCRnx's buffer (section 15.5.2).
            OCR0A => self.base.ocr(0) as u8,
            OCR0B => self.base.ocr(1) as u8,
            TIMSK0 => self.base.timsk,
            // In synchronous operation the update busy flags are clear: no
            // write waits to cross to TOSC1's clock (section 18.11.8).
            ASSR => 0,
            _ => unreachable!("not an 8-bit timer register: {addr:#x}"),
        })
    }

    /// Write a register. The new value takes effect at the clock edge
    /// `cx.cycle`. A count at that same edge still sees the old value, and a
    /// write to TCNTn wins over it.
    pub fn write(&mut self, addr: u16, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle, cx)?;
        match self.layout.model(addr) {
            // Flags are cleared by writing 1 to them (section 15.9.7).
            TIFR0 => self.base.tifr &= !(value & self.base.flags),
            TIMSK0 => self.base.timsk = value & self.base.flags,
            // Bits 3 and 2 are reserved and read as 0.
            TCCR0A => {
                let tccra = value & !0b1100;
                let mode = Self::mode(tccra, self.tccrb)?;
                self.base.set_mode(mode, tccra);
            }
            TCCR0B => {
                // Bits 5 and 4 are reserved and read as 0. FOCnA and FOCnB,
                // in bits 7 and 6, are strobes that act in the new mode.
                let tccrb = value & (WGM2 | CS);
                let mode = Self::mode(self.base.tccra, tccrb)?;
                self.base.select_clock(tccrb & CS, cx)?;
                self.base.set_mode(mode, self.base.tccra);
                self.tccrb = tccrb;
                self.base.force(value.reverse_bits() & 0b11);
            }
            TCNT0 => self.base.write_tcnt(u16::from(value)),
            OCR0A => self.base.write_ocr(0, u16::from(value)),
            OCR0B => self.base.write_ocr(1, u16::from(value)),
            // EXCLK and AS2 select TOSC1 (section 18.11.8). The rest read
            // only.
            ASSR if value & 0x60 != 0 => {
                return Err(PeripheralFault::Unmodelled {
                    what: "Timer/Counter2's asynchronous operation from TOSC1 (EXCLK, AS2)",
                });
            }
            ASSR => {}
            _ => unreachable!("not an 8-bit timer register: {addr:#x}"),
        }
        self.base.drive_outputs(cx);
        self.base.drive_triggers(cx);
        Ok(())
    }

    /// SBI or CBI, which reach TIFRn only. There only setting a bit does
    /// anything.
    pub fn write_bit(
        &mut self,
        addr: u16,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(self.layout.model(addr), TIFR0, "SBI and CBI reach TIFRn only");
        self.write(addr, if value { 1 << bit } else { 0 }, cx)
    }

    /// The waveform generation mode WGMn2:0 selects, from TCCRnA and TCCRnB
    /// (table 15-8), with the COMnx bits TCCRnA has for it.
    ///
    /// Tables 15-6 and 15-7: COMnB = 1 is reserved in the PWM modes.
    fn mode(tccra: u8, tccrb: u8) -> Result<Mode, PeripheralFault> {
        let mode = Mode::of_8_bits(tccra & 0b11 | (tccrb & WGM2) >> 1)?;
        if mode.pwm() && tccra & COMB == 1 << 4 {
            return Err(PeripheralFault::Undefined {
                what: "the reserved COMnB = 1 of an 8-bit timer in a PWM mode",
            });
        }
        Ok(mode)
    }
}

/// An 8-bit timer placed where a device has it, as [`Timer8::placed`] says,
/// whose flags in `triggers` trigger the ADC through their drivers.
pub fn placed(
    layout: Layout,
    vectors: Vectors,
    asynchronous: bool,
    tn: Option<InputId>,
    outputs: [Option<DriverId>; 2],
    triggers: Vec<(u8, Trigger)>,
) -> Async<Timer8> {
    let mut timer = Timer8::placed(layout, vectors, asynchronous, tn, outputs);
    timer.base = timer.base.with_triggers(triggers);
    Async::new(timer, behaviour)
}

/// Catch up, and again whenever an interrupt request or an output pin can
/// change: at the cycle a flag that is enabled becomes visible, at a count
/// that changes a connected output, after a write or a handler entry, which
/// can move those cycles, and while the counter counts Tn's edges, when Tn
/// changes. A clock on Tn does so when it starts, ends or becomes another, and
/// its counts come at other cycles once the CPU's clock changes.
///
/// The work itself is in [`Timer8::catch_up`], which the registers also
/// run before each access, as an access comes before this runs.
async fn behaviour(cx: Cx<Timer8>) {
    loop {
        let (wake, tn, selects) = cx.access(|timer, bus| {
            let cycle = bus.cycle.max(timer.base.synced);
            if let Err(fault) = timer.catch_up(cycle, bus) {
                bus.fault(fault);
            }
            let selects: Vec<NetId> = timer.base.trigger_selects().collect();
            (timer.next_wake(cycle, bus), timer.base.tn_net(bus), selects)
        });
        let waits = iter::once(cx.written())
            .chain(selects.into_iter().map(|net| cx.changed(net)))
            .chain(wake.map(|cycle| cx.until(cycle)))
            .chain(tn.into_iter().flat_map(|net| [cx.wave_changed(net), cx.clock_changed()]));
        first(waits).await;
    }
}

impl MemoryMapped for Timer8 {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Timer8::read(self, addr as u16, cx).map(u32::from)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Timer8::write(self, addr as u16, value as u8, cx)
    }

    fn write_bit(
        &mut self,
        addr: u32,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        Timer8::write_bit(self, addr as u16, bit, value, cx)
    }
}

impl Registers for Timer8 {
    fn interrupts(&self, cycle: u64) -> u64 {
        Timer8::interrupts(self, cycle)
    }

    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> bool {
        if let Err(fault) = self.catch_up(cx.cycle.max(self.base.synced), cx) {
            cx.fault(fault);
        }
        let before = self.base.tifr;
        Timer8::acknowledge(self, vector);
        self.base.drive_triggers(cx);
        self.base.tifr != before
    }

    /// DS40002061B section 10.6: Timer/Counter2 keeps running in power-save
    /// mode, and "even if the synchronous clock is running in Power-save, this
    /// clock is only available for Timer/Counter2".
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        let runs = mode.and_then(sleep::Mode::of).is_some_and(sleep::Mode::runs_timer2);
        if runs && self.asynchronous && self.base.cs != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "Timer/Counter2 running in power-save or extended standby mode",
            });
        }
        self.base.sleep(mode)
    }

    /// The prescaler runs on, also where the timer's clock was stopped.
    fn reset(&mut self, initial: &Self, _: Reset, cx: &mut BusCx) {
        self.clone_from(initial);
        self.base.follow_prescaler(cx);
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle.max(self.base.synced), cx)?;
        self.base.signal(signal, cx)
    }
}

#[cfg(test)]
mod tests;
