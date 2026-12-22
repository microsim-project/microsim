//! The watchdog timer, DS40002061B sections 11.8 and 11.9.2. DS40002211A
//! sections 12.4 and 12.5.2 and Atmel-7766J sections 8.9 and 8.11.1 describe
//! the same one.
//!
//! It counts the cycles of an oscillator of its own, whatever the chip's
//! clock does and in every sleep mode. When it has counted as many as WDP3:0
//! select, it times out: that raises its interrupt, resets the chip, or does
//! the first and at the next time-out the second, by WDIE and WDE (table
//! 11-1). WDR starts the count again. After a time-out the count goes on from
//! zero.
//!
//! WDE is cleared and WDP3:0 are changed only by a timed sequence: a write
//! with both WDCE and WDE set, then within four cycles one with WDCE clear.
//! WDE is set, and WDIE changed, by any write. WDE stays set while WDRF in
//! MCUSR is, so the watchdog runs on after it has reset the chip, with the
//! shortest time-out. The count starts as the chip leaves reset.
//!
//! With the WDTON fuse programmed the watchdog always runs, and only resets
//! the chip: WDE is locked to 1 and WDIE to 0. The timed sequence still
//! changes WDP3:0.
//!
//! The ATmega16U2's watchdog, Atmel-7799E sections 10.4 and 10.5, does all
//! this at every second time-out ([`Kind::EarlyWarning`]). At the first it
//! gives an early warning: with WDEWIE set it raises WDEWIF, which requests
//! the same interrupt. The vector clears WDEWIF unless WDEWIFCM is set. A
//! divider between the oscillator and the count, WCLKD2:0 in WDTCKD, makes
//! the time-outs 3, 5 or 7 times as long. It is changed while WDCE is set,
//! and leaves WDCE set.
//!
//! The oscillator runs from power-on, at the frequency of the parameter fWDT,
//! typically 128 kHz (figure 11-7). It times the start-up delay after a reset
//! too.
//!
//! The datasheets leave some things open. In these the model does as
//! Microchip's simulator core for the ATmega168P:
//!
//! - The watchdog starts from zero when it is enabled, without a WDR.
//! - A change of WDP3:0 to a time-out shorter than what has been counted times
//!   out at once. Section 11.8.2 says only that it "can result in a time-out".
//! - The interrupt's vector clears WDIE only while WDE is set, as section
//!   11.9.2 has it for the interrupt and system reset mode alone.
//!
//! Changing the settings with WDCE still set, which that core allows and
//! section 11.8.2 does not, faults, as does a reserved time-out.
//!
//! No simulator core has the ATmega16U2's watchdog. Where its datasheet leaves
//! something open, the model does this:
//!
//! - In the interrupt and system reset mode, an interrupt that is not taken
//!   "before the next time-out" (section 10.5.2) resets the chip at the next
//!   second time-out, as section 10.4.2 has every reset, and not at the first.
//! - A new divider goes on from what has been counted.
//! - The vector taken for an early warning with both WDE and WDIE set faults.
//!   It is the vector that clears WDIE, but section 10.5.2 speaks of WDIF only.
//! - The dividers with WCLKD2 set fault. Table 10-2 has them divide by 9 to 15,
//!   but the time-outs of tables 10-7 to 10-10 are half as long as that makes
//!   them, and section 10.4.2, figure 10-8 and Microchip's ATDF know none above
//!   7.
// TODO: measure on hardware what the datasheets leave open, and how many of
// the chip's cycles after a time-out the interrupt is requested and the chip
// reset. The ATmega16U2's own open points need an ATmega16U2.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::{Clock, Time, first};

use crate::Shared;
use crate::layout::{Layout, ModelledRegister};

/// Watchdog Timer Control Register.
pub const WDTCSR: u16 = 0x60;
/// Watchdog Timer Clock Divider Register, on the ATmega16U2 only: Atmel-7799E
/// section 10.5.3.
pub const WDTCKD: u16 = 0x62;
/// Watchdog Interrupt Flag: cleared by writing a one, and by entering the
/// handler.
const WDIF: u8 = 1 << 7;
/// Watchdog Interrupt Enable.
const WDIE: u8 = 1 << 6;
/// Watchdog Timer Prescaler 3, which is not beside the other three.
const WDP3: u8 = 1 << 5;
/// Watchdog Change Enable.
const WDCE: u8 = 1 << 4;
/// Watchdog System Reset Enable.
const WDE: u8 = 1 << 3;
/// Watchdog Timer Prescaler 2:0.
const WDP2_0: u8 = 0b111;

/// Watchdog Early Warning Flag Clear Mode: only software clears WDEWIF. The
/// text of section 10.5.3 names the bit WDEWIFCL.
const WDEWIFCM: u8 = 1 << 5;
/// Watchdog Timer Clock Divider 2, which is not beside the other two.
const WCLKD2: u8 = 1 << 4;
/// Watchdog Early Warning Interrupt Flag: cleared by writing a one, and by
/// entering the handler unless WDEWIFCM is set.
const WDEWIF: u8 = 1 << 3;
/// Watchdog Early Warning Interrupt Enable.
const WDEWIE: u8 = 1 << 2;
/// Watchdog Timer Clock Divider 1:0.
const WCLKD1_0: u8 = 0b11;

/// The watchdog's control register. Its WDE is WDRF's after a reset.
const CONTROL: ModelledRegister =
    ModelledRegister { name: "WDTCSR", bytes: &[WDTCSR], reset: None };

/// What a chip's watchdog does at its time-outs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// It interrupts or resets at every time-out.
    Single,
    /// It warns at the first time-out and interrupts or resets at the
    /// second, and has a clock divider: the ATmega16U2's.
    EarlyWarning,
}

impl Kind {
    /// The registers the model implements.
    pub fn registers(self) -> &'static [ModelledRegister] {
        const DIVIDER: ModelledRegister =
            ModelledRegister { name: "WDTCKD", bytes: &[WDTCKD], reset: Some(0) };
        match self {
            Kind::Single => &[CONTROL],
            Kind::EarlyWarning => &[CONTROL, DIVIDER],
        }
    }

    /// The time-outs from one interrupt or reset to the next.
    fn time_outs(self) -> u64 {
        match self {
            Kind::Single => 1,
            Kind::EarlyWarning => 2,
        }
    }
}

/// What the core tells the watchdog with the WDR instruction: count from zero
/// again.
pub const RESTART: Signal = Signal { number: 0, data: [0; 2] };

/// Cycles for which WDCE stays set: "Once written to one, hardware will
/// clear WDCE after four clock cycles."
const WDCE_CYCLES: u64 = 4;

/// The cycles of the shortest time-out, with WDP3:0 = 0: table 11-2. Each
/// setting after it doubles them.
const SHORTEST: u64 = 2048;
/// The last setting of WDP3:0 that is not reserved, for 1024K cycles.
const LAST_WDP: u8 = 9;

/// What the watchdog has counted: `ticks` by the oscillator's edge `edge`, and
/// one more every WCLKD's number of edges from there.
#[derive(Clone, Copy, Debug)]
struct Count {
    ticks: u64,
    edge: u64,
}

/// The watchdog's registers and its count.
#[derive(Clone, Debug)]
pub struct Regs {
    layout: Layout,
    kind: Kind,
    vector: u32,
    /// The oscillator's clock, whose time zero is power-on.
    oscillator: Clock,
    /// Whether the WDTON fuse is programmed.
    always_on: bool,
    wdif: bool,
    /// The cycle WDIF was set at, which requests the interrupt from the
    /// next.
    raised_at: u64,
    wdie: bool,
    wde: bool,
    /// WDP3:0, as a number.
    wdp: u8,
    /// While WDCE is set: the first cycle in which it is clear again.
    wdce_until: Option<u64>,
    /// WCLKD1:0. WCLKD2 is never set.
    wclkd: u8,
    wdewifcm: bool,
    wdewie: bool,
    /// While WDEWIF is set: the cycle it was set at, which requests the
    /// interrupt from the next.
    warned_at: Option<u64>,
    /// Whether the first of two time-outs is over.
    halfway: bool,
    /// The vector was taken for an early warning in the interrupt and system
    /// reset mode.
    unsettled: bool,
    /// While the watchdog runs.
    count: Option<Count>,
}

pub type Wdt = Async<Regs>;

/// The watchdog of `kind` with its registers where a device has them, its
/// interrupt at `vector` and an oscillator of `hz`. It is stopped until the
/// program starts it, unless it is `always_on`, by the WDTON fuse.
pub fn placed(layout: Layout, kind: Kind, vector: u32, hz: u64, always_on: bool) -> Wdt {
    let regs = Regs {
        layout,
        kind,
        vector,
        oscillator: Clock::new(hz),
        always_on,
        wdif: false,
        raised_at: 0,
        wdie: false,
        wde: always_on,
        wdp: 0,
        wdce_until: None,
        wclkd: 0,
        wdewifcm: false,
        wdewie: false,
        warned_at: None,
        halfway: false,
        unsettled: false,
        count: None,
    };
    Async::new(regs, behaviour)
}

/// Start as the chip leaves reset if WDRF or WDTON has it so, then time out
/// whenever the count is over.
async fn behaviour(cx: Cx<Regs>) {
    cx.running().await;
    cx.access(|regs, bus| {
        regs.wde |= bus.shared::<Shared>().wdrf;
        regs.start_or_stop(bus);
    });
    loop {
        let wake = cx.access(|regs, bus| {
            if regs.unsettled {
                bus.fault(PeripheralFault::Unmodelled {
                    what: "the early warning's handler with WDE and WDIE set (WDTCKD WDEWIE)",
                });
            }
            regs.time_out(bus);
            regs.next_wake(bus)
        });
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

impl Regs {
    /// The oscillator's last edge at the cycle being processed. It has edge 0
    /// at power-on.
    fn edge(&self, cx: &BusCx) -> u64 {
        let since_power_on = cx.clock.time_of_edge(cx.cycle) - cx.powered_at();
        self.oscillator.edge_at_or_after(since_power_on + Time::from_ps(1)) - 1
    }

    /// The count's ticks to a time-out: table 11-2.
    fn ticks(&self) -> u64 {
        SHORTEST << self.wdp
    }

    /// The ticks to an interrupt or a reset.
    fn period(&self) -> u64 {
        self.ticks() * self.kind.time_outs()
    }

    /// The oscillator's cycles to a tick: Atmel-7799E table 10-2.
    fn divider(&self) -> u64 {
        2 * u64::from(self.wclkd) + 1
    }

    /// The ticks counted by the cycle being processed, while the watchdog
    /// runs.
    fn counted(&self, cx: &BusCx) -> Option<u64> {
        let Count { ticks, edge } = self.count?;
        Some(ticks + (self.edge(cx) - edge) / self.divider())
    }

    /// Time out if the count is over: table 11-1.
    fn time_out(&mut self, cx: &mut BusCx) {
        let (Some(count), Some(counted)) = (self.count, self.counted(cx)) else { return };
        let over = counted / self.period() * self.period();
        let halfway = counted - over >= self.ticks();
        if halfway && !self.halfway && self.wdewie {
            self.warned_at.get_or_insert(cx.cycle);
        }
        self.halfway = halfway;
        if over == 0 {
            return;
        }
        // The count goes on from the edge of its last tick.
        let ticks = counted - over;
        let edge = count.edge + (counted - count.ticks) * self.divider();
        self.count = Some(Count { ticks, edge });
        // "If the interrupt is not executed before the next time-out, a
        // System Reset will be applied": section 11.9.2.
        if self.wde && (!self.wdie || self.wdif) {
            cx.hold_in_reset(Reset::Watchdog);
        } else if !self.wdif {
            self.wdif = true;
            self.raised_at = cx.cycle;
        }
    }

    /// The cycle of the next time-out.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        let Count { ticks, edge } = self.count?;
        let next = if self.halfway { self.period() } else { self.ticks() };
        let over = self.oscillator.time_of_edge(edge + (next - ticks) * self.divider());
        Some(cx.clock.edge_at_or_after(cx.powered_at() + over))
    }

    /// Count from zero.
    fn restart(&mut self, cx: &BusCx) {
        self.count = Some(Count { ticks: 0, edge: self.edge(cx) });
        self.halfway = false;
    }

    /// Run while WDE or WDIE is set, from zero if it did not.
    fn start_or_stop(&mut self, cx: &BusCx) {
        if !self.wde && !self.wdie {
            self.count = None;
        } else if self.count.is_none() {
            self.restart(cx);
        }
    }

    /// Whether WDCE is set for a write at `cycle`.
    fn change_enabled(&self, cycle: u64) -> bool {
        self.wdce_until.is_some_and(|until| cycle <= until)
    }

    fn read_wdtcsr(&self, cycle: u64) -> u8 {
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        bit(self.wdif, WDIF)
            | bit(self.wdie, WDIE)
            | bit(self.wdp & 0b1000 != 0, WDP3)
            | bit(self.wdce_until.is_some_and(|until| cycle < until), WDCE)
            | bit(self.wde, WDE)
            | self.wdp & WDP2_0
    }

    fn write_wdtcsr(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let wdp = value & WDP2_0 | if value & WDP3 != 0 { 0b1000 } else { 0 };
        let open = self.change_enabled(cx.cycle);
        let changes = value & WDE == 0 && self.wde || wdp != self.wdp;
        if open && value & WDCE != 0 && changes {
            return Err(PeripheralFault::Unmodelled {
                what: "changing WDE or WDP3:0 with WDCE set (WDTCSR)",
            });
        }
        if value & (WDCE | WDE) == WDCE | WDE {
            self.wdce_until = Some(cx.cycle + WDCE_CYCLES);
        } else if open {
            if wdp > LAST_WDP {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reserved watchdog time-out (WDTCSR WDP3:0)",
                });
            }
            self.wdp = wdp;
            self.wde = self.always_on || cx.shared::<Shared>().wdrf;
            self.wdce_until = None;
        }
        self.wde |= value & WDE != 0;
        self.wdie = value & WDIE != 0 && !self.always_on;
        self.wdif &= value & WDIF == 0;
        self.start_or_stop(cx);
        Ok(())
    }

    fn read_wdtckd(&self) -> u8 {
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        bit(self.wdewifcm, WDEWIFCM)
            | bit(self.warned_at.is_some(), WDEWIF)
            | bit(self.wdewie, WDEWIE)
            | self.wclkd
    }

    /// The divider changes only while WDCE is set, and the other bits with
    /// any write.
    fn write_wdtckd(&mut self, value: u8, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.change_enabled(cx.cycle) {
            if value & WCLKD2 != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "a watchdog clock divider above 7 (WDTCKD WCLKD2)",
                });
            }
            let wclkd = value & WCLKD1_0;
            if let Some(ticks) = self.counted(cx).filter(|_| wclkd != self.wclkd) {
                self.count = Some(Count { ticks, edge: self.edge(cx) });
            }
            self.wclkd = wclkd;
        }
        self.wdewifcm = value & WDEWIFCM != 0;
        self.wdewie = value & WDEWIE != 0;
        if value & WDEWIF != 0 {
            self.warned_at = None;
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(match self.layout.model(addr as u16) {
            WDTCSR => self.read_wdtcsr(cx.cycle),
            WDTCKD => self.read_wdtckd(),
            _ => unreachable!("the watchdog has no register at {addr:#x}"),
        }
        .into())
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        match self.layout.model(addr as u16) {
            WDTCSR => self.write_wdtcsr(value as u8, cx),
            WDTCKD => self.write_wdtckd(value as u8, cx),
            _ => unreachable!("the watchdog has no register at {addr:#x}"),
        }
    }
}

impl Registers for Regs {
    /// A flag raised at one clock edge requests its interrupt from the next
    /// edge on, as the timers' do.
    fn interrupts(&self, cycle: u64) -> u64 {
        let time_out = self.wdif && self.wdie && self.raised_at < cycle;
        let warning = self.wdewie && self.warned_at.is_some_and(|warned| warned < cycle);
        u64::from(time_out || warning) << self.vector
    }

    /// "Executing the corresponding interrupt vector will clear WDIE and WDIF
    /// automatically by hardware (the Watchdog goes to System Reset Mode)":
    /// section 11.9.2. WDEWIF is cleared too, unless WDEWIFCM is set:
    /// Atmel-7799E section 10.5.3.
    fn acknowledge(&mut self, vector: u32, _: &mut BusCx) -> bool {
        if vector != self.vector {
            return false;
        }
        self.unsettled = !self.wdif && self.wde && self.wdie;
        if self.wdif && self.wdie {
            self.wdif = false;
            self.wdie &= !self.wde;
        }
        if !self.wdewifcm {
            self.warned_at = None;
        }
        true
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        debug_assert_eq!(signal, RESTART, "the core has no other signal for the watchdog");
        if self.count.is_some() {
            self.restart(cx);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
