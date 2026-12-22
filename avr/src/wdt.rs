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
// TODO: measure on hardware what the datasheets leave open, and how many of
// the chip's cycles after a time-out the interrupt is requested and the chip
// reset.

use crate::Shared;
use crate::layout::{Layout, ModelledRegister};
use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::{Clock, Time, first};

/// Watchdog Timer Control Register.
pub const WDTCSR: u16 = 0x60;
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

/// The register the model implements. Its WDE is WDRF's after a reset.
pub const REGISTERS: [ModelledRegister; 1] =
    [ModelledRegister { name: "WDTCSR", bytes: &[WDTCSR], reset: None }];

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

/// The watchdog's register and its count.
#[derive(Clone, Debug)]
pub struct Regs {
    layout: Layout,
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
    /// The oscillator's edge that the count is zero at, while the watchdog
    /// runs.
    from: Option<u64>,
}

pub type Wdt = Async<Regs>;

/// The watchdog with its register where a device has it, its interrupt at
/// `vector` and an oscillator of `hz`. It is stopped until the program starts
/// it, unless it is `always_on`, by the WDTON fuse.
pub fn placed(layout: Layout, vector: u32, hz: u64, always_on: bool) -> Wdt {
    let regs = Regs {
        layout,
        vector,
        oscillator: Clock::new(hz),
        always_on,
        wdif: false,
        raised_at: 0,
        wdie: false,
        wde: always_on,
        wdp: 0,
        wdce_until: None,
        from: None,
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
        let since_power_on = cx.clock.time_of_edge(cx.cycle) - cx.clock.time_of_edge(0);
        self.oscillator.edge_at_or_after(since_power_on + Time::from_ps(1)) - 1
    }

    /// The oscillator's cycles to a time-out: table 11-2.
    fn cycles(&self) -> u64 {
        SHORTEST << self.wdp
    }

    /// Time out if the count is over: table 11-1.
    fn time_out(&mut self, cx: &mut BusCx) {
        let Some(from) = self.from else { return };
        let count = self.edge(cx) - from;
        if count < self.cycles() {
            return;
        }
        self.from = Some(from + count / self.cycles() * self.cycles());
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
        let over = self.oscillator.time_of_edge(self.from? + self.cycles());
        Some(cx.clock.edge_at_or_after(cx.clock.time_of_edge(0) + over))
    }

    /// Run while WDE or WDIE is set, from zero if it did not.
    fn start_or_stop(&mut self, cx: &BusCx) {
        let runs = self.wde || self.wdie;
        self.from = runs.then(|| self.from.unwrap_or_else(|| self.edge(cx)));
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
        let open = self.wdce_until.is_some_and(|until| cx.cycle <= until);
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
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        debug_assert_eq!(self.layout.model(addr as u16), WDTCSR);
        Ok(self.read_wdtcsr(cx.cycle).into())
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        debug_assert_eq!(self.layout.model(addr as u16), WDTCSR);
        self.write_wdtcsr(value as u8, cx)
    }
}

impl Registers for Regs {
    /// A flag raised at one clock edge requests its interrupt from the next
    /// edge on, as the timers' do.
    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.wdif && self.wdie && self.raised_at < cycle) << self.vector
    }

    /// "Executing the corresponding interrupt vector will clear WDIE and WDIF
    /// automatically by hardware (the Watchdog goes to System Reset Mode)":
    /// section 11.9.2.
    fn acknowledge(&mut self, vector: u32, _: &mut BusCx) -> bool {
        if vector != self.vector {
            return false;
        }
        self.wdif = false;
        self.wdie &= !self.wde;
        true
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        debug_assert_eq!(signal, RESTART, "the core has no other signal for the watchdog");
        self.from = self.from.map(|_| self.edge(cx));
        Ok(())
    }
}

#[cfg(test)]
mod tests;
