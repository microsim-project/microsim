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
//! The datasheets leave some things open. An ATmega2560 on an Elegoo Mega 2560
//! board (`tests/firmware/watchdog.c`, `tests/atmega2560_watchdog.rs`) settles
//! these, and the model does as it does:
//!
//! - The watchdog starts from zero when it is enabled, without a WDR, as in
//!   Microchip's simulator core for the ATmega168P. It counts from the
//!   oscillator's next edge, a cycle of it later than after WDR, which counts
//!   from its last. After a WDR while it was stopped it counts from the last
//!   too (`tests/firmware/sleep.c`).
//! - A time-out that resets the chip does so three cycles of the oscillator
//!   later.
//! - Any write while WDCE is set changes WDE and WDP3:0, also one with WDCE
//!   set, and one with WDCE and WDE set starts the timed sequence again. One
//!   that does not start it ends it.
//!
//! In these the model does as that simulator core does:
//!
//! - A change of WDP3:0 to a time-out shorter than what has been counted times
//!   out at once. Section 11.8.2 says only that it "can result in a time-out".
//!   The board times out next where the model does, but the firmware cannot
//!   tell whether it did at once too.
//! - The interrupt's vector clears WDIE only while WDE is set, as section
//!   11.9.2 has it for the interrupt and system reset mode alone.
//!
//! A reserved time-out faults.
//!
//! The ATtiny841's watchdog, doc8495H sections 8.4 and 8.5.2, runs from the
//! chip's 32 kHz ultra low power oscillator, and has CCP in place of WDCE
//! ([`Kind::Protected`], `ccp.rs`). The ATtiny10's, DS40002060A sections 9.3
//! and 9.4.1, has CCP too, but the 128 kHz oscillator, and with WDTON
//! unprogrammed its time-out changes "without limitations"
//! ([`Kind::ProtectedDisable`]).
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
// TODO: measure on hardware whether a change of WDP3:0 to a shorter time-out
// times out at once. The ATmega16U2's own open points need an ATmega16U2.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::net::Drive;
use microsim_core::sim::{Clock, Time, first};

use crate::adc::Trigger;
use crate::layout::{Layout, ModelledRegister};
use crate::{Shared, ccp, ulp_erratum};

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
    /// The same with a 32 kHz oscillator, whose shortest time-out is of 512
    /// cycles, and with CCP in place of WDCE: the ATtiny841's.
    Protected,
    /// As [`Kind::Single`], with CCP in place of WDCE, which only a write that
    /// clears WDE needs while WDTON is unprogrammed: the ATtiny10's.
    ProtectedDisable,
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
            Kind::Single | Kind::Protected | Kind::ProtectedDisable => &[CONTROL],
            Kind::EarlyWarning => &[CONTROL, DIVIDER],
        }
    }

    /// The oscillator's edges by which a write that enables the watchdog
    /// starts its count later than WDR, and those from a time-out to the reset
    /// it causes. An ATmega2560 on an Elegoo Mega 2560 board has them
    /// (`tests/firmware/watchdog.c`), and a write after a WDR that came while
    /// the watchdog was stopped starts it without the delay
    /// (`tests/firmware/sleep.c`). The model gives them to the ATtiny841's too,
    /// which has not been measured. Nor have the ATmega16U2's.
    fn delays(self) -> (u64, u64) {
        match self {
            Kind::Single | Kind::Protected | Kind::ProtectedDisable => (1, 3),
            Kind::EarlyWarning => (0, 0),
        }
    }

    /// The time-outs from one interrupt or reset to the next.
    fn time_outs(self) -> u64 {
        match self {
            Kind::Single | Kind::Protected | Kind::ProtectedDisable => 1,
            Kind::EarlyWarning => 2,
        }
    }

    /// The cycles of the shortest time-out, with WDP3:0 = 0: table 11-2, and
    /// doc8495H table 8-5. Each setting after it doubles them.
    fn shortest(self) -> u64 {
        match self {
            Kind::Single | Kind::ProtectedDisable | Kind::EarlyWarning => 2048,
            Kind::Protected => 512,
        }
    }

    /// Whether CCP protects its register, in place of WDCE.
    fn has_ccp(self) -> bool {
        matches!(self, Kind::Protected | Kind::ProtectedDisable)
    }
}

/// What the core tells the watchdog with the WDR instruction: count from zero
/// again.
pub const RESTART: Signal = Signal { number: 0, data: [0; 2] };

/// Cycles for which WDCE stays set: "Once written to one, hardware will
/// clear WDCE after four clock cycles."
const WDCE_CYCLES: u64 = 4;

/// The last setting of WDP3:0 that is not reserved.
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
    /// The cycle at which a time-out resets the chip.
    reset_at: Option<u64>,
    /// A WDR came while the watchdog was stopped.
    restarted_stopped: bool,
    /// What WDIF is wired to as a trigger of the ADC, where it is one, and
    /// whether it drives it high.
    trigger: Option<Trigger>,
    triggering: bool,
}

pub type Wdt = Async<Regs>;

/// The watchdog of `kind` with its registers where a device has them, its
/// interrupt at `vector` and an oscillator of `hz`. It is stopped until the
/// program starts it, unless it is `always_on`, by the WDTON fuse. WDIF
/// triggers the ADC through `trigger`, where it does (doc8197C table 15-6).
pub fn placed(
    layout: Layout,
    kind: Kind,
    vector: u32,
    hz: u64,
    always_on: bool,
    trigger: Option<Trigger>,
) -> Wdt {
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
        reset_at: None,
        restarted_stopped: false,
        trigger,
        triggering: false,
    };
    Async::new(regs, behaviour)
}

/// Start as the chip leaves reset if WDRF or WDTON has it so, then time out
/// whenever the count is over.
async fn behaviour(cx: Cx<Regs>) {
    cx.running().await;
    cx.access(|regs, bus| {
        regs.wde |= bus.shared::<Shared>().wdrf;
        regs.start_or_stop(0, bus);
    });
    loop {
        let wake = cx.access(|regs, bus| {
            if regs.unsettled {
                bus.fault(PeripheralFault::Unmodelled {
                    what: "the early warning's handler with WDE and WDIE set (WDTCKD WDEWIE)",
                });
            }
            regs.time_out(bus);
            regs.trigger_drive(bus);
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
        self.kind.shortest() << self.wdp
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
        Some(ticks + self.edge(cx).saturating_sub(edge) / self.divider())
    }

    /// Time out if the count is over: table 11-1.
    fn time_out(&mut self, cx: &mut BusCx) {
        if self.reset_at.is_some_and(|at| at <= cx.cycle) {
            self.reset_at = None;
            cx.hold_in_reset(Reset::Watchdog);
            return;
        }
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
            let at = self.oscillator.time_of_edge(edge + self.kind.delays().1);
            self.reset_at.get_or_insert(cx.clock.edge_at_or_after(cx.powered_at() + at));
        } else if !self.wdif {
            self.wdif = true;
            self.raised_at = cx.cycle;
        }
    }

    /// Drive the ADC's trigger as WDIF is.
    fn trigger_drive(&mut self, cx: &mut BusCx) {
        if let Some(trigger) = self.trigger.filter(|_| self.wdif != self.triggering) {
            cx.drive(trigger.driver, if self.wdif { Drive::High } else { Drive::Low });
            self.triggering = self.wdif;
        }
    }

    /// The cycle of the next time-out, or of the reset that one causes.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        if self.reset_at.is_some() {
            return self.reset_at;
        }
        let Count { ticks, edge } = self.count?;
        let next = if self.halfway { self.period() } else { self.ticks() };
        let over = self.oscillator.time_of_edge(edge + (next - ticks) * self.divider());
        Some(cx.clock.edge_at_or_after(cx.powered_at() + over))
    }

    /// Count from zero, from the oscillator's edge `late` edges after its last.
    fn restart(&mut self, late: u64, cx: &BusCx) {
        self.count = Some(Count { ticks: 0, edge: self.edge(cx) + late });
        self.halfway = false;
    }

    /// Run while WDE or WDIE is set, from zero if it did not, from the
    /// oscillator's edge `late` edges after its last.
    fn start_or_stop(&mut self, late: u64, cx: &mut BusCx) {
        if !self.wde && !self.wdie {
            self.count = None;
        } else if self.count.is_none() {
            self.restart(late, cx);
            self.restarted_stopped = false;
        }
        ulp_erratum::watchdog_note(self.count.is_some(), cx);
    }

    /// Whether WDCE is set for a write at `cycle`.
    fn change_enabled(&self, cycle: u64) -> bool {
        self.wdce_until.is_some_and(|until| cycle <= until)
    }

    fn wdtcsr_read(&self, cycle: u64) -> u8 {
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        bit(self.wdif, WDIF)
            | bit(self.wdie, WDIE)
            | bit(self.wdp & 0b1000 != 0, WDP3)
            | bit(self.wdce_until.is_some_and(|until| cycle < until), WDCE)
            | bit(self.wde, WDE)
            | self.wdp & WDP2_0
    }

    fn wdtcsr_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let wdp = value & WDP2_0 | if value & WDP3 != 0 { 0b1000 } else { 0 };
        let is_open =
            if self.kind.has_ccp() { ccp::is_open(cx) } else { self.change_enabled(cx.cycle) };
        if self.kind == Kind::Protected && !is_open && wdp != self.wdp && !self.always_on {
            // Doc8495H contradicts itself on a chip with WDTON unprogrammed.
            // Table 8-3 has "No limitations" on how to change the time-out, and
            // section 8.5.2 the write of CCP first "to avoid unintentional
            // changes of these bits".
            return Err(PeripheralFault::Undefined {
                what: "a change of the watchdog's time-out without CCP (WDTCSR WDP3:0)",
            });
        }
        // DS40002060A table 9-1: at safety level 1, "No limitations" on how to
        // change the time-out.
        if is_open || self.kind == Kind::ProtectedDisable && !self.always_on {
            if wdp > LAST_WDP {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reserved watchdog time-out (WDTCSR WDP3:0)",
                });
            }
            self.wdp = wdp;
        }
        if is_open {
            self.wde = self.always_on || cx.shared::<Shared>().wdrf;
            self.wdce_until = None;
        }
        if !self.kind.has_ccp() && value & (WDCE | WDE) == WDCE | WDE {
            self.wdce_until = Some(cx.cycle + WDCE_CYCLES);
        }
        self.wde |= value & WDE != 0;
        self.wdie = value & WDIE != 0 && !self.always_on;
        self.wdif &= value & WDIF == 0;
        let late = if self.restarted_stopped { 0 } else { self.kind.delays().0 };
        self.start_or_stop(late, cx);
        self.trigger_drive(cx);
        Ok(())
    }

    fn wdtckd_read(&self) -> u8 {
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        bit(self.wdewifcm, WDEWIFCM)
            | bit(self.warned_at.is_some(), WDEWIF)
            | bit(self.wdewie, WDEWIE)
            | self.wclkd
    }

    /// The divider changes only while WDCE is set, and the other bits with
    /// any write.
    fn wdtckd_write(&mut self, value: u8, cx: &BusCx) -> Result<(), PeripheralFault> {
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
            WDTCSR => self.wdtcsr_read(cx.cycle),
            WDTCKD => self.wdtckd_read(),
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
            WDTCSR => self.wdtcsr_write(value as u8, cx),
            WDTCKD => self.wdtckd_write(value as u8, cx),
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
    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> bool {
        if vector != self.vector {
            return false;
        }
        self.unsettled = !self.wdif && self.wde && self.wdie;
        if self.wdif && self.wdie {
            self.wdif = false;
            self.wdie &= !self.wde;
            self.trigger_drive(cx);
        }
        if !self.wdewifcm {
            self.warned_at = None;
        }
        true
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        debug_assert_eq!(signal, RESTART, "the core has no other signal for the watchdog");
        if self.count.is_some() {
            self.restart(0, cx);
        } else {
            self.restarted_stopped = true;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
