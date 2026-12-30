//! The independent watchdog, IWDG, of the STM32U5: RM0456 rev 7 chapter 61.
//! That of the STM32C0 with a prescaler up to 1024, an early interrupt, and
//! delays between its registers and its counter.
//!
//! The registers are in the clock domain of the APB, and the counter in that of
//! the LSI. The model follows the counter from step to step of its prescaler.
//! Table 623 has the delays, of which the model takes these:
//!
//! - An update of IWDG_PR, IWDG_RLR, IWDG_WINR or IWDG_EWCR completes at the
//!   sixth LSI edge after the write, which is between 5 and 6 periods of the
//!   LSI. The table has "5 Tk" to "6 Tk". IWDG_SR shows the update until then,
//!   and the registers read as before it.
//! - A refresh, the key 0xAAAA, loads the counter at the first step from the
//!   third LSI edge on: between "2 Tk" and "2 Tk + Tp" after the write. Another
//!   one before then "is ignored" (section 61.4.4).
//! - A new window, and a write of IWDG_EWCR, refresh the counter too, at the
//!   first step from the end of their update on: within "Tp".
//! - A new division starts "when the current division sequence is completed"
//!   (section 61.4.4), at the first step from the end of its update on.
//!
//! The manual starts the watchdog before it writes the values (section 61.4.3).
//! Embassy writes them first. Their updates then wait for the watchdog, as an
//! STM32F411RET6 has them do.
// TODO: measure on hardware that the U5 does so too, also while the LSI runs for
// something else.
//!
//! The watchdog resets the chip one step after the counter is at 0, so that a
//! reload value RL gives RL + 1 steps, as DS14216 rev 5 table 126 has it. A
//! refresh above the window resets the chip where it would have loaded the
//! counter: "one period of presc_ck after the unexpected refresh command"
//! (section 61.4.4).
//!
//! With EWIE set, the step to EWIT - 1 sets EWIF, which requests the interrupt
//! until EWIC clears it (section 61.6). It is an edge on EXTI's line 25 too,
//! which is what wakes the chip from Stop mode: without that line, the request
//! waits there, as it comes "When the APB clock is available".
// TODO: measure on hardware: whether EWIF is set without EWIE, and whether it is
// set again after EWIC while the counter is still below EWIT. The model does
// neither.
//!
//! Not modelled, and a fault:
//!
//! - a refresh while the counter is at WIN + 1, which section 61.4.4 allows and
//!   section 61.7.5 does not
//! - a refresh while the counter is at 1 or 0. It has to come "before the
//!   IWDCNT down-counter reaches 1" (section 61.4.3), and the manual does not
//!   say what a later one does
//! - an EWIT of 1, or of 0 with EWIE, as it "must be bigger than 1" (section
//!   61.7.6)
//! - what [`super`] refuses too: writing a value while its update is under way,
//!   and byte accesses.
//! - Stop 3 mode with EWIE set, which EXTI cannot wake the chip from (section
//!   10.7.9), and the early interrupt can by WKUP5 only
//! - Stop, Standby and Shutdown mode while an update is under way
//!
//! In Stop and Standby mode, the counter goes on. The options IWDG_STOP and
//! IWDG_STDBY, which would freeze it there, are refused unless as shipped.
//! Standby leaves the registers alone too (section 11.3.1), but the model takes
//! it to lock them. Shutdown stops the watchdog (table 625), so a hardware
//! watchdog starts once the chip has left it.
// TODO: measure on hardware whether Standby locks the registers.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Time, first};

use super::{FULL, PVU, RELOAD, RVU, START, UNLOCK, WVU, reg};
use crate::oscillator::Requester;
use crate::pwr::u5::stop::hclk_of;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

/// The signal of the early interrupt, `iwdg_wkup` in RM0456 rev 7 section 61.6.
pub const EARLY: &str = "IWDG_WKUP";

/// IWDG_EWCR's offset.
pub const EWCR: u32 = 0x14;

// IWDG_SR, section 61.7.4.
pub const EWU: u32 = 1 << 3;
pub const EWIF: u32 = 1 << 14;

// IWDG_EWCR, section 61.7.6.
pub const EWIT: u32 = 0xFFF;
pub const EWIC: u32 = 1 << 14;
pub const EWIE: u32 = 1 << 15;

/// The LSI edge after a write at which its update completes, and that from
/// which on a refresh loads the counter.
const UPDATE_EDGES: u64 = 6;
const REFRESH_EDGES: u64 = 3;

/// IWDG_EWCR, which the others lack, with its reset value of section 61.7.6.
pub const EXTRA_REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "EWCR", offset: EWCR, reset: Some(0) }];

/// Add the IWDG of the STM32U5.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("the IWDG has one interrupt") };
    let early = cx.signal(EARLY);
    let early = cx.sim.driver_add(early, Electrical::PLACEHOLDER);
    // It is on APB1, whose clock the GPDMA has running in Stop mode.
    let gpdma = chip.peripherals.iter().find(|it| it.kind == "gpdma");
    let gpdma = gpdma.expect("a chip of the U5 series has a GPDMA");
    let pclk = cx.signal(&hclk_of(&gpdma.name));
    let regs = Regs::new(description, irq, early, pclk);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Follow the counter, and reset the chip when it runs out. Wake for what it
/// does next, after a write, and when the chip's clock changes, which moves the
/// cycle at which an LSI edge falls.
async fn behaviour(cx: Cx<Regs>) {
    if let Some((Reset::Shutdown, _)) = cx.last_reset() {
        cx.running().await;
    }
    cx.access(Regs::start_hardware);
    loop {
        let wake = cx.access(|regs, bus| {
            regs.sync(bus);
            regs.request(bus);
            if regs.expired {
                bus.hold_in_reset(Reset::Watchdog);
                return None;
            }
            regs.next_wake(bus)
        });
        let pclk = cx.regs(|regs| regs.pclk);
        let waits = [cx.written(), cx.clock_changed(), cx.changed(pclk)].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

/// Which value an update is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Value {
    Prescaler,
    Reload,
    Window,
    Early,
}

impl Value {
    fn bit(self) -> u32 {
        match self {
            Value::Prescaler => PVU,
            Value::Reload => RVU,
            Value::Window => WVU,
            Value::Early => EWU,
        }
    }
}

/// An update under way.
#[derive(Clone, Copy, Debug)]
struct Update {
    value: Value,
    new: u32,
    /// The LSI edge at which it completes, or `None` until the watchdog runs.
    edge: Option<u64>,
}

/// A refresh under way.
#[derive(Clone, Copy, Debug)]
struct Refresh {
    /// The LSI edge from which on a step loads the counter.
    from: u64,
    /// It came above the window, and resets the chip instead.
    too_early: bool,
}

/// The counter since its last step.
#[derive(Clone, Copy, Debug)]
struct Counter {
    /// The LSI edge of the step.
    edge: u64,
    count: u32,
    /// The LSI edges to the next step.
    divider: u64,
}

/// The registers and the counter.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    irq: u32,
    /// 0x5555 was the last key: the values take writes.
    unlocked: bool,
    /// The values the watchdog works with. `ewcr` has EWIE and EWIT.
    pr: u32,
    rlr: u32,
    winr: u32,
    ewcr: u32,
    ewif: bool,
    /// The interrupt is requested, from when the APB has its clock.
    requested: bool,
    /// The driver of [`EARLY`], and whether it is high.
    early: DriverId,
    is_early: bool,
    /// The signal that is low while the APB has no clock in Stop mode.
    pclk: NetId,
    /// In the order in which they complete.
    updates: Vec<Update>,
    refresh: Option<Refresh>,
    /// `None` until the watchdog runs.
    counter: Option<Counter>,
    /// The watchdog resets the chip.
    expired: bool,
    /// Since when the LSI runs for the watchdog: over Standby, and for a
    /// hardware watchdog over resets.
    lsi_since: Option<Time>,
}

/// Section 61.7.2: 4 for 0, and twice that for each value up to 8. "Others:
/// divider / 1024".
fn divider(pr: u32) -> u64 {
    4 << pr.min(8)
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// Refuse `value` if it has other bits than `bits`.
fn bits_check(value: u32, bits: u32, what: &'static str) -> Result<(), PeripheralFault> {
    if value & !bits != 0 { refused(what) } else { Ok(()) }
}

/// Section 61.7: "The peripheral registers can be accessed by half-words
/// (16-bit) or words (32-bit)."
fn size_check(size: Size) -> Result<(), PeripheralFault> {
    if size == Size::Byte { refused("a byte access to an IWDG register") } else { Ok(()) }
}

impl Regs {
    fn new(description: &PeripheralDescription, irq: u32, early: DriverId, pclk: NetId) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            irq,
            unlocked: false,
            pr: 0,
            rlr: FULL,
            winr: FULL,
            ewcr: 0,
            ewif: false,
            requested: false,
            early,
            is_early: false,
            pclk,
            updates: Vec::new(),
            refresh: None,
            counter: None,
            expired: false,
            lsi_since: None,
        }
    }

    /// Start a hardware watchdog after a reset. The LSI runs from the first
    /// such reset, and the next ones leave it running.
    fn start_hardware(&mut self, cx: &mut BusCx) {
        // It runs on from Standby.
        if self.counter.is_some() {
            return;
        }
        if !cx.shared::<Shared>().loaded.hardware_watchdog {
            self.lsi_since = None;
            return;
        }
        let now = super::Regs::now(cx);
        let lsi = &mut cx.shared_mut::<Shared>().lsi;
        match self.lsi_since {
            Some(since) => lsi.resume(Requester::Iwdg, since),
            None => lsi.request(Requester::Iwdg, true, now),
        }
        self.lsi_since = lsi.started();
        self.start(cx);
    }

    /// Start the counter, with the LSI on.
    fn start(&mut self, cx: &BusCx) {
        let edge = super::Regs::next_edge(cx);
        for update in &mut self.updates {
            update.edge = Some(edge + UPDATE_EDGES - 1);
        }
        self.counter = Some(Counter { edge, count: FULL, divider: divider(self.pr) });
    }

    /// Catch up with the LSI to the cycle being processed.
    fn sync(&mut self, cx: &BusCx) {
        let lsi = super::Regs::lsi(cx);
        let Some(now) = lsi.edge_at_or_before(super::Regs::now(cx)) else { return };
        while let Some(counter) = self.counter
            && !self.expired
        {
            let step = counter.edge + counter.divider;
            let update = self.updates.first().and_then(|update| update.edge);
            if let Some(update) = update.filter(|&update| update <= now.min(step)) {
                self.complete(update);
            } else if step <= now {
                self.step(Counter { edge: step, ..counter });
            } else {
                break;
            }
        }
    }

    /// Complete the first update, at `edge`.
    fn complete(&mut self, edge: u64) {
        let Update { value, new, .. } = self.updates.remove(0);
        match value {
            Value::Prescaler => self.pr = new,
            Value::Reload => self.rlr = new,
            Value::Window => self.winr = new,
            Value::Early => self.ewcr = new,
        }
        if matches!(value, Value::Window | Value::Early) {
            self.refresh.get_or_insert(Refresh { from: edge, too_early: false });
        }
    }

    /// Make the step of the prescaler at `counter.edge`.
    fn step(&mut self, counter: Counter) {
        let refresh = self.refresh.take_if(|refresh| refresh.from <= counter.edge);
        let count = match (refresh, counter.count.checked_sub(1)) {
            (Some(Refresh { too_early: false, .. }), _) => self.rlr,
            (Some(_), _) | (None, None) => {
                self.expired = true;
                return;
            }
            (None, Some(count)) => count,
        };
        // Section 61.7.6: "The early interrupt is generated when the IWDCNT is
        // lower or equal to EWIT[11:0] - 1."
        let below = |count: u32| count < self.ewcr & EWIT;
        if self.ewcr & EWIE != 0 && below(count) && (refresh.is_some() || !below(counter.count)) {
            self.ewif = true;
        }
        self.counter = Some(Counter { count, divider: divider(self.pr), ..counter });
    }

    /// Whether the early interrupt is there.
    fn is_early(&self) -> bool {
        self.ewif && self.ewcr & EWIE != 0
    }

    /// Give EXTI the early interrupt, and request it once the APB has its
    /// clock.
    fn request(&mut self, cx: &mut BusCx) {
        let is_early = self.is_early();
        if self.is_early != is_early {
            self.is_early = is_early;
            cx.drive(self.early, if is_early { Drive::High } else { Drive::Low });
        }
        let has_clock = cx.nets.level(self.pclk) != Level::Low;
        self.requested = is_early && (self.requested || has_clock);
    }

    /// The cycle at which the counter next does something that shows.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        let Counter { edge, count, divider: now } = self.counter?;
        let after = |steps: u32| edge + u64::from(steps) * now;
        let mut wake = after(count + 1);
        if self.refresh.is_some() || now != divider(self.pr) {
            wake = after(1);
        }
        let early = self.ewcr & EWIT;
        if self.ewcr & EWIE != 0 && count >= early {
            wake = wake.min(after(count + 1 - early));
        }
        if let Some(update) = self.updates.first().and_then(|update| update.edge) {
            wake = wake.min(update);
        }
        Some(cx.clock.edge_at_or_after(super::Regs::lsi(cx).edge(wake)?))
    }

    // ---- registers ----

    fn sr(&self) -> u32 {
        let flags = if self.ewif { EWIF } else { 0 };
        self.updates.iter().fold(flags, |sr, update| sr | update.value.bit())
    }

    fn kr_write(&mut self, key: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        // Section 61.4.6: a key other than 0x5555 "breaks the sequence".
        self.unlocked = key == UNLOCK;
        match (key, self.counter) {
            (START, None) => {
                // Section 11.4.16: "the LSI oscillator is forced on".
                let now = super::Regs::now(cx);
                let lsi = &mut cx.shared_mut::<Shared>().lsi;
                lsi.request_after_drop(Requester::Iwdg, now);
                self.lsi_since = lsi.started();
                self.start(cx);
            }
            (RELOAD, Some(Counter { count, .. })) if self.refresh.is_none() => {
                if count <= 1 {
                    return refused(
                        "a refresh of the IWDG with its counter at 1 or 0, which is too late \
                         (RM0456 rev 7 section 61.4.3)",
                    );
                }
                if count == self.winr + 1 {
                    return refused(
                        "a refresh of the IWDG with its counter at WIN + 1, which RM0456 rev 7 \
                         sections 61.4.4 and 61.7.5 disagree on",
                    );
                }
                let from = super::Regs::next_edge(cx) + REFRESH_EDGES - 1;
                self.refresh = Some(Refresh { from, too_early: count > self.winr });
            }
            _ => {}
        }
        Ok(())
    }

    /// Start the update of `value` to `new`, if the key allows it.
    fn update(&mut self, value: Value, new: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        if !self.unlocked {
            return Ok(());
        }
        if self.updates.iter().any(|update| update.value == value) {
            return refused(match value {
                Value::Prescaler => "writing IWDG_PR while PVU is set",
                Value::Reload => "writing IWDG_RLR while RVU is set",
                Value::Window => "writing IWDG_WINR while WVU is set",
                Value::Early => "writing IWDG_EWCR while EWU is set",
            });
        }
        let edge = self.counter.map(|_| super::Regs::next_edge(cx) + UPDATE_EDGES - 1);
        self.updates.push(Update { value, new, edge });
        Ok(())
    }

    fn ewcr_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        bits_check(value, EWIE | EWIC | EWIT, "a reserved bit of IWDG_EWCR")?;
        if value & EWIT == 1 || value & (EWIE | EWIT) == EWIE {
            return refused("an EWIT below 2 in IWDG_EWCR (RM0456 rev 7 section 61.7.6)");
        }
        self.update(Value::Early, value & (EWIE | EWIT), cx)?;
        self.ewif &= !self.unlocked || value & EWIC == 0;
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::KR => {
                bits_check(value, 0xFFFF, "a reserved bit of IWDG_KR")?;
                self.kr_write(value, cx)
            }
            reg::PR => {
                bits_check(value, 0xF, "a reserved bit of IWDG_PR")?;
                self.update(Value::Prescaler, value, cx)
            }
            reg::RLR => {
                bits_check(value, FULL, "a reserved bit of IWDG_RLR")?;
                self.update(Value::Reload, value, cx)
            }
            // Read-only.
            reg::SR => Ok(()),
            reg::WINR => {
                bits_check(value, FULL, "a reserved bit of IWDG_WINR")?;
                self.update(Value::Window, value, cx)
            }
            EWCR => self.ewcr_write(value, cx),
            offset => Err(self.names.no_model(offset)),
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        size_check(size)?;
        self.sync(cx);
        let offset = addr - self.base;
        let value = match offset & !3 {
            // Section 61.7.1: "write only, read 0x0000".
            reg::KR => 0,
            reg::PR => self.pr,
            reg::RLR => self.rlr,
            reg::SR => self.sr(),
            reg::WINR => self.winr,
            EWCR => self.ewcr,
            offset => return Err(self.names.no_model(offset)),
        };
        // The upper half of every register is reserved.
        Ok(if offset & 2 != 0 { 0 } else { value })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        size_check(size)?;
        self.sync(cx);
        let offset = addr - self.base;
        if offset & 2 != 0 {
            return bits_check(value, 0, "a reserved bit of an IWDG register");
        }
        let value = if size == Size::Half { value & 0xFFFF } else { value };
        self.register_write(offset, value, cx)
    }
}

impl Registers for Regs {
    /// The early interrupt: section 61.6.
    fn interrupts(&self, _cycle: u64) -> u64 {
        if self.requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let refusal = match mode {
            // Section 61.3: its interrupts do not wake the chip from Standby.
            Some(_) if self.ewcr & EWIE != 0 && cx.shared::<Shared>().lpms == 3 => {
                "Stop 3 mode with the IWDG's early interrupt on (IWDG_EWCR EWIE)"
            }
            Some(_) if !self.updates.is_empty() => {
                "Stop, Standby or Shutdown mode while IWDG_SR shows an update under way"
            }
            _ => return Ok(false),
        };
        Err(PeripheralFault::Unmodelled { what: refusal })
    }

    /// Every reset but Standby stops the watchdog, and one starts a hardware
    /// watchdog again, for which the LSI runs on unless the power was off.
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        if cause == Reset::Standby {
            self.unlocked = false;
            if let Some(since) = self.lsi_since {
                cx.shared_mut::<Shared>().lsi.resume(Requester::Iwdg, since);
            }
            return;
        }
        let off = matches!(cause, Reset::PowerOn | Reset::Shutdown);
        let lsi_since = self.lsi_since.filter(|_| !off);
        *self = Regs { lsi_since, ..initial.clone() };
    }
}

#[cfg(test)]
mod tests;
