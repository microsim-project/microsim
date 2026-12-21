//! The independent watchdog, IWDG. RM0016 rev 14, chapter 14.
//!
//! An 8-bit downcounter, clocked by the LSI through a divider of 2 and a
//! prescaler, that resets the chip unless firmware refreshes it in time.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work out the counter from the LSI's edges
//! (see [`crate::lsi`]), and the function wakes when the counter runs out.
//!
//! Writing 0xCC to IWDG_KR starts the watchdog and forces the LSI on, and
//! the counter "starts counting down from the reset value of 0xFF" (section
//! 14.2). Writing 0xAA refreshes it with IWDG_RLR. The counter steps down
//! every 2 × P LSI edges, P the prescaler's division, and section 14.2 gives
//! the reset as "D = T + 6 x TLSI" after the last refresh, where "T = 2 x
//! TLSI x P x R" and R is the reload value plus 1. The model counts from the
//! first LSI edge after the start or the refresh, and resets the chip at the
//! first edge of fMASTER at or after the LSI edge D gives. The reset sets
//! RST_SR.IWDGF, and pulls NRST low as every internal reset does (see
//! [`crate::reset`]). A reset stops the watchdog.
//!
//! With IWDG_HW set in OPT3, the watchdog starts by itself as the chip
//! leaves reset, as if 0xCC were written then: it "is automatically enabled
//! at power-on, and generates a reset unless the key register is written by
//! the software before the counter reaches end of count" (section 14.2), so
//! after every reset. DS6120 rev 15 table 12: "IWDG Independent watchdog
//! activated by hardware".
// TODO: measure on hardware where the counter starts with IWDG_HW: as the
// chip leaves reset, as the model has it, or while it is held in reset.
//!
//! IWDG_PR and IWDG_RLR take writes only after 0x55 in IWDG_KR, until 0xAA
//! (section 14.2): other writes do nothing, as on the chip. A new prescaler
//! counts from the first LSI edge after the write, and a new reload value
//! waits for the next refresh.
// TODO: measure on hardware: where the counter starts against the write of
// the key; where a new prescaler takes over, and what becomes of the step
// under way; whether keys other than 0xAA end the access to IWDG_PR and
// IWDG_RLR, as section 14.2 names only 0xAA; and the timeouts of table 28
// for a reload value of 0xFF, which are below the equation's (15.90 ms where
// it gives 16 ms).
//!
//! Not modelled, and a fault: writing IWDG_PR or IWDG_RLR before the
//! watchdog is started, the reserved prescaler value and bits, and accesses
//! wider than a byte. The watchdog runs on in Halt mode, on the LSI (see
//! [`crate::halt`]).

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::{Time, first};

use crate::description::{ModelledRegister, OptionBit};
use crate::lsi::{Oscillator, User};
use crate::shared::Shared;

const KR: u32 = 0x00;
const PR: u32 = 0x01;
const RLR: u32 = 0x02;

/// The registers the model implements. RM0016 rev 14, table 29. IWDG_KR
/// is write-only, and its reset value undefined.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "KR", offset: KR, reset: None },
    ModelledRegister { name: "PR", offset: PR, reset: Some(0x00) },
    ModelledRegister { name: "RLR", offset: RLR, reset: Some(0xFF) },
];

// The keys of IWDG_KR. Section 14.3.1.
const ENABLE: u8 = 0xCC;
const REFRESH: u8 = 0xAA;
const ACCESS: u8 = 0x55;

/// The counter's value when the watchdog starts. Section 14.2.
const START: u32 = 0xFF;

/// The LSI periods from the counter's last step to the reset: "D = T + 6 x
/// TLSI". Section 14.2.
const LATENCY: u64 = 6;

/// The registers and the counter.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    /// IWDG_HW in OPT3, if the chip has it.
    hardware: Option<OptionBit>,
    started: bool,
    /// 0x55 was written since the last 0xAA: IWDG_PR and IWDG_RLR take
    /// writes.
    unlocked: bool,
    pr: u8,
    rlr: u8,
    /// The counter's value at LSI edge `from.0`, from which it steps down
    /// every 2 × P edges, while the watchdog runs.
    from: Option<(u64, u32)>,
}

pub type Iwdg = Async<Regs>;

/// The IWDG at `base`, stopped, as after reset, which IWDG_HW at
/// `hardware` starts as the chip leaves reset.
pub fn new(base: u32, hardware: Option<OptionBit>) -> Iwdg {
    let regs =
        Regs { base, hardware, started: false, unlocked: false, pr: 0, rlr: 0xFF, from: None };
    Async::new(regs, behaviour)
}

/// Start the watchdog as the chip leaves reset if IWDG_HW is set, and reset
/// the chip when the counter runs out. Wake for that, after a write, and
/// when the chip's clock changes, which moves the cycle at which an LSI
/// edge falls.
async fn behaviour(cx: Cx<Regs>) {
    if let Some(bit) = cx.regs(|regs| regs.hardware) {
        let opt3 = cx.bus_read(bit.addr, Size::Byte).await;
        if opt3.expect("the IWDG reads the option bytes") as u8 & bit.mask != 0 {
            cx.running().await;
            cx.access(Regs::start);
        }
    }
    loop {
        let wake = cx.access(|regs, bus| {
            if regs.expired(bus) {
                bus.hold_in_reset(Reset::Watchdog);
                return None;
            }
            regs.next_wake(bus)
        });
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

impl Regs {
    /// The steps of the counter: 2 × P LSI edges, P 4 for IWDG_PR = 0 to
    /// 256 for 6. Section 14.2 and 14.3.2.
    fn step(&self) -> u64 {
        2 * (4 << self.pr)
    }

    fn lsi<'a>(cx: &'a BusCx) -> &'a Oscillator {
        &cx.shared::<Shared>().lsi
    }

    fn now(cx: &BusCx) -> Time {
        cx.clock.time_of_edge(cx.cycle)
    }

    /// The first LSI edge after the cycle being processed.
    fn next_edge(cx: &BusCx) -> u64 {
        Regs::lsi(cx).edge_after(Regs::now(cx)).expect("a started watchdog has the LSI")
    }

    /// The counter at LSI edge `edge`, while the watchdog runs.
    fn count_at(&self, edge: u64) -> Option<u32> {
        let (from, count) = self.from?;
        let steps = edge.saturating_sub(from) / self.step();
        Some(count.saturating_sub(u32::try_from(steps).unwrap_or(u32::MAX)))
    }

    /// The LSI edge at which the watchdog resets the chip.
    fn timeout(&self) -> Option<u64> {
        let (from, count) = self.from?;
        Some(from + (u64::from(count) + 1) * self.step() + LATENCY)
    }

    /// Whether the counter has run out by the cycle being processed.
    fn expired(&self, cx: &BusCx) -> bool {
        let timeout = self.timeout().and_then(|edge| Regs::lsi(cx).edge(edge));
        timeout.is_some_and(|timeout| timeout <= Regs::now(cx))
    }

    /// The cycle at which the counter runs out.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        let time = Regs::lsi(cx).edge(self.timeout()?)?;
        Some(cx.clock.edge_at_or_after(time))
    }

    /// Start the watchdog, and the LSI with it.
    fn start(&mut self, cx: &mut BusCx) {
        self.started = true;
        let now = Regs::now(cx);
        cx.shared_mut::<Shared>().lsi.start(now, User::Iwdg);
        self.from = Some((Regs::next_edge(cx), START));
    }

    fn write_kr(&mut self, key: u8, cx: &mut BusCx) {
        match key {
            ENABLE if !self.started => self.start(cx),
            REFRESH => {
                self.unlocked = false;
                if self.started {
                    self.from = Some((Regs::next_edge(cx), self.rlr.into()));
                }
            }
            ACCESS => self.unlocked = true,
            _ => {}
        }
    }

    /// Whether IWDG_PR and IWDG_RLR take a write.
    fn writable(&self) -> Result<bool, PeripheralFault> {
        if self.unlocked && !self.started {
            return Err(PeripheralFault::Unmodelled {
                what: "configuring the IWDG before starting it with 0xCC in IWDG_KR",
            });
        }
        Ok(self.unlocked)
    }

    fn write_register(
        &mut self,
        offset: u32,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            KR => self.write_kr(value, cx),
            PR => {
                if value > 0b110 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved IWDG_PR value or bit (section 14.3.2)",
                    });
                }
                if self.writable()? {
                    let edge = Regs::next_edge(cx);
                    let count = self.count_at(edge).expect("a started watchdog counts");
                    self.from = Some((edge, count));
                    self.pr = value;
                }
            }
            RLR => {
                if self.writable()? {
                    self.rlr = value;
                }
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr: self.base + offset }),
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to the IWDG wider than a byte",
            });
        }
        let value = match addr - self.base {
            KR => {
                return Err(PeripheralFault::Undefined {
                    what: "a read of IWDG_KR, which is write-only (RM0016 rev 14 section 14.3.1)",
                });
            }
            PR => self.pr,
            RLR => self.rlr,
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        };
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to the IWDG wider than a byte",
            });
        }
        self.write_register(addr - self.base, value as u8, cx)
    }
}

impl Registers for Regs {}

#[cfg(test)]
mod tests;
