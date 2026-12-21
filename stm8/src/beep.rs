//! The beeper, BEEP. RM0016 rev 14, chapter 13.
//!
//! A square wave from the LSI on the BEEP pin: "1, 2 or 4 kHz when the LS
//! clock is operating at a frequency of 128 kHz" (section 13.1). BEEPDIV
//! divides the LSI, BEEPDIV being BEEP_CSR's BEEPDIV + 2, and a 3-bit
//! counter divides that by 8, 4 or 2 as BEEPSEL selects: fLS / (8 ×
//! BEEPDIV), fLS / (4 × BEEPDIV) or fLS / (2 × BEEPDIV) (section 13.3.1 and
//! figure 26). The model takes the counter's top bit for the output, high
//! for half of each period. A test chooses the LSI's frequency, see
//! [`crate::lsi`], and section 13.2.2 has firmware calibrate BEEPDIV to it.
//!
//! BEEPEN starts the beeper, and forces the LSI on: "If activated, BEEP or
//! IWDG stay switched on. In this case, the LSI clock is forced to run"
//! (table 20 note 2), in Halt mode too. The output starts low as BEEPEN is
//! set, and steps at the LSI's edges from the first after the write. The
//! chip's peripherals take a net's changes at fMASTER's edges, so the model
//! moves each step to the first edge of fMASTER at or after its LSI edge.
//! A write of BEEPSEL or BEEPDIV while the beeper runs takes effect from
//! the next LSI edge, the output keeping its level. Clearing BEEPEN stops
//! the beeper and leaves the pin to the port, and lets the LSI go.
// TODO: measure on hardware the output's level and phase as BEEPEN is set,
// its duty cycle, what a change of BEEPSEL or BEEPDIV does to the period
// under way, and the level it leaves as BEEPEN is cleared.
//!
//! The output reaches its pin as the port's alternate function: see
//! [`crate::gpio`]. DS6120 rev 15 and DS7147 rev 10 table 6 give PD4 BEEP
//! with no remapping, where their section 4.9 has it "only available
//! through the alternate function remap option bit AFR7", which DS5855 rev
//! 16 and DS5839 rev 13 give it. The tables of AFR7 in DS6120 and DS7147,
//! tables 13 to 15, remap other pins: the descriptions follow the tables.
//!
//! Not modelled, and a fault: BEEPEN with BEEPDIV at its reset value, 0x1F,
//! which "must not be kept" (section 13.3.1), as "The prescaler counter
//! starts to count only if BEEPDIV\[4:0\] value is different from its reset
//! value" (section 13.2.1), the beeper on the HSE, as the FLASH refuses
//! OPT4.CKAWUSEL set (see [`crate::flash`]), BEEPEN with BEEP on no pin, as
//! the AFR bits of OPT2 have it, and accesses wider than a byte.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, PeekCx, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId};

use crate::description::ModelledRegister;
use crate::lsi::User;
use crate::remap::Route;
use crate::shared::Shared;

const CSR: u32 = 0x00;

/// The registers the model implements. RM0016 rev 14, table 27.
pub const REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "CSR", offset: CSR, reset: Some(CSR_RESET) }];

// BEEP_CSR's bits. Section 13.3.1.
const BEEPSEL: u8 = 0b11 << 6;
const BEEPEN: u8 = 1 << 5;
const BEEPDIV: u8 = 0x1F;

/// BEEP_CSR's reset value, whose BEEPDIV firmware has to change.
const CSR_RESET: u8 = 0x1F;

/// The registers and the output.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    /// The pins that can carry BEEP.
    route: Route,
    csr: u8,
    /// While the beeper runs: the LSI edge of the next step, and whether
    /// the output is high until then.
    output: Option<(u64, bool)>,
}

pub type Beep = Async<Regs>;

/// The beeper at `base`, driving `driver` on the net of its output, which
/// reaches the pins in `route`, as after reset.
pub fn new(base: u32, driver: DriverId, route: Route) -> Beep {
    let regs = Regs { base, route, csr: CSR_RESET, output: None };
    Async::new(regs, move |cx| behaviour(cx, driver))
}

/// Drive the output, and step it at its LSI edges. Wake for that, after a
/// write, and when the chip's clock changes, which moves the cycle at which
/// an LSI edge falls.
async fn behaviour(cx: Cx<Regs>, driver: DriverId) {
    let mut driven = Drive::HighZ;
    loop {
        let (drive, wake) = cx.access(Regs::step);
        if drive != driven {
            driven = drive;
            cx.drive(driver, drive);
        }
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

impl Regs {
    /// The LSI periods from one step of the output to the next: half a
    /// period of fLS / (8, 4 or 2 × BEEPDIV). Section 13.3.1.
    fn half_period(&self) -> u64 {
        let beepdiv = u64::from(self.csr & BEEPDIV) + 2;
        let half = match (self.csr & BEEPSEL) >> 6 {
            0b00 => 4,
            0b01 => 2,
            _ => 1,
        };
        half * beepdiv
    }

    /// The first LSI edge after the cycle being processed.
    fn next_edge(cx: &BusCx) -> u64 {
        let now = cx.clock.time_of_edge(cx.cycle);
        cx.shared::<Shared>().lsi.edge_after(now).expect("the beeper holds the LSI")
    }

    /// Take every step of the output due by the cycle being processed.
    /// The output's drive, and the cycle of its next step.
    fn step(&mut self, cx: &mut BusCx) -> (Drive, Option<u64>) {
        let Some((mut edge, mut high)) = self.output else { return (Drive::HighZ, None) };
        let lsi = &cx.shared::<Shared>().lsi;
        let now = cx.clock.time_of_edge(cx.cycle);
        let at = |edge| lsi.edge(edge).expect("the beeper holds the LSI");
        while at(edge) <= now {
            high = !high;
            edge += self.half_period();
        }
        let next = cx.clock.edge_at_or_after(at(edge));
        self.output = Some((edge, high));
        (if high { Drive::High } else { Drive::Low }, Some(next))
    }

    fn write_csr(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let enable = value & BEEPEN != 0;
        if enable && value & BEEPDIV == CSR_RESET {
            return Err(PeripheralFault::Unmodelled {
                what: "BEEP_CSR.BEEPEN with BEEPDIV at its reset value, which \"must not be \
                       kept\" (RM0016 rev 14 section 13.3.1)",
            });
        }
        if enable && self.route.now(cx).is_none() {
            return Err(PeripheralFault::Unmodelled {
                what: "the beeper enabled with BEEP on no pin, as the AFR bits of OPT2 have it",
            });
        }
        self.csr = value;
        if !enable {
            if self.output.take().is_some() {
                cx.shared_mut::<Shared>().lsi.release(User::Beep);
            }
            return Ok(());
        }
        let high = match self.output {
            Some((_, high)) => high,
            None => {
                let now = cx.clock.time_of_edge(cx.cycle);
                cx.shared_mut::<Shared>().lsi.start(now, User::Beep);
                false
            }
        };
        self.output = Some((Regs::next_edge(cx) + self.half_period(), high));
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to BEEP wider than a byte",
            });
        }
        match addr - self.base {
            CSR => Ok(self.csr.into()),
            _ => Err(PeripheralFault::BadDataAddress { addr }),
        }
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
                what: "an access to BEEP wider than a byte",
            });
        }
        match addr - self.base {
            CSR => self.write_csr(value as u8, cx),
            _ => Err(PeripheralFault::BadDataAddress { addr }),
        }
    }

    fn peek(&self, addr: u32, size: Size, _: &PeekCx) -> Option<u32> {
        (size == Size::Byte && addr - self.base == CSR).then_some(self.csr.into())
    }
}

impl Registers for Regs {}

#[cfg(test)]
mod tests;
