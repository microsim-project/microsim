//! The voltage reference buffer of the STM32U5: RM0456 rev 7 chapter 36.
//!
//! On a package with a pin for VREF+ the buffer drives it, and with it the
//! ADCs and the DAC, at 1.5, 1.8, 2.048 or 2.5 V by VRS. ENVR and HIZ select
//! the mode, table 351: off with VREF+ pulled to VSSA or left to the board, and
//! on. After a start the voltage is unknown, and VRR clear, for tSTART.
//!
//! The buffer needs a capacitor of 0.5 to 1.5 µF from VREF+ to VSSA, which
//! decides how long it takes to start (DS14216 rev 5 table 117). A board
//! without one is a finding.
//!
//! Most packages have VREF+ on the pin of VDDA, where the buffer "is not
//! available" and must be kept disabled (DS14216 rev 5 section 3.27). There
//! VREFBUF_CSR can be read, which gives its reset value, HIZ, and written with
//! that value. VRS is kept.
//!
//! Not modelled, and a fault:
//!
//! - on a package without the pin, switching the buffer on (ENVR), and HIZ
//!   clear, which pulls VREF+ and with it VDDA to ground;
//! - holding the voltage in the capacitor, of which no document says how long
//!   it lasts: ENVR and HIZ set after the buffer has been on;
//! - the degraded mode, with VDDA too low for the voltage;
//! - VREFBUF_CCR, whose trimming code is the factory's;
//! - reserved bits, accesses with the clock disabled in RCC, and those narrower
//!   than a word, of which chapter 36 says nothing.
//!
//! The load on VREF+ does not change its voltage, and VDDA is looked at as the
//! buffer is switched on.
// TODO: measure on hardware what the voltage does in hold mode.

use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Element, Level, NetId, Rails};
use microsim_core::units::Voltage;
use microsim_core::{Finding, PeripheralFault};

use crate::gate::Gate;
use crate::limits::{StartUp, Started};
use crate::pwr::u5::ASV_SET;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription};

const CSR: u32 = 0x00;
const CCR: u32 = 0x04;

// VREFBUF_CSR, section 36.5.1.
const ENVR: u32 = 1 << 0;
const HIZ: u32 = 1 << 1;
/// Read-only.
const VRR: u32 = 1 << 3;
/// VRS, but for its top bit, with which its values are reserved.
const VRS: u32 = 0b011 << 4;
const CSR_RESET: u32 = HIZ;

/// The registers, with the reset values of section 36.5.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CSR", offset: CSR, reset: Some(CSR_RESET) },
    ModelledRegister { name: "CCR", offset: CCR, reset: None },
];

/// The least VDDA in the normal mode by VRS, in volts: DS14216 rev 5 table 117.
const LEAST_VDDA: [f64; 4] = [1.8, 2.1, 2.4, 2.8];

/// The load capacitors for which table 117 gives tSTART, in attofarads, with
/// their parameters. The first is the least and the last the largest.
const LOADS: [(u64, &str); 3] = [
    (500_000_000_000, "tSTART(VREFBUF,0.5uF)"),
    (1_100_000_000_000, "tSTART(VREFBUF,1.1uF)"),
    (1_500_000_000_000, "tSTART(VREFBUF,1.5uF)"),
];

/// The output. Table 117 gives no resistance for the buffer, and its load
/// regulation is that of less than an ohm. Iload is at most 4 mA, and RPD 400
/// Ω.
const OUTPUT: Electrical = Electrical {
    low: 1.0,
    high: 1.0,
    pull_down: 400.0,
    max_source: 0.004,
    ..Electrical::PLACEHOLDER
};

const BY: &str = "the voltage reference buffer (VREFBUF), which needs 0.5 to 1.5 µF on VREF+";

/// What the buffer is connected to, on a package with a pin for VREF+ and a
/// board with rails.
struct Wiring {
    vref: NetId,
    vdda: NetId,
    gnd: NetId,
    asv: NetId,
    driver: DriverId,
    /// This chip's voltages, by VRS.
    volts: [Voltage; 4],
    /// By [`LOADS`].
    start: [StartUp; 3],
}

impl Wiring {
    fn new(chip: &Description, cx: &mut Context) -> Option<Wiring> {
        let rails = cx.sim.rails(cx.sim.component())?;
        let (gnd, vdda) = (rails.gnd, cx.vdda.unwrap_or(rails.vcc));
        let vref = cx.reference(chip)?;
        if vref == vdda {
            return None;
        }
        // What runs from VREF+ has it as a supply, so that its capacitors
        // change nothing there.
        let (inside, component) = (cx.signal("VREF+ load"), cx.sim.component());
        let supply = Rails { vcc: vref, gnd };
        cx.sim.nets_mut().driver_add_on(inside, component, supply, Electrical::PLACEHOLDER);
        Some(Wiring {
            vref,
            vdda,
            gnd,
            asv: cx.signal(ASV_SET),
            driver: cx.sim.driver_add(vref, OUTPUT),
            volts: [0, 1, 2, 3].map(|vrs| cx.voltages[&format!("VREFBUF_OUT(VRS={vrs})")]),
            start: LOADS.map(|(_, symbol)| StartUp::of(chip, symbol, cx)),
        })
    }

    /// The capacitors from VREF+ to ground, in attofarads.
    fn load(&self, cx: &BusCx) -> u64 {
        let elements = cx.nets.elements_on(self.vref).map(|id| cx.nets.element(id));
        let loads = elements.map(|element| match element {
            Element::Capacitor { ends, capacitance } if ends.contains(&self.gnd) => {
                capacitance.as_af()
            }
            _ => 0,
        });
        loads.sum()
    }

    /// When the buffer has started that is switched on now for `vrs`, or why it
    /// cannot.
    fn start(&self, vrs: usize, cx: &mut BusCx) -> Result<Started, PeripheralFault> {
        if cx.nets.level(self.asv) != Level::High {
            return undefined("VREFBUF on with VDDA isolated (ASV in PWR_SVMCR clear)");
        }
        match cx.nets.voltage(self.vdda, self.gnd) {
            None => return refused("VREFBUF with no voltage known for VDDA"),
            Some(volts) if volts < LEAST_VDDA[vrs] => {
                return refused("the degraded mode of VREFBUF, with VDDA too low for its voltage");
            }
            Some(_) => {}
        }
        let load = self.load(cx);
        let row = LOADS.iter().position(|&(most, _)| load <= most);
        if load == 0 {
            cx.report(Finding::load_capacitor(self.vref, cx.time(), BY));
        } else if load < LOADS[0].0 || row.is_none() {
            return undefined("VREFBUF with a load capacitor outside 0.5 to 1.5 µF");
        }
        Ok(Started::after(cx.time(), self.start[row.unwrap_or(0)]))
    }
}

/// The registers of the voltage reference buffer.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    wiring: Option<Arc<Wiring>>,
    /// VREFBUF_CSR, but for VRR.
    csr: u32,
    /// When the buffer that is on has started.
    started: Option<Started>,
    is_ready: bool,
}

/// Add VREFBUF.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        wiring: Wiring::new(chip, cx).map(Arc::new),
        csr: CSR_RESET,
        started: None,
        is_ready: false,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// Drive VREF+ as VREFBUF_CSR has it: table 351.
async fn behaviour(cx: Cx<Regs>) {
    let Some(wiring) = cx.regs(|regs| regs.wiring.clone()) else { return };
    loop {
        let (csr, started) = cx.regs(|regs| (regs.csr, regs.started));
        let Some(started) = started else {
            let is_grounded = csr & (ENVR | HIZ) == 0;
            cx.drive(wiring.driver, if is_grounded { Drive::PullDown } else { Drive::HighZ });
            cx.written().await;
            continue;
        };
        if !cx.regs(|regs| regs.is_ready) {
            cx.drive(wiring.driver, Drive::Unknown);
            let ready = cx.access(|_, bus| bus.clock.edge_at_or_after(started.chip));
            let (over, ()) = first([cx.written(), cx.until(ready)]).await;
            if over == 0 {
                continue;
            }
            cx.regs(|regs| regs.is_ready = true);
        }
        let volts = wiring.volts[((csr & VRS) >> 4) as usize];
        cx.drive(wiring.driver, Drive::Voltage(volts));
        cx.written().await;
    }
}

impl Regs {
    /// Whether an access may go ahead, which is one to VREFBUF_CSR.
    fn check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("VREFBUF with its clock disabled in RCC_APB3ENR");
        }
        let offset = addr - self.base;
        match offset & !3 {
            CSR if size != Size::Word => refused("an access to VREFBUF narrower than a word"),
            CSR => Ok(()),
            CCR => refused("the trimming of the voltage reference buffer (VREFBUF_CCR)"),
            _ => Err(self.names.no_model(offset)),
        }
    }

    /// Take a new VREFBUF_CSR on a package without a pin for VREF+.
    fn unavailable_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & ENVR != 0 {
            return refused(
                "the voltage reference buffer (VREFBUF_CSR ENVR), which the package does not \
                 have, as VREF+ is on the pin of VDDA",
            );
        }
        if value & HIZ == 0 {
            return refused(
                "pulling VREF+ to ground (VREFBUF_CSR HIZ clear), which is on the pin of VDDA",
            );
        }
        self.csr = value;
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(addr, size, cx)?;
        Ok(self.csr | if self.is_ready { VRR } else { 0 })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(addr, size, cx)?;
        let value = value & !VRR;
        if value & !(ENVR | HIZ | VRS) != 0 {
            return refused("setting a reserved bit of VREFBUF_CSR");
        }
        let Some(wiring) = self.wiring.clone() else { return self.unavailable_write(value) };
        // "The software can program this bitfield only when the VREFBUF is
        // disabled (ENVR=0)."
        if self.csr & ENVR != 0 && (self.csr ^ value) & VRS != 0 {
            return undefined("another voltage for VREFBUF (VREFBUF_CSR VRS) while it is on");
        }
        let was_on = self.started.is_some();
        match value & (ENVR | HIZ) {
            ENVR if !was_on => {
                self.started = Some(wiring.start(((value & VRS) >> 4) as usize, cx)?);
            }
            ENVR => {}
            mode if mode == ENVR | HIZ && was_on => {
                return refused("the hold mode of VREFBUF (VREFBUF_CSR ENVR and HIZ)");
            }
            // Before the buffer has been on, that holds nothing.
            _ => (self.started, self.is_ready) = (None, false),
        }
        self.csr = value;
        Ok(())
    }
}

impl Registers for Regs {
    fn reset_alone(&mut self, initial: &Self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
