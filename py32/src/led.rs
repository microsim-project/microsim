//! The LED controller: the PY32F030 Reference Manual V1.6 chapter 16.
//!
//! It scans one to four digits of seven segments and a point, with common
//! cathodes. An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function goes from digit to digit.
//!
//! With LEDON the digits light up in turn, the first at once, each for T1
//! periods of the LED clock and with T2 periods between them (figure 16-3).
//! LED_COM_SEL has how many there are. The clock is PCLK divided by PR + 1
//! (section 16.3.2). While a digit is lit, its `LED_COMx` is low, and
//! `LED_DATA_A` to `LED_DATA_DP` are high for the segments that its LED_DRx
//! selects. Otherwise every COM is high and every segment low. A write of
//! LED_DRx shows at once.
// TODO: measure on hardware: whether T1 and T2 last a period longer than their
// value, when the first digit lights up, and what the segments do in T2. The
// manual has "the output of GPIO will be turned off" then, and in its figure
// the COMs are high.
//!
//! FLAG in LED_IR rises at the end of each T1, and requests the interrupt with
//! IE. With T2 at 0 "the hardware will not start the scan sequence" (section
//! 16.3.3).
//!
//! EHS gives the pins that carry the COMs the current of their GPIO_OSPEEDR, 20
//! mA to 80 mA (section 16.3.1). The LED controller drives a net with it, which
//! has the GPIO port drive the pin through that output: see [`STRENGTHS`].
//!
//! Stop mode stops PCLK, so a digit that is lit stays lit in it. So it does
//! when RCC stops the clock in a scan, which is a finding, and the scan goes on
//! where it was once the clock is back. With an APB prescaler above 1 that is a
//! fault, as PCLK need not have an edge there.
//!
//! Not modelled, and a fault: LEDON with T1 at 0, changes of LED_PR, LED_TR and
//! LED_COM_SEL while LEDON is set, reserved bits, and accesses narrower than a
//! word.

use std::sync::Arc;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_stm32::gate::{Gate, Hold};
use microsim_stm32::strength::{Pads, Strength};
use microsim_stm32::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
};

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const PR: u32 = 0x04;
    pub const TR: u32 = 0x08;
    pub const DR0: u32 = 0x0C;
    pub const DR1: u32 = 0x10;
    pub const DR2: u32 = 0x14;
    pub const DR3: u32 = 0x18;
    pub const IR: u32 = 0x1C;
}

// LED_CR, section 16.3.1.
pub const LEDON: u32 = 1 << 0;
pub const LED_COM_SEL: u32 = 0b11 << 1;
pub const IE: u32 = 1 << 3;
pub const EHS: u32 = 1 << 12;

/// FLAG in LED_IR, section 16.3.8.
pub const FLAG: u32 = 1 << 0;

/// The registers of the LED controller, with the reset values of section 16.3.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "PR", offset: reg::PR, reset: Some(0) },
    ModelledRegister { name: "TR", offset: reg::TR, reset: Some(0) },
    ModelledRegister { name: "DR0", offset: reg::DR0, reset: Some(0) },
    ModelledRegister { name: "DR1", offset: reg::DR1, reset: Some(0) },
    ModelledRegister { name: "DR2", offset: reg::DR2, reset: Some(0) },
    ModelledRegister { name: "DR3", offset: reg::DR3, reset: Some(0) },
    ModelledRegister { name: "IR", offset: reg::IR, reset: Some(0) },
];

const COMS: [&str; 4] = ["COM0", "COM1", "COM2", "COM3"];
/// In the order of the bits of LED_DRx.
const SEGMENTS: [&str; 8] =
    ["DATA_A", "DATA_B", "DATA_C", "DATA_D", "DATA_E", "DATA_F", "DATA_G", "DATA_DP"];

/// What EHS makes stronger: "Cooperate with GPIO_OSPEEDR of LED IO (PA15, PB3,
/// PB4, PB5)", for "all IO pins selected as COM ports" (section 16.3.1).
pub const STRENGTHS: &[Strength] = &[Strength {
    signal: "LED_EHS",
    pads: Pads::Carrying(&["LED_COM0", "LED_COM1", "LED_COM2", "LED_COM3"]),
    kinds: &["COM_L_20mA", "COM_L_40mA", "COM_L_60mA", "COM_L_80mA"],
}];

/// The signals of the LED controller on the pins.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("COM0", Direction::Out),
    ("COM1", Direction::Out),
    ("COM2", Direction::Out),
    ("COM3", Direction::Out),
    ("DATA_A", Direction::Out),
    ("DATA_B", Direction::Out),
    ("DATA_C", Direction::Out),
    ("DATA_D", Direction::Out),
    ("DATA_E", Direction::Out),
    ("DATA_F", Direction::Out),
    ("DATA_G", Direction::Out),
    ("DATA_DP", Direction::Out),
];

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// Add the LED controller, with its signals `<name>_COM0` and so on.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else {
        panic!("the LED controller has one interrupt")
    };
    let mut driver = |signal: &str| {
        let net = cx.signal(&format!("{name}_{signal}"));
        cx.sim.add_driver(net, INTERNAL)
    };
    let outputs = Outputs {
        coms: COMS.map(&mut driver),
        segments: SEGMENTS.map(&mut driver),
        ehs: driver("EHS"),
    };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        outputs: Arc::new(outputs),
        cr: 0,
        pr: 0,
        tr: 0,
        data: [0; 4],
        flag: false,
        raised_at: 0,
        starts: 0,
        lit: None,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

struct Outputs {
    coms: [DriverId; 4],
    segments: [DriverId; 8],
    /// The signal of [`STRENGTHS`].
    ehs: DriverId,
}

/// Scan the digits while LEDON is set.
async fn behaviour(cx: Cx<Regs>) {
    cx.access(|regs, bus| regs.show(bus));
    loop {
        let Some(scan) = cx.access(|regs, bus| regs.scan(bus)) else {
            cx.written().await;
            continue;
        };
        let mut at = cx.now();
        for digit in (0..scan.digits).cycle() {
            cx.access(|regs, bus| regs.light(Some(digit), bus));
            at += scan.lit;
            if !scan.lasts_until(at, &cx).await {
                break;
            }
            cx.access(|regs, bus| {
                (regs.flag, regs.raised_at) = (true, bus.cycle);
                regs.light(None, bus);
            });
            at += scan.dark;
            if !scan.lasts_until(at, &cx).await {
                break;
            }
        }
    }
}

/// What the registers have the controller do from one LEDON on.
struct Scan {
    /// [`Regs::starts`] as it began.
    starts: u64,
    digits: usize,
    /// T1 and T2, in cycles of HCLK.
    lit: u64,
    dark: u64,
}

impl Scan {
    /// Wait until `cycle`. False if LEDON was cleared before.
    async fn lasts_until(&self, cycle: u64, cx: &Cx<Regs>) -> bool {
        loop {
            if cx.regs(|regs| regs.cr & LEDON == 0 || regs.starts != self.starts) {
                return false;
            }
            if cx.now() >= cycle {
                return true;
            }
            first([cx.until(cycle), cx.written()]).await;
        }
    }
}

/// The registers, and the digit that is lit.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    outputs: Arc<Outputs>,
    cr: u32,
    pr: u32,
    tr: u32,
    data: [u32; 4],
    flag: bool,
    /// The cycle at which FLAG last rose. It requests the interrupt from the
    /// next.
    raised_at: u64,
    /// Counts LEDON being set, so that a scan can tell its own.
    starts: u64,
    lit: Option<usize>,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Regs {
    /// The scan that LEDON starts, unless T2 is 0.
    fn scan(&self, cx: &BusCx) -> Option<Scan> {
        let (lit, dark) = (u64::from(self.tr & 0xFF), u64::from(self.tr >> 8));
        if self.cr & LEDON == 0 || dark == 0 {
            return None;
        }
        let period = cx.shared::<Shared>().clocks.apb_divider() * u64::from(self.pr + 1);
        Some(Scan {
            starts: self.starts,
            digits: ((self.cr & LED_COM_SEL) >> 1) as usize + 1,
            lit: lit * period,
            dark: dark * period,
        })
    }

    fn light(&mut self, digit: Option<usize>, cx: &mut BusCx) {
        self.lit = digit;
        self.show(cx);
    }

    /// Drive the outputs for the digit that is lit, and the signal of EHS.
    fn show(&self, cx: &mut BusCx) {
        let drive = |high: bool| if high { Drive::High } else { Drive::Low };
        cx.drive(self.outputs.ehs, drive(self.cr & EHS != 0));
        for (index, &com) in self.outputs.coms.iter().enumerate() {
            cx.drive(com, drive(self.lit != Some(index)));
        }
        let data = self.lit.map_or(0, |digit| self.data[digit]);
        for (bit, &segment) in self.outputs.segments.iter().enumerate() {
            cx.drive(segment, drive(data >> bit & 1 != 0));
        }
    }

    /// What closing the gate does to the controller.
    fn hold(&self, cx: &BusCx) -> Hold {
        if self.scan(cx).is_none() {
            Hold::Idle
        } else if cx.shared::<Shared>().clocks.apb_divider() > 1 {
            Hold::Unstoppable(
                "stopping the clock of an LED controller that scans, with an APB prescaler above 1",
            )
        } else {
            Hold::Working("an LED controller")
        }
    }

    fn write_cr(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let changed = self.cr ^ value;
        if self.cr & value & LEDON != 0 && changed & LED_COM_SEL != 0 {
            return refused("a change of LED_CR's LED_COM_SEL while LEDON is set");
        }
        if changed & value & LEDON != 0 {
            if self.tr & 0xFF == 0 && self.tr >> 8 != 0 {
                return refused("LEDON with LED_TR's T1 at 0");
            }
            self.starts += 1;
        }
        self.cr = value;
        if changed & LEDON != 0 {
            let hold = self.hold(cx);
            let shared = cx.shared_mut::<Shared>();
            shared.gates.set_hold(self.gate, hold);
            shared.clocks.hold_pclk(value & LEDON != 0);
            self.light(None, cx);
        } else {
            self.show(cx);
        }
        Ok(())
    }

    /// The offset of the register that an access is to.
    fn check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the LED controller with its clock disabled in RCC_APBENR2");
        }
        if size != Size::Word {
            return refused("an access to the LED controller narrower than a word");
        }
        Ok(addr - self.base)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(match self.check(addr, size, cx)? {
            reg::CR => self.cr,
            reg::PR => self.pr,
            reg::TR => self.tr,
            offset @ (reg::DR0 | reg::DR1 | reg::DR2 | reg::DR3) => {
                self.data[((offset - reg::DR0) / 4) as usize]
            }
            reg::IR => u32::from(self.flag),
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.check(addr, size, cx)?;
        let bits = match offset {
            reg::CR => EHS | IE | LED_COM_SEL | LEDON,
            reg::TR => 0xFFFF,
            reg::PR | reg::DR0 | reg::DR1 | reg::DR2 | reg::DR3 => 0xFF,
            reg::IR => FLAG,
            offset => return Err(self.names.no_model(offset)),
        };
        if value & !bits != 0 {
            return refused("a reserved bit of an LED controller register");
        }
        let on = self.cr & LEDON != 0;
        match offset {
            reg::CR => self.write_cr(value, cx)?,
            reg::PR if on && value != self.pr => {
                return refused("a change of LED_PR while LEDON is set");
            }
            reg::PR => self.pr = value,
            reg::TR if on && value != self.tr => {
                return refused("a change of LED_TR while LEDON is set");
            }
            reg::TR => self.tr = value,
            reg::IR => self.flag &= value & FLAG == 0,
            _ => {
                self.data[((offset - reg::DR0) / 4) as usize] = value;
                self.show(cx);
            }
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = self.flag && self.cr & IE != 0 && self.raised_at < cycle;
        if requested { 1 << self.irq } else { 0 }
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        shared.gates.set_hold(self.gate, Hold::Idle);
        if self.cr & LEDON != 0 {
            shared.clocks.hold_pclk(false);
        }
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
