//! The PY32L090's SYSCFG: PY32L090 Reference Manual (Chinese) V0.2 section 8.1.
//!
//! MEM_MODE, CLL and PVDL do what they do on the PY32F030 (see
//! [`crate::syscfg`]), and SYSCFG_CFGR3 and SYSCFG_CFGR4 what they do on the
//! PY32F040 (see [`crate::syscfg::f040`]). PVDL has the voltage detector break
//! the PWM timer too.
//!
//! SYSCFG_SWPR protects pages of 1 KB of the SRAM from writes, until a system
//! reset (section 8.1.16). No document says what a write to such a page does,
//! so it is a fault. SYSCFG_SCSR selects what a parity error of the SRAM does,
//! and SPL and ECCL of SYSCFG_CFGR2 connect those of the SRAM and of the flash
//! to the breaks. The model keeps the bits, and has no such errors. Stop mode
//! with PERR_RSTEN set is a finding, by section 2 of Puya's application note
//! AN1112 V1.1.
//!
//! PB_EHS in SYSCFG_LEDCFG has PB2 to PB9 sink up to 120 mA, as far as
//! GPIOx_OSPEEDR lets them (PY32L090 Datasheet V1.4 table 5-31). The bits that
//! make a pin one for I2C and those of the noise filters are kept. PA_ANA2EN to
//! PD_ANA2EN connect a pad to the comparators and the op-amp, on the signals of
//! [`analog2_of`].
//!
//! Not modelled, and a fault: the constant current of PB2 to PB15, PC0 and PC1
//! (SEGIS_EN, PB_ENSEG and PC_ENSEG), GPIO_AHB_SEL, which moves the core's
//! accesses to the ports from its I/O port to the AHB, a change of an enabled
//! channel's request, reserved bits, and a reset by RCC_APBRSTR2 with a bit set
//! that only a system reset clears.

use std::iter;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, Guard, MemoryMapped, MemoryRequest, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::apb::Word;
use microsim_stm32::gate::Gate;
use microsim_stm32::strength::{Pads, Strength};
use microsim_stm32::timer::internal_break_of;
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
};

use super::f040::analog2_of;
use super::{MEM_MODE, Mapping, Output, PVD_LOCK, clock_check, refuse, route};
use crate::dma;
use crate::rcc::css::FAILURE;

pub mod reg {
    pub const CFGR1: u32 = 0x00;
    pub const CFGR2: u32 = 0x04;
    pub const CFGR3: u32 = 0x08;
    pub const CFGR4: u32 = 0x0C;
    /// PA_ENS, which PB_ENS, PC_ENS and PD_ENS follow.
    pub const PA_ENS: u32 = 0x20;
    pub const PD_ENS: u32 = 0x2C;
    pub const IOCFG: u32 = 0x38;
    pub const LEDCFG: u32 = 0x3C;
    /// PA_ANA2EN, which PB_ANA2EN, PC_ANA2EN and PD_ANA2EN follow.
    pub const PA_ANA2EN: u32 = 0x40;
    pub const PD_ANA2EN: u32 = 0x4C;
    pub const SCSR: u32 = 0x70;
    pub const SWPR: u32 = 0x74;
}

// Section 8.1.1.
const GPIO_AHB_SEL: u32 = 1 << 24;
/// CLL, SPL, PVDL and ECCL of SYSCFG_CFGR2, section 8.1.2. Software sets them,
/// and a system reset clears them.
const LOCKS: u32 = 0b1111;
/// SYSCFG_CFGR3 and SYSCFG_CFGR4 after reset, sections 8.1.3 and 8.1.4.
const REQUESTS: [u32; 2] = [0x3F3F_3F3F, 0x003F_3F3F];
/// PA_EIIC, PB_EIIC, PD_EIIC_10, PD_EIIC_11, PC_EIIC and the bits of PD_EIIC
/// for PD6 and PD7: section 8.1.9.
const IOCFG_BITS: u32 = 0x0DFF_FF0F;
// Section 8.1.10.
const PB_EHS: u32 = 0xFF << 8;
const CONSTANT_CURRENT: u32 = 0xFFFF_0000 | 0xF;
/// The bits of PA_ANA2EN to PD_ANA2EN, sections 8.1.11 to 8.1.14.
const ANALOG2: [u32; 4] = [0xFFFF, 0xFFFF, 0xFFFF, 0x3FFF];
// Section 8.1.15.
const PERR_RSTEN: u32 = 1 << 0;
const SPF: u32 = 1 << 8;
/// The bytes of a page of SYSCFG_SWPR, section 8.1.16.
const PAGE: u32 = 1 << 10;

/// The timers with a break, section 8.1.2.
const BREAKS: [&str; 5] = ["TIM1", "TIM15", "TIM16", "TIM17", "PWM"];

/// The registers of the PY32L090's SYSCFG.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CFGR1", offset: reg::CFGR1, reset: None },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
    ModelledRegister { name: "CFGR3", offset: reg::CFGR3, reset: Some(REQUESTS[0]) },
    ModelledRegister { name: "CFGR4", offset: reg::CFGR4, reset: Some(REQUESTS[1]) },
    ModelledRegister { name: "PA_ENS", offset: reg::PA_ENS, reset: Some(0) },
    ModelledRegister { name: "PB_ENS", offset: 0x24, reset: Some(0) },
    ModelledRegister { name: "PC_ENS", offset: 0x28, reset: Some(0) },
    ModelledRegister { name: "PD_ENS", offset: reg::PD_ENS, reset: Some(0) },
    ModelledRegister { name: "IOCFG", offset: reg::IOCFG, reset: Some(0) },
    ModelledRegister { name: "LEDCFG", offset: reg::LEDCFG, reset: Some(0) },
    ModelledRegister { name: "PA_ANA2EN", offset: reg::PA_ANA2EN, reset: Some(0) },
    ModelledRegister { name: "PB_ANA2EN", offset: 0x44, reset: Some(0) },
    ModelledRegister { name: "PC_ANA2EN", offset: 0x48, reset: Some(0) },
    ModelledRegister { name: "PD_ANA2EN", offset: reg::PD_ANA2EN, reset: Some(0) },
    ModelledRegister { name: "SCSR", offset: reg::SCSR, reset: Some(0) },
    ModelledRegister { name: "SWPR", offset: reg::SWPR, reset: Some(0) },
];

/// The outputs that PB_EHS selects, by GPIOx_OSPEEDR.
pub const STRENGTHS: &[Strength] = &[
    ehs("SYSCFG_PB2_EHS", "PB2"),
    ehs("SYSCFG_PB3_EHS", "PB3"),
    ehs("SYSCFG_PB4_EHS", "PB4"),
    ehs("SYSCFG_PB5_EHS", "PB5"),
    ehs("SYSCFG_PB6_EHS", "PB6"),
    ehs("SYSCFG_PB7_EHS", "PB7"),
    ehs("SYSCFG_PB8_EHS", "PB8"),
    ehs("SYSCFG_PB9_EHS", "PB9"),
];

const fn ehs(signal: &'static str, pad: &'static str) -> Strength {
    let kinds = &["COM_L_EHS_0", "COM_L_EHS_1", "COM_L_EHS_2", "COM_L_EHS_3"];
    Strength { signal, pads: Pads::Named(pad), kinds }
}

#[derive(Clone)]
struct Syscfg {
    base: u32,
    names: Names,
    gate: Gate,
    mapping: Mapping,
    /// Where the SRAM starts.
    ram: u32,
    cfgr2: u32,
    /// SYSCFG_CFGR3 and SYSCFG_CFGR4.
    requests: [u32; 2],
    /// PA_ENS to PD_ENS.
    filters: [u32; 4],
    iocfg: u32,
    ledcfg: u32,
    /// PA_ANA2EN to PD_ANA2EN.
    analog2: [u32; 4],
    scsr: u32,
    swpr: u32,
    /// The output of the voltage detector.
    detector: NetId,
    /// A clock failure, a break of each timer whatever SYSCFG_CFGR2 has.
    failure: NetId,
    /// The internal breaks of [`BREAKS`].
    breaks: Vec<Output>,
    /// The signals of [`STRENGTHS`].
    strengths: Vec<Output>,
    /// Those of [`analog2_of`], by the port's place and the pin.
    connections: Vec<(usize, usize, Output)>,
}

/// Add SYSCFG.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let mut connections = Vec::new();
    for ((index, port), bits) in ('A'..='D').enumerate().zip(ANALOG2) {
        for pin in (0..16).filter(|pin| bits >> pin & 1 != 0) {
            connections.push((index, pin, Output::new(&analog2_of(port, pin), cx)));
        }
    }
    let syscfg = Syscfg {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        mapping: Mapping::new(chip),
        ram: chip.ram.0,
        cfgr2: 0,
        requests: REQUESTS,
        filters: [0; 4],
        iocfg: 0,
        ledcfg: 0,
        analog2: [0; 4],
        scsr: 0,
        swpr: 0,
        detector: cx.signal("PVD_OUT"),
        failure: cx.signal(FAILURE),
        breaks: BREAKS.iter().map(|timer| Output::new(&internal_break_of(timer), cx)).collect(),
        strengths: STRENGTHS.iter().map(|strength| Output::new(strength.signal, cx)).collect(),
        connections,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(syscfg, behaviour));
}

/// Drive the signals of the registers, again when one or a source of the breaks
/// changes.
async fn behaviour(cx: Cx<Syscfg>) {
    // A system reset ends the protection.
    cx.access(|syscfg, bus| syscfg.protect(bus));
    loop {
        let [detector, failure] = cx.access(|syscfg, bus| {
            syscfg.drive(bus);
            [syscfg.detector, syscfg.failure]
        });
        first([cx.written(), cx.changed(detector), cx.changed(failure)]).await;
    }
}

impl Syscfg {
    fn drive(&mut self, cx: &mut BusCx) {
        let level = |high| if high { Drive::High } else { Drive::Low };
        let is_high = |net| cx.nets.level(net) == Level::High;
        let detected = self.cfgr2 & PVD_LOCK != 0 && is_high(self.detector);
        let breaks = detected || is_high(self.failure);
        for output in &mut self.breaks {
            output.set(level(breaks), cx);
        }
        for (bit, output) in (8..).zip(&mut self.strengths) {
            output.set(level(self.ledcfg >> bit & 1 != 0), cx);
        }
        for (port, pin, output) in &mut self.connections {
            output.set(level(self.analog2[*port] >> *pin & 1 != 0), cx);
        }
    }

    /// Have the SRAM take no writes to the pages that SYSCFG_SWPR protects.
    fn protect(&self, cx: &mut BusCx) {
        let pages = (0..32).filter(|page| self.swpr >> page & 1 != 0);
        let page = |page: u32| (self.ram + page * PAGE, self.ram + (page + 1) * PAGE - 1);
        let read_only: Vec<_> = pages.map(page).collect();
        let guard = (!read_only.is_empty()).then_some(Guard {
            private: None,
            own_code: false,
            read_only,
            what: "a write to a page of the SRAM that SYSCFG_SWPR protects",
        });
        cx.memory(MemoryRequest::Guard { addr: self.ram, guard });
    }

    /// Write SYSCFG_CFGR3, `index` 0, or SYSCFG_CFGR4, 1.
    fn requests_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let what = "a reserved bit of SYSCFG_CFGR3 or SYSCFG_CFGR4";
        refuse(value & !REQUESTS[index] != 0, what)?;
        let mut requests = [None; 4];
        let channels = [4, 3][index];
        for (request, number) in iter::zip(&mut requests, value.to_le_bytes()).take(channels) {
            let what = "a reserved DMA request in SYSCFG_CFGR3 or SYSCFG_CFGR4";
            *request = dma::l090_request(number.into())
                .map_err(|()| PeripheralFault::Unmodelled { what })?;
        }
        let what = "a change of a DMA channel's request in SYSCFG_CFGR3 or SYSCFG_CFGR4 while it \
                    is enabled";
        route(4 * index, &requests[..channels], what, cx)?;
        self.requests[index] = value;
        Ok(())
    }

    fn register(&self, offset: u32, cx: &BusCx) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CFGR1 => self.mapping.mode(cx),
            reg::CFGR2 => self.cfgr2,
            reg::CFGR3 => self.requests[0],
            reg::CFGR4 => self.requests[1],
            reg::PA_ENS..=reg::PD_ENS => self.filters[((offset - reg::PA_ENS) / 4) as usize],
            reg::IOCFG => self.iocfg,
            reg::LEDCFG => self.ledcfg,
            reg::PA_ANA2EN..=reg::PD_ANA2EN => {
                self.analog2[((offset - reg::PA_ANA2EN) / 4) as usize]
            }
            reg::SCSR => self.scsr,
            reg::SWPR => self.swpr,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::CFGR1 => {
                let what = "the ports on the AHB (SYSCFG_CFGR1 GPIO_AHB_SEL)";
                refuse(value & GPIO_AHB_SEL != 0, what)?;
                refuse(value & !MEM_MODE != 0, "a reserved bit of SYSCFG_CFGR1")?;
                self.mapping.select(value, cx)?;
            }
            reg::CFGR2 => {
                refuse(value & !LOCKS != 0, "a reserved bit of SYSCFG_CFGR2")?;
                self.cfgr2 |= value;
                if self.cfgr2 & PVD_LOCK != 0 {
                    cx.shared_mut::<Shared>().detector_locked = true;
                }
            }
            reg::CFGR3 => self.requests_write(0, value, cx)?,
            reg::CFGR4 => self.requests_write(1, value, cx)?,
            reg::PA_ENS..=reg::PD_ENS => {
                refuse(value >> 16 != 0, "a reserved bit of SYSCFG's PA_ENS to PD_ENS")?;
                self.filters[((offset - reg::PA_ENS) / 4) as usize] = value;
            }
            reg::IOCFG => {
                refuse(value & !IOCFG_BITS != 0, "a reserved bit of SYSCFG_IOCFG")?;
                self.iocfg = value;
            }
            reg::LEDCFG => {
                let what = "the constant current of the pins for LEDs (SYSCFG_LEDCFG SEGIS_EN, \
                            PB_ENSEG, PC_ENSEG)";
                refuse(value & CONSTANT_CURRENT != 0, what)?;
                refuse(value & !PB_EHS != 0, "a reserved bit of SYSCFG_LEDCFG")?;
                self.ledcfg = value;
            }
            reg::PA_ANA2EN..=reg::PD_ANA2EN => {
                let port = ((offset - reg::PA_ANA2EN) / 4) as usize;
                let what = "a reserved bit of SYSCFG's PA_ANA2EN to PD_ANA2EN";
                refuse(value & !ANALOG2[port] != 0, what)?;
                self.analog2[port] = value;
            }
            reg::SCSR => {
                refuse(value & !(PERR_RSTEN | SPF) != 0, "a reserved bit of SYSCFG_SCSR")?;
                self.scsr = value & PERR_RSTEN;
            }
            reg::SWPR => {
                self.swpr |= value;
                self.protect(cx);
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl MemoryMapped for Syscfg {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        clock_check(self.gate, cx)?;
        let word = Word::of(addr, size);
        Ok(word.read(self.register(word.addr - self.base, cx)?))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        clock_check(self.gate, cx)?;
        let word = Word::of(addr, size);
        self.register_write(word.addr - self.base, word.written(value), cx)
    }
}

impl Registers for Syscfg {
    /// AN1112 V1.1 section 2: a parity error must not reset the chip in Stop
    /// mode.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let stops = mode.is_some() && cx.shared::<Shared>().standby.is_none();
        if self.scsr & PERR_RSTEN != 0 && stops {
            let by = "Stop mode with SYSCFG_SCSR's PERR_RSTEN set (AN1112 section 2)";
            cx.report(Finding::erratum(cx.time(), by));
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let what = "a reset by RCC_APBRSTR2 of SYSCFG with a bit of SYSCFG_CFGR2 or SYSCFG_SWPR \
                    set, which a system reset clears";
        refuse(self.cfgr2 != 0 || self.swpr != 0, what)?;
        for (index, value) in REQUESTS.into_iter().enumerate() {
            self.requests_write(index, value, cx)?;
        }
        self.mapping.reset(cx);
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
