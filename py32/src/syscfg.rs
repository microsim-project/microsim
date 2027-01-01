//! The system configuration controller, SYSCFG: PY32F030 Reference Manual V1.6
//! section 10.1.
//!
//! The I2Cx_ANF bits of SYSCFG_CFGR1 switch on the analog filters of the I2C's
//! pins. The nets have no glitches of their own for a filter to take away, so
//! the model keeps the bits and they change nothing. LOCKUP_LOCK connects the
//! core's LOCKUP to the timers' break inputs. A lockup ends the run with a
//! fault in the model, so the break never comes into play, and the bit is kept.
//! Software sets it and only a reset clears it (section 10.1.2).
//!
//! MEM_MODE selects the memory that shows at address 0, where the core has its
//! vectors: the main flash or the SRAM. After reset it is the one that the chip
//! booted from (see [`crate::gpio`]). The system memory has no model.
//!
//! SYSCFG_CFGR2 selects the internal break sources of TIM1, TIM16 and TIM17:
//! the output of either comparator, and with PVD_LOCK that of the voltage
//! detector for all three. SYSCFG drives each timer's `<TIMx>_BRK_ACTH` high
//! while a source of its own is. PVD_LOCK also has PWR keep PVDE as it is,
//! until a system reset (section 10.1.2). It also selects the source of TIM1's
//! ETR: the pin, a comparator's output or that of the ADC's analog watchdog,
//! which SYSCFG passes on as `TIM1_ETR_SRC`.
//!
//! A byte or half-word access is the word that the AHB-to-APB bridge makes of
//! it (section 11.3.4, see [`microsim_stm32::apb`]).
//!
//! SYSCFG_CFGR3 picks the request that each DMA channel serves (see
//! [`crate::dma`]). A channel keeps its request while it is enabled. The
//! DMAx_ACKLVL bits speed up the DMA's "response", without a word on what that
//! is or by how much, so the model keeps them and they change nothing.
// TODO: measure on hardware what DMAx_ACKLVL changes.
//!
//! The PY32F002B has no DMA. In the place of SYSCFG_CFGR3 is GPIO_ENS, which
//! switches the noise filters of its pins (PY32F002B Reference Manual V1.0
//! section 10.1.3). The model keeps its bits as it does the I2Cx_ANF. The Fm+
//! bits of SYSCFG_CFGR1 are a fault, as no document says what the pins drive
//! with them.
// TODO: measure on hardware what the PY32F002B's pins drive in Fast-mode Plus.
//!
//! In the place of the Fm+ bits, the PY32F002B-C has the analog filters of the
//! same pins, I2C_Pxy_EIIC (PY32F002B-C Reference Manual V1.0 section 10.1.1),
//! which the model keeps too. That chip can also give TIM1 a comparator's
//! output for its channel 1, TIM1_IC1_SRC, and to clear OCxREF,
//! COMPx_OCREF_CLR_TIM1. SYSCFG passes the first on as `TIM1_CH1_SRC`, and
//! drives `TIM1_OCREF_CLR` high while a comparator that is connected to it is.
//!
//! The PY32F002B has no system memory. The model takes its Load Flash for what
//! MEM_MODE's 01 selects, and only if the chip booted from it.
// TODO: check on hardware what MEM_MODE reads after that, and what 01 shows
// after another boot.
//!
//! The PY32F040's has other registers: see [`f040`]. So has the PY32L090's: see
//! [`l090`].
//!
//! Not modelled, and a fault: the system memory at address 0, reserved bits and
//! requests, and a reset by RCC_APBRSTR2 with PVD_LOCK set, of which no section
//! says whether it ends the lock.

use std::iter;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_stm32::apb::Word;
use microsim_stm32::gate::Gate;
use microsim_stm32::timer::{
    clear_input_of, external_trigger_of, internal_break_of, selected_input_of,
};
use microsim_stm32::{
    BootMemory, Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
    input_signal,
};

use crate::dma;
use crate::rcc::css::FAILURE;

pub mod f040;
pub mod l090;

pub mod reg {
    pub const CFGR1: u32 = 0x00;
    pub const CFGR2: u32 = 0x18;
    pub const CFGR3: u32 = 0x1C;
    /// The PY32F002B's, which has no SYSCFG_CFGR3.
    pub const GPIO_ENS: u32 = CFGR3;
}

// SYSCFG_CFGR1.
const MEM_MODE: u32 = 0b11;
/// I2C_PA2_ANF to I2C_PF1_ANF.
const ANF: u32 = 0x1FFF << 18;
/// I2C_PA2_FMP, I2C_PB3_FMP, I2C_PB4_FMP and I2C_PB6_FMP: PY32F002B Reference
/// Manual V1.0 section 10.1.1.
const FMP: u32 = 0b1111 << 16;
/// I2C_PA2_EIIC, I2C_PB3_EIIC, I2C_PB4_EIIC and I2C_PB6_EIIC: PY32F002B-C
/// Reference Manual V1.0 section 10.1.1.
const EIIC: u32 = 0b1111 << 16;
/// TIM1_IC1_SRC, and COMP1_OCREF_CLR_TIM1 and COMP2_OCREF_CLR_TIM1: the same.
const IC1_SRC: u32 = 0b11 << 2;
const OCREF_CLR: [u32; 2] = [1 << 4, 1 << 5];
const COMP_TO_TIM1: u32 = IC1_SRC | OCREF_CLR[0] | OCREF_CLR[1];

// SYSCFG_CFGR2.
const LOCKUP_LOCK: u32 = 1 << 0;
const PVD_LOCK: u32 = 1 << 2;
/// COMP1_BRK_TIM1, COMP2_BRK_TIM1, and the same for TIM16 and TIM17.
const COMP_BRK: u32 = 0x3F << 3;
const ETR_SRC_TIM1: u32 = 0b11 << 9;

/// The timers with a break, and the bits that connect the voltage detector,
/// COMP1 and COMP2 to it.
const BREAKS: [(&str, [u32; 3]); 3] = [
    ("TIM1", [PVD_LOCK, 1 << 3, 1 << 4]),
    ("TIM16", [PVD_LOCK, 1 << 5, 1 << 6]),
    ("TIM17", [PVD_LOCK, 1 << 7, 1 << 8]),
];

// SYSCFG_CFGR3, for DMA channel 1. The others' are 8 bits further up each.
const DMA_MAP: u32 = 0x1F;
const DMA_ACKLVL: u32 = 1 << 5;

/// PA_ENS, PB_ENS and PC_ENS of GPIO_ENS: PY32F002B Reference Manual V1.0
/// section 10.1.3.
const ENS: u32 = 0x3_FFFF;

/// The registers of SYSCFG. SYSCFG_CFGR1 resets to the boot mode's MEM_MODE.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CFGR1", offset: reg::CFGR1, reset: None },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
    ModelledRegister { name: "CFGR3", offset: reg::CFGR3, reset: Some(0) },
];

/// The registers of SYSCFG on the PY32F002B: PY32F002B Reference Manual V1.0
/// section 10.1.
pub const F002B_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CFGR1", offset: reg::CFGR1, reset: None },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
    ModelledRegister { name: "GPIO_ENS", offset: reg::GPIO_ENS, reset: Some(0) },
];

/// Which filters of its pins a chip's SYSCFG switches.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Pins {
    /// SYSCFG_CFGR1 has [`ANF`], and SYSCFG_CFGR3 is there for the DMA.
    Analog,
    /// The PY32F002B's: SYSCFG_CFGR1 has [`FMP`], and GPIO_ENS is in the place
    /// of SYSCFG_CFGR3.
    Noise,
    /// The PY32F002B-C's: SYSCFG_CFGR1 has [`EIIC`], and GPIO_ENS is there.
    Both,
}

/// A net that SYSCFG drives, and what to so far.
#[derive(Clone)]
pub(crate) struct Output {
    driver: DriverId,
    driven: Option<Drive>,
}

impl Output {
    pub(crate) fn new(signal: &str, cx: &mut Context) -> Self {
        let net = cx.signal(signal);
        Output { driver: cx.sim.driver_add(net, Electrical::PLACEHOLDER), driven: None }
    }

    pub(crate) fn set(&mut self, drive: Drive, cx: &mut BusCx) {
        if self.driven != Some(drive) {
            self.driven = Some(drive);
            cx.drive(self.driver, drive);
        }
    }

    /// Pass on the level of `source`.
    fn follow(&mut self, source: NetId, cx: &mut BusCx) {
        let drive = match cx.nets.level(source) {
            Level::Low => Drive::Low,
            Level::High => Drive::High,
            Level::Floating => Drive::HighZ,
            Level::Unknown | Level::Conflict => Drive::Unknown,
        };
        self.set(drive, cx);
    }
}

/// What the PY32F002B-C's SYSCFG gives TIM1 besides its ETR.
#[derive(Clone)]
struct ToTim1 {
    /// The sources of channel 1 by TIM1_IC1_SRC: the pin, COMP1, COMP2 and the
    /// pin again.
    sources: [NetId; 4],
    input: Output,
    clear: Output,
}

impl ToTim1 {
    fn new(cx: &mut Context) -> Self {
        let pin = input_signal("TIM1_CH1");
        ToTim1 {
            sources: [&pin, "COMP1_OUT", "COMP2_OUT", &pin].map(|signal| cx.signal(signal)),
            input: Output::new(&selected_input_of("TIM1", 1), cx),
            clear: Output::new(&clear_input_of("TIM1"), cx),
        }
    }

    /// The source of channel 1 with SYSCFG_CFGR1 at `cfgr1`.
    fn selected(&self, cfgr1: u32) -> NetId {
        self.sources[((cfgr1 & IC1_SRC) >> 2) as usize]
    }

    fn drive(&mut self, cfgr1: u32, cx: &mut BusCx) {
        self.input.follow(self.selected(cfgr1), cx);
        let comparators = iter::zip(OCREF_CLR, &self.sources[1..]);
        let clears = |(bit, &net)| cfgr1 & bit != 0 && cx.nets.level(net) == Level::High;
        let high = comparators.into_iter().any(clears);
        self.clear.set(if high { Drive::High } else { Drive::Low }, cx);
    }
}

/// MEM_MODE, and the memory that it has address 0 show.
#[derive(Clone)]
struct Mapping {
    /// Where the main flash and the SRAM are.
    memories: [u32; 2],
    /// MEM_MODE as firmware wrote it. Until then it is as the chip booted.
    mode: Option<u32>,
}

impl Mapping {
    fn new(chip: &Description) -> Self {
        Mapping { memories: [chip.flash.0, chip.ram.0], mode: None }
    }

    /// What MEM_MODE reads.
    fn mode(&self, cx: &BusCx) -> u32 {
        self.mode.unwrap_or(match cx.shared::<Shared>().booted_from {
            BootMemory::Flash => 0b00,
            BootMemory::FlashFrom(_) => 0b01,
            BootMemory::Sram => 0b11,
        })
    }

    /// Set MEM_MODE to that of `cfgr1`.
    fn select(&mut self, cfgr1: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        // "X0: Main Flash", "01: System Flash", "11: SRAM".
        let booted_from = cx.shared::<Shared>().booted_from;
        let memory = match (cfgr1 & MEM_MODE, booted_from) {
            (0b01, BootMemory::FlashFrom(_)) => booted_from,
            (0b01, _) => {
                return Err(PeripheralFault::Unmodelled {
                    what: "the system memory at address 0 (SYSCFG_CFGR1 MEM_MODE)",
                });
            }
            (0b11, _) => BootMemory::Sram,
            _ => BootMemory::Flash,
        };
        self.show(memory, cx);
        self.mode = Some(cfgr1 & MEM_MODE);
        Ok(())
    }

    /// Have address 0 show what the chip booted from.
    fn reset(&self, cx: &mut BusCx) {
        self.show(cx.shared::<Shared>().booted_from, cx);
    }

    /// Have address 0 show `memory`.
    fn show(&self, memory: BootMemory, cx: &mut BusCx) {
        cx.shared_mut::<Shared>().at_zero = memory;
        let addr = match memory {
            BootMemory::Flash => self.memories[0],
            BootMemory::FlashFrom(addr) => addr,
            BootMemory::Sram => self.memories[1],
        };
        cx.memory(MemoryRequest::Show { at: 0, addr });
    }
}

#[derive(Clone)]
pub struct Syscfg {
    pins: Pins,
    base: u32,
    names: Names,
    gate: Gate,
    /// The DMA requests that this chip has, one bit each.
    requests: u32,
    /// The outputs of the voltage detector, COMP1 and COMP2.
    sources: [NetId; 3],
    /// A clock failure, a break of each timer whatever SYSCFG_CFGR2 has.
    failure: NetId,
    /// The internal breaks of [`BREAKS`].
    breaks: [Output; 3],
    /// The sources of TIM1's ETR by ETR_SRC_TIM1: the pin, COMP1, COMP2 and the
    /// ADC's watchdog.
    triggers: [NetId; 4],
    /// TIM1's ETR.
    trigger: Output,
    to_tim1: Option<ToTim1>,
    mapping: Mapping,
    /// SYSCFG_CFGR1 but for MEM_MODE.
    cfgr1: u32,
    cfgr2: u32,
    /// SYSCFG_CFGR3, or GPIO_ENS.
    cfgr3: u32,
}

/// Add SYSCFG.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(Pins::Analog, description, chip, cx);
}

/// Add the PY32F002B's SYSCFG, with the bits that [`crate::f002b`] takes away.
pub(crate) fn f002b_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(Pins::Noise, description, chip, cx);
}

/// Add the PY32F002B-C's SYSCFG, with the bits that [`crate::f002b`] takes
/// away.
pub(crate) fn f002b_c_add(
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    add_with(Pins::Both, description, chip, cx);
}

fn add_with(pins: Pins, description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let syscfg = Syscfg {
        pins,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        requests: dma::requests(chip),
        sources: ["PVD_OUT", "COMP1_OUT", "COMP2_OUT"].map(|signal| cx.signal(signal)),
        failure: cx.signal(FAILURE),
        breaks: BREAKS.map(|(timer, _)| Output::new(&internal_break_of(timer), cx)),
        triggers: ["TIM1_ETR", "COMP1_OUT", "COMP2_OUT", "ADC_AWD_OUT"]
            .map(|signal| cx.signal(signal)),
        trigger: Output::new(&external_trigger_of("TIM1"), cx),
        to_tim1: (pins == Pins::Both).then(|| ToTim1::new(cx)),
        mapping: Mapping::new(chip),
        cfgr1: 0,
        cfgr2: 0,
        cfgr3: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(syscfg, behaviour));
}

/// Drive the timers' breaks and TIM1's inputs, again when a register or a
/// source changes.
async fn behaviour(cx: Cx<Syscfg>) {
    loop {
        let (breaks, trigger, input) = cx.access(|syscfg, bus| {
            syscfg.drive_breaks(bus);
            let trigger = syscfg.selected_trigger();
            syscfg.trigger.follow(trigger, bus);
            let cfgr1 = syscfg.cfgr1;
            let input = syscfg.to_tim1.as_mut().map(|to_tim1| {
                to_tim1.drive(cfgr1, bus);
                to_tim1.selected(cfgr1)
            });
            let [detector, comp1, comp2] = syscfg.sources;
            ([detector, comp1, comp2, syscfg.failure], trigger, input)
        });
        let changes = breaks.into_iter().chain([trigger]).chain(input).map(|net| cx.changed(net));
        first(iter::once(cx.written()).chain(changes)).await;
    }
}

fn refuse(refused: bool, what: &'static str) -> Result<(), PeripheralFault> {
    if refused { Err(PeripheralFault::Unmodelled { what }) } else { Ok(()) }
}

/// Have the DMA channels from `first`, 0 for channel 1, serve `requests`.
/// Changing that of an enabled channel is refused as `what`.
fn route(
    first: usize,
    requests: &[Option<u32>],
    what: &'static str,
    cx: &mut BusCx,
) -> Result<(), PeripheralFault> {
    let routes = &mut cx.shared_mut::<Shared>().dma;
    for (x, &request) in (first..).zip(requests) {
        refuse(routes.enabled >> x & 1 != 0 && routes.lines[x] != request, what)?;
    }
    routes.lines[first..first + requests.len()].copy_from_slice(requests);
    Ok(())
}

fn clock_check(gate: Gate, cx: &mut BusCx) -> Result<(), PeripheralFault> {
    refuse(!gate.is_on(cx), "SYSCFG with its clock disabled in RCC")
}

impl Syscfg {
    fn drive_breaks(&mut self, cx: &mut BusCx) {
        let high = self.sources.map(|net| cx.nets.level(net) == Level::High);
        let failed = cx.nets.level(self.failure) == Level::High;
        for ((_, bits), output) in iter::zip(BREAKS, &mut self.breaks) {
            let breaks = iter::zip(bits, high).any(|(bit, high)| high && self.cfgr2 & bit != 0);
            output.set(if breaks || failed { Drive::High } else { Drive::Low }, cx);
        }
    }

    /// The source of TIM1's ETR.
    fn selected_trigger(&self) -> NetId {
        self.triggers[((self.cfgr2 & ETR_SRC_TIM1) >> 9) as usize]
    }

    /// Route the DMA's requests as `value` says.
    fn cfgr3_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let fields = 0x0001_0101 * (DMA_MAP | DMA_ACKLVL);
        refuse(value & !fields != 0, "a reserved bit of SYSCFG_CFGR3")?;
        let requests = [0, 1, 2].map(|x| value >> (8 * x) & DMA_MAP);
        for request in requests {
            refuse(self.requests >> request & 1 == 0, "a reserved DMA request in SYSCFG_CFGR3")?;
        }
        let what = "a change of a DMA channel's request in SYSCFG_CFGR3 while it is enabled";
        route(0, &requests.map(Some), what, cx)?;
        self.cfgr3 = value;
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::CFGR1 => {
                let pins = match self.pins {
                    Pins::Analog => ANF,
                    Pins::Noise => {
                        refuse(value & FMP != 0, "I2C Fast-mode Plus (SYSCFG_CFGR1 I2C_Pxy_FMP)")?;
                        0
                    }
                    Pins::Both => EIIC | COMP_TO_TIM1,
                };
                refuse(value & !(MEM_MODE | pins) != 0, "a reserved bit of SYSCFG_CFGR1")?;
                self.mapping.select(value, cx)?;
                self.cfgr1 = value & !MEM_MODE;
            }
            reg::CFGR2 => {
                refuse(value & (1 << 1 | !0x7FF) != 0, "a reserved bit of SYSCFG_CFGR2")?;
                // "Set by software and cleared by system reset."
                let locks = (self.cfgr2 | value) & (LOCKUP_LOCK | PVD_LOCK);
                self.cfgr2 = value & (COMP_BRK | ETR_SRC_TIM1) | locks;
                if locks & PVD_LOCK != 0 {
                    cx.shared_mut::<Shared>().detector_locked = true;
                }
            }
            reg::GPIO_ENS if self.pins != Pins::Analog => {
                refuse(value & !ENS != 0, "a reserved bit of GPIO_ENS")?;
                self.cfgr3 = value;
            }
            reg::CFGR3 => self.cfgr3_write(value, cx)?,
            _ => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl MemoryMapped for Syscfg {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        clock_check(self.gate, cx)?;
        let word = Word::of(addr, size);
        let value = match word.addr - self.base {
            reg::CFGR1 => self.cfgr1 | self.mapping.mode(cx),
            reg::CFGR2 => self.cfgr2,
            reg::CFGR3 => self.cfgr3,
            offset => return Err(self.names.no_model(offset)),
        };
        Ok(word.read(value))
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
    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        refuse(self.cfgr2 & PVD_LOCK != 0, "a reset by RCC_APBRSTR2 of SYSCFG with PVD_LOCK set")?;
        self.register_write(reg::CFGR3, 0, cx)?;
        self.mapping.reset(cx);
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::peripheral::Reset;
    use microsim_core::sim::Time;
    use microsim_loader::Segment;

    use super::*;
    use crate::py32f030::{Config, Standalone, device};

    const SYSCFG: u32 = 0x4001_0000;
    const FLASH: u32 = 0x0800_0000;
    const SRAM: u32 = 0x2000_0000;

    /// A PY32F030 with SYSCFG clocked.
    fn chip() -> Standalone {
        let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
        mcu.write(0x4002_1040, Size::Word, 1).unwrap(); // RCC_APBENR2: SYSCFG
        mcu
    }

    fn refused(mcu: &mut Standalone, offset: u32, value: u32) -> String {
        mcu.write(SYSCFG + offset, Size::Word, value).unwrap_err().to_string()
    }

    /// Section 10.1.1: I2C_IOx_ANF are bits 30:18, and MEM_MODE "take on the
    /// actual boot mode configuration values", X0 for main flash.
    #[test]
    fn cfgr1_starts_with_main_flash_and_keeps_the_analog_filters() {
        let mut mcu = chip();
        assert_eq!(mcu.read(SYSCFG, Size::Word), Ok(0));
        mcu.write(SYSCFG, Size::Word, ANF | 0b10).unwrap();
        assert_eq!(mcu.read(SYSCFG, Size::Word), Ok(0x7FFC_0002));
    }

    /// Section 10.1.1: MEM_MODE 11 maps the SRAM at 0x0000_0000 and X0 the main
    /// flash. Section 3.5: each is "still accessible from its original memory
    /// space".
    #[test]
    fn mem_mode_selects_the_memory_at_address_0() {
        let mut mcu = chip();
        mcu.load(&[Segment { addr: FLASH, data: vec![1, 2, 3, 4] }]).unwrap();
        mcu.write(SRAM, Size::Word, 0x1234_5678).unwrap();
        for (mode, at_zero) in [(0b11, 0x1234_5678), (0b10, 0x0403_0201), (0b11, 0x1234_5678)] {
            mcu.write(SYSCFG, Size::Word, mode).unwrap();
            assert_eq!(mcu.read(SYSCFG, Size::Word), Ok(mode));
            assert_eq!(mcu.read(0, Size::Word), Ok(at_zero));
            assert_eq!(mcu.read(FLASH, Size::Word), Ok(0x0403_0201));
            assert_eq!(mcu.read(SRAM, Size::Word), Ok(0x1234_5678));
        }
        mcu.write(4, Size::Word, 5).unwrap();
        assert_eq!(mcu.read(SRAM + 4, Size::Word), Ok(5));
        // The SRAM has 8 KB, where the flash has 64.
        assert!(mcu.read(0x2000, Size::Word).is_err());
        assert!(mcu.write(0x2000, Size::Word, 0).is_err());
    }

    /// Section 10.1.1: MEM_MODE takes the boot mode at reset. Main flash is
    /// that here, for a reset by RCC_APBRSTR2 and for one of the chip.
    #[test]
    fn a_reset_maps_the_boot_memory_again() {
        let mut mcu = chip();
        mcu.load(&[Segment { addr: FLASH, data: vec![1, 2, 3, 4] }]).unwrap();
        mcu.write(SYSCFG, Size::Word, 0b11).unwrap();
        for value in [1, 0] {
            mcu.write(0x4002_1030, Size::Word, value).unwrap();
        }
        assert_eq!(mcu.read(SYSCFG, Size::Word), Ok(0));
        assert_eq!(mcu.read(0, Size::Word), Ok(0x0403_0201));
        mcu.write(SYSCFG, Size::Word, 0b11).unwrap();
        mcu.reset(Reset::Software).unwrap();
        while mcu.chip.held_in_reset() {
            _ = mcu.advance_to(mcu.now() + Time::from_us(10));
        }
        assert_eq!(mcu.read(0, Size::Word), Ok(0x0403_0201));
    }

    /// Section 10.1.1: the core takes its vectors from address 0, so from the
    /// SRAM with MEM_MODE at 11.
    #[test]
    fn the_sram_at_address_0_has_the_vectors() {
        const CODE: u32 = SRAM + 0x100;
        let mut mcu = chip();
        mcu.write(SYSCFG, Size::Word, 0b11).unwrap();
        // The vector of PendSV, exception 14, and `mov sp, r2`, `str r1, [r0]`
        // and `b .`, with another `b .` as its handler.
        mcu.write(SRAM + 14 * 4, Size::Word, CODE + 0x11).unwrap();
        mcu.write(CODE, Size::Word, 0x6001_4695).unwrap();
        mcu.write(CODE + 4, Size::Word, 0xE7FE).unwrap();
        mcu.write(CODE + 0x10, Size::Word, 0xE7FE).unwrap();
        mcu.cpu.pc = CODE;
        // ICSR's PENDSVSET.
        (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2]) = (0xE000_ED04, 1 << 28, SRAM + 0x1000);
        mcu.advance_to(mcu.now() + Time::from_us(20)).unwrap();
        assert_eq!(mcu.cpu.pc, CODE + 0x10);
    }

    /// Section 10.1.2, LOCKUP_LOCK: "Set by software and cleared by system
    /// reset."
    #[test]
    fn software_sets_lockup_lock_and_cannot_clear_it() {
        let mut mcu = chip();
        for value in [LOCKUP_LOCK, 0] {
            mcu.write(SYSCFG + reg::CFGR2, Size::Word, value).unwrap();
            assert_eq!(mcu.read(SYSCFG + reg::CFGR2, Size::Word), Ok(LOCKUP_LOCK));
        }
    }

    /// Section 10.1.2: COMPx_BRK_TIMx and ETR_SRC_TIM1 are plain bits.
    #[test]
    fn software_sets_and_clears_the_comparators_breaks_and_the_etr_source() {
        let mut mcu = chip();
        for value in [COMP_BRK | ETR_SRC_TIM1, 0] {
            mcu.write(SYSCFG + reg::CFGR2, Size::Word, value).unwrap();
            assert_eq!(mcu.read(SYSCFG + reg::CFGR2, Size::Word), Ok(value));
        }
    }

    /// Section 10.1.2, PVD_LOCK: "Set by software and cleared by system reset",
    /// and "The PVDE bit is read only".
    #[test]
    fn pvd_lock_keeps_the_voltage_detector_as_it_is_until_a_system_reset() {
        const PWR_CR2: u32 = 0x4000_7004;
        for pvde in [0, 1] {
            let mut mcu = chip();
            mcu.volts_set(3.3);
            let clock_pwr = |mcu: &mut Standalone| mcu.write(0x4002_103C, Size::Word, 1 << 28);
            clock_pwr(&mut mcu).unwrap();
            mcu.write(PWR_CR2, Size::Word, pvde).unwrap();
            for value in [PVD_LOCK, 0] {
                mcu.write(SYSCFG + reg::CFGR2, Size::Word, value).unwrap();
                assert_eq!(mcu.read(SYSCFG + reg::CFGR2, Size::Word), Ok(PVD_LOCK));
            }
            mcu.write(PWR_CR2, Size::Word, 0b011 << 4 | (1 - pvde)).unwrap();
            assert_eq!(mcu.read(PWR_CR2, Size::Word), Ok(0b011 << 4 | pvde));
            mcu.reset(Reset::Software).unwrap();
            while mcu.chip.held_in_reset() {
                _ = mcu.advance_to(mcu.now() + Time::from_us(10));
            }
            clock_pwr(&mut mcu).unwrap();
            mcu.write(PWR_CR2, Size::Word, 1 - pvde).unwrap();
            assert_eq!(mcu.read(PWR_CR2, Size::Word), Ok(1 - pvde));
        }
    }

    /// No section says whether RCC_APBRSTR2's SYSCFGRST ends the lock.
    #[test]
    fn a_reset_by_rcc_under_pvd_lock_is_refused() {
        let mut mcu = chip();
        mcu.write(SYSCFG + reg::CFGR2, Size::Word, PVD_LOCK).unwrap();
        mcu.write(0x4002_1030, Size::Word, 1).unwrap();
        let later = mcu.now() + Time::from_us(1);
        let text = mcu.advance_to(later).unwrap_err().to_string();
        assert!(text.contains("SYSCFG with PVD_LOCK set"), "{text}");
    }

    /// Section 10.1.3: DMAx_MAP and DMAx_ACKLVL for three channels.
    #[test]
    fn cfgr3_keeps_the_requests_and_the_response_speed() {
        let mut mcu = chip();
        assert_eq!(mcu.read(SYSCFG + reg::CFGR3, Size::Word), Ok(0));
        mcu.write(SYSCFG + reg::CFGR3, Size::Word, 0x3B_0625).unwrap();
        assert_eq!(mcu.read(SYSCFG + reg::CFGR3, Size::Word), Ok(0x3B_0625));
    }

    /// Sections 10.1.1 to 10.1.3: what has no model is refused by name.
    #[test]
    fn what_is_not_modelled_is_refused() {
        for (offset, value, what) in [
            (reg::CFGR1, 0b01, "MEM_MODE"),
            (reg::CFGR1, 1 << 17, "reserved bit of SYSCFG_CFGR1"),
            (reg::CFGR2, 1 << 1, "reserved bit of SYSCFG_CFGR2"),
            (reg::CFGR3, 0b10111, "reserved DMA request"),
            (reg::CFGR3, 0b11100 << 16, "reserved DMA request"),
            (reg::CFGR3, 1 << 6, "reserved bit of SYSCFG_CFGR3"),
        ] {
            let text = refused(&mut chip(), offset, value);
            assert!(text.contains(what), "{text}");
        }
    }

    /// Section 8.6.16: SYSCFGEN gates its clock.
    #[test]
    fn syscfg_without_its_clock_is_a_fault() {
        let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
        assert!(refused(&mut mcu, reg::CFGR1, 0).contains("clock disabled"));
    }
}
