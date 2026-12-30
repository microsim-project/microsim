//! The PY32F040's SYSCFG: PY32F040 Reference Manual V0.2 section 10.1.
//!
//! MEM_MODE and PVD_LOCK do what they do on the PY32F030, and LOCKUP_LOCK and
//! the bits of the noise filters, PA_ENS to PF_ENS and SYSCFG_EIIC, are kept as
//! there: see [`crate::syscfg`]. SYSCFG_CFGR3 and SYSCFG_CFGR4 pick the request
//! that each DMA channel serves (see [`crate::dma`]).
//!
//! PVD_LOCK also has the voltage detector break TIM1, TIM15, TIM16 and TIM17,
//! whose BKE enables it, and SYSCFG_CFGR2 a comparator. The register also
//! connects the comparators to the OCREF clear of TIM1, TIM2 and TIM3. The
//! PY32F07x's COMP3 can do all that the other two can (PY32F07X Reference
//! Manual V0.2 section 11.1).
//!
//! SYSCFG_CFGR1 selects a pin or a comparator for channel 1 of TIM1 and TIM3,
//! channel 4 of TIM2, and ETR of TIM1, TIM2 and, from version C on, TIM3 (see
//! [`crate::timer::f040`]).
//!
//! The PY32F040-E's is that of version C, with fewer bits in SYSCFG_EIIC
//! (PY32F040-E Reference Manual V0.2 section 11.1).
//!
//! Not modelled, and a fault: the ADC as an ETR, a change of an enabled
//! channel's request, and GPIO_AHB_SEL, which moves the core's accesses to the
//! ports from its I/O port to the AHB.

use std::iter;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_stm32::apb::Word;
use microsim_stm32::gate::Gate;
use microsim_stm32::timer::{
    clear_input_of, external_trigger_of, internal_break_of, selected_input_of,
};
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, input_signal,
};

use super::{LOCKUP_LOCK, MEM_MODE, Mapping, Output, PVD_LOCK, clock_check, refuse, route};
use crate::dma;
use crate::rcc::css::FAILURE;

pub mod reg {
    pub const CFGR1: u32 = 0x00;
    pub const CFGR2: u32 = 0x04;
    pub const CFGR3: u32 = 0x08;
    pub const CFGR4: u32 = 0x0C;
    /// PA_ENS, PB_ENS, PC_ENS and PF_ENS from here on, and SYSCFG_EIIC.
    pub const ENS: u32 = 0x10;
    pub const EIIC: u32 = 0x20;
}

// SYSCFG_CFGR1, section 10.1.1.
const GPIO_AHB_SEL: u32 = 1 << 24;
/// TIMx_IC1_SRC and TIM2_IC4_SRC, and ETR_SRC_TIMx.
const TIMERS: u32 = 0xFC | 0b111 << 8 | 0b111 << 12 | 0b111 << 16;

const ETR_SRC_TIM3: u32 = 0b111 << 16;

/// COMPx_BRK_TIMx and COMPx_Ocref_CLR_TIMx of SYSCFG_CFGR2, section 10.1.2.
const COMPARATORS: u32 = 0b11 << 3 | 0b11 << 6 | 0b11 << 9 | 0b11 << 12 | 0x3F << 15;
/// The same for COMP3: PY32F07X Reference Manual V0.2 section 11.1.2.
const COMP3: u32 = 1 << 5 | 1 << 8 | 1 << 11 | 1 << 14 | 0b111 << 21;

/// The timers with a break, and the bits that connect the voltage detector,
/// COMP1, COMP2 and COMP3 to it.
const BREAKS: [(&str, [u32; 4]); 4] = [
    ("TIM1", [PVD_LOCK, 1 << 3, 1 << 4, 1 << 5]),
    ("TIM15", [PVD_LOCK, 1 << 6, 1 << 7, 1 << 8]),
    ("TIM16", [PVD_LOCK, 1 << 9, 1 << 10, 1 << 11]),
    ("TIM17", [PVD_LOCK, 1 << 12, 1 << 13, 1 << 14]),
];

/// The timers with an OCREF clear, and the bits that connect the same to it.
const CLEARS: [(&str, [u32; 4]); 3] = [
    ("TIM1", [0, 1 << 15, 1 << 18, 1 << 21]),
    ("TIM2", [0, 1 << 16, 1 << 19, 1 << 22]),
    ("TIM3", [0, 1 << 17, 1 << 20, 1 << 23]),
];

/// SYSCFG_CFGR3 with DMA1_MAP to DMA4_MAP and SYSCFG_CFGR4 with DMA5_MAP to
/// DMA7_MAP, after reset: sections 10.1.3 and 10.1.4.
const REQUESTS: [u32; 2] = [0x3F3F_3F3F, 0x003F_3F3F];

/// The bits of PA_ENS, PB_ENS, PC_ENS, PF_ENS and SYSCFG_EIIC, sections 10.1.5
/// to 10.1.9.
const FILTERS: [u32; 5] = [0xFFFF, 0xFFFF, 0xFFFF, 0x3FF, 0x0307_FF03];

/// The same on the PY32F040-E: PY32F040-E Reference Manual V0.2 sections 11.1.5
/// to 11.1.9. The table of SYSCFG_EIIC has eight bits for port B, each for a
/// pin. The register's drawing has eleven, and Puya's header nine.
// TODO: check on hardware.
const E_FILTERS: [u32; 5] = [FILTERS[0], FILTERS[1], FILTERS[2], FILTERS[3], 0x0300_FF03];

/// The registers that have a model. SYSCFG_CFGR1 resets to the boot mode's
/// MEM_MODE.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CFGR1", offset: reg::CFGR1, reset: None },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
    ModelledRegister { name: "CFGR3", offset: reg::CFGR3, reset: Some(REQUESTS[0]) },
    ModelledRegister { name: "CFGR4", offset: reg::CFGR4, reset: Some(REQUESTS[1]) },
    ModelledRegister { name: "PA_ENS", offset: reg::ENS, reset: Some(0) },
    ModelledRegister { name: "PB_ENS", offset: reg::ENS + 0x4, reset: Some(0) },
    ModelledRegister { name: "PC_ENS", offset: reg::ENS + 0x8, reset: Some(0) },
    ModelledRegister { name: "PF_ENS", offset: reg::ENS + 0xC, reset: Some(0) },
    ModelledRegister { name: "EIIC", offset: reg::EIIC, reset: Some(0) },
];

#[derive(Clone)]
struct Syscfg {
    base: u32,
    names: Names,
    gate: Gate,
    mapping: Mapping,
    /// SYSCFG_CFGR1 but for MEM_MODE.
    cfgr1: u32,
    cfgr2: u32,
    /// SYSCFG_CFGR3 and SYSCFG_CFGR4.
    requests: [u32; 2],
    /// The registers of [`FILTERS`], and the bits that they have.
    filters: [u32; 5],
    filter_bits: [u32; 5],
    /// The outputs of the voltage detector and of COMP1 to COMP3.
    sources: [NetId; 4],
    /// A clock failure, a break of each timer whatever SYSCFG_CFGR2 has.
    failure: NetId,
    /// The internal breaks of [`BREAKS`].
    breaks: [Output; 4],
    /// The OCREF clears of [`CLEARS`].
    clears: [Output; 3],
    /// The timers' inputs that SYSCFG_CFGR1 selects a source for.
    inputs: [Selected; 6],
    /// TIM3 has its ETR.
    has_tim3_etr: bool,
    /// The chip has COMP3, a DAC and a USB device.
    has_comp3: bool,
    has_dac: bool,
    has_usb: bool,
}

/// An input of a timer, and its sources by a field of SYSCFG_CFGR1.
#[derive(Clone)]
struct Selected {
    shift: u32,
    /// The bits of the field, from 0 on, and the value that selects COMP3.
    mask: u32,
    comp3: u32,
    /// The pin and COMP1 to COMP3.
    sources: [NetId; 4],
    output: Output,
}

impl Selected {
    /// The capture input `input`, by the field of two bits at `shift`.
    fn capture(shift: u32, pin: &str, input: &str, cx: &mut Context) -> Self {
        Self::new(shift, [0b11, 0b11], pin, input, cx)
    }

    /// The external trigger `input`, by the field of three bits at `shift`.
    fn trigger(shift: u32, pin: &str, input: &str, cx: &mut Context) -> Self {
        Self::new(shift, [0b111, 0b100], pin, input, cx)
    }

    fn new(shift: u32, [mask, comp3]: [u32; 2], pin: &str, input: &str, cx: &mut Context) -> Self {
        let sources = [pin, "COMP1_OUT", "COMP2_OUT", "COMP3_OUT"].map(|signal| cx.signal(signal));
        Selected { shift, mask, comp3, sources, output: Output::new(input, cx) }
    }

    /// Whether SYSCFG_CFGR1 at `cfgr1` selects COMP3.
    fn is_comp3(&self, cfgr1: u32) -> bool {
        cfgr1 >> self.shift & self.mask == self.comp3
    }

    /// The source with SYSCFG_CFGR1 at `cfgr1`, which has no other selected.
    fn source(&self, cfgr1: u32) -> NetId {
        let selected = cfgr1 >> self.shift & self.mask;
        self.sources[if self.is_comp3(cfgr1) { 3 } else { selected as usize }]
    }
}

/// Add SYSCFG.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    // AN1034E V1.7 section 13.
    add_with(cx.is_revision(&["C"]), FILTERS, description, chip, cx);
}

/// Add the PY32F040-E's SYSCFG.
pub fn e_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(true, E_FILTERS, description, chip, cx);
}

fn add_with(
    has_tim3_etr: bool,
    filter_bits: [u32; 5],
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let syscfg = Syscfg {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        mapping: Mapping::new(chip),
        cfgr1: 0,
        cfgr2: 0,
        requests: REQUESTS,
        filters: [0; 5],
        filter_bits,
        sources: ["PVD_OUT", "COMP1_OUT", "COMP2_OUT", "COMP3_OUT"].map(|signal| cx.signal(signal)),
        failure: cx.signal(FAILURE),
        breaks: BREAKS.map(|(timer, _)| Output::new(&internal_break_of(timer), cx)),
        clears: CLEARS.map(|(timer, _)| Output::new(&clear_input_of(timer), cx)),
        inputs: [
            Selected::capture(2, &input_signal("TIM1_CH1"), &selected_input_of("TIM1", 1), cx),
            Selected::capture(4, &input_signal("TIM2_CH4"), &selected_input_of("TIM2", 4), cx),
            Selected::capture(6, &input_signal("TIM3_CH1"), &selected_input_of("TIM3", 1), cx),
            Selected::trigger(8, "TIM1_ETR", &external_trigger_of("TIM1"), cx),
            Selected::trigger(12, "TIM2_ETR", &external_trigger_of("TIM2"), cx),
            Selected::trigger(16, "TIM3_ETR", &external_trigger_of("TIM3"), cx),
        ],
        has_tim3_etr,
        has_comp3: chip.peripheral("COMP3").is_some(),
        has_dac: chip.peripheral("DAC").is_some(),
        has_usb: chip.peripheral("USB").is_some(),
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(syscfg, behaviour));
}

/// Drive the timers' breaks and inputs, again when a register or a source
/// changes.
async fn behaviour(cx: Cx<Syscfg>) {
    loop {
        let nets = cx.access(|syscfg, bus| {
            syscfg.drive_breaks(bus);
            let cfgr1 = syscfg.cfgr1;
            let inputs = syscfg.inputs.each_mut().map(|input| {
                let source = input.source(cfgr1);
                input.output.follow(source, bus);
                source
            });
            syscfg.sources.into_iter().chain([syscfg.failure]).chain(inputs)
        });
        first(iter::once(cx.written()).chain(nets.map(|net| cx.changed(net)))).await;
    }
}

impl Syscfg {
    /// Section 10.1.2: PVD_LOCK connects the voltage detector to the breaks,
    /// and the other bits a comparator to a break or an OCREF clear.
    fn drive_breaks(&mut self, cx: &mut BusCx) {
        let high = self.sources.map(|net| cx.nets.level(net) == Level::High);
        let failed = cx.nets.level(self.failure) == Level::High;
        let breaks = iter::zip(BREAKS, &mut self.breaks).map(|output| (output, failed));
        let clears = iter::zip(CLEARS, &mut self.clears).map(|output| (output, false));
        for (((_, bits), output), failed) in breaks.chain(clears) {
            let any = iter::zip(bits, high).any(|(bit, high)| high && self.cfgr2 & bit != 0);
            output.set(if any || failed { Drive::High } else { Drive::Low }, cx);
        }
    }

    /// Write SYSCFG_CFGR3, `index` 0, or SYSCFG_CFGR4, 1.
    fn requests_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        // All bits of each field are 1 after reset.
        let what = "a reserved bit of SYSCFG_CFGR3 or SYSCFG_CFGR4";
        refuse(value & !REQUESTS[index] != 0, what)?;
        let mut requests = [None; 4];
        let channels = [4, 3][index];
        for (request, number) in requests.iter_mut().zip(value.to_le_bytes()).take(channels) {
            let what = "a reserved DMA request in SYSCFG_CFGR3 or SYSCFG_CFGR4";
            *request = dma::f040_request(number.into(), self.has_dac, self.has_usb)
                .map_err(|()| PeripheralFault::Unmodelled { what })?;
        }
        let what = "a change of a DMA channel's request in SYSCFG_CFGR3 or SYSCFG_CFGR4 while it \
                    is enabled";
        route(4 * index, &requests[..channels], what, cx)?;
        self.requests[index] = value;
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
                let what = "SYSCFG_CFGR1's ETR_SRC_TIM3 before version C of the chip";
                refuse(!self.has_tim3_etr && value & ETR_SRC_TIM3 != 0, what)?;
                let comp3 = self.inputs.iter().any(|input| input.is_comp3(value));
                let what = "COMP3, which the chip does not have, in SYSCFG_CFGR1";
                refuse(comp3 && !self.has_comp3, what)?;
                for shift in [8, 12, 16] {
                    let source = value >> shift & 0b111;
                    refuse(source == 0b011, "the ADC as a timer's ETR in SYSCFG_CFGR1")?;
                    refuse(source > 0b100, "a reserved ETR_SRC_TIMx in SYSCFG_CFGR1")?;
                }
                let what = "the ports on the AHB (SYSCFG_CFGR1 GPIO_AHB_SEL)";
                refuse(value & GPIO_AHB_SEL != 0, what)?;
                refuse(value & !(MEM_MODE | TIMERS) != 0, "a reserved bit of SYSCFG_CFGR1")?;
                self.mapping.select(value, cx)?;
                self.cfgr1 = value & TIMERS;
            }
            reg::CFGR2 => {
                let locks = LOCKUP_LOCK | PVD_LOCK;
                let comparators = COMPARATORS | if self.has_comp3 { COMP3 } else { 0 };
                refuse(value & !(comparators | locks) != 0, "a reserved bit of SYSCFG_CFGR2")?;
                // The locks as on the PY32F030, whose manual has software set
                // them and a system reset clear them. This one says nothing.
                self.cfgr2 = value | self.cfgr2 & locks;
                if self.cfgr2 & PVD_LOCK != 0 {
                    cx.shared_mut::<Shared>().detector_locked = true;
                }
            }
            reg::CFGR3 => self.requests_write(0, value, cx)?,
            reg::CFGR4 => self.requests_write(1, value, cx)?,
            reg::ENS..=reg::EIIC => {
                let index = ((offset - reg::ENS) / 4) as usize;
                let what = "a reserved bit of SYSCFG's noise filters (Px_ENS, SYSCFG_EIIC)";
                refuse(value & !self.filter_bits[index] != 0, what)?;
                self.filters[index] = value;
            }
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
            reg::CFGR1 => self.mapping.mode(cx) | self.cfgr1,
            reg::CFGR2 => self.cfgr2,
            reg::CFGR3 => self.requests[0],
            reg::CFGR4 => self.requests[1],
            offset @ reg::ENS..=reg::EIIC => self.filters[((offset - reg::ENS) / 4) as usize],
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
        let what = "a reset by RCC_APBRSTR2 of SYSCFG with PVD_LOCK set";
        refuse(self.cfgr2 & PVD_LOCK != 0, what)?;
        for (index, value) in REQUESTS.into_iter().enumerate() {
            self.requests_write(index, value, cx)?;
        }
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
    use crate::py32f040::{Config, Standalone, device};

    const SYSCFG: u32 = 0x4001_0000;
    const PWR_CR2: u32 = 0x4000_7004;

    /// A PY32F040 with SYSCFG and PWR clocked.
    fn chip() -> Standalone {
        let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
        clock(&mut mcu);
        mcu.volts_set(3.3);
        mcu
    }

    fn clock(mcu: &mut Standalone) {
        mcu.write(0x4002_1040, Size::Word, 1).unwrap(); // RCC_APBENR2: SYSCFG
        mcu.write(0x4002_103C, Size::Word, 1 << 28).unwrap(); // RCC_APBENR1: PWR
    }

    /// Section 10.1.1: MEM_MODE is x0 for the main flash and 11 for the SRAM.
    /// After reset it has the boot mode.
    #[test]
    fn mem_mode_selects_the_memory_at_address_0() {
        let mut mcu = chip();
        let data = vec![1, 2, 3, 4];
        mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
        mcu.write(0x2000_0000, Size::Word, 0x1234_5678).unwrap();
        assert_eq!(mcu.read(SYSCFG, Size::Word), Ok(0));
        for (mode, at_zero) in [(0b11, 0x1234_5678), (0b10, 0x0403_0201), (0b11, 0x1234_5678)] {
            mcu.write(SYSCFG, Size::Word, mode).unwrap();
            assert_eq!(mcu.read(SYSCFG, Size::Word), Ok(mode));
            assert_eq!(mcu.read(0, Size::Word), Ok(at_zero));
        }
        // RCC_APBRSTR2's SYSCFGRST.
        for value in [1, 0] {
            mcu.write(0x4002_1030, Size::Word, value).unwrap();
        }
        assert_eq!(
            (mcu.read(SYSCFG, Size::Word), mcu.read(0, Size::Word)),
            (Ok(0), Ok(0x0403_0201))
        );
    }

    /// Section 10.1.2, PVD_LOCK: "1: PVD interrupt is connected to
    /// TIM1/15/16/17 break input, PVDE and PLS are read only".
    #[test]
    fn pvd_lock_keeps_pvde_until_a_system_reset() {
        let mut mcu = chip();
        for value in [PVD_LOCK, 0] {
            mcu.write(SYSCFG + reg::CFGR2, Size::Word, value).unwrap();
            assert_eq!(mcu.read(SYSCFG + reg::CFGR2, Size::Word), Ok(PVD_LOCK));
        }
        mcu.write(PWR_CR2, Size::Word, 1).unwrap();
        assert_eq!(mcu.read(PWR_CR2, Size::Word), Ok(0));
        mcu.reset(Reset::Software).unwrap();
        while mcu.chip.held_in_reset() {
            _ = mcu.advance_to(mcu.now() + Time::from_us(10));
        }
        clock(&mut mcu);
        mcu.write(PWR_CR2, Size::Word, 1).unwrap();
        assert_eq!(mcu.read(PWR_CR2, Size::Word), Ok(1));
    }

    /// Sections 10.1.1 and 10.1.2: the bits for the timers' sources read back,
    /// and software clears them.
    #[test]
    fn software_sets_and_clears_the_comparators_connections() {
        let mut mcu = chip();
        for (at, value) in [(reg::CFGR1, 0x1194), (reg::CFGR1, 0x2268), (reg::CFGR2, 0x1F_B6D8)] {
            for value in [value, 0] {
                mcu.write(SYSCFG + at, Size::Word, value).unwrap();
                assert_eq!(mcu.read(SYSCFG + at, Size::Word), Ok(value));
            }
        }
    }

    /// Sections 10.1.3 and 10.1.4: a field of 6 bits for each of the seven
    /// channels, 0x3F after reset.
    #[test]
    fn a_dma_channel_has_no_request_after_reset() {
        let lines = |mcu: &Standalone| mcu.chip.shared::<Shared>().dma.lines.clone();
        let mut mcu = chip();
        let registers = [reg::CFGR3, reg::CFGR4].map(|offset| SYSCFG + offset);
        assert_eq!(registers.map(|at| mcu.read(at, Size::Word)), REQUESTS.map(Ok));
        assert_eq!(lines(&mcu), [None; 7]);
        for (at, value) in registers.into_iter().zip([0x0807_0400, 0x0030_3F32]) {
            mcu.write(at, Size::Word, value).unwrap();
            assert_eq!(mcu.read(at, Size::Word), Ok(value));
        }
        let expected = [Some(0), Some(4), Some(7), Some(8), Some(50), None, Some(48)];
        assert_eq!(lines(&mcu), expected);
        // RCC_APBRSTR2's SYSCFGRST.
        for value in [1, 0] {
            mcu.write(0x4002_1030, Size::Word, value).unwrap();
        }
        assert_eq!(registers.map(|at| mcu.read(at, Size::Word)), REQUESTS.map(Ok));
        assert_eq!(lines(&mcu), [None; 7]);
    }

    /// Sections 10.1.5 to 10.1.9: a bit for each pin.
    #[test]
    fn the_noise_filters_have_a_bit_for_each_pin() {
        let mut mcu = chip();
        for (offset, bits) in (reg::ENS..).step_by(4).zip(FILTERS) {
            for value in [bits, 0] {
                mcu.write(SYSCFG + offset, Size::Word, value).unwrap();
                assert_eq!(mcu.read(SYSCFG + offset, Size::Word), Ok(value), "{offset:#x}");
            }
            let lowest = 1 << (!bits).trailing_zeros();
            assert!(mcu.write(SYSCFG + offset, Size::Word, lowest).is_err(), "{offset:#x}");
        }
    }

    /// Section 10.1.1, and AN1034E V1.7 section 13: version C has TIM3's ETR.
    #[test]
    fn version_c_selects_the_source_of_tim3s_etr() {
        let config = Config::new(device()).skip_start_up().revision("C").unwrap();
        let mut mcu = Standalone::new(config).unwrap();
        clock(&mut mcu);
        for value in [0b001 << 16, 0b010 << 16, 0] {
            mcu.write(SYSCFG, Size::Word, value).unwrap();
            assert_eq!(mcu.read(SYSCFG, Size::Word), Ok(value));
        }
        for (value, what) in [
            (0b011 << 16, "the ADC"),
            (0b100 << 16, "COMP3, which the chip does not have"),
            (0b101 << 16, "a reserved ETR_SRC_TIMx"),
        ] {
            let fault = mcu.write(SYSCFG, Size::Word, value).unwrap_err().to_string();
            assert!(fault.contains(what), "{fault}");
        }
    }

    /// What has no model is refused by name.
    #[test]
    fn what_is_not_modelled_is_refused() {
        for (offset, value, what) in [
            (reg::CFGR1, 0b01, "MEM_MODE"),
            (reg::CFGR1, 0b11 << 2, "COMP3"),
            (reg::CFGR1, 0b11 << 4, "COMP3"),
            (reg::CFGR1, 0b11 << 6, "COMP3"),
            (reg::CFGR1, 0b011 << 8, "the ADC as a timer's ETR"),
            (reg::CFGR1, 0b100 << 12, "COMP3"),
            (reg::CFGR1, 0b101 << 12, "a reserved ETR_SRC_TIMx"),
            (reg::CFGR1, 0b001 << 16, "ETR_SRC_TIM3"),
            (reg::CFGR1, GPIO_AHB_SEL, "GPIO_AHB_SEL"),
            (reg::CFGR1, 1 << 20, "a reserved bit of SYSCFG_CFGR1"),
            (reg::CFGR2, 1 << 21, "a reserved bit of SYSCFG_CFGR2"),
            (reg::CFGR2, 1 << 5, "a reserved bit of SYSCFG_CFGR2"),
            (reg::CFGR3, 0x3F3F_3F01, "a reserved DMA request"),
            (reg::CFGR4, 0x0033_3F3F, "a reserved DMA request"),
            (reg::CFGR4, 0x3F3F_3F3F, "a reserved bit of SYSCFG_CFGR3 or SYSCFG_CFGR4"),
        ] {
            let fault = chip().write(SYSCFG + offset, Size::Word, value).unwrap_err().to_string();
            assert!(fault.contains(what), "{fault}");
        }
    }

    /// PY32F040-E Reference Manual V0.2 section 11.1.9: PB_EIIC has eight bits,
    /// from 8 on, and the register no others above bit 1 but 24 and 25.
    #[test]
    fn syscfg_eiic_of_the_py32f040_e_has_eight_bits_for_port_b() {
        let config = Config::new(crate::py32f040_e::device()).skip_start_up();
        let mut mcu = Standalone::new(config).unwrap();
        clock(&mut mcu);
        mcu.write(SYSCFG + 0x20, Size::Word, 0x0300_FF03).unwrap();
        assert_eq!(mcu.read(SYSCFG + 0x20, Size::Word), Ok(0x0300_FF03));
        for bit in [2, 16, 17, 18, 26] {
            assert!(mcu.write(SYSCFG + 0x20, Size::Word, 1 << bit).is_err(), "bit {bit}");
        }
    }
}
