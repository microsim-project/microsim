//! The PY32F040's SYSCFG: PY32F040 Reference Manual V0.2 section 10.1.
//!
//! MEM_MODE and PVD_LOCK do what they do on the PY32F030, and LOCKUP_LOCK and
//! the bits of the noise filters, PA_ENS to PF_ENS and SYSCFG_EIIC, are kept as
//! there: see [`crate::syscfg`].
//!
//! Not modelled, and a fault: the timers' sources in SYSCFG_CFGR1 and
//! SYSCFG_CFGR2, the DMA's requests in SYSCFG_CFGR3 and SYSCFG_CFGR4, and
//! GPIO_AHB_SEL, which moves the core's accesses to the ports from its I/O port
//! to the AHB.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_stm32::apb::Word;
use microsim_stm32::gate::Gate;
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
};

use super::{LOCKUP_LOCK, MEM_MODE, Mapping, PVD_LOCK, check_clock, refuse};

pub mod reg {
    pub const CFGR1: u32 = 0x00;
    pub const CFGR2: u32 = 0x04;
    /// PA_ENS, PB_ENS, PC_ENS and PF_ENS from here on, and SYSCFG_EIIC.
    pub const ENS: u32 = 0x10;
    pub const EIIC: u32 = 0x20;
}

// SYSCFG_CFGR1, section 10.1.1.
const GPIO_AHB_SEL: u32 = 1 << 24;
/// TIMx_IC1_SRC and TIM2_IC4_SRC, and ETR_SRC_TIMx.
const TIMERS: u32 = 0xFC | 0b111 << 8 | 0b111 << 12 | 0b111 << 16;

/// COMPx_BRK_TIMx and COMPx_Ocref_CLR_TIMx of SYSCFG_CFGR2, section 10.1.2.
const COMPARATORS: u32 = 0b11 << 3 | 0b11 << 6 | 0b11 << 9 | 0b11 << 12 | 0x3F << 15;

/// The bits of PA_ENS, PB_ENS, PC_ENS, PF_ENS and SYSCFG_EIIC, sections 10.1.5
/// to 10.1.9.
const FILTERS: [u32; 5] = [0xFFFF, 0xFFFF, 0xFFFF, 0x3FF, 0x0307_FF03];

/// The registers that have a model. SYSCFG_CFGR1 resets to the boot mode's
/// MEM_MODE.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CFGR1", offset: reg::CFGR1, reset: None },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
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
    cfgr2: u32,
    /// The registers of [`FILTERS`].
    filters: [u32; 5],
}

/// Add SYSCFG.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let syscfg = Syscfg {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        mapping: Mapping::new(chip),
        cfgr2: 0,
        filters: [0; 5],
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(syscfg, behaviour));
}

/// Nothing happens but by an access.
async fn behaviour(_: Cx<Syscfg>) {}

impl Syscfg {
    fn write_register(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::CFGR1 => {
                refuse(value & TIMERS != 0, "a source of a timer in SYSCFG_CFGR1")?;
                let what = "the ports on the AHB (SYSCFG_CFGR1 GPIO_AHB_SEL)";
                refuse(value & GPIO_AHB_SEL != 0, what)?;
                refuse(value & !MEM_MODE != 0, "a reserved bit of SYSCFG_CFGR1")?;
                self.mapping.select(value, cx)?;
            }
            reg::CFGR2 => {
                let what = "a comparator on a timer's break or OCREF in SYSCFG_CFGR2";
                refuse(value & COMPARATORS != 0, what)?;
                let locks = LOCKUP_LOCK | PVD_LOCK;
                refuse(value & !locks != 0, "a reserved bit of SYSCFG_CFGR2")?;
                // As on the PY32F030, whose manual has software set them and a
                // system reset clear them. This one says nothing.
                self.cfgr2 |= value;
                if self.cfgr2 & PVD_LOCK != 0 {
                    cx.shared_mut::<Shared>().detector_locked = true;
                }
            }
            reg::ENS..=reg::EIIC => {
                let index = ((offset - reg::ENS) / 4) as usize;
                let what = "a reserved bit of SYSCFG's noise filters (Px_ENS, SYSCFG_EIIC)";
                refuse(value & !FILTERS[index] != 0, what)?;
                self.filters[index] = value;
            }
            _ => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl MemoryMapped for Syscfg {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        check_clock(self.gate, cx)?;
        let word = Word::of(addr, size);
        let value = match word.addr - self.base {
            reg::CFGR1 => self.mapping.mode(cx),
            reg::CFGR2 => self.cfgr2,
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
        check_clock(self.gate, cx)?;
        let word = Word::of(addr, size);
        self.write_register(word.addr - self.base, word.written(value), cx)
    }
}

impl Registers for Syscfg {
    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let what = "a reset by RCC_APBRSTR2 of SYSCFG with PVD_LOCK set";
        refuse(self.cfgr2 & PVD_LOCK != 0, what)?;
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
        mcu.set_volts(3.3);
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
            _ = mcu.run_to(mcu.now() + Time::from_us(10));
        }
        clock(&mut mcu);
        mcu.write(PWR_CR2, Size::Word, 1).unwrap();
        assert_eq!(mcu.read(PWR_CR2, Size::Word), Ok(1));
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

    /// What has no model is refused by name.
    #[test]
    fn what_is_not_modelled_is_refused() {
        for (offset, value, what) in [
            (reg::CFGR1, 0b01, "MEM_MODE"),
            (reg::CFGR1, 0b01 << 2, "a source of a timer"),
            (reg::CFGR1, GPIO_AHB_SEL, "GPIO_AHB_SEL"),
            (reg::CFGR1, 1 << 20, "a reserved bit of SYSCFG_CFGR1"),
            (reg::CFGR2, 1 << 20, "a comparator on a timer's break"),
            (reg::CFGR2, 1 << 5, "a reserved bit of SYSCFG_CFGR2"),
            (0x08, 0, "CFGR3"),
            (0x0C, 0, "CFGR4"),
        ] {
            let fault = chip().write(SYSCFG + offset, Size::Word, value).unwrap_err().to_string();
            assert!(fault.contains(what), "{fault}");
        }
    }
}
