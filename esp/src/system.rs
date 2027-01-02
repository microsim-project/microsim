//! The system registers: the clock of the CPU, the clocks and resets of the
//! peripherals, and the interrupts of software. TRM 1.4 section 6.2 and chapter
//! 16.
//!
//! The CPU's clock follows table 6.2-2, and changes with the first edge of the
//! new clock after the write's.
// TODO: measure on hardware how long a switch of the clock takes.
//!
//! An access to a peripheral that has a model is a fault while its clock is off
//! or while it is held in reset. The clocks and resets of the others do
//! nothing, as touching one is a fault anyway.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - the PLL as the CPU's clock if it is off, if it is not set up, or if
//!   PLL_FREQ_SEL is not its frequency
//! - RC_FAST_CLK as the CPU's clock if it is off or divided
//! - a reset of the UARTs' RAM
//! - the CRC of the RTC memory, and the encryption of the flash
//!
//! With CPU_WAIT_MODE_FORCE_ON clear, the CPU's clock stops while it waits for
//! an interrupt. That changes nothing here. The CPU's performance counter
//! stands still with the bit set too, as on an ESP32-C3 of revision 0.4.

use microsim_core::peripheral::{BusCx, Signal};
use microsim_core::sim::Time;

use crate::Shared;
use crate::block::{CLOCK_OFF, Model, RELEASED, Refused, WAKE};
use crate::clocks::{Beat, Source, XTAL_HZ};

const CPU_PERI_CLK_EN: u32 = 0x000;
const CPU_PERI_RST_EN: u32 = 0x004;
const CPU_PER_CONF: u32 = 0x008;
const MEM_PD_MASK: u32 = 0x00C;
const PERIP_CLK_EN0: u32 = 0x010;
const PERIP_CLK_EN1: u32 = 0x014;
const PERIP_RST_EN0: u32 = 0x018;
const PERIP_RST_EN1: u32 = 0x01C;
const BT_LPCK_DIV_INT: u32 = 0x020;
const BT_LPCK_DIV_FRAC: u32 = 0x024;
const CPU_INTR_FROM_CPU_0: u32 = 0x028;
const CPU_INTR_FROM_CPU_3: u32 = 0x034;
const RSA_PD_CTRL: u32 = 0x038;
const CACHE_CONTROL: u32 = 0x040;
const CLOCK_GATE: u32 = 0x054;
const SYSCLK_CONF: u32 = 0x058;
const DATE: u32 = 0xFFC;

/// The fields of SYSTEM_CPU_PER_CONF_REG (register 16.8).
const CPUPERIOD_SEL: u32 = 3;
const PLL_FREQ_SEL: u32 = 1 << 2;

/// The fields of SYSTEM_CACHE_CONTROL_REG (register 16.7). Those of the DCACHE,
/// which the chip does not have, do nothing.
pub(crate) const ICACHE_CLK_ON: u32 = 1 << 0;
pub(crate) const ICACHE_RESET: u32 = 1 << 1;
pub(crate) const CACHE_CONTROL_RESET: u32 = 0x5;

/// The fields of SYSTEM_SYSCLK_CONF_REG (register 16.10).
const PRE_DIV_CNT: u32 = 0x3FF;
const SOC_CLK_SEL: u32 = 3 << 10;
const CLK_XTAL_FREQ: u32 = 12;
const CLK_DIV_EN: u32 = 1 << 19;

/// The first interrupt source of software's (table 8.3-1).
const FROM_CPU_0: u32 = 50;

/// SYSTEM_PERIP_CLK_EN0_REG and SYSTEM_PERIP_CLK_EN1_REG after a reset
/// (registers 16.3 and 16.4).
pub(crate) const ENABLES: [u32; 2] = [0xF9C1_E06F, 0x200];
/// SYSTEM_PERIP_RST_EN0_REG and SYSTEM_PERIP_RST_EN1_REG after a reset
/// (registers 16.5 and 16.6).
pub(crate) const RESETS: [u32; 2] = [0, 0x1FE];

/// The bit of a peripheral in the registers that enable its clock and reset it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Gate {
    /// 0 for PERIP_CLK_EN0 and PERIP_RST_EN0, and 1 for the others.
    register: usize,
    bit: u32,
    /// The bits that reset it.
    resets: u32,
}

impl Gate {
    /// That of the peripheral `name`, if it has one. Table 16.3-2.
    ///
    /// The table has bit 28 for APB_SARADC. But on an ESP32-C3 of revision 0.4
    /// the pattern table of that keeps its value and takes writes with the
    /// clock off and in reset. So the bits do nothing here.
    pub fn of(name: &str) -> Option<Gate> {
        let (register, bit) = match name {
            "UART0" => (0, 2),
            "UART1" => (0, 5),
            "TIMG0" => (0, 13),
            "TIMG1" => (0, 15),
            // The place of SPI1 too.
            "SPI0" => return Some(SPI01),
            // "Resetting this bit also resets the SHA accelerator" goes for
            // those of the digital signature and the HMAC. On an ESP32-C3 of
            // revision 0.4 SHA stays at 0 while either is set.
            "SHA" => return Some(Gate { register: 1, bit: 2, resets: 1 << 2 | 1 << 4 | 1 << 5 }),
            "USB_DEVICE" => return Some(USB_DEVICE),
            "SYSTIMER" => (0, 29),
            _ => return None,
        };
        Some(Gate::new(register, bit))
    }

    const fn new(register: usize, bit: u32) -> Gate {
        Gate { register, bit, resets: 1 << bit }
    }

    /// Whether the clock is on.
    pub fn is_open(self, bus: &BusCx) -> bool {
        bus.shared::<Shared>().clocks.enables[self.register] >> self.bit & 1 != 0
    }

    /// Whether the peripheral is held in reset.
    pub fn is_held(self, bus: &BusCx) -> bool {
        bus.shared::<Shared>().clocks.resets[self.register] & self.resets != 0
    }
}

/// That of the USB Serial/JTAG.
pub(crate) const USB_DEVICE: Gate = Gate::new(0, 23);

/// That of SPI0 and SPI1.
pub(crate) const SPI01: Gate = Gate::new(0, 1);

/// That of the RAM of the UARTs.
pub(crate) const UART_MEM: Gate = Gate::new(0, 24);

#[derive(Clone)]
pub(crate) struct System {
    /// The peripherals with a model, and their addresses.
    gates: Vec<(Gate, u32)>,
    /// The address of the flash's controllers, which follow the clocks and the
    /// cache's reset.
    flash: u32,
    cpu_per_conf: u32,
    sysclk_conf: u32,
    /// A bit for each of SYSTEM_CPU_INTR_FROM_CPU_n_REG.
    from_cpu: u32,
    cpu_peri_clk_en: u32,
    cpu_peri_rst_en: u32,
    mem_pd_mask: u32,
    bt_lpck_div_int: u32,
    bt_lpck_div_frac: u32,
    rsa_pd_ctrl: u32,
    date: u32,
}

impl System {
    pub fn new(gates: Vec<(Gate, u32)>, flash: u32) -> System {
        System {
            gates,
            flash,
            cpu_per_conf: 0xC,
            sysclk_conf: 1,
            from_cpu: 0,
            cpu_peri_clk_en: 0,
            // Register 16.2 has bit 6 set, and the SVD bit 7 too.
            cpu_peri_rst_en: 0xC0,
            mem_pd_mask: 1,
            bt_lpck_div_int: 0xFF,
            bt_lpck_div_frac: 0x0200_1001,
            rsa_pd_ctrl: 1,
            date: 0x0200_7150,
        }
    }

    /// What CPU_CLK comes from, and CPU_CLK. Tables 6.2-1 and 6.2-2.
    fn cpu_clk(&self, bus: &BusCx) -> Result<(Source, Beat), Refused> {
        let clocks = &bus.shared::<Shared>().clocks;
        let divider = u64::from(self.sysclk_conf & PRE_DIV_CNT) + 1;
        match (self.sysclk_conf & SOC_CLK_SEL) >> SOC_CLK_SEL.trailing_zeros() {
            0 => Ok((Source::Xtal, Beat::XTAL.divided(divider))),
            1 => {
                let Some(hz) = clocks.pll() else {
                    return Err(Refused::Undefined("the PLL as the CPU's clock while it is off"));
                };
                let (selected, dividers) = match self.cpu_per_conf & PLL_FREQ_SEL {
                    0 => (320_000_000, [4, 2]),
                    _ => (480_000_000, [6, 3]),
                };
                if hz != selected {
                    let what = "a PLL_FREQ_SEL that is not the PLL's frequency";
                    return Err(Refused::Undefined(what));
                }
                match dividers.get((self.cpu_per_conf & CPUPERIOD_SEL) as usize) {
                    Some(&divider) => Ok((Source::Pll, Beat::of(hz / divider))),
                    None => Err(Refused::Undefined("a CPUPERIOD_SEL above 1")),
                }
            }
            2 => match clocks.rc_fast {
                Some(Beat::RC_FAST) => Ok((Source::RcFast, Beat::RC_FAST.divided(divider))),
                Some(_) => Err(Refused::Unmodelled("a divided RC_FAST_CLK as the CPU's clock")),
                None => Err(Refused::Undefined("RC_FAST_CLK as the CPU's clock while it is off")),
            },
            _ => Err(Refused::Undefined("a SOC_CLK_SEL of 3")),
        }
    }

    /// Change a register that the CPU's clock follows, and the clock with it.
    fn cpu_clk_change(
        &mut self,
        bus: &mut BusCx,
        change: impl FnOnce(&mut System),
    ) -> Result<(), Refused> {
        let (_, before) = self.cpu_clk(bus)?;
        let mut changed = self.clone();
        change(&mut changed);
        let (source, beat) = changed.cpu_clk(bus)?;
        *self = changed;
        if beat != before {
            bus.clock_switch(bus.cycle + 1, beat.rate(), Time::ZERO);
        }
        // Table 6.2-4.
        let apb = if source == Source::Pll { Beat::of(80_000_000) } else { beat };
        let now = bus.time();
        let clocks = &mut bus.shared_mut::<Shared>().clocks;
        clocks.source = source;
        if clocks.apb.beat() != apb {
            clocks.apb.switch(apb, now);
        }
        bus.peripheral_signal(self.flash, Signal { number: WAKE, data: [0; 2] });
        Ok(())
    }

    /// Set SYSTEM_PERIP_CLK_ENn_REG.
    fn enables_set(&self, register: usize, value: u32, bus: &mut BusCx) {
        let enables = &mut bus.shared_mut::<Shared>().clocks.enables[register];
        let closed = std::mem::replace(enables, value) & !value;
        for &(gate, address) in &self.gates {
            if gate.register == register && closed >> gate.bit & 1 != 0 {
                bus.peripheral_signal(address, Signal { number: CLOCK_OFF, data: [0; 2] });
            }
        }
    }

    /// Set SYSTEM_PERIP_RST_ENn_REG.
    fn resets_set(&mut self, register: usize, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        if register == UART_MEM.register && value >> UART_MEM.bit & 1 != 0 {
            return Err(Refused::Unmodelled("a reset of the UARTs' RAM (SYSTEM_UART_MEM_RST)"));
        }
        let resets = &mut bus.shared_mut::<Shared>().clocks.resets[register];
        let before = std::mem::replace(resets, value);
        for &(gate, address) in &self.gates {
            let is_held = value & gate.resets != 0;
            if gate.register == register && is_held != (before & gate.resets != 0) {
                bus.peripheral_reset(address, is_held);
                if !is_held {
                    bus.peripheral_signal(address, Signal { number: RELEASED, data: [0; 2] });
                }
            }
        }
        Ok(())
    }
}

impl Model for System {
    /// The core looks at the clock and the reset of ASSIST_DEBUG.
    fn peek(&self, offset: u32) -> Option<u32> {
        match offset {
            CPU_PERI_CLK_EN => Some(self.cpu_peri_clk_en),
            CPU_PERI_RST_EN => Some(self.cpu_peri_rst_en),
            _ => None,
        }
    }

    fn read(&mut self, offset: u32, bus: &mut BusCx) -> Result<u32, Refused> {
        Ok(match offset {
            CPU_PERI_CLK_EN => self.cpu_peri_clk_en,
            CPU_PERI_RST_EN => self.cpu_peri_rst_en,
            CPU_PER_CONF => self.cpu_per_conf,
            MEM_PD_MASK => self.mem_pd_mask,
            PERIP_CLK_EN0 => bus.shared::<Shared>().clocks.enables[0],
            PERIP_CLK_EN1 => bus.shared::<Shared>().clocks.enables[1],
            PERIP_RST_EN0 => bus.shared::<Shared>().clocks.resets[0],
            PERIP_RST_EN1 => bus.shared::<Shared>().clocks.resets[1],
            BT_LPCK_DIV_INT => self.bt_lpck_div_int,
            BT_LPCK_DIV_FRAC => self.bt_lpck_div_frac,
            CPU_INTR_FROM_CPU_0..=CPU_INTR_FROM_CPU_3 => {
                self.from_cpu >> ((offset - CPU_INTR_FROM_CPU_0) / 4) & 1
            }
            RSA_PD_CTRL => self.rsa_pd_ctrl,
            CACHE_CONTROL => bus.shared::<Shared>().clocks.cache,
            CLOCK_GATE => 1,
            // "This field is used to read XTAL frequency in MHz", and is 40 on
            // an ESP32-C3 of revision 0.4, though the same register has it
            // reset to 0. Bit 19 was set there with the crystal divided by 2.
            // It is CLK_DIV_EN in ESP-IDF's `system_reg.h`, so it is clear here
            // without a division.
            SYSCLK_CONF => {
                let crystal = ((XTAL_HZ / 1_000_000) as u32) << CLK_XTAL_FREQ;
                let divides = self.sysclk_conf & PRE_DIV_CNT != 0;
                self.sysclk_conf | crystal | if divides { CLK_DIV_EN } else { 0 }
            }
            DATE => self.date,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        match offset {
            CPU_PERI_CLK_EN => self.cpu_peri_clk_en = value & 0xC0,
            CPU_PERI_RST_EN => self.cpu_peri_rst_en = value & 0xC0,
            CPU_PER_CONF => self.cpu_clk_change(bus, |system| {
                system.cpu_per_conf = value & 0xFF;
            })?,
            MEM_PD_MASK => self.mem_pd_mask = value & 1,
            PERIP_CLK_EN0 => self.enables_set(0, value, bus),
            PERIP_CLK_EN1 => self.enables_set(1, value & 0x7FE, bus),
            PERIP_RST_EN0 => self.resets_set(0, value, bus)?,
            PERIP_RST_EN1 => self.resets_set(1, value & 0x7FE, bus)?,
            BT_LPCK_DIV_INT => self.bt_lpck_div_int = value & 0xFFF,
            BT_LPCK_DIV_FRAC => self.bt_lpck_div_frac = value & 0x1FFF_FFFF,
            CPU_INTR_FROM_CPU_0..=CPU_INTR_FROM_CPU_3 => {
                let bit = (offset - CPU_INTR_FROM_CPU_0) / 4;
                self.from_cpu = self.from_cpu & !(1 << bit) | (value & 1) << bit;
            }
            RSA_PD_CTRL => self.rsa_pd_ctrl = value & 7,
            CACHE_CONTROL => {
                bus.shared_mut::<Shared>().clocks.cache = value & 0xF;
                bus.peripheral_signal(self.flash, Signal { number: WAKE, data: [0; 2] });
            }
            CLOCK_GATE if value & 1 == 0 => {
                return Err(Refused::Unmodelled("the system registers with their clock stopped"));
            }
            CLOCK_GATE => {}
            SYSCLK_CONF => self.cpu_clk_change(bus, |system| {
                system.sysclk_conf = value & (PRE_DIV_CNT | SOC_CLK_SEL);
            })?,
            DATE => self.date = value & 0x0FFF_FFFF,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.from_cpu) << FROM_CPU_0
    }
}
