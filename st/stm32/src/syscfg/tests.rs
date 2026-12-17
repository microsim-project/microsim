//! SYSCFG tests, on a whole STM32C031 whose core sleeps while the test reads
//! and writes registers, as a debugger would, and looks at the pins.

use std::collections::BTreeMap;

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::{ComponentFault, ComponentId, Fault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32c031::{device, part};
use crate::testing::in_u1;

const SYSCFG: u32 = 0x4001_0000;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_APBENR2: u32 = 0x4002_1040;
const GPIOA: u32 = 0x5000_0000;
const GPIOA_MODER: u32 = GPIOA;
const GPIOA_IDR: u32 = GPIOA + 0x10;
const GPIOA_ODR: u32 = GPIOA + 0x14;
const EXTI: u32 = 0x4002_1800;
const EXTI_RTSR1: u32 = EXTI;
const EXTI_RPR1: u32 = EXTI + 0x0C;
const EXTI_IMR1: u32 = EXTI + 0x80;
/// RCC_APBENR2's SYSCFGEN, and RCC_IOPENR's GPIOAEN. RM0490 rev 6 sections
/// 6.4.15 and 6.4.12.
const SYSCFGEN: u32 = 1 << 0;
const GPIOAEN: u32 = 1 << 0;

/// SYSCFG refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "SYSCFG".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

/// Sleeps in a WFI loop.
const SLEEP: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
);

struct Bench {
    mcu: Standalone,
    /// The test's driver on each pin it drives.
    drivers: BTreeMap<String, DriverId>,
    /// The component that the test's drivers belong to.
    bench: ComponentId,
}

/// The part `name`, sleeping in a WFI loop, with SYSCFG and GPIOA clocked.
fn bench_of(name: &str) -> Bench {
    let description: &'static Description = Box::leak(Box::new(part(name).unwrap()));
    let mut mcu = Standalone::new(description).unwrap();
    mcu.load(&parse_elf(SLEEP, EM_ARM).unwrap()).unwrap();
    let bench = mcu.sim.add_component("bench", None);
    let mut b = Bench { mcu, drivers: BTreeMap::new(), bench };
    b.clock();
    b
}

/// An STM32C031 in an LQFP48, whose pins carry PA9 to PA12 each.
fn bench() -> Bench {
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&parse_elf(SLEEP, EM_ARM).unwrap()).unwrap();
    let bench = mcu.sim.add_component("bench", None);
    let mut b = Bench { mcu, drivers: BTreeMap::new(), bench };
    b.clock();
    b
}

impl Bench {
    fn clock(&mut self) {
        let apbenr2 = self.mcu.read(RCC_APBENR2, Size::Word).unwrap();
        self.mcu.write(RCC_APBENR2, Size::Word, apbenr2 | SYSCFGEN).unwrap();
        self.mcu.write(RCC_IOPENR, Size::Word, GPIOAEN).unwrap();
    }

    fn read(&mut self, offset: u32) -> Result<u32, Fault> {
        self.mcu.read(SYSCFG + offset, Size::Word)
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(SYSCFG + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self.settle()
    }

    /// Let the chip run for a few cycles, for the ports to drive the pins.
    fn settle(&mut self) -> &mut Self {
        let time = self.mcu.time_of_cycle(self.mcu.cycles() + 10);
        assert_eq!(self.mcu.run_to(time), Ok(Stop::Deadline));
        self
    }

    /// Make GPIOA's `pins` push-pull outputs, driving `high` high and the
    /// others low.
    fn outputs(&mut self, pins: &[usize], high: u32) -> &mut Self {
        let moder = self.mcu.read(GPIOA_MODER, Size::Word).unwrap();
        let moder =
            pins.iter().fold(moder, |moder, pin| moder & !(3 << (2 * pin)) | 1 << (2 * pin));
        self.mcu.write(GPIOA_ODR, Size::Word, high).unwrap();
        self.mcu.write(GPIOA_MODER, Size::Word, moder).unwrap();
        self.settle()
    }

    /// Make GPIOA's `pins` inputs without pulls.
    fn inputs(&mut self, pins: &[usize]) -> &mut Self {
        let moder = self.mcu.read(GPIOA_MODER, Size::Word).unwrap();
        let moder = pins.iter().fold(moder, |moder, pin| moder & !(3 << (2 * pin)));
        self.mcu.write(GPIOA_MODER, Size::Word, moder).unwrap();
        self.settle()
    }

    fn pin(&self, name: &str) -> NetId {
        self.mcu.pin(name).unwrap()
    }

    fn level(&self, name: &str) -> Level {
        self.mcu.nets().level(self.pin(name))
    }

    /// Drive pin `name` from outside.
    fn drive(&mut self, name: &str, drive: Drive) -> &mut Self {
        let net = self.pin(name);
        let driver = match self.drivers.get(name) {
            Some(&driver) => driver,
            None => self.mcu.nets_mut().add_driver(net, self.bench),
        };
        self.drivers.insert(name.into(), driver);
        self.mcu.drive(driver, drive);
        self.settle()
    }

    fn idr(&mut self) -> u32 {
        self.mcu.read(GPIOA_IDR, Size::Word).unwrap()
    }
}

/// The configuration registers read as 0 after reset, MEM_MODE as main flash,
/// which the chip boots from.
///
/// RM0490 rev 6 sections 9.1.1 to 9.1.3 and table 41.
#[test]
fn the_configuration_registers_reset_to_0_when_booting_from_main_flash() {
    let mut b = bench();
    for offset in [reg::CFGR1, reg::CFGR2, reg::CFGR3] {
        assert_eq!(b.read(offset), Ok(0), "{offset:#x}");
    }
}

/// The Fm+ bits, IR_MOD, IR_POL and the remaps read back as written. They
/// are all read-write.
///
/// RM0490 rev 6 section 9.1.1.
#[test]
fn cfgr1_reads_back_what_was_written() {
    let mut b = bench();
    for value in [FMP, IR_POL | 0b10 << 6, PA11_RMP | PA12_RMP, 0b10, 0] {
        b.set(reg::CFGR1, value);
        assert_eq!(b.read(reg::CFGR1), Ok(value), "{value:#x}");
    }
}

/// MEM_MODE x0 is main flash, 01 system flash and 11 SRAM. The model has
/// main flash at address 0 only.
///
/// RM0490 rev 6 section 9.1.1.
#[test]
fn system_flash_or_sram_at_address_0_is_refused() {
    let mut b = bench();
    let refusal = refused("system flash or SRAM at address 0 (SYSCFG_CFGR1 MEM_MODE)");
    for mode in [0b01, 0b11] {
        assert_eq!(b.write(reg::CFGR1, mode), refusal);
    }
    assert_eq!(b.read(reg::CFGR1), Ok(0));
}

/// RM0490 rev 6 section 9.1.1: IR_MOD 11 is "Reserved".
#[test]
fn the_reserved_ir_mod_value_is_refused() {
    let mut b = bench();
    assert_eq!(
        b.write(reg::CFGR1, IR_MOD),
        refused("the reserved IR_MOD value 11 in SYSCFG_CFGR1")
    );
}

/// I2C2_FMP is reserved but on parts with I2C2, which the STM32C031 does not
/// have, and bits 2, 8 to 15 and 25 to 31 are reserved on every part.
///
/// RM0490 rev 6 section 9.1.1, and DS13867 rev 4 table 2.
#[test]
fn reserved_bits_of_cfgr1_are_refused() {
    let mut b = bench();
    for bit in [2, 8, 15, 21, 25, 31] {
        assert_eq!(b.write(reg::CFGR1, 1 << bit), refused("a reserved bit of SYSCFG_CFGR1"));
    }
}

/// LOCKUP_LOCK "is set by software and cleared by system reset": writing 0
/// leaves it set.
///
/// RM0490 rev 6 section 9.1.2.
#[test]
fn lockup_lock_is_cleared_only_by_a_reset() {
    let mut b = bench();
    b.set(reg::CFGR2, LOCKUP_LOCK).set(reg::CFGR2, 0);
    assert_eq!(b.read(reg::CFGR2), Ok(LOCKUP_LOCK));
    b.mcu.reset(Reset::External).unwrap();
    b.clock();
    assert_eq!(b.read(reg::CFGR2), Ok(0));
    assert_eq!(b.write(reg::CFGR2, 1 << 1), refused("a reserved bit of SYSCFG_CFGR2"));
}

/// None of SYSCFG_CFGR3's conditions names the STM32C031, which has to
/// keep it at its reset value.
///
/// RM0490 rev 6 section 9.1.3.
#[test]
fn cfgr3_is_reserved_on_the_stm32c031() {
    let mut b = bench();
    b.set(reg::CFGR3, 0);
    assert_eq!(b.write(reg::CFGR3, 0b01), refused("a reserved bit of SYSCFG_CFGR3"));
    assert_eq!(b.read(reg::CFGR3), Ok(0));
}

/// The interrupt line status registers are not modelled.
///
/// RM0490 rev 6 section 9.1.4.
#[test]
fn the_interrupt_line_status_registers_are_refused() {
    let mut b = bench();
    let fault = ComponentFault::Peripheral {
        peripheral: "SYSCFG".into(),
        fault: PeripheralFault::NoModel { register: Some("ITLINE0".into()), offset: 0x80 },
    };
    assert_eq!(b.read(0x80), Err(in_u1(fault)));
}

/// The APB bridge turns a narrower access into a word access, "the bridge
/// duplicates the 16- or 8-bit data", which the model does not do.
///
/// RM0490 rev 6 section 2.1, "AHB-to-APB bridge (APB)".
#[test]
fn accesses_narrower_than_a_word_are_refused() {
    let mut b = bench();
    let refusal = refused("an access to SYSCFG narrower than a word, which the APB bridge widens");
    assert_eq!(b.mcu.read(SYSCFG, Size::Byte), refusal);
    assert_eq!(b.mcu.write(SYSCFG, Size::Half, 0), refusal.map(|_: u32| ()));
}

/// RM0490 rev 6 section 6.4.15: SYSCFGEN enables SYSCFG's clock, and is 0
/// after reset.
#[test]
fn accesses_need_the_clock() {
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&parse_elf(SLEEP, EM_ARM).unwrap()).unwrap();
    let refusal = refused("SYSCFG with its clock disabled in RCC_APBENR2");
    assert_eq!(mcu.read(SYSCFG, Size::Word), refusal);
}

/// On the TSSOP20, whose pins carry PA11 and PA12 but not PA9 and PA10,
/// PA11_RMP and PA12_RMP put GPIOs PA9 and PA10 on those pins, as outputs
/// and as inputs.
///
/// RM0490 rev 6 section 9.1.1, and DS13867 rev 4 table 12 and its note 2:
/// "Pins PA9 and PA10 can be remapped in place of pins PA11 and PA12".
#[test]
fn the_remaps_put_pa9_and_pa10_on_the_pins_of_pa11_and_pa12() {
    let mut b = bench_of("STM32C031F6P");
    b.outputs(&[9, 10, 11, 12], 1 << 9 | 1 << 12);
    assert_eq!((b.level("PA11"), b.level("PA12")), (Level::Low, Level::High), "not remapped");
    b.set(reg::CFGR1, PA11_RMP | PA12_RMP);
    assert_eq!((b.level("PA11"), b.level("PA12")), (Level::High, Level::Low), "remapped");

    b.inputs(&[9, 10, 11, 12]).drive("PA11", Drive::High).drive("PA12", Drive::Low);
    assert_eq!(b.idr() >> 9 & 0b11, 0b01, "PA9 and PA10 read the pins");
    b.set(reg::CFGR1, 0);
    assert_eq!(b.idr() >> 11 & 0b11, 0b01, "PA11 and PA12 read them again");
}

/// On the LQFP48, whose pins carry PA9 and PA10 too, the remapped GPIOs'
/// own pins are "forced to analog mode": nothing drives them.
///
/// RM0490 rev 6 section 9.1.1.
#[test]
fn a_remap_leaves_the_pin_of_the_remapped_gpio_undriven() {
    let mut b = bench();
    b.outputs(&[9, 11], 1 << 9);
    assert_eq!((b.level("PA9"), b.level("PA11")), (Level::High, Level::Low));
    b.set(reg::CFGR1, PA11_RMP);
    assert_eq!((b.level("PA9"), b.level("PA11")), (Level::Floating, Level::High));
    b.set(reg::CFGR1, 0);
    assert_eq!((b.level("PA9"), b.level("PA11")), (Level::High, Level::Low), "back");
}

/// A reset clears PA11_RMP, which puts PA11 back on its pin.
///
/// RM0490 rev 6 section 9.1.1 and table 41: SYSCFG_CFGR1 resets to 0 but
/// for MEM_MODE.
#[test]
fn a_reset_ends_the_remaps() {
    let mut b = bench();
    b.set(reg::CFGR1, PA11_RMP);
    b.mcu.reset(Reset::External).unwrap();
    b.clock();
    b.drive("PA11", Drive::High).inputs(&[9, 11]);
    assert_eq!(b.idr() >> 9 & 0b101, 0b100, "PA11 reads its pin, and PA9 its own");
}

/// EXTI's line 9, on port A, sees GPIO PA9 on the pin of PA11 when PA11_RMP
/// is set before the line is armed.
///
/// RM0490 rev 6 sections 9.1.1, 14.5.1, 14.5.4 and 14.5.12.
#[test]
fn exti_sees_a_remapped_gpio_on_its_new_pin() {
    let mut b = bench_of("STM32C031F6P");
    b.set(reg::CFGR1, PA11_RMP).inputs(&[9]).drive("PA11", Drive::Low);
    b.mcu.write(EXTI_RTSR1, Size::Word, 1 << 9).unwrap();
    b.mcu.write(EXTI_IMR1, Size::Word, 0xFFF8_0000 | 1 << 9).unwrap();
    b.settle().drive("PA11", Drive::High);
    assert_eq!(b.mcu.read(EXTI_RPR1, Size::Word), Ok(1 << 9));
}

/// Neither document says whether remapping the GPIO of an armed EXTI line
/// is an edge on it, so the model refuses it.
#[test]
fn a_remap_under_an_armed_exti_line_is_refused() {
    let mut b = bench();
    b.inputs(&[9]).drive("PA9", Drive::Low).drive("PA11", Drive::Low);
    b.mcu.write(EXTI_RTSR1, Size::Word, 1 << 9).unwrap();
    b.mcu.write(EXTI_IMR1, Size::Word, 0xFFF8_0000 | 1 << 9).unwrap();
    b.settle();
    let fault = ComponentFault::Peripheral {
        peripheral: "EXTI".into(),
        fault: PeripheralFault::Unmodelled {
            what: "a SYSCFG remap of a pin under an EXTI line that can set its pending bit",
        },
    };
    let time = b.mcu.time_of_cycle(b.mcu.cycles() + 10);
    let result = b.write(reg::CFGR1, PA11_RMP).and_then(|()| b.mcu.run_to(time).map(|_| ()));
    assert_eq!(result, Err(in_u1(fault)));
}
