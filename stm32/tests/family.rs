//! A family of chips defined outside the crate, as another vendor's crate
//! does whose chips share some of the STM32's peripherals: it has the GPIO
//! port's model from here and an RCC of its own, its option for the pin NRST
//! has another name and one bit, and its datasheet gives no shortest pulse on
//! it.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::{Fault, PeripheralFault};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::clocks::FlashLimits;
use microsim_stm32::gate::Gate;
use microsim_stm32::hsi::Symbols;
use microsim_stm32::memory_map::MemoryMap;
use microsim_stm32::reset::NrstMode;
use microsim_stm32::{
    Config, Context, Description, Family, Model, ModelledRegister, Names, PeripheralDescription,
    Shared, Standalone, Stop, gpio,
};

const OTHER: Family = Family {
    name: "OTHER",
    model,
    flash_limits: FlashLimits::new(&[&[24_000_000, 48_000_000]]),
    lse_signals: ["LSE_IN", "LSE_OUT"],
    hse_signals: &[["HSE_IN", "HSE_OUT"]],
    watchdog_option: "DOG_SW",
    modelled_options: &[],
    hsi: Symbols { hz: 24_000_000, frequency: "fHSI", start_up: "tHSI" },
    msi: None,
    lsi_start_up: "tLSI",
    nrst_option: "RST_PIN",
    nrst_mode: |value| Ok(if value == 0 { NrstMode::Input } else { NrstMode::Gpio }),
    nrst_pulse: None,
    reset: microsim_stm32::reset::Traits::STM32,
    remaps: &[],
    strengths: &[],
    stops: None,
    freezes: |_| false,
    lsco_over_port: false,
    rtc_domain_output: None,
    factory: &[],
    calibration: |_, _| Vec::new(),
    unique_id: None,
    memory_map: MemoryMap::PLAIN,
    memories_add: |_, _| {},
    options_check: |_, _| Ok(()),
    temperature_sensor: false,
};

fn model(kind: &str) -> Option<Model> {
    match kind {
        "clocks" => Some(Model {
            add: add_rcc,
            registers: RCC_REGISTERS,
            signals: &[],
            optional: &[],
            unraised: &[],
        }),
        "port" => Some(Model {
            add: gpio::add,
            registers: gpio::REGISTERS,
            signals: &[],
            optional: &[],
            unraised: &[],
        }),
        _ => None,
    }
}

const RCC_REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "ENR", offset: 0x34, reset: Some(0) }];

/// An RCC with one register, whose bit 0 is GPIOA's clock.
struct Rcc {
    base: u32,
    names: Names,
    gpioa: Gate,
    enr: u32,
}

fn add_rcc(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let (base, names) = (description.base, Names::new(description));
    let rcc = Rcc { base, names, gpioa: cx.gate("GPIOA"), enr: 0 };
    cx.builder.peripheral(&description.name, base, base + description.size - 1, rcc);
}

impl MemoryMapped for Rcc {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        match addr - self.base {
            0x34 => Ok(self.enr),
            offset => Err(self.names.no_model(offset)),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match addr - self.base {
            0x34 => {
                self.enr = value & 1;
                cx.shared_mut::<Shared>().gates.set(self.gpioa, self.enr != 0);
                Ok(())
            }
            offset => Err(self.names.no_model(offset)),
        }
    }
}

impl Peripheral for Rcc {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.enr = 0;
        Ok(())
    }
}

const FILE: &str = r#"
spaces = ["main"]
registers_in = "main"
register_size = 32
widths = [32]
interrupt_base = 0
port = "GPIO{port}"

[symbols]
tRSTTEMPO = "Reset temporization after the power-on reset"
fLSI = "Frequency of the LSI oscillator"
fHSI = "Frequency of the HSI oscillator"
tHSI = "Start-up time of the HSI oscillator"
tLSI = "Start-up time of the LSI oscillator"

[document.DS1]
revision = "1"
title = "OTHER1 datasheet"
url = "https://example.com/ds1.pdf"
"#;

const RCC: &str = r#"
[register]
CFGR = { offset = 0x08, reset = 0, checked = true }
ENR = { offset = 0x34, reset = 0, checked = true }
"#;

const CHIP: &str = r#"
name = "OTHER1"
documents = ["DS1"]
signals = ["NRST", "SPARE"]

[core.arm]
cpuid = 0x410C_C601
priority_bits = 2
interrupts = 32
vtor = true
multiply_cycles = 1
reset_hz = 8_000_000

[memory]
flash = { space = "main", start = 0x0800_0000 }
sram = { space = "main", start = 0x2000_0000, size = 0x2000 }

[part]
OTHER1A = { package = "PKG2", memory = { flash = 0x4000 } }

[peripheral.RCC]
kind = "clocks"
base = 0x4002_1000
size = 0x400

[peripheral.GPIOA]
kind = "port"
base = 0x5000_0000
size = 0x400
gate = { register = "RCC.ENR", bit = 0 }

[peripheral.GPIOF]
kind = "port"
base = 0x5000_1400
size = 0x400

# DOG_SW = 1: the watchdog is started by software.
[fuse.USER]
at = 0
shipped = 0b01
checked = true

[fuse.USER.fields]
DOG_SW = 0
RST_PIN = 1

[pad]
PA5 = { functions = ["SPARE"], checked = true }
PF2 = { functions = ["NRST"], checked = true }

[package]
PKG2 = { count = 2, pins = { 1 = "PA5", 2 = "PF2" } }

[[thresholds]]
vcc = 1.8
low = { of_vcc = 0.3 }
high = { of_vcc = 0.7 }
checked = true

[[signal_thresholds.NRST]]
vcc = 1.8
low = { of_vcc = 0.3 }
high = { of_vcc = 0.7 }
checked = true

[parameter]
tRSTTEMPO = { type = "time", typical = "1 us", maximum = "2 us", checked = true }
fLSI = { type = "frequency", typical = "32 kHz", checked = true }
fHSI = { type = "frequency", typical = "24 MHz", checked = true }
tHSI = { type = "time", typical = "1 us", checked = true }
tLSI = { type = "time", typical = "80 us", checked = true }
"#;

/// The kind file of the G0's GPIO ports.
const PORT: &str = include_str!("../chips/g0/gpio.toml");

fn device() -> &'static Description {
    let chip = microsim_desc::load(FILE, &[("clocks", RCC), ("port", PORT)], CHIP).unwrap();
    Box::leak(Box::new(Description::new(OTHER, &chip, "OTHER1A").unwrap()))
}

fn run(program: &[u8]) -> (Standalone, Result<Stop, Fault>) {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    let stop = mcu.advance_to(Time::from_us(20));
    (mcu, stop)
}

/// The crate's GPIO port runs behind a clock gate that the other crate's
/// RCC opens.
#[test]
fn a_family_of_another_crate_uses_the_models_of_this_one_beside_its_own() {
    let (mcu, stop) = run(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40021034 @ RCC_ENR
            movs r1, #1
            str r1, [r0]
            ldr r0, =0x50000000 @ GPIOA_MODER: PA5 an output
            ldr r1, =0xFFFFF7FF
            str r1, [r0]
            movs r1, #0x20
            str r1, [r0, #0x18] @ GPIOA_BSRR
            b .
        "
    ));
    assert_eq!(stop, Ok(Stop::Deadline));
    assert_eq!(mcu.nets().level(mcu.pad("PA5").unwrap()), Level::High);
}

/// What the other crate's model does not implement faults by the name that
/// its description gives.
#[test]
fn a_model_of_another_crate_names_the_register_it_does_not_implement() {
    let (_, stop) = run(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40021008 @ RCC_CFGR
            ldr r1, [r0]
            b .
        "
    ));
    let text = stop.unwrap_err().to_string();
    assert!(text.contains("RCC") && text.contains("CFGR"), "{text}");
}

/// The family says which option NRST has and what its values mean: as the reset
/// pin, the pad has its pull-up. It need not have the STM32C0's option IRHEN.
#[test]
fn a_family_of_another_crate_has_its_own_nrst_mode_and_no_irhen() {
    assert!(!device().has_option("IRHEN"));
    for (mode, level) in [(0, Level::High), (1, Level::Floating)] {
        let config = Config::new(device()).option("RST_PIN", mode).skip_start_up();
        let mcu = Standalone::new(config).unwrap();
        assert_eq!(mcu.nets().level(mcu.pad("PF2").unwrap()), level, "RST_PIN {mode}");
    }
}

/// Without a shortest pulse in the datasheet, no pulse on NRST is too short.
#[test]
fn a_family_without_a_shortest_pulse_finds_none_too_short() {
    let config = Config::new(device()).option("RST_PIN", 0).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    let halt = thumb_asm!(".word 0x20001000, main\n.thumb_func\nmain: b .");
    mcu.load(&elf_parse(halt, EM_ARM).unwrap()).unwrap();
    let net = mcu.pad("PF2").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let button = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    mcu.driver_schedule(button, Drive::Low, Time::from_us(10));
    mcu.driver_schedule(button, Drive::HighZ, Time::from_us(10) + Time::from_ps(100));
    // A finding would be an error here.
    assert_eq!(mcu.advance_to(Time::from_us(20)), Ok(Stop::Deadline));
}

/// A chip with a core that this crate has no chips of is for the family's own
/// crate to build.
#[test]
fn a_chip_with_a_risc_v_core_is_not_built_as_an_mcu() {
    let (before, rest) = CHIP.split_once("[core.arm]").unwrap();
    let (_, after) = rest.split_once("reset_hz").unwrap();
    let chip = format!("{before}[core.qingkev2a]\nreset_hz{after}");
    let chip = microsim_desc::load(FILE, &[("clocks", RCC), ("port", PORT)], &chip).unwrap();
    let device = Box::leak(Box::new(Description::new(OTHER, &chip, "OTHER1A").unwrap()));
    let error = Standalone::new(Config::new(device)).err().unwrap().to_string();
    assert!(error.contains("its core is a QingKe V2A: build it with microsim-ch32"), "{error}");
}
