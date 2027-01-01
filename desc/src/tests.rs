//! The loader on two small samples written to the format: one like an
//! STM32, one like an AVR. Their values are made up to exercise the format.

use microsim_core::chip::{SpeedGrade, Supply};
use microsim_core::param::Param;
use microsim_core::sim::net::Electrical;

use super::*;

const ARM_FAMILY: &str = r#"
spaces = ["main"]
registers_in = "main"
register_size = 32
widths = [8, 16, 32]
interrupt_base = 0
port = "GPIO{port}"
sleep_modes = ["sleep", "stop"]

[symbols]
tRSTTEMPO = "Reset temporization"
fHSI48 = "Frequency of the HSI48 oscillator"
VPOR = "Threshold of the power-on reset"
"V(BOR)" = "Threshold of the brown-out reset"
RPU = "Pull-up of a pad"
DUTY = "Duty cycle"

[document.DS1]
revision = "4"
title = "SAMPLE32 datasheet"
url = "https://example.com/ds1.pdf"

[document.RM1]
revision = "6"
title = "SAMPLE32 reference manual"
url = "https://example.com/rm1.pdf"
"#;

const USART: &str = r#"
variants = ["full", "basic"]
widths = [32]
interrupts = ["global"]
signals = { TX = "out", RX = "in", CK = "inout" }

[register]
CR1 = { offset = 0x00, reset = 0x0000_0000, checked = true }
ISR = { offset = 0x1C, reset = "0x0X80_00C0" }
PRESC = { offset = 0x2C, reset = 0x0000_0000, variants = ["full"], checked = true }
"#;

const GPIO: &str = r#"
[register]
MODER = { offset = 0x00, reset = 0xFFFF_FFFF, checked = true }
IDR = { offset = 0x10, reset = "0x0000_XXXX", checked = true }
LCKR = { offset = 0x1C, reset = 0, widths = [32], checked = true }
"#;

const RCC: &str = r#"
interrupts = ["global"]

[register]
IOPENR = { offset = 0x34, reset = 0, checked = true }
APBENR1 = { offset = 0x3C, reset = 0, checked = true }
APBENR2 = { offset = 0x40, reset = 0, checked = true }
"#;

const ARM_CHIP: &str = r#"
name = "SAMPLE32"
documents = ["DS1", "RM1"]
signals = ["EVENTOUT"]

[core.arm]
cpuid = 0x410C_C601
priority_bits = 2
interrupts = 32
vtor = true
multiply_cycles = 1
io_port = [0x5000_0000, 0x5FFF_FFFF]
systick = { divider = 8, calibration = 1000 }
reset_hz = 12_000_000
checked = true

[memory]
flash = { start = 0x0800_0000, checked = true }
sram = { space = "main", start = 0x2000_0000, size = 0x3000, checked = true }

[part]
SAMPLE32F4 = { package = "TSSOP20", memory = { flash = 0x4000 }, checked = true }
SAMPLE32F6 = { package = "TSSOP20", memory = { flash = 0x8000 } }

[peripheral.RCC]
kind = "rcc"
base = 0x4002_1000
size = 0x400
interrupts = { global = 4 }
checked = true

[peripheral.USART1]
kind = "usart"
variant = "full"
base = 0x4001_3800
size = 0x400
interrupts = { global = 27 }
gate = { register = "RCC.APBENR2", bit = 14 }
checked = true

[peripheral.USART2]
kind = "usart"
variant = "basic"
base = 0x4000_4400
size = 0x400
interrupts = { global = 28 }
gate = { register = "RCC.APBENR1", bit = 17 }
checked = true

[peripheral.GPIOA]
kind = "gpio"
base = 0x5000_0000
size = 0x400
gate = { register = "RCC.IOPENR", bit = 0 }
reset = { MODER = 0xEBFF_FFFF }
checked = true

[peripheral.GPIOB]
kind = "gpio"
base = 0x5000_0400
size = 0x400
gate = { register = "RCC.IOPENR", bit = 1 }

[pad]
PA2 = { af = { 0 = ["USART1.CK", "EVENTOUT"], 1 = "USART2.TX" }, checked = true }
PB7 = { af = { 0 = "USART1.RX" } }

[package.TSSOP20]
count = 2
pins = { 1 = ["PB7", "PA2"], 3 = "PA2" }
checked = true

[parameter]
tRSTTEMPO = { type = "time", typical = "270 us", maximum = "500 us", conditions = "VDD rising", checked = true }
fHSI48 = { type = "frequency", minimum = "47.92 MHz", typical = "48 MHz", maximum = "48.08 MHz", checked = true }
VPOR = { type = "voltage", minimum = "1.96 V", typical = "2 V", maximum = "2.04 V" }
"V(BOR)" = { type = "voltage", minimum = "-300 mV", checked = true }
RPU = { type = "resistance", minimum = "25 kohm", typical = "40 kohm", maximum = "55 kohm", checked = true }
DUTY = { type = "ratio", minimum = "30 %", typical = "50 %", maximum = "70 %", checked = true }
"#;

const AVR_FAMILY: &str = r#"
spaces = ["program", "data", "eeprom"]
registers_in = "data"
register_size = 8
widths = [8]
interrupt_base = 1
port = "PORT{port}"
byte_names = ["L", "H"]

[symbols]
VPOR = "Threshold of the power-on reset"
RPU = "Pull-up of a pad"

[document.DS8]
revision = "B"
title = "SAMPLE8 datasheet"
url = "https://example.com/ds8.pdf"
"#;

const AVR_USART: &str = r#"
interrupts = ["RX", "UDRE", "TX"]
signals = { TXD = "out", RXD = "in", XCK = "inout" }

[register]
"UCSR{n}A" = { offset = 0, reset = 0x20, checked = true }
"UBRR{n}" = { offset = 4, size = 16, reset = 0x0000, checked = true }
"UDR{n}" = { offset = 6, reset = 0x00, checked = true }
"#;

const TC8: &str = r#"
interrupts = ["COMPA", "OVF"]
signals = { OCA = "out", T = "in" }

[register]
"TCCR{n}A" = { reset = 0x00, checked = true }
"TIFR{n}" = { reset = 0x00, fields = { "TOV{n}" = 1, "OCF{n}A" = 4 }, checked = true }
"#;

const CPU: &str = r#"
[register]
PRR = { offset = 0, reset = 0x00, checked = true }
"#;

const PORT: &str = r#"
[register]
"PIN{n}" = { offset = 0, reset = "0xXX", checked = true }
"DDR{n}" = { offset = 1, reset = 0x00, checked = true }
"PORT{n}" = { offset = 2, reset = 0x00, checked = true }
"#;

const EXINT: &str = r#"
signals = { "PCINT{i}" = "in", "INT{i}" = "in" }

[register]
PCICR = { offset = 0, reset = 0x00, checked = true }
"#;

const AVR_CHIP: &str = r#"
name = "SAMPLE8"
documents = ["DS8"]
signals = ["RESET"]

[core.avr]
instruction_set = "AVRe+"
signature = [0x1E, 0x95, 0x0F]
boot_words = [2048, 1024, 512, 256]
page_words = 64
nrww_words = 2048
spm_lock_bits = 0x3C
serial_number = [0x0E, 0x18]

[core.avr.clocks]
cksel = ["external", "reserved", "rc", "full_swing_crystal"]
external_max_hz = 20_000_000
full_swing_crystal_hz = [400_000, 20_000_000]
rc_by_osccal = [[0, 4_000_000], [127, 9_000_000], [128, 6_000_000]]

[memory]
flash = { space = "program", start = 0, size = 0x8000 }
sram = { space = "data", start = 0x100, size = 0x800 }

[peripheral.USART0]
kind = "usart"
n = 0
base = 0xC0
interrupts = { RX = 19, UDRE = 20, TX = 21 }
gate = { register = "CPU.PRR", bit = 1, off_when = 1 }
checked = true

[peripheral.TC0]
kind = "tc8"
n = 0
at = { TCCR0A = 0x44, TIFR0 = 0x35 }
interrupts = { COMPA = 15, OVF = 17 }
gate = { register = "CPU.PRR", bit = 5, off_when = 1 }
checked = true

[peripheral.TC2]
kind = "tc8"
n = 2
at = { TCCR2A = 0xB0, TIFR2 = 0x37 }
interrupts = { COMPA = 8, OVF = 10 }
checked = true

[peripheral.CPU]
kind = "cpu"
base = 0x64
checked = true

[peripheral.PORTD]
kind = "port"
n = "D"
base = 0x29
checked = true

[peripheral.EXINT]
kind = "exint"
base = 0x68
checked = true

[shared]
GTCCR = { at = 0x43, reset = 0x00, bits = 0x83, fields = { TSM = 7, PSR = "1:0" }, by = ["TC0", "TC2"], checked = true }

[pad]
PD0 = { functions = ["USART0.RXD", "EXINT.PCINT16"], checked = true }
PD6 = { functions = ["TC0.OCA", "EXINT.PCINT22"], checked = true }
ADC6 = { functions = [], port = false, checked = true }

[package.TQFP32]
count = 3
pins = { 19 = "ADC6", 30 = "PD0", 31 = "PD1" }
checked = true

[part]
SAMPLE8-AU = { package = "TQFP32", checked = true }
SAMPLE8RC-AU = { package = "TQFP32", fuses = { LOW = 0x52 }, locks = { LOCKBIT = 0xEC }, checked = true }

[fuse.HIGH]
at = 1
shipped = 0xD9
fields = { RSTDISBL = 7, BOOTSZ = "2:1", BOOTRST = 0 }

[fuse.LOW]
at = 0
shipped = 0x62
fields = { CKDIV8 = 7, CKOUT = 6, SUT = "5:4", CKSEL = "3:0" }
checked = true

[lock.LOCKBIT]
at = 0
shipped = 0xFF
fields = { BLB1 = "5:4", BLB0 = "3:2", LB = "1:0" }
checked = true

[[thresholds]]
vcc = 1.8
low = { of_vcc = 0.2 }
high = { of_vcc = 0.7 }
checked = true

[[thresholds]]
vcc = 2.7
low = { of_vcc = 0.2, volts = -0.1 }
high = { of_vcc = 0.2, volts = 0.9 }
checked = true

[[signal_thresholds.RESET]]
vcc = 1.8
low = { of_vcc = 0.1 }
high = { of_vcc = 0.9 }
checked = true
"#;

fn arm_kinds() -> Vec<(&'static str, &'static str)> {
    vec![("usart", USART), ("gpio", GPIO), ("rcc", RCC)]
}

fn avr_kinds() -> Vec<(&'static str, &'static str)> {
    vec![("usart", AVR_USART), ("tc8", TC8), ("cpu", CPU), ("port", PORT), ("exint", EXINT)]
}

fn arm() -> Chip {
    load(ARM_FAMILY, &arm_kinds(), ARM_CHIP).unwrap()
}

fn avr() -> Chip {
    load(AVR_FAMILY, &avr_kinds(), AVR_CHIP).unwrap()
}

/// `text` with `old`, which it has exactly once, replaced by `new`.
fn with(text: &str, old: &str, new: &str) -> String {
    assert_eq!(text.matches(old).count(), 1, "{old:?} is not in the sample once");
    text.replacen(old, new, 1)
}

/// The message of the error that loading the Arm sample gives, with `old` in
/// its chip file replaced by `new`.
fn arm_error(old: &str, new: &str) -> String {
    let error = load(ARM_FAMILY, &arm_kinds(), &with(ARM_CHIP, old, new)).unwrap_err();
    assert_eq!(error.file, "the chip file");
    error.message
}

/// As [`arm_error`], with the change in its family file.
fn family_error(old: &str, new: &str) -> String {
    let error = load(&with(ARM_FAMILY, old, new), &arm_kinds(), ARM_CHIP).unwrap_err();
    assert_eq!(error.file, "the family file");
    error.message
}

/// As [`arm_error`], for the AVR sample.
fn avr_error(old: &str, new: &str) -> String {
    let error = load(AVR_FAMILY, &avr_kinds(), &with(AVR_CHIP, old, new)).unwrap_err();
    assert_eq!(error.file, "the chip file");
    error.message
}

fn register<'a>(chip: &'a Chip, peripheral: &str, name: &str) -> &'a Register {
    let peripheral = chip.peripheral(peripheral).unwrap();
    peripheral.registers.iter().find(|register| register.name == name).unwrap()
}

#[test]
fn the_core_is_as_the_chip_file_gives_it() {
    let Core::Arm(core) = arm().core else { panic!("not an Arm core") };
    assert_eq!(core.cpuid, 0x410C_C601);
    assert_eq!((core.priority_bits, core.interrupts, core.vtor), (2, 32, true));
    assert_eq!(core.io_port, Some((0x5000_0000, 0x5FFF_FFFF)));
    assert_eq!(core.systick, Some(Systick { divider: 8, calibration: 1000 }));
    assert_eq!(core.reset_hz, 12_000_000);
    let Core::Avr(core) = avr().core else { panic!("not an AVR core") };
    assert_eq!(core.instruction_set, "AVRe+");
    let clocks = core.clocks.unwrap();
    assert_eq!(clocks.cksel, ["external", "reserved", "rc", "full_swing_crystal"]);
    assert_eq!(clocks.external_max_hz, 20_000_000);
    assert_eq!(clocks.full_swing_crystal_hz, Some((400_000, 20_000_000)));
    assert_eq!(clocks.low_frequency_crystal_ck, None);
    assert_eq!(clocks.rc_by_osccal, [(0, 4_000_000), (127, 9_000_000), (128, 6_000_000)]);
}

#[test]
fn an_io_port_that_ends_before_its_start_is_refused() {
    let message =
        arm_error("io_port = [0x5000_0000, 0x5FFF_FFFF]", "io_port = [0x5000_0000, 0x4F]");
    assert_eq!(message, "the core's I/O port ends at 0x0000004f, before its start at 0x50000000");
}

/// The Arm sample's core as an ARMv7-M one, with `fields` in its table.
fn armv7m(fields: &str) -> Result<Chip, Error> {
    let core = "[core.arm]\ncpuid = 0x410C_C601\npriority_bits = 2\ninterrupts = 32\nvtor = \
                true\nmultiply_cycles = 1\nio_port = [0x5000_0000, 0x5FFF_FFFF]\n";
    load(ARM_FAMILY, &arm_kinds(), &with(ARM_CHIP, core, &format!("[core.armv7m]\n{fields}")))
}

#[test]
fn an_armv7m_core_is_as_the_chip_file_gives_it() {
    let chip = armv7m(
        "cpuid = 0x410F_C241\npriority_bits = 4\ninterrupts = 85\ndsp = true\nfpu = \
         true\nmpu = false\nbit_band = true\n",
    );
    let Core::Armv7m(core) = chip.unwrap().core else { panic!("not an ARMv7-M core") };
    assert_eq!((core.cpuid, core.priority_bits, core.interrupts), (0x410F_C241, 4, 85));
    assert_eq!((core.dsp, core.fpu, core.mpu, core.bit_band), (true, true, false, true));
    assert_eq!(core.systick, Some(Systick { divider: 8, calibration: 1000 }));
}

/// 100166 0001-04 section 2.2: "Bits of priority, configurable from 3 to 8".
#[test]
fn an_armv7m_core_with_fewer_than_3_priority_bits_is_refused() {
    let error = armv7m(
        "cpuid = 0\npriority_bits = 2\ninterrupts = 32\ndsp = false\nfpu = \
                        false\nmpu = false\nbit_band = false\n",
    )
    .unwrap_err();
    assert!(error.message.contains("3 to 8 priority bits, not 2"), "{}", error.message);
}

/// 100166 0001-04 section 2.2: "External interrupts, configurable from 1 to
/// 240". The architecture allows up to 496 (DDI 0403E.e B3.4), but the
/// emulator's ARMv7-M core is the Cortex-M4's.
#[test]
fn an_armv7m_core_with_more_than_240_interrupts_is_refused() {
    let error = armv7m(
        "cpuid = 0\npriority_bits = 4\ninterrupts = 241\ndsp = false\nfpu = \
                        false\nmpu = false\nbit_band = false\n",
    )
    .unwrap_err();
    assert!(error.message.contains("1 to 240 interrupts, not 241"), "{}", error.message);
}

#[test]
fn an_interrupt_beyond_an_armv7m_cores_count_is_refused() {
    let fields = "cpuid = 0\npriority_bits = 4\ninterrupts = 28\ndsp = false\nfpu = \
                  false\nmpu = false\nbit_band = false\n";
    let error = armv7m(fields).unwrap_err();
    assert!(error.message.contains("but the core has 28"), "{}", error.message);
}

/// The fields of an ARMv8-M core: the STM32U5's, without its SysTick.
const ARMV8M: &str = "cpuid = 0x410F_D214\npriority_bits = 4\ninterrupts = 141\ndsp = true\n\
                      fpu = true\nmpu_regions = 8\n\
                      security = { sau_regions = 8, mpu_regions = 12 }\n";

/// The Arm sample's core as an ARMv8-M one, with `fields` in its table.
fn armv8m(fields: &str) -> Result<Chip, Error> {
    let core = "[core.arm]\ncpuid = 0x410C_C601\npriority_bits = 2\ninterrupts = 32\nvtor = \
                true\nmultiply_cycles = 1\nio_port = [0x5000_0000, 0x5FFF_FFFF]\n";
    load(ARM_FAMILY, &arm_kinds(), &with(ARM_CHIP, core, &format!("[core.armv8m]\n{fields}")))
}

fn armv8m_error(from: &str, to: &str) -> String {
    armv8m(&with(ARMV8M, from, to)).unwrap_err().message
}

#[test]
fn an_armv8m_core_is_as_the_chip_file_gives_it() {
    let Core::Armv8m(core) = armv8m(ARMV8M).unwrap().core else { panic!("not an ARMv8-M core") };
    assert_eq!((core.cpuid, core.priority_bits, core.interrupts), (0x410F_D214, 4, 141));
    assert_eq!((core.dsp, core.fpu, core.mpu_regions), (true, true, 8));
    assert_eq!(core.security, Some(Security { sau_regions: 8, mpu_regions: 12 }));
    assert_eq!(core.systick, Some(Systick { divider: 8, calibration: 1000 }));
}

/// 100230 0004-00 section A1.3: "No Armv8-M Security Extension" is an option.
#[test]
fn an_armv8m_core_may_be_without_the_security_extension() {
    let chip = armv8m(&with(ARMV8M, "security = { sau_regions = 8, mpu_regions = 12 }\n", ""));
    let Core::Armv8m(core) = chip.unwrap().core else { panic!("not an ARMv8-M core") };
    assert_eq!(core.security, None);
}

/// 100230 0004-00 section A1.3: "Between three and eight bits of interrupt
/// priority".
#[test]
fn an_armv8m_core_with_fewer_than_3_priority_bits_is_refused() {
    let message = armv8m_error("priority_bits = 4", "priority_bits = 2");
    assert!(message.contains("3 to 8 priority bits, not 2"), "{message}");
}

/// 100230 0004-00 section A1.3: "1-480 interrupts".
#[test]
fn an_armv8m_core_with_more_than_480_interrupts_is_refused() {
    let message = armv8m_error("interrupts = 141", "interrupts = 481");
    assert!(message.contains("1 to 480 interrupts, not 481"), "{message}");
}

/// 100230 0004-00 section A1.3: "0 region, 4 regions, 8 regions, 12 regions,
/// or 16 regions", for both MPUs.
#[test]
fn an_armv8m_core_with_an_mpu_of_another_size_is_refused() {
    for (from, to) in [("mpu_regions = 8\n", "mpu_regions = 6\n"), ("= 12 }", "= 6 }")] {
        let message = armv8m_error(from, to);
        assert!(message.contains("0, 4, 8, 12 or 16 regions, not 6"), "{message}");
    }
}

/// 100230 0004-00 section A1.3: "0 region, 4 regions, or 8 regions".
#[test]
fn an_armv8m_core_with_an_sau_of_another_size_is_refused() {
    let message = armv8m_error("sau_regions = 8", "sau_regions = 12");
    assert!(message.contains("0, 4 or 8 regions, not 12"), "{message}");
}

#[test]
fn an_interrupt_beyond_an_armv8m_cores_count_is_refused() {
    let message = armv8m_error("interrupts = 141", "interrupts = 28");
    assert!(message.contains("but the core has 28"), "{message}");
}

#[test]
fn a_w65c02s_core_has_no_options() {
    let arm_core =
        &ARM_CHIP[ARM_CHIP.find("[core.arm]").unwrap()..ARM_CHIP.find("[memory]").unwrap()];
    let text = with(ARM_CHIP, arm_core, "[core.w65c02s]\nchecked = true\n\n");
    let chip = load(ARM_FAMILY, &arm_kinds(), &text).unwrap();
    assert_eq!(chip.core, Core::W65c02s(W65c02sCore { checked: true }));
}

#[test]
fn an_msp430_core_has_no_options() {
    let arm_core =
        &ARM_CHIP[ARM_CHIP.find("[core.arm]").unwrap()..ARM_CHIP.find("[memory]").unwrap()];
    let text = with(ARM_CHIP, arm_core, "[core.msp430]\nchecked = true\n\n");
    let chip = load(ARM_FAMILY, &arm_kinds(), &text).unwrap();
    assert_eq!(chip.core, Core::Msp430(Msp430Core { checked: true }));
}

#[test]
fn an_msp430x_core_has_no_options() {
    let arm_core =
        &ARM_CHIP[ARM_CHIP.find("[core.arm]").unwrap()..ARM_CHIP.find("[memory]").unwrap()];
    let text = with(ARM_CHIP, arm_core, "[core.msp430x]\nchecked = true\n\n");
    let chip = load(ARM_FAMILY, &arm_kinds(), &text).unwrap();
    assert_eq!(chip.core, Core::Msp430x(Msp430Core { checked: true }));
}

/// The Arm sample with `core` in place of its own.
fn with_core(core: &str) -> Result<Chip, Error> {
    let arm_core =
        &ARM_CHIP[ARM_CHIP.find("[core.arm]").unwrap()..ARM_CHIP.find("[memory]").unwrap()];
    load(ARM_FAMILY, &arm_kinds(), &with(ARM_CHIP, arm_core, core))
}

/// The fields of a Hazard3: the RP2350's, with `interrupts`.
fn hazard3(interrupts: u32) -> String {
    format!(
        "reset_vector = 0x7DFC\nmtvec = 0x7FFC\ninterrupts = {interrupts}\nreset_hz = 11_000_000\n"
    )
}

#[test]
fn a_hazard3_core_is_as_the_chip_file_gives_it() {
    let chip = with_core(&format!("[core.hazard3]\n{}checked = true\n\n", hazard3(52))).unwrap();
    let core = Hazard3Core {
        reset_vector: 0x7DFC,
        mtvec: 0x7FFC,
        interrupts: 52,
        reset_hz: 11_000_000,
        checked: true,
    };
    assert_eq!((chip.core, chip.alternative_core), (Core::Hazard3(core), None));
}

/// Hazard3 86fc4e3, NUM_IRQS: "Minimum 1, maximum 512".
#[test]
fn a_hazard3_core_with_none_or_more_than_512_interrupts_is_refused() {
    for interrupts in [0, 513] {
        let error = with_core(&format!("[core.hazard3]\n{}\n", hazard3(interrupts))).unwrap_err();
        let expected = format!("a Hazard3 has 1 to 512 interrupts, not {interrupts}");
        assert_eq!(error.message, expected);
    }
    assert!(with_core(&format!("[core.hazard3]\n{}\n", hazard3(512))).is_ok());
}

/// The Arm sample's core with a Hazard3 as its alternative.
fn two_architectures(interrupts: u32) -> Result<Chip, Error> {
    let alternative = format!("[alternative_core.hazard3]\n{}\n[memory]", hazard3(interrupts));
    load(ARM_FAMILY, &arm_kinds(), &with(ARM_CHIP, "[memory]", &alternative))
}

#[test]
fn a_chip_may_have_an_alternative_core() {
    let chip = two_architectures(52).unwrap();
    assert!(matches!(chip.core, Core::Arm(_)));
    assert!(matches!(chip.alternative_core, Some(Core::Hazard3(_))));
    assert!(chip.unchecked().contains(&"alternative core".to_owned()));
}

#[test]
fn an_interrupt_beyond_the_alternative_cores_count_is_refused() {
    let message = two_architectures(28).unwrap_err().message;
    assert!(message.contains("but the core has 28"), "{message}");
}

#[test]
fn an_stm8_core_has_its_stack_pointer_after_reset() {
    let arm_core =
        &ARM_CHIP[ARM_CHIP.find("[core.arm]").unwrap()..ARM_CHIP.find("[memory]").unwrap()];
    let text = with(ARM_CHIP, arm_core, "[core.stm8]\nsp_reset = 0x03FF\n\n");
    let chip = load(ARM_FAMILY, &arm_kinds(), &text).unwrap();
    assert_eq!(chip.core, Core::Stm8(Stm8Core { sp_reset: 0x03FF, checked: false }));
}

#[test]
fn a_qingke_v2a_core_has_its_clock_after_reset() {
    let arm_core =
        &ARM_CHIP[ARM_CHIP.find("[core.arm]").unwrap()..ARM_CHIP.find("[memory]").unwrap()];
    let text = with(ARM_CHIP, arm_core, "[core.qingkev2a]\nreset_hz = 8_000_000\n\n");
    let chip = load(ARM_FAMILY, &arm_kinds(), &text).unwrap();
    let core = QingkeV2aCore { reset_hz: 8_000_000, checked: false };
    assert_eq!(chip.core, Core::QingkeV2a(core));
    assert!(chip.unchecked().contains(&"core".to_owned()));
}

#[test]
fn an_esp_risc_v_cpu_has_its_reset_vector_and_clock() {
    let arm_core =
        &ARM_CHIP[ARM_CHIP.find("[core.arm]").unwrap()..ARM_CHIP.find("[memory]").unwrap()];
    let core = "[core.esprv]\nreset_vector = 0x4000_0000\nreset_hz = 20_000_000\n\n";
    let chip = load(ARM_FAMILY, &arm_kinds(), &with(ARM_CHIP, arm_core, core)).unwrap();
    let core = EspRvCore { reset_vector: 0x4000_0000, reset_hz: 20_000_000, checked: false };
    assert_eq!(chip.core, Core::EspRv(core));
    assert!(chip.unchecked().contains(&"core".to_owned()));
}

#[test]
fn a_memory_is_in_the_only_space_unless_it_names_another() {
    let chip = arm();
    assert!(chip.memories.iter().all(|memory| memory.space == "main"));
    let chip = avr();
    let flash = chip.memories.iter().find(|memory| memory.name == "flash").unwrap();
    assert_eq!((flash.space.as_str(), flash.size), ("program", Some(0x8000)));
}

#[test]
fn a_memory_without_a_size_has_it_from_each_part() {
    let chip = arm();
    let flash = chip.memories.iter().find(|memory| memory.name == "flash").unwrap();
    assert_eq!(flash.size, None);
    let part = chip.parts.iter().find(|part| part.name == "SAMPLE32F6").unwrap();
    assert_eq!(part.memory["flash"], 0x8000);
    assert_eq!(part.package, "TSSOP20");
}

#[test]
fn a_memory_without_a_size_needs_it_from_every_part() {
    let message = arm_error(r#"memory = { flash = 0x8000 } }"#, r#"memory = {} }"#);
    assert!(message.contains("memory flash has no size"), "{message}");
}

#[test]
fn registers_with_an_offset_are_at_the_base_and_offset() {
    let chip = arm();
    assert_eq!(register(&chip, "USART2", "ISR").address, 0x4000_441C);
    assert_eq!(register(&chip, "GPIOA", "MODER").address, 0x5000_0000);
    let registers: Vec<_> =
        chip.peripheral("USART1").unwrap().registers.iter().map(|r| r.name.clone()).collect();
    assert_eq!(registers, ["CR1", "ISR", "PRESC"]);
}

#[test]
fn a_register_outside_its_variant_is_left_out() {
    let chip = arm();
    let names: Vec<_> =
        chip.peripheral("USART2").unwrap().registers.iter().map(|r| r.name.clone()).collect();
    assert_eq!(names, ["CR1", "ISR"]);
}

/// The Arm sample with `old` in its USART kind file replaced by `new`.
fn with_usart(old: &str, new: &str) -> Result<Chip, Error> {
    let usart = with(USART, old, new);
    let kinds = [("usart", &usart[..]), ("gpio", GPIO), ("rcc", RCC)];
    load(ARM_FAMILY, &kinds, ARM_CHIP)
}

/// The message of the error that the Arm sample gives with `old` in its USART
/// kind file replaced by `new`.
fn usart_error(old: &str, new: &str) -> String {
    let error = with_usart(old, new).unwrap_err();
    assert_eq!(error.file, "kind file usart");
    error.message
}

#[test]
fn a_register_may_have_an_offset_in_each_variant() {
    let chip = with_usart("offset = 0x1C", "offset = { full = 0x1C, basic = 0x18 }").unwrap();
    assert_eq!(register(&chip, "USART1", "ISR").address, 0x4001_381C);
    assert_eq!(register(&chip, "USART2", "ISR").address, 0x4000_4418);
}

#[test]
fn a_register_in_some_variants_needs_an_offset_in_those_only() {
    let chip = with_usart("offset = 0x2C", "offset = { full = 0x28 }").unwrap();
    assert_eq!(register(&chip, "USART1", "PRESC").address, 0x4001_3828);
}

#[test]
fn an_offset_by_variant_is_given_in_each_variant_of_the_register_and_no_other() {
    let message = usart_error("offset = 0x1C", "offset = { full = 0x1C }");
    assert!(message.contains("ISR has no offset in basic"), "{message}");
    let message = usart_error("offset = 0x2C", "offset = { full = 0x2C, basic = 0x28 }");
    assert!(message.contains("PRESC has an offset in basic, which it is not in"), "{message}");
    let message = usart_error("offset = 0x1C", "offset = { full = 0x1C, basic = 0x18, fast = 0 }");
    assert!(message.contains("ISR has an offset in fast, not a variant"), "{message}");
}

#[test]
fn a_kind_without_variants_has_no_offsets_by_variant() {
    let gpio = with(GPIO, "offset = 0x10", "offset = {}");
    let kinds = [("usart", USART), ("gpio", &gpio[..]), ("rcc", RCC)];
    let error = load(ARM_FAMILY, &kinds, ARM_CHIP).unwrap_err();
    assert_eq!(error.file, "kind file gpio");
    assert!(error.message.contains("IDR has an offset by variant, but the kind has none"));
}

#[test]
fn a_reset_value_may_leave_digits_undefined() {
    let chip = arm();
    assert_eq!(
        register(&chip, "USART2", "ISR").reset,
        Reset { value: 0x0080_00C0, defined: 0xF0FF_FFFF }
    );
    assert_eq!(register(&chip, "GPIOB", "IDR").reset, Reset { value: 0, defined: 0xFFFF_0000 });
    assert_eq!(register(&chip, "GPIOB", "MODER").reset, Reset { value: !0, defined: !0 });
}

/// As RM0490 rev 6 section 4.7.1 writes FLASH_ACR's reset value.
#[test]
fn a_reset_value_may_leave_single_bits_undefined() {
    let chip = load(
        ARM_FAMILY,
        &arm_kinds(),
        &with(
            ARM_CHIP,
            "reset = { MODER = 0xEBFF_FFFF }",
            "reset = { MODER = \"0b0000_0000_0000_010X_0000_0110_0000_0000\" }",
        ),
    )
    .unwrap();
    assert_eq!(
        register(&chip, "GPIOA", "MODER").reset,
        Reset { value: 0x0004_0600, defined: 0xFFFE_FFFF }
    );
}

#[test]
fn a_peripheral_can_change_its_kinds_reset_values() {
    let chip = arm();
    assert_eq!(register(&chip, "GPIOA", "MODER").reset.value, 0xEBFF_FFFF);
    assert_eq!(register(&chip, "GPIOB", "MODER").reset.value, 0xFFFF_FFFF);
}

/// The Arm sample with GPIOA's `bits` line, and the GPIO kind's MODER with
/// `kind_bits` after its reset value.
fn with_bits(kind_bits: &str, chip_bits: &str) -> Result<Chip, Error> {
    let gpio = with(GPIO, "reset = 0xFFFF_FFFF", &format!("reset = 0xFFFF_FFFF{kind_bits}"));
    let reset = "reset = { MODER = 0xEBFF_FFFF }";
    let chip = with(ARM_CHIP, reset, &format!("{reset}\n{chip_bits}"));
    load(ARM_FAMILY, &[("usart", USART), ("gpio", &gpio), ("rcc", RCC)], &chip)
}

/// The reset value may set bits that the register does not have, as RM0444
/// rev 6 section 13.5.12 has reserved bits of EXTI_IMR1 set after reset.
#[test]
fn a_kind_can_say_which_bits_a_register_has() {
    let chip = with_bits(", bits = 0x0000_FFFF", "").unwrap();
    assert_eq!(register(&chip, "GPIOA", "MODER").bits, Some(0xFFFF));
    assert_eq!(register(&chip, "GPIOA", "MODER").reset.value, 0xEBFF_FFFF);
    assert_eq!(register(&chip, "GPIOB", "MODER").bits, Some(0xFFFF));
}

#[test]
fn a_register_whose_bits_are_not_given_does_not_claim_any() {
    assert_eq!(register(&arm(), "GPIOA", "MODER").bits, None);
}

#[test]
fn a_peripheral_can_change_the_bits_its_registers_have() {
    let chip = with_bits(", bits = 0x0000_FFFF", "bits = { MODER = 0xFFFF_FFFF }").unwrap();
    assert_eq!(register(&chip, "GPIOA", "MODER").bits, Some(!0));
    assert_eq!(register(&chip, "GPIOB", "MODER").bits, Some(0xFFFF));
}

#[test]
fn bits_must_fit_their_register() {
    let error = with_bits(", bits = 0x1_0000_0000", "").unwrap_err();
    assert_eq!(error.file, "kind file gpio");
    assert!(error.message.contains("MODER's bits 0x100000000 are over 32"), "{}", error.message);
    let error = with_bits("", "bits = { MODER = 0x1_0000_0000 }").unwrap_err();
    assert!(error.message.contains("GPIOA.MODER's bits 0x100000000"), "{}", error.message);
    let narrow = "reset = 0, size = 16, bits = 0x1_0000, widths = [16]";
    let gpio = with(GPIO, "reset = 0, widths = [32]", narrow);
    let kinds = [("usart", USART), ("gpio", &gpio[..]), ("rcc", RCC)];
    let error = load(ARM_FAMILY, &kinds, ARM_CHIP).unwrap_err();
    assert!(error.message.contains("LCKR's bits 0x10000 are over 16"), "{}", error.message);
}

#[test]
fn bits_of_a_register_the_peripheral_lacks_are_refused() {
    let error = with_bits("", "bits = { MODR = 1 }").unwrap_err();
    assert!(error.message.contains("GPIOA gives bits of MODR"), "{}", error.message);
}

#[test]
fn access_widths_come_from_the_register_the_kind_or_the_family() {
    let chip = arm();
    assert_eq!(register(&chip, "GPIOA", "LCKR").widths, [32]);
    assert_eq!(register(&chip, "GPIOA", "MODER").widths, [8, 16, 32]);
    assert_eq!(register(&chip, "USART1", "CR1").widths, [32]);
}

#[test]
fn interrupts_are_numbered_from_0() {
    let chip = arm();
    let usart = chip.peripheral("USART2").unwrap();
    let global = Interrupt { name: "global".into(), number: 28, wakeup: vec![], source: 0 };
    assert_eq!(usart.interrupts, [global]);
    // The AVR family writes VectorNo, which counts RESET as 1.
    let chip = avr();
    let numbers: Vec<_> =
        chip.peripheral("USART0").unwrap().interrupts.iter().map(|i| i.number).collect();
    assert_eq!(numbers, [18, 19, 20]);
}

#[test]
fn gates_name_their_register_and_polarity() {
    let chip = arm();
    let gate = chip.peripheral("USART2").unwrap().gate.clone().unwrap();
    assert_eq!(
        gate,
        Gate {
            peripheral: "RCC".into(),
            register: "APBENR1".into(),
            bit: 17,
            on_when_set: true,
            on_at_reset: false,
        }
    );
    let chip = avr();
    let gate = chip.peripheral("TC0").unwrap().gate.clone().unwrap();
    assert!(!gate.on_when_set);
    assert_eq!((gate.register.as_str(), gate.bit), ("PRR", 5));
}

#[test]
fn n_takes_its_place_in_register_names() {
    let chip = avr();
    assert_eq!(register(&chip, "USART0", "UCSR0A").address, 0xC0);
    assert_eq!(register(&chip, "TC2", "TCCR2A").address, 0xB0);
}

#[test]
fn the_chip_places_registers_without_an_offset() {
    let chip = avr();
    let names: Vec<_> =
        chip.peripheral("TC0").unwrap().registers.iter().map(|r| r.address).collect();
    assert_eq!(names, [0x35, 0x44]);
}

#[test]
fn a_wide_register_has_its_bytes_named_where_the_family_names_them() {
    let chip = avr();
    let ubrr = register(&chip, "USART0", "UBRR0");
    assert_eq!((ubrr.address, ubrr.size), (0xC4, 16));
    assert_eq!(ubrr.byte_names, ["UBRR0L", "UBRR0H"]);
    assert!(register(&chip, "USART0", "UDR0").byte_names.is_empty());
}

#[test]
fn a_shared_register_names_the_peripherals_that_use_it() {
    let chip = avr();
    let [gtccr] = &chip.shared[..] else { panic!("not one shared register") };
    assert_eq!((gtccr.register.name.as_str(), gtccr.register.address), ("GTCCR", 0x43));
    assert_eq!(gtccr.by, ["TC0", "TC2"]);
}

#[test]
fn a_shared_register_has_the_bits_the_chip_file_gives() {
    let chip = avr();
    assert_eq!(chip.shared[0].register.bits, Some(0x83));
    let message = avr_error("bits = 0x83, fields", "bits = 0x183, fields");
    assert!(message.contains("GTCCR's bits 0x183 are over 8 bits"), "{message}");
}

#[test]
fn a_register_names_some_of_its_bits() {
    let chip = avr();
    let named = |register: &Register| -> Vec<(String, u32)> {
        register.fields.iter().map(|field| (field.name.clone(), field.mask())).collect()
    };
    let field = |name: &str, mask| (name.to_owned(), mask);
    assert_eq!(
        named(register(&chip, "TC0", "TIFR0")),
        [field("TOV0", 1 << 1), field("OCF0A", 1 << 4)]
    );
    assert_eq!(named(register(&chip, "TC0", "TCCR0A")), []);
    assert_eq!(named(&chip.shared[0].register), [field("PSR", 0b11), field("TSM", 1 << 7)]);
}

#[test]
fn the_fields_of_a_register_are_apart_and_among_its_bits() {
    let message = avr_error("TSM = 7", "TSM = 8");
    assert!(message.contains("GTCCR's TSM has bit 8, past its 8"), "{message}");
    let message = avr_error("TSM = 7", "TSM = 1");
    assert!(message.contains("GTCCR's TSM overlaps another"), "{message}");
    let message = avr_error("TSM = 7", "TSM = 6");
    assert!(message.contains("GTCCR's TSM is not in its bits"), "{message}");
}

#[test]
fn pads_carry_peripheral_signals_with_their_directions() {
    let chip = arm();
    let pad = chip.pad("PA2").unwrap();
    assert_eq!(pad.port, Some(PortBit { peripheral: "GPIOA".into(), bit: 2 }));
    assert_eq!(
        pad.functions,
        [
            Function {
                af: Some(0),
                peripheral: Some("USART1".into()),
                signal: "CK".into(),
                direction: Some(Direction::InOut),
            },
            Function { af: Some(0), peripheral: None, signal: "EVENTOUT".into(), direction: None },
            Function {
                af: Some(1),
                peripheral: Some("USART2".into()),
                signal: "TX".into(),
                direction: Some(Direction::Out),
            },
        ]
    );
}

#[test]
fn avr_pads_list_their_functions_without_numbers() {
    let chip = avr();
    let pad = chip.pad("PD0").unwrap();
    assert_eq!(pad.port, Some(PortBit { peripheral: "PORTD".into(), bit: 0 }));
    let functions: Vec<_> =
        pad.functions.iter().map(|f| (f.af, f.signal.as_str(), f.direction)).collect();
    assert_eq!(
        functions,
        [(None, "RXD", Some(Direction::In)), (None, "PCINT16", Some(Direction::In))]
    );
}

#[test]
fn a_package_maps_pins_to_one_pad_or_several() {
    let chip = arm();
    let package = &chip.packages[0];
    assert_eq!(package.name, "TSSOP20");
    assert_eq!(
        package.pins,
        [
            ("1".to_owned(), vec!["PB7".to_owned(), "PA2".to_owned()]),
            ("3".to_owned(), vec!["PA2".to_owned()])
        ]
    );
}

#[test]
fn what_is_not_checked_is_listed() {
    assert_eq!(
        arm().unchecked(),
        [
            "part SAMPLE32F6",
            "peripheral GPIOB",
            "register USART1.ISR",
            "register USART2.ISR",
            "pad PB7",
            "parameter VPOR",
        ]
    );
    assert_eq!(avr().unchecked(), ["core", "memory flash", "memory sram", "fuse HIGH"]);
}

#[test]
fn a_register_is_checked_only_if_its_peripheral_is() {
    let chip = arm();
    assert!(register(&chip, "GPIOA", "MODER").checked);
    assert!(!register(&chip, "GPIOB", "MODER").checked);
}

#[test]
fn unknown_keys_are_refused_in_every_file() {
    let error = load(&format!("endian = \"little\"\n{ARM_FAMILY}"), &arm_kinds(), ARM_CHIP);
    assert!(error.unwrap_err().message.contains("endian"));
    let gpio = with(GPIO, "IDR = { offset", "IDR = { access = \"r\", offset");
    let kinds = [("usart", USART), ("gpio", &gpio), ("rcc", RCC)];
    let error = load(ARM_FAMILY, &kinds, ARM_CHIP).unwrap_err();
    assert_eq!(error.file, "kind file gpio");
    assert!(error.message.contains("access"), "{error}");
    let message =
        arm_error("kind = \"gpio\"\nbase = 0x5000_0000", "kind = \"gpio\"\nbsae = 0x5000_0000");
    assert!(message.contains("bsae"), "{message}");
}

#[test]
fn a_peripheral_of_a_kind_without_a_file_is_refused() {
    let message = arm_error("kind = \"rcc\"", "kind = \"rcc2\"");
    assert!(message.contains("rcc2, which has no kind file"), "{message}");
}

#[test]
fn a_kind_given_twice_is_refused() {
    let kinds = [("usart", USART), ("usart", USART), ("gpio", GPIO), ("rcc", RCC)];
    assert_eq!(load(ARM_FAMILY, &kinds, ARM_CHIP).unwrap_err().message, "given twice");
}

#[test]
fn a_peripheral_names_a_variant_exactly_where_its_kind_has_them() {
    let message = arm_error("variant = \"basic\"\n", "");
    assert!(message.contains("USART2 names none of its variants"), "{message}");
    let message = arm_error("variant = \"basic\"", "variant = \"lite\"");
    assert!(message.contains("not a variant"), "{message}");
    let message = arm_error("kind = \"rcc\"", "kind = \"rcc\"\nvariant = \"full\"");
    assert!(message.contains("its kind has no variants"), "{message}");
}

#[test]
fn n_is_needed_exactly_where_names_hold_it() {
    let message = avr_error("kind = \"usart\"\nn = 0\n", "kind = \"usart\"\n");
    assert!(message.contains("USART0 has no n"), "{message}");
    let message = avr_error("kind = \"cpu\"", "kind = \"cpu\"\nn = 1");
    assert!(message.contains("CPU has an n"), "{message}");
}

#[test]
fn n_is_a_number_or_a_letter() {
    let chip = avr();
    let port = chip.peripheral("PORTD").unwrap();
    assert_eq!(port.n.as_deref(), Some("D"));
    let names: Vec<_> = port.registers.iter().map(|r| &r.name[..]).collect();
    assert_eq!(names, ["PIND", "DDRD", "PORTD"]);
    assert_eq!(chip.peripheral("USART0").unwrap().n.as_deref(), Some("0"));
    let message = avr_error("n = \"D\"", "n = \"d\"");
    assert!(message.contains("PORTD's n \"d\" is not a number or a letter"), "{message}");
    let message = avr_error("n = \"D\"", "n = \"DD\"");
    assert!(message.contains("is not a number or a letter"), "{message}");
}

#[test]
fn every_register_without_an_offset_is_placed_and_only_those() {
    let message = avr_error("at = { TCCR0A = 0x44, TIFR0 = 0x35 }", "at = { TCCR0A = 0x44 }");
    assert!(message.contains("TC0 does not place TIFR0"), "{message}");
    let message = avr_error(
        "at = { TCCR0A = 0x44, TIFR0 = 0x35 }",
        "at = { TCCR0A = 0x44, TIFR0 = 0x35, X = 1 }",
    );
    assert!(message.contains("TC0 places X"), "{message}");
    let message = avr_error("base = 0xC0", "base = 0xC0\nat = { UDR0 = 0xC6 }");
    assert!(message.contains("which has an offset"), "{message}");
}

#[test]
fn a_reset_value_for_a_register_the_peripheral_lacks_is_refused() {
    let message = arm_error("reset = { MODER = 0xEBFF_FFFF }", "reset = { MODR = 0xEBFF_FFFF }");
    assert!(message.contains("GPIOA resets MODR"), "{message}");
}

#[test]
fn a_reset_value_must_fit_its_register() {
    let message = arm_error("reset = { MODER = 0xEBFF_FFFF }", "reset = { MODER = 0x1_EBFF_FFFF }");
    assert!(message.contains("has over 32 bits"), "{message}");
    let message =
        arm_error("reset = { MODER = 0xEBFF_FFFF }", "reset = { MODER = \"0xEBFF_FFF\" }");
    assert!(message.contains("8 hexadecimal digits"), "{message}");
    let message =
        arm_error("reset = { MODER = 0xEBFF_FFFF }", "reset = { MODER = \"0xEBFF_FFFx\" }");
    assert!(message.contains("8 hexadecimal digits"), "{message}");
    let message = arm_error("reset = { MODER = 0xEBFF_FFFF }", "reset = { MODER = \"0b0101\" }");
    assert!(message.contains("32 binary digits"), "{message}");
    let digits = format!("{}2", "0".repeat(31));
    let message = arm_error(
        "reset = { MODER = 0xEBFF_FFFF }",
        &format!("reset = {{ MODER = \"0b{digits}\" }}"),
    );
    assert!(message.contains("32 binary digits"), "{message}");
    let message = arm_error("reset = { MODER = 0xEBFF_FFFF }", "reset = { MODER = \"EBFF_FFFF\" }");
    assert!(message.contains("is not 0x"), "{message}");
}

/// A kind may have other interrupts in each variant, of which a peripheral
/// numbers those of its own.
#[test]
fn a_kind_may_have_interrupts_by_variant() {
    let of_kind = |interrupts: &str| {
        let usart =
            USART.replace(r#"interrupts = ["global"]"#, &format!("interrupts = {interrupts}"));
        load(ARM_FAMILY, &[("usart", &usart), ("gpio", GPIO), ("rcc", RCC)], ARM_CHIP)
    };
    let chip = of_kind(r#"{ full = ["global"], basic = ["global"] }"#).unwrap();
    assert_eq!(chip.peripheral("USART2").unwrap().interrupts[0].name, "global");
    let message = of_kind(r#"{ full = ["global", "wake"], basic = ["global", "wake"] }"#);
    assert!(message.unwrap_err().message.contains("numbers the interrupts"));
    for interrupts in [r#"{ full = ["global"] }"#, r#"{ full = [], basic = [], other = [] }"#] {
        let message = of_kind(interrupts).unwrap_err().message;
        assert!(message.contains("the interrupts by variant are not those"), "{message}");
    }
}

#[test]
fn every_interrupt_of_the_kind_is_numbered_and_only_those() {
    let message = arm_error("interrupts = { global = 28 }", "interrupts = {}");
    assert!(message.contains("USART2 numbers the interrupts"), "{message}");
    let message =
        arm_error("interrupts = { global = 28 }", "interrupts = { global = 28, wake = 29 }");
    assert!(message.contains("USART2 numbers the interrupts"), "{message}");
}

#[test]
fn an_interrupt_wakes_the_chip_from_the_sleep_modes_it_names() {
    let text = with(
        ARM_CHIP,
        "interrupts = { global = 28 }",
        r#"interrupts = { global = { number = 28, wakeup = ["stop"] } }"#,
    );
    let chip = load(ARM_FAMILY, &arm_kinds(), &text).unwrap();
    let usart = chip.peripheral("USART2").unwrap();
    let wakeup = vec!["stop".into()];
    let global = Interrupt { name: "global".into(), number: 28, wakeup, source: 0 };
    assert_eq!(usart.interrupts, [global]);
}

#[test]
fn an_interrupt_gives_the_bit_of_its_first_source() {
    let text = with(
        ARM_CHIP,
        "interrupts = { global = 28 }",
        "interrupts = { global = { number = 28, source = 3 } }",
    );
    let chip = load(ARM_FAMILY, &arm_kinds(), &text).unwrap();
    let usart = chip.peripheral("USART2").unwrap();
    let global = Interrupt { name: "global".into(), number: 28, wakeup: vec![], source: 3 };
    assert_eq!(usart.interrupts, [global]);
}

#[test]
fn a_first_source_past_bit_31_is_refused() {
    let message = arm_error(
        "interrupts = { global = 28 }",
        "interrupts = { global = { number = 28, source = 32 } }",
    );
    assert!(message.contains("USART2's global has its first source at bit 32"), "{message}");
}

#[test]
fn a_wakeup_from_a_mode_the_family_does_not_name_is_refused() {
    let message = arm_error(
        "interrupts = { global = 28 }",
        r#"interrupts = { global = { number = 28, wakeup = ["standby"] } }"#,
    );
    assert!(message.contains(r#"USART2's global wakes from "standby""#), "{message}");
}

#[test]
fn an_interrupt_beyond_the_cores_count_is_refused() {
    let message = arm_error("interrupts = { global = 28 }", "interrupts = { global = 32 }");
    assert!(message.contains("but the core has 32"), "{message}");
}

#[test]
fn an_interrupt_before_the_familys_first_is_refused() {
    let message =
        avr_error("interrupts = { COMPA = 15, OVF = 17 }", "interrupts = { COMPA = 0, OVF = 17 }");
    assert!(message.contains("TC0's COMPA has number 0"), "{message}");
}

#[test]
fn a_gate_in_a_register_the_chip_lacks_is_refused() {
    let message = arm_error("RCC.APBENR1", "RCC.APBENR3");
    assert!(message.contains("RCC.APBENR3, which the chip does not have"), "{message}");
    let message = arm_error("RCC.APBENR1", "APBENR1");
    assert!(message.contains("is not P.R"), "{message}");
    let message = arm_error("bit = 17", "bit = 32");
    assert!(message.contains("gate is bit 32"), "{message}");
}

#[test]
fn overlapping_registers_are_refused() {
    let message = avr_error("at = { TCCR2A = 0xB0", "at = { TCCR2A = 0x44");
    assert!(message.contains("TC0.TCCR0A and TC2.TCCR2A overlap"), "{message}");
    let message = avr_error("GTCCR = { at = 0x43", "GTCCR = { at = 0x44");
    assert!(message.contains("overlap"), "{message}");
}

#[test]
fn overlapping_blocks_are_refused() {
    let message = arm_error("base = 0x5000_0400", "base = 0x5000_0200");
    assert!(message.contains("GPIOA's block and GPIOB's block overlap"), "{message}");
}

/// GPIOB of the sample, at `base` and sharing `shares`.
fn sharing(base: &str, shares: &str) -> String {
    let old = "[peripheral.GPIOB]\nkind = \"gpio\"\nbase = 0x5000_0400\n";
    let new = format!("[peripheral.GPIOB]\nkind = \"gpio\"\nbase = {base}\nshares = {shares:?}\n");
    with(ARM_CHIP, old, &new)
}

#[test]
fn peripherals_that_share_their_addresses_may_overlap() {
    let chip = load(ARM_FAMILY, &arm_kinds(), &sharing("0x5000_0000", "GPIOA")).unwrap();
    let [a, b] = ["GPIOA", "GPIOB"].map(|name| chip.peripheral(name).unwrap());
    assert_eq!((a.shares.as_deref(), b.shares.as_deref()), (None, Some("GPIOA")));
    assert_eq!(a.registers[0].address, b.registers[0].address);
}

#[test]
fn a_peripheral_that_shares_still_overlaps_no_other() {
    // USART2 is moved onto the two that share.
    let text = sharing("0x5000_0000", "GPIOA");
    let text = with(&text, "base = 0x4000_4400", "base = 0x5000_0000");
    let error = load(ARM_FAMILY, &arm_kinds(), &text).unwrap_err();
    assert!(error.message.contains("USART2's block overlap"), "{}", error.message);
}

#[test]
fn a_peripheral_shares_only_the_first_at_its_base() {
    for (base, shares, message) in [
        ("0x5000_0400", "GPIOA", "GPIOB shares GPIOA, which is at another base"),
        ("0x5000_0000", "GPIOC", "GPIOB shares GPIOC, which the chip does not have"),
        ("0x5000_0000", "GPIOB", "GPIOB shares GPIOB, which is not the first of those that share"),
    ] {
        let error = load(ARM_FAMILY, &arm_kinds(), &sharing(base, shares)).unwrap_err();
        assert_eq!(error.message, message);
    }
}

#[test]
fn a_register_outside_its_block_is_refused() {
    let message = arm_error("base = 0x4002_1000\nsize = 0x400", "base = 0x4002_1000\nsize = 0x40");
    assert!(message.contains("RCC's APBENR2 is outside its block"), "{message}");
}

#[test]
fn a_peripheral_may_repeat_its_registers_through_its_block() {
    let text = with(ARM_CHIP, "base = 0x4002_1000\n", "base = 0x4002_1000\nrepeat = 0x80\n");
    let chip = load(ARM_FAMILY, &arm_kinds(), &text).unwrap();
    assert_eq!(chip.peripheral("RCC").unwrap().repeat, Some(0x80));
    assert_eq!(arm().peripheral("RCC").unwrap().repeat, None);
}

#[test]
fn a_peripheral_may_have_a_clock_of_its_own() {
    let text = with(ARM_CHIP, "base = 0x4002_1000\n", "base = 0x4002_1000\nclock = 1_843_200\n");
    let chip = load(ARM_FAMILY, &arm_kinds(), &text).unwrap();
    assert_eq!(chip.peripheral("RCC").unwrap().clock, Some(1_843_200));
    assert_eq!(arm().peripheral("RCC").unwrap().clock, None);
}

#[test]
fn a_clock_of_0_hz_is_refused() {
    let message = arm_error("base = 0x4002_1000\n", "base = 0x4002_1000\nclock = 0\n");
    assert!(message.contains("RCC's clock is 0 Hz"), "{message}");
}

#[test]
fn a_repeating_peripheral_has_its_registers_in_the_first_copy() {
    let message = arm_error("base = 0x4002_1000\n", "base = 0x4002_1000\nrepeat = 0x40\n");
    assert!(message.contains("RCC's APBENR2 is past the first 0x40 bytes"), "{message}");
}

#[test]
fn a_repeating_peripheral_fills_its_block_with_whole_copies() {
    let message = arm_error("base = 0x4002_1000\n", "base = 0x4002_1000\nrepeat = 0x300\n");
    assert!(message.contains("RCC's size is not a multiple of 0x300"), "{message}");
    let message = arm_error("base = 0x4002_1000\n", "base = 0x4002_1000\nrepeat = 0\n");
    assert!(message.contains("RCC's size is not a multiple of 0x0"), "{message}");
}

#[test]
fn a_repeating_peripheral_has_a_base_and_a_size() {
    let message =
        arm_error("base = 0x4002_1000\nsize = 0x400\n", "base = 0x4002_1000\nrepeat = 0x80\n");
    assert!(message.contains("RCC repeats, but has no base and size"), "{message}");
}

#[test]
fn a_shared_register_is_used_by_two_peripherals_or_more() {
    let message = avr_error("by = [\"TC0\", \"TC2\"]", "by = [\"TC0\", \"TC1\"]");
    assert!(message.contains("used by TC1, not a peripheral"), "{message}");
    let message = avr_error("by = [\"TC0\", \"TC2\"]", "by = [\"TC0\"]");
    assert!(message.contains("by fewer than two"), "{message}");
}

#[test]
fn a_pad_of_a_port_the_chip_lacks_is_refused() {
    let message = arm_error("PB7 = {", "PC7 = {");
    assert!(message.contains("PC7 belongs to GPIOC"), "{message}");
    let message = arm_error("3 = \"PA2\"", "3 = \"PC2\"");
    assert!(message.contains("PC2 belongs to GPIOC"), "{message}");
    let message = arm_error("PB7 = {", "VDD = {");
    assert!(message.contains("VDD is not P, a letter and a number"), "{message}");
}

/// The Arm sample with its ports numbered, as an MSP430's are: GPIOA is
/// GPIO1, and PA2 is P1.2.
fn numbered_ports() -> String {
    // A name with a full stop is quoted, or TOML takes it as a dotted key.
    ARM_CHIP
        .replace("\nPA2 = {", "\n\"PA2\" = {")
        .replace("\nPB7 = {", "\n\"PB7\" = {")
        .replace("GPIOA", "GPIO1")
        .replace("GPIOB", "GPIO2")
        .replace("PA2", "P1.2")
        .replace("PB7", "P2.7")
}

#[test]
fn a_pad_of_a_numbered_port_is_p_a_digit_a_full_stop_and_its_bit() {
    let chip = load(ARM_FAMILY, &arm_kinds(), &numbered_ports()).unwrap();
    let pad = chip.pad("P1.2").unwrap();
    assert_eq!(pad.port, Some(PortBit { peripheral: "GPIO1".to_owned(), bit: 2 }));
    for wrong in ["P12", "P1.", "P1.x", "P1.32"] {
        let text = numbered_ports().replace("P1.2", wrong);
        let error = load(ARM_FAMILY, &arm_kinds(), &text).unwrap_err();
        assert!(error.message.contains("is not P, a letter and a number"), "{}", error.message);
    }
}

/// The Arm sample with one GPIO for all ports, as an LPC55S69 has: PA2 is
/// PIO0_2, and PB7 is PIO1_7.
fn one_gpio(family: &str, pad: &str) -> Result<Chip, Error> {
    let family = with(ARM_FAMILY, "port = \"GPIO{port}\"", family);
    let chip = ARM_CHIP.replace("PA2", pad).replace("PB7", "PIO1_7");
    load(&family, &arm_kinds(), &chip)
}

const ONE_GPIO: &str = "port = \"GPIOA\"\npad = \"PIO{port}_{bit}\"\nport_bits = 32";

#[test]
fn a_family_may_have_one_peripheral_for_the_bits_of_all_ports() {
    let chip = one_gpio(ONE_GPIO, "PIO0_2").unwrap();
    let bit = |pad: &str| chip.pad(pad).unwrap().port.clone().unwrap();
    assert_eq!(bit("PIO0_2"), PortBit { peripheral: "GPIOA".to_owned(), bit: 2 });
    assert_eq!(bit("PIO1_7"), PortBit { peripheral: "GPIOA".to_owned(), bit: 39 });
}

/// As an ESP32-C3 has it: PA2 is GPIO2, and PB7 is GPIO7.
#[test]
fn a_family_with_a_single_port_may_name_its_pads_by_the_bit_alone() {
    const SINGLE: &str = "port = \"GPIOA\"\npad = \"IO{bit}\"\nport_bits = 32";
    let load = |family: &str, pad: &str| {
        let family = with(ARM_FAMILY, "port = \"GPIO{port}\"", family);
        load(&family, &arm_kinds(), &ARM_CHIP.replace("PA2", pad).replace("PB7", "IO7"))
    };
    let chip = load(SINGLE, "IO12").unwrap();
    let bit = |pad: &str| chip.pad(pad).unwrap().port.clone().unwrap();
    assert_eq!(bit("IO12"), PortBit { peripheral: "GPIOA".to_owned(), bit: 12 });
    assert_eq!(bit("IO7"), PortBit { peripheral: "GPIOA".to_owned(), bit: 7 });
    for wrong in ["IO02", "IO2x", "PA2"] {
        let message = load(SINGLE, wrong).unwrap_err().message;
        assert!(message.contains("is not IO{bit}"), "{message}");
    }
    let message = load(&SINGLE.replace("GPIOA", "GPIO{port}"), "IO2").unwrap_err().message;
    assert!(message.contains("has no {port}, but port"), "{message}");
}

#[test]
fn a_pad_that_the_family_names_otherwise_is_refused() {
    for wrong in ["PA2", "PIO0", "PIO0_", "PIO_2", "PIO0_x", "PIO0_02", "PIO0_+2"] {
        // The pad's name is quoted, for what TOML takes in no bare key.
        let chip = ARM_CHIP.replace("\nPA2 = {", &format!("\n\"{wrong}\" = {{"));
        let chip = chip.replace("PA2", wrong).replace("PB7", "PIO1_7");
        let family = with(ARM_FAMILY, "port = \"GPIO{port}\"", ONE_GPIO);
        let error = load(&family, &arm_kinds(), &chip).unwrap_err();
        let expected = format!("{wrong} is not PIO{{port}}_{{bit}}, with a number for each");
        assert!(error.message.contains(&expected), "{}", error.message);
    }
    let error = one_gpio(ONE_GPIO, "PIO0_32").unwrap_err();
    assert!(error.message.contains("PIO0_32 is beyond the 32 bits of a port"), "{}", error.message);
}

#[test]
fn a_family_whose_pads_do_not_tell_the_port_and_the_bit_is_refused() {
    let message = |family: &str| one_gpio(family, "PIO0_2").unwrap_err().message;
    let error = message("port = \"GPIOA\"");
    assert!(error.contains("port \"GPIOA\" has no {port}, and no port_bits"), "{error}");
    for pad in ["PIO{port}", "PIO{bit}_{port}", "PIO{port}{bit}", "PIO{port}_{bit}x"] {
        let error = message(&ONE_GPIO.replace("PIO{port}_{bit}", pad));
        assert!(error.contains("is not {port}, then {bit} at its end"), "{error}");
    }
    let error = message(&ONE_GPIO.replace("32", "33"));
    assert!(error.contains("a port has 1 to 32 port_bits"), "{error}");
}

#[test]
fn an_msp430_s_interrupts_are_its_vectors_below_reset() {
    let arm_core =
        &ARM_CHIP[ARM_CHIP.find("[core.arm]").unwrap()..ARM_CHIP.find("[memory]").unwrap()];
    let msp430 = with(ARM_CHIP, arm_core, "[core.msp430]\n\n");
    let numbered = |number: u32| msp430.replace("global = 28", &format!("global = {number}"));
    assert!(load(ARM_FAMILY, &arm_kinds(), &numbered(30)).is_ok());
    let error = load(ARM_FAMILY, &arm_kinds(), &numbered(31)).unwrap_err();
    assert!(error.message.contains("USART2's global is 31"), "{}", error.message);
}

/// CPUX on the FR2xx has 64 vectors, from 0FF80h, of which 63 is reset's.
/// SLAU445I section 1.3.6.
#[test]
fn an_msp430x_s_interrupts_are_its_64_vectors_below_reset() {
    let arm_core =
        &ARM_CHIP[ARM_CHIP.find("[core.arm]").unwrap()..ARM_CHIP.find("[memory]").unwrap()];
    let msp430x = with(ARM_CHIP, arm_core, "[core.msp430x]\n\n");
    let numbered = |number: u32| msp430x.replace("global = 28", &format!("global = {number}"));
    assert!(load(ARM_FAMILY, &arm_kinds(), &numbered(62)).is_ok());
    let error = load(ARM_FAMILY, &arm_kinds(), &numbered(63)).unwrap_err();
    assert!(error.message.contains("USART2's global is 63"), "{}", error.message);
}

/// A pin's name is a string, as not every package numbers its pins: a
/// grid array has A1, and an exposed pad may have only a name.
#[test]
fn pins_are_in_the_order_of_their_numbers_and_then_of_their_letters() {
    let pins =
        r#"pins = { 10 = "PA2", EP = "PA2", A10 = "PA2", 2 = "PA2", A2 = "PA2", B1 = "PA2" }"#;
    let text = with(&with(ARM_CHIP, "count = 2", "count = 6"), PINS, pins);
    let chip = load(ARM_FAMILY, &arm_kinds(), &text).unwrap();
    let package = &chip.packages[0];
    let names: Vec<&str> = package.pins.iter().map(|(pin, _)| &pin[..]).collect();
    assert_eq!(names, ["2", "10", "A2", "A10", "B1", "EP"]);
    assert_eq!(package.pin("A10"), Some(&["PA2".to_owned()][..]));
    assert_eq!(package.pin("3"), None);
}

/// The sample's package line.
const PINS: &str = r#"pins = { 1 = ["PB7", "PA2"], 3 = "PA2" }"#;

/// The Arm sample with supplies, and `package` as its package's lines, with
/// its count.
fn supplied(package: &str) -> Result<Chip, Error> {
    let supply = r#"[supply]
VDD = { role = "positive", checked = true }
VDDA = { role = "analog", checked = true }
VSS = { role = "ground" }
VREF = { role = "reference", checked = true }

[package.TSSOP20]"#;
    let counted = format!("count = 2\n{PINS}");
    let text = with(&with(ARM_CHIP, "[package.TSSOP20]", supply), &counted, package);
    load(ARM_FAMILY, &arm_kinds(), &text)
}

#[test]
fn a_package_tells_its_supply_pins_from_those_with_pads() {
    let package = r#"pins = { 1 = ["PB7", "PA2"], 3 = "PA2", 5 = "VSS", 4 = ["VDD", "VDDA"] }"#;
    let chip = supplied(&format!("count = 4\n{package}")).unwrap();
    let names: Vec<_> =
        chip.supplies.iter().map(|supply| (&supply.name[..], supply.role)).collect();
    let roles = [Role::Positive, Role::Analog, Role::Reference, Role::Ground];
    assert_eq!(
        names,
        [("VDD", roles[0]), ("VDDA", roles[1]), ("VREF", roles[2]), ("VSS", roles[3])]
    );
    let package = &chip.packages[0];
    assert_eq!(package.pins.len(), 2);
    let both = vec!["VDD".to_owned(), "VDDA".to_owned()];
    assert_eq!(
        package.supplies,
        [("4".to_owned(), both), ("5".to_owned(), vec!["VSS".to_owned()])]
    );
    assert_eq!(package.pin("4"), None, "a supply is no pad");
    let pin = |pin: &str, name: &str, kind| SupplyPin {
        pin: pin.into(),
        name: name.into(),
        kind,
        range: None,
        speed: None,
        from: None,
    };
    let built = [pin("4", "VDD/VDDA", Supply::Positive), pin("5", "VSS", Supply::Ground)];
    assert_eq!(package.supply_pins(&chip.supplies), built);
    assert!(chip.unchecked().contains(&"supply VSS".to_owned()));
}

/// A reference may be left open, and nothing models a regulator's
/// capacitor. The chip needs the others.
#[test]
fn a_chip_needs_its_supplies_and_grounds_but_no_reference_or_capacitor() {
    let needed = [Role::Positive, Role::Analog, Role::Backup, Role::Ground];
    assert!(needed.iter().all(|role| role.required()));
    assert!(!Role::Reference.required() && !Role::Capacitor.required());
    assert!(needed[..3].iter().all(|role| role.positive()));
    assert!(!Role::Ground.positive() && !Role::Reference.positive());
    let kind = |role, apart| {
        let (from, range, speed) = (None, None, None);
        crate::Supply { name: "VDD".into(), role, apart, from, range, speed, checked: true }.kind()
    };
    assert!(needed[..3].iter().all(|&role| kind(role, false) == Supply::Positive));
    assert!(needed[..2].iter().all(|&role| kind(role, true) == Supply::Separate));
    assert_eq!(kind(Role::Backup, true), Supply::Backup);
    assert_eq!(kind(Role::Ground, false), Supply::Ground);
    assert_eq!(kind(Role::Capacitor, false), Supply::Optional);
}

/// The Arm sample with `supply` as its supplies, on pins 4 and 5, pin 4 with
/// `bonded`.
fn apart(supply: &str, bonded: &str) -> Result<Chip, Error> {
    let supply = format!("[supply]\n{supply}\n\n[package.TSSOP20]");
    let pins = format!(r#"pins = {{ 1 = ["PB7", "PA2"], 3 = "PA2", 4 = {bonded}, 5 = "VDDA" }}"#);
    let text = with(&with(ARM_CHIP, "[package.TSSOP20]", &supply), PINS, &pins);
    load(ARM_FAMILY, &arm_kinds(), &with(&text, "count = 2", "count = 4"))
}

/// A supply is on the net of the others unless the description says that it
/// may be apart. A pin bonded to one that may not is not apart either.
#[test]
fn a_supply_is_apart_only_if_all_that_its_pin_carries_are() {
    let supply = "VDD = { role = \"positive\" }\nVDDA = { role = \"analog\", apart = true }";
    let kinds = |bonded| {
        let chip = apart(supply, bonded).unwrap();
        chip.packages[0].supply_pins(&chip.supplies).iter().map(|pin| pin.kind).collect::<Vec<_>>()
    };
    assert_eq!(kinds(r#"["VDDA", "VDD"]"#), [Supply::Positive, Supply::Separate]);
    assert_eq!(kinds(r#""VDDA""#), [Supply::Separate; 2]);
}

/// Such as the RP2040's DVDD, which its regulator drives VREG_VOUT with.
#[test]
fn a_supply_that_the_chip_makes_names_the_pin_it_drives() {
    let made = |vdda: &str| {
        let vdda = format!("VDDA = {{ role = \"analog\", {vdda} }}");
        apart(&format!("VCAP = {{ role = \"capacitor\" }}\n{vdda}"), r#""VCAP""#)
    };
    let chip = made(r#"apart = true, from = "VCAP""#).unwrap();
    let pins = chip.packages[0].supply_pins(&chip.supplies);
    let from: Vec<_> = pins.iter().map(|pin| (&pin.name[..], pin.from.as_deref())).collect();
    assert_eq!(from, [("VCAP", None), ("VDDA", Some("VCAP"))]);
    let refused = |vdda| made(vdda).unwrap_err().message;
    let message = "VDDA is from VDD, which is not a capacitor's pin";
    assert_eq!(refused(r#"apart = true, from = "VDD""#), message);
    let message = "VDDA is from VCAP, but is not apart";
    assert_eq!(refused(r#"from = "VCAP""#), message);
}

/// A chip's grounds are one rail, and a pin it runs without is on any net.
#[test]
fn only_a_positive_supply_may_be_apart() {
    for role in ["ground", "reference", "capacitor"] {
        let supply = format!("VDDA = {{ role = \"{role}\", apart = true }}");
        let message = apart(&supply, r#""VDDA""#).unwrap_err().message;
        assert!(message.contains("VDDA is apart, but is no positive supply"), "{message}");
    }
}

/// The range from `minimum` to `maximum` millivolts, with no typical value.
fn millivolts(minimum: i64, maximum: i64) -> Limits<Voltage> {
    let [minimum, maximum] = [minimum, maximum].map(|mv| Some(Voltage::from_mv(mv)));
    Limits { minimum, typical: None, maximum }
}

/// A pin that carries two supplies has one voltage, which suits both.
#[test]
fn the_range_of_bonded_supplies_is_what_lies_in_both() {
    let supply = "VDD = { role = \"positive\", minimum = \"1.7 V\", maximum = \"3.6 V\" }\n\
                  VDDA = { role = \"analog\", minimum = \"1.62 V\", maximum = \"3.3 V\" }";
    let chip = apart(supply, r#"["VDD", "VDDA"]"#).unwrap();
    let pins = chip.packages[0].supply_pins(&chip.supplies);
    let ranges: Vec<_> = pins.iter().map(|pin| pin.range).collect();
    assert_eq!(ranges, [Some(millivolts(1700, 3300)), Some(millivolts(1620, 3300))]);
}

/// The Arm sample whose VDD is 1.8 V to 5.5 V, with `range` for its part F4.
fn ranged(range: &str) -> Result<Chip, Error> {
    ranged_as(r#"minimum = "1.8 V", maximum = "5.5 V""#, range)
}

/// The Arm sample whose VDD is as `vdd` says, with `range` for its part F4.
fn ranged_as(vdd: &str, range: &str) -> Result<Chip, Error> {
    let supply = format!(
        "[supply]\nVDD = {{ role = \"positive\", {vdd} }}\n\
         VSS = {{ role = \"ground\" }}\n\n[package.TSSOP20]"
    );
    let pins = r#"pins = { 1 = ["PB7", "PA2"], 3 = "PA2", 4 = "VDD", 5 = "VSS" }"#;
    let text = with(&with(ARM_CHIP, "[package.TSSOP20]", &supply), PINS, pins);
    let own = format!("{{ flash = 0x4000 }}, supply = {{ {range} }},");
    let text = with(&with(&text, "count = 2", "count = 4"), "{ flash = 0x4000 },", &own);
    load(ARM_FAMILY, &arm_kinds(), &text)
}

/// Such as the ATmega2560-16AU, which needs 4.5 V, and the ATmega2560V-8AU,
/// which runs from 1.8 V.
#[test]
fn a_part_may_have_a_supply_range_of_its_own() {
    let chip = ranged(r#"VDD = { minimum = "4.5 V" }"#).unwrap();
    let range = |part: &str| chip.supply_pins_of(chip.part(part).unwrap())[0].range;
    assert_eq!(range("SAMPLE32F4"), Some(millivolts(4500, 5500)));
    assert_eq!(range("SAMPLE32F6"), Some(millivolts(1800, 5500)));
}

#[test]
fn a_supply_range_that_cannot_hold_is_refused() {
    let refused = |range| ranged(range).unwrap_err().message;
    assert_eq!(
        refused(r#"VDD = { minimum = "6 V" }"#),
        "part SAMPLE32F4's supply VDD's minimum, 6 V, is above its maximum, 5.5 V"
    );
    assert_eq!(
        refused(r#"VCC = { minimum = "6 V" }"#),
        "part SAMPLE32F4 has a range for supply VCC, which the chip lacks"
    );
    assert_eq!(
        refused(r#"VSS = { maximum = "1 V" }"#),
        "VSS has a voltage, but is no positive supply"
    );
    let message = apart(r#"VDDA = { role = "ground", maximum = "1 V" }"#, r#""VDDA""#);
    assert_eq!(message.unwrap_err().message, "VDDA has a voltage, but is no positive supply");
}

/// The points of a speed grade, in millivolts and kilohertz.
fn points(speed: Option<&SpeedGrade>) -> Vec<(i64, u64)> {
    let points = speed.map_or(&[][..], SpeedGrade::points);
    points.iter().map(|(volts, clock)| (volts.as_uv() / 1000, clock.as_hz() / 1000)).collect()
}

/// Such as the ATmega168PV, and the ATmega168P, which is faster. The order in
/// the file does not matter, as 10 V is before 2 V there.
#[test]
fn a_supply_gives_the_clock_frequencies_it_allows_by_voltage() {
    let vdd = r#"maximum = "12 V", speed = { "2 V" = "4 MHz", "10 V" = "10 MHz" }"#;
    let chip = ranged_as(&format!(r#"minimum = "2 V", {vdd}"#), r#"VDD = { minimum = "3 V" }"#);
    let of = |chip: &Chip, part: &str| {
        points(chip.supply_pins_of(chip.part(part).unwrap())[0].speed.as_ref())
    };
    let chips = [(2000, 4000), (10_000, 10_000)];
    let chip = chip.unwrap();
    assert_eq!((of(&chip, "SAMPLE32F6"), of(&chip, "SAMPLE32F4")), (chips.into(), chips.into()));
    let own = r#"VDD = { minimum = "3 V", speed = { "3 V" = "20 MHz" } }"#;
    let chip = ranged_as(&format!(r#"minimum = "2 V", {vdd}"#), own).unwrap();
    assert_eq!(of(&chip, "SAMPLE32F6"), chips);
    assert_eq!(of(&chip, "SAMPLE32F4"), [(3000, 20_000)]);
}

#[test]
fn a_speed_that_leaves_voltages_out_is_refused() {
    let refused = |vdd: &str, part: &str| ranged_as(vdd, part).unwrap_err().message;
    let none = "VDD = {}";
    let [low, high] = [r#""2 V" = "4 MHz""#, r#""3 V" = "8 MHz""#];
    assert_eq!(
        refused(&format!(r#"minimum = "2 V", speed = {{ {high} }}"#), none),
        "supply VDD's speed: it is given from 3 V, above the minimum, 2 V"
    );
    assert_eq!(
        refused(&format!(r#"maximum = "5 V", speed = {{ {low} }}"#), none),
        "supply VDD's speed: the supply has no minimum voltage"
    );
    let from_low = format!(r#"minimum = "2 V", speed = {{ {low} }}"#);
    assert_eq!(
        refused(&from_low, r#"VDD = { minimum = "1.8 V" }"#),
        "part SAMPLE32F4's supply VDD's speed: it is given from 2 V, above the minimum, 1.8 V"
    );
    assert_eq!(
        refused(r#"minimum = "2 V", speed = { "2 V" = "4 MHz", "2.0 V" = "8 MHz" }"#, none),
        "supply VDD's speed: 8 MHz at 2 V is not above 4 MHz at 2 V"
    );
    for (points, why) in
        [(r#""2 A" = "4 MHz""#, "\"A\" is not"), (r#""2 V" = "4 MV""#, "\"MV\" is not")]
    {
        let message = refused(&format!(r#"minimum = "2 V", speed = {{ {points} }}"#), none);
        assert!(message.starts_with("supply VDD's speed: ") && message.contains(why), "{message}");
    }
}

#[test]
fn a_package_with_a_count_accounts_for_every_pin() {
    let pins = r#"pins = { 1 = ["PB7", "PA2"], 3 = "PA2", 4 = "VDD", 5 = "VSS" }"#;
    let chip = supplied(&format!("count = 6\nunconnected = [\"6\", \"2\"]\n{pins}")).unwrap();
    let package = &chip.packages[0];
    assert_eq!(
        (package.count, &package.unconnected[..]),
        (6, &["2".to_owned(), "6".to_owned()][..])
    );
    let message = supplied(pins).unwrap_err().message;
    assert!(message.contains("missing field `count`"), "{message}");

    let message =
        supplied(&format!("count = 6\nunconnected = [\"2\"]\n{pins}")).unwrap_err().message;
    assert!(message.contains("package TSSOP20 has 6 pins, and lists 5"), "{message}");
}

#[test]
fn a_pin_is_not_a_pad_and_a_supply_or_unconnected_and_something() {
    let error = |package: &str| supplied(&format!("count = 1\n{package}")).unwrap_err().message;
    let message = error(r#"pins = { 1 = ["PB7", "VDD"] }"#);
    assert!(
        message.contains("pin 1 of package TSSOP20 carries both a pad and a supply"),
        "{message}"
    );
    let message = error(r#"pins = { 1 = ["VDD", "VSS"] }"#);
    assert!(message.contains("pin 1 of package TSSOP20 bonds supplies of different"), "{message}");
    let message = error(
        r#"unconnected = ["3"]
pins = { 3 = "PA2" }"#,
    );
    assert!(message.contains("pin 3 of package TSSOP20 is unconnected, and carries"), "{message}");
    let message = error(
        r#"unconnected = ["2", "2"]
pins = { 3 = "PA2" }"#,
    );
    assert!(message.contains("lists an unconnected pin twice"), "{message}");
    let message = error(
        r#"unconnected = ["02"]
pins = { 3 = "PA2" }"#,
    );
    assert!(message.contains("a pin is a number, or letters and one"), "{message}");

    let message = arm_error(
        "[package.TSSOP20]",
        "[supply]\nPB7 = { role = \"ground\" }\n\n[package.TSSOP20]",
    );
    assert!(message.contains("PB7 is both a supply and a pad"), "{message}");
}

/// Each pin has one spelling, so that 1 and 01 are not two pins.
#[test]
fn a_pin_is_a_number_or_letters_and_a_number() {
    for pin in ["01", "0", "a1", "1A", "A01", "\"P 1\"", "\"\""] {
        let message = arm_error("3 = \"PA2\" }", &format!("{pin} = \"PA2\" }}"));
        assert!(message.contains("a pin is a number, or letters and one"), "{pin}: {message}");
    }
}

/// A pad that a package bonds without an entry of its own is a port's bit,
/// and nothing else.
#[test]
fn a_bare_pad_is_a_port_s_bit() {
    let chip = avr();
    let pd1 = chip.bare_pads.iter().find(|pad| pad.name == "PD1").unwrap();
    assert_eq!(pd1.port, Some(PortBit { peripheral: "PORTD".to_owned(), bit: 1 }));
    assert!(pd1.functions.is_empty());
    assert!(chip.pad("PD1").is_none());
    assert!(chip.bare_pads.iter().all(|pad| chip.pad(&pad.name).is_none()));
    assert!(chip.every_pad().any(|pad| pad.name == "PD1"));
    assert_eq!(chip.every_pad().count(), chip.pads.len() + chip.bare_pads.len());
}

#[test]
fn a_pad_of_no_port_says_so_and_a_package_may_carry_it() {
    let chip = avr();
    let adc6 = chip.pad("ADC6").unwrap();
    assert_eq!(adc6.port, None);
    let package = &chip.packages[0];
    assert_eq!(package.pins[0], ("19".to_owned(), vec!["ADC6".to_owned()]));
    // PD1 has no entry of its own, and is a port's bit.
    assert_eq!(package.pins[2], ("31".to_owned(), vec!["PD1".to_owned()]));
    let message = avr_error("ADC6 = {", "PD7 = {");
    assert!(message.contains("pad PD7 is a port's bit, but says it is not"), "{message}");
    let message = avr_error("19 = \"ADC6\"", "19 = \"ADC5\"");
    assert!(message.contains("ADC5 is not P, a letter and a number"), "{message}");
}

#[test]
fn a_family_without_ports_has_no_pads_that_are_a_ports_bits() {
    let family = with(ARM_FAMILY, "port = \"GPIO{port}\"\n", "");
    let error = load(&family, &arm_kinds(), ARM_CHIP).unwrap_err();
    assert!(
        error.message.contains("PA2 is a port's bit, but the family has no ports"),
        "{}",
        error.message
    );
}

#[test]
fn a_pad_has_alternate_functions_or_a_list() {
    let message = arm_error("PB7 = { af = { 0 = \"USART1.RX\" } }", "PB7 = {}");
    assert!(message.contains("neither af nor functions"), "{message}");
}

/// A pad is push-pull unless it says it is open-drain.
#[test]
fn a_pad_can_be_open_drain() {
    assert!(!avr().pad("PD0").unwrap().open_drain);
    let chip = with(
        AVR_CHIP,
        "PD6 = { functions = [\"TC0.OCA\", \"EXINT.PCINT22\"], checked = true }",
        "PD6 = { functions = [\"TC0.OCA\"], open_drain = true, checked = true }",
    );
    let chip = load(AVR_FAMILY, &avr_kinds(), &chip).unwrap();
    assert!(chip.pad("PD6").unwrap().open_drain);
}

/// A pad with alternate functions can carry a signal that no number
/// selects, after them.
#[test]
fn a_pad_can_have_alternate_functions_and_a_list() {
    let chip = with(
        ARM_CHIP,
        "PB7 = { af = { 0 = \"USART1.RX\" } }",
        "PB7 = { af = { 0 = \"USART1.RX\" }, functions = [\"EVENTOUT\"] }",
    );
    let chip = load(ARM_FAMILY, &arm_kinds(), &chip).unwrap();
    let signals: Vec<_> = chip
        .pad("PB7")
        .unwrap()
        .functions
        .iter()
        .map(|function| (function.af, function.signal.as_str()))
        .collect();
    assert_eq!(signals, [(Some(0), "RX"), (None, "EVENTOUT")]);
}

#[test]
fn an_alternate_function_number_is_at_most_15() {
    let message = arm_error("0 = \"USART1.RX\"", "16 = \"USART1.RX\"");
    assert!(message.contains("alternate function 16"), "{message}");
}

#[test]
fn a_pad_carries_only_signals_of_peripherals_or_the_chip() {
    let message = arm_error("\"USART1.RX\"", "\"USART3.RX\"");
    assert!(message.contains("USART3.RX, of no peripheral"), "{message}");
    let message = arm_error("\"USART1.RX\"", "\"USART1.RTS\"");
    assert!(message.contains("not a signal of its kind"), "{message}");
    let message = arm_error("\"USART1.RX\"", "\"MCO\"");
    assert!(message.contains("MCO, not a signal of the chip"), "{message}");
    let message = avr_error("EXINT.PCINT16", "EXINT.PCINT");
    assert!(message.contains("not a signal of its kind"), "{message}");
}

#[test]
fn a_part_comes_in_a_package_the_chip_has() {
    let message =
        arm_error("SAMPLE32F4 = { package = \"TSSOP20\"", "SAMPLE32F4 = { package = \"SO8\"");
    assert!(message.contains("SO8, not a package"), "{message}");
}

#[test]
fn a_family_with_impossible_rules_is_refused() {
    let family = with(ARM_FAMILY, "registers_in = \"main\"", "registers_in = \"io\"");
    let error = load(&family, &arm_kinds(), ARM_CHIP).unwrap_err();
    assert_eq!(error.file, "the family file");
    let family = with(ARM_FAMILY, "widths = [8, 16, 32]", "widths = [8, 16, 64]");
    assert!(load(&family, &arm_kinds(), ARM_CHIP).is_err());
    let family = with(ARM_FAMILY, "port = \"GPIO{port}\"", "port = \"GPIO\"");
    assert!(load(&family, &arm_kinds(), ARM_CHIP).is_err());
}

#[test]
fn a_register_cannot_take_accesses_wider_than_itself() {
    let tc8 = with(TC8, "\"TIFR{n}\" = { reset", "\"TIFR{n}\" = { widths = [16], reset");
    let kinds =
        [("usart", AVR_USART), ("tc8", &tc8), ("cpu", CPU), ("port", PORT), ("exint", EXINT)];
    let error = load(AVR_FAMILY, &kinds, AVR_CHIP).unwrap_err();
    assert_eq!(error.file, "kind file tc8");
    assert!(error.message.contains("cannot take 16-bit accesses"), "{error}");
}

#[test]
fn a_register_past_4_gb_is_refused() {
    // A block may end at 4 GB.
    let chip = load(
        ARM_FAMILY,
        &arm_kinds(),
        &with(ARM_CHIP, "base = 0x5000_0400\nsize = 0x400", "base = 0xFFFF_FC00\nsize = 0x400"),
    );
    assert!(chip.is_ok(), "{chip:?}");
    let message = arm_error("base = 0x5000_0400\nsize = 0x400", "base = 0xFFFF_FE00\nsize = 0x400");
    assert!(message.contains("GPIOB's block is past 4 GB"), "{message}");
    let message = arm_error("base = 0x5000_0400\nsize = 0x400\n", "base = 0xFFFF_FFF0\n");
    assert!(message.contains("GPIOB's IDR is past 4 GB"), "{message}");
}

#[test]
fn a_memory_is_in_one_of_the_familys_spaces() {
    let message = avr_error("space = \"program\"", "space = \"code\"");
    assert!(message.contains("memory flash is in code, not a space"), "{message}");
    let message = avr_error("space = \"program\", ", "");
    assert!(message.contains("memory flash names no space"), "{message}");
}

#[test]
fn a_part_sizes_only_memories_the_chip_has() {
    let message =
        arm_error("memory = { flash = 0x4000 }", "memory = { flash = 0x4000, eeprom = 1 }");
    assert!(message.contains("part SAMPLE32F4 sizes eeprom, not a memory"), "{message}");
}

#[test]
fn a_peripheral_with_a_size_has_a_base() {
    let message = avr_error(
        "at = { TCCR0A = 0x44, TIFR0 = 0x35 }",
        "at = { TCCR0A = 0x44, TIFR0 = 0x35 }\nsize = 2",
    );
    assert!(message.contains("TC0 has a size but no base"), "{message}");
}

#[test]
fn a_kind_register_in_a_variant_the_kind_lacks_is_refused() {
    let usart = with(USART, "variants = [\"full\"]", "variants = [\"fast\"]");
    let kinds = [("usart", &usart[..]), ("gpio", GPIO), ("rcc", RCC)];
    let error = load(ARM_FAMILY, &kinds, ARM_CHIP).unwrap_err();
    assert_eq!(error.file, "kind file usart");
    assert!(error.message.contains("PRESC is in fast, not a variant"), "{error}");
}

#[test]
fn a_register_wider_than_the_familys_byte_names_is_refused() {
    let usart = with(AVR_USART, "size = 16", "size = 24");
    let kinds =
        [("usart", &usart[..]), ("tc8", TC8), ("cpu", CPU), ("port", PORT), ("exint", EXINT)];
    let error = load(AVR_FAMILY, &kinds, AVR_CHIP).unwrap_err();
    assert!(error.message.contains("UBRR0 has more bytes than the family names"), "{error}");
}

#[test]
fn fuses_are_named_fields_of_bytes_in_the_order_of_their_addresses() {
    let chip = avr();
    let names: Vec<_> = chip.fuses.iter().map(|fuse| (&fuse.name[..], fuse.address)).collect();
    assert_eq!(names, [("LOW", 0), ("HIGH", 1)]);
    let low = chip.fuse("LOW").unwrap();
    assert_eq!((low.size, low.shipped, low.checked), (8, 0x62, true));
    let fields: Vec<_> =
        low.fields.iter().map(|field| (&field.name[..], field.bit, field.width)).collect();
    assert_eq!(fields, [("CKSEL", 0, 4), ("SUT", 4, 2), ("CKOUT", 6, 1), ("CKDIV8", 7, 1)]);
    assert_eq!(low.fields[1].mask(), 0x30);
}

#[test]
fn a_fuse_has_to_fit_its_byte() {
    let message = avr_error("shipped = 0x62", "shipped = 0x162");
    assert_eq!(message, "fuse LOW is shipped as more than 8 bits");
    let message = avr_error("CKDIV8 = 7,", "CKDIV8 = 8,");
    assert_eq!(message, "fuse LOW's CKDIV8 has bit 8, past its 8");
    let message = avr_error("SUT = \"5:4\"", "SUT = \"4:5\"");
    assert_eq!(message, "fuse LOW's SUT is \"4:5\", not \"high:low\"");
}

#[test]
fn fuses_do_not_overlap() {
    let message = avr_error("CKOUT = 6,", "CKOUT = 5,");
    assert_eq!(message, "fuse LOW's SUT overlaps another");
    let message = avr_error("BOOTRST = 0", "CKOUT = 0");
    assert_eq!(message, "there are two fuses CKOUT");
    let message = avr_error("at = 1", "at = 0");
    assert_eq!(message, "two fuses are at 0x0");
}

#[test]
fn a_fuse_forbids_sets_of_its_own_fields() {
    let fields = "fields = { CKDIV8 = 7, CKOUT = 6, SUT = \"5:4\", CKSEL = \"3:0\" }";
    let forbidding = |set: &str| format!("{fields}\nforbidden = [{set}]");
    let chip = with(AVR_CHIP, fields, &forbidding(r#"["CKDIV8", "CKOUT"]"#));
    let chip = load(AVR_FAMILY, &avr_kinds(), &chip).unwrap();
    assert_eq!(chip.fuse("LOW").unwrap().forbidden, [["CKDIV8", "CKOUT"]]);
    assert!(avr().fuse("LOW").unwrap().forbidden.is_empty());
    let message = avr_error(fields, &forbidding(r#"["CKDIV8", "BOOTRST"]"#));
    assert_eq!(message, "fuse LOW forbids BOOTRST, not its field");
}

#[test]
fn an_avr_core_has_its_signature_and_boot_sizes() {
    let Core::Avr(core) = avr().core else { panic!("not an AVR") };
    assert_eq!(core.signature, [0x1E, 0x95, 0x0F]);
    assert_eq!(core.boot_words, [2048, 1024, 512, 256]);
}

#[test]
fn an_avr_cores_vectors_take_two_words_unless_described() {
    let vector_words = |text: &str| {
        let chip = with(AVR_CHIP, "spm_lock_bits = 0x3C", text);
        let Core::Avr(core) = load(AVR_FAMILY, &avr_kinds(), &chip).unwrap().core else {
            panic!("not an AVR")
        };
        core.vector_words
    };
    assert_eq!(vector_words("spm_lock_bits = 0x3C"), 2);
    assert_eq!(vector_words("spm_lock_bits = 0x3C\nvector_words = 1"), 1);
}

#[test]
fn an_avr_core_has_its_flash_pages_and_no_read_while_write_section() {
    let Core::Avr(core) = avr().core else { panic!("not an AVR") };
    assert_eq!((core.page_words, core.nrww_words), (Some(64), Some(2048)));
}

#[test]
fn an_avr_core_has_the_lock_bits_that_spm_programs_and_its_serial_number() {
    let Core::Avr(core) = avr().core else { panic!("not an AVR") };
    assert_eq!((core.spm_lock_bits, core.serial_number), (Some(0x3C), Some((0x0E, 0x18))));
}

#[test]
fn spms_page_buffer_survives_an_eeprom_write_only_if_described() {
    let survives = |text: &str| {
        let chip = with(AVR_CHIP, "spm_lock_bits = 0x3C", text);
        let Core::Avr(core) = load(AVR_FAMILY, &avr_kinds(), &chip).unwrap().core else {
            panic!("not an AVR")
        };
        core.spm_buffer_survives_eeprom_write
    };
    assert!(!survives("spm_lock_bits = 0x3C"));
    assert!(survives("spm_lock_bits = 0x3C\nspm_buffer_survives_eeprom_write = true"));
}

#[test]
fn spm_ignores_what_is_no_command_only_if_described() {
    let ignores = |text: &str| {
        let chip = with(AVR_CHIP, "spm_lock_bits = 0x3C", text);
        let Core::Avr(core) = load(AVR_FAMILY, &avr_kinds(), &chip).unwrap().core else {
            panic!("not an AVR")
        };
        core.spm_ignores_other_commands
    };
    assert!(!ignores("spm_lock_bits = 0x3C"));
    assert!(ignores("spm_lock_bits = 0x3C\nspm_ignores_other_commands = true"));
}

#[test]
fn spm_erases_one_page_at_once_unless_described() {
    let pages = |text: &str| {
        let chip = with(AVR_CHIP, "spm_lock_bits = 0x3C", text);
        let Core::Avr(core) = load(AVR_FAMILY, &avr_kinds(), &chip).unwrap().core else {
            panic!("not an AVR")
        };
        core.spm_erase_pages
    };
    assert_eq!(pages("spm_lock_bits = 0x3C"), 1);
    assert_eq!(pages("spm_lock_bits = 0x3C\nspm_erase_pages = 4"), 4);
}

#[test]
fn lock_bits_are_described_as_fuses_are() {
    let chip = avr();
    let lock = &chip.locks[0];
    assert_eq!(
        (&lock.name[..], lock.address, lock.shipped, lock.checked),
        ("LOCKBIT", 0, 0xFF, true)
    );
    let fields: Vec<_> = lock.fields.iter().map(|field| (&field.name[..], field.mask())).collect();
    assert_eq!(fields, [("LB", 0x03), ("BLB0", 0x0C), ("BLB1", 0x30)]);
    let message = avr_error("BLB0 = \"3:2\"", "BLB0 = \"2:1\"");
    assert_eq!(message, "lock LOCKBIT's LB overlaps another");
    let unchecked = with(AVR_CHIP, "LB = \"1:0\" }\nchecked = true", "LB = \"1:0\" }");
    let chip = load(AVR_FAMILY, &avr_kinds(), &unchecked).unwrap();
    assert_eq!(chip.unchecked().last().map(String::as_str), Some("lock LOCKBIT"));
}

#[test]
fn a_part_is_shipped_with_the_chips_fuses_and_lock_bits_unless_it_gives_its_own() {
    let chip = avr();
    let shipped = |bytes: Vec<Fuse>| -> Vec<(String, u32)> {
        bytes.into_iter().map(|byte| (byte.name, byte.shipped)).collect()
    };
    let part = chip.part("SAMPLE8-AU").unwrap();
    assert_eq!(shipped(chip.fuses_of(part)), [("LOW".into(), 0x62), ("HIGH".into(), 0xD9)]);
    assert_eq!(shipped(chip.locks_of(part)), [("LOCKBIT".into(), 0xFF)]);
    let part = chip.part("SAMPLE8RC-AU").unwrap();
    assert_eq!(shipped(chip.fuses_of(part)), [("LOW".into(), 0x52), ("HIGH".into(), 0xD9)]);
    assert_eq!(shipped(chip.locks_of(part)), [("LOCKBIT".into(), 0xEC)]);
}

#[test]
fn a_part_ships_only_bytes_the_chip_has_and_within_their_size() {
    let message = avr_error("fuses = { LOW = 0x52 }", "fuses = { LOCKBIT = 0x52 }");
    assert_eq!(message, "part SAMPLE8RC-AU ships fuse LOCKBIT, which the chip lacks");
    let message = avr_error("locks = { LOCKBIT = 0xEC }", "locks = { LOW = 0xEC }");
    assert_eq!(message, "part SAMPLE8RC-AU ships lock LOW, which the chip lacks");
    let message = avr_error("fuses = { LOW = 0x52 }", "fuses = { LOW = 0x152 }");
    assert_eq!(message, "part SAMPLE8RC-AU ships fuse LOW as more than 8 bits");
}

#[test]
fn input_thresholds_are_parts_of_vcc_and_volts_by_supply() {
    let chip = avr();
    let given: Vec<_> = chip
        .thresholds
        .iter()
        .map(|t| (t.vcc, t.low.of_vcc, t.low.volts, t.high.of_vcc, t.high.volts, t.checked))
        .collect();
    assert_eq!(given, [(1.8, 0.2, 0.0, 0.7, 0.0, true), (2.7, 0.2, -0.1, 0.2, 0.9, true)]);
    assert_eq!(chip.thresholds[1].high.at(5.0), 1.9);
    let (vcc, thresholds) = chip.thresholds[1].by_supply();
    assert_eq!((vcc, thresholds.low.at(5.0), thresholds.high.at(5.0)), (2.7, 0.9, 1.9));
    assert!(arm().thresholds.is_empty());
    let unchecked = with(AVR_CHIP, "volts = 0.9 }\nchecked = true", "volts = 0.9 }");
    let chip = load(AVR_FAMILY, &avr_kinds(), &unchecked).unwrap();
    assert_eq!(chip.unchecked().last().map(String::as_str), Some("thresholds from 2.7 V"));
}

#[test]
fn a_signal_of_the_chip_has_input_thresholds_of_its_own() {
    let chip = avr();
    let reset = &chip.signal_thresholds["RESET"];
    let given: Vec<_> = reset.iter().map(|t| (t.vcc, t.low.at(5.0), t.high.at(5.0))).collect();
    assert_eq!(given, [(1.8, 0.5, 4.5)]);
    let unchecked = with(AVR_CHIP, "of_vcc = 0.9 }\nchecked = true", "of_vcc = 0.9 }");
    let chip = load(AVR_FAMILY, &avr_kinds(), &unchecked).unwrap();
    let unchecked = chip.unchecked();
    assert_eq!(unchecked.last().map(String::as_str), Some("thresholds of RESET from 1.8 V"));
}

#[test]
fn an_input_of_a_peripheral_has_input_thresholds_of_its_own() {
    let of = |signal: &str| {
        with(
            AVR_CHIP,
            "[[signal_thresholds.RESET]]",
            &format!("[[signal_thresholds.\"{signal}\"]]"),
        )
    };
    let chip = load(AVR_FAMILY, &avr_kinds(), &of("USART0.RXD")).unwrap();
    let rxd = &chip.signal_thresholds["USART0.RXD"];
    assert_eq!((rxd[0].low.at(5.0), rxd[0].high.at(5.0)), (0.5, 4.5));
    for (signal, what) in [
        ("USART0.TXD", "an output"),
        ("USART0.TOSC1", "a signal of another kind"),
        ("USART9.RXD", "no peripheral"),
    ] {
        let error = load(AVR_FAMILY, &avr_kinds(), &of(signal)).unwrap_err().to_string();
        let expected = format!("thresholds of {signal}, which is not a signal");
        assert!(error.ends_with(&expected), "{what}: {error}");
    }
}

#[test]
fn a_pad_has_input_thresholds_of_its_own() {
    let own =
        "PD0 = { thresholds = [{ vcc = 1.8, low = { of_vcc = 0.1 }, high = { of_vcc = 0.8 } }],";
    let with_own = with(AVR_CHIP, "PD0 = {", own);
    let chip = load(AVR_FAMILY, &avr_kinds(), &with_own).unwrap();
    let given = |pad: &str| {
        let pad = chip.pads.iter().find(|candidate| candidate.name == pad).unwrap();
        pad.thresholds.iter().map(|t| (t.vcc, t.low.at(5.0), t.high.at(5.0))).collect::<Vec<_>>()
    };
    assert_eq!(given("PD0"), [(1.8, 0.5, 4.0)]);
    assert_eq!(given("PD6"), [], "it has the chip's");
    assert!(chip.unchecked().contains(&"thresholds of pad PD0 from 1.8 V".to_owned()));
    let message = avr_error("PD0 = {", &own.replace("0.8", "0.05"));
    assert_eq!(
        message,
        "thresholds of pad PD0 from 1.8 V do not lie between the rails, low below high"
    );
}

#[test]
fn signal_thresholds_are_of_a_signal_and_checked_as_the_ports_are() {
    let message = avr_error("[[signal_thresholds.RESET]]", "[[signal_thresholds.HWB]]");
    assert_eq!(message, "thresholds of HWB, which is not a signal");
    let message = avr_error("high = { of_vcc = 0.9 }", "high = { of_vcc = 0.05 }");
    assert_eq!(
        message,
        "thresholds of RESET from 1.8 V do not lie between the rails, low below high"
    );
}

#[test]
fn a_register_can_select_other_input_thresholds() {
    let of = |high: &str| {
        let given = "[[alternative_thresholds.VSEL]]\nvcc = 1.6\nlow = { of_vcc = 0.3 }\n";
        format!("{AVR_CHIP}\n{given}high = {{ of_vcc = {high} }}\n")
    };
    let load = |chip: &str| load(AVR_FAMILY, &avr_kinds(), chip);
    let chip = load(&of("0.6")).unwrap();
    let [given] = &chip.alternative_thresholds["VSEL"][..] else { panic!("one supply") };
    assert_eq!((given.vcc, given.low.at(2.0), given.high.at(2.0)), (1.6, 0.6, 1.2));
    assert_eq!(chip.thresholds, avr().thresholds);
    assert!(chip.unchecked().contains(&"thresholds of VSEL from 1.6 V".to_owned()));
    let message = load(&of("0.2")).unwrap_err().to_string();
    let expected = "thresholds of VSEL from 1.6 V do not lie between the rails, low below high";
    assert!(message.ends_with(expected), "{message}");
}

#[test]
fn input_thresholds_come_in_the_order_of_their_supplies_and_lie_between_the_rails() {
    let message = avr_error("vcc = 2.7", "vcc = 1.8");
    assert_eq!(message, "thresholds from 1.8 V are not after the last");
    let message = avr_error("high = { of_vcc = 0.7 }", "high = { of_vcc = 0.1 }");
    assert_eq!(message, "thresholds from 1.8 V do not lie between the rails, low below high");
    let message = avr_error("high = { of_vcc = 0.7 }", "high = { of_vcc = 1.1 }");
    assert_eq!(message, "thresholds from 1.8 V do not lie between the rails, low below high");
    let message = avr_error("low = { of_vcc = 0.2 }", "low = { volts = -0.1 }");
    assert_eq!(message, "thresholds from 1.8 V do not lie between the rails, low below high");
}

#[test]
fn a_parameter_has_the_datasheets_values_in_the_unit_of_its_quantity() {
    let chip = arm();
    let symbols: Vec<_> = chip.parameters.iter().map(|parameter| &parameter.symbol[..]).collect();
    assert_eq!(symbols, ["DUTY", "RPU", "V(BOR)", "VPOR", "fHSI48", "tRSTTEMPO"]);
    let tempo = chip.parameter("tRSTTEMPO").unwrap();
    let limits = Limits {
        minimum: None,
        typical: Some(Time::from_us(270)),
        maximum: Some(Time::from_us(500)),
    };
    assert_eq!(tempo.time(), Some(limits));
    assert_eq!(tempo.values.quantity(), "time");
    assert_eq!((tempo.frequency(), tempo.voltage()), (None, None));
    assert_eq!(tempo.conditions.as_deref(), Some("VDD rising"));
    let hsi = chip.parameter("fHSI48").unwrap().frequency().unwrap();
    assert_eq!(hsi.minimum, Some(Frequency::from_khz(47_920)));
    assert_eq!(hsi.typical, Some(Frequency::from_mhz(48)));
    assert_eq!(hsi.maximum, Some(Frequency::from_khz(48_080)));
    let por = chip.parameter("VPOR").unwrap();
    assert_eq!(por.voltage().unwrap().maximum, Some(Voltage::from_mv(2_040)));
    assert_eq!((por.conditions.as_deref(), por.checked), (None, false));
    let bor = chip.parameter("V(BOR)").unwrap().voltage().unwrap();
    assert_eq!(bor, Limits { minimum: Some(Voltage::from_mv(-300)), typical: None, maximum: None });
    let pull_up = chip.parameter("RPU").unwrap().resistance().unwrap();
    assert_eq!(pull_up.typical, Some(Resistance::from_ohms(40_000)));
    let duty = chip.parameter("DUTY").unwrap();
    assert_eq!(duty.ratio().unwrap().maximum, Some(Ratio::from_percent(70)));
    assert_eq!(duty.values.quantity(), "ratio");
    assert_eq!(chip.parameter("tSTARTUP"), None);
    let checked: Vec<_> = chip.checked_parameters().into_iter().map(|p| p.symbol).collect();
    assert_eq!(checked, ["DUTY", "RPU", "V(BOR)", "fHSI48", "tRSTTEMPO"]);
    assert!(avr().parameters.is_empty());
}

#[test]
fn revisions_are_in_the_order_of_their_numbers() {
    assert!(arm().revisions.is_empty());
    let core = "[core.arm]";
    let revisions = "[revisions]\nA = 0x1001\nZ = 0x1000\n\n[core.arm]";
    let chip = load(ARM_FAMILY, &arm_kinds(), &with(ARM_CHIP, core, revisions)).unwrap();
    let revision = |name: &str, number| Revision { name: name.into(), number };
    assert_eq!(chip.revisions, [revision("Z", 0x1000), revision("A", 0x1001)]);
}

#[test]
fn two_revisions_with_one_number_are_refused() {
    let revisions = "[revisions]\nA = 0x1000\nZ = 0x1000\n\n[core.arm]";
    assert_eq!(arm_error("[core.arm]", revisions), "revisions A and Z are both 0x1000");
}

#[test]
fn a_parameter_has_the_description_of_its_symbol_in_the_family_file() {
    let mut chip = arm();
    assert_eq!(chip.parameter("tRSTTEMPO").unwrap().description, "Reset temporization");
    let part = "{ package = \"TSSOP20\", memory = { flash = 0x8000 } }";
    let own = "{ package = \"TSSOP20\", memory = { flash = 0x8000 }, \
               parameter.VPOR = { type = \"voltage\", typical = \"1 V\" } }";
    chip = load(ARM_FAMILY, &arm_kinds(), &with(ARM_CHIP, part, own)).unwrap();
    let part = chip.parts.iter().find(|part| part.name == "SAMPLE32F6").unwrap();
    assert_eq!(part.parameters[0].description, "Threshold of the power-on reset");
}

#[test]
fn a_parameter_without_a_description_is_refused() {
    let family = with(ARM_FAMILY, "VPOR = \"Threshold of the power-on reset\"\n", "");
    let error = load(&family, &arm_kinds(), ARM_CHIP).unwrap_err();
    assert_eq!(error.file, "the chip file");
    assert_eq!(error.message, "parameter VPOR has no description in the family's symbols");
}

#[test]
fn a_symbol_with_an_empty_description_is_refused() {
    assert_eq!(family_error("\"Duty cycle\"", "\" \""), "symbols has no description of DUTY");
}

#[test]
fn a_chip_has_the_documents_that_it_names_in_their_order() {
    let chip =
        load(ARM_FAMILY, &arm_kinds(), &with(ARM_CHIP, "[\"DS1\", \"RM1\"]", "[\"RM1\", \"DS1\"]"))
            .unwrap();
    let url = "https://example.com/rm1.pdf";
    let manual = Document::new("RM1", "6", "SAMPLE32 reference manual", url);
    let url = "https://example.com/ds1.pdf";
    let datasheet = Document::new("DS1", "4", "SAMPLE32 datasheet", url);
    assert_eq!(chip.documents, [manual, datasheet]);
}

#[test]
fn a_chip_names_documents_of_the_family_file_and_each_once() {
    let documents = "[\"DS1\", \"RM1\"]";
    assert_eq!(arm_error(documents, "[]"), "documents names none");
    let message = arm_error(documents, "[\"DS1\", \"RM2\"]");
    assert_eq!(message, "document RM2 is not in the family file");
    assert_eq!(arm_error(documents, "[\"DS1\", \"DS1\"]"), "document DS1 is given twice");
    let message = arm_error("documents = [\"DS1\", \"RM1\"]\n", "");
    assert!(message.contains("missing field `documents`"), "{message}");
}

#[test]
fn a_document_has_a_revision_a_title_and_a_url() {
    let message = "document DS1 has no revision or no title";
    assert_eq!(family_error("revision = \"4\"", "revision = \"\""), message);
    assert_eq!(family_error("title = \"SAMPLE32 datasheet\"", "title = \" \""), message);
    let message = family_error("https://example.com/ds1.pdf", "ds1.pdf");
    assert_eq!(message, "document DS1 has \"ds1.pdf\", which is no URL");
}

#[test]
fn a_parameter_needs_a_value() {
    let message = arm_error("minimum = \"-300 mV\", checked", "checked");
    assert_eq!(message, "parameter V(BOR) has no value: minimum, typical or maximum");
}

#[test]
fn a_parameter_needs_a_type_of_a_quantity() {
    let message = arm_error("\"V(BOR)\" = { type = \"voltage\", ", "\"V(BOR)\" = { ");
    assert!(message.contains("missing field `type`"), "{message}");
    let message = arm_error("type = \"time\"", "type = \"current\"");
    assert!(message.contains("unknown variant `current`"), "{message}");
    assert!(message.contains("`time`, `frequency`, `voltage`, `resistance`"), "{message}");
}

#[test]
fn a_parameters_values_are_in_the_units_of_its_type() {
    let message = arm_error("maximum = \"500 us\"", "maximum = \"500 Hz\"");
    assert!(message.contains("\"Hz\" is not a unit of time"), "{message}");
    let message = arm_error("typical = \"2 V\"", "typical = \"2 ms\"");
    assert!(message.contains("\"ms\" is not a unit of voltage: use uV, mV, V"), "{message}");
    let message = arm_error("maximum = \"500 us\"", "maximum = \"500\"");
    assert!(message.contains("\"500\""), "{message}");
    let message = arm_error("typical = \"48 MHz\"", "typical = \"48.0000001 MHz\"");
    assert!(message.contains("\"48.0000001 MHz\" is finer than can be told apart"), "{message}");
    let message = arm_error("maximum = \"500 us\"", "maximum = 500");
    assert!(message.contains("expected a string"), "{message}");
}

#[test]
fn a_parameters_values_are_in_order() {
    let message = arm_error("maximum = \"500 us\"", "maximum = \"0.2 ms\"");
    assert_eq!(message, "parameter tRSTTEMPO's typical, 270 µs, is above its maximum, 200 µs");
    let message = arm_error("typical = \"2 V\", maximum = \"2.04 V\"", "maximum = \"1.9 V\"");
    assert_eq!(message, "parameter VPOR's minimum, 1.96 V, is above its maximum, 1.9 V");
}

#[test]
fn an_unknown_key_of_a_parameter_is_refused() {
    let message = arm_error("conditions = \"VDD rising\"", "condition = \"VDD rising\"");
    assert!(message.contains("unknown field `condition`"), "{message}");
}

#[test]
fn a_parameters_symbol_is_in_ascii_without_spaces() {
    let message = arm_error("\"V(BOR)\"", "\"V BOR\"");
    assert_eq!(message, "parameter \"V BOR\" is not a symbol in ASCII, without spaces");
    let message = arm_error("\"V(BOR)\"", "\"tRSTTEMPOµ\"");
    assert_eq!(message, "parameter \"tRSTTEMPOµ\" is not a symbol in ASCII, without spaces");
}

#[test]
fn a_parameter_is_set_to_a_value_of_its_quantity_within_its_limits() {
    let chip = arm();
    let mut params = Params::default();
    let set = |params: &mut Params, symbol, value: &dyn param::Parameter| {
        let set = param_set("SAMPLE32", &chip.parameters, &[], params, symbol, value, false);
        set.map_err(|error| error.to_string())
    };
    set(&mut params, "tRSTTEMPO", &Param::Maximum).unwrap();
    set(&mut params, "fHSI48", &"48.01 MHz").unwrap();
    assert_eq!(
        set(&mut params, "tRSTTEMPO", &Param::Minimum),
        Err("parameter tRSTTEMPO: the datasheet gives no minimum, only a typical and a maximum"
            .into())
    );
    assert_eq!(
        set(&mut params, "VPOR", &Time::from_ms(1)),
        Err("parameter VPOR: 1 ms is a time, not a voltage".into())
    );
    assert_eq!(
        set(&mut params, "fHSI48", &"50 MHz"),
        Err("parameter fHSI48: 50 MHz is outside the datasheet's limits, 47.92 MHz to 48.08 MHz"
            .into())
    );
    assert_eq!(
        set(&mut params, "tSTARTUP", &Param::Typical),
        Err("the SAMPLE32 has no parameter tSTARTUP, only DUTY, RPU, V(BOR), VPOR, fHSI48, tRSTTEMPO".into())
    );
    let fhsi48 = chip.parameter("fHSI48").unwrap();
    assert!(fhsi48.set(&mut params, &"50 MHz", true).is_ok(), "forced");
}

#[test]
fn a_resistance_of_zero_is_refused() {
    let message = arm_error("minimum = \"25 kohm\"", "minimum = \"0 ohm\"");
    assert_eq!(message, "parameter RPU is a resistance of zero");
}

/// What PA2 and PB7 of the sample chip pull up and down through, in ohms, with
/// the parameters that `choose` sets.
fn pulls(
    choose: impl FnOnce(&mut dyn FnMut(&str, &str) -> Result<(), SetupError>),
) -> [[f64; 2]; 2] {
    let chip = arm();
    let pads = ["PA2", "PB7"].map(str::to_owned);
    let mut params = Params::default();
    params.all(Param::Typical);
    choose(&mut |symbol, value| {
        param_set("SAMPLE32", &chip.parameters, &pads, &mut params, symbol, &value, false)
    });
    let mut sim = Sim::new();
    let u1 = sim.component_add("U1", None);
    let drivers =
        PadDrivers::new(["RPU", "RPD"], &pads, &chip.outputs, &chip.parameters, &params, &sim, u1);
    let drivers = drivers.unwrap();
    ["PA2", "PB7"].map(|pad| {
        let electrical = drivers.of(pad).at(3.3);
        [electrical.pull_up, electrical.pull_down]
    })
}

/// The sample chip has no RPD, so its pull-downs are the placeholder.
#[test]
fn every_pad_of_a_chip_pulls_through_the_same_resistance() {
    let down = PadDrivers::default().of("PA2").at(3.3).pull_down;
    assert_eq!(pulls(|_| {}), [[40_000.0, down]; 2]);
    assert_eq!(pulls(|set| set("RPU", "50 kohm").unwrap()), [[50_000.0, down]; 2]);
}

#[test]
fn a_pad_can_have_a_pull_of_its_own() {
    let [[pa2, _], [pb7, _]] = pulls(|set| {
        set("RPU", "30 kohm").unwrap();
        set("RPU(PA2)", "50 kohm").unwrap();
    });
    assert_eq!((pa2, pb7), (50_000.0, 30_000.0));
}

#[test]
fn only_a_resistance_can_be_set_for_a_pad_and_only_for_one_of_the_chips() {
    let error = |symbol, value| {
        let mut error = String::new();
        pulls(|set| error = set(symbol, value).unwrap_err().to_string());
        error
    };
    assert_eq!(
        error("RPU(PA2)", "60 kohm"),
        "parameter RPU(PA2): 60 kΩ is outside the datasheet's limits, 25 kΩ to 55 kΩ"
    );
    let known = "only DUTY, RPU, V(BOR), VPOR, fHSI48, tRSTTEMPO";
    for (symbol, value) in [("RPU(PA9)", "40 kohm"), ("tRSTTEMPO(PA2)", "300 us")] {
        let expected = format!("the SAMPLE32 has no parameter {symbol}, {known}");
        assert_eq!(error(symbol, value), expected);
    }
}

#[test]
fn a_time_parameter_has_the_value_its_settings_choose() {
    let chip = arm();
    let mut sim = Sim::with_seed(1);
    let u1 = sim.component_add("U1", None);
    let tempo = chip.parameter("tRSTTEMPO").unwrap();
    let mut params = Params::default();
    params.all(Param::Maximum);
    assert_eq!(tempo.time_in(&params, &sim, u1), Ok(Time::from_us(500)));
    let error = chip.parameter("VPOR").unwrap().time_in(&params, &sim, u1);
    assert_eq!(error, Err("parameter VPOR is not a time".into()));
    let hsi = chip.parameter("fHSI48").unwrap().frequency_in(&params, &sim, u1);
    assert_eq!(hsi, Ok(Frequency::from_khz(48_080)));
    assert_eq!(
        tempo.frequency_in(&params, &sim, u1),
        Err("parameter tRSTTEMPO is not a frequency".into())
    );
    let duty = chip.parameter("DUTY").unwrap();
    assert_eq!(duty.ratio_in(&params, &sim, u1), Ok(Ratio::from_percent(70)));
    assert_eq!(tempo.ratio_in(&params, &sim, u1), Err("parameter tRSTTEMPO is not a ratio".into()));
}

#[test]
fn a_voltage_parameter_has_the_value_its_settings_choose() {
    let chip = arm();
    let mut sim = Sim::with_seed(1);
    let u1 = sim.component_add("U1", None);
    let por = chip.parameter("VPOR").unwrap();
    let mut params = Params::default();
    params.all(Param::Minimum);
    assert_eq!(por.voltage_in(&params, &sim, u1), Ok(Voltage::from_mv(1_960)));
    assert_eq!(
        chip.parameter("tRSTTEMPO").unwrap().voltage_in(&params, &sim, u1),
        Err("parameter tRSTTEMPO is not a voltage".into())
    );
}

/// Outputs for the sample chip.
const OUTPUTS: &str = r#"
[output.standard]
max_sink = "40 mA"
max_source = "30 mA"
checked = true

[[output.standard.levels]]
vcc = 3
low = { volts = 0.6, current = "10 mA" }
high = { of_vcc = 1, volts = -0.9, current = "10 mA" }
checked = true

[[output.standard.levels]]
vcc = 5
low = { of_vcc = 0.2, current = "20 mA" }
high = { volts = 4.2, current = "20 mA" }
checked = true

[output.open_drain]
checked = true

[[output.open_drain.levels]]
vcc = 5
low = { volts = 1, current = "10 mA" }
checked = true
"#;

/// The sample chip with [`OUTPUTS`], one of them for PD0, after `edit`.
fn outputs_with(edit: impl FnOnce(String) -> String) -> Result<Chip, Error> {
    let pad = "PD0 = { output = \"open_drain\",";
    load(AVR_FAMILY, &avr_kinds(), &edit(with(AVR_CHIP, "PD0 = {", pad) + OUTPUTS))
}

/// What the pads of `chip` drive through at `supply` volts, with the parameters
/// of `set`.
fn driven(chip: &Chip, pad: &str, supply: f64, set: &[(&str, &str)]) -> Electrical {
    let pads = ["PD0", "PD6"].map(str::to_owned);
    let mut params = Params::default();
    for (symbol, value) in set {
        param_set("SAMPLE8", &chip.parameters, &pads, &mut params, symbol, value, false).unwrap();
    }
    let mut sim = Sim::new();
    let u1 = sim.component_add("U1", None);
    let (pulls, parameters) = (["RPU", "RPD"], &chip.parameters);
    let drivers = PadDrivers::new(pulls, &pads, &chip.outputs, parameters, &params, &sim, u1);
    drivers.unwrap().of(pad).at(supply)
}

/// Whether two resistances are the same but for rounding.
fn near(ohms: f64, expected: f64) -> bool {
    (ohms - expected).abs() < 1e-9
}

#[test]
fn an_output_has_the_resistance_of_vol_and_voh_over_their_current_by_supply() {
    let chip = outputs_with(|file| file).unwrap();
    for (supply, low, high) in [(1.8, 60.0, 90.0), (3.3, 60.0, 90.0), (5.0, 50.0, 40.0)] {
        let pd6 = driven(&chip, "PD6", supply, &[]);
        assert!(near(pd6.low, low) && near(pd6.high, high), "{supply} V: {pd6:?}");
        assert_eq!((pd6.max_sink, pd6.max_source), (0.04, 0.03));
    }
}

/// Its low level is from 5 V, and applies below that too, and it has no maximum
/// current.
#[test]
fn a_pad_has_the_kind_of_output_that_it_names() {
    let chip = outputs_with(|file| file).unwrap();
    let pd0 = driven(&chip, "PD0", 3.3, &[]);
    assert!(near(pd0.low, 100.0), "{pd0:?}");
    assert_eq!((pd0.max_sink, pd0.max_source), (f64::INFINITY, f64::INFINITY));
    assert_eq!(chip.outputs.of("PD0"), chip.outputs.kinds.get("open_drain"));
    assert_eq!(chip.outputs.of("PD6"), chip.outputs.kinds.get(STANDARD));
}

#[test]
fn a_test_can_set_the_resistance_of_every_output_or_of_one_pads() {
    let chip = outputs_with(|file| file).unwrap();
    let set = [("ROL", "20 ohm"), ("ROL(PD0)", "30 ohm"), ("ROH", "25 ohm")];
    for supply in [3.0, 5.0] {
        let [pd0, pd6] = ["PD0", "PD6"].map(|pad| driven(&chip, pad, supply, &set));
        assert_eq!((pd0.low, pd6.low, pd6.high), (30.0, 20.0, 25.0));
    }
}

/// The highest is PD0's 100 Ω low, and 90 Ω high.
#[test]
fn a_resistance_of_an_output_is_at_most_the_highest_of_its_datasheet() {
    let chip = outputs_with(|file| file).unwrap();
    let set = |symbol, value: &dyn param::Parameter| {
        let pads = ["PD0".to_owned()];
        let mut params = Params::default();
        let set = param_set("SAMPLE8", &chip.parameters, &pads, &mut params, symbol, value, false);
        set.map_err(|error| error.to_string())
    };
    let outside = |symbol, given, most| {
        let limits = format!("outside the datasheet's limits, at most {most}");
        Err(format!("parameter {symbol}: {given} is {limits}"))
    };
    assert_eq!(set("ROL", &"101 ohm"), outside("ROL", "101 Ω", "100 Ω"));
    assert_eq!(set("ROH", &"91 ohm"), outside("ROH", "91 Ω", "90 Ω"));
    assert_eq!(set("ROL", &Param::Maximum), Ok(()));
}

/// Such as a part for a wider range of temperatures.
#[test]
fn a_part_can_have_its_own_parameters_and_outputs() {
    let of = |own: &str| {
        let chip = "[parameter.VPOR]\ntype = \"voltage\"\nmaximum = \"1.6 V\"\nchecked = true\n";
        let part = format!("[part]\nSAMPLE8-HOT = {{ package = \"TQFP32\", {own} }}\n");
        outputs_with(|file| with(&file, "[part]\n", &part) + chip)
    };
    let chip = of(
        "output = \"open_drain\", parameter.VPOR = { type = \"voltage\", maximum = \"1.7 V\", checked = true }",
    )
    .unwrap();
    let parts = ["SAMPLE8-HOT", "SAMPLE8-AU"].map(|part| chip.part(part).unwrap());
    let highest = parts.map(|part| {
        let parameters = chip.checked_parameters_of(part);
        let found = parameters.iter().find(|parameter| parameter.symbol == "VPOR").unwrap();
        found.voltage().unwrap().maximum
    });
    assert_eq!(highest, [1700, 1600].map(|mv| Some(Voltage::from_mv(mv))));
    let [hot, other] = parts.map(|part| chip.checked_outputs_of(part).unwrap());
    assert_eq!(hot.of("PD6"), chip.outputs.kinds.get("open_drain"));
    assert_eq!(other, chip.outputs);

    let message = |own: &str| of(own).unwrap_err().message;
    let given = "part SAMPLE8-HOT has the output weak, which is not given";
    assert_eq!(message("output = \"weak\""), given);
    let lacks = "part SAMPLE8-HOT has a parameter VBOT, which the chip lacks";
    assert_eq!(message("parameter.VBOT = { type = \"voltage\", maximum = \"1 V\" }"), lacks);
    let time = "part SAMPLE8-HOT has VPOR as a time, the chip as a voltage";
    assert_eq!(message("parameter.VPOR = { type = \"time\", maximum = \"1 us\" }"), time);
    let unchecked = of("parameter.VPOR = { type = \"voltage\", maximum = \"1 V\" }").unwrap();
    let line = "parameter VPOR of part SAMPLE8-HOT".to_owned();
    assert!(unchecked.unchecked().contains(&line));
}

/// The datasheet's maximum is what each output has anyway, at its own supply.
#[test]
fn an_output_set_to_the_datasheets_maximum_keeps_its_resistance_by_supply() {
    let chip = outputs_with(|file| file).unwrap();
    let mut params = Params::default();
    let pads = ["PD6".to_owned()];
    let maximum = &Param::Maximum;
    param_set("SAMPLE8", &chip.parameters, &pads, &mut params, "ROL", maximum, false).unwrap();
    let mut sim = Sim::new();
    let u1 = sim.component_add("U1", None);
    let (pulls, parameters) = (["RPU", "RPD"], &chip.parameters);
    let drivers = PadDrivers::new(pulls, &pads, &chip.outputs, parameters, &params, &sim, u1);
    assert!(near(drivers.unwrap().of("PD6").at(5.0).low, 50.0));
}

#[test]
fn outputs_that_make_no_sense_are_refused() {
    let between = "output standard at 5 V is not between the rails, with a current";
    for (old, new, message) in [
        ("volts = 4.2", "volts = 5", between),
        ("volts = 4.2", "volts = -1", between),
        ("of_vcc = 0.2, current", "of_vcc = 0, current", between),
        (
            "high = { volts = 4.2, current = \"20 mA\"",
            "high = { volts = 4.2, current = \"0 mA\"",
            between,
        ),
        ("vcc = 3\n", "vcc = 5\n", "output standard at 5 V is not after the last"),
        ("max_sink = \"40 mA\"", "max_sink = \"0 mA\"", "output standard may sink no current"),
        (
            "output = \"open_drain\"",
            "output = \"weak\"",
            "pad PD0 has the output weak, which is not given",
        ),
    ] {
        let error = outputs_with(|file| with(&file, old, new)).unwrap_err();
        assert_eq!(error.message, message, "{new}");
    }
    let given = "\n[parameter.ROL]\ntype = \"resistance\"\nmaximum = \"9 ohm\"\n";
    let error = outputs_with(|file| file + given).unwrap_err();
    assert_eq!(error.message, "parameter ROL follows from the outputs");
}

#[test]
fn unchecked_outputs_are_listed_and_not_given_to_models() {
    let file = |file: String| {
        let low = "low = { volts = 1, current = \"10 mA\" }\n";
        with(&file, &format!("{low}checked = true"), low)
    };
    let chip = outputs_with(file).unwrap();
    assert!(chip.unchecked().contains(&"output open_drain at 5 V".to_owned()));
    assert_eq!(chip.checked_outputs().unwrap_err(), "SAMPLE8's output open_drain is not checked");
    let chip = outputs_with(|file| file).unwrap();
    assert_eq!(chip.checked_outputs().as_ref(), Ok(&chip.outputs));
}
