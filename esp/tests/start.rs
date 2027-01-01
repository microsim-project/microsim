//! The memories, how the chip starts, and what has no model.

use microsim_asm::riscv_asm;
use microsim_core::chip::BuildError;
use microsim_core::peripheral::Size;
use microsim_core::{ComponentFault, Fault, PeripheralFault};
use microsim_esp::esp32c3::{Config, Standalone, Stop, device};

use crate::chip::{Bus, DRAM, IRAM, assert_refuses, chip, idle, iram};

const A0: usize = 10;
const A1: usize = 11;

/// A ROM that reads a word of itself on the data bus and then stays.
fn rom() -> &'static [u8] {
    riscv_asm!(
        march = "rv32imc_zicsr",
        base = "0x40000000",
        "
        lui a0, 0x3FF00
        lw a0, 0(a0)
        auipc a1, 0
        j .
        .org 0x40000
        .word 0x12345678
        "
    )
}

/// Table 3.3-1: ROM 1 is at 0x4004_0000 for the instruction bus and at
/// 0x3FF0_0000 for the data bus. The boot ROM's ELF file has its entry at the
/// start of ROM 0.
#[test]
fn the_chip_starts_in_its_boot_rom() {
    let config = Config::new(device()).part("ESP32-C3FH4").rom(rom());
    let mut mcu = Standalone::new(config).unwrap();
    // It does not halt, as the watchdogs run.
    assert_eq!(mcu.run(100), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.x(A0), 0x1234_5678);
    assert_eq!(mcu.cpu.x(A1), 0x4000_0006);
}

/// Table 3.3-1: SRAM 1 is at 0x3FC8_0000 for the data bus and at 0x4038_0000
/// for the instruction bus, in the same order.
#[test]
fn sram_1_is_on_both_buses() {
    let mut mcu = idle();
    mcu.set(DRAM + 0x5_FFFC, 7);
    assert_eq!(mcu.get(IRAM + 0x5_FFFC), 7);
    let text = mcu.try_get(DRAM + 0x6_0000).unwrap_err().to_string();
    assert!(text.contains("0x3fce0000"), "{text}");
}

/// Table 3.3-1. SRAM 0 is the CPU's after a reset (section 14.4.2.1, and
/// register 14.6 with CPU_CACHE set).
#[test]
fn sram_0_and_the_rtc_memory_have_their_sizes() {
    for (start, size) in [(0x4037_C000, 0x4000), (0x5000_0000, 0x2000)] {
        let mut mcu = idle();
        for address in [start, start + size - 4] {
            mcu.set(address, address);
            assert_eq!(mcu.get(address), address);
        }
    }
}

/// Section 3.3.1: "The CPU can also access data via the instruction bus, but
/// only in 4-byte aligned manner."
#[test]
fn the_instruction_bus_takes_no_store_of_a_byte() {
    let mut mcu = chip(iram!("lui a0, 0x40380\nlw a1, 0(a0)\nsb a1, 0(a0)"));
    let Err(Fault::Component { fault: ComponentFault::Unpredictable { pc, .. }, .. }) =
        mcu.run(100)
    else {
        panic!("the run stops");
    };
    assert_eq!(pc, IRAM + 6);
    // The data bus has.
    let mut mcu = chip(iram!("lui a0, 0x3FC80\nlbu a1, 1(a0)\nj .\n"));
    assert_eq!(mcu.run(100), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.x(A1), mcu.mem.peek(DRAM + 1, Size::Byte).unwrap());
}

#[test]
fn a_peripheral_without_a_model_is_a_fault_that_names_the_register() {
    for (program, peripheral, register) in [
        (iram!("lui a0, 0x60024\nlw a0, 0(a0)"), "SPI2", "CMD"),
        (iram!("lui a0, 0x60026\nlw a0, 4(a0)"), "APB_CTRL/RNG", "TICK_CONF"),
        (iram!("lui a0, 0x60009\nlw a0, -0x630(a0)"), "EFUSE", "STATUS"),
    ] {
        let Err(Fault::Component {
            fault: ComponentFault::Peripheral { peripheral: by, fault },
            ..
        }) = chip(program).run(100)
        else {
            panic!("the run stops");
        };
        let PeripheralFault::NoModel { register: Some(named), .. } = fault else {
            panic!("{fault}");
        };
        assert_eq!((&by[..], &named[..]), (peripheral, register));
    }
}

/// Register 17.31: no debugger reaches the CPU.
#[test]
fn the_cpu_is_not_in_its_debug_mode() {
    let mut mcu = idle();
    assert_eq!(mcu.get(0x600C_E098), 0);
    assert_refuses(mcu.try_get(0x600C_E000), "CORE_0_MONTR_ENA");
}

/// Register 16.6 resets the SHA and its like until the firmware lets them out.
#[test]
fn an_access_to_a_peripheral_held_in_reset_is_a_fault() {
    let mut mcu = idle();
    mcu.set(0x600C_0014, 0x204);
    assert_refuses(mcu.try_get(0x6003_B000), "while the peripheral is held in reset");
}

/// Why a chip of `config` is refused.
fn refused(config: Config) -> String {
    match Standalone::new(config) {
        Err(BuildError::Config { why, .. }) => why,
        Err(other) => panic!("refused with {other}"),
        Ok(_) => panic!("the chip is built"),
    }
}

#[test]
fn a_chip_needs_its_part_and_something_to_start_with() {
    let why = refused(Config::new(device()).entry(IRAM));
    assert!(why.contains("one of ESP32-C3, ESP32-C3FH4, "), "{why}");
    let why = refused(Config::new(device()).part("ESP32-C6").entry(IRAM));
    assert_eq!(why, "it has no part ESP32-C6");
    let why = refused(Config::new(device()).part("ESP32-C3FH4"));
    assert!(why.contains("its boot ROM's image is not given"), "{why}");
    let why = refused(Config::new(device()).part("ESP32-C3FH4").rom([0; 4]));
    assert_eq!(why, "its boot ROM's image has 4 bytes, and not 393216");
}
