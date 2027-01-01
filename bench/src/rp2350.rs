//! The RP2350's pins on each kind of core, and its flash behind the cache.
//!
//! Its clock is the ring oscillator at 11 MHz. The programs run from the SRAM
//! if nothing else is said. The peripherals that it shares with the RP2040 run
//! the same code, so only the SPI has a benchmark for this chip too.

use microsim_asm::{riscv_asm, thumb_asm};
use microsim_core::chip::MachineBuilder;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::{Sim, Time};
use microsim_loader::{EM_ARM, EM_RISCV, elf_parse};
use microsim_parts::memory::w25q16jv::{self, Part, Pins, Timing};
use microsim_rp::rp2350::{Architecture, Config, Mcu, QSPI, Standalone, Stop, device};

use crate::benchmark::{Benchmark, Run, Work};
use crate::memory::{Buffer, image, read_run};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "rp2350/toggle", prepare: || toggle(arm(TOGGLE), &["GPIO0"]) },
    Benchmark { name: "rp2350/toggle-both", prepare: toggle_both },
    Benchmark { name: "rp2350/toggle-rv32", prepare: || toggle(hazard3(TOGGLE_RV32), &["GPIO0"]) },
    Benchmark { name: "rp2350/toggle-rv32-both", prepare: toggle_rv32_both },
    Benchmark { name: "rp2350/toggle-flash", prepare: toggle_flash },
    Benchmark { name: "rp2350/flash-read", prepare: flash_read },
];

/// Thumb instructions, linked at the start of the SRAM.
macro_rules! rp2350_asm {
    ($text:literal) => {
        microsim_asm::thumb_asm!(cpu = "cortex-m33", base = "0x20000000", $text)
    };
}
pub(crate) use rp2350_asm;

/// Which of the cores run the program. Core 1 sleeps if it does not.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Cores {
    First,
    Both,
}

/// The chip with a Cortex-M33 that runs `elf`, which is assembled with
/// [`rp2350_asm!`].
pub fn arm(elf: &[u8]) -> Standalone {
    chip(config(Cores::First), EM_ARM, elf)
}

/// The chip with a Hazard3 that runs `elf`, which starts the SRAM.
fn hazard3(elf: &[u8]) -> Standalone {
    chip(config(Cores::First).boot_arch(Architecture::RiscV), EM_RISCV, elf)
}

fn chip(config: Config, machine: u16, elf: &[u8]) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(elf, machine).unwrap()).unwrap();
    mcu
}

/// An RP2350A whose boot ROM has `cores` jump to the start of the SRAM, of
/// either architecture.
fn config(cores: Cores) -> Config {
    let mut arm = [
        0x20D0, // movs r0, #0xD0
        0x0600, // lsls r0, r0, #24
        0x6800, // ldr r0, [r0], which is CPUID
        0xB908, // cbnz r0, 1f
        0xF8DF, 0xF004, // ldr pc, 2f
        0xBF30, // 1: wfi
        0xE7FD, // b 1b
        1, 0x2000, // 2: .word 0x20000001
    ];
    let mut hazard3 = [
        0xF140_2373, // csrr t1, mhartid
        0x0003_1663, // bnez t1, 1f
        0x2000_02B7, // lui t0, 0x20000
        0x0002_8067, // jr t0
        0x1050_0073, // 1: wfi
        0xFFDF_F06F, // j 1b
    ];
    if cores == Cores::Both {
        // A nop in place of the branch of core 1.
        arm[3] = 0xBF00;
        hazard3[1] = 0x0000_0013;
    }
    let mut rom = vec![0; 0x8000];
    // The stack pointer and the reset vector of the Cortex-M33.
    rom[..4].copy_from_slice(&0x2000_8000_u32.to_le_bytes());
    rom[4..8].copy_from_slice(&0x201_u32.to_le_bytes());
    for (half, bytes) in arm.iter().zip(rom[0x200..].chunks_mut(2)) {
        bytes.copy_from_slice(&u16::to_le_bytes(*half));
    }
    // The entry point of the Hazard3.
    for (word, bytes) in hazard3.iter().zip(rom[0x7DFC..].chunks_mut(4)) {
        bytes.copy_from_slice(&u32::to_le_bytes(*word));
    }
    Config::new(device(), &rom).part("RP2350A").params(Param::Typical)
}

/// The chip with a Cortex-M33 that runs `elf`, and a flash that holds `image`
/// and is ready to be read through an empty cache.
fn with_flash(elf: &[u8], image: &[u8]) -> Standalone {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let nets = QSPI.map(|name| sim.net_add(name));
    let [clk, cs, di, r#do, wp, hold] = nets;
    let pins = Pins { cs, clk, di, r#do, wp, hold };
    let mut flash = sim.component_build("U2", Some("W25Q16JV")).on(rails);
    w25q16jv::add(&mut flash, pins, Part::Iq, Timing::MAX_3V0, image);
    let chip = QSPI.into_iter().zip(nets).fold(
        Mcu::builder("U1", config(Cores::First)).rails(rails),
        |chip: MachineBuilder<_>, (name, net)| chip.pad(name, net),
    );
    let id = chip.build(&mut sim).unwrap();
    let mut mcu = Standalone { sim, id, rails };
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();

    // What the boot ROM does. After reset the QMI reads with Read Data (03h).
    mcu.write(0x4002_3000, Size::Word, 0x480).unwrap(); // RESETS: IO_QSPI, PADS_QSPI
    for pin in 0..6 {
        mcu.write(0x4003_0014 + 8 * pin, Size::Word, 0).unwrap(); // IO_QSPI: the QMI
        mcu.write(0x4004_3004 + 4 * pin, Size::Word, 0x100).unwrap(); // PADS_QSPI: no ISO
    }
    for line in 0..2048 {
        mcu.write(0x1800_0000 + 8 * line, Size::Byte, 0).unwrap(); // invalidates it
    }
    mcu
}

/// Runs `mcu`, whose program toggles each of `pins` all the time.
fn toggle(mut mcu: Standalone, pins: &'static [&str]) -> Run {
    Box::new(move || {
        assert_eq!(mcu.run_until(Time::from_ms(10)), Ok(Stop::Deadline));
        for pin in pins {
            let changes = mcu.nets().history(mcu.pad(pin).unwrap()).len();
            assert!(changes > 1000, "{pin} changed only {changes} times");
        }
        Work::cycles(mcu.cycles())
    })
}

/// Each Cortex-M33 with a pin of its own.
fn toggle_both() -> Run {
    toggle(chip(config(Cores::Both), EM_ARM, TOGGLE_OWN), &["GPIO0", "GPIO1"])
}

/// Each Hazard3 with a pin of its own.
fn toggle_rv32_both() -> Run {
    let config = config(Cores::Both).boot_arch(Architecture::RiscV);
    toggle(chip(config, EM_RISCV, TOGGLE_RV32_OWN), &["GPIO0", "GPIO1"])
}

/// [`TOGGLE`] from the flash, of which the loop is in the cache after its first
/// turn.
fn toggle_flash() -> Run {
    let segments = elf_parse(TOGGLE_FLASH, EM_ARM).unwrap();
    let [program] = &segments[..] else { panic!("the program is one segment") };
    toggle(with_flash(rp2350_asm!("ldr r0, =0x10000001\nbx r0"), &program.data), &["GPIO0"])
}

/// A copy of the flash to the SRAM through the cache, which misses every second
/// word.
fn flash_read() -> Run {
    let image = image();
    let mcu = with_flash(FLASH_READ, &image);
    read_run(mcu, Buffer { address: 0x2000_1000, size: image.len() }, image)
}

/// The program that toggles GPIO0, linked at `base`.
macro_rules! toggle_asm {
    ($base:literal) => {
        thumb_asm!(
            cpu = "cortex-m33",
            base = $base,
            "
                ldr r0, =0x40023000     @ RESETS, clearing
                mov r1, #0x240          @ IO_BANK0 and PADS_BANK0
                str r1, [r0]
                ldr r0, =0x40028000     @ IO_BANK0
                movs r1, #5             @ the SIO
                str r1, [r0, #0x04]     @ GPIO0_CTRL
                ldr r0, =0x40038000     @ PADS_BANK0
                movs r1, #0x56          @ not isolated
                str r1, [r0, #0x04]     @ GPIO0
                mov r0, #0xD0000000     @ the SIO
                movs r1, #1
                str r1, [r0, #0x38]     @ GPIO_OE_SET
            1:  str r1, [r0, #0x28]     @ GPIO_OUT_XOR
                b 1b
            "
        )
    };
}

const TOGGLE: &[u8] = toggle_asm!("0x20000000");
const TOGGLE_FLASH: &[u8] = toggle_asm!("0x10000000");

const TOGGLE_RV32: &[u8] = riscv_asm!(
    base = "0x20000000",
    "
        li a0, 0x40023000       # RESETS, clearing
        li a1, 0x240            # IO_BANK0 and PADS_BANK0
        sw a1, 0(a0)
        li a0, 0x40028000       # IO_BANK0
        li a1, 5                # the SIO
        sw a1, 0x04(a0)         # GPIO0_CTRL
        li a0, 0x40038000       # PADS_BANK0
        li a1, 0x56             # not isolated
        sw a1, 0x04(a0)         # GPIO0
        li a0, 0xD0000000       # the SIO
        li a1, 1
        sw a1, 0x38(a0)         # GPIO_OE_SET
    1:  sw a1, 0x28(a0)         # GPIO_OUT_XOR
        j 1b
    "
);

/// Toggles GPIO0 on core 0 and GPIO1 on core 1.
const TOGGLE_OWN: &[u8] = rp2350_asm!(
    "
        ldr r0, =0x40023000     @ RESETS, clearing
        mov r1, #0x240          @ IO_BANK0 and PADS_BANK0
        str r1, [r0]
        mov r0, #0xD0000000     @ the SIO
        ldr r2, [r0]            @ CPUID
        ldr r3, =0x40028000     @ IO_BANK0
        add r3, r3, r2, lsl #3
        movs r1, #5             @ the SIO
        str r1, [r3, #0x04]     @ GPIOn_CTRL
        ldr r3, =0x40038000     @ PADS_BANK0
        add r3, r3, r2, lsl #2
        movs r1, #0x56          @ not isolated
        str r1, [r3, #0x04]     @ GPIOn
        movs r1, #1
        lsls r1, r2
        str r1, [r0, #0x38]     @ GPIO_OE_SET
    1:  str r1, [r0, #0x28]     @ GPIO_OUT_XOR
        b 1b
    "
);

/// The same on the Hazard3.
const TOGGLE_RV32_OWN: &[u8] = riscv_asm!(
    base = "0x20000000",
    "
        li a0, 0x40023000       # RESETS, clearing
        li a1, 0x240            # IO_BANK0 and PADS_BANK0
        sw a1, 0(a0)
        csrr a2, mhartid
        li a0, 0x40028000       # IO_BANK0
        sh3add a0, a2, a0
        li a1, 5                # the SIO
        sw a1, 0x04(a0)         # GPIOn_CTRL
        li a0, 0x40038000       # PADS_BANK0
        sh2add a0, a2, a0
        li a1, 0x56             # not isolated
        sw a1, 0x04(a0)         # GPIOn
        li a0, 0xD0000000       # the SIO
        li a1, 1
        sll a1, a1, a2
        sw a1, 0x38(a0)         # GPIO_OE_SET
    1:  sw a1, 0x28(a0)         # GPIO_OUT_XOR
        j 1b
    "
);

const FLASH_READ: &[u8] = rp2350_asm!(
    "
        mov r0, #0x10000000     @ the flash through the cache
        ldr r1, =0x20001000
        ldr r2, =0x20001400
    1:  ldr r3, [r0], #4
        str r3, [r1], #4
        cmp r1, r2
        bne 1b
        b .
    "
);
