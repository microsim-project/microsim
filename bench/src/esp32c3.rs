//! The ESP32-C3's pins, and its flash behind the cache.
//!
//! The CPU has 20 MHz from the crystal, and the flash 10 MHz. The programs
//! start in the SRAM, without the boot ROM.

use microsim_core::peripheral::Size;
use microsim_core::sim::{Stop, Time};
use microsim_esp::esp32c3::Standalone;
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_parts::memory::p25q16h::{self, Pins, Timing};

use crate::benchmark::{Benchmark, Run, Work};
use crate::boards::{self, esp32c3_asm};
use crate::memory::{Buffer, image, read_run};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "esp32c3/toggle", prepare: || toggle(boards::esp32c3(TOGGLE)) },
    Benchmark { name: "esp32c3/toggle-flash", prepare: toggle_flash },
    Benchmark { name: "esp32c3/flash-read", prepare: flash_read },
];

/// The start of the flash on the instruction bus and on the data bus.
const CODE: u32 = 0x4200_0000;
const DATA: u32 = 0x3C00_0000;

/// Where the programs in the SRAM wait for the address to go on with.
const ORDER: u32 = 0x3FC8_1000;

/// Runs `mcu` on for 10 ms, whose program toggles GPIO4 all the time.
fn toggle(mut mcu: Standalone) -> Run {
    let (start, cycles) = (mcu.now(), mcu.cycles());
    Box::new(move || {
        assert_eq!(mcu.run_until(start + Time::from_ms(10)), Ok(Stop::Deadline));
        let changes = mcu.nets().history(mcu.pad("GPIO4").unwrap()).len();
        assert!(changes > 1000, "GPIO4 changed only {changes} times");
        Work::cycles(mcu.cycles() - cycles)
    })
}

/// The same program from the flash, of which the loop is in the cache after its
/// first turn.
fn toggle_flash() -> Run {
    // It runs anywhere.
    let segments = elf_parse(TOGGLE, EM_RISCV).unwrap();
    let [program] = &segments[..] else { panic!("the program is one segment") };
    toggle(with_flash(JUMP, &program.data, CODE))
}

/// A copy of the flash to the SRAM through the cache, which misses every eighth
/// word.
fn flash_read() -> Run {
    let image = image();
    let mcu = with_flash(FLASH_READ, &image, DATA);
    read_run(mcu, Buffer { address: 0x3FC8_2000, size: image.len() }, image)
}

/// The chip running `elf`, and a flash that holds `image` and is ready to be
/// read through an empty cache. The program is told to go on with `address`.
fn with_flash(elf: &[u8], image: &[u8], address: u32) -> Standalone {
    let mut mcu = boards::esp32c3(elf);
    let pin = |name| mcu.pad(name).unwrap();
    let pins = Pins {
        cs: pin("GPIO14"),
        sclk: pin("GPIO15"),
        si: pin("GPIO16"),
        so: pin("GPIO17"),
        wp: pin("GPIO13"),
        hold: pin("GPIO12"),
    };
    let mut flash = mcu.sim.component_build("U2", Some("P25Q16H")).on(mcu.rails);
    p25q16h::add(&mut flash, pins, Timing::MAX, image);

    let set = |mcu: &mut Standalone, register, value| {
        mcu.write(register, Size::Word, value).unwrap();
    };
    set(&mut mcu, ORDER, 0);
    // The flash is not ready for a while after power-on.
    mcu.advance_to(Time::from_ms(1)).unwrap();
    for (register, value) in [
        // The watchdogs off, so that the run ends with the program.
        (0x6001_F048, 1 << 22),     // TIMG0's WDTCONFIG0
        (0x6000_80A8, 0x50D8_3AA1), // RTC_CNTL's WDTWPROTECT
        (0x6000_8090, 0),           // WDTCONFIG0
        (0x6000_80B0, 0x8F1D_312A), // SWD_WPROTECT
        (0x6000_80AC, 1 << 30),     // SWD_CONF
        // What the boot ROM does, and the boot loader.
        (0x600C_101C, 0),           // SRAM_USAGE_1: SRAM 0 is the cache's
        (0x6000_303C, 5),           // SPI0's CACHE_FCTRL
        (0x6000_301C, 23 << 26),    // USER1: addresses of 24 bits
        (0x6000_3020, 7 << 28 | 3), // USER2: Read Data (03h)
        (0x6000_3014, 0x1_0001),    // CLOCK: half of 20 MHz
        (0x600C_4004, 0),           // ICACHE_CTRL1: both buses on
        (0x600C_4000, 1),           // ICACHE_CTRL: the cache on
        (0x600C_5000, 0),           // the MMU: the first page
    ] {
        set(&mut mcu, register, value);
    }
    set(&mut mcu, ORDER, address);
    mcu
}

const TOGGLE: &[u8] = esp32c3_asm!(
    "
        li a0, 0x60009000       # IO_MUX
        li a1, 0x1800
        sw a1, 0x14(a0)         # GPIO4: the GPIO function
        li a0, 0x60004000       # GPIO
        li a1, 0x10
        sw a1, 0x24(a0)         # ENABLE_W1TS
    1:  sw a1, 0x08(a0)         # OUT_W1TS
        sw a1, 0x0C(a0)         # OUT_W1TC
        j 1b
    "
);

const JUMP: &[u8] = esp32c3_asm!(
    "
        li a0, 0x3FC81000
    1:  lw a1, 0(a0)
        beqz a1, 1b
        jr a1
    "
);

const FLASH_READ: &[u8] = esp32c3_asm!(
    "
        li a0, 0x3FC81000
    1:  lw a1, 0(a0)
        beqz a1, 1b
        li a2, 0x3FC82000
        li a3, 0x3FC82400
    2:  lw a4, 0(a1)
        sw a4, 0(a2)
        addi a1, a1, 4
        addi a2, a2, 4
        bne a2, a3, 2b
        j .
    "
);
