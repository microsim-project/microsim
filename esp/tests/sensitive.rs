//! The permission control (PMS). TRM 1.4 chapter 14.

use microsim_esp::esp32c3::Standalone;

use crate::chip::{Bus, DRAM, IRAM, assert_refuses, chip, idle, iram};

const SENSITIVE: u32 = 0x600C_1000;
const USAGE_0: u32 = SENSITIVE + 0x18;
const USAGE_1: u32 = SENSITIVE + 0x1C;
const SRAM0: u32 = 0x4037_C000;

/// Section 14.4.2.1: with PMS_INTERNAL_SRAM_USAGE_CPU_CACHE clear the cache has
/// SRAM 0, and the CPU has no access to it.
#[test]
fn the_cpu_has_sram_0_until_the_cache_gets_it() {
    let mut mcu = idle();
    // Register 14.6.
    assert_eq!(mcu.get(USAGE_1), 0xF);
    mcu.set(SRAM0, 1);
    mcu.set(USAGE_1, 0xE);
    let mut mcu = chip(iram!(
        "
        lui a0, 0x4037C
        lw a1, 0(a0)
        lui a2, 0x600C1
        li a3, 0xE
        sw a3, 0x1C(a2)
        nop
        nop
        lw a1, 0(a0)
        j .
        "
    ));
    assert_refuses(mcu.run(100), "an access of the CPU's to SRAM 0 while the cache has it");
}

/// Register 14.6 has bits 3 to 1 as reserved, with 7 after a reset. Once they
/// were 0, an ESP32-C3 of revision 0.4 that ran from SRAM 1 stopped.
#[test]
fn clearing_the_reserved_bits_of_the_usage_of_the_sram_is_a_fault() {
    for value in [0, 1, 0x6] {
        assert_refuses(idle().try_set(USAGE_1, value), "PMS_INTERNAL_SRAM_USAGE_1_REG");
    }
}

/// Register 14.5: the lock keeps PMS_INTERNAL_SRAM_USAGE_1_REG as it is, and
/// only a reset clears it.
#[test]
fn the_lock_keeps_the_usage_of_the_sram() {
    let mut mcu = idle();
    mcu.set(USAGE_0, 1);
    mcu.set(USAGE_0, 0);
    mcu.set(USAGE_1, 0);
    assert_eq!((mcu.get(USAGE_0), mcu.get(USAGE_1)), (1, 0xF));
}

/// The registers of the permissions, by their offsets.
const MAIN_LINE: u32 = SENSITIVE + 0x94;
const IRAM0: u32 = SENSITIVE + 0xB0;
const DRAM0: u32 = SENSITIVE + 0xC4;
const RTC_LINE: u32 = SENSITIVE + 0xFC;
const RTC_FAST: u32 = SENSITIVE + 0x100;
const USAGE: u32 = 0x001C_7000;

/// What a split line at `offset` in SRAM 1 writes to its register (section
/// 14.4.2.2): 1 in the category of its block, 0 in those before it and 3 in
/// those after it, and bits 16 to 9 of the address.
fn line(offset: u32) -> u32 {
    let category = |block: u32| match block.cmp(&(offset >> 17)) {
        std::cmp::Ordering::Less => 0,
        std::cmp::Ordering::Equal => 1,
        std::cmp::Ordering::Greater => 3,
    };
    (0..3).fold((offset >> 9 & 0xFF) << 14, |value, block| value | category(block) << (2 * block))
}

/// A chip whose program is `program`, with the split lines of SRAM 1 at the
/// offsets 0x1000, 0x2000 and 0x3000 for the instruction bus and 0x3000 up to
/// 0x2_2000 for the data bus, and the permissions `iram0` and `dram0`.
fn split(program: &[u8], iram0: u32, dram0: u32) -> Standalone {
    let mut mcu = chip(program);
    let lines = [0x3000, 0x1000, 0x2000, 0x2_0000, 0x2_2000];
    for (n, offset) in (0..).zip(lines) {
        mcu.set(MAIN_LINE + 4 * n, line(offset));
    }
    mcu.set(IRAM0, USAGE | iram0);
    mcu.set(DRAM0, 0x0F0F_F000 | dram0);
    mcu
}

/// The access of the program to the address in a0, as the addresses are on the
/// instruction bus or the data bus.
fn assert_allows(program: &[u8], iram0: u32, dram0: u32, [load, store]: [bool; 2], addr: u32) {
    for (writes, allowed) in [(false, load), (true, store)] {
        let mut mcu = split(program, iram0, dram0);
        mcu.cpu.set_x(10, addr);
        mcu.cpu.set_x(12, u32::from(writes));
        let result = mcu.run(20);
        if allowed {
            result.unwrap();
        } else {
            assert_refuses(result, "an access to SRAM 1 that the permission control (PMS) refuses");
        }
    }
}

/// Tables 14.4-6 and 14.4-7: each region of SRAM 1 has its field for a bus, in
/// the order X, W, R for the instruction bus and W, R for the data bus.
#[test]
fn each_region_of_sram_1_has_its_permissions_on_each_bus() {
    let program = iram!("bnez a2, 1f\nlw a1, 0(a0)\nj .\n1: sw a1, 0(a0)\nj .");
    // Everything, and the field without a bit.
    let (iram0, dram0) = (0xFFF, 0xFF);
    for (region, addr) in [(1, 0x1000), (2, 0x2FFC), (3, 0x3000), (3, 0x5_FFFC)] {
        for (bit, allowed) in [(0, [false, true]), (1, [true, false]), (2, [true, true])] {
            let iram0 = iram0 & !(1 << (3 * region + bit));
            assert_allows(program, iram0, dram0, allowed, IRAM + addr);
            // Another bus has its own.
            assert_allows(program, iram0, dram0, [true, true], DRAM + addr);
        }
    }
    for (region, addr) in
        [(0, 0x2FFC), (1, 0x3000), (1, 0x1_FFFC), (2, 0x2_0000), (3, 0x2_2000), (3, 0x5_FFFC)]
    {
        for (bit, allowed) in [(0, [false, true]), (1, [true, false])] {
            let dram0 = dram0 & !(1 << (2 * region + bit));
            assert_allows(program, iram0, dram0, allowed, DRAM + addr);
        }
    }
}

/// The program is in region 0.
#[test]
fn code_runs_only_where_the_permissions_have_it() {
    let program = iram!("lui a0, 0x40381\njr a0\n.org 0x1000\nj .");
    split(program, 0xFFF, 0xFF).run(20).unwrap();
    let mut mcu = split(program, 0xFFF & !(1 << 5), 0xFF);
    assert_refuses(mcu.run(20), "an access to SRAM 1 that the permission control (PMS) refuses");
}

/// Table 14.4-4, whose register has the field in bits 14 to 12.
#[test]
fn sram_0_has_permissions_while_the_cpu_has_it() {
    let program = iram!("lui a0, 0x4037C\nsw a1, 0(a0)\nlw a1, 0(a0)\nj .");
    let mut mcu = chip(program);
    mcu.set(IRAM0, 0x001C_5FFF);
    let refused = "an access to SRAM 0 that the permission control (PMS) refuses";
    assert_refuses(mcu.run(20), refused);
    chip(program).run(20).unwrap();
}

/// Tables 14.4-9 and 14.4-10: "the word offset from the RTC FAST Memory base
/// address", and the order X, R, W.
#[test]
fn the_rtc_fast_memory_has_a_split_line_and_permissions() {
    let refused = "an access to the RTC fast memory that the permission control (PMS) refuses";
    for (addr, writes, lower, higher) in [
        (0x5000_0FFC, 0, 0b101, 0b111),
        (0x5000_0FFC, 1, 0b110, 0b111),
        (0x5000_1000, 0, 0b111, 0b101),
        (0x5000_1000, 1, 0b111, 0b110),
    ] {
        for (lower, higher) in [(lower, higher), (7, 7)] {
            let program = iram!("bnez a2, 1f\nlw a1, 0(a0)\nj .\n1: sw a1, 0(a0)\nj .");
            let mut mcu = chip(program);
            mcu.cpu.set_x(10, addr);
            mcu.cpu.set_x(12, writes);
            mcu.set(RTC_LINE, 0x003F_F800 | 0x400);
            mcu.set(RTC_FAST, 0xFC0 | higher << 3 | lower);
            let result = mcu.run(20);
            if (lower, higher) == (7, 7) {
                result.unwrap();
            } else {
                assert_refuses(result, refused);
            }
        }
    }
}

/// Section 14.4.2.2 says how the lines are configured.
#[test]
fn split_lines_that_mean_nothing_are_a_fault_once_they_matter() {
    let mut mcu = idle();
    mcu.set(MAIN_LINE, line(0x3000));
    let what = "a split line of SRAM 1 (PMS) that is in no block";
    assert_refuses(mcu.try_set(IRAM0, 0x001C_7FFE), what);
    let mut mcu = idle();
    for (n, offset) in (0..).zip([0x3000, 0x4000, 0x4000, 0x4000, 0x4000]) {
        mcu.set(MAIN_LINE + 4 * n, line(offset));
    }
    let what = "split lines of SRAM 1 (PMS) that are out of order";
    assert_refuses(mcu.try_set(IRAM0, 0x001C_7FFE), what);
}

/// Table 14.8-1: each lock keeps its registers as they are. "Until the next CPU
/// reset", which puts them back.
#[test]
fn a_lock_keeps_its_registers_until_the_cpu_is_reset() {
    let mut mcu = idle();
    let locked = [
        (0x90, 0x94),
        (0x90, 0xA4),
        (0xA8, 0xB0),
        (0xB4, 0xB8),
        (0xC0, 0xC4),
        (0xC8, 0xCC),
        (0xD8, 0xFC),
        (0xD8, 0x100),
        (0x130, 0x134),
    ];
    let resets = locked.map(|(_, register)| mcu.get(SENSITIVE + register));
    for (lock, register) in locked {
        mcu.set(SENSITIVE + lock, 1);
        mcu.set(SENSITIVE + lock, 0);
        assert_eq!(mcu.get(SENSITIVE + lock), 1);
        // It would be a fault, or take effect, without the lock.
        mcu.set(SENSITIVE + register, 0);
    }
    assert_eq!(locked.map(|(_, register)| mcu.get(SENSITIVE + register)), resets);
    // RTC_CNTL_SW_PROCPU_RST.
    mcu.set(0x6000_8000, 1 << 5);
    mcu.run(20).unwrap();
    assert_eq!(locked.map(|(lock, _)| mcu.get(SENSITIVE + lock)), [0; 9]);
}

/// What they report is a fault here.
#[test]
fn the_monitors_can_be_enabled_and_have_nothing_to_report() {
    let mut mcu = idle();
    for (monitor, status) in [(0xB8, 0xBC), (0xCC, 0xD0), (0x134, 0x138)] {
        assert_eq!(mcu.get(SENSITIVE + monitor), 3);
        mcu.set(SENSITIVE + monitor, 2);
        assert_eq!((mcu.get(SENSITIVE + monitor), mcu.get(SENSITIVE + status)), (2, 0));
    }
}

#[test]
fn the_other_permissions_are_a_fault() {
    let mut mcu = idle();
    // The ROM's, the unprivileged environment's, UART0's and a DMA's.
    for (register, bit) in [(0xB0, 18), (0xC4, 12), (0xAC, 0), (0xFC, 11), (0xDC, 0), (0x3C, 0)] {
        let reset = mcu.get(SENSITIVE + register);
        mcu.set(SENSITIVE + register, reset);
        let what = "a permission (PMS) other than the CPU's to the SRAM and RTC memory";
        assert_refuses(mcu.try_set(SENSITIVE + register, reset ^ 1 << bit), what);
    }
}
