//! The flash on the pins of the ESP32-C3, with its controllers, the cache and
//! the MMU. TRM 1.4 section 3.3.3, and ESP-IDF v5.5.2's `spi_mem_reg.h` and
//! `extmem_reg.h` for the registers.

use microsim_core::Fault;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_esp::esp32c3::Standalone;
use microsim_parts::memory::p25q16h::{self, Flash, Pins, Timing};

use crate::chip::{Bus, DRAM, assert_refuses, chip, idle, iram, pll_set, wait};

const SPI1: u32 = 0x6000_2000;
const SPI0: u32 = 0x6000_3000;
const CMD: u32 = 0x00;
const ADDR: u32 = 0x04;
const CTRL: u32 = 0x08;
const CTRL2: u32 = 0x10;
const CLOCK: u32 = 0x14;
const USER: u32 = 0x18;
const USER1: u32 = 0x1C;
const USER2: u32 = 0x20;
const MOSI_DLEN: u32 = 0x24;
const MISO_DLEN: u32 = 0x28;
const RD_STATUS: u32 = 0x2C;
const CACHE_FCTRL: u32 = 0x3C;
const W0: u32 = 0x58;
const INT_ENA: u32 = 0xC0;
const INT_CLR: u32 = 0xC4;
const INT_RAW: u32 = 0xC8;

const FLASH_READ: u32 = 1 << 31;
const FLASH_WREN: u32 = 1 << 30;
const FLASH_RDID: u32 = 1 << 28;
const FLASH_RDSR: u32 = 1 << 27;
const FLASH_PP: u32 = 1 << 25;
const FLASH_SE: u32 = 1 << 24;
const USR: u32 = 1 << 18;

const EXTMEM: u32 = 0x600C_4000;
const ICACHE_CTRL: u32 = EXTMEM;
const ICACHE_CTRL1: u32 = EXTMEM + 0x04;
const LOCK_CTRL: u32 = EXTMEM + 0x1C;
const LOCK_ADDR: u32 = EXTMEM + 0x20;
const LOCK_SIZE: u32 = EXTMEM + 0x24;
const SYNC_CTRL: u32 = EXTMEM + 0x28;
const SYNC_ADDR: u32 = EXTMEM + 0x2C;
const SYNC_SIZE: u32 = EXTMEM + 0x30;
const PRELOAD_CTRL: u32 = EXTMEM + 0x34;
const PRELOAD_ADDR: u32 = EXTMEM + 0x38;
const PRELOAD_SIZE: u32 = EXTMEM + 0x3C;
const MMU: u32 = 0x600C_5000;
const INVALID: u32 = 1 << 8;

/// PMS_INTERNAL_SRAM_USAGE_1_REG.
const SRAM_USAGE_1: u32 = 0x600C_101C;
const PERIP_CLK_EN0: u32 = 0x600C_0010;
const PERIP_RST_EN0: u32 = 0x600C_0018;
const ENABLES: u32 = 0xF9C1_E06F;
const SPI01: u32 = 1 << 1;
const CPU_PER_CONF: u32 = 0x600C_0008;
const SYSCLK_CONF: u32 = 0x600C_0058;

/// The flash on the data bus and on the instruction bus.
const DATA: u32 = 0x3C00_0000;
const CODE: u32 = 0x4200_0000;

/// Where the program of [`flash`] takes its orders: an address, and then the
/// word there.
const ORDER: u32 = DRAM + 0x1000;

/// Add a P25Q16H that holds `image` to the chip's pins for the flash. Table
/// 2-12 of the datasheet v2.5.
pub fn flash_add(mcu: &mut Standalone, image: &[u8]) -> Flash {
    let pin = |name| mcu.pad(name).unwrap();
    let pins = Pins {
        cs: pin("GPIO14"),
        sclk: pin("GPIO15"),
        si: pin("GPIO16"),
        so: pin("GPIO17"),
        wp: pin("GPIO13"),
        hold: pin("GPIO12"),
    };
    let rails = mcu.rails;
    let u2 = mcu.sim.component_add("U2", Some("P25Q16H"));
    mcu.sim.rails_set(u2, rails);
    p25q16h::add(&mut mcu.sim.build(u2), pins, Timing::MAX, image)
}

/// The word that [`image`] has at `address`.
fn word(address: u32) -> u32 {
    address ^ 0xA5A5_0000
}

/// 256 KB, each word of them another.
fn image() -> Vec<u8> {
    (0..0x1_0000).flat_map(|n| word(4 * n).to_le_bytes()).collect()
}

/// Wait at the flash's first use, as it is not ready for a while after
/// power-on.
const READY: Time = Time::from_ms(1);

/// A chip with a flash of [`image`], whose program reads what [`read`] asks
/// for. The cache is off.
fn bare() -> (Standalone, Flash) {
    let mut mcu = chip(iram!(
        "
        lui a0, 0x3FC81
        next:
        lw a1, 0(a0)
        beqz a1, next
        lw a2, 0(a1)
        sw a2, 4(a0)
        sw zero, 0(a0)
        j next
        "
    ));
    mcu.set(ORDER, 0);
    let flash = flash_add(&mut mcu, &image());
    wait(&mut mcu, READY);
    (mcu, flash)
}

/// One with SPI0, the cache and the MMU set up, and page 1 of the flash at the
/// first page of the two buses. SPI0 reads with the command 03h, at 10 MHz.
fn set_up() -> (Standalone, Flash) {
    let (mut mcu, flash) = bare();
    cache_set_up(&mut mcu);
    (mcu, flash)
}

fn cache_set_up(mcu: &mut Standalone) {
    mcu.set(SRAM_USAGE_1, 0xE);
    mcu.set(SPI0 + CACHE_FCTRL, 5);
    mcu.set(SPI0 + USER1, 23 << 26);
    mcu.set(SPI0 + USER2, 7 << 28 | 0x03);
    // CLKCNT_N 1, CLKCNT_H 0, CLKCNT_L 1, from 20 MHz.
    mcu.set(SPI0 + CLOCK, 0x1_0001);
    mcu.set(SPI1 + CLOCK, 0x1_0001);
    mcu.set(ICACHE_CTRL1, 0);
    mcu.set(ICACHE_CTRL, 1);
    mcu.set(MMU, 1);
}

/// The word at `address`, as the CPU reads it.
fn try_read(mcu: &mut Standalone, address: u32) -> Result<u32, Fault> {
    mcu.set(ORDER, address);
    let end = mcu.sim.now() + Time::from_us(100);
    mcu.advance_to(end)?;
    assert_eq!(mcu.get(ORDER), 0, "the read is done");
    Ok(mcu.get(ORDER + 4))
}

#[track_caller]
fn read(mcu: &mut Standalone, address: u32) -> u32 {
    try_read(mcu, address).unwrap()
}

/// How often the chip select has fallen from `from` on.
fn selects(mcu: &Standalone, from: Time) -> usize {
    let history = mcu.nets().history(mcu.pad("GPIO14").unwrap());
    history.iter().filter(|&(time, level)| *time >= from && *level == Level::Low).count()
}

/// How many transfers a read of the word at `address` takes.
fn transfers(mcu: &mut Standalone, address: u32) -> usize {
    let start = mcu.sim.now();
    read(mcu, address);
    selects(mcu, start)
}

/// Invalidate `blocks` blocks from `address` on.
fn invalidate(mcu: &mut Standalone, address: u32, blocks: u32) {
    mcu.set(SYNC_ADDR, address);
    mcu.set(SYNC_SIZE, blocks);
    mcu.set(SYNC_CTRL, 1);
    wait(mcu, Time::from_us(10));
    // SYNC_DONE.
    assert_eq!(mcu.get(SYNC_CTRL) & 2, 2);
}

/// Table 3.3-2, and section 3.3.3.2: the MMU maps pages of 64 KB, and both
/// buses share its entries.
#[test]
fn the_mmu_maps_the_flash_on_both_buses() {
    let (mut mcu, _) = set_up();
    mcu.set(MMU + 4 * 127, 3);
    for bus in [DATA, CODE] {
        assert_eq!(read(&mut mcu, bus + 0x1234), word(0x1_1234));
        assert_eq!(read(&mut mcu, bus + 0x7F_FFFC), word(0x3_FFFC));
    }
}

/// `mmu_ll.h`: bit 8 of an entry has it map nothing, as the ones do that no one
/// has written here.
#[test]
fn a_page_that_is_not_mapped_is_a_fault() {
    let (mut mcu, _) = set_up();
    assert_eq!(mcu.get(MMU + 4), INVALID);
    assert_refuses(try_read(&mut mcu, DATA + 0x1_0000), "at a page that is not mapped");
}

/// Section 3.3.3.1: the blocks have 32 bytes. A read of another word of one
/// that is in the cache needs no transfer.
#[test]
fn a_block_of_32_bytes_is_read_once() {
    let (mut mcu, _) = set_up();
    assert_eq!(transfers(&mut mcu, DATA + 0x40), 1);
    // It is there for the other bus too.
    assert_eq!(transfers(&mut mcu, DATA + 0x5C), 0);
    assert_eq!(transfers(&mut mcu, CODE + 0x44), 0);
    assert_eq!(transfers(&mut mcu, DATA + 0x60), 1);
    assert_eq!(mcu.read(DATA + 0x61, Size::Byte), Ok(word(0x1_0060) >> 8 & 0xFF));
}

/// Section 3.3.3.1: "eight-way set-associative, its size is 16 KB". So blocks
/// that are 2 KB apart share a set, which has room for eight.
#[test]
fn a_set_holds_eight_blocks() {
    let (mut mcu, _) = set_up();
    for n in 0..8 {
        assert_eq!(transfers(&mut mcu, DATA + 0x800 * n), 1);
    }
    for n in 0..8 {
        assert_eq!(transfers(&mut mcu, DATA + 0x800 * n), 0);
    }
    // The ninth takes the place of one.
    assert_eq!(transfers(&mut mcu, DATA + 0x800 * 8), 1);
    let again: usize = (1..9).map(|n| transfers(&mut mcu, DATA + 0x800 * n)).sum();
    assert_eq!(again, 0);
    assert_eq!(transfers(&mut mcu, DATA), 1);
}

/// The manual does not say which block goes. On an ESP32-C3 of revision 0.4 it
/// was the one read first, also after the program had used that one again, or
/// the first three.
#[test]
fn a_full_set_loses_the_block_that_was_read_first() {
    let (mut mcu, _) = set_up();
    for n in (0..8).chain(0..3) {
        read(&mut mcu, DATA + 0x800 * n);
    }
    for n in 8..11 {
        assert_eq!(transfers(&mut mcu, DATA + 0x800 * n), 1);
    }
    for n in 3..11 {
        assert_eq!(transfers(&mut mcu, DATA + 0x800 * n), 0);
    }
    for n in 0..3 {
        assert_eq!(transfers(&mut mcu, DATA + 0x800 * n), 1);
    }
}

/// A chip as of [`set_up`], with the CPU at 160 MHz and SPICLK at 20 MHz. Its
/// program loads from the addresses at [`TIMED`] one after the other, and
/// replaces each with the cycles that the load took, with its use and a read
/// of the counter. An address that is not in the flash is that of a block to
/// invalidate, less [`FORGET`], and its entry is left.
fn timed(addresses: &[u32]) -> Vec<u32> {
    let mut mcu = chip(iram!(
        "
        lui s1, 0x3FC81
        lui s2, 0x600C4
        lui s3, 0x80000
        csrwi 0x7E0, 1
        next:
        lw s0, 0(s1)
        beqz s0, next
        bltz s0, forget
        fence
        csrr a4, 0x7E2
        lw a1, 0(s0)
        add a1, a1, a1
        csrr a5, 0x7E2
        sub a5, a5, a4
        sw a5, 0(s1)
        addi s1, s1, 4
        j next
        forget:
        sub s0, s0, s3
        sw s0, 0x2C(s2)
        li a0, 1
        sw a0, 0x30(s2)
        sw a0, 0x28(s2)
        wait:
        lw a0, 0x28(s2)
        andi a0, a0, 2
        beqz a0, wait
        addi s1, s1, 4
        j next
        "
    ));
    for n in 0..=addresses.len() as u32 {
        mcu.set(ORDER + 4 * n, 0);
    }
    let _flash = flash_add(&mut mcu, &image());
    pll_set(&mut mcu, 480);
    mcu.set(CPU_PER_CONF, 1 << 3 | 1 << 2 | 1);
    mcu.set(SYSCLK_CONF, 1 << 10);
    wait(&mut mcu, READY);
    cache_set_up(&mut mcu);
    // CLKCNT_N 3, CLKCNT_H 1, CLKCNT_L 3, from 80 MHz.
    mcu.set(SPI0 + CLOCK, 0x3_0103);
    // With the setup and the hold time of the chip select.
    mcu.set(SPI0 + USER, 0x5000_00C0);
    for (n, &address) in addresses.iter().enumerate().rev() {
        mcu.set(ORDER + 4 * n as u32, address);
    }
    wait(&mut mcu, Time::from_us(200));
    (0..addresses.len() as u32).map(|n| mcu.get(ORDER + 4 * n)).collect()
}

/// Added to an address, for [`timed`].
const FORGET: u32 = 1 << 31;

/// An ESP32-C3 of revision 0.4 took these cycles, 64 periods of SPICLK and 43
/// cycles to the first word, and 32 periods more for each word behind it. A hit
/// took as long as a load from the SRAM.
#[test]
fn the_cpu_goes_on_once_its_word_has_arrived() {
    assert_eq!(timed(&[DATA, DATA]), [555, 4]);
    assert_eq!(timed(&[DATA + 0x10, DATA, DATA + 0x10]), [555 + 4 * 256, 4, 4]);
    assert_eq!(timed(&[DATA + 0x1C]), [555 + 7 * 256]);
}

/// The chip waited so for a word of the block that it was reading, for another
/// block and for the same block on the other bus, which it read again.
#[test]
fn an_access_during_a_miss_waits_for_its_word_or_for_the_end() {
    // Between two loads the program takes a few cycles.
    let assert_near = |cycles: u32, expected: u32| {
        assert!((expected - 30..=expected).contains(&cycles), "{cycles}, not {expected}");
    };
    assert_near(timed(&[DATA, DATA + 4])[1], 256);
    assert_near(timed(&[DATA, DATA + 0x20])[1], 7 * 256 + 555);
    assert_near(timed(&[DATA, CODE])[1], 7 * 256 + 555);
}

/// On the chip an invalidated block was there until its last word came, and
/// gone then. A load that waited for that word read the block again.
#[test]
fn a_block_that_is_invalidated_as_it_is_read_is_gone_at_the_end() {
    let forget = DATA + FORGET;
    let cycles = timed(&[DATA, forget, DATA, DATA + 0x18, DATA]);
    assert_eq!([cycles[0], cycles[2], cycles[4]], [555, 4, 4]);
    assert!(cycles[3] < 6 * 256);
    let cycles = timed(&[DATA, forget, DATA + 0x18, DATA + 0x1C, DATA]);
    assert!(cycles[3] > 7 * 256 + 555, "{cycles:?}");
}

/// The chip took 41 cycles to invalidate a block and wait for it, and 357 for
/// 2048.
#[test]
fn an_invalidation_takes_longer_for_more_blocks() {
    let time = |blocks| {
        let (mut mcu, _) = set_up();
        mcu.set(SYNC_SIZE, blocks);
        mcu.set(SYNC_CTRL, 1);
        let start = mcu.sim.now();
        while mcu.get(SYNC_CTRL) & 2 == 0 {
            wait(&mut mcu, Time::from_ns(50));
        }
        (mcu.sim.now() - start).as_ps()
    };
    // 5 cycles for each of the 64 sets that it has blocks of, at 40 MHz here,
    // within a few cycles of the CPU at 20 MHz.
    assert!(time(1) <= 250_000);
    assert!((8_000_000..=8_250_000).contains(&time(2048)));
}

/// Section 3.3.3.3, "Invalidate".
#[test]
fn the_cache_keeps_a_block_until_it_is_invalidated() {
    let (mut mcu, _) = set_up();
    for address in [DATA, DATA + 0x20] {
        read(&mut mcu, address);
    }
    mcu.set(MMU, 2);
    assert_eq!(read(&mut mcu, DATA), word(0x1_0000));
    invalidate(&mut mcu, DATA, 1);
    assert_eq!(read(&mut mcu, DATA), word(0x2_0000));
    assert_eq!(read(&mut mcu, DATA + 0x20), word(0x1_0020));
}

/// The boot ROM's `Cache_Invalidate_ICache_All` writes an address and a size of
/// 0, and ESP-IDF's boot loader relies on it as it maps another page.
#[test]
fn a_size_of_0_invalidates_all_of_the_cache() {
    let (mut mcu, _) = set_up();
    read(&mut mcu, DATA + 0x8020);
    mcu.set(MMU, 2);
    invalidate(&mut mcu, 0, 0);
    assert_eq!(read(&mut mcu, DATA + 0x8020), word(0x2_8020));
}

/// Section 3.3.3.3, "Lock": "when a cache block is locked … the
/// Manual-Invalidate operations will only work on the unlocked data".
#[test]
fn a_locked_block_is_neither_replaced_nor_invalidated() {
    let (mut mcu, _) = set_up();
    read(&mut mcu, DATA);
    mcu.set(LOCK_ADDR, DATA);
    mcu.set(LOCK_SIZE, 1);
    mcu.set(LOCK_CTRL, 1);
    assert_eq!(mcu.get(LOCK_CTRL) & 4, 4);
    invalidate(&mut mcu, 0, 0);
    for n in 1..20 {
        read(&mut mcu, DATA + 0x800 * n);
    }
    assert_eq!(transfers(&mut mcu, DATA), 0);
    // UNLOCK_ENA.
    mcu.set(LOCK_CTRL, 2);
    invalidate(&mut mcu, 0, 0);
    assert_eq!(transfers(&mut mcu, DATA), 1);
}

/// Section 3.3.3.3, "Preload".
#[test]
fn a_preload_reads_blocks_ahead() {
    let (mut mcu, _) = set_up();
    mcu.set(PRELOAD_ADDR, DATA + 0x100);
    mcu.set(PRELOAD_SIZE, 3);
    let start = mcu.sim.now();
    mcu.set(PRELOAD_CTRL, 1);
    assert_eq!(mcu.get(PRELOAD_CTRL) & 2, 0);
    wait(&mut mcu, Time::from_us(200));
    assert_eq!(mcu.get(PRELOAD_CTRL) & 2, 2);
    assert_eq!(selects(&mcu, start), 3);
    assert_eq!(transfers(&mut mcu, DATA + 0x140), 0);
    assert_eq!(mcu.get(DATA + 0x140), word(0x1_0140));
    assert_eq!(transfers(&mut mcu, DATA + 0x160), 1);
}

/// Section 3.3.3, and `extmem_reg.h`: the hardware reports these with an
/// interrupt, and here the run stops.
#[test]
fn an_access_that_the_cache_does_not_take_is_a_fault() {
    for (register, value, what) in [
        (ICACHE_CTRL, 0, "while the cache is off"),
        (SRAM_USAGE_1, 0xF, "while the CPU has SRAM 0"),
        // ICACHE_SHUT_DBUS.
        (ICACHE_CTRL1, 2, "while its bus is off"),
        (SPI0 + CACHE_FCTRL, 4, "while SPI0 takes none from the cache"),
    ] {
        let (mut mcu, _) = set_up();
        mcu.set(register, value);
        assert_refuses(try_read(&mut mcu, DATA), what);
    }
    let (mut mcu, _) = set_up();
    assert_refuses(mcu.try_set(DATA, 0), "a write to the flash through the cache");
}

/// `cache_ll.h`: each bus is turned off by a bit of its own.
#[test]
fn a_bus_that_is_off_leaves_the_other_on() {
    let (mut mcu, _) = set_up();
    mcu.set(ICACHE_CTRL1, 2);
    assert_eq!(read(&mut mcu, CODE), word(0x1_0000));
}

/// Section 3.3.3.2: the CPU executes instructions from the flash.
#[test]
fn the_cpu_runs_a_program_in_the_flash() {
    let program = microsim_asm::riscv_asm!(
        march = "rv32imc",
        base = "0x42000000",
        "
        li a0, 1
        j near
        .org 0x1E
        .option norvc
        near: add a0, a0, a0
        .option rvc
        j far
        .org 0x80
        far: slli a0, a0, 4
        j .
        "
    );
    let code = microsim_loader::elf_parse(program, microsim_loader::EM_RISCV).unwrap();
    let mut mcu = chip(iram!(
        "
        lui a1, 0x3FC81
        next: lw a0, 0(a1)
        beqz a0, next
        jr a0
        "
    ));
    mcu.set(ORDER, 0);
    flash_add(&mut mcu, &code[0].data);
    wait(&mut mcu, READY);
    mcu.set(SRAM_USAGE_1, 0xE);
    mcu.set(SPI0 + CACHE_FCTRL, 5);
    mcu.set(SPI0 + USER1, 23 << 26);
    mcu.set(SPI0 + USER2, 7 << 28 | 0x03);
    mcu.set(ICACHE_CTRL1, 0);
    mcu.set(ICACHE_CTRL, 1);
    mcu.set(MMU, 0);
    mcu.set(ORDER, CODE);
    mcu.run(10_000).unwrap();
    // The addition is in two blocks.
    assert_eq!(mcu.cpu.x(10), 32);
}

/// `spi_mem_reg.h`: FREAD_DIO has the address and the data on two lines, and
/// USR_DUMMY_CYCLELEN is the number of clocks between, less one. The command
/// BBh of the P25Q16H takes the mode bits in the first of them, which D_POL and
/// Q_POL give (its datasheet's section 9.10).
#[test]
fn the_cache_reads_on_two_lines() {
    let (mut mcu, _) = set_up();
    mcu.set(SPI0 + USER, 1 << 29);
    mcu.set(SPI0 + USER1, 23 << 26 | 3);
    mcu.set(SPI0 + USER2, 7 << 28 | 0xBB);
    // FREAD_DIO, FASTRD_MODE, Q_POL and D_POL, and FDUMMY_OUT.
    mcu.set(SPI0 + CTRL, 1 << 23 | 1 << 13 | 3 << 18 | 1 << 3);
    let start = mcu.sim.now();
    assert_eq!(read(&mut mcu, DATA + 0x20), word(0x1_0020));
    // 8 clocks for the command, 12 for the address, 4 and 128.
    assert_eq!(clocks(&mcu, start).len(), 152);
}

/// When SPICLK rises from `from` on.
fn clocks(mcu: &Standalone, from: Time) -> Vec<Time> {
    edges(mcu, "GPIO15", Level::High, from)
}

/// When `pad` goes to `level` from `from` on.
fn edges(mcu: &Standalone, pad: &str, level: Level, from: Time) -> Vec<Time> {
    let history = mcu.nets().history(mcu.pad(pad).unwrap());
    history
        .iter()
        .filter(|&(time, l)| *time >= from && *l == level)
        .map(|(time, _)| *time)
        .collect()
}

/// `spi_mem_reg.h`: SPICLK is the module clock divided by CLKCNT_N + 1, or the
/// module clock itself with CLK_EQU_SYSCLK. It is 20 MHz here, as the CPU runs
/// from the crystal.
#[test]
fn spiclk_is_divided_from_the_module_clock() {
    for (clock, ns) in [(0x8000_0000, 50), (0x1_0001, 100), (0x3_0103, 200)] {
        let (mut mcu, _) = set_up();
        mcu.set(SPI0 + CLOCK, clock);
        let start = mcu.sim.now();
        read(&mut mcu, DATA);
        let clocks = clocks(&mcu, start);
        assert_eq!(clocks.len(), 32 + 256);
        assert_eq!(clocks[1] - clocks[0], Time::from_ns(ns), "{clock:#x}");
    }
}

/// `spimem_flash_ll_set_hold` and `spimem_flash_ll_set_cs_setup`: CS_SETUP_TIME
/// and CS_HOLD_TIME are a number of periods less one, and do nothing without
/// CS_SETUP and CS_HOLD in SPI_MEM_USER_REG.
#[test]
fn the_chip_select_has_its_setup_and_hold_times() {
    for (user, [setup, hold]) in [(0, [50, 50]), (3 << 6, [350, 250])] {
        let (mut mcu, _) = set_up();
        mcu.set(SPI0 + USER, user);
        mcu.set(SPI0 + CTRL2, 1 << 5 | 2);
        let start = mcu.sim.now();
        read(&mut mcu, DATA);
        let [low, high] =
            [Level::Low, Level::High].map(|level| edges(&mcu, "GPIO14", level, start)[0]);
        let clocks = clocks(&mcu, start);
        assert_eq!(clocks[0] - low, Time::from_ns(setup));
        assert_eq!(high - clocks[clocks.len() - 1], Time::from_ns(hold));
    }
}

/// `spi_mem_reg.h`: "tSHSL is (SPI_MEM_CS_HOLD_DELAY[5:0] + 1) MSPI core clock
/// cycles" at least. The model has one more.
#[test]
fn the_chip_select_is_high_between_transfers() {
    for (delay, ns) in [(0, 100), (3, 250)] {
        let (mut mcu, _) = set_up();
        mcu.set(SPI0 + CTRL2, delay << 25);
        mcu.set(PRELOAD_ADDR, DATA);
        mcu.set(PRELOAD_SIZE, 2);
        let start = mcu.sim.now();
        mcu.set(PRELOAD_CTRL, 1);
        wait(&mut mcu, Time::from_us(100));
        let high = edges(&mcu, "GPIO14", Level::High, start)[0];
        let low = edges(&mcu, "GPIO14", Level::Low, start)[1];
        assert_eq!(low - high, Time::from_ns(ns));
    }
}

/// Have SPI1 carry out `command`, and wait for its end.
fn command(mcu: &mut Standalone, command: u32) {
    mcu.set(SPI1 + CMD, command);
    while mcu.get(SPI1 + CMD) != 0 {
        wait(mcu, Time::from_us(1));
    }
}

/// `spi_mem_reg.h`: FLASH_RDID and FLASH_RDSR. The P25Q16H's ID is 856015h (its
/// datasheet's table 8-3).
#[test]
fn spi1_reads_the_id_and_the_status() {
    let (mut mcu, _) = bare();
    command(&mut mcu, FLASH_RDID);
    assert_eq!(mcu.get(SPI1 + W0) & 0xFF_FFFF, 0x15_6085);
    command(&mut mcu, FLASH_WREN);
    command(&mut mcu, FLASH_RDSR);
    assert_eq!(mcu.get(SPI1 + RD_STATUS) & 0xFF, 0x02);
}

/// The status of the flash has no busy bit any more.
fn program_wait(mcu: &mut Standalone) {
    loop {
        command(mcu, FLASH_RDSR);
        if mcu.get(SPI1 + RD_STATUS) & 1 == 0 {
            return;
        }
        wait(mcu, Time::from_us(100));
    }
}

/// `spi_mem_reg.h`: FLASH_SE and FLASH_PP. The address is in bits 23 to 0 of
/// SPI_MEM_ADDR_REG, and "the bit24-bit31 are the byte length of a transfer".
#[test]
fn spi1_erases_and_programs() {
    let (mut mcu, flash) = bare();
    command(&mut mcu, FLASH_WREN);
    mcu.set(SPI1 + ADDR, 0x1000);
    command(&mut mcu, FLASH_SE);
    program_wait(&mut mcu);
    command(&mut mcu, FLASH_WREN);
    mcu.set(SPI1 + W0, 0x4433_2211);
    mcu.set(SPI1 + W0 + 4, 0x6655);
    mcu.set(SPI1 + ADDR, 6 << 24 | 0x1010);
    command(&mut mcu, FLASH_PP);
    program_wait(&mut mcu);
    let memory = flash.memory(&mut mcu.sim);
    assert_eq!(memory[0x1010..0x1018], [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0xFF, 0xFF]);
    assert_eq!((memory[0x0FFF], memory[0x1000]), (image()[0x0FFF], 0xFF));
}

/// `spi_mem_reg.h`: SPI_MEM_USR sends the phases that SPI_MEM_USER_REG has,
/// each with its length, and puts what it reads into W0 on.
#[test]
fn spi1_sends_a_command_of_the_users() {
    let (mut mcu, _) = bare();
    // USR_COMMAND, USR_ADDR, USR_DUMMY and USR_MISO: 0Bh, with 8 clocks of
    // dummy.
    mcu.set(SPI1 + USER, 0xF << 28);
    mcu.set(SPI1 + USER1, 23 << 26 | 7);
    mcu.set(SPI1 + USER2, 7 << 28 | 0x0B);
    mcu.set(SPI1 + ADDR, 0x2_0004);
    mcu.set(SPI1 + MISO_DLEN, 63);
    command(&mut mcu, USR);
    assert_eq!([0, 4].map(|n| mcu.get(SPI1 + W0 + n)), [word(0x2_0004), word(0x2_0008)]);
    // USR_COMMAND and USR_MOSI: the status register, which takes the write
    // after a WREN.
    command(&mut mcu, FLASH_WREN);
    mcu.set(SPI1 + USER, 1 << 31 | 1 << 27);
    mcu.set(SPI1 + USER2, 7 << 28 | 0x01);
    mcu.set(SPI1 + MOSI_DLEN, 7);
    mcu.set(SPI1 + W0, 0x04);
    command(&mut mcu, USR);
    program_wait(&mut mcu);
    assert_eq!(mcu.get(SPI1 + RD_STATUS) & 0xFF, 0x04);
}

/// `spi_mem_reg.h`: SPI_MEM_MST_ST_END_INT and SPI_MEM_SLV_ST_END_INT. The
/// SVD has SPI1's interrupt as source 18, which table 8.3-1 has as reserved.
#[test]
fn the_end_of_a_command_requests_an_interrupt() {
    const STATUS_0: u32 = 0x600C_20F8;
    let (mut mcu, _) = bare();
    command(&mut mcu, FLASH_WREN);
    assert_eq!(mcu.get(SPI1 + INT_RAW), 0x18);
    assert_eq!(read(&mut mcu, STATUS_0) >> 18 & 1, 0);
    mcu.set(SPI1 + INT_ENA, 0x10);
    assert_eq!(read(&mut mcu, STATUS_0) >> 18 & 1, 1);
    mcu.set(SPI1 + INT_CLR, 0x10);
    assert_eq!((mcu.get(SPI1 + INT_RAW), read(&mut mcu, STATUS_0) >> 18 & 1), (0x08, 0));
}

#[test]
fn what_has_no_model_of_spi1_is_a_fault() {
    let (mut mcu, _) = bare();
    assert_refuses(mcu.try_set(SPI1 + CMD, FLASH_READ), "FLASH_READ and FLASH_HPM");
    assert_refuses(mcu.try_set(SPI1 + CMD, FLASH_WREN | FLASH_RDSR), "several commands");
    mcu.set(SPI1 + CMD, FLASH_RDID);
    let what = "a command of SPI1 while it carries out another";
    assert_refuses(mcu.try_set(SPI1 + CMD, FLASH_RDSR), what);
}

/// Registers 16.3 and 16.5: SYSTEM_SPI01_CLK_EN and SYSTEM_SPI01_RST.
#[test]
fn the_controllers_have_a_clock_and_a_reset() {
    let (mut mcu, _) = set_up();
    read(&mut mcu, DATA);
    mcu.set(PERIP_RST_EN0, SPI01);
    mcu.set(PERIP_RST_EN0, 0);
    assert_eq!(mcu.get(SPI0 + CACHE_FCTRL), 0);
    // The cache and the MMU keep what they have.
    assert_eq!((mcu.get(MMU), transfers(&mut mcu, DATA)), (1, 0));
    mcu.set(PERIP_CLK_EN0, ENABLES & !SPI01);
    assert_refuses(mcu.try_get(SPI0 + CTRL), "while the peripheral's clock is off");
}

/// ESP-IDF's `rtc_init.c` clears `SPI_MEM_CLK_EN` of both with "clear register
/// clock force on", and runs from the flash before and after.
#[test]
fn the_controllers_work_without_the_clock_of_their_registers_forced_on() {
    let (mut mcu, _) = set_up();
    for base in [SPI0, SPI1] {
        assert_eq!(mcu.get(base + 0xDC), 1);
        mcu.set(base + 0xDC, 0);
        assert_eq!(mcu.get(base + 0xDC), 0);
    }
    assert_eq!(read(&mut mcu, DATA), word(0x1_0000));
}

/// Register 16.7: SYSTEM_ICACHE_RESET empties the cache, and without
/// SYSTEM_ICACHE_CLK_ON it takes no access.
#[test]
fn the_system_registers_reset_the_cache_and_stop_its_clock() {
    const CACHE_CONTROL: u32 = 0x600C_0040;
    let (mut mcu, _) = set_up();
    assert_eq!(mcu.get(CACHE_CONTROL), 5);
    read(&mut mcu, DATA);
    mcu.set(CACHE_CONTROL, 7);
    mcu.set(CACHE_CONTROL, 5);
    assert_eq!(transfers(&mut mcu, DATA), 1);
    mcu.set(CACHE_CONTROL, 4);
    assert_refuses(try_read(&mut mcu, DATA), "while the cache is off");
}

/// EXTMEM_CACHE_ILG_INT_CLR_REG and EXTMEM_CORE0_ACS_CACHE_INT_CLR_REG, which
/// ESP-IDF v5.5.2 reads to set a bit of each.
#[test]
fn the_registers_that_clear_the_cache_s_interrupts_read_as_zero() {
    let mut mcu = idle();
    for register in [EXTMEM + 0x7C, EXTMEM + 0x88] {
        mcu.set(register, 1);
        assert_eq!(mcu.get(register), 0);
    }
}
