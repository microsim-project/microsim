//! Booting from the flash, with the boot ROM and ESP-IDF's second stage boot
//! loader. TRM 1.4 chapter 7.

use microsim_asm::riscv_asm;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_esp::esp32c3::{Config, Standalone, device};
use microsim_loader::{EM_RISCV, elf_parse};

use crate::flash::flash_add;

const ROM: &[u8] = include_bytes!("bootrom/esp32c3_rev3_rom.elf");
pub const BOOTLOADER: &[u8] = include_bytes!("firmware/bootloader/esp32c3-bootloader.bin");

/// What the boot ROM prints before the line that says where it boots from.
const BANNER: &str = "ESP-ROM:esp32c3-api1-20210207\r\nBuild:Feb  7 2021\r\n";

/// A chip with its boot ROM and a flash that holds `image`.
pub fn board(image: &[u8]) -> Standalone {
    let config = Config::new(device()).part("ESP32-C3FH4").rom(ROM);
    let mut mcu = Standalone::new(config).unwrap();
    flash_add(&mut mcu, image);
    mcu
}

/// What U0TXD has sent, at 115200 Bd.
pub fn console(mcu: &Standalone) -> String {
    const BIT: u64 = 1_000_000_000_000 / 115_200;
    let edges = mcu.nets().history(mcu.pad("GPIO21").unwrap());
    let level_at = |time: Time| {
        let after = edges.partition_point(|&(edge, _)| edge <= time);
        edges[after - 1].1 == Level::High
    };
    let (mut text, mut free) = (Vec::new(), Time::ZERO);
    let now = mcu.sim.now();
    for &(start, level) in edges {
        let middle = |bit: u64| start + Time::from_ps(BIT * (2 * bit + 1) / 2);
        if level != Level::Low || start < free || middle(9) > now {
            continue;
        }
        text.push((0..8).fold(0, |byte, bit| byte | u8::from(level_at(middle(bit + 1))) << bit));
        free = middle(9);
    }
    // A byte that the program cuts off is not text.
    String::from_utf8_lossy(&text).into_owned()
}

/// Run until the console has `text` in it.
#[track_caller]
pub fn run_to(mcu: &mut Standalone, text: &str) -> String {
    for _ in 0..40 {
        let end = mcu.sim.now() + Time::from_ms(10);
        mcu.advance_to(end).unwrap();
        let said = console(mcu);
        if said.contains(text) {
            return said;
        }
    }
    panic!("the console has:\n{}", console(mcu));
}

/// An image for the boot ROM or the second stage: a header, and `segments` by
/// their addresses. "Firmware Image Format" of esptool's documentation.
fn app_image(entry: u32, segments: &[(u32, Vec<u8>)]) -> Vec<u8> {
    // DIO, 80 MHz and 2 MB. Chip 5 is the ESP32-C3. No digest is appended.
    let mut image = vec![0xE9, segments.len() as u8, 2, 0x1F];
    image.extend(entry.to_le_bytes());
    image.extend([0xEE, 0, 0, 0, 5, 0, 0, 0, 0, 0xFF, 0xFF, 0, 0, 0, 0, 0]);
    let mut checksum = 0xEF;
    for (address, data) in segments {
        image.extend(address.to_le_bytes());
        image.extend((data.len() as u32).to_le_bytes());
        image.extend(data);
        checksum = data.iter().fold(checksum, |sum, byte| sum ^ byte);
    }
    image.resize(image.len() | 15, 0);
    image.push(checksum);
    image
}

/// Two megabytes of an erased flash, with `parts` at their addresses.
pub fn flash_image(parts: &[(usize, &[u8])]) -> Vec<u8> {
    let mut image = vec![0xFF; 0x20_0000];
    for (address, data) in parts {
        image[*address..][..data.len()].copy_from_slice(data);
    }
    image
}

/// An entry of a partition table, as ESP-IDF's "Partition Tables" has them.
fn partition([kind, subtype]: [u8; 2], offset: u32, size: u32, name: &str) -> Vec<u8> {
    let mut entry = vec![0xAA, 0x50, kind, subtype];
    entry.extend(offset.to_le_bytes());
    entry.extend(size.to_le_bytes());
    entry.extend(name.as_bytes());
    entry.resize(32, 0);
    entry
}

/// A program that prints `app`, a text that it has on the data bus. The second
/// stage takes an image with a segment on each bus.
fn app() -> Vec<u8> {
    // The headers end at 0x20 of the page, and the second segment follows at
    // the same place in the next.
    let mut text = b"app\n\0".to_vec();
    text.resize(0x1_0000 - 8, 0);
    let program = riscv_asm!(
        march = "rv32imc",
        base = "0x42010020",
        "
        lui a0, 0x60000
        li a1, 0x3C000020
        next:
        lbu a2, 0(a1)
        beqz a2, .
        sw a2, 0(a0)
        addi a1, a1, 1
        j next
        "
    );
    let mut code = elf_parse(program, EM_RISCV).unwrap().remove(0).data;
    code.resize(code.len().next_multiple_of(4), 0);
    app_image(0x4201_0020, &[(0x3C00_0020, text), (0x4201_0020, code)])
}

/// The boot ROM loads the second stage from the start of the flash, which finds
/// the app by the partition table at 0x8000 and maps it.
#[test]
fn an_app_starts_behind_esp_idfs_boot_loader() {
    let app = app();
    let table = partition([0, 0], 0x1_0000, 0x10_0000, "factory");
    let image = flash_image(&[(0, BOOTLOADER), (0x8000, &table), (0x1_0000, &app)]);
    let mut mcu = board(&image);
    let said = run_to(&mut mcu, "app\n");
    assert!(said.starts_with(BANNER), "{said}");
    // Table 6.1-1 has the cause of the reset, and table 7.2-1 the boot mode.
    for line in [
        "rst:0x1 (POWERON),boot:0x8 (SPI_FAST_FLASH_BOOT)\r\n",
        "mode:DIO, clock div:1\r\n",
        "entry 0x403cbf1a\r\n",
        "boot: ESP-IDF v6.1-829-g9a97f6c54ec 2nd stage bootloader",
        "boot: chip revision: v0.4",
        "boot.esp32c3: SPI Speed      : 80MHz",
        "boot.esp32c3: SPI Flash Size : 2MB",
        "boot:  0 factory          factory app      00 00 00010000 00100000",
        "esp_image: segment 0: paddr=00010020 vaddr=3c000020 size=0fff8h ( 65528) map",
        "esp_image: segment 1: paddr=00020020 vaddr=42010020",
        "boot: Loaded app from partition at offset 0x10000",
    ] {
        assert!(said.contains(line), "{line} in:\n{said}");
    }
}

/// An image that the second stage does not take: it resets the chip, and the
/// boot ROM says so, with the PC that ASSIST_DEBUG has kept (section 17.3.3).
#[test]
fn a_boot_loader_without_an_app_resets_the_chip() {
    let table = partition([0, 0], 0x1_0000, 0x10_0000, "factory");
    let mut mcu = board(&flash_image(&[(0, BOOTLOADER), (0x8000, &table)]));
    let said = run_to(&mut mcu, "Saved PC:0x");
    assert!(said.contains("No bootable app partitions in the partition table"), "{said}");
    assert!(said.contains("rst:0x3 (RTC_SW_SYS_RST),boot:0x8 (SPI_FAST_FLASH_BOOT)"), "{said}");
}

/// ESP-IDF's `esp_rom_efuse.h` and Espressif's "esp32c3-direct-boot-example":
/// with 0xAEDB_041D twice at the start of the flash, the boot ROM of revision
/// v0.3 maps the flash and jumps to 0x4200_0008.
#[test]
fn a_program_starts_from_the_flash_by_direct_boot() {
    let program = riscv_asm!(
        march = "rv32imc",
        base = "0x42000000",
        "
        .word 0xAEDB041D, 0xAEDB041D
        lui a0, 0x60000
        li a1, 'd'
        sw a1, 0(a0)
        li a1, '\\n'
        sw a1, 0(a0)
        j .
        "
    );
    let code = elf_parse(program, EM_RISCV).unwrap().remove(0).data;
    let mut mcu = board(&flash_image(&[(0, &code)]));
    let said = run_to(&mut mcu, "d\n");
    assert!(said.starts_with(BANNER), "{said}");
    assert_eq!(mcu.cpu.pc >> 8, 0x42_0000);
}

/// The boot ROM reads the header of the image, and stays as there is none.
#[test]
fn an_erased_flash_has_nothing_to_boot() {
    let mut mcu = board(&flash_image(&[]));
    let said = run_to(&mut mcu, "invalid header: 0xffffffff");
    assert!(said.contains("(SPI_FAST_FLASH_BOOT)"), "{said}");
}
