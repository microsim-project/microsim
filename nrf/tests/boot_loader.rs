//! The boot loader that the XIAO nRF52840 comes with, by which a computer
//! copies a program to it as to a disk.
//!
//! It is Adafruit's, whose image has Nordic's Master Boot Record and
//! SoftDevice, which are not free software. So it is not part of Microsim, and
//! these tests are ignored by default. They need `XIAO_NRF52840_BOOTLOADER` to
//! name `xiao_nrf52840_ble_bootloader-0.11.0_s140_7.3.0.hex` of the release
//! 0.11.0 of <https://github.com/adafruit/Adafruit_nRF52_Bootloader>, and then
//! run with `cargo test --workspace --no-fail-fast -- --include-ignored`.

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_devices::usb::msc::{Disk, DiskError};
use microsim_loader::{EM_ARM, elf_parse, ihex_parse};
use microsim_nrf::nrf52840::{Config, Standalone, device};

use crate::chip::{Bus, crystal_place, level, usb_host, wait};

/// The board with the boot loader, and no program.
fn xiao() -> Standalone {
    let path = std::env::var_os("XIAO_NRF52840_BOOTLOADER")
        .expect("XIAO_NRF52840_BOOTLOADER names the image of the boot loader");
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("{}: {error}", path.display()));
    let config = Config::new(device()).part("nRF52840-QIAA-F").temperature(25.0);
    let mut mcu = Standalone::new(config).unwrap();
    // Its timers read COUNTER before the LFCLK runs.
    mcu.sim.allow(FindingKind::Erratum);
    crystal_place(&mut mcu, ["XC1", "XC2"], 32_000_000, None);
    crystal_place(&mut mcu, ["P0.00", "P0.01"], 32_768, None);
    mcu.load(&ihex_parse(&text).unwrap()).unwrap();
    mcu
}

/// Turns the blue LED on, on P0.06. Programs start behind the SoftDevice.
const PROGRAM: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x27000",
    "
        .word 0x20040000, main
        .thumb_func
    main:
        ldr r0, =0x50000500
        movs r1, #1 << 6
        str r1, [r0, #0x0C] @ OUTCLR
        str r1, [r0, #0x18] @ DIRSET
        b .
    "
);

const BLUE: &str = "P0.06";

/// The blocks of `PROGRAM` as a UF2 file, whose format
/// <https://github.com/microsoft/uf2> describes, for the family of the
/// nRF52840.
fn uf2() -> Vec<u8> {
    let segments = elf_parse(PROGRAM, EM_ARM).unwrap();
    let [segment] = &segments[..] else { panic!("the program is one segment") };
    let count = segment.data.len().div_ceil(256) as u32;
    let blocks = segment.data.chunks(256).zip(0..).flat_map(|(data, n)| {
        let address = segment.addr + 256 * n;
        let words = [0x0A32_4655, 0x9E5D_5157, 0x2000, address, 256, n, count, 0xADA5_2840_u32];
        let mut block: Vec<u8> = words.iter().flat_map(|word| word.to_le_bytes()).collect();
        block.extend(data);
        block.resize(508, 0);
        block.extend(0x0AB1_6F30_u32.to_le_bytes());
        block
    });
    blocks.collect()
}

/// The file with `name` in the root folder of the FAT16 volume on `disk`, which
/// fits in a cluster, and the first block of the clusters.
async fn file_read(disk: &mut Disk, name: &[u8; 11]) -> Result<(Vec<u8>, u32), DiskError> {
    let boot = disk.read(0, 1).await?;
    let half = |bytes: &[u8], at: usize| u32::from(u16::from_le_bytes([bytes[at], bytes[at + 1]]));
    let (cluster, reserved) = (u32::from(boot[13]), half(&boot, 14));
    let (fats, entries, fat) = (u32::from(boot[16]), half(&boot, 17), half(&boot, 22));
    let folder = reserved + fats * fat;
    let clusters = folder + entries.div_ceil(16);
    let folder = disk.read(folder, 1).await?;
    let entry = folder.chunks(32).find(|entry| entry[..11] == *name).expect("the file is there");
    let file = clusters + (half(entry, 26) - 2) * cluster;
    let mut data = disk.read(file, 1).await?;
    data.truncate(half(entry, 28) as usize);
    Ok((data, clusters))
}

/// Without a program the boot loader waits for one: it is a disk with a file
/// that tells of the board. Once all blocks of a UF2 file are written to the
/// disk, wherever that is, it starts the program.
#[test]
#[ignore = "needs the boot loader of the XIAO nRF52840"]
fn the_boot_loader_of_the_xiao_takes_a_uf2_file_and_starts_it() {
    let mut mcu = xiao();
    let (mut host, _) = usb_host(&mut mcu);
    let mut script = mcu.sim.component_build("the host's script", None);
    let task = script.spawn(|cx| async move {
        cx.delay(Time::from_ms(50)).await;
        let found = host.enumerate(7).await.unwrap();
        let mut disk = Disk::open(&host, &found).await.unwrap();
        let (info, clusters) = file_read(&mut disk, b"INFO_UF2TXT").await.unwrap();
        disk.write(clusters + 1000, &uf2()).await.unwrap();
        (found.device, String::from_utf8(info).unwrap())
    });
    let (device, info) = loop {
        wait(&mut mcu, Time::from_ms(10));
        if let Some(result) = mcu.sim.result_take(&task) {
            break result;
        }
    };
    assert_eq!((device.vendor, device.product), (0x2886, 0x0044));
    assert!(info.starts_with("UF2 Bootloader 0.11.0"), "{info}");
    assert!(info.contains("Board-ID: nRF52840-SeeedXiao-v1"), "{info}");
    // It protects itself from the program, and starts it.
    wait(&mut mcu, Time::from_ms(500));
    assert_eq!(level(&mcu, BLUE), Level::Low);
    // From then on it starts the program after a reset, once it has waited half
    // a second for a second one.
    mcu.reset(Reset::External).unwrap();
    assert_eq!(level(&mcu, BLUE), Level::Floating);
    wait(&mut mcu, Time::from_ms(1000));
    assert_eq!(level(&mcu, BLUE), Level::Low);
    wait(&mut mcu, Time::from_ms(100));
    assert_eq!([level(&mcu, BLUE), level(&mcu, "D+")], [Level::Low, Level::Floating]);
    // After a soft reset it does not wait, if the program has cleared the reset
    // pin's bit in RESETREAS before.
    mcu.set(0x4000_0400, 1);
    mcu.reset(Reset::Software).unwrap();
    assert_eq!(level(&mcu, BLUE), Level::Floating);
    wait(&mut mcu, Time::from_ms(50));
    assert_eq!(level(&mcu, BLUE), Level::Low);
}
