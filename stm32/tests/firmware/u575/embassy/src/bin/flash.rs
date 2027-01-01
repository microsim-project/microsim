//! Reads a W25Q16JV with OCTOSPI2 through port 1 of the OCTOSPIM: its JEDEC ID,
//! and its first 8 bytes on four lines, by a command and by the window of
//! memory-mapped mode. USART1 sends them on PA9.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_stm32::ospi::{
    AddressSize, Config, DummyCycles, MemorySize, Ospi, OspiWidth, TransferConfig,
};
use embassy_stm32::pac;
use embassy_stm32::usart::{self, UartTx};

/// Table 5 of RM0456 rev 7.
const OCTOSPI2_WINDOW: *const u8 = 0x7000_0000 as *const u8;

/// Fast Read Quad Output.
const READ: TransferConfig = TransferConfig {
    iwidth: OspiWidth::SING,
    instruction: Some(0x6B),
    isize: AddressSize::_8Bit,
    idtr: false,
    adwidth: OspiWidth::SING,
    address: Some(0),
    adsize: AddressSize::_24bit,
    addtr: false,
    abwidth: OspiWidth::NONE,
    alternate_bytes: None,
    absize: AddressSize::_8Bit,
    abdtr: false,
    dwidth: OspiWidth::QUAD,
    ddtr: false,
    dummy: DummyCycles::_8,
    dqse: false,
    sioo: false,
};

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(u575::config());
    // The driver clears EN of both OCTOSPIs before it enables the clock of its
    // own, which "is not supported" (RM0456 rev 7 section 11.8.31).
    pac::RCC.ahb2enr2().modify(|w| {
        w.set_octospi1en(true);
        w.set_octospi2en(true);
    });
    let mut config = Config::default();
    config.device_size = MemorySize::_2MiB;
    config.clock_prescaler = 3;
    let mut flash = Ospi::new_blocking_quadspi(
        p.OCTOSPI2, p.PF10, p.PE12, p.PE13, p.PE14, p.PE15, p.PE11, config,
    );
    let (mut id, mut bytes) = ([0; 3], [0; 8]);
    let identify = TransferConfig {
        instruction: Some(0x9F),
        adwidth: OspiWidth::NONE,
        address: None,
        dwidth: OspiWidth::SING,
        dummy: DummyCycles::_0,
        ..READ
    };
    flash.blocking_read(&mut id, identify).unwrap();
    flash.blocking_read(&mut bytes, READ).unwrap();
    flash.enable_memory_mapped_mode(READ, READ).unwrap();
    let window = unsafe { OCTOSPI2_WINDOW.cast::<[u8; 8]>().read_volatile() };

    let mut console = UartTx::new_blocking(p.USART1, p.PA9, usart::Config::default()).unwrap();
    console.blocking_write(&id).unwrap();
    console.blocking_write(&bytes).unwrap();
    console.blocking_write(&window).unwrap();
    console.blocking_flush().unwrap();
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    cortex_m::asm::udf()
}
