//! A serial port over USB that echoes packets in upper case, after Embassy's
//! example `usb_serial`.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_stm32::pac::GPIOA;
use embassy_stm32::pac::gpio::vals::Moder;
use embassy_stm32::usb::{self, Driver};
use embassy_stm32::{bind_interrupts, peripherals};
use embassy_usb::Builder;
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};

bind_interrupts!(struct Irqs {
    USB => usb::InterruptHandler<peripherals::USB>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(u545::config());
    // embassy-stm32 leaves PA11 and PA12 in analog mode, where DS14216 has the
    // USB as their alternate function 10.
    for pin in [11, 12] {
        GPIOA.afr(1).modify(|w| w.set_afr(pin - 8, 10));
        GPIOA.moder().modify(|w| w.set_moder(pin, Moder::ALTERNATE));
    }
    let driver = Driver::new(p.USB, Irqs, p.PA12, p.PA11);

    let mut config = embassy_usb::Config::new(0xC0DE, 0xCAFE);
    config.manufacturer = Some("Embassy");
    config.product = Some("USB-serial example");
    config.serial_number = Some("12345678");
    let (mut configuration, mut bos, mut control) = ([0; 256], [0; 256], [0; 64]);
    let mut state = State::new();
    let mut builder =
        Builder::new(driver, config, &mut configuration, &mut bos, &mut [], &mut control);
    let mut class = CdcAcmClass::new(&mut builder, &mut state, 64);
    let mut usb = builder.build();

    let echoes = async {
        let mut packet = [0; 64];
        loop {
            class.wait_connection().await;
            while let Ok(length) = class.read_packet(&mut packet).await {
                packet[..length].make_ascii_uppercase();
                if class.write_packet(&packet[..length]).await.is_err() {
                    break;
                }
            }
        }
    };
    join(usb.run(), echoes).await;
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    cortex_m::asm::udf()
}
