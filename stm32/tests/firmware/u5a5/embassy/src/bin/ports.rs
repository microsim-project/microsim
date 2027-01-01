//! Echoes on USART6, keeps what it got in an EEPROM on I2C5, and sends that back
//! with what ADC1 and ADC2 make of PC0 and PC1, all but the ADCs by DMA.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_stm32::adc::{self, Adc, Resolution, SampleTime};
use embassy_stm32::i2c::{self, I2c};
use embassy_stm32::usart::{self, Uart};
use embassy_stm32::{bind_interrupts, dma, peripherals};
use embassy_time::Timer;

/// A 24LC256 with its address pins low.
const EEPROM: u8 = 0x50;

bind_interrupts!(struct Irqs {
    USART6 => usart::InterruptHandler<peripherals::USART6>;
    I2C5_EV => i2c::EventInterruptHandler<peripherals::I2C5>;
    I2C5_ER => i2c::ErrorInterruptHandler<peripherals::I2C5>;
    GPDMA1_CHANNEL0 => dma::InterruptHandler<peripherals::GPDMA1_CH0>;
    GPDMA1_CHANNEL1 => dma::InterruptHandler<peripherals::GPDMA1_CH1>;
    GPDMA1_CHANNEL2 => dma::InterruptHandler<peripherals::GPDMA1_CH2>;
    GPDMA1_CHANNEL3 => dma::InterruptHandler<peripherals::GPDMA1_CH3>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(u5a5::config());
    let config = usart::Config::default();
    let mut port =
        Uart::new(p.USART6, p.PC3, p.PC2, p.GPDMA1_CH0, p.GPDMA1_CH1, Irqs, config).unwrap();
    let config = i2c::Config::default();
    let mut bus = I2c::new(p.I2C5, p.PD1, p.PD0, p.GPDMA1_CH2, p.GPDMA1_CH3, Irqs, config);

    let mut text = [0; 8];
    port.write(b"?").await.unwrap();
    port.read(&mut text).await.unwrap();
    let mut page = [0; 10];
    page[2..].copy_from_slice(&text);
    bus.write(EEPROM, &page).await.unwrap();
    // "5 ms maximum" for a page.
    Timer::after_millis(6).await;
    let mut kept = [0; 8];
    bus.write_read(EEPROM, &[0, 0], &mut kept).await.unwrap();
    port.write(&kept).await.unwrap();

    let mut config = adc::Config::default();
    config.resolution = Some(Resolution::Bits14);
    let mut one = Adc::new_blocking(p.ADC1, config);
    let mut config = adc::Config::default();
    config.resolution = Some(Resolution::Bits14);
    let mut two = Adc::new_blocking(p.ADC2, config);
    let (mut pc0, mut pc1) = (p.PC0, p.PC1);
    for result in [
        one.blocking_read(&mut pc0, SampleTime::Cycles20),
        two.blocking_read(&mut pc1, SampleTime::Cycles20),
    ] {
        port.write(&result.to_be_bytes()).await.unwrap();
    }
    port.flush().await.unwrap();
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    cortex_m::asm::udf()
}
