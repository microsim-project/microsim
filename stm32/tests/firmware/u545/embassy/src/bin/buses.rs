//! Copies the start of a flash on SPI1 (PA5 to PA7, /CS on PA4) to an EEPROM on
//! I2C1 (PB6 and PB7) and reads it back, by DMA. Then it echoes lines from
//! USART1 (PA9 and PA10) in upper case, by DMA too, and PA8 goes high while PB3
//! is low, by EXTI.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::i2c::{self, I2c};
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::{self, Uart};
use embassy_stm32::{bind_interrupts, dma, interrupt, peripherals};
use embassy_time::Timer;

bind_interrupts!(struct Irqs {
    USART1 => usart::InterruptHandler<peripherals::USART1>;
    I2C1_EV => i2c::EventInterruptHandler<peripherals::I2C1>;
    I2C1_ER => i2c::ErrorInterruptHandler<peripherals::I2C1>;
    EXTI3 => exti::InterruptHandler<interrupt::typelevel::EXTI3>;
    GPDMA1_CHANNEL0 => dma::InterruptHandler<peripherals::GPDMA1_CH0>;
    GPDMA1_CHANNEL1 => dma::InterruptHandler<peripherals::GPDMA1_CH1>;
    GPDMA1_CHANNEL2 => dma::InterruptHandler<peripherals::GPDMA1_CH2>;
    GPDMA1_CHANNEL3 => dma::InterruptHandler<peripherals::GPDMA1_CH3>;
    GPDMA1_CHANNEL4 => dma::InterruptHandler<peripherals::GPDMA1_CH4>;
    GPDMA1_CHANNEL5 => dma::InterruptHandler<peripherals::GPDMA1_CH5>;
});

/// The EEPROM's address on the bus.
const EEPROM: u8 = 0x50;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(u545::config());

    let mut uart_config = usart::Config::default();
    uart_config.baudrate = 1_000_000;
    let uart = Uart::new(p.USART1, p.PA10, p.PA9, p.GPDMA1_CH0, p.GPDMA1_CH1, Irqs, uart_config);
    let mut uart = uart.unwrap();

    let mut spi_config = spi::Config::default();
    spi_config.frequency = Hertz(10_000_000);
    // The flash drives MISO only while it answers.
    spi_config.miso_pull = Pull::Up;
    let mut cs = Output::new(p.PA4, Level::High, Speed::VeryHigh);
    let mut spi =
        Spi::new(p.SPI1, p.PA5, p.PA7, p.PA6, p.GPDMA1_CH2, p.GPDMA1_CH3, Irqs, spi_config);
    // Read Data at address 0, and eight bytes.
    let (mut command, mut answer) = ([0; 12], [0; 12]);
    command[0] = 0x03;
    cs.set_low();
    spi.transfer(&mut answer, &command).await.unwrap();
    cs.set_high();

    let mut i2c_config = i2c::Config::default();
    i2c_config.frequency = Hertz(400_000);
    let mut i2c = I2c::new(p.I2C1, p.PB6, p.PB7, p.GPDMA1_CH4, p.GPDMA1_CH5, Irqs, i2c_config);
    let mut page = [0; 10];
    page[..2].copy_from_slice(&[0x01, 0x00]);
    page[2..].copy_from_slice(&answer[4..]);
    i2c.write(EEPROM, &page).await.unwrap();
    // The EEPROM writes the page.
    Timer::after_millis(10).await;
    let mut copy = [0; 9];
    i2c.write_read(EEPROM, &[0x01, 0x00], &mut copy[..8]).await.unwrap();
    copy[8] = b'\n';
    uart.write(&copy).await.unwrap();

    let echoes = async {
        let mut line = [0; 32];
        loop {
            let length = uart.read_until_idle(&mut line).await.unwrap();
            line[..length].make_ascii_uppercase();
            uart.write(&line[..length]).await.unwrap();
        }
    };
    let mut button = ExtiInput::new(p.PB3, p.EXTI3, Pull::Up, Irqs);
    let mut led = Output::new(p.PA8, Level::Low, Speed::Low);
    let follows = async {
        loop {
            button.wait_for_any_edge().await;
            led.set_level(if button.is_low() { Level::High } else { Level::Low });
        }
    };
    join(echoes, follows).await;
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    cortex_m::asm::udf()
}
