//! Plays a count on SAI1's block A (SCK on PA8, FS on PA9 and SD on PA10), and
//! records it again with block B, whose SD is PB5, by DMA with ring buffers.
//! What it has recorded goes out on LPUART1 (PA2).

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_stm32::rcc::mux::Saisel;
use embassy_stm32::sai::{self, MasterClockDivider, Sai};
use embassy_stm32::usart::{self, UartTx};
use embassy_stm32::{bind_interrupts, dma, peripherals};

bind_interrupts!(struct Irqs {
    GPDMA1_CHANNEL0 => dma::InterruptHandler<peripherals::GPDMA1_CH0>;
    GPDMA1_CHANNEL1 => dma::InterruptHandler<peripherals::GPDMA1_CH1>;
});

/// The words that go into the ring buffer at once, and how often.
const CHUNK: usize = 32;
const CHUNKS: usize = 8;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = u545::config();
    // 16 MHz, for 31.25 kHz.
    config.rcc.mux.sai1sel = Saisel::HSI;
    let p = embassy_stm32::init(config);

    let mut uart_config = usart::Config::default();
    uart_config.baudrate = 1_000_000;
    let mut uart = UartTx::new_blocking(p.LPUART1, p.PA2, uart_config).unwrap();

    let mut recorded = [0u16; CHUNK * CHUNKS];
    let (mut play_ring, mut record_ring) = ([0u16; 4 * CHUNK], [0u16; 4 * CHUNK]);
    let (a, b) = sai::split_subblocks(p.SAI1);
    // I2S with 16 bits.
    let mut play = sai::Config::default();
    play.bit_order = sai::BitOrder::MsbFirst;
    play.master_clock_divider = MasterClockDivider::DIV2;
    play.clock_strobe = sai::ClockStrobe::Falling;
    let mut record = play;
    record.tx_rx = sai::TxRx::Receiver;
    record.sync_input = sai::SyncInput::Internal;
    // The slave is enabled first: RM0456 rev 7 section 69.4.3.
    let mut input = Sai::new_synchronous(b, p.PB5, p.GPDMA1_CH1, &mut record_ring, Irqs, record);
    let mut output =
        Sai::new_asynchronous(a, p.PA8, p.PA10, p.PA9, p.GPDMA1_CH0, &mut play_ring, Irqs, play);
    input.start().unwrap();
    let plays = async {
        for chunk in 0..CHUNKS + 4 {
            let words = core::array::from_fn::<u16, CHUNK, _>(|n| (chunk * CHUNK + n + 1) as u16);
            output.write(&words).await.unwrap();
        }
    };
    let records = async {
        for chunk in recorded.chunks_exact_mut(CHUNK) {
            input.read(chunk).await.unwrap();
        }
    };
    join(plays, records).await;

    for word in recorded {
        uart.blocking_write(&word.to_le_bytes()).unwrap();
    }
    // The SAI goes on: a driver that ends leaves SD floating in the last frame.
    core::future::pending::<()>().await;
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    cortex_m::asm::udf()
}
