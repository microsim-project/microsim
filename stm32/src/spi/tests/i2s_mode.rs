//! SPI1 in I2S mode, against RM0490 rev 6 section 27.7. WS is on PA4, CK on
//! PA5, MCK on PA6 and SD on PA7, with AF0 (DS13867 rev 4 table 13). I2S1 runs
//! on SYSCLK, which is HCLK at 12 MHz.

use microsim_core::sim::net::DriverId;

use super::*;
use crate::spi::i2s::{
    ASTRTEN, CHSIDE, CONTROLLER as I2S_CONTROLLER, I2SE, I2SMOD, MCKOE, ODD, RECEIVE,
};

const RCC_CFGR: u32 = 0x4002_1008;

/// The board with SPI1 on its pins and nothing else on them.
fn chip() -> Bench {
    let mut b = board(on_c031(), SLEEP);
    b.set_up();
    b.at(10);
    b
}

/// Set SPI1 up with `cfgr`, and then I2SE.
fn enable(b: &mut Bench, cfgr: u32) {
    b.set(reg::I2SCFGR, I2SMOD | cfgr).set(reg::I2SCFGR, I2SMOD | I2SE | cfgr);
}

/// The cycles at which `net` rose after `from`.
fn rises(b: &Bench, net: NetId, from: u64) -> Vec<u64> {
    let edges = b.edges(net, from).into_iter();
    edges.filter(|&(_, level)| level == Level::High).map(|(cycle, _)| cycle).collect()
}

/// The level of `net` at each of `cycles`, as a string of digits.
fn at(b: &Bench, net: NetId, cycles: &[u64]) -> String {
    let clock = b.mcu.chip.clock();
    let level = |cycle: u64| b.mcu.nets().level_at(net, clock.time_of_edge(cycle));
    cycles.iter().map(|&cycle| if level(cycle) == Level::High { '1' } else { '0' }).collect()
}

/// A driver of the bench on `net`.
fn driver(b: &mut Bench, net: NetId) -> DriverId {
    b.mcu.sim.build(b.bench).driver_add(net, Electrical::PLACEHOLDER)
}

/// A controller sends each half-word that SPI_DR has, MSB first. With the
/// Philips standard WS is low for the left channel, a clock ahead of it. CK
/// has SYSCLK divided by 2 × I2SDIV + ODD.
///
/// RM0490 rev 6 section 27.7.4: without MCK,
/// "Fs = F I2SxCLK / (32 × (CHLEN + 1) × ((2 × I2SDIV) + ODD))", which is CK
/// over the 32 × (CHLEN + 1) bits of a frame. Section 27.7.2, Philips standard:
/// WS "is activated one CK clock cycle before the first bit (MSB) is
/// available", and data "are read on the rising edge (for the receiver)".
/// RM0490 rev 6 section 6.4.20: I2S1SEL "00: SYSCLK".
#[test]
fn a_controller_sends_on_ck_divided_from_sysclk() {
    let mut b = chip();
    b.set(reg::I2SPR, ODD | 3);
    let from = b.now();
    enable(&mut b, I2S_CONTROLLER);
    for word in [0xA5F0, 0x0FF1] {
        b.until(TXE, true);
        b.set(reg::DR, word);
    }
    b.until(BSY, false);
    let rises = rises(&b, b.sck, from);
    let periods: Vec<u64> = rises.windows(2).map(|pair| pair[1] - pair[0]).collect();
    assert!(periods.iter().all(|&period| period == 7), "{periods:?}");
    // With CK at rest low it rises once to begin with, and then once for the
    // clock before the frame (figure 313).
    let frame = &rises[2..34];
    assert_eq!(at(&b, b.mosi, frame), format!("{:016b}{:016b}", 0xA5F0, 0x0FF1));
    // WS rises with the left channel's last bit, a clock before the right
    // channel's MSB, and stays high after the frame.
    assert_eq!(at(&b, b.nss, frame), "0".repeat(15) + &"1".repeat(17));
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// With MCKOE, MCK on PA6 has SYSCLK divided by 2 × I2SDIV + ODD, and CK an
/// eighth of it for channels of 16 bits.
///
/// RM0490 rev 6 section 27.7.4: with MCK, "Fs = F I2SxCLK / (256 × ((2 ×
/// I2SDIV) + ODD))". Section 27.7.1: MCK is "256 × fS for all I2S modes", and
/// a frame of two channels of 16 bits takes 32 periods of CK.
#[test]
fn mck_divides_sysclk_and_ck_is_an_eighth_of_it() {
    let mut b = chip();
    b.set(reg::I2SPR, MCKOE | 2);
    let from = b.now();
    enable(&mut b, I2S_CONTROLLER);
    b.until(TXE, true);
    b.set(reg::DR, 0x1234);
    b.until(TXE, true);
    b.set(reg::DR, 0x5678);
    b.until(BSY, false);
    let mck = rises(&b, b.miso, from);
    assert!(mck.windows(2).all(|pair| pair[1] - pair[0] == 4), "{mck:?}");
    let ck = rises(&b, b.sck, from);
    assert!(ck.windows(2).all(|pair| pair[1] - pair[0] == 32), "{ck:?}");
}

/// A controller that receives sets RXNE for each half-word, with CHSIDE for
/// the channel it came from.
///
/// RM0490 rev 6 section 27.7.5, "Reception sequence": "each time the Rx buffer
/// is full, the RXNE flag is set", and "CHSIDE is updated after each
/// reception." Section 27.7.7: CHSIDE "indicates from which channel side data
/// have been received."
#[test]
fn a_controller_receives_half_words_with_their_channel() {
    let mut b = chip();
    let mosi = b.mosi;
    let sd = driver(&mut b, mosi);
    b.mcu.drive(sd, Drive::PullUp);
    b.set(reg::I2SPR, 2);
    enable(&mut b, I2S_CONTROLLER | RECEIVE);
    for chside in [0, CHSIDE, 0] {
        b.until(RXNE, true);
        assert_eq!(b.read(reg::SR) & CHSIDE, chside);
        assert_eq!(b.read(reg::DR), 0xFFFF);
    }
    assert_eq!(b.read(reg::SR) & BSY, 0, "BSY is kept low");
}

/// A target takes CK and WS from the board and reads SD at each rise of CK,
/// from the clock after WS falls, with the Philips standard.
///
/// RM0490 rev 6 section 27.7.6: "The clock and WS signals are input from the
/// external master". Section 27.7.3: with ASTRTEN clear "the hardware waits for
/// the appropriate transition on the incoming WS signal", which "is a falling
/// edge on WS signal when I2S Philips Standard is used".
#[test]
fn a_target_reads_sd_on_the_boards_ck_and_ws() {
    let mut b = chip();
    let [ck, ws, sd] = [b.sck, b.nss, b.mosi].map(|net| driver(&mut b, net));
    let (period, now) = (20, b.now() + 1);
    let start = now + 50;
    let mut drive = |driver: DriverId, high: bool, cycle: u64| {
        let time = b.mcu.time_of_cycle(cycle);
        b.mcu.driver_schedule(driver, if high { Drive::High } else { Drive::Low }, time);
    };
    drive(ck, false, now);
    drive(ws, true, now);
    drive(sd, false, now);
    let words: u32 = 0xA5C3_0F81;
    // WS falls with CK a period before the MSB, and rises a period before
    // the right channel's.
    for n in 0..=32 {
        let fall = start + n * period;
        if n == 0 {
            drive(ws, false, fall);
        }
        if n == 16 {
            drive(ws, true, fall);
        }
        if n > 0 {
            drive(sd, words >> (32 - n) & 1 != 0, fall);
        }
        drive(ck, false, fall);
        drive(ck, true, fall + period / 2);
    }
    enable(&mut b, RECEIVE);
    for (word, chside) in [(0xA5C3, 0), (0x0F81, CHSIDE)] {
        b.until(RXNE, true);
        assert_eq!(b.read(reg::SR) & CHSIDE, chside);
        assert_eq!(b.read(reg::DR), word);
    }
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// The model refuses ASTRTEN, SPE and a byte access to SPI_DR in I2S mode, an
/// AHB prescaler above 1 as I2SE is set, and a change of it while I2SE is set,
/// as I2S1 counts SYSCLK as HCLK.
///
/// RM0490 rev 6 section 27.7.1: "The SPIx_CR1 register and all CRC registers
/// are not used in the I2S mode", and "The I2S uses the same SPI register for
/// data transfer (SPIx_DR) in 16-bit wide mode."
#[test]
fn unmodelled_i2s_settings_are_faults() {
    let mut b = chip();
    let astrten = refused("an I2S target's asynchronous start (SPI_I2SCFGR ASTRTEN)");
    assert_eq!(b.write(reg::I2SCFGR, I2SMOD | ASTRTEN), astrten);
    b.set(reg::I2SCFGR, I2SMOD);
    assert_eq!(b.write(reg::CR1, SPE), refused("setting SPE in I2S mode"));
    assert_eq!(
        b.mcu.read(SPI1 + reg::DR, Size::Byte),
        refused("a byte access to SPI_DR in I2S mode")
    );
    b.mcu.write(RCC_CFGR, Size::Word, 0b1000 << 8).unwrap(); // HPRE 2
    let hpre = refused("I2S on SYSCLK with an AHB prescaler above 1 (RCC_CFGR HPRE)");
    assert_eq!(b.write(reg::I2SCFGR, I2SMOD | I2SE | RECEIVE), hpre);
    b.mcu.write(RCC_CFGR, Size::Word, 0).unwrap();
    b.set(reg::I2SCFGR, I2SMOD | I2SE | RECEIVE);
    let rcc = Err(in_u1(ComponentFault::Peripheral {
        peripheral: "RCC".into(),
        fault: PeripheralFault::Unmodelled {
            what: "changing the AHB prescaler while a peripheral counts SYSCLK cycles",
        },
    }));
    assert_eq!(b.mcu.write(RCC_CFGR, Size::Word, 0b1000 << 8), rcc);
}
