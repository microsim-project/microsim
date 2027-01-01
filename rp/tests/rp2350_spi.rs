//! The RP2350's SPIs: their pins, interrupts and the output enable of TX.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8. What they have in common with the RP2040's has tests of its
//! own in `src/spi/tests.rs`.

use microsim_core::sim::net::{Drive, Level};
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_riscv::Size::Word;
use microsim_rp::rp2350::{Standalone, Stop};

use crate::rp2350::{CLR, asm, config, unmodelled, with, x};
use crate::rp2350_gpio::{host_add, pin_use};

const RESETS: u32 = 0x4002_0000;
/// IO_BANK0, PADS_BANK0, SPI0 and SPI1 in RESET (table 567).
const PERIPHERALS: u32 = 1 << 6 | 1 << 9 | 0b11 << 18;
const CLK_PERI_CTRL: u32 = 0x4001_0048;
/// ENABLE of CLK_PERI_CTRL, whose AUXSRC after reset is `clk_sys` (table 597).
const ENABLE: u32 = 1 << 11;
const PADS_BANK0: u32 = 0x4003_8000;

/// An SPI is function 1 of every pin (table 678).
const FUNC_SPI: u32 = 1;

const SPIS: [u32; 2] = [0x4008_0000, 0x4008_8000];
const SSPCR0: u32 = 0x00;
const SSPCR1: u32 = 0x04;
const SSPDR: u32 = 0x08;
const SSPSR: u32 = 0x0C;
const SSPCPSR: u32 = 0x10;

// SSPCR0, with DSS for words of 4 and of 16 bits, and an SCR of 1.
const BITS4: u32 = 1 << 8 | 3;
const BITS16: u32 = 1 << 8 | 0xF;
const SPO: u32 = 1 << 6;
const SPH: u32 = 1 << 7;
/// SSE of SSPCR1.
const SSE: u32 = 1 << 1;
/// RNE of SSPSR.
const RNE: u32 = 1 << 2;

/// The cycles of half a bit, with a CPSDVSR of 2 and an SCR of 1 (section
/// 12.3.4.6).
const HALF: u64 = 2;
/// The cycles from a write of SSPDR to the frame.
const TO_START: u64 = 2;

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Word, value).unwrap();
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

/// An RP2350B in a loop, with the pins and both SPIs out of reset, on a
/// `clk_peri` of the ring oscillator's 11 MHz as `clk_sys` is.
fn chip() -> Standalone {
    let mut mcu = Standalone::new(config().part("RP2350B")).unwrap();
    mcu.load(&elf_parse(asm!("1: addi a0, a0, 1\nj 1b"), EM_RISCV).unwrap()).unwrap();
    write(&mut mcu, RESETS + CLR, PERIPHERALS);
    write(&mut mcu, CLK_PERI_CTRL, ENABLE);
    run(&mut mcu, 2);
    mcu
}

/// Enable SPI `index` as a master with `cr0`.
fn enable(mcu: &mut Standalone, index: usize, cr0: u32) {
    write(mcu, SPIS[index] + SSPCPSR, 2);
    write(mcu, SPIS[index] + SSPCR0, cr0);
    write(mcu, SPIS[index] + SSPCR1, SSE);
}

fn run(mcu: &mut Standalone, cycles: u64) {
    let until = mcu.time_of_cycle(mcu.cycles() + cycles);
    mcu.advance_to(until).unwrap();
}

/// The SPI of GPIO `pin`, by table 678.
fn spi_of(pin: u32) -> usize {
    match pin {
        0..=7 | 16..=23 | 32..=39 => 0,
        _ => 1,
    }
}

/// The level of GPIO `pin` at the start of each of the `cycles` cycles from
/// `from` on.
fn wave(mcu: &Standalone, pin: u32, from: u64, cycles: u64) -> String {
    let net = mcu.pad(&format!("GPIO{pin}")).unwrap();
    let level = |cycle| mcu.nets().level_at(net, mcu.time_of_cycle(cycle));
    (from..from + cycles)
        .map(|cycle| match level(cycle) {
            Level::High => 'H',
            Level::Low => 'L',
            _ => '?',
        })
        .collect()
}

/// Table 678: in each four pins the second is an SPI's CSn, the third its SCK
/// and the fourth its TX.
#[test]
fn every_output_pin_has_the_signal_of_its_spi() {
    for (index, spi) in SPIS.into_iter().enumerate() {
        let mut mcu = chip();
        (0..48).for_each(|pin| pin_use(&mut mcu, pin, FUNC_SPI));
        // SCK is high between frames and until the middle of the first bit.
        enable(&mut mcu, index, SPO | BITS16);
        write(&mut mcu, spi + SSPDR, 0xFFFF);
        run(&mut mcu, TO_START + HALF);
        for pin in (0..48).filter(|pin| pin % 4 != 0) {
            // The other SPI has CSn high and SCK low, and releases TX to the
            // pull-down.
            let high = (spi_of(pin) == index) != (pin % 4 == 1);
            let level = mcu.nets().level(mcu.pad(&format!("GPIO{pin}")).unwrap());
            assert_eq!(level, if high { Level::High } else { Level::Low }, "GPIO{pin}");
        }
    }
}

/// Table 678: in each four pins the first is an SPI's RX.
#[test]
fn every_receive_pin_gives_its_spi_the_data() {
    for pin in (0..48).step_by(4) {
        let mut mcu = chip();
        let host = host_add(&mut mcu, &format!("GPIO{pin}"));
        mcu.driver_schedule(host, Drive::High, mcu.now());
        run(&mut mcu, 2);
        pin_use(&mut mcu, pin, FUNC_SPI);
        for (index, spi) in SPIS.into_iter().enumerate() {
            enable(&mut mcu, index, BITS4);
            write(&mut mcu, spi + SSPDR, 0);
            run(&mut mcu, 12 * HALF);
            assert_ne!(read(&mut mcu, spi + SSPSR) & RNE, 0);
            let received = if index == spi_of(pin) { 0xF } else { 0 };
            assert_eq!(read(&mut mcu, spi + SSPDR), received, "GPIO{pin}, SPI{index}");
        }
    }
}

/// GPIO1 to GPIO3, SPI0's CSn, SCK and TX, with TX pulled up, and SPI0 enabled
/// with `cr0`.
fn pulled_up(cr0: u32) -> Standalone {
    let mut mcu = chip();
    (1..4).for_each(|pin| pin_use(&mut mcu, pin, FUNC_SPI));
    // PUE in place of PDE (table 885).
    write(&mut mcu, PADS_BANK0 + 4 + 4 * 3, 0x5A);
    enable(&mut mcu, 0, cr0);
    mcu
}

/// Between frames TX is released, and has the level of its pull.
///
/// Section 12.3.1: "The output enable of the SSPTXD data output [...] is
/// controlled by the SPI peripheral nSSPOE signal." DDI0194H section 2.3.10,
/// of idle periods: "the nSSPOE pad enable signal is forced HIGH, making the
/// transmit pad high impedance", and of a frame: "The nSSPOE line is driven
/// LOW, enabling the master SSPTXD output pad" as CSn goes low.
///
/// Section 12.3.4.10 has nSSPOE "not connected to the pad in RP2350" instead.
/// Those are the words of the RP2040's datasheet, with the other chip's name,
/// so the model goes by section 12.3.1. No test on hardware has settled it.
#[test]
fn tx_is_released_between_frames() {
    for cr0 in [BITS4, SPH | BITS4] {
        let mut mcu = pulled_up(cr0);
        let idle = mcu.cycles();
        run(&mut mcu, 4);
        assert_eq!(wave(&mcu, 3, idle, 4), "HHHH");
        let at = mcu.cycles() + TO_START;
        write(&mut mcu, SPIS[0] + SSPDR, 0b1010);
        run(&mut mcu, TO_START + 24);
        assert_eq!(wave(&mcu, 1, at, 24), "LLLLLLLLLLLLLLLLLLLLHHHH");
        // Low for half a bit, the word, low again for half a bit, and released.
        assert_eq!(wave(&mcu, 3, at, 24), "LLHHHHLLLLHHHHLLLLLLHHHH");
    }
}

/// Figure 99: nSSPOE is 0 through a continuous transfer, while CSn pulses high
/// between the words.
#[test]
fn tx_stays_driven_between_the_words_of_a_transfer() {
    let mut mcu = pulled_up(BITS4);
    let at = mcu.cycles() + TO_START;
    write(&mut mcu, SPIS[0] + SSPDR, 0);
    write(&mut mcu, SPIS[0] + SSPDR, 0);
    run(&mut mcu, TO_START + 46);
    let [csn, tx] = [1, 3].map(|pin| wave(&mcu, pin, at, 46));
    assert_eq!(csn, format!("{0}HH{0}HHHH", "L".repeat(20)));
    assert_eq!(tx, format!("{}HHHH", "L".repeat(42)));
}

/// An SPI that is disabled before the next word starts is idle.
#[test]
fn tx_is_released_when_the_transfer_is_cut_short() {
    let mut mcu = pulled_up(BITS4);
    let at = mcu.cycles();
    write(&mut mcu, SPIS[0] + SSPDR, 0);
    write(&mut mcu, SPIS[0] + SSPDR, 0);
    let end = mcu.time_of_cycle(at + TO_START + 20);
    mcu.advance_to(end).unwrap();
    write(&mut mcu, SPIS[0] + SSPCR1, 0);
    run(&mut mcu, 10);
    let net = mcu.pad("GPIO3").unwrap();
    assert_eq!(mcu.nets().level(net), Level::High);
}

/// Section 12.3.1: the peripheral "tristates its output when deselected in
/// slave mode". Slave mode has no model.
#[test]
fn slave_mode_is_not_modelled() {
    let mut mcu = chip();
    let selected = unmodelled(mcu.write(SPIS[0] + SSPCR1, Word, 1 << 2));
    assert_eq!(selected, ("SPI0".into(), "slave mode (MS)"));
}

/// Table 95: SPI0_IRQ is interrupt 31 and SPI1_IRQ interrupt 32. DDI0194H
/// section 3.4.2: the transmit interrupt is asserted with "four or fewer valid
/// entries in the transmit FIFO".
#[test]
fn each_spi_has_its_interrupt() {
    let mut mcu = with(asm!(
        "
        .equ MEIPA, 0xBE1
        li t0, 0x40023000           # RESET, at the alias that clears
        li t1, 3 << 18
        sw t1, 0(t0)
        li t1, 1 << 3               # TXIM of SSPIMSC
        li t0, 0x40080000
        sw t1, 0x14(t0)
        nop
        nop
        li t3, 1                    # The window of interrupts 16 to 31.
        csrrs a0, MEIPA, t3
        li t3, 2                    # That of 32 to 47.
        csrrs a1, MEIPA, t3
        li t0, 0x40088000
        sw t1, 0x14(t0)
        nop
        nop
        csrrs a2, MEIPA, t3
        j .
        "
    ));
    assert_eq!(mcu.run(20_000), Ok(Stop::Halted));
    let pending = |register: usize| x(&mcu, register) >> 16;
    assert_eq!([pending(10), pending(11), pending(12)], [1 << 15, 0, 1]);
}
