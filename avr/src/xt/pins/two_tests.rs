//! Which pins the peripherals of an ATtiny1627 have. The test bench writes the
//! registers, as the program would. Section numbers are DS40002234B's.

use microsim_core::sim::net::Drive::{High, Low};
use microsim_core::sim::net::Level;

use crate::xt::testing::{Bench, SLEEPER, assert_fault};

const USARTROUTEA: u32 = 0x5E2;
const SPIROUTEA: u32 = 0x5E3;
const TCAROUTEA: u32 = 0x5E4;
const TCBROUTEA: u32 = 0x5E5;
const PORT_DIRS: [u32; 3] = [0x400, 0x420, 0x440];
const USART0: u32 = 0x800;
const USART1: u32 = 0x820;
const SPI0: u32 = 0x8C0;
const TCA0: u32 = 0xA00;
const TCB0: u32 = 0xA80;
const TCB1: u32 = 0xA90;

/// Of SPI0.CTRLB and CTRLA.
const SSD: u8 = 1 << 2;
const MASTER: u8 = 1 << 5 | 1 << 0;

/// Every pin but PA0, which is the UPDI pin.
fn pins() -> impl Iterator<Item = String> {
    [('A', 1..8), ('B', 0..8), ('C', 0..6)]
        .into_iter()
        .flat_map(|(port, pins)| pins.map(move |pin| format!("P{port}{pin}")))
}

/// An idle chip whose pins are outputs and low, but for `inputs`, which the
/// bench drives high.
fn bench(inputs: &[&str]) -> Bench {
    let mut mcu = Bench::two(SLEEPER);
    outputs_set(&mut mcu, inputs);
    for input in inputs {
        mcu.pin(input, High);
    }
    mcu.run_for(20);
    mcu
}

/// Make every pin but `inputs` an output.
fn outputs_set(mcu: &mut Bench, inputs: &[&str]) {
    for (port, addr) in PORT_DIRS.into_iter().enumerate() {
        let is_input = |pin: u8| {
            inputs.iter().any(|&name| name == format!("P{}{pin}", (b'A' + port as u8) as char))
        };
        let dir = (0..8).filter(|&pin| !is_input(pin)).fold(0, |dir, pin| dir | 1 << pin);
        mcu.put(addr, if port == 2 { dir & 0x3F } else { dir }).unwrap();
    }
}

/// The pins that are high.
fn high(mcu: &Bench) -> Vec<String> {
    pins().filter(|pin| mcu.level(pin) == Level::High).collect()
}

/// Section 16.3.5: each output of TCA0 has a bit of its own.
#[test]
fn portmux_moves_each_output_of_tca0() {
    const PINS: [[&str; 2]; 6] = [
        ["PB0", "PB3"],
        ["PB1", "PB4"],
        ["PB2", "PB5"],
        ["PA3", "PC3"],
        ["PA4", "PC4"],
        ["PA5", "PC5"],
    ];
    for (output, pins) in PINS.into_iter().enumerate() {
        let mut mcu = bench(&[]);
        // Split mode, with the value of the output alone high. Bit 3 of each
        // half is unused.
        let bit = 1 << (output + output / 3);
        mcu.set(&[(TCA0 + 3, 1), (TCA0 + 1, bit), (TCA0 + 2, bit)]);
        mcu.run_for(5);
        assert_eq!(high(&mcu), [pins[0]]);
        mcu.put(TCAROUTEA, !(1 << output)).unwrap();
        mcu.run_for(5);
        assert_eq!(high(&mcu), [pins[0]]);
        mcu.put(TCAROUTEA, 1 << output).unwrap();
        mcu.run_for(5);
        assert_eq!(high(&mcu), [pins[1]]);
    }
}

/// Section 16.3.6.
#[test]
fn portmux_moves_the_outputs_of_the_tcbs() {
    for (tcb, bit, pins) in [(TCB0, 1, ["PA5", "PC0"]), (TCB1, 2, ["PA3", "PC4"])] {
        let mut mcu = bench(&[]);
        // CCMPEN and CCMPINIT.
        mcu.put(tcb + 1, 0x30).unwrap();
        for (route, pin) in [(0, pins[0]), (bit, pins[1]), (3 - bit, pins[0])] {
            mcu.put(TCBROUTEA, route).unwrap();
            mcu.run_for(5);
            assert_eq!(high(&mcu), [pin], "{route}");
        }
    }
}

/// Section 16.3.3: the two USARTs have two places each, of TXD, RXD, XCK and
/// XDIR.
#[test]
fn portmux_moves_the_usarts() {
    for (usart, route, [txd, rxd, xck, xdir]) in [
        (USART0, 0b0000, ["PB2", "PB3", "PB1", "PB0"]),
        (USART0, 0b0001, ["PA1", "PA2", "PA3", "PA4"]),
        (USART1, 0b0000, ["PA1", "PA2", "PA3", "PA4"]),
        (USART1, 0b0100, ["PC2", "PC1", "PC0", "PC3"]),
    ] {
        let mut mcu = bench(&[rxd]);
        mcu.put(USARTROUTEA, route).unwrap();
        // 32 cycles a bit: synchronous, and asynchronous with RS485.
        for (baud, ctrlc, ctrla, other) in [(1024, 0x43, 0, xck), (128, 3, 1, xdir)] {
            // Which makes TXD an input.
            mcu.put(usart + 6, 0).unwrap();
            mcu.run_for(5);
            outputs_set(&mut mcu, &[rxd]);
            mcu.put_word(usart + 8, baud);
            mcu.set(&[(usart + 7, ctrlc), (usart + 5, ctrla), (usart + 6, 0xC0)]);
            mcu.run_for(5);
            let start = mcu.cycles();
            mcu.put(usart + 2, 0x55).unwrap();
            mcu.run_for(600);
            let has_edges = |pin: &String| !mcu.edges_after(pin, start).is_empty();
            let mut expected = [txd, other];
            expected.sort_unstable();
            assert_eq!(pins().filter(has_edges).collect::<Vec<_>>(), expected);
        }
        // The receiver had a line that stayed high. Now it gets a start bit.
        assert_eq!(mcu.get(usart + 4) & 1 << 7, 0);
        mcu.pin(rxd, Low);
        mcu.run_for(32 * 9);
        mcu.pin(rxd, High);
        mcu.run_for(600);
        assert_eq!(mcu.get(usart + 4) & 1 << 7, 1 << 7, "{rxd}");
    }
}

/// Section 16.3.4.
#[test]
fn portmux_moves_the_spi() {
    for (route, [mosi, miso, sck, ss]) in
        [(0, ["PA1", "PA2", "PA3", "PA4"]), (1, ["PC2", "PC1", "PC0", "PC3"])]
    {
        let mut mcu = bench(&[miso, ss]);
        mcu.set(&[(SPIROUTEA, route), (SPI0 + 1, 0), (SPI0, MASTER)]);
        mcu.run_for(5);
        let start = mcu.cycles();
        mcu.put(SPI0 + 4, 0x55).unwrap();
        mcu.run_for(100);
        let has_edges = |pin: &String| !mcu.edges_after(pin, start).is_empty();
        let mut expected = [mosi, sck];
        expected.sort_unstable();
        assert_eq!(pins().filter(has_edges).collect::<Vec<_>>(), expected);
        assert_eq!(mcu.get(SPI0 + 4), 0xFF, "{miso}");
        // Section 25.3.2.1: SS makes the host a client.
        mcu.pin(ss, Low);
        mcu.run_for(5);
        assert_eq!(mcu.get(SPI0) & 1 << 5, 0, "{ss}");
    }
}

/// Sections 16.3.3 and 16.3.4: with 3 the USARTs and the SPI have no pins.
#[test]
fn the_usarts_and_the_spi_may_have_no_pins() {
    let mut mcu = bench(&[]);
    mcu.set(&[(USARTROUTEA, 0xF), (SPIROUTEA, 3)]);
    for usart in [USART0, USART1] {
        mcu.put_word(usart + 8, 64);
        mcu.set(&[(usart + 6, 0x40), (usart + 2, 0x55)]);
    }
    mcu.set(&[(SPI0 + 1, SSD), (SPI0, MASTER)]);
    mcu.run_for(600);
    assert_eq!(high(&mcu), Vec::<String>::new());
    // What receives has nothing to read.
    mcu.put(USART0 + 6, 0x80).unwrap();
    assert_fault(&mcu.fault(), "USART0", "or on none (PORTMUX)");
}

/// Sections 16.3.3 and 16.3.4: 2 is reserved.
#[test]
fn a_reserved_pin_position_faults() {
    for (register, value) in [(USARTROUTEA, 2), (USARTROUTEA, 2 << 2), (SPIROUTEA, 2)] {
        let fault = bench(&[]).put(register, value).unwrap_err();
        assert_fault(&fault, "PORTMUX", "a reserved pin position");
    }
}
