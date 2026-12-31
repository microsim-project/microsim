//! USART tests against the CH32V003 Reference Manual V1.9 ("RM"), at the pins
//! of a whole chip whose core runs a loop.
//!
//! USART_BRR is 160, so that a bit lasts 160 cycles of HCLK at 8 MHz, 20 us.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_stm32::usart::f4::*;

use crate::ch32v003::Standalone;
use crate::testing::*;

const USART1: u32 = 0x4001_3800;
const IRQ: u32 = 32;
const BRR: u32 = 160;

/// GPIOx_CFGLR's four bits of a pin.
const FLOATING: u32 = 0b0100;
const MULTIPLEXED: u32 = 0b1011;
const MULTIPLEXED_OPEN_DRAIN: u32 = 0b1111;

/// The fields that remap USART1 in AFIO_PCFR1, for each value.
const REMAPS: [u32; 4] = [0, 1 << 2, 1 << 21, 1 << 21 | 1 << 2];

fn bits(count: u64) -> Time {
    Time::from_us(20 * count)
}

/// The number and the port of a pad such as `"PD5"`.
fn pin(pad: &str) -> (u32, u32) {
    let port = match &pad[..2] {
        "PC" => GPIOC,
        "PD" => GPIOD,
        _ => panic!("no USART signal is on {pad}"),
    };
    (port, pad[2..].parse().unwrap())
}

fn set_up(mcu: &mut Standalone, pad: &str, field: u32) {
    let (port, number) = pin(pad);
    pins_set_up(mcu, port, &[number], field);
}

/// A chip with USART1 on PD5 (TX) and PD6 (RX), and a driver on PD6 that holds
/// it high.
fn usart() -> (Standalone, DriverId) {
    let mut mcu = chip();
    set(&mut mcu, RCC_APB2PCENR, 1 << 14 | 0b11_0101);
    let sender = bench(&mut mcu, "PD6");
    mcu.drive(sender, Drive::High);
    set_up(&mut mcu, "PD5", MULTIPLEXED);
    set_up(&mut mcu, "PD6", FLOATING);
    reg_set(&mut mcu, reg::BRR, BRR);
    (mcu, sender)
}

/// The same with USART_CTLR1 at UE and `cr1`, once an idle frame has passed.
fn enabled(cr1: u32) -> (Standalone, DriverId) {
    let (mut mcu, sender) = usart();
    reg_set(&mut mcu, reg::CR1, UE | cr1);
    wait(&mut mcu, bits(12));
    (mcu, sender)
}

#[track_caller]
fn reg_set(mcu: &mut Standalone, offset: u32, value: u32) {
    set(mcu, USART1 + offset, value);
}

#[track_caller]
fn reg_read(mcu: &mut Standalone, offset: u32) -> u32 {
    read(mcu, USART1 + offset)
}

/// Put a frame of a start bit, the low `count` bits of `data` and a stop bit on
/// `sender`'s net, and wait until it is over. The line is high after it.
fn send(mcu: &mut Standalone, sender: DriverId, data: u32, count: u32, stop: bool) {
    let data = (0..count).map(|bit| data >> bit & 1 != 0);
    for high in [false].into_iter().chain(data).chain([stop]) {
        mcu.drive(sender, if high { Drive::High } else { Drive::Low });
        wait(mcu, bits(1));
    }
    mcu.drive(sender, Drive::High);
}

/// The level of `pad` in the middle of each of the next `count` bits, in the
/// order of the line, the first one lowest. The line is to change now.
#[track_caller]
fn sampled(mcu: &mut Standalone, pad: &str, count: u32) -> u32 {
    let mut value = 0;
    for bit in 0..count {
        wait(mcu, Time::from_us(10));
        value |= u32::from(level(mcu, pad) == Level::High) << bit;
        wait(mcu, Time::from_us(10));
    }
    value
}

fn requested(mcu: &Standalone) -> bool {
    mcu.chip.io.interrupts(mcu.cycles()).low() >> IRQ & 1 != 0
}

/// RM section 12.2: "the first bit shifted out is the least significant bit and
/// each data frame starts with a low start bit", and section 12.3: the baud
/// rate is HCLK / (16 * USARTDIV).
#[test]
fn a_frame_goes_out_least_significant_bit_first_at_the_rate_of_brr() {
    let (mut mcu, _) = enabled(TE);
    let start = mcu.now();
    reg_set(&mut mcu, reg::DR, 0x35);
    assert_eq!(sampled(&mut mcu, "PD5", 10), 1 << 9 | 0x35 << 1);
    // The start bit, 1, 0, 1, 0, 11, 00 and the stop bit.
    let pd5 = mcu.pad("PD5").unwrap();
    let history = mcu.nets().history(pd5);
    let edges: Vec<_> = history.iter().map(|&(at, _)| at).filter(|&at| at >= start).collect();
    let lengths: Vec<_> = edges.windows(2).map(|pair| pair[1] - pair[0]).collect();
    assert_eq!(lengths, [1, 1, 1, 1, 1, 2, 2].map(bits));
}

/// RM section 12.2: "After the TE is set an idle frame is sent, which is 10 or
/// 11 bits high".
#[test]
fn enabling_the_transmitter_sends_an_idle_frame_first() {
    for (m, length) in [(0, 10), (M, 11)] {
        let (mut mcu, _) = usart();
        reg_set(&mut mcu, reg::CR1, UE | TE | m);
        reg_set(&mut mcu, reg::DR, 0);
        wait(&mut mcu, bits(length) - Time::from_us(1));
        assert_eq!(level(&mcu, "PD5"), Level::High, "{length}");
        wait(&mut mcu, Time::from_us(2));
        assert_eq!(level(&mcu, "PD5"), Level::Low, "{length}");
    }
}

/// RM table 7-10 and section 7.3.2.1.
#[test]
fn afio_maps_the_signals_to_four_sets_of_pins() {
    let sets = [
        ("PD4", "PD5", "PD6", "PD3", "PC2"),
        ("PD7", "PD0", "PD1", "PC3", "PC2"),
        ("PD7", "PD6", "PD5", "PC6", "PC7"),
        ("PC5", "PC0", "PC1", "PC6", "PC7"),
    ];
    for ((ck, tx, rx, cts, rts), remap) in sets.into_iter().zip(REMAPS) {
        let mut mcu = chip();
        set(&mut mcu, RCC_APB2PCENR, 1 << 14 | 0b11_0101);
        // PD1 is the debug interface's without SWCFG at 100.
        set(&mut mcu, AFIO_PCFR1, remap | 0b100 << 24);
        // PD7 is NRST in the chip as shipped.
        let pads = [tx, rts, ck];
        let pads = pads.into_iter().filter(|&pad| pad != "PD7");
        pads.clone().for_each(|pad| set_up(&mut mcu, pad, MULTIPLEXED));
        let [sender, clear] = [rx, cts].map(|pad| {
            set_up(&mut mcu, pad, FLOATING);
            let bench = bench(&mut mcu, pad);
            mcu.drive(bench, Drive::High);
            bench
        });
        reg_set(&mut mcu, reg::BRR, BRR);
        reg_set(&mut mcu, reg::CR3, RTSE | CTSE);
        reg_set(&mut mcu, reg::CR1, UE | TE | RE);
        wait(&mut mcu, bits(12));
        assert_eq!(level(&mcu, rts), Level::Low, "{rts}");
        send(&mut mcu, sender, 0xA5, 8, true);
        assert_eq!(level(&mcu, rts), Level::High, "{rts}");
        assert_eq!(reg_read(&mut mcu, reg::DR), 0xA5, "{rx}");
        reg_set(&mut mcu, reg::DR, 0x5A);
        wait(&mut mcu, bits(1));
        assert_eq!(level(&mcu, tx), Level::High, "{cts} is high");
        mcu.drive(clear, Drive::Low);
        assert_eq!(sampled(&mut mcu, tx, 10), 1 << 9 | 0x5A << 1, "{tx}");
        if ck != "PD7" {
            reg_set(&mut mcu, reg::CR1, 0);
            reg_set(&mut mcu, reg::CR2, CLKEN | CPOL);
            reg_set(&mut mcu, reg::CR1, UE | TE);
            assert_eq!(level(&mcu, ck), Level::High, "{ck}");
        }
    }
}

/// RM section 7.3.2.1: the signals leave the pins that another mapping has.
#[test]
fn remapping_moves_the_signals_from_their_pins() {
    let (mut mcu, _) = enabled(TE);
    set_up(&mut mcu, "PC0", MULTIPLEXED);
    assert_eq!((level(&mcu, "PD5"), level(&mcu, "PC0")), (Level::High, Level::Unknown));
    set(&mut mcu, AFIO_PCFR1, REMAPS[3]);
    assert_eq!((level(&mcu, "PD5"), level(&mcu, "PC0")), (Level::Unknown, Level::High));
}

/// RM section 12.10.1: RXNE is set when the data is in the data register, and
/// "a read operation of the data register clears this bit. It is also possible
/// to clear the bit by writing a 0 directly".
#[test]
fn a_received_frame_sets_rxne_until_it_is_read_or_0_is_written() {
    let (mut mcu, sender) = enabled(RE);
    send(&mut mcu, sender, 0xC3, 8, true);
    assert_eq!(reg_read(&mut mcu, reg::SR) & (RXNE | ERRORS), RXNE);
    assert_eq!(reg_read(&mut mcu, reg::DR), 0xC3);
    assert_eq!(reg_read(&mut mcu, reg::SR) & RXNE, 0);
    send(&mut mcu, sender, 0x3C, 8, true);
    reg_set(&mut mcu, reg::SR, !RXNE & 0x3FF);
    assert_eq!(reg_read(&mut mcu, reg::SR) & RXNE, 0);
}

/// RM section 12.10.1: "In case of an overload error, the value of the data
/// register is not lost, but the value of the shift register is overwritten."
#[test]
fn a_frame_that_finds_rxne_set_sets_ore_and_leaves_the_data() {
    let (mut mcu, sender) = enabled(RE);
    send(&mut mcu, sender, 1, 8, true);
    send(&mut mcu, sender, 2, 8, true);
    assert_eq!(reg_read(&mut mcu, reg::SR) & ERRORS, ORE);
    assert_eq!(reg_read(&mut mcu, reg::DR), 1);
    assert_eq!(reg_read(&mut mcu, reg::SR) & (ORE | RXNE), 0);
}

/// RM section 12.10.1: FE is set by "a synchronization error, excessive noise
/// or disconnect character", and cleared by reading it and then the data
/// register.
#[test]
fn a_missing_stop_bit_sets_fe() {
    let (mut mcu, sender) = enabled(RE);
    send(&mut mcu, sender, 0x55, 8, false);
    assert_eq!(reg_read(&mut mcu, reg::SR) & ERRORS, FE);
    reg_read(&mut mcu, reg::DR);
    assert_eq!(reg_read(&mut mcu, reg::SR) & ERRORS, 0);
}

/// RM section 12.10.1: IDLE is set "when the bus is idle", and "will not be set
/// again until RXNE is set".
#[test]
fn an_idle_line_sets_idle_once_after_a_frame() {
    let (mut mcu, sender) = enabled(RE);
    send(&mut mcu, sender, 0x55, 8, true);
    wait(&mut mcu, bits(9));
    assert_eq!(reg_read(&mut mcu, reg::SR) & IDLE, 0);
    wait(&mut mcu, bits(2));
    assert_eq!(reg_read(&mut mcu, reg::SR) & IDLE, IDLE);
    reg_read(&mut mcu, reg::DR);
    wait(&mut mcu, bits(20));
    assert_eq!(reg_read(&mut mcu, reg::SR) & IDLE, 0);
}

/// RM section 12.10.1: TC is set "when a frame containing data is sent and TXE
/// is set", and cleared by "reading it and then writing to the data register.
/// It is also possible to write 0".
#[test]
fn tc_is_set_after_the_last_frame_and_cleared_both_ways() {
    let (mut mcu, _) = enabled(TE);
    reg_set(&mut mcu, reg::SR, 0);
    assert_eq!(reg_read(&mut mcu, reg::SR), TXE);
    reg_set(&mut mcu, reg::DR, 1);
    reg_set(&mut mcu, reg::DR, 2);
    assert_eq!(reg_read(&mut mcu, reg::SR), 0);
    wait(&mut mcu, bits(11));
    assert_eq!(reg_read(&mut mcu, reg::SR), TXE);
    wait(&mut mcu, bits(10));
    assert_eq!(reg_read(&mut mcu, reg::SR), TXE | TC);
    reg_set(&mut mcu, reg::DR, 3);
    assert_eq!(reg_read(&mut mcu, reg::SR), TXE);
}

/// RM sections 12.2 and 12.10.4: with M a frame has 9 data bits, of which "the
/// last bit of the data word is the check bit" with PCE. PS is 1 for odd
/// parity.
#[test]
fn the_last_data_bit_is_the_parity_bit_with_pce() {
    for (cr1, count, sent) in [
        (M, 9, 0x135),
        (PCE, 8, 0x35),
        (PCE | PS, 8, 0xB5),
        (M | PCE, 9, 0x35),
        (M | PCE | PS, 9, 0x135),
    ] {
        let (mut mcu, sender) = enabled(TE | RE | cr1);
        let data = if cr1 & PCE != 0 { 0x35 } else { 0x135 };
        reg_set(&mut mcu, reg::DR, data);
        let line = sampled(&mut mcu, "PD5", count + 2);
        assert_eq!(line, 1 << (count + 1) | sent << 1, "{cr1:#x}");
        if cr1 & PCE == 0 {
            continue;
        }
        send(&mut mcu, sender, sent, count, true);
        assert_eq!(reg_read(&mut mcu, reg::SR) & ERRORS, 0, "{cr1:#x}");
        assert_eq!(reg_read(&mut mcu, reg::DR), sent, "{cr1:#x}");
        send(&mut mcu, sender, sent ^ 1, count, true);
        assert_eq!(reg_read(&mut mcu, reg::SR) & ERRORS, PE, "{cr1:#x}");
    }
}

/// RM section 12.10.5: STOP 10 has 2 stop bits.
#[test]
fn a_frame_can_have_two_stop_bits() {
    let (mut mcu, _) = usart();
    reg_set(&mut mcu, reg::CR2, STOP);
    reg_set(&mut mcu, reg::CR1, UE | TE);
    wait(&mut mcu, bits(12));
    reg_set(&mut mcu, reg::DR, 0xFF);
    reg_set(&mut mcu, reg::DR, 0);
    assert_eq!(sampled(&mut mcu, "PD5", 12), 0b0111_1111_1110);
}

/// RM table 12-1: each flag requests the interrupt with its enable bit, and the
/// errors of a frame with EIE do so if DMAR is set (section 12.10.6).
#[test]
fn the_flags_request_the_interrupt_with_their_enable_bits() {
    let (mut mcu, sender) = enabled(TE | RE);
    assert!(!requested(&mcu));
    for enable in [TXEIE, TCIE] {
        reg_set(&mut mcu, reg::CR1, UE | TE | RE | enable);
        assert!(requested(&mcu), "{enable:#x}");
    }
    reg_set(&mut mcu, reg::CR1, UE | TE | RE);
    send(&mut mcu, sender, 0x55, 8, false);
    wait(&mut mcu, bits(12));
    assert!(!requested(&mcu));
    for enable in [RXNEIE, IDLEIE] {
        reg_set(&mut mcu, reg::CR1, UE | TE | RE | enable);
        assert!(requested(&mcu), "{enable:#x}");
    }
    reg_set(&mut mcu, reg::CR1, UE | TE | RE);
    reg_set(&mut mcu, reg::CR3, EIE);
    assert!(!requested(&mcu));
    reg_set(&mut mcu, reg::CR3, EIE | DMAR);
    assert!(requested(&mcu));
}

/// RM sections 12.2 and 12.10.4: a break is "10 or 11 bits low followed by the
/// stop bit", and SBK "is reset by hardware on the stop bit of the break
/// frame".
#[test]
fn sbk_sends_a_break_and_is_cleared_after_it() {
    let (mut mcu, _) = enabled(TE);
    reg_set(&mut mcu, reg::CR1, UE | TE | SBK);
    assert_eq!(sampled(&mut mcu, "PD5", 10), 0);
    assert_eq!(sampled(&mut mcu, "PD5", 2), 0b11);
    assert_eq!(reg_read(&mut mcu, reg::CR1), UE | TE);
}

/// RM section 12.10.4: RWU puts the receiver "in silent mode", which an idle
/// bus ends with WAKE at 0, once a byte was received.
#[test]
fn an_idle_line_ends_silent_mode() {
    let (mut mcu, sender) = enabled(RE);
    refused(&mut mcu, USART1 + reg::CR1, UE | RE | RWU, "mute mode");
    send(&mut mcu, sender, 1, 8, true);
    reg_read(&mut mcu, reg::DR);
    reg_set(&mut mcu, reg::CR1, UE | RE | RWU);
    send(&mut mcu, sender, 2, 8, true);
    assert_eq!(reg_read(&mut mcu, reg::SR) & RXNE, 0);
    wait(&mut mcu, bits(12));
    assert_eq!(reg_read(&mut mcu, reg::CR1), UE | RE);
    send(&mut mcu, sender, 3, 8, true);
    assert_eq!(reg_read(&mut mcu, reg::DR), 3);
}

/// RM sections 12.10.4 and 12.10.5: with WAKE at 1 an "address marker" ends
/// silent mode, a character whose low four bits are ADD.
#[test]
fn the_address_in_add_ends_silent_mode_with_wake_set() {
    let (mut mcu, sender) = usart();
    reg_set(&mut mcu, reg::CR2, 0x5);
    reg_set(&mut mcu, reg::CR1, UE | RE | WAKE | RWU);
    wait(&mut mcu, bits(1));
    for (data, muted) in [(0x05, true), (0x84, true), (0x85, false)] {
        send(&mut mcu, sender, data, 8, true);
        assert_eq!(reg_read(&mut mcu, reg::CR1) & RWU != 0, muted, "{data:#x}");
        assert_eq!(reg_read(&mut mcu, reg::SR) & RXNE != 0, !muted, "{data:#x}");
    }
}

/// RM section 12.5: in half-duplex mode the receiver uses the pin of TX, which
/// is an open-drain output, and with table 7-10 SW_RX moves with TX.
#[test]
fn half_duplex_mode_receives_on_the_pin_of_tx() {
    let (mut mcu, _) = usart();
    set_up(&mut mcu, "PD5", MULTIPLEXED_OPEN_DRAIN);
    let line = bench(&mut mcu, "PD5");
    mcu.drive(line, Drive::PullUp);
    reg_set(&mut mcu, reg::CR3, HDSEL);
    reg_set(&mut mcu, reg::CR1, UE | TE | RE);
    wait(&mut mcu, bits(12));
    reg_set(&mut mcu, reg::DR, 0x35);
    assert_eq!(sampled(&mut mcu, "PD5", 10), 1 << 9 | 0x35 << 1);
    assert_eq!(reg_read(&mut mcu, reg::DR), 0x35);
    send(&mut mcu, line, 0x5A, 8, true);
    assert_eq!(reg_read(&mut mcu, reg::DR), 0x5A);
}

/// RM section 12.10.1: with CTSE a change of nCTS sets the flag CTS.
#[test]
fn a_change_of_cts_sets_its_flag() {
    let (mut mcu, _) = usart();
    let clear = bench(&mut mcu, "PD3");
    mcu.drive(clear, Drive::Low);
    reg_set(&mut mcu, reg::CR3, CTSE | CTSIE);
    reg_set(&mut mcu, reg::CR1, UE);
    wait(&mut mcu, bits(1));
    assert_eq!(reg_read(&mut mcu, reg::SR) & CTS, 0);
    mcu.drive(clear, Drive::High);
    wait(&mut mcu, bits(1));
    assert!(requested(&mcu));
    assert_eq!(reg_read(&mut mcu, reg::SR) & CTS, CTS);
    reg_set(&mut mcu, reg::SR, 0);
    assert_eq!(reg_read(&mut mcu, reg::SR) & CTS, 0);
}

/// RM section 7.2.9: the input driver of a pin in analog mode is off, so
/// nothing on the pin reaches the receiver.
#[test]
fn a_frame_on_an_analog_pin_is_not_received() {
    let (mut mcu, sender) = usart();
    set_up(&mut mcu, "PD6", 0);
    reg_set(&mut mcu, reg::CR1, UE | RE);
    send(&mut mcu, sender, 0x55, 8, true);
    assert_eq!(reg_read(&mut mcu, reg::SR) & RXNE, 0);
}

/// Half-words reach the registers, which have 16 bits, as WCH's headers have
/// them. RM chapter 12 does not say what a byte does. ch32fun's example
/// uart_tx_dma has the DMA write bytes to the data register, but not what the
/// ninth bit gets.
#[test]
fn a_register_takes_a_half_word_and_the_data_register_a_byte() {
    let (mut mcu, sender) = enabled(TE | RE);
    mcu.write(USART1 + reg::DR, Size::Byte, 0x35).unwrap();
    assert_eq!(sampled(&mut mcu, "PD5", 10), 1 << 9 | 0x35 << 1);
    send(&mut mcu, sender, 0xA5, 8, true);
    assert_eq!(mcu.read(USART1 + reg::DR, Size::Byte), Ok(0xA5));
    reg_set(&mut mcu, reg::CR1, 0);
    mcu.write(USART1 + reg::BRR, Size::Half, 0x1234).unwrap();
    assert_eq!(mcu.read(USART1 + reg::BRR, Size::Half), Ok(0x1234));
    reg_set(&mut mcu, reg::CR1, UE | TE | M);
    let read = mcu.read(USART1 + reg::BRR, Size::Byte).unwrap_err().to_string();
    let write = mcu.write(USART1 + reg::BRR, Size::Byte, 1).unwrap_err().to_string();
    let data = mcu.write(USART1 + reg::DR, Size::Byte, 1).unwrap_err().to_string();
    for text in [read, write] {
        assert!(text.contains("a byte of a USART's register"), "{text}");
    }
    assert!(data.contains("a byte written to a USART's data register with M set"), "{data}");
}

/// RM sections 12.10.4 to 12.10.6: reserved bits, and the modes without a
/// model.
#[test]
fn what_is_not_modelled_is_refused_by_name() {
    let (mut mcu, _) = usart();
    for (offset, value, text) in [
        (reg::CR1, 1 << 14, "reserved bit of USART_CTLR1"),
        (reg::CR2, 1 << 4, "reserved bit of USART_CTLR2"),
        (reg::CR2, LINEN, "LIN"),
        (reg::CR2, STOP_HALF, "0.5"),
        (reg::CR3, SCEN, "smartcard"),
        (reg::CR3, IREN, "IrDA"),
        (reg::CR3, 1 << 11, "reserved bit of USART_CTLR3"),
    ] {
        refused(&mut mcu, USART1 + offset, value, text);
    }
}

/// RM section 3.4.7: USART1EN in RCC_APB2PCENR enables its clock.
#[test]
fn a_usart_without_its_clock_is_a_fault() {
    let mut mcu = chip();
    refused(&mut mcu, USART1 + reg::CR1, 0, "clock");
}
