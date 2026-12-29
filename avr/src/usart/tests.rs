//! USART tests.
//!
//! Baud settings: UBRR0 = 1 gives 2 cycles per receiver sample and 32 cycles
//! per bit, which is 500 kBd at 16 MHz. Expected cycle numbers are worked
//! out by hand from the timing model in `usart.rs`.

use microsim_asm::avr_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Fault, FindingKind, PeripheralFault};

use super::{DOR, FE, FRAME_8N1, OTHER_FRAMES, RXC, RXEN, TXC, TXEN, UCSR0B, UCSR0C, UDRE};
use crate::ComponentFault;
use crate::atmega328p::{Standalone, Stop};
use crate::testing::{build, elf_load, in_atmega328p, in_peripheral, label, part_on};

mod flow_control;

const BIT_CYCLES: u64 = 32;
const CYCLE_PS: u64 = 62_500;
const BIT: Time = Time::from_ps(BIT_CYCLES * CYCLE_PS);

fn cycle(n: u64) -> Time {
    Time::from_ps(n * CYCLE_PS)
}

// The programs set a register with `ldi r16, value; sts register, r16`:
// three cycles, taking effect at the end. They wait for a flag with
// `lds r17, UCSR0A; sbrs r17, bit; rjmp`, which reads the register every
// five cycles, in the second cycle of the loop.

/// Decode the frames on a net the way a logic analyser would: find each
/// falling edge and sample the middle of the bits that follow. Returns the
/// time of each start bit and its byte.
fn decode(mcu: &Standalone, net: NetId, bit: Time) -> Vec<(Time, u8)> {
    let half = Time::from_ps(bit.as_ps() / 2);
    let level_at = |time| mcu.nets().level_at(net, time);
    let mut frames = Vec::new();
    let mut busy_until = Time::ZERO;
    let mut previous = Level::Floating;
    for &(time, level) in mcu.nets().history(net) {
        if time >= busy_until && previous == Level::High && level == Level::Low {
            let mut byte = 0;
            let mut sample = time + bit + half;
            for bit_number in 0..8 {
                assert_ne!(level_at(sample), Level::Floating);
                if level_at(sample) == Level::High {
                    byte |= 1 << bit_number;
                }
                sample += bit;
            }
            assert_eq!(level_at(sample), Level::High, "stop bit of the frame at {time}");
            frames.push((time, byte));
            busy_until = sample;
        }
        previous = level;
    }
    frames
}

/// A sender outside the chip: hold RXD high from now on.
fn sender_attach(mcu: &mut Standalone) -> DriverId {
    let rxd = mcu.pad("PD0").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let sender = mcu.nets_mut().driver_add(rxd, bench, Electrical::PLACEHOLDER);
    mcu.drive(sender, Drive::High);
    sender
}

/// Schedule one frame on the sender's line. With `stop_bit` false the line
/// stays low through the stop bit and is released one bit later.
fn send(mcu: &mut Standalone, sender: DriverId, start: Time, bit: Time, byte: u8, stop_bit: bool) {
    let mut time = start;
    mcu.driver_schedule(sender, Drive::Low, time);
    for bit_number in 0..8 {
        time += bit;
        let drive = if byte >> bit_number & 1 != 0 { Drive::High } else { Drive::Low };
        mcu.driver_schedule(sender, drive, time);
    }
    time += bit;
    if stop_bit {
        mcu.driver_schedule(sender, Drive::High, time);
    } else {
        mcu.driver_schedule(sender, Drive::Low, time);
        mcu.driver_schedule(sender, Drive::High, time + bit);
    }
}

// ---- transmitter ----

/// A frame goes out on the ticks of the bit clock, least significant bit
/// first, and TXC0 is set once it has.
///
/// DS40002061B section 20.3.1: the baud rate generator is reloaded "when the
/// UBRRnL Register is written", and the transmitter divides its clock by 16.
/// Section 20.4: "A frame starts with the start bit followed by the least
/// significant data bit". Section 20.6.3: TXCn is set "when the entire frame
/// in the Transmit Shift Register has been shifted out".
#[test]
fn a_frame_goes_out_on_the_bit_clock() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, 1
            sts UBRR0L, r16         ; 0..3: the baud generator restarts at edge 3
            ldi r16, 1 << TXEN0
            sts UCSR0B, r16         ; 3..6: transmitter on, TXD driven high from edge 6
            ldi r16, 0x55
            sts UDR0, r16           ; 6..9: byte written at edge 9
        1:  lds r17, UCSR0A         ; reads at 10, 15, 20, ...
            sbrs r17, TXC0
            rjmp 1b
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));

    // The bit clock ticks at 3 + 32k. The first tick after the write is
    // 35: start bit, then 0x55 least significant bit first, then stop.
    let txd = mcu.pad("PD1").unwrap();
    use Level::{High, Low};
    let expected = [
        (0, Level::Floating),
        (6, High),
        (35, Low), // start
        (67, High),
        (99, Low),
        (131, High),
        (163, Low),
        (195, High),
        (227, Low),
        (259, High),
        (291, Low),  // bit 7
        (323, High), // stop
    ]
    .map(|(n, level)| (cycle(n), level));
    assert_eq!(mcu.nets().history(txd), expected);
    assert_eq!(decode(&mcu, txd, BIT), [(cycle(35), 0x55)]);

    // The frame ends at 355, exactly when the poll loop reads the flag.
    // sbrs then skips (2 cycles) and the halt takes 2.
    assert_eq!(mcu.cpu.r[17], TXC | UDRE);
    assert_eq!(mcu.cycles(), 356 + 2 + 2);
}

/// U2X0 halves the bit time.
///
/// DS40002061B section 20.3.2: U2Xn reduces "the divisor of the baud rate
/// divider from 16 to 8".
#[test]
fn double_speed_halves_the_bit_time() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, 1 << U2X0
            sts UCSR0A, r16
            ldi r16, 7
            sts UBRR0L, r16         ; 8 cycles per sample, 8 samples per bit
            ldi r16, 1 << TXEN0
            sts UCSR0B, r16
            ldi r16, 0xC3
            sts UDR0, r16
        1:  lds r17, UCSR0A
            sbrs r17, TXC0
            rjmp 1b
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    let txd = mcu.pad("PD1").unwrap();
    // Written at edge 12; the bit clock ticks at 6 + 64k.
    assert_eq!(decode(&mcu, txd, cycle(64)), [(cycle(70), 0xC3)]);
}

/// The transmitter drives TXD while it is enabled, and gives the pin back to
/// the port when it is disabled.
///
/// DS40002061B section 20.11.3: "The Transmitter will override normal port
/// operation for the TxDn pin when enabled." Section 20.6.5: "When disabled,
/// the Transmitter will no longer override the TxDn pin."
#[test]
fn the_transmitter_takes_its_pin_from_the_port() {
    let mut mcu = elf_load(avr_asm!(
        "
            sbi DDRD, PD1           ; PD1 is an output, low
            ldi r16, 1 << TXEN0
            sts UCSR0B, r16         ; transmitter on
            nop
            nop
            ldi r16, 0
            sts UCSR0B, r16         ; and off again
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    let txd = mcu.pad("PD1").unwrap();
    // No short circuit while both want the pin: the port lets go.
    assert_eq!(
        mcu.nets().history(txd),
        [
            (Time::ZERO, Level::Floating),
            (cycle(2), Level::Low),
            (cycle(5), Level::High),
            (cycle(10), Level::Low)
        ]
    );
}

/// DS40002061B section 14.3.3: "When the USART Receiver is enabled this
/// pin is configured as an input regardless of the value of DDD0", and
/// the pull-up still follows PORTD0. Section 20.11.3: disabling the
/// receiver gives the pin back to the port.
#[test]
fn the_receiver_makes_its_pin_an_input() {
    let mut mcu = elf_load(avr_asm!(
        "
            sbi DDRD, PD0           ; PD0 is an output, low
            ldi r16, 1 << RXEN0
            sts UCSR0B, r16         ; receiver on
            nop
            nop
            ldi r16, 0
            sts UCSR0B, r16         ; and off again
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    let rxd = mcu.pad("PD0").unwrap();
    assert_eq!(
        mcu.nets().history(rxd),
        [
            (Time::ZERO, Level::Floating),
            (cycle(2), Level::Low),
            (cycle(5), Level::Floating),
            (cycle(10), Level::Low)
        ]
    );
}

/// Bytes written from the data register empty interrupt go out with no gap
/// between their frames.
///
/// DS40002061B section 20.6.1: the shift register is loaded "immediately
/// after the last stop bit of the previous frame". Section 20.6.3: the
/// interrupt "will be executed as long as UDREn is set".
#[test]
fn interrupt_driven_bytes_go_out_back_to_back() {
    let mut mcu = elf_load(avr_asm!(
        "
            jmp main
            .org 4 * USART_UDRE_vect_num, 0xff
            jmp udre
            .org _VECTORS_SIZE, 0xff
        udre:                       ; send the next letter; after 'C', stop asking
            inc r20
            sts UDR0, r20
            cpi r20, 'C'
            brne 1f
            ldi r21, 1 << TXEN0
            sts UCSR0B, r21
        1:  reti
        main:
            ldi r20, 'A' - 1
            ldi r16, 1
            sts UBRR0L, r16         ; restarts the baud generator at edge 7
            ldi r16, (1 << TXEN0) | (1 << UDRIE0)
            sts UCSR0B, r16         ; transmitter on, data-register-empty interrupt on
            sei
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));

    let frames = decode(&mcu, mcu.pad("PD1").unwrap(), BIT);
    let bytes: Vec<u8> = frames.iter().map(|&(_, byte)| byte).collect();
    assert_eq!(bytes, b"ABC");
    let first = frames[0].0.as_ps() / CYCLE_PS;
    assert_eq!((first - 7) % BIT_CYCLES, 0, "starts on a tick of the bit clock");
    // Each frame is ten bits; the next starts with no gap.
    assert_eq!(frames[1].0, frames[0].0 + cycle(10 * BIT_CYCLES));
    assert_eq!(frames[2].0, frames[1].0 + cycle(10 * BIT_CYCLES));
}

// ---- receiver ----

/// A chip with firmware that waits for one byte and stores the status
/// before the read (r17), the byte (r20) and the status after it (r21).
fn receive_one() -> Standalone {
    elf_load(avr_asm!(
        "
            ldi r16, 1
            sts UBRR0L, r16         ; 0..3: samples at 3 + 2k
            ldi r16, 1 << RXEN0
            sts UCSR0B, r16         ; 3..6: receiver on
        1:  lds r17, UCSR0A         ; reads at 7, 12, 17, ...
            sbrs r17, RXC0
            rjmp 1b
            lds r20, UDR0
            lds r21, UCSR0A
        done:
            rjmp done
        "
    ))
}

/// The falling edge of the test frames: half-way through cycle 100, so that
/// it does not line up with a sample.
const START: Time = Time::from_ps(100 * CYCLE_PS + CYCLE_PS / 2);

/// A frame is received, and delivered at the last sample of its stop bit.
///
/// DS40002061B section 20.8.1: sample 1 is the first low sample of the start
/// bit. Section 20.8.2 and figure 20-7: each bit is decided by samples 8, 9
/// and 10. Section 20.7.1: the frame moves to the receive buffer "When the
/// first stop bit is received".
#[test]
fn a_frame_is_received_and_delivered_at_the_last_stop_bit_sample() {
    let mut mcu = receive_one();
    let sender = sender_attach(&mut mcu);
    send(&mut mcu, sender, START, BIT, 0xA7, true);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));

    // Sample 1 is at cycle 101. The stop bit starts 9 bits later and is
    // decided at its sample 10: 101 + 9 * 32 + 9 * 2 = 407, which is
    // when the poll loop reads the flag. Then: skip (2), two reads (2
    // each), halt (2).
    assert_eq!(mcu.cpu.r[20], 0xA7);
    assert_eq!(mcu.cpu.r[17], RXC | UDRE);
    assert_eq!(mcu.cpu.r[21], UDRE, "reading the byte clears the flag");
    assert_eq!(mcu.cycles(), 408 + 2 + 2 + 2 + 2);
}

/// A sender that lets go of the line in the middle of a frame is a finding.
///
/// The line floats, and the receiver samples noise on hardware.
#[test]
fn a_line_released_mid_frame_is_a_finding() {
    let mut mcu = receive_one();
    let sender = sender_attach(&mut mcu);
    mcu.driver_schedule(sender, Drive::Low, START);
    mcu.driver_schedule(sender, Drive::HighZ, START + BIT * 2);
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, by, .. }, .. }) =
        mcu.run(100_000)
    else {
        panic!("no finding")
    };
    assert_eq!(
        (kind, net.as_deref(), by),
        (FindingKind::FloatingInput, Some("PD0"), "a USART receiver")
    );
}

/// RXD reads by its voltage against the thresholds of the port pins: a
/// sender on 3.3 V reaches VIH on a chip on 5 V, and one on 2.5 V does not,
/// which is a finding.
///
/// DS40002061B table 30-1: from a VCC of 2.4 V, VIH is 0.6 VCC, 3 V at 5 V.
#[test]
fn rxd_reads_high_from_0v6_of_vcc() {
    let mut mcu = receive_one();
    let (sender, _) = part_on(&mut mcu, 5.0, 3.3, "PD0");
    mcu.drive(sender, Drive::High);
    send(&mut mcu, sender, START, BIT, 0xA7, true);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0xA7);

    let mut mcu = receive_one();
    let (sender, _) = part_on(&mut mcu, 5.0, 2.5, "PD0");
    mcu.drive(sender, Drive::High);
    send(&mut mcu, sender, START, BIT, 0xA7, true);
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, by, .. }, .. }) =
        mcu.run(100_000)
    else {
        panic!("no finding")
    };
    assert_eq!(
        (kind, net.as_deref(), by),
        (FindingKind::UnknownInput, Some("PD0"), "a USART receiver")
    );
}

/// A low glitch that is gone by the start bit's voting samples is not a
/// start bit.
///
/// DS40002061B section 20.8.1: "If two or more of these three samples have
/// logical high levels (the majority wins), the start bit is rejected as a
/// noise spike".
#[test]
fn a_short_glitch_is_not_a_start_bit() {
    let mut mcu = receive_one();
    let sender = sender_attach(&mut mcu);
    // Low for four cycles: seen by sample 1, gone by the voting samples.
    let glitch = Time::from_ps(50 * CYCLE_PS + CYCLE_PS / 2);
    mcu.driver_schedule(sender, Drive::Low, glitch);
    mcu.driver_schedule(sender, Drive::High, glitch + cycle(4));
    send(&mut mcu, sender, START, BIT, 0x3C, true);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    // Exactly as if the glitch had not been there.
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[17]), (0x3C, RXC | UDRE));
    assert_eq!(mcu.cycles(), 416);
}

/// A sender 15% slow does not get its frame through, and one 2% slow does.
///
/// DS40002061B section 20.8.3, table 20-2: for 8 data bits the receiver
/// takes from 95.36% to 104.58% of its baud rate.
#[test]
fn a_sender_at_the_wrong_baud_rate_does_not_get_through_cleanly() {
    // 15% slow: by the last bits the receiver samples the wrong bit.
    let slow = Time::from_ps(BIT.as_ps() * 115 / 100);
    let mut mcu = receive_one();
    let sender = sender_attach(&mut mcu);
    send(&mut mcu, sender, START, slow, 0xA7, true);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    let clean = mcu.cpu.r[20] == 0xA7 && mcu.cpu.r[17] & FE == 0;
    assert!(!clean, "received {:#04x} with status {:#04x}", mcu.cpu.r[20], mcu.cpu.r[17]);

    // 2% off is within what 16x sampling tolerates.
    let close = Time::from_ps(BIT.as_ps() * 102 / 100);
    let mut mcu = receive_one();
    let sender = sender_attach(&mut mcu);
    send(&mut mcu, sender, START, close, 0xA7, true);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[17]), (0xA7, RXC | UDRE));
}

/// A frame whose stop bit is low has FE0 set, which goes with the byte.
///
/// DS40002061B section 20.7.4: FEn "will be one when the stop bit was
/// incorrect (zero)", and the error flags "are located in the receive buffer
/// together with the frame for which they indicate the error status".
#[test]
fn a_missing_stop_bit_sets_the_frame_error_flag() {
    let mut mcu = receive_one();
    let sender = sender_attach(&mut mcu);
    send(&mut mcu, sender, START, BIT, 0x5A, false);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0x5A);
    assert_eq!(mcu.cpu.r[17], RXC | UDRE | FE);
    assert_eq!(mcu.cpu.r[21], UDRE, "the flag belongs to the byte and goes with it");
}

/// A third frame while two are unread waits in the shift register, and a read
/// makes room for it.
///
/// DS40002061B section 20.7.4: "A Data OverRun occurs when the receive buffer
/// is full (two characters), it is a new character waiting in the Receive
/// Shift Register, and a new start bit is detected."
#[test]
fn a_third_unread_byte_waits_in_the_shift_register() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, 1
            sts UBRR0L, r16
            ldi r16, 1 << RXEN0
            sts UCSR0B, r16
            ; Do something else for about 1500 cycles while three frames arrive.
            .rept 2
            ldi r18, 0
        1:  dec r18
            brne 1b
            .endr
            lds r17, UCSR0A
            lds r20, UDR0
            lds r22, UCSR0A
            lds r21, UDR0
            lds r23, UCSR0A
        done:
            rjmp done
        "
    ));
    let sender = sender_attach(&mut mcu);
    for (i, byte) in [0x11, 0x22, 0x33].into_iter().enumerate() {
        send(&mut mcu, sender, START + cycle(10 * BIT_CYCLES * i as u64), BIT, byte, true);
    }
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0x11, 0x22));
    for flags in [17, 22, 23] {
        assert_eq!(mcu.cpu.r[flags], RXC | UDRE);
    }
    assert_eq!(mcu.read(0xC6, Size::Byte), Ok(0x33));
    assert_eq!(mcu.read(0xC0, Size::Byte), Ok(UDRE.into()));
}

/// The start bit of a fourth frame loses the third, and sets DOR0, which is
/// "valid until the receive buffer (UDRn) is read": DS40002061B sections
/// 20.7.4 and 20.11.2. The fourth frame waits in its place.
#[test]
fn a_fourth_unread_byte_loses_the_third_and_sets_the_overrun_flag() {
    let mut mcu = receive_unread();
    let sender = sender_attach(&mut mcu);
    let frame = |i: u64| START + cycle(10 * BIT_CYCLES * i);
    for (i, byte) in [0x11, 0x22, 0x33, 0x44].into_iter().enumerate() {
        send(&mut mcu, sender, frame(i as u64), BIT, byte, true);
    }
    let read = |mcu: &mut Standalone, addr| mcu.read(addr, Size::Byte).unwrap() as u8;
    // The start bit is decided on sample 10 of 16.
    let decided = frame(3) + cycle(BIT_CYCLES * 10 / 16);
    mcu.advance_to(decided - cycle(4)).unwrap();
    assert_eq!(read(&mut mcu, 0xC0), RXC | UDRE);
    mcu.advance_to(decided + cycle(4)).unwrap();
    assert_eq!(read(&mut mcu, 0xC0), RXC | UDRE | DOR);
    mcu.advance_to(frame(5)).unwrap();
    assert_eq!(read(&mut mcu, 0xC0), RXC | UDRE | DOR);
    assert_eq!(read(&mut mcu, 0xC6), 0x11);
    assert_eq!(read(&mut mcu, 0xC0), RXC | UDRE);
    assert_eq!([(); 2].map(|()| read(&mut mcu, 0xC6)), [0x22, 0x44]);
    assert_eq!(read(&mut mcu, 0xC0), UDRE);
}

/// Disabling the receiver flushes the byte in the shift register with the
/// others: DS40002061B section 20.7.6.
#[test]
fn disabling_the_receiver_loses_the_byte_in_the_shift_register() {
    let mut mcu = receive_unread();
    let sender = sender_attach(&mut mcu);
    for i in 0..3 {
        send(&mut mcu, sender, START + cycle(10 * BIT_CYCLES * i), BIT, 0x55, true);
    }
    mcu.advance_to(START + cycle(10 * BIT_CYCLES * 3)).unwrap();
    for ucsr0b in [0, RXEN] {
        mcu.write(0xC1, Size::Byte, ucsr0b.into()).unwrap();
    }
    assert_eq!(mcu.read(0xC0, Size::Byte), Ok(UDRE.into()));
    assert_eq!(mcu.read(0xC6, Size::Byte), Ok(0));
    assert_eq!(mcu.read(0xC0, Size::Byte), Ok(UDRE.into()));
}

/// A chip that receives at 500 kBd and never reads UDR0.
fn receive_unread() -> Standalone {
    elf_load(avr_asm!(
        "
            ldi r16, 1
            sts UBRR0L, r16
            ldi r16, 1 << RXEN0
            sts UCSR0B, r16
        done:
            rjmp done
        "
    ))
}

// ---- both directions ----

/// A chip running an echo: the receive interrupt sends each byte back,
/// incremented.
fn echo_run() -> Standalone {
    let mut mcu = elf_load(avr_asm!(
        "
            jmp main
            .org 4 * USART_RX_vect_num, 0xff
            jmp received
            .org _VECTORS_SIZE, 0xff
        received:
            lds r20, UDR0
            inc r20
            sts UDR0, r20
            reti
        main:
            ldi r16, 1
            sts UBRR0L, r16
            ldi r16, (1 << RXCIE0) | (1 << RXEN0) | (1 << TXEN0)
            sts UCSR0B, r16         ; receiver, transmitter and receive interrupt on
            sei
        done:
            rjmp done
        "
    ));
    let sender = sender_attach(&mut mcu);
    for (i, &byte) in b"Hi!".iter().enumerate() {
        send(&mut mcu, sender, START + cycle(12 * BIT_CYCLES * i as u64), BIT, byte, true);
    }
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    mcu
}

/// Firmware that answers each byte from the receive complete interrupt sends
/// each answer after its byte has arrived.
///
/// DS40002061B section 20.7.3: the receive complete interrupt "will be
/// executed as long as the RXCn Flag is set".
#[test]
fn an_echo_answers_each_byte() {
    let mcu = echo_run();
    let frames = decode(&mcu, mcu.pad("PD1").unwrap(), BIT);
    let bytes: Vec<u8> = frames.iter().map(|&(_, byte)| byte).collect();
    assert_eq!(bytes, b"Ij\"");
    // Each answer starts after its byte has fully arrived: 9 bits and
    // 18 cycles after sample 1, plus the interrupt and the wait for the
    // bit clock, which is less than two bit times.
    for (i, &(start, _)) in frames.iter().enumerate() {
        let arrived = cycle(101 + 12 * BIT_CYCLES * i as u64 + 9 * BIT_CYCLES + 18);
        assert!(
            start > arrived && start < arrived + cycle(2 * BIT_CYCLES),
            "answer {i} at {start}"
        );
    }
}

/// The transmit complete interrupt wakes a CPU asleep in idle mode.
///
/// DS40002061B section 20.6.3: the interrupt "will be executed when the TXCn
/// Flag becomes set". Section 7.7.1: it takes "four clock cycles minimum",
/// and four more to wake from sleep.
#[test]
fn the_transmit_complete_interrupt_wakes_a_sleeping_cpu() {
    // Nothing else happens after the frame: the interrupt request becoming
    // visible, one cycle after the flag, is the only thing left to wake
    // the CPU.
    let elf = avr_asm!(
        "
            jmp main
            .org 4 * USART_TX_vect_num, 0xff
            jmp sent
            .org _VECTORS_SIZE, 0xff
        sent:
            lds r20, UCSR0A
        done:
            rjmp done
        main:
            ldi r16, 1
            sts UBRR0L, r16         ; after the 3-cycle jmp: the baud generator restarts at edge 6
            ldi r16, (1 << TXCIE0) | (1 << TXEN0)
            sts UCSR0B, r16         ; transmitter and its complete interrupt on
            ldi r16, 0x55
            sts UDR0, r16           ; written at edge 12: start bit at 38, TXC raised at 358
            ldi r16, 1 << SE
            out SMCR, r16           ; idle mode, sleep enabled
            sei
            sleep
        "
    );
    let mut mcu = elf_load(elf);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.pc, u32::from(label(elf, "done")), "the handler ran and halted");
    // Taking the vector cleared the flag.
    assert_eq!(mcu.cpu.r[20], UDRE);
    // Raised at 358, then 4 cycles to the vector (DS40002061B section
    // 7.7.1) and 5 to wake up (`Cpu::perform`), 3 for the jmp in the vector
    // table, 2 for the lds and 2 for the halt.
    assert_eq!(mcu.cycles(), 358 + 4 + 5 + 3 + 2 + 2);
}

/// A frame keeps its bit clock in cycles when the clock prescaler slows the
/// system clock in the middle of it.
///
/// DS40002061B section 20.3.1: the baud rate generator runs "at system clock
/// (fosc)", so its bits take longer once the clock is divided.
#[test]
fn a_frame_keeps_its_bit_clock_when_the_cpu_clock_slows_down() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, 1
            sts UBRR0L, r16         ; the baud generator restarts at edge 3
            ldi r16, 1 << TXEN0
            sts UCSR0B, r16
            ldi r16, 0x55
            sts UDR0, r16           ; written at edge 9; the start bit is at 35
            ; Wait until edge 100, inside bit 1, then halve the clock: CLKPCE
            ; written at edge 104, the division at edge 106.
            ldi r18, 27
        1:  dec r18
            brne 1b                 ; 10..90
            .rept 10
            nop
            .endr                   ; ..100
            ldi r16, 1 << CLKPCE
            ldi r17, 1 << CLKPS0
            sts CLKPR, r16
            sts CLKPR, r17
        1:  lds r17, UCSR0A
            sbrs r17, TXC0
            rjmp 1b
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    let clock = mcu.chip.clock().clone();
    assert_eq!(clock.hz(), 8_000_000);

    // The frame is the same as at full speed when counted in cycles...
    let txd = mcu.pad("PD1").unwrap();
    let edges: Vec<u64> = mcu.nets().history(txd)[1..]
        .iter()
        .map(|&(time, _)| clock.edge_at_or_after(time))
        .collect();
    assert_eq!(edges, [6, 35, 67, 99, 131, 163, 195, 227, 259, 291, 323]);
    // ...but from edge 107 on each cycle is twice as long.
    let time = |edge: u64| {
        Time::from_ps(edge.min(107) * CYCLE_PS + edge.saturating_sub(107) * 2 * CYCLE_PS)
    };
    for (&(at, _), edge) in mcu.nets().history(txd)[1..].iter().zip(edges) {
        assert_eq!(at, time(edge), "edge {edge}");
    }
}

// ---- things that are not modelled ----

/// DS40002061B section 20.4: "The Receiver and Transmitter use the same
/// setting." With both off a format that is not modelled has nothing to act on,
/// and reads back. Turning either on with it faults, and so does selecting it
/// while either is on.
#[test]
fn another_frame_format_faults_once_the_receiver_or_transmitter_is_on() {
    const EVEN_PARITY: u8 = 0b10 << 4 | FRAME_8N1;
    let other = in_atmega328p(in_peripheral("USART0", OTHER_FRAMES));
    let run = |writes: [(u16, u8); 2]| {
        let mut mcu = build(|a| {
            for (addr, value) in writes {
                a.ldi(16, value).sts(addr, 16);
            }
            a.lds(17, UCSR0C).halt();
        });
        mcu.run(1000).map(|_| mcu.cpu.r[17])
    };
    assert_eq!(run([(UCSR0C, 0), (UCSR0B, 0)]), Ok(0));
    assert_eq!(run([(UCSR0C, 0), (UCSR0C, EVEN_PARITY)]), Ok(EVEN_PARITY));
    assert_eq!(run([(UCSR0C, 0), (UCSR0C, FRAME_8N1)]), Ok(FRAME_8N1));
    for enable in [TXEN, RXEN] {
        assert_eq!(run([(UCSR0C, EVEN_PARITY), (UCSR0B, enable)]), Err(other.clone()));
        assert_eq!(run([(UCSR0B, enable), (UCSR0C, EVEN_PARITY)]), Err(other.clone()));
    }
    // UMSEL, whose other modes the pins take part in.
    assert_eq!(run([(UCSR0C, 1 << 6), (UCSR0B, 0)]), Err(other));
}

/// Frame formats other than 8N1, and the cases the model does not cover,
/// are faults.
///
/// DS40002061B section 20.4 gives the 30 frame formats the USART takes. Only
/// 8N1, the reset value of UCSR0C, is modelled.
#[test]
fn unmodelled_settings_are_faults() {
    let fault = |elf| elf_load(elf).run(10_000);
    assert_eq!(
        fault(avr_asm!(
            "
            ldi r16, (1 << UCSZ02) | (1 << TXEN0)
            sts UCSR0B, r16         ; nine data bits
        "
        )),
        Err(in_atmega328p(in_peripheral(
            "USART0",
            PeripheralFault::Unmodelled { what: "USART frame formats other than 8N1" }
        )))
    );
    assert_eq!(
        fault(avr_asm!(
            "
            ldi r16, 0
            sts UDR0, r16
        "
        )),
        Err(in_atmega328p(in_peripheral(
            "USART0",
            PeripheralFault::Unmodelled { what: "writing UDR0 while the transmitter is disabled" }
        )))
    );
    assert_eq!(
        fault(avr_asm!(
            "
            ldi r16, 1 << TXEN0
            sts UCSR0B, r16
            ldi r16, 0
            sts UDR0, r16
            ldi r16, 0
            sts UCSR0B, r16
        "
        )),
        Err(in_atmega328p(in_peripheral(
            "USART0",
            PeripheralFault::Unmodelled {
                what: "disabling the USART transmitter while it is sending"
            }
        )))
    );
    // The reset value of UCSR0C is accepted.
    assert_eq!(
        fault(avr_asm!(
            "
            ldi r16, (1 << UCSZ01) | (1 << UCSZ00)
            sts UCSR0C, r16
        done:
            rjmp done
        "
        )),
        Ok(Stop::Halted)
    );
}
