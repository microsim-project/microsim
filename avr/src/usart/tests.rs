//! USART tests.
//!
//! Baud settings: UBRR0 = 1 gives 2 cycles per receiver sample and 32 cycles
//! per bit, which is 500 kBd at 16 MHz. Expected cycle numbers are worked
//! out by hand from the timing model in `usart/mod.rs`.

use super::{DOR, FE, RXC, TXC, UBRR0L, UCSR0A, UCSR0B, UCSR0C, UDR0, UDRE};
use crate::Fault;
use crate::asm::Asm;
use crate::atmega328p::{Standalone, Stop};
use microsim_core::FindingKind;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};

const BIT_CYCLES: u64 = 32;
const CYCLE_PS: u64 = 62_500;
const BIT: Time = Time::from_ps(BIT_CYCLES * CYCLE_PS);

fn cycle(n: u64) -> Time {
    Time::from_ps(n * CYCLE_PS)
}

fn build(program: impl FnOnce(&mut Asm)) -> Standalone {
    let mut asm = Asm::new();
    program(&mut asm);
    let bytes: Vec<u8> = asm.words.iter().flat_map(|w| w.to_le_bytes()).collect();
    let mut mcu = Standalone::new(16_000_000);
    mcu.mem.load_flash(0, &bytes).unwrap();
    mcu
}

/// `ldi r16, value; sts addr, r16`: three cycles, taking effect at the end.
fn set(p: &mut Asm, addr: u16, value: u8) {
    p.ldi(16, value).sts(addr, 16);
}

/// Loop until a bit of UCSR0A is set, leaving the register in r17. The
/// register is read every five cycles, in the second cycle of the loop.
fn wait_for_flag(p: &mut Asm, bit: u16) {
    let wait = p.here();
    p.lds(17, UCSR0A).sbrs(17, bit).rjmp(wait);
}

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
fn attach_sender(mcu: &mut Standalone) -> DriverId {
    let rxd = mcu.pin("PD0").unwrap();
    let sender = mcu.nets_mut().add_driver(rxd);
    mcu.drive(sender, Drive::High);
    sender
}

/// Schedule one frame on the sender's line. With `stop_bit` false the line
/// stays low through the stop bit and is released one bit later.
fn send(mcu: &mut Standalone, sender: DriverId, start: Time, bit: Time, byte: u8, stop_bit: bool) {
    let mut time = start;
    mcu.schedule_drive(sender, Drive::Low, time);
    for bit_number in 0..8 {
        time += bit;
        let drive = if byte >> bit_number & 1 != 0 { Drive::High } else { Drive::Low };
        mcu.schedule_drive(sender, drive, time);
    }
    time += bit;
    if stop_bit {
        mcu.schedule_drive(sender, Drive::High, time);
    } else {
        mcu.schedule_drive(sender, Drive::Low, time);
        mcu.schedule_drive(sender, Drive::High, time + bit);
    }
}

// ---- transmitter ----

#[test]
fn a_frame_goes_out_on_the_bit_clock() {
    let mut mcu = build(|p| {
        set(p, UBRR0L, 1); // 0..3: the baud generator restarts at edge 3
        set(p, UCSR0B, 0x08); // 3..6: transmitter on, TXD driven high from edge 6
        set(p, UDR0, 0x55); // 6..9: byte written at edge 9
        wait_for_flag(p, 6); // reads at 10, 15, 20, ...
        p.halt();
    });
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));

    // The bit clock ticks at 3 + 32k. The first tick after the write is
    // 35: start bit, then 0x55 least significant bit first, then stop.
    let txd = mcu.pin("PD1").unwrap();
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

#[test]
fn double_speed_halves_the_bit_time() {
    let mut mcu = build(|p| {
        set(p, UCSR0A, 0x02); // U2X0
        set(p, UBRR0L, 7); // 8 cycles per sample, 8 samples per bit
        set(p, UCSR0B, 0x08);
        set(p, UDR0, 0xC3);
        wait_for_flag(p, 6);
        p.halt();
    });
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    let txd = mcu.pin("PD1").unwrap();
    // Written at edge 12; the bit clock ticks at 6 + 64k.
    assert_eq!(decode(&mcu, txd, cycle(64)), [(cycle(70), 0xC3)]);
}

#[test]
fn the_transmitter_takes_its_pin_from_the_port() {
    let mut mcu = build(|p| {
        p.sbi(0x0A, 1); // DDRD: PD1 is an output, low
        set(p, UCSR0B, 0x08); // transmitter on
        p.nop().nop();
        set(p, UCSR0B, 0x00); // and off again
        p.halt();
    });
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    let txd = mcu.pin("PD1").unwrap();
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
    let mut mcu = build(|p| {
        p.sbi(0x0A, 0); // DDRD: PD0 is an output, low
        set(p, UCSR0B, 0x10); // receiver on
        p.nop().nop();
        set(p, UCSR0B, 0x00); // and off again
        p.halt();
    });
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    let rxd = mcu.pin("PD0").unwrap();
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

#[test]
fn interrupt_driven_bytes_go_out_back_to_back() {
    let mut mcu = build(|p| {
        p.jmp(0x40);
        while p.here() < 0x26 {
            p.word(0xFFFF);
        }
        p.jmp(0x30); // data-register-empty vector
        while p.here() < 0x30 {
            p.word(0xFFFF);
        }
        // Handler: send the next letter; after 'C', stop asking.
        p.inc(20).sts(UDR0, 20).cpi(20, b'C');
        let done = p.here() + 4;
        p.brne(done).ldi(21, 0x08).sts(UCSR0B, 21);
        p.reti();
        while p.here() < 0x40 {
            p.word(0xFFFF);
        }
        p.ldi(20, b'A' - 1);
        set(p, UBRR0L, 1); // restarts the baud generator at edge 7
        set(p, UCSR0B, 0x28); // transmitter on, data-register-empty interrupt on
        p.sei().halt();
    });
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));

    let frames = decode(&mcu, mcu.pin("PD1").unwrap(), BIT);
    let bytes: Vec<u8> = frames.iter().map(|&(_, byte)| byte).collect();
    assert_eq!(bytes, b"ABC");
    let first = frames[0].0.as_ps() / CYCLE_PS;
    assert_eq!((first - 7) % BIT_CYCLES, 0, "starts on a tick of the bit clock");
    // Each frame is ten bits; the next starts with no gap.
    assert_eq!(frames[1].0, frames[0].0 + cycle(10 * BIT_CYCLES));
    assert_eq!(frames[2].0, frames[1].0 + cycle(10 * BIT_CYCLES));
}

// ---- receiver ----

/// Firmware that waits for one byte and stores the status before the read
/// (r17), the byte (r20) and the status after it (r21).
fn receive_one(p: &mut Asm) {
    set(p, UBRR0L, 1); // 0..3: samples at 3 + 2k
    set(p, UCSR0B, 0x10); // 3..6: receiver on
    wait_for_flag(p, 7); // reads at 7, 12, 17, ...
    p.lds(20, UDR0).lds(21, UCSR0A);
    p.halt();
}

/// The falling edge of the test frames: half-way through cycle 100, so that
/// it does not line up with a sample.
const START: Time = Time::from_ps(100 * CYCLE_PS + CYCLE_PS / 2);

#[test]
fn a_frame_is_received_and_delivered_at_the_last_stop_bit_sample() {
    let mut mcu = build(receive_one);
    let sender = attach_sender(&mut mcu);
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

/// A sender that lets go of the line in the middle of a frame leaves it
/// floating: the receiver samples noise on hardware, so it is a finding.
#[test]
fn a_line_released_mid_frame_is_a_finding() {
    let mut mcu = build(receive_one);
    let sender = attach_sender(&mut mcu);
    mcu.schedule_drive(sender, Drive::Low, START);
    mcu.schedule_drive(sender, Drive::HighZ, START + BIT + BIT);
    let Err(Fault::Finding { kind, net, by, .. }) = mcu.run(100_000) else { panic!("no finding") };
    assert_eq!((kind, net.as_str(), by), (FindingKind::FloatingInput, "PD0", "a USART receiver"));
}

#[test]
fn a_short_glitch_is_not_a_start_bit() {
    let mut mcu = build(receive_one);
    let sender = attach_sender(&mut mcu);
    // Low for four cycles: seen by sample 1, gone by the voting samples.
    let glitch = Time::from_ps(50 * CYCLE_PS + CYCLE_PS / 2);
    mcu.schedule_drive(sender, Drive::Low, glitch);
    mcu.schedule_drive(sender, Drive::High, glitch + cycle(4));
    send(&mut mcu, sender, START, BIT, 0x3C, true);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    // Exactly as if the glitch had not been there.
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[17]), (0x3C, RXC | UDRE));
    assert_eq!(mcu.cycles(), 416);
}

#[test]
fn a_sender_at_the_wrong_baud_rate_does_not_get_through_cleanly() {
    // 15% slow: by the last bits the receiver samples the wrong bit.
    let slow = Time::from_ps(BIT.as_ps() * 115 / 100);
    let mut mcu = build(receive_one);
    let sender = attach_sender(&mut mcu);
    send(&mut mcu, sender, START, slow, 0xA7, true);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    let clean = mcu.cpu.r[20] == 0xA7 && mcu.cpu.r[17] & FE == 0;
    assert!(!clean, "received {:#04x} with status {:#04x}", mcu.cpu.r[20], mcu.cpu.r[17]);

    // 2% off is within what 16x sampling tolerates.
    let close = Time::from_ps(BIT.as_ps() * 102 / 100);
    let mut mcu = build(receive_one);
    let sender = attach_sender(&mut mcu);
    send(&mut mcu, sender, START, close, 0xA7, true);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[17]), (0xA7, RXC | UDRE));
}

#[test]
fn a_missing_stop_bit_sets_the_frame_error_flag() {
    let mut mcu = build(receive_one);
    let sender = attach_sender(&mut mcu);
    send(&mut mcu, sender, START, BIT, 0x5A, false);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0x5A);
    assert_eq!(mcu.cpu.r[17], RXC | UDRE | FE);
    assert_eq!(mcu.cpu.r[21], UDRE, "the flag belongs to the byte and goes with it");
}

#[test]
fn a_third_unread_byte_is_dropped_and_flagged() {
    let mut mcu = build(|p| {
        set(p, UBRR0L, 1);
        set(p, UCSR0B, 0x10);
        // Do something else for about 1500 cycles while three frames arrive.
        for _ in 0..2 {
            p.ldi(18, 0);
            let wait = p.here();
            p.dec(18).brne(wait);
        }
        p.lds(17, UCSR0A).lds(20, UDR0);
        p.lds(22, UCSR0A).lds(21, UDR0);
        p.lds(23, UCSR0A);
        p.halt();
    });
    let sender = attach_sender(&mut mcu);
    for (i, byte) in [0x11, 0x22, 0x33].into_iter().enumerate() {
        send(&mut mcu, sender, START + cycle(10 * BIT_CYCLES * i as u64), BIT, byte, true);
    }
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[17], RXC | UDRE | DOR);
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0x11, 0x22));
    assert_eq!(mcu.cpu.r[22], RXC | UDRE, "the first read clears the overrun flag");
    assert_eq!(mcu.cpu.r[23], UDRE);
}

// ---- both directions ----

/// An echo: the receive interrupt sends each byte back, incremented.
fn echo(p: &mut Asm) {
    p.jmp(0x40);
    while p.here() < 0x24 {
        p.word(0xFFFF);
    }
    p.jmp(0x30); // receive-complete vector
    while p.here() < 0x30 {
        p.word(0xFFFF);
    }
    p.lds(20, UDR0).inc(20).sts(UDR0, 20).reti();
    while p.here() < 0x40 {
        p.word(0xFFFF);
    }
    set(p, UBRR0L, 1);
    set(p, UCSR0B, 0x98); // receiver, transmitter and receive interrupt on
    p.sei().halt();
}

fn run_echo() -> Standalone {
    let mut mcu = build(echo);
    let sender = attach_sender(&mut mcu);
    for (i, &byte) in b"Hi!".iter().enumerate() {
        send(&mut mcu, sender, START + cycle(12 * BIT_CYCLES * i as u64), BIT, byte, true);
    }
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    mcu
}

#[test]
fn an_echo_answers_each_byte() {
    let mcu = run_echo();
    let frames = decode(&mcu, mcu.pin("PD1").unwrap(), BIT);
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

#[test]
fn the_transmit_complete_interrupt_wakes_a_sleeping_cpu() {
    // Nothing else happens after the frame: the interrupt request becoming
    // visible, one cycle after the flag, is the only thing left to wake
    // the CPU.
    let mut mcu = build(|p| {
        p.jmp(0x40);
        while p.here() < 0x28 {
            p.word(0xFFFF);
        }
        p.jmp(0x30); // transmit-complete vector
        while p.here() < 0x30 {
            p.word(0xFFFF);
        }
        p.lds(20, UCSR0A).halt();
        while p.here() < 0x40 {
            p.word(0xFFFF);
        }
        set(p, UBRR0L, 1); //   after the 3-cycle jmp: the baud generator restarts at edge 6
        set(p, UCSR0B, 0x48); // transmitter and its complete interrupt on
        set(p, UDR0, 0x55); //  written at edge 12: start bit at 38, TXC raised at 358
        p.ldi(16, 1).out(0x33, 16); // SMCR: idle mode, sleep enabled
        p.sei().word(0x9588); // sleep
    });
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.pc, 0x32, "the handler ran and halted");
    // Taking the vector cleared the flag.
    assert_eq!(mcu.cpu.r[20], UDRE);
    // Raised at 358, then 4 cycles to the vector (DS40002061B section
    // 7.7.1) and 4 to wake up, 3 for the jmp in the vector table, 2 for the
    // lds and 2 for the halt.
    assert_eq!(mcu.cycles(), 358 + 4 + 4 + 3 + 2 + 2);
}

#[test]
fn a_frame_keeps_its_bit_clock_when_the_cpu_clock_slows_down() {
    let mut mcu = build(|p| {
        set(p, UBRR0L, 1); // the baud generator restarts at edge 3
        set(p, UCSR0B, 0x08);
        set(p, UDR0, 0x55); // written at edge 9; the start bit is at 35
        // Wait until edge 100, inside bit 1, then halve the clock: CLKPCE
        // written at edge 104, the division at edge 106.
        p.ldi(18, 27);
        let wait = p.here();
        p.dec(18).brne(wait); // 10..90
        p.nop().nop().nop().nop().nop().nop().nop().nop().nop().nop(); // ..100
        p.ldi(16, 0x80).ldi(17, 0x01);
        p.sts(0x61, 16).sts(0x61, 17);
        wait_for_flag(p, 6);
        p.halt();
    });
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    let clock = mcu.chip.clock().clone();
    assert_eq!(clock.hz(), 8_000_000);

    // The frame is the same as at full speed when counted in cycles...
    let txd = mcu.pin("PD1").unwrap();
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

#[test]
fn unmodelled_settings_are_faults() {
    let fault = |program: fn(&mut Asm)| build(program).run(10_000);
    assert_eq!(
        fault(|p| set(p, UCSR0C, 0x26)), // even parity
        Err(Fault::Unmodelled { what: "USART frame formats other than 8N1" })
    );
    assert_eq!(
        fault(|p| set(p, UCSR0B, 0x0C)), // nine data bits
        Err(Fault::Unmodelled { what: "USART frame formats other than 8N1" })
    );
    assert_eq!(
        fault(|p| set(p, UDR0, 0x00)),
        Err(Fault::Unmodelled { what: "writing UDR0 while the transmitter is disabled" })
    );
    assert_eq!(
        fault(|p| {
            set(p, UCSR0B, 0x08);
            set(p, UDR0, 0x00);
            set(p, UCSR0B, 0x00);
        }),
        Err(Fault::Unmodelled { what: "disabling the USART transmitter while it is sending" })
    );
    // The reset value of UCSR0C is accepted.
    assert_eq!(
        fault(|p| {
            set(p, UCSR0C, 0x06);
            p.halt();
        }),
        Ok(Stop::Halted)
    );
}
