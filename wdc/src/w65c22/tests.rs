//! The W65C22 on the board of `sbc.toml`, at 0x6000, against the W65C22
//! datasheet of 2010-09-13, cited below as "the datasheet". Firmware runs
//! on the W65C02S, and the tests watch and drive the board's pins.
//!
//! The registers are at 0x6000 + RS, table 2-1: ORB 0, ORA 1, DDRB 2,
//! DDRA 3, T1C-L 4, T1C-H 5, T1L-L 6, T1L-H 7, T2C-L 8, T2C-H 9, SR A,
//! ACR B, PCR C, IFR D, IER E and ORA without handshake F.

use microsim_asm::w65c02_asm;
use microsim_core::chip::Memory as _;
use microsim_core::chip::Standalone;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_core::sim::{Stop, Time};
use microsim_core::{Fault, FindingKind};
use microsim_loader::parse_ihex;

use crate::sbc;
use crate::{Config, Processor};

const HZ: u64 = 1_000_000;

type Board = Standalone<Processor>;

/// The board with `hex` loaded.
fn board(hex: &str) -> Board {
    let mut mcu = Standalone::new(Config::new(sbc::sbc().unwrap(), HZ)).unwrap();
    mcu.load(&parse_ihex(hex).unwrap()).unwrap();
    mcu
}

/// A driver on the board's pin `pin`.
fn driver(mcu: &mut Board, pin: &str) -> DriverId {
    let net = mcu.pin(pin).unwrap();
    mcu.nets_mut().add_driver(net)
}

/// Drive the eight pins of `port`, such as `"VIA.PA"`, to `value`.
fn drive_port(mcu: &mut Board, port: &str, value: u8) {
    for bit in 0..8 {
        let driver = driver(mcu, &format!("{port}{bit}"));
        let high = value & 1 << bit != 0;
        mcu.drive(driver, if high { Drive::High } else { Drive::Low });
    }
}

fn level(mcu: &Board, pin: &str) -> Level {
    mcu.nets().level(mcu.pin(pin).unwrap())
}

/// The levels of the eight pins of `port`, as a byte, or `None` if one is
/// at neither level.
fn port(mcu: &Board, port: &str) -> Option<u8> {
    (0..8).try_fold(0, |value, bit| match level(mcu, &format!("{port}{bit}")) {
        Level::High => Some(value | 1 << bit),
        Level::Low => Some(value),
        _ => None,
    })
}

/// Run `mcu` until it stops, and return the RAM at `addr`.
fn run_and_peek(mcu: &mut Board, addr: u16) -> u8 {
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    mcu.mem.peek(addr).unwrap()
}

/// The cycles at which the core's IRQB fell.
fn irqb_falls(mcu: &Board) -> Vec<u64> {
    let history = mcu.nets().history(mcu.pin("IRQB").unwrap());
    let falls =
        history.windows(2).filter(|pair| pair[1].1 == Level::Low && pair[0].1 != Level::Low);
    falls.map(|pair| pair[1].0.as_ps() / (1_000_000_000_000 / HZ)).collect()
}

/// The cycles at which `pin` changed, and to what, after its first level.
fn changes(mcu: &Board, pin: &str) -> Vec<(u64, Level)> {
    let history = mcu.nets().history(mcu.pin(pin).unwrap());
    let cycle = |time: Time| time.as_ps() / (1_000_000_000_000 / HZ);
    history.iter().skip(1).map(|&(time, level)| (cycle(time), level)).collect()
}

/// Drivers on the eight pins of `port`, such as `"VIA.PA"`, driving
/// `value`.
fn port_drivers(mcu: &mut Board, port: &str, value: u8) -> [DriverId; 8] {
    std::array::from_fn(|bit| {
        let driver = driver(mcu, &format!("{port}{bit}"));
        mcu.drive(driver, if value & 1 << bit != 0 { Drive::High } else { Drive::Low });
        driver
    })
}

/// Have `drivers` drive `value` from `time` on.
fn schedule_port(mcu: &mut Board, drivers: [DriverId; 8], value: u8, time: Time) {
    for (bit, driver) in drivers.into_iter().enumerate() {
        let drive = if value & 1 << bit != 0 { Drive::High } else { Drive::Low };
        mcu.schedule_drive(driver, drive, time);
    }
}

// ---- ports ----

/// A 1 in DDRB makes a pin an output at its ORB bit, and a 0 an input.
/// Table 2-4.
#[test]
fn ddrb_makes_pins_outputs_at_their_orb_bits() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$A5
            sta $6000
            lda #$0F
            sta $6002
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    for bit in 0..4 {
        let expected = if 0xA5 & 1 << bit != 0 { Level::High } else { Level::Low };
        assert_eq!(level(&mcu, &format!("VIA.PB{bit}")), expected, "PB{bit}");
    }
    for bit in 4..8 {
        assert_eq!(level(&mcu, &format!("VIA.PB{bit}")), Level::Floating, "PB{bit}");
    }
}

/// A write to ORA reaches an input pin only when DDRA makes it an output.
/// Table 2-3.
#[test]
fn ora_reaches_a_pin_once_ddra_makes_it_an_output() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$3C
            sta $6001
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(port(&mcu, "VIA.PA"), None);
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$3C
            sta $6001
            lda #$FF
            sta $6003
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(port(&mcu, "VIA.PA"), Some(0x3C));
}

/// IRA reads the pins. Table 2-3.
#[test]
fn ira_reads_the_pins() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda $6001
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    drive_port(&mut mcu, "VIA.PA", 0x96);
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x96);
}

/// IRB reads ORB where a pin is an output, whatever its level, and the
/// pin where it is an input. Table 2-2.
#[test]
fn irb_reads_orb_for_outputs_and_the_pins_for_inputs() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$05
            sta $6000
            lda #$0F
            sta $6002
            lda $6000
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    for bit in 4..8 {
        let driver = driver(&mut mcu, &format!("VIA.PB{bit}"));
        mcu.drive(driver, if bit == 5 { Drive::High } else { Drive::Low });
    }
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x25);
}

/// An input that nothing drives reads as noise on hardware.
#[test]
fn reading_a_floating_input_is_a_finding() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda $6001
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    let Err(Fault::Finding { kind, net, by, .. }) = mcu.run(100) else { panic!("no finding") };
    assert_eq!(
        (kind, net.as_deref(), by),
        (FindingKind::FloatingInput, Some("VIA.PA0"), "the W65C22's IRA")
    );
}

/// The board decodes A0 to A3 alone: the registers repeat through 0x6000
/// to 0x7FFF.
#[test]
fn the_registers_repeat_through_the_block() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$5A
            sta $6002
            lda $7FF2
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x5A);
}

/// Reset clears the registers and makes every pin an input. Section 3.9.
#[test]
fn reset_makes_every_pin_an_input() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda $00
            bne done
            inc $00
            lda #$FF
            sta $6000
            sta $6002
        done:
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(port(&mcu, "VIA.PB"), Some(0xFF));
    mcu.reset(Reset::External).unwrap();
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(port(&mcu, "VIA.PB"), None);
}

// ---- interrupt flags and enables ----

/// IER reads with bit 7 set. A write with bit 7 set sets the enables of its
/// 1s, and with bit 7 clear clears them. Table 2-12.
#[test]
fn ier_sets_or_clears_the_enables_of_its_ones() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda $600E
            sta $00
            lda #$E0
            sta $600E
            lda $600E
            sta $01
            lda #$40
            sta $600E
            lda $600E
            sta $02
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let read = |addr| mcu.mem.peek(addr).unwrap();
    assert_eq!([read(0x00), read(0x01), read(0x02)], [0x80, 0xE0, 0xA0]);
}

/// IFR bit 7 is set while a flag is set whose interrupt is enabled, and
/// IRQB is low. A 1 written to IFR clears a flag. Section 2.14.
#[test]
fn ifr_bit_7_and_irqb_follow_the_enabled_flags() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #0
            sta $6004
            sta $6005
            lda $600D
            sta $00
            lda #$C0
            sta $600E
            lda $600D
            sta $01
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.mem.peek(0x00), mcu.mem.peek(0x01)), (Some(0x40), Some(0xC0)));
    assert_eq!(level(&mcu, "IRQB"), Level::Low);

    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #0
            sta $6004
            sta $6005
            lda #$C0
            sta $600E
            lda #$40
            sta $600D
            lda $600D
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x00);
    assert_eq!(level(&mcu, "IRQB"), Level::High);
}

/// IRQB reaches the core through the board's diode, so something else may
/// pull the line low too without a short.
#[test]
fn irqb_shares_the_line() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    let other = driver(&mut mcu, "IRQB");
    mcu.drive(other, Drive::Low);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(level(&mcu, "IRQB"), Level::Low);
}

// ---- T1 ----

/// After a write to T1C-H in cycle W, the counter reads N in cycle W+1 and
/// counts down at PHI2. Figure 2-3. The STA that writes T1C-H writes in its
/// fourth cycle, and the LDA after it reads in its fourth, at W+4.
#[test]
fn t1_counts_down_from_the_cycle_after_its_load() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$34
            sta $6004
            lda #$12
            sta $6005
            lda $6004
            sta $00
            lda $6005
            sta $01
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    // T1C-L at W+4 reads 0x1234 - 3, and T1C-H at W+11 the high byte.
    assert_eq!((mcu.mem.peek(0x00), mcu.mem.peek(0x01)), (Some(0x31), Some(0x12)));
}

/// T1 sets its flag in cycle W+N+2, when the counter reads 0xFFFF.
/// Figure 2-3. An IFR read at W+4 sees it for N = 2, and not for N = 3.
#[test]
fn t1_sets_its_flag_n_plus_2_cycles_after_its_load() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #2
            sta $6004
            lda #0
            sta $6005
            lda $600D
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x40);
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #3
            sta $6004
            lda #0
            sta $6005
            lda $600D
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x00);
}

/// Reading T1C-L clears T1's flag, and reading T1L-L does not. Tables 2-6
/// and 2-7.
#[test]
fn reading_t1c_l_clears_t1s_flag() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #0
            sta $6004
            sta $6005
            lda $6006
            lda $600D
            sta $00
            lda $6004
            lda $600D
            sta $01
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.mem.peek(0x00), mcu.mem.peek(0x01)), (Some(0x40), Some(0x00)));
}

/// A write to T1L-H clears T1's flag, and loads only the latch: the
/// counter goes on from where it was. Table 2-7.
#[test]
fn writing_t1l_h_clears_t1s_flag_and_leaves_the_counter() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #0
            sta $6004
            sta $6005
            sta $6007
            lda $600D
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x00);

    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #0
            sta $6004
            lda #$01
            sta $6005
            lda #$80
            sta $6007
            lda $6005
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    // 0x0100 less 9 cycles, not 0x80xx.
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x00);
}

/// A write to T1C-H loads the low latch into the counter, so the latch
/// must have been written. Section 2.6.
#[test]
fn loading_t1_with_its_low_latch_undefined_is_undefined() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #0
            sta $6005
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert!(matches!(mcu.run(100), Err(Fault::Undefined { .. })));
}

/// A program that has T1 interrupt with N = 100, in the mode that `acr`
/// selects, and clears the flag in the handler.
fn t1_interrupts(acr: u8) -> Board {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            ldx #$FF
            txs
            lda $00
            sta $600B
            lda #$C0
            sta $600E
            lda #100
            sta $6004
            lda #0
            sta $6005
            cli
        loop:
            bra loop
        irq:
            bit $6004
            rti
        .segment "VECTORS"
            .word reset, reset, irq
        "#
    ));
    mcu.mem.debug_write(0x00, Size::Byte, acr.into()).unwrap().unwrap();
    mcu
}

/// In free-run mode T1 times out every N+2 cycles, the first time N+2
/// cycles after the write to T1C-H. Figure 2-4. The STA writes T1C-H in
/// cycle 35: reset takes cycles 0 to 6, and the instructions before the
/// STA 7 to 31.
#[test]
fn t1_in_free_run_mode_interrupts_every_n_plus_2_cycles() {
    let mut mcu = t1_interrupts(0x40);
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
    assert_eq!(irqb_falls(&mcu), [137, 239, 341, 443, 545, 647, 749, 851, 953]);
}

/// In one-shot mode T1 sets its flag once for each write to T1C-H.
/// Section 2.6.
#[test]
fn t1_in_one_shot_mode_interrupts_once() {
    let mut mcu = t1_interrupts(0x00);
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(irqb_falls(&mcu), [137]);
}

/// The counters and latches hold nothing defined until firmware writes
/// them. Section 3.9.
#[test]
fn reading_t1_before_it_is_loaded_is_undefined() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda $6004
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert!(matches!(mcu.run(100), Err(Fault::Undefined { .. })));
}

// ---- T2 ----

/// T2 sets its flag once, in cycle W+N+2, and counts on through 0xFFFF.
/// Section 2.9 and figure 2-3. Its counter reads N-3 at W+4, as T1's does.
#[test]
fn t2_sets_its_flag_once_and_counts_on() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #2
            sta $6008
            lda #0
            sta $6009
            lda $6008
            sta $00
            lda $600D
            sta $01
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    // T2C-L at W+4 reads 2 - 3, and clears the flag set at W+4.
    assert_eq!((mcu.mem.peek(0x00), mcu.mem.peek(0x01)), (Some(0xFF), Some(0x00)));
}

/// Reading T2C-L clears T2's flag. Table 2-9.
#[test]
fn reading_t2c_l_clears_t2s_flag() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #0
            sta $6008
            sta $6009
            lda $600D
            sta $00
            lda $6008
            lda $600D
            sta $01
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.mem.peek(0x00), mcu.mem.peek(0x01)), (Some(0x20), Some(0x00)));
}

// ---- control lines ----

/// With PCR bit 0 clear, CA1's falling edge sets its flag, and a read of
/// ORA clears it. Tables 2-5 and 2-11.
#[test]
fn ca1_sets_its_flag_on_its_active_edge() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda $600D
            beq reset
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    let ca1 = driver(&mut mcu, "VIA.CA1");
    mcu.drive(ca1, Drive::High);
    mcu.schedule_drive(ca1, Drive::Low, mcu.time_of_cycle(100));
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x02);
    assert!(mcu.cycles() > 100);
}

#[test]
fn ca1_with_pcr_bit_0_set_takes_the_rising_edge() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$01
            sta $600C
        wait:
            lda $600D
            beq wait
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    let ca1 = driver(&mut mcu, "VIA.CA1");
    mcu.drive(ca1, Drive::Low);
    mcu.schedule_drive(ca1, Drive::High, mcu.time_of_cycle(100));
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x02);
    assert!(mcu.cycles() > 100);
}

/// An access to ORA clears CA2's flag, except where CA2 is an independent
/// interrupt input. Table 2-5, note.
#[test]
fn an_independent_ca2s_flag_stays_after_a_read_of_ora() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$02
            sta $600C
        wait:
            lda $600D
            beq wait
            lda $6001
            lda $600D
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    drive_port(&mut mcu, "VIA.PA", 0);
    let ca2 = driver(&mut mcu, "VIA.CA2");
    mcu.drive(ca2, Drive::High);
    mcu.schedule_drive(ca2, Drive::Low, mcu.time_of_cycle(100));
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x01);
}

/// With PCR bit 4 clear, CB1's falling edge sets its flag, and a read of
/// ORB clears it. Tables 2-5 and 2-11.
#[test]
fn a_read_of_orb_clears_cb1s_flag() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda $600D
            beq reset
            sta $00
            lda $6000
            lda $600D
            sta $01
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    drive_port(&mut mcu, "VIA.PB", 0);
    let cb1 = driver(&mut mcu, "VIA.CB1");
    mcu.drive(cb1, Drive::High);
    mcu.schedule_drive(cb1, Drive::Low, mcu.time_of_cycle(100));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!((mcu.mem.peek(0x00), mcu.mem.peek(0x01)), (Some(0x10), Some(0x00)));
}

/// Register 15 reads port A as register 1 does. Table 2-1.
#[test]
fn register_15_reads_port_a() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda $600F
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    drive_port(&mut mcu, "VIA.PA", 0x69);
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x69);
}

/// Table 2-1 gives register 15 as ORA "except no Handshake", and table
/// 2-11 has an access to ORA clear CA1's flag. The datasheet does not say
/// whether an access to register 15 does, so one while the flag is set
/// faults. Unsettled on hardware.
#[test]
fn register_15_with_ca1s_flag_set_faults() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda $600D
            beq reset
            lda $600F
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    drive_port(&mut mcu, "VIA.PA", 0);
    let ca1 = driver(&mut mcu, "VIA.CA1");
    mcu.drive(ca1, Drive::High);
    mcu.schedule_drive(ca1, Drive::Low, mcu.time_of_cycle(100));
    let what = "an access to ORA without handshake while CA1's or CA2's flag is set";
    assert_eq!(mcu.run(10_000), Err(Fault::UnmodelledIn { peripheral: "VIA".to_owned(), what }));
}

/// PCR selects CA2 and CB2 as fixed low or high outputs. Table 2-5.
#[test]
fn pcr_drives_ca2_and_cb2_low_or_high() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$EC
            sta $600C
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((level(&mcu, "VIA.CA2"), level(&mcu, "VIA.CB2")), (Level::Low, Level::High));
}

// ---- input latching ----

/// Firmware that sets ACR from 0x0200, waits for CA1's or CB1's flag,
/// waits 200 cycles more, and stores IRA at 0x00 and IRB at 0x01.
fn latching(acr: u8) -> Board {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda $0200
            sta $600B
            lda #$0F
            sta $6002
            lda #$0A
            sta $6000
        wait:
            lda $600D
            beq wait
            ldx #40
        delay:
            dex
            bne delay
            lda $6001
            sta $00
            lda $6000
            sta $01
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    mcu.mem.debug_write(0x0200, Size::Byte, acr.into()).unwrap().unwrap();
    mcu
}

/// Drive the inputs of [`latching`]'s port B, PB4 to PB7, low.
fn drive_pb_inputs(mcu: &mut Board) {
    for bit in 4..8 {
        let driver = driver(mcu, &format!("VIA.PB{bit}"));
        mcu.drive(driver, Drive::Low);
    }
}

/// With ACR bit 0 set, IRA reads PA as it was at CA1's active edge.
/// Table 2-3.
#[test]
fn a_latched_ira_reads_pa_at_ca1s_active_edge() {
    let mut mcu = latching(0x01);
    let pa = port_drivers(&mut mcu, "VIA.PA", 0x5A);
    drive_pb_inputs(&mut mcu);
    let ca1 = driver(&mut mcu, "VIA.CA1");
    mcu.drive(ca1, Drive::High);
    mcu.schedule_drive(ca1, Drive::Low, mcu.time_of_cycle(100));
    let after = mcu.time_of_cycle(150);
    schedule_port(&mut mcu, pa, 0xFF, after);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x00), Some(0x5A));
}

/// With ACR bit 1 set, IRB reads the input pins of PB as they were at
/// CB1's active edge, and ORB for the outputs. Table 2-2.
#[test]
fn a_latched_irb_reads_pb_inputs_at_cb1s_active_edge() {
    let mut mcu = latching(0x02);
    port_drivers(&mut mcu, "VIA.PA", 0x00);
    // PB4 to PB7 are inputs, at 0xA0 at CB1's edge and 0x50 after it.
    for bit in 4..8 {
        let driver = driver(&mut mcu, &format!("VIA.PB{bit}"));
        let high = 0xA0 & 1 << bit != 0;
        mcu.drive(driver, if high { Drive::High } else { Drive::Low });
        let after = if high { Drive::Low } else { Drive::High };
        mcu.schedule_drive(driver, after, mcu.time_of_cycle(150));
    }
    let cb1 = driver(&mut mcu, "VIA.CB1");
    mcu.drive(cb1, Drive::High);
    mcu.schedule_drive(cb1, Drive::Low, mcu.time_of_cycle(100));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x01), Some(0xAA));
}

/// A read of IRA with latching on before CA1's first active edge reads
/// nothing latched.
#[test]
fn a_latched_ira_before_ca1s_first_edge_is_undefined() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$01
            sta $600B
            lda $6001
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    port_drivers(&mut mcu, "VIA.PA", 0x00);
    assert!(matches!(mcu.run(100), Err(Fault::Undefined { .. })));
}

/// Table 2-3 has a read of IRA with latching on give "the level of the PA
/// pin at the time of the last CA1 active transition". Section 2.1 says
/// that "once IRA has been read, it will appear transparent, reflecting the
/// current state of the PA bus pins until the next CA1 latching
/// transition". So a second read before the next edge faults.
// TODO: settle on hardware what a second read gives.
#[test]
fn a_second_read_of_a_latched_ira_before_the_next_edge_faults() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$01
            sta $600B
        wait:
            lda $600D
            beq wait
            lda $6001
            lda $6001
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    port_drivers(&mut mcu, "VIA.PA", 0x00);
    let ca1 = driver(&mut mcu, "VIA.CA1");
    mcu.drive(ca1, Drive::High);
    mcu.schedule_drive(ca1, Drive::Low, mcu.time_of_cycle(100));
    assert!(matches!(mcu.run(10_000), Err(Fault::UnmodelledIn { .. })));
}

/// Port data must be valid tIL, 62 ns at 5 V, before the active edge that
/// latches it. Table 4-4b and figure 4-7.
#[test]
fn port_data_that_changes_within_til_of_the_latching_edge_is_a_finding() {
    for (before, finding) in [(30_000, true), (100_000, false)] {
        let mut mcu = latching(0x01);
        let pa = port_drivers(&mut mcu, "VIA.PA", 0x00);
        drive_pb_inputs(&mut mcu);
        let ca1 = driver(&mut mcu, "VIA.CA1");
        mcu.drive(ca1, Drive::High);
        let edge = mcu.time_of_cycle(100);
        mcu.schedule_drive(ca1, Drive::Low, edge);
        mcu.schedule_drive(pa[3], Drive::High, Time::from_ps(edge.as_ps() - before));
        let result = mcu.run(10_000);
        if finding {
            assert!(
                matches!(&result, Err(Fault::Finding { kind: FindingKind::SetupTime, net, .. })
                    if net.as_deref() == Some("VIA.PA3")),
                "{result:?}"
            );
        } else {
            assert_eq!(result, Ok(Stop::Halted));
            assert_eq!(mcu.mem.peek(0x00), Some(0x08));
        }
    }
}

// ---- handshake and pulse outputs ----

/// Firmware that sets PCR from 0x0200, makes PA0 and PB0 outputs, writes
/// ORB in cycle W, which PB0 shows, and then accesses ORA: a read at W+4
/// with 0x0201 at 0, or a write at W+4 with 0x0201 at 1.
fn handshake(pcr: u8, write: bool) -> Board {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda $0200
            sta $600C
            lda #$01
            sta $6002
            sta $6003
            ldx $0201
            sta $6000
            bne write
            lda $6001
            stp
        write:
            sta $6001
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    mcu.mem.debug_write(0x0200, Size::Byte, pcr.into()).unwrap().unwrap();
    mcu.mem.debug_write(0x0201, Size::Byte, u32::from(write)).unwrap().unwrap();
    mcu
}

/// The cycle W in which the firmware of [`handshake`] wrote ORB.
fn orb_written(mcu: &Board) -> u64 {
    let pb0 = changes(mcu, "VIA.PB0");
    pb0.into_iter().find(|&(_, level)| level == Level::High).unwrap().0
}

/// Changes of a pin, in cycles after W.
type Changes = Vec<(u64, Level)>;

/// Run the firmware of [`handshake`] with an active edge on CA1 and CB1 at
/// cycle 200, and return W and the changes of CA2 and CB2 after it.
fn handshake_changes(mut mcu: Board) -> (u64, Changes, Changes) {
    for pin in ["VIA.CA1", "VIA.CB1"] {
        let driver = driver(&mut mcu, pin);
        mcu.drive(driver, Drive::High);
        mcu.schedule_drive(driver, Drive::Low, mcu.time_of_cycle(200));
    }
    run_to(&mut mcu, 300);
    let w = orb_written(&mcu);
    let after = |pin| changes(&mcu, pin).into_iter().filter(|&(cycle, _)| cycle > w);
    let ca2 = after("VIA.CA2").map(|(cycle, level)| (cycle - w, level)).collect();
    let cb2 = after("VIA.CB2").map(|(cycle, level)| (cycle - w, level)).collect();
    (w, ca2, cb2)
}

fn run_to(mcu: &mut Board, cycle: u64) {
    let time = mcu.time_of_cycle(cycle);
    mcu.run_to(time).unwrap();
}

/// In read handshake mode, PCR bits 1 to 3 at 100, CA2 falls at the end of
/// a read of ORA and rises at CA1's active edge. Figures 2-1 and 4-4. The
/// read is at W+6, so CA2 falls at W+7, and rises at cycle 200.
#[test]
fn a_read_of_ora_pulls_ca2_low_until_ca1s_active_edge() {
    let mut mcu = handshake(0x08, false);
    port_drivers(&mut mcu, "VIA.PA", 0x00);
    let (w, ca2, _) = handshake_changes(mcu);
    assert_eq!(ca2, [(7, Level::Low), (200 - w, Level::High)]);
}

/// In pulse mode, PCR bits 1 to 3 at 101, CA2 is low for a cycle after a
/// read of ORA. Figure 4-3.
#[test]
fn a_read_of_ora_pulses_ca2_low_for_a_cycle() {
    let mut mcu = handshake(0x0A, false);
    port_drivers(&mut mcu, "VIA.PA", 0x00);
    let (_, ca2, _) = handshake_changes(mcu);
    assert_eq!(ca2, [(7, Level::Low), (8, Level::High)]);
}

/// In write handshake mode CA2 falls after a write to ORA, figure 4-6,
/// and in pulse mode it is low for a cycle, figure 4-5. The write is at
/// W+7, so CA2 falls at W+8. The datasheet has it fall at the PHI2 rising
/// edge, half a cycle into W+8, and the model acts on whole cycles.
#[test]
fn a_write_to_ora_pulls_ca2_low_for_a_handshake_or_a_pulse() {
    let (w, ca2, _) = handshake_changes(handshake(0x08, true));
    assert_eq!(ca2, [(8, Level::Low), (200 - w, Level::High)]);
    let (_, ca2, _) = handshake_changes(handshake(0x0A, true));
    assert_eq!(ca2, [(8, Level::Low), (9, Level::High)]);
}

/// A write to ORB pulls CB2 low in handshake mode, PCR bits 5 to 7 at
/// 100, until CB1's active edge, and for a cycle in pulse mode, 101.
/// Figures 2-2, 4-5 and 4-6.
#[test]
fn a_write_to_orb_pulls_cb2_low_for_a_handshake_or_a_pulse() {
    let (w, _, cb2) = handshake_changes(handshake(0x80, true));
    assert_eq!(cb2, [(1, Level::Low), (200 - w, Level::High)]);
    let (_, _, cb2) = handshake_changes(handshake(0xA0, true));
    assert_eq!(cb2, [(1, Level::Low), (2, Level::High)]);
}

/// Register 15 is ORA "except no Handshake". Table 2-1.
#[test]
fn a_read_of_register_15_leaves_ca2_alone() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$08
            sta $600C
            lda $600F
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    port_drivers(&mut mcu, "VIA.PA", 0x00);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let levels: Vec<Level> = changes(&mcu, "VIA.CA2").into_iter().map(|(_, level)| level).collect();
    assert_eq!(levels, [Level::High], "driven high by the PCR, and nothing more");
}

// ---- T1 on PB7 and T2 on PB6 ----

/// Firmware that makes PB7 an output, sets ACR from 0x0200, and loads T1
/// with N = 10, writing T1C-H in cycle 32: reset takes cycles 0 to 6, and
/// the instructions before the STA 7 to 28.
fn t1_on_pb7(acr: u8) -> Board {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$80
            sta $6002
            lda $0200
            sta $600B
            lda #10
            sta $6004
            lda #0
            sta $6005
        loop:
            inc $00
            bra loop
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    mcu.mem.debug_write(0x0200, Size::Byte, acr.into()).unwrap().unwrap();
    mcu
}

/// With ACR7 set in one-shot mode, PB7 goes low after the write to T1C-H
/// and high again at the timeout, in cycle W+N+2. Section 2.6 and figure
/// 2-3. DDRB makes PB7 a low output in cycle 12, and ACR7 gives it to T1,
/// high, in cycle 20.
#[test]
fn t1_in_one_shot_mode_puts_a_negative_pulse_on_pb7() {
    let mut mcu = t1_on_pb7(0x80);
    assert_eq!(mcu.run(100), Ok(Stop::Deadline));
    assert_eq!(
        changes(&mcu, "VIA.PB7"),
        [(12, Level::Low), (20, Level::High), (33, Level::Low), (44, Level::High)]
    );
}

/// With ACR7 set in free-run mode, PB7 goes low after the write to T1C-H
/// and inverts at each timeout, every N+2 cycles. Section 2.7 and figure
/// 2-4.
#[test]
fn t1_in_free_run_mode_puts_a_square_wave_on_pb7() {
    let mut mcu = t1_on_pb7(0xC0);
    assert_eq!(mcu.run(100), Ok(Stop::Deadline));
    let pb7 = changes(&mcu, "VIA.PB7");
    let from = pb7.iter().position(|&change| change == (33, Level::Low)).unwrap();
    assert_eq!(
        pb7[from..],
        [
            (33, Level::Low),
            (44, Level::High),
            (56, Level::Low),
            (68, Level::High),
            (80, Level::Low),
            (92, Level::High)
        ]
    );
}

/// Without ACR7, T1 leaves PB7 to DDRB and ORB. Table 2-8.
#[test]
fn t1_without_acr7_leaves_pb7_alone() {
    let mut mcu = t1_on_pb7(0x40);
    assert_eq!(mcu.run(100), Ok(Stop::Deadline));
    assert_eq!(changes(&mcu, "VIA.PB7").last(), Some(&(12, Level::Low)));
}

/// With ACR7 set, bit 7 of IRB reads T1's output on PB7 rather than ORB7.
// TODO: table 2-2 has an output read ORB, and does not say what bit 7
// reads while T1 drives PB7. Unsettled on hardware.
#[test]
fn irb_bit_7_reads_t1s_output_on_pb7() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$80
            sta $6000
            sta $6002
            sta $600B
            lda #100
            sta $6004
            lda #0
            sta $6005
            lda $6000
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    for bit in 0..7 {
        let driver = driver(&mut mcu, &format!("VIA.PB{bit}"));
        mcu.drive(driver, Drive::Low);
    }
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x00);
}

/// T1's output on PB7 with DDRB7 clear faults, as the datasheet does not
/// say whether T1 then drives the pin, whichever of ACR and DDRB is written
/// last.
// TODO: settle on hardware whether ACR7 drives PB7 with DDRB7 clear.
#[test]
fn t1s_output_on_pb7_while_pb7_is_an_input_faults() {
    let unmodelled = Err(Fault::UnmodelledIn {
        peripheral: "VIA".to_owned(),
        what: "T1's output on PB7 while DDRB makes PB7 an input",
    });
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$80
            sta $600B
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), unmodelled);
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$80
            sta $6002
            sta $600B
            lda #0
            sta $6002
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), unmodelled);
}

/// Firmware that has T2 count 3 pulses on PB6, stores T2C-L at 0x00 right
/// after the load, waits for T2's flag, and stores T2C-L at 0x01.
fn t2_counting_pulses() -> Board {
    board(w65c02_asm!(
        r#"
        reset:
            lda #$20
            sta $600B
            lda #3
            sta $6008
            lda #0
            sta $6009
            lda $6008
            sta $00
        wait:
            lda #$20
            bit $600D
            beq wait
            lda $6008
            sta $01
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ))
}

/// Pulse a driver on PB6 low at each cycle of `falls` for `low` cycles.
fn pulse_pb6(mcu: &mut Board, falls: &[u64], low: u64) {
    let pb6 = driver(mcu, "VIA.PB6");
    mcu.drive(pb6, Drive::High);
    for &fall in falls {
        mcu.schedule_drive(pb6, Drive::Low, mcu.time_of_cycle(fall));
        mcu.schedule_drive(pb6, Drive::High, mcu.time_of_cycle(fall + low));
    }
}

/// With ACR5 set, T2 counts down with each negative pulse on PB6 from the
/// value written to T2C-H, and sets its flag when it reaches 0. Section
/// 2.10 and figure 2-5.
#[test]
fn t2_with_acr5_counts_pulses_on_pb6() {
    let mut mcu = t2_counting_pulses();
    pulse_pb6(&mut mcu, &[100, 110, 120], 5);
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!((mcu.mem.peek(0x00), mcu.mem.peek(0x01)), (Some(3), Some(0)));
    assert!(mcu.cycles() > 120);
}

/// T2 sets its flag only when it reaches 0. Section 2.10.
#[test]
fn t2_counting_pulses_sets_no_flag_before_it_reaches_0() {
    let mut mcu = t2_counting_pulses();
    pulse_pb6(&mut mcu, &[100, 110], 5);
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
}

/// A pulse on PB6 must be low for 2 cycles, tIPW, and high for 2 cycles
/// between pulses, tIPS. Table 4-4b and figure 4-11.
#[test]
fn a_pulse_on_pb6_shorter_than_2_cycles_is_a_finding() {
    let mut mcu = t2_counting_pulses();
    pulse_pb6(&mut mcu, &[100], 1);
    let result = mcu.run(1000);
    assert!(
        matches!(&result, Err(Fault::Finding { kind: FindingKind::PulseDuration, net, .. })
            if net.as_deref() == Some("VIA.PB6")),
        "{result:?}"
    );
    let mut mcu = t2_counting_pulses();
    pulse_pb6(&mut mcu, &[100, 103], 2);
    let result = mcu.run(1000);
    assert!(
        matches!(&result, Err(Fault::Finding { kind: FindingKind::PulseDuration, net, .. })
            if net.as_deref() == Some("VIA.PB6")),
        "{result:?}"
    );
}

/// T2 counting pulses on PB6 while DDRB makes PB6 an output faults, as
/// the datasheet does not describe it.
#[test]
fn counting_pulses_on_pb6_while_pb6_is_an_output_faults() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$40
            sta $6002
            lda #$20
            sta $600B
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(
        mcu.run(100),
        Err(Fault::UnmodelledIn {
            peripheral: "VIA".to_owned(),
            what: "counting pulses on PB6 while DDRB makes PB6 an output",
        })
    );
}

// ---- not modelled ----

/// The features not modelled fault, naming the W65C22.
#[test]
fn what_is_not_modelled_faults() {
    let unmodelled = |what| Err(Fault::UnmodelledIn { peripheral: "VIA".to_owned(), what });
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda $600A
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), unmodelled("the shift register"));

    // Table 2-7 has a read of T1L-H give T1's high counter byte, as a read
    // of T1C-H does, where the latch would be expected. Unsettled on
    // hardware.
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda $6007
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), unmodelled("a read of T1L-H"));
}

/// The model has the registers where table 2-1 puts them, and refuses a
/// description that has them elsewhere.
#[test]
fn a_description_with_the_registers_elsewhere_is_refused() {
    let mut description = sbc::sbc().unwrap().peripheral("VIA").unwrap().clone();
    let ifr = description.registers.iter_mut().find(|r| r.name == "IFR").unwrap();
    ifr.address = 0x600E;
    let mut nets = microsim_core::sim::net::Nets::new();
    let mut net = |name: &str| nets.add(name);
    let pins = crate::w65c22::Pins {
        pa: std::array::from_fn(|_| net("PA")),
        pb: std::array::from_fn(|_| net("PB")),
        control: std::array::from_fn(|_| net("C")),
        irqb: net("IRQB"),
    };
    let error = crate::w65c22::new(&description, pins, &mut nets).err().unwrap();
    assert_eq!(error, "VIA has no IFR at 0x600d");
}
