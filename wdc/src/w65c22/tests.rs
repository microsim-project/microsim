//! The W65C22 on the board of `sbc.toml`, at 0x6000, against the W65C22
//! datasheet of 2010-09-13, cited below as "the datasheet". Firmware runs
//! on the W65C02S, and the tests watch and drive the board's pins.
//!
//! The registers are at 0x6000 + RS, table 2-1: ORB 0, ORA 1, DDRB 2,
//! DDRA 3, T1C-L 4, T1C-H 5, T1L-L 6, T1L-H 7, T2C-L 8, T2C-H 9, SR A,
//! ACR B, PCR C, IFR D, IER E and ORA without handshake F.

use std::ops::{Deref, DerefMut};

use microsim_asm::w65c02_asm;
use microsim_core::chip::{Memory as _, Standalone};
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Element, Level};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, ComponentId, FindingKind, PeripheralFault};
use microsim_loader::ihex_parse;

use crate::tests::{in_u1, of_u1};
use crate::{Config, Processor, sbc};

const HZ: u64 = 1_000_000;

/// The board, with the component that the test's drivers belong to.
struct Board {
    mcu: Standalone<Processor>,
    bench: ComponentId,
}

impl Deref for Board {
    type Target = Standalone<Processor>;

    fn deref(&self) -> &Self::Target {
        &self.mcu
    }
}

impl DerefMut for Board {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.mcu
    }
}

/// The board with `hex` loaded.
fn board(hex: &str) -> Board {
    let mut mcu = Standalone::new(Config::new(sbc::sbc().unwrap(), HZ)).unwrap();
    mcu.load(&ihex_parse(hex).unwrap()).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    Board { mcu, bench }
}

/// A driver on the board's pin `pin`.
fn driver(mcu: &mut Board, pin: &str) -> DriverId {
    let net = mcu.pad(pin).unwrap();
    let bench = mcu.bench;
    mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER)
}

/// Drive the eight pins of `port`, such as `"VIA.PA"`, to `value`.
fn port_drive(mcu: &mut Board, port: &str, value: u8) {
    for bit in 0..8 {
        let driver = driver(mcu, &format!("{port}{bit}"));
        let high = value & 1 << bit != 0;
        mcu.drive(driver, if high { Drive::High } else { Drive::Low });
    }
}

fn level(mcu: &Board, pin: &str) -> Level {
    mcu.nets().level(mcu.pad(pin).unwrap())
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
    let history = mcu.nets().history(mcu.pad("IRQB").unwrap());
    let falls =
        history.windows(2).filter(|pair| pair[1].1 == Level::Low && pair[0].1 != Level::Low);
    falls.map(|pair| pair[1].0.as_ps() / (1_000_000_000_000 / HZ)).collect()
}

/// The cycles at which `pin` changed, and to what, after its first level.
fn changes(mcu: &Board, pin: &str) -> Vec<(u64, Level)> {
    let history = mcu.nets().history(mcu.pad(pin).unwrap());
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
fn port_schedule(mcu: &mut Board, drivers: [DriverId; 8], value: u8, time: Time) {
    for (bit, driver) in drivers.into_iter().enumerate() {
        let drive = if value & 1 << bit != 0 { Drive::High } else { Drive::Low };
        mcu.driver_schedule(driver, drive, time);
    }
}

// ---- ports ----

/// A 1 in DDRB makes a pin an output at its ORB bit, and a 0 an input.
///
/// The datasheet, table 2-4.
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
///
/// The datasheet, table 2-3.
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

/// IRA reads the pins.
///
/// The datasheet, table 2-3.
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
    port_drive(&mut mcu, "VIA.PA", 0x96);
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x96);
}

/// IRB reads ORB where a pin is an output, whatever its level, and the pin
/// where it is an input.
///
/// The datasheet, table 2-2.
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

/// An input that nothing drives is a finding, as it reads as noise on hardware.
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
    let Err(ComponentFault::Finding { kind, net, by, .. }) = mcu.run(100).map_err(of_u1) else {
        panic!("no finding")
    };
    assert_eq!(
        (kind, net.as_deref(), by),
        (FindingKind::FloatingInput, Some("VIA.PA0"), "the W65C22's IRA")
    );
}

/// The registers repeat through 0x6000 to 0x7FFF, as the board decodes A0 to A3
/// alone.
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

/// Reset clears the registers and makes every pin an input.
///
/// The datasheet, section 3.9.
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
    // The test bench clears the flag that tells the first run from the
    // second, as RAM holds no known value at power-on.
    mcu.mem.debug_write(0x00, Size::Byte, 0).unwrap().unwrap();
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(port(&mcu, "VIA.PB"), Some(0xFF));
    mcu.reset(Reset::External).unwrap();
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(port(&mcu, "VIA.PB"), None);
}

// ---- interrupt flags and enables ----

/// A write to IER with bit 7 set sets the enables of its 1s, and with bit 7
/// clear clears them.
///
/// IER reads with bit 7 set. The datasheet, table 2-12.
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

/// IFR bit 7 is set, and IRQB low, while a flag is set whose interrupt is
/// enabled.
///
/// A 1 written to IFR clears a flag. The datasheet, section 2.14.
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

/// Something else may pull the IRQB line low too without a short, as IRQB
/// reaches the core through the board's diode.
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
/// counts down at PHI2.
///
/// The datasheet, figure 2-3. The STA that writes T1C-H writes in its fourth
/// cycle, and the LDA after it reads in its fourth, at W+4.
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
///
/// The datasheet, figure 2-3. An IFR read at W+4 sees it for N = 2, and not for
/// N = 3.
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

/// Reading T1C-L clears T1's flag, and reading T1L-L does not.
///
/// The datasheet, tables 2-6 and 2-7.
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

/// A write to T1L-H clears T1's flag and loads only the latch, so the counter
/// goes on from where it was.
///
/// The datasheet, table 2-7.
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

/// A write to T1C-H before the low latch has been written is a fault, as it
/// loads the low latch into the counter.
///
/// The datasheet, section 2.6.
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
    assert!(
        matches!(mcu.run(100).map_err(of_u1), Err(ComponentFault::Peripheral { ref peripheral, fault: PeripheralFault::Undefined { .. } }) if peripheral == "VIA")
    );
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

/// In free-run mode T1 times out every N+2 cycles, the first time N+2 cycles
/// after the write to T1C-H.
///
/// The datasheet, figure 2-4. The STA writes T1C-H in cycle 35: reset takes
/// cycles 0 to 6, and the instructions before the STA 7 to 31.
#[test]
fn t1_in_free_run_mode_interrupts_every_n_plus_2_cycles() {
    let mut mcu = t1_interrupts(0x40);
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
    assert_eq!(irqb_falls(&mcu), [137, 239, 341, 443, 545, 647, 749, 851, 953]);
}

/// In one-shot mode T1 sets its flag once for each write to T1C-H.
///
/// The datasheet, section 2.6.
#[test]
fn t1_in_one_shot_mode_interrupts_once() {
    let mut mcu = t1_interrupts(0x00);
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(irqb_falls(&mcu), [137]);
}

/// The counters and latches hold nothing defined until firmware writes them.
///
/// The datasheet, section 3.9.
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
    assert!(
        matches!(mcu.run(100).map_err(of_u1), Err(ComponentFault::Peripheral { ref peripheral, fault: PeripheralFault::Undefined { .. } }) if peripheral == "VIA")
    );
}

// ---- T2 ----

/// T2 sets its flag once, in cycle W+N+2, and counts on through 0xFFFF.
///
/// Its counter reads N-3 at W+4, as T1's does. The datasheet, section 2.9 and
/// figure 2-3.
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

/// Reading T2C-L clears T2's flag.
///
/// The datasheet, table 2-9.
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

/// With PCR bit 0 clear, CA1's falling edge sets its flag, however short the
/// pulse, and a read of ORA clears it.
///
/// The datasheet, tables 2-5 and 2-11.
#[test]
fn ca1_sets_its_flag_on_its_active_edge() {
    let program = w65c02_asm!(
        r#"
        reset:
            lda $600D
            beq reset
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    );
    for pulse in [None, Some(Time::from_ns(10))] {
        let mut mcu = board(program);
        let ca1 = driver(&mut mcu, "VIA.CA1");
        mcu.drive(ca1, Drive::High);
        let at = mcu.time_of_cycle(100) + Time::from_ns(10);
        mcu.driver_schedule(ca1, Drive::Low, at);
        if let Some(pulse) = pulse {
            mcu.driver_schedule(ca1, Drive::High, at + pulse);
        }
        assert_eq!(run_and_peek(&mut mcu, 0x00), 0x02, "{pulse:?}");
        assert!(mcu.cycles() > 100);
    }
}

/// With PCR bit 0 set, CA1's rising edge sets its flag.
///
/// The datasheet, table 2-5: "1 = Positive Active Edge".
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
    let at = mcu.time_of_cycle(100);
    mcu.driver_schedule(ca1, Drive::High, at);
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x02);
    assert!(mcu.cycles() > 100);
}

/// An access to ORA clears CA2's flag, except where CA2 is an independent
/// interrupt input.
///
/// The datasheet, table 2-5 and its note.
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
    port_drive(&mut mcu, "VIA.PA", 0);
    let ca2 = driver(&mut mcu, "VIA.CA2");
    mcu.drive(ca2, Drive::High);
    let at = mcu.time_of_cycle(100);
    mcu.driver_schedule(ca2, Drive::Low, at);
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x01);
}

/// With PCR bit 4 clear, CB1's falling edge sets its flag, and a read of ORB
/// clears it.
///
/// The datasheet, tables 2-5 and 2-11.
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
    port_drive(&mut mcu, "VIA.PB", 0);
    let cb1 = driver(&mut mcu, "VIA.CB1");
    mcu.drive(cb1, Drive::High);
    let at = mcu.time_of_cycle(100);
    mcu.driver_schedule(cb1, Drive::Low, at);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!((mcu.mem.peek(0x00), mcu.mem.peek(0x01)), (Some(0x10), Some(0x00)));
}

/// Register 15 reads port A as register 1 does.
///
/// The datasheet, table 2-1.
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
    port_drive(&mut mcu, "VIA.PA", 0x69);
    assert_eq!(run_and_peek(&mut mcu, 0x00), 0x69);
}

/// An access to register 15 while CA1's flag is set faults.
///
/// Not settled: the datasheet's table 2-1 gives register 15 as ORA "except no
/// Handshake", and table 2-11 has an access to ORA clear CA1's flag. It does
/// not say whether an access to register 15 does. Unsettled on hardware.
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
    port_drive(&mut mcu, "VIA.PA", 0);
    let ca1 = driver(&mut mcu, "VIA.CA1");
    mcu.drive(ca1, Drive::High);
    let at = mcu.time_of_cycle(100);
    mcu.driver_schedule(ca1, Drive::Low, at);
    let what = "an access to ORA without handshake while CA1's or CA2's flag is set";
    assert_eq!(
        mcu.run(10_000),
        Err(in_u1(ComponentFault::Peripheral {
            peripheral: "VIA".to_owned(),
            fault: PeripheralFault::Unmodelled { what },
        }))
    );
}

/// PCR selects CA2 and CB2 as fixed low or high outputs.
///
/// The datasheet, table 2-5.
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
fn pb_inputs_drive(mcu: &mut Board) {
    for bit in 4..8 {
        let driver = driver(mcu, &format!("VIA.PB{bit}"));
        mcu.drive(driver, Drive::Low);
    }
}

/// With ACR bit 0 set, IRA reads PA as it was at CA1's active edge.
///
/// The datasheet, table 2-3.
#[test]
fn a_latched_ira_reads_pa_at_ca1s_active_edge() {
    let mut mcu = latching(0x01);
    let pa = port_drivers(&mut mcu, "VIA.PA", 0x5A);
    pb_inputs_drive(&mut mcu);
    let ca1 = driver(&mut mcu, "VIA.CA1");
    mcu.drive(ca1, Drive::High);
    let at = mcu.time_of_cycle(100);
    mcu.driver_schedule(ca1, Drive::Low, at);
    let after = mcu.time_of_cycle(150);
    port_schedule(&mut mcu, pa, 0xFF, after);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x00), Some(0x5A));
}

/// With ACR bit 1 set, IRB reads the input pins of PB as they were at CB1's
/// active edge, and ORB for the outputs.
///
/// The datasheet, table 2-2.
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
        let at = mcu.time_of_cycle(150);
        mcu.driver_schedule(driver, after, at);
    }
    let cb1 = driver(&mut mcu, "VIA.CB1");
    mcu.drive(cb1, Drive::High);
    let at = mcu.time_of_cycle(100);
    mcu.driver_schedule(cb1, Drive::Low, at);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x01), Some(0xAA));
}

/// A read of IRA with latching on before CA1's first active edge reads nothing
/// latched, which is a fault.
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
    assert!(
        matches!(mcu.run(100).map_err(of_u1), Err(ComponentFault::Peripheral { ref peripheral, fault: PeripheralFault::Undefined { .. } }) if peripheral == "VIA")
    );
}

/// A second read of a latched IRA before CA1's next active edge faults.
///
/// Not settled: the datasheet's table 2-3 has a read of IRA with latching on
/// give "the level of the PA pin at the time of the last CA1 active
/// transition". Section 2.1 says that "once IRA has been read, it will appear
/// transparent, reflecting the current state of the PA bus pins until the next
/// CA1 latching transition".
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
    let at = mcu.time_of_cycle(100);
    mcu.driver_schedule(ca1, Drive::Low, at);
    assert!(matches!(
        mcu.run(10_000).map_err(of_u1),
        Err(ComponentFault::Peripheral { fault: PeripheralFault::Unmodelled { .. }, .. })
    ));
}

/// Port data that changes within tIL, 62 ns at 5 V, before the active edge that
/// latches it is a finding.
///
/// The datasheet, table 4-4b and figure 4-7.
#[test]
fn port_data_that_changes_within_til_of_the_latching_edge_is_a_finding() {
    for (before, finding) in [(30_000, true), (100_000, false)] {
        let mut mcu = latching(0x01);
        let pa = port_drivers(&mut mcu, "VIA.PA", 0x00);
        pb_inputs_drive(&mut mcu);
        let ca1 = driver(&mut mcu, "VIA.CA1");
        mcu.drive(ca1, Drive::High);
        let edge = mcu.time_of_cycle(100);
        mcu.driver_schedule(ca1, Drive::Low, edge);
        mcu.driver_schedule(pa[3], Drive::High, Time::from_ps(edge.as_ps() - before));
        let result = mcu.run(10_000).map_err(of_u1);
        if finding {
            assert!(
                matches!(&result, Err(ComponentFault::Finding { kind: FindingKind::SetupTime, net, .. })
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
        let at = mcu.time_of_cycle(200);
        mcu.driver_schedule(driver, Drive::Low, at);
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
    mcu.advance_to(time).unwrap();
}

/// In read handshake mode, PCR bits 1 to 3 at 100, CA2 falls at the end of a
/// read of ORA and rises at CA1's active edge.
///
/// The datasheet, figures 2-1 and 4-4. The read is at W+6, so CA2 falls at W+7,
/// and rises at cycle 200.
#[test]
fn a_read_of_ora_pulls_ca2_low_until_ca1s_active_edge() {
    let mut mcu = handshake(0x08, false);
    port_drivers(&mut mcu, "VIA.PA", 0x00);
    let (w, ca2, _) = handshake_changes(mcu);
    assert_eq!(ca2, [(7, Level::Low), (200 - w, Level::High)]);
}

/// In pulse mode, PCR bits 1 to 3 at 101, CA2 is low for a cycle after a read
/// of ORA.
///
/// The datasheet, figure 4-3.
#[test]
fn a_read_of_ora_pulses_ca2_low_for_a_cycle() {
    let mut mcu = handshake(0x0A, false);
    port_drivers(&mut mcu, "VIA.PA", 0x00);
    let (_, ca2, _) = handshake_changes(mcu);
    assert_eq!(ca2, [(7, Level::Low), (8, Level::High)]);
}

/// CA2 falls after a write to ORA in write handshake mode, and is low for a
/// cycle in pulse mode.
///
/// The datasheet, figures 4-6 and 4-5. The write is at W+7, so CA2 falls at
/// W+8. The datasheet has it fall at the PHI2 rising edge, half a cycle into
/// W+8, and the model acts on whole cycles.
#[test]
fn a_write_to_ora_pulls_ca2_low_for_a_handshake_or_a_pulse() {
    let (w, ca2, _) = handshake_changes(handshake(0x08, true));
    assert_eq!(ca2, [(8, Level::Low), (200 - w, Level::High)]);
    let (_, ca2, _) = handshake_changes(handshake(0x0A, true));
    assert_eq!(ca2, [(8, Level::Low), (9, Level::High)]);
}

/// A write to ORB pulls CB2 low until CB1's active edge in handshake mode, PCR
/// bits 5 to 7 at 100, and for a cycle in pulse mode, 101.
///
/// The datasheet, figures 2-2, 4-5 and 4-6.
#[test]
fn a_write_to_orb_pulls_cb2_low_for_a_handshake_or_a_pulse() {
    let (w, _, cb2) = handshake_changes(handshake(0x80, true));
    assert_eq!(cb2, [(1, Level::Low), (200 - w, Level::High)]);
    let (_, _, cb2) = handshake_changes(handshake(0xA0, true));
    assert_eq!(cb2, [(1, Level::Low), (2, Level::High)]);
}

/// A read of register 15 leaves CA2 alone.
///
/// The datasheet, table 2-1: register 15 is ORA "except no Handshake".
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
            stz $00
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

/// With ACR7 set in one-shot mode, PB7 goes low after the write to T1C-H and
/// high again at the timeout, in cycle W+N+2.
///
/// The datasheet, section 2.6 and figure 2-3. DDRB makes PB7 a low output in
/// cycle 12, and ACR7 gives it to T1, high, in cycle 20.
#[test]
fn t1_in_one_shot_mode_puts_a_negative_pulse_on_pb7() {
    let mut mcu = t1_on_pb7(0x80);
    assert_eq!(mcu.run(100), Ok(Stop::Deadline));
    assert_eq!(
        changes(&mcu, "VIA.PB7"),
        [(12, Level::Low), (20, Level::High), (33, Level::Low), (44, Level::High)]
    );
}

/// With ACR7 set in free-run mode, PB7 goes low after the write to T1C-H and
/// inverts at each timeout, every N+2 cycles.
///
/// The datasheet, section 2.7 and figure 2-4.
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

/// Without ACR7, T1 leaves PB7 to DDRB and ORB.
///
/// The datasheet, table 2-8.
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
    let unmodelled = Err(in_u1(ComponentFault::Peripheral {
        peripheral: "VIA".to_owned(),
        fault: PeripheralFault::Unmodelled {
            what: "T1's output on PB7 while DDRB makes PB7 an input",
        },
    }));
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
        let at = mcu.time_of_cycle(fall);
        mcu.driver_schedule(pb6, Drive::Low, at);
        let at = mcu.time_of_cycle(fall + low);
        mcu.driver_schedule(pb6, Drive::High, at);
    }
}

/// With ACR5 set, T2 counts down with each negative pulse on PB6 from the value
/// written to T2C-H, and sets its flag when it reaches 0.
///
/// The datasheet, section 2.10 and figure 2-5.
#[test]
fn t2_with_acr5_counts_pulses_on_pb6() {
    let mut mcu = t2_counting_pulses();
    pulse_pb6(&mut mcu, &[100, 110, 120], 5);
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!((mcu.mem.peek(0x00), mcu.mem.peek(0x01)), (Some(3), Some(0)));
    assert!(mcu.cycles() > 120);
}

/// T2 counting pulses sets its flag only when it reaches 0.
///
/// The datasheet, section 2.10.
#[test]
fn t2_counting_pulses_sets_no_flag_before_it_reaches_0() {
    let mut mcu = t2_counting_pulses();
    pulse_pb6(&mut mcu, &[100, 110], 5);
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
}

/// A pulse on PB6 low for less than 2 cycles, tIPW, or high for less than 2
/// cycles between pulses, tIPS, is a finding.
///
/// The datasheet, table 4-4b and figure 4-11.
#[test]
fn a_pulse_on_pb6_shorter_than_2_cycles_is_a_finding() {
    let mut mcu = t2_counting_pulses();
    pulse_pb6(&mut mcu, &[100], 1);
    let result = mcu.run(1000).map_err(of_u1);
    assert!(
        matches!(&result, Err(ComponentFault::Finding { kind: FindingKind::PulseDuration, net, .. })
            if net.as_deref() == Some("VIA.PB6")),
        "{result:?}"
    );
    let mut mcu = t2_counting_pulses();
    pulse_pb6(&mut mcu, &[100, 103], 2);
    let result = mcu.run(1000).map_err(of_u1);
    assert!(
        matches!(&result, Err(ComponentFault::Finding { kind: FindingKind::PulseDuration, net, .. })
            if net.as_deref() == Some("VIA.PB6")),
        "{result:?}"
    );
}

/// T2 counting pulses on PB6 while DDRB makes PB6 an output faults, as the
/// datasheet does not describe it.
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
        Err(in_u1(ComponentFault::Peripheral {
            peripheral: "VIA".to_owned(),
            fault: PeripheralFault::Unmodelled {
                what: "counting pulses on PB6 while DDRB makes PB6 an output"
            },
        }))
    );
}

// ---- shift register ----

/// The cycles after `cycle` at which `pin` changed, and to what.
fn changes_after(mcu: &Board, pin: &str, cycle: u64) -> Vec<(u64, Level)> {
    changes(mcu, pin).into_iter().filter(|&(at, _)| at > cycle).collect()
}

/// Under PHI2, shifting out puts eight pulses on CB1 and the bits on CB2, bit 7
/// first, and the flag sets with the eighth rise.
///
/// The pulses are low for a cycle and high for a cycle, the first falling in
/// cycle W+2 after the write to SR in W. CB2 takes each bit in the cycle after
/// CB1 falls. The datasheet, sections 2.11 and 2.13.3, and figures 2-11 and
/// 4-8. The STA writes SR in cycle 24.
#[test]
fn shifting_out_under_phi2_puts_eight_pulses_on_cb1_and_the_bits_on_cb2() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$18
            sta $600B
            lda #$84
            sta $600E
            lda #$A5
            sta $600A
            stz $00
        loop:
            inc $00
            bra loop
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Deadline));
    let pulses: Vec<_> = (0..8)
        .flat_map(|pulse| [(26 + 2 * pulse, Level::Low), (27 + 2 * pulse, Level::High)])
        .collect();
    assert_eq!(changes_after(&mcu, "VIA.CB1", 24), pulses);
    // 0xA5 goes out as 1, 0, 1, 0, 0, 1, 0, 1.
    assert_eq!(
        changes_after(&mcu, "VIA.CB2", 24),
        [
            (27, Level::High),
            (29, Level::Low),
            (31, Level::High),
            (33, Level::Low),
            (37, Level::High),
            (39, Level::Low),
            (41, Level::High)
        ]
    );
    assert_eq!(irqb_falls(&mcu), [41]);
}

/// Data out is unknown from when the ACR selects a mode that shifts out to the
/// first bit.
///
/// The datasheet, figures 2-9 to 2-12. The STA writes the ACR in cycle 12.
#[test]
fn data_out_is_unknown_before_the_first_bit() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$18
            sta $600B
            stz $00
        loop:
            inc $00
            bra loop
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Deadline));
    assert_eq!(changes(&mcu, "VIA.CB2").last(), Some(&(12, Level::Unknown)));
    assert_eq!(level(&mcu, "VIA.CB1"), Level::High);
}

/// Under T2, CB1 changes every N+2 cycles, N being T2's low latch.
///
/// The first fall is in cycle W+N+2, as T2's timeout after a load in W. The
/// datasheet, section 2.12.2 and figure 2-10.
// TODO: figure 2-6 has the first fall half a cycle into W+N+1, and figure
// 2-10 half a cycle into W+N+3. Unsettled on hardware.
#[test]
fn shifting_out_under_t2_changes_cb1_every_n_plus_2_cycles() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #3
            sta $6008
            lda #$14
            sta $600B
            lda #$84
            sta $600E
            lda #$A5
            sta $600A
            stz $00
        loop:
            inc $00
            bra loop
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(200), Ok(Stop::Deadline));
    // The STA writes SR in cycle 30.
    let pulses: Vec<_> = (0..8)
        .flat_map(|pulse| [(35 + 10 * pulse, Level::Low), (40 + 10 * pulse, Level::High)])
        .collect();
    assert_eq!(changes_after(&mcu, "VIA.CB1", 30), pulses);
    assert_eq!(changes_after(&mcu, "VIA.CB2", 30)[..2], [(36, Level::High), (46, Level::Low)]);
    assert_eq!(irqb_falls(&mcu), [110]);
}

/// In mode 100, the bits go out again and again, and the flag never sets.
///
/// The datasheet, section 2.13.1 and figure 2-9.
#[test]
fn shifting_out_freely_under_t2_repeats_the_bits_and_sets_no_flag() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #0
            sta $6008
            lda #$10
            sta $600B
            lda #$84
            sta $600E
            lda #$80
            sta $600A
            stz $00
        loop:
            inc $00
            bra loop
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(200), Ok(Stop::Deadline));
    // The STA writes SR in cycle 30, and CB1 falls every 4 cycles from 32:
    // bit 7 goes out in cycles 33, 65, 97 and so on.
    let cb2 = changes_after(&mcu, "VIA.CB2", 30);
    assert_eq!(
        cb2[..6],
        [
            (33, Level::High),
            (37, Level::Low),
            (65, Level::High),
            (69, Level::Low),
            (97, Level::High),
            (101, Level::Low)
        ]
    );
    assert_eq!(irqb_falls(&mcu), []);
}

/// Firmware that shifts in under PHI2 from a write to SR in cycle 18,
/// waits for the flag, and stores SR at 0x00.
fn shifting_in_under_phi2() -> Board {
    board(w65c02_asm!(
        r#"
        reset:
            lda #$08
            sta $600B
            lda #0
            sta $600A
        wait:
            lda #$04
            bit $600D
            beq wait
            lda $600A
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ))
}

/// Drive CB2 with the bits of `value`, bit 7 first, each from cycle
/// `first` + 2 times its place, offset by `offset` ps.
fn cb2_bits_drive(mcu: &mut Board, value: u8, first: u64, offset: i64) {
    let cb2 = driver(mcu, "VIA.CB2");
    mcu.drive(cb2, Drive::Low);
    for bit in 0..8 {
        let high = value & 0x80 >> bit != 0;
        let time = mcu.time_of_cycle(first + 2 * bit);
        let time = Time::from_ps(time.as_ps().strict_add_signed(offset));
        mcu.driver_schedule(cb2, if high { Drive::High } else { Drive::Low }, time);
    }
}

/// Shifting in under PHI2, CB2 is sampled at PHI2's rising edge in the cycle
/// after each rise of CB1, and the flag sets after eight bits.
///
/// The bits enter at bit 0 and move up. The datasheet, sections 2.11 and
/// 2.12.3, and figures 2-7 and 4-9. CB1 rises in cycles 21, 23 and so on, and
/// the bits change there.
#[test]
fn shifting_in_under_phi2_samples_cb2_after_each_rise_of_cb1() {
    let mut mcu = shifting_in_under_phi2();
    cb2_bits_drive(&mut mcu, 0xC3, 21, 0);
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x00), Some(0xC3));
}

/// Data in that changes within tSR2, 105 ns at 5 V, before the PHI2 rising edge
/// that samples it is a finding.
///
/// The datasheet, table 4-4b and figure 4-9. The first bit is sampled halfway
/// through cycle 22.
#[test]
fn data_in_that_changes_within_tsr2_of_its_sample_is_a_finding() {
    let mut mcu = shifting_in_under_phi2();
    // 450 ns into cycle 22 is 50 ns before the sample.
    cb2_bits_drive(&mut mcu, 0xFF, 22, 450_000);
    let result = mcu.run(1000).map_err(of_u1);
    assert!(
        matches!(&result, Err(ComponentFault::Finding { kind: FindingKind::SetupTime, net, .. })
            if net.as_deref() == Some("VIA.CB2")),
        "{result:?}"
    );
}

/// Pulse a driver on CB1 low at each cycle of `falls` for `low` cycles.
fn pulse_cb1(mcu: &mut Board, falls: impl IntoIterator<Item = u64>, low: u64) {
    let cb1 = driver(mcu, "VIA.CB1");
    mcu.drive(cb1, Drive::High);
    for fall in falls {
        let at = mcu.time_of_cycle(fall);
        mcu.driver_schedule(cb1, Drive::Low, at);
        let at = mcu.time_of_cycle(fall + low);
        mcu.driver_schedule(cb1, Drive::High, at);
    }
}

/// Firmware that shifts in under CB1, waits for the flag, and stores SR
/// at 0x00.
fn shifting_in_under_cb1() -> Board {
    board(w65c02_asm!(
        r#"
        reset:
            lda #$0C
            sta $600B
        wait:
            lda #$04
            bit $600D
            beq wait
            lda $600A
            sta $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ))
}

/// Under CB1 from outside, a bit shifts in after each rise of CB1, and the flag
/// sets after eight.
///
/// The datasheet, section 2.12.4 and figure 2-8.
#[test]
fn shifting_in_under_cb1_takes_a_bit_at_each_rise() {
    let mut mcu = shifting_in_under_cb1();
    pulse_cb1(&mut mcu, (0..8).map(|pulse| 100 + 10 * pulse), 5);
    let cb2 = driver(&mut mcu, "VIA.CB2");
    mcu.drive(cb2, Drive::Low);
    for bit in 0..8 {
        let high = 0x5A_u8 & 0x80 >> bit != 0;
        let time = mcu.time_of_cycle(100 + 10 * bit);
        mcu.driver_schedule(cb2, if high { Drive::High } else { Drive::Low }, time);
    }
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x00), Some(0x5A));
}

/// A shift clock from outside low for less than 2 cycles, tICW, or high for
/// less than 2 cycles between pulses, tICS, is a finding.
///
/// The datasheet, table 4-4b and figure 4-10.
#[test]
fn a_shift_clock_pulse_shorter_than_2_cycles_is_a_finding() {
    let mut mcu = shifting_in_under_cb1();
    let cb2 = driver(&mut mcu, "VIA.CB2");
    mcu.drive(cb2, Drive::Low);
    pulse_cb1(&mut mcu, [100], 1);
    let result = mcu.run(1000).map_err(of_u1);
    assert!(
        matches!(&result, Err(ComponentFault::Finding { kind: FindingKind::PulseDuration, net, .. })
            if net.as_deref() == Some("VIA.CB1")),
        "{result:?}"
    );
}

/// Under CB1 from outside, CB2 takes the next bit at the first PHI2 falling
/// edge after CB1 falls, and the flag sets with the eighth bit, while CB1 is
/// still low.
///
/// The datasheet, section 2.13.4 and figures 2-12 and 4-8. CB1 falls with PHI2
/// in cycles 100, 110 and so on, and CB2 changes in the cycles after.
#[test]
fn shifting_out_under_cb1_gives_a_bit_after_each_fall() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$1C
            sta $600B
            lda #$84
            sta $600E
            lda #$81
            sta $600A
            stz $00
        loop:
            inc $00
            bra loop
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    pulse_cb1(&mut mcu, (0..8).map(|pulse| 100 + 10 * pulse), 5);
    assert_eq!(mcu.run(300), Ok(Stop::Deadline));
    assert_eq!(
        changes_after(&mcu, "VIA.CB2", 24),
        [(101, Level::High), (111, Level::Low), (171, Level::High)]
    );
    assert_eq!(irqb_falls(&mcu), [171]);
}

/// With the shift register disabled, SR reads back what was written, and the
/// flag stays low.
///
/// The datasheet, section 2.12.1.
#[test]
fn a_disabled_shift_register_holds_its_value() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$3C
            sta $600A
            lda $600A
            sta $00
            lda $600D
            sta $01
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.mem.peek(0x00), mcu.mem.peek(0x01)), (Some(0x3C), Some(0x00)));
}

/// The shift register holds nothing defined until written or shifted full.
///
/// The datasheet, section 3.9.
#[test]
fn reading_the_shift_register_before_it_is_full_is_undefined() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda $600A
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert!(
        matches!(mcu.run(100).map_err(of_u1), Err(ComponentFault::Peripheral { ref peripheral, fault: PeripheralFault::Undefined { .. } }) if peripheral == "VIA")
    );
}

/// What the datasheet does not say of the shift register faults.
///
/// That is CB1's and CB2's interrupts or PB's latching while it has the lines,
/// an access to SR while the W65C22's clock shifts, and T2 while it sets the
/// rate.
#[test]
fn what_the_shift_register_does_not_describe_faults() {
    let unmodelled = |what| {
        Err(in_u1(ComponentFault::Peripheral {
            peripheral: "VIA".to_owned(),
            fault: PeripheralFault::Unmodelled { what },
        }))
    };
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$18
            sta $600B
            lda #$90
            sta $600E
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(
        mcu.run(100),
        unmodelled("CB1's or CB2's interrupt while the shift register has them")
    );
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$1A
            sta $600B
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), unmodelled("latching PB while the shift register has CB1"));
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$18
            sta $600B
            sta $600A
            sta $600A
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), unmodelled("an access to the shift register while it shifts"));
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$14
            sta $600B
            sta $6009
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), unmodelled("T2 while it times the shift register"));
}

// ---- not modelled ----

/// The features not modelled fault, naming the W65C22.
#[test]
fn what_is_not_modelled_faults() {
    let unmodelled = |what| {
        Err(in_u1(ComponentFault::Peripheral {
            peripheral: "VIA".to_owned(),
            fault: PeripheralFault::Unmodelled { what },
        }))
    };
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

/// A description that has the registers somewhere else than the model is
/// refused.
///
/// The model has them where the datasheet's table 2-1 puts them.
#[test]
fn a_description_with_the_registers_elsewhere_is_refused() {
    let mut description = sbc::sbc().unwrap().peripheral("VIA").unwrap().clone();
    let ifr = description.registers.iter_mut().find(|r| r.name == "IFR").unwrap();
    ifr.address = 0x600E;
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let u1 = sim.component_add("U1", Some("W65C22"));
    sim.rails_set(u1, rails);
    let mut net = |name: &str| sim.net_add(name);
    let pins = crate::w65c22::Pins {
        pa: std::array::from_fn(|_| net("PA")),
        pb: std::array::from_fn(|_| net("PB")),
        control: std::array::from_fn(|_| net("C")),
        irqb: net("IRQB"),
    };
    let error = crate::w65c22::new(&description, pins, sim.nets_mut(), u1).err().unwrap();
    assert_eq!(error, "VIA has no IFR at 0x600d");
}

// ---- the outputs' resistances ----

/// The volts of `pin` with 1 kΩ to VCC, or to GND if `to_gnd`, at 5 V.
fn loaded(mcu: &mut Board, pin: &str, to_gnd: bool) -> f64 {
    let (net, rails) = (mcu.pad(pin).unwrap(), mcu.rails);
    mcu.sim.source_add(rails.vcc, rails.gnd, 5.0);
    let ends = [net, if to_gnd { rails.gnd } else { rails.vcc }];
    let resistance = Resistance::from_ohms(1_000);
    let mut r1 = mcu.sim.component_build("R1", None);
    r1.element_add(Element::Resistor { ends, resistance });
    let end = mcu.time_of_cycle(100);
    mcu.advance_to(end).unwrap();
    mcu.sim.voltage(net, rails.gnd).unwrap()
}

/// Table 4-2b: at least 3.2 mA at 0.4 V from either rail with 5 V, which is
/// 125 Ω.
#[test]
fn a_loaded_pin_is_off_its_rail_as_far_as_the_datasheet_allows() {
    let hex = w65c02_asm!(
        r#"
        reset:
            lda #$01
            sta $6000
            lda #$03
            sta $6002
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    );
    assert!((loaded(&mut board(hex), "VIA.PB0", true) - 5.0 * 1000.0 / 1125.0).abs() < 1e-6);
    assert!((loaded(&mut board(hex), "VIA.PB1", false) - 5.0 * 125.0 / 1125.0).abs() < 1e-6);
}

/// Table 4-2b: 1.6 mA and 0.35 mA with 3.3 V, 1.6 mA and 0.3 mA with 3.0 V,
/// 1.0 mA and 0.2 mA with 2.5 V, and 0.5 mA and 0.1 mA with 1.8 V.
#[test]
fn the_outputs_are_weaker_at_a_lower_supply() {
    let ohms = [5.0, 3.3, 2.9, 2.5, 1.8].map(|vdd| {
        let output = crate::w65c22::outputs().at(vdd);
        (output.low.round(), output.high.round())
    });
    let expected =
        [(125.0, 125.0), (250.0, 1143.0), (250.0, 1333.0), (400.0, 2000.0), (800.0, 4000.0)];
    assert_eq!(ohms, expected);
}
