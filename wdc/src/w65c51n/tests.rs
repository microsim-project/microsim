//! The W65C51N on the board of `sbc.toml`, at 0x4000, against the W65C51N
//! datasheet of 2024-03-18, cited below as "the datasheet". Firmware runs
//! on the W65C02S, and the tests watch and drive the board's pins.
//!
//! The registers are at 0x4000 + RS, table 1: the data registers 0, the
//! status register 1, the command register 2 and the control register 3.
//! The board runs PHI2 at 1 MHz, and the crystal on XTLI at 1.8432 MHz,
//! whose edge 0 is PHI2's.

use microsim_asm::w65c02_asm;
use microsim_core::chip::{Memory as _, Standalone};
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{
    Crystal, Drive, DriverId, Electrical, Element, Level, NetId, Square,
};
use microsim_core::sim::{Clock, Time};
use microsim_core::units::{Capacitance, Frequency, Resistance};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};
use microsim_loader::ihex_parse;

use crate::tests::of_u1;
use crate::{Config, Processor, sbc};

const HZ: u64 = 1_000_000;
const XTLI: u64 = 1_843_200;

type Board = Standalone<Processor>;

/// The board with `hex` loaded, and `ram` written at 0x0200 on.
fn board(hex: &str, ram: &[u8]) -> Board {
    let mut mcu: Board = Standalone::new(Config::new(sbc::sbc().unwrap(), HZ)).unwrap();
    mcu.load(&ihex_parse(hex).unwrap()).unwrap();
    for (offset, &byte) in ram.iter().enumerate() {
        let addr = 0x0200 + offset as u32;
        mcu.mem.debug_write(addr, Size::Byte, byte.into()).unwrap().unwrap();
    }
    mcu
}

/// Run until `cycle`, whatever the core does.
fn run_to(mcu: &mut Board, cycle: u64) -> Result<(), ComponentFault> {
    let time = mcu.time_of_cycle(cycle);
    mcu.advance_to(time).map(drop).map_err(of_u1)
}

fn level(mcu: &Board, pin: &str) -> Level {
    mcu.nets().level(mcu.pad(pin).unwrap())
}

fn peek(mcu: &Board, addr: u16) -> u8 {
    mcu.mem.peek(addr).unwrap()
}

/// The times at which `pin` changed, and to what.
fn edges(mcu: &Board, pin: &str) -> Vec<(Time, Level)> {
    mcu.nets().history(mcu.pad(pin).unwrap()).to_vec()
}

/// The crystal on XTLI.
fn crystal() -> Clock {
    Clock::new(XTLI)
}

/// The crystal's edge at `time`, which has to be one.
fn crystal_edge(time: Time) -> u64 {
    let edge = crystal().edge_at_or_after(time);
    assert_eq!(crystal().time_of_edge(edge), time, "{time:?} is an edge of the crystal");
    edge
}

/// The time `crystal` cycles of XTLI after its edge at `time`.
fn after_crystal(time: Time, crystal: u64) -> Time {
    self::crystal().time_of_edge(crystal_edge(time) + crystal)
}

/// Put `bits` on RxD from `cycle`, each `1 / baud` long, and then leave
/// RxD to the board's pull-up.
fn put_on_rxd(mcu: &mut Board, cycle: u64, baud: u64, bits: &[bool]) {
    let net = mcu.pad("ACIA.RxD").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    let start = mcu.time_of_cycle(cycle).as_ps();
    let at = |bit: usize| Time::from_ps(start + bit as u64 * 1_000_000_000_000 / baud);
    for (bit, &high) in bits.iter().enumerate() {
        mcu.driver_schedule(driver, if high { Drive::High } else { Drive::Low }, at(bit));
    }
    mcu.driver_schedule(driver, Drive::HighZ, at(bits.len()));
}

/// A frame of 8 data bits and a stop bit, as levels from the start bit on.
fn frame(byte: u8) -> Vec<bool> {
    let mut bits = vec![false];
    bits.extend((0..8).map(|bit| byte & 1 << bit != 0));
    bits.push(true);
    bits
}

// ---- the crystal ----

/// The board without a crystal, with nets for one on XTLI and XTLO.
fn board_without_crystal() -> Board {
    let (before, after) = sbc::SBC.split_once("clock = 1_843_200\n").unwrap();
    let description = sbc::board(&format!("{before}{after}")).unwrap();
    let mut mcu: Board = Standalone::new(Config::new(description, HZ)).unwrap();
    mcu.load(&ihex_parse(SENDS_A_BYTE).unwrap()).unwrap();
    mcu
}

/// Place `element` as the component `reference`.
fn place(mcu: &mut Board, reference: &str, element: Element) {
    mcu.sim.component_build(reference, None).element_add(element);
}

/// The nets of XTLI and XTLO.
fn xtl(mcu: &Board) -> [NetId; 2] {
    ["ACIA.XTLI", "ACIA.XTLO"].map(|pin| mcu.pad(pin).unwrap())
}

/// A crystal of `hz` between XTLI and XTLO.
fn crystal_place(mcu: &mut Board, hz: u64) {
    let (ends, crystal) = (xtl(mcu), Crystal::new(Frequency::from_hz(hz)));
    place(mcu, "Y1", Element::Crystal { ends, crystal });
}

/// The capacitor of figure 4a, 30 pF from XTLI to ground.
fn capacitor_place(mcu: &mut Board) {
    let ends = [xtl(mcu)[0], mcu.rails.gnd];
    let capacitance = Capacitance::from_pf(30);
    place(mcu, "C1", Element::Capacitor { ends, capacitance });
}

/// The fault that keeps the board from running.
fn start_fault(mcu: &mut Board) -> String {
    let fault = mcu.run(100).unwrap_err().to_string();
    assert_eq!(mcu.cycles(), 0);
    fault
}

/// Figure 4a has the crystal with a resistor of 1 MΩ across it and a capacitor
/// of 30 pF at XTLI. "Test and Crystal Specifications" has it of 1.8432 MHz.
/// The board's own crystal and one placed after the board time the same bits.
#[test]
fn the_baud_rate_comes_from_the_crystal_between_xtli_and_xtlo() {
    let mut own = board(SENDS_A_BYTE, &[]);
    let mut placed = board_without_crystal();
    let ends = xtl(&placed);
    crystal_place(&mut placed, XTLI);
    let resistance = Resistance::from_ohms(1_000_000);
    place(&mut placed, "R1", Element::Resistor { ends, resistance });
    capacitor_place(&mut placed);
    for mcu in [&mut own, &mut placed] {
        run_to(mcu, 2_000).unwrap();
    }
    let sent = edges(&placed, "ACIA.TxD");
    assert_eq!(sent, edges(&own, "ACIA.TxD"));
    let (start, _) = sent.iter().copied().find(|&(_, level)| level == Level::Low).unwrap();
    // Bit 7 of 0xA5 is high, as the stop bit after it is.
    assert_eq!(sent.last(), Some(&(after_crystal(start, 8 * 96), Level::High)));
}

#[test]
fn the_board_does_not_run_without_the_crystal() {
    assert_eq!(
        start_fault(&mut board_without_crystal()),
        "U1 (W65C02S-SBC): ACIA: running without a crystal on XTLI and XTLO or a clock on XTLI, \
         which the datasheet leaves undefined"
    );
}

/// Figure 4a has a capacitor at XTLI only.
#[test]
fn a_crystal_without_the_capacitor_at_xtli_is_a_finding() {
    let mut mcu = board_without_crystal();
    crystal_place(&mut mcu, XTLI);
    let fault = start_fault(&mut mcu);
    let what = "the crystal oscillator started without a load capacitor on ACIA.XTLI";
    assert!(fault.contains(what), "{fault}");
}

/// "Test and Crystal Specifications": the crystal's frequency is 1.8432 MHz.
#[test]
fn a_crystal_of_another_frequency_is_a_fault() {
    let mut mcu = board_without_crystal();
    crystal_place(&mut mcu, 2_000_000);
    let fault = start_fault(&mut mcu);
    assert!(
        fault.contains("Y1 on the board, a crystal other than one of 1.8432 MHz on XTLI and XTLO"),
        "{fault}"
    );
}

// ---- a clock on XTLI ----

/// The board without a crystal, and a driver on XTLI, by X1.
fn board_with_driver() -> (Board, DriverId) {
    let mut mcu = board_without_crystal();
    let (xtli, rails) = (xtl(&mcu)[0], mcu.rails);
    let driver =
        mcu.sim.component_build("X1", None).on(rails).driver_add(xtli, Electrical::PLACEHOLDER);
    (mcu, driver)
}

/// A clock of `hz` that rises at `from`.
fn clock(hz: u64, from: Time) -> Drive {
    Drive::Clock(Square::new(Frequency::from_hz(hz), from))
}

/// The board on a clock of `hz` on XTLI that rises at 0 s.
fn board_on_clock(hz: u64) -> Board {
    let (mut mcu, driver) = board_with_driver();
    mcu.drive(driver, clock(hz, Time::ZERO));
    mcu
}

/// "Crystal Pins (XTLI, XTLO)" and figure 4b: "an externally generated clock
/// can drive the XTLI pin".
#[test]
fn a_clock_on_xtli_times_the_bits_as_a_crystal_does() {
    let (mut own, mut driven) = (board(SENDS_A_BYTE, &[]), board_on_clock(XTLI));
    for mcu in [&mut own, &mut driven] {
        run_to(mcu, 2_000).unwrap();
    }
    assert_eq!(edges(&driven, "ACIA.TxD"), edges(&own, "ACIA.TxD"));
}

/// Table 3: "The baud rate with external clocking is: Baud Rate = 1 / (16 x
/// tCCY)", divided by 6 at the control register's 0x1F. TxD changes at the
/// clock's rising edges, 625 ns apart, and not at PHI2's.
#[test]
fn the_baud_rate_follows_the_frequency_and_the_edges_of_the_clock() {
    let ns = Time::from_ns;
    let mut mcu = board_on_clock(1_600_000);
    run_to(&mut mcu, 2_000).unwrap();
    let sent = edges(&mcu, "ACIA.TxD");
    let start = sent.iter().position(|&(_, level)| level == Level::Low).unwrap();
    assert_eq!(sent[start].0.as_ps() % ns(625).as_ps(), 0);
    // Bit 0 of 0xA5 is high, and bit 1 low.
    assert_eq!(sent[start + 1].0 - sent[start].0, ns(96 * 625));
    assert_eq!(sent[start + 2].0 - sent[start + 1].0, ns(96 * 625));
}

/// The W65C02S would run on hardware, as its clock is PHI2, and the W65C51N not
/// send. So this is a fault that cannot be allowed as a finding.
#[test]
fn a_driver_on_xtli_without_a_clock_is_a_fault() {
    let (mut mcu, driver) = board_with_driver();
    mcu.drive(driver, Drive::Low);
    mcu.sim.allow(FindingKind::NoClock);
    for _ in 0..2 {
        assert_eq!(
            start_fault(&mut mcu),
            "U1 (W65C02S-SBC): ACIA: running without a crystal on XTLI and XTLO or a clock on \
             XTLI, which the datasheet leaves undefined"
        );
    }
    assert_eq!(mcu.sim.findings().len(), 0);
}

/// "... in which case the XTLO pin must float."
#[test]
fn a_clock_on_xtli_with_xtlo_connected_is_a_fault() {
    let mut mcu = board_on_clock(XTLI);
    let ends = [xtl(&mcu)[1], mcu.rails.gnd];
    place(&mut mcu, "C1", Element::Capacitor { ends, capacitance: Capacitance::from_pf(30) });
    assert_eq!(
        start_fault(&mut mcu),
        "U1 (W65C02S-SBC): ACIA: a clock on XTLI with XTLO connected, which the datasheet leaves \
         undefined"
    );
}

/// Table 3: tCCY is at least 400 ns.
#[test]
fn a_clock_on_xtli_above_2_5_mhz_is_a_fault() {
    assert_eq!(run_to(&mut board_on_clock(2_500_000), 100), Ok(()));
    let fault = start_fault(&mut board_on_clock(2_500_001));
    assert!(fault.contains("a clock on XTLI above 2.5 MHz, whose period is below tCCY"), "{fault}");
}

#[test]
fn a_clock_on_xtli_that_changes_is_a_fault() {
    for to in [Drive::Low, clock(2_000_000, Time::from_us(10))] {
        let (mut mcu, driver) = board_with_driver();
        mcu.drive(driver, clock(XTLI, Time::ZERO));
        mcu.driver_schedule(driver, to, Time::from_us(10));
        run_to(&mut mcu, 9).unwrap();
        let fault = PeripheralFault::Unmodelled { what: "a change of the clock on XTLI" };
        let fault = ComponentFault::Peripheral { peripheral: "ACIA".into(), fault };
        assert_eq!(run_to(&mut mcu, 100), Err(fault));
    }
}

// ---- sending ----

/// Firmware that sends 0xA5 at 19,200 baud.
const SENDS_A_BYTE: &str = w65c02_asm!(
    r#"
            reset:
                lda #$1F
                sta $4003
                lda #$0B
                sta $4002
                lda #$A5
                sta $4000
                stp
            .segment "VECTORS"
                .word reset, reset, reset
            "#
);

/// TxD sends the start bit, the data bits from bit 0 on, and the stop bit, each
/// 16 cycles of the baud rate generator long.
///
/// The datasheet, "Transmit Data (TxD)" and "Selected Baud Rate". At 19,200
/// baud, the control register's 0x1F, the generator divides XTLI/16 by 6, so a
/// bit is 96 cycles of XTLI.
#[test]
fn a_byte_goes_out_from_bit_0_between_a_start_and_a_stop_bit() {
    let mut mcu = board(SENDS_A_BYTE, &[]);
    run_to(&mut mcu, 2_000).unwrap();
    let edges = edges(&mcu, "ACIA.TxD");
    let (start, _) = edges.iter().copied().find(|&(_, level)| level == Level::Low).unwrap();
    // 0xA5 from bit 0: 1, 0, 1, 0, 0, 1, 0, 1, after the start bit.
    let levels = [false, true, false, true, false, false, true, false, true, true];
    let mut expected = Vec::new();
    for (bit, &high) in levels.iter().enumerate() {
        if bit == 0 || high != levels[bit - 1] {
            let level = if high { Level::High } else { Level::Low };
            expected.push((after_crystal(start, bit as u64 * 96), level));
        }
    }
    let sent: Vec<_> = edges.into_iter().filter(|&(time, _)| time >= start).collect();
    assert_eq!(sent, expected);
}

/// The control register's bits 0 to 3 select the baud rate.
///
/// A byte of 0 keeps TxD low for the start bit and 8 data bits. The datasheet,
/// "Selected Baud Rate".
#[test]
fn the_control_register_selects_the_baud_rate() {
    let rates = [
        115_200.0, 50.0, 75.0, 109.92, 134.58, 150.0, 300.0, 600.0, 1200.0, 1800.0, 2400.0, 3600.0,
        4800.0, 7200.0, 9600.0, 19_200.0,
    ];
    for (select, rate) in rates.into_iter().enumerate() {
        let mut mcu = board(
            w65c02_asm!(
                r#"
                reset:
                    lda $0200
                    sta $4003
                    lda #0
                    sta $4000
                    stp
                .segment "VECTORS"
                    .word reset, reset, reset
                "#
            ),
            &[0x10 | select as u8],
        );
        let low = 9_000_000.0 / rate;
        run_to(&mut mcu, low as u64 + 1_000).unwrap();
        let edges = edges(&mcu, "ACIA.TxD");
        let (fell, _) = edges.iter().copied().find(|&(_, level)| level == Level::Low).unwrap();
        let (rose, _) =
            edges.iter().copied().find(|&(time, l)| time > fell && l == Level::High).unwrap();
        // The datasheet rounds 109.92 and 134.58, by up to 0.004 %, and the
        // crystal's edges fall on whole picoseconds.
        let us = (rose.as_ps() - fell.as_ps()) as f64 / 1e6;
        assert!((us - low).abs() <= 1e-6 + 4e-5 * low, "{rate} baud: TxD low for {us} µs");
    }
}

/// Control register bits 5 and 6 select 8, 7, 6 or 5 data bits.
///
/// A byte of 0 keeps TxD low for the start bit and the data bits. The
/// datasheet, "Word Length".
#[test]
fn the_control_register_selects_the_word_length() {
    for (bits, control) in [(8, 0x10), (7, 0x30), (6, 0x50), (5, 0x70)] {
        let mut mcu = board(
            w65c02_asm!(
                r#"
                reset:
                    lda $0200
                    sta $4003
                    lda #0
                    sta $4000
                    stp
                .segment "VECTORS"
                    .word reset, reset, reset
                "#
            ),
            &[control],
        );
        run_to(&mut mcu, 1_000).unwrap();
        let edges = edges(&mcu, "ACIA.TxD");
        let (fell, _) = edges.iter().copied().find(|&(_, level)| level == Level::Low).unwrap();
        let (rose, _) =
            edges.iter().copied().find(|&(time, l)| time > fell && l == Level::High).unwrap();
        // At 115,200 baud, a bit is 16 cycles of XTLI.
        assert_eq!(rose, after_crystal(fell, (1 + bits) * 16), "{bits} data bits");
    }
}

/// Firmware that writes a byte, waits for `0x0201` times round a loop of
/// 5 cycles, and writes another, at 115,200 baud and with the control
/// register from `0x0200`. The second write is 5 × loops + 7 cycles after
/// the first.
fn two_bytes(control: u8, loops: u8) -> Board {
    board(
        w65c02_asm!(
            r#"
            reset:
                lda $0200
                sta $4003
                lda #$55
                sta $4000
                ldx $0201
            wait:
                dex
                bne wait
                sta $4000
                stp
            .segment "VECTORS"
                .word reset, reset, reset
            "#
        ),
        &[control, loops],
    )
}

/// A byte written while the last is still going out is a finding.
///
/// The datasheet says to wait until the shift register is empty, as its
/// transmit data register empty bit cannot tell, "Transmitter Data Register
/// Empty (Bit 4)". A frame of 8 data bits and 1 stop bit is 10 bits at 115,200
/// baud, 86.8 µs, and one with 2 stop bits 95.5 µs, "Stop Bit Number (Bit 7)".
#[test]
fn a_byte_written_while_the_last_goes_out_is_a_finding() {
    let busy = |result: Result<(), ComponentFault>| {
        matches!(result, Err(ComponentFault::Finding { kind: FindingKind::Busy, .. }))
    };
    // 1 stop bit: 82 µs is too soon, 87 µs is not.
    assert!(busy(run_to(&mut two_bytes(0x10, 15), 1_000)));
    assert_eq!(run_to(&mut two_bytes(0x10, 16), 1_000), Ok(()));
    // 2 stop bits: 92 µs is too soon, 97 µs is not.
    assert!(busy(run_to(&mut two_bytes(0x90, 17), 1_000)));
    assert_eq!(run_to(&mut two_bytes(0x90, 18), 1_000), Ok(()));
    // 5 data bits and 1½ stop bits: 7.5 bits, 65.1 µs. 62 µs is too soon,
    // 67 µs is not.
    assert!(busy(run_to(&mut two_bytes(0xF0, 11), 1_000)));
    assert_eq!(run_to(&mut two_bytes(0xF0, 12), 1_000), Ok(()));
}

/// The transmit data register empty bit always reads 1, even while a byte goes
/// out.
///
/// With DSRB and DCDB low, the status register reads 0x10 after reset. The
/// datasheet, "Transmitter Data Register Empty (Bit 4)" and "Reset
/// Initialization".
#[test]
fn the_status_register_reads_tdre_set_even_while_a_byte_goes_out() {
    let mut mcu = board(
        w65c02_asm!(
            r#"
            reset:
                lda $4001
                sta $00
                lda #$10
                sta $4003
                sta $4000
                lda $4001
                sta $01
                stp
            .segment "VECTORS"
                .word reset, reset, reset
            "#
        ),
        &[],
    );
    run_to(&mut mcu, 100).unwrap();
    assert_eq!(peek(&mcu, 0x00), 0x10);
    assert_eq!(peek(&mcu, 0x01), 0x10);
    assert_eq!(level(&mcu, "ACIA.TxD"), Level::Low, "the start bit");
}

/// DTRB is low while command register bit 0 is set, and RTSB is low while bits
/// 2 and 3 are not both clear.
///
/// Bits 2 and 3 both set also put a break on TxD. The datasheet, "Command
/// Register".
#[test]
fn the_command_register_drives_dtrb_rtsb_and_a_break() {
    let cases = [
        (0x00, Level::High, Level::High, Level::High),
        (0x01, Level::Low, Level::High, Level::High),
        (0x08, Level::High, Level::Low, Level::High),
        (0x0C, Level::High, Level::Low, Level::Low),
    ];
    for (command, dtrb, rtsb, txd) in cases {
        let mut mcu = board(
            w65c02_asm!(
                r#"
                reset:
                    lda $0200
                    sta $4002
                    stp
                .segment "VECTORS"
                    .word reset, reset, reset
                "#
            ),
            &[command],
        );
        run_to(&mut mcu, 100).unwrap();
        let levels = (level(&mcu, "ACIA.DTRB"), level(&mcu, "ACIA.RTSB"), level(&mcu, "ACIA.TxD"));
        assert_eq!(levels, (dtrb, rtsb, txd), "command {command:#04x}");
    }
}

/// After reset, DTRB and RTSB are high, as the command register is 0, and TxD
/// is high with nothing to send.
///
/// The datasheet, "Reset Initialization".
#[test]
fn after_reset_dtrb_rtsb_and_txd_are_high() {
    let mut mcu = board(
        w65c02_asm!(
            r#"
            reset:
                stp
            .segment "VECTORS"
                .word reset, reset, reset
            "#
        ),
        &[],
    );
    run_to(&mut mcu, 100).unwrap();
    for pin in ["ACIA.DTRB", "ACIA.RTSB", "ACIA.TxD"] {
        assert_eq!(level(&mcu, pin), Level::High, "{pin}");
    }
}

/// A byte to send while CTSB is high faults, as the model does not follow what
/// a high CTSB does to it.
///
/// The datasheet, "Clear to Send (CTSB)": the transmitter only sends while CTSB
/// is low.
#[test]
fn a_byte_to_send_while_ctsb_is_high_faults() {
    let mut mcu = board(
        w65c02_asm!(
            r#"
            reset:
                lda #$10
                sta $4003
                sta $4000
                stp
            .segment "VECTORS"
                .word reset, reset, reset
            "#
        ),
        &[],
    );
    let net = mcu.pad("ACIA.CTSB").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::High);
    assert!(matches!(
        run_to(&mut mcu, 100),
        Err(ComponentFault::Peripheral { fault: PeripheralFault::Unmodelled { .. }, .. })
    ));
}

/// A change of the control register while a byte goes out faults, as the
/// datasheet does not say what it does to the byte.
#[test]
fn a_change_of_the_control_register_while_a_byte_goes_out_faults() {
    let mut mcu = board(
        w65c02_asm!(
            r#"
            reset:
                lda #$10
                sta $4003
                sta $4000
                lda #$1F
                sta $4003
                stp
            .segment "VECTORS"
                .word reset, reset, reset
            "#
        ),
        &[],
    );
    assert!(matches!(
        run_to(&mut mcu, 100),
        Err(ComponentFault::Peripheral { fault: PeripheralFault::Unmodelled { .. }, .. })
    ));
}

// ---- receiving ----

/// Firmware that sets the control register from 0x0200 and the command
/// register from 0x0201, waits for RDRF, and stores the status register at
/// 0x00, the received byte at 0x01, and the status register again at
/// 0x02.
fn receiver(control: u8, command: u8) -> Board {
    board(
        w65c02_asm!(
            r#"
            reset:
                lda $0200
                sta $4003
                lda $0201
                sta $4002
            wait:
                lda $4001
                and #$08
                beq wait
                lda $4001
                sta $00
                lda $4000
                sta $01
                lda $4001
                sta $02
                stp
            .segment "VECTORS"
                .word reset, reset, reset
            "#
        ),
        &[control, command],
    )
}

/// RxD's bits reach the receiver data register from bit 0 on, and RDRF is set
/// until it is read.
///
/// The datasheet, "Receive Data (RxD)" and "Receiver Data Register Full (Bit
/// 3)".
#[test]
fn a_byte_on_rxd_reaches_the_receiver_data_register() {
    let mut mcu = receiver(0x1F, 0x0B);
    put_on_rxd(&mut mcu, 100, 19_200, &frame(0x5A));
    run_to(&mut mcu, 2_000).unwrap();
    assert_eq!(peek(&mcu, 0x00), 0x18, "RDRF");
    assert_eq!(peek(&mcu, 0x01), 0x5A);
    assert_eq!(peek(&mcu, 0x02), 0x10, "RDRF cleared");
}

/// The receiver takes as many data bits as the word length, and the register's
/// unused high bits read 0.
///
/// The datasheet, "Transmitter and Receiver Data Registers".
#[test]
fn a_short_word_reads_with_its_unused_bits_0() {
    let mut mcu = receiver(0x3F, 0x0B);
    // 7 data bits of 1, and the stop bit.
    put_on_rxd(&mut mcu, 100, 19_200, &[false, true, true, true, true, true, true, true, true]);
    run_to(&mut mcu, 2_000).unwrap();
    assert_eq!(peek(&mcu, 0x01), 0x7F);
}

/// A low stop bit is a framing error, which reading the receiver data register
/// clears.
///
/// The datasheet, "Status Register Bit Description".
#[test]
fn a_low_stop_bit_is_a_framing_error() {
    let mut mcu = receiver(0x1F, 0x0B);
    put_on_rxd(&mut mcu, 100, 19_200, &[false; 10]);
    run_to(&mut mcu, 2_000).unwrap();
    assert_eq!(peek(&mcu, 0x00), 0x1A, "RDRF and FE");
    assert_eq!(peek(&mcu, 0x01), 0x00);
    assert_eq!(peek(&mcu, 0x02), 0x10, "RDRF and FE cleared");
}

/// A byte received before the last was read is an overrun.
///
/// Which byte the register then holds, the datasheet does not say, so reading
/// it faults. The datasheet, "Introduction".
#[test]
fn a_byte_received_before_the_last_was_read_is_an_overrun() {
    let mut mcu = board(
        w65c02_asm!(
            r#"
            reset:
                lda #$1F
                sta $4003
                lda #$0B
                sta $4002
                ldx #0
            wait:
                dex
                bne wait
                lda $4001
                sta $00
                lda $4000
                stp
            .segment "VECTORS"
                .word reset, reset, reset
            "#
        ),
        &[],
    );
    let mut bits = frame(0x11);
    bits.extend(frame(0x22));
    put_on_rxd(&mut mcu, 100, 19_200, &bits);
    let result = run_to(&mut mcu, 3_000);
    assert_eq!(peek(&mcu, 0x00), 0x1C, "RDRF and OVRN");
    assert!(
        matches!(result, Err(ComponentFault::Peripheral { ref peripheral, fault: PeripheralFault::Undefined { .. } }) if peripheral == "ACIA"),
        "{result:?}"
    );
}

/// With DTR set and IRD clear in the command register, a received byte sets the
/// status register's IRQ bit and pulls IRQB low, until the status register is
/// read.
///
/// The datasheet, "Interrupt Logic", "Receiver Interrupt Control (Bit 1)" and
/// "Interrupt (Bit 7)".
#[test]
fn a_received_byte_interrupts_while_dtr_is_set_and_ird_clear() {
    let mut mcu = board(
        w65c02_asm!(
            r#"
            reset:
                lda #$1F
                sta $4003
                lda #$09
                sta $4002
                wai
                lda $4001
                sta $00
                lda $4001
                sta $01
                stp
            .segment "VECTORS"
                .word reset, reset, reset
            "#
        ),
        &[],
    );
    put_on_rxd(&mut mcu, 100, 19_200, &frame(0x42));
    run_to(&mut mcu, 2_000).unwrap();
    assert_eq!(peek(&mcu, 0x00), 0x98, "IRQ and RDRF");
    assert_eq!(peek(&mcu, 0x01), 0x18, "IRQ cleared");
    let falls = edges(&mcu, "IRQB").iter().filter(|&&(_, level)| level == Level::Low).count();
    assert_eq!(falls, 1);
    assert_eq!(level(&mcu, "IRQB"), Level::High);
}

/// A received byte pulls IRQB low in the middle of its first stop bit, at an
/// edge of the crystal.
///
/// The receiver sees RxD fall at 100 µs at the crystal's next edge, and the
/// middle of the stop bit is 9½ bits of 96 cycles of XTLI after it, at 19,200
/// baud. The datasheet, "Receiver Data Register Full (Bit 3)" and "Interrupt
/// Logic".
#[test]
fn a_received_byte_pulls_irqb_low_at_an_edge_of_the_crystal() {
    let mut mcu = board(
        w65c02_asm!(
            r#"
            reset:
                lda #$1F
                sta $4003
                lda #$09
                sta $4002
                stp
            .segment "VECTORS"
                .word reset, reset, reset
            "#
        ),
        &[],
    );
    put_on_rxd(&mut mcu, 100, 19_200, &frame(0x42));
    run_to(&mut mcu, 1_000).unwrap();
    let start = crystal().edge_at_or_after(Time::from_us(100));
    let (fell, _) =
        edges(&mcu, "IRQB").into_iter().find(|&(_, level)| level == Level::Low).unwrap();
    assert_eq!(fell, crystal().time_of_edge(start + 9 * 96 + 48));
}

/// With IRD set, a received byte neither sets the IRQ bit nor pulls IRQB low.
///
/// The datasheet, "Receiver Interrupt Control (Bit 1)".
#[test]
fn a_received_byte_does_not_interrupt_while_ird_is_set() {
    let mut mcu = receiver(0x1F, 0x0B);
    put_on_rxd(&mut mcu, 100, 19_200, &frame(0x42));
    run_to(&mut mcu, 2_000).unwrap();
    assert_eq!(peek(&mcu, 0x00), 0x18);
    assert!(edges(&mcu, "IRQB").iter().all(|&(_, level)| level != Level::Low));
}

/// A change of DCDB interrupts, and the status register keeps the level after
/// the change until it is read.
///
/// A later change then interrupts at once. The datasheet, "Data Carrier Detect
/// (Bit 5) and Data Set Ready (Bit 6)".
// The datasheet says that "if any of these bits are set the interrupt
// (IRQ) indicator (bit 7) is also set", of bits 3 to 6, but also that bit
// 4, TDRE, always reads 1, and that each condition sets bit 7 "if
// enabled". This follows the second: bit 7 is set by an enabled condition,
// and cleared by reading the status register.
#[test]
fn a_change_of_dcdb_interrupts_and_holds_its_bit_until_read() {
    let program = w65c02_asm!(
        r#"
            reset:
                lda #$1F
                sta $4003
                lda #$09
                sta $4002
                wai
                ldx #100
            wait:
                dex
                bne wait
                lda $4001
                sta $00
                lda $4001
                sta $01
                lda $4001
                sta $02
                stp
            .segment "VECTORS"
                .word reset, reset, reset
            "#
    );
    // Tenths of a cycle for which DCDB is high.
    for high in [1_000, 3] {
        let mut mcu = board(program, &[]);
        let net = mcu.pad("ACIA.DCDB").unwrap();
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
        let tenth = (mcu.time_of_cycle(101) - mcu.time_of_cycle(100)).as_ps() / 10;
        let rise = mcu.time_of_cycle(100) + Time::from_ps(tenth);
        mcu.driver_schedule(driver, Drive::High, rise);
        mcu.driver_schedule(driver, Drive::HighZ, rise + Time::from_ps(high * tenth));
        run_to(&mut mcu, 2_000).unwrap();
        assert_eq!(peek(&mcu, 0x00), 0xB0, "IRQ, and DCDB high as it was");
        assert_eq!(peek(&mcu, 0x01), 0x90, "IRQ again, and DCDB low");
        assert_eq!(peek(&mcu, 0x02), 0x10);
    }
}

/// A byte for a receiver clocked from RxC is a finding, as RxC is not connected
/// on the board.
///
/// Not settled: the datasheet's table has control register bit 4 at 0 clock
/// the receiver from RxC, an "External receiver clock", and its text from "1/16
/// an XTLI external clock".
// TODO: settle on hardware which clock bit 4 at 0 selects.
#[test]
fn a_byte_for_a_receiver_clocked_from_an_unconnected_rxc_is_a_finding() {
    let mut mcu = receiver(0x0F, 0x0B);
    put_on_rxd(&mut mcu, 100, 19_200, &frame(0x42));
    let result = run_to(&mut mcu, 2_000);
    assert!(
        matches!(result, Err(ComponentFault::Finding { kind: FindingKind::FloatingInput, ref net, .. })
            if net.as_deref() == Some("ACIA.RxC")),
        "{result:?}"
    );
}

// ---- the command register ----

/// A programmed reset clears command register bits 0 to 4 and leaves the
/// control register alone.
///
/// The datasheet, table 1 and "Reset Initialization".
#[test]
fn a_programmed_reset_clears_the_low_command_bits() {
    let mut mcu = board(
        w65c02_asm!(
            r#"
            reset:
                lda #$1F
                sta $4003
                lda #$C9
                sta $4002
                sta $4001
                lda $4002
                sta $00
                lda $4003
                sta $01
                stp
            .segment "VECTORS"
                .word reset, reset, reset
            "#
        ),
        &[],
    );
    run_to(&mut mcu, 100).unwrap();
    assert_eq!((peek(&mcu, 0x00), peek(&mcu, 0x01)), (0xC0, 0x1F));
    assert_eq!(level(&mcu, "ACIA.DTRB"), Level::High);
}

/// Parity, the echo mode and transmitter control 01 fault, as they are not
/// modelled.
///
/// The datasheet says not to use parity or transmitter control 01, "Command
/// Register".
#[test]
fn parity_echo_and_transmitter_control_01_fault() {
    for command in [0x20, 0x10, 0x04] {
        let mut mcu = board(
            w65c02_asm!(
                r#"
                reset:
                    lda $0200
                    sta $4002
                    stp
                .segment "VECTORS"
                    .word reset, reset, reset
                "#
            ),
            &[command],
        );
        let result = run_to(&mut mcu, 100);
        assert!(
            matches!(
                result,
                Err(ComponentFault::Peripheral { fault: PeripheralFault::Unmodelled { .. }, .. })
            ),
            "{command:#04x}: {result:?}"
        );
    }
}

/// The registers repeat every 4 bytes through 0x4000 to 0x5FFF.
#[test]
fn the_registers_repeat_through_the_block() {
    let mut mcu = board(
        w65c02_asm!(
            r#"
            reset:
                lda #$1F
                sta $5FFF
                lda $4003
                sta $00
                stp
            .segment "VECTORS"
                .word reset, reset, reset
            "#
        ),
        &[],
    );
    run_to(&mut mcu, 100).unwrap();
    assert_eq!(peek(&mcu, 0x00), 0x1F);
}

// ---- the outputs' resistances ----

/// "DC Characteristics": at least 200 µA at 2.4 V with a VCC of 4.75 V, which
/// is 11.75 kΩ, and at most 0.4 V at 1.6 mA, which is 250 Ω.
#[test]
fn a_loaded_pin_is_off_its_rail_as_far_as_the_datasheet_allows() {
    // RTSB at 5 V with 10 kΩ to the other rail, after `command`.
    let volts = |command: u8, high: bool| {
        let mut mcu = board(
            w65c02_asm!(
                r#"
                reset:
                    lda $0200
                    sta $4002
                    stp
                .segment "VECTORS"
                    .word reset, reset, reset
                "#
            ),
            &[command],
        );
        let (net, rails) = (mcu.pad("ACIA.RTSB").unwrap(), mcu.rails);
        mcu.sim.source_add(rails.vcc, rails.gnd, 5.0);
        let ends = [net, if high { rails.gnd } else { rails.vcc }];
        let resistance = Resistance::from_ohms(10_000);
        place(&mut mcu, "R1", Element::Resistor { ends, resistance });
        run_to(&mut mcu, 100).unwrap();
        mcu.sim.voltage(net, rails.gnd).unwrap()
    };
    assert!((volts(0x00, true) - 5.0 * 10_000.0 / 21_750.0).abs() < 1e-6);
    assert!((volts(0x08, false) - 5.0 * 250.0 / 10_250.0).abs() < 1e-6);
}
