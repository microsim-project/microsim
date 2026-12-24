//! The board, at its pins and through its bus: the decoding that the
//! board's description gives, and the core's interrupt pins.

use microsim_asm::w65c02_asm;
use microsim_core::chip::{BuildError, Standalone};
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Electrical};
use microsim_core::sim::{Sim, Stop};
use microsim_core::{ComponentFault, FindingKind};
use microsim_loader::{LoadError, Segment, parse_ihex};

use super::*;
use crate::sbc;
use crate::tests::{in_u1, of_u1};

const HZ: u64 = 1_000_000;

/// The board of `sbc.toml`, with `hex` loaded.
fn board(hex: &str) -> Standalone<Processor> {
    let mut mcu = Standalone::new(Config::new(sbc::sbc().unwrap(), HZ)).unwrap();
    mcu.load(&parse_ihex(hex).unwrap()).unwrap();
    mcu
}

/// The error building a board from `sbc.toml` with `old` replaced by `new`.
fn build_error(old: &str, new: &str) -> BuildError {
    assert_eq!(sbc::SBC.matches(old).count(), 1, "{old:?} is not in the board once");
    let description = sbc::board(&sbc::SBC.replacen(old, new, 1)).unwrap();
    Standalone::<Processor>::new(Config::new(description, HZ)).err().unwrap()
}

/// Drive the net of the board's pin `pin` with `drive` from `cycle` on.
fn drive_at(mcu: &mut Standalone<Processor>, pin: &str, drive: Drive, cycle: u64) {
    let net = mcu.pin(pin).unwrap();
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    let driver = mcu.nets_mut().add_driver(net, bench, Electrical::PLACEHOLDER);
    let time = mcu.time_of_cycle(cycle);
    mcu.schedule_drive(driver, drive, time);
}

// ---- decoding ----

#[test]
fn firmware_runs_from_rom_and_keeps_its_data_in_ram() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$42
            sta $0000
            sta $3FFF
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.mem.peek(0x0000), mcu.mem.peek(0x3FFF)), (Some(0x42), Some(0x42)));
}

#[test]
fn a_write_to_rom_faults() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #$42
            sta $8000
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Err(in_u1(ComponentFault::ReadOnly { addr: 0x8000 })));
}

/// The board of `sbc.toml` without its W65C51N, so that nothing answers
/// at 0x4000 to 0x5FFF, with `hex` loaded.
fn board_without_acia(hex: &str) -> Standalone<Processor> {
    let (without, _) = sbc::SBC.split_once("[peripheral.ACIA]").unwrap();
    let description = sbc::board(without).unwrap();
    let mut mcu = Standalone::new(Config::new(description, HZ)).unwrap();
    mcu.load(&parse_ihex(hex).unwrap()).unwrap();
    mcu
}

#[test]
fn an_address_that_nothing_decodes_faults() {
    let mut mcu = board_without_acia(w65c02_asm!(
        r#"
        reset:
            lda $4000
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Err(in_u1(ComponentFault::BadDataAddress { addr: 0x4000 })));

    let mut mcu = board_without_acia(w65c02_asm!(
        r#"
        reset:
            lda #0
            sta $5FFF
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Err(in_u1(ComponentFault::BadDataAddress { addr: 0x5FFF })));
}

#[test]
fn firmware_outside_ram_and_rom_does_not_load() {
    let mut mcu = Standalone::<Processor>::new(Config::new(sbc::sbc().unwrap(), HZ)).unwrap();
    let segment = Segment { addr: 0x3FFF, data: vec![0, 0] };
    let error = mcu.load(&[segment]);
    assert_eq!(error, Err(LoadError::OutOfRange { addr: 0x3FFF, len: 2 }));
}

/// A debugger reaches ROM as well as RAM, and only memory.
#[test]
fn a_debugger_reads_and_writes_memory() {
    let mut mcu = Standalone::<Processor>::new(Config::new(sbc::sbc().unwrap(), HZ)).unwrap();
    assert_eq!(mcu.mem.debug_write(0x8000, Size::Half, 0x1234), Some(Ok(())));
    assert_eq!(mcu.mem.debug_read(0x8000, Size::Half), Some(0x1234));
    assert_eq!(mcu.mem.debug_read(0x8001, Size::Byte), Some(0x12));
    assert_eq!(mcu.mem.debug_read(0x3FFF, Size::Half), None);
    assert_eq!(mcu.mem.debug_read(0x6000, Size::Byte), None);
}

// ---- building ----

#[test]
fn a_pin_the_board_lacks_is_refused() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let net = sim.nets_mut().add("PA0");
    let board = Board::builder("U1", Config::new(sbc::sbc().unwrap(), HZ)).connect("PA0", net);
    let Err(BuildError::NoSuchPin(error)) = board.rails(rails).build(&mut sim) else {
        panic!("the board was built")
    };
    assert_eq!(error.pin, "PA0");
    assert!(error.pins.contains(&"IRQB".to_owned()) && error.pins.contains(&"VIA.PA0".to_owned()));
}

#[test]
fn a_board_with_an_unchecked_entry_is_refused() {
    let BuildError::Config { why, .. } =
        build_error("size = 0x4000, checked = true", "size = 0x4000")
    else {
        panic!("not refused for its configuration")
    };
    assert_eq!(why, "its memory ram is not checked");
}

#[test]
fn a_memory_is_ram_or_rom() {
    let BuildError::Config { why, .. } = build_error("rom = ", "flash = ") else {
        panic!("not refused for its configuration")
    };
    assert_eq!(why, "memory flash is neither RAM nor ROM");
}

#[test]
fn a_peripheral_has_a_block_on_the_bus() {
    let error = build_error("size = 0x2000\nrepeat = 0x10\n", "");
    let BuildError::Config { why, .. } = error else { panic!("not refused for its configuration") };
    assert_eq!(why, "VIA has no block");
}

// ---- the core ----

/// A reserved opcode runs as the NOP that the W65C02S datasheet of
/// 2022-04-08 makes it, table 6-4, but is a finding.
#[test]
fn a_reserved_opcode_is_a_finding() {
    let program = w65c02_asm!(
        r#"
        reset:
            .byte $02, $00
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    );
    let mut mcu = board(program);
    let Err(ComponentFault::Finding { kind, net, by, .. }) = mcu.run(100).map_err(of_u1) else {
        panic!("no finding")
    };
    assert_eq!((kind, net, by), (FindingKind::ReservedOpcode, None, "a W65C02S"));

    let mut mcu = board(program);
    mcu.sim.allow(FindingKind::ReservedOpcode);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.sim.findings().len(), 1);
}

/// A program that copies the byte at 0x0200 to 0x0201.
const COPIES: &str = w65c02_asm!(
    r#"
    reset:
        lda $0200
        sta $0201
        stp
    .segment "VECTORS"
        .word reset, reset, reset
    "#
);

/// SRAM holds no known value at power-on, so firmware that uses a byte of
/// RAM before writing it is a finding. The run goes on with what the RAM
/// holds if it is allowed.
#[test]
fn reading_ram_that_nothing_wrote_is_a_finding() {
    let mut mcu = board(COPIES);
    let Err(ComponentFault::Finding { kind, net, by, .. }) = mcu.run(100).map_err(of_u1) else {
        panic!("no finding")
    };
    assert_eq!((kind, net, by), (FindingKind::UnwrittenMemory, None, "a W65C02S"));

    let mut mcu = board(COPIES);
    mcu.sim.allow(FindingKind::UnwrittenMemory);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.sim.findings().len(), 1);
    assert_eq!(mcu.mem.peek(0x0201), Some(0));
}

/// A byte that firmware wrote reads without a finding.
#[test]
fn ram_that_firmware_wrote_reads_without_a_finding() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #7
            sta $0200
            lda $0200
            sta $0201
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0201), Some(7));
}

/// A byte of RAM that the image loads reads without a finding.
#[test]
fn ram_that_the_image_loaded_reads_without_a_finding() {
    let mut mcu = board(COPIES);
    mcu.load(&[Segment { addr: 0x0200, data: vec![7] }]).unwrap();
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0201), Some(7));
}

/// A byte of RAM that a debugger wrote reads without a finding.
#[test]
fn ram_that_a_debugger_wrote_reads_without_a_finding() {
    let mut mcu = board(COPIES);
    mcu.mem.debug_write(0x0200, Size::Byte, 7).unwrap().unwrap();
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0201), Some(7));
}

/// The reads whose data the core throws away are not findings, even of RAM
/// that nothing wrote. The reset sequence reads the stack three times, JSR
/// reads it before pushing and RTS before pulling. W65C02S datasheet of
/// 2022-04-08, table 7-1.
#[test]
fn reads_that_the_core_throws_away_are_not_findings() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            ldx #$FF
            txs
            jsr sub
            stp
        sub:
            rts
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert!(mcu.sim.findings().is_empty());
}

/// A loop that jumps to itself changes nothing: time passes without the
/// core running it, and the run ends as nothing else can happen.
#[test]
fn a_jump_to_itself_lets_time_pass() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            jmp reset
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    assert_eq!(mcu.run(1_000_000_000), Ok(Stop::Halted));
}

// ---- interrupt pins ----

/// A program that waits in a loop, with I clear, for an interrupt. The
/// handlers store where the interrupt returns to at 0x10 and 0x11, and
/// count NMIs at 0x12, which the test clears.
const WAITS: &str = w65c02_asm!(
    r#"
    reset:
        ldx #$FF
        txs
        cli
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
    loop:
        bra loop
    irq:
        tsx
        lda $102,x
        sta $10
        lda $103,x
        sta $11
        stp
    nmi:
        inc $12
        rti
    .segment "VECTORS"
        .word nmi, reset, irq
    "#
);

/// Where the IRQ handler found the interrupt to return to.
fn returns_to(mcu: &Standalone<Processor>) -> u16 {
    u16::from_le_bytes([mcu.mem.peek(0x10).unwrap(), mcu.mem.peek(0x11).unwrap()])
}

/// IRQB low by the last cycle of an instruction is taken after it.
///
/// The W65C02S datasheet of 2022-04-08 does not say in which cycle the
/// core samples IRQB, nor how long before it IRQB has to be low. This
/// samples it in the last cycle, as the NMOS 6502 does, and takes a change
/// at the start of that cycle as in time. Unconfirmed on hardware.
///
/// The reset sequence takes cycles 0 to 6, LDX, TXS and CLI 7 to 12, the
/// NOP at 0x8007 cycles 19 and 20, and the one at 0x8008 21 and 22.
#[test]
fn irqb_low_by_the_last_cycle_of_an_instruction_is_taken_after_it() {
    for (cycle, returns) in [(19, 0x8008), (20, 0x8008), (21, 0x8009)] {
        let mut mcu = board(WAITS);
        drive_at(&mut mcu, "IRQB", Drive::Low, cycle);
        assert_eq!(mcu.run(1000), Ok(Stop::Halted));
        assert_eq!(returns_to(&mcu), returns, "IRQB low at cycle {cycle}");
    }
}

/// A core going round a loop that changes nothing still takes IRQB.
#[test]
fn irqb_ends_a_loop_that_changes_nothing() {
    let mut mcu = board(WAITS);
    drive_at(&mut mcu, "IRQB", Drive::Low, 100_000);
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
    assert_eq!(returns_to(&mcu), 0x800C);
    assert!(mcu.cycles() > 100_000);
}

/// NMIB requests the interrupt on its falling edge, not while low.
/// W65C02S datasheet of 2022-04-08, section 3.6.
#[test]
fn nmib_interrupts_once_for_each_falling_edge() {
    let mut mcu = board(WAITS);
    mcu.mem.debug_write(0x12, Size::Byte, 0).unwrap().unwrap();
    drive_at(&mut mcu, "NMIB", Drive::Low, 100);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x12), Some(1));
}

/// WAI sleeps until IRQB. W65C02S datasheet of 2022-04-08, table 5-2.
#[test]
fn wai_sleeps_until_irqb() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            ldx #$FF
            txs
            cli
            wai
            stp
        irq:
            lda #1
            sta $10
            stp
        .segment "VECTORS"
            .word reset, reset, irq
        "#
    ));
    drive_at(&mut mcu, "IRQB", Drive::Low, 5000);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x10), Some(1));
    assert!(mcu.cycles() > 5000);
}

/// The board pulls IRQB and NMIB up. A level nobody knows is a finding.
#[test]
fn irqb_at_a_level_nobody_knows_is_a_finding() {
    let mut mcu = board(WAITS);
    drive_at(&mut mcu, "IRQB", Drive::Unknown, 100);
    let Err(ComponentFault::Finding { kind, net, by, .. }) = mcu.run(1000).map_err(of_u1) else {
        panic!("no finding")
    };
    assert_eq!((kind, net.as_deref(), by), (FindingKind::UnknownInput, Some("IRQB"), "a W65C02S"));
}

#[test]
fn irqb_and_nmib_are_pulled_up_by_the_board() {
    let mut mcu = board(WAITS);
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x12), Some(0));
    assert_eq!(mcu.mem.peek(0x10), Some(0));
}

/// The RAM is as at power-on, so reading what firmware wrote before is a
/// finding, and the core starts from the reset vector.
#[test]
fn a_board_whose_supply_returns_starts_as_at_power_on() {
    let mut mcu = board(w65c02_asm!(
        r#"
        reset:
            lda #7
            sta $0200
            stp
        .segment "VECTORS"
            .word reset, reset, reset
        "#
    ));
    mcu.set_volts(5.0);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0200), Some(7));
    mcu.set_volts(0.0);
    mcu.advance_to(Time::from_us(500)).unwrap();
    assert_eq!(mcu.mem.peek(0x0200), Some(7), "until the supply returns");
    mcu.set_volts(5.0);
    mcu.advance_to(Time::from_us(501)).unwrap();
    assert_eq!(mcu.mem.peek(0x0200), Some(0));
    assert_eq!(mcu.run_until(Time::from_ms(1)), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0200), Some(7));
}
