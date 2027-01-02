//! Tests of the PIO blocks at the pins.
//!
//! The programs run on PIO0's state machines, with their instructions from
//! `pio_asm!`, and the tests look at the pins cycle by cycle, as [`wave`]
//! draws them.
//!
//! Without another word they cite the RP2040's datasheet. What the RP2350's PIO
//! has of it is in chapter 11 of its own: sections 3.2 and 3.5 as 11.2 and
//! 11.5, the instructions of 3.4 in 11.4, and the registers of 3.7 in 11.7.

#[cfg(feature = "rp2350")]
mod v1;

use microsim_asm::pio_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_core::{ComponentFault, Fault, PeripheralFault};

use crate::both::{Chip, Kind, on_both};

const PIO0: u32 = 0x5020_0000;
const PIO1: u32 = 0x5030_0000;
const PIO2: u32 = 0x5040_0000;
const CTRL: u32 = 0x000;
const FSTAT: u32 = 0x004;
const FDEBUG: u32 = 0x008;
const FLEVEL: u32 = 0x00C;
const TXF0: u32 = 0x010;
const RXF0: u32 = 0x020;
const IRQ: u32 = 0x030;
const IRQ_FORCE: u32 = 0x034;
const INPUT_SYNC_BYPASS: u32 = 0x038;
const DBG_PADOUT: u32 = 0x03C;
const DBG_PADOE: u32 = 0x040;
const DBG_CFGINFO: u32 = 0x044;
const INSTR_MEM0: u32 = 0x048;
const INTR: u32 = 0x128;
const IRQ0_INTE: u32 = 0x12C;
const IRQ0_INTF: u32 = 0x130;
const IRQ0_INTS: u32 = 0x134;
const IRQ1_INTE: u32 = 0x138;
const IRQ1_INTF: u32 = 0x13C;
const IRQ1_INTS: u32 = 0x140;
const SM0_CLKDIV: u32 = 0x0C8;
const SM0_EXECCTRL: u32 = 0x0CC;
const SM0_SHIFTCTRL: u32 = 0x0D0;
const SM0_ADDR: u32 = 0x0D4;
const SM0_INSTR: u32 = 0x0D8;
const SM0_PINCTRL: u32 = 0x0DC;
/// The registers of SM1 follow those of SM0 at this distance (table 376).
const SM1: u32 = 0x18;

/// SHIFTCTRL after reset: both shift registers shift right (table 392).
const SHIFTCTRL_RESET: u32 = 0x000C_0000;
const OUT_SHIFTDIR: u32 = 1 << 19;
const IN_SHIFTDIR: u32 = 1 << 18;
const FJOIN_TX: u32 = 1 << 30;
/// TXSTALL and RXSTALL of SM0 in FDEBUG (table 379).
const TXSTALL: u32 = 1 << 24;
const RXSTALL: u32 = 1 << 0;
const AUTOPULL: u32 = 1 << 17;
const AUTOPUSH: u32 = 1 << 16;
const PULL_THRESH: u32 = 25;
const PUSH_THRESH: u32 = 20;
/// EXECCTRL after reset: WRAP_TOP is 0x1f (table 391).
const EXECCTRL_RESET: u32 = 0x0001_F000;
const EXEC_STALLED: u32 = 1 << 31;
const OUT_EN_SEL: u32 = 19;
const INLINE_OUT_EN: u32 = 1 << 18;
const OUT_STICKY: u32 = 1 << 17;

/// The pin the programs drive, and the one a host on the board drives.
const OUT: u32 = 2;
const HOST: u32 = 3;
/// The pins of a clocked interface: its data and its clock.
const DATA: u32 = 4;
const CLOCK: u32 = 5;

/// A chip whose cores sleep, with IO_BANK0, the user bank's pads and all PIO
/// blocks out of reset. A host on the board drives GPIO3, low to begin with.
/// GPIO2 has PIO0 as its function and no pulls, so that it floats while PIO0
/// does not drive it.
fn chip(kind: Kind) -> (Chip, DriverId) {
    let (mut chip, host) = kind.chip_driven("GPIO3");
    for name in ["IO_BANK0", "PADS_BANK0", "PIO0", "PIO1"] {
        chip.release(name);
    }
    if kind.is_rp2350() {
        chip.release("PIO2");
        // As the RP2040's are after reset: input enabled, 4 mA, pulled down,
        // the Schmitt trigger, and not isolated (RP2350 datasheet, table 885).
        for pin in 0..30 {
            pad(&mut chip, pin, 0x56);
        }
    }
    function(&mut chip, OUT, 6);
    // Input enabled, 4 mA, the Schmitt trigger and no pulls (table 346).
    pad(&mut chip, OUT, 0x52);
    // The cores sleep by then.
    run_to(&mut chip, 100);
    (chip, host)
}

/// Write the control register of GPIO `pin`'s pad.
fn pad(chip: &mut Chip, pin: u32, control: u32) {
    let pads = chip.kind().pick(0x4001_C000, 0x4003_8000);
    chip.write(pads + 4 + 4 * pin, Size::Word, control).unwrap();
}

/// Give GPIO `pin` the function `function` (table 286).
fn function(chip: &mut Chip, pin: u32, function: u32) {
    let bank = chip.kind().pick(0x4001_4000, 0x4002_8000);
    chip.write(bank + 4 + 8 * pin, Size::Word, function).unwrap();
}

/// The offset on `chip` of a register of a PIO block that the RP2040 has at
/// `register`: INTR and those after it are further up on the RP2350 (RP2350
/// datasheet, table 1037).
fn offset(chip: &Chip, register: u32) -> u32 {
    if register & 0xFFF < INTR { register } else { register + chip.kind().pick(0, 0x44) }
}

fn write(chip: &mut Chip, register: u32, value: u32) {
    let register = offset(chip, register);
    chip.write(PIO0 + register, Size::Word, value).unwrap();
}

fn read(chip: &mut Chip, register: u32) -> u32 {
    let register = offset(chip, register);
    chip.read(PIO0 + register, Size::Word).unwrap()
}

/// Put `instructions` into PIO0's instruction memory from address 0.
fn load(chip: &mut Chip, instructions: &[u16]) {
    load_at(chip, 0, instructions);
}

/// Put `instructions` into PIO0's instruction memory from `address` up.
fn load_at(chip: &mut Chip, address: u32, instructions: &[u16]) {
    for (address, &instruction) in (address..).zip(instructions) {
        write(chip, INSTR_MEM0 + 4 * address, u32::from(instruction));
    }
}

/// Give the pins of a clocked interface, [`DATA`] and [`CLOCK`], PIO0 as their
/// function, as [`chip`] does GPIO2.
fn clocked_pins(chip: &mut Chip) {
    for pin in [DATA, CLOCK] {
        function(chip, pin, 6);
        pad(chip, pin, 0x52);
    }
}

/// PINCTRL for a clocked interface: OUT on [`DATA`], SET on both pins from DATA
/// up, and side-set of `count` bits, the enable bit included, on [`CLOCK`]
/// (table 395).
fn clocked(count: u8) -> u32 {
    side_set(count, CLOCK) | 2 << 26 | 1 << 20 | DATA << 5 | DATA
}

/// The fields of PINCTRL for side-set of `count` bits, the enable bit included,
/// from GPIO `base` up (table 395).
fn side_set(count: u8, base: u32) -> u32 {
    u32::from(count) << 29 | base << 10
}

/// EXECCTRL with the wrap from `bottom` to `top`, and SIDE_EN and SIDE_PINDIR
/// (table 391).
fn side_wrap(bottom: u8, top: u8, side_en: bool, side_pindir: bool) -> u32 {
    wrap(bottom, top) | u32::from(side_en) << 30 | u32::from(side_pindir) << 29
}

/// EXECCTRL with the wrap from `bottom` to `top` and the rest as after
/// reset (table 391).
fn wrap(bottom: u8, top: u8) -> u32 {
    u32::from(top) << 12 | u32::from(bottom) << 7
}

/// PINCTRL for SET and OUT on `count` pins from GPIO `base` up, and IN
/// from GPIO `base` up (table 395).
fn pins(base: u32, count: u32) -> u32 {
    count << 26 | count << 20 | base << 15 | base << 5 | base
}

/// Write `value` to PIO0's CTRL, and run to the first cycle that the state
/// machines execute with it, the one after the write, which it returns.
fn enable(chip: &mut Chip, value: u32) -> u64 {
    let first = chip.cycles() + 1;
    write(chip, CTRL, value);
    run_to(chip, first);
    first
}

/// Run the chip until the edge `cycle`.
fn run_to(chip: &mut Chip, cycle: u64) {
    let time = chip.time_of_cycle(cycle);
    chip.advance_to(time).unwrap();
}

/// Run the chip for `cycles` cycles.
fn run_for(chip: &mut Chip, cycles: u64) {
    run_to(chip, chip.cycles() + cycles);
}

/// Whether PIO0 requests its interrupt IRQ_0 (`line` 0) or IRQ_1.
fn requests(chip: &Chip, line: u32) -> bool {
    chip.interrupts(chip.cycles()) >> (chip.kind().pick(7, 15) + line) & 1 != 0
}

/// GPIO `pin` in each cycle of `cycles` from `from` on: H, L or Z for a
/// pin that floats.
fn wave(chip: &Chip, pin: u32, from: u64, cycles: u64) -> String {
    let net = chip.pad(&format!("GPIO{pin}"));
    let level = |cycle| chip.nets().level_at(net, chip.time_of_cycle(cycle));
    (from..from + cycles)
        .map(|cycle| match level(cycle) {
            Level::High => 'H',
            Level::Low => 'L',
            Level::Floating => 'Z',
            _ => '?',
        })
        .collect()
}

/// Have the host drive GPIO3 at `time`.
fn host_drives(chip: &mut Chip, host: DriverId, drive: Drive, time: Time) {
    chip.driver_schedule(host, drive, time);
}

fn unmodelled(kind: Kind, peripheral: &str, what: &'static str) -> Fault {
    let fault = PeripheralFault::Unmodelled { what };
    kind.fault(ComponentFault::Peripheral { peripheral: peripheral.into(), fault })
}

/// The block's registers after reset.
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 377 to 380, 383 and 385 to 387:
/// CTRL, FDEBUG, FLEVEL, IRQ, INPUT_SYNC_BYPASS, DBG_PADOUT and DBG_PADOE reset
/// to 0, and FSTAT to 0x0f000f00, every FIFO empty. Tables 390 to 392 and 395:
/// SMx_CLKDIV resets to 0x00010000, a divisor of 1, SMx_EXECCTRL to 0x0001f000,
/// SMx_SHIFTCTRL to 0x000c0000 and SMx_PINCTRL to 0x14000000. Table
/// 393: SMx_ADDR resets to 0.
fn after_reset_the_registers_have_their_reset_values(kind: Kind) {
    let (mut chip, _) = chip(kind);
    for (register, value) in [
        (CTRL, 0),
        (FSTAT, 0x0F00_0F00),
        (FDEBUG, 0),
        (FLEVEL, 0),
        (IRQ, 0),
        (INPUT_SYNC_BYPASS, 0),
        (DBG_PADOUT, 0),
        (DBG_PADOE, 0),
    ] {
        assert_eq!(read(&mut chip, register), value, "{register:#x}");
    }
    for sm in 0..4 {
        for (register, value) in [
            (SM0_CLKDIV, 0x0001_0000),
            (SM0_EXECCTRL, 0x0001_F000),
            (SM0_SHIFTCTRL, 0x000C_0000),
            (SM0_ADDR, 0),
            (SM0_PINCTRL, 0x1400_0000),
        ] {
            assert_eq!(read(&mut chip, register + SM1 * sm), value, "SM{sm} {register:#x}");
        }
    }
}

/// DBG_CFGINFO gives 32 instructions, four state machines and FIFOs four words
/// deep.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 388: IMEM_SIZE is bits 21:16,
/// SM_COUNT 11:8 and FIFO_DEPTH 5:0. Section 3.2.2: "Each PIO instance has a
/// 32-slot instruction memory". Section 3.1: "four state machines". Section
/// 3.2.3.5: "a pair of 4-word deep FIFOs". RP2350-datasheet build f6dffdf503a8
/// table 1049: VERSION is bits 31:28, and 1 on the RP2350.
fn dbg_cfginfo_gives_the_blocks_parameters(kind: Kind) {
    let (mut chip, _) = chip(kind);
    assert_eq!(read(&mut chip, DBG_CFGINFO), kind.pick(0x0020_0404, 0x1020_0404));
}

/// An instruction executed in one cycle changes its pins at the next edge, and
/// a state machine executes an instruction in every cycle, from the cycle it is
/// enabled in. WRAP_TOP wraps to WRAP_BOTTOM.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.2: "On every system clock
/// cycle, each state machine fetches, decodes and executes one instruction".
/// Section 3.5.6.1: "There is a register stage between each state machine and
/// the pin mapping logic". Table 391: WRAP_TOP, "After reaching this address,
/// execution is wrapped to wrap_bottom".
fn a_state_machine_drives_its_pins_from_the_edge_after_each_instruction(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set pindirs, 1
        .wrap_target
            set pins, 1
            set pins, 0
        .wrap
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_EXECCTRL, wrap(program.wrap_bottom, program.wrap_top));
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 10);
    assert_eq!(wave(&chip, OUT, start, 8), "ZLHLHLHL");
    assert_eq!(read(&mut chip, DBG_PADOE), 1 << OUT);
}

/// A delay holds the state machine for that many cycles after the instruction.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.2: "Instructions may also
/// insert a delay of up to 31 cycles before the next instruction is executed".
fn a_delay_holds_the_next_instruction_back(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set pindirs, 1
        .wrap_target
            set pins, 1 [2]
            set pins, 0
        .wrap
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_EXECCTRL, wrap(program.wrap_bottom, program.wrap_top));
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 12);
    assert_eq!(wave(&chip, OUT, start, 10), "ZLHHHLHHHL");
}

/// Without a wrap, execution runs on past the program, into instruction memory
/// that holds JMP 0 after reset.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.2: "PC increments by one
/// each cycle". Table 391: WRAP_TOP resets to 0x1f. Table 389: the instruction
/// memory resets to 0x0000, which is JMP 0 by table 374.
fn after_reset_the_instruction_memory_holds_jmp_0(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set pindirs, 1
            set pins, 1
            set pins, 0
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 10);
    // The JMP 0 at address 3 takes a cycle.
    assert_eq!(wave(&chip, OUT, start, 9), "ZLHLLLHLL");
}

/// A state machine sees its own output two cycles after it set it with the
/// synchronisers bypassed, and four cycles after through them.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.6.1: "a state machine
/// observing its own outputs is subject to the following delays: when bypassing
/// synchronisers, a two-cycle delay; when synchronisers are engaged, a
/// four-cycle delay". Table 385: a bit of INPUT_SYNC_BYPASS set bypasses the
/// synchroniser of its GPIO.
fn a_state_machine_sees_its_own_output_two_or_four_cycles_later(kind: Kind) {
    let program = pio_asm!(
        "
            set pindirs, 1
            set pins, 1
            wait 1 gpio 2
            set pins, 0
        hang:
            jmp hang
        "
    );
    for (bypass, expected) in [(1 << OUT, "ZLHHHLL"), (0, "ZLHHHHHLL")] {
        let (mut chip, _) = chip(kind);
        load(&mut chip, &program.instructions);
        write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
        write(&mut chip, INPUT_SYNC_BYPASS, bypass);
        let start = enable(&mut chip, 1);
        run_to(&mut chip, start + 12);
        assert_eq!(wave(&chip, OUT, start, expected.len() as u64), expected, "{bypass:#x}");
    }
}

/// A WAIT sees a change of a pin at the edge after it, plus the synchroniser's
/// two cycles, and the instruction after it runs in the next cycle.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.6.3: the synchroniser "adds
/// two cycles of latency to input sampling". Section 3.4.3.2: WAIT GPIO waits
/// on the "System GPIO input selected by Index".
fn wait_follows_a_pin_driven_from_outside(kind: Kind) {
    let program = pio_asm!(
        "
            set pindirs, 1
            wait 1 gpio 3
            set pins, 1
        hang:
            jmp hang
        "
    );
    for (bypass, rises) in [(1 << HOST, 13), (0, 15)] {
        let (mut chip, host) = chip(kind);
        load(&mut chip, &program.instructions);
        write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
        write(&mut chip, INPUT_SYNC_BYPASS, bypass);
        let start = enable(&mut chip, 1);
        // Halfway into cycle 10.
        let (edge, next) = (chip.time_of_cycle(start + 10), chip.time_of_cycle(start + 11));
        let time = Time::from_ps((edge.as_ps() + next.as_ps()) / 2);
        host_drives(&mut chip, host, Drive::High, time);
        run_to(&mut chip, start + 20);
        let expected = format!("{}{}", "L".repeat(rises - 1), "HHH");
        assert_eq!(wave(&chip, OUT, start + 1, rises as u64 + 2), expected, "{bypass:#x}");
    }
}

/// The pins change at the edges of clk_sys, also where another state machine
/// waits for a pin that changes between two of them.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.6.1: "There is a register
/// stage between each state machine and the pin mapping logic".
fn a_pin_changes_at_an_edge_whatever_changes_between_two(kind: Kind) {
    let (mut chip, host) = chip(kind);
    // SM0 blinks: SET PINDIRS, 1, SET PINS, 1, SET PINS, 0 and JMP 1. SM1
    // waits: WAIT 1 GPIO 3, WAIT 0 GPIO 3 and JMP 4.
    load(&mut chip, &[0xE081, 0xE001, 0xE000, 0x0001, 0x2083, 0x2003, 0x0004]);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    // JMP 4, on SM1.
    write(&mut chip, SM0_INSTR + SM1, 0x0004);
    let start = enable(&mut chip, 0b11);
    let (edge, next) = (chip.time_of_cycle(start + 10), chip.time_of_cycle(start + 11));
    let step = (next.as_ps() - edge.as_ps()) / 2;
    for half in (1..40).step_by(4) {
        let drive = if half % 8 == 1 { Drive::High } else { Drive::Low };
        host_drives(&mut chip, host, drive, Time::from_ps(edge.as_ps() + half * step));
    }
    run_to(&mut chip, start + 40);
    // High in cycle 2, and in every third from there.
    assert_eq!(wave(&chip, OUT, start + 11, 12), "HLLHLLHLLHLL");
    let edges: Vec<Time> = (0..=chip.cycles()).map(|cycle| chip.time_of_cycle(cycle)).collect();
    for (time, level) in chip.nets().history(chip.pad("GPIO2")).iter() {
        assert!(edges.contains(time), "GPIO2 is {level:?} from {time:?}");
    }
}

/// A WAIT sees a pin that only a supply holds rise past VIH, 2 V at an IOVDD of
/// 3.3 V (RP2040-datasheet build 4c5ccacb2c2f table 646).
fn wait_follows_a_pin_by_its_voltage(kind: Kind) {
    let program = pio_asm!(
        "
            set pindirs, 1
            wait 1 gpio 3
            set pins, 1
        hang:
            jmp hang
        "
    );
    let (mut chip, host) = chip(kind);
    let (wire, ground) = (chip.pad("GPIO3"), chip.nets().find("GND").unwrap());
    chip.sim().drive(host, Drive::HighZ);
    let source = chip.sim().source_add(wire, ground, 0.8);
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    enable(&mut chip, 1);
    run_for(&mut chip, 20);
    let out = chip.pad("GPIO2");
    assert_eq!(chip.nets().level(out), Level::Low);
    chip.sim().source_set(source, 2.0);
    run_for(&mut chip, 10);
    assert_eq!(chip.nets().level(out), Level::High);
}

/// A state machine that waits for a long time is ready at once when what it
/// waits for comes: a word pulled in the cycle it is written in drives the pins
/// at the edge after the OUT.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.7.2: a blocking PULL stalls
/// "if TX FIFO is empty". Section 3.2.4: "the state machine will continue
/// executing this instruction on the next cycle". Section 3.4.5.2: OUT PINS
/// writes the bits shifted out of the OSR to the pins.
fn a_stalled_pull_takes_a_word_after_any_time(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set pindirs, 1
        .wrap_target
            pull
            out pins, 1
        .wrap
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_EXECCTRL, wrap(program.wrap_bottom, program.wrap_top));
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 1_000_000);
    let written = chip.cycles();
    write(&mut chip, TXF0, 1);
    run_to(&mut chip, written + 5);
    assert_eq!(wave(&chip, OUT, written, 4), "LLHH");
    assert_eq!(read(&mut chip, FDEBUG), 1 << 24, "TXSTALL of SM0");
}

/// OUT shifts the OSR right by default, from its LSB, and left from its MSB,
/// onto OUT_COUNT pins from OUT_BASE up.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.5.2: the data is "the least
/// significant Bit count bits of the OSR if SHIFTCTRL_OUT_SHIFTDIR is to the
/// right, otherwise it is the most significant bits". Section 3.5.6: "The
/// least-significant bit of OUT data is mapped to PINCTRL_OUT_BASE".
fn out_shifts_the_osr_onto_the_pins_either_way(kind: Kind) {
    let program = pio_asm!(
        "
            pull
            out pins, 4
        hang:
            jmp hang
        "
    );
    for (shiftctrl, word) in [(SHIFTCTRL_RESET, 0x0000_000A), (IN_SHIFTDIR, 0xA000_0000)] {
        let (mut chip, _) = chip(kind);
        for pin in 4..6 {
            function(&mut chip, pin, 6);
        }
        load(&mut chip, &program.instructions);
        write(&mut chip, SM0_SHIFTCTRL, shiftctrl);
        write(&mut chip, SM0_PINCTRL, pins(2, 4));
        // SET PINDIRS, 0b1111.
        write(&mut chip, SM0_INSTR, 0xE08F);
        write(&mut chip, TXF0, word);
        let start = enable(&mut chip, 1);
        run_to(&mut chip, start + 4);
        assert_eq!(read(&mut chip, DBG_PADOUT), 0b1010 << 2, "{shiftctrl:#x}");
        // GPIO3 does not have PIO0 as its function, and the host drives it low.
        let levels: String = [2, 3, 4, 5].map(|pin| wave(&chip, pin, start + 3, 1)).concat();
        assert_eq!(levels, "LLLH", "{shiftctrl:#x}");
    }
}

/// IN shifts the pins into the ISR from IN_BASE up, from the left by default
/// and from the right with IN_SHIFTDIR clear, and PUSH puts the ISR into the RX
/// FIFO, which RXF0 reads.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.4.2: "First the ISR is
/// shifted to the left or right to make room for the new input data, then the
/// input data is copied into the gap this leaves". Table 392: IN_SHIFTDIR, "1 =
/// shift input shift register to right (data enters from left)". Section
/// 3.5.6.2: "the LSB is the GPIO selected by PINCTRL_IN_BASE". Section 3.4.6.2:
/// PUSH pushes "the contents of the ISR into the RX FIFO".
fn in_shifts_the_pins_into_the_isr_either_way(kind: Kind) {
    let program = pio_asm!(
        "
            in pins, 4
            push
        hang:
            jmp hang
        "
    );
    for (shiftctrl, word) in [(SHIFTCTRL_RESET, 0x2000_0000), (OUT_SHIFTDIR, 0x0000_0002)] {
        let (mut chip, host) = chip(kind);
        chip.sim().drive(host, Drive::High);
        run_for(&mut chip, 4);
        load(&mut chip, &program.instructions);
        write(&mut chip, SM0_SHIFTCTRL, shiftctrl);
        // GPIO2 floats, and GPIO4 and GPIO5 are pulled down.
        pad(&mut chip, OUT, 0x56);
        write(&mut chip, SM0_PINCTRL, pins(2, 4));
        let start = enable(&mut chip, 1);
        run_to(&mut chip, start + 4);
        assert_eq!(read(&mut chip, FLEVEL), 1 << 4, "RX0 holds a word");
        assert_eq!(read(&mut chip, RXF0), word, "{shiftctrl:#x}");
        assert_eq!(read(&mut chip, FSTAT), 0x0F00_0F00, "the FIFOs are empty again");
    }
}

/// JMP X-- branches while X is not 0, and decrements X either way.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.2.2: "X--: scratch X
/// non-zero, prior to decrement", and "JMP X-- and JMP Y-- always decrement
/// scratch register X or Y". Section 3.4.10.2: SET X sets X's "5 LSBs [...] to
/// Data".
fn jmp_x_decrement_loops_until_x_is_zero(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set pindirs, 1
            set x, 3
            set pins, 1
        loop:
            jmp x-- loop
            set pins, 0
            mov isr, x
            push
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 12);
    assert_eq!(wave(&chip, OUT, start, 10), "ZLLHHHHHLL");
    assert_eq!(read(&mut chip, RXF0), 0xFFFF_FFFF, "X was decremented past 0");
}

/// JMP PIN branches on the GPIO that EXECCTRL's JMP_PIN selects.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.2.2: "JMP PIN branches on
/// the GPIO selected by EXECCTRL_JMP_PIN [...] The branch is taken if the GPIO
/// is high".
fn jmp_pin_branches_on_the_jump_pin(kind: Kind) {
    let program = pio_asm!(
        "
            jmp pin high
            set x, 1
            jmp done
        high:
            set x, 2
        done:
            mov isr, x
            push
        hang:
            jmp hang
        "
    );
    for (drive, x) in [(Drive::Low, 1), (Drive::High, 2)] {
        let (mut chip, host) = chip(kind);
        chip.sim().drive(host, drive);
        run_for(&mut chip, 4);
        load(&mut chip, &program.instructions);
        write(&mut chip, SM0_EXECCTRL, 0x0001_F000 | HOST << 24);
        let start = enable(&mut chip, 1);
        run_to(&mut chip, start + 8);
        assert_eq!(read(&mut chip, RXF0), x, "{drive:?}");
    }
}

/// MOV inverts and bit-reverses, and its STATUS source is all ones while the TX
/// FIFO holds fewer words than STATUS_N.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.8.2: "Invert sets each bit
/// in Destination to the logical NOT of the corresponding bit in Source" and
/// "Bit reverse sets each bit n in Destination to bit 31 - n in Source". Table
/// 391: STATUS_SEL 0, "All-ones if TX FIFO level < N, otherwise all-zeroes".
fn mov_inverts_reverses_and_reads_the_status(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set x, 1
            mov isr, ~x
            push
            mov isr, ::x
            push
            mov isr, status
            push
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_EXECCTRL, 0x0001_F000 | 1);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 8);
    assert_eq!(read(&mut chip, RXF0), 0xFFFF_FFFE);
    assert_eq!(read(&mut chip, RXF0), 0x8000_0000);
    assert_eq!(read(&mut chip, RXF0), 0xFFFF_FFFF);
}

/// A blocking PUSH stalls on a full RX FIFO and sets RXSTALL, and a read of
/// RXF0 lets it go on.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.6.2: "Block: If 1, stall
/// execution if RX FIFO is full". Table 379: RXSTALL, "State machine has
/// stalled on full RX FIFO during a blocking PUSH". Table 378: RXFULL. Table
/// 382: "Each read pops one word from the FIFO".
fn push_stalls_on_a_full_rx_fifo_until_it_is_read(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set pindirs, 1
        loop:
            in x, 32
            push
            jmp x-- loop
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 40);
    assert_eq!(read(&mut chip, FLEVEL), 4 << 4, "RX0 is full");
    assert_eq!(read(&mut chip, FSTAT), 0x0F00_0E01, "RXFULL of SM0");
    assert_eq!(read(&mut chip, FDEBUG), 1, "RXSTALL of SM0");
    assert_eq!(read(&mut chip, RXF0), 0);
    run_for(&mut chip, 4);
    assert_eq!(read(&mut chip, FLEVEL), 4 << 4, "the stalled PUSH filled it again");
    for x in [-1i32, -2, -3, -4] {
        assert_eq!(read(&mut chip, RXF0), x as u32);
    }
}

/// A nonblocking PULL from an empty TX FIFO copies X into the OSR.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.7.2: "If 0, pulling from an
/// empty FIFO copies scratch X to OSR".
fn a_nonblocking_pull_from_an_empty_fifo_copies_x(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set x, 21
            pull noblock
            mov isr, osr
            push
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 6);
    assert_eq!(read(&mut chip, RXF0), 21);
    assert_eq!(read(&mut chip, FDEBUG), 0, "no stall");
}

/// The TX FIFO takes four words. A fifth is dropped and sets TXOVER, which a
/// write of 1 clears.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.3.5: "a pair of 4-word deep
/// FIFOs". Table 381: "Attempting to write to a full FIFO has no effect on the
/// FIFO state or contents, and sets the sticky FDEBUG_TXOVER error flag". Table
/// 379: TXOVER, "Write 1 to clear". Table 380: the levels.
fn a_write_to_a_full_tx_fifo_is_dropped_and_sets_txover(kind: Kind) {
    let (mut chip, _) = chip(kind);
    for word in 0..4 {
        write(&mut chip, TXF0 + 4, word);
    }
    assert_eq!(read(&mut chip, FSTAT), 0x0D02_0F00, "TXFULL of SM1, which is not empty");
    assert_eq!(read(&mut chip, FLEVEL), 4 << 8);
    write(&mut chip, TXF0 + 4, 4);
    assert_eq!(read(&mut chip, FLEVEL), 4 << 8);
    assert_eq!(read(&mut chip, FDEBUG), 1 << 17, "TXOVER of SM1");
    write(&mut chip, FDEBUG, 1 << 17);
    assert_eq!(read(&mut chip, FDEBUG), 0);
}

/// The atomic clear of FDEBUG and IRQ clears the flags it names, and no
/// others.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.1.2: "Addr + 0x3000 : atomic
/// bitmask clear on write". Tables 379 and 383: "Write 1 to clear".
fn an_atomic_clear_clears_the_flags_it_names(kind: Kind) {
    let (mut chip, _) = chip(kind);
    for word in 0..5 {
        write(&mut chip, TXF0, word);
        write(&mut chip, TXF0 + 4, word);
    }
    assert_eq!(read(&mut chip, FDEBUG), 0b11 << 16, "TXOVER of SM0 and SM1");
    write(&mut chip, FDEBUG + 0x3000, 1 << 16);
    assert_eq!(read(&mut chip, FDEBUG), 1 << 17);
    write(&mut chip, IRQ_FORCE, 0b101);
    write(&mut chip, IRQ + 0x3000, 0b100);
    assert_eq!(read(&mut chip, IRQ), 0b001);
}

/// Joined to TX, the TX FIFO takes eight words and the RX FIFO is full and
/// empty at once. A change of the join empties the FIFOs.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.3: "SHIFTCTRL_FJOIN can
/// merge the two 4-entry FIFOs into a single 8-entry FIFO", and "The RX FIFO
/// will appear both RXFULL and RXEMPTY in the FSTAT register". Table 392:
/// "FIFOs are flushed when this bit is changed".
fn a_fifo_joined_to_tx_takes_eight_words(kind: Kind) {
    let (mut chip, _) = chip(kind);
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | FJOIN_TX);
    for word in 0..9 {
        write(&mut chip, TXF0, word);
    }
    assert_eq!(read(&mut chip, FLEVEL), 8);
    assert_eq!(read(&mut chip, FDEBUG), 1 << 16, "TXOVER of SM0 for the ninth");
    assert_eq!(read(&mut chip, FSTAT), 0x0E01_0F01, "TX0 full, RX0 full and empty");
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET);
    assert_eq!(read(&mut chip, FLEVEL), 0);
}

/// IRQ WAIT sets its flag and waits until it is cleared, here by a write of
/// IRQ.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.9.2: "Wait: if 1, halt until
/// the raised flag is lowered again, e.g. if a system interrupt handler has
/// acknowledged the flag". Table 383: IRQ, "Write 1 to clear".
fn irq_wait_waits_for_its_flag_to_be_cleared(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set pindirs, 1
            irq wait 5
            set pins, 1
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 100);
    assert_eq!(read(&mut chip, IRQ), 1 << 5);
    let cleared = chip.cycles();
    write(&mut chip, IRQ, 1 << 5);
    run_to(&mut chip, cleared + 4);
    assert_eq!(wave(&chip, OUT, cleared, 3), "LLH");
}

/// WAIT 1 IRQ waits for a flag, here forced by IRQ_FORCE, and clears it. A
/// relative index adds the state machine's number to the two LSBs.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.3.2: "If Polarity is 1, the
/// selected IRQ flag is cleared by the state machine upon the wait condition
/// being met", and "state machine 2 with a flag value of '0x11' will wait on
/// flag 3". Table 384: IRQ_FORCE, "Writing a 1 to each of these bits will
/// forcibly assert the corresponding IRQ".
fn wait_irq_takes_a_forced_flag_by_a_relative_index(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            wait 1 irq 1 rel
            set x, 7
            mov isr, x
            push
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    let start = enable(&mut chip, 1 << 2);
    run_to(&mut chip, start + 100);
    assert_eq!(read(&mut chip, FLEVEL), 0, "SM2 waits");
    write(&mut chip, IRQ_FORCE, 1 << 3);
    run_for(&mut chip, 6);
    assert_eq!(read(&mut chip, RXF0 + 8), 7);
    assert_eq!(read(&mut chip, IRQ), 0, "the wait cleared the flag");
}

/// State machines synchronise through the IRQ flags: one waits for the flag
/// another sets.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.7: "each state machine can
/// set or clear any flag using the IRQ instruction, and can wait for a flag to
/// go high or low using the WAIT IRQ instruction". Section 3.2.6: the flags are
/// "visible to all state machines".
fn a_state_machine_waits_for_a_flag_another_sets(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set pindirs, 1
            wait 1 irq 6
            set pins, 1
        hang:
            jmp hang
        set_flag:
            irq 6
            jmp set_flag
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    // JMP set_flag, on SM1.
    write(&mut chip, SM0_INSTR + SM1, 0x0004);
    let start = enable(&mut chip, 0b01);
    run_to(&mut chip, start + 50);
    assert_eq!(wave(&chip, OUT, start + 49, 1), "L");
    let set = enable(&mut chip, 0b11);
    run_to(&mut chip, set + 5);
    // The flag is set at the end of cycle `set`, seen and cleared in the next,
    // and the SET follows.
    assert_eq!(wave(&chip, OUT, set, 4), "LLLH");
}

/// Of two state machines writing a pin in the same cycle, the higher-numbered
/// wins.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.6.1: "For each GPIO, PIO
/// collates the writes from all four state machines, and applies the write from
/// the highest-numbered state machine".
fn the_highest_numbered_state_machine_wins_a_pin(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set pins, 1
        hang:
            jmp hang
            set pins, 0
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    write(&mut chip, SM0_PINCTRL + SM1, pins(OUT, 1));
    // SET PINDIRS, 1 on SM0, and JMP 2 on SM1.
    write(&mut chip, SM0_INSTR, 0xE081);
    write(&mut chip, SM0_INSTR + SM1, 0x0002);
    let start = chip.cycles();
    run_to(&mut chip, start + 2);
    enable(&mut chip, 0b11);
    run_to(&mut chip, start + 6);
    assert_eq!(wave(&chip, OUT, start + 1, 5), "LLLLL");
}

/// An instruction written to SMx_INSTR executes on a disabled state machine,
/// without moving its program counter unless it jumps.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.7: "The program counter does
/// not advance", and table 377: a disabled state machine executes "those
/// written directly to SMx_INSTR by the system". Table 393: SMx_ADDR is the
/// "Current instruction address".
fn an_instruction_written_to_instr_executes_at_once(kind: Kind) {
    let (mut chip, _) = chip(kind);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    let start = chip.cycles();
    // SET PINDIRS, 1 and SET PINS, 1.
    write(&mut chip, SM0_INSTR, 0xE081);
    run_to(&mut chip, start + 1);
    write(&mut chip, SM0_INSTR, 0xE001);
    run_to(&mut chip, start + 4);
    assert_eq!(wave(&chip, OUT, start, 3), "ZLH");
    assert_eq!(read(&mut chip, SM0_ADDR), 0);
    // JMP 5.
    write(&mut chip, SM0_INSTR, 0x0005);
    run_for(&mut chip, 1);
    assert_eq!(read(&mut chip, SM0_ADDR), 5);
}

/// An instruction written to SMx_INSTR that stalls is latched until it
/// completes, and EXEC_STALLED says so.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.7: "Instructions written to
/// the INSTR register are permitted to stall, in which case the state machine
/// will latch this instruction internally until it completes. This is signified
/// by the EXECCTRL_EXEC_STALLED flag".
fn a_stalled_instruction_written_to_instr_waits_in_the_latch(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    let start = enable(&mut chip, 1);
    // PULL, with the TX FIFO empty.
    write(&mut chip, SM0_INSTR, 0x80A0);
    run_to(&mut chip, start + 10);
    assert_eq!(read(&mut chip, SM0_EXECCTRL), EXEC_STALLED | 0x0001_F000);
    write(&mut chip, TXF0, 1);
    run_for(&mut chip, 2);
    assert_eq!(read(&mut chip, SM0_EXECCTRL), 0x0001_F000);
}

/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.7: EXEC_STALLED "can be
/// cleared by restarting the state machine, or writing a NOP to INSTR".
fn a_nop_written_to_instr_clears_a_stalled_instruction(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    enable(&mut chip, 1);
    // PULL, with the TX FIFO empty, and then MOV Y, Y.
    write(&mut chip, SM0_INSTR, 0x80A0);
    run_for(&mut chip, 5);
    write(&mut chip, SM0_INSTR, 0xA042);
    run_for(&mut chip, 1);
    assert_eq!(read(&mut chip, SM0_EXECCTRL), 0x0001_F000);
    write(&mut chip, TXF0, 1);
    run_for(&mut chip, 5);
    assert_eq!(read(&mut chip, FLEVEL), 1, "the PULL takes no word");
}

/// OUT EXEC executes the data it shifts out as an instruction in the next
/// cycle, and its own delay is ignored.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.5.2: "The OUT itself
/// executes on one cycle, and the instruction from the OSR is executed on the
/// next cycle. [...] Delay cycles on the initial OUT are ignored".
fn out_exec_executes_its_data_in_the_next_cycle(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set pindirs, 1
            pull
            out exec, 16 [3]
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 10);
    let written = chip.cycles();
    // SET PINS, 1: pulled in the cycle of the write, shifted out in the next
    // and executed in the one after.
    write(&mut chip, TXF0, 0xE001);
    run_to(&mut chip, written + 5);
    assert_eq!(wave(&chip, OUT, written, 4), "LLLH");
    assert_eq!(read(&mut chip, SM0_ADDR), 3, "the executed instruction did not move on");
}

/// An instruction written to SMx_INSTR of a running state machine takes the
/// place of one cycle of its program, without its delay.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.7: "the state machine
/// immediately decodes and executes that instruction, rather than the
/// instruction it would have fetched from the PIO's instruction memory", and
/// "Delay cycles are ignored on instructions written to the INSTR register".
fn an_instruction_written_to_instr_takes_one_cycle_of_a_running_program(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set pindirs, 1
        .wrap_target
            set pins, 1
            set pins, 0
        .wrap
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_EXECCTRL, wrap(program.wrap_bottom, program.wrap_top));
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 5);
    // SET X, 1 [7], in cycle start + 5, in place of the SET PINS, 1 due then,
    // which follows in the next cycle.
    write(&mut chip, SM0_INSTR, 0xE721);
    run_to(&mut chip, start + 12);
    assert_eq!(wave(&chip, OUT, start + 2, 8), "HLHLLHLH");
}

/// A flag set and cleared by two state machines in the same cycle is set.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.7: "When a flag is both set
/// and cleared on the same cycle, the set takes precedence and the clear is
/// ignored".
fn a_flag_set_and_cleared_in_one_cycle_is_set(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            irq set 4
            irq clear 4
        "
    );
    load(&mut chip, &program.instructions);
    // SM0 sets the flag in every cycle, and SM1 clears it.
    write(&mut chip, SM0_EXECCTRL, wrap(0, 0));
    write(&mut chip, SM0_EXECCTRL + SM1, wrap(1, 1));
    write(&mut chip, SM0_INSTR + SM1, 0x0001);
    run_for(&mut chip, 1);
    let start = enable(&mut chip, 0b11);
    run_to(&mut chip, start + 10);
    assert_eq!(read(&mut chip, IRQ), 1 << 4);
    write(&mut chip, CTRL, 0b10);
    run_for(&mut chip, 2);
    assert_eq!(read(&mut chip, IRQ), 0, "SM1 alone clears it");
}

/// SM_RESTART clears the ISR, but not X.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 377: SM_RESTART clears "the
/// contents of the input shift register", and "the X/Y scratch registers are
/// not affected".
fn sm_restart_clears_the_isr_but_not_x(kind: Kind) {
    let (mut chip, _) = chip(kind);
    // SET X, 5 and IN X, 3.
    for instruction in [0xE025, 0x4023] {
        write(&mut chip, SM0_INSTR, instruction);
        run_for(&mut chip, 1);
    }
    enable(&mut chip, 1 << 4);
    // PUSH, MOV ISR, X and PUSH.
    for instruction in [0x8020, 0xA0C1, 0x8020] {
        write(&mut chip, SM0_INSTR, instruction);
        run_for(&mut chip, 1);
    }
    assert_eq!(read(&mut chip, RXF0), 0);
    assert_eq!(read(&mut chip, RXF0), 5);
    assert_eq!(read(&mut chip, CTRL), 0, "SM_RESTART clears itself");
}

/// PIO1 drives a pin with function 7, and PIO0 does not drive it then.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 280: PIO0 is function 6 and PIO1
/// function 7 of every pin of the user bank.
fn pio1_drives_a_pin_with_function_7(kind: Kind) {
    let (mut chip, _) = chip(kind);
    // SET PINDIRS, 1 and SET PINS, 1 on both blocks.
    for pio in [PIO0, PIO1] {
        chip.write(pio + SM0_PINCTRL, Size::Word, pins(OUT, 1)).unwrap();
        chip.write(pio + SM0_INSTR, Size::Word, 0xE081).unwrap();
    }
    run_for(&mut chip, 1);
    chip.write(PIO1 + SM0_INSTR, Size::Word, 0xE001).unwrap();
    run_for(&mut chip, 2);
    assert_eq!(wave(&chip, OUT, chip.cycles(), 1), "L", "PIO0's output");
    function(&mut chip, OUT, 7);
    assert_eq!(wave(&chip, OUT, chip.cycles(), 1), "H", "PIO1's output");
}

/// A PIO block held in reset stops driving its pins, and comes back with its
/// registers as after reset.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.14: RESET holds PIO0, bit 10,
/// in reset while it is set.
fn a_pio_block_held_in_reset_lets_its_pins_go(kind: Kind) {
    let (mut chip, _) = chip(kind);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    // SET PINDIRS, 1.
    write(&mut chip, SM0_INSTR, 0xE081);
    run_for(&mut chip, 2);
    assert_eq!(wave(&chip, OUT, chip.cycles(), 1), "L");
    chip.hold("PIO0");
    assert_eq!(wave(&chip, OUT, chip.cycles(), 1), "Z");
    chip.release("PIO0");
    assert_eq!(read(&mut chip, DBG_PADOE), 0);
    assert_eq!(read(&mut chip, SM0_PINCTRL), 0x1400_0000);
}

/// A read of an empty RX FIFO faults, as its data is undefined.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 382: "The data returned to the
/// system on a read from an empty FIFO is undefined".
fn a_read_of_an_empty_rx_fifo_is_not_modelled(kind: Kind) {
    let (mut chip, _) = chip(kind);
    assert_eq!(
        chip.read(PIO0 + RXF0, Size::Word),
        Err(unmodelled(
            kind,
            "PIO0",
            "a read of RXFn with the RX FIFO empty, whose data is undefined"
        ))
    );
}

/// A clock divider with INT 0 and FRAC not 0 faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 390: "If INT is 0, FRAC must also
/// be 0".
fn a_clock_divider_with_int_0_and_a_fraction_is_not_modelled(kind: Kind) {
    let (mut chip, _) = chip(kind);
    assert_eq!(
        chip.write(PIO0 + SM0_CLKDIV, Size::Word, 0x0000_8000),
        Err(unmodelled(kind, "PIO0", "a clock divider with INT 0 and FRAC not 0"))
    );
    write(&mut chip, SM0_CLKDIV, 0);
    assert_eq!(read(&mut chip, SM0_CLKDIV), 0);
}

/// A reserved encoding stops the block, and the next access to it faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.8.2: the operation 11 of MOV
/// is "Reserved".
fn a_reserved_instruction_faults_at_the_next_access(kind: Kind) {
    let (mut chip, _) = chip(kind);
    // MOV PINS, with the operation 11, and X as its source.
    write(&mut chip, INSTR_MEM0, 0xA019);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 4);
    assert_eq!(
        chip.read(PIO0 + CTRL, Size::Word),
        Err(unmodelled(kind, "PIO0", "MOV with the reserved operation 11"))
    );
}

/// INTR reads 0xf0 after reset: every TX FIFO is not full.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 408 gives INTR a reset of 0, but
/// its bits are status, and table 378 has FSTAT reset to 0x0f000f00, the TX
/// FIFOs empty and not full. Tables 409 to 414: IRQ0_INTE to IRQ1_INTS reset to
/// 0.
fn after_reset_intr_has_every_tx_fifo_not_full(kind: Kind) {
    let (mut chip, _) = chip(kind);
    assert_eq!(read(&mut chip, INTR), 0xF0);
    for register in [IRQ0_INTE, IRQ0_INTF, IRQ0_INTS, IRQ1_INTE, IRQ1_INTF, IRQ1_INTS] {
        assert_eq!(read(&mut chip, register), 0, "{register:#x}");
    }
}

/// INTR gives the RX FIFOs that are not empty, the TX FIFOs that are not full,
/// and the IRQ flags 0 to 3.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 408: SMn_RXNEMPTY are bits 3:0,
/// SMn_TXNFULL 7:4, and SMn 11:8. Section 3.4.9.2: "IRQ flags 4-7 are visible
/// only to the state machines; IRQ flags 0-3 can be routed out to system level
/// interrupts".
fn intr_gives_the_fifos_and_the_irq_flags_0_to_3(kind: Kind) {
    let (mut chip, _) = chip(kind);
    for word in 0..4 {
        write(&mut chip, TXF0, word);
    }
    assert_eq!(read(&mut chip, INTR), 0xE0);
    write(&mut chip, IRQ_FORCE, 0b1_0100);
    assert_eq!(read(&mut chip, INTR), 0x4E0);
    // PUSH on SM1.
    write(&mut chip, SM0_INSTR + SM1, 0x8020);
    run_for(&mut chip, 2);
    assert_eq!(read(&mut chip, INTR), 0x4E2);
}

/// IRQ0_INTS and IRQ1_INTS are INTR masked by their INTE, with their INTF
/// forced on. INTR and INTS are read-only.
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 409 to 414: IRQ0_INTE is the
/// "Interrupt Enable for irq0", IRQ0_INTF the "Interrupt Force for irq0", and
/// IRQ0_INTS the "Interrupt status after masking & forcing for irq0", and so
/// for irq1. Table 408: INTR is RO. RP2350-datasheet build f6dffdf503a8 tables
/// 1071 to 1077: they have four bits more.
fn ints_is_intr_masked_and_forced(kind: Kind) {
    let (mut chip, _) = chip(kind);
    write(&mut chip, IRQ0_INTE, 0xFFFF_FFFF);
    assert_eq!(read(&mut chip, IRQ0_INTE), kind.pick(0xFFF, 0xFFFF));
    assert_eq!(read(&mut chip, IRQ0_INTS), 0xF0);
    write(&mut chip, IRQ1_INTE, 0x110);
    write(&mut chip, IRQ1_INTF, 0x802);
    assert_eq!(read(&mut chip, IRQ1_INTF), 0x802);
    assert_eq!(read(&mut chip, IRQ1_INTS), 0x812);
    assert_eq!(read(&mut chip, IRQ0_INTF), 0);
    for register in [INTR, IRQ0_INTS, IRQ1_INTS] {
        assert_eq!(
            chip.write(PIO0 + offset(&chip, register), Size::Word, 0),
            Err(unmodelled(kind, "PIO0", "a write to a read-only register")),
            "{register:#x}"
        );
    }
}

/// Each block has two interrupts, IRQ_0 and IRQ_1, from 7 on, or on the RP2350
/// from 15 on.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 81: PIO0_IRQ_0 is 7, PIO0_IRQ_1 8,
/// PIO1_IRQ_0 9 and PIO1_IRQ_1 10. RP2350-datasheet build f6dffdf503a8 table
/// 95: PIO0_IRQ_0 is 15, and so on up to PIO2_IRQ_1, 20.
fn each_block_requests_its_two_interrupts(kind: Kind) {
    let blocks: &[u32] = kind.pick(&[PIO0, PIO1], &[PIO0, PIO1, PIO2]);
    let lines = blocks.iter().flat_map(|&block| [(block, IRQ0_INTF), (block, IRQ1_INTF)]);
    for (irq, (block, intf)) in (kind.pick(7, 15)..).zip(lines) {
        let (mut chip, _) = chip(kind);
        let register = block + offset(&chip, intf);
        chip.write(register, Size::Word, 0x100).unwrap();
        run_for(&mut chip, 4);
        assert_eq!(chip.interrupts(chip.cycles()), 1 << irq, "{block:#x} {intf:#x}");
    }
}

/// A state machine requests an interrupt by setting an IRQ flag, without an
/// access to the block.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.6: IRQ flags 0-3 serve for
/// "Asserting system level interrupts from a state machine program". Table 409:
/// IRQ0_INTE's SM0 enables flag 0.
fn a_state_machine_requests_an_interrupt_by_its_irq_flag(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            nop [20]
            irq 0
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, IRQ0_INTE, 0x100);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 15);
    assert!(!requests(&chip, 0));
    run_to(&mut chip, start + 30);
    assert!(requests(&chip, 0));
    assert_eq!(read(&mut chip, IRQ0_INTS), 0x100);
}

/// With SM0_RXNEMPTY enabled, the block requests its interrupt while the RX
/// FIFO holds a word.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.6.4: "If the SM0_RXNEMPTY bit
/// is set in the IRQ0_INTE register, then PIO will raise its first interrupt
/// request line whenever there is a character in state machine 0's RX FIFO".
fn rxnempty_requests_an_interrupt_while_the_rx_fifo_holds_a_word(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set x, 5 [20]
            in x, 32
            push
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, IRQ0_INTE, 0x001);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 15);
    assert!(!requests(&chip, 0));
    run_to(&mut chip, start + 40);
    assert!(requests(&chip, 0));
    assert_eq!(read(&mut chip, IRQ0_INTS), 1);
    assert_eq!(read(&mut chip, RXF0), 5);
    assert_eq!(read(&mut chip, IRQ0_INTS), 0);
}

/// JMP branches on !X, X!=Y, Y--, !Y and !OSRE as the datasheet gives them.
/// Each condition here shifts a 1 into the ISR when the branch is taken, and a
/// 0 when not.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.2.2: "!X: scratch X zero",
/// "Y--: scratch Y non-zero, prior to decrement", "X!=Y: scratch X not equal
/// scratch Y", "!OSRE: output shift register not empty", which "compares the
/// bits shifted out since the last PULL with the shift count threshold".
/// Section 3.2.3.3: "MOV OSR, ... clears the output shift counter to 0". X is 1
/// throughout, so IN X, 1 shifts in a 1.
fn jmp_takes_its_conditions(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set x, 1
            set y, 1
            mov osr, ~null
            jmp !x t1
            in null, 1
            jmp n1
        t1: in x, 1
        n1: jmp x!=y t2
            in null, 1
            jmp n2
        t2: in x, 1
        n2: jmp y-- t3
            in null, 1
            jmp n3
        t3: in x, 1
        n3: jmp !y t4
            in null, 1
            jmp n4
        t4: in x, 1
        n4: jmp !osre t5
            in null, 1
            jmp n5
        t5: in x, 1
        n5: out null, 32
            jmp !osre t6
            in null, 1
            jmp n6
        t6: in x, 1
        n6: push
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_SHIFTCTRL, OUT_SHIFTDIR);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 30);
    assert_eq!(read(&mut chip, RXF0), 0b001110);
}

/// WAIT PIN waits on the pin its index selects from IN_BASE up.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.3.2: "the pin is selected by
/// adding Index to the PINCTRL_IN_BASE configuration, modulo 32".
fn wait_pin_counts_from_in_base(kind: Kind) {
    let program = pio_asm!(
        "
            wait 1 pin 1
            set x, 1
            mov isr, x
            push
        hang:
            jmp hang
        "
    );
    for (drive, words) in [(Drive::Low, 0), (Drive::High, 1)] {
        let (mut chip, host) = chip(kind);
        chip.sim().drive(host, drive);
        load(&mut chip, &program.instructions);
        write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
        let start = enable(&mut chip, 1);
        run_to(&mut chip, start + 10);
        assert_eq!(read(&mut chip, FLEVEL), words << 4, "{drive:?}");
    }
}

/// PUSH IFFULL pushes only once PUSH_THRESH bits are in the ISR.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.6.2: "IfFull: If 1, do
/// nothing unless the total input shift count has reached its threshold,
/// SHIFTCTRL_PUSH_THRESH". Section 3.4.4.2: IN increases "the input shift count
/// by Bit count".
fn push_iffull_waits_for_the_threshold(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set x, 5
            in x, 4
            push iffull
            mov y, isr
            in x, 4
            push iffull
            mov isr, y
            push
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    // PUSH_THRESH of 8, shifting left.
    write(&mut chip, SM0_SHIFTCTRL, OUT_SHIFTDIR | 8 << 20);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 12);
    assert_eq!(read(&mut chip, RXF0), 0x55, "the second PUSH IFFULL");
    assert_eq!(read(&mut chip, RXF0), 5, "the ISR the first left alone");
}

/// A nonblocking PUSH to a full RX FIFO drops the ISR, clears it and sets
/// RXSTALL.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.6.2: "If the Block bit is
/// not set, the PUSH does not stall on a full RX FIFO [...] The FIFO state and
/// contents are unchanged when this happens. The ISR is still cleared to
/// all-zeroes, and the FDEBUG_RXSTALL flag is set".
fn a_nonblocking_push_to_a_full_fifo_drops_the_isr(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set x, 3
        loop:
            mov isr, x
            push noblock
            jmp x-- loop
            push
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 20);
    assert_eq!(read(&mut chip, FDEBUG), 1, "RXSTALL of SM0");
    for word in [3, 2, 1, 0] {
        assert_eq!(read(&mut chip, RXF0), word);
    }
    run_for(&mut chip, 2);
    assert_eq!(read(&mut chip, RXF0), 0, "the ISR, cleared by the dropped PUSH");
}

/// MOV EXEC executes a register as an instruction, and OUT PC jumps to the
/// address it shifts out.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.8.2: "MOV EXEC has the same
/// behaviour as OUT EXEC". Section 3.4.5.2: "OUT PC behaves as an unconditional
/// jump to an address shifted out from the OSR".
fn mov_exec_and_out_pc_take_their_data(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            pull
            mov exec, osr
            pull
            out pc, 5
            set y, 1
        target:
            mov isr, x
            push
            mov isr, y
            push
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    // SET X, 9, and the address of `target`.
    write(&mut chip, TXF0, 0xE029);
    write(&mut chip, TXF0, 5);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 12);
    assert_eq!(read(&mut chip, RXF0), 9);
    assert_eq!(read(&mut chip, RXF0), 0, "the jump passed over SET Y");
}

/// Joined to RX, the RX FIFO takes eight words and the TX FIFO is full and
/// empty at once.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.3: "The converse is true if
/// joining to RX: the TX FIFO is unavailable, and the TXFULL and TXEMPTY bits
/// for this state machine will both be set in FSTAT".
fn a_fifo_joined_to_rx_takes_eight_words(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
        loop:
            push
            jmp loop
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | 1 << 31);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 40);
    assert_eq!(read(&mut chip, FLEVEL), 8 << 4);
    assert_eq!(read(&mut chip, FSTAT), 0x0F01_0E01, "TX0 full and empty, RX0 full");
}

/// A pin whose pad has its input disabled is low to a state machine, which
/// sees the pin once the input is enabled.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 346: IE, bit 6 of a pad's
/// control, is "Input enable". What a peripheral gets without it is as on an
/// RP2040 B1, where INTOPERI of GPIOx_STATUS is clear then.
fn a_pad_with_its_input_disabled_is_low_to_a_state_machine(kind: Kind) {
    let (mut chip, _) = chip(kind);
    // GPIO2 pulled up, without its input.
    pad(&mut chip, OUT, 0x1A);
    // WAIT 1 GPIO 2, and IRQ SET 0.
    load(&mut chip, &[0x2082, 0xC000]);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 40);
    assert_eq!(read(&mut chip, IRQ), 0);
    pad(&mut chip, OUT, 0x5A);
    let at = chip.cycles();
    run_to(&mut chip, at + 10);
    assert_eq!(read(&mut chip, IRQ), 1);
}

/// SIDESET_COUNT and SET_COUNT above 5 and OUT_COUNT above 32 fault.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 395: SIDESET_COUNT has a "maximum
/// of 5", SET_COUNT is "In the range 0 to 5 inclusive", and OUT_COUNT "In the
/// range 0 to 32 inclusive".
fn a_pin_count_out_of_its_range_is_not_modelled(kind: Kind) {
    let (mut chip, _) = chip(kind);
    for pinctrl in [6 << 29, 6 << 26, 33 << 20] {
        assert_eq!(
            chip.write(PIO0 + SM0_PINCTRL, Size::Word, pinctrl),
            Err(unmodelled(kind, "PIO0", "a pin count out of its range")),
            "{pinctrl:#x}"
        );
    }
    write(&mut chip, SM0_PINCTRL, 5 << 29 | 5 << 26 | 32 << 20);
}

/// An instruction written to SMx_INSTR whose outcome the datasheet leaves open
/// stops the block: one that stalls on a disabled state machine, and one
/// written while the latch holds one of MOV EXEC.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.7: "If an instruction
/// written to INSTR stalls, it is stored in the same instruction latch used by
/// OUT EXEC and MOV EXEC, and will overwrite an in-progress instruction there.
/// If EXEC instructions are used, instructions written to INSTR must not stall"
/// .
fn a_forced_instruction_with_an_open_outcome_is_not_modelled(kind: Kind) {
    let (mut disabled, _) = chip(kind);
    // PULL, with the TX FIFO empty, on a disabled state machine.
    write(&mut disabled, SM0_INSTR, 0x80A0);
    run_for(&mut disabled, 2);
    let what = "an instruction written to SMx_INSTR of a disabled state machine that stalls";
    assert_eq!(disabled.read(PIO0 + CTRL, Size::Word), Err(unmodelled(kind, "PIO0", what)));

    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            pull
            mov exec, osr
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    // PULL, which finds the TX FIFO empty.
    write(&mut chip, TXF0, 0x80A0);
    enable(&mut chip, 1);
    run_for(&mut chip, 5);
    // SET X, 1, while the PULL of the MOV EXEC waits.
    write(&mut chip, SM0_INSTR, 0xE021);
    run_for(&mut chip, 2);
    let what = "an instruction written to SMx_INSTR while one of OUT EXEC or MOV EXEC waits in \
                the instruction latch";
    assert_eq!(chip.read(PIO0 + CTRL, Size::Word), Err(unmodelled(kind, "PIO0", what)));
}

/// A reset of the chip leaves the PIO blocks driving nothing and requesting no
/// interrupt.
fn a_reset_of_the_chip_stops_the_pio_driving(kind: Kind) {
    let (mut chip, _) = chip(kind);
    write(&mut chip, IRQ0_INTF, 0x100);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    // SET PINDIRS, 1.
    write(&mut chip, SM0_INSTR, 0xE081);
    run_for(&mut chip, 4);
    let oe = chip.nets().find("PIO0_OE2").unwrap();
    assert_eq!(chip.nets().level(oe), Level::High);
    assert!(requests(&chip, 0));
    chip.reset();
    assert_eq!(chip.nets().level(oe), Level::Low);
    run_for(&mut chip, 5);
    assert!(!requests(&chip, 0));
}

/// Side-set changes a pin in the same cycle as the instruction it comes with:
/// spi_tx_fast puts out a data bit together with the falling edge of the clock,
/// a bit every two cycles.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.1: "a clock transition
/// (toggling 1->0 or 0->1) must be simultaneous with a data transition [...] an
/// OUT with a side-set would achieve both of these at once", and the program
/// spi_tx_fast, "with an output of one bit per two system clock cycles".
/// Section 3.4.1: "Up to 5 MSBs, set by SIDESET_COUNT, encode a side-set".
fn side_set_changes_a_pin_with_its_instruction(kind: Kind) {
    let (mut chip, _) = chip(kind);
    clocked_pins(&mut chip);
    let program = pio_asm!(
        "
        .side_set 1
        loop:
            out pins, 1 side 0
            jmp loop side 1
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_PINCTRL, clocked(program.sideset_count));
    let execctrl =
        side_wrap(program.wrap_bottom, program.wrap_top, program.side_en, program.side_pindir);
    write(&mut chip, SM0_EXECCTRL, execctrl);
    // SET PINDIRS, 3, with a side-set of 0.
    write(&mut chip, SM0_INSTR, 0xE083);
    run_for(&mut chip, 1);
    write(&mut chip, TXF0, 0b0110);
    // PULL.
    write(&mut chip, SM0_INSTR, 0x80A0);
    run_for(&mut chip, 1);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 9);
    assert_eq!(wave(&chip, CLOCK, start, 8), "LLHLHLHL");
    assert_eq!(wave(&chip, DATA, start, 8), "LLLHHHHL");
}

/// manual_pull shifts out four bits of each word with a clock, a bit every four
/// cycles, and stalls with the clock high: side-set takes place on the first
/// cycle of an instruction that stalls.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.4: the program manual_pull
/// "shifts out 4 bits from each FIFO word, with an accompanying bit clock, at a
/// constant rate of 1 bit per 4 cycles. When the TX FIFO is empty, it stalls
/// with the clock high", and figure 43. Section 3.2.4: "Side-set [...] is not
/// affected by stalls, and always takes place on the first cycle of the
/// attached instruction". Table 391: with SIDE_EN, "the MSB of the
/// Delay/Side-set instruction field is used as side-set enable".
fn manual_pull_stalls_with_the_clock_high(kind: Kind) {
    let (mut chip, _) = chip(kind);
    clocked_pins(&mut chip);
    let program = pio_asm!(
        "
        .side_set 1 opt
        .wrap_target
            set x, 2
            pull side 1 [1]
        bitloop:
            out pins, 1 side 0 [1]
            jmp x-- bitloop side 1 [1]
            out pins, 1 side 0
        .wrap
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_PINCTRL, clocked(program.sideset_count));
    let execctrl =
        side_wrap(program.wrap_bottom, program.wrap_top, program.side_en, program.side_pindir);
    write(&mut chip, SM0_EXECCTRL, execctrl);
    // SET PINDIRS, 3, without a side-set.
    write(&mut chip, SM0_INSTR, 0xE083);
    write(&mut chip, TXF0, 0b1010);
    run_for(&mut chip, 1);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 40);
    assert_eq!(wave(&chip, CLOCK, start, 22), "LLHHLLHHLLHHLLHHLLHHHH");
    assert_eq!(wave(&chip, DATA, start, 22), "LLLLLLLLHHHHLLLLHHHHHH");
    assert_eq!(wave(&chip, CLOCK, start + 22, 18), "HHHHHHHHHHHHHHHHHH");
}

/// With SIDE_EN, an instruction whose enable bit is clear leaves the side-set
/// pins alone, and the bits of the field below the side-set are its delay.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.1: "Side-set takes place on
/// instructions where the enable is high". Section 3.4.1: "Up to 5 LSBs (5
/// minus SIDESET_COUNT) encode a number of idle cycles". Table 395:
/// SIDESET_COUNT is "Inclusive of the enable bit".
fn side_set_with_an_enable_bit_is_optional(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
        .side_set 1 opt
        .wrap_target
            nop side 1
            nop [2]
            nop side 0
        .wrap
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1) | side_set(program.sideset_count, OUT));
    let execctrl =
        side_wrap(program.wrap_bottom, program.wrap_top, program.side_en, program.side_pindir);
    write(&mut chip, SM0_EXECCTRL, execctrl);
    // SET PINDIRS, 1, without a side-set.
    write(&mut chip, SM0_INSTR, 0xE081);
    run_for(&mut chip, 1);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 10);
    assert_eq!(wave(&chip, OUT, start, 8), "LHHHHLHH");
}

/// With SIDE_PINDIR, side-set drives the pin directions rather than the levels.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 391: SIDE_PINDIR, "If 1, side-set
/// data is asserted to pin directions, instead of pin values".
fn side_set_to_the_pin_directions_drives_and_releases_a_pin(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
        .side_set 1 pindirs
        .wrap_target
            nop side 1
            nop side 0
        .wrap
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_PINCTRL, side_set(program.sideset_count, OUT));
    let execctrl =
        side_wrap(program.wrap_bottom, program.wrap_top, program.side_en, program.side_pindir);
    write(&mut chip, SM0_EXECCTRL, execctrl);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 10);
    assert_eq!(wave(&chip, OUT, start, 8), "ZLZLZLZL");
}

/// Where a side-set and a SET of the same state machine write the same pin, the
/// side-set wins.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.1: "If side-set and an OUT
/// or SET write to the same pin simultaneously, the side-set data is used".
fn side_set_takes_precedence_over_set(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
        .side_set 1
        .wrap_target
            set pins, 1 side 0
            set pins, 0 side 1
        .wrap
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1) | side_set(program.sideset_count, OUT));
    let execctrl =
        side_wrap(program.wrap_bottom, program.wrap_top, program.side_en, program.side_pindir);
    write(&mut chip, SM0_EXECCTRL, execctrl);
    // SET PINDIRS, 1, with a side-set of 0.
    write(&mut chip, SM0_INSTR, 0xE081);
    run_for(&mut chip, 1);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 10);
    assert_eq!(wave(&chip, OUT, start, 8), "LLHLHLHL");
}

/// A stalled instruction side-sets in its first cycle only, so that a
/// lower-numbered state machine can write the pin in the cycles after.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.4: side-set "always takes
/// place on the first cycle of the attached instruction". Section 3.5.6.1: "For
/// each GPIO, PIO collates the writes from all four state machines, and applies
/// the write from the highest-numbered state machine".
fn a_stalled_instruction_side_sets_in_its_first_cycle_only(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let waits = pio_asm!(
        "
        .side_set 1
            wait 1 gpio 3 side 1
        "
    );
    let sets = pio_asm!(
        "
            nop [3]
        .wrap_target
            set pins, 0
        .wrap
        "
    );
    load(&mut chip, &waits.instructions);
    load_at(&mut chip, 1, &sets.instructions);
    write(&mut chip, SM0_PINCTRL + SM1, side_set(waits.sideset_count, OUT));
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    write(&mut chip, SM0_EXECCTRL, wrap(1 + sets.wrap_bottom, 1 + sets.wrap_top));
    // SET PINDIRS, 1, then JMP 1, on SM0.
    write(&mut chip, SM0_INSTR, 0xE081);
    run_for(&mut chip, 1);
    write(&mut chip, SM0_INSTR, 0x0001);
    run_for(&mut chip, 1);
    let start = enable(&mut chip, 0b11);
    run_to(&mut chip, start + 10);
    assert_eq!(wave(&chip, OUT, start, 8), "LHHHHLLL");
}

/// An instruction written to SMx_INSTR side-sets as one from the instruction
/// memory does.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.1: "Any instruction can be
/// combined with side-set". Section 3.5.7: the system can write instructions to
/// SMx_INSTR "for immediate execution".
fn an_instruction_written_to_instr_side_sets(kind: Kind) {
    let (mut chip, _) = chip(kind);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1) | side_set(1, OUT));
    let start = chip.cycles();
    // SET PINDIRS, 1, with a side-set of 0, then NOP (MOV Y, Y) with a side-set
    // of 1.
    write(&mut chip, SM0_INSTR, 0xE081);
    run_to(&mut chip, start + 1);
    write(&mut chip, SM0_INSTR, 0xB042);
    run_to(&mut chip, start + 4);
    assert_eq!(wave(&chip, OUT, start, 3), "ZLH");
}

/// auto_push_pull, with the words written to the TX FIFO before it starts, from
/// the cycle it returns.
fn auto_push_pull(kind: Kind, words: &[u32]) -> (Chip, u64) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
        .wrap_target
            out x, 32
            in x, 32
        .wrap
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | AUTOPUSH | AUTOPULL);
    write(&mut chip, SM0_EXECCTRL, wrap(program.wrap_bottom, program.wrap_top));
    for &word in words {
        write(&mut chip, TXF0, word);
    }
    let start = enable(&mut chip, 1);
    (chip, start)
}

/// auto_push_pull loops words from the TX FIFO back to the RX FIFO, a word
/// every two cycles. The first OUT finds the OSR empty and stalls for a cycle,
/// though the TX FIFO has a word. The OUTs after it refill the OSR in the cycle
/// that they shift it out.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.4: the program
/// auto_push_pull, "with a throughput of one word per two clocks", and figure
/// 44. Section 3.5.4.2: on OUT cycles, "if osr count >= threshold: if tx fifo
/// not empty: osr = pull() [...] stall", and "The hardware is capable of
/// refilling the OSR simultaneously with shifting out the last of the shift
/// data [...] However, it cannot fill an empty OSR and 'OUT' it on the same
/// cycle". Section 3.5.4.1: "if isr count >= threshold: [...] push(isr)". Table
/// 392: a threshold of 0 is 32.
fn auto_push_pull_loops_a_word_back_every_two_cycles(kind: Kind) {
    for cycles in 1..9 {
        let (mut chip, start) = auto_push_pull(kind, &[11, 22, 33]);
        run_to(&mut chip, start + cycles);
        // An access may come a cycle or two after the edge it is meant for.
        let at = chip.cycles() - start;
        // The OUT stalls in cycle 0, and the INs push in cycles 2, 4 and 6.
        let pushed = [2, 4, 6].into_iter().filter(|&push| push < at).count();
        assert_eq!(read(&mut chip, FLEVEL) >> 4 & 0xF, pushed as u32, "{at}");
    }
    let (mut chip, start) = auto_push_pull(kind, &[11, 22, 33]);
    run_to(&mut chip, start + 20);
    assert_eq!([0; 3].map(|_| read(&mut chip, RXF0)), [11, 22, 33]);
}

/// An OUT that stalls for autopull sets TXSTALL only if the TX FIFO is empty.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 379: TXSTALL, "State machine has
/// stalled on empty TX FIFO during [...] an OUT with autopull enabled".
fn an_out_sets_txstall_only_on_an_empty_tx_fifo(kind: Kind) {
    let program = pio_asm!(
        "
            out x, 32
        hang:
            jmp hang
        "
    );
    for (words, fdebug) in [(&[11][..], 0), (&[], TXSTALL)] {
        let (mut chip, _) = chip(kind);
        load(&mut chip, &program.instructions);
        write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | AUTOPULL);
        for &word in words {
            write(&mut chip, TXF0, word);
        }
        enable(&mut chip, 1);
        run_for(&mut chip, 10);
        assert_eq!(read(&mut chip, FDEBUG), fdebug, "{words:?}");
    }
}

/// An IN that reaches the push threshold with the RX FIFO full stalls and sets
/// RXSTALL, until a read makes room.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.4.1: "if isr count >=
/// threshold: if rx fifo is full: stall". Table 379: RXSTALL, "State machine
/// has stalled on full RX FIFO during [...] an IN with autopush enabled".
fn autopush_stalls_on_a_full_rx_fifo(kind: Kind) {
    let (mut chip, _) = auto_push_pull(kind, &[1, 2, 3, 4]);
    run_for(&mut chip, 20);
    assert_eq!(read(&mut chip, FDEBUG), TXSTALL);
    write(&mut chip, FDEBUG, TXSTALL);
    write(&mut chip, TXF0, 5);
    run_for(&mut chip, 20);
    assert_eq!(read(&mut chip, FLEVEL), 0x40);
    assert_eq!(read(&mut chip, FDEBUG), RXSTALL);
    assert_eq!(read(&mut chip, RXF0), 1);
    run_for(&mut chip, 2);
    assert_eq!(read(&mut chip, FLEVEL), 0x40);
    assert_eq!([0; 4].map(|_| read(&mut chip, RXF0)), [2, 3, 4, 5]);
}

/// Autopush pushes on the IN that brings the input shift count to the
/// threshold, and clears the ISR.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.4.1: "if isr count >=
/// threshold: [...] push(isr); isr = 0; isr count = 0". Table 392: PUSH_THRESH,
/// the "Number of bits shifted into ISR before autopush".
fn autopush_pushes_at_its_threshold(kind: Kind) {
    let program = pio_asm!(
        "
            set x, 10
        .wrap_target
            in x, 4
        .wrap
        "
    );
    for cycles in 1..8 {
        let (mut chip, _) = chip(kind);
        load(&mut chip, &program.instructions);
        write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | AUTOPUSH | 8 << PUSH_THRESH);
        write(&mut chip, SM0_EXECCTRL, wrap(program.wrap_bottom, program.wrap_top));
        let start = enable(&mut chip, 1);
        run_to(&mut chip, start + cycles);
        // An access may come a cycle or two after the edge it is meant for.
        let at = chip.cycles() - start;
        // SET X in cycle 0, and every second IN pushes, in cycles 2, 4, 6 and
        // 8.
        let pushed = [2, 4, 6, 8].into_iter().filter(|&push| push < at).count();
        assert_eq!(read(&mut chip, FLEVEL), (pushed as u32) << 4, "{at}");
        for _ in 0..pushed {
            assert_eq!(read(&mut chip, RXF0), 0xAA00_0000, "{at}");
        }
    }
}

/// The autopull program shifts out a word of four bits after another with a
/// clock, and stalls with the clock low once the TX FIFO is empty.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.4: the program autopull, in
/// which "the hardware automatically pulls once the programmable threshold,
/// SHIFCTRL_PULL_THRESH, is reached", and which "stalls with the clock output
/// low". Section 3.5.4.2: on OUT cycles, "output(osr) [...] if osr count >=
/// threshold: if tx fifo not empty: osr = pull()".
fn autopull_refills_the_osr_at_its_threshold(kind: Kind) {
    let (mut chip, _) = chip(kind);
    clocked_pins(&mut chip);
    let program = pio_asm!(
        "
        .side_set 1
        .wrap_target
            out pins, 1 side 0 [1]
            nop side 1 [1]
        .wrap
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_PINCTRL, clocked(program.sideset_count));
    let execctrl =
        side_wrap(program.wrap_bottom, program.wrap_top, program.side_en, program.side_pindir);
    write(&mut chip, SM0_EXECCTRL, execctrl);
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | AUTOPULL | 4 << PULL_THRESH);
    // SET PINDIRS, 3, with a side-set of 0.
    write(&mut chip, SM0_INSTR, 0xE083);
    write(&mut chip, TXF0, 0b0101);
    write(&mut chip, TXF0, 0b0011);
    run_for(&mut chip, 1);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 50);
    let clock = format!("LLLL{}", "HHLL".repeat(8));
    assert_eq!(wave(&chip, CLOCK, start, 36), clock);
    assert_eq!(wave(&chip, DATA, start, 36), "LLHHHHLLLLHHHHLLLLHHHHHHHHLLLLLLLLLL");
    assert_eq!(wave(&chip, CLOCK, start + 36, 14), "LLLLLLLLLLLLLL");
    assert_eq!(read(&mut chip, FDEBUG), TXSTALL);
}

/// An OUT that reaches the pull threshold refills the OSR in the same cycle, so
/// that OUTs back to back put out a word each, in every cycle.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.4.2: "The hardware is
/// capable of refilling the OSR simultaneously with shifting out the last of
/// the shift data". Table 392: AUTOPULL, "Pull automatically [...] on or
/// following an OUT instruction which causes the output shift counter
/// to reach or exceed PULL_THRESH".
fn an_out_refills_the_osr_in_its_own_cycle(kind: Kind) {
    let (mut chip, _) = chip(kind);
    clocked_pins(&mut chip);
    let program = pio_asm!(
        "
        .wrap_target
            out pins, 1
        .wrap
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_PINCTRL, clocked(0));
    write(&mut chip, SM0_EXECCTRL, wrap(program.wrap_bottom, program.wrap_top));
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | AUTOPULL | 1 << PULL_THRESH);
    // SET PINDIRS, 3.
    write(&mut chip, SM0_INSTR, 0xE083);
    for word in [1, 0, 1, 1] {
        write(&mut chip, TXF0, word);
    }
    run_for(&mut chip, 1);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 8);
    // The first OUT stalls in cycle 0, to pull the first word.
    assert_eq!(wave(&chip, DATA, start, 6), "LLHLHH");
}

/// Run `instructions`, which put out a bit on [`DATA`] every eight cycles, with
/// autopull at a threshold of 4, the word 0b0101 in the TX FIFO, and 0b0011
/// written in the seven cycles between the OUT of its last bit and the next
/// OUT. Give [`DATA`] from the edge after that next OUT.
fn autopull_between(kind: Kind, instructions: &[u16], wrap_bottom: u8, wrap_top: u8) -> String {
    let (mut chip, _) = chip(kind);
    clocked_pins(&mut chip);
    load(&mut chip, instructions);
    write(&mut chip, SM0_PINCTRL, clocked(0));
    write(&mut chip, SM0_EXECCTRL, wrap(wrap_bottom, wrap_top));
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | AUTOPULL | 4 << PULL_THRESH);
    // SET PINDIRS, 3.
    write(&mut chip, SM0_INSTR, 0xE083);
    write(&mut chip, TXF0, 0b0101);
    run_for(&mut chip, 1);
    let start = enable(&mut chip, 1);
    // The OUT stalls in cycle 0, puts out the bits in cycles 1, 9, 17 and 25,
    // and the next OUT comes in cycle 33. An access may come a cycle or two
    // after the edge it is meant for.
    run_to(&mut chip, start + 28);
    assert!((28..=30).contains(&(chip.cycles() - start)));
    write(&mut chip, TXF0, 0b0011);
    run_to(&mut chip, start + 40);
    wave(&chip, DATA, start + 34, 4)
}

/// Autopull also takes place in the cycles between two OUTs, in delay cycles
/// and in other instructions, so that a word that arrives there does not stall
/// the next OUT.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.4.2: "On non-'OUT' cycles,
/// the hardware performs the equivalent of [...] if osr count >= threshold: if
/// tx fifo not empty: osr = pull()", and "An autopull can therefore occur at
/// any point between two 'OUT's, depending on when the data arrives in the
/// FIFO".
fn autopull_takes_place_between_outs(kind: Kind) {
    let delays = pio_asm!(
        "
        .wrap_target
            out pins, 1 [7]
        .wrap
        "
    );
    let nops = pio_asm!(
        "
        .wrap_target
            out pins, 1
            nop
            nop
            nop
            nop
            nop
            nop
            nop
        .wrap
        "
    );
    // The last bit of the first word is 0, and the first of the second 1.
    let waves = [
        autopull_between(kind, &delays.instructions, delays.wrap_bottom, delays.wrap_top),
        autopull_between(kind, &nops.instructions, nops.wrap_bottom, nops.wrap_top),
    ];
    assert_eq!(waves, ["HHHH", "HHHH"]);
}

/// With autopull, PULL does nothing while the OSR is full.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.4.2: "When autopull is
/// enabled, the behaviour of 'PULL' is altered: it becomes a no-op if the OSR
/// is full". Figure 44: "OSR Count (0=full)".
fn pull_with_autopull_leaves_a_full_osr(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            pull
            pull
            out x, 32
            in x, 32
            push
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | AUTOPULL);
    write(&mut chip, TXF0, 11);
    write(&mut chip, TXF0, 22);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 10);
    assert_eq!(read(&mut chip, RXF0), 11);
    // The OUT refilled the OSR with the second word.
    assert_eq!(read(&mut chip, FLEVEL), 0);
}

/// With OUT_STICKY, a state machine goes on writing its latest SET in the
/// cycles after, so that it wins its pins over a lower-numbered state machine,
/// until SM_RESTART.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 391: OUT_STICKY, "Continuously
/// assert the most recent OUT/SET to the pins". Section 3.5.6.1: PIO "applies
/// the write from the highest-numbered state machine". Table 377: SM_RESTART
/// clears "any pin write left asserted due to OUT_STICKY".
fn out_sticky_asserts_the_latest_set_in_every_cycle(kind: Kind) {
    let waits = pio_asm!(
        "
            set pins, 0
            wait 1 gpio 3
        "
    );
    let sets = pio_asm!(
        "
            nop [2]
        .wrap_target
            set pins, 1
        .wrap
        "
    );
    for (sticky, expected) in [(0, "LLLLHHHH"), (OUT_STICKY, "LLLLLLLL")] {
        let (mut chip, _) = chip(kind);
        load(&mut chip, &waits.instructions);
        load_at(&mut chip, 2, &sets.instructions);
        write(&mut chip, SM0_PINCTRL + SM1, pins(OUT, 1));
        write(&mut chip, SM0_EXECCTRL + SM1, EXECCTRL_RESET | sticky);
        write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
        write(&mut chip, SM0_EXECCTRL, wrap(2 + sets.wrap_bottom, 2 + sets.wrap_top));
        // SET PINDIRS, 1, then JMP 2, on SM0.
        write(&mut chip, SM0_INSTR, 0xE081);
        run_for(&mut chip, 1);
        write(&mut chip, SM0_INSTR, 0x0002);
        run_for(&mut chip, 1);
        let start = enable(&mut chip, 0b11);
        run_to(&mut chip, start + 10);
        assert_eq!(wave(&chip, OUT, start, 8), expected, "{sticky:#x}");
        // SM_RESTART of SM1, which goes on waiting.
        write(&mut chip, CTRL, 0b10_0011);
        run_for(&mut chip, 4);
        assert_eq!(wave(&chip, OUT, chip.cycles() - 1, 1), "H", "{sticky:#x}");
    }
}

/// With INLINE_OUT_EN, the bit OUT_EN_SEL of an OUT's data enables its write,
/// and with OUT_STICKY an OUT whose enable is clear ends the state machine's
/// sticky write.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 391: INLINE_OUT_EN, "If 1, use a
/// bit of OUT data as an auxiliary write enable. When used in conjunction with
/// OUT_STICKY, writes with an enable of 0 will deassert the latest pin write".
/// OUT_EN_SEL: "Which data bit to use for inline OUT enable".
fn inline_out_en_enables_an_out_by_a_bit_of_its_data(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let outs = pio_asm!(
        "
            out pins, 2 [3]
            out pins, 2
        hang:
            jmp hang
        "
    );
    let sets = pio_asm!(
        "
        .wrap_target
            set pins, 1
        .wrap
        "
    );
    load(&mut chip, &outs.instructions);
    load_at(&mut chip, 3, &sets.instructions);
    write(&mut chip, SM0_PINCTRL + SM1, 1 << 20 | OUT);
    let execctrl = EXECCTRL_RESET | OUT_STICKY | INLINE_OUT_EN | 1 << OUT_EN_SEL;
    write(&mut chip, SM0_EXECCTRL + SM1, execctrl);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    write(&mut chip, SM0_EXECCTRL, wrap(3 + sets.wrap_bottom, 3 + sets.wrap_top));
    // Low with the enable, then low without it.
    write(&mut chip, TXF0 + 4, 0b0010);
    // PULL on SM1, and SET PINDIRS, 1, then JMP 3, on SM0.
    write(&mut chip, SM0_INSTR + SM1, 0x80A0);
    write(&mut chip, SM0_INSTR, 0xE081);
    run_for(&mut chip, 1);
    write(&mut chip, SM0_INSTR, 0x0003);
    run_for(&mut chip, 1);
    let start = enable(&mut chip, 0b11);
    run_to(&mut chip, start + 10);
    assert_eq!(wave(&chip, OUT, start, 8), "LLLLLHHH");
}

/// A MOV from the OSR with autopull, which the datasheet leaves undefined,
/// stops the block.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.4.2: "a 'MOV' from the OSR
/// is undefined whilst autopull is enabled".
fn a_mov_from_the_osr_with_autopull_is_not_modelled(kind: Kind) {
    let (mut chip, _) = chip(kind);
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | AUTOPULL);
    // MOV X, OSR.
    write(&mut chip, SM0_INSTR, 0xA027);
    run_for(&mut chip, 2);
    assert_eq!(
        chip.read(PIO0 + CTRL, Size::Word),
        Err(unmodelled(kind, "PIO0", "MOV from the OSR with autopull, which is undefined"))
    );
}

/// INLINE_OUT_EN holds for a MOV to the pins as for an OUT, and not for a SET.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 391: INLINE_OUT_EN, "If 1, use a
/// bit of OUT data as an auxiliary write enable". It does not mention MOV and
/// SET, which are as an RP2040 B1 has them.
fn inline_out_en_enables_a_mov_to_the_pins_but_not_a_set(kind: Kind) {
    for value in 0..4 {
        let (mut chip, _) = chip(kind);
        write(&mut chip, SM0_PINCTRL, pins(OUT, 2));
        // The enable is bit 1 of the data.
        write(&mut chip, SM0_EXECCTRL, EXECCTRL_RESET | INLINE_OUT_EN | 1 << OUT_EN_SEL);
        // SET X, SET PINS, MOV PINS, X after SET PINS, 0.
        for (instruction, expected) in [
            (0xE020 | value, 0),
            (0xE000 | value, value),
            (0xE000, 0),
            (0xA001, if value & 2 != 0 { value } else { 0 }),
        ] {
            write(&mut chip, SM0_INSTR, instruction);
            run_for(&mut chip, 2);
            let out = read(&mut chip, DBG_PADOUT) >> OUT;
            assert_eq!(out, expected, "{instruction:#x} with {value}");
        }
    }
}

/// With OUT_STICKY, a state machine that is disabled goes on writing its latest
/// SET.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 391: OUT_STICKY, "Continuously
/// assert the most recent OUT/SET to the pins". It does not say what a disabled
/// state machine does, which is as an RP2040 B1 has it.
fn a_disabled_state_machine_goes_on_writing_with_out_sticky(kind: Kind) {
    for (sticky, expected) in [(0, 0), (OUT_STICKY, 1)] {
        let (mut chip, _) = chip(kind);
        write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
        write(&mut chip, SM0_PINCTRL + SM1, pins(OUT, 1));
        write(&mut chip, SM0_EXECCTRL, EXECCTRL_RESET | sticky);
        // SET PINS, 1 on SM0, and then SET PINS, 0 on SM1.
        write(&mut chip, SM0_INSTR, 0xE001);
        run_for(&mut chip, 2);
        write(&mut chip, SM0_INSTR + SM1, 0xE000);
        run_for(&mut chip, 4);
        assert_eq!(read(&mut chip, DBG_PADOUT) >> OUT, expected, "{sticky:#x}");
    }
}

/// A stalled instruction side-sets again after one that was written to
/// SMx_INSTR.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.4: side-set "always takes
/// place on the first cycle of the attached instruction". It does not say
/// whether the instruction begins anew, which an RP2040 B1 has it do.
fn a_stalled_instruction_side_sets_again_after_one_written_to_instr(kind: Kind) {
    let (mut chip, _) = chip(kind);
    // PULL with a side-set of 1, of one bit.
    load(&mut chip, &[0x90A0]);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1) & !(0x1F << 20) | side_set(1, OUT));
    enable(&mut chip, 1);
    run_for(&mut chip, 4);
    assert_eq!(read(&mut chip, DBG_PADOUT) >> OUT, 1);
    enable(&mut chip, 0);
    // SET PINS, 0, with a side-set of 0.
    write(&mut chip, SM0_INSTR, 0xE000);
    run_for(&mut chip, 4);
    assert_eq!(read(&mut chip, DBG_PADOUT) >> OUT, 0);
    enable(&mut chip, 1);
    run_for(&mut chip, 4);
    assert_eq!(read(&mut chip, DBG_PADOUT) >> OUT, 1);
}

/// CLKDIV_RESTART of SM0 in CTRL (table 377).
const CLKDIV_RESTART: u32 = 1 << 8;

/// A square wave on GPIO2 from SM0, with the divisor `clkdiv`: SET PINDIRS,
/// then SET PINS, 1 and SET PINS, 0 in turn.
fn squarewave(chip: &mut Chip, clkdiv: u32) {
    let program = pio_asm!(
        "
            set pindirs, 1
        .wrap_target
            set pins, 1
            set pins, 0
        .wrap
        "
    );
    load(chip, &program.instructions);
    write(chip, SM0_EXECCTRL, wrap(program.wrap_bottom, program.wrap_top));
    write(chip, SM0_PINCTRL, pins(OUT, 1));
    write(chip, SM0_CLKDIV, clkdiv);
}

/// The edges from `from + 1` to `from + cycles` at which GPIO2 changes, from
/// `from`.
fn toggles(chip: &Chip, from: u64, cycles: u64) -> Vec<u64> {
    let levels: Vec<char> = wave(chip, OUT, from, cycles + 1).chars().collect();
    (1..=cycles).filter(|&edge| levels[edge as usize] != levels[edge as usize - 1]).collect()
}

/// An integer divisor of n runs a state machine one cycle in n, and its delays
/// count its own cycles.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.5: "an integer clock divisor
/// of n will cause the state machine to run 1 cycle in every n", and "the clock
/// divider redefines how many system clock periods are considered to be 'one
/// cycle', for execution purposes". Figure 46. Table 390: INT is bits 31:16.
fn an_integer_divisor_runs_a_state_machine_one_cycle_in_n(kind: Kind) {
    let (mut chip, _) = chip(kind);
    let program = pio_asm!(
        "
            set pindirs, 1
        .wrap_target
            set pins, 1 [1]
            set pins, 0
        .wrap
        "
    );
    load(&mut chip, &program.instructions);
    write(&mut chip, SM0_EXECCTRL, wrap(program.wrap_bottom, program.wrap_top));
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    write(&mut chip, SM0_CLKDIV, 2 << 16);
    let start = enable(&mut chip, 1 | CLKDIV_RESTART);
    run_to(&mut chip, start + 16);
    assert_eq!(wave(&chip, OUT, start, 14), "ZLLHHHHLLHHHHL");
}

/// A fractional divisor of 2.5 runs a state machine in periods of 2 and 3
/// cycles in turn.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.5: "Fractional division will
/// maintain a steady state division rate of n + f/256 [...] by selectively
/// extending some division periods from n cycles to n + 1", and figure 47, with
/// a divisor of 2.5. Table 390: FRAC is bits 15:8.
fn a_fractional_divisor_extends_some_periods(kind: Kind) {
    let (mut chip, _) = chip(kind);
    squarewave(&mut chip, 2 << 16 | 0x80 << 8);
    let start = enable(&mut chip, 1 | CLKDIV_RESTART);
    run_to(&mut chip, start + 16);
    assert_eq!(wave(&chip, OUT, start, 14), "ZLLHHHLLHHHLLH");
}

/// CLKDIV_RESTART restarts a divider in the cycle after the write, whatever its
/// phase.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 377: CLKDIV_RESTART, "Restart a
/// state machine's clock divider from an initial phase of 0", and
/// "CLKDIV_RESTART can be written to whilst the state machine is running". The
/// datasheet does not give the cycle, which is an RP2040 B1's.
fn clkdiv_restart_restarts_a_running_divider(kind: Kind) {
    let (mut chip, _) = chip(kind);
    squarewave(&mut chip, 3 << 16);
    let start = enable(&mut chip, 1 | CLKDIV_RESTART);
    run_for(&mut chip, 20);
    // A restart where the divider would not pulse anyway.
    while (chip.cycles() - start).is_multiple_of(3) {
        run_for(&mut chip, 1);
    }
    let restart = enable(&mut chip, 1 | CLKDIV_RESTART);
    run_to(&mut chip, restart + 10);
    assert_eq!(toggles(&chip, restart, 8), [1, 4, 7]);
}

/// A divider runs on while its state machine is disabled, so that it keeps its
/// phase.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 377: "setting/clearing SM_ENABLE
/// does not stop the clock divider from running, so once multiple state
/// machines' clocks are synchronised, it is safe to disable/reenable a state
/// machine, whilst keeping the clock dividers in sync".
fn a_divider_runs_on_while_its_state_machine_is_disabled(kind: Kind) {
    let (mut chip, _) = chip(kind);
    squarewave(&mut chip, 3 << 16);
    let start = enable(&mut chip, 1 | CLKDIV_RESTART);
    run_for(&mut chip, 20);
    enable(&mut chip, 0);
    run_for(&mut chip, 50);
    while (chip.cycles() - start).is_multiple_of(3) {
        run_for(&mut chip, 1);
    }
    let again = enable(&mut chip, 1);
    run_to(&mut chip, again + 12);
    // The pulses go on every 3 cycles from `start`.
    let first = start + 3 * (again - start).div_ceil(3) + 1 - again;
    assert_eq!(toggles(&chip, again, 9), [first, first + 3, first + 6]);
}

/// A change of the divisor keeps the divider's phase: the pulses go on from the
/// last one, with the new divisor.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 377: "Clock dividers are
/// free-running", and CLKDIV_RESTART "is useful to resynchronise clock dividers
/// after the divisors (SMx_CLKDIV) have been changed on-the-fly".
///
/// That a period under way ends with the old divisor, also one that begins in
/// the cycle of the write, is not in the datasheet: an RP2040 B1 does so.
fn a_change_of_the_divisor_keeps_the_phase(kind: Kind) {
    let (mut chip, _) = chip(kind);
    squarewave(&mut chip, 2 << 16);
    // Restart the divider without enabling the state machine.
    let start = enable(&mut chip, CLKDIV_RESTART);
    run_for(&mut chip, 30);
    // A change after an odd number of pulses of 2 cycles, so that the phase
    // differs from one of 4 cycles from `start`.
    while (chip.cycles() + 1 - start).div_ceil(2).is_multiple_of(2) {
        run_for(&mut chip, 1);
    }
    let change = chip.cycles();
    write(&mut chip, SM0_CLKDIV, 4 << 16);
    let pulse = start + 2 * (change + 1 - start).div_ceil(2);
    run_for(&mut chip, 30);
    let again = enable(&mut chip, 1);
    run_to(&mut chip, again + 14);
    let first = pulse + 4 * again.saturating_sub(pulse).div_ceil(4) + 1 - again;
    assert_eq!(toggles(&chip, again, 12), [first, first + 4, first + 8]);
}

/// A state machine with a slow divider runs on beside one that has stalled.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.5: "Each state machine is
/// equipped with a clock divider", which "can pause and resume execution on a
/// per-system-clock-cycle basis".
fn a_slow_state_machine_runs_beside_a_stalled_one(kind: Kind) {
    let (mut chip, _) = chip(kind);
    squarewave(&mut chip, 7 << 16);
    let stalls = pio_asm!(
        "
            wait 1 gpio 3
        "
    );
    load_at(&mut chip, 3, &stalls.instructions);
    // JMP 3 on SM1.
    write(&mut chip, SM0_INSTR + SM1, 0x0003);
    run_for(&mut chip, 1);
    let start = enable(&mut chip, 0b11 | CLKDIV_RESTART);
    run_to(&mut chip, start + 40);
    assert_eq!(toggles(&chip, start, 30), [1, 8, 15, 22, 29]);
}

/// CLKDIV_RESTART takes the pulse of the cycle of its write away: with a
/// divisor of 1, a state machine that runs misses that cycle.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 377 does not say so. An RP2040 B1
/// does it.
fn clkdiv_restart_takes_the_pulse_of_its_cycle_away(kind: Kind) {
    let (mut chip, _) = chip(kind);
    squarewave(&mut chip, 1 << 16);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 20);
    let restart = enable(&mut chip, 1 | CLKDIV_RESTART);
    run_to(&mut chip, restart + 10);
    // Edge `restart` would show what cycle `restart - 1` did, that of the
    // write.
    assert_eq!(toggles(&chip, restart - 4, 8), [1, 2, 3, 5, 6, 7, 8]);
}

/// A write of CTRL enables a state machine from the cycle after it.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.5 does not give the cycle,
/// which is an RP2040 B1's.
fn a_state_machine_runs_from_the_cycle_after_the_write_that_enables_it(kind: Kind) {
    let (mut chip, _) = chip(kind);
    squarewave(&mut chip, 1 << 16);
    let written = chip.cycles();
    write(&mut chip, CTRL, 1);
    assert_eq!(read(&mut chip, CTRL), 1);
    run_to(&mut chip, written + 10);
    assert_eq!(wave(&chip, OUT, written, 7), "ZZLHLHL");
}

/// A PUSH that waits for room in the RX FIFO completes in the cycle after the
/// read that makes it.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.6.2: Block, "stall execution
/// if RX FIFO is full". It does not give the cycle, which is an RP2040 B1's.
fn a_stalled_push_completes_in_the_cycle_after_a_read_of_the_fifo(kind: Kind) {
    let (mut chip, _) = chip(kind);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    // SET PINDIRS, 1, and then PUSH and SET PINS, 1, which holds the pin high,
    // as the RX FIFO is full again.
    load(&mut chip, &[0xE081, 0x8020, 0x8020, 0x8020, 0x8020, 0x8020, 0xE001, 0x0007]);
    enable(&mut chip, 1);
    run_for(&mut chip, 20);
    let read_at = chip.cycles();
    read(&mut chip, RXF0);
    run_for(&mut chip, 10);
    assert_eq!(wave(&chip, OUT, read_at, 5), "LLLHH");
}

/// An interrupt is requested from the third edge after the one at which its
/// flag is set, and from the second after one at which it is forced.
///
/// RP2040-datasheet build 4c5ccacb2c2f does not give the delays. They are as on
/// an RP2040 B1, by when a handler starts.
fn an_interrupt_is_requested_from_the_third_edge_after_its_flag(kind: Kind) {
    let (mut chip, _) = chip(kind);
    write(&mut chip, IRQ0_INTE, 0x100);
    for (register, value, edges) in [(IRQ_FORCE, 1, 3), (IRQ0_INTF, 0x200, 2)] {
        run_for(&mut chip, 5);
        let written = chip.cycles();
        write(&mut chip, register, value);
        run_to(&mut chip, written + edges - 1);
        assert!(!requests(&chip, 0), "{register:#x}");
        run_to(&mut chip, written + edges);
        assert!(requests(&chip, 0), "{register:#x}");
        write(&mut chip, IRQ, 1);
    }
}

/// A pin's interrupt is requested from the second edge after the one the pin
/// changes at, and from the next after one at which it is forced.
///
/// RP2040-datasheet build 4c5ccacb2c2f does not say. As on an RP2040 B1, by
/// when a handler starts.
#[cfg(feature = "rp2040")]
#[test]
fn a_pins_interrupt_is_requested_from_the_second_edge_after_its_change() {
    // PROC0_INTE0 and PROC0_INTF0, and the rising edge of GPIO3 in them.
    const INTE: u32 = 0x4001_4100;
    const INTF: u32 = 0x4001_4110;
    const RISES: u32 = 1 << 15;
    for (forced, edges) in [(true, 1), (false, 2)] {
        let (mut chip, host) = chip(Kind::Rp2040);
        let now = chip.time_of_cycle(chip.cycles());
        host_drives(&mut chip, host, Drive::Low, now);
        run_for(&mut chip, 5);
        chip.write(0x4001_40F0, Size::Word, RISES).unwrap();
        chip.write(INTE, Size::Word, RISES).unwrap();
        run_for(&mut chip, 5);
        let at = chip.cycles();
        match forced {
            true => chip.write(INTF, Size::Word, RISES).unwrap(),
            false => {
                let now = chip.time_of_cycle(at);
                host_drives(&mut chip, host, Drive::High, now);
            }
        }
        let requested = |chip: &Chip| chip.interrupts(chip.cycles()) >> 13 & 1 != 0;
        run_to(&mut chip, at + edges - 1);
        assert!(!requested(&chip), "{forced}");
        run_to(&mut chip, at + edges);
        assert!(requested(&chip), "{forced}");
    }
}

/// An instruction written to SMx_INSTR executes in the cycle of the write, in
/// which the divider need not pulse.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.7: "the state machine
/// immediately decodes and executes that instruction". Section 3.5.5 has the
/// state machine "completely idle on cycles where clock enable is low". An
/// RP2040 B1 does not wait. Table 390: an INT of 0 is a divisor of 65536.
fn an_instruction_written_to_instr_does_not_wait_for_the_divider(kind: Kind) {
    for enabled in [0, 1] {
        let (mut chip, _) = chip(kind);
        write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
        write(&mut chip, SM0_CLKDIV, 0);
        enable(&mut chip, enabled | CLKDIV_RESTART);
        run_for(&mut chip, 10);
        // SET PINDIRS, 1.
        let written = chip.cycles();
        write(&mut chip, SM0_INSTR, 0xE081);
        run_for(&mut chip, 10);
        assert_eq!(wave(&chip, OUT, written, 4), "ZLLL", "{enabled}");
    }
}

on_both!(
    both: [
        after_reset_the_registers_have_their_reset_values,
        dbg_cfginfo_gives_the_blocks_parameters,
        a_state_machine_drives_its_pins_from_the_edge_after_each_instruction,
        a_delay_holds_the_next_instruction_back,
        after_reset_the_instruction_memory_holds_jmp_0,
        a_state_machine_sees_its_own_output_two_or_four_cycles_later,
        wait_follows_a_pin_driven_from_outside,
        a_pin_changes_at_an_edge_whatever_changes_between_two,
        wait_follows_a_pin_by_its_voltage,
        a_stalled_pull_takes_a_word_after_any_time,
        out_shifts_the_osr_onto_the_pins_either_way,
        in_shifts_the_pins_into_the_isr_either_way,
        jmp_x_decrement_loops_until_x_is_zero,
        jmp_pin_branches_on_the_jump_pin,
        mov_inverts_reverses_and_reads_the_status,
        push_stalls_on_a_full_rx_fifo_until_it_is_read,
        a_nonblocking_pull_from_an_empty_fifo_copies_x,
        a_write_to_a_full_tx_fifo_is_dropped_and_sets_txover,
        an_atomic_clear_clears_the_flags_it_names,
        a_fifo_joined_to_tx_takes_eight_words,
        irq_wait_waits_for_its_flag_to_be_cleared,
        wait_irq_takes_a_forced_flag_by_a_relative_index,
        a_state_machine_waits_for_a_flag_another_sets,
        the_highest_numbered_state_machine_wins_a_pin,
        an_instruction_written_to_instr_executes_at_once,
        a_stalled_instruction_written_to_instr_waits_in_the_latch,
        a_nop_written_to_instr_clears_a_stalled_instruction,
        out_exec_executes_its_data_in_the_next_cycle,
        an_instruction_written_to_instr_takes_one_cycle_of_a_running_program,
        a_flag_set_and_cleared_in_one_cycle_is_set,
        sm_restart_clears_the_isr_but_not_x,
        pio1_drives_a_pin_with_function_7,
        a_pio_block_held_in_reset_lets_its_pins_go,
        a_read_of_an_empty_rx_fifo_is_not_modelled,
        a_clock_divider_with_int_0_and_a_fraction_is_not_modelled,
        a_reserved_instruction_faults_at_the_next_access,
        after_reset_intr_has_every_tx_fifo_not_full,
        ints_is_intr_masked_and_forced,
        each_block_requests_its_two_interrupts,
        a_state_machine_requests_an_interrupt_by_its_irq_flag,
        rxnempty_requests_an_interrupt_while_the_rx_fifo_holds_a_word,
        jmp_takes_its_conditions,
        wait_pin_counts_from_in_base,
        push_iffull_waits_for_the_threshold,
        a_nonblocking_push_to_a_full_fifo_drops_the_isr,
        mov_exec_and_out_pc_take_their_data,
        a_fifo_joined_to_rx_takes_eight_words,
        a_pad_with_its_input_disabled_is_low_to_a_state_machine,
        a_pin_count_out_of_its_range_is_not_modelled,
        a_forced_instruction_with_an_open_outcome_is_not_modelled,
        a_reset_of_the_chip_stops_the_pio_driving,
        side_set_changes_a_pin_with_its_instruction,
        manual_pull_stalls_with_the_clock_high,
        side_set_with_an_enable_bit_is_optional,
        side_set_to_the_pin_directions_drives_and_releases_a_pin,
        side_set_takes_precedence_over_set,
        a_stalled_instruction_side_sets_in_its_first_cycle_only,
        an_instruction_written_to_instr_side_sets,
        auto_push_pull_loops_a_word_back_every_two_cycles,
        an_out_sets_txstall_only_on_an_empty_tx_fifo,
        autopush_stalls_on_a_full_rx_fifo,
        autopush_pushes_at_its_threshold,
        autopull_refills_the_osr_at_its_threshold,
        an_out_refills_the_osr_in_its_own_cycle,
        autopull_takes_place_between_outs,
        pull_with_autopull_leaves_a_full_osr,
        out_sticky_asserts_the_latest_set_in_every_cycle,
        inline_out_en_enables_an_out_by_a_bit_of_its_data,
        a_mov_from_the_osr_with_autopull_is_not_modelled,
        inline_out_en_enables_a_mov_to_the_pins_but_not_a_set,
        an_integer_divisor_runs_a_state_machine_one_cycle_in_n,
        a_fractional_divisor_extends_some_periods,
        clkdiv_restart_restarts_a_running_divider,
        a_divider_runs_on_while_its_state_machine_is_disabled,
        a_change_of_the_divisor_keeps_the_phase,
        a_slow_state_machine_runs_beside_a_stalled_one,
        an_instruction_written_to_instr_does_not_wait_for_the_divider,
        a_disabled_state_machine_goes_on_writing_with_out_sticky,
        a_stalled_instruction_side_sets_again_after_one_written_to_instr,
        clkdiv_restart_takes_the_pulse_of_its_cycle_away,
        a_state_machine_runs_from_the_cycle_after_the_write_that_enables_it,
        a_stalled_push_completes_in_the_cycle_after_a_read_of_the_fifo,
        an_interrupt_is_requested_from_the_third_edge_after_its_flag,
    ],
    rp2040: [
        intr_gives_the_fifos_and_the_irq_flags_0_to_3,
    ],
    rp2350: [],
);
