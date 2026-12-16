//! Tests of the PIO blocks at the pins.
//!
//! The programs run on PIO0's state machines, with their instructions from
//! `pio_asm!`, and the tests look at the pins cycle by cycle, as [`wave`]
//! draws them.

use microsim_arm::mcu::Standalone;
use microsim_asm::pio_asm;
use microsim_core::Fault;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_core::sim::{Sim, Time};

use crate::rp2040::{self, Config};
use crate::tests::{release, rom_with};

const PIO0: u32 = 0x5020_0000;
const PIO1: u32 = 0x5030_0000;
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
const SM0_CLKDIV: u32 = 0x0C8;
const SM0_EXECCTRL: u32 = 0x0CC;
const SM0_SHIFTCTRL: u32 = 0x0D0;
const SM0_ADDR: u32 = 0x0D4;
const SM0_INSTR: u32 = 0x0D8;
const SM0_PINCTRL: u32 = 0x0DC;
/// The registers of SM1 follow those of SM0 at this distance (table 376).
const SM1: u32 = 0x18;

const IO_BANK0: u32 = 0x4001_4000;
const PADS_BANK0: u32 = 0x4001_C000;

/// SHIFTCTRL after reset: both shift registers shift right (table 398).
const SHIFTCTRL_RESET: u32 = 0x000C_0000;
const OUT_SHIFTDIR: u32 = 1 << 19;
const IN_SHIFTDIR: u32 = 1 << 18;
const FJOIN_TX: u32 = 1 << 30;
const EXEC_STALLED: u32 = 1 << 31;

/// The pin the programs drive, and the one a host on the board drives.
const OUT: u32 = 2;
const HOST: u32 = 3;

/// A chip whose ROM loops, so that time passes, with IO_BANK0, the user
/// bank's pads and both PIO blocks out of reset. A host on the board drives
/// GPIO3, low to begin with. GPIO2 has PIO0 as its function and no pulls,
/// so that it floats while PIO0 does not drive it.
fn chip() -> (Standalone, DriverId) {
    let mut sim = Sim::new();
    let wire = sim.add_net("HOST");
    let host = sim.add_driver(wire);
    sim.drive(host, Drive::Low);
    // nop, and a branch back to it.
    let rom = rom_with(&[0xC0, 0x46, 0xFD, 0xE7]);
    let id = rp2040::add_to(&mut sim, Config::new(&rom).pin("GPIO3", wire)).unwrap();
    let mut chip = Standalone { sim, id };
    for name in ["IO_BANK0", "PADS_BANK0", "PIO0", "PIO1"] {
        release(&mut chip, name);
    }
    function(&mut chip, OUT, 6);
    // Input enabled, 4 mA, the Schmitt trigger and no pulls (table 346).
    chip.write(PADS_BANK0 + 4 + 4 * OUT, Size::Word, 0x52).unwrap();
    (chip, host)
}

/// Give GPIO `pin` the function `function` (table 286).
fn function(chip: &mut Standalone, pin: u32, function: u32) {
    chip.write(IO_BANK0 + 4 + 8 * pin, Size::Word, function).unwrap();
}

fn write(chip: &mut Standalone, register: u32, value: u32) {
    chip.write(PIO0 + register, Size::Word, value).unwrap();
}

fn read(chip: &mut Standalone, register: u32) -> u32 {
    chip.read(PIO0 + register, Size::Word).unwrap()
}

/// Put `instructions` into PIO0's instruction memory from address 0.
fn load(chip: &mut Standalone, instructions: &[u16]) {
    for (address, &instruction) in (0..).zip(instructions) {
        write(chip, INSTR_MEM0 + 4 * address, u32::from(instruction));
    }
}

/// EXECCTRL with the wrap from `bottom` to `top` and the rest as after
/// reset (table 397).
fn wrap(bottom: u8, top: u8) -> u32 {
    u32::from(top) << 12 | u32::from(bottom) << 7
}

/// PINCTRL for SET and OUT on `count` pins from GPIO `base` up, and IN
/// from GPIO `base` up (table 401).
fn pins(base: u32, count: u32) -> u32 {
    count << 26 | count << 20 | base << 15 | base << 5 | base
}

/// Enable state machines `mask` of PIO0, and return the cycle of the
/// write, the first they execute.
fn enable(chip: &mut Standalone, mask: u32) -> u64 {
    let cycle = chip.cycles();
    write(chip, CTRL, mask);
    cycle
}

/// Run the chip until the edge `cycle`.
fn run_to(chip: &mut Standalone, cycle: u64) {
    let time = chip.time_of_cycle(cycle);
    chip.run_to(time).unwrap();
}

/// Run the chip for `cycles` cycles.
fn run_for(chip: &mut Standalone, cycles: u64) {
    run_to(chip, chip.cycles() + cycles);
}

/// GPIO `pin` in each cycle of `cycles` from `from` on: H, L or Z for a
/// pin that floats.
fn wave(chip: &Standalone, pin: u32, from: u64, cycles: u64) -> String {
    let net = chip.pin(&format!("GPIO{pin}")).unwrap();
    let clock = chip.chip.clock();
    let level = |cycle| chip.nets().level_at(net, clock.time_of_edge(cycle));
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
fn host_drives(chip: &mut Standalone, host: DriverId, drive: Drive, time: Time) {
    chip.schedule_drive(host, drive, time);
}

fn unmodelled(peripheral: &str, what: &'static str) -> Fault {
    Fault::UnmodelledIn { peripheral: peripheral.into(), what }
}

/// The block's registers after reset.
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 377 to 380 and 384 to 386: CTRL, FDEBUG, FLEVEL,
/// IRQ, INPUT_SYNC_BYPASS, DBG_PADOUT and DBG_PADOE reset to 0, and FSTAT to 0x0f000f00, every
/// FIFO empty. Tables 396 to 398 and 401: SMx_CLKDIV resets to 0x00010000, a divisor of 1,
/// SMx_EXECCTRL to 0x0001f000, SMx_SHIFTCTRL to 0x000c0000 and SMx_PINCTRL to 0x14000000. Table
/// 399: SMx_ADDR resets to 0.
#[test]
fn after_reset_the_registers_have_their_reset_values() {
    let (mut chip, _) = chip();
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

/// DBG_CFGINFO gives 32 instructions, four state machines and FIFOs four words deep.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 383: IMEM_SIZE is bits 21:16, SM_COUNT 11:8 and
/// FIFO_DEPTH 5:0. Section 3.2.2: "Each PIO instance has a 32-slot instruction memory". Section
/// 3.1: "four state machines". Section 3.2.3.5: "a pair of 4-word deep FIFOs".
#[test]
fn dbg_cfginfo_gives_the_rp2040s_parameters() {
    let (mut chip, _) = chip();
    assert_eq!(read(&mut chip, DBG_CFGINFO), 0x0020_0404);
}

/// An instruction executed in one cycle changes its pins at the next edge, and a state machine
/// executes an instruction in every cycle, from the cycle it is enabled in. WRAP_TOP wraps to
/// WRAP_BOTTOM.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.2: "On every system clock cycle, each state
/// machine fetches, decodes and executes one instruction". Section 3.5.6.1: "There is a register
/// stage between each state machine and the pin mapping logic". Table 397: WRAP_TOP, "After
/// reaching this address, execution is wrapped to wrap_bottom".
#[test]
fn a_state_machine_drives_its_pins_from_the_edge_after_each_instruction() {
    let (mut chip, _) = chip();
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
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.2: "Instructions may also insert a delay of up
/// to 31 cycles before the next instruction is executed".
#[test]
fn a_delay_holds_the_next_instruction_back() {
    let (mut chip, _) = chip();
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

/// Without a wrap, execution runs on past the program, into instruction memory that holds JMP 0
/// after reset.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.2: "PC increments by one each cycle". Table
/// 397: WRAP_TOP resets to 0x1f. Table 387: the instruction memory resets to 0x0000, which is
/// JMP 0 by table 374.
#[test]
fn after_reset_the_instruction_memory_holds_jmp_0() {
    let (mut chip, _) = chip();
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

/// A state machine sees its own output two cycles after it set it with the synchronisers
/// bypassed, and four cycles after through them.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.6.1: "a state machine observing its own
/// outputs is subject to the following delays: when bypassing synchronisers, a two-cycle delay;
/// when synchronisers are engaged, a four-cycle delay". Table 385: a bit of INPUT_SYNC_BYPASS
/// set bypasses the synchroniser of its GPIO.
#[test]
fn a_state_machine_sees_its_own_output_two_or_four_cycles_later() {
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
        let (mut chip, _) = chip();
        load(&mut chip, &program.instructions);
        write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
        write(&mut chip, INPUT_SYNC_BYPASS, bypass);
        let start = enable(&mut chip, 1);
        run_to(&mut chip, start + 12);
        assert_eq!(wave(&chip, OUT, start, expected.len() as u64), expected, "{bypass:#x}");
    }
}

/// A WAIT sees a change of a pin at the edge after it, plus the synchroniser's two cycles, and
/// the instruction after it runs in the next cycle.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.6.3: the synchroniser "adds two cycles of
/// latency to input sampling". Section 3.4.3.2: WAIT GPIO waits on the "System GPIO input
/// selected by Index".
#[test]
fn wait_follows_a_pin_driven_from_outside() {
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
        let (mut chip, host) = chip();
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

/// A state machine that waits for a long time is ready at once when what it waits for comes: a
/// word pulled in the cycle it is written in drives the pins at the edge after the OUT.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.7.2: a blocking PULL stalls "if TX FIFO is
/// empty". Section 3.2.4: "the state machine will continue executing this instruction on the
/// next cycle". Section 3.4.5.2: OUT PINS writes the bits shifted out of the OSR to the pins.
#[test]
fn a_stalled_pull_takes_a_word_after_any_time() {
    let (mut chip, _) = chip();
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

/// OUT shifts the OSR right by default, from its LSB, and left from its MSB, onto OUT_COUNT pins
/// from OUT_BASE up.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.5.2: the data is "the least significant Bit
/// count bits of the OSR if SHIFTCTRL_OUT_SHIFTDIR is to the right, otherwise it is the most
/// significant bits". Section 3.5.6: "The least-significant bit of OUT data is mapped to
/// PINCTRL_OUT_BASE".
#[test]
fn out_shifts_the_osr_onto_the_pins_either_way() {
    let program = pio_asm!(
        "
            pull
            out pins, 4
        hang:
            jmp hang
        "
    );
    for (shiftctrl, word) in [(SHIFTCTRL_RESET, 0x0000_000A), (IN_SHIFTDIR, 0xA000_0000)] {
        let (mut chip, _) = chip();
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

/// IN shifts the pins into the ISR from IN_BASE up, from the left by default and from the right
/// with IN_SHIFTDIR clear, and PUSH puts the ISR into the RX FIFO, which RXF0 reads.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.4.2: "First the ISR is shifted to the left or
/// right to make room for the new input data, then the input data is copied into the gap this
/// leaves". Table 398: IN_SHIFTDIR, "1 = shift input shift register to right (data enters from
/// left)". Section 3.5.6.2: "the LSB is the GPIO selected by PINCTRL_IN_BASE". Section 3.4.6.2:
/// PUSH pushes "the contents of the ISR into the RX FIFO".
#[test]
fn in_shifts_the_pins_into_the_isr_either_way() {
    let program = pio_asm!(
        "
            in pins, 4
            push
        hang:
            jmp hang
        "
    );
    for (shiftctrl, word) in [(SHIFTCTRL_RESET, 0x2000_0000), (OUT_SHIFTDIR, 0x0000_0002)] {
        let (mut chip, host) = chip();
        chip.drive(host, Drive::High);
        run_for(&mut chip, 4);
        load(&mut chip, &program.instructions);
        write(&mut chip, SM0_SHIFTCTRL, shiftctrl);
        // GPIO2 floats, and GPIO4 and GPIO5 are pulled down.
        chip.write(PADS_BANK0 + 4 + 4 * OUT, Size::Word, 0x56).unwrap();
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
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.2.2: "X--: scratch X non-zero, prior to
/// decrement", and "JMP X-- and JMP Y-- always decrement scratch register X or Y". Section
/// 3.4.10.2: SET X sets X's "5 LSBs [...] to Data".
#[test]
fn jmp_x_decrement_loops_until_x_is_zero() {
    let (mut chip, _) = chip();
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
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.2.2: "JMP PIN branches on the GPIO selected by
/// EXECCTRL_JMP_PIN [...] The branch is taken if the GPIO is high".
#[test]
fn jmp_pin_branches_on_the_jump_pin() {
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
        let (mut chip, host) = chip();
        chip.drive(host, drive);
        run_for(&mut chip, 4);
        load(&mut chip, &program.instructions);
        write(&mut chip, SM0_EXECCTRL, 0x0001_F000 | HOST << 24);
        let start = enable(&mut chip, 1);
        run_to(&mut chip, start + 8);
        assert_eq!(read(&mut chip, RXF0), x, "{drive:?}");
    }
}

/// MOV inverts and bit-reverses, and its STATUS source is all ones while the TX FIFO holds fewer
/// words than STATUS_N.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.8.2: "Invert sets each bit in Destination to
/// the logical NOT of the corresponding bit in Source" and "Bit reverse sets each bit n in
/// Destination to bit 31 - n in Source". Table 397: STATUS_SEL 0, "All-ones if TX FIFO level <
/// N, otherwise all-zeroes".
#[test]
fn mov_inverts_reverses_and_reads_the_status() {
    let (mut chip, _) = chip();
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

/// A blocking PUSH stalls on a full RX FIFO and sets RXSTALL, and a read of RXF0 lets it go on.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.6.2: "Block: If 1, stall execution if RX FIFO
/// is full". Table 379: RXSTALL, "State machine has stalled on full RX FIFO during a blocking
/// PUSH". Table 378: RXFULL. Table 382: "Each read pops one word from the FIFO".
#[test]
fn push_stalls_on_a_full_rx_fifo_until_it_is_read() {
    let (mut chip, _) = chip();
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
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.7.2: "If 0, pulling from an empty FIFO copies
/// scratch X to OSR".
#[test]
fn a_nonblocking_pull_from_an_empty_fifo_copies_x() {
    let (mut chip, _) = chip();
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

/// The TX FIFO takes four words. A fifth is dropped and sets TXOVER, which a write of 1 clears.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.3.5: "a pair of 4-word deep FIFOs". Table
/// 381: "Attempting to write to a full FIFO has no effect on the FIFO state or contents, and sets
/// the sticky FDEBUG_TXOVER error flag". Table 379: TXOVER, "Write 1 to clear". Table 380: the
/// levels.
#[test]
fn a_write_to_a_full_tx_fifo_is_dropped_and_sets_txover() {
    let (mut chip, _) = chip();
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

/// Joined to TX, the TX FIFO takes eight words and the RX FIFO is full and empty at once. A
/// change of the join empties the FIFOs.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.3: "SHIFTCTRL_FJOIN can merge the two
/// 4-entry FIFOs into a single 8-entry FIFO", and "The RX FIFO will appear both RXFULL and
/// RXEMPTY in the FSTAT register". Table 398: "FIFOs are flushed when this bit is changed".
#[test]
fn a_fifo_joined_to_tx_takes_eight_words() {
    let (mut chip, _) = chip();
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

/// IRQ WAIT sets its flag and waits until it is cleared, here by a write of IRQ.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.9.2: "Wait: if 1, halt until the raised flag
/// is lowered again, e.g. if a system interrupt handler has acknowledged the flag". Table 384:
/// IRQ, "Write 1 to clear".
#[test]
fn irq_wait_waits_for_its_flag_to_be_cleared() {
    let (mut chip, _) = chip();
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

/// WAIT 1 IRQ waits for a flag, here forced by IRQ_FORCE, and clears it. A relative index adds
/// the state machine's number to the two LSBs.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.3.2: "If Polarity is 1, the selected IRQ flag
/// is cleared by the state machine upon the wait condition being met", and "state machine 2 with
/// a flag value of '0x11' will wait on flag 3". Table 385: IRQ_FORCE, "Writing a 1 to each of
/// these bits will forcibly assert the corresponding IRQ".
#[test]
fn wait_irq_takes_a_forced_flag_by_a_relative_index() {
    let (mut chip, _) = chip();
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

/// State machines synchronise through the IRQ flags: one waits for the flag another sets.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.7: "each state machine can set or clear any
/// flag using the IRQ instruction, and can wait for a flag to go high or low using the WAIT IRQ
/// instruction". Section 3.2.6: the flags are "visible to all state machines".
#[test]
fn a_state_machine_waits_for_a_flag_another_sets() {
    let (mut chip, _) = chip();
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
    // The flag is set at the end of cycle `set`, seen and cleared in the next, and the SET
    // follows.
    assert_eq!(wave(&chip, OUT, set, 4), "LLLH");
}

/// Of two state machines writing a pin in the same cycle, the higher-numbered wins.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.6.1: "For each GPIO, PIO collates the writes
/// from all four state machines, and applies the write from the highest-numbered state
/// machine".
#[test]
fn the_highest_numbered_state_machine_wins_a_pin() {
    let (mut chip, _) = chip();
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

/// An instruction written to SMx_INSTR executes on a disabled state machine, without moving its
/// program counter unless it jumps.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.7: "The program counter does not advance",
/// and table 377: a disabled state machine executes "those written directly to SMx_INSTR by the
/// system". Table 399: SMx_ADDR is the "Current instruction address".
#[test]
fn an_instruction_written_to_instr_executes_at_once() {
    let (mut chip, _) = chip();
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

/// An instruction written to SMx_INSTR that stalls is latched until it completes, and EXEC_STALLED
/// says so.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.7: "Instructions written to the INSTR register
/// are permitted to stall, in which case the state machine will latch this instruction
/// internally until it completes. This is signified by the EXECCTRL_EXEC_STALLED flag".
#[test]
fn a_stalled_instruction_written_to_instr_waits_in_the_latch() {
    let (mut chip, _) = chip();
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

/// OUT EXEC executes the data it shifts out as an instruction in the next cycle, and its own
/// delay is ignored.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.5.2: "The OUT itself executes on one cycle,
/// and the instruction from the OSR is executed on the next cycle. [...] Delay cycles on the
/// initial OUT are ignored".
#[test]
fn out_exec_executes_its_data_in_the_next_cycle() {
    let (mut chip, _) = chip();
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
    // SET PINS, 1: pulled in the cycle of the write, shifted out in the next and executed in the
    // one after.
    write(&mut chip, TXF0, 0xE001);
    run_to(&mut chip, written + 5);
    assert_eq!(wave(&chip, OUT, written, 4), "LLLH");
    assert_eq!(read(&mut chip, SM0_ADDR), 3, "the executed instruction did not move on");
}

/// An instruction written to SMx_INSTR of a running state machine takes the place of one cycle
/// of its program, without its delay.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.7: "the state machine immediately decodes and
/// executes that instruction, rather than the instruction it would have fetched from the PIO's
/// instruction memory", and "Delay cycles are ignored on instructions written to the INSTR
/// register".
#[test]
fn an_instruction_written_to_instr_takes_one_cycle_of_a_running_program() {
    let (mut chip, _) = chip();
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
    run_to(&mut chip, start + 4);
    // SET X, 1 [7], in cycle start + 4, in place of the SET PINS, 0 due then, which follows in
    // the next cycle.
    write(&mut chip, SM0_INSTR, 0xE721);
    run_to(&mut chip, start + 12);
    assert_eq!(wave(&chip, OUT, start + 2, 8), "HLHHLHLH");
}

/// A flag set and cleared by two state machines in the same cycle is set.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.2.7: "When a flag is both set and cleared on the
/// same cycle, the set takes precedence and the clear is ignored".
#[test]
fn a_flag_set_and_cleared_in_one_cycle_is_set() {
    let (mut chip, _) = chip();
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
/// RP2040-datasheet build 4c5ccacb2c2f table 377: SM_RESTART clears "the contents of the input
/// shift register", and "the X/Y scratch registers are not affected".
#[test]
fn sm_restart_clears_the_isr_but_not_x() {
    let (mut chip, _) = chip();
    // SET X, 5 and IN X, 3.
    for instruction in [0xE025, 0x4023] {
        write(&mut chip, SM0_INSTR, instruction);
        run_for(&mut chip, 1);
    }
    write(&mut chip, CTRL, 1 << 4);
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
/// RP2040-datasheet build 4c5ccacb2c2f table 280: PIO0 is function 6 and PIO1 function 7 of every
/// pin of the user bank.
#[test]
fn pio1_drives_a_pin_with_function_7() {
    let (mut chip, _) = chip();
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

/// A PIO block held in reset stops driving its pins, and comes back with its registers as after
/// reset.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.14: RESET holds PIO0, bit 10, in reset while it
/// is set.
#[test]
fn a_pio_block_held_in_reset_lets_its_pins_go() {
    let (mut chip, _) = chip();
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    // SET PINDIRS, 1.
    write(&mut chip, SM0_INSTR, 0xE081);
    run_for(&mut chip, 2);
    assert_eq!(wave(&chip, OUT, chip.cycles(), 1), "L");
    chip.write(0x4000_C000 + 0x2000, Size::Word, 1 << 10).unwrap();
    assert_eq!(wave(&chip, OUT, chip.cycles(), 1), "Z");
    release(&mut chip, "PIO0");
    assert_eq!(read(&mut chip, DBG_PADOE), 0);
    assert_eq!(read(&mut chip, SM0_PINCTRL), 0x1400_0000);
}

/// A read of an empty RX FIFO faults, as its data is undefined.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 382: "The data returned to the system on a read from
/// an empty FIFO is undefined".
#[test]
fn a_read_of_an_empty_rx_fifo_is_not_modelled() {
    let (mut chip, _) = chip();
    assert_eq!(
        chip.read(PIO0 + RXF0, Size::Word),
        Err(unmodelled("PIO0", "a read of RXFn with the RX FIFO empty, whose data is undefined"))
    );
}

/// Side-set, autopull and autopush, sticky outputs and clock dividers other than 1 fault when
/// selected.
#[test]
fn what_has_no_model_faults_when_selected() {
    let (mut chip, _) = chip();
    for (register, value, what) in [
        (SM0_EXECCTRL, 0x4001_F000, "side-set"),
        (SM0_PINCTRL, 0x2000_0000, "side-set"),
        (SM0_EXECCTRL, 0x0003_F000, "OUT_STICKY and INLINE_OUT_EN"),
        (SM0_SHIFTCTRL, 0x000E_0000, "autopull and autopush"),
        (SM0_SHIFTCTRL, 0x000D_0000, "autopull and autopush"),
        (SM0_CLKDIV, 0x0002_0000, "a clock divider other than 1"),
        (SM0_CLKDIV, 0x0001_8000, "a clock divider other than 1"),
    ] {
        assert_eq!(
            chip.write(PIO0 + register, Size::Word, value),
            Err(unmodelled("PIO0", what)),
            "{register:#x} = {value:#x}"
        );
    }
}

/// A reserved encoding stops the block, and the next access to it faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.8.2: the operation 11 of MOV is "Reserved".
#[test]
fn a_reserved_instruction_faults_at_the_next_access() {
    let (mut chip, _) = chip();
    // MOV PINS, with the operation 11, and X as its source.
    write(&mut chip, INSTR_MEM0, 0xA019);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 4);
    assert_eq!(
        chip.read(PIO0 + CTRL, Size::Word),
        Err(unmodelled("PIO0", "MOV with the reserved operation 11"))
    );
}

/// The interrupt registers have no model.
#[test]
fn the_interrupt_registers_have_no_model() {
    let (mut chip, _) = chip();
    for register in (0x128..=0x140).step_by(4) {
        assert!(
            matches!(chip.read(PIO0 + register, Size::Word), Err(Fault::NoModel { .. })),
            "{register:#x}"
        );
    }
}

/// JMP branches on !X, X!=Y, Y--, !Y and !OSRE as the datasheet gives them. Each condition here
/// shifts a 1 into the ISR when the branch is taken, and a 0 when not.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.2.2: "!X: scratch X zero", "Y--: scratch Y
/// non-zero, prior to decrement", "X!=Y: scratch X not equal scratch Y", "!OSRE: output shift
/// register not empty", which "compares the bits shifted out since the last PULL with the shift
/// count threshold". Section 3.2.3.3: "MOV OSR, ... clears the output shift counter to 0". X is
/// 1 throughout, so IN X, 1 shifts in a 1.
#[test]
fn jmp_takes_its_conditions() {
    let (mut chip, _) = chip();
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
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.3.2: "the pin is selected by adding Index to
/// the PINCTRL_IN_BASE configuration, modulo 32".
#[test]
fn wait_pin_counts_from_in_base() {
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
        let (mut chip, host) = chip();
        chip.drive(host, drive);
        load(&mut chip, &program.instructions);
        write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
        let start = enable(&mut chip, 1);
        run_to(&mut chip, start + 10);
        assert_eq!(read(&mut chip, FLEVEL), words << 4, "{drive:?}");
    }
}

/// PUSH IFFULL pushes only once PUSH_THRESH bits are in the ISR.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.6.2: "IfFull: If 1, do nothing unless the
/// total input shift count has reached its threshold, SHIFTCTRL_PUSH_THRESH". Section 3.4.4.2:
/// IN increases "the input shift count by Bit count".
#[test]
fn push_iffull_waits_for_the_threshold() {
    let (mut chip, _) = chip();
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

/// A nonblocking PUSH to a full RX FIFO drops the ISR, clears it and sets RXSTALL.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.6.2: "If the Block bit is not set, the PUSH
/// does not stall on a full RX FIFO [...] The FIFO state and contents are unchanged when this
/// happens. The ISR is still cleared to all-zeroes, and the FDEBUG_RXSTALL flag is set".
#[test]
fn a_nonblocking_push_to_a_full_fifo_drops_the_isr() {
    let (mut chip, _) = chip();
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

/// MOV EXEC executes a register as an instruction, and OUT PC jumps to the address it shifts
/// out.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.4.8.2: "MOV EXEC has the same behaviour as OUT
/// EXEC". Section 3.4.5.2: "OUT PC behaves as an unconditional jump to an address shifted out
/// from the OSR".
#[test]
fn mov_exec_and_out_pc_take_their_data() {
    let (mut chip, _) = chip();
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

/// Joined to RX, the RX FIFO takes eight words and the TX FIFO is full and empty at once.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.3: "The converse is true if joining to RX: the
/// TX FIFO is unavailable, and the TXFULL and TXEMPTY bits for this state machine will both be
/// set in FSTAT".
#[test]
fn a_fifo_joined_to_rx_takes_eight_words() {
    let (mut chip, _) = chip();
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

/// A state machine reading a pin whose pad has its input disabled stops its block.
#[test]
fn a_read_of_a_pad_with_its_input_disabled_is_not_modelled() {
    let (mut chip, _) = chip();
    // GPIO2 without its input.
    chip.write(PADS_BANK0 + 4 + 4 * OUT, Size::Word, 0x12).unwrap();
    let program = pio_asm!(
        "
            wait 1 gpio 2
        "
    );
    load(&mut chip, &program.instructions);
    let start = enable(&mut chip, 1);
    run_to(&mut chip, start + 4);
    assert_eq!(
        chip.read(PIO0 + CTRL, Size::Word),
        Err(unmodelled("PIO0", "a read of a pin whose pad has its input disabled"))
    );
}

/// SET_COUNT above 5 and OUT_COUNT above 32 fault.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 401: SET_COUNT is "In the range 0 to 5 inclusive",
/// and OUT_COUNT "In the range 0 to 32 inclusive".
#[test]
fn a_pin_count_out_of_its_range_is_not_modelled() {
    let (mut chip, _) = chip();
    for pinctrl in [6 << 26, 33 << 20] {
        assert_eq!(
            chip.write(PIO0 + SM0_PINCTRL, Size::Word, pinctrl),
            Err(unmodelled("PIO0", "a pin count out of its range")),
            "{pinctrl:#x}"
        );
    }
    write(&mut chip, SM0_PINCTRL, 5 << 26 | 32 << 20);
}

/// An instruction written to SMx_INSTR whose outcome the datasheet leaves open stops the block:
/// one that stalls on a disabled state machine, and one written while the latch holds another.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 3.5.7: "If an instruction written to INSTR stalls,
/// it is stored in the same instruction latch used by OUT EXEC and MOV EXEC, and will overwrite an
/// in-progress instruction there. If EXEC instructions are used, instructions written to INSTR
/// must not stall".
#[test]
fn a_forced_instruction_with_an_open_outcome_is_not_modelled() {
    let (mut disabled, _) = chip();
    // PULL, with the TX FIFO empty, on a disabled state machine.
    write(&mut disabled, SM0_INSTR, 0x80A0);
    run_for(&mut disabled, 2);
    let what = "an instruction written to SMx_INSTR of a disabled state machine that stalls";
    assert_eq!(disabled.read(PIO0 + CTRL, Size::Word), Err(unmodelled("PIO0", what)));

    let (mut chip, _) = chip();
    let program = pio_asm!(
        "
        hang:
            jmp hang
        "
    );
    load(&mut chip, &program.instructions);
    enable(&mut chip, 1);
    write(&mut chip, SM0_INSTR, 0x80A0);
    run_for(&mut chip, 2);
    // SET X, 1, while the PULL waits.
    write(&mut chip, SM0_INSTR, 0xE021);
    run_for(&mut chip, 2);
    let what = "an instruction written to SMx_INSTR while another waits in the instruction latch";
    assert_eq!(chip.read(PIO0 + CTRL, Size::Word), Err(unmodelled("PIO0", what)));
}

/// A reset of the chip leaves the PIO blocks driving nothing.
#[test]
fn a_reset_of_the_chip_stops_the_pio_driving() {
    let (mut chip, _) = chip();
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    // SET PINDIRS, 1.
    write(&mut chip, SM0_INSTR, 0xE081);
    run_for(&mut chip, 2);
    let oe = chip.nets().find("PIO0_OE2").unwrap();
    assert_eq!(chip.nets().level(oe), Level::High);
    chip.reset(microsim_core::peripheral::Reset::External).unwrap();
    assert_eq!(chip.nets().level(oe), Level::Low);
}
