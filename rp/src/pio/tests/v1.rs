//! Tests of what version 1 of the PIO, the RP2350's, adds.
//!
//! They cite the RP2350's datasheet, build f6dffdf503a8. The MOVs to and from
//! the RX FIFO are written as their encodings (tables 1027 and 1029), as
//! `pio_asm!` takes no `.fifo` directive.

use super::*;

const RXF0_PUTGET0: u32 = 0x128;
const GPIOBASE: u32 = 0x168;
const FJOIN_RX: u32 = 1 << 31;
const FJOIN_RX_PUT: u32 = 1 << 15;
const FJOIN_RX_GET: u32 = 1 << 14;
/// The fields of CTRL for the neighbouring blocks (table 1038).
const NEXTPREV_CLKDIV_RESTART: u32 = 1 << 26;
const NEXTPREV_SM_DISABLE: u32 = 1 << 25;
const NEXTPREV_SM_ENABLE: u32 = 1 << 24;
const NEXT_PIO_MASK: u32 = 20;
const PREV_PIO_MASK: u32 = 16;

const PIOS: [u32; 3] = [PIO0, PIO1, PIO2];

/// MOV rxfifo[Y], ISR and MOV OSR, rxfifo[Y].
const PUT_Y: u16 = 0x8010;
const GET_Y: u16 = 0x8090;
/// MOV rxfifo[0], ISR and MOV OSR, rxfifo[0], to which the index is added.
const PUT: u16 = 0x8018;
const GET: u16 = 0x8098;
/// MOV ISR, X, MOV X, OSR, PUSH and JMP 0.
const ISR_X: u16 = 0xA0C1;
const X_OSR: u16 = 0xA027;
const PUSH: u16 = 0x8020;

/// SET X, `value` and SET Y, `value`.
fn set_x(value: u16) -> u16 {
    0xE020 | value
}

fn set_y(value: u16) -> u16 {
    0xE040 | value
}

fn write_to(chip: &mut Chip, block: u32, register: u32, value: u32) {
    chip.write(block + offset(chip, register), Size::Word, value).unwrap();
}

fn read_from(chip: &mut Chip, block: u32, register: u32) -> u32 {
    chip.read(block + offset(chip, register), Size::Word).unwrap()
}

/// Write `instructions` to SM0_INSTR of PIO0, each in a cycle of its own.
fn force(chip: &mut Chip, instructions: &[u16]) {
    for &instruction in instructions {
        write(chip, SM0_INSTR, instruction.into());
        run_for(chip, 1);
    }
}

/// X of PIO0's SM0, by way of its ISR and its RX FIFO.
fn x(chip: &mut Chip) -> u32 {
    force(chip, &[ISR_X, PUSH]);
    read(chip, RXF0)
}

/// What an access of PIO0's registers says once `instruction` has been
/// executed by its SM0.
fn refused(chip: &mut Chip, instruction: u16) -> Fault {
    force(chip, &[instruction]);
    chip.read(PIO0 + CTRL, Size::Word).unwrap_err()
}

fn what(what: &'static str) -> Fault {
    unmodelled(Kind::Rp2350, "PIO0", what)
}

// ---- the IRQ flags between the blocks ----

/// PREV and NEXT of an IRQ name a flag of the block before and the one after,
/// around from PIO2 to PIO0.
///
/// Section 11.4.11.2: "the instruction references an IRQ flag from the
/// next-lower-numbered PIO in the system, wrapping to the highest-numbered PIO
/// if this is PIO0", and "from the next-higher-numbered PIO in the system,
/// wrapping to PIO0 if this is the highest-numbered PIO".
#[test]
fn irq_prev_and_next_set_and_clear_flags_of_the_neighbours() {
    let program = pio_asm!(
        version = "1",
        "
            irq prev set 2
            irq next set 5
            irq prev clear 7
            irq next clear 7
        "
    );
    for from in 0..3 {
        let (mut chip, _) = chip(Kind::Rp2350);
        for block in PIOS {
            write_to(&mut chip, block, IRQ_FORCE, 1 << 7);
        }
        for &instruction in &program.instructions {
            write_to(&mut chip, PIOS[from], SM0_INSTR, instruction.into());
            run_for(&mut chip, 1);
        }
        let flags = PIOS.map(|block| read_from(&mut chip, block, IRQ));
        let mut expected = [0; 3];
        (expected[from], expected[(from + 2) % 3], expected[(from + 1) % 3]) =
            (1 << 7, 1 << 2, 1 << 5);
        assert_eq!(flags, expected, "from PIO{from}");
    }
}

/// A flag that one block sets is seen by another in the next cycle, as by a
/// state machine of the same block, and a WAIT for it clears it there.
///
/// Section 11.1.1: "There is no delay penalty for cross-PIO IRQ flags: an IRQ
/// on one state machine is observable to all state machines on the next cycle".
/// Section 11.4.3.2: "the selected IRQ flag is cleared by the state machine
/// upon the wait condition being met".
#[test]
fn a_flag_set_by_another_block_is_seen_in_the_next_cycle() {
    // PIO0's SM0 raises its own flag 0 in cycle 10. SM0 of `waiter` waits for
    // it, and then sets GPIO2.
    let sets = pio_asm!("nop [9]\n irq set 0\n hang: jmp hang");
    let own = pio_asm!("wait 1 irq 0\n set pins, 1\n hang: jmp hang");
    let prev = pio_asm!(version = "1", "wait 1 irq prev 0\n set pins, 1\n hang: jmp hang");
    let next = pio_asm!(version = "1", "wait 1 irq next 0\n set pins, 1\n hang: jmp hang");
    let (own, prev, next) = (&own.instructions[..], &prev.instructions[..], &next.instructions[..]);
    for (waiter, sm, waits) in [(0, 1, own), (1, 0, prev), (2, 0, next)] {
        let (mut chip, _) = chip(Kind::Rp2350);
        function(&mut chip, OUT, 6 + waiter as u32);
        let (block, sm) = (PIOS[waiter], SM1 * sm);
        load_at(&mut chip, 0, &sets.instructions);
        for (slot, &instruction) in (8..).zip(waits) {
            // JMP hang, at 10.
            let instruction = if slot == 10 { 10 } else { instruction.into() };
            write_to(&mut chip, block, INSTR_MEM0 + 4 * slot, instruction);
        }
        write_to(&mut chip, block, SM0_PINCTRL + sm, pins(OUT, 1));
        // SET PINDIRS, 1 and JMP 8.
        write_to(&mut chip, block, SM0_INSTR + sm, 0xE081);
        run_for(&mut chip, 1);
        write_to(&mut chip, block, SM0_INSTR + sm, 0x0008);
        run_for(&mut chip, 1);
        write_to(&mut chip, block, CTRL, 1 << (sm / SM1));
        // The state machines execute from the cycle after the write.
        let start = chip.cycles() + 1;
        let mask = if waiter == 0 { 0b11 } else { 1 };
        write(&mut chip, CTRL, mask);
        run_to(&mut chip, start + 20);
        // Set in cycle 10, seen in cycle 11, and the SET in cycle 12 changes
        // the pin at edge 13.
        assert_eq!(wave(&chip, OUT, start + 10, 5), "LLLHH", "PIO{waiter}");
        assert_eq!(read(&mut chip, IRQ), 0, "PIO{waiter} cleared it");
    }
}

/// A block that sets a flag of its own in every cycle wins over another that
/// clears it once, however long nothing has changed.
///
/// Section 11.4.11.3: "Attempting to simultaneously set and clear the same IRQ
/// results in it being set".
#[test]
fn a_flag_that_is_set_in_every_cycle_is_never_clear() {
    let (mut chip, _) = chip(Kind::Rp2350);
    // PIO0: IRQ SET 0, in every cycle.
    load(&mut chip, &[0xC000]);
    write(&mut chip, SM0_EXECCTRL, wrap(0, 0));
    enable(&mut chip, 1);
    // PIO1, once in fifty cycles: IRQ PREV CLEAR 0, and then WAIT 0 IRQ PREV 0,
    // which would go on to the JMP 2.
    for (slot, instruction) in [0xC048, 0x2048, 0x0002].into_iter().enumerate() {
        write_to(&mut chip, PIO1, INSTR_MEM0 + 4 * slot as u32, instruction);
    }
    write_to(&mut chip, PIO1, SM0_CLKDIV, 50 << 16);
    write_to(&mut chip, PIO1, SM0_CLKDIV + SM1, 1 << 16);
    // SM1 waits with no divider: JMP 1.
    write_to(&mut chip, PIO1, SM0_INSTR + SM1, 1);
    run_for(&mut chip, 1);
    write_to(&mut chip, PIO1, CTRL, 0b11);
    run_for(&mut chip, 200);
    assert_eq!(read_from(&mut chip, PIO1, SM0_ADDR), 1);
    assert_eq!(read_from(&mut chip, PIO1, SM0_ADDR + SM1), 1, "it was never clear");
    assert_eq!(read(&mut chip, IRQ), 1);
}

/// A flag of a block that RESETS holds in reset has no model, and neither has
/// one of a block that has stopped.
#[test]
fn a_flag_of_a_neighbour_in_reset_or_stopped_is_not_modelled() {
    let (mut held, _) = chip(Kind::Rp2350);
    held.hold("PIO1");
    // IRQ NEXT SET 0.
    let why = "an IRQ flag of a neighbouring PIO block that is held in reset";
    assert_eq!(refused(&mut held, 0xC018), what(why));

    let (mut chip, _) = chip(Kind::Rp2350);
    // The reserved operation 11 of MOV on PIO1, and IRQ NEXT SET 0.
    write_to(&mut chip, PIO1, SM0_INSTR, 0xA03A);
    run_for(&mut chip, 1);
    let why = "an IRQ flag of a neighbouring PIO block that has stopped";
    assert_eq!(refused(&mut chip, 0xC018), what(why));
}

/// A fault of a block has its name, though the three are linked.
#[test]
fn a_fault_names_its_block() {
    let (mut chip, _) = chip(Kind::Rp2350);
    write_to(&mut chip, PIO2, SM0_INSTR, 0xA03A);
    run_for(&mut chip, 1);
    let why = "MOV with the reserved operation 11";
    let fault = chip.read(PIO2 + CTRL, Size::Word).unwrap_err();
    assert_eq!(fault, unmodelled(Kind::Rp2350, "PIO2", why));
    assert_eq!(read_from(&mut chip, PIO1, CTRL), 0);
}

/// INTR has all eight IRQ flags, each of which can request an interrupt.
///
/// Table 1071: SM0 to SM7 are bits 8 to 15. Section 11.1.1: "IRQ0_INTE and
/// IRQ1_INTE now expose all eight SM IRQ flags to system-level interrupts".
#[test]
fn intr_gives_all_eight_irq_flags() {
    let (mut chip, _) = chip(Kind::Rp2350);
    write(&mut chip, IRQ_FORCE, 0xA5);
    assert_eq!(read(&mut chip, INTR), 0xA5F0);
    write(&mut chip, IRQ1_INTE, 1 << 14);
    run_for(&mut chip, 2);
    assert!(!requests(&chip, 1));
    write(&mut chip, IRQ_FORCE, 1 << 6);
    run_for(&mut chip, 2);
    assert!(requests(&chip, 1));
}

// ---- CTRL of the neighbours ----

/// A write of CTRL enables and disables state machines of the neighbouring
/// blocks too, and to disable wins.
///
/// Table 1038: NEXTPREV_SM_ENABLE and NEXTPREV_SM_DISABLE, "as specified by
/// NEXT_PIO_MASK and PREV_PIO_MASK in the same write", and "If both
/// OTHERS_SM_ENABLE and OTHERS_SM_DISABLE are set, the disable takes
/// precedence".
#[test]
fn ctrl_enables_and_disables_state_machines_of_the_neighbours() {
    for from in 0..3 {
        let (mut chip, _) = chip(Kind::Rp2350);
        let (block, next, prev) = (PIOS[from], PIOS[(from + 1) % 3], PIOS[(from + 2) % 3]);
        write_to(&mut chip, next, CTRL, 0b1000);
        let masks = 0b0011 << NEXT_PIO_MASK | 0b0100 << PREV_PIO_MASK;
        let mut enabled = |value: u32| {
            write_to(&mut chip, block, CTRL, value);
            [block, next, prev].map(|block| read_from(&mut chip, block, CTRL))
        };
        assert_eq!(enabled(masks | 1), [1, 0b1000, 0], "no operation");
        assert_eq!(enabled(NEXTPREV_SM_ENABLE | masks | 1), [1, 0b1011, 0b0100]);
        let both = NEXTPREV_SM_ENABLE | NEXTPREV_SM_DISABLE;
        assert_eq!(enabled(both | 0b0001 << NEXT_PIO_MASK), [0, 0b1010, 0b0100]);
        let disable = NEXTPREV_SM_DISABLE | 0b0100 << PREV_PIO_MASK;
        assert_eq!(enabled(disable), [0, 0b1010, 0]);
    }
}

/// State machines of two blocks that one write enables, with their dividers
/// restarted, run in step.
///
/// Table 1038: "This allows state machines in a neighbouring PIO block to be
/// started/stopped/clock-synced exactly simultaneously with a write to this PIO
/// block's CTRL register".
#[test]
fn ctrl_starts_two_blocks_in_step() {
    let (mut chip, _) = chip(Kind::Rp2350);
    function(&mut chip, DATA, 7);
    pad(&mut chip, DATA, 0x52);
    for (block, pin) in [(PIO0, OUT), (PIO1, DATA)] {
        // SET PINS, 1 and SET PINS, 0.
        write_to(&mut chip, block, INSTR_MEM0, 0xE001);
        write_to(&mut chip, block, INSTR_MEM0 + 4, 0xE000);
        write_to(&mut chip, block, SM0_EXECCTRL, wrap(0, 1));
        write_to(&mut chip, block, SM0_PINCTRL, pins(pin, 1));
        write_to(&mut chip, block, SM0_INSTR, 0xE081);
        // The dividers start apart.
        write_to(&mut chip, block, SM0_CLKDIV, 5 << 16);
        write_to(&mut chip, block, CTRL, 1 << 8);
        run_for(&mut chip, 2);
    }
    // The first cycle that they execute.
    let start = chip.cycles() + 1;
    let others = NEXTPREV_CLKDIV_RESTART | NEXTPREV_SM_ENABLE | 1 << NEXT_PIO_MASK;
    write(&mut chip, CTRL, others | 1 << 8 | 1);
    run_to(&mut chip, start + 20);
    let expected = "LHHHHHLLLLLHHHHH";
    assert_eq!(wave(&chip, OUT, start, 16), expected);
    assert_eq!(wave(&chip, DATA, start, 16), expected);
}

/// A neighbour held in reset takes no operation of CTRL.
#[test]
fn ctrl_does_not_enable_a_neighbour_in_reset() {
    let (mut chip, _) = chip(Kind::Rp2350);
    chip.hold("PIO1");
    write(&mut chip, CTRL, NEXTPREV_SM_ENABLE | 0xF << NEXT_PIO_MASK);
    chip.release("PIO1");
    assert_eq!(read_from(&mut chip, PIO1, CTRL), 0);
}

// ---- the instructions ----

/// WAIT JMPPIN waits for the pin that EXECCTRL's JMP_PIN gives, and up to three
/// after it, around from 31 to 0.
///
/// Section 11.4.3.2: "wait on the pin indexed by the PINCTRL_JMP_PIN
/// configuration, plus an Index in the range 0-3, all modulo 32. Other values
/// of Index are reserved".
#[test]
fn wait_jmppin_waits_for_the_jump_pin_plus_its_index() {
    // The host drives GPIO3.
    for (jmp_pin, index) in [(3, 0), (1, 2), (0, 3)] {
        let (mut chip, host) = chip(Kind::Rp2350);
        // WAIT 1 JMPPIN + index, and IRQ SET 0.
        load(&mut chip, &[0x20E0 + index, 0xC000]);
        write(&mut chip, SM0_EXECCTRL, EXECCTRL_RESET | jmp_pin << 24);
        enable(&mut chip, 1);
        run_for(&mut chip, 20);
        assert_eq!(read(&mut chip, IRQ), 0);
        chip.sim().drive(host, Drive::High);
        run_for(&mut chip, 10);
        assert_eq!(read(&mut chip, IRQ), 1, "{jmp_pin} + {index}");
    }
    let (mut chip, _) = chip(Kind::Rp2350);
    // JMP_PIN 30 and an index of 3 is GPIO1, which is pulled up here. GPIO33
    // does not exist.
    pad(&mut chip, 1, 0x5A);
    run_for(&mut chip, 10);
    write(&mut chip, SM0_EXECCTRL, EXECCTRL_RESET | 30 << 24);
    load(&mut chip, &[0x20E3, 0xC000]);
    enable(&mut chip, 1);
    run_for(&mut chip, 10);
    assert_eq!(read(&mut chip, IRQ), 1);
    assert_eq!(refused(&mut chip, 0x20E4), what("WAIT JMPPIN with a reserved index above 3"));
}

/// MOV PINDIRS writes the directions of the pins that OUT is mapped to.
///
/// Section 11.4.10.2: "PINDIRS (Uses same pin mapping as OUT)". Section 11.1.1:
/// "This allows changing the direction of all OUT-mapped pins with a single
/// instruction".
#[test]
fn mov_pindirs_sets_the_directions_of_the_out_pins() {
    let (mut chip, _) = chip(Kind::Rp2350);
    let program = pio_asm!(version = "1", "mov pindirs, ~null\n mov pindirs, null");
    write(&mut chip, SM0_PINCTRL, pins(OUT, 4));
    force(&mut chip, &program.instructions[..1]);
    assert_eq!(read(&mut chip, DBG_PADOE), 0b1111 << OUT);
    force(&mut chip, &program.instructions[1..]);
    assert_eq!(read(&mut chip, DBG_PADOE), 0);
    write(&mut chip, SM0_EXECCTRL, EXECCTRL_RESET | INLINE_OUT_EN);
    let why = "MOV to the pin directions with INLINE_OUT_EN";
    assert_eq!(refused(&mut chip, program.instructions[0]), what(why));
}

/// MOV from STATUS reads an IRQ flag of the block or of a neighbour, or
/// compares the level of a FIFO.
///
/// Table 1052: STATUS_SEL 2 is "All-ones if the indexed IRQ flag is raised,
/// otherwise all-zeroes", with the index in STATUS_N, from 8 on for the next
/// lower-numbered PIO block and from 16 on for the next higher-numbered one.
/// STATUS_SEL 0 is "All-ones if TX FIFO level < N", and 1 "RX FIFO level < N".
#[test]
fn mov_status_reads_an_irq_flag_or_compares_a_fifos_level() {
    let (mut chip, _) = chip(Kind::Rp2350);
    write_to(&mut chip, PIO0, IRQ_FORCE, 1 << 1);
    write_to(&mut chip, PIO2, IRQ_FORCE, 1 << 2);
    write_to(&mut chip, PIO1, IRQ_FORCE, 1 << 3);
    write(&mut chip, TXF0, 0);
    write(&mut chip, TXF0, 0);
    let mut status = |select: u32, n: u32| {
        write(&mut chip, SM0_EXECCTRL, EXECCTRL_RESET | select << 5 | n);
        // MOV X, STATUS.
        force(&mut chip, &[0xA025]);
        x(&mut chip) != 0
    };
    let raised: Vec<u32> = (0..24).filter(|&n| status(2, n)).collect();
    assert_eq!(raised, [1, 8 + 2, 16 + 3]);
    assert_eq!([2, 3].map(|n| status(0, n)), [false, true], "two words in the TX FIFO");
    assert_eq!([0, 1].map(|n| status(1, n)), [false, true], "none in the RX FIFO");
}

/// What EXECCTRL's STATUS fields have reserved has no model.
///
/// Table 1052: "values of STATUS_N greater than the current FIFO depth are
/// reserved, and have undefined behaviour".
#[test]
fn a_reserved_status_is_not_modelled() {
    let depth = "MOV STATUS with STATUS_N above the depth of the FIFO";
    for (shiftctrl, select, n, why) in [
        (0, 0, 5, depth),
        (0, 1, 5, depth),
        (FJOIN_TX, 0, 9, depth),
        (0, 2, 24, "MOV STATUS with a reserved index of an IRQ flag in STATUS_N"),
        (0, 3, 0, "MOV STATUS with the reserved STATUS_SEL 3"),
    ] {
        let (mut chip, _) = chip(Kind::Rp2350);
        write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | shiftctrl);
        write(&mut chip, SM0_EXECCTRL, EXECCTRL_RESET | select << 5 | n);
        assert_eq!(refused(&mut chip, 0xA025), what(why), "{select} {n}");
    }
}

/// IN_COUNT masks the pins of the IN mapping from that one on to 0.
///
/// Table 1053: IN_COUNT is "the number of pins which are not masked to 0 when
/// read by an IN PINS, WAIT PIN or MOV x, PINS instruction", and "A count of 32
/// is encoded with a field value of 0".
#[test]
fn in_count_masks_the_pins_above_it() {
    let (mut chip, _) = chip(Kind::Rp2350);
    // GPIO4 to GPIO9 are pulled up, and IN is mapped from GPIO4 on.
    for pin in 4..10 {
        pad(&mut chip, pin, 0x5A);
    }
    write(&mut chip, SM0_PINCTRL, 4 << 15);
    run_for(&mut chip, 10);
    for (count, pins) in [(0, 0x3F), (3, 0b111), (8, 0x3F)] {
        // IN shifts to the left.
        write(&mut chip, SM0_SHIFTCTRL, OUT_SHIFTDIR | count);
        // MOV X, PINS, and then IN PINS, 5 and PUSH.
        force(&mut chip, &[0xA020]);
        assert_eq!(x(&mut chip), pins, "MOV with {count}");
        force(&mut chip, &[0x4005, PUSH]);
        assert_eq!(read(&mut chip, RXF0), pins & 0x1F, "IN with {count}");
    }
    // WAIT 0 PIN 2 and IRQ SET 0, where pin 2 is high.
    load(&mut chip, &[0x2022, 0xC000]);
    write(&mut chip, SM0_EXECCTRL, wrap(0, 1));
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | 3);
    enable(&mut chip, 1);
    run_for(&mut chip, 10);
    assert_eq!(read(&mut chip, IRQ), 0);
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | 2);
    run_for(&mut chip, 2);
    assert_eq!(read(&mut chip, IRQ), 1, "it is masked");
}

// ---- random access to the RX FIFO ----

/// With FJOIN_RX_PUT a state machine writes the entries of its RX FIFO in any
/// order, by an index or by Y, and the system reads them.
///
/// Section 11.4.8.2: "If IdxI (index by immediate) is set, the RX FIFO's
/// registers are indexed by the two least-significant bits of the Index
/// operand. Otherwise, they are indexed by the two least-significant bits of
/// the Y register", and "the system can also read the RX FIFO registers with
/// random access via RXF0_PUTGET0 through RXF0_PUTGET3". Table 1069: they are 0
/// after reset.
#[test]
fn a_state_machine_puts_words_that_the_system_reads() {
    let (mut chip, _) = chip(Kind::Rp2350);
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | FJOIN_RX_PUT);
    let entries = |chip: &mut Chip| {
        [0, 4, 8, 12].map(|at| chip.read(PIO0 + RXF0_PUTGET0 + at, Size::Word).unwrap())
    };
    assert_eq!(entries(&mut chip), [0; 4]);
    force(&mut chip, &[set_x(7), ISR_X, PUT + 2]);
    assert_eq!(entries(&mut chip), [0, 0, 7, 0]);
    // The ISR keeps its word. Y is 5, whose two low bits are 1.
    force(&mut chip, &[set_y(5), PUT_Y]);
    assert_eq!(entries(&mut chip), [0, 7, 7, 0]);
    force(&mut chip, &[set_x(9), ISR_X, PUT + 2]);
    assert_eq!(entries(&mut chip), [0, 7, 9, 0]);
}

/// With FJOIN_RX_GET the system writes the entries of the RX FIFO, and the
/// state machine reads them into its OSR in any order.
///
/// Section 11.4.9.2: "Read the selected RX FIFO entry into the OSR", and "the
/// system can also write the RX FIFO registers with random access".
#[test]
fn a_state_machine_gets_words_that_the_system_writes() {
    let (mut chip, _) = chip(Kind::Rp2350);
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | FJOIN_RX_GET);
    write(&mut chip, SM0_PINCTRL, pins(0, 5));
    // SM2 has entries of its own.
    write(&mut chip, SM0_SHIFTCTRL + 2 * SM1, SHIFTCTRL_RESET | FJOIN_RX_GET);
    for (entry, word) in [(0, 3), (1, 5), (3, 17), (2 * 4, 30)] {
        chip.write(PIO0 + RXF0_PUTGET0 + 4 * entry, Size::Word, word).unwrap();
    }
    let mut got = |get: &[u16]| {
        force(&mut chip, get);
        // OUT PINS, 32.
        force(&mut chip, &[0x6000]);
        read(&mut chip, DBG_PADOUT)
    };
    assert_eq!(got(&[GET + 3]), 17);
    assert_eq!(got(&[GET]), 3);
    assert_eq!(got(&[set_y(0b101), GET_Y]), 5);
    // JMP !OSRE, 9: the OSR is empty after the OUT, and full after the MOV.
    force(&mut chip, &[0x00E9]);
    assert_eq!(read(&mut chip, SM0_ADDR), 0);
    force(&mut chip, &[GET, 0x00E9]);
    assert_eq!(read(&mut chip, SM0_ADDR), 9);
}

/// With both, the entries are scratch registers of the state machine, which the
/// system does not reach.
///
/// Section 11.4.8.2: "the system can no longer access the RX FIFO storage
/// registers, but the state machine can now put/get the registers in arbitrary
/// order".
#[test]
fn a_state_machine_gets_back_what_it_put() {
    let (mut chip, _) = chip(Kind::Rp2350);
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | FJOIN_RX_PUT | FJOIN_RX_GET);
    write(&mut chip, SM0_PINCTRL, pins(0, 5));
    force(&mut chip, &[set_x(21), ISR_X, PUT + 1, set_x(0), ISR_X, PUT]);
    // MOV X, OSR, and MOV PINS, X.
    force(&mut chip, &[GET + 1, X_OSR, 0xA001]);
    assert_eq!(read(&mut chip, DBG_PADOUT), 21);
    let entry = PIO0 + RXF0_PUTGET0 + 4;
    let why = "a read of RXFx_PUTGETy without FJOIN_RX_PUT alone";
    assert_eq!(chip.read(entry, Size::Word), Err(what(why)));
    let why = "a write of RXFx_PUTGETy without FJOIN_RX_GET alone";
    assert_eq!(chip.write(entry, Size::Word, 0), Err(what(why)));
}

/// The system only reads what the state machine writes, and only writes what it
/// reads.
///
/// Section 11.4.8.3: "The RX FIFO storage registers have only a single read
/// port and write port, and access through each port is assigned to only one of
/// (system, state machine) at any time".
#[test]
fn the_system_has_the_port_that_the_state_machine_has_not() {
    let (mut chip, _) = chip(Kind::Rp2350);
    let entry = PIO0 + RXF0_PUTGET0;
    let read = Err(what("a read of RXFx_PUTGETy without FJOIN_RX_PUT alone"));
    let write_refused = Err(what("a write of RXFx_PUTGETy without FJOIN_RX_GET alone"));
    assert_eq!(chip.read(entry, Size::Word), read);
    assert_eq!(chip.write(entry, Size::Word, 1), write_refused);
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | FJOIN_RX_PUT);
    assert_eq!(chip.write(entry, Size::Word, 1), write_refused);
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | FJOIN_RX_GET);
    assert_eq!(chip.read(entry, Size::Word), read);
}

/// The RX FIFO is off while its storage is for random access, and the TX FIFO
/// has its four words.
///
/// Table 1053: "disable this state machine's RX FIFO", and "Setting this bit
/// will clear the FJOIN_TX and FJOIN_RX bits".
#[test]
fn random_access_takes_the_rx_fifo_away_and_clears_the_joins() {
    for random in [FJOIN_RX_PUT, FJOIN_RX_GET] {
        for join in [FJOIN_TX, FJOIN_RX] {
            let (mut chip, _) = chip(Kind::Rp2350);
            write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | join);
            write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | join | random);
            assert_eq!(read(&mut chip, SM0_SHIFTCTRL), SHIFTCTRL_RESET | random);
            // RXFULL, RXEMPTY and TXEMPTY of SM0.
            assert_eq!(read(&mut chip, FSTAT) & 0x0101_0101, 0x0100_0101);
            for word in 0..5 {
                write(&mut chip, TXF0, word);
            }
            assert_eq!(read(&mut chip, FLEVEL), 4);
            assert_eq!(read(&mut chip, FDEBUG), 1 << 16, "TXOVER");
        }
    }
}

/// Whether a change of the random access empties the FIFOs is open.
#[test]
fn a_change_of_the_random_access_with_words_in_a_fifo_is_not_modelled() {
    let (mut chip, _) = chip(Kind::Rp2350);
    write(&mut chip, TXF0, 1);
    let why = "FJOIN_RX_PUT or FJOIN_RX_GET changed, or set along with FJOIN_TX or FJOIN_RX, \
               while a FIFO holds words";
    let value = SHIFTCTRL_RESET | FJOIN_RX_PUT;
    assert_eq!(chip.write(PIO0 + SM0_SHIFTCTRL, Size::Word, value), Err(what(why)));
    // A change of the join does (table 1053).
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | FJOIN_TX);
    write(&mut chip, SM0_SHIFTCTRL, value);
    assert_eq!(read(&mut chip, FLEVEL), 0);
}

/// An entry that held a word of the FIFO is not read before it is written:
/// which of them the FIFO left a word in is not known.
#[test]
fn an_entry_that_was_part_of_a_fifo_is_written_before_it_is_read() {
    let (mut chip, _) = chip(Kind::Rp2350);
    force(&mut chip, &[PUSH]);
    read(&mut chip, RXF0);
    write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | FJOIN_RX_PUT);
    force(&mut chip, &[set_x(4), ISR_X, PUT + 1]);
    assert_eq!(chip.read(PIO0 + RXF0_PUTGET0 + 4, Size::Word), Ok(4));
    let why =
        "a read of an entry of the RX FIFO's storage that was not written since it was a FIFO";
    assert_eq!(chip.read(PIO0 + RXF0_PUTGET0, Size::Word), Err(what(why)));
}

/// What the datasheet leaves undefined of the random access has no model.
///
/// Sections 11.4.8.2 and 11.4.9.2: without FJOIN_RX_PUT or FJOIN_RX_GET the MOV
/// "is undefined", and "When IdxI is clear, all non-zero values of Index are
/// reserved encodings". Section 11.4.6.2: "The operation of the PUSH
/// instruction is undefined when SM0_SHIFTCTRL.FJOIN_RX_PUT or FJOIN_RX_GET is
/// set". Section 11.5.4: "Autopush must not be enabled".
#[test]
fn undefined_uses_of_the_random_access_are_not_modelled() {
    let reserved = "a reserved encoding of MOV to or from the RX FIFO";
    let push = "PUSH with FJOIN_RX_PUT or FJOIN_RX_GET, which is undefined";
    for (shiftctrl, instruction, why) in [
        (0, PUT, "MOV to the RX FIFO without FJOIN_RX_PUT, which is undefined"),
        (FJOIN_RX_GET, PUT, "MOV to the RX FIFO without FJOIN_RX_PUT, which is undefined"),
        (FJOIN_RX_PUT, GET, "MOV from the RX FIFO without FJOIN_RX_GET, which is undefined"),
        (FJOIN_RX_PUT, PUT_Y + 1, reserved),
        (FJOIN_RX_PUT, PUT + 4, reserved),
        (FJOIN_RX_PUT, PUT | 1 << 5, reserved),
        (FJOIN_RX_PUT, PUSH, push),
        (FJOIN_RX_GET, PUSH, push),
        // IN X, 1.
        (
            FJOIN_RX_PUT | AUTOPUSH,
            0x4021,
            "autopush with FJOIN_RX_PUT or FJOIN_RX_GET, which is undefined",
        ),
    ] {
        let (mut chip, _) = chip(Kind::Rp2350);
        write(&mut chip, SM0_SHIFTCTRL, SHIFTCTRL_RESET | shiftctrl);
        assert_eq!(refused(&mut chip, instruction), what(why), "{instruction:#x}");
    }
}

// ---- the pins ----

/// PIO2 drives a pin with function 8.
///
/// Table 678: PIO0 to PIO2 are functions 6 to 8 of every pin of the user bank.
#[test]
fn pio2_drives_a_pin_with_function_8() {
    let (mut chip, _) = chip(Kind::Rp2350);
    write_to(&mut chip, PIO2, SM0_PINCTRL, pins(OUT, 1));
    // SET PINDIRS, 1 and SET PINS, 1.
    write_to(&mut chip, PIO2, SM0_INSTR, 0xE081);
    run_for(&mut chip, 1);
    write_to(&mut chip, PIO2, SM0_INSTR, 0xE001);
    run_for(&mut chip, 2);
    assert_eq!(wave(&chip, OUT, chip.cycles(), 1), "Z", "PIO0 does not drive it");
    function(&mut chip, OUT, 8);
    assert_eq!(wave(&chip, OUT, chip.cycles(), 1), "H");
}

/// GPIOBASE is 0 or 16.
///
/// Table 1037: "Only the values 0 and 16 are supported (only bit 4 is
/// writable)".
#[test]
fn gpiobase_holds_bit_4_alone() {
    let (mut chip, _) = chip(Kind::Rp2350);
    assert_eq!(chip.read(PIO0 + GPIOBASE, Size::Word), Ok(0));
    for (written, held) in [(!0, 16), (0x2F, 0), (16, 16)] {
        chip.write(PIO0 + GPIOBASE, Size::Word, written).unwrap();
        assert_eq!(chip.read(PIO0 + GPIOBASE, Size::Word), Ok(held));
    }
}

/// With a GPIOBASE of 16 a block's pins are GPIO16 to GPIO47: it reads and
/// drives those, and no others.
///
/// Table 1037: GPIOBASE relocates "GPIO 0 (from PIO's point of view) in the
/// system GPIO numbering, to access more than 32 GPIOs from PIO".
#[test]
fn gpiobase_moves_a_blocks_pins_up() {
    let (mut chip, host) = Chip::rp2350b_driven("GPIO40");
    for name in ["IO_BANK0", "PADS_BANK0", "PIO0"] {
        chip.release(name);
    }
    for pin in [2, 18, 40, 47] {
        pad(&mut chip, pin, 0x52);
        function(&mut chip, pin, 6);
    }
    run_to(&mut chip, 100);
    write(&mut chip, SM0_PINCTRL, pins(OUT, 1));
    // SET PINDIRS, 1: GPIO2, and then GPIO18.
    force(&mut chip, &[0xE081]);
    run_for(&mut chip, 1);
    let driven = |chip: &Chip| [2, 18, 47].map(|pin| wave(chip, pin, chip.cycles(), 1)).concat();
    assert_eq!(driven(&chip), "LZZ");
    chip.write(PIO0 + GPIOBASE, Size::Word, 16).unwrap();
    run_for(&mut chip, 1);
    assert_eq!(driven(&chip), "ZLZ");
    assert_eq!(read(&mut chip, DBG_PADOE), 1 << OUT, "as the block numbers them");
    // Pin 31 is GPIO47.
    write(&mut chip, SM0_PINCTRL, pins(31, 1));
    force(&mut chip, &[0xE001, 0xE081]);
    run_for(&mut chip, 1);
    assert_eq!(driven(&chip), "ZLH");
    // WAIT 1 GPIO 24, which is GPIO40, and IRQ SET 0.
    load(&mut chip, &[0x2098, 0xC000]);
    enable(&mut chip, 1);
    run_for(&mut chip, 20);
    assert_eq!(read(&mut chip, IRQ), 0);
    chip.sim().drive(host, Drive::High);
    run_for(&mut chip, 10);
    assert_eq!(read(&mut chip, IRQ), 1);
}
