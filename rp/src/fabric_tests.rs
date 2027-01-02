//! How the bus masters hold each other up at the ports of the bus fabric.
//!
//! The expected numbers are as an RP2040 B1 gave them with the same loops. How
//! two loops meet there depends on the code before them, so that a test which
//! compares the cycles of a run allows for the few that differ for that reason.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::{Stop, Time};

use crate::rp2040::{Config, device};
use crate::tests::{code, release, rom_with};

// The banks of the SRAM: a word in each of the first four, and two of 4 kB.
const BANKS: [u32; 4] = [0x2000_0000, 0x2000_0004, 0x2000_0008, 0x2000_000C];
const BANK4: u32 = 0x2004_0000;
const BANK5: u32 = 0x2004_1000;
/// CHIP_ID of SYSINFO, on the APB.
const ON_APB: u32 = 0x4000_0000;

const BUSCTRL: u32 = 0x4003_0000;
const DMA: u32 = 0x5000_0000;

/// The XIP cache as SRAM, and CTRL of the XIP block.
const CACHE: u32 = 0x1500_0000;
const XIP_CTRL: u32 = 0x1400_0000;

/// 512 turns of a loop, which are longer than the flush of the XIP cache after
/// reset: `movs r6, #128`, `lsls r6, r6, #2`, `subs r6, #1` and `bne`.
const DELAY: &[u16] = &[0x2680, 0x00B6, 0x3E01, 0xD1FD];

// What PERFSEL selects: the contested accesses to a port. All of them are the
// next.
const XIP: u32 = 16;
const SRAM4: u32 = 6;
const SRAM1: u32 = 12;
const SRAM0: u32 = 14;

// The bodies of the loops, which have the address of their data in r0.
const NOP: &[u16] = &[0xBF00];
/// `str r1, [r0]`.
const STORE: &[u16] = &[0x6001];
/// `ldr r3, [r0]`.
const LOAD: &[u16] = &[0x6803];
const LOAD_NOP: &[u16] = &[0x6803, 0xBF00];
/// `b` to the instruction after the one that follows, a `nop`.
const BRANCH: &[u16] = &[0xE000, 0xBF00];
/// `mov r3, lr`, `bl` to the next instruction and `mov lr, r3`.
const CALL: &[u16] = &[0x4673, 0xF000, 0xF800, 0x469E];

/// `adr r3`, `adds r3, #1`, `nop` and `blx r3` to the next instruction.
const CALL_REGISTER: &[u16] = &[0xA301, 0x3301, 0xBF00, 0x4798];
/// `adr r3`, `adds r3, #1`, `push {r3}` and `pop {pc}` to the next instruction.
const RETURN: &[u16] = &[0xA301, 0x3301, 0xB408, 0xBD00];
/// The same with the `pop` in the first half of its word, which it leaves.
const RETURN_EVEN: &[u16] = &[0xA302, 0x3301, 0xBF00, 0xB408, 0xBD00, 0xBF00];

/// What one core does: 16 times `body` in each of its turns.
#[derive(Clone, Copy)]
struct Loop {
    body: &'static [u16],
    /// Where its code is.
    at: u32,
    data: u32,
    turns: u32,
}

/// 64 turns of a loop of core 0, which the tests measure.
fn measured(body: &'static [u16], data: u32) -> Loop {
    Loop { body, at: BANK4, data, turns: 64 }
}

/// A loop without an end, on core 1.
fn endless(body: &'static [u16], data: u32) -> Loop {
    Loop { body, at: BANK5, data, turns: u32::MAX }
}

/// An RP2040 whose cores have these loops to do, each with the SysTick as its
/// clock, and sleep after.
fn chip(loops: &[Loop]) -> Standalone {
    chip_starting(loops, &[])
}

/// As [`chip`], with `first` before the loops.
fn chip_starting(loops: &[Loop], first: &[u16]) -> Standalone {
    let mut program: Vec<u8> = first.iter().flat_map(|half| half.to_le_bytes()).collect();
    program.extend(code(thumb_asm!(
        "
            ldr r5, =0xE000E010     @ SYST_CSR
            ldr r6, =0x00FFFFFF
            str r6, [r5, #4]
            str r6, [r5, #8]
            movs r6, #5
            str r6, [r5]
            bx r4
        "
    )));
    let config = Config::new(device(), &rom_with(&program));
    let config = config.param("fROSC", Param::Typical).unwrap();
    let config = if loops.len() == 1 { config.core_1_held() } else { config };
    let mut chip = Standalone::new(config).unwrap();
    for name in ["BUSCTRL", "SYSINFO", "DMA"] {
        release(&mut chip, name);
    }
    for (core, &Loop { body, at, data, turns }) in loops.iter().enumerate() {
        // ldr r7, [r2] and a nop, then the loop.
        let mut words = vec![0x6817, 0xBF00];
        words.extend(body.repeat(16));
        // subs r1, #1. bne to the start of the loop.
        words.push(0x3901);
        let back = 2 - (words.len() as i32 + 2);
        words.push(0xD100 | (back & 0xFF) as u16);
        // ldr r5, [r2], subs r5, r7, r5 and wfi.
        words.extend([0x6815, 0x1B7D, 0xBF30]);
        for (addr, half) in (at..).step_by(2).zip(words) {
            chip.write(addr, Size::Half, half.into()).unwrap();
        }
        let cpu = chip.core_mut(core);
        // SYST_CVR, and the address of the code.
        (cpu.r[0], cpu.r[1], cpu.r[2], cpu.r[4]) = (data, turns, 0xE000_E018, at | 1);
    }
    chip
}

/// Count the contested and all accesses to two ports.
fn counters_select(chip: &mut Standalone, ports: [u32; 2]) {
    let events = ports.into_iter().flat_map(|port| [port, port + 1]);
    for (register, event) in (BUSCTRL + 0x0C..).step_by(8).zip(events) {
        chip.write(register, Size::Word, event).unwrap();
    }
}

/// Run until core 0 sleeps, and give the cycles of its loop and what each
/// counter counted.
fn run(chip: &mut Standalone) -> (u32, [u32; 4]) {
    chip.run(20_000).unwrap();
    let counter = |number: u32| chip.read(BUSCTRL + 0x08 + 8 * number, Size::Word).unwrap();
    let counters = [0, 1, 2, 3].map(counter);
    (chip.core(0).r[5], counters)
}

/// Start channel `channel` of the DMA with `count` words, from one address to
/// another. It asks for them all at once, or for three in four cycles.
fn dma_start(chip: &mut Standalone, from: u32, to: u32, count: u32, paced: bool) {
    // TIMER0.
    chip.write(DMA + 0x420, Size::Word, 3 << 16 | 4).unwrap();
    for (offset, value) in [(0x0, from), (0x4, to), (0x8, count)] {
        chip.write(DMA + offset, Size::Word, value).unwrap();
    }
    let request = if paced { 59 } else { 63 };
    chip.write(DMA + 0xC, Size::Word, request << 15 | 2 << 2 | 1).unwrap();
}

/// Assert that a loop took `cycles`, but for 1 in 50.
fn assert_near(cycles: u32, measured: u32) {
    assert!(cycles.abs_diff(measured) * 50 <= measured, "{cycles} cycles, not {measured}");
}

/// A core alone waits for nobody, and fetches each word of its code once, but
/// for the one or two it has fetched ahead at the branch of a turn.
///
/// On an RP2040 B1 the loops took as many cycles, and 26 accesses to the bank
/// of the code were from around the loop: 666, 1178, 3226 and 666 in all.
#[test]
fn a_core_alone_is_not_held_up() {
    for (body, cycles, fetches) in
        [(NOP, 1218, 640), (BRANCH, 2242, 1152), (CALL, 5314, 3200), (LOAD, 2242, 640)]
    {
        let mut chip = chip(&[measured(body, BANKS[0])]);
        counters_select(&mut chip, [SRAM0, SRAM4]);
        let (took, counted) = run(&mut chip);
        let loads = if body == LOAD { 1024 } else { 0 };
        assert_eq!((took, counted), (cycles, [0, loads, 0, fetches + 3]));
    }
}

/// A core fetches nothing past a BLX in the second half of its word, or a POP
/// into PC in either half.
///
/// On an RP2040 B1 the loops took as many cycles, and 26 accesses to the bank
/// of the code were from around the loop: 2205, 2202 and 3226 in all.
#[test]
fn a_core_fetches_nothing_past_a_branch_in_its_word() {
    for (body, cycles, fetches) in
        [(CALL_REGISTER, 5314, 2176), (RETURN, 8386, 2176), (RETURN_EVEN, 9410, 3200)]
    {
        let mut chip = chip(&[measured(body, BANKS[0])]);
        counters_select(&mut chip, [SRAM0, SRAM4]);
        let (took, [.., counted]) = run(&mut chip);
        assert_eq!(took, cycles);
        assert_eq!(counted, fetches + 3);
    }
}

/// A core that loads from the bank of its code is not slower for it: it has one
/// bus for both.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.1: "the Cortex-M0+ processors,
/// which each have a single AHB-Lite port". On an RP2040 B1 the loop took 2242
/// cycles in both cases.
#[test]
fn code_and_data_in_one_bank_cost_a_core_nothing() {
    let mut chip = chip(&[measured(LOAD, BANK4 + 0xF00)]);
    counters_select(&mut chip, [SRAM0, SRAM4]);
    assert_eq!(run(&mut chip), (2242, [0, 0, 0, 643 + 1024]));
}

/// Two cores that fetch from one bank hold each other up, by how often the
/// other uses it.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.3.1: an access "may have to
/// wait longer due to contention from other system bus masters". An RP2040 B1
/// took these cycles, 1218 and 2242 without the other core.
#[test]
fn cores_whose_code_is_in_one_bank_hold_each_other_up() {
    for (body, other, cycles) in [
        (NOP, NOP, 1281),
        (NOP, BRANCH, 1281),
        (NOP, LOAD, 1319),
        (NOP, LOAD_NOP, 1667),
        (BRANCH, NOP, 2305),
        (BRANCH, BRANCH, 2305),
        (BRANCH, LOAD, 2307),
        (LOAD, LOAD_NOP, 2305),
        (LOAD_NOP, LOAD, 3946),
    ] {
        let other = Loop { at: BANK4 + 0x300, ..endless(other, BANKS[1]) };
        let (took, _) = run(&mut chip(&[measured(body, BANKS[0]), other]));
        assert_near(took, cycles);
    }
}

/// Two cores whose data is in one bank hold each other up, unless their
/// accesses fall into the gaps of the other's.
///
/// An RP2040 B1 took 3237 cycles for loads against loads with a `nop` between
/// them, 1000 of the 1024 being contested, and 3266 for two of the latter,
/// where none was.
#[test]
fn cores_whose_data_is_in_one_bank_hold_each_other_up() {
    for (body, cycles, contested) in [(LOAD, 3237, 1000..=1024), (LOAD_NOP, 3266, 0..=0)] {
        let mut chip = chip(&[measured(body, BANKS[0]), endless(LOAD_NOP, BANKS[0])]);
        counters_select(&mut chip, [SRAM0, SRAM4]);
        let (took, [waited, ..]) = run(&mut chip);
        assert_near(took, cycles);
        assert!(contested.contains(&waited), "{waited}");
    }
}

/// Two cores whose code and data are in banks of their own do not hold each
/// other up, and neither does one that sleeps.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.1.1: the crossbar lets "up to
/// four" accesses be made in a cycle. On an RP2040 B1 the loop took 2242 cycles
/// with and without the other.
#[test]
fn cores_on_different_banks_do_not_hold_each_other_up() {
    for other in [endless(LOAD, BANKS[1]), Loop { turns: 1, ..endless(LOAD, BANKS[0]) }] {
        let mut chip = chip(&[measured(LOAD, BANKS[0]), other]);
        counters_select(&mut chip, [SRAM0, SRAM4]);
        let (took, [_, _, contested, _]) = run(&mut chip);
        assert_near(took, 2242);
        assert_eq!(contested, 0);
    }
}

/// An RP2040 with these loops to do and the XIP cache as SRAM.
fn chip_with_cache(loops: &[Loop]) -> Standalone {
    let mut chip = chip_starting(loops, DELAY);
    chip.write(XIP_CTRL, Size::Word, 0).unwrap();
    chip.advance_to(chip.time_of_cycle(1100)).unwrap();
    chip.write(CACHE, Size::Word, 0).unwrap();
    counters_select(&mut chip, [XIP, SRAM4]);
    chip
}

/// The XIP cache as SRAM is on the port of the flash, and a read that follows a
/// write there takes a cycle more.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.6.3.1: "Reads and writes are
/// one cycle, but there is a wait state on consecutive write-read sequences".
/// An RP2040 B1 took 2242 cycles with 1024 accesses for loads and for stores of
/// one core. With another that loads it took 2242 to 2306 for loads, by how the
/// loops met, and 3130 to 3138 for stores. The model has 3138 or 3202 for
/// those.
#[test]
fn the_cache_as_sram_has_a_wait_state_between_a_write_and_a_read() {
    for body in [LOAD, STORE] {
        let (took, [contested, all, ..]) = run(&mut chip_with_cache(&[measured(body, CACHE)]));
        assert_eq!((took, contested, all), (2242, 0, 1024));
    }
    for (body, cycles) in [(LOAD, 2242..=2306), (STORE, 3130..=3202)] {
        let mut chip = chip_with_cache(&[measured(body, CACHE), endless(LOAD, CACHE)]);
        let (took, _) = run(&mut chip);
        assert!(cycles.contains(&took), "{took}");
    }
}

/// The same with the DMA, whose writes come in every cycle that the core
/// leaves.
///
/// An RP2040 B1 took 2242 cycles with its reads and 3266 with its writes, and
/// all 1024 loads were contested.
#[test]
fn the_dma_has_a_core_wait_as_it_writes_to_the_cache_as_sram() {
    for (from, to, cycles) in [(CACHE, BANKS[1], 2242), (BANKS[1], CACHE, 3266)] {
        let mut chip = chip_with_cache(&[measured(LOAD, CACHE)]);
        dma_start(&mut chip, from, to, u32::MAX, false);
        let (took, [contested, ..]) = run(&mut chip);
        assert_eq!((took, contested), (cycles, 1024));
    }
}

/// On the APB, which is busy for three cycles with a read, two cores take
/// turns, even if one has a high priority: the next is chosen while the bus is
/// busy.
///
/// An RP2040 B1 took 6274, 6196, 6242 and 6274 cycles, where one core alone
/// takes 4290.
#[test]
fn cores_take_turns_on_the_apb_whatever_their_priority() {
    for (priority, cycles) in [(0, 6274), (0x01, 6196), (0x10, 6242), (0x11, 6274)] {
        let mut chip = chip(&[measured(LOAD, ON_APB), endless(LOAD, ON_APB)]);
        chip.write(BUSCTRL, Size::Word, priority).unwrap();
        assert_near(run(&mut chip).0, cycles);
    }
}

/// The DMA leaves a core its turns at a bank that it reads or writes in every
/// cycle, which the core needs in every other, and all of the core's accesses
/// are contested.
///
/// An RP2040 B1 took 2242 cycles, as without the DMA, and counted 1024 and a
/// few contested accesses besides the DMA's.
#[test]
fn the_dma_leaves_a_core_its_turns() {
    for (from, to) in [(BANKS[0], BANKS[1]), (BANKS[1], BANKS[0])] {
        let mut chip = chip(&[measured(LOAD, BANKS[0])]);
        counters_select(&mut chip, [SRAM0, SRAM1]);
        dma_start(&mut chip, from, to, u32::MAX, false);
        let (took, [contested, ..]) = run(&mut chip);
        assert_eq!((took, contested), (2242, 1024));
    }
}

/// A master of high priority goes first at a port, and one of low priority has
/// what it leaves.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.1.1.1: "If a master has high
/// priority it will always win over a low priority one". With the DMA's ports
/// asking in three of four cycles for words in the core's bank, an RP2040 B1
/// took 4354 cycles where the port with the high priority was there, and 2242
/// where the other was.
#[test]
fn a_dma_of_high_priority_takes_the_turns_of_a_core() {
    const DMA_R: u32 = 1 << 8;
    const DMA_W: u32 = 1 << 12;
    let (read, write) = ((BANKS[0], BANKS[1]), (BANKS[1], BANKS[0]));
    for (priority, (from, to), cycles) in [
        (DMA_R, read, 4354),
        (DMA_R, write, 2242),
        (DMA_W, read, 2242),
        (DMA_W, write, 4353),
        (DMA_R | DMA_W, read, 4354),
        (DMA_R | DMA_W, write, 4352),
    ] {
        let mut chip = chip(&[measured(LOAD, BANKS[0])]);
        chip.write(BUSCTRL, Size::Word, priority).unwrap();
        dma_start(&mut chip, from, to, u32::MAX, true);
        assert_near(run(&mut chip).0, cycles);
    }
}

/// The DMA's two ports and a core take turns at one bank, by their priorities.
///
/// An RP2040 B1 took 3202 cycles with low priorities, 2242 with a high one for
/// the core, and 2306 and 3330 with one for the DMA's reads and for its writes.
#[test]
fn a_core_and_both_ports_of_the_dma_take_turns() {
    for (priority, paced, cycles) in
        [(0, false, 3202), (1, false, 2242), (0x100, true, 2306), (0x1000, true, 3330)]
    {
        let mut chip = chip(&[measured(LOAD, BANKS[0])]);
        chip.write(BUSCTRL, Size::Word, priority).unwrap();
        dma_start(&mut chip, BANKS[0], BANKS[0], u32::MAX, paced);
        assert_near(run(&mut chip).0, cycles);
    }
}

/// A DMA of high priority that reads a bank in every cycle has a core wait for
/// all of its transfers.
///
/// An RP2040 B1 took 5232 cycles with 3000 transfers, 2990 more than without,
/// and counted a single contested access.
#[test]
fn a_dma_of_high_priority_can_starve_a_core() {
    let mut chip = chip(&[measured(LOAD, BANKS[0])]);
    counters_select(&mut chip, [SRAM0, SRAM4]);
    chip.write(BUSCTRL, Size::Word, 0x1100).unwrap();
    dma_start(&mut chip, BANKS[0], BANKS[1], 3000, false);
    let (took, [contested, all, ..]) = run(&mut chip);
    assert_near(took, 5232);
    assert_eq!((contested, all), (1, 3000 + 1024));
}

/// Two cores that both go round a loop of one branch are blocked for good, as
/// nothing that they do matters to the other.
#[test]
fn two_cores_in_empty_loops_are_blocked() {
    let mut chip = crate::tests::both_running(&[0xFE, 0xE7]);
    assert_eq!(chip.sim.run_until(Time::from_ms(1)), Ok(Stop::Halted));
}
