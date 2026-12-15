//! The generic chip in a simulation, with two test peripherals: an LED
//! register that drives a net, and an async timer that raises IRQ 0.
//! The clock runs at 1 MHz, so a cycle is a microsecond.

use microsim_core::Fault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral};
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_loader::Segment;

use crate::mcu::{Builder, Standalone};
use crate::scs::exception::{IRQ0, SYSTICK};
use crate::{Config, Size};

const FLASH: u32 = 0x0800_0000;
const RAM: u32 = 0x2000_0000;
const MAIN: u32 = FLASH + 0x100;
const HANDLERS: u32 = FLASH + 0x200;
const LED: u32 = 0x4000_0000;
const TIMER: u32 = 0x4000_1000;
const CLOCK: u32 = 0x4000_2000;

const B_SELF: u16 = 0xE7FE;
const NOP: u16 = 0xBF00;
const WFI: u16 = 0xBF30;
const BX_LR: u16 = 0x4770;
/// STR r1, [r0]
const STR_R1_R0: u16 = 0x6001;
/// STR r3, [r2]
const STR_R3_R2: u16 = 0x6013;

struct Led {
    driver: DriverId,
    value: u32,
}

impl MemoryMapped for Led {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, Fault> {
        Ok(self.value)
    }

    fn write(&mut self, _: u32, _: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        self.value = value;
        cx.drive(self.driver, if value & 1 != 0 { Drive::High } else { Drive::Low });
        Ok(())
    }
}

impl Peripheral for Led {
    fn poll(&mut self, _: &mut BusCx) {}
}

/// Writing a frequency in hertz switches the chip's clock to it, as a
/// clock controller does.
struct ClockControl;

impl MemoryMapped for ClockControl {
    fn read(&mut self, _: u32, _: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        Ok(cx.clock.hz() as u32)
    }

    fn write(&mut self, _: u32, _: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        cx.set_frequency(cx.cycle, u64::from(value));
        Ok(())
    }
}

impl Peripheral for ClockControl {
    fn poll(&mut self, _: &mut BusCx) {}
}

/// Writing 1 starts a count of 100 cycles, after which it requests IRQ 0
/// until 0 is written.
#[derive(Default)]
struct TimerRegs {
    start: bool,
    flag_at: Option<u64>,
}

impl Registers for TimerRegs {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, Fault> {
        Ok(u32::from(self.flag_at.is_some()))
    }

    fn write(&mut self, _: u32, _: Size, value: u32, _: &mut BusCx) -> Result<(), Fault> {
        if value & 1 != 0 {
            self.start = true;
        } else {
            self.flag_at = None;
        }
        Ok(())
    }

    /// A flag raised at one edge requests its interrupt from the next.
    fn interrupts(&self, cycle: u64) -> u32 {
        u32::from(self.flag_at.is_some_and(|at| cycle > at))
    }
}

async fn count(cx: Cx<TimerRegs>) {
    loop {
        while !cx.regs(|regs| std::mem::take(&mut regs.start)) {
            cx.written().await;
        }
        cx.clocks(100).await;
        let now = cx.now();
        cx.regs(|regs| regs.flag_at = Some(now));
    }
}

/// A chip with the LED and the timer, `main` at [`MAIN`], and handlers for
/// the given exceptions. Returns it, the LED's net and the handler
/// addresses.
fn chip(main: &[u16], handlers: &[(u32, &[u16])]) -> (Standalone, NetId, Vec<u32>) {
    let mut image = vec![0xFFu8; 0x400];
    let mut put = |addr: u32, bytes: &[u8]| {
        let at = (addr - FLASH) as usize;
        image[at..at + bytes.len()].copy_from_slice(bytes);
    };
    let halfwords = |code: &[u16]| code.iter().flat_map(|h| h.to_le_bytes()).collect::<Vec<u8>>();
    put(FLASH, &(RAM + 0x1000).to_le_bytes());
    put(FLASH + 4, &(MAIN | 1).to_le_bytes());
    put(MAIN, &halfwords(main));
    let mut addresses = vec![];
    let mut at = HANDLERS;
    for &(number, code) in handlers {
        put(FLASH + 4 * number, &(at | 1).to_le_bytes());
        put(at, &halfwords(code));
        addresses.push(at);
        at += (2 * code.len() as u32).next_multiple_of(4);
    }

    let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
    builder
        .memory("flash", FLASH, 0x1000, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", RAM, 0x1000, true, 0);
    let mut sim = Sim::new();
    let net = sim.add_net("LED");
    let driver = sim.add_driver(net);
    builder.peripheral("LED", LED, LED + 3, Led { driver, value: 0 });
    builder.peripheral("TIMER", TIMER, TIMER + 3, Async::new(TimerRegs::default(), count));
    builder.peripheral("CLOCK", CLOCK, CLOCK + 3, ClockControl);
    builder.pin("LED", net);
    let id = builder.add_to(&mut sim).unwrap();
    let mut mcu = Standalone { sim, id };
    mcu.load(&[Segment { addr: FLASH, data: image }]).unwrap();
    let net = mcu.pin("LED").unwrap();
    (mcu, net, addresses)
}

fn us(us: u64) -> Time {
    Time::from_us(us)
}

#[test]
fn a_peripheral_write_takes_effect_at_the_end_of_its_cycle() {
    let (mut mcu, led, _) = chip(&[STR_R1_R0, B_SELF], &[]);
    (mcu.cpu.r[0], mcu.cpu.r[1]) = (LED, 1);
    mcu.step().unwrap();
    // STR takes cycles 0 and 1; its access is in cycle 1 and takes effect
    // at the edge that ends it.
    assert_eq!(mcu.nets().history(led).last(), Some(&(us(2), Level::High)));
}

#[test]
fn a_loop_that_changes_nothing_ends_the_run() {
    let (mut mcu, _, _) = chip(&[B_SELF], &[]);
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
}

/// SysTick every 1000 cycles toggles the LED from its handler, while the
/// core sleeps in WFI. The simulation has to wake the sleeping chip for
/// SysTick.
#[test]
fn systick_wakes_a_sleeping_chip() {
    // MOVS r6, #1; EORS r5, r6; STR r5, [r4]; BX LR
    let toggle = [0x2601, 0x4075, 0x6025, BX_LR];
    // WFI; B back to the WFI
    let (mut mcu, led, _) = chip(&[STR_R3_R2, STR_R1_R0, 0xBF30, 0xE7FD], &[(SYSTICK, &toggle)]);
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3]) =
        (0xE000_E010, 0b111, 0xE000_E014, 999);
    mcu.cpu.r[4] = LED;
    assert_eq!(mcu.run(10_500), Ok(Stop::Deadline));
    // SysTick reaches zero at 1003, 2003, ...: entry takes 15 cycles, and
    // the STR in the handler ends 4 cycles later.
    let toggles: Vec<Time> =
        mcu.nets().history(led).iter().map(|&(time, _)| time).filter(|&t| t > Time::ZERO).collect();
    let expected: Vec<Time> = (0..10).map(|k| us(1022 + 1000 * k)).collect();
    assert_eq!(toggles, expected);
}

/// Loading firmware again resets the core, but the chip's time goes on:
/// the simulation around it cannot go back. SysTick counts from the reset.
#[test]
fn reloading_firmware_keeps_the_time() {
    // MOVS r6, #1; EORS r5, r6; STR r5, [r4]; BX LR
    let toggle = [0x2601, 0x4075, 0x6025, BX_LR];
    let (mut mcu, led, _) = chip(&[STR_R3_R2, STR_R1_R0, WFI, 0xE7FD], &[(SYSTICK, &toggle)]);
    let start = |mcu: &mut Standalone| {
        (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3], mcu.cpu.r[4]) =
            (0xE000_E010, 0b111, 0xE000_E014, 999, LED);
    };
    start(&mut mcu);
    assert_eq!(mcu.run(2_500), Ok(Stop::Deadline));
    let reloaded = mcu.cycles();
    assert!(reloaded >= 2_500);

    let image = mcu.mem.region("flash").unwrap().to_vec();
    mcu.load(&[Segment { addr: FLASH, data: image }]).unwrap();
    assert_eq!((mcu.cpu.pc, mcu.cycles()), (MAIN, reloaded));
    start(&mut mcu);
    assert_eq!(mcu.run(2_500), Ok(Stop::Deadline));
    // As in `systick_wakes_a_sleeping_chip`, counting from the reload.
    let toggles: Vec<Time> = mcu.nets().history(led).iter().map(|&(time, _)| time).collect();
    let expected = [1022, 2022, reloaded + 1022, reloaded + 2022].map(us);
    assert_eq!(toggles[1..], expected);
}

/// A peripheral's interrupt reaches a core spinning in `B .`: the chip is
/// blocked, and the simulation wakes it when the request appears.
#[test]
fn a_peripheral_interrupt_reaches_a_spinning_core() {
    // STR r6, [r0] (clear the request); MOVS r7, #1; BX LR
    let handler = [0x6006, 0x2701, BX_LR];
    let (mut mcu, _, h) = chip(&[STR_R3_R2, STR_R1_R0, B_SELF], &[(IRQ0, &handler)]);
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3]) = (TIMER, 1, 0xE000_E100, 1);
    mcu.cpu.r[6] = 0;
    while mcu.cpu.ipsr == 0 {
        mcu.step().unwrap();
    }
    // The timer starts at edge 4 and raises its flag at 104; the request
    // shows from 105, and B . ends at even cycles, so entry starts at 106.
    assert_eq!((mcu.cpu.pc, mcu.cycles()), (h[0], 106 + 15));
    while mcu.cpu.ipsr != 0 {
        mcu.step().unwrap();
    }
    assert_eq!(mcu.cpu.r[7], 1);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted), "nothing more happens");
}

/// A core skipping round `B .` skips whole iterations: with the loop on odd
/// cycles, the wake at the timer's even cycle must not put it mid-loop.
#[test]
fn a_spinning_core_skips_whole_iterations() {
    let handler = [0x6006, BX_LR];
    let (mut mcu, _, h) = chip(&[STR_R3_R2, STR_R1_R0, NOP, B_SELF], &[(IRQ0, &handler)]);
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3]) = (TIMER, 1, 0xE000_E100, 1);
    mcu.cpu.r[6] = 0;
    while mcu.cpu.ipsr == 0 {
        mcu.step().unwrap();
    }
    // The flag goes up at 104 and shows from 105, where an iteration of
    // B . (started at 5) ends, so entry starts there.
    assert_eq!((mcu.cpu.pc, mcu.cycles()), (h[0], 105 + 15));
}

/// A core asleep in WFI wakes for a peripheral's request: nothing else is
/// due, so the chip itself has to wake the simulation when the request
/// appears, one cycle after the flag.
#[test]
fn a_peripheral_interrupt_wakes_a_sleeping_core() {
    let handler = [0x6006, BX_LR];
    let (mut mcu, _, h) = chip(&[STR_R3_R2, STR_R1_R0, WFI, B_SELF], &[(IRQ0, &handler)]);
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3]) = (TIMER, 1, 0xE000_E100, 1);
    mcu.cpu.r[6] = 0;
    for _ in 0..100 {
        if mcu.cpu.ipsr != 0 {
            break;
        }
        mcu.step().unwrap();
    }
    // The flag goes up at 104 and the request shows from 105.
    assert_eq!((mcu.cpu.pc, mcu.cycles()), (h[0], 105 + 15));
}

/// A debugger's access happens at the core's cycle, after everything due
/// by then, also when the core has run past where the simulation stopped.
#[test]
fn a_debug_access_sees_what_is_due_at_the_cores_cycle() {
    // STR (start the timer at edge 2); then NOP; NOP; B back to the NOPs.
    let (mut mcu, _, _) = chip(&[STR_R1_R0, NOP, NOP, 0xE7FC], &[]);
    (mcu.cpu.r[0], mcu.cpu.r[1]) = (TIMER, 1);
    assert_eq!(mcu.run_until(Time::from_us(101)), Ok(Stop::Deadline));
    assert_eq!(mcu.cycles(), 102, "the branch from 100 ends past the deadline");
    assert_eq!(mcu.read(TIMER, Size::Word), Ok(1), "the flag went up at 102");
}

/// A write that switches the clock does so at the edge it takes effect:
/// the cycles before keep their times, the ones after are at the new
/// frequency. A peripheral counting cycles across the switch counts the
/// same number of them.
#[test]
fn a_register_write_can_switch_the_chip_clock() {
    // STR r3, [r2] (start the timer at edge 2); STR r1, [r0] (switch to
    // 4 MHz at edge 4); STR r5, [r4] (LED on at edge 6); B .
    let (mut mcu, led, _) = chip(&[STR_R3_R2, STR_R1_R0, 0x6025, B_SELF], &[]);
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3]) = (CLOCK, 4_000_000, TIMER, 1);
    (mcu.cpu.r[4], mcu.cpu.r[5]) = (LED, 1);
    for _ in 0..3 {
        mcu.step().unwrap();
    }
    assert_eq!(mcu.chip.clock().hz(), 4_000_000);
    assert_eq!(mcu.time_of_cycle(4), us(4), "edges up to the switch keep their times");
    assert_eq!(mcu.nets().history(led).last(), Some(&(Time::from_ns(4_500), Level::High)));
    // The timer's flag goes up 100 cycles after edge 2: at edge 102, which
    // is 4 µs + 98 quarter microseconds.
    // B . goes round in two cycles from edge 6, so the core stops on even
    // edges.
    assert_eq!(mcu.run_to(Time::from_ns(27_750)), Ok(Stop::Deadline));
    assert_eq!((mcu.cycles(), mcu.read(TIMER, Size::Word)), (100, Ok(0)));
    assert_eq!(mcu.run_to(Time::from_ns(28_500)), Ok(Stop::Deadline));
    assert_eq!((mcu.cycles(), mcu.read(TIMER, Size::Word)), (102, Ok(1)));
}

#[test]
fn a_write_to_a_rom_has_no_effect_and_one_to_flash_is_not_modelled() {
    let mut builder = Builder::new("SAMPLE", Config::cortex_m0plus(), 1_000_000);
    let mut contents = vec![0; 0x100];
    contents[..4].copy_from_slice(&[0x11, 0x22, 0x33, 0x44]);
    builder.rom("rom", 0, contents).memory("flash", FLASH, 0x100, false, 0xFF);
    let mut mcu = Standalone::new(builder).unwrap();
    assert_eq!(mcu.write(0, Size::Word, 0xFFFF_FFFF), Ok(()));
    assert_eq!(mcu.read(0, Size::Word), Ok(0x4433_2211));
    assert_eq!(
        mcu.write(FLASH, Size::Word, 0),
        Err(Fault::Unmodelled { what: "writing to flash" })
    );
}

/// Without memory at address 0 the core has no vector table to reset
/// from: that is a mistake in the chip's description, found when it is
/// built rather than when firmware is loaded.
#[test]
fn a_chip_without_memory_at_address_0_is_refused() {
    let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
    builder.memory("flash", FLASH, 0x1000, false, 0xFF);
    let Err(error) = Standalone::new(builder) else { panic!("the chip was built") };
    assert_eq!(
        error.to_string(),
        "cannot build the TEST: a Cortex-M0+ needs memory at address 0 for its vector table"
    );
}

/// A pin is found by its name, and a name the chip has no pin for is an
/// error that lists the pins it has.
#[test]
fn an_unknown_pin_is_named_with_the_pins_there_are() {
    let (mcu, net, _) = chip(&[B_SELF], &[]);
    assert_eq!(mcu.pin("LED"), Ok(net));
    let error = mcu.pin("LDE").unwrap_err();
    assert_eq!(error.to_string(), "the TEST has no pin LDE. Its pins are LED");
}

// ---- chips that share a net ----

/// An open-drain output: writing 1 pulls its net low, writing 0 lets it
/// go.
struct OpenDrain(DriverId);

impl MemoryMapped for OpenDrain {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, Fault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        cx.drive(self.0, if value & 1 != 0 { Drive::Low } else { Drive::HighZ });
        Ok(())
    }
}

impl Peripheral for OpenDrain {
    fn poll(&mut self, _: &mut BusCx) {}
}

/// Two chips on different clocks change one net in the order of their
/// writes, not in the order the simulation executes their instructions.
/// The slow chip's first store ends after the fast chip has pulled the
/// net low and let it go again. A store takes two cycles (Cortex-M0+ TRM,
/// DDI 0484C, table 3-1), and takes effect at the edge that ends it.
#[test]
fn chips_on_different_clocks_change_a_shared_net_in_time_order() {
    let mut sim = Sim::new();
    let wire = sim.add_net("wire");
    let pull_up = sim.add_driver(wire);
    sim.drive(pull_up, Drive::PullUp);

    let programs: [(u64, &[u16]); 2] = [
        (1_000_000, &[STR_R1_R0, B_SELF]),             // low from 2 us
        (16_000_000, &[STR_R1_R0, STR_R3_R2, B_SELF]), // low from 125 ns, let go at 250 ns
    ];
    for (hz, main) in programs {
        let mut image = vec![0xFFu8; 0x200];
        image[..4].copy_from_slice(&(RAM + 0x1000).to_le_bytes());
        image[4..8].copy_from_slice(&(MAIN | 1).to_le_bytes());
        for (index, halfword) in main.iter().enumerate() {
            image[0x100 + 2 * index..][..2].copy_from_slice(&halfword.to_le_bytes());
        }
        let mut builder = Builder::new("TEST", Config::cortex_m0plus(), hz);
        builder
            .memory("flash", FLASH, 0x1000, false, 0xFF)
            .alias(0, "flash")
            .memory("ram", RAM, 0x1000, true, 0);
        builder.peripheral("PAD", LED, LED + 3, OpenDrain(sim.add_driver(wire)));
        let id = builder.add_to(&mut sim).unwrap();
        let mcu = sim.get_mut(id);
        mcu.load(&[Segment { addr: FLASH, data: image }]).unwrap();
        (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3]) = (LED, 1, LED, 0);
    }

    assert_eq!(sim.run_until(us(10)), Ok(Stop::Halted));
    assert_eq!(
        sim.nets().history(wire),
        [
            (Time::ZERO, Level::High),
            (Time::from_ns(125), Level::Low),
            (Time::from_ns(250), Level::High),
            (us(2), Level::Low),
        ]
    );
}
