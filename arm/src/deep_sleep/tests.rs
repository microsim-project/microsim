//! Deep sleep on a chip whose power controller hears of it, around an
//! ARMv6-M core and an ARMv7-M one. The clock runs at 1 MHz, so a cycle is a
//! microsecond.

use microsim_asm::thumb_asm;
use microsim_core::chip::{self, Core, Machine, Standalone};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{self, Sim, Stop, Time};
use microsim_core::{Fault, PeripheralFault};
use microsim_loader::{EM_ARM, elf_parse};

use super::{DEEP_SLEEP, SLEEP, UNMODELLED};
use crate::mcu::{Builder, Describe, Memory};
use crate::mcu_tests::{Described, TimerRegs, count, in_peripheral, in_u1};
use crate::{Config, Cpu, v7m, v8m};

const FLASH: u32 = 0x0800_0000;
const RAM: u32 = 0x2000_0000;
const TIMER: u32 = 0x4000_0000;
const POWER: u32 = 0x4000_1000;

/// A power controller. It drives one pin high while the core is in deep
/// sleep, and firmware drives another with bit 0 of its register.
#[derive(Clone)]
struct Power {
    asleep: DriverId,
    led: DriverId,
    /// The cycles the chip takes to wake, or `None` to refuse deep sleep.
    wake_up: Option<u64>,
    /// The mode it expects.
    mode: u32,
}

impl MemoryMapped for Power {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "a read of the power controller" })
    }

    fn write(
        &mut self,
        _: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        cx.drive(self.led, if value & 1 != 0 { Drive::High } else { Drive::Low });
        Ok(())
    }
}

impl Registers for Power {
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let Some(wake_up) = self.wake_up else {
            return Err(PeripheralFault::Unmodelled { what: "Stop mode" });
        };
        match mode {
            Some(mode) => {
                assert_eq!(mode, self.mode);
                cx.drive(self.asleep, Drive::High);
            }
            None => {
                cx.drive(self.asleep, Drive::Low);
                cx.core_halt(wake_up);
            }
        }
        Ok(false)
    }
}

async fn idle(_: Cx<Power>) {
    std::future::pending::<()>().await;
}

/// A chip in a simulation, and the nets that show what it does.
struct Bench<C: Core> {
    mcu: Standalone<C>,
    /// High while the power controller has the core in deep sleep.
    asleep: NetId,
    /// What the firmware drives.
    led: NetId,
}

/// A chip around a core with the config `config`, running `elf`.
fn bench<C, K>(config: K, elf: &[u8], wake_up: Option<u64>, mode: u32) -> Bench<C>
where
    C: Core<Memory = Memory, Config = Box<dyn Describe<K>>>,
    K: Send + 'static,
    Box<dyn Describe<K>>: From<Builder<K>>,
{
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder
        .memory("flash", FLASH, 0x1000, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", RAM, 0x1000, true, 0);
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let [asleep, led] = ["ASLEEP", "LED"].map(|name| sim.net_add(name));
    let described = Described(move |sim: &mut sim::Builder| {
        let [asleep, led] = [asleep, led].map(|net| sim.driver_add(net, Electrical::PLACEHOLDER));
        let power = Power { asleep, led, wake_up, mode };
        builder.peripheral("TIMER", TIMER, TIMER + 3, Async::new(TimerRegs::default(), count));
        builder.peripheral("POWER", POWER, POWER + 3, Async::new(power, idle));
        builder
    });
    let described: Box<dyn Describe<K>> = Box::new(described);
    let id = Machine::<C>::builder("U1", described).rails(rails).build(&mut sim).unwrap();
    let mut mcu = Standalone { sim, id, rails };
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    Bench { mcu, asleep, led }
}

/// A chip that models deep sleep around an ARMv6-M core.
fn v6m(elf: &[u8], wake_up: Option<u64>) -> Bench<Cpu> {
    bench(Config { deep_sleep: true, ..Config::cortex_m0plus() }, elf, wake_up, DEEP_SLEEP)
}

/// A chip that models deep sleep around an ARMv7-M core.
fn v7m(elf: &[u8], wake_up: Option<u64>) -> Bench<v7m::Cpu> {
    bench(v7m::Config { deep_sleep: true, ..v7m::Config::cortex_m4f() }, elf, wake_up, DEEP_SLEEP)
}

impl<C: Core<Memory = Memory>> Bench<C> {
    fn run(&mut self) -> Result<Stop, Fault> {
        self.mcu.run(1_000)
    }

    /// The times at which a net went to `level`.
    fn went(&self, net: NetId, level: Level) -> Vec<Time> {
        let history = self.mcu.nets().history(net).iter();
        history.filter(|&&(_, now)| now == level).map(|&(time, _)| time).collect()
    }

    /// A word of RAM, by its place.
    fn word(&self, index: u32) -> u32 {
        self.mcu.mem.peek(RAM + 4 * index, Size::Word).unwrap()
    }
}

/// Turns the LED off, starts the timer, whose request comes 101 cycles
/// later, and sleeps deeply, in the way that the first word of RAM selects:
/// a [`Way`]. The handler ends that, clears the request and turns the LED on.
const SLEEPS: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .org 4 * 11 // SVCall
        .word svc
        .org 4 * 16 // IRQ 0
        .word handler
        .org 0x100
        .thumb_func
    main:
        ldr r4, =0x40000000 // the timer
        ldr r5, =0x40001000 // the power controller
        ldr r0, =0xE000ED10 // SCR
        ldr r2, =0xE000E100 // NVIC_ISER
        ldr r6, =0x20000000
        ldr r6, [r6]
        movs r1, #1
        movs r3, #0
        str r1, [r2]
        movs r2, #4 // SLEEPDEEP
        str r2, [r0]
        str r3, [r5]
        str r1, [r4]
        cmp r6, #1
        beq event
        cmp r6, #2
        beq on_exit
        wfi
        b .
    event:
        wfe
        b .
    on_exit:
        svc #0
        b .
        .thumb_func
    svc:
        movs r2, #6 // SLEEPDEEP and SLEEPONEXIT
        str r2, [r0]
        bx lr
        .thumb_func
    handler:
        movs r3, #0
        str r3, [r0]
        str r3, [r4]
        movs r1, #1
        str r1, [r5]
        bx lr
    "
);

/// Starts SysTick with a reload of 50 and its interrupt, and sleeps deeply
/// with PRIMASK set until the timer's request, 101 cycles later. The first
/// two words of RAM are SYST_CVR before that and after, and the third ICSR.
const KEEPS_SYSTICK: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .org 0x100
        .thumb_func
    main:
        cpsid i
        ldr r4, =0x40000000 // the timer
        ldr r0, =0xE000ED10 // SCR
        ldr r2, =0xE000E100 // NVIC_ISER
        ldr r3, =0xE000E010 // SYST_CSR
        ldr r5, =0x20000000
        movs r1, #4 // SLEEPDEEP
        str r1, [r0]
        movs r1, #50
        str r1, [r3, #4] // SYST_RVR
        str r1, [r3, #8] // SYST_CVR
        movs r1, #7
        str r1, [r3]
        movs r1, #1
        str r1, [r2]
        nop
        ldr r6, [r3, #8]
        str r1, [r4]
        wfi
        ldr r7, [r3, #8]
        str r6, [r5]
        str r7, [r5, #4]
        ldr r0, =0xE000ED04 // ICSR
        ldr r0, [r0]
        str r0, [r5, #8]
        movs r1, #0
        str r1, [r3]
        b .
    "
);

/// Sleeps deeply with PRIMASK set once the timer's request is pending, and
/// turns the LED on.
const PENDING: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .org 0x100
        .thumb_func
    main:
        cpsid i
        ldr r4, =0x40000000 // the timer
        ldr r5, =0x40001000 // the power controller
        ldr r0, =0xE000ED10 // SCR
        ldr r2, =0xE000E100 // NVIC_ISER
        movs r1, #4 // SLEEPDEEP
        str r1, [r0]
        movs r1, #1
        str r1, [r2]
        str r1, [r4]
        movs r3, #100
    spin:
        subs r3, #1
        bne spin
        wfi
        str r1, [r5]
        b .
    "
);

/// How [`SLEEPS`] goes to sleep, as the first word of RAM.
#[derive(Clone, Copy, Debug)]
enum Way {
    Wfi,
    Wfe,
    OnExit,
}

const WAYS: [Way; 3] = [Way::Wfi, Way::Wfe, Way::OnExit];

impl<C: Core<Memory = Memory>> Bench<C> {
    fn going(mut self, way: Way) -> Self {
        chip::Memory::debug_write(&mut self.mcu.mem, RAM, Size::Word, way as u32)
            .expect("RAM is there")
            .unwrap();
        self
    }
}

/// Each way into deep sleep tells the peripherals, and so does the interrupt
/// that wakes the core, at its cycle.
///
/// DDI 0419E and DDI 0403E.e section B1.5.17, "Power management": SLEEPDEEP
/// "Selects between different levels of sleep", for WFI, WFE and
/// sleep-on-exit alike.
#[test]
fn the_peripherals_hear_of_deep_sleep_and_of_the_wake() {
    fn check<C: Core<Memory = Memory>>(mut bench: Bench<C>, way: Way, store: u64) {
        assert_eq!(bench.run(), Ok(Stop::Halted), "{way:?}");
        let started = bench.went(bench.led, Level::Low)[0];
        let slept = bench.went(bench.asleep, Level::High);
        let woke = bench.went(bench.asleep, Level::Low);
        assert_eq!((slept.len(), woke.len()), (1, 1), "{way:?}");
        assert!(slept[0] > started, "{way:?}");
        // The store that starts the timer follows the one to the LED.
        assert_eq!(woke[0], started + Time::from_us(store + 101), "{way:?}");
    }
    for way in WAYS {
        check(v6m(SLEEPS, Some(0)).going(way), way, 2);
        check(v7m(SLEEPS, Some(0)).going(way), way, 1);
    }
}

/// The core runs again once the time that a peripheral says the chip takes
/// to wake is over, and only then.
#[test]
fn the_core_runs_once_the_chip_has_woken() {
    fn led<C: Core<Memory = Memory>>(mut bench: Bench<C>, way: Way) -> Time {
        assert_eq!(bench.run(), Ok(Stop::Halted), "{way:?}");
        bench.went(bench.led, Level::High)[0]
    }
    for way in WAYS {
        let later = Time::from_us(20);
        let at_once = led(v6m(SLEEPS, Some(0)).going(way), way);
        assert_eq!(led(v6m(SLEEPS, Some(20)).going(way), way), at_once + later, "{way:?}");
        let at_once = led(v7m(SLEEPS, Some(0)).going(way), way);
        assert_eq!(led(v7m(SLEEPS, Some(20)).going(way), way), at_once + later, "{way:?}");
    }
}

/// SysTick holds its count from the cycle the core goes into deep sleep to
/// the one it runs again at, and does not wake it.
#[test]
fn systick_stands_still_in_deep_sleep() {
    fn check<C: Core<Memory = Memory>>(mut bench: Bench<C>, awake: u32) {
        assert_eq!(bench.run(), Ok(Stop::Halted));
        let slept = bench.went(bench.asleep, Level::High)[0];
        let woke = bench.went(bench.asleep, Level::Low)[0];
        // Longer than SysTick's period, so it would have reached zero.
        assert!(woke - slept > Time::from_us(51));
        assert_eq!(bench.word(0) - bench.word(1), awake);
        assert_eq!(bench.word(2) & PENDSTSET, 0);
    }
    const PENDSTSET: u32 = 1 << 26;
    // The cycles of the LDR, the STR and the WFI between the two reads.
    check(v6m(KEEPS_SYSTICK, Some(20)), 2 + 2 + 2);
    check(v7m(KEEPS_SYSTICK, Some(20)), 2 + 1 + 1);
}

/// A core that something wakes already does not go into deep sleep, and the
/// peripherals hear nothing.
///
/// DDI 0419E section B1.5.19 and DDI 0403E.e section B1.5.19: an interrupt
/// that is pending wakes the core from WFI, with PRIMASK ignored.
#[test]
fn a_pending_interrupt_keeps_the_core_out_of_deep_sleep() {
    fn led<C: Core<Memory = Memory>>(mut bench: Bench<C>) -> Time {
        assert_eq!(bench.run(), Ok(Stop::Halted));
        assert_eq!(bench.went(bench.asleep, Level::High), []);
        bench.went(bench.led, Level::High)[0]
    }
    // Going to sleep and waking in one cycle would not show on the pin, but
    // the chip would take its time to wake.
    assert_eq!(led(v6m(PENDING, Some(20))), led(v6m(PENDING, Some(0))));
    assert_eq!(led(v7m(PENDING, Some(20))), led(v7m(PENDING, Some(0))));
}

/// A peripheral that cannot do what deep sleep asks of it stops the run.
#[test]
fn a_peripheral_can_refuse_deep_sleep() {
    let refused = in_peripheral("POWER", PeripheralFault::Unmodelled { what: "Stop mode" });
    assert_eq!(v6m(SLEEPS, None).run(), Err(in_u1(refused.clone())));
    assert_eq!(v7m(SLEEPS, None).run(), Err(in_u1(refused)));
}

/// A chip that does not model deep sleep faults on each way into it.
#[test]
fn a_chip_that_does_not_model_deep_sleep_faults() {
    for way in WAYS {
        let mut v6m: Bench<Cpu> =
            bench(Config::cortex_m0plus(), SLEEPS, Some(0), DEEP_SLEEP).going(way);
        assert_eq!(v6m.run(), Err(in_u1(UNMODELLED)), "{way:?}");
        let mut v7m: Bench<v7m::Cpu> =
            bench(v7m::Config::cortex_m4f(), SLEEPS, Some(0), DEEP_SLEEP).going(way);
        assert_eq!(v7m.run(), Err(in_u1(UNMODELLED)), "{way:?}");
    }
}

/// A reset ends deep sleep: the core starts again, and sleeps again.
#[test]
fn a_reset_ends_deep_sleep() {
    fn check<C: Core<Memory = Memory>>(mut bench: Bench<C>) {
        assert_eq!(bench.mcu.run(80), Ok(Stop::Deadline));
        assert_eq!(bench.went(bench.asleep, Level::High).len(), 1);
        let id = bench.mcu.id;
        Machine::reset_in(&mut bench.mcu.sim, id, Reset::External).unwrap();
        assert_eq!(bench.run(), Ok(Stop::Halted));
        assert_eq!(bench.went(bench.asleep, Level::High).len(), 2);
        assert_eq!(bench.went(bench.led, Level::High).len(), 1);
    }
    check(v6m(SLEEPS, Some(0)));
    check(v7m(SLEEPS, Some(0)));
}

/// [`KEEPS_SYSTICK`] with SLEEPDEEP clear.
const SLEEPS_LIGHTLY: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .org 0x100
        .thumb_func
    main:
        cpsid i
        ldr r4, =0x40000000 // the timer
        ldr r2, =0xE000E100 // NVIC_ISER
        ldr r3, =0xE000E010 // SYST_CSR
        ldr r5, =0x20000000
        movs r1, #50
        str r1, [r3, #4] // SYST_RVR
        str r1, [r3, #8] // SYST_CVR
        movs r1, #7
        str r1, [r3]
        movs r1, #1
        str r1, [r2]
        nop
        ldr r6, [r3, #8]
        str r1, [r4]
        wfi
        ldr r7, [r3, #8]
        str r6, [r5]
        str r7, [r5, #4]
        ldr r0, =0xE000ED04 // ICSR
        ldr r0, [r0]
        str r0, [r5, #8]
        movs r1, #0
        str r1, [r3]
        b .
    "
);

/// A chip can hear of sleep and of deep sleep alike, and keep SysTick's clock
/// in both, whose exception then wakes the core.
#[test]
fn systick_counts_on_in_the_sleep_of_a_chip_that_keeps_its_clock() {
    let program = thumb_asm!(
        "
            .word 0x20001000, main
            .org 0x100
            .thumb_func
        main:
            cpsid i
            ldr r3, =0xE000E010 // SYST_CSR
            ldr r5, =0x20000000
            ldr r0, =0xE000ED10 // SCR
            ldr r1, [r5, #4]
            str r1, [r0]
            movs r1, #50
            str r1, [r3, #4] // SYST_RVR
            str r1, [r3, #8] // SYST_CVR
            movs r1, #7
            str r1, [r3]
            wfi
            str r1, [r5]
            movs r1, #0
            str r1, [r3]
            b .
        "
    );
    for (scr, mode) in [(0, SLEEP), (4, DEEP_SLEEP)] {
        let config = Config { deep_sleep: true, sleeps_alike: true, ..Config::cortex_m0plus() };
        let mut bench: Bench<Cpu> = bench(config, program, Some(0), mode);
        bench.mcu.write(RAM + 4, Size::Word, scr).unwrap();
        assert_eq!(bench.run(), Ok(Stop::Halted));
        let (slept, woke) =
            (bench.went(bench.asleep, Level::High), bench.went(bench.asleep, Level::Low));
        assert_eq!((slept.len(), bench.word(0)), (1, 7), "{scr}");
        let cycles = (woke[woke.len() - 1] - slept[0]).as_ps() / 1_000_000;
        assert!((45..=51).contains(&cycles), "{scr}: {cycles}");
    }
}

/// A chip can hear of the core's other sleep too, which then stops SysTick, as
/// for one whose core has no clock while it sleeps.
#[test]
fn the_peripherals_of_a_chip_that_wants_it_hear_of_sleep() {
    for hears_sleep in [true, false] {
        let config = v7m::Config { hears_sleep, ..v7m::Config::cortex_m4f() };
        let mut bench: Bench<v7m::Cpu> = bench(config, SLEEPS_LIGHTLY, Some(0), SLEEP);
        assert_eq!(bench.run(), Ok(Stop::Halted));
        let slept = bench.went(bench.asleep, Level::High);
        assert_eq!(slept.len(), usize::from(hears_sleep));
        let pendstset = bench.word(2) >> 26 & 1;
        assert_eq!(pendstset, u32::from(!hears_sleep));
        if hears_sleep {
            let woke = bench.went(bench.asleep, Level::Low)[0];
            assert!(woke - slept[0] > Time::from_us(51));
            // The cycles of the STR and the WFI between the two reads.
            assert_eq!(bench.word(0) - bench.word(1), 2 + 1 + 1);
        }
    }
}

/// An ARMv8-M chip can hear of it too, and keep SysTick's clock then.
#[test]
fn systick_counts_on_in_the_light_sleep_of_an_armv8_m_core() {
    for hears_sleep in [true, false] {
        let config = v8m::Config { deep_sleep: true, hears_sleep, ..v8m::Config::cortex_m33() };
        let mut bench: Bench<v8m::Cpu> = bench(config, SLEEPS_LIGHTLY, Some(0), SLEEP);
        assert_eq!(bench.run(), Ok(Stop::Halted));
        let slept = bench.went(bench.asleep, Level::High);
        assert_eq!(slept.len(), usize::from(hears_sleep));
        assert_eq!(bench.word(2) >> 26 & 1, 1, "SysTick's exception is pending");
    }
}
