//! A chip with two cores that share its memory: two Cortex-M0+, and in
//! [`armv8m`] two Cortex-M33.

use microsim_asm::thumb_asm;
use microsim_core::chip::{BuildError, SecondCore};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::{ComponentFault, PeripheralFault};
use microsim_loader::{EM_ARM, elf_parse};

use crate::mcu::{Builder, Mcu, Standalone};
use crate::scs::exception::IRQ0;
use crate::{Config, Size, v7m};

#[cfg(feature = "armv8m")]
mod armv8m;

const RAM: u32 = 0x2000_0000;
/// A register that reads as the number of the core that reads it.
const ID: u32 = 0x4000_0000;

struct Id;

impl MemoryMapped for Id {
    fn read(&mut self, _: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(cx.core() as u32)
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::NoModel { register: None, offset: addr - ID })
    }
}

impl Peripheral for Id {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

/// Add the memories and the register to a chip with two cores.
fn described<K>(mut chip: Builder<K>) -> Builder<K> {
    chip.memory("FLASH", 0x0800_0000, 0x1000, false, 0xff);
    chip.alias(0, "FLASH");
    chip.memory("RAM", RAM, 0x1000, true, 0);
    chip.peripheral("ID", ID, ID + 3, Id);
    chip.second_core(SecondCore::default());
    chip
}

/// A chip with two cores that has run `program` until both sleep for good. The
/// clock runs at 1 MHz.
fn ran(program: &[u8]) -> Standalone {
    let config = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000_u64);
    let mut chip = Standalone::new(described(config)).expect("the chip builds");
    chip.load(&elf_parse(program, EM_ARM).expect("the program is an ELF file")).expect("it fits");
    assert_eq!(chip.run_until(Time::from_ms(1)), Ok(Stop::Halted));
    chip
}

/// DDI 0419E section B1.5.18: SEV "causes an event to be signaled to all CPUs
/// within the multiprocessor system", and WFE waits for one.
#[test]
fn sev_wakes_the_other_core_from_wfe() {
    let chip = ran(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40000000
            ldr r1, [r0]
            cmp r1, #0
            bne second
            movs r2, #100
        1:
            subs r2, #1
            bne 1b
            sev
            wfi
        second:
            wfe
            movs r3, #1
            wfi
        "
    ));
    assert_eq!(chip.core(1).r[3], 1);
    // The loop of the first core takes 3 cycles a turn.
    assert!((300..320).contains(&chip.core(1).now()), "{}", chip.core(1).now());
}

/// The core that sent the event does not run on alone: it sees at once what the
/// other does then.
#[test]
fn a_core_woken_by_sev_runs_beside_the_other() {
    let chip = ran(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40000000
            ldr r2, =0x20000000
            ldr r1, [r0]
            cmp r1, #0
            bne second
            nop
            nop
            nop
            nop
            sev
        1:
            adds r3, #1
            ldr r1, [r2]
            cmp r1, #0
            beq 1b
            wfi
        second:
            wfe
            movs r1, #1
            str r1, [r2]
            wfi
        "
    ));
    assert!((1..5).contains(&chip.core(0).r[3]), "{} turns", chip.core(0).r[3]);
}

/// DDI 0419E section B1.5.18: the event register remembers an event that comes
/// before the WFE.
#[test]
fn an_event_before_wfe_keeps_the_core_from_sleeping() {
    let chip = ran(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40000000
            ldr r1, [r0]
            cmp r1, #0
            bne second
            sev
            wfi
        second:
            nop
            nop
            nop
            nop
            wfe
            movs r3, #1
            wfi
        "
    ));
    assert_eq!(chip.core(1).r[3], 1);
}

/// STM stores a word in each cycle (DDI 0484C table 3-1: 1 + N cycles), so the
/// other core can read between them. The second core loads one cycle after the
/// STM starts, when the first word is stored, and again two cycles later, when
/// the third is.
#[test]
fn a_core_sees_the_other_half_way_through_an_stm() {
    let chip = ran(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40000000
            ldr r2, =0x20000000
            movs r3, #1
            movs r4, #2
            movs r5, #3
            movs r6, #4
            ldr r1, [r0]
            cmp r1, #0
            bne second
            stmia r2!, {r3-r6}
            wfi
        second:
            ldr r3, [r2, #12]
            ldr r4, [r2, #8]
            wfi
        "
    ));
    assert_eq!(chip.core(1).r[3..5], [0, 3]);
}

/// LDM loads a word in each cycle (DDI 0484C table 3-1: 1 + N cycles). The
/// second core stores to the last word one cycle after the LDM starts, and to
/// the first two cycles later.
#[test]
fn a_store_of_one_core_reaches_the_other_half_way_through_an_ldm() {
    let chip = ran(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40000000
            ldr r2, =0x20000000
            movs r7, #9
            ldr r1, [r0]
            cmp r1, #0
            bne second
            ldmia r2!, {r3-r6}
            wfi
        second:
            str r7, [r2, #12]
            str r7, [r2]
            wfi
        "
    ));
    assert_eq!(chip.core(0).r[3..7], [0, 0, 0, 9]);
}

/// Each core has its own SysTick, NVIC and stack.
#[test]
fn each_core_takes_its_own_interrupts() {
    let chip = ran(thumb_asm!(
        "
            .word 0x20001000, main
            .org 4 * 15 // SysTick
            .word tick
            .org 0x100
            .thumb_func
        main:
            ldr r0, =0x40000000
            ldr r1, [r0]
            cmp r1, #0
            beq first
            ldr r2, =0xe000e010
            movs r3, #50
            str r3, [r2, #4]
            movs r3, #7
            str r3, [r2]
            wfi
            movs r3, #0
            str r3, [r2]
        first:
            wfi
            .thumb_func
        tick:
            movs r7, #1
            bx lr
        "
    ));
    assert_eq!([chip.core(0).r[7], chip.core(1).r[7]], [0, 1]);
}

#[test]
fn an_armv7m_chip_has_no_second_core() {
    let config = Builder::new("TEST", v7m::Config::cortex_m4f(), 1_000_000_u64);
    let result = microsim_core::chip::Standalone::<v7m::Cpu>::new(described(config));
    let Err(BuildError::Config { why, .. }) = result.map(|_| ()) else {
        panic!("the chip should not build");
    };
    assert_eq!(why, "a second core is not modelled for an ARMv7-M core");
}

/// A fault of either core stops the run.
#[test]
fn a_fault_of_the_second_core_stops_the_run() {
    let config = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000_u64);
    let mut chip = Standalone::new(described(config)).expect("the chip builds");
    let program = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40000000
            ldr r1, [r0]
            cmp r1, #0
            bne second
            wfi
        second:
            str r1, [r0]
        "
    );
    chip.load(&elf_parse(program, EM_ARM).expect("the program is an ELF file")).expect("it fits");
    let fault = chip.run_until(Time::from_ms(1)).expect_err("the store faults");
    let expected = PeripheralFault::NoModel { register: None, offset: 0 };
    let expected = ComponentFault::Peripheral { peripheral: "ID".into(), fault: expected };
    assert_eq!(fault, crate::mcu_tests::in_u1(expected));
}

/// A pin inside the chip that requests interrupt 0 while it is high.
#[derive(Clone)]
struct Pin {
    net: NetId,
    high: bool,
}

impl MemoryMapped for Pin {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the pin has no address")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the pin has no address")
    }
}

impl Registers for Pin {
    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.high)
    }
}

async fn pin(cx: Cx<Pin>) {
    loop {
        let net = cx.regs(|pin| pin.net);
        cx.changed(net).await;
        cx.access(|pin, bus| pin.high = bus.nets.level(net) == Level::High);
    }
}

/// The chip with `program`, and a bench that drives the pin low.
fn with_pin(program: &[u8]) -> (Standalone, DriverId) {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let net = sim.net_add("REQUEST");
    let bench =
        sim.component_build("bench", None).on(rails).driver_add(net, Electrical::PLACEHOLDER);
    sim.drive(bench, Drive::Low);
    let mut builder = described(Builder::new("TEST", Config::cortex_m0plus(), 1_000_000_u64));
    builder.unmapped("PIN", Async::new(Pin { net, high: false }, pin).between_edges());
    let id = Mcu::builder("U1", builder)
        .load(&elf_parse(program, EM_ARM).unwrap())
        .rails(rails)
        .build(&mut sim)
        .unwrap();
    (Standalone { sim, id, rails }, bench)
}

/// The sleeping cores see the lines as they are at an edge of the clock, as
/// the only core of a chip does. A request that is over before the next edge
/// is not pending in either NVIC.
#[test]
fn a_request_that_is_over_before_the_next_edge_is_not_pending() {
    let wfi = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
    );
    let (mut chip, bench) = with_pin(wfi);
    let pending = |chip: &Standalone| [0, 1].map(|core| chip.core(core).scs.is_pending(IRQ0));

    let ns = Time::from_ns;
    chip.sim.driver_schedule(bench, Drive::High, ns(20_200));
    chip.sim.driver_schedule(bench, Drive::Low, ns(20_700));
    chip.sim.driver_schedule(bench, Drive::High, ns(30_200));
    chip.advance_to(ns(30_000)).unwrap();
    assert_eq!(pending(&chip), [false; 2]);
    chip.advance_to(ns(33_000)).unwrap();
    assert_eq!(pending(&chip), [true; 2]);
}

/// The first core reads a peripheral for ever, and the second sleeps. IRQ0 sets
/// its r7, and SysTick, which it starts with the period in r5 if that is not 0,
/// its r6.
fn first_busy() -> &'static [u8] {
    thumb_asm!(
        "
            .word 0x20001000, main
            .org 4 * 15 // SysTick
            .word tick
            .word request
            .org 0x100
            .thumb_func
        main:
            ldr r0, =0x40000000
            ldr r1, [r0]
            cmp r1, #0
            bne second
        1:
            ldr r1, [r0]
            b 1b
        second:
            ldr r2, =0xe000e100 // NVIC_ISER
            movs r3, #1
            str r3, [r2]
            ldr r2, =0xe000e010 // SYST_CSR
            ldr r5, =0x20000000
            ldr r5, [r5]
            cmp r5, #0
            beq 2f
            str r5, [r2, #4]
            movs r3, #7
            str r3, [r2]
        2:
            wfi
            b 2b
            .thumb_func
        tick:
            adds r6, #1
            bx lr
            .thumb_func
        request:
            movs r7, #1
            b .
        "
    )
}

/// A core that sleeps while the other uses peripherals wakes for an interrupt,
/// as DDI 0419E section B1.5.19 has it for WFI.
#[test]
fn a_request_wakes_a_core_that_slept_while_the_other_was_busy() {
    let (mut chip, bench) = with_pin(first_busy());
    let us = Time::from_us;
    chip.sim.driver_schedule(bench, Drive::High, us(500));
    chip.advance_to(us(501)).unwrap();
    assert_eq!(chip.core(1).r[7], 0);
    // The exception's entry takes 15 cycles (DDI 0484C section 3.6.1).
    chip.advance_to(us(525)).unwrap();
    assert_eq!(chip.core(1).r[7], 1);
}

/// So does the core's own SysTick, each time.
#[test]
fn systick_wakes_a_core_that_sleeps_while_the_other_is_busy() {
    let (mut chip, _) = with_pin(first_busy());
    chip.write(RAM, Size::Word, 99).unwrap();
    chip.advance_to(Time::from_us(1080)).unwrap();
    assert_eq!(chip.core(1).r[6], 10);
}

/// What a test changes in a core between runs wakes it too.
#[test]
fn an_interrupt_that_is_set_pending_from_outside_wakes_the_second_core() {
    let (mut chip, _) = with_pin(first_busy());
    chip.advance_to(Time::from_us(500)).unwrap();
    assert_eq!(chip.core(1).r[7], 0);
    chip.core_mut(1).scs.set_pending(IRQ0);
    chip.advance_to(Time::from_us(530)).unwrap();
    assert_eq!(chip.core(1).r[7], 1);
}
