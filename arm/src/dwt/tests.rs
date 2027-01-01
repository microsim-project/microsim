//! Tests of the cycle counter, on an ARMv7-M core and on an ARMv8-M one.
//!
//! They cite the ARMv7-M manual, DDI 0403E.e, and the ARMv8-M manual, DDI
//! 0553B.z.

use microsim_asm::thumb_asm;
use microsim_core::chip::{Core, Standalone};
use microsim_core::peripheral::Reset;
use microsim_core::sim::{Sim, Time};
use microsim_core::units::Voltage;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::bare::{self, BareCore, Machine};
use crate::mcu::{Builder, Describe, Memory};
use crate::{v7m, v8m};

const CONTROL: u32 = 0x4000_0000;

/// A unit that counts from 0 since cycle 100.
fn counting() -> Dwt {
    let mut dwt = Dwt::new(Some(CONTROL));
    dwt.demcr_write(TRCENA, 50).unwrap();
    dwt.write(DWT_CTRL, CYCCNTENA, 100).unwrap();
    dwt
}

/// The machines that `program` ran on, to its end.
fn machines(program: &[u8]) -> (Machine<v7m::Cpu>, Machine<v8m::Cpu>) {
    fn run<C: BareCore>(mut machine: Machine<C>, program: &[u8]) -> Machine<C> {
        machine.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
        machine.reset().unwrap();
        assert_eq!(machine.run(10_000), Ok(bare::Stop::Halted));
        machine
    }
    (run(Machine::cortex_m4(), program), run(Machine::cortex_m33(), program))
}

/// DDI 0403E.e section C1.8.8 and DDI 0553B.z section D1.2.59: CYCCNT
/// "increments on each processor clock cycle when" CYCCNTENA and TRCENA are
/// set, and "On overflow, CYCCNT wraps to zero". Software can set it.
#[test]
fn the_counter_counts_each_cycle_while_it_is_enabled() {
    let mut dwt = counting();
    assert_eq!(dwt.read(DWT_CYCCNT, 100), Ok(0));
    assert_eq!(dwt.read(DWT_CYCCNT, 142), Ok(42));
    dwt.write(DWT_CYCCNT, u32::MAX - 1, 200).unwrap();
    assert_eq!(dwt.read(DWT_CYCCNT, 201), Ok(u32::MAX));
    assert_eq!(dwt.read(DWT_CYCCNT, 202), Ok(0));
    // It holds its count without either.
    dwt.write(DWT_CTRL, 0, 210).unwrap();
    assert_eq!(dwt.read(DWT_CYCCNT, 1_000), Ok(8));
    dwt.write(DWT_CTRL, CYCCNTENA, 1_000).unwrap();
    dwt.demcr_write(0, 1_002).unwrap();
    dwt.demcr_write(TRCENA, 2_000).unwrap();
    assert_eq!(dwt.read(DWT_CYCCNT, 2_001), Ok(11));
}

/// DDI 0403E.e section C1.8.7 and DDI 0553B.z section D1.2.58: NUMCOMP to
/// NOPRFCNT "are read-only", and CYCCNTENA resets to 0. So does TRCENA
/// (sections C1.6.5 and D1.2.37).
#[test]
fn dwt_ctrl_says_what_the_unit_has() {
    let mut dwt = Dwt::new(Some(CONTROL));
    assert_eq!(dwt.demcr_read(), Some(0));
    dwt.demcr_write(TRCENA, 0).unwrap();
    assert_eq!(dwt.demcr_read(), Some(TRCENA));
    assert_eq!(dwt.read(DWT_CTRL, 0), Ok(CONTROL));
    dwt.write(DWT_CTRL, 0xFF00_0001, 0).unwrap();
    assert_eq!(dwt.read(DWT_CTRL, 0), Ok(CONTROL | 1));
}

/// DDI 0403E.e section C1.6.5: with TRCENA clear, "DWT registers return
/// UNKNOWN values on reads. Whether the processor ignores writes to the DWT
/// unit is IMPLEMENTATION DEFINED."
#[test]
fn an_access_without_trcena_is_a_fault_on_armv7m() {
    for access in [
        thumb_asm!(".cpu cortex-m4\n.word 0x20001000, 9\nldr r0, =0xE0001000\nldr r1, [r0]\nb ."),
        thumb_asm!(".cpu cortex-m4\n.word 0x20001000, 9\nldr r0, =0xE0001000\nstr r1, [r0]\nb ."),
    ] {
        let mut machine = Machine::cortex_m4();
        machine.load(&elf_parse(access, EM_ARM).unwrap()).unwrap();
        machine.reset().unwrap();
        let fault = machine.run(100).unwrap_err().to_string();
        assert!(fault.contains("while DEMCR.TRCENA is clear"), "{fault}");
    }
}

/// DDI 0553B.z section B14.2.8, rule RXDVS: "The cycle counter, DWT_CYCCNT, and
/// the POSTCNT counter are disabled when DEMCR.TRCENA == 0". Nothing says that
/// the registers are not there then.
#[test]
fn the_counter_stands_still_without_trcena_on_armv8m() {
    let program = thumb_asm!(
        "
            .syntax unified
            .cpu cortex-m33
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0xE0001000
            ldr r1, [r0]
            orr r1, #1
            str r1, [r0]
            movs r2, #5
            str r2, [r0, #4]
            nop
            nop
            ldr r2, [r0, #4]
            ldr r3, [r0]
            ldr r4, =0xE000EDFC
            mov r5, #0x1000000
            str r5, [r4]
            nop
            nop
            ldr r6, [r0, #4]
            b .
        "
    );
    let mut machine = Machine::cortex_m33();
    machine.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    machine.reset().unwrap();
    assert_eq!(machine.run(100), Ok(bare::Stop::Halted));
    let r = machine.cpu.r;
    assert_eq!((r[2], r[3]), (5, CONTROL | 1));
    assert!((6..20).contains(&r[6]), "{}", r[6]);
}

/// The comparators, the other counters, the trace and DebugMonitor have no
/// model, and nor has the unit of a chip that does not say what it has.
#[test]
fn the_rest_of_the_unit_is_a_fault() {
    let mut dwt = counting();
    // DWT_CPICNT, DWT_PCSR, DWT_COMP0 and DWT_FUNCTION0.
    for offset in [0x008, 0x01C, 0x020, 0x028] {
        assert!(dwt.read(offset, 200).is_err(), "{offset:#x}");
        assert!(dwt.write(offset, 0, 200).is_err(), "{offset:#x}");
    }
    // POSTPRESET to SYNCTAP, PCSAMPLENA, EXCTRCENA to CYCEVTENA and CYCDISS.
    for bit in (1..=12).chain(16..=23) {
        assert!(dwt.write(DWT_CTRL, 1 << bit | 1, 200).is_err(), "{bit}");
    }
    // VC_CORERESET and MON_EN.
    for bit in [0, 16] {
        assert_eq!(dwt.demcr_write(TRCENA | 1 << bit, 200), None, "{bit}");
    }
    let mut without = Dwt::new(None);
    assert_eq!((without.demcr_read(), without.demcr_write(TRCENA, 0)), (None, None));
    assert!(without.read(DWT_CTRL, 0).is_err());
}

/// A program that waits until CYCCNT has counted 1000 cycles takes as long.
#[test]
fn a_delay_by_the_counter_takes_its_cycles() {
    let program = thumb_asm!(
        "
            .syntax unified
            .cpu cortex-m4
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0xE000EDFC
            ldr r1, [r0]
            orr r1, #0x1000000
            str r1, [r0]
            ldr r0, =0xE0001000
            ldr r1, [r0]
            orr r1, #1
            str r1, [r0]
            mov r3, #1000
            ldr r1, [r0, #4]
        wait:
            ldr r2, [r0, #4]
            subs r2, r1
            cmp r2, r3
            blo wait
            b .
        "
    );
    let (m4, m33) = machines(program);
    for (counted, cycles) in [(m4.cpu.r[2], m4.cycles()), (m33.cpu.r[2], m33.cycles())] {
        assert!((1_000..1_016).contains(&counted), "{counted}");
        assert!((1_000..1_050).contains(&cycles), "{cycles}");
    }
}

/// CYCCNT "increments on each cycle of the processor clock" (DDI 0403E.e
/// section C1.8.3), and "Sleep mode stops the processor clock" (PM0214 rev 10
/// section 2.5, and PM0264 rev 8 section 2.7 for the Cortex-M33). SysTick
/// counts on, and wakes the core.
#[test]
fn the_counter_stands_still_in_sleep() {
    let program = thumb_asm!(
        "
            .syntax unified
            .cpu cortex-m4
            .word 0x20001000, main
            .org 4 * 15
            .word tick
            .thumb_func
        main:
            ldr r0, =0xE000EDFC
            mov r1, #0x1000000
            str r1, [r0]
            ldr r0, =0xE0001000
            movs r1, #1
            str r1, [r0]
            ldr r3, =0xE000E010
            mov r1, #5000
            str r1, [r3, #4]
            str r1, [r3, #8]
            movs r1, #7
            str r1, [r3]
            ldr r4, [r0, #4]
            wfi
            ldr r5, [r0, #4]
            subs r5, r4
            b .
            .thumb_func
        tick:
            movs r1, #0
            str r1, [r3]
            bx lr
        "
    );
    let (m4, m33) = machines(program);
    for (counted, cycles) in [(m4.cpu.r[5], m4.cycles()), (m33.cpu.r[5], m33.cycles())] {
        assert!(cycles > 5_000, "{cycles}");
        assert!((10..100).contains(&counted), "{counted}");
    }
}

/// A program that turns the counter on if TRCENA is clear. R6 is 1 if it was,
/// and 2 if not.
const AFTER_RESET: fn() -> &'static [u8] = || {
    thumb_asm!(
        "
            .syntax unified
            .cpu cortex-m4
            .word 0x20001000, main
            .org 0x40
            .thumb_func
        main:
            ldr r0, =0xE000EDFC
            ldr r1, [r0]
            ldr r2, =0xE0001000
            movs r6, #2
            cbnz r1, 1f
            mov r1, #0x1000000
            str r1, [r0]
            movs r1, #1
            str r1, [r2]
            movs r6, #1
        1:  ldr r4, [r2]
            ldr r5, [r2, #4]
            b .
        "
    )
};

/// What R4 to R6 are of a chip after its first start, after a software reset
/// and after a loss of power.
fn resets<C, D>(config: D, registers: fn(&C) -> [u32; 3]) -> [[u32; 3]; 3]
where
    C: Core<Memory = Memory, Config = Box<dyn Describe<D>>>,
    D: Clone + Send + Sync + 'static,
{
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder.memory("flash", 0x0800_0000, 0x1000, false, 0xFF).alias(0, "flash").memory(
        "ram",
        0x2000_0000,
        0x1000,
        true,
        0,
    );
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let source = sim.source_add(rails.vcc, rails.gnd, Voltage::from_mv(3_300));
    let describe: Box<dyn Describe<D>> = Box::new(builder);
    let id = microsim_core::chip::Machine::<C>::builder("U1", describe)
        .rails(rails)
        .build(&mut sim)
        .unwrap();
    let mut mcu = Standalone { sim, id, rails };
    mcu.load(&elf_parse(AFTER_RESET(), EM_ARM).unwrap()).unwrap();
    let run = |mcu: &mut Standalone<C>| {
        let end = mcu.now() + Time::from_ms(1);
        mcu.advance_to(end).unwrap();
        registers(&mcu.cpu)
    };
    let first = run(&mut mcu);
    mcu.reset(Reset::Software).unwrap();
    let warm = run(&mut mcu);
    for volts in [0, 3_300] {
        mcu.sim.source_set(source, Voltage::from_mv(volts));
        let end = mcu.now() + Time::from_us(10);
        mcu.sim.advance_to(end).unwrap();
    }
    [first, warm, run(&mut mcu)]
}

/// DDI 0403E.e section C1.6.5 has only "A power-on reset" reset TRCENA, and DDI
/// 0553B.z sections D1.2.37 and D1.2.58 reset it and CYCCNTENA "on a Cold
/// reset". The counter counts on through others.
#[test]
fn only_a_loss_of_power_resets_the_counter() {
    let m4 = resets::<v7m::Cpu, _>(v7m::Config::cortex_m4f(), |cpu| [cpu.r[4], cpu.r[5], cpu.r[6]]);
    let config = v8m::Config::cortex_m33();
    let m33 = resets::<v8m::Cpu, _>(config, |cpu| [cpu.r[4], cpu.r[5], cpu.r[6]]);
    for [first, warm, cold] in [m4, m33] {
        assert_eq!((first[0], first[2]), (CONTROL | 1, 1));
        assert_eq!((warm[0], warm[2]), (CONTROL | 1, 2));
        assert!(warm[1] > first[1], "{first:?} {warm:?}");
        assert_eq!((cold[0], cold[2]), (CONTROL | 1, 1));
        assert!(cold[1] <= first[1], "{first:?} {cold:?}");
    }
}
