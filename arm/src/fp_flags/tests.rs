//! FPSCR's flags, told to a peripheral that hears them, around an ARMv7-M and
//! an ARMv8-M core. The clock runs at 1 MHz, so a cycle is a microsecond.

use std::sync::{Arc, Mutex};

use microsim_asm::thumb_asm;
use microsim_core::PeripheralFault;
use microsim_core::chip::{BuildError, Core, Machine, Standalone};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::{self, Sim};
use microsim_loader::{EM_ARM, elf_parse};

use super::{DZC, FP_FLAGS, IOC};
use crate::mcu::{Builder, Describe, Memory};
use crate::mcu_tests::Described;
use crate::{Config, Cpu, v7m, v8m};

const FLASH: u32 = 0x0800_0000;
const RAM: u32 = 0x2000_0000;
const HEARER: u32 = 0x4000_0000;

/// What the peripheral heard: the cycle and the flags.
type Heard = Arc<Mutex<Vec<(u64, u32)>>>;

/// A peripheral that hears FPSCR's flags, and has no registers.
#[derive(Clone)]
struct Hearer(Heard);

impl MemoryMapped for Hearer {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "a read of the hearer" })
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "a write of the hearer" })
    }
}

impl Registers for Hearer {
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        assert_eq!((signal.number, signal.data[1]), (FP_FLAGS, 0));
        self.0.lock().unwrap().push((cx.cycle, signal.data[0]));
        Ok(())
    }
}

async fn idle(_: Cx<Hearer>) {
    std::future::pending::<()>().await;
}

/// A chip around a core with the config `config`, whose peripheral hears
/// FPSCR's flags.
fn build<C, K>(config: K, heard: &Heard) -> Result<Standalone<C>, BuildError>
where
    C: Core<Memory = Memory, Config = Box<dyn Describe<K>>>,
    K: Send + 'static,
{
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder
        .memory("flash", FLASH, 0x1000, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", RAM, 0x1000, true, 0);
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let hearer = Hearer(heard.clone());
    let described = Described(move |_: &mut sim::Builder| {
        let hearer = builder.peripheral("HEARER", HEARER, HEARER + 3, Async::new(hearer, idle));
        builder.hears_fp_flags(hearer);
        builder
    });
    let described: Box<dyn Describe<K>> = Box::new(described);
    let id = Machine::<C>::builder("U1", described).rails(rails).build(&mut sim)?;
    Ok(Standalone { sim, id, rails })
}

/// Enables the FPU, and sets DZC, sets it again, sets IOC and clears both.
/// VDIV and VSQRT take 14 cycles, VMOV, MOVS and VMSR one (100166 0001-04
/// tables 3-1 and 7-1).
const PROGRAM: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    "
        .fpu fpv4-sp-d16
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0xE000ED88
        mov r1, #0xF00000
        str r1, [r0]
        dsb
        isb
        vmov.f32 s0, #1.0
        vmov.f32 s4, #-1.0
        vdiv.f32 s2, s0, s1
        vdiv.f32 s2, s0, s1
        vsqrt.f32 s3, s4
        movs r2, #0
        vmsr fpscr, r2
        b .
    "
);

/// The peripheral hears the flags whenever an instruction changes them, at
/// the cycle the instruction ends, and nothing when one sets a flag that
/// was set.
///
/// 100166 0001-04 section 7.2.7: the core's "six output pins, FPIXC, FPUFC,
/// FPOFC, FPDZC, FPIDC, and FPIOC, that each reflect the status of one of
/// the cumulative exception flags".
#[test]
fn a_peripheral_hears_fpscr_s_flags_as_they_change() {
    let heard = Heard::default();
    let mut mcu = build::<v7m::Cpu, _>(v7m::Config::cortex_m4f(), &heard).unwrap();
    mcu.load(&elf_parse(PROGRAM, EM_ARM).unwrap()).unwrap();
    mcu.run(200).unwrap();
    let heard = heard.lock().unwrap().clone();
    // The second VDIV and VSQRT take 14 cycles each, MOVS and VMSR one.
    let first = heard[0].0;
    assert_eq!(heard, [(first, DZC), (first + 28, DZC | IOC), (first + 30, 0)]);
}

/// 100230 0004-00 section B5.2.4: the Cortex-M33 has the same outputs. Its
/// cycles are the Cortex-M4's in the model.
#[test]
fn a_peripheral_hears_the_flags_of_an_armv8_m_core_too() {
    let heard = Heard::default();
    let mut mcu = build::<v8m::Cpu, _>(v8m::Config::cortex_m33(), &heard).unwrap();
    mcu.load(&elf_parse(PROGRAM, EM_ARM).unwrap()).unwrap();
    mcu.run(200).unwrap();
    let heard = heard.lock().unwrap().clone();
    let first = heard[0].0;
    assert_eq!(heard, [(first, DZC), (first + 28, DZC | IOC), (first + 30, 0)]);
}

/// Why a chip did not build, which it has to.
fn why<C: Core>(result: Result<Standalone<C>, BuildError>) -> String {
    match result {
        Err(BuildError::Config { why, .. }) => why,
        _ => panic!("the chip built"),
    }
}

/// A core without an FPU has no flags to tell.
#[test]
fn a_chip_whose_core_has_no_fpu_does_not_build_with_a_peripheral_hearing_its_flags() {
    let heard = Heard::default();
    let without = v7m::Config { fpu: false, ..v7m::Config::cortex_m4f() };
    assert!(why(build::<v7m::Cpu, _>(without, &heard)).contains("no FPU"));
    let without = v8m::Config { fpu: false, ..v8m::Config::cortex_m33() };
    assert!(why(build::<v8m::Cpu, _>(without, &heard)).contains("no FPU"));
    assert!(why(build::<Cpu, _>(Config::cortex_m0plus(), &heard)).contains("no FPU"));
}
