//! Two Cortex-M33 cores. The second is held in reset until the first writes the
//! address of its vector table to [`START`], and need not have what the first
//! has.

use microsim_core::peripheral::{Allowed, Block, MemoryRequest, Partition, Rights};

use super::*;
use crate::v8m;

/// A register whose write lets the second core out with its vector table there.
const START: u32 = 0x4000_1000;
/// A register whose write has the RAM refuse data from unprivileged code.
const REFUSE: u32 = 0x4000_1004;
/// A register whose write has code in the flash stop the run.
const FORBID: u32 = 0x4000_100C;
/// A register that reads as how many clocks after the write of [`REFUSE`] the
/// RAM first refused a word, or as [`PRIVILEGED`] if any was of privileged
/// code.
const REFUSED: u32 = 0x4000_1008;
/// A register whose write has the accesses of the second core be unprivileged,
/// if it writes 1, or be as the core makes them.
const LEVEL: u32 = 0x4000_1010;
const PRIVILEGED: u32 = u32::MAX;

/// [`START`] and [`REFUSE`]. It answers what the RAM refuses.
#[derive(Clone, Default)]
struct Control {
    /// The cycle of the write of [`REFUSE`].
    since: u64,
    first: Option<u64>,
    is_privileged: bool,
}

impl MemoryMapped for Control {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match addr {
            REFUSED if self.is_privileged => Ok(PRIVILEGED),
            REFUSED => Ok(self.first.map_or(0, |first| (first - self.since) as u32)),
            _ if cx.rights().privileged => Ok(0x55),
            _ => Ok(0x66),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match addr {
            START => cx.core_release_with(1, value),
            FORBID => {
                let what = Some("code in the flash");
                cx.memory(MemoryRequest::ForbidCode { addr: 0x0800_0000, what });
            }
            LEVEL => {
                let rights = Rights { secure: false, privileged: false };
                cx.core_rights_set(1, (value == 1).then_some(rights));
            }
            REFUSE => {
                self.since = cx.cycle;
                let block = Block {
                    data: Allowed::by(|rights| rights.privileged),
                    code: Allowed::by(|_| true),
                };
                let partition = Some(Partition { size: 0x1000, blocks: vec![block] });
                cx.memory(MemoryRequest::Partition { addr: RAM, partition });
            }
            _ => {
                self.first.get_or_insert(cx.cycle);
                self.is_privileged |= cx.rights() != Rights { secure: false, privileged: false };
            }
        }
        Ok(())
    }
}

impl Registers for Control {}

/// A chip with `program`, whose cores have the FPU and do not.
///
/// Its global monitor supports exclusive accesses in the RAM.
fn chip(program: &[u8]) -> v8m::Standalone {
    let monitor = v8m::GlobalMonitor { first: RAM, last: RAM + 0xFFF, granule: 16 };
    let global_monitor = Some(monitor);
    let first = v8m::Config { init_vtor: 0, global_monitor, ..v8m::Config::cortex_m33() };
    let second = v8m::Config { fpu: false, dsp: false, ..first };
    let mut builder = described(Builder::new("TEST", first, 1_000_000_u64));
    builder.second_core(SecondCore { held: true, ..SecondCore::default() });
    builder.second_config(second);
    let control = Async::new(Control::default(), async |_| ());
    let id = builder.peripheral("CONTROL", START, START + 0x1F, control);
    builder.claim(id, RAM, RAM + 0xFFF);
    let mut chip = v8m::Standalone::new(builder).expect("the chip builds");
    chip.load(&elf_parse(program, EM_ARM).expect("the program is an ELF file")).expect("it fits");
    chip
}

/// A chip whose cores have run `program` until both sleep for good.
fn ran(program: &[u8]) -> v8m::Standalone {
    let mut chip = chip(program);
    assert_eq!(chip.run_until(Time::from_ms(1)), Ok(Stop::Halted));
    chip
}

/// DDI 0553B.z, TakeReset(): the core takes SP and the address of its first
/// instruction from the vector table that the chip's inputs name, and VTOR has
/// its address.
#[test]
fn a_core_starts_from_the_vector_table_that_a_peripheral_gives_it() {
    let mut chip = ran(thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, first
            .org 0x100
            .word 0x20000800, second
            .thumb_func
        first:
            ldr r0, =0x40001000
            mov r1, #0x100
            str r1, [r0]
            wfi
            .thumb_func
        second:
            ldr r0, =0x40000000
            ldr r1, [r0]
            ldr r2, =0xE000ED08 // VTOR
            ldr r2, [r2]
            mov r3, sp
            wfi
        "
    ));
    assert_eq!(chip.core(1).r[1..4], [1, 0x100, 0x2000_0800]);
    assert_eq!(chip.core(0).r[3], 0);

    // A reset of the chip lets both out with the vector table of the first.
    chip.reset(Reset::External).unwrap();
    assert_eq!([0, 1].map(|core| chip.core(core).sp()), [0x2000_1000; 2]);
    assert_eq!(chip.core(1).pc, chip.core(0).pc);
}

/// Both cores run privileged code, which the peripheral tells by what it reads
/// as: 0x55 for that, and 0x66 for other code.
#[test]
fn a_peripheral_can_replace_the_rights_of_a_cores_accesses() {
    let chip = ran(thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, first
            .org 0x100
            .word 0x20000800, second
            .thumb_func
        first:
            ldr r0, =0x40001000
            mov r1, #1
            str r1, [r0, #16]
            mov r1, #0x100
            str r1, [r0]
            ldr r2, [r0, #20]
            wfi
            .thumb_func
        second:
            ldr r0, =0x40001000
            ldr r2, [r0, #20]
            ldr r4, =0x20000000
            str r4, [r0, #4] // the RAM refuses unprivileged code
            str r4, [r4]
            ldr r3, [r4]
            mov r1, #0
            str r1, [r0, #16]
            ldr r5, [r0, #20]
            wfi
        "
    ));
    assert_eq!(chip.core(0).r[2], 0x55);
    assert_eq!([2, 3, 5].map(|n| chip.core(1).r[n]), [0x66, 0x66, 0x55]);
}

/// Nothing answers at the vector table's address.
#[test]
fn a_core_without_memory_at_its_vector_table_stops_the_run() {
    let program = thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, first
            .thumb_func
        first:
            ldr r0, =0x40001000
            ldr r1, =0x30000000
            str r1, [r0]
            wfi
        "
    );
    let fault = chip(program).run_until(Time::from_ms(1)).expect_err("the core cannot start");
    let expected = ComponentFault::BadDataAddress { addr: 0x3000_0000 };
    assert_eq!(fault, crate::mcu_tests::in_u1(expected));
}

/// The first core has the DSP extension, and the second does not: UADD8 is
/// UNDEFINED there (DDI 0553B.z section C2.4.256), and raises a HardFault.
#[test]
fn the_second_core_need_not_have_what_the_first_has() {
    let chip = ran(thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, first
            .org 0x100
            .word 0x20000800, second, 0, fault
            .thumb_func
        first:
            ldr r0, =0x40001000
            mov r1, #0x100
            str r1, [r0]
            ldr r2, =0x01020304
            uadd8 r3, r2, r2
            wfi
            .thumb_func
        second:
            uadd8 r3, r2, r2
            mov r4, #1
            wfi
            .thumb_func
        fault:
            mov r5, #1
            b .
        "
    ));
    assert_eq!(chip.core(0).r[3], 0x0204_0608);
    assert_eq!(chip.core(1).r[3..6], [0, 0, 1]);
}

/// DDI 0553B.z section B2.1.1: "the execution of a SEV instruction by any other
/// PE in the same multiprocessor system" ends a WFE.
#[test]
fn sev_wakes_either_core_from_wfe() {
    let chip = ran(thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, first
            .org 0x100
            .word 0x20000800, second
            .thumb_func
        first:
            ldr r0, =0x40001000
            mov r1, #0x100
            str r1, [r0]
            mov r2, #100
        1:
            subs r2, #1
            bne 1b
            sev
            wfe // its own event
            wfe
            mov r3, #1
            wfi
            .thumb_func
        second:
            wfe
            mov r3, #1
            mov r2, #100
        1:
            subs r2, #1
            bne 1b
            sev
            wfi
        "
    ));
    assert_eq!([chip.core(0).r[3], chip.core(1).r[3]], [1, 1]);
    assert!(chip.core(1).now() > 200, "{}", chip.core(1).now());
    assert!(chip.core(0).now() > chip.core(1).now() - 20, "{}", chip.core(0).now());
}

/// Each core has its own NVIC, as the SysTick shows.
#[test]
fn each_core_takes_its_own_interrupts() {
    let chip = ran(thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, first
            .org 4 * 15
            .word tick
            .org 0x100
            .word 0x20000800, second
            .org 0x100 + 4 * 15
            .word tick
            .thumb_func
        first:
            ldr r0, =0x40001000
            mov r1, #0x100
            str r1, [r0]
            wfi
            .thumb_func
        second:
            ldr r2, =0xE000E010
            mov r3, #50
            str r3, [r2, #4]
            mov r3, #7
            str r3, [r2]
            wfi
            mov r3, #0
            str r3, [r2]
            wfi
            .thumb_func
        tick:
            mov r7, #1
            bx lr
        "
    ));
    assert_eq!([chip.core(0).r[7], chip.core(1).r[7]], [0, 1]);
}

/// The first core stores ten words with one STM, a word in each cycle, as it
/// takes 1 + N cycles (provisional, as the Cortex-M4's: 100166 0001-04 table
/// 3-1). The second reads the first of them and then the last, in a loop of
/// fewer cycles.
#[test]
fn a_core_sees_the_other_half_way_through_an_stm() {
    let chip = ran(thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, first
            .org 0x100
            .word 0x20000800, second
            .thumb_func
        first:
            ldr r0, =0x40001000
            ldr r2, =0x20000000
            .irp n, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12
            mov r\\n, #\\n
            .endr
            mov r1, #0x100
            str r1, [r0]
            .rept 8
            nop
            .endr
            stmia r2, {r3-r12}
            wfi
            .thumb_func
        second:
            ldr r2, =0x20000000
        1:
            ldr r3, [r2]
            ldr r4, [r2, #36]
            cmp r3, #0
            beq 1b
            wfi
        "
    ));
    assert_eq!(chip.core(1).r[3..5], [3, 0]);
}

/// The RAM comes to refuse unprivileged code while the second core, whose code
/// is, is in the middle of an STM. The words that are left go to the peripheral
/// at their addresses, with the rights of the code that stores them. The first
/// is that whose store starts as the memory changes, which takes effect two
/// edges later, as that of an STR does.
#[test]
fn a_memory_can_come_to_refuse_the_rest_of_an_stm() {
    let mut chip = chip(thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, first
            .org 0x100
            .word 0x20000800, second
            .thumb_func
        first:
            ldr r0, =0x40001000
            mov r1, #0x100
            str r1, [r0]
            ldr r2, =0x20000000
        1:
            ldr r3, [r2]
            cmp r3, #0
            beq 1b
            str r1, [r0, #4] // refuse
            wfi
            .thumb_func
        second:
            ldr r2, =0x20000000
            movs r0, #1
            msr control, r0
            isb
            .irp n, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12
            mov r\\n, #\\n
            .endr
            stmia r2, {r3-r12}
            ldr r0, [r2]
            wfi
        "
    ));
    assert_eq!(chip.run_until(Time::from_ms(1)), Ok(Stop::Halted));
    assert_eq!(chip.core(1).r[0], 0x66, "a later load is refused too");
    assert_eq!(chip.read(RAM, Size::Word), Ok(3));
    assert_eq!(chip.read(RAM + 36, Size::Word), Ok(0));
    assert_eq!(chip.read(REFUSED, Size::Word), Ok(2));
}

/// As the core of a chip with one does, a core in a loop that changes nothing
/// fetches it again after the memory has changed.
#[test]
fn a_core_that_idles_notices_that_its_memory_has_changed() {
    let mut chip = chip(thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, first
            .thumb_func
        first:
            b .
        "
    ));
    chip.advance_to(Time::from_us(100)).unwrap();
    chip.write(FORBID, Size::Word, 1).unwrap();
    let fault = chip.advance_to(Time::from_us(200)).expect_err("the flash has no code any more");
    let expected = ComponentFault::Undefined { what: "code in the flash" };
    assert_eq!(fault, crate::mcu_tests::in_u1(expected));
}

/// "No other PEs successfully wrote to the same granule since that exclusive
/// read", of 16 bytes: RP2350 datasheet f6dffdf503a8, section 2.1.6. A store
/// that is shot down leaves the memory as it is.
#[test]
fn a_store_of_the_other_core_ends_a_reservation_of_its_granule() {
    let mut chip = ran(thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, first
            .org 0x100
            .word 0x20000800, second
            .thumb_func
        first:
            ldr r0, =0x40001000
            ldr r2, =0x20000000
            ldr r6, =0xE000E008 // ACTLR
            mov r1, #1 << 29 // EXTEXCLALL
            str r1, [r6]
            mov r1, #0x100
            str r1, [r0]
            mov r1, #7
            ldrex r3, [r2]
        1:
            ldr r3, [r2, #12] // the other has written
            cmp r3, #0
            beq 1b
            strex r4, r1, [r2]
            ldrex r3, [r2, #16]
            str r1, [r2, #48]
        1:
            ldr r3, [r2, #32]
            cmp r3, #0
            beq 1b
            strex r5, r1, [r2, #16]
            wfi
            .thumb_func
        second:
            ldr r2, =0x20000000
            mov r1, #5
            .rept 20
            nop
            .endr
            str r1, [r2, #12]
        1:
            ldr r3, [r2, #48]
            cmp r3, #0
            beq 1b
            str r1, [r2, #32] // the next granule
            wfi
        "
    ));
    assert_eq!(chip.core(0).r[4..6], [1, 0]);
    assert_eq!([0, 12, 16, 32].map(|at| chip.read(RAM + at, Size::Word).unwrap()), [0, 5, 7, 5]);
}

/// "Processors also receive an event signal from the global monitor if their
/// reservation is lost due to a write by a different master": RP2350 datasheet
/// f6dffdf503a8, section 3.3. So a core can wait for a lock with WFE after
/// LDREX, and whoever lets go of it needs no SEV.
#[test]
fn a_core_that_loses_its_reservation_wakes_from_wfe() {
    let chip = ran(thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, first
            .org 0x100
            .word 0x20000800, second
            .thumb_func
        first:
            ldr r0, =0x40001000
            ldr r2, =0x20000000
            ldr r6, =0xE000E008
            mov r1, #1 << 29
            str r1, [r6]
            mov r1, #0x100
            str r1, [r0]
            ldrex r3, [r2]
            wfe
            ldr r3, [r2]
            wfi
            .thumb_func
        second:
            ldr r2, =0x20000000
            mov r1, #100
        1:
            subs r1, #1
            bne 1b
            mov r1, #1
            str r1, [r2, #16] // another granule
            mov r1, #100
        1:
            subs r1, #1
            bne 1b
            mov r1, #1
            str r1, [r2]
            wfe // its own store is no event
            mov r3, #1
            wfi
        "
    ));
    assert_eq!([chip.core(0).r[3], chip.core(1).r[3]], [1, 0]);
}

/// The loops of the cores take different times, so that their exclusive
/// accesses meet in every way.
#[test]
fn exclusive_increments_of_both_cores_lose_no_update() {
    let mut chip = ran(thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, first
            .org 0x100
            .word 0x20000800, second
            .thumb_func
        first:
            ldr r0, =0x40001000
            mov r1, #0x100
            str r1, [r0]
            mov r7, #0
            b run
            .thumb_func
        second:
            mov r7, #1
        run:
            ldr r2, =0x20000000
            ldr r6, =0xE000E008
            mov r1, #1 << 29
            str r1, [r6]
            mov r5, #40
        1:
            ldrex r3, [r2]
            adds r3, #1
            strex r4, r3, [r2]
            adds r8, r8, r4
            cmp r4, #0
            bne 1b
            cbz r7, 2f
            nop
        2:
            subs r5, #1
            bne 1b
            wfi
        "
    ));
    assert_eq!(chip.read(RAM, Size::Word), Ok(80));
    assert!(chip.core(0).r[8] + chip.core(1).r[8] > 0, "no store was ever shot down");
}
