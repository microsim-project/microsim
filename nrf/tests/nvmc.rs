//! NVMC and UICR. 4413_417 v1.11 sections 4.3 and 4.5.

use microsim_asm::thumb_asm;
use microsim_core::Fault;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::units::Voltage;
use microsim_loader::{EM_ARM, Segment, elf_parse};
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, chip, idle, word};

const NVMC: u32 = 0x4001_E000;
const READY: u32 = NVMC + 0x400;
const READYNEXT: u32 = NVMC + 0x408;
const CONFIG: u32 = NVMC + 0x504;
const ERASEPAGE: u32 = NVMC + 0x508;
const ERASEALL: u32 = NVMC + 0x50C;
const ICACHECNF: u32 = NVMC + 0x540;
const IHIT: u32 = NVMC + 0x548;
const IMISS: u32 = NVMC + 0x54C;

const RAM: u32 = 0x2000_0000;
/// A page that the program does not use.
const PAGE: u32 = 0x1_0000;
const UICR: u32 = 0x1000_1000;

/// Runs a list of writes, each an address and a value, at 0x2000_1000. After
/// each it waits until READY is 1. The list ends with an address of 1. Then it
/// stores 0x600D at the start of the RAM. A HardFault ends it too. The code
/// runs from the flash.
const FROM_FLASH: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .word 0x20040000, main, 0, hard
        .thumb_func
    hard:
        b .
        .thumb_func
    main:
        ldr r0, =0x20001000
        ldr r3, =0x4001E400
    next:
        ldmia r0!, {r1, r2}
        cmp r1, #1
        beq done
        str r2, [r1]
    busy:
        ldr r4, [r3]
        cmp r4, #1
        bne busy
        b next
    done:
        ldr r1, =0x20000000
        movw r2, #0x600D
        str r2, [r1]
        b .
    "
);

/// The same without the wait, run from the Code RAM. READY and READYNEXT after
/// each write are stored from 0x2000_2000.
const FROM_RAM: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .word 0x20040000, main
        .thumb_func
    main:
        ldr r0, =code
        ldr r1, =0x20008000
        movs r2, #16
    copy:
        ldr r3, [r0], #4
        str r3, [r1], #4
        subs r2, #1
        bne copy
        ldr r0, =0x20001000
        ldr r3, =0x4001E400
        ldr r5, =0x20002000
        ldr r6, =0x20000000
        movw r7, #0x600D
        ldr r1, =0x00808001
        bx r1
        .balign 4
    code:
        ldmia r0!, {r1, r2}
        cmp r1, #1
        beq 1f
        str r2, [r1]
        ldr r4, [r3]
        str r4, [r5], #4
        ldr r4, [r3, #8]
        str r4, [r5], #4
        b code
    1:
        str r7, [r6]
        b .
        .balign 4
        .space 64
    "
);

/// The chip with `program`, given `writes`.
fn load(program: &[u8], writes: &[(u32, u32)]) -> Standalone {
    let mut mcu = chip();
    mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    let list = writes.iter().copied().chain([(1, 0)]);
    for (address, (register, value)) in (RAM + 0x1000..).step_by(8).zip(list) {
        mcu.set(address, register);
        mcu.set(address + 4, value);
    }
    mcu
}

/// The chip after it did `writes` from the flash.
#[track_caller]
fn wrote(writes: &[(u32, u32)]) -> Standalone {
    let mut mcu = load(FROM_FLASH, writes);
    mcu.run_until(Time::from_ms(500)).unwrap();
    assert_eq!(word(&mcu, RAM), 0x600D);
    mcu
}

/// The fault of doing `writes` with `program`.
#[track_caller]
fn refused(program: &[u8], writes: &[(u32, u32)], why: &str) {
    let fault: Fault = load(program, writes).run_until(Time::from_ms(500)).unwrap_err();
    let text = fault.to_string();
    assert!(text.contains(why), "{text}");
}

const WRITE: (u32, u32) = (CONFIG, 1);
const ERASE: (u32, u32) = (CONFIG, 2);

/// Section 4.3.1: "The NVMC is only able to write 0 to bits in flash memory
/// that are erased (set to 1). It cannot rewrite a bit back to 1."
#[test]
fn a_write_only_clears_bits() {
    let mcu = wrote(&[WRITE, (PAGE, 0x1234_FFFF), (PAGE, 0xFFFF_5678), (PAGE + 4, 7)]);
    assert_eq!([word(&mcu, PAGE), word(&mcu, PAGE + 4)], [0x1234_5678, 7]);
    let mcu = wrote(&[WRITE, (PAGE, 0x0F), (PAGE, 0xF3)]);
    assert_eq!(word(&mcu, PAGE), 0x03);
}

/// Section 4.3.2: "After erasing a flash page, all bits in the page are set to
/// 1." Section 4.2: a page has 4 kB.
#[test]
fn an_erase_sets_the_bits_of_its_page() {
    let mcu = wrote(&[
        WRITE,
        (PAGE - 4, 1),
        (PAGE, 2),
        (PAGE + 0xFFC, 3),
        (PAGE + 0x1000, 4),
        ERASE,
        (ERASEPAGE, PAGE),
    ]);
    let words = [PAGE - 4, PAGE, PAGE + 0xFFC, PAGE + 0x1000].map(|at| word(&mcu, at));
    assert_eq!(words, [1, !0, !0, 4]);
}

/// Section 4.3.10.1: tWRITE is 41 µs, tERASEPAGE 85 ms and tERASEALL 169 ms.
/// Section 4.3.1: "The CPU is halted if the CPU executes code from the flash
/// while the NVMC is writing to the flash."
#[test]
fn the_core_waits_in_flash_for_as_long_as_an_operation_takes() {
    for (writes, time) in [
        (&[WRITE, (PAGE, 0)][..], Time::from_us(41)),
        (&[WRITE, (UICR + 0x80, 0)], Time::from_us(41)),
        (&[ERASE, (ERASEPAGE, PAGE)], Time::from_ms(85)),
    ] {
        let mut mcu = load(FROM_FLASH, writes);
        mcu.run_until(time).unwrap();
        assert_eq!(word(&mcu, RAM), 0, "{time:?}");
        mcu.run_until(time + Time::from_us(3)).unwrap();
        assert_eq!(word(&mcu, RAM), 0x600D, "{time:?}");
    }
}

/// Section 4.3.5: "flash and UICR can be erased completely in one operation by
/// using the ERASEALL".
#[test]
fn erase_all_erases_the_flash_and_the_uicr() {
    // 0 is NoOperation (section 4.3.9.5).
    let mut mcu = load(FROM_RAM, &[(ERASEALL, 0), ERASE, (ERASEALL, 1)]);
    mcu.load(&[Segment { addr: UICR + 0x80, data: vec![0; 4] }]).unwrap();
    mcu.run_until(Time::from_ms(168)).unwrap();
    assert_eq!([word(&mcu, 0), word(&mcu, UICR + 0x80), mcu.get(READY)], [0x2004_0000, 0, 0]);
    mcu.run_until(Time::from_ms(170)).unwrap();
    assert_eq!([word(&mcu, 0), word(&mcu, UICR + 0x80), mcu.get(READY)], [!0, !0, 1]);
}

/// Section 4.3.9.2: READYNEXT says whether the "NVMC can accept a new write
/// operation", and section 4.3.1: "This write will be buffered and will be
/// taken into account as soon as the ongoing write operation is completed."
#[test]
fn code_in_ram_can_write_a_word_ahead() {
    let mut mcu = load(FROM_RAM, &[WRITE, (PAGE, 1), (PAGE + 4, 2)]);
    mcu.run_until(Time::from_us(10)).unwrap();
    let ready: Vec<u32> = (0..6).map(|n| word(&mcu, RAM + 0x2000 + 4 * n)).collect();
    assert_eq!(ready, [1, 1, 0, 1, 0, 0]);
    assert_eq!(word(&mcu, RAM), 0x600D);
    mcu.run_until(Time::from_us(50)).unwrap();
    assert_eq!([word(&mcu, PAGE), word(&mcu, PAGE + 4)], [1, !0]);
    assert_eq!([mcu.get(READY), mcu.get(READYNEXT)], [0, 1]);
    mcu.run_until(Time::from_us(90)).unwrap();
    assert_eq!([word(&mcu, PAGE), word(&mcu, PAGE + 4), mcu.get(READY)], [1, 2, 1]);

    let writes = [WRITE, (PAGE, 1), (PAGE + 4, 2), (PAGE + 8, 3)];
    refused(FROM_RAM, &writes, "while READYNEXT is 0");
}

/// Section 4.3.10.1: nWRITE is 2.
#[test]
fn a_word_can_be_written_twice_between_erases() {
    let twice = [WRITE, (PAGE, 3), (PAGE, 2)];
    let again = [ERASE, (ERASEPAGE, PAGE), WRITE, (PAGE, 3), (PAGE, 2)];
    let mcu = wrote(&[&twice[..], &again].concat());
    assert_eq!(word(&mcu, PAGE), 2);
    refused(FROM_FLASH, &[&twice[..], &[(PAGE, 0)]].concat(), "a third write to a word");
    // The vector table was written when the program was loaded.
    refused(FROM_FLASH, &[WRITE, (4, !0), (4, !0)], "a third write to a word");
}

/// Section 4.3.1: "Byte or half-word-aligned writes will result in a hard
/// fault." It stops the run.
#[test]
fn a_write_of_a_half_word_is_a_fault() {
    let mut mcu = chip();
    let program = thumb_asm!(
        cpu = "cortex-m4",
        base = "0x0",
        "
            .word 0x20040000, main
            .thumb_func
        main:
            ldr r0, =0x4001E504
            movs r1, #1
            str r1, [r0]
            ldr r0, =0x10000
            strh r1, [r0]
            b .
        "
    );
    mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    let text = mcu.run_until(Time::from_us(20)).unwrap_err().to_string();
    assert!(text.contains("a write of fewer than 32 bits to the flash"), "{text}");
}

/// Sections 4.3.9.3 and 4.3.9.4.
#[test]
fn what_the_nvmc_is_not_ready_for_is_a_fault() {
    refused(FROM_FLASH, &[(PAGE, 0)], "without CONFIG.WEN");
    refused(FROM_FLASH, &[ERASE, (PAGE, 0)], "without CONFIG.WEN");
    refused(FROM_FLASH, &[(ERASEPAGE, PAGE)], "an erase without CONFIG.WEN");
    refused(FROM_FLASH, &[ERASE, (ERASEPAGE, PAGE + 4)], "not the address of a page");
    refused(FROM_FLASH, &[ERASE, (ERASEPAGE, 0x10_0000)], "not the address of a page");
    refused(FROM_FLASH, &[(CONFIG, 3)], "a reserved value of CONFIG");
    refused(FROM_FLASH, &[ERASE, (NVMC + 0x514, 1)], "ERASEUICR is not modelled yet");
    refused(FROM_FLASH, &[ERASE, (NVMC + 0x518, PAGE)], "ERASEPAGEPARTIAL is not modelled yet");
    refused(FROM_RAM, &[WRITE, (PAGE, 0), ERASE], "a write of CONFIG while the NVMC is busy");
    refused(FROM_RAM, &[ERASE, (ERASEPAGE, PAGE), (ERASEPAGE, PAGE)], "the NVMC is busy");
}

/// ADDR, SIZE and PERM of the ACL's last region. Section 6.3.1.
const ACL: [u32; 3] = [NVMC + 0x870, NVMC + 0x874, NVMC + 0x878];
/// Protects `PAGE` and the next from writes.
const PROTECT: [(u32, u32); 3] = [(ACL[0], PAGE), (ACL[1], 0x2000), (ACL[2], 2)];

/// Section 6.3, table 10: "Region can be executed and read, but not written to
/// or erased."
#[test]
fn the_acl_protects_flash_from_writes_and_erases() {
    let [addr, size, perm] = PROTECT;
    let last = PAGE + 0x1FFC;
    // The BusFault is disabled, so that it is a HardFault.
    for writes in [
        [addr, size, perm, WRITE, (PAGE, 0)],
        [perm, size, addr, WRITE, (last, 0)],
        [addr, size, perm, ERASE, (ERASEPAGE, PAGE + 0x1000)],
        [addr, size, perm, ERASE, (ERASEALL, 1)],
    ] {
        let mut mcu = load(FROM_FLASH, &writes);
        mcu.run_until(Time::from_ms(200)).unwrap();
        assert_eq!(mcu.cpu.ipsr, 3, "{writes:x?}");
        assert_eq!([word(&mcu, PAGE), word(&mcu, last), word(&mcu, RAM)], [!0, !0, 0]);
    }
    // The flash around it is not protected.
    let mcu = wrote(&[addr, size, perm, WRITE, (PAGE - 4, 5), (PAGE + 0x2000, 6)]);
    assert_eq!([word(&mcu, PAGE - 4), word(&mcu, PAGE + 0x2000)], [5, 6]);
    // "The SIZE and PERM registers cannot be zero" for protection.
    for writes in [[addr, size], [addr, perm], [size, perm]] {
        let mcu = wrote(&[writes[0], writes[1], WRITE, (PAGE, 5)]);
        assert_eq!(word(&mcu, PAGE), 5);
    }
}

/// Section 6.3: "the request is blocked and a Bus Fault exception is
/// triggered". On an nRF52840-QIAA-D an erase of a page had CFSR at 0x400,
/// which is IMPRECISERR, and the page stayed as it was.
#[test]
fn an_erase_that_the_acl_forbids_raises_a_bus_fault() {
    let program = thumb_asm!(
        cpu = "cortex-m4",
        base = "0x0",
        "
            .word 0x20040000, main, 0, 0, 0, bus
            .thumb_func
        bus:
            ldr r0, =0xE000ED28
            ldr r1, [r0]
            str r1, [r6] // CFSR
            str r1, [r0] // clears it
            bx lr
            .thumb_func
        main:
            ldr r6, =0x20002000
            ldr r0, =0xE000ED24
            mov r1, #0x20000 // BUSFAULTENA
            str r1, [r0]
            ldr r0, =0x4001E000
            mov r1, #0x10000
            movs r2, #1
            str r2, [r0, #0x504]
            str r2, [r1] // a word of the page
        busy:
            ldr r3, [r0, #0x400]
            cmp r3, #1
            bne busy
            mov r3, #0x1000
            movs r2, #2
            str.w r1, [r0, #0x870]
            str.w r3, [r0, #0x874]
            str.w r2, [r0, #0x878]
            str r2, [r0, #0x504]
            str r1, [r0, #0x508]
            ldr r3, [r0, #0x400] // READY
            str r3, [r6, #4]
            b .
        "
    );
    let mut mcu = chip();
    mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    mcu.run_until(Time::from_ms(100)).unwrap();
    assert_eq!([0x2000_2000, 0x2000_2004, PAGE].map(|at| word(&mcu, at)), [0x400, 1, 1]);
}

/// Section 6.3: "The ADDR, SIZE, and PERM registers can only be written once.
/// All ACL configuration registers are cleared on reset". "Any subsequent write
/// will be ignored."
#[test]
fn the_acl_keeps_its_first_values_until_a_reset() {
    let mut mcu = idle();
    for (register, value) in PROTECT {
        mcu.set(register, value);
        mcu.set(register, 0);
    }
    mcu.set(ACL[0], 0x3000);
    mcu.set(ACL[1], 0x3000);
    assert_eq!(ACL.map(|register| mcu.get(register)), [PAGE, 0x2000, 2]);
    mcu.reset(Reset::External).unwrap();
    assert_eq!(ACL.map(|register| mcu.get(register)), [0; 3]);
    // "Writing a '0' has no effect", so SIZE and PERM can be written still.
    for register in ACL {
        mcu.set(register, 0);
    }
    mcu.set(ACL[1], 0x1000);
    mcu.set(ACL[2], 2);
    assert_eq!(ACL.map(|register| mcu.get(register)), [0, 0x1000, 2]);
}

/// Section 6.3: the size is "a multiple of the flash page size" and "limited to
/// half the flash size", and the address is that of a page.
#[test]
fn a_region_that_the_acl_cannot_protect_is_a_fault() {
    refused(FROM_FLASH, &[(ACL[0], PAGE + 4)], "that is not the address of a page");
    refused(FROM_FLASH, &[(ACL[0], 0x10_0000)], "that is not the address of a page");
    refused(FROM_FLASH, &[(ACL[1], 0x1004)], "not whole pages of half the flash");
    refused(FROM_FLASH, &[(ACL[1], 0x8_1000)], "not whole pages of half the flash");
    refused(FROM_FLASH, &[(ACL[0], 0xF_F000), (ACL[1], 0x2000)], "reaches beyond the flash");
    refused(FROM_FLASH, &[(ACL[2], 1)], "a reserved bit of the ACL's PERM");
    refused(FROM_FLASH, &[(ACL[2], 4)], "protection of the flash from reads by the ACL");
}

/// The document does not say what a page holds whose erase a reset cut short.
#[test]
fn a_reset_during_an_erase_is_a_fault() {
    let mut mcu = load(FROM_FLASH, &[ERASE, (ERASEPAGE, PAGE)]);
    mcu.run_until(Time::from_ms(1)).unwrap();
    let reset = mcu.reset(Reset::External);
    let text = reset.and_then(|()| mcu.run(10).map(drop)).unwrap_err().to_string();
    assert!(text.contains("the contents of the flash after a reset"), "{text}");
}

/// Sections 4.3.9.9 and 4.3.9.10: the counters are "writable, but only to '0'."
/// What they count is in the tests of the wait states.
#[test]
fn the_cache_can_be_enabled_and_profiled() {
    let mut mcu = idle();
    for value in [1, 0x100, 0x101] {
        mcu.set(ICACHECNF, value);
        assert_eq!(mcu.get(ICACHECNF), value);
    }
    for counter in [IHIT, IMISS] {
        mcu.set(counter, 0);
        let text = mcu.try_set(counter, 1).unwrap_err().to_string();
        assert!(text.contains("a write of other than 0 to a counter of the cache"), "{text}");
    }
}

/// Section 4.5.1: the registers read 0xFFFF_FFFF when erased, and firmware can
/// bring their contents. The last, REGOUT0, is at 0x304.
#[test]
fn firmware_brings_contents_for_the_uicr() {
    let mut mcu = chip();
    let program = thumb_asm!(
        cpu = "cortex-m4",
        base = "0x0",
        "
            .word 0x20040000, main
            .thumb_func
        main:
            ldr r0, =0x10001200
            ldr r1, =0x20000000
            ldmia r0, {r2, r3, r4}
            stmia r1, {r2, r3, r4}
            ldr r2, [r0, #0x108]
            b .
        "
    );
    let mut segments = elf_parse(program, EM_ARM).unwrap();
    let data = [18_u32, 18].iter().flat_map(|word| word.to_le_bytes()).collect();
    segments.push(Segment { addr: UICR + 0x200, data });
    mcu.load(&segments).unwrap();
    let text = mcu.run_until(Time::from_us(20)).unwrap_err().to_string();
    assert_eq!([0, 4, 8].map(|at| word(&mcu, RAM + at)), [18, 18, !0]);
    assert!(text.contains("UICR"), "{text}");
}

/// 4413_679 v1.4 section 3.47, erratum 242: the CPU hangs if the NVMC is told
/// to write or erase "when POFWARN is asserted".
#[test]
fn a_write_or_an_erase_below_the_threshold_of_pofcon_is_a_fault() {
    // POF, with a THRESHOLD of 2.8 V.
    const POFCON: (u32, u32) = (0x4000_0510, 0x1F);
    for writes in [[POFCON, (CONFIG, 1), (PAGE, 0)], [POFCON, (CONFIG, 2), (ERASEPAGE, PAGE)]] {
        for mv in [2700, 2900] {
            let mut mcu = load(FROM_FLASH, &writes);
            mcu.volts_set(Voltage::from_mv(mv));
            let stop = mcu.run_until(Time::from_ms(500));
            match stop {
                Ok(_) => assert!(mv == 2900 && word(&mcu, RAM) == 0x600D),
                Err(fault) => {
                    let text = fault.to_string();
                    assert!(mv == 2700 && text.contains("erratum 242"), "{text}");
                }
            }
        }
    }
}
