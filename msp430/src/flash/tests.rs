//! The flash controller, through firmware that writes and erases flash as
//! SLAU144K chapter 7's examples do.
//!
//! The chip runs MCLK and SMCLK from the DCO at 1 MHz, and FCTL2 after
//! reset divides MCLK by 3, so fFTG is 333 kHz and a cycle of fFTG is 3 of
//! MCLK. Programs that run while flash is busy are assembled for RAM, at
//! 0200h, and put there as a debugger does.

use microsim_asm::msp430_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::{ComponentFault, PeripheralFault};
use microsim_loader::{EM_MSP430, Segment, parse_elf};

use super::{cycles, fctl3};
use crate::bcs::Calibrated;
use crate::chip::tests::{chip, config, named, of_u1, r, standalone};
use crate::chip::{Config, Standalone};
use crate::usci_a::tests::run_to;

/// FCTL3's address. SLAS735J table 14.
const FCTL3: u32 = 0x012C;

/// MCLK's cycles in one of fFTG.
const DIVIDER: u64 = 3;

/// The most cycles a test program runs, which a mass erase takes most of.
const CYCLES: u64 = 40_000;

/// The chip with `elf` loaded, and the parts of it at 0200h and above in
/// RAM.
fn in_ram(config: Config, elf: &[u8]) -> Standalone {
    let mut mcu = standalone(config).unwrap();
    for segment in parse_elf(elf, EM_MSP430).unwrap() {
        if (0x0200..0x0400).contains(&segment.addr) {
            for (addr, &byte) in (segment.addr..).zip(&segment.data) {
                mcu.write(addr, Size::Byte, byte.into()).unwrap();
            }
        } else {
            mcu.load(&[segment]).unwrap();
        }
    }
    mcu
}

/// Run `mcu` to the `jmp .` it ends on.
fn finish(mcu: &mut Standalone) {
    let stop = mcu.run(CYCLES);
    assert!(stop.is_ok(), "{stop:?}");
    let pc = u32::from(mcu.cpu.cpu.registers().pc());
    assert_eq!((mcu.mem.peek(pc), mcu.mem.peek(pc + 1)), (Some(0xFF), Some(0x3F)), "{pc:#06x}");
}

/// The fault that `mcu` stops with.
fn fault(mut mcu: Standalone) -> ComponentFault {
    of_u1(mcu.run(CYCLES).unwrap_err())
}

/// Whether `fault` is the flash controller's undefined behaviour that
/// `what` describes.
fn undefined(fault: &ComponentFault, what: &str) -> bool {
    match fault {
        ComponentFault::Peripheral {
            peripheral,
            fault: PeripheralFault::Undefined { what: by },
        } => peripheral == "FLASH" && by.contains(what),
        _ => false,
    }
}

/// The word at `addr`, as a debugger reads it.
fn word(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Half).unwrap()
}

/// BUSY and WAIT, each time they change, with the core's cycle when the
/// change is first seen, reading FCTL3 at every cycle up to `to` once what
/// happens at its edge has.
fn status(mcu: &mut Standalone, to: u64) -> Vec<(u64, u8)> {
    let mut changes: Vec<(u64, u8)> = Vec::new();
    for cycle in mcu.cycles()..to {
        let time = mcu.time_of_cycle(cycle) + Time::from_ps(1);
        run_to(mcu, time);
        let cycle = mcu.cycles();
        let bits = word(mcu, FCTL3) as u8 & (fctl3::BUSY | fctl3::WAIT);
        if changes.last().is_none_or(|&(_, last)| last != bits) {
            changes.push((cycle, bits));
        }
    }
    changes
}

/// The bits of each change of `changes`.
fn bits(changes: &[(u64, u8)]) -> Vec<u8> {
    changes.iter().map(|&(_, bits)| bits).collect()
}

/// The cycle of a write that the bench first sees the effect of at
/// `seen`: a write is in the last cycle of its instruction, and the bench
/// reads between instructions.
fn written_at(seen: u64) -> u64 {
    seen - 1
}

const BUSY: u8 = fctl3::BUSY;
const WAIT: u8 = fctl3::WAIT;

// ---- registers ----

/// FCTL1, FCTL2 and FCTL3 reset to 9600h, 9642h and 9658h, and read 096h in
/// the upper byte. SLAU144K table 7-4 and section 7.3.7.
#[test]
fn the_registers_reset_as_slau144k_gives_them() {
    let mut mcu = standalone(config()).unwrap();
    let words = [0x0128, 0x012A, 0x012C].map(|addr| word(&mut mcu, addr));
    assert_eq!(words, [0x9600, 0x9642, 0x9658]);
}

/// "The state of the LOCKA bit is toggled when a 1 is written to it.
/// Writing a 0 to LOCKA has no effect." SLAU144K section 7.2.1.
#[test]
fn writing_1_to_locka_toggles_it() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0xa540, &0x012c
         mov &0x012c, r5
         mov #0xa500, &0x012c
         mov &0x012c, r6
         mov #0xa540, &0x012c
         mov &0x012c, r7
         jmp ."
    ));
    finish(&mut mcu);
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n)), [0x9608, 0x9608, 0x9648]);
}

/// "Any read or write access must use word instructions". SLAU144K section
/// 7.3.7.
#[test]
fn a_byte_access_to_an_fctl_register_faults() {
    let fault = fault(chip(msp430_asm!("mov.b &0x012c, r5\n jmp .")));
    assert!(undefined(&fault, "a byte access to an FCTLx register"), "{fault}");
}

/// "Any write to any FCTLx register with any value other than 0A5h in the
/// upper byte is a security key violation, which sets the KEYV flag and
/// triggers a PUC system reset." Only a POR resets KEYV. SLAU144K section
/// 7.3.7 and table 7-4.
#[test]
fn a_wrong_password_sets_keyv_and_causes_a_puc_that_leaves_it() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov &0x012c, r5
         bit #2, r5
         jnz done
         mov #0x0000, &0x012c
         jmp .
   done: mov #0xa510, &0x012c
         mov &0x012c, r6
         jmp ."
    ));
    finish(&mut mcu);
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x965A, 0x9658));
}

/// EEI and EEIEX are "Not present on MSP430x20xx and MSP430G2xx devices",
/// SLAU144K table 7-5, and EMEX makes "The result of the intended
/// operation" unpredictable, section 7.3.5.
#[test]
fn setting_eei_eeiex_emex_or_a_reserved_bit_faults() {
    let cases = [
        (msp430_asm!("mov #0xa508, &0x0128\n jmp ."), "EEI or EEIEX"),
        (msp430_asm!("mov #0xa510, &0x0128\n jmp ."), "EEI or EEIEX"),
        (msp430_asm!("mov #0xa501, &0x0128\n jmp ."), "a reserved bit of FCTL1"),
        (msp430_asm!("mov #0xa530, &0x012c\n jmp ."), "setting EMEX"),
        (msp430_asm!("mov #0xa592, &0x012c\n jmp ."), "setting FAIL or KEYV"),
    ];
    for (elf, what) in cases {
        let fault = fault(chip(elf));
        assert!(undefined(&fault, what), "{what}: {fault}");
    }
}

// ---- writing and erasing ----

/// SLAU144K section 7.3.2.1's segment erase and section 7.3.3.2's word
/// write, from flash: the CPU "is held while the erase cycle completes",
/// and "resumes code execution with the instruction following the write".
/// A byte write writes a byte.
#[test]
fn firmware_erases_a_segment_writes_it_and_reads_it_back() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0xa542, &0x012a
         mov #0xa500, &0x012c
         mov #0xa502, &0x0128
         clr &0xfc10
         mov &0x012c, r4
         mov #0xa540, &0x0128
         mov #0x0123, &0xfc1e
         mov.b #0x45, &0xfc21
         mov #0xa500, &0x0128
         mov #0xa510, &0x012c
         mov &0x012c, r5
         mov &0xfc1e, r6
         mov &0xfc20, r7
         jmp ."
    ));
    mcu.load(&[Segment { addr: 0xFBFE, data: vec![0; 0x204] }]).unwrap();
    finish(&mut mcu);
    assert_eq!([4, 5, 6, 7].map(|n| r(&mcu, n)), [0x9648, 0x9658, 0x0123, 0x45FF]);
    let erased = (0xFC00..0xFE00).filter(|addr| !(0xFC1E..0xFC22).contains(addr));
    assert!(erased.into_iter().all(|addr| mcu.mem.peek(addr) == Some(0xFF)));
    let around = [0xFBFE, 0xFBFF, 0xFE00, 0xFE01].map(|addr| mcu.mem.peek(addr));
    assert_eq!(around, [Some(0); 4], "the segments around it");
}

/// "Each bit can be programmed from 1 to 0 individually but to reprogram
/// from 0 to 1 requires an erase cycle." SLAU144K section 7.3.2.
#[test]
fn a_write_programs_bits_from_1_to_0_only() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0xa500, &0x012c
         mov #0xa540, &0x0128
         mov #0xf0f0, &0xfc00
         mov #0x0fff, &0xfc00
         mov &0xfc00, r5
         jmp ."
    ));
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 0x00F0);
}

/// "A flash word (low and high bytes) must not be written more than twice
/// between erasures. Otherwise, damage can occur." SLAU144K section 7.3.3.
#[test]
fn a_third_write_to_a_word_between_erasures_faults() {
    let fault = fault(chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0xa500, &0x012c
         mov #0xa540, &0x0128
         mov.b #0xfe, &0xfc00
         mov.b #0xfd, &0xfc01
         mov.b #0xfb, &0xfc00
         jmp ."
    )));
    assert!(undefined(&fault, "a third write to a flash word"), "{fault}");
}

/// A word write takes tWord, 30 cycles of fFTG, from the write, SLAS735J
/// "Flash Memory", while BUSY is set. SLAU144K section 7.3.3.1, figure 7-7.
#[test]
fn a_word_write_takes_30_cycles_of_ftg() {
    let mut mcu = in_ram(
        config(),
        msp430_asm!(
            base = "0x0200",
            "mov #0x5a80, &0x0120
             mov #0xa500, &0x012c
             mov #0xa540, &0x0128
             mov #0x1234, &0xfc00
             .rept 100
             nop
             .endr
             jmp ."
        ),
    );
    let changes = status(&mut mcu, 150);
    assert_eq!(bits(&changes), [WAIT, BUSY | WAIT, WAIT]);
    assert_eq!(changes[2].0 - written_at(changes[1].0), cycles::WORD * DIVIDER);
}

/// A segment erase takes 4819 cycles of fFTG, SLAS735J "Flash Memory",
/// SLAU144K figure 7-4. Started from RAM, "the CPU is not held", section
/// 7.3.2.2.
#[test]
fn a_segment_erase_takes_4819_cycles_of_ftg() {
    let mut mcu = in_ram(
        config(),
        msp430_asm!(
            base = "0x0200",
            "mov #0x5a80, &0x0120
             mov #0xa500, &0x012c
             mov #0xa502, &0x0128
             clr &0xfc00
             mov #4780, r9
         dl: dec r9
             jnz dl
             .rept 200
             nop
             .endr
             jmp ."
        ),
    );
    let changes = status(&mut mcu, 14_600);
    assert_eq!(bits(&changes), [WAIT, BUSY | WAIT, WAIT]);
    assert_eq!(changes[2].0 - written_at(changes[1].0), cycles::SEGMENT_ERASE * DIVIDER);
}

/// A mass erase erases "all main memory segments", and with LOCKA set
/// "all information memory is protected from erasure". It takes 10593
/// cycles of fFTG. SLAU144K sections 7.2.1 and 7.3.2, SLAS735J "Flash
/// Memory".
#[test]
fn a_mass_erase_erases_main_memory_in_10593_cycles_of_ftg() {
    let mut mcu = in_ram(
        config(),
        msp430_asm!(
            base = "0x0200",
            "mov #0x5a80, &0x0120
             mov #0xa500, &0x012c
             mov #0xa504, &0x0128
             clr &0xc000
             mov #10560, r9
         dl: dec r9
             jnz dl
             .rept 200
             nop
             .endr
             mov &0x0128, r5
             mov #0xa510, &0x012c
             jmp ."
        ),
    );
    mcu.load(&[Segment { addr: 0x1080, data: vec![0x5A; 2] }]).unwrap();
    mcu.load(&[Segment { addr: 0xC000, data: vec![0; 0x100] }]).unwrap();
    let changes = status(&mut mcu, 31_900);
    assert_eq!(bits(&changes), [WAIT, BUSY | WAIT, WAIT]);
    assert_eq!(changes[2].0 - written_at(changes[1].0), cycles::MASS_ERASE * DIVIDER);
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 0x9600, "ERASE and MERAS cleared");
    let main = [0xC000, 0xC0FF, 0xFFFE].map(|addr| mcu.mem.peek(addr));
    assert_eq!(main, [Some(0xFF); 3]);
    assert_eq!(mcu.mem.peek(0x1080), Some(0x5A));
}

/// With MERAS and ERASE set and LOCKA clear, an erase erases "main and
/// information flash memory", started by a write to either. SLAU144K table
/// 7-1.
#[test]
fn with_locka_clear_an_erase_of_all_erases_the_information_memory_too() {
    let config = config().calibrated(Calibrated::Mhz1, 0x86, 0xC1, 1_003_000);
    let mut mcu = in_ram(
        config,
        msp430_asm!(
            base = "0x0200",
            "mov #0x5a80, &0x0120
             mov #0xa540, &0x012c
             mov #0xa506, &0x0128
             clr &0x1000
         lp: bit #1, &0x012c
             jnz lp
             mov #0xa550, &0x012c
             jmp ."
        ),
    );
    mcu.load(&[Segment { addr: 0xC000, data: vec![0; 2] }]).unwrap();
    finish(&mut mcu);
    let erased = [0x1000, 0x10C0, 0x10FE, 0x10FF, 0xC000].map(|addr| mcu.mem.peek(addr));
    assert_eq!(erased, [Some(0xFF); 5]);
    assert_eq!(word(&mut mcu, FCTL3), 0x9658);
}

/// "A dummy write to an address not in the range to be erased does not
/// start the erase cycle, does not affect the flash memory, and is not
/// flagged in any way." SLAU144K section 7.3.2.
#[test]
fn a_write_outside_the_range_of_a_mass_erase_does_nothing() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0xa500, &0x012c
         mov #0xa504, &0x0128
         clr &0x1080
         mov &0x012c, r5
         mov #0xa506, &0x0128
         clr &0x10c0
         mov &0x012c, r6
         jmp ."
    ));
    mcu.load(&[Segment { addr: 0x1080, data: vec![0x5A; 2] }]).unwrap();
    finish(&mut mcu);
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x9648, 0x9648));
    assert_eq!(mcu.mem.peek(0x1080), Some(0x5A));
}

/// "If a write to flash is attempted with WRT = 0, the ACCVIFG interrupt
/// flag is set, and the flash memory is unaffected." With ACCVIE set it
/// requests the NMI, whose entry clears ACCVIE. SLAU144K sections 7.3.4,
/// 7.3.8 and 2.2.1.
#[test]
fn a_write_with_wrt_clear_sets_accvifg_which_requests_the_nmi() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         mov #0x1234, &0xfc00
         mov &0x012c, r5
         bis.b #0x20, &0x0000
         jmp .
    nmi: mov.b &0x0000, r6
         mov &0xfc00, r7
         mov #0xa510, &0x012c
         mov &0x012c, r8
         jmp .
         .section .vectors, \"a\"
         .space 2 * 30
         .word nmi
         "
    ));
    finish(&mut mcu);
    assert_eq!([5, 6, 7, 8].map(|n| r(&mcu, n)), [0x965C, 0x00, 0xFFFF, 0x9658]);
}

/// "Interrupts are automatically disabled during any flash operation"
/// on the MSP430G2xx, and "Any interrupt that occurred during the
/// operation has its associated flag set and generates an interrupt
/// request when re-enabled." SLAU144K section 7.3.4.
#[test]
fn an_interrupt_waits_for_the_end_of_a_write() {
    let mut mcu = in_ram(
        config(),
        msp430_asm!(
            base = "0x0200",
            "mov #0x0400, sp
             mov #0x5a80, &0x0120
             mov #0xa500, &0x012c
             mov #0xa540, &0x0128
             bis.b #0x20, &0x0000
             mov #0x1234, &0xfc00
             mov #0xa504, &0x012c
             mov &0x012c, r5
         lp: bit #1, &0x012c
             jnz lp
             jmp .
        nmi: mov &0x012c, r6
             mov &0xfc00, r7
             jmp .
             .section .vectors, \"a\"
             .space 2 * 30
             .word nmi
             "
        ),
    );
    finish(&mut mcu);
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n)), [0x964D, 0x964C, 0x1234]);
}

// ---- block writes ----

/// In a block write WAIT is clear for tBlock,0, 25 cycles of fFTG, after
/// the first write, for tBlock,1-63, 18, after each later one, and for
/// tBlock,End, 6, after BLKWRT is cleared, and then BUSY clears. SLAU144K
/// section 7.3.3.4 and figure 7-10, SLAS735J "Flash Memory".
#[test]
fn a_block_write_times_each_write_and_its_end() {
    let mut mcu = in_ram(
        config(),
        msp430_asm!(
            base = "0x0200",
            "mov #0x5a80, &0x0120
             mov #0xa500, &0x012c
             mov #0xa5c0, &0x0128
             mov #0x1111, &0xfc00
             .rept 80
             nop
             .endr
             mov #0x2222, &0xfc02
             .rept 60
             nop
             .endr
             mov #0xa500, &0x0128
             .rept 25
             nop
             .endr
             mov #0xa510, &0x012c
             jmp ."
        ),
    );
    let changes = status(&mut mcu, 220);
    assert_eq!(bits(&changes), [WAIT, BUSY, BUSY | WAIT, BUSY, BUSY | WAIT, BUSY, WAIT]);
    let low = [1, 3, 5].map(|n| changes[n + 1].0 - written_at(changes[n].0));
    let expected = [cycles::BLOCK_FIRST, cycles::BLOCK_NEXT, cycles::BLOCK_END];
    assert_eq!(low, expected.map(|n| n * DIVIDER));
    finish(&mut mcu);
    assert_eq!((word(&mut mcu, 0xFC00), word(&mut mcu, 0xFC02)), (0x1111, 0x2222));
}

/// "In the block write mode if the LOCK bit is set while BLKWRT = WAIT = 1,
/// then BLKWRT and WAIT are reset and the mode ends normally." SLAU144K
/// table 7-8.
#[test]
fn setting_lock_while_wait_is_set_ends_a_block_write() {
    let mut mcu = in_ram(
        config(),
        msp430_asm!(
            base = "0x0200",
            "mov #0x5a80, &0x0120
             mov #0xa500, &0x012c
             mov #0xa5c0, &0x0128
             mov #0x1111, &0xfc00
         w1: bit #8, &0x012c
             jz w1
             mov #0xa510, &0x012c
             mov &0x012c, r5
             mov &0x0128, r6
         w2: bit #1, &0x012c
             jnz w2
             mov &0x012c, r7
             jmp ."
        ),
    );
    finish(&mut mcu);
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n)), [0x9651, 0x9640, 0x9658]);
    assert_eq!(word(&mut mcu, 0xFC00), 0x1111);
}

/// "The cumulative programming time tCPT must not be exceeded for any
/// block during a block write", 10 ms, SLAU144K section 7.3.3.4 and
/// SLAS735J "Flash Memory".
#[test]
fn a_block_written_for_longer_than_tcpt_faults() {
    let mcu = in_ram(
        config(),
        msp430_asm!(
            base = "0x0200",
            "mov #0x5a80, &0x0120
             mov #0xa500, &0x012c
             mov #0xa5c0, &0x0128
             mov #0x1111, &0xfc00
             mov #3500, r9
         dl: dec r9
             jnz dl
             mov #0xa500, &0x0128
         w3: bit #1, &0x012c
             jnz w3
             jmp ."
        ),
    );
    let fault = fault(mcu);
    assert!(undefined(&fault, "longer than tCPT"), "{fault}");
}

// ---- what is undefined ----

/// SLAU144K section 7.3.4 and table 7-3 disagree on a read of flash while
/// BUSY: "an access violation occurs, ACCVIFG is set, and the result is
/// unpredictable", and "ACCVIFG = 0. 03FFFh is the value read".
#[test]
fn a_read_of_flash_while_busy_faults() {
    let mcu = in_ram(
        config(),
        msp430_asm!(
            base = "0x0200",
            "mov #0x5a80, &0x0120
             mov #0xa500, &0x012c
             mov #0xa540, &0x0128
             mov #0x1234, &0xfc00
             mov &0xc000, r5
             jmp ."
        ),
    );
    let ComponentFault::Undefined { what } = fault(mcu) else { panic!("not undefined") };
    assert!(what.starts_with("a read of flash while BUSY"), "{what}");
}

/// While BUSY, a write to flash, FCTL1 or FCTL2 is an access violation
/// whose effect SLAU144K sections 7.3.4 and 7.3.7 do not give. A low-power
/// mode that stops the timing generator's clock, here CPUOFF with MCLK,
/// keeps it on, section 7.3.1.1, which is not modelled. Each runs from RAM
/// after a word write.
#[test]
fn an_access_while_busy_faults() {
    let cases = [
        (
            msp430_asm!(
                base = "0x0200",
                "mov #0x5a80, &0x0120\n mov #0xa500, &0x012c\n mov #0xa540, &0x0128\n mov #1, &0xfc00\n mov #2, &0xfc02\n jmp ."
            ),
            "a write to flash while BUSY",
        ),
        (
            msp430_asm!(
                base = "0x0200",
                "mov #0x5a80, &0x0120\n mov #0xa500, &0x012c\n mov #0xa540, &0x0128\n mov #1, &0xfc00\n mov #0xa500, &0x0128\n jmp ."
            ),
            "a write to FCTL1 while BUSY",
        ),
        (
            msp430_asm!(
                base = "0x0200",
                "mov #0x5a80, &0x0120\n mov #0xa500, &0x012c\n mov #0xa540, &0x0128\n mov #1, &0xfc00\n mov #0xa542, &0x012a\n jmp ."
            ),
            "a write to FCTL2 while BUSY",
        ),
    ];
    for (elf, what) in cases {
        let fault = fault(in_ram(config(), elf));
        assert!(undefined(&fault, what), "{what}: {fault}");
    }
    let elf = msp430_asm!(
        base = "0x0200",
        "mov #0x5a80, &0x0120\n mov #0xa500, &0x012c\n mov #0xa540, &0x0128\n mov #1, &0xfc00\n bis #0x10, sr\n jmp ."
    );
    let ComponentFault::Peripheral { peripheral, fault: PeripheralFault::Unmodelled { what } } =
        fault(in_ram(config(), elf))
    else {
        panic!("not unmodelled");
    };
    assert_eq!(peripheral, "FLASH");
    assert!(what.starts_with("a low-power mode that stops the flash timing"), "{what}");
}

/// "While a write or erase operation is active, the selected clock source
/// cannot be disabled by putting the MSP430 into a low-power mode", and
/// LPM0 leaves SMCLK on. SLAU144K sections 2.3 and 7.3.1.1.
#[test]
fn the_cpu_may_sleep_in_a_mode_that_leaves_the_timing_generator_s_clock_on() {
    let mut mcu = in_ram(
        config(),
        msp430_asm!(
            base = "0x0200",
            "mov #0x5a80, &0x0120
             mov #0xa582, &0x012a
             mov #0xa500, &0x012c
             mov #0xa540, &0x0128
             mov #0x1234, &0xfc00
             bis #0x10, sr
             jmp ."
        ),
    );
    run_to(&mut mcu, Time::from_us(200));
    assert_eq!((word(&mut mcu, FCTL3), word(&mut mcu, 0xFC00)), (0x9648, 0x1234));
}

/// "A block write cannot be initiated from within flash memory": table
/// 7-3 gives no instruction for a fetch from flash during one.
#[test]
fn a_block_write_from_flash_faults() {
    let program = msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0xa500, &0x012c
         mov #0xa5c0, &0x0128
         mov #0x1111, &0xfc00
         jmp ."
    );
    let ComponentFault::Undefined { what } = fault(chip(program)) else { panic!("not undefined") };
    assert!(what.starts_with("an instruction fetched from flash during a block write"), "{what}");
}

/// SLAU144K section 7.3.3.4 has software clear BLKWRT "after the current
/// block is complete", at its border.
#[test]
fn a_block_write_past_its_block_faults() {
    let mcu = in_ram(
        config(),
        msp430_asm!(
            base = "0x0200",
            "mov #0x5a80, &0x0120
             mov #0xa500, &0x012c
             mov #0xa5c0, &0x0128
             mov #0x1111, &0xfc3e
         w1: bit #8, &0x012c
             jz w1
             mov #0x2222, &0xfc40
             jmp ."
        ),
    );
    let fault = fault(mcu);
    assert!(undefined(&fault, "a block write that goes on past its block"), "{fault}");
}

/// LOCK "unlocks the flash memory for writing or erasing", and with LOCKA
/// set "Segment A cannot be written or erased", SLAU144K sections 7.2.1
/// and 7.4.3. Neither says what a write does then.
#[test]
fn a_write_or_erase_of_what_is_locked_faults() {
    let cases = [
        (
            msp430_asm!("mov #0x5a80, &0x0120\n mov #0xa540, &0x0128\n clr &0xfc00\n jmp ."),
            "with LOCK set",
        ),
        (
            msp430_asm!("mov #0x5a80, &0x0120\n mov #0xa502, &0x0128\n clr &0xfc00\n jmp ."),
            "with LOCK set",
        ),
        (
            msp430_asm!(
                "mov #0x5a80, &0x0120\n mov #0xa500, &0x012c\n mov #0xa540, &0x0128\n clr &0x10c0\n jmp ."
            ),
            "segment A with LOCKA set",
        ),
        (
            msp430_asm!(
                "mov #0x5a80, &0x0120\n mov #0xa500, &0x012c\n mov #0xa502, &0x0128\n clr &0x10fe\n jmp ."
            ),
            "segment A with LOCKA set",
        ),
    ];
    for (elf, what) in cases {
        let fault = fault(chip(elf));
        assert!(undefined(&fault, what), "{what}: {fault}");
    }
}

/// fFTG "must be in the range from approximately 257 kHz to approximately
/// 476 kHz", SLAU144K section 7.3.1, SLAS735J "Flash Memory": MCLK
/// undivided is 1 MHz.
#[test]
fn a_write_with_ftg_out_of_range_faults() {
    let fault = fault(chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0xa540, &0x012a
         mov #0xa500, &0x012c
         mov #0xa540, &0x0128
         clr &0xfc00
         jmp ."
    )));
    assert!(undefined(&fault, "fFTG outside"), "{fault}");
}

/// An operation takes the timing generator's clock as it starts: DIVSx =
/// 11b, /8, SLAU144K section 5.3.3, between two writes on SMCLK divided by
/// 3 takes the second's fFTG to 42 kHz, below the 257 kHz of section 7.3.1.
#[test]
fn a_change_of_smclk_between_writes_times_the_next() {
    let mcu = in_ram(
        config(),
        msp430_asm!(
            base = "0x0200",
            "mov #0x5a80, &0x0120
             mov #0xa582, &0x012a
             mov #0xa500, &0x012c
             mov #0xa540, &0x0128
             mov #0x1234, &0xfc00
         wait:
             bit #1, &0x012c
             jnz wait
             mov.b #0x06, &0x0058
             mov #0x5678, &0xfc02
             jmp ."
        ),
    );
    let fault = fault(mcu);
    assert!(undefined(&fault, "fFTG outside"), "{fault}");
}

/// SLAU144K does not say what a write does when fFTG changes during it:
/// DIVSx = 01b, /2, while a write counts SMCLK faults.
#[test]
fn a_change_of_smclk_during_a_write_faults() {
    let mcu = in_ram(
        config(),
        msp430_asm!(
            base = "0x0200",
            "mov #0x5a80, &0x0120
             mov #0xa582, &0x012a
             mov #0xa500, &0x012c
             mov #0xa540, &0x0128
             mov #0x1234, &0xfc00
             mov.b #0x02, &0x0058
             jmp ."
        ),
    );
    let what = "a change of SMCLK while a peripheral counts it";
    assert_eq!(fault(mcu), named("BCS", PeripheralFault::Unmodelled { what }));
}

/// Tables 7-1 and 7-2 give WRT with ERASE no meaning.
#[test]
fn a_write_with_no_mode_of_fctl1_faults() {
    let fault = fault(chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0xa500, &0x012c
         mov #0xa542, &0x0128
         clr &0xfc00
         jmp ."
    )));
    assert!(undefined(&fault, "selecting none of the modes"), "{fault}");
}

/// Segments B to D hold what the chip was shipped with, which SLAS735J
/// does not say, so what a write leaves there is not known either.
#[test]
fn a_write_to_information_memory_that_nothing_has_written_faults() {
    let fault = fault(chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0xa500, &0x012c
         mov #0xa540, &0x0128
         clr &0x1000
         jmp ."
    )));
    let ComponentFault::Undefined { what } = fault else { panic!("not undefined: {fault}") };
    assert!(what.starts_with("a write to information memory that nothing has written"), "{what}");
}

/// "A reset aborts the erase, and the results are unpredictable." SLAU144K
/// section 7.3.4.
#[test]
fn a_reset_during_an_erase_faults() {
    let mcu = in_ram(
        config(),
        msp430_asm!(
            base = "0x0200",
            "mov #0x5a80, &0x0120
             mov #0xa500, &0x012c
             mov #0xa502, &0x0128
             clr &0xfc00
             mov #0, &0x012c
             jmp ."
        ),
    );
    let fault = fault(mcu);
    assert!(undefined(&fault, "a reset during a flash write or erase"), "{fault}");
}
