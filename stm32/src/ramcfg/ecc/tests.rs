//! Tests of the ECC of SRAM2 and the backup SRAM, on the whole STM32U545:
//! RM0456 rev 7 section 6.3.2.

use microsim_arm::nvic::NMI_LINE;
use microsim_asm::thumb_asm;
use microsim_core::sim::{Stop, Time};
use microsim_core::{Component, ComponentFault, Fault, Lines};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::dma::u5::tests::{GPDMA, channel};
use crate::rcc::u5::tests::{pass, refusal_of};
use crate::stm32u545::{Config, PART, Param, Standalone, device};
use crate::timer::{BIE, BIF, BKE, MOE, SBIF, reg as tim};

const RAMCFG: u32 = 0x4002_6000;
const RCC: u32 = 0x4602_0C00;
const RCC_AHB1ENR: u32 = RCC + 0x88;
const PWR: u32 = 0x4602_0800;
const SYSCFG_CFGR2: u32 = 0x4600_0414;

/// The registers of SRAM2 and the backup SRAM, and a word in each, which is not
/// the first.
const M2: u32 = RAMCFG + 0x40;
const M5: u32 = RAMCFG + 0x100;
const WORD_2: u32 = 0x2003_2010;
const WORD_5: u32 = 0x4003_6410;
const MEMORIES: [(u32, u32); 2] = [(M2, WORD_2), (M5, WORD_5)];

// The offsets of a memory's registers, sections 6.6.1 to 6.6.10.
const CR: u32 = 0x00;
const IER: u32 = 0x04;
const ISR: u32 = 0x08;
const SEAR: u32 = 0x0C;
const DEAR: u32 = 0x10;
const ICR: u32 = 0x14;
const ECCKEYR: u32 = 0x24;
const ERKEYR: u32 = 0x28;

const ECCE: u32 = 1 << 0;
const ALE: u32 = 1 << 4;
const SRAMER: u32 = 1 << 8;
const SEIE: u32 = 1 << 0;
const DEIE: u32 = 1 << 1;
const ECCNMI: u32 = 1 << 3;
const SEDC: u32 = 1 << 0;
const DED: u32 = 1 << 1;
/// RAMCFG's position in table 186.
const IRQ: u32 = 5;

/// The data of ST's example RAMCFG_ECC_Error_Generation for the STM32U5: as
/// written, with one wrong bit, and with two.
const DATA: u32 = 0xAA55_AA55;
const SINGLE: u32 = 0xAA55_AA54;
const DOUBLE: u32 = 0xAA55_AA50;

/// Once r0 has an address, loads r1 from it, or a byte if r5 is set. With r4,
/// goes to the code there. The handlers of the NMI and of RAMCFG's interrupt
/// count in r7 and r8, and write 3 to where r6 points. The NVIC has the
/// interrupt off while r6 is 0.
const FIRMWARE: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main, nmi
        .rept 18
        .word 0
        .endr
        .word irq
        .thumb_func
    main:
    1:
        cbz r4, 2f
        bx r4
    2:
        cmp r0, #0
        beq 1b
        cbz r6, 6f
        ldr r2, =0xE000E100   @ NVIC_ISER0
        movs r3, #0x20
        str r3, [r2]
    6:
        mov r2, r0
        movs r0, #0
        cbnz r5, 3f
        ldr r1, [r2]
        b 1b
    3:
        ldrb r1, [r2]
        b 1b
        .thumb_func
    nmi:
        adds r7, #1
        b 4f
        .thumb_func
    irq:
        add r8, r8, #1
    4:
        cbz r6, 5f
        movs r2, #3
        str r2, [r6]
        dsb
    5:
        bx lr
    "
);

/// The chip whose option bytes switch the ECC of SRAM2 and the backup SRAM on
/// if `sram2` and `backup`, with the clocks of RAMCFG, PWR and SYSCFG, and DBP
/// set.
fn with(sram2: bool, backup: bool) -> Standalone {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let config = config.option("SRAM2_ECC", u32::from(!sram2));
    let config = config.option("BKPRAM_ECC", u32::from(!backup));
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(FIRMWARE, EM_ARM).unwrap()).unwrap();
    clock(&mut mcu);
    cycles(&mut mcu, 20).unwrap();
    mcu
}

fn chip() -> Standalone {
    with(true, true)
}

fn clock(mcu: &mut Standalone) {
    for (addr, value) in [
        (RCC_AHB1ENR, 0xD002_0101),
        (RCC + 0x94, 1 << 31 | 1 << 2),
        (RCC + 0xA8, 1 << 1),
        (PWR + 0x28, 1),
    ] {
        set(mcu, addr, value);
    }
}

fn set(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Size::Word, value).unwrap();
}

fn get(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Word).unwrap()
}

fn cycles(mcu: &mut Standalone, cycles: u64) -> Result<(), Fault> {
    let time = mcu.time_of_cycle(mcu.cycles() + cycles);
    mcu.advance_to(time).map(|stop| assert_eq!(stop, Stop::Deadline))
}

/// Clear ECCE, as section 6.3.2 has it, and keep `rest` of RAMCFG_MxCR.
fn ecc_stop(mcu: &mut Standalone, registers: u32, rest: u32) {
    set(mcu, registers + ECCKEYR, 0xAE);
    set(mcu, registers + ECCKEYR, 0x75);
    set(mcu, registers + CR, rest);
}

/// Write `data` with ECC to `addr`, and `wrong` over it without, by "the
/// procedure to check ECC" of section 6.3.2. `rest` stays in RAMCFG_MxCR.
fn spoil(mcu: &mut Standalone, registers: u32, addr: u32, [data, wrong]: [u32; 2], rest: u32) {
    set(mcu, registers + CR, rest | ECCE);
    set(mcu, addr, data);
    ecc_stop(mcu, registers, rest);
    set(mcu, addr, wrong);
    set(mcu, registers + CR, rest | ECCE);
    assert_eq!(get(mcu, registers + CR), rest | ECCE);
}

/// Have the core load from `addr`, which a read by the test does without the
/// ECC, and give what it loads.
fn try_load(mcu: &mut Standalone, addr: u32) -> Result<u32, Fault> {
    mcu.cpu.r[0] = addr;
    cycles(mcu, 40)?;
    assert_eq!(mcu.cpu.r[0], 0, "it did not load");
    Ok(mcu.cpu.r[1])
}

fn load(mcu: &mut Standalone, addr: u32) -> u32 {
    try_load(mcu, addr).unwrap()
}

fn requests(mcu: &mut Standalone) -> Lines {
    *mcu.chip.io.interrupts(mcu.cycles())
}

fn refusal<T>(registers: u32, what: &'static str) -> Result<T, Fault> {
    refusal_of(if registers == M2 { "SRAM2" } else { "BKPSRAM" }, what)
}

/// RM0456 rev 7 section 6.3.2: "When ECC is enabled by user option bits, the
/// ECCE bit is automatically set after system reset". Section 7.9.13: SRAM2_ECC
/// and BKPRAM_ECC enable it with 0.
#[test]
fn the_option_bytes_switch_the_ecc_on_at_reset() {
    for (sram2, backup) in [(false, false), (true, false), (false, true), (true, true)] {
        let mut mcu = with(sram2, backup);
        let expected = [u32::from(sram2), u32::from(backup)];
        assert_eq!([M2, M5].map(|registers| get(&mut mcu, registers + CR)), expected);
        if sram2 {
            ecc_stop(&mut mcu, M2, 0);
        }
        set(&mut mcu, M5 + CR, ECCE);
        mcu.reset(Reset::Software).unwrap();
        clock(&mut mcu);
        assert_eq!([M2, M5].map(|registers| get(&mut mcu, registers + CR)), expected);
    }
}

/// RM0456 rev 7 section 6.6.1: ECCE "can be cleared by software only after
/// writing the unlock sequence in the RAMCFG_MxECCKEYR register". It needs none
/// to be set.
#[test]
fn ecce_is_cleared_with_its_keys_only() {
    for (registers, _) in MEMORIES {
        for (keys, on) in [
            (&[][..], ECCE),
            (&[0xAE], ECCE),
            (&[0x75, 0xAE], ECCE),
            (&[0xAE, 0x75, 0], ECCE),
            (&[0xCA, 0x53], ECCE),
            (&[0xAE, 0x75], 0),
        ] {
            let mut mcu = chip();
            for &key in keys {
                set(&mut mcu, registers + ECCKEYR, key);
            }
            set(&mut mcu, registers + CR, 0);
            assert_eq!(get(&mut mcu, registers + CR), on, "{keys:x?}");
        }
        // Chapter 6 does not say whether the keys unlock a second clear.
        let mut mcu = chip();
        ecc_stop(&mut mcu, registers, 0);
        set(&mut mcu, registers + CR, ECCE);
        let what = "a second write that the keys in RAMCFG_MxERKEYR or RAMCFG_MxECCKEYR unlock, \
                    without new ones";
        let result = mcu.write(registers + CR, Size::Word, 0);
        assert_eq!(result, refusal_of("RAMCFG", what));
        ecc_stop(&mut mcu, registers, 0);
        assert_eq!(get(&mut mcu, registers + CR), 0);
    }
}

/// RM0456 rev 7 section 6.3.2: a single error "is automatically corrected, and
/// SEDC/CSEDC bits are set", and a double one sets DED and CDED. ST's example
/// RAMCFG_ECC_Error_Generation for the STM32U5 has a double error read as the
/// data that is there.
#[test]
fn a_single_error_is_corrected_and_a_double_one_detected() {
    for (registers, addr) in MEMORIES {
        for (wrong, value, flags) in [(DATA, DATA, 0), (SINGLE, DATA, SEDC), (DOUBLE, DOUBLE, DED)]
        {
            let mut mcu = chip();
            spoil(&mut mcu, registers, addr, [DATA, wrong], 0);
            assert_eq!(get(&mut mcu, registers + ISR), 0);
            assert_eq!(load(&mut mcu, addr), value, "{addr:#x}");
            for flag in [ISR, ICR] {
                assert_eq!(get(&mut mcu, registers + flag), flags);
            }
            let others = [ISR, SEAR, DEAR].map(|register| {
                let other = if registers == M2 { M5 } else { M2 };
                get(&mut mcu, other + register)
            });
            assert_eq!(others, [0; 3]);
            // Writing 1 clears a flag.
            set(&mut mcu, registers + ICR, flags ^ 0b11);
            assert_eq!(get(&mut mcu, registers + ISR), flags);
            // With SRAMBUSY, as ST's `HAL_RAMCFG_Init` writes it.
            set(&mut mcu, registers + ICR, flags | 1 << 8);
            assert_eq!(get(&mut mcu, registers + ISR), 0);
        }
    }
}

/// Each bit of the 32 is corrected, and any second one makes the error double.
#[test]
fn any_bit_may_be_the_wrong_one() {
    let mut mcu = chip();
    for bit in 0..32 {
        let wrong = DATA ^ 1 << bit;
        spoil(&mut mcu, M5, WORD_5, [DATA, wrong], 0);
        assert_eq!((load(&mut mcu, WORD_5), get(&mut mcu, M5 + ISR)), (DATA, SEDC));
        set(&mut mcu, M5 + ICR, SEDC);
        let wrong = wrong ^ 1 << ((bit + 5) % 32);
        spoil(&mut mcu, M5, WORD_5, [DATA, wrong], 0);
        assert_eq!((load(&mut mcu, WORD_5), get(&mut mcu, M5 + ISR)), (wrong, DED));
        set(&mut mcu, M5 + ICR, DED);
    }
}

/// RM0456 rev 7 section 6.3.2: "The associated ECC single error address
/// RAMCFG_MxSEAR is updated only if the single error interrupt is enabled
/// [...], and if the ALE bit is set", and RAMCFG_MxDEAR "only if the double
/// error interrupt is enabled [...] or NMI is enabled by ECCNMI, and if the ALE
/// bit is set".
///
/// Sections 6.6.4 and 6.6.5 have "the address corresponding to the ECC single
/// error" and "double error". ST's HAL has HAL_RAMCFG_GetSingleErrorAddress
/// return a "Single error address offset". The manual's address is what the
/// registers have here.
#[test]
fn an_errors_address_needs_ale_and_the_interrupt() {
    for (registers, addr) in MEMORIES {
        for (wrong, ier, ale, addresses) in [
            (SINGLE, SEIE, ALE, [addr, 0]),
            (SINGLE, SEIE, 0, [0, 0]),
            (SINGLE, DEIE | ECCNMI, ALE, [0, 0]),
            (DOUBLE, DEIE, ALE, [0, addr]),
            (DOUBLE, ECCNMI, ALE, [0, addr]),
            (DOUBLE, DEIE | ECCNMI, 0, [0, 0]),
            (DOUBLE, SEIE, ALE, [0, 0]),
        ] {
            let mut mcu = chip();
            set(&mut mcu, registers + IER, ier);
            spoil(&mut mcu, registers, addr, [DATA, wrong], ale);
            // A byte's error is the word's.
            mcu.cpu.r[5] = 1;
            load(&mut mcu, addr + 2);
            let latched = [SEAR, DEAR].map(|register| get(&mut mcu, registers + register));
            assert_eq!(latched, addresses, "IER {ier:#x}, ALE {ale:#x}");
            assert_ne!(get(&mut mcu, registers + ISR), 0);
        }
        // The interrupt may be enabled after ALE too.
        let mut mcu = chip();
        spoil(&mut mcu, registers, addr, [DATA, DOUBLE], ALE);
        set(&mut mcu, registers + IER, DEIE);
        load(&mut mcu, addr);
        assert_eq!(get(&mut mcu, registers + DEAR), addr);
    }
}

/// RM0456 rev 7 section 6.3.2: "Single errors cannot be detected when the SEDC
/// bit is set", and "Double errors cannot be detected when the DED bit is set".
/// The data is still corrected.
#[test]
fn a_second_error_is_detected_once_the_flag_is_clear() {
    for (wrong, flag, register) in [(SINGLE, SEDC, SEAR), (DOUBLE, DED, DEAR)] {
        let mut mcu = chip();
        set(&mut mcu, M5 + IER, SEIE | DEIE);
        for addr in [WORD_5, WORD_5 + 8] {
            spoil(&mut mcu, M5, addr, [DATA, wrong], ALE);
        }
        let first = load(&mut mcu, WORD_5);
        assert_eq!(load(&mut mcu, WORD_5 + 8), first);
        assert_eq!(get(&mut mcu, M5 + register), WORD_5);
        set(&mut mcu, M5 + ICR, flag);
        assert_eq!(get(&mut mcu, M5 + register), WORD_5);
        assert_eq!(load(&mut mcu, WORD_5 + 8), first);
        assert_eq!(get(&mut mcu, M5 + register), WORD_5 + 8);
    }
}

/// RM0456 rev 7 table 49: SEDC with SEIE, and DED with "DEIE = 1 and ECCNMI =
/// 0", request the interrupt, and DED with ECCNMI the NMI. Section 6.6.2: "if
/// ECCNMI is set, the RAMCFG maskable interrupt is not generated whatever DEIE
/// bit value."
#[test]
fn errors_request_the_interrupt_or_the_nmi() {
    let none = Lines::NONE;
    for (registers, addr) in MEMORIES {
        for (wrong, ier, lines) in [
            (SINGLE, 0, none),
            (SINGLE, DEIE | ECCNMI, none),
            (SINGLE, SEIE, Lines::line(IRQ)),
            (SINGLE, SEIE | ECCNMI, Lines::line(IRQ)),
            (DOUBLE, SEIE, none),
            (DOUBLE, DEIE, Lines::line(IRQ)),
            (DOUBLE, ECCNMI, Lines::line(NMI_LINE)),
            (DOUBLE, DEIE | ECCNMI, Lines::line(NMI_LINE)),
        ] {
            let mut mcu = chip();
            spoil(&mut mcu, registers, addr, [DATA, wrong], 0);
            set(&mut mcu, registers + IER, ier);
            assert_eq!(requests(&mut mcu), none);
            load(&mut mcu, addr);
            assert_eq!(requests(&mut mcu), lines, "{wrong:#x}, IER {ier:#x}");
            set(&mut mcu, registers + ICR, SEDC | DED);
            assert_eq!(requests(&mut mcu), none);
        }
    }
}

/// The handlers run once, as they clear the flag.
#[test]
fn the_core_takes_the_interrupt_and_the_nmi() {
    for (wrong, ier, entries) in
        [(SINGLE, SEIE, [0, 1]), (DOUBLE, DEIE, [0, 1]), (DOUBLE, ECCNMI, [1, 0])]
    {
        let mut mcu = chip();
        spoil(&mut mcu, M2, WORD_2, [DATA, wrong], 0);
        set(&mut mcu, M2 + IER, ier);
        (mcu.cpu.r[7], mcu.cpu.r[8], mcu.cpu.r[6]) = (0, 0, M2 + ICR);
        mcu.cpu.r[0] = WORD_2;
        cycles(&mut mcu, 200).unwrap();
        assert_eq!([mcu.cpu.r[7], mcu.cpu.r[8]], entries, "IER {ier:#x}");
        assert_eq!(get(&mut mcu, M2 + ISR), 0);
    }
}

/// RM0456 rev 7 section 6.6.2: ECCNMI "is set by software and cleared only by a
/// global RAMCFG reset."
#[test]
fn eccnmi_is_cleared_by_a_reset_only() {
    let mut mcu = chip();
    set(&mut mcu, M5 + IER, ECCNMI | SEIE | DEIE);
    set(&mut mcu, M5 + IER, 0);
    assert_eq!(get(&mut mcu, M5 + IER), ECCNMI);
    spoil(&mut mcu, M5, WORD_5, [DATA, DOUBLE], ALE);
    load(&mut mcu, WORD_5);
    assert_eq!(get(&mut mcu, M5 + DEAR), WORD_5);
    // RAMCFGRST, section 11.8.21.
    for reset in [1 << 17, 0] {
        set(&mut mcu, RCC + 0x60, reset);
    }
    let registers = [CR, IER, ISR, DEAR].map(|register| get(&mut mcu, M5 + register));
    assert_eq!(registers, [ECCE, 0, 0, 0]);
    assert_eq!(requests(&mut mcu), Lines::NONE);
}

/// RM0456 rev 7 section 6.3.2: "The ECC fault injection test triggers a system
/// break event in TIM1/8/15/16/17, if the SPL bit is set in SYSCFG_CFGR2." Only
/// TIM1 and TIM8 have SBIF in TIMx_SR (section 54.6.5).
#[test]
fn a_double_error_is_a_break_of_the_timers_with_spl() {
    const SPL: u32 = 1 << 1;
    for (timer, enable, flag) in [
        (0x4001_2C00, 11, SBIF),
        (0x4001_3400, 13, SBIF),
        (0x4001_4000, 16, 0),
        (0x4001_4400, 17, 0),
        (0x4001_4800, 18, 0),
    ] {
        for (wrong, spl, sr, moe) in
            [(DOUBLE, SPL, BIF | flag, 0), (DOUBLE, 0, 0, MOE), (SINGLE, SPL, 0, MOE)]
        {
            let mut mcu = chip();
            set(&mut mcu, RCC + 0xA4, 1 << enable);
            set(&mut mcu, SYSCFG_CFGR2, spl);
            // No BKIN.
            for (offset, value) in [(tim::AF1, 0), (tim::DIER, BIE), (tim::BDTR, BKE | MOE)] {
                set(&mut mcu, timer + offset, value);
            }
            spoil(&mut mcu, M2, WORD_2, [DATA, wrong], 0);
            cycles(&mut mcu, 20).unwrap();
            let state = |mcu: &mut Standalone| {
                let [sr, bdtr] = [tim::SR, tim::BDTR].map(|reg| get(mcu, timer + reg));
                (sr & (SBIF | BIF), bdtr & MOE)
            };
            assert_eq!(state(&mut mcu), (0, MOE));
            load(&mut mcu, WORD_2);
            cycles(&mut mcu, 20).unwrap();
            assert_eq!(state(&mut mcu), (sr, moe), "{timer:#x}");
            // The break is a level, which ends with DED.
            set(&mut mcu, M2 + ICR, DED);
            cycles(&mut mcu, 20).unwrap();
            set(&mut mcu, timer + tim::SR, 0);
            set(&mut mcu, timer + tim::BDTR, BKE | MOE);
            cycles(&mut mcu, 20).unwrap();
            assert_eq!(state(&mut mcu), (0, MOE), "{timer:#x}");
        }
    }
}

/// RM0456 rev 7 section 6.3.2: "the byte and half-word write accesses are
/// managed by the SRAM interface by first reading the whole word, then write
/// the word again with the new byte/half-word value."
#[test]
fn a_write_of_a_part_of_a_word_corrects_the_rest() {
    for (registers, addr) in MEMORIES {
        for (offset, size, value, expected) in [
            (1, Size::Byte, 0x11, 0xAA55_1155),
            (0, Size::Byte, 0x11, 0xAA55_AA11),
            (2, Size::Half, 0x2233, 0x2233_AA55),
        ] {
            for (wrong, flags) in [(DATA, 0), (SINGLE, SEDC)] {
                let mut mcu = chip();
                spoil(&mut mcu, registers, addr, [DATA, wrong], 0);
                mcu.write(addr + offset, size, value).unwrap();
                assert_eq!(get(&mut mcu, registers + ISR), flags);
                set(&mut mcu, registers + ICR, flags);
                assert_eq!(load(&mut mcu, addr), expected);
                assert_eq!(get(&mut mcu, registers + ISR), 0);
            }
            // The manual has the error detected, and no result.
            let mut mcu = chip();
            spoil(&mut mcu, registers, addr, [DATA, DOUBLE], 0);
            let what = "a write of a part of a word of an SRAM with ECC of which two bits are \
                        wrong";
            assert_eq!(mcu.write(addr + offset, size, value), refusal(registers, what));
        }
        // A whole word needs nothing of what was there.
        let mut mcu = chip();
        spoil(&mut mcu, registers, addr, [DATA, DOUBLE], 0);
        set(&mut mcu, addr, 9);
        assert_eq!((load(&mut mcu, addr), get(&mut mcu, registers + ISR)), (9, 0));
    }
}

/// The Cortex-M33 reads and writes SRAM2 across words, each of which has its
/// own check bits.
#[test]
fn an_unaligned_access_checks_each_word() {
    const NEXT: u32 = WORD_2 + 4;
    let mut mcu = chip();
    spoil(&mut mcu, M2, WORD_2, [DATA, SINGLE], 0);
    spoil(&mut mcu, M2, NEXT, [0x1122_3344, 0x1122_3344 ^ 0b11], 0);
    assert_eq!(load(&mut mcu, WORD_2 + 2), 0x3347_AA55);
    assert_eq!(get(&mut mcu, M2 + ISR), SEDC | DED);
    set(&mut mcu, NEXT, 0x1122_3344);
    mcu.write(WORD_2 + 2, Size::Word, 0x5566_7788).unwrap();
    assert_eq!(load(&mut mcu, WORD_2), 0x7788_AA55);
    assert_eq!(load(&mut mcu, NEXT), 0x1122_5566);
    mcu.write(WORD_2 + 1, Size::Half, 0x99CC).unwrap();
    assert_eq!(load(&mut mcu, WORD_2), 0x7799_CC55);
}

/// More than two wrong bits is more than the ECC tells.
#[test]
fn three_wrong_bits_are_a_fault() {
    for (registers, addr) in MEMORIES {
        let mut mcu = chip();
        spoil(&mut mcu, registers, addr, [DATA, DATA ^ 0b111], 0);
        let Err(Fault::Component { component, fault }) = try_load(&mut mcu, addr) else {
            panic!("it loaded")
        };
        assert_eq!(component, Component { reference: "U1".into(), value: Some(PART.into()) });
        let what = "a word of an SRAM with ECC of which more than two bits are wrong";
        let peripheral = if registers == M2 { "SRAM2" } else { "BKPSRAM" };
        let fault_expected = PeripheralFault::Undefined { what };
        assert_eq!(
            fault,
            ComponentFault::Peripheral { peripheral: peripheral.into(), fault: fault_expected }
        );
    }
}

/// Section 6.3.2 has the test of the ECC start "On an erased memory". A word
/// that got no check bits since power-on is a finding, and gives what is there.
/// So does one that was written with ECCE clear.
#[test]
fn reading_a_word_without_check_bits_is_a_finding() {
    let mut mcu = chip();
    mcu.sim.allow(FindingKind::UnwrittenMemory);
    assert_eq!(load(&mut mcu, WORD_2), 0);
    assert_eq!(mcu.sim.findings()[0].by, "the ECC of SRAM2");
    assert_eq!(mcu.sim.findings().len(), 1);
    set(&mut mcu, WORD_2, 5);
    assert_eq!(load(&mut mcu, WORD_2), 5);
    // The power-on reset erased the backup SRAM.
    assert_eq!(load(&mut mcu, WORD_5), 0);
    ecc_stop(&mut mcu, M2, 0);
    set(&mut mcu, WORD_2 + 4, 6);
    assert_eq!(load(&mut mcu, WORD_2 + 4), 6);
    assert_eq!(mcu.sim.findings().len(), 1);
    set(&mut mcu, M2 + CR, ECCE);
    assert_eq!(load(&mut mcu, WORD_2 + 4), 6);
    assert_eq!(mcu.sim.findings().len(), 2);
    // A byte's write reads the word.
    mcu.write(WORD_2 + 8, Size::Byte, 6).unwrap();
    assert_eq!(mcu.sim.findings().len(), 3);
    assert_eq!(get(&mut mcu, M2 + ISR), 0);
}

/// Section 6.3.5's erase gives each word check bits, up to the last.
#[test]
fn an_erase_gives_the_words_check_bits() {
    for (registers, first, last) in [(M2, 0x2003_0000, 0x2003_FFFC), (M5, 0x4003_6400, 0x4003_6BFC)]
    {
        let mut mcu = chip();
        spoil(&mut mcu, registers, last, [DATA, DOUBLE], 0);
        set(&mut mcu, registers + ERKEYR, 0xCA);
        set(&mut mcu, registers + ERKEYR, 0x53);
        set(&mut mcu, registers + CR, ECCE | SRAMER);
        cycles(&mut mcu, 17_000).unwrap();
        for addr in [first, first + 0x400, last] {
            assert_eq!(load(&mut mcu, addr), 0);
        }
        assert_eq!(get(&mut mcu, registers + ISR), 0);
    }
}

/// RM0456 rev 7 section 2.3.2, table 6: SRAM2 is on the C-bus at 0x0A03_0000
/// too.
#[test]
fn the_alias_of_sram2_has_its_ecc() {
    const ALIAS: u32 = 0x0A03_2010;
    let mut mcu = chip();
    set(&mut mcu, M2 + IER, SEIE);
    spoil(&mut mcu, M2, WORD_2, [DATA, SINGLE], ALE);
    assert_eq!(load(&mut mcu, ALIAS), DATA);
    assert_eq!(get(&mut mcu, M2 + SEAR), WORD_2);
    set(&mut mcu, ALIAS, 7);
    assert_eq!(load(&mut mcu, WORD_2), 7);
}

/// The core runs code from SRAM2 with ECC, by either address.
#[test]
fn the_core_runs_code_in_sram2_with_ecc() {
    for start in [0x2003_0000, 0x0A03_0000] {
        let mut mcu = chip();
        // movs r1, #42, b to itself.
        set(&mut mcu, start, 0xE7FE_212A);
        mcu.cpu.r[1] = 0;
        mcu.cpu.r[4] = start | 1;
        cycles(&mut mcu, 20).unwrap();
        assert_eq!(mcu.cpu.r[1], 42);
    }
}

/// The GPDMA's reads are checked, and its writes have check bits.
#[test]
fn the_gpdma_reads_and_writes_with_ecc() {
    /// CxTR1 for words with SINC and DINC, and CxTR2 with SWREQ (sections
    /// 17.8.12 and 17.8.13).
    const WORDS: u32 = 0b10 | 1 << 3 | 0b10 << 16 | 1 << 19;
    const SWREQ: u32 = 1 << 9;
    let mut mcu = chip();
    spoil(&mut mcu, M2, WORD_2, [DATA, SINGLE], 0);
    channel(&mut mcu, GPDMA, 0, [WORDS, SWREQ, 4, WORD_2, WORD_5]).unwrap();
    pass(&mut mcu, Time::from_us(50));
    assert_eq!(get(&mut mcu, M2 + ISR), SEDC);
    assert_eq!(load(&mut mcu, WORD_5), DATA);
    assert_eq!(get(&mut mcu, M5 + ISR), 0);
}

/// With the ECC off, the core reads what is there, and writes as to any SRAM.
#[test]
fn without_ecce_nothing_is_checked() {
    for (registers, addr) in MEMORIES {
        let mut mcu = chip();
        spoil(&mut mcu, registers, addr, [DATA, DOUBLE], 0);
        ecc_stop(&mut mcu, registers, 0);
        assert_eq!(load(&mut mcu, addr), DOUBLE);
        mcu.write(addr, Size::Byte, 1).unwrap();
        assert_eq!(load(&mut mcu, addr), 0xAA55_AA01);
        assert_eq!(get(&mut mcu, registers + ISR), 0);
    }
}

/// A system reset keeps the content and its check bits, and a power-on reset
/// neither.
#[test]
fn check_bits_stay_over_a_system_reset() {
    let mut mcu = chip();
    spoil(&mut mcu, M2, WORD_2, [DATA, SINGLE], 0);
    mcu.reset(Reset::Software).unwrap();
    pass(&mut mcu, Time::from_us(100));
    clock(&mut mcu);
    assert_eq!((load(&mut mcu, WORD_2), get(&mut mcu, M2 + ISR)), (DATA, SEDC));
    mcu.reset(Reset::PowerOn).unwrap();
    pass(&mut mcu, Time::from_ms(2));
    clock(&mut mcu);
    // The backup domain's reset erases the backup SRAM.
    assert_eq!(load(&mut mcu, WORD_5), 0);
    mcu.sim.allow(FindingKind::UnwrittenMemory);
    assert_eq!(load(&mut mcu, WORD_2), 0);
    assert_eq!(mcu.sim.findings().len(), 1);
}
