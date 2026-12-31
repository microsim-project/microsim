//! Tests of what a tamper erases and blocks.

use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::stm32u545::{Config, device};
use crate::{Param, otfdec};

const SRAM1: u32 = 0x2000_1000;
/// The first and the last word of SRAM2, in its two pages.
const SRAM2S: [u32; 2] = [0x2003_0000, 0x2003_FFFC];
const BKPSRAM: u32 = 0x4003_6400;
const RCC: u32 = 0x4602_0C00;
/// RAMCFG_M2ISR and RAMCFG_M5ISR, RM0456 rev 7 section 6.6.3.
const M2ISR: u32 = 0x4002_6048;
const M5ISR: u32 = 0x4002_6108;
const SRAMBUSY: u32 = 1 << 8;

const BLOCKED: &str = "an access to SRAM2 or the backup SRAM while TAMP blocks it, for a tamper \
                       flag or TAMP_CR2's BKBLOCK";
const ERASED: &str = "an access to an SRAM while it is erased, which takes until the erase is over";

/// Loads r1 from the address in r0, and stores it there, over and over. With
/// r3, goes to the code there.
const FIRMWARE: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r1, [r0]
        str r1, [r0]
        cmp r3, #0
        beq main
        bx r3
    "
);

/// The chip with DBP set, the clocks of RAMCFG, the backup SRAM and the
/// cryptographic peripherals on, and a word in each memory and backup register.
/// Its core accesses SRAM1.
fn chip() -> Standalone {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(FIRMWARE, EM_ARM).unwrap()).unwrap();
    mcu.cpu.r[0] = SRAM1;
    enable(&mut mcu);
    // RAMCFGEN, BKPSRAMEN, OTFDEC1EN, PKAEN, SAESEN, AESEN, HASHEN and RNGEN.
    for (offset, bits) in [(0x88, 1 << 17 | 1 << 28), (0x8C, 0b1_1111 << 16 | 1 << 23)] {
        let old = mcu.read(RCC + offset, Size::Word).unwrap();
        mcu.write(RCC + offset, Size::Word, old | bits).unwrap();
    }
    for addr in SRAM2S.into_iter().chain([SRAM1, BKPSRAM]) {
        mcu.write(addr, Size::Word, 0xCAFE_0000 | addr & 0xFFFF).unwrap();
    }
    for offset in backup() {
        write(&mut mcu, offset, offset).unwrap();
    }
    mcu
}

/// Whether what [`chip`] wrote is still there: the backup registers, SRAM2 and
/// the backup SRAM.
fn kept(mcu: &mut Standalone) -> [bool; 3] {
    let is_kept = |mcu: &mut Standalone, addr| {
        let value = mcu.read(addr, Size::Word).unwrap();
        assert!([0, 0xCAFE_0000 | addr & 0xFFFF].contains(&value));
        value != 0
    };
    let registers = backup().map(|offset| read(mcu, offset).unwrap() != 0).collect::<Vec<_>>();
    assert!(registers.iter().all(|&kept| kept == registers[0]));
    let sram2 = SRAM2S.map(|addr| is_kept(mcu, addr));
    assert_eq!(sram2[0], sram2[1]);
    [registers[0], sram2[0], is_kept(mcu, BKPSRAM)]
}

fn cycles(mcu: &mut Standalone, cycles: u64) -> Result<(), Fault> {
    let time = mcu.time_of_cycle(mcu.cycles() + cycles);
    mcu.advance_to(time).map(|stop| assert_eq!(stop, Stop::Deadline))
}

/// Have the firmware access `addr`, and then SRAM1 again.
fn access(mcu: &mut Standalone, addr: u32) -> Result<(), Fault> {
    mcu.cpu.r[0] = addr;
    let result = cycles(mcu, 40);
    mcu.cpu.r[0] = SRAM1;
    result
}

/// The core's access stopped by a guard, with `what`.
fn stopped(what: &'static str) -> Result<(), Fault> {
    Err(Fault::Component {
        component: Component { reference: "U1".into(), value: Some(PART.into()) },
        fault: ComponentFault::Unmodelled { what },
    })
}

/// RM0456 rev 7 table 644 and section 64.7.2: BKERASE "reset the backup
/// registers and device secrets", of which the backup SRAM is one with ERCFG0.
/// "This bit is always read as 0."
#[test]
fn bkerase_erases_the_memories() {
    for (ercfgr, expected) in [(0, [false, false, true]), (ERCFG0, [false; 3])] {
        let mut mcu = chip();
        write(&mut mcu, reg::ERCFGR, ercfgr).unwrap();
        assert_eq!(kept(&mut mcu), [true; 3]);
        write(&mut mcu, reg::CR2, BKERASE).unwrap();
        assert_eq!(read(&mut mcu, reg::CR2), Ok(0));
        cycles(&mut mcu, 4).unwrap();
        assert_eq!(kept(&mut mcu), expected);
        assert_eq!(read(&mut mcu, reg::SR), Ok(0));
        // The backup registers take writes again.
        write(&mut mcu, reg::BKP0R, 5).unwrap();
        assert_eq!(read(&mut mcu, reg::BKP0R), Ok(5));
    }
}

/// RM0456 rev 7 section 6.3.5: "The total duration of each SRAM erase is N AHB
/// clock cycles, where N is the size of the SRAM in 32-bit words." SRAMBUSY is
/// set meanwhile, "due to [...] tamper detection" too (section 6.6.3), and
/// table 644: "The device secrets access is blocked when erase is ongoing."
#[test]
fn an_erase_takes_a_cycle_for_each_word() {
    for (isr, memory, words) in [(M2ISR, SRAM2S[1], 16_384), (M5ISR, BKPSRAM, 512)] {
        let mut mcu = chip();
        write(&mut mcu, reg::ERCFGR, ERCFG0).unwrap();
        assert_eq!(mcu.read(isr, Size::Word), Ok(0));
        let start = mcu.cycles();
        write(&mut mcu, reg::CR2, BKERASE).unwrap();
        // The core stops at whole instructions.
        while mcu.read(isr, Size::Word).unwrap() == SRAMBUSY {
            cycles(&mut mcu, 1).unwrap();
        }
        let took = mcu.cycles() - start;
        assert!((words..words + 8).contains(&took), "{took}");
        cycles(&mut mcu, 1).unwrap();
        access(&mut mcu, memory).unwrap();

        write(&mut mcu, reg::CR2, BKERASE).unwrap();
        cycles(&mut mcu, words - 100).unwrap();
        assert_eq!(access(&mut mcu, memory), stopped(ERASED));
    }
}

/// RM0456 rev 7 section 64.4.10: "The device secrets access is possible only
/// when BKBLOCK = 0 and no tamper flag is set." SRAM2 is one, and the backup
/// SRAM only with ERCFG0. They keep their content.
#[test]
fn bkblock_blocks_the_memories() {
    let mut mcu = chip();
    write(&mut mcu, reg::CR2, BKBLOCK).unwrap();
    assert_eq!(read(&mut mcu, reg::CR2), Ok(BKBLOCK));
    access(&mut mcu, BKPSRAM).unwrap();
    assert_eq!(kept(&mut mcu), [false, true, true]);
    write(&mut mcu, reg::BKP0R, 5).unwrap();
    write(&mut mcu, reg::CR2, 0).unwrap();
    assert_eq!(kept(&mut mcu), [true; 3]);
    assert_eq!(read(&mut mcu, reg::BKP0R), Ok(reg::BKP0R));
    for addr in SRAM2S {
        access(&mut mcu, addr).unwrap();
        write(&mut mcu, reg::CR2, BKBLOCK).unwrap();
        assert_eq!(access(&mut mcu, addr), stopped(BLOCKED));
        mcu = chip();
    }
    write(&mut mcu, reg::ERCFGR, ERCFG0).unwrap();
    write(&mut mcu, reg::CR2, BKBLOCK).unwrap();
    assert_eq!(access(&mut mcu, BKPSRAM), stopped(BLOCKED));
}

/// The core cannot run code in a blocked SRAM either.
#[test]
fn a_blocked_sram_runs_no_code() {
    // B to itself.
    let run = |blocks: bool| {
        let mut mcu = chip();
        mcu.write(SRAM2S[0], Size::Half, 0xE7FE).unwrap();
        write(&mut mcu, reg::CR2, if blocks { BKBLOCK } else { 0 }).unwrap();
        mcu.cpu.r[3] = SRAM2S[0] | 1;
        cycles(&mut mcu, 40)
    };
    assert_eq!(run(false), Ok(()));
    let Err(Fault::Component { fault, .. }) = run(true) else { panic!("it ran") };
    assert_eq!(fault, ComponentFault::Undefined { what: BLOCKED });
}

/// A block holds over a system reset, which does not affect TAMP, and ends with
/// the backup domain's reset, or that at power-on.
///
/// RM0456 rev 7 sections 64.7.2 and 64.7.12.
#[test]
fn a_block_holds_until_the_backup_domains_reset() {
    let mut mcu = chip();
    write(&mut mcu, reg::CR2, BKBLOCK).unwrap();
    mcu.reset(Reset::External).unwrap();
    mcu.cpu.r[0] = SRAM1;
    cycles(&mut mcu, 10).unwrap();
    assert_eq!(access(&mut mcu, SRAM2S[0]), stopped(BLOCKED));
    for reset in [Reset::PowerOn, Reset::External] {
        let mut mcu = chip();
        write(&mut mcu, reg::CR2, BKBLOCK).unwrap();
        cycles(&mut mcu, 10).unwrap();
        if reset == Reset::PowerOn {
            mcu.reset(reset).unwrap();
            mcu.cpu.r[0] = SRAM1;
        } else {
            mcu.write(BDCR, Size::Word, BDRST).unwrap();
        }
        cycles(&mut mcu, 10).unwrap();
        access(&mut mcu, SRAM2S[0]).unwrap();
    }
}

/// The lines and the driver of a tamper by TAMP_IN2, PA0, with TAMP2NOER as
/// `noer`.
fn tampered(noer: u32) -> Standalone {
    let mut mcu = chip();
    let part = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(part, mcu.rails);
    let net = mcu.pad("PA0").unwrap();
    let pa0 = mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    mcu.drive(pa0, Drive::Low);
    write(&mut mcu, reg::SECCFGR, BHKLOCK).unwrap();
    write(&mut mcu, reg::CR2, noer).unwrap();
    write(&mut mcu, reg::CR1, 1 << 1).unwrap();
    cycles(&mut mcu, 4).unwrap();
    mcu.drive(pa0, Drive::High);
    cycles(&mut mcu, 4).unwrap();
    assert_eq!(read(&mut mcu, reg::SR), Ok(1 << 1));
    mcu
}

/// RM0456 rev 7 section 64.4.10: in confirmed mode, a tamper erases the device
/// secrets, and in potential mode, access to them is "blocked as soon as the
/// tamper detection flag is set in potential mode, until this flag is cleared".
/// Section 64.4.8: BHKLOCK "is cleared by hardware following a tamper event".
#[test]
fn a_tamper_erases_the_secrets_or_blocks_them() {
    let mut mcu = tampered(1 << 1);
    assert_eq!(read(&mut mcu, reg::BKP31R), Ok(0));
    assert_eq!(access(&mut mcu, SRAM2S[0]), stopped(BLOCKED));
    let mut mcu = tampered(1 << 1);
    write(&mut mcu, reg::SCR, 1 << 1).unwrap();
    access(&mut mcu, SRAM2S[0]).unwrap();
    assert_eq!(read(&mut mcu, reg::SECCFGR), Ok(BHKLOCK));
    assert_eq!(read(&mut mcu, reg::BKP31R), Ok(reg::BKP31R));
    assert_eq!(mcu.read(SRAM2S[1], Size::Word), Ok(0xCAFE_FFFC));

    let mut mcu = tampered(0);
    write(&mut mcu, reg::BKP0R, 5).unwrap();
    cycles(&mut mcu, 20_000).unwrap();
    assert_eq!(access(&mut mcu, SRAM2S[0]), stopped(BLOCKED), "the flag is still set");
    let mut mcu = tampered(0);
    cycles(&mut mcu, 20_000).unwrap();
    write(&mut mcu, reg::SCR, 1 << 1).unwrap();
    access(&mut mcu, SRAM2S[0]).unwrap();
    assert_eq!(read(&mut mcu, reg::SECCFGR), Ok(0));
    assert_eq!(kept(&mut mcu), [false, false, true]);
}

/// The mode of a tamper counts as its flag rises. No document says what a
/// change does while it is set.
#[test]
fn the_mode_of_a_flagged_tamper_may_not_change() {
    let what = "a change of TAMPxNOER or ITAMPxNOER while the tamper's flag is set";
    let mut mcu = tampered(1 << 1);
    write(&mut mcu, reg::CR2, 0b11).unwrap();
    write(&mut mcu, reg::CR3, 1 << 4).unwrap();
    assert_eq!(write(&mut mcu, reg::CR2, 0b01), refusal(what));
}

/// RM0456 rev 7 table 644: a confirmed and a potential tamper both reset the
/// SAES, the AES, the HASH and the PKA. Section 3.7.3: the PKA is "not usable"
/// until the flags are cleared. Section 64.4.2: the "hardware buses to SAES are
/// blocked".
#[test]
fn a_tamper_resets_the_cryptographic_peripherals() {
    const AES: u32 = 0x420C_0000;
    const HASH: u32 = 0x420C_0400;
    const SAES: u32 = 0x420C_0C00;
    const PKA: u32 = 0x420C_2000;
    /// Their interrupt enable registers with a value, and the PKA's control
    /// register with an interrupt enable.
    const ENABLES: [(u32, u32); 4] =
        [(AES + 0x300, 1), (SAES + 0x300, 1), (HASH + 0x20, 1), (PKA, 1 << 17)];
    const RAM: u32 = PKA + 0x400;
    for cr2 in [BKERASE, BKBLOCK] {
        let mut mcu = chip();
        cycles(&mut mcu, 1_000).unwrap();
        for (addr, value) in ENABLES.into_iter().chain([(RAM, 7)]) {
            mcu.write(addr, Size::Word, value).unwrap();
            assert_eq!(mcu.read(addr, Size::Word), Ok(value));
        }
        write(&mut mcu, reg::CR2, cr2).unwrap();
        cycles(&mut mcu, 4).unwrap();
        for (addr, _) in ENABLES {
            assert_eq!(mcu.read(addr, Size::Word), Ok(0), "{addr:#X}");
        }
        let what = "the use of the PKA while TAMP blocks or erases the device secrets";
        assert_eq!(mcu.read(RAM, Size::Word), rcc::refusal_of("PKA", what));
        assert_eq!(mcu.write(RAM, Size::Word, 1), rcc::refusal_of("PKA", what));
        assert_eq!(mcu.write(PKA, Size::Word, 1), rcc::refusal_of("PKA", what));
        let what = "a hardware key in the SAES (SAES_CR KEYSEL) while TAMP blocks or erases the \
                    device secrets";
        assert_eq!(mcu.write(SAES, Size::Word, 1 << 28), rcc::refusal_of("SAES", what));
        cycles(&mut mcu, 20_000).unwrap();
        write(&mut mcu, reg::CR2, 0).unwrap();
        assert_eq!(mcu.read(RAM, Size::Word), Ok(0));
        mcu.write(PKA, Size::Word, 1).unwrap();
        mcu.write(SAES, Size::Word, 1 << 28).unwrap();
    }
    // They work while BKBLOCK is set, and a write that leaves it so is no
    // event.
    let mut mcu = chip();
    write(&mut mcu, reg::CR2, BKBLOCK).unwrap();
    cycles(&mut mcu, 4).unwrap();
    mcu.write(ENABLES[2].0, Size::Word, 1).unwrap();
    write(&mut mcu, reg::CR2, BKBLOCK).unwrap();
    cycles(&mut mcu, 4).unwrap();
    assert_eq!(mcu.read(ENABLES[2].0, Size::Word), Ok(1));
}

/// RM0456 rev 7 table 644: a confirmed tamper erases the OTFDEC's "keys and CRC
/// registers", and a potential one does not.
#[test]
fn a_confirmed_tamper_erases_the_keys_of_the_otfdec() {
    const OTFDEC1: u32 = 0x420C_5000;
    let config = OTFDEC1 + otfdec::reg::R1CFGR;
    for (cr2, is_kept) in [(BKBLOCK, true), (BKERASE, false)] {
        let mut mcu = chip();
        for word in 0..4 {
            let key = config + otfdec::reg::KEYR0 + 4 * word;
            mcu.write(key, Size::Word, 0x0102_0304 * (word + 1)).unwrap();
        }
        let keyed = mcu.read(config, Size::Word).unwrap();
        assert_ne!(keyed & otfdec::KEYCRC, 0);
        write(&mut mcu, reg::CR2, cr2).unwrap();
        let crc = mcu.read(config, Size::Word).unwrap() & otfdec::KEYCRC;
        assert_eq!(crc, if is_kept { keyed & otfdec::KEYCRC } else { 0 });
    }
}
