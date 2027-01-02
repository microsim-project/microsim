//! Tests of the STM32F411's watchdogs, CRC and DBGMCU, for what they do not
//! share with those of the other series.

use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::{Stop, Time};
use microsim_core::{Component, ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::testing::boot0_low;

/// RM0383 rev 4 table 1.
const IWDG: u32 = 0x4000_3000;
const WWDG: u32 = 0x4000_2C00;
const CRC: u32 = 0x4002_3000;
/// RM0383 rev 4 section 23.16.
const DBGMCU: u32 = 0xE004_2000;
/// The registers of RCC, RM0383 rev 4 sections 6.3.3, 6.3.9, 6.3.11 and 6.3.18.
const RCC_CR: u32 = 0x4002_3800;
const RCC_CFGR: u32 = 0x4002_3808;
const RCC_AHB1ENR: u32 = 0x4002_3830;
const RCC_APB1ENR: u32 = 0x4002_3840;
const RCC_CSR: u32 = 0x4002_3874;
/// RCC_CSR's RMVF, PINRSTF, IWDGRSTF and WWDGRSTF.
const RMVF: u32 = 1 << 24;
const PINRSTF: u32 = 1 << 26;
const IWDGRSTF: u32 = 1 << 29;
const WWDGRSTF: u32 = 1 << 30;

/// The chip with its core asleep, built with the typical parameters, its reset
/// flags cleared.
fn sleeping(config: Config) -> Standalone {
    let config = config.params(Param::Typical).skip_start_up();
    let mut mcu = boot0_low(config).unwrap();
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    write(&mut mcu, RCC_CSR, RMVF);
    mcu
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Size::Word, value).unwrap();
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Word).unwrap()
}

fn wait(mcu: &mut Standalone, time: Time) {
    let until = mcu.now() + time;
    assert_eq!(mcu.advance_to(until), Ok(Stop::Deadline));
}

/// The flags of the last reset, which RCC_CSR has at bits 31:25.
fn reset_flags(mcu: &mut Standalone) -> u32 {
    read(mcu, RCC_CSR) & 0xFE00_0000
}

fn faulted(peripheral: &str, fault: PeripheralFault) -> Result<(), Fault> {
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = ComponentFault::Peripheral { peripheral: peripheral.into(), fault };
    Err(Fault::Component { component, fault })
}

fn refused(peripheral: &str, what: &'static str) -> Result<(), Fault> {
    faulted(peripheral, PeripheralFault::Unmodelled { what })
}

/// Start the IWDG, and let the LSI start. DS10314 rev 8 table 40: that takes 15
/// µs, and at most 40.
fn iwdg_started() -> Standalone {
    let mut mcu = sleeping(Config::new(device()));
    write(&mut mcu, IWDG, 0xCCCC);
    wait(&mut mcu, Time::from_us(100));
    mcu
}

/// DS10314 rev 8 table 41: tLOCK is 75 to 200 µs with the VCO at 100 MHz and
/// 100 to 300 µs at 432 MHz. PLLRDY rises this chip's tLOCK after PLLON, with
/// the PLL as RCC_PLLCFGR's reset value sets it, at 96 MHz from the HSI (RM0383
/// rev 4 sections 6.3.1 and 6.3.2).
#[test]
fn the_pll_locks_after_the_chips_own_lock_time() {
    const PLLRDY: u32 = 1 << 25;
    let chosen = |lock: &str| Config::new(device()).param("tLOCK", lock);
    for (lock, us) in [("75 us", 75), ("300 us", 300)] {
        let mut mcu = sleeping(chosen(lock).unwrap());
        let on = mcu.now();
        // PLLON, with HSION and HSITRIM as after reset.
        write(&mut mcu, RCC_CR, 0x81 | 1 << 24);
        for (after, ready) in [(us - 1, 0), (us + 1, PLLRDY)] {
            assert_eq!(mcu.advance_to(on + Time::from_us(after)), Ok(Stop::Deadline));
            assert_eq!(read(&mut mcu, RCC_CR) & PLLRDY, ready, "{lock}");
        }
    }
    for lock in ["74 us", "301 us"] {
        let error = chosen(lock).unwrap_err();
        assert!(error.to_string().contains("tLOCK"), "{error}");
    }
}

/// RM0383 rev 4 table 61: at 32 kHz, a divider of 4 and RL at 0xFFF make a
/// timeout of 512 ms. The reset sets IWDGRSTF in RCC_CSR (section 6.3.18), and
/// stops the watchdog that software started.
#[test]
fn the_iwdg_resets_the_chip_after_512_ms() {
    let mut mcu = iwdg_started();
    wait(&mut mcu, Time::from_us(511_800));
    assert_eq!(reset_flags(&mut mcu), 0);
    wait(&mut mcu, Time::from_us(300));
    assert_eq!(reset_flags(&mut mcu), IWDGRSTF | PINRSTF);
    write(&mut mcu, RCC_CSR, RMVF);
    wait(&mut mcu, Time::from_ms(600));
    assert_eq!(reset_flags(&mut mcu), 0);
}

/// RM0383 rev 4 table 61: at 32 kHz, a divider of 32 and RL at 9 make 10 steps
/// of 1 ms. Section 15.3: a reload within them prevents the reset.
#[test]
fn a_reload_of_the_iwdg_prevents_its_reset() {
    let mut mcu = iwdg_started();
    write(&mut mcu, IWDG, 0x5555);
    write(&mut mcu, IWDG + 0x04, 3);
    write(&mut mcu, IWDG + 0x08, 9);
    wait(&mut mcu, Time::from_ms(1));
    for _ in 0..5 {
        write(&mut mcu, IWDG, 0xAAAA);
        wait(&mut mcu, Time::from_us(9_800));
        assert_eq!(reset_flags(&mut mcu), 0);
    }
    wait(&mut mcu, Time::from_us(300));
    assert_eq!(reset_flags(&mut mcu), IWDGRSTF | PINRSTF);
}

/// RM0383 rev 4 section 15.4.4: PVU and RVU are reset as the update "is
/// completed in the VDD voltage domain (takes up to 5 RC 40 kHz cycles)". On an
/// STM32F411RET6 it takes 147 to 171 µs, which is up to 6 periods of its LSI,
/// here of 32 kHz.
#[test]
fn an_update_of_the_iwdg_takes_up_to_6_lsi_periods() {
    let period = Time::from_ns(31_250);
    for (offset, value, flag) in [(0x04, 2, 1), (0x08, 0x10, 2)] {
        let mut mcu = iwdg_started();
        write(&mut mcu, IWDG, 0x5555);
        write(&mut mcu, IWDG + offset, value);
        wait(&mut mcu, period * 5);
        assert_eq!(read(&mut mcu, IWDG + 0x0C), flag);
        wait(&mut mcu, period);
        assert_eq!(read(&mut mcu, IWDG + 0x0C), 0);
        assert_eq!(read(&mut mcu, IWDG + offset), value);
    }
}

/// RM0383 rev 4 section 15.4.4 has PVU and RVU set while an update is under
/// way. On an STM32F411RET6, a write before 0xCCCC in IWDG_KR leaves the flag
/// set for at least 3 ms with the LSI running, and the update completes after
/// the start.
#[test]
fn an_update_of_the_iwdg_before_its_start_waits_for_it() {
    let mut mcu = sleeping(Config::new(device()));
    // LSION.
    write(&mut mcu, RCC_CSR, 1);
    write(&mut mcu, IWDG, 0x5555);
    write(&mut mcu, IWDG + 0x04, 3);
    write(&mut mcu, IWDG + 0x08, 9);
    wait(&mut mcu, Time::from_ms(3));
    assert_eq!(read(&mut mcu, IWDG + 0x0C), 0b11);
    assert_eq!(read(&mut mcu, IWDG + 0x04), 0);
    write(&mut mcu, IWDG, 0xCCCC);
    wait(&mut mcu, Time::from_us(150));
    assert_eq!(read(&mut mcu, IWDG + 0x0C), 0b11);
    wait(&mut mcu, Time::from_us(50));
    assert_eq!(read(&mut mcu, IWDG + 0x0C), 0);
    assert_eq!((read(&mut mcu, IWDG + 0x04), read(&mut mcu, IWDG + 0x08)), (3, 9));
    // Table 61: a divider of 32 and RL at 9 make 10 steps of 1 ms.
    write(&mut mcu, IWDG, 0xAAAA);
    wait(&mut mcu, Time::from_us(9_900));
    assert_eq!(reset_flags(&mut mcu), 0);
    wait(&mut mcu, Time::from_us(300));
    assert_eq!(reset_flags(&mut mcu), IWDGRSTF | PINRSTF);
}

/// RM0383 rev 4 table 62: the IWDG ends at IWDG_SR. IWDG_WINR, at 0x10 on other
/// series, is not there.
#[test]
fn the_iwdg_has_no_window() {
    let mut mcu = iwdg_started();
    let fault = PeripheralFault::NoModel { register: None, offset: 0x10 };
    assert_eq!(mcu.write(IWDG + 0x10, Size::Word, 0xFFF), faulted("IWDG", fault));
}

/// RM0383 rev 4 section 15.3.1: with the hardware watchdog of the option bytes,
/// WDG_SW at 0 (table 9), "the watchdog is automatically enabled at power-on".
#[test]
fn the_hardware_watchdog_runs_from_power_on() {
    let mut mcu = sleeping(Config::new(device()).option("WDG_SW", 0));
    wait(&mut mcu, Time::from_ms(500));
    assert_eq!(reset_flags(&mut mcu), 0);
    wait(&mut mcu, Time::from_ms(20));
    assert_eq!(reset_flags(&mut mcu), IWDGRSTF | PINRSTF);
}

/// ES0287 rev 6 sections 2.7.3 and 2.7.4: "at APB clock frequency lower than
/// twice the IWDG clock frequency, the hardware never clears that flag", RVU or
/// PVU. PCLK1 is 62.5 kHz with HPRE at 16 and PPRE1 at 16, and 125 kHz with
/// PPRE1 at 8 (section 6.3.3), and twice the LSI's frequency 64 kHz.
#[test]
fn an_update_of_the_iwdg_with_a_slow_apb_is_a_finding() {
    for (ppre1, slow) in [(0b110, false), (0b111, true)] {
        let mut mcu = iwdg_started();
        write(&mut mcu, RCC_CFGR, 0b1011 << 4 | ppre1 << 10);
        write(&mut mcu, IWDG, 0x5555);
        let found = match mcu.write(IWDG + 0x08, Size::Word, 0x100) {
            Ok(()) => false,
            Err(Fault::Component { fault: ComponentFault::Finding { kind, .. }, .. }) => {
                kind == FindingKind::Erratum
            }
            Err(fault) => panic!("{fault}"),
        };
        assert_eq!(found, slow, "PPRE1 {ppre1:#b}");
    }
}

/// The chip with the WWDG started at T = 0x7F, with `cfr` in WWDG_CFR.
fn wwdg_started(cfr: u32) -> Standalone {
    let mut mcu = sleeping(Config::new(device()));
    write(&mut mcu, RCC_APB1ENR, 1 << 11);
    write(&mut mcu, WWDG + 0x04, cfr);
    write(&mut mcu, WWDG, 0xFF);
    mcu
}

/// RM0383 rev 4 section 16.4: the timeout is tPCLK1 × 4096 × 2^WDGTB times one
/// more than T[5:0], so 16.384 ms at 16 MHz with WDGTB at 0 and T[5:0] at 0x3F.
/// The reset sets WWDGRSTF (section 6.3.18).
#[test]
fn the_wwdg_resets_the_chip_after_64_steps_of_4096_cycles_of_pclk1() {
    let mut mcu = wwdg_started(0x7F);
    wait(&mut mcu, Time::from_us(16_383));
    assert_eq!(reset_flags(&mut mcu), 0);
    wait(&mut mcu, Time::from_us(2));
    assert_eq!(reset_flags(&mut mcu), WWDGRSTF | PINRSTF);
}

/// RM0383 rev 4 section 16.6.2: WDGTB is bits 8:7 of WWDG_CFR, and 11 divides
/// by
/// 8. Bits 31:10 are reserved.
#[test]
fn wdgtb_is_two_bits_of_wwdg_cfr() {
    let mut mcu = wwdg_started(0b11 << 7 | 0x7F);
    // A step is 8 × 4096 cycles of 62.5 ns.
    wait(&mut mcu, Time::from_us(2_048 * 10 + 1));
    assert_eq!(read(&mut mcu, WWDG), 0xFF - 10);
    let written = mcu.write(WWDG + 0x04, Size::Word, 1 << 11 | 0x7F);
    assert_eq!(written, refused("WWDG", "a reserved bit of WWDG_CFR"));
}

/// RM0383 rev 4 section 16.3: "When the downcounter reaches the value 0x40, an
/// EWI interrupt is generated", if EWI, bit 9 of WWDG_CFR, is set. Table 37: it
/// is the vector 0. Section 6.2: PCLK1 is HCLK divided by PPRE1, here 2.
#[test]
fn the_early_wake_up_requests_vector_0_on_pclk1() {
    let mut mcu = sleeping(Config::new(device()));
    write(&mut mcu, RCC_CFGR, 0b100 << 10);
    write(&mut mcu, RCC_APB1ENR, 1 << 11);
    write(&mut mcu, WWDG + 0x04, 1 << 9 | 0x7F);
    write(&mut mcu, WWDG, 0xFF);
    // 63 steps of 4096 cycles of 125 ns.
    wait(&mut mcu, Time::from_us(63 * 512 - 1));
    assert_eq!(mcu.chip.io.interrupts(mcu.cycles()).low(), 0);
    wait(&mut mcu, Time::from_us(2));
    assert_eq!(read(&mut mcu, WWDG + 0x08), 1);
    assert_eq!(mcu.chip.io.interrupts(mcu.cycles()).low(), 1);
}

/// The chip with the CRC clocked, by CRCEN in RCC_AHB1ENR (RM0383 rev 4 section
/// 6.3.9).
fn crc_clocked() -> Standalone {
    let mut mcu = sleeping(Config::new(device()));
    write(&mut mcu, RCC_AHB1ENR, 1 << 12);
    mcu
}

/// RM0383 rev 4 sections 4.2 and 4.4.1: "Uses CRC-32 polynomial: 0x4C11DB7",
/// from 0xFFFF_FFFF. The values are those of the CRC that catalogues call
/// CRC-32/MPEG-2.
#[test]
fn the_crc_is_of_the_ethernet_polynomial_from_all_ones() {
    let mut mcu = crc_clocked();
    assert_eq!(read(&mut mcu, CRC), 0xFFFF_FFFF);
    for (word, crc) in [(0x1234_5678, 0xDF8A_8A2B), (0x9ABC_DEF0, 0x7D24_A31B)] {
        write(&mut mcu, CRC, word);
        wait(&mut mcu, Time::from_us(1));
        assert_eq!(read(&mut mcu, CRC), crc);
    }
}

/// RM0383 rev 4 section 4.4.3: RESET "sets the data register to 0xFFFF FFFF",
/// and section 4.4.2: CRC_IDR "is not affected by CRC resets".
#[test]
fn the_reset_of_the_crc_leaves_idr() {
    let mut mcu = crc_clocked();
    write(&mut mcu, CRC, 1);
    write(&mut mcu, CRC + 0x04, 0xA5);
    write(&mut mcu, CRC + 0x08, 1);
    assert_eq!(read(&mut mcu, CRC), 0xFFFF_FFFF);
    assert_eq!(read(&mut mcu, CRC + 0x04), 0xA5);
    assert_eq!(read(&mut mcu, CRC + 0x08), 0);
}

/// RM0383 rev 4 section 4.4: the registers "have to be accessed by words (32
/// bits)", CRC_IDR has 8 bits and CRC_CR one, and there are no others.
#[test]
fn what_the_crc_does_not_take_is_refused() {
    let mut mcu = crc_clocked();
    let narrow = refused("CRC", "an access to the CRC narrower than a word");
    assert_eq!(mcu.write(CRC, Size::Byte, 1), narrow);
    let reserved = refused("CRC", "a reserved bit of CRC_IDR");
    assert_eq!(mcu.write(CRC + 0x04, Size::Word, 0x100), reserved);
    let reserved = refused("CRC", "a reserved bit of CRC_CR");
    assert_eq!(mcu.write(CRC + 0x08, Size::Word, 1 << 3), reserved);
    let fault = PeripheralFault::NoModel { register: None, offset: 0x14 };
    assert_eq!(mcu.write(CRC + 0x14, Size::Word, 1), faulted("CRC", fault));
}

/// RM0383 rev 4 section 4.2: "CRC computation done in 4 AHB clock cycles
/// (HCLK)". Nothing outside the core can wait for it.
#[test]
fn a_computation_of_the_crc_takes_4_cycles() {
    for (cycles, done) in [(3, false), (4, true)] {
        let mut mcu = crc_clocked();
        write(&mut mcu, CRC, 0x1234_5678);
        wait(&mut mcu, Time::from_ps(62_500) * cycles);
        assert_eq!(mcu.read(CRC, Size::Word).is_ok(), done, "{cycles} cycles");
    }
}

/// RM0383 rev 4 section 23.6.1: DEV_ID is 0x431, and REV_ID 0x1000, "Revision
/// A", as in ES0287 rev 6 table 2. The
/// manual leaves bits 15:12 open, which ST's SVD has as 0b0110. The SVD has
/// DEV_ID as 0x411.
// TODO: read on hardware.
#[test]
fn idcode_gives_the_device_and_its_revision() {
    let mut mcu = sleeping(Config::new(device()));
    assert_eq!(read(&mut mcu, DBGMCU), 0x1000_6431);
    write(&mut mcu, DBGMCU, 0);
    assert_eq!(read(&mut mcu, DBGMCU), 0x1000_6431);
}

/// Firmware reads DBGMCU_IDCODE through the core's private peripheral bus:
/// RM0383 rev 4 section 23.16.3, "it is still possible for the user software to
/// write to these registers".
#[test]
fn firmware_reaches_dbgmcu() {
    let mut mcu = boot0_low(Config::new(device()).skip_start_up()).unwrap();
    let elf = thumb_asm!(
        "
            .syntax unified
            .cpu cortex-m4
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0xE0042000
            ldr r1, [r0]
            movs r2, #1
            str r2, [r0, #8]
            ldr r3, [r0, #8]
            b .
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.reg(1), mcu.cpu.reg(3)), (0x1000_6431, 1));
}

/// RM0383 rev 4 sections 23.16.3 to 23.16.5: the bits that DBGMCU_CR,
/// DBGMCU_APB1_FZ and DBGMCU_APB2_FZ have, but for TRACE_IOEN. They are reset
/// "by the PORESET (and not the system reset)", such as the IWDG's.
#[test]
fn a_system_reset_leaves_the_settings_of_dbgmcu() {
    let settings = [(0x04, 0xC7), (0x08, 0x00E0_1C0F), (0x0C, 0x0007_0001)];
    let mut mcu = iwdg_started();
    for (offset, value) in settings {
        assert_eq!(read(&mut mcu, DBGMCU + offset), 0);
        write(&mut mcu, DBGMCU + offset, value);
    }
    wait(&mut mcu, Time::from_ms(520));
    assert_eq!(reset_flags(&mut mcu), IWDGRSTF | PINRSTF);
    for (offset, value) in settings {
        assert_eq!(read(&mut mcu, DBGMCU + offset), value);
    }
}

/// RM0383 rev 4 sections 23.16.3 to 23.16.5: "Only 32-bit access supported".
/// The trace port has no model.
#[test]
fn what_dbgmcu_does_not_take_is_refused() {
    let mut mcu = sleeping(Config::new(device()));
    for (offset, bit, what) in [
        (0x04, 5, "the trace port's pins, with DBGMCU_CR's TRACE_IOEN"),
        (0x04, 3, "a reserved bit of DBGMCU_CR"),
        (0x08, 4, "a reserved bit of DBGMCU_APB1_FZ"),
        (0x0C, 1, "a reserved bit of DBGMCU_APB2_FZ"),
    ] {
        let written = mcu.write(DBGMCU + offset, Size::Word, 1 << bit);
        assert_eq!(written, refused("DBGMCU", what));
    }
    let what = "an access to DBGMCU narrower than a word";
    assert_eq!(mcu.write(DBGMCU + 4, Size::Half, 1), refused("DBGMCU", what));
}
