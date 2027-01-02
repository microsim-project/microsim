//! Tests of SYSCFG on the STM32F411xE, on a whole chip whose registers the test
//! reads and writes, as a debugger would: RM0383 rev 4 chapter 7.

use microsim_core::{ComponentFault, Fault};
use microsim_loader::Segment;

use super::*;
use crate::stm32f411::{Config, Standalone, device};
use crate::testing::boot0_low;

const SYSCFG: u32 = 0x4001_3800;
const EXTI: u32 = 0x4001_3C00;
const GPIOC_PUPDR: u32 = 0x4002_080C;
const RCC_APB2RSTR: u32 = 0x4002_3824;
const RCC_AHB1ENR: u32 = 0x4002_3830;
const RCC_APB2ENR: u32 = 0x4002_3844;
/// SYSCFGEN in RCC_APB2ENR and SYSCFGRST in RCC_APB2RSTR.
const SYSCFG_BIT: u32 = 1 << 14;

fn without_clock() -> Standalone {
    boot0_low(Config::new(device()).skip_start_up()).unwrap()
}

/// A chip with SYSCFG clocked.
fn chip() -> Standalone {
    let mut mcu = without_clock();
    mcu.write(RCC_APB2ENR, Size::Word, SYSCFG_BIT).unwrap();
    mcu
}

fn write(mcu: &mut Standalone, offset: u32, value: u32) -> Result<(), PeripheralFault> {
    mcu.write(SYSCFG + offset, Size::Word, value).map_err(of_syscfg)
}

fn read(mcu: &mut Standalone, offset: u32) -> u32 {
    mcu.read(SYSCFG + offset, Size::Word).unwrap()
}

/// The fault of SYSCFG in `fault`.
#[track_caller]
fn of_syscfg(fault: Fault) -> PeripheralFault {
    match fault {
        Fault::Component { fault: ComponentFault::Peripheral { peripheral, fault }, .. }
            if peripheral == "SYSCFG" =>
        {
            fault
        }
        other => panic!("not SYSCFG's: {other}"),
    }
}

/// Section 7.2.1: MEM_MODE is that of the BOOT pins, here the main flash.
/// Sections 7.2.2 to 7.2.7: the others reset to 0.
#[test]
fn the_registers_reset_to_0() {
    let mut mcu = chip();
    for offset in [0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x20] {
        assert_eq!(read(&mut mcu, offset), 0, "{offset:#04x}");
    }
}

/// Table 22: nothing is between SYSCFG_EXTICR4 at 0x14 and SYSCFG_CMPCR at
/// 0x20.
#[test]
fn an_offset_without_a_register_is_refused() {
    let fault = PeripheralFault::NoModel { register: None, offset: 0x18 };
    assert_eq!(write(&mut chip(), 0x18, 0), Err(fault));
}

/// Section 6.3.12 gates SYSCFG with SYSCFGEN.
#[test]
fn syscfg_without_its_clock_is_refused() {
    let what = "SYSCFG with its clock disabled in RCC_APB2ENR";
    assert_eq!(write(&mut without_clock(), 0x08, 0), refused(what));
}

/// The manual does not say which accesses SYSCFG takes. On an STM32F411RET6, a
/// byte or a half-word written to SYSCFG_EXTICR1 changes nothing else.
#[test]
fn a_narrow_write_changes_only_its_own_bytes() {
    let mut mcu = chip();
    for (at, size, value, word) in [
        (0x08, Size::Half, 0x0012, 0x0012),
        (0x08, Size::Byte, 0x21, 0x0021),
        (0x09, Size::Byte, 0x43, 0x4321),
        (0x08, Size::Byte, 0x00, 0x4300),
        (0x0A, Size::Half, 0x0000, 0x4300),
    ] {
        mcu.write(SYSCFG + at, size, value).unwrap();
        assert_eq!(read(&mut mcu, 0x08), word, "{at:#x}, {size:?}");
    }
    assert_eq!(mcu.read(SYSCFG + 0x09, Size::Byte), Ok(0x43));
    assert_eq!(mcu.read(SYSCFG + 0x08, Size::Half), Ok(0x4300));
}

/// Section 7.2.7: CMP_PD enables the compensation cell, and READY says that it
/// is ready. No document says when. An STM32F411RET6 takes 8.4 to 9.1 µs.
#[test]
fn the_compensation_cell_is_ready_9_us_after_cmp_pd() {
    let mut mcu = chip();
    // The initial SP and PC, and a loop.
    let words = [0x2000_1000, 0x0800_0009, 0xE7FE_E7FE_u32];
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    for _ in 0..2 {
        write(&mut mcu, 0x20, 1).unwrap();
        let start = mcu.now();
        mcu.advance_to(start + Time::from_ns(8_400)).unwrap();
        assert_eq!(read(&mut mcu, 0x20), 1);
        write(&mut mcu, 0x20, 1).unwrap();
        mcu.advance_to(start + Time::from_ns(9_100)).unwrap();
        assert_eq!(read(&mut mcu, 0x20), 0x101);
        write(&mut mcu, 0x20, 0x100).unwrap();
        assert_eq!(read(&mut mcu, 0x20), 0, "READY is read-only");
    }
    assert_eq!(write(&mut mcu, 0x20, 2), refused("setting a reserved bit of SYSCFG"));
}

/// Section 7.1: the cell "can be used only when the supply voltage ranges from
/// 2.4 to 3.6 V".
#[test]
fn the_compensation_cell_below_2_4_v_is_a_fault() {
    for (volts, works) in [(2.3, false), (2.4, true)] {
        let mut mcu = without_clock();
        mcu.volts_set(volts);
        mcu.write(RCC_APB2ENR, Size::Word, SYSCFG_BIT).unwrap();
        assert_eq!(write(&mut mcu, 0x20, 1).is_ok(), works, "{volts} V");
    }
}

/// Sections 7.2.3 to 7.2.6: 0000 to 0100 select PA to PE and 0111 selects PH.
/// 0101 and 0110 are reserved, and the values from 1000 are not listed.
#[test]
fn a_port_value_selects_ports_a_to_e_or_h() {
    let ports: String = (0..16).map(|value| port(value, 0).unwrap_or('-')).collect();
    assert_eq!(ports, "ABCDE--H--------");
}

/// Sections 7.2.3 to 7.2.6: four lines in each register, and bits 31:16
/// reserved.
#[test]
fn exticr_keeps_the_port_of_each_line() {
    let mut mcu = chip();
    for (offset, value) in [(0x08, 0x0721), (0x0C, 0x4321), (0x10, 0x0004), (0x14, 0x0020)] {
        write(&mut mcu, offset, value).unwrap();
        assert_eq!(read(&mut mcu, offset), value);
    }
    let reserved = refused("a reserved value of SYSCFG_EXTICRx");
    assert_eq!(write(&mut mcu, 0x08, 0x5000), reserved);
    assert_eq!(write(&mut mcu, 0x14, 0x0008), reserved);
    let bit = refused("setting a reserved bit of SYSCFG_EXTICRx");
    assert_eq!(write(&mut mcu, 0x08, 1 << 16), bit);
    assert_eq!(read(&mut mcu, 0x08), 0x0721, "a refused write changes nothing");
}

/// Section 6.3.8: SYSCFGRST resets SYSCFG.
#[test]
fn syscfgrst_puts_the_lines_back_on_port_a() {
    let mut mcu = chip();
    write(&mut mcu, 0x14, 0x0020).unwrap();
    mcu.write(RCC_APB2RSTR, Size::Word, SYSCFG_BIT).unwrap();
    mcu.write(RCC_APB2RSTR, Size::Word, 0).unwrap();
    assert_eq!(read(&mut mcu, 0x14), 0);
}

/// The manual does not say whether moving a line is an edge.
#[test]
fn a_line_that_exti_watches_may_not_move() {
    let mut mcu = chip();
    write(&mut mcu, 0x14, 0x0020).unwrap();
    // PC13 with its pull-up, so that it does not float.
    mcu.write(RCC_AHB1ENR, Size::Word, 1 << 2).unwrap();
    mcu.write(GPIOC_PUPDR, Size::Word, 0b01 << 26).unwrap();
    mcu.write(EXTI, Size::Word, 1 << 13).unwrap();
    mcu.write(EXTI + 0x0C, Size::Word, 1 << 13).unwrap();
    let what =
        "moving an unmasked EXTI line with an edge selected to another port (SYSCFG_EXTICRx)";
    assert_eq!(write(&mut mcu, 0x14, 0), refused(what));
    assert_eq!(write(&mut mcu, 0x14, 0x1121), Ok(()), "lines 12, 14 and 15 move");
}

/// Table 3 and section 7.2.1: MEM_MODE 11 has address 0 show the 128 KB of the
/// SRAM, and 00 the main flash. Each is at its own address too.
#[test]
fn mem_mode_shows_the_sram_or_the_flash_at_address_0() {
    const FLASH: u32 = 0x0800_0000;
    const SRAM: u32 = 0x2000_0000;
    let mut mcu = chip();
    mcu.load(&[Segment { addr: FLASH, data: 0x1234_5678_u32.to_le_bytes().to_vec() }]).unwrap();
    // movs r0, #42; b .
    mcu.write(SRAM, Size::Word, 0xE7FE_202A).unwrap();
    let word = |mcu: &mut Standalone, at| mcu.read(at, Size::Word).unwrap();
    assert_eq!((read(&mut mcu, 0x00), word(&mut mcu, 0)), (0b00, 0x1234_5678));
    write(&mut mcu, 0x00, 0b11).unwrap();
    assert_eq!((read(&mut mcu, 0x00), word(&mut mcu, 0)), (0b11, 0xE7FE_202A));
    assert_eq!((word(&mut mcu, FLASH), word(&mut mcu, SRAM)), (0x1234_5678, 0xE7FE_202A));
    mcu.write(0x1_FFFC, Size::Word, 7).unwrap();
    assert_eq!(word(&mut mcu, SRAM + 0x1_FFFC), 7);
    assert!(mcu.read(0x2_0000, Size::Word).is_err(), "nothing is behind the SRAM");
    assert!(mcu.write(0x2_0000, Size::Word, 0).is_err(), "nothing is behind the SRAM");
    // The core runs the code there.
    mcu.cpu.pc = 0;
    mcu.advance_to(mcu.now() + Time::from_us(5)).unwrap();
    assert_eq!((mcu.cpu.r[0], mcu.cpu.pc), (42, 2));
    write(&mut mcu, 0x00, 0b00).unwrap();
    assert_eq!((read(&mut mcu, 0x00), word(&mut mcu, 0)), (0b00, 0x1234_5678));
}

/// Section 7.2.1: "After reset these bits take the value selected by the Boot
/// pins", here the main flash.
#[test]
fn a_reset_shows_the_flash_at_address_0() {
    let reset_alone = |mcu: &mut Standalone| {
        for value in [SYSCFG_BIT, 0] {
            mcu.write(RCC_APB2RSTR, Size::Word, value).unwrap();
        }
    };
    let reset = |mcu: &mut Standalone| {
        mcu.reset(Reset::External).unwrap();
        mcu.write(RCC_APB2ENR, Size::Word, SYSCFG_BIT).unwrap();
    };
    for reset in [&reset_alone as &dyn Fn(&mut Standalone), &reset] {
        let mut mcu = chip();
        mcu.write(0x2000_0000, Size::Word, 7).unwrap();
        write(&mut mcu, 0x00, 0b11).unwrap();
        assert_eq!(mcu.read(0, Size::Word).unwrap(), 7);
        reset(&mut mcu);
        assert_eq!((read(&mut mcu, 0x00), mcu.read(0, Size::Word).unwrap()), (0, u32::MAX));
    }
}

/// Section 7.2.1: 01 is the system flash memory. 10 is not in the list.
/// Section 7.2.2: ADC1DC2.
#[test]
fn what_has_no_model_is_refused() {
    let mut mcu = chip();
    let what = "the system memory at address 0 (SYSCFG_MEMRMP MEM_MODE)";
    assert_eq!(write(&mut mcu, 0x00, 0b01), refused(what));
    let what = "the reserved value 10 of SYSCFG_MEMRMP's MEM_MODE";
    assert_eq!(write(&mut mcu, 0x00, 0b10), refused(what));
    let what = "the ADC's accuracy option (SYSCFG_PMC ADC1DC2)";
    assert_eq!(write(&mut mcu, 0x04, 1 << 16), refused(what));
    let reserved = refused("setting a reserved bit of SYSCFG");
    assert_eq!(write(&mut mcu, 0x00, 0b100), reserved);
    assert_eq!(write(&mut mcu, 0x04, 1), reserved);
}
