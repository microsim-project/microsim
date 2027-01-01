//! Tests of the PY32L090's SYSCFG against its Reference Manual (Chinese) V0.2
//! ("RM") and its Datasheet V1.4 ("DS").

use microsim_core::FindingKind;
use microsim_core::sim::Time;
use microsim_core::sim::net::Element;
use microsim_core::units::Resistance;
use microsim_loader::Segment;

use super::*;
use crate::pwr::l090::testing::bench as asleep;
use crate::testing::Bench;
use crate::{Config, py32l090};

const SYSCFG: u32 = 0x4001_0000;
const RCC_APBENR2: u32 = 0x4002_1040;
const SRAM: u32 = 0x2000_0000;

fn bench() -> Bench {
    Bench::with(Config::new(py32l090::device()), SYSCFG).enable(RCC_APBENR2, 1)
}

/// RM sections 8.1.1 to 8.1.16: the registers after reset, and the bits that
/// they have.
#[test]
fn the_registers_have_the_manuals_bits() {
    for (offset, reset, bits) in [
        (0x04, 0, 0xF),
        (0x20, 0, 0xFFFF),
        (0x24, 0, 0xFFFF),
        (0x28, 0, 0xFFFF),
        (0x2C, 0, 0xFFFF),
        (0x38, 0, 0x0DFF_FF0F),
        (0x3C, 0, 0xFF00),
        (0x40, 0, 0xFFFF),
        (0x44, 0, 0xFFFF),
        (0x48, 0, 0xFFFF),
        (0x4C, 0, 0x3FFF),
        (0x70, 0, 1),
        (0x74, 0, 0xFFFF_FFFF),
    ] {
        let mut b = bench();
        assert_eq!(b.read(offset), reset, "{offset:#x}");
        for bit in (0..32).filter(|bit| bits >> bit & 1 == 0 && (offset, *bit) != (0x70, 8)) {
            b.refused(offset, 1 << bit);
        }
        assert_eq!(b.set(offset, bits).read(offset), bits, "{offset:#x}");
    }
    for offset in [0x10, 0x30, 0x50, 0x78] {
        bench().unreadable(offset);
    }
}

/// RM section 8.1.1: MEM_MODE is x0 for the main flash and 11 for the SRAM.
#[test]
fn mem_mode_selects_the_memory_at_address_0() {
    let mut b = bench();
    b.mcu.load(&[Segment { addr: 0x0800_0000, data: vec![1, 2, 3, 4] }]).unwrap();
    b.mcu.write(SRAM, Size::Word, 0x1234_5678).unwrap();
    for (mode, at_zero) in [(0b11, 0x1234_5678), (0b10, 0x0403_0201), (0b00, 0x0403_0201)] {
        assert_eq!(b.set(reg::CFGR1, mode).read(reg::CFGR1), mode);
        assert_eq!(b.mcu.read(0, Size::Word), Ok(at_zero));
    }
}

/// RM section 8.1.2: software sets CLL, SPL, PVDL and ECCL, writes of 0 change
/// nothing, and a system reset clears them.
#[test]
fn only_a_system_reset_clears_the_locks() {
    let mut b = bench();
    for (value, read) in [(0b0101, 0b0101), (0, 0b0101), (0b1010, 0b1111)] {
        assert_eq!(b.set(reg::CFGR2, value).read(reg::CFGR2), read);
    }
    b.system_reset();
    assert_eq!(b.enable(RCC_APBENR2, 1).read(reg::CFGR2), 0);
}

/// RM sections 8.1.3 and 8.1.4: a field of 6 bits for each of the seven
/// channels, 0x3F after reset.
#[test]
fn a_dma_channel_has_no_request_after_reset() {
    let lines = |b: &Bench| b.mcu.chip.shared::<Shared>().dma.lines.clone();
    let mut b = bench();
    assert_eq!((b.read(reg::CFGR3), b.read(reg::CFGR4)), (0x3F3F_3F3F, 0x003F_3F3F));
    assert_eq!(lines(&b), [None; 7]);
    b.set(reg::CFGR3, 0x3A07_0400).set(reg::CFGR4, 0x0030_3F32);
    let expected = [Some(0), Some(4), Some(7), Some(0x3A), Some(0x32), None, Some(0x30)];
    assert_eq!(lines(&b), expected);
    for (offset, value) in
        [(reg::CFGR3, 0x3F3F_3F02), (reg::CFGR4, 0x0031_3F3F), (reg::CFGR4, 0x3F3F_3F3F)]
    {
        assert!(b.refused(offset, value).contains("reserved"), "{value:#x}");
    }
}

/// RM section 8.1.16: bit x of SYSCFG_SWPR protects page x of the SRAM from
/// writes, and only a system reset clears it. RM section 3.1.2.2: a page has 1
/// KB.
#[test]
fn swpr_protects_pages_of_the_sram_until_a_system_reset() {
    // Writes to the word at the address for ever.
    let writes = |page: u32, address: u32| {
        let mut mcu =
            crate::Standalone::new(Config::new(py32l090::device()).skip_start_up()).unwrap();
        let mut program = vec![0x00, 0x04, 0x00, 0x20, 0x09, 0x00, 0x00, 0x08];
        // ldr r0, [pc, #8]; 1: str r0, [r0]; b 1b
        for half in [0x4801_u16, 0x6000, 0xE7FD, 0xBF00] {
            program.extend(half.to_le_bytes());
        }
        program.extend(address.to_le_bytes());
        mcu.load(&[Segment { addr: 0x0800_0000, data: program }]).unwrap();
        mcu.write(RCC_APBENR2, Size::Word, 1).unwrap();
        mcu.write(SYSCFG + reg::SWPR, Size::Word, page).unwrap();
        mcu.write(SYSCFG + reg::SWPR, Size::Word, 0).unwrap();
        assert_eq!(mcu.read(SYSCFG + reg::SWPR, Size::Word), Ok(page));
        mcu.advance_to(Time::from_us(10)).map_err(|fault| fault.to_string())
    };
    for (page, first) in [(0, 0), (1, 0x400), (7, 0x1C00), (8, 0x2000), (31, 0x7C00)] {
        for (address, is_in) in [
            (SRAM + first, true),
            (SRAM + first + 0x3FC, true),
            (SRAM + (first + 0x400) % 0x8000, false),
        ] {
            let result = writes(1 << page, address);
            assert_eq!(result.is_err(), is_in, "page {page}, {address:#x}");
            if let Err(text) = result {
                assert!(text.contains("SYSCFG_SWPR protects"), "{text}");
            }
        }
    }
    let mut b = bench();
    b.set(reg::SWPR, 1).system_reset();
    assert_eq!(b.enable(RCC_APBENR2, 1).read(reg::SWPR), 0);
}

/// The ohms through which `pad` of a PY32L090 at 5 V sinks with GPIOB_OSPEEDR
/// at `speed` for it and SYSCFG_LEDCFG at `ledcfg`.
fn sinks_through(pad: &str, speed: u32, ledcfg: u32) -> f64 {
    let mut b = Bench::with(Config::new(py32l090::device()), SYSCFG);
    b.mcu.volts_set(5.0);
    let mut b = b.enable(RCC_APBENR2, 1).enable(0x4002_1034, 0xF);
    let (net, rails) = (b.mcu.pad(pad).unwrap(), b.mcu.rails);
    let mut r1 = b.mcu.sim.component_build("R1", None).on(rails);
    let resistance = Resistance::from_ohms(100);
    r1.element_add(Element::Resistor { ends: [rails.vcc, net], resistance });
    let pin: u32 = pad[2..].parse().unwrap();
    b.set(reg::LEDCFG, ledcfg);
    b.mcu.write(0x5000_0408, Size::Word, speed << (2 * pin)).unwrap();
    let moder = !(0b10 << (2 * pin));
    b.mcu.write(0x5000_0400, Size::Word, moder).unwrap();
    let [at, vcc] = [net, rails.vcc].map(|net| b.mcu.sim.voltage(net, rails.gnd).unwrap());
    (10_000.0 * at / (vcc - at)).round() / 100.0
}

/// DS table 5-31: a COM_L sinks 60, 80, 100 and 120 mA at 0.4, 0.5, 0.5 and 0.6
/// V at most from 5 V, by GPIOx_OSPEEDR, and any other I/O 50 mA at 0.4 V. RM
/// section 8.1.10: PB_EHS, bits 15 to 8 of SYSCFG_LEDCFG, are for PB9 to PB2.
#[test]
fn pb_ehs_has_a_com_l_pin_sink_more() {
    for pin in 2..10 {
        let (pad, bit) = (format!("PB{pin}"), 1 << (pin + 6));
        let with = [0, 1, 2, 3].map(|speed| sinks_through(&pad, speed, bit));
        assert_eq!(with, [6.67, 6.25, 5.0, 5.0], "{pad}");
        assert_eq!(sinks_through(&pad, 3, 0xFF00 & !bit), 8.0, "{pad}");
    }
}

/// RM sections 8.1.1, 8.1.2, 8.1.10 and 8.1.16: what has no model is refused by
/// name.
#[test]
fn what_is_not_modelled_is_refused() {
    for (offset, value, what) in [
        (reg::CFGR1, 0b01, "MEM_MODE"),
        (reg::CFGR1, GPIO_AHB_SEL, "GPIO_AHB_SEL"),
        (reg::LEDCFG, 1, "the constant current"),
        (reg::LEDCFG, 1 << 16, "the constant current"),
        (reg::LEDCFG, 1 << 31, "the constant current"),
    ] {
        let text = bench().refused(offset, value);
        assert!(text.contains(what), "{text}");
    }
    for offset in [reg::CFGR2, reg::SWPR] {
        let mut b = bench();
        b.set(offset, 1);
        // RCC_APBRSTR2's SYSCFGRST.
        b.mcu.write(0x4002_1030, Size::Word, 1).unwrap();
        let text = b.mcu.advance_to(Time::from_us(10)).unwrap_err().to_string();
        assert!(text.contains("which a system reset clears"), "{text}");
    }
}

/// AN1112 V1.1 section 2: PERR_RSTEN has to be 0 in Stop mode.
#[test]
fn stop_mode_with_the_reset_by_a_parity_error_on_is_a_finding() {
    for (scsr, expected) in [(0, 0), (PERR_RSTEN, 1)] {
        let mut b = asleep();
        b.mcu.sim.allow(FindingKind::Erratum);
        b.modify(0x4002_1040, 0, 1).set(SYSCFG + reg::SCSR, scsr).cr1(0, 1).sleep();
        assert_eq!(b.mcu.sim.findings().len(), expected);
    }
}
