//! The RP2350's resets, clocks and tick generators.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8.

use microsim_core::chip::oscillator::{self, Pins};
use microsim_core::param::Param;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::Crystal;
use microsim_core::units::{Capacitance, Frequency};
use microsim_core::{ComponentFault, Fault, PeripheralFault};
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_riscv::Size::Word;
use microsim_rp::rp2350::{Architecture, Config, Standalone, Stop, device};

use crate::rp2350::{CLR, SET, XOR, asm, config, in_peripheral, refused, rom, unmodelled};

const CLOCKS: u32 = 0x4001_0000;
const CLK_GPOUT0_CTRL: u32 = CLOCKS;
const CLK_GPOUT0_DIV: u32 = CLOCKS + 0x04;
const CLK_REF_CTRL: u32 = CLOCKS + 0x30;
const CLK_REF_DIV: u32 = CLOCKS + 0x34;
const CLK_REF_SELECTED: u32 = CLOCKS + 0x38;
const CLK_SYS_CTRL: u32 = CLOCKS + 0x3C;
const CLK_SYS_DIV: u32 = CLOCKS + 0x40;
const CLK_SYS_SELECTED: u32 = CLOCKS + 0x44;
const CLK_PERI_CTRL: u32 = CLOCKS + 0x48;
const CLK_PERI_DIV: u32 = CLOCKS + 0x4C;
const CLK_HSTX_CTRL: u32 = CLOCKS + 0x54;
const CLK_HSTX_DIV: u32 = CLOCKS + 0x58;
const CLK_USB_DIV: u32 = CLOCKS + 0x64;
const CLK_ADC_DIV: u32 = CLOCKS + 0x70;
const RESUS_CTRL: u32 = CLOCKS + 0x84;
const RESUS_STATUS: u32 = CLOCKS + 0x88;
const FC0_REF_KHZ: u32 = CLOCKS + 0x8C;
const FC0_INTERVAL: u32 = CLOCKS + 0x9C;
const FC0_SRC: u32 = CLOCKS + 0xA0;
const FC0_STATUS: u32 = CLOCKS + 0xA4;
const FC0_RESULT: u32 = CLOCKS + 0xA8;
const WAKE_EN0: u32 = CLOCKS + 0xAC;
const WAKE_EN1: u32 = CLOCKS + 0xB0;
const INTE: u32 = CLOCKS + 0xC8;
const INTS: u32 = CLOCKS + 0xD0;
const ENABLE: u32 = 1 << 11;
const ENABLED: u32 = 1 << 28;

const PSM: u32 = 0x4001_8000;
const FRCE_ON: u32 = PSM;
const FRCE_OFF: u32 = PSM + 0x4;
const DONE: u32 = PSM + 0xC;

const RESETS: u32 = 0x4002_0000;
const RESET_DONE: u32 = RESETS + 0x8;
const PLL_SYS_BIT: u32 = 1 << 14;
const PLL_USB_BIT: u32 = 1 << 15;

const XOSC: u32 = 0x4004_8000;
const XOSC_STATUS: u32 = XOSC + 0x4;
const XOSC_STARTUP: u32 = XOSC + 0xC;
const XOSC_ENABLE: u32 = 0xFAB << 12;
const XOSC_DISABLE: u32 = 0xD1E << 12;
const STABLE: u32 = 1 << 31;
const BADWRITE: u32 = 1 << 24;

const PLL_SYS: u32 = 0x4005_0000;
const PLL_PWR: u32 = 0x4;
const PLL_FBDIV: u32 = 0x8;
const PLL_PRIM: u32 = 0xC;

const ROSC: u32 = 0x400E_8000;
const ROSC_FREQA: u32 = ROSC + 0x4;
const ROSC_DIV: u32 = ROSC + 0x14;
const ROSC_STATUS: u32 = ROSC + 0x1C;

const TICKS: u32 = 0x4010_8000;
const TIMER0_CTRL: u32 = TICKS + 0x18;
const TIMER0_CYCLES: u32 = TICKS + 0x1C;
const TIMER0_COUNT: u32 = TICKS + 0x20;

/// The nominal frequencies of the ring oscillator (section 8.3.1) and of the
/// low-power oscillator (table 648).
const ROSC_HZ: u64 = 11_000_000;

/// The chip that `config` describes, on a board with a crystal of `mhz`, in a
/// loop of two instructions.
pub(crate) fn looping(config: Config, mhz: u64) -> Standalone {
    loaded(config, mhz, asm!("1: addi a0, a0, 1\nj 1b"))
}

/// The same with `elf` as its program.
pub(crate) fn loaded(config: Config, mhz: u64, elf: &[u8]) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    let [input, output] = ["XIN", "XOUT"].map(|pin| mcu.pad(pin).unwrap());
    let pins = Pins { input, output, ground: mcu.rails.gnd };
    let mut y1 = mcu.sim.component_build("Y1", None);
    let crystal = Crystal::new(Frequency::from_mhz(mhz));
    oscillator::crystal_add(&mut y1, pins, crystal, Capacitance::from_pf(15));
    mcu.load(&elf_parse(elf, EM_RISCV).unwrap()).unwrap();
    mcu
}

fn chip() -> Standalone {
    looping(config(), 12)
}

/// The frequency of `clk_sys` over the next `time`, in hertz.
fn sys_hz(mcu: &mut Standalone, time: Time) -> u64 {
    let (from, cycles) = (mcu.now(), mcu.cycles());
    mcu.advance_to(from + time).unwrap();
    (mcu.cycles() - cycles) * 1_000_000_000_000 / time.as_ps()
}

/// Whether `clk_sys` runs at `hz`, to the cycle, in the next millisecond.
fn runs_at(mcu: &mut Standalone, hz: u64) -> bool {
    sys_hz(mcu, Time::from_ms(1)).abs_diff(hz) <= 2_000
}

/// The word at `addr`.
fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

fn write_all(mcu: &mut Standalone, writes: &[(u32, u32)]) {
    for &(addr, value) in writes {
        mcu.write(addr, Word, value).unwrap();
    }
}

/// Start the crystal oscillator in the range `code`, and wait until it is
/// stable, after 256 periods.
pub(crate) fn xosc_start(mcu: &mut Standalone, code: u32) {
    write_all(mcu, &[(XOSC_STARTUP, 1), (XOSC, XOSC_ENABLE | code)]);
    let start = mcu.now();
    mcu.advance_to(start + Time::from_us(300)).unwrap();
    assert_ne!(read(mcu, XOSC_STATUS) & STABLE, 0);
}

/// Take the system PLL out of reset, and give it 12 MHz times `fbdiv` over
/// `post_1` and `post_2` at its output.
fn pll_start(mcu: &mut Standalone, fbdiv: u32, [post_1, post_2]: [u32; 2]) {
    write_all(
        mcu,
        &[
            (RESETS + CLR, PLL_SYS_BIT),
            (PLL_SYS + PLL_FBDIV, fbdiv),
            (PLL_SYS + PLL_PWR + CLR, 1 << 5 | 1),
            (PLL_SYS + PLL_PRIM, post_1 << 16 | post_2 << 12),
            (PLL_SYS + PLL_PWR + CLR, 1 << 3),
        ],
    );
    // It locks as an RP2040 B1 does, after 49 µs.
    mcu.advance_to(mcu.now() + Time::from_us(50)).unwrap();
    assert_ne!(read(mcu, PLL_SYS) & STABLE, 0);
}

/// The program does what the Pico SDK's `runtime_init_clocks` does. Section
/// 8.6.3 has the settings of its 150 MHz: a feedback divider of 125, and post
/// dividers of 5 and 2.
#[test]
#[expect(clippy::too_many_lines, reason = "one program, which does it all")]
fn a_program_brings_clk_sys_from_the_crystal_to_150_mhz_through_the_pll() {
    let mut mcu = loaded(
        config(),
        12,
        asm!(
            "
            .macro pll base, fbdiv, prim
            li a0, \\base
            li a1, \\fbdiv
            sw a1, 0x8(a0)
            li a1, 0x21
            li a2, \\base + 0x3000
            sw a1, 0x4(a2)
        1:  lw a1, 0(a0)
            bgez a1, 1b
            li a1, \\prim
            sw a1, 0xc(a0)
            li a1, 0x8
            sw a1, 0x4(a2)
            .endm

            li s0, 0x40010000       # CLOCKS
            li s1, 0x40013000
            li s2, 0x40048000       # XOSC
            li s3, 0x4004a000
            sw zero, 0x84(s0)       # CLK_SYS_RESUS_CTRL
            li a0, 0xaa0            # 1_15MHZ
            sw a0, 0(s2)
            li a0, 47               # 1 ms
            sw a0, 0xc(s2)
            li a0, 0xfab000
            sw a0, 0(s3)
        1:  lw a0, 4(s2)
            bgez a0, 1b

            li a0, 1                # clk_sys from clk_ref
            sw a0, 0x3c(s1)
        1:  lw a1, 0x44(s0)
            bne a0, a1, 1b
            li a1, 3                # clk_ref from the ring oscillator
            sw a1, 0x30(s1)
        1:  lw a1, 0x38(s0)
            bne a0, a1, 1b

            li a0, 0x40020000       # RESETS
            li a1, 0x40023000
            li a2, 0xc000           # PLL_SYS and PLL_USB
            sw a2, 0(a1)
        1:  lw a3, 8(a0)
            and a3, a3, a2
            bne a3, a2, 1b
            pll 0x40050000, 125, 0x52000
            pll 0x40058000, 100, 0x55000

            li a0, 2                # clk_ref from the crystal
            sw a0, 0x30(s0)
            li a1, 4
        1:  lw a2, 0x38(s0)
            bne a1, a2, 1b
            sw zero, 0x3c(s0)       # clk_sys from the system PLL
            li a0, 1
            sw a0, 0x3c(s0)
            li a1, 2
        1:  lw a2, 0x44(s0)
            bne a1, a2, 1b
            li a0, 0x800
            sw a0, 0x48(s0)         # clk_peri and clk_hstx from clk_sys
            sw a0, 0x54(s0)
            sw a0, 0x60(s0)         # clk_usb and clk_adc from the USB PLL
            sw a0, 0x6c(s0)

            li a0, 0x40108000       # TICKS
            li a1, 12
            li a2, 1
            li a3, 6
        1:  sw a1, 4(a0)
            sw a2, 0(a0)
            addi a0, a0, 12
            addi a3, a3, -1
            bnez a3, 1b
            j .
            "
        ),
    );
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
    assert_eq!(read(&mut mcu, CLK_SYS_SELECTED), 2);
    for generator in [0x48, 0x54, 0x60, 0x6C] {
        assert_eq!(read(&mut mcu, CLOCKS + generator), ENABLED | ENABLE);
    }
    for generator in 0..6 {
        assert_eq!(read(&mut mcu, TICKS + 12 * generator), 3);
    }
    assert!(runs_at(&mut mcu, 150_000_000));
}

/// Section 8.1.1: on A3 the system clock comes from the ring oscillator after
/// reset, "rather than" from the reference clock, and CLK_SYS_CTRL changes from
/// 0 to 0x41. Section 8.3.3: DS0_RANDOM and DS1_RANDOM go "from 0 to 1".
#[test]
fn the_clocks_after_reset_are_those_of_the_revision() {
    for (revision, sys_ctrl, freqa) in [("A2", 0, 0), ("A3", 0x41, 0x88), ("A4", 0x41, 0x88)] {
        let mut mcu = looping(config().revision(revision).unwrap(), 12);
        let registers = [CLK_SYS_CTRL, CLK_SYS_SELECTED, CLK_REF_SELECTED, ROSC_FREQA];
        let expected = [sys_ctrl, 1 << (sys_ctrl & 1), 1, freqa];
        assert_eq!(registers.map(|addr| read(&mut mcu, addr)), expected, "{revision}");
        assert!(runs_at(&mut mcu, ROSC_HZ), "{revision}");
    }
}

/// Table 464: "'M', 'u', 0x02" at 0x10 and the "Bootrom version" at 0x13, which
/// is "the value 2 for A2 silicon, 3 for A3 silicon, and 4 for A4 silicon".
#[test]
fn the_boot_rom_decides_the_revision() {
    let with_rom = |version| {
        let mut rom = rom();
        rom[0x10..0x14].copy_from_slice(&[b'M', b'u', 2, version]);
        Config::new(device(), &rom)
            .part("RP2350A")
            .params(Param::Typical)
            .boot_arch(Architecture::RiscV)
    };
    let sys_ctrl = |config| read(&mut Standalone::new(config).unwrap(), CLK_SYS_CTRL);
    assert_eq!([2, 3, 4].map(|version| sys_ctrl(with_rom(version))), [0, 0x41, 0x41]);
    assert_eq!(sys_ctrl(with_rom(2).revision("A2").unwrap()), 0);
    let other = refused(with_rom(2).revision("A3").unwrap());
    assert_eq!(other, "its boot ROM is a A2's, and the chip a A3");
    assert_eq!(refused(with_rom(9)), "its boot ROM is of version 9, which no chip has");
    let unknown = config().revision("B0").unwrap_err();
    assert!(unknown.to_string().contains("A2"), "{unknown}");
}

/// Tables 567 and 569: every bit of RESET resets to 1, and of RESET_DONE to 0.
/// Section 7.5.1: a peripheral out of reset has its bit in RESET_DONE set.
#[test]
fn every_peripheral_is_in_reset_until_the_firmware_releases_it() {
    let mut mcu = chip();
    assert_eq!([RESETS, RESET_DONE].map(|addr| read(&mut mcu, addr)), [0x1FFF_FFFF, 0]);
    let held = "a read while RESETS holds it in reset";
    assert_eq!(unmodelled(mcu.read(PLL_SYS, Word)), ("PLL_SYS".into(), held));
    write_all(&mut mcu, &[(RESETS + CLR, PLL_SYS_BIT)]);
    assert_eq!(read(&mut mcu, RESETS), 0x1FFF_FFFF & !PLL_SYS_BIT);
    assert_eq!(read(&mut mcu, RESET_DONE), PLL_SYS_BIT);
    // Tables 669 to 672.
    let registers =
        [0, PLL_PWR, PLL_FBDIV, PLL_PRIM].map(|offset| read(&mut mcu, PLL_SYS + offset));
    assert_eq!(registers, [0x1, 0x2D, 0, 0x7_7000]);
    write_all(&mut mcu, &[(PLL_SYS + PLL_FBDIV, 125), (RESETS + SET, PLL_SYS_BIT)]);
    write_all(&mut mcu, &[(RESETS + CLR, PLL_SYS_BIT)]);
    assert_eq!(read(&mut mcu, PLL_SYS + PLL_FBDIV), 0);
}

/// Table 567: PLL_SYS is bit 14 and PLL_USB bit 15.
#[test]
fn the_plls_have_bits_of_their_own_in_reset() {
    for (bit, base) in [(PLL_SYS_BIT, PLL_SYS), (PLL_USB_BIT, 0x4005_8000)] {
        let mut mcu = chip();
        write_all(&mut mcu, &[(RESETS + CLR, bit)]);
        assert_eq!(read(&mut mcu, base), 1);
        mcu.read(PLL_SYS ^ 0x8000 ^ (base & 0x8000), Word).unwrap_err();
    }
}

/// Table 565: 25 blocks. Section 7.4.2: FRCE_ON is "a development feature that
/// does nothing in production devices". Table 563: PROC1 is bit 24, and "Force
/// into reset (i.e. power it off)".
#[test]
fn the_power_on_state_machine_can_hold_processor_1_in_reset() {
    const PROC1: u32 = 1 << 24;
    let mut mcu = chip();
    assert_eq!([FRCE_ON, FRCE_OFF, DONE].map(|addr| read(&mut mcu, addr)), [0, 0, 0x1FF_FFFF]);
    write_all(&mut mcu, &[(FRCE_OFF + SET, PROC1)]);
    assert_eq!([FRCE_OFF, DONE].map(|addr| read(&mut mcu, addr)), [PROC1, 0x0FF_FFFF]);
    assert!(runs_at(&mut mcu, ROSC_HZ));
    write_all(&mut mcu, &[(FRCE_OFF + CLR, PROC1)]);
    assert_eq!(read(&mut mcu, DONE), 0x1FF_FFFF);
    mcu.write(FRCE_OFF, Word, PROC1).unwrap();
    mcu.reset(Reset::External).unwrap();
    assert_eq!(read(&mut mcu, FRCE_OFF), 0);

    let on = unmodelled(mcu.write(FRCE_ON, Word, 1 << 23));
    assert_eq!(on, ("PSM".into(), "FRCE_ON, which does nothing in production devices"));
    // PROC0 is bit 23.
    let off = unmodelled(mcu.write(FRCE_OFF, Word, 1 << 23));
    assert_eq!(off, ("PSM".into(), "a reset of a block other than PROC1"));
}

/// Table 631: 2720 is 1_15MHZ, 2721 10_30MHZ, 2722 25_60MHZ and 2723
/// 40_100MHZ. Section 8.2.1: the oscillator "supports 1 MHz to 50 MHz
/// crystals". Table 632: STATUS has the range in bits 1 and 0.
#[test]
fn the_crystal_has_to_be_in_the_range_that_is_selected() {
    let in_range = [(2720, 1), (2720, 15), (2721, 10), (2721, 30), (2722, 25), (2722, 50)];
    for (code, mhz) in in_range.into_iter().chain([(2723, 40), (2723, 50)]) {
        let mut mcu = looping(config(), mhz);
        xosc_start(&mut mcu, code);
        assert_eq!(read(&mut mcu, XOSC_STATUS), STABLE | 1 << 12 | (code - 2720), "{code} {mhz}");
    }
    for (code, mhz) in [(2720, 16), (2721, 9), (2721, 31), (2722, 24), (2723, 39), (2723, 51)] {
        let mut mcu = looping(config(), mhz);
        write_all(&mut mcu, &[(XOSC, code), (XOSC_STARTUP, 1)]);
        let stopped = mcu.write(XOSC + SET, Word, XOSC_ENABLE);
        let Err(Fault::Component { fault: ComponentFault::Circuit { what, .. }, .. }) = stopped
        else {
            panic!("{code} takes {mhz} MHz: {stopped:?}")
        };
        let outside = "a crystal outside the range that FREQ_RANGE selects, or of more than 50 MHz";
        assert_eq!(what, outside);
    }
}

/// Table 631: "An invalid setting will retain the previous value" of ENABLE and
/// of FREQ_RANGE. Table 632: BADWRITE is set by "An invalid value", and is WC.
#[test]
fn an_invalid_setting_of_the_crystal_oscillator_changes_nothing() {
    let mut mcu = looping(config(), 12);
    // The range is undefined until one is set.
    unmodelled(mcu.read(XOSC_STATUS, Word));
    write_all(&mut mcu, &[(XOSC, XOSC_DISABLE | 2721), (XOSC_STARTUP, 1)]);
    assert_eq!(read(&mut mcu, XOSC_STATUS), 1);
    write_all(&mut mcu, &[(XOSC, 2724)]);
    assert_eq!(read(&mut mcu, XOSC_STATUS), BADWRITE | 1);
    write_all(&mut mcu, &[(XOSC_STATUS, BADWRITE)]);
    assert_eq!(read(&mut mcu, XOSC_STATUS), 1);
    write_all(&mut mcu, &[(XOSC, XOSC_ENABLE | 2721), (XOSC, 0)]);
    assert_eq!(read(&mut mcu, XOSC_STATUS) & 0x7FFF_FFFF, BADWRITE | 1 << 12 | 1);
}

/// Section 8.3.7: "The default divisor is 8". Table 643: DIV is "0xaa00 + div",
/// and "div = 0 divides by 256".
#[test]
fn the_divider_of_the_ring_oscillator_divides_by_1_to_256() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, ROSC_DIV), 0xAA08);
    assert_eq!(read(&mut mcu, ROSC_STATUS), 1 << 31 | 1 << 16 | 1 << 12);
    // clk_ref runs from it too, and has its own limit.
    write_all(&mut mcu, &[(CLK_REF_DIV, 4 << 16)]);
    for (div, by) in [(4, 4), (255, 255), (0, 256), (1, 1)] {
        write_all(&mut mcu, &[(ROSC_DIV, 0xAA00 + div)]);
        assert_eq!(read(&mut mcu, ROSC_DIV), 0xAA00 + div);
        assert!(runs_at(&mut mcu, ROSC_HZ * 8 / by), "{div}");
    }
    // The upper half is reserved. The boot ROM writes this from A3 on.
    write_all(&mut mcu, &[(ROSC_DIV, 0x0FAB_AA02)]);
    assert_eq!(read(&mut mcu, ROSC_DIV), 0xAA02);
    assert!(runs_at(&mut mcu, ROSC_HZ * 8 / 2));
    let stopped = unmodelled(mcu.write(ROSC_DIV, Word, 0xAB01));
    assert_eq!(stopped, ("ROSC".into(), "an invalid DIV"));
}

/// Table 639: DS0_RANDOM is bit 3 of FREQA and DS1_RANDOM bit 7, and a write
/// needs 0x9696 in PASSWD.
#[test]
fn the_randomisation_of_the_ring_oscillator_can_be_turned_off_and_on() {
    let mut mcu = chip();
    for random in [0, 0x88] {
        write_all(&mut mcu, &[(ROSC_FREQA, 0x9696_0000 | random)]);
        assert_eq!(read(&mut mcu, ROSC_FREQA) & 0xFFFF, random);
    }
}

/// Table 641: RANDOM "loads a value to the LFSR randomiser".
#[test]
fn the_seed_of_the_randomisation_can_be_set() {
    let mut mcu = chip();
    let seed = ROSC_FREQA + 8;
    assert_eq!(read(&mut mcu, seed), 0x3F04_B16D);
    write_all(&mut mcu, &[(seed, 0x9AE1_A82F)]);
    assert_eq!(read(&mut mcu, seed), 0x9AE1_A82F);
}

/// Table 588: an SRC of 3 is the low-power oscillator, with table 648's
/// 32.768 kHz. Table 591: `clk_sys` runs from `clk_ref` with an SRC of 0.
#[test]
fn the_low_power_oscillator_clocks_clk_ref() {
    let mut mcu = chip();
    write_all(&mut mcu, &[(CLK_SYS_CTRL + CLR, 1), (CLK_REF_CTRL, 3)]);
    assert_eq!(read(&mut mcu, CLK_REF_SELECTED), 1 << 3);
    let hz = sys_hz(&mut mcu, Time::from_ms(1000));
    assert!((32_767..=32_769).contains(&hz), "{hz}");
}

/// Table 648: from 26.2144 kHz to 39.3216 kHz.
#[test]
fn a_low_power_oscillator_can_have_another_frequency() {
    for (param, hz) in [(Param::Minimum, 26_215), (Param::Maximum, 39_321)] {
        let mut mcu = looping(config().param("fLPOSC", param).unwrap(), 12);
        write_all(&mut mcu, &[(CLK_SYS_CTRL + CLR, 1), (CLK_REF_CTRL, 3)]);
        assert!(sys_hz(&mut mcu, Time::from_ms(1000)).abs_diff(hz) <= 1);
    }
}

/// Section 8.2.2: "The maximum clk_ref frequency is 25 MHz. If you use a >25
/// MHz crystal as the source of clk_ref, you must divide the XOSC output using
/// the clk_ref divider."
#[test]
fn a_clk_ref_of_more_than_25_mhz_stops_the_run() {
    let mut mcu = looping(config(), 40);
    xosc_start(&mut mcu, 2723);
    let stopped = unmodelled(mcu.write(CLK_REF_CTRL, Word, 2));
    assert_eq!(stopped, ("CLOCKS".into(), "a clk_ref of more than 25 MHz"));
    write_all(&mut mcu, &[(CLK_REF_DIV, 2 << 16), (CLK_REF_CTRL, 2), (CLK_SYS_CTRL + CLR, 1)]);
    assert!(runs_at(&mut mcu, 20_000_000));
}

/// Section 8.6.3: "For the system PLL this is 150 MHz".
#[test]
fn a_clk_sys_of_more_than_150_mhz_stops_the_run() {
    let mut mcu = chip();
    xosc_start(&mut mcu, 0xAA0);
    // 1596 MHz over 10.
    pll_start(&mut mcu, 133, [5, 2]);
    write_all(&mut mcu, &[(CLK_SYS_CTRL, 0)]);
    let stopped = unmodelled(mcu.write(CLK_SYS_CTRL, Word, 1));
    assert_eq!(stopped, ("CLOCKS".into(), "a clk_sys of more than 150 MHz"));
}

/// Table 592: INT is bits 31 to 16 of CLK_SYS_DIV, and "0 -> max+1", which is
/// 65536. FRAC is below. Table 589: INT of CLK_REF_DIV is bits 23 to 16.
#[test]
fn clk_sys_and_clk_ref_have_integer_dividers() {
    let mut mcu = chip();
    write_all(&mut mcu, &[(CLK_SYS_DIV, 5 << 16)]);
    assert!(runs_at(&mut mcu, ROSC_HZ / 5));
    write_all(&mut mcu, &[(CLK_SYS_DIV, 0)]);
    let hz = sys_hz(&mut mcu, Time::from_ms(1000));
    assert!(hz.abs_diff(ROSC_HZ / 65_536) <= 1, "{hz}");
    let fraction = unmodelled(mcu.write(CLK_SYS_DIV, Word, 1 << 16 | 0x8000));
    assert_eq!(fraction, ("CLOCKS".into(), "a fractional divisor of clk_sys"));

    let mut mcu = chip();
    write_all(&mut mcu, &[(CLK_REF_DIV, 0xFFFF_FFFF), (CLK_SYS_CTRL + CLR, 1)]);
    assert_eq!(read(&mut mcu, CLK_REF_DIV), 0xFF << 16);
    assert!(runs_at(&mut mcu, ROSC_HZ / 255));
    write_all(&mut mcu, &[(CLK_REF_DIV, 0)]);
    assert!(runs_at(&mut mcu, ROSC_HZ / 256));
}

/// Table 594: ENABLED, bit 28, says that "clock generator is enabled". Tables
/// 595, 598, 601 and 604: INT has two bits in the dividers of `clk_peri` and
/// `clk_hstx`, and four in those of `clk_usb` and `clk_adc`.
#[test]
fn the_generators_of_the_peripherals_clocks_have_enabled_and_a_divider() {
    let mut mcu = chip();
    for ctrl in [CLK_PERI_CTRL, CLK_HSTX_CTRL, CLK_GPOUT0_CTRL] {
        // AUXSRC 0 is clk_sys for the first two. 8 is for a clock output.
        let aux = if ctrl == CLK_GPOUT0_CTRL { 8 << 5 } else { 0 };
        write_all(&mut mcu, &[(ctrl, ENABLE | aux)]);
        assert_eq!(read(&mut mcu, ctrl), ENABLED | ENABLE | aux);
        write_all(&mut mcu, &[(ctrl + XOR, ENABLE)]);
        assert_eq!(read(&mut mcu, ctrl), aux);
    }
    let dividers = [CLK_PERI_DIV, CLK_HSTX_DIV, CLK_USB_DIV, CLK_ADC_DIV, CLK_GPOUT0_DIV];
    let written = dividers.map(|addr| {
        assert_eq!(read(&mut mcu, addr), 1 << 16);
        write_all(&mut mcu, &[(addr, 0xFFFF_FFFF)]);
        read(&mut mcu, addr)
    });
    assert_eq!(written, [3 << 16, 3 << 16, 15 << 16, 15 << 16, 0xFFFF_FFFF]);
}

/// Table 576: an AUXSRC of 4 is CLKSRC_PLL_USB_PRIMARY_REF_OPCG, of which the
/// datasheet has only the name.
#[test]
fn a_clock_source_without_a_description_stops_the_run() {
    let stopped = unmodelled(chip().write(CLK_GPOUT0_CTRL, Word, ENABLE | 4 << 5));
    let what = "a clock source that the datasheet only names";
    assert_eq!(stopped, ("CLOCKS".into(), what));
}

/// Section 8.1.5: the circuit "switches clk_sys to a known good clock source (
/// clk_ref ) if it detects no edges over a user-defined interval", until CLEAR.
/// Tables 609, 610, 626 and 628: ENABLE is bit 8 of CLK_SYS_RESUS_CTRL and
/// CLEAR bit 16, and RESUSSED and CLK_SYS_RESUS are bit 0 of theirs.
#[test]
fn the_resus_circuit_revives_a_chip_whose_pll_stops() {
    let mut mcu = chip();
    xosc_start(&mut mcu, 0xAA0);
    pll_start(&mut mcu, 125, [5, 2]);
    // As clk_sys may run from the ring oscillator, by its auxiliary source.
    write_all(&mut mcu, &[(CLK_REF_CTRL, 2), (CLK_SYS_CTRL + CLR, 1), (CLK_SYS_CTRL, 1)]);
    assert!(runs_at(&mut mcu, 150_000_000));
    write_all(&mut mcu, &[(INTE, 1), (RESUS_CTRL, 1 << 8 | 6)]);
    write_all(&mut mcu, &[(PLL_SYS + PLL_PWR + SET, 1)]);
    // The chip stands still until the circuit finds that it does.
    mcu.advance_to(mcu.now() + Time::from_us(2)).unwrap();
    assert!(runs_at(&mut mcu, 12_000_000));
    assert_eq!([RESUS_STATUS, INTS].map(|addr| read(&mut mcu, addr)), [1, 1]);
    write_all(&mut mcu, &[(PLL_SYS + PLL_PWR + CLR, 1)]);
    mcu.advance_to(mcu.now() + Time::from_us(50)).unwrap();
    write_all(&mut mcu, &[(RESUS_CTRL + SET, 1 << 16)]);
    assert!(runs_at(&mut mcu, 150_000_000));
    assert_eq!([RESUS_STATUS, INTS].map(|addr| read(&mut mcu, addr)), [0, 0]);
}

/// Table 616 has the clock of each value of FC0_SRC, and table 618 the result,
/// with KHZ from bit 5 on. Table 617: bit 4 of FC0_STATUS is DONE, and bit 0
/// PASS. Over an interval of 2 ms, an edge is 0.5 kHz.
///
/// 15 and 16 are otp_clk2fc and pll_usb_clksrc_primary_dft, of which the
/// datasheet has only the names.
#[test]
fn the_frequency_counter_counts_the_chips_clocks() {
    let mut mcu = chip();
    xosc_start(&mut mcu, 0xAA0);
    pll_start(&mut mcu, 125, [5, 2]);
    write_all(&mut mcu, &[(CLK_REF_CTRL, 2), (FC0_REF_KHZ, 12_000), (FC0_INTERVAL, 11)]);
    write_all(&mut mcu, &[(CLK_HSTX_CTRL, ENABLE | 1 << 5)]);
    for (src, hz) in
        [(1, 150_000_000), (3, 11_000_000), (5, 12_000_000), (8, 12_000_000), (9, 11_000_000)]
            .into_iter()
            .chain([(13, 150_000_000), (14, 32_500)])
    {
        write_all(&mut mcu, &[(FC0_SRC, src)]);
        let start = mcu.now();
        mcu.advance_to(start + Time::from_us(2_002)).unwrap();
        assert_eq!(read(&mut mcu, FC0_STATUS), 1 << 4 | 1, "{src}");
        // An RP2040 B1 counts one more edge of clk_ref than there are.
        let one_more = if src == 8 { 16 } else { 0 };
        assert_eq!(read(&mut mcu, FC0_RESULT), hz / 125 * 4 + one_more, "{src}");
    }
    for src in [15, 16] {
        let what = "a clock source that the datasheet only names";
        assert_eq!(unmodelled(mcu.write(FC0_SRC, Word, src)), ("CLOCKS".into(), what));
    }
}

/// Tables 619 and 620: 32 and 31 clocks, all of them enabled after reset.
#[test]
fn every_clock_is_enabled_after_reset() {
    let mut mcu = chip();
    let enabled = [WAKE_EN0, WAKE_EN1].map(|addr| read(&mut mcu, addr));
    assert_eq!(enabled, [0xFFFF_FFFF, 0x7FFF_FFFF]);
}

/// Table 650: ENABLE is to "start / stop tick generation", and RUNNING says
/// whether it runs. Table 651: CYCLES has 9 bits.
#[test]
fn a_tick_generator_runs_while_it_is_enabled() {
    let mut mcu = chip();
    write_all(&mut mcu, &[(TIMER0_CYCLES, 0xFFFF_FFFF)]);
    assert_eq!([TIMER0_CTRL, TIMER0_CYCLES].map(|addr| read(&mut mcu, addr)), [0, 0x1FF]);
    write_all(&mut mcu, &[(TIMER0_CYCLES, 12), (TIMER0_CTRL + SET, 1)]);
    assert_eq!([TIMER0_CTRL, TIMER0_CYCLES].map(|addr| read(&mut mcu, addr)), [3, 12]);
    // The others are their own.
    assert_eq!([TICKS, TICKS + 0x24].map(|addr| read(&mut mcu, addr)), [0, 0]);
    write_all(&mut mcu, &[(TIMER0_CTRL + CLR, 1)]);
    assert_eq!(read(&mut mcu, TIMER0_CTRL), 0);
    write_all(&mut mcu, &[(TIMER0_CTRL, 1)]);
    mcu.reset(Reset::External).unwrap();
    assert_eq!([TIMER0_CTRL, TIMER0_CYCLES].map(|addr| read(&mut mcu, addr)), [0, 0]);
}

/// Section 8.5.1: "Before changing the cycle count, always stop the tick
/// generator". The datasheet has nothing on a count of 0.
#[test]
fn a_tick_generator_with_a_changed_or_no_cycle_count_stops_the_run() {
    let mut mcu = chip();
    let zero = unmodelled(mcu.write(TIMER0_CTRL, Word, 1));
    assert_eq!(zero.1, "a tick generator that is enabled with 0 cycles for a tick");
    write_all(&mut mcu, &[(TIMER0_CYCLES, 12), (TIMER0_CTRL, 1), (TIMER0_CYCLES, 12)]);
    let change = unmodelled(mcu.write(TIMER0_CYCLES, Word, 13));
    assert_eq!(change.1, "a change of the cycles of a tick generator that is enabled");
    let (peripheral, count) = in_peripheral(mcu.read(TIMER0_COUNT, Word));
    let no_model = PeripheralFault::NoModel { register: Some("TIMER0_COUNT".into()), offset: 0x20 };
    assert_eq!((&peripheral[..], count), ("TICKS", no_model));
}

/// A reset puts the clocks back to the ring oscillator, and stops the crystal
/// oscillator and the PLLs: section 8.2.3 has the XOSC "disabled on chip
/// startup".
#[test]
fn a_reset_puts_the_clocks_back() {
    let mut mcu = chip();
    xosc_start(&mut mcu, 0xAA0);
    pll_start(&mut mcu, 125, [5, 2]);
    write_all(&mut mcu, &[(CLK_SYS_CTRL, 0), (CLK_SYS_CTRL, 1)]);
    assert!(runs_at(&mut mcu, 150_000_000));
    mcu.reset(Reset::External).unwrap();
    assert!(runs_at(&mut mcu, ROSC_HZ));
    assert_eq!([CLK_SYS_CTRL, RESETS].map(|addr| read(&mut mcu, addr)), [0x41, 0x1FFF_FFFF]);
}

/// Section 2.1.5: from 0x4000 on, a narrow write is not replicated across the
/// register.
#[test]
fn the_copy_of_a_peripheral_without_replication_stops_the_run() {
    let mut mcu = chip();
    let what = "an access without replicated data, at 0x4000 and up";
    assert_eq!(unmodelled(mcu.read(CLOCKS + 0x4000, Word)), ("CLOCKS".into(), what));
    assert_eq!(unmodelled(mcu.write(CLOCKS + 0x4000, Word, 0)), ("CLOCKS".into(), what));
}
