//! The AWU and Active-halt mode on an STM8S103F3 at the 2 MHz of reset.
//!
//! [`PROGRAM`] runs from 0x8000, where reset goes, with a vector table for
//! the AWU's interrupt, IRQ 1, and port D's, IRQ 6, which a falling edge on
//! PD3 raises, with PD3 pulled up. It takes its settings from RAM, which
//! the test writes, and marks the moment it halts on PD4, a push-pull
//! output. Each handler marks the moment it runs on PD2, another, and
//! counts: the AWU's at 0x0000, after reading AWU_CSR twice into 0x0002
//! and 0x0003, and port D's at 0x0001.

use microsim_asm::stm8_asm;
use microsim_core::ComponentFault;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive;
use microsim_loader::ihex_parse;

use super::*;
use crate::chip::{Config, Standalone};
use crate::halt::tests::{
    EDGE, SLACK, driver, fall_at_edge, fault_by, in_u1, marked, read, run, unmodelled_in,
};
use crate::rst::IWDGF;
use crate::stm8s103;

/// The LSI's start-up time, the only one the datasheets give: DS6120 rev 15
/// table 35.
const LSI_START_UP: Time = Time::from_us(7);

/// The program, which writes CLK_ICKR, FLASH_CR1, AWU_APR, AWU_TBR, CFG_GCR
/// and AWU_CSR from 0x0010 to 0x0015, and halts.
const PROGRAM: &str = stm8_asm!(
    "int start\n int start\n int start\n int awu\n int start\n int start\n\
     int start\n int start\n int pd\n\
     start: mov 0x0000, #0\n mov 0x0001, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
     mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
     ld a, 0x0010\n ld 0x50C0, a\n ld a, 0x0011\n ld 0x505A, a\n\
     ld a, 0x0012\n ld 0x50F1, a\n ld a, 0x0013\n ld 0x50F2, a\n\
     ld a, 0x0014\n ld 0x7F60, a\n ld a, 0x0015\n ld 0x50F0, a\n\
     bset 0x500F, #4\n halt\n loop: jra loop\n\
     awu: bset 0x500F, #2\n ld a, 0x50F0\n ld 0x0002, a\n ld a, 0x50F0\n ld 0x0003, a\n\
     inc 0x0000\n iret\n\
     pd: bset 0x500F, #2\n inc 0x0001\n iret"
);

/// What [`PROGRAM`] writes before it halts.
#[derive(Clone, Copy)]
struct Settings {
    ickr: u8,
    flash_cr1: u8,
    apr: u8,
    tbr: u8,
    gcr: u8,
    csr: u8,
}

/// AWUEN, with an interval of 16 × 48 LSI periods, 6 ms at 128 kHz: the
/// first example of RM0016 rev 14 section 12.3.2, with AWU_APR 0x2E for
/// APRDIV 48, as section 12.4.2 gives it.
const SIX_MS: Settings =
    Settings { ickr: 0, flash_cr1: 0, apr: 0x2E, tbr: 0x05, gcr: 0, csr: 0x10 };

/// AWUEN, with an interval of 4 × 32 LSI periods, 1 ms at 128 kHz.
const ONE_MS: Settings = Settings { apr: 0x1E, tbr: 0x03, ..SIX_MS };

/// CFG_GCR's AL, for the chip to go back to Active-halt mode after the
/// handler.
const AL: u8 = 0x02;

/// One LSI period at 128 kHz.
const LSI_PERIOD: Time = Time::from_ps(7_812_500);

/// A chip from `config`, starting at once, running [`PROGRAM`] with
/// `settings`.
fn chip_with(config: Config, settings: Settings) -> Standalone {
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&ihex_parse(PROGRAM).unwrap()).unwrap();
    let Settings { ickr, flash_cr1, apr, tbr, gcr, csr } = settings;
    for (offset, value) in [ickr, flash_cr1, apr, tbr, gcr, csr].into_iter().enumerate() {
        mcu.write(0x0010 + offset as u32, Size::Byte, value.into()).unwrap();
    }
    mcu
}

/// An STM8S103F3 with a typical LSI, as [`chip_with`].
fn chip(settings: Settings) -> Standalone {
    chip_with(Config::new(stm8s103::device()), settings)
}

/// An STM8S103F3 running `hex`, starting at once.
fn running(hex: &str) -> Standalone {
    let config = Config::new(stm8s103::device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(hex).unwrap()).unwrap();
    mcu
}

/// How long after the chip halted the AWU's handler marked PD2.
fn woken_after_halt(mcu: &Standalone) -> Time {
    marked(mcu, "PD2").unwrap() - marked(mcu, "PD4").unwrap()
}

/// Whether `woken`, from HALT, is `interval` and tWU(AH) of 1 µs later, in
/// LSI periods of `period`: the LSI starts in up to 7 µs, the counters
/// start at its next edge, and the core synchronises to another.
fn wakes_after(woken: Time, interval: Time, period: Time) -> bool {
    let earliest = interval + Time::from_us(1);
    let latest = earliest + LSI_START_UP + period + period + SLACK;
    woken >= earliest && woken <= latest
}

/// RM0016 rev 14 section 10.2.3: "To enter Active-halt mode, first enable
/// the AWU [...] Then execute a HALT instruction", and the AWU wakes the
/// chip after its interval, 6 ms as section 12.3.2's first example has it.
/// DS6120 rev 15 table 29: tWU(AH) is 1 µs typical with neither REGAH nor
/// AHALT set, "Plus 1 LSI clock depending on synchronization".
#[test]
fn the_awu_wakes_the_chip_from_active_halt_after_its_interval() {
    let mut mcu = chip(SIX_MS);
    run(&mut mcu, Time::from_ms(5));
    assert_eq!(read(&mut mcu, 0x0000), 0);
    run(&mut mcu, Time::from_ms(10));
    assert_eq!(read(&mut mcu, 0x0000), 1);
    let woken = woken_after_halt(&mcu);
    assert!(wakes_after(woken, Time::from_ms(6), LSI_PERIOD), "{woken}");
}

/// RM0016 rev 14 table 25: the interval is in periods of fLS, which differs
/// from chip to chip (section 12.3.3). 768 periods at 110 kHz are
/// 6.98 ms.
#[test]
fn the_interval_follows_the_lsi() {
    let config = Config::new(stm8s103::device()).param("fLSI", "110 kHz").unwrap();
    let mut mcu = chip_with(config, SIX_MS);
    run(&mut mcu, Time::from_ms(10));
    let woken = woken_after_halt(&mcu);
    let interval = Time::from_ps(768_000_000_000_000 / 110_000);
    assert!(wakes_after(woken, interval, Time::from_ps(9_090_910)), "{woken}");
}

/// RM0016 rev 14 section 12.4.3 and table 25: the interval for each AWUTB,
/// a multiple of APRDIV / fLS, and the top of each range of table 25 with
/// APRDIV 64 at 128 kHz. AWUTB 0 is "No interrupt".
#[test]
fn awutb_selects_the_intervals_of_table_25() {
    let top_us = [
        500, 1_000, 2_000, 4_000, 8_000, 16_000, 32_000, 64_000, 128_000, 256_000, 512_000,
        1_024_000, 2_048_000, 5_120_000, 30_720_000,
    ];
    let mut regs = new(0x50F0, Gate { register: 1, bit: 2 }, 1).regs(Regs::clone);
    regs.apr = 0x3E;
    for (tbr, top) in (1..=15).zip(top_us) {
        regs.tbr = tbr;
        let periods = regs.periods().unwrap();
        assert_eq!(periods * 1_000_000 / 128_000, top, "AWUTB {tbr}");
    }
    regs.tbr = 0;
    assert_eq!(regs.periods(), None);
    // APRDIV is AWU_APR + 2, section 12.4.2.
    (regs.tbr, regs.apr) = (1, 0x00);
    assert_eq!(regs.periods(), Some(2));
}

/// DS7147 rev 10 table 29: tWU(AH) is 1 µs typical with the main voltage
/// regulator on and the flash operating, 3 µs with the flash in
/// power-down, 48 µs with the regulator off and 50 µs with both, as
/// CLK_ICKR.REGAH and FLASH_CR1.AHALT set them, "Plus 1 LSI clock depending
/// on synchronization", from the interrupt event. DS6120 rev 15 table 29
/// gives the 3 µs for the regulator off and the flash operating, which
/// the model takes for a typo, see [`crate::halt`].
#[test]
fn the_chip_wakes_from_active_halt_after_t_wu_ah() {
    let cases = [(0x00, 0x00, 1), (0x00, 0x04, 3), (0x20, 0x00, 48), (0x20, 0x04, 50)];
    for (ickr, flash_cr1, t_wu) in cases {
        // An interval of 30 s, which does not end in the test.
        let settings = Settings { ickr, flash_cr1, apr: 0x3E, tbr: 0x0F, ..SIX_MS };
        let mut mcu = chip(settings);
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        fall_at_edge(&mut mcu, bench);
        run(&mut mcu, Time::from_ms(2));
        assert_eq!(read(&mut mcu, 0x0001), 1);
        let woken = marked(&mcu, "PD2").unwrap() - EDGE;
        let t_wu = Time::from_us(t_wu);
        let case = format!("REGAH {ickr:#x}, AHALT {flash_cr1:#x}: {woken}");
        assert!(woken >= t_wu && woken <= t_wu + LSI_PERIOD + SLACK, "{case}");
    }
}

/// tWU(AH) is a parameter of the chip for each setting of REGAH and AHALT.
#[test]
fn t_wu_ah_may_be_as_measured_on_a_chip() {
    let measured = Time::from_us(100);
    for (ickr, flash_cr1, setting) in [
        (0x00, 0x00, "REGAH=0,AHALT=0"),
        (0x00, 0x04, "REGAH=0,AHALT=1"),
        (0x20, 0x00, "REGAH=1,AHALT=0"),
        (0x20, 0x04, "REGAH=1,AHALT=1"),
    ] {
        let config = Config::new(stm8s103::device());
        let config = config.param_force(&format!("tWU(AH)({setting})"), measured).unwrap();
        let settings = Settings { ickr, flash_cr1, apr: 0x3E, tbr: 0x0F, ..SIX_MS };
        let mut mcu = chip_with(config, settings);
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        fall_at_edge(&mut mcu, bench);
        run(&mut mcu, Time::from_ms(2));
        let woken = marked(&mcu, "PD2").unwrap() - EDGE;
        let limits = measured..=measured + LSI_PERIOD + SLACK;
        assert!(limits.contains(&woken), "{setting}: {woken}");
    }
}

/// RM0016 rev 14 section 12.4.1: AWUF "is set by hardware when the AWU
/// module generates an interrupt and cleared by reading the AWU_CSR
/// register".
#[test]
fn awuf_is_set_by_the_wakeup_and_cleared_by_a_read() {
    let mut mcu = chip(SIX_MS);
    run(&mut mcu, Time::from_ms(10));
    assert_eq!((read(&mut mcu, 0x0002), read(&mut mcu, 0x0003)), (0x30, 0x10));
}

/// RM0016 rev 14 section 6.4: with CFG_GCR.AL set, "an IRET instruction
/// causes the CPU to go back to WFI/Halt mode", and the AWU wakes the chip
/// again, each time an interval and a wakeup later.
#[test]
fn with_al_set_the_awu_wakes_the_chip_again_and_again() {
    let mut mcu = chip(Settings { gcr: AL, ..ONE_MS });
    run(&mut mcu, Time::from_us(10_500));
    assert_eq!(read(&mut mcu, 0x0000), 10);
}

/// RM0016 rev 14 section 12.3.1: "The counters only start when the MCU
/// enters Active-halt mode". Port D's interrupt wakes the chip first, and
/// the AWU stays quiet in Run mode.
#[test]
fn another_interrupt_wakes_the_chip_and_the_awu_stops() {
    let mut mcu = chip(ONE_MS);
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let pd3 = driver(&mut mcu, bench, "PD3");
    mcu.driver_schedule(pd3, Drive::Low, Time::from_us(500));
    run(&mut mcu, Time::from_ms(3));
    assert_eq!((read(&mut mcu, 0x0000), read(&mut mcu, 0x0001)), (0, 1));
    assert_eq!(read(&mut mcu, 0x50F0), 0x10);
}

/// RM0016 rev 14 section 10.2.3: without AWUEN, HALT enters Halt mode, and
/// the AWU does not wake the chip.
#[test]
fn without_awuen_the_awu_does_not_wake_the_chip() {
    let mut mcu = chip(Settings { csr: 0x00, ..ONE_MS });
    run(&mut mcu, Time::from_ms(5));
    assert_eq!(read(&mut mcu, 0x0000), 0);
}

/// RM0016 rev 14 section 10.2.3: in Active-halt mode the LSI drives "the
/// AWU counters and IWD counter if enabled", and the watchdog runs on as
/// the AWU wakes the chip and lets the LSI go. Section 14.2 gives the
/// timeout as 16 ms at 128 kHz.
#[test]
fn the_iwdg_keeps_the_lsi_running_as_the_awu_lets_it_go() {
    let mut mcu = running(stm8_asm!(
        "int start\n int start\n int start\n int awu\n\
         start: mov 0x50E0, #0xCC\n mov 0x7F60, #0x02\n mov 0x50F1, #0x1E\n\
         mov 0x50F2, #0x03\n mov 0x50F0, #0x10\n halt\n loop: jra loop\n\
         awu: ld a, 0x50F0\n iret"
    ));
    run(&mut mcu, Time::from_ms(15));
    assert_eq!(read(&mut mcu, 0x50B3) & u32::from(IWDGF), 0);
    run(&mut mcu, Time::from_ms(17));
    assert_ne!(read(&mut mcu, 0x50B3) & u32::from(IWDGF), 0);
}

/// RM0016 rev 14 section 12.4.2: AWU_APR "must not be kept at its reset
/// value (0x3F)", at which "The prescaler counter starts to count only if
/// APR[5:0] value is different from its reset value" (section 12.3.1).
#[test]
fn active_halt_with_apr_at_its_reset_value_faults() {
    let mut mcu = running(stm8_asm!("mov 0x50F2, #0x05\n mov 0x50F0, #0x10\n halt"));
    let what = "Active-halt mode with AWU_APR at its reset value, which \"must not be kept\" \
                (RM0016 rev 14 section 12.4.2)";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("AWU", what));
}

/// RM0016 rev 14 section 12.4.1: MSR connects the LSI to a timer's input
/// capture, which is not modelled.
#[test]
fn measuring_the_lsi_faults() {
    let mut mcu = running(stm8_asm!("mov 0x50F0, #0x01\n loop: jra loop"));
    let what = "measuring the LSI with a timer (AWU_CSR.MSR)";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("AWU", what));
}

/// DS6120 rev 15 table 12: OPT4's CKAWUSEL selects the HSE, through its
/// prescaler, for the AWU, as RM0016 rev 14 figure 25 shows. The FLASH refuses
/// it other than as shipped at reset.
#[test]
fn the_awu_on_the_hse_faults() {
    let mut mcu =
        running(stm8_asm!("mov 0x50F1, #0x2E\n mov 0x50F2, #0x05\n mov 0x50F0, #0x10\n halt"));
    // OPT4 and NOPT4, DS6120 rev 15 table 11.
    mcu.write(0x4807, Size::Byte, 0x04).unwrap();
    mcu.write(0x4808, Size::Byte, 0xFB).unwrap();
    let what = "OPT4 or NOPT4 other than as shipped, but for EXTCLK";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("FLASH", what));
}

/// RM0016 rev 14 section 9.9.8 and table 18: CLK_PCKENR2's PCKEN22 gates
/// fMASTER to the AWU, whose counters run on the LSI. What that stops is
/// not modelled.
#[test]
fn active_halt_with_the_awus_gate_closed_faults() {
    let mut mcu = running(stm8_asm!(
        "mov 0x50CA, #0xFB\n mov 0x50F1, #0x2E\n mov 0x50F2, #0x05\n mov 0x50F0, #0x10\n halt"
    ));
    let what = "Active-halt mode with the AWU's clock gate closed (CLK_PCKENR2)";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("AWU", what));
}

/// RM0016 rev 14 section 12.4.1: "If the microcontroller enters
/// Active-halt or Wait mode, the AWU feature wakes up the microcontroller",
/// which is not modelled for Wait mode.
#[test]
fn wfi_with_awuen_set_faults() {
    let mut mcu =
        running(stm8_asm!("mov 0x50F1, #0x2E\n mov 0x50F2, #0x05\n mov 0x50F0, #0x10\n wfi"));
    let what = "WFI with the AWU enabled, which wakes the chip from Wait mode (AWU_CSR.AWUEN)";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), ComponentFault::Unmodelled { what });
}

/// RM0016 rev 14 table 26: AWU_CSR, AWU_APR and AWU_TBR reset to 0x00,
/// 0x3F and 0x00, and section 12.4.1: writing AWUF "does not change its
/// value".
#[test]
fn the_registers_reset_and_keep_awuf_from_writes() {
    let mut mcu = running(stm8_asm!("loop: jra loop"));
    run(&mut mcu, Time::from_us(10));
    let registers = [0x50F0, 0x50F1, 0x50F2].map(|addr| read(&mut mcu, addr));
    assert_eq!(registers, [0x00, 0x3F, 0x00]);
    mcu.write(0x50F0, Size::Byte, 0x30).unwrap();
    mcu.write(0x50F1, Size::Byte, 0x2E).unwrap();
    mcu.write(0x50F2, Size::Byte, 0x0F).unwrap();
    let registers = [0x50F0, 0x50F1, 0x50F2].map(|addr| read(&mut mcu, addr));
    assert_eq!(registers, [0x10, 0x2E, 0x0F]);
}

/// RM0016 rev 14 sections 12.4.1 to 12.4.3: bits 7:6 and 3:1 of AWU_CSR,
/// 7:6 of AWU_APR and 7:4 of AWU_TBR are reserved.
#[test]
fn setting_a_reserved_bit_faults() {
    let reserved = unmodelled_in("AWU", "setting a reserved bit of an AWU register");
    for (addr, value) in [(0x50F0, 0x02), (0x50F0, 0x40), (0x50F1, 0x40), (0x50F2, 0x10)] {
        let mut mcu = running(stm8_asm!("loop: jra loop"));
        assert_eq!(mcu.write(addr, Size::Byte, value), Err(in_u1(reserved.clone())), "{addr:#x}");
    }
}
