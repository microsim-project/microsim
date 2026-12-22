//! The clock system of the MSP430FR2433, through firmware. SLAU445I chapter 3.
//!
//! The registers are CSCTL0 at 0180h to CSCTL8 at 0190h, SLASE59F table 6-26.
//! The FLL locks in 1 ms rather than tFLL,lock's typical 280 ms, unless a test
//! says otherwise. Each program first holds the watchdog, as TI's examples
//! do, since a change of SMCLK while the watchdog counts it has no model.

use microsim_asm::msp430_asm;
use microsim_core::chip::Memory;
use microsim_core::peripheral::Size;
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};

use crate::fr2xx::chip::tests::{config, load, named, of_u1, r};
use crate::fr2xx::chip::{Config, Standalone};
use crate::fr2xx::sfr::{IFG1, ifg1};
use crate::fr2xx::sys::Shared;

/// How long a program here runs: past the FLL's lock.
const RUN: Time = Time::from_us(1_500);

/// The chip, with the FLL locking in 1 ms.
fn quick() -> Config {
    config().param("tFLL,lock", Time::from_ms(1)).unwrap()
}

/// The chip `config` after it ran `elf` to its end, the `jmp .` it loops on.
fn ran(config: Config, elf: &[u8]) -> Standalone {
    let mut mcu = load(config, elf);
    let stop = mcu.run_until(RUN);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    let pc = mcu.cpu.cpu.registers().pc();
    assert_eq!((mcu.mem.peek(pc), mcu.mem.peek(pc + 1)), (Some(0xFF), Some(0x3F)), "{pc:#x}");
    mcu
}

/// The fault that `elf` stops with.
fn fault(elf: &[u8]) -> ComponentFault {
    of_u1(load(quick(), elf).run_until(RUN).unwrap_err())
}

/// The clock system's fault.
fn cs(fault: PeripheralFault) -> ComponentFault {
    named("CS", fault)
}

/// MCLK's frequency, which is the chip's clock's, in Hz.
fn mclk(mcu: &Standalone) -> u64 {
    mcu.chip.clock().hz()
}

/// The FLL locked as TI's examples do it, SLAU445I section 3.2.11.1: with a
/// wait state for FRAM above 8 MHz, the FLL disabled, the REFO selected as its
/// reference, CSCTL0 cleared, DCORSEL and FLLN set, three NOPs, the FLL
/// enabled, and FLLUNLOCK polled. CSCTL1 and CSCTL2 are the words at
/// [`SETTINGS`]. R5 has CSCTL7 as the FLL is enabled, and R6 once it has
/// locked.
const LOCK: &[u8] = msp430_asm!(
    cpu = "msp430x",
    base = "0xc400",
    "mov #0x5a80, &0x01cc
     mov #0xa510, &0x01a0
     bis #0x40, sr
     mov #0x10, &0x0186
     mov #0, &0x0180
     mov &0xc480, &0x0182
     mov &0xc482, &0x0184
     nop
     nop
     nop
     bic #0x40, sr
     mov &0x018e, r5
     wait: bit #0x0300, &0x018e
     jnz wait
     mov &0x018e, r6
     jmp ."
);

/// Where [`LOCK`] finds CSCTL1 and CSCTL2.
const SETTINGS: u32 = 0xC480;

/// The chip `config` with [`LOCK`] loaded, to lock with `csctl1` and
/// `csctl2`.
fn locking(config: Config, csctl1: u16, csctl2: u16) -> Standalone {
    let mut mcu = load(config, LOCK);
    for (addr, value) in [(SETTINGS, csctl1), (SETTINGS + 2, csctl2)] {
        mcu.mem.debug_write(addr, Size::Half, value.into()).unwrap().unwrap();
    }
    mcu
}

/// The chip `config` once [`LOCK`] has locked with `csctl1` and `csctl2`.
fn locked(config: Config, csctl1: u16, csctl2: u16) -> Standalone {
    let mut mcu = locking(config, csctl1, csctl2);
    let stop = mcu.run_until(RUN);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    assert_ne!(r(&mcu, 6), 0, "locked");
    mcu
}

/// The fault that [`LOCK`] stops with, locking with `csctl1` and `csctl2`.
fn lock_fault(csctl1: u16, csctl2: u16) -> ComponentFault {
    of_u1(locking(quick(), csctl1, csctl2).run_until(RUN).unwrap_err())
}

/// After a PUC, MCLK is DCOCLKDIV, which the FLL locks to (FLLN + 1) × the
/// REFO, FLLN being 31: 1048576 Hz. SLAU445I sections 3.2 and 3.2.6, and
/// table 3-6.
#[test]
fn mclk_after_a_reset_is_32_times_the_refo() {
    let mcu =
        ran(quick(), msp430_asm!(cpu = "msp430x", base = "0xc400", "mov #0x5a80, &0x01cc\n jmp ."));
    assert_eq!(mclk(&mcu), 1_048_576);
}

/// fDCOCLKDIV = (FLLN + 1) × fFLLREFCLK, here with DCORSEL = 000b for 1 MHz
/// and FLLN = 30. SLAU445I section 3.2.6.
#[test]
fn the_fll_locks_mclk_to_the_refo_at_1_mhz() {
    let mcu = locked(quick(), 0x0031, 30);
    assert_eq!(mclk(&mcu), 31 * 32_768);
}

/// DCORSEL = 011b for 8 MHz and FLLN = 243, as in TI's examples.
#[test]
fn the_fll_locks_mclk_to_the_refo_at_8_mhz() {
    let mcu = locked(quick(), 0x0037, 243);
    assert_eq!(mclk(&mcu), 244 * 32_768);
}

/// DCORSEL = 101b for 16 MHz and FLLN = 487, as in TI's examples.
#[test]
fn the_fll_locks_mclk_to_the_refo_at_16_mhz() {
    let mcu = locked(quick(), 0x003b, 487);
    assert_eq!(mclk(&mcu), 488 * 32_768);
}

/// MCLK follows the REFO's frequency, fREFO, which SLASE59F table 5-7 gives
/// within ±3.5 %.
#[test]
fn the_fll_follows_the_refo_s_frequency() {
    let config = quick().param("fREFO", microsim_core::units::Frequency::from_hz(32_000));
    let mcu = locked(config.unwrap(), 0x0037, 243);
    assert_eq!(mclk(&mcu), 244 * 32_000);
}

/// FLLUNLOCK reads 01b, "DCOCLK is currently too slow", while the FLL locks
/// from the DCO's lowest tap, and 00b once it has. FLLUNLOCKHIS logs the 01b
/// as it locks, figure 3-4. SLAU445I table 3-11.
#[test]
fn fllunlock_reads_too_slow_until_the_fll_locks() {
    let mcu = locked(quick(), 0x0037, 243);
    assert_eq!(r(&mcu, 5) & 0x0300, 0x0100);
    assert_eq!(r(&mcu, 6) & 0x0F00, 0x0400);
}

/// The FLL takes tFLL,lock to lock, 280 ms typical in SLASE59F table 5-5.
#[test]
fn the_fll_locks_after_its_lock_time() {
    let config = || config().param("tFLL,lock", Time::from_ms(3)).unwrap();
    let polling = |us| {
        let mut mcu = locking(config(), 0x0037, 243);
        mcu.run_until(Time::from_us(us)).unwrap();
        r(&mcu, 6)
    };
    assert_eq!(polling(2_990), 0, "still polling");
    assert_ne!(polling(3_100), 0, "locked");
}

/// After a reset the FLL locks too: FLLUNLOCKHIS reads 01b, its value after
/// a POR, and logs 01b again once the FLL locks. SLAU445I table 3-11.
#[test]
fn the_fll_locks_after_a_reset() {
    let mcu = ran(
        quick(),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov &0x018e, r5
             bic #0x0c00, &0x018e
             wait: bit #0x0300, &0x018e
             jnz wait
             mov &0x018e, r6
             jmp ."
        ),
    );
    assert_eq!(r(&mcu, 5) & 0x0F00, 0x0500);
    assert_eq!(r(&mcu, 6) & 0x0F00, 0x0400);
}

/// SCG0 disables the FLL, SLAU445I section 3.2.8, so it does not lock while
/// it is set.
#[test]
fn the_fll_does_not_lock_while_scg0_is_set() {
    let mcu = ran(
        quick(),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             bis #0x40, sr
             mov #400, r7
             wait: dec r7
             jnz wait
             mov &0x018e, r5
             jmp ."
        ),
    );
    assert_eq!(r(&mcu, 5) & 0x0300, 0x0100);
}

/// The registers' reset values, SLAU445I table 3-3: CSCTL1 0033h, CSCTL2
/// 101Fh, CSCTL3 0000h, CSCTL4 0100h, CSCTL5 1000h, CSCTL6 08C1h, CSCTL8 0007h.
/// CSCTL7 is 0740h but for XT1OFFG, see below, and its FLLUNLOCK as the FLL
/// locks.
#[test]
fn the_registers_read_as_after_reset() {
    let mcu = ran(
        quick(),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov &0x0182, r4
             mov &0x0184, r5
             mov &0x0186, r6
             mov &0x0188, r7
             mov &0x018a, r8
             mov &0x018c, r9
             mov &0x018e, r10
             mov &0x0190, r11
             jmp ."
        ),
    );
    let registers = [4, 5, 6, 7, 8, 9, 10, 11].map(|n| r(&mcu, n));
    let reset = [0x0033, 0x101F, 0x0000, 0x0100, 0x1000, 0x08C1, 0x0542, 0x0007];
    assert_eq!(registers, reset);
}

/// The chip is built without its pins, so XT1 never runs. Selected as the
/// FLL's reference, which it is after a reset, it has a fault, which sets
/// XT1OFFG, and the REFO takes its place. XT1OFFG is set again as firmware
/// clears it while the fault lasts, and the fault sets OFIFG. SLAU445I
/// section 3.2.13.
#[test]
fn xt1_without_a_crystal_sets_its_fault_flag_until_the_refo_replaces_it() {
    let mcu = ran(
        quick(),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov &0x018e, r5
             bic #0x0002, &0x018e
             mov &0x018e, r6
             mov #0x0010, &0x0186
             bic #0x0002, &0x018e
             mov &0x018e, r7
             jmp ."
        ),
    );
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n) & 0x0002), [0x0002, 0x0002, 0]);
    assert_ne!(mcu.chip.shared::<Shared>().sfr[IFG1] & ifg1::OFIFG, 0);
}

/// "If MCLK is sourced from XT1 in LF mode, an oscillator fault causes MCLK
/// to be automatically switched to the REFO", SLAU445I section 3.2.13.
#[test]
fn mclk_from_xt1_without_a_crystal_runs_from_the_refo() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc\n mov #0x0102, &0x0188\n jmp ."
    );
    assert_eq!(mclk(&ran(quick(), elf)), 32_768);
}

/// SELMS = 001b selects the REFO and 011b the VLO, divided by DIVM, 001b
/// being ÷2. SLAU445I tables 3-8 and 3-9.
#[test]
fn selms_and_divm_select_and_divide_mclk() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc\n mov #0x0101, &0x0188\n jmp ."
    );
    assert_eq!(mclk(&ran(quick(), elf)), 32_768);
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x1001, &0x018a
         mov #0x0103, &0x0188
         jmp ."
    );
    assert_eq!(mclk(&ran(quick(), elf)), 5_000);
}

/// The DCO's taps differ from chip to chip, SLASE59F table 5-6.
#[test]
fn the_dco_s_tap_has_no_model() {
    let unmodelled = |what| cs(PeripheralFault::Unmodelled { what });
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc\n mov &0x0180, r5\n jmp ."
    );
    let what = "the DCO's tap and modulation in CSCTL0, which differ from chip to chip";
    assert_eq!(fault(elf), unmodelled(what));
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc\n mov #0x0100, &0x0180\n jmp ."
    );
    let what = "writing the DCO's tap or modulation in CSCTL0 other than clearing it";
    assert_eq!(fault(elf), unmodelled(what));
}

/// SLAU445I section 3.2.11.1 recommends the factory trim only for a target at
/// DCORSEL's nominal frequency. DCORSEL = 000b, 1 MHz, with FLLN = 63 asks for
/// 2 MHz.
#[test]
fn a_target_far_from_dcorsel_s_frequency_faults() {
    let what = "an FLL target more than 5 % from the nominal frequency of DCORSEL, which the DCO \
                may not reach with its factory trim (SLAU445I section 3.2.11.1)";
    assert_eq!(lock_fault(0x0031, 63), cs(PeripheralFault::Unmodelled { what }));
}

/// SLASE59F table 5-6 gives the DCO's frequencies only at DCOFTRIM 0 and 7.
#[test]
fn the_software_trim_has_no_model() {
    let what = "the DCO's software trim, DCOFTRIMEN, whose frequencies SLASE59F table 5-6 gives \
                only for DCOFTRIM 0 and 7";
    assert_eq!(lock_fault(0x00b7, 243), cs(PeripheralFault::Unmodelled { what }));
}

/// CSCTL0 is cleared "to avoid a frequency above specification due to
/// temperature or supply voltage drift", SLAU445I section 3.2.11.1. The FLL
/// that has to come down to a lower target is not modelled: here from 2^21 Hz
/// to 60 × 32768 Hz, with FLLD = 0 and FLLN = 59.
#[test]
fn locking_down_to_a_lower_target_without_clearing_csctl0_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         wait: bit #0x0300, &0x018e
         jnz wait
         mov #59, &0x0184
         jmp ."
    );
    let what = "the FLL locking from a DCO at or above its target, which the documents do not \
                give the time of: clear CSCTL0 first, as SLAU445I section 3.2.11.1 says";
    assert_eq!(fault(elf), cs(PeripheralFault::Unmodelled { what }));
}

/// "Writing zero to FLLN causes N to be set to 1", SLAU445I table 3-6.
#[test]
fn flln_written_as_0_is_1() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis #0x40, sr
         mov #0x1000, &0x0184
         mov &0x0184, r5
         jmp ."
    );
    assert_eq!(r(&ran(quick(), elf), 5), 0x1001);
}

/// fSYSTEM is at most 16 MHz, SLASE59F section 5.3. FLLN = 511 with
/// DCORSEL = 101b asks for 512 × 32768 Hz, 16.8 MHz.
#[test]
fn an_mclk_above_16_mhz_is_a_finding() {
    let ComponentFault::Finding { kind, by, .. } = lock_fault(0x003b, 511) else {
        panic!("no finding")
    };
    assert_eq!((kind, by), (FindingKind::SpeedGrade, "the clock system"));
}

/// The MSP430FR2433's clock system is not the enhanced one, SLASE59F section
/// 6.10.2: DCORSEL 110b, REFOLP and an ACLK from the VLO are undefined, as
/// are reserved settings.
#[test]
fn settings_of_the_enhanced_clock_system_are_undefined() {
    let cases: [(&[u8], &str); 5] = [
        (
            msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0x5a80, &0x01cc\n mov #0x003d, &0x0182\n jmp ."
            ),
            "DCORSEL above 101b, which only the enhanced clock system has",
        ),
        (
            msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0x5a80, &0x01cc\n mov #0x0090, &0x0186\n jmp ."
            ),
            "REFOLP, which only the enhanced clock system has",
        ),
        (
            msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0x5a80, &0x01cc\n mov #0x0200, &0x0188\n jmp ."
            ),
            "SELA 10b or 11b, which the MSP430FR2433's ACLK does not have",
        ),
        (
            msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0x5a80, &0x01cc\n mov #0x6000, &0x0184\n jmp ."
            ),
            "FLLD 110b or 111b, which SLAU445I table 3-6 reserves",
        ),
        (
            msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0x5a80, &0x01cc\n mov #0x0011, &0x0186\n jmp ."
            ),
            "FLLREFDIV other than 0, which is written as 0 where XT1 takes only 32 kHz",
        ),
    ];
    for (elf, what) in cases {
        assert_eq!(fault(elf), cs(PeripheralFault::Undefined { what }));
    }
}

/// CSCTL8's bits are `-(1)`, reset only by a POR, SLAU445I figure 3-16: a
/// PUC, here by a fetch from the peripherals' addresses, keeps them.
#[test]
fn a_puc_keeps_the_clock_request_enables() {
    let mcu = ran(
        quick(),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             cmp #0, &0x0190
             jz done
             mov #0, &0x0190
             br #0x0200
             done: mov &0x0190, r5
             mov &0x015e, r6
             jmp ."
        ),
    );
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0, 0x02));
}
