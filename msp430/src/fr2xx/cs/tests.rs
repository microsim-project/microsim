//! The clock system of the MSP430FR2433, through firmware. SLAU445I chapter 3.
//!
//! The registers are CSCTL0 at 0180h to CSCTL8 at 0190h, SLASE59F table 6-26.
//! The FLL locks in 1 ms rather than tFLL,lock's typical 280 ms, unless a test
//! says otherwise. Each program first holds the watchdog, as TI's examples
//! do.

use microsim_asm::msp430_asm;
use microsim_core::chip::Memory;
use microsim_core::peripheral::Size;
use microsim_core::sim::{Stop, Time};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};

use crate::bcs::Tick;
use crate::fr2xx::chip::tests::{config, load, named, of_u1, r};
use crate::fr2xx::chip::{Config, Standalone};
use crate::fr2xx::cs::Line;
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
    let config = quick().param("fREFO", Frequency::from_hz(32_000));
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

/// XT1's oscillator has no model, so XT1 never runs. Selected as the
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

/// The chip with the watchdog stopped, which a test drives as a debugger
/// does, the FLL locking in 1 ms. Its loop of 3 cycles, NOP and JMP, ends a
/// run at a cycle that is none of every other one.
fn held() -> Standalone {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc\n again: nop\n jmp again"
    );
    load(quick(), elf)
}

/// Run `mcu` to `time`.
fn go(mcu: &mut Standalone, time: Time) {
    let stop = mcu.run_until(time);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
}

/// Write `value` to `addr` as a debugger does, and give the time of the
/// write: that of the chip's next cycle.
fn written(mcu: &mut Standalone, addr: u32, value: u32) -> Time {
    let time = mcu.chip.clock().time_of_edge(mcu.cycles());
    mcu.write(addr, Size::Half, value).unwrap();
    time
}

/// The time of MCLK's `n`th edge after `time`.
fn mclk_edge(mcu: &Standalone, time: Time, n: u64) -> Time {
    let clock = mcu.chip.clock();
    clock.time_of_edge(clock.edge_at_or_after(time + Time::from_ps(1)) + n - 1)
}

/// The REFO, at 32768 Hz from power-on.
fn refo() -> Tick {
    Tick::new(32_768, Time::ZERO)
}

/// A switch of MCLK's source is synchronised: "The current clock cycle
/// continues until the next rising edge. The clock remains high until the
/// next rising edge of the new clock. The new clock source is selected and
/// continues with a full high period." SLAU445I section 3.2.14 and figure
/// 3-7. Switched to the REFO, SELMS = 001b, DCOCLKDIV's cycle ends at its next
/// edge, and the next cycle at the REFO's edge after the one that MCLK stays
/// high through. SLAU445I table 3-8.
#[test]
fn a_switch_of_mclk_to_the_refo_waits_for_an_edge_of_each_clock() {
    let mut mcu = held();
    go(&mut mcu, Time::from_us(300));
    let at = written(&mut mcu, 0x0188, 0x0101);
    let dco = Tick::new(1_048_576, Time::ZERO);
    assert_eq!(dco.at_or_after(at), at, "the write is at an edge of DCOCLKDIV");
    go(&mut mcu, Time::from_us(500));
    let last = dco.nth_after(at, 1);
    assert_eq!(mclk_edge(&mcu, at, 1), last);
    let hold = refo().nth_after(last, 1);
    assert_eq!(mclk_edge(&mcu, at, 2), refo().nth_after(hold, 1));
    assert_eq!(mclk_edge(&mcu, at, 3), refo().nth_after(hold, 2));
    assert_eq!(mclk(&mcu), 32_768);
}

/// SMCLK, which MCLK's source gives, switches with it: it has DCOCLKDIV's
/// next edge, and then the REFO's after the one that it stays high through.
/// SLAU445I section 3.2.14. MCLK's cycle lasts through both, so the core sees
/// SMCLK as the peripherals that count it do.
#[test]
fn smclk_switches_with_mclk_and_waits_for_an_edge_of_each_clock() {
    let mut mcu = held();
    go(&mut mcu, Time::from_us(300));
    let at = written(&mut mcu, 0x0188, 0x0101);
    let smclk = mcu.chip.shared::<Shared>().clocks.get(Line::Smclk);
    let last = Tick::new(1_048_576, Time::ZERO).nth_after(at, 1);
    let hold = refo().nth_after(last, 1);
    let edges = [1, 2, 3].map(|n| smclk.nth_after(at, n));
    assert_eq!(edges, [last, refo().nth_after(hold, 1), refo().nth_after(hold, 2)]);
}

/// At the factory trim, DCOFTRIMEN clear, the DCO's tap differs from chip to
/// chip, and SLASE59F table 5-6 gives no frequencies for it: CSCTL0 has no
/// known value, and the FLL has no known start from a tap written to it.
#[test]
fn the_dco_s_tap_at_the_factory_trim_has_no_model() {
    let unmodelled = |what| cs(PeripheralFault::Unmodelled { what });
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         wait: bit #0x0300, &0x018e
         jnz wait
         mov &0x0180, r5
         jmp ."
    );
    let what = "the DCO's tap and modulation in CSCTL0 at the factory trim, which differ from \
                chip to chip";
    assert_eq!(fault(elf), unmodelled(what));
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc\n mov #0x0100, &0x0180\n jmp ."
    );
    assert_eq!(fault(elf), unmodelled(FACTORY_START));
}

/// What the FLL faults with as it starts from a DCO whose frequency is not
/// known.
const FACTORY_START: &str = "the FLL locking from a DCO whose frequency the factory trim does \
                             not give, after a change of DCORSEL or the trim, or at a tap \
                             written to CSCTL0: clear CSCTL0 first, as SLAU445I section 3.2.11.1 \
                             says";

/// A change of DCORSEL keeps the DCO's tap and moves its frequency, which at
/// the factory trim is not known: here to DCORSEL = 010b and FLLN = 121 once
/// the FLL has locked, without CSCTL0 cleared, with the FLL disabled meanwhile.
/// SLAU445I section 3.2.11.1.
#[test]
fn a_change_of_dcorsel_without_clearing_csctl0_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         wait: bit #0x0300, &0x018e
         jnz wait
         bis #0x40, sr
         mov #0x0005, &0x0182
         mov #121, &0x0184
         bic #0x40, sr
         jmp ."
    );
    assert_eq!(fault(elf), cs(PeripheralFault::Unmodelled { what: FACTORY_START }));
}

/// SLASE59F table 5-6 says nothing about the software trim at DCOFTRIM 1 to 6,
/// so it faults there without [`Config::dco_trim`]: here DCOFTRIM = 3, the
/// reset value, with DCORSEL = 101b and FLLN = 487.
#[test]
fn the_software_trim_at_a_dcoftrim_without_frequencies_faults() {
    let what = "the DCO's software trim at a DCOFTRIM whose frequencies SLASE59F table 5-6 does \
                not give, 1 to 6, without Config::dco_trim to give them";
    assert_eq!(lock_fault(0x00ba, 487), cs(PeripheralFault::Unmodelled { what }));
}

/// A target beyond the DCO's taps at its DCOFTRIM takes the tap to its end,
/// which sets DCOFFG, SLAU445I section 3.2.11.2: 488 × 32768 Hz is above
/// DCORSEL = 101b's 12.26 MHz at DCOFTRIM = 0 and DCO = 511, SLASE59F table
/// 5-6.
#[test]
fn a_target_beyond_the_taps_of_the_dcoftrim_faults() {
    let what = "an FLL target at the lowest or highest of the DCO's taps at its DCOFTRIM, which \
                sets DCOFFG (SLAU445I section 3.2.11.2)";
    assert_eq!(lock_fault(0x008a, 487), cs(PeripheralFault::Unmodelled { what }));
}

/// [`LOCK`], then CSCTL0 in R7.
const LOCK_TAP: &[u8] = msp430_asm!(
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
     mov &0x0180, r7
     jmp ."
);

/// With the software trim at DCOFTRIM = 7 and DCORSEL = 001b, the DCO runs
/// from 2.525 MHz at DCO = 0 to 4.25 MHz at DCO = 511, SLASE59F table 5-6,
/// each tap the same factor above the last, SLAU445I section 3.2.6. The FLL
/// locks 122 × 32768 Hz, FLLN = 121, between DCO = 450 at 3.9955 MHz and 451
/// at 3.9995 MHz, which MOD mixes as "t = (32 – MOD) × tDCO + MOD ×
/// tDCO+1", section 3.2.7: MOD = 30. CSCTL0 reads them.
#[test]
fn csctl0_reads_the_tap_and_modulation_that_the_fll_locks_at() {
    let mut mcu = load(quick(), LOCK_TAP);
    for (addr, value) in [(SETTINGS, 0x00f3_u16), (SETTINGS + 2, 121)] {
        mcu.mem.debug_write(addr, Size::Half, value.into()).unwrap().unwrap();
    }
    let stop = mcu.run_until(RUN);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    assert_eq!(r(&mcu, 7), 30 << 9 | 450);
    assert_eq!(mclk(&mcu), 122 * 32_768);
}

/// A tap written to CSCTL0 starts the FLL from its frequency: with the
/// frequencies of
/// [`csctl0_reads_the_tap_and_modulation_that_the_fll_locks_at`],
/// DCO = 450 with MOD = 31 is above 122 × 32768 Hz, too fast, which sets
/// FLLULIFG, and with MOD = 29 below it, too slow. SLAU445I sections 3.2.7
/// and 3.2.9, and table 3-11.
#[test]
fn the_fll_starts_from_the_frequency_of_a_tap_written_to_csctl0() {
    let mcu = ran(
        quick(),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             bis #0x40, sr
             mov #0x00f3, &0x0182
             mov #121, &0x0184
             bic #0x40, sr
             mov #0x3fc2, &0x0180
             mov &0x018e, r5
             bic #0x0010, &0x018e
             mov #0x3bc2, &0x0180
             mov &0x018e, r6
             jmp ."
        ),
    );
    assert_eq!(r(&mcu, 5) & 0x0310, 0x0210);
    assert_eq!(r(&mcu, 6) & 0x0310, 0x0100);
}

/// The lowest tap is a boundary, which sets DCOFFG, SLAU445I section
/// 3.2.11.2: with the REFO at 32809 Hz, 77 × that, FLLN = 76, is 2.5263 MHz,
/// half a tap above DCOFTRIM = 7's 2.525 MHz at DCO = 0 with DCORSEL = 001b,
/// SLASE59F table 5-6.
#[test]
fn a_target_at_the_lowest_tap_faults() {
    let config = quick().param("fREFO", Frequency::from_hz(32_809)).unwrap();
    let fault = of_u1(locking(config, 0x00f3, 76).run_until(RUN).unwrap_err());
    let what = "an FLL target at the lowest or highest of the DCO's taps at its DCOFTRIM, which \
                sets DCOFFG (SLAU445I section 3.2.11.2)";
    assert_eq!(fault, cs(PeripheralFault::Unmodelled { what }));
}

/// DCOFTRIM is "bypassed" without DCOFTRIMEN, SLAU445I table 3-5: a change of
/// it leaves the FLL locked.
#[test]
fn dcoftrim_without_dcoftrimen_changes_nothing() {
    let mcu = ran(
        quick(),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             wait: bit #0x0300, &0x018e
             jnz wait
             mov #0x0013, &0x0182
             mov &0x018e, r5
             jmp ."
        ),
    );
    assert_eq!(r(&mcu, 5) & 0x0300, 0);
}

/// "When the FLL is disabled, the DCO runs at the previously selected tap",
/// SLAU445I section 3.2.8: CSCTL0 cleared with SCG0 set reads 0, even at the
/// factory trim.
#[test]
fn csctl0_cleared_while_the_fll_is_disabled_reads_0() {
    let mcu = ran(
        quick(),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             bis #0x40, sr
             mov #0, &0x0180
             mov #0xffff, r5
             mov &0x0180, r5
             jmp ."
        ),
    );
    assert_eq!(r(&mcu, 5), 0);
}

/// The DCO's tap is not known while the FLL moves it, SLAU445I section 3.2.6.
#[test]
fn csctl0_while_the_fll_locks_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis #0x40, sr
         mov #0x00f3, &0x0182
         mov #121, &0x0184
         bic #0x40, sr
         mov &0x0180, r5
         jmp ."
    );
    let what = "the DCO's tap in CSCTL0 while the FLL locks, whose way to its target the \
                documents do not give";
    assert_eq!(fault(elf), cs(PeripheralFault::Unmodelled { what }));
}

/// "When the FLL is disabled, the DCO runs at the previously selected tap",
/// SLAU445I section 3.2.8, at a frequency that the model does not run MCLK
/// at: a tap written then faults, here DCO = 256 with SCG0 set.
#[test]
fn a_tap_written_while_the_fll_is_disabled_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis #0x40, sr
         mov #0x00f3, &0x0182
         mov #0x0100, &0x0180
         jmp ."
    );
    let what =
        "a tap written to CSCTL0 while the FLL is disabled, at which the DCO runs without it";
    assert_eq!(fault(elf), cs(PeripheralFault::Unmodelled { what }));
}

/// MOD mixes a tap with the one above, SLAU445I section 3.2.7, which DCO =
/// 511 does not have.
#[test]
fn a_modulation_at_the_highest_tap_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis #0x40, sr
         mov #0x00f3, &0x0182
         mov #121, &0x0184
         bic #0x40, sr
         mov #0x03ff, &0x0180
         jmp ."
    );
    let what = "a MOD above 0 at the DCO's highest tap, which has no tap above it to mix with";
    assert_eq!(fault(elf), cs(PeripheralFault::Unmodelled { what }));
}

/// A tap written to CSCTL0 above the target starts the FLL too fast, and
/// the DCO above fSYSTEM's 16 MHz, SLASE59F section 5.3, is a finding: with
/// DCOFTRIM = 7 and DCORSEL = 100b, DCO = 400 runs at about 20.2 MHz, from
/// 13.85 MHz at DCO = 0 to 22.5 MHz at 511, SLASE59F table 5-6, for a target
/// of 488 × 32768 Hz.
#[test]
fn a_dco_started_above_16_mhz_is_a_finding() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0xa510, &0x01a0
         bis #0x40, sr
         mov #0x10, &0x0186
         mov #0, &0x0180
         mov #0x00f9, &0x0182
         mov #487, &0x0184
         nop
         nop
         nop
         bic #0x40, sr
         wait: bit #0x0300, &0x018e
         jnz wait
         mov #400, &0x0180
         jmp ."
    );
    let ComponentFault::Finding { kind, by, .. } = fault(elf) else { panic!("no finding") };
    assert_eq!((kind, by), (FindingKind::SpeedGrade, "the clock system"));
}

/// The FLL that has to come down to a lower target reads too fast,
/// FLLUNLOCK = 10b, which sets FLLULIFG, and logs FLLUNLOCKHIS = 10b as it
/// locks, SLAU445I table 3-11 and figure 3-4: here from 2^21 Hz to 60 ×
/// 32768 Hz, with FLLN = 59, after the lock after a reset, whose 01b R5
/// clears. tFLL,lock, SLASE59F table 5-5, gives the lock time without saying
/// where the DCO starts from, so it is the time from above too.
#[test]
fn the_fll_coming_down_to_its_target_reads_too_fast_until_it_locks() {
    let mcu = ran(
        config().param("tFLL,lock", Time::from_us(500)).unwrap(),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             wait: bit #0x0300, &0x018e
             jnz wait
             bic #0x0c00, &0x018e
             mov #59, &0x0184
             mov &0x018e, r5
             again: bit #0x0300, &0x018e
             jnz again
             mov &0x018e, r6
             jmp ."
        ),
    );
    assert_eq!(r(&mcu, 5) & 0x0f10, 0x0210);
    assert_eq!(r(&mcu, 6) & 0x0f00, 0x0800);
    assert_eq!(mclk(&mcu), 60 * 32_768);
}

/// FLLULPUC makes FLLULIFG a PUC, SLAU445I table 3-11, which has no model.
#[test]
fn fllulpuc_as_the_fll_starts_too_fast_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         wait: bit #0x0300, &0x018e
         jnz wait
         bis #0x1000, &0x018e
         mov #59, &0x0184
         jmp ."
    );
    let what = "FLLULPUC as the FLL starts from above its target, which sets FLLULIFG";
    assert_eq!(fault(elf), cs(PeripheralFault::Unmodelled { what }));
}

/// FLLWARNEN sets OFIFG "If FLLUNLOCKHIS is not equal to 00", SLAU445I table
/// 3-11, or "when FLLUNLOCKHIS changes to unlock", section 3.2.9. With
/// FLLUNLOCKHIS 01b, as after the FLL locked, the two differ.
#[test]
fn fllwarnen_with_an_unlock_logged_is_undefined() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         wait: bit #0x0300, &0x018e
         jnz wait
         bis #0x2000, &0x018e
         jmp ."
    );
    let what = "FLLWARNEN with FLLUNLOCKHIS other than 00b, which sets OFIFG by SLAU445I table \
                3-11, and not until the FLL unlocks again by figure 3-4";
    assert_eq!(fault(elf), cs(PeripheralFault::Undefined { what }));
}

/// FLLWARNEN with FLLUNLOCKHIS cleared reads back and sets nothing while the
/// FLL stays locked, SLAU445I table 3-11. The REFO is the FLL's reference, so
/// that XT1OFFG, cleared, does not set OFIFG again.
#[test]
fn fllwarnen_keeps_ofifg_clear_while_the_fll_stays_locked() {
    let mcu = ran(
        quick(),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             wait: bit #0x0300, &0x018e
             jnz wait
             mov #0x10, &0x0186
             bic #0x0c02, &0x018e
             bic #0x0002, &0x0102
             bis #0x2000, &0x018e
             mov #100, r4
             delay: dec r4
             jnz delay
             mov &0x018e, r5
             mov &0x0102, r6
             jmp ."
        ),
    );
    assert_eq!(r(&mcu, 5) & 0x2c00, 0x2000);
    assert_eq!(r(&mcu, 6) & 0x0002, 0);
}

/// Which unlock sets OFIFG with FLLWARNEN, and when, SLAU445I section 3.2.9
/// and table 3-11 do not agree on: an unlock with it set faults.
#[test]
fn fllwarnen_as_the_fll_unlocks_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         wait: bit #0x0300, &0x018e
         jnz wait
         bic #0x0c00, &0x018e
         bis #0x2000, &0x018e
         mov #0, &0x0180
         jmp ."
    );
    let what = "FLLWARNEN as the FLL unlocks, which sets OFIFG as it locks again by SLAU445I \
                figure 3-4, and as FLLUNLOCKHIS is set by table 3-11";
    assert_eq!(fault(elf), cs(PeripheralFault::Unmodelled { what }));
}

/// The DCO's frequencies of a unit, for DCORSEL = 101b: those of SLASE59F
/// table 5-6 at DCOFTRIM 0 and 7, and the same factor apart at each step of
/// DCOFTRIM between them, as if measured.
fn measured_16_mhz() -> Config {
    let (lowest, highest): ((f64, f64), (f64, f64)) = ((7.46e6, 17.93e6), (12.26e6, 29.1e6));
    let at =
        |(zero, seven): (f64, f64), trim: i32| zero * (seven / zero).powf(f64::from(trim) / 7.0);
    (1..7).fold(quick(), |config, trim| {
        let tap = |ends| Frequency::from_hz(at(ends, trim) as u64);
        config.dco_trim((5, trim as u8), tap(lowest), tap(highest)).unwrap()
    })
}

/// SLAU445I section 3.2.11.2's software trim, steps 1 to 15, for 16 MHz,
/// FLLN = 487, from DCOFTRIM = 3 as TI's example starts. The taps that the FLL
/// locks at are 402 at DCOFTRIM = 3, 272 at 4 and 142 at 5, where they cross
/// 256, so DCOFTRIM = 4 is the closest, with MOD = 25, and the FLL locks there
/// again. A tap of 256 at DCOFTRIM = 5 is about 17.8 MHz, above SLASE59F
/// section 5.3's 16 MHz, which is a finding the test allows.
#[test]
fn the_software_trim_finds_the_dcoftrim_closest_to_the_middle_tap() {
    let mut mcu = load(measured_16_mhz(), TRIM);
    mcu.sim.allow(FindingKind::SpeedGrade);
    let stop = mcu.run_until(Time::from_ms(20));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    assert_eq!(r(&mcu, 14), 25 << 9 | 272);
    assert_eq!(r(&mcu, 15) & 0x00f0, 0x00c0);
    assert_eq!(mclk(&mcu), 488 * 32_768);
}

/// SLAU445I section 3.2.11.2's software trim. R7 has the last tap, R8 this
/// one, R9 the least distance from 256 so far, with CSCTL0 in R10 and CSCTL1 in
/// R11, and R5 is set as the taps cross 256. R14 has CSCTL0 and R15 CSCTL1
/// once the FLL has locked at the end.
const TRIM: &[u8] = msp430_asm!(
    cpu = "msp430x",
    base = "0xc400",
    "mov #0x5a80, &0x01cc
     mov #0xa510, &0x01a0
     bis #0x40, sr
     mov #0x10, &0x0186
     mov #0x00ba, &0x0182
     mov #487, &0x0184
     nop
     nop
     nop
     bic #0x40, sr
     mov #0xffff, r7
     mov #0xffff, r8
     mov #0xffff, r9
 again:
     mov #0x0100, &0x0180
 clear:
     bic #0x0001, &0x018e
     bit #0x0001, &0x018e
     jnz clear
     mov #4000, r4
 delay:
     dec r4
     jnz delay
 poll:
     bit #0x0001, &0x018e
     jnz read
     bit #0x0300, &0x018e
     jnz poll
 read:
     mov &0x0180, r14
     mov &0x0182, r15
     mov r8, r7
     mov r14, r8
     and #0x01ff, r8
     mov r15, r12
     and #0x0070, r12
     clr r5
     cmp #256, r8
     jhs above
     mov #256, r13
     sub r8, r13
     cmp #0xffff, r7
     jeq lower
     cmp #256, r7
     jlo lower
     mov #1, r5
     jmp record
 lower:
     sub #0x0010, r12
     jmp trim
 above:
     mov r8, r13
     sub #256, r13
     cmp #256, r7
     jhs higher
     mov #1, r5
     jmp record
 higher:
     add #0x0010, r12
 trim:
     mov r15, r6
     and #0xff8f, r6
     bis r12, r6
     mov r6, &0x0182
 record:
     cmp r9, r13
     jhs next
     mov r14, r10
     mov r15, r11
     mov r13, r9
 next:
     tst r5
     jz again
     mov r10, &0x0180
     mov r11, &0x0182
 locking:
     bit #0x0300, &0x018e
     jnz locking
     mov &0x0180, r14
     mov &0x0182, r15
     jmp ."
);

/// [`Config::dco_trim`] takes a DCORSEL and DCOFTRIM that the chip has, and a
/// lowest tap below the highest.
#[test]
fn dco_trim_refuses_what_the_chip_does_not_have() {
    let hz = Frequency::from_hz;
    assert!(quick().dco_trim((6, 0), hz(1), hz(2)).is_err());
    assert!(quick().dco_trim((0, 8), hz(1), hz(2)).is_err());
    assert!(quick().dco_trim((0, 1), hz(2), hz(2)).is_err());
    assert!(quick().dco_trim((0, 1), hz(0), hz(2)).is_err());
    assert!(quick().dco_trim((0, 1), hz(1), hz(2)).is_ok());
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
