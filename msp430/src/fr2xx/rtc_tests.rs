//! The RTC counter of the MSP430FR2433, through firmware. SLAU445I chapter 15.
//!
//! RTCCTL is at 0300h, RTCIV at 0304h, RTCMOD at 0308h and RTCCNT at 030Ch,
//! SLASE59F table 6-34. The RTC's interrupt is vector 52, at 0FFE8h, table
//! 6-2. RTCSS 01b is SMCLK and 11b the VLO, table 6-7. The programs stop the
//! watchdog first. Those that toggle P1.0 clear LOCKLPM5. The VLO runs at its
//! typical 10 kHz, and the FLL locks in 1 ms, unless a test says otherwise.

use microsim_asm::msp430_asm;
use microsim_core::chip::Memory;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};

use crate::fr2xx::chip::Standalone;
use crate::fr2xx::chip::tests::{config, load, named, of_u1, r};

/// SMCLK's frequency after a reset, DCOCLKDIV: 32 times the REFO's 32768 Hz.
const SMCLK_HZ: f64 = 1_048_576.0;

/// The chip with `elf` loaded, the FLL locking in 1 ms.
fn chip(elf: &[u8]) -> Standalone {
    load(config().param("tFLL,lock", Time::from_ms(1)).unwrap(), elf)
}

/// The chip after it ran `elf` to `us` µs after power-on.
fn run_to(elf: &[u8], us: u64) -> Standalone {
    let mut mcu = chip(elf);
    mcu.run_until(Time::from_us(us)).unwrap();
    mcu
}

/// The fault that `elf` stops with within 10 ms.
fn fault(elf: &[u8]) -> ComponentFault {
    of_u1(chip(elf).run_until(Time::from_ms(10)).unwrap_err())
}

/// Whether `fault` is the RTC's undefined behaviour `what`.
fn undefined(fault: &ComponentFault, what: &'static str) {
    assert_eq!(*fault, named("RTC", PeripheralFault::Undefined { what }));
}

/// The times at which P1.0 changed between low and high.
fn toggles(mcu: &Standalone) -> Vec<Time> {
    let history = mcu.nets().history(mcu.pad("P1.0").unwrap());
    let driven = history.iter().filter(|(_, level)| matches!(level, Level::Low | Level::High));
    let mut changes: Vec<(Time, Level)> = Vec::new();
    for &(time, level) in driven {
        if changes.last().is_none_or(|&(_, last)| last != level) {
            changes.push((time, level));
        }
    }
    changes.into_iter().skip(1).map(|(time, _)| time).collect()
}

/// The cycles of SMCLK between successive times.
fn smclk_spans(times: &[Time]) -> Vec<u64> {
    let cycles = |span: Time| (span.as_ps() as f64 * SMCLK_HZ / 1e12).round() as u64;
    times.windows(2).map(|pair| cycles(pair[1] - pair[0])).collect()
}

/// The program that waits for the FLL to lock, has the RTC count SMCLK
/// with `RTCPS` = `ps` from RTCSR and RTCMOD = `modulo`, and toggles P1.0 at
/// each overflow, run for `us` µs. The handler reads RTCIV to clear RTCIFG.
fn overflows_on_smclk(ps: u16, modulo: u16, us: u64) -> Vec<Time> {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         mov.b #0, &0x0202
         bis.b #1, &0x0204
         bic #1, &0x0130
         wait: bit #0x0300, &0x018e
         jnz wait
         mov &0xc500, &0x0308
         mov &0xc502, &0x0300
         eint
         jmp .
     isr:
         mov &0x0304, r14
         xor.b #1, &0x0202
         reti
         .section .vectors, \"a\"
         .space 2 * 52
         .word isr
         "
    ));
    let ctl = 0x1042 | ps << 8;
    mcu.mem.debug_write(0xC500, Size::Half, modulo.into()).unwrap().unwrap();
    mcu.mem.debug_write(0xC502, Size::Half, ctl.into()).unwrap().unwrap();
    mcu.run_until(Time::from_us(us)).unwrap();
    toggles(&mcu)
}

// ---- registers ----

/// After a brownout, as at power-on, RTCMOD is BEEFh and RTCCTL, RTCIV and
/// RTCCNT are 0. SLAU445I table 15-1.
#[test]
fn rtcmod_resets_to_beef_and_the_other_registers_to_0() {
    let mcu = run_to(
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov &0x0300, r5
             mov &0x0304, r6
             mov &0x0308, r7
             mov &0x030c, r8
             jmp ."
        ),
        100,
    );
    assert_eq!([5, 6, 7, 8].map(|n| r(&mcu, n)), [0, 0, 0xBEEF, 0]);
}

/// RTCSR reads as 0, RTCIFG is read-only and the reserved bits read as 0.
/// RTCSS, RTCPS and RTCIE hold what is written, and so do RTCMOD's bytes.
/// SLAU445I tables 15-1 and 15-2.
#[test]
fn rtcctl_holds_its_fields_and_reads_rtcsr_as_0() {
    let mcu = run_to(
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov #0xffff, &0x0300
             mov &0x0300, r5
             mov.b #0x12, &0x0309
             mov.b #0x34, &0x0308
             mov &0x0308, r6
             mov.b &0x0301, r7
             jmp ."
        ),
        100,
    );
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n)), [0x3702, 0x1234, 0x37]);
}

// ---- counting ----

/// RTCCNT counts each cycle of the divided clock up to the shadow register's
/// value, and the next cycle is the overflow, which clears it and sets
/// RTCIFG, SLAU445I sections 15.2.1 and 15.2.3 and figure 15-2. RTCSR loads
/// the shadow register at the next cycle, here from RTCMOD = 4: the VLO ÷1,
/// with edges every 100 µs, overflows at 500 µs. R5 has RTCCNT, R6 RTCCTL.
#[test]
fn rtccnt_counts_to_rtcmod_and_overflows_to_0() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #4, &0x0308
         mov #0x3040, &0x0300
         loop: mov &0x030c, r5
         mov &0x0300, r6
         jmp loop"
    );
    let at = |us| {
        let mcu = run_to(elf, us);
        (r(&mcu, 5), r(&mcu, 6) & 1)
    };
    assert_eq!([150, 450, 550, 650].map(at), [(1, 0), (4, 0), (0, 1), (1, 1)]);
}

/// RTCPS divides the clock by 1, 10, 100, 1000, 16, 64, 256 or 1024 before
/// the counter, SLAU445I table 15-2, and a period is RTCMOD + 1 cycles of the
/// divided clock, figure 15-2.
#[test]
fn rtcps_divides_the_clock_before_the_counter() {
    let dividers = [1, 10, 100, 1000, 16, 64, 256, 1024];
    for (ps, divider) in (0..).zip(dividers) {
        let modulo = 2000_u16.div_ceil(divider) - 1;
        let spans = smclk_spans(&overflows_on_smclk(ps, modulo, 1_000 + 8_000));
        let period = u64::from(modulo + 1) * u64::from(divider);
        assert!(spans.len() >= 2, "÷{divider}: {spans:?}");
        assert!(spans.iter().all(|&span| span.abs_diff(period) <= 2), "÷{divider}: {spans:?}");
    }
}

/// RTCMOD 0 overflows at each cycle of the divided clock. SLAU445I section
/// 15.2.3.
#[test]
fn rtcmod_0_overflows_at_each_cycle() {
    let spans = smclk_spans(&overflows_on_smclk(7, 0, 1_000 + 8_000));
    assert!(spans.len() >= 2, "{spans:?}");
    assert!(spans.iter().all(|&span| span.abs_diff(1024) <= 2), "{spans:?}");
}

/// A write of RTCMOD takes effect as the next overflow loads it into the
/// shadow register, which the period after that counts to. Here the handler
/// writes 99 at the first overflow of RTCMOD = 49, so the second comes 50
/// cycles of the VLO after it and the third 100 after that. SLAU445I section
/// 15.2.3 and figure 15-2.
#[test]
fn a_new_rtcmod_counts_from_the_overflow_after_the_next() {
    let mcu = run_to(
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x3000, sp
             mov #0x5a80, &0x01cc
             mov.b #0, &0x0202
             bis.b #1, &0x0204
             bic #1, &0x0130
             mov #49, &0x0308
             mov #0x3042, &0x0300
             eint
             jmp .
         isr:
             mov &0x0304, r14
             xor.b #1, &0x0202
             mov #99, &0x0308
             reti
             .section .vectors, \"a\"
             .space 2 * 52
             .word isr
             "
        ),
        31_000,
    );
    let times = toggles(&mcu);
    let vlo = |pair: &[Time]| ((pair[1] - pair[0]).as_ps() as f64 / 1e8).round() as u64;
    let spans: Vec<u64> = times.windows(2).map(vlo).collect();
    assert_eq!(spans[..3], [50, 100, 100], "{spans:?}");
}

/// RTCSR loads the shadow register from RTCMOD at the next cycle, without
/// waiting for an overflow. Here the RTC counts to 999 cycles of the VLO, and
/// 0.3 ms later RTCSR with RTCMOD = 9 has it overflow 10 cycles after that,
/// 1.3 ms after power-on. SLAU445I section 15.2.3. R5 has RTCCTL.
#[test]
fn rtcsr_loads_the_shadow_register_at_once() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #999, &0x0308
         mov #0x3040, &0x0300
         mov #100, r4
         wait: dec r4
         jnz wait
         mov #9, &0x0308
         mov #0x3040, &0x0300
         loop: mov &0x0300, r5
         jmp loop"
    );
    assert_eq!([1_200, 1_500].map(|us| r(&run_to(elf, us), 5) & 1), [0, 1]);
}

/// RTCSR clears the predivider too, as "The count setting is resynchronized
/// with the new clock on this software reset", SLAU445I section 15.2.2. Here
/// the VLO ÷10 has counted 5 edges when RTCSR comes at about 0.56 ms, so the
/// next count comes 10 edges later, at 1.6 ms, and not at 1.1 ms. R5 has
/// RTCCNT.
#[test]
fn rtcsr_clears_the_predivider() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #9, &0x0308
         mov #0x3140, &0x0300
         mov #190, r4
         wait: dec r4
         jnz wait
         mov #0x3140, &0x0300
         loop: mov &0x030c, r5
         jmp loop"
    );
    assert_eq!([1_300, 1_700].map(|us| r(&run_to(elf, us), 5)), [0, 1]);
}

// ---- interrupts ----

/// A read of RTCIV gives 02h while RTCIFG is set, and clears it, and then
/// gives 0. SLAU445I section 15.2.4 and table 15-3. The RTC overflows at
/// each cycle of the VLO before it is stopped, which leaves RTCIFG set. R5
/// has RTCCTL, R6 and R7 the two reads of RTCIV, and R8 RTCCTL after them.
#[test]
fn reading_rtciv_gives_02h_and_clears_rtcifg() {
    let mcu = run_to(
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov #0, &0x0308
             mov #0x3040, &0x0300
             mov #100, r4
             wait: dec r4
             jnz wait
             mov #0, &0x0300
             mov &0x0300, r5
             mov &0x0304, r6
             mov &0x0304, r7
             mov &0x0300, r8
             jmp ."
        ),
        2_000,
    );
    assert_eq!([5, 6, 7, 8].map(|n| r(&mcu, n)), [1, 2, 0, 0]);
}

/// RTCIFG requests the interrupt only with RTCIE set, SLAU445I section
/// 15.2.4. Here the RTC overflows every 10 cycles of the VLO with RTCIE clear,
/// and the handler would count in R15. R5 has RTCCTL.
#[test]
fn rtcifg_requests_the_interrupt_only_with_rtcie_set() {
    let mcu = run_to(
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x3000, sp
             clr r15
             mov #0x5a80, &0x01cc
             mov #9, &0x0308
             mov #0x3040, &0x0300
             eint
             loop: mov &0x0300, r5
             jmp loop
         isr:
             mov &0x0304, r14
             inc r15
             reti
             .section .vectors, \"a\"
             .space 2 * 52
             .word isr
             "
        ),
        5_000,
    );
    assert_eq!([r(&mcu, 5), r(&mcu, 15)], [0x3001, 0]);
}

/// The VLO runs in LPM3, and the RTC's interrupt, vector 52, wakes the CPU
/// from it at each overflow. SLAU445I section 15.1, SLASE59F table 6-2. Here
/// every 100 cycles of the VLO, 10 ms, the handler counts in R15 and leaves
/// the CPU in LPM3.
#[test]
fn the_rtc_wakes_the_cpu_from_lpm3_on_the_vlo() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         clr r15
         mov #0x5a80, &0x01cc
         mov #99, &0x0308
         mov #0x3042, &0x0300
         bis #0xd8, sr
         jmp .
     isr:
         mov &0x0304, r14
         inc r15
         reti
         .section .vectors, \"a\"
         .space 2 * 52
         .word isr
         "
    );
    assert_eq!([9_900, 10_100, 35_000].map(|us| r(&run_to(elf, us), 15)), [0, 1, 3]);
}

/// The overflows in the first 10 ms of the RTC counting SMCLK ÷1 to 999,
/// with CSCTL8 = 0, so that no peripheral requests SMCLK, while the CPU
/// sleeps with `sr`.
fn overflows_asleep(sr: u16) -> u32 {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         clr r15
         mov #0x5a80, &0x01cc
         wait: bit #0x0300, &0x018e
         jnz wait
         mov #0, &0x0190
         mov #999, &0x0308
         mov #0x1042, &0x0300
         bis &0xc500, sr
         jmp .
     isr:
         mov &0x0304, r14
         inc r15
         reti
         .section .vectors, \"a\"
         .space 2 * 52
         .word isr
         "
    ));
    mcu.mem.debug_write(0xC500, Size::Half, sr.into()).unwrap().unwrap();
    mcu.run_until(Time::from_ms(10)).unwrap();
    r(&mcu, 15)
}

/// SMCLK runs for the RTC in AM and LPM0 only. SLAU445I section 15.1.
#[test]
fn smclk_counts_in_lpm0_and_not_in_lpm3() {
    assert!(overflows_asleep(0x18) >= 8);
    assert_eq!(overflows_asleep(0xd8), 0);
}

/// The program that has the RTC count SMCLK with RTCMOD = 999, toggles P1.0
/// at each overflow and writes `csctl5` to CSCTL5 at the second, with CSCTL8
/// clear, run for 10 ms.
fn overflows_with_csctl5(csctl5: u16) -> Vec<Time> {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         clr r15
         mov #0x5a80, &0x01cc
         mov.b #0, &0x0202
         bis.b #1, &0x0204
         bic #1, &0x0130
         wait: bit #0x0300, &0x018e
         jnz wait
         mov #0, &0x0190
         mov #999, &0x0308
         mov #0x1042, &0x0300
         eint
         jmp .
     isr:
         mov &0x0304, r14
         xor.b #1, &0x0202
         inc r15
         cmp #2, r15
         jnz done
         mov &0xc500, &0x018a
     done:
         reti
         .section .vectors, \"a\"
         .space 2 * 52
         .word isr
         "
    ));
    mcu.mem.debug_write(0xC500, Size::Half, csctl5.into()).unwrap().unwrap();
    mcu.run_until(Time::from_ms(10)).unwrap();
    toggles(&mcu)
}

/// The counter goes on with SMCLK as it changes: DIVS = /2 in CSCTL5,
/// SLAU445I table 3-9, at the second overflow takes the periods of RTCMOD =
/// 999 from 1000 cycles of SMCLK to 2000. Section 15.2.2 asks for RTCSR with
/// a change of RTCSS or RTCPS only.
#[test]
fn a_change_of_smclk_retimes_the_counter() {
    let spans = smclk_spans(&overflows_with_csctl5(0x0010));
    assert_eq!(spans.len(), 4, "{spans:?}");
    assert_eq!(spans[0], 1000, "{spans:?}");
    assert!(1000 < spans[1] && spans[1] < 2000, "{spans:?}");
    assert!(spans[2..].iter().all(|&span| span == 2000), "{spans:?}");
}

/// SMCLKOFF stops SMCLK without the RTC's request, SLAU445I section 3.2.12:
/// set at the second overflow, the counter counts no further.
#[test]
fn smclkoff_without_smclkreqen_stops_the_counter() {
    assert_eq!(overflows_with_csctl5(0x0100).len(), 2);
}

// ---- resets ----

/// The registers are `-{0}`, reset by a brownout only, so a PUC leaves them
/// alone. SLAU445I figures 15-3 and 15-5. The PUC comes from a write of
/// WDTCTL without its password, which sets SYSRSTIV's 18h, SLASE59F table
/// 6-9. R6 has RTCMOD after it, R7 RTCCTL.
#[test]
fn a_puc_leaves_the_registers_alone() {
    let mcu = run_to(
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov &0x015e, r5
             cmp #0x18, r5
             jeq after
             mov #0x1234, &0x0308
             mov #0x0702, &0x0300
             mov #0, &0x01cc
             after: mov &0x0308, r6
             mov &0x0300, r7
             jmp ."
        ),
        1_000,
    );
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n)), [0x18, 0x1234, 0x0702]);
}

// ---- what is not modelled or not settled ----

/// An overflow on SMCLK from the DCO before the FLL has locked comes at a
/// time that is not known, SLASE59F table 5-5 giving tFLL,lock as 280 ms.
#[test]
fn an_overflow_before_the_fll_locks_is_a_finding() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #99, &0x0308
         mov #0x1040, &0x0300
         jmp ."
    );
    let mut mcu = load(config(), elf);
    let fault = of_u1(mcu.run_until(Time::from_ms(1)).unwrap_err());
    let ComponentFault::Finding { kind, by, .. } = fault else { panic!("{fault:?}") };
    assert_eq!((kind, by), (FindingKind::UnknownFrequency, "the RTC"));
}

/// XT1CLK, RTCSS = 10b, has no model.
#[test]
fn counting_xt1clk_is_not_modelled() {
    let fault = fault(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x2040, &0x0300
         jmp ."
    ));
    let what = "the RTC counting XT1CLK";
    assert_eq!(fault, named("RTC", PeripheralFault::Unmodelled { what }));
}

/// SLAU445I gives no value of the shadow register after a reset, so the
/// counter may not count before RTCSR or an overflow loads it.
#[test]
fn counting_without_rtcsr_after_a_brownout_is_undefined() {
    let fault = fault(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x3000, &0x0300
         jmp ."
    ));
    let what = "the RTC counting before RTCSR or an overflow has loaded its shadow register, \
                whose value after a reset SLAU445I does not give";
    undefined(&fault, what);
}

/// "An unexpected interrupt may happen during the clock source change",
/// SLAU445I section 15.2.2, which recommends RTCSR after it. Here the
/// predivider changes without it.
#[test]
fn changing_the_clock_while_counting_without_rtcsr_is_undefined() {
    let fault = fault(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x3040, &0x0300
         mov #0x1340, &0x0300
         mov #0x3100, &0x0300
         jmp ."
    ));
    let what = "a change of the RTC's clock or predivider while it counts, without RTCSR, which \
                SLAU445I section 15.2.2 says may cause an unexpected interrupt";
    undefined(&fault, what);
}

/// Section 3.2.12 has a peripheral's request keep SMCLK in any low-power
/// mode, and section 15.1 has SMCLK "functional in AM and LPM0 only" for the
/// RTC. SMCLKREQEN is set after a reset, table 3-9.
#[test]
fn lpm3_on_smclk_with_its_request_enabled_is_undefined() {
    let fault = fault(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         wait: bit #0x0300, &0x018e
         jnz wait
         mov #0x1040, &0x0300
         bis #0xd0, sr
         jmp ."
    ));
    let what = "LPM3 or LPM4 while the RTC counts SMCLK with SMCLKREQEN set, which SLAU445I \
                section 3.2.12 keeps SMCLK for and section 15.1 does not";
    undefined(&fault, what);
}

/// SLAU445I section 15.1 has the RTC count "in AM and all LPMs except
/// LPM4.5", and SLASE59F section 6.10.11 "in AM, LPM0, LPM3, and LPM3.5".
#[test]
fn lpm4_on_the_vlo_is_undefined() {
    let fault = fault(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x3040, &0x0300
         bis #0xf0, sr
         jmp ."
    ));
    let what = "LPM4 while the RTC counts the VLO, which SLAU445I section 15.1 has it count in \
                and SLASE59F section 6.10.11 does not";
    undefined(&fault, what);
}

/// RTCIV and RTCCNT are read-only, tables 15-3 and 15-5, and SLAU445I does
/// not say whether a read of RTCIV's upper byte clears RTCIFG.
#[test]
fn writes_of_rtciv_and_rtccnt_and_reads_of_rtciv_h_are_undefined() {
    let cases = [
        (
            msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0x5a80, &0x01cc
                 mov #0, &0x0304
                 jmp ."
            ),
            "a write to RTCIV, which SLAU445I table 15-3 makes read-only",
        ),
        (
            msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0x5a80, &0x01cc
                 mov #0, &0x030c
                 jmp ."
            ),
            "a write to RTCCNT, which SLAU445I table 15-5 makes read-only",
        ),
        (
            msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0x5a80, &0x01cc
                 mov.b &0x0305, r5
                 jmp ."
            ),
            "a read of RTCIV_H, which SLAU445I does not say clears RTCIFG or not",
        ),
    ];
    for (elf, what) in cases {
        undefined(&fault(elf), what);
    }
}

/// The counter counting through a PUC is not modelled: here a write of
/// WDTCTL without its password causes one while the RTC counts the VLO.
#[test]
fn counting_through_a_puc_is_not_modelled() {
    let fault = fault(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x3040, &0x0300
         mov #0, &0x01cc
         jmp ."
    ));
    let what = "the RTC counting through a reset, which leaves it alone";
    assert_eq!(fault, named("RTC", PeripheralFault::Unmodelled { what }));
}
