//! WWDG tests, on a whole STM32C031 whose core sleeps while the test reads and
//! writes registers at chosen cycles, as a debugger would.
//!
//! HCLK and PCLK run at the 12 MHz after reset, so that with WDGTB at 0 a step
//! of the counter is 4096 cycles. The WWDG's clock is enabled at [`START`] in
//! most tests, which starts the prescaler.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::chip::BuildError;
use microsim_core::param::Param;
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, Fault};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::stm32c031::{Config, device};
use crate::testing::in_u1;

const WWDG: u32 = 0x4000_2C00;
const RCC_CFGR: u32 = 0x4002_1008;
const RCC_APBENR1: u32 = 0x4002_103C;
const RCC_CSR2: u32 = 0x4002_1060;
/// RCC_APBENR1's WWDGEN. RM0490 rev 6 section 6.4.14.
const WWDGEN: u32 = 1 << 11;
/// RCC_CSR2's WWDGRSTF and PINRSTF. RM0490 rev 6 section 6.4.23.
const WWDGRSTF: u32 = 1 << 30;
const PINRSTF: u32 = 1 << 26;

/// The cycle at which most tests enable the WWDG's clock.
const START: u64 = 100;
/// A step of the counter with WDGTB at 0, in cycles at 12 MHz.
const STEP: u64 = 4096;

/// WWDG refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "WWDG".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

/// Sleeps in a WFI loop.
const SLEEP: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
);

struct Bench {
    mcu: Standalone,
}

/// A C031 sleeping in a WFI loop, without the WWDG's clock.
fn unclocked() -> Bench {
    let mut mcu =
        Standalone::new(Config::new(device()).params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&elf_parse(SLEEP, EM_ARM).unwrap()).unwrap();
    Bench { mcu }
}

/// A C031 sleeping in a WFI loop, with the WWDG's clock enabled at [`START`].
fn bench() -> Bench {
    let mut b = unclocked();
    b.at(START);
    let enabled = b.mcu.read(RCC_APBENR1, Size::Word).unwrap() | WWDGEN;
    b.mcu.write(RCC_APBENR1, Size::Word, enabled).unwrap();
    b
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert!(!self.mcu.chip.held_in_reset(), "running at {cycle}");
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(WWDG + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(WWDG + offset, Size::Word).unwrap()
    }

    /// Start the watchdog at [`START`], with the counter at `count`.
    fn start(&mut self, count: u32) -> &mut Self {
        self.at(START).set(reg::CR, WDGA | count)
    }

    /// Whether the chip is held in reset at `cycle`, running up to it.
    fn reset_at(&mut self, cycle: u64) -> bool {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        self.mcu.chip.held_in_reset()
    }

    /// The watchdog resets the chip at `cycle`, and not before.
    fn resets_at(&mut self, cycle: u64) {
        assert!(!self.reset_at(cycle - 1), "running at {}", cycle - 1);
        assert!(self.reset_at(cycle), "reset at {cycle}");
    }

    /// RCC_CSR2's WWDGRSTF and PINRSTF, once the chip is out of reset.
    fn reset_flags(&mut self) -> u32 {
        let later = self.mcu.now() + Time::from_us(100);
        assert_eq!(self.mcu.advance_to(later), Ok(Stop::Deadline));
        self.mcu.read(RCC_CSR2, Size::Word).unwrap() & (WWDGRSTF | PINRSTF)
    }
}

/// WWDG_CFR and WWDG_SR read their reset values.
///
/// RM0490 rev 6 section 23.5.2: WWDG_CFR resets to 0x0000 007F. Section
/// 23.5.3: WWDG_SR to 0x0000 0000.
#[test]
fn registers_read_their_reset_values() {
    let mut b = bench();
    b.at(START);
    assert_eq!((b.read(reg::CFR), b.read(reg::SR)), (0x7F, 0));
}

/// The counter counts from 0x7F since its clock was enabled.
///
/// RM0490 rev 6 section 23.3.3: the down-counter "is free-running, counting
/// down even if the watchdog is disabled". Section 23.5.1: WWDG_CR resets to
/// 0x0000 007F.
// TODO: check on hardware that both start with the clock.
#[test]
fn before_a_write_the_counter_has_counted_since_its_clock_was_enabled() {
    for (after, count) in [(0, 0x7F), (STEP - 1, 0x7F), (STEP, 0x7E), (130 * STEP, 0x7D)] {
        let mut b = bench();
        assert_eq!(b.at(START + after).read(reg::CR), count, "after {after}");
        // The prescaler has run since then too.
        b.set(reg::CR, WDGA | 0x42);
        b.resets_at(START + (after / STEP + 3) * STEP);
    }
}

/// The count is not known if PCLK changed before the first access, even if it
/// changed back, so reading it before a write is a fault.
#[test]
fn after_a_change_of_pclk_the_count_is_not_known() {
    let mut b = bench();
    let cfgr = b.mcu.read(RCC_CFGR, Size::Word).unwrap();
    for ppre in [0b100, 0] {
        b.mcu.write(RCC_CFGR, Size::Word, cfgr | ppre << 12).unwrap();
    }
    let fault = "reading WWDG_CR before writing it, after a change of PCLK's divider";
    assert_eq!(b.mcu.read(WWDG + reg::CR, Size::Word), refused(fault));
    b.set(reg::CR, 0x55);
    assert_eq!(b.read(reg::CR), 0x55);
}

/// The counter steps down every 4096 × 2^WDGTB PCLK cycles.
///
/// RM0490 rev 6 section 23.5.1: T[6:0] is "decremented every (4096 x
/// 2^WDGTB[2:0]) PCLK cycles".
#[test]
fn the_counter_steps_every_4096_times_2_to_the_wdgtb_pclk_cycles() {
    for wdgtb in 0..8 {
        let mut b = bench();
        b.at(START).set(reg::CFR, wdgtb << 11 | COUNTER).set(reg::CR, 0x7F);
        let period = STEP << wdgtb;
        assert_eq!(b.at(START + period - 1).read(reg::CR), 0x7F, "WDGTB {wdgtb}");
        assert_eq!(b.at(START + period).read(reg::CR), 0x7E, "WDGTB {wdgtb}");
        assert_eq!(b.at(START + 3 * period).read(reg::CR), 0x7C, "WDGTB {wdgtb}");
    }
}

/// With the APB prescaler at 2, the counter steps half as often, and the
/// timeout is twice as long.
///
/// RM0490 rev 6 section 23.1: "The WWDG clock is prescaled from the APB
/// clock". Section 6.4.3: PPRE 100 divides HCLK by 2 for PCLK.
#[test]
fn the_counter_counts_pclk_cycles() {
    let mut b = bench();
    let cfgr = b.mcu.read(RCC_CFGR, Size::Word).unwrap();
    b.mcu.write(RCC_CFGR, Size::Word, cfgr | 0b100 << 12).unwrap();
    b.start(0x7F);
    assert_eq!(b.at(START + 2 * STEP - 1).read(reg::CR), WDGA | 0x7F);
    assert_eq!(b.at(START + 2 * STEP).read(reg::CR), WDGA | 0x7E);
    b.resets_at(START + 2 * 64 * STEP);
}

/// The counter counts down while the watchdog is disabled, and wraps from
/// 0x00 to 0x7F.
///
/// RM0490 rev 6 section 23.3.3: "This down-counter is free-running, counting
/// down even if the watchdog is disabled."
// TODO: section 23.3.3 does not say what the counter does below 0x00. The
// model wraps through its 7 bits.
#[test]
fn the_counter_runs_while_the_watchdog_is_disabled() {
    let mut b = bench();
    b.at(START).set(reg::CR, 0x01);
    assert_eq!(b.at(START + STEP).read(reg::CR), 0x00);
    assert_eq!(b.at(START + 2 * STEP).read(reg::CR), 0x7F);
    assert!(!b.reset_at(START + 200 * STEP));
}

/// The watchdog resets the chip when the counter steps from 0x40 to 0x3F,
/// and RCC_CSR2 then shows WWDGRSTF.
///
/// RM0490 rev 6 section 23.3: "If the watchdog is activated [...], and when
/// the 7-bit down-counter (T[6:0] bits) is decremented from 0x40 to 0x3F (T6
/// becomes cleared), it initiates a reset." Section 6.4.23: WWDGRSTF is "set
/// by hardware when a window watchdog reset occurs".
#[test]
fn the_watchdog_resets_the_chip_when_t6_clears() {
    let mut b = bench();
    b.start(0x7F);
    b.resets_at(START + 64 * STEP);
    assert_eq!(b.reset_flags(), WWDGRSTF | PINRSTF);
}

/// The timeout follows RM0490's formula.
///
/// RM0490 rev 6 section 23.3.4: tWWDG = tPCLK × 4096 × 2^WDGTB[2:0] ×
/// (T[5:0] + 1). The prescaler starts at the cycle of the load here, so
/// the timeout is the formula's exactly.
#[test]
fn the_timeout_follows_the_formula() {
    let mut b = bench();
    b.at(START).set(reg::CFR, 3 << 11 | COUNTER);
    b.start(0x45);
    let timeout = START + STEP * 8 * 6;
    assert_eq!(
        b.mcu.time_of_cycle(timeout) - b.mcu.time_of_cycle(START),
        Time::from_ns(1000 * STEP * 8 * 6 / 12)
    );
    b.resets_at(timeout);
}

/// Reloading the counter in the window keeps the chip running.
///
/// RM0490 rev 6 section 23.3.3: "to prevent a reset, the down-counter must be
/// reloaded when its value is lower than or equal to the window register
/// value, and greater than 0x3F".
#[test]
fn reloading_in_the_window_keeps_the_chip_running() {
    let mut b = bench();
    b.at(START).set(reg::CFR, 0x50);
    b.start(0x7F);
    // At 0x50, the window's value.
    b.at(START + 0x2F * STEP).set(reg::CR, 0x7F);
    assert!(!b.reset_at(START + 64 * STEP));
    // At 0x41, the last value before the reset.
    let reload = START + 0x2F * STEP + 0x3E * STEP;
    b.at(reload).set(reg::CR, 0x7F);
    b.resets_at(reload + 64 * STEP);
}

/// Reloading the counter above the window resets the chip.
///
/// RM0490 rev 6 section 23.3: "If the software reloads the counter while the
/// counter is greater than the value stored in the window register, then a
/// reset is generated."
#[test]
fn reloading_above_the_window_resets_the_chip() {
    let mut b = bench();
    b.at(START).set(reg::CFR, 0x50);
    b.start(0x7F);
    // At 0x51.
    let early = START + 0x2E * STEP;
    b.at(early).set(reg::CR, 0x7F);
    assert!(b.reset_at(early));
    assert_eq!(b.reset_flags(), WWDGRSTF | PINRSTF);
}

/// A write that clears T6 resets the chip at once.
///
/// RM0490 rev 6 section 23.3.3: "The T6 bit can be used to generate a
/// software reset (the WDGA bit is set and the T6 bit is cleared)."
#[test]
fn clearing_t6_resets_the_chip_at_once() {
    let mut b = bench();
    b.start(0x7F);
    b.at(START + 1).set(reg::CR, 0x3F);
    assert!(b.reset_at(START + 1));
    assert_eq!(b.reset_flags(), WWDGRSTF | PINRSTF);
}

/// The write that sets WDGA is not checked against the window.
///
/// RM0490 rev 6 section 23.5.1: "When WDGA = 1, the watchdog can generate a
/// reset", and WDGA is 0 before the write. Section 23.3 says only that a
/// reload above the window resets the chip, and the write that starts the
/// watchdog is not described as a reload.
// TODO: confirm on hardware. The counter runs from when the clock is
// enabled, so firmware that starts the watchdog soon after would often
// write it above the window.
#[test]
fn the_write_that_sets_wdga_is_not_checked_against_the_window() {
    let mut b = bench();
    b.at(START).set(reg::CFR, 0x50).set(reg::CR, 0x7F);
    b.at(START + STEP).set(reg::CR, WDGA | 0x7F);
    assert!(!b.reset_at(START + STEP + 1));
    b.resets_at(START + STEP + 64 * STEP);
}

/// WDGA and EWI stay set until a reset.
///
/// RM0490 rev 6 section 23.5.1: WDGA "is set by software and only cleared by
/// hardware after a reset". Section 23.5.2: EWI is "Set by software and
/// cleared by hardware after a reset".
#[test]
fn wdga_and_ewi_are_cleared_only_by_a_reset() {
    let mut b = bench();
    b.at(START).set(reg::CFR, EWI | COUNTER).set(reg::CFR, COUNTER);
    assert_eq!(b.read(reg::CFR), EWI | COUNTER);
    b.set(reg::CFR, EWI | COUNTER);
    assert_eq!(b.read(reg::CFR), EWI | COUNTER);
    b.start(0x7F).set(reg::CR, 0x7F);
    assert_eq!(b.read(reg::CR), WDGA | 0x7F);
    b.set(reg::CR, 0x3F);
    assert!(b.reset_at(START + 1));
    let later = b.mcu.now() + Time::from_us(100);
    assert_eq!(b.mcu.advance_to(later), Ok(Stop::Deadline));
    let enabled = b.mcu.read(RCC_APBENR1, Size::Word).unwrap() | WWDGEN;
    b.mcu.write(RCC_APBENR1, Size::Word, enabled).unwrap();
    assert_eq!(b.read(reg::CFR), COUNTER);
    b.set(reg::CR, 0x7F);
    assert_eq!(b.read(reg::CR), 0x7F);
}

/// EWIF is set when the counter reaches 0x40, with the interrupt disabled
/// too, and writing 0 clears it.
///
/// RM0490 rev 6 section 23.5.3: EWIF "is set by hardware when the counter has
/// reached the value 0x40. It must be cleared by software by writing 0.
/// Writing 1 has no effect. This bit is also set if the interrupt is not
/// enabled."
#[test]
fn ewif_is_set_when_the_counter_reaches_0x40() {
    let mut b = bench();
    b.start(0x42);
    assert_eq!(b.at(START + 2 * STEP - 1).read(reg::SR), 0);
    assert_eq!(b.at(START + 2 * STEP).read(reg::SR), EWIF);
    b.set(reg::SR, EWIF);
    assert_eq!(b.read(reg::SR), EWIF);
    // As the HAL clears it.
    b.set(reg::SR, !EWIF);
    assert_eq!(b.read(reg::SR), 0);
    // The counter stays at 0x40 until the reset, and EWIF stays clear.
    assert_eq!(b.at(START + 3 * STEP - 1).read(reg::SR), 0);
    b.resets_at(START + 3 * STEP);
}

/// A change of WDGTB keeps the counter's value and the prescaler's count.
///
/// RM0490 rev 6 figure 219: the counter is clocked by PCLK divided by 4096
/// and then by 2^WDGTB, so the prescaler goes on counting when WDGTB
/// changes.
// TODO: measure on hardware where the next step comes after a change of
// WDGTB. The model takes the new division's tap of a prescaler that counts
// on.
#[test]
fn a_change_of_wdgtb_keeps_the_counter() {
    let mut b = bench();
    b.at(START).set(reg::CR, 0x7F);
    b.at(START + STEP + STEP / 2).set(reg::CFR, 1 << 11 | COUNTER);
    assert_eq!(b.read(reg::CR), 0x7E);
    assert_eq!(b.at(START + 2 * STEP - 1).read(reg::CR), 0x7E);
    assert_eq!(b.at(START + 2 * STEP).read(reg::CR), 0x7D);
    assert_eq!(b.at(START + 4 * STEP).read(reg::CR), 0x7C);
}

/// The EWI interrupt runs its handler, which can reload the counter to keep
/// the chip running.
///
/// RM0490 rev 6 section 23.4: "When the down-counter reaches the value 0x40, a
/// watchdog interrupt is generated", and "the corresponding ISR must reload
/// the WWDG counter to avoid the WWDG reset". Section 13.3, table 56: the
/// WWDG is interrupt 0.
#[test]
fn an_ewi_handler_can_keep_the_chip_running() {
    let mut mcu =
        Standalone::new(Config::new(device()).params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&elf_parse(REFRESHED, EM_ARM).unwrap()).unwrap();
    // 20 ms is 240,000 cycles: about 11 rounds of 5 steps.
    assert_eq!(mcu.advance_to(Time::from_ms(20)), Ok(Stop::Deadline));
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(mcu.read(RCC_CSR2, Size::Word).unwrap() & WWDGRSTF, 0);
    let handled = mcu.read(HANDLED, Size::Word).unwrap();
    assert!((10..=12).contains(&handled), "{handled} interrupts");
}

/// Without EWI, EWIF requests no interrupt.
///
/// RM0490 rev 6 section 23.5.2: EWI is "Early wake-up interrupt enable".
/// Section 23.5.3: EWIF "is also set if the interrupt is not enabled".
#[test]
fn without_ewi_there_is_no_interrupt() {
    let mut mcu =
        Standalone::new(Config::new(device()).params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&elf_parse(UNREFRESHED, EM_ARM).unwrap()).unwrap();
    // 0x45 reaches 0x40 after 5 steps, 20,480 cycles, and resets the chip
    // after 6, 24,576. 2 ms is 24,000 cycles.
    assert_eq!(mcu.advance_to(Time::from_ms(2)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(WWDG + reg::SR, Size::Word), Ok(EWIF));
    assert_eq!(mcu.read(HANDLED, Size::Word), Ok(0));
}

/// Where the WWDG's interrupt handler counts its calls.
const HANDLED: u32 = 0x2000_0100;

/// Starts the watchdog at 0x45, with W at 0x7F, EWI, and the WWDG's
/// interrupt enabled in the NVIC. The handler reloads the counter, clears
/// EWIF, and counts its calls at [`HANDLED`].
const REFRESHED: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .word 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        .word wwdg
        .thumb_func
    main:
        ldr r0, =0x4002103C @ RCC_APBENR1
        ldr r1, [r0]
        ldr r2, =0x800      @ WWDGEN
        orrs r1, r2
        str r1, [r0]
        ldr r0, =0x40002C00
        ldr r1, =0x27F      @ EWI, W = 0x7F
        str r1, [r0, #4]
        movs r1, #0xC5      @ WDGA, T = 0x45
        str r1, [r0]
        ldr r0, =0xE000E100 @ NVIC_ISER
        movs r1, #1
        str r1, [r0]
    sleep:
        wfi
        b sleep
        .thumb_func
    wwdg:
        ldr r0, =0x40002C00
        movs r1, #0xC5
        str r1, [r0]        @ reload
        movs r1, #0
        str r1, [r0, #8]    @ clear EWIF
        ldr r0, =0x20000100
        ldr r1, [r0]
        adds r1, #1
        str r1, [r0]
        bx lr
    "
);

/// [`REFRESHED`] without EWI.
const UNREFRESHED: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .word 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        .word wwdg
        .thumb_func
    main:
        ldr r0, =0x4002103C @ RCC_APBENR1
        ldr r1, [r0]
        ldr r2, =0x800      @ WWDGEN
        orrs r1, r2
        str r1, [r0]
        ldr r0, =0x40002C00
        ldr r1, =0x7F       @ W = 0x7F
        str r1, [r0, #4]
        movs r1, #0xC5      @ WDGA, T = 0x45
        str r1, [r0]
        ldr r0, =0xE000E100 @ NVIC_ISER
        movs r1, #1
        str r1, [r0]
    sleep:
        wfi
        b sleep
        .thumb_func
    wwdg:
        ldr r0, =0x40002C00
        movs r1, #0xC5
        str r1, [r0]        @ reload
        movs r1, #0
        str r1, [r0, #8]    @ clear EWIF
        ldr r0, =0x20000100
        ldr r1, [r0]
        adds r1, #1
        str r1, [r0]
        bx lr
    "
);

/// Without its clock, the WWDG refuses accesses.
///
/// RM0490 rev 6 section 6.4.14: WWDGEN enables "the window watchdog clock".
/// What the WWDG does without it is not documented.
#[test]
fn without_its_clock_the_wwdg_refuses_accesses() {
    let mut b = unclocked();
    let fault = refused("the WWDG with its clock disabled in RCC");
    assert_eq!(b.at(START).mcu.read(WWDG + reg::CFR, Size::Word), fault);
    assert_eq!(b.write(reg::CR, 0x7F), fault.map(|_| ()));
}

/// Once accessed, the WWDG keeps its clock and PCLK's prescaler.
///
/// The model works out the counter from PCLK's prescaler when the WWDG is
/// first accessed, and stopping its clock would stop the counter.
#[test]
fn the_wwdg_keeps_its_clock_and_the_apb_prescaler() {
    let mut b = bench();
    b.at(START).set(reg::CFR, COUNTER);
    let rcc = |what| {
        Err(in_u1(ComponentFault::Peripheral {
            peripheral: "RCC".into(),
            fault: PeripheralFault::Unmodelled { what },
        }))
    };
    let enabled = b.mcu.read(RCC_APBENR1, Size::Word).unwrap();
    assert_eq!(
        b.mcu.write(RCC_APBENR1, Size::Word, enabled & !WWDGEN),
        rcc("stopping the clock of a peripheral that is running")
    );
    let cfgr = b.mcu.read(RCC_CFGR, Size::Word).unwrap();
    assert_eq!(
        b.mcu.write(RCC_CFGR, Size::Word, cfgr | 0b100 << 12),
        rcc("changing the APB prescaler while a peripheral counts PCLK cycles")
    );
}

/// The registers take half-words and words, and refuse bytes. The upper
/// half-words are reserved.
///
/// RM0490 rev 6 section 23.5: "The peripheral registers can be accessed by
/// halfwords (16-bit) or words (32-bit)."
#[test]
fn registers_take_halfwords_and_words() {
    let mut b = bench();
    b.at(START);
    // Only the half-word's own bits are written.
    b.mcu.write(WWDG + reg::CFR, Size::Half, 0xFFFF_0040).unwrap();
    assert_eq!(b.mcu.read(WWDG + reg::CFR, Size::Half), Ok(0x40));
    assert_eq!(b.mcu.read(WWDG + reg::CFR + 2, Size::Half), Ok(0));
    assert_eq!(b.mcu.write(WWDG + reg::CFR + 2, Size::Half, 0), Ok(()));
    let reserved = refused("a reserved bit of a WWDG register");
    assert_eq!(b.mcu.write(WWDG + reg::CFR + 2, Size::Half, 1), reserved);
    let byte = refused("a byte access to a WWDG register");
    assert_eq!(b.mcu.read(WWDG + reg::CFR, Size::Byte), byte);
    assert_eq!(b.mcu.write(WWDG + reg::CR, Size::Byte, 0x7F), byte.map(|_| ()));
}

/// Reserved bits are refused.
///
/// RM0490 rev 6 sections 23.5.1 to 23.5.3: the bits other than WDGA, T[6:0],
/// WDGTB, EWI, W[6:0] and EWIF are reserved and "must be kept at reset
/// value".
#[test]
fn reserved_bits_are_refused() {
    let mut b = bench();
    b.at(START);
    assert_eq!(b.write(reg::CR, 1 << 8), refused("a reserved bit of WWDG_CR"));
    for bit in [7, 8, 10, 14] {
        assert_eq!(b.write(reg::CFR, 1 << bit), refused("a reserved bit of WWDG_CFR"));
    }
}

/// A hardware window watchdog is refused.
///
/// RM0490 rev 6 section 4.7.6, WWDG_SW: "0: Hardware window watchdog", which
/// section 23.3.2 has "always enabled after a reset".
#[test]
fn a_hardware_window_watchdog_is_refused() {
    let error = Standalone::new(Config::new(device()).option("WWDG_SW", 0)).err();
    let why = "option WWDG_SW is 0b0, not 0b1 as shipped, and what it does is not modelled";
    assert_eq!(error, Some(BuildError::Config { chip: device().name.clone(), why: why.into() }));
}

/// RM0383 rev 4 section 6.3.7: WWDGRST in RCC_APB1RSTR "Resets the window
/// watchdog". The STM32F411 runs at the HSI's 16 MHz, so that a step of the
/// counter is 4096 cycles too.
#[cfg(feature = "stm32f4")]
#[test]
fn a_reset_of_the_wwdg_alone_stops_the_watchdog() {
    use crate::stm32f411::{Config, Standalone, device};
    use crate::testing::boot0_low;
    const RCC_APB1RSTR: u32 = 0x4002_3820;
    const RCC_APB1ENR: u32 = 0x4002_3840;
    let mut mcu = boot0_low(Config::new(device()).params(Param::Typical)).unwrap();
    mcu.load(&elf_parse(SLEEP, EM_ARM).unwrap()).unwrap();
    mcu.advance_to(Time::from_us(10)).unwrap();
    let set = |mcu: &mut Standalone, address, value| mcu.write(address, Size::Word, value).unwrap();
    let pass = |mcu: &mut Standalone, steps| {
        let until = mcu.now() + Time::from_us(256) * steps + Time::from_us(5);
        mcu.advance_to(until).unwrap();
    };
    set(&mut mcu, RCC_APB1ENR, WWDGEN);
    set(&mut mcu, WWDG + reg::CFR, EWI | 0x50);
    set(&mut mcu, WWDG + reg::CR, WDGA | 0x41);
    pass(&mut mcu, 1);
    set(&mut mcu, RCC_APB1RSTR, WWDGEN);
    set(&mut mcu, RCC_APB1RSTR, 0);
    pass(&mut mcu, 100);
    let registers = [reg::CR, reg::CFR, reg::SR];
    let values = registers.map(|offset| mcu.read(WWDG + offset, Size::Word).unwrap());
    assert_eq!(values, [0x7F - 100, 0x7F, 0]);
}
