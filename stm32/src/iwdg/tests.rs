//! IWDG tests, on a whole STM32C031 whose core sleeps while the test reads and
//! writes registers at chosen cycles, as a debugger would.
//!
//! The LSI runs at its typical 32 kHz, and starts in its typical 80 µs (DS13867
//! rev 4 table 42). At the 12 MHz HCLK after reset, an LSI period is 375 cycles
//! and the start-up 960 cycles.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::chip::BuildError;
use microsim_core::param::Param;
use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, Fault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32c031::{Config, device};
use crate::testing::in_u1;

const IWDG: u32 = 0x4000_3000;
const RCC_CR: u32 = 0x4002_1000;
const RCC_CSR2: u32 = 0x4002_1060;
/// RCC_CSR2's LSIRDY, IWDGRSTF and PINRSTF. RM0490 rev 6 section 6.4.23.
const LSIRDY: u32 = 1 << 1;
const IWDGRSTF: u32 = 1 << 29;
const PINRSTF: u32 = 1 << 26;

/// The cycle at which the watchdog starts in most tests.
const START: u64 = 100;
/// The LSI's start-up and period, in cycles at 12 MHz.
const START_UP: u64 = 960;
const PERIOD: u64 = 375;

/// IWDG refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "IWDG".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

/// The cycle of LSI edge `k` after the LSI was started at cycle `start`.
fn edge(start: u64, k: u64) -> u64 {
    start + START_UP + k * PERIOD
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

/// A C031 built as `config`, sleeping in a WFI loop.
fn bench_with(config: Config) -> Bench {
    let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
    mcu.load(&parse_elf(SLEEP, EM_ARM).unwrap()).unwrap();
    Bench { mcu }
}

fn bench() -> Bench {
    bench_with(Config::new(device()).params(Param::Typical))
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
        self.mcu.write(IWDG + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(IWDG + offset, Size::Word).unwrap()
    }

    /// Start the watchdog at [`START`].
    fn start(&mut self) -> &mut Self {
        self.at(START).set(reg::KR, super::START)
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
}

/// With the reset values, the watchdog resets the chip 512 ms after the LSI
/// is ready, and RCC_CSR2 then shows IWDGRSTF.
///
/// RM0490 rev 6 section 22.3.1: "the counter starts counting down from the
/// reset value of 0xFFF. When it reaches the end of count value (0x000), a
/// reset signal is generated". DS13867 rev 4 table 59: PR = 0 (/4) and
/// RL = 0xFFF give 512 ms at 32 kHz. Section 6.4.23: IWDGRSTF is "set by
/// hardware when an independent watchdog reset domain occurs".
#[test]
fn the_watchdog_resets_the_chip_after_512_ms() {
    let mut b = bench();
    b.start();
    let timeout = edge(START, 4096 * 4);
    assert_eq!(
        b.mcu.time_of_cycle(timeout) - b.mcu.time_of_cycle(edge(START, 0)),
        Time::from_ms(512)
    );
    b.resets_at(timeout);
    assert_eq!(
        b.mcu.advance_to(b.mcu.time_of_cycle(timeout) + Time::from_us(100)),
        Ok(Stop::Deadline)
    );
    let csr2 = b.mcu.read(RCC_CSR2, Size::Word).unwrap();
    assert_eq!(csr2 & (IWDGRSTF | PINRSTF), IWDGRSTF | PINRSTF);
}

/// The shortest timeout is 125 µs: RL = 0 with the prescaler at /4.
///
/// DS13867 rev 4 table 59: PR = 0 and RL = 0x000 give 0.125 ms. RM0490 rev 6
/// section 22.3: after 0x0000 AAAA in IWDG_KR "the IWDG_RLR value is
/// reloaded in the counter".
#[test]
fn the_shortest_timeout_is_125_us() {
    let mut b = bench();
    b.start().set(reg::KR, UNLOCK).set(reg::RLR, 0);
    // The update takes five counter steps of four LSI edges, the first while
    // the LSI starts. The reload loads the counter at the next edge.
    let done = edge(START, 19);
    b.at(done).set(reg::KR, RELOAD);
    let reload = edge(START, 20);
    b.resets_at(reload + 4 * PERIOD);
}

/// The prescaler divides the LSI by 4 to 256.
///
/// RM0490 rev 6 section 22.4.2: PR 000 is "divider /4" and 110 "divider
/// /256". DS13867 rev 4 table 59: PR = 6 and RL = 0 give 8 ms.
#[test]
fn the_prescaler_divides_the_lsi() {
    let mut b = bench();
    b.start().set(reg::KR, UNLOCK).set(reg::PR, 6);
    // PR takes five LSI edges, 0 to 4, and then RLR five counter steps of
    // 256 edges from the next.
    b.at(edge(START, 4)).set(reg::RLR, 0);
    let done = edge(START, 4 + 5 * 256);
    b.at(done).set(reg::KR, RELOAD);
    let reload = edge(START, 4 + 5 * 256 + 1);
    b.resets_at(reload + 256 * PERIOD);
    assert_eq!(256 * PERIOD, 96_000, "8 ms at 12 MHz");
}

/// Reloading in time keeps the chip running.
///
/// RM0490 rev 6 section 22.3.2: "the IWDG_KR register must be written by
/// software at regular intervals with the key value 0xAAAA, otherwise the
/// IWDG generates a reset when the counter reaches 0".
#[test]
fn reloading_in_time_keeps_the_chip_running() {
    let mut b = bench();
    b.start();
    let first = edge(START, 4096 * 4 - 1);
    b.at(first).set(reg::KR, RELOAD);
    // The reload loads the counter at the next edge.
    let timeout = edge(START, 4096 * 4 + 4096 * 4);
    b.resets_at(timeout);
}

/// The registers take writes only after 0x5555 in IWDG_KR, until another key.
/// Other writes do nothing.
///
/// RM0490 rev 6 section 22.3.4: write access to them "is protected. To
/// modify them, first write the code 0x0000 5555 in the IWDG key register
/// (IWDG_KR). A write access to this register with a different value breaks
/// the sequence, and register access is protected again."
#[test]
fn the_registers_take_writes_only_after_the_unlock_key() {
    let mut b = bench();
    b.start().set(reg::RLR, 0x123);
    assert_eq!(b.read(reg::SR), 0, "no update started");
    b.set(reg::KR, UNLOCK).set(reg::KR, RELOAD).set(reg::PR, 3);
    assert_eq!(b.read(reg::SR), 0, "locked again");
    b.set(reg::KR, UNLOCK).set(reg::PR, 3);
    assert_eq!(b.read(reg::SR), PVU);
}

/// IWDG_SR shows an update until it completes: PVU for five LSI cycles,
/// RVU and WVU for five counter steps. Until then the registers read the old
/// value.
///
/// RM0490 rev 6 section 22.4.4: PVU "is reset by hardware when the prescaler
/// update operation is completed in the VDD voltage domain (takes up to five
/// LSI clock cycles)", and RVU and WVU take "up to five prescaled clock
/// cycles".
#[test]
fn the_status_register_shows_an_update_until_it_completes() {
    let mut b = bench();
    b.start().at(edge(START, 1)).set(reg::KR, UNLOCK).set(reg::PR, 1);
    assert_eq!(b.read(reg::SR), PVU);
    assert_eq!(b.read(reg::PR), 0, "the old value until done");
    assert_eq!(b.at(edge(START, 6) - 1).read(reg::SR), PVU);
    assert_eq!(b.at(edge(START, 6)).read(reg::SR), 0);
    assert_eq!(b.read(reg::PR), 1);
    b.set(reg::RLR, 0x100).set(reg::WINR, 0x800);
    assert_eq!(b.read(reg::SR), RVU | WVU);
    // Five counter steps of eight LSI edges, from the next edge.
    let done = edge(START, 7 + 40 - 1);
    assert_eq!(b.at(done - 1).read(reg::SR), RVU | WVU);
    assert_eq!(b.at(done).read(reg::SR), 0);
    assert_eq!((b.read(reg::RLR), b.read(reg::WINR)), (0x100, 0x800));
}

/// Reloading while the counter is above the window resets the chip.
///
/// RM0490 rev 6 section 22.3.2: "If the reload operation is performed while
/// the counter is greater than the value stored in the IWDG window register
/// (IWDG_WINR), a reset is provided." Section 22.4.5 asks for the reload
/// while the counter is "lower than the window register value", which
/// differs when the counter equals it. No hardware test settles it, and the
/// model follows section 22.3.2.
#[test]
fn reloading_above_the_window_resets_the_chip() {
    let mut b = bench();
    b.start().set(reg::KR, UNLOCK).set(reg::WINR, 0x800);
    // The new window reloads the counter with 0xFFF at edge 19. It reaches
    // 0x800 after 0x7FF steps of four edges.
    let inside = edge(START, 19 + 0x7FF * 4);
    b.at(inside - 1).set(reg::KR, RELOAD);
    assert!(b.reset_at(inside - 1), "reloaded at 0x801");

    let mut b = bench();
    b.start().set(reg::KR, UNLOCK).set(reg::WINR, 0x800);
    b.at(inside).set(reg::KR, RELOAD);
    assert!(!b.reset_at(inside + 1), "reloaded at 0x800");
}

/// Changing the window reloads the counter.
///
/// RM0490 rev 6 section 22.3.2: "As soon as the window value is changed, a
/// reload operation is performed in order to reset the downcounter to the
/// IWDG_RLR value".
#[test]
fn changing_the_window_reloads_the_counter() {
    let mut b = bench();
    let late = edge(START, 4096 * 4 - 30);
    b.start().at(late).set(reg::KR, UNLOCK).set(reg::WINR, 0x800);
    let done = edge(START, 4096 * 4 - 30 + 20);
    b.resets_at(done + 4096 * 4 * PERIOD);
}

/// Starting the watchdog forces the LSI on, which RCC_CSR2's LSIRDY shows
/// although LSION is clear.
///
/// RM0490 rev 6 section 6.2.12: "If the Independent watchdog (IWDG) is
/// started by either hardware option or software access, the LSI oscillator
/// is forced ON and cannot be disabled." Section 6.4.23, LSIRDY: "This bit can
/// be set even if LSION = 0 if the LSI is requested by ... the independent
/// watchdog".
#[test]
fn the_watchdog_forces_the_lsi_on() {
    let mut b = bench();
    b.start();
    b.at(edge(START, 0) - 1);
    assert_eq!(b.mcu.read(RCC_CSR2, Size::Word).unwrap() & LSIRDY, 0);
    b.at(edge(START, 0));
    assert_eq!(b.mcu.read(RCC_CSR2, Size::Word).unwrap() & LSIRDY, LSIRDY);
    b.mcu.write(RCC_CSR2, Size::Word, 0).unwrap();
    b.at(edge(START, 10));
    assert_eq!(b.mcu.read(RCC_CSR2, Size::Word).unwrap() & LSIRDY, LSIRDY);
}

/// The timeout counts LSI cycles, so a change of HCLK leaves it in time.
///
/// RM0490 rev 6 section 22.1: "The independent watchdog is clocked by its own
/// dedicated low-speed clock (LSI), and stays active even if the main clock
/// fails."
#[test]
fn a_change_of_hclk_leaves_the_timeout_in_time() {
    let mut b = bench();
    b.start();
    let timeout = b.mcu.time_of_cycle(edge(START, 4096 * 4));
    // HSIDIV = 8: HCLK goes from 12 MHz to 6 MHz.
    let cr = b.at(200).mcu.read(RCC_CR, Size::Word).unwrap();
    b.mcu.write(RCC_CR, Size::Word, cr & !(0b111 << 11) | 3 << 11).unwrap();
    // The first edge of the slower HCLK at or after the LSI's.
    let at = b.mcu.chip.clock().edge_at_or_after(timeout);
    assert!(b.mcu.time_of_cycle(at) - timeout < Time::from_ns(167));
    b.resets_at(at);
}

/// With IWDG_SW = 0 the watchdog runs from reset, and the LSI with it.
///
/// RM0490 rev 6 section 22.3.3: "If this feature is enabled through the
/// device option bits, the watchdog is automatically enabled at power-on".
/// Section 4.7.6, IWDG_SW: "0: Hardware independent watchdog".
#[test]
fn a_hardware_watchdog_runs_from_reset() {
    let mut b = bench_with(Config::new(device()).params(Param::Typical).option("IWDG_SW", 0));
    assert_eq!(b.at(START_UP).mcu.read(RCC_CSR2, Size::Word).unwrap() & LSIRDY, LSIRDY);
    b.resets_at(edge(0, 4096 * 4));
}

/// A write to a register before the watchdog is started is a fault.
///
/// RM0490 rev 6 section 22.3.2: the configuration starts with "Enable the
/// IWDG by writing 0x0000 CCCC in the IWDG key register (IWDG_KR)", and only
/// then enables register access. Without it the LSI need not run, and the write
/// would not take.
#[test]
fn configuring_before_starting_is_a_fault() {
    let mut b = bench();
    b.at(START).set(reg::KR, UNLOCK);
    let fault = "configuring the IWDG before starting it with 0xCCCC in IWDG_KR";
    assert_eq!(b.write(reg::RLR, 0), refused(fault));
}

/// A write to a register while its update is under way is a fault.
///
/// RM0490 rev 6 section 22.4.4: "Prescaler value can be updated only when
/// PVU bit is reset", and likewise the reload value with RVU and the window
/// value with WVU.
#[test]
fn a_write_during_an_update_is_a_fault() {
    let mut b = bench();
    b.start().set(reg::KR, UNLOCK).set(reg::PR, 1).set(reg::RLR, 1).set(reg::WINR, 1);
    assert_eq!(b.write(reg::PR, 2), refused("writing IWDG_PR while PVU is set"));
    assert_eq!(b.write(reg::RLR, 2), refused("writing IWDG_RLR while RVU is set"));
    assert_eq!(b.write(reg::WINR, 2), refused("writing IWDG_WINR while WVU is set"));
}

/// The registers take halfwords and words, and a byte or a reserved bit is a
/// fault.
///
/// RM0490 rev 6 section 22.4: "The peripheral registers can be accessed by
/// half-words (16-bit) or words (32-bit)." IWDG_KR reads 0 (section 22.4.1).
#[test]
fn registers_take_halfwords_and_words() {
    let mut b = bench();
    b.at(START);
    b.mcu.write(IWDG + reg::KR, Size::Half, super::START).unwrap();
    assert_eq!(b.mcu.read(IWDG + reg::RLR, Size::Half), Ok(0xFFF));
    assert_eq!(b.read(reg::KR), 0);
    assert!(b.mcu.read(IWDG + reg::RLR, Size::Byte).is_err());
    assert!(b.mcu.write(IWDG + reg::KR, Size::Byte, 0xAA).is_err());
    b.set(reg::KR, UNLOCK);
    assert_eq!(b.write(reg::PR, 8), refused("a reserved bit of IWDG_PR"));
    assert_eq!(b.write(reg::RLR, 0x1000), refused("a reserved bit of IWDG_RLR"));
    assert_eq!(b.write(reg::KR, 0x1_5555), refused("a reserved bit of IWDG_KR"));
}

/// The options IWDG_STOP and IWDG_STDBY are refused unless as shipped, with
/// which the watchdog runs on in the low-power modes.
///
/// RM0490 rev 6 section 4.7.6: IWDG_STOP 0 freezes the counter in Stop mode,
/// and IWDG_STDBY 0 in Standby mode.
#[test]
fn freezing_the_watchdog_in_low_power_modes_is_refused() {
    for option in ["IWDG_STOP", "IWDG_STDBY"] {
        let error = Standalone::new(Config::new(device()).option(option, 0)).err();
        let why =
            format!("option {option} is 0b0, not 0b1 as shipped, and what it does is not modelled");
        let refused = BuildError::Config { chip: device().name.clone(), why };
        assert_eq!(error, Some(refused));
    }
}

/// An LSI outside the datasheet's range is refused.
///
/// DS13867 rev 4 table 42: fLSI is 29.5 kHz to 34 kHz over temperature and
/// voltage, and tSU(LSI) at most 130 µs.
#[test]
fn an_lsi_outside_the_datasheet_is_refused() {
    let set = |symbol: &str, value: &str| Config::new(device()).param(symbol, value);
    for (symbol, value) in [("fLSI", "29.499 kHz"), ("fLSI", "34.001 kHz"), ("tSU(LSI)", "131 us")]
    {
        let error = set(symbol, value).unwrap_err();
        assert!(error.to_string().contains("outside the datasheet's limits"), "{error}");
    }
    for (symbol, value) in [("fLSI", "29.5 kHz"), ("fLSI", "34 kHz"), ("tSU(LSI)", "130 us")] {
        assert!(set(symbol, value).is_ok(), "{symbol} {value}");
    }
}

/// A slower LSI gives a longer timeout.
///
/// DS13867 rev 4 table 59: the timeouts are "based on a 32 kHz clock", and
/// fLSI is 29.5 kHz at its slowest (table 42).
#[test]
fn the_timeout_follows_the_lsi() {
    let config = Config::new(device()).params(Param::Typical);
    let mut b = bench_with(config.param("fLSI", "30 kHz").unwrap());
    b.start();
    // 16384 periods of 33.3 µs: 546.13 ms.
    let timeout = b.mcu.time_of_cycle(START) + Time::from_us(80) + Time::from_ps(546_133_333_333);
    assert_eq!(b.mcu.advance_to(timeout - Time::from_ns(100)), Ok(Stop::Deadline));
    assert!(!b.mcu.chip.held_in_reset());
    assert_eq!(b.mcu.advance_to(timeout), Ok(Stop::Deadline));
    assert!(b.mcu.chip.held_in_reset());
}

/// Shows RCC_CSR2's bits 31:25 on PA6 to PA0. On its first start it starts
/// the watchdog with RL = 0 and sleeps. It counts its starts in RAM.
const STARVED: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR
        movs r1, #1
        str r1, [r0]
        ldr r0, =0x50000000 @ GPIOA_MODER: PA0 to PA6 outputs
        ldr r1, =0xEBFFD555
        str r1, [r0]
        ldr r0, =0x40021060 @ RCC_CSR2
        ldr r1, [r0]
        lsrs r1, r1, #25
        ldr r2, =0x50000014 @ GPIOA_ODR
        str r1, [r2]
        ldr r1, =0x00800000 @ RMVF
        str r1, [r0]
        ldr r0, =0x20000800 @ the starts
        ldr r1, [r0]
        adds r1, #1
        str r1, [r0]
        cmp r1, #1
        bne sleep
        ldr r0, =0x40003000 @ IWDG_KR
        ldr r1, =0xCCCC
        str r1, [r0]
        ldr r1, =0x5555
        str r1, [r0]
        movs r1, #0
        str r1, [r0, #8] @ IWDG_RLR
    wait:
        ldr r1, [r0, #12] @ IWDG_SR
        cmp r1, #0
        bne wait
        ldr r1, =0xAAAA
        str r1, [r0]
    sleep:
        wfi
        b sleep
    "
);

/// Firmware that starts the watchdog and does not reload it is reset, sees
/// IWDGRSTF, and NRST shows the reset for 20 µs.
///
/// RM0490 rev 6 section 6.1.2: an "independent watchdog event (IWDG reset)"
/// generates a system reset, and "each internal reset source is led to a pulse
/// generator the output of which drives this pin" for at least 20 µs.
/// Section 6.4.23: IWDGRSTF and PINRSTF.
#[test]
fn firmware_that_starves_the_watchdog_is_reset() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&parse_elf(STARVED, EM_ARM).unwrap()).unwrap();
    assert_eq!(mcu.advance_to(Time::from_ms(2)), Ok(Stop::Deadline));
    let shown = (0..7).fold(0, |flags, n| {
        let pin = mcu.pad(&format!("PA{n}")).unwrap();
        match mcu.nets().level(pin) {
            Level::High => flags | 1 << n,
            Level::Low => flags,
            level => panic!("PA{n} is {level:?}"),
        }
    });
    assert_eq!(shown << 25, IWDGRSTF | PINRSTF);
    let nrst = mcu.pad("PF2").unwrap();
    let [(_, Level::High), (fell, Level::Low), (rose, Level::High)] = mcu.nets().history(nrst)[..]
    else {
        panic!("NRST did {:?}", mcu.nets().history(nrst))
    };
    let pulse = rose - fell;
    assert!(pulse >= Time::from_us(20) && pulse < Time::from_us(20) + Time::from_ns(100));
}

/// Unless set, the LSI's parameters are anywhere within the datasheet's
/// limits, as the simulation's seed chooses. DS13867 rev 4 table 42.
#[test]
fn the_lsi_is_as_the_simulation_chooses() {
    let mcu = Standalone::new(Config::new(device())).unwrap();
    let draw = |symbol| microsim_core::param::draw(mcu.sim.seed(), "U1", symbol);
    let hz = device().lsi_frequency.nearest(Param::Random, draw("fLSI")).unwrap().as_hz();
    let start_up = device().lsi_start_up.nearest(Param::Random, draw("tSU(LSI)")).unwrap();
    let mut b = bench_with(Config::new(device()));
    b.start();
    let timeout = Time::from_ps(4096 * 4 * 1_000_000_000_000 / hz);
    let reset = b.mcu.time_of_cycle(START) + start_up + timeout;
    assert_eq!(b.mcu.advance_to(reset - Time::from_ns(100)), Ok(Stop::Deadline));
    assert!(!b.mcu.chip.held_in_reset());
    assert_eq!(b.mcu.advance_to(reset + Time::from_ns(200)), Ok(Stop::Deadline));
    assert!(b.mcu.chip.held_in_reset());
}
