//! Tests of RCC and FLASH against the PY32F030 Reference Manual V1.6 ("RM")
//! and the PY32F030 Datasheet V1.8 ("DS").

use microsim_arm::Config as Core;
use microsim_arm::mcu::Builder;
use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::sim::{Clock, Sim};
use microsim_core::units::Frequency;
use microsim_desc::Parameter;
use microsim_loader::{EM_ARM, Segment, parse_elf};

use super::*;
use crate::py32f030::{Config, Standalone, device, part};
use crate::testing::add_crystal;

const MHZ: u64 = 1_000_000;

struct Bench {
    sim: Sim,
    clock: Clock,
    rcc: Rcc,
    shared: Shared,
    dma: Gate,
    cycle: u64,
}

/// RCC of `chip`, on a board with an HSE crystal of `hse` hertz and an LSE
/// crystal.
fn bench_of(chip: &Description, hse: u64) -> Bench {
    bench_with(F030, chip, hse)
}

/// The same with `traits`.
fn bench_with(traits: Traits, chip: &Description, hse: u64) -> Bench {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let mut builder = Builder::new("TEST", Core::cortex_m0plus(), chip.reset_hz);
    let mut component = sim.build_component("U1", None).on(rails);
    let start_up = chip.hsi_start_up.typical.unwrap();
    let oscillators = (Hsi { rate: chip.family.hsi.hz.into(), start_up }, TEST_LSI);
    let mut cx = Context::new(&mut component, &mut builder, chip.family, &chip.gates, oscillators);
    let times = chip.parameters.iter().filter(|parameter| parameter.symbol == "tLOCK");
    let typical = |parameter: &Parameter| parameter.time()?.typical;
    cx.times.extend(times.filter_map(|each| Some((each.symbol.clone(), typical(each)?))));
    // In place of the ports, which take the pins on a whole chip.
    let mut nets = |pads: &Option<[String; 2]>| pads.clone().unwrap().map(|pad| cx.pin(&pad));
    let (hse_nets, lse_nets) = (nets(&chip.hse_pins), nets(&chip.lse_pins));
    cx.shared.hse_pins = cx.crystal_pins(chip, &chip.hse_pins, Some(rails.gnd));
    cx.shared.lse_pins = cx.crystal_pins(chip, &chip.lse_pins, Some(rails.gnd));
    let rcc = Rcc::new(traits, chip.peripheral("RCC").unwrap(), chip, &mut cx);
    let (dma, shared) = (cx.gate("DMA"), cx.shared);
    add_crystal(&mut sim, hse_nets, rails.gnd, hse, Some(Time::from_ms(2)));
    add_crystal(&mut sim, lse_nets, rails.gnd, LSE_HZ, Some(Time::from_ms(5)));
    Bench { sim, clock: Clock::new(chip.reset_hz), rcc, shared, dma, cycle: 1 }
}

fn bench() -> Bench {
    bench_of(device(), 24 * MHZ)
}

impl Bench {
    fn with<R>(&mut self, act: impl FnOnce(&mut Rcc, &mut BusCx) -> R) -> R {
        let mut effects = vec![];
        let mut cx = BusCx::new(self.cycle, self.sim.nets(), &self.clock, &mut effects)
            .with_shared(&mut self.shared);
        let result = act(&mut self.rcc, &mut cx);
        if let Some(change) = cx.take_frequency() {
            self.clock.set_frequency(change.from_edge, change.rate);
        }
        result
    }

    fn try_write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        self.with(|rcc, cx| rcc.write(0x4002_1000 + offset, Size::Word, value, cx))
    }

    #[track_caller]
    fn write(&mut self, offset: u32, value: u32) {
        assert_eq!(self.try_write(offset, value), Ok(()));
    }

    /// Whether RCC refuses the write, and leaves the register as it was.
    fn refuses(&mut self, offset: u32, value: u32) -> bool {
        let before = self.read(offset);
        self.try_write(offset, value).is_err() && self.read(offset) == before
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.with(|rcc, cx| rcc.read(0x4002_1000 + offset, Size::Word, cx)).unwrap()
    }

    /// Let `time` pass, then poll RCC.
    fn wait(&mut self, time: Time) {
        let at = self.clock.time_of_edge(self.cycle) + time;
        self.cycle = self.clock.edge_at_or_after(at);
        self.with(Rcc::poll);
    }

    fn reset(&mut self, cause: Reset) {
        // As the chip does before it resets the peripherals.
        self.shared.clocks =
            microsim_stm32::clocks::Clocks::new(8 * MHZ, self.shared.clocks.limits());
        self.with(|rcc, cx| rcc.reset(cause, cx)).unwrap();
    }

    fn hclk(&self) -> u64 {
        self.shared.clocks.hclk()
    }

    /// Set HSI_FS to `fs` with the factory's trim.
    fn hsi(&mut self, fs: usize) {
        self.write(ICSCR, LSI_TRIM_RESET | FACTORY[fs].1);
    }
}

/// RM sections 8.6.1 to 8.6.19. HSIRDY is set as the HSI runs, and RCC_CSR has
/// the flag of the power-on reset.
#[test]
fn registers_start_with_their_reset_values() {
    let mut b = bench();
    assert_eq!(b.read(CR), HSION | HSIRDY);
    for offset in [CFGR, PLLCFGR, CIER, CIFR, CICR, 0x34, 0x3C, 0x40, CCIPR, BDCR] {
        assert_eq!(b.read(offset), 0, "{offset:#x}");
    }
    assert_eq!((b.read(ECSCR), b.read(AHBENR)), (0x0001_0000, 0x0000_0300));
    assert_eq!(b.read(CSR), PWRRSTF);
}

/// RM section 8.6.2: after the option bytes are loaded, "the hardware switches
/// to 8 MHz", and the factory's trim "will be written into this register".
#[test]
fn icscr_starts_at_8_mhz_with_the_factorys_trim() {
    let mut b = bench();
    assert_eq!((b.read(ICSCR), b.hclk()), (0x00FF_30FF, 8 * MHZ));
}

/// RM section 8.6.2: 000 is 4 MHz, 001 8 MHz, 010 16 MHz, 011 22.12 MHz, 100
/// 24 MHz, and 101 and above 4 MHz.
#[test]
fn hsi_fs_selects_the_hsis_frequency() {
    let mut b = bench();
    for (fs, hz) in [4_000_000, 8_000_000, 16_000_000, 22_120_000, 24_000_000].iter().enumerate() {
        b.hsi(fs);
        assert_eq!(b.hclk(), *hz);
    }
    b.write(ICSCR, LSI_TRIM_RESET | 0b101 << 13 | 0x10FF);
    assert_eq!(b.hclk(), 4 * MHZ);
}

/// RM section 8.6.2: "For each increase (decrease) by 1, the output frequency
/// of the HSI will increase (decrease) by about 0.1%".
#[test]
fn a_step_of_hsi_trim_changes_the_hsi_by_a_thousandth() {
    let mut b = bench();
    b.write(ICSCR, LSI_TRIM_RESET | 0x3100);
    assert_eq!(b.hclk(), 8_008_000);
    b.write(ICSCR, LSI_TRIM_RESET | 0x30FD);
    assert_eq!(b.hclk(), 7_984_000);
    assert!(b.refuses(ICSCR, LSI_TRIM_RESET | 0x3000), "far from the factory's trim");
}

/// RM section 8.6.2: LSI_TRIM and LSI_STARTUP. The model has neither.
#[test]
fn a_change_of_the_lsis_calibration_is_refused() {
    let mut b = bench();
    assert!(b.refuses(ICSCR, 0x00FE_30FF));
    assert!(b.refuses(ICSCR, 0x04FF_30FF));
    assert!(b.refuses(ICSCR, 0x02FF_30FF), "a reserved bit");
}

/// RM section 8.6.1: HSIDIV divides the HSI by 1 to 128. Section 8.6.3: HPRE
/// divides SYSCLK by 1, 2, 4, 8, 16, 64, 128, 256 or 512, and PPRE HCLK by 1,
/// 2, 4, 8 or 16.
#[test]
fn the_prescalers_divide_the_clock() {
    let mut b = bench();
    for code in 0..8 {
        b.write(CR, HSION | code << 11);
        assert_eq!(b.hclk(), (8 * MHZ) >> code);
    }
    b.write(CR, HSION);
    let divisors = [1, 1, 1, 1, 1, 1, 1, 1, 2, 4, 8, 16, 64, 128, 256, 512];
    for (code, divisor) in (0..).zip(divisors) {
        b.write(CFGR, code << 8);
        assert_eq!(b.hclk(), 8 * MHZ / divisor);
    }
    for (code, divisor) in (0..).zip([1, 1, 1, 1, 2, 4, 8, 16]) {
        b.write(CFGR, code << 12);
        assert_eq!((b.hclk(), b.shared.clocks.apb_divider()), (8 * MHZ, divisor));
    }
}

/// RM section 8.1.5: the PLL multiplies the HSI. Figure 8-1: by 2. DS table
/// 5-17: it locks after 15 µs, typical.
#[test]
fn the_pll_doubles_the_hsi_once_it_has_locked() {
    let mut b = bench();
    b.hsi(4);
    b.shared.clocks.set_flash_latency(1).unwrap();
    b.write(CR, HSION | PLLON);
    b.write(CFGR, PLL);
    assert_eq!((b.read(CR) & PLLRDY, b.read(CFGR), b.hclk()), (0, PLL, 24 * MHZ));
    b.wait(Time::from_us(14));
    assert_eq!((b.read(CR) & PLLRDY, b.hclk()), (0, 24 * MHZ));
    b.wait(Time::from_us(1));
    assert_eq!((b.read(CR) & PLLRDY, b.read(CFGR)), (PLLRDY, PLL | PLL << 3));
    assert_eq!(b.hclk(), 48 * MHZ);
}

/// tLOCK is a parameter of the chip: 40 µs at most, by DS table 5-17.
#[test]
fn a_slow_pll_locks_after_40_us() {
    let config = Config::new(device()).param("tLOCK", Param::Maximum).unwrap();
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    let words = [0x2000_0400_u32, 0x0800_0009, 0xE7FE_E7FE]; // b .
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    let mut write = |offset, value| mcu.write(0x4002_1000 + offset, Size::Word, value).unwrap();
    write(ICSCR, LSI_TRIM_RESET | FACTORY[4].1);
    write(CR, HSION | PLLON);
    let start = mcu.sim.now();
    for (time, locked) in [(39, 0), (41, PLLRDY)] {
        mcu.advance_to(start + Time::from_us(time)).unwrap();
        assert_eq!(mcu.read(0x4002_1000 + CR, Size::Word).unwrap() & PLLRDY, locked);
    }
}

/// RM section 4.8.1: without a wait state, the system clock is "24 MHz and
/// below".
#[test]
fn hclk_above_24_mhz_needs_the_wait_state() {
    let mut b = bench();
    b.hsi(4);
    b.write(CR, HSION | PLLON);
    b.wait(Time::from_us(15));
    assert!(b.refuses(CFGR, PLL));
    assert_eq!(b.hclk(), 24 * MHZ);
}

/// DS table 5-17: the PLL takes 16 to 24 MHz on the x6 version, and 24 MHz only
/// on the x7 version and the parts marked "-E". AN1065 V1.6 section 7 has it
/// take only 24 MHz on all: see [`super::erratum_tests`].
#[test]
fn the_pll_takes_only_its_parts_input_frequencies() {
    for (name, takes_16_mhz) in
        [("PY32F030K28T6", true), ("PY32F030K28T7", false), ("PY32F030K46U6-E", false)]
    {
        let mut b = bench_of(&part(name).unwrap(), 24 * MHZ);
        assert!(b.refuses(CR, HSION | PLLON), "8 MHz on {name}");
        b.hsi(2);
        assert_eq!(b.try_write(CR, HSION | PLLON).is_ok(), takes_16_mhz, "16 MHz on {name}");
        b.write(CR, HSION);
        b.hsi(4);
        b.write(CR, HSION | PLLON);
    }
}

/// RM section 8.1.5: "Once the PLL is enabled, these configured registers
/// cannot be changed". Section 8.6.1: PLLON "cannot be reset if the PLL clock
/// is used as the system clock".
#[test]
fn a_running_pll_keeps_its_source_and_a_used_one_runs_on() {
    let mut b = bench();
    b.hsi(4);
    b.shared.clocks.set_flash_latency(1).unwrap();
    b.write(CR, HSION | PLLON);
    assert!(b.refuses(PLLCFGR, PLLSRC));
    assert!(b.refuses(ICSCR, LSI_TRIM_RESET | FACTORY[2].1));
    b.wait(Time::from_us(15));
    b.write(CFGR, PLL);
    assert!(b.refuses(CR, HSION));
    b.write(CR, PLLON);
    assert_eq!(b.read(CR) & HSION, HSION, "the HSI is the PLL's input");
}

/// RM section 8.6.5: HSE_FREQ is 00 for off, 01 for 4 to 8 MHz, 10 for 8 to
/// 16 MHz and 11 for 16 to 32 MHz.
#[test]
fn the_hse_runs_only_in_the_range_that_hse_freq_selects() {
    for (hz, ranges) in [(4, 0b0010), (8, 0b0110), (12, 0b0100), (16, 0b1100), (32, 0b1000)] {
        for freq in 0..4 {
            let mut b = bench_of(device(), hz * MHZ);
            b.write(ECSCR, ECSCR_RESET | freq << 2);
            let runs = b.try_write(CR, HSION | HSEON).is_ok();
            assert_eq!(runs, ranges >> freq & 1 != 0, "{hz} MHz with {freq:02b}");
        }
    }
}

/// RM section 8.6.1: HSERDY says that the HSE is stable, and "When HSEON is
/// cleared, HSERDY is cleared immediately". HSEON "cannot be reset if HSE is
/// used [...] as the system clock".
#[test]
fn the_hse_can_be_the_system_clock() {
    let mut b = bench();
    b.write(ECSCR, ECSCR_RESET | 0b11 << 2);
    b.write(CR, HSION | HSEON);
    b.write(CFGR, HSE);
    b.wait(Time::from_us(1_999));
    assert_eq!((b.read(CR) & HSERDY, b.hclk()), (0, 8 * MHZ));
    b.wait(Time::from_us(1));
    assert_eq!((b.read(CR) & HSERDY, b.read(CFGR), b.hclk()), (HSERDY, 0b1001, 24 * MHZ));
    assert!(b.refuses(CR, HSION));
    b.write(CR, HSEON);
    assert_eq!(b.read(CR), HSEON | HSERDY, "HSIRDY falls with HSION");
    b.write(CR, HSION | HSEON);
    b.write(CFGR, HSISYS);
    assert_eq!(b.hclk(), 24 * MHZ, "the HSI is not ready yet");
    // DS table 5-15: tStab(HSI) 2 µs, typical.
    b.wait(Time::from_us(2));
    b.write(CR, HSION);
    assert_eq!((b.read(CR), b.hclk()), (HSION | HSIRDY, 8 * MHZ));
}

/// RM section 8.6.4: PLLSRC 1 selects the HSE.
#[test]
fn the_pll_doubles_the_hse() {
    let mut b = bench();
    b.shared.clocks.set_flash_latency(1).unwrap();
    b.write(ECSCR, ECSCR_RESET | 0b11 << 2);
    b.write(PLLCFGR, PLLSRC);
    assert!(b.refuses(CR, HSION | PLLON), "without the HSE");
    b.write(CR, HSION | HSEON | PLLON);
    b.write(CFGR, PLL);
    b.wait(Time::from_us(2_014));
    assert_eq!(b.hclk(), 8 * MHZ);
    b.wait(Time::from_us(1));
    assert_eq!(b.hclk(), 48 * MHZ);
}

/// RM section 8.1.4: the LSI is at 32.768 kHz and can be the system clock. DS
/// table 5-16: it takes 150 µs to settle, typical.
#[test]
fn the_lsi_can_be_the_system_clock() {
    let mut b = bench();
    b.write(CSR, LSION);
    b.write(CFGR, LSI);
    b.wait(Time::from_us(149));
    assert_eq!((b.read(CSR) & LSIRDY, b.hclk()), (0, 8 * MHZ));
    b.wait(Time::from_us(1));
    assert_eq!((b.read(CSR) & LSIRDY, b.hclk()), (LSIRDY, 32_768));
    assert!(b.refuses(CSR, 0));
}

/// RM section 8.6.18: "When PWR_CR1.DBP is 1, it is allowed to write to this
/// register".
#[test]
fn the_lse_runs_once_dbp_lets_bdcr_be_written() {
    let mut b = bench();
    b.write(BDCR, LSEON);
    assert_eq!(b.read(BDCR), 0);
    b.shared.dbp = true;
    b.write(BDCR, LSEON);
    b.write(CFGR, LSE);
    assert_eq!((b.read(BDCR), b.hclk()), (LSEON, 8 * MHZ));
    b.wait(Time::from_ms(5));
    assert_eq!((b.read(BDCR), b.hclk()), (LSEON | LSERDY, 32_768));
    assert!(b.refuses(BDCR, 0));
}

/// RM section 8.6.18, RTCSEL: "Once the RTC clock source is selected, it cannot
/// be changed", but by "BDRST soft reset to 00".
#[test]
fn only_bdrst_changes_the_rtcs_clock() {
    let mut b = bench();
    b.shared.dbp = true;
    b.write(CSR, LSION);
    b.write(BDCR, RTCSEL_LSI);
    assert_eq!(b.shared.rtc.source, None, "RTCEN is clear");
    b.write(BDCR, RTCSEL_LSI | RTCEN);
    assert_eq!(b.shared.rtc.source, Some(RtcClock::Lsi));
    for value in [RTCSEL_LSE | RTCEN, RTCSEL_LSI, 0] {
        assert!(b.refuses(BDCR, value), "{value:#x}");
    }
    assert!(b.refuses(CSR, 0), "the LSI clocks the RTC");
    b.write(BDCR, RTCSEL_LSI | RTCEN | BDRST);
    assert_eq!((b.read(BDCR), b.shared.rtc.source), (BDRST, None));
    b.write(CSR, 0);
    b.write(BDCR, LSEON | RTCSEL_LSE | RTCEN);
    assert_eq!(b.shared.rtc.source, Some(RtcClock::Lse));
    assert!(b.refuses(BDCR, RTCSEL_LSE | RTCEN), "the LSE clocks the RTC");
}

/// RM section 24.3.2: with any reset but a power reset, "the clock source
/// enable signal sent to the RTC module cannot be reset, nor the clock source
/// selection control". Section 8.6.19: LSION is reset by a system reset.
#[test]
fn a_system_reset_keeps_the_rtcs_clock_running() {
    let mut b = bench();
    b.shared.dbp = true;
    b.write(CSR, LSION);
    b.write(BDCR, RTCSEL_LSI | RTCEN);
    let started = b.shared.lsi.started();
    b.wait(Time::from_ms(1));
    b.reset(Reset::Software);
    assert_eq!((b.read(BDCR), b.read(CSR) & LSION), (RTCSEL_LSI | RTCEN, 0));
    assert_eq!((b.shared.rtc.source, b.shared.lsi.started()), (Some(RtcClock::Lsi), started));
    b.reset(Reset::PowerOn);
    assert_eq!((b.read(BDCR), b.shared.rtc.source), (0, None));
}

/// RM section 8.6.5: LSE_DRIVER 00 is "close LSE".
#[test]
fn the_lse_needs_a_drive() {
    let mut b = bench();
    b.shared.dbp = true;
    b.write(ECSCR, 0);
    assert!(b.refuses(BDCR, LSEON));
    b.write(ECSCR, 0b10 << 16);
    b.write(BDCR, LSEON);
    assert!(b.refuses(ECSCR, 0));
}

/// RM section 8.6.7: a flag is set when its clock is ready and its enable is
/// set. Section 8.6.8: RCC_CICR clears it.
#[test]
fn a_clock_that_becomes_ready_sets_its_flag_and_requests_the_interrupt() {
    let mut b = bench();
    b.wait(Time::from_us(10));
    b.write(CIER, HSIRDYF);
    b.write(CIER, READY_FLAGS);
    assert_eq!(b.read(CIFR), 0, "the HSI was ready before its enable was set");
    b.write(CSR, LSION);
    b.wait(Time::from_us(150));
    assert_eq!(b.read(CIFR), LSIRDYF);
    // RM section 12.1.3: RCC has interrupt 4.
    assert_eq!(b.rcc.interrupts(b.cycle), 1 << 4);
    b.write(CICR, LSIRDYF);
    assert_eq!((b.read(CIFR), b.rcc.interrupts(b.cycle)), (0, 0));
    b.wait(Time::from_us(10));
    assert_eq!(b.read(CIFR), 0, "once for each time it becomes ready");
}

/// RM section 8.6.14: DMAEN is bit 0. FLASHEN and SRAMEN act in sleep mode
/// only, which the model does not have.
#[test]
fn an_enable_bit_opens_its_peripherals_gate() {
    let mut b = bench();
    assert!(!b.shared.gates.is_on(b.dma));
    b.write(AHBENR, 0x301);
    assert!(b.shared.gates.is_on(b.dma));
    b.write(AHBENR, 0x300);
    assert!(!b.shared.gates.is_on(b.dma));
    assert!(b.refuses(AHBENR, 0x200) && b.refuses(AHBENR, 0x100));
    assert!(b.refuses(AHBENR, 0x302), "a reserved bit");
}

/// RM section 8.6.19: each reset has its flag, which RMVF clears and only a
/// power reset resets. Section 7.1.3: a reset inside the chip does not show on
/// NRST.
#[test]
fn the_reset_flags_add_up_until_rmvf_or_a_power_reset() {
    let mut b = bench();
    b.write(CSR, RMVF);
    assert_eq!(b.read(CSR) & RESET_FLAGS, 0);
    b.reset(Reset::Software);
    assert_eq!(b.read(CSR), 1 << 28);
    b.reset(Reset::External);
    b.reset(Reset::Watchdog);
    b.reset(Reset::WindowWatchdog);
    assert_eq!(b.read(CSR), 0b1111 << 27 & !(1 << 27) | 1 << 26);
    b.reset(Reset::OptionBytes);
    assert_eq!(b.read(CSR), 0b1110 << 27 | 0b11 << 25);
    b.reset(Reset::PowerOn);
    assert_eq!(b.read(CSR), 1 << 27);
}

/// RM section 8.6.2: RCC_ICSCR is "reset by POR/BOR", so other resets keep the
/// HSI's frequency.
#[test]
fn only_a_power_reset_puts_the_hsis_frequency_back() {
    let mut b = bench();
    b.hsi(4);
    b.write(CFGR, 0b1000 << 8);
    b.reset(Reset::Software);
    assert_eq!((b.read(CFGR), b.hclk(), b.clock.hz()), (0, 24 * MHZ, 24 * MHZ));
    b.reset(Reset::PowerOn);
    assert_eq!((b.read(ICSCR), b.hclk()), (0x00FF_30FF, 8 * MHZ));
}

/// RM section 8.6: "The registers of this module can be accessed with word
/// (32-bit), half-word (16-bit) and byte (8-bit)".
#[test]
fn a_byte_write_keeps_the_other_bytes() {
    let mut b = bench();
    b.with(|rcc, cx| rcc.write(0x4002_1000 + CFGR + 1, Size::Byte, 0b0100_1000, cx)).unwrap();
    assert_eq!(b.read(CFGR), 0b0100_1000 << 8);
    let byte = b.with(|rcc, cx| rcc.read(0x4002_1000 + ICSCR + 2, Size::Byte, cx));
    assert_eq!(byte, Ok(0xFF));
}

/// What the model does not do is refused.
#[test]
fn what_is_not_modelled_is_refused() {
    let mut b = bench();
    b.shared.dbp = true;
    for (offset, value) in [
        (CR, HSION | CSSON),
        (CR, HSION | 1 << 9),
        (CR, HSION | HSEON), // HSE_FREQ is 00.
        (CFGR, 0b010 << 24), // MCO of the HSI_10M.
        (CFGR, 0b101),
        (PLLCFGR, 0b10),
        (CIER, 1 << 2),
        (CCIPR, 1),
        (BDCR, LSEBYP),
        (BDCR, LSECSSON),
        (BDCR, RTCEN | RTCSEL_HSE), // The HSE is off.
        (BDCR, RTCEN | RTCSEL_LSI), // The LSI is off.
        (BDCR, RTCEN | RTCSEL_LSE), // So is the LSE.
        (BDCR, LSCOEN),
        (CSR, NRST_FLTDIS),
    ] {
        assert!(b.refuses(offset, value), "{offset:#x} {value:#x}");
    }
    // RM section 8.6.17: the kernel clock selections are kept.
    b.write(CCIPR, LPTIMSEL | COMPSEL[0] | COMPSEL[1] | PVDSEL);
    assert_eq!(b.read(CCIPR), 0x000C_0380);
}

/// What Puya's start-up code does, and then the PLL at 48 MHz: RM sections 4.5,
/// 4.8.1 and 8.6. The program reads the factory words of a chip with trims of
/// its own.
#[test]
fn firmware_calibrates_the_hsi_and_runs_at_48_mhz() {
    let program = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40021000 @ RCC
            ldr r1, [r0, #4]    @ ICSCR = ICSCR & 0xFFFF0000 | 1 << 13 | word
            lsrs r1, #16
            lsls r1, #16
            movs r2, #1
            lsls r2, #13
            orrs r1, r2
            ldr r3, =0x1FFF0F00
            ldr r2, [r3, #4]
            orrs r1, r2
            str r1, [r0, #4]
            lsrs r1, #16        @ and the same for 24 MHz
            lsls r1, #16
            ldr r2, [r3, #0x10]
            orrs r1, r2
            str r1, [r0, #4]
            ldr r2, =0x40022000 @ FLASH_ACR: LATENCY
            movs r1, #1
            str r1, [r2]
            ldr r1, =0x01000100 @ PLLON, HSION
            str r1, [r0]
            movs r1, #2         @ SW: the PLL
            str r1, [r0, #8]
        1:  ldr r1, [r0, #8]
            cmp r1, #0x12       @ and SWS
            bne 1b
            b .
        "
    );
    let config = Config::new(device())
        .factory_word(0x1FFF_0F04, 1 << 13 | 0x0ABC)
        .and_then(|config| config.factory_word(0x1FFF_0F10, 0b100 << 13 | 0x0DEF))
        .unwrap();
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&parse_elf(program, EM_ARM).unwrap()).unwrap();
    mcu.advance_to(Time::from_us(100)).unwrap();
    let cycles = mcu.cycles();
    mcu.advance_to(Time::from_us(1_100)).unwrap();
    assert!((mcu.cycles() - cycles).abs_diff(48_000) < 5, "{}", mcu.cycles() - cycles);
}

/// Section 8.6.2: the factory's trim of the LSI is "stored in 0x1FFF 0FA4" and
/// is in LSI_TRIM from reset. Puya's start-up code copies it there again.
#[test]
fn the_factorys_trim_of_the_lsi_can_be_copied_to_icscr() {
    let config = Config::new(device()).factory_word(0x1FFF_0FA4, 0x0AB).unwrap();
    let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
    assert_eq!(mcu.read(0x1FFF_0FA4, Size::Word), Ok(0x0AB));
    let icscr = mcu.read(0x4002_1004, Size::Word).unwrap();
    assert_eq!(icscr >> 16, 0x0AB);
    assert_eq!(mcu.write(0x4002_1004, Size::Word, icscr), Ok(()));
}

/// The factory's words differ per chip, but not every address has one.
#[test]
fn a_factory_word_that_the_chip_does_not_have_is_refused() {
    let why = Config::new(device()).factory_word(0x1FFF_0F80, 0).unwrap_err();
    assert_eq!(why.to_string(), "the PY32F030K28T6 has no factory word 0x1fff0f80");
}

/// DS table 5-16: ±3 % at 25 °C, and ±20 % over temperature.
#[test]
fn an_lsi_outside_the_datasheet_is_refused() {
    let set = |hz| Config::new(device()).param("fLSI", Frequency::from_hz(hz));
    assert!(set(25_428).is_ok() && set(40_501).is_ok());
    assert!(set(25_427).is_err() && set(40_502).is_err());
}

mod f040;
