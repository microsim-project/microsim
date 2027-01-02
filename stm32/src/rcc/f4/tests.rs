//! Tests of RCC on the STM32F411xE, on its own: RM0383 rev 4 chapter 6 and
//! DS10314 rev 8.

use microsim_arm::mcu::Builder;
use microsim_arm::v7m::Config;
use microsim_core::sim::{Clock, Sim};

use super::*;
use crate::Param;
use crate::clocks::TOO_FAST;
use crate::lsi::Lsi;
use crate::stm32f411::device;
use crate::testing::{boot0_low, crystal_add};

const MHZ: u64 = 1_000_000;

const AHB1ENR: u32 = 0x30;
const APB1ENR: u32 = 0x40;
const APB2ENR: u32 = 0x44;

/// The PLL's longest lock time in microseconds: DS10314 rev 8 table 41.
const LOCK: u64 = 300;

/// PPRE1 100: PCLK1 is HCLK / 2.
const APB1_2: u32 = 0b100 << 10;

/// RCC refusing something it does not model.
fn refusal<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

struct Bench {
    sim: Sim,
    rcc: Rcc,
    clock: Clock,
    shared: Shared,
    gates: Vec<(&'static str, Gate)>,
    /// The frequency the last access asked the chip's clock to change to.
    switched: Option<u64>,
    /// The cycle of the accesses, at the chip's 16 MHz after reset.
    cycle: u64,
}

/// The peripherals whose gates [`Bench::gate`] knows.
const GATED: [&str; 6] = ["GPIOA", "GPIOH", "DMA2", "USART1", "USART2", "PWR"];

/// RCC of the STM32F411xE.
fn bench() -> Bench {
    let device = device();
    let hz = device.reset_hz;
    let mut sim = Sim::new();
    let rails = sim.supply_add("VDD", "GND", 3.3);
    let mut builder = Builder::new("TEST", Config::cortex_m4f(), hz);
    let mut chip = sim.component_build("U1", None).on(rails);
    let start_up = device.hsi_start_up.nearest(Param::Typical, 0).unwrap();
    let hsi = Hsi { rate: device.family.hsi.hz.into(), start_up };
    // DS10314 rev 8 table 40: 32 kHz and 15 µs, typical.
    let lsi = Lsi { hz: 32_000, start_up: Time::from_us(15) };
    let mut cx = Context::new(&mut chip, &mut builder, device.family, &device.gates, (hsi, lsi));
    cx.times.insert("tLOCK".into(), Time::from_us(LOCK));
    // In place of the ports, which take the pins on a whole chip.
    for pad in device.lse_pins.iter().chain(&device.hse_pins).flatten() {
        cx.pin(pad);
    }
    cx.shared.rails = Some(rails);
    cx.shared.lse_pins = cx.crystal_pins(device, &device.lse_pins, Some(rails.gnd));
    cx.shared.hse_pins = cx.crystal_pins(device, &device.hse_pins, Some(rails.gnd));
    let gates = GATED.map(|name| (name, cx.gate(name))).to_vec();
    let rcc = Rcc::new(device.peripheral("RCC").unwrap(), device, &cx);
    let shared = cx.shared;
    Bench { sim, rcc, clock: Clock::new(hz), shared, gates, switched: None, cycle: 1 }
}

/// RCC with an HSE crystal of `hz` that starts in 1 ms.
fn with_hse(hz: u64) -> Bench {
    let mut b = bench();
    crystal_add(&mut b.sim, b.shared.hse_pins.as_ref(), hz, Time::from_ms(1));
    b
}

/// Cycles at 16 MHz in `us` microseconds.
fn us(us: u64) -> u64 {
    16 * us
}

/// RCC_PLLCFGR for the PLL from `source`: M, N and P, and Q of 4.
fn pll(source: u32, m: u32, n: u32, p: u32) -> u32 {
    PLLCFGR_BIT_29 | 4 << 24 | source | (p / 2 - 1) << 16 | n << 6 | m
}

impl Bench {
    fn with<T>(&mut self, what: impl FnOnce(&mut Rcc, &mut BusCx) -> T) -> T {
        let mut effects = vec![];
        let mut cx = BusCx::new(self.cycle, self.sim.nets(), &self.clock, &mut effects)
            .with_shared(&mut self.shared);
        let result = what(&mut self.rcc, &mut cx);
        self.switched = cx.frequency_take().map(|change| change.rate.hz);
        result
    }

    fn read(&mut self, offset: u32) -> Result<u32, PeripheralFault> {
        self.read_sized(offset, Size::Word)
    }

    fn read_sized(&mut self, offset: u32, size: Size) -> Result<u32, PeripheralFault> {
        self.with(|rcc, cx| rcc.read(rcc.base + offset, size, cx))
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        self.write_sized(offset, Size::Word, value)
    }

    fn write_sized(&mut self, offset: u32, size: Size, value: u32) -> Result<(), PeripheralFault> {
        self.with(|rcc, cx| rcc.write(rcc.base + offset, size, value, cx))
    }

    /// Whether `bits` of the register at `offset` are all set.
    fn has(&mut self, offset: u32, bits: u32) -> bool {
        self.read(offset).unwrap() & bits == bits
    }

    /// Poll RCC, as the chip does when RCC's wait ends.
    fn poll(&mut self) {
        self.with(Rcc::poll);
    }

    fn reset(&mut self, cause: Reset) {
        self.with(|rcc, cx| rcc.reset(cause, cx)).unwrap();
    }

    fn gate(&self, name: &str) -> bool {
        self.shared.gates.is_on(self.gates.iter().find(|(n, _)| *n == name).unwrap().1)
    }

    /// Give the flash the three wait states that 100 MHz needs (RM0383 rev 4
    /// table 5), as FLASH_ACR would, and the regulator scale 1, as PWR_CR.
    fn full_speed(&mut self) {
        self.shared.clocks.flash_latency_set(3).unwrap();
        self.shared.voltage_scale = 1;
    }

    /// Start the PLL with `pllcfgr`, and the HSE before it if that is its
    /// input, and wait for it to lock.
    fn pll_start(&mut self, pllcfgr: u32) {
        let hse = if pllcfgr & PLLSRC != 0 { HSEON } else { 0 };
        self.write(PLLCFGR, pllcfgr).unwrap();
        self.write(CR, 0x81 | hse).unwrap();
        self.write(CR, 0x81 | hse | PLLON).unwrap();
        self.cycle += us(LOCK) + if hse != 0 { us(1_000) } else { 0 };
    }
}

/// RM0383 rev 4 section 6.3: the reset values. RCC_CR has HSIRDY set by the
/// time that firmware reads it, which section 6.3.1 leaves out.
///
/// Sections 6.3.13 and 6.3.16 have RCC_AHB1LPENR 0x0061_900F and RCC_APB2LPENR
/// 0x0007_7930, without the bits of GPIOE, GPIOH, SPI5 and TIM1. The values
/// here are an STM32F411RET6's.
#[test]
fn registers_start_with_their_reset_values() {
    let mut b = bench();
    let values = [
        (CR, 0x0000_0083),
        (PLLCFGR, 0x2400_3010),
        (CFGR, 0),
        (CIR, 0),
        (AHB1RSTR, 0),
        (AHB2RSTR, 0),
        (APB1RSTR, 0),
        (APB2RSTR, 0),
        (AHB1ENR, 0),
        (0x34, 0),
        (APB1ENR, 0),
        (APB2ENR, 0),
        (AHB1LPENR, 0x0061_909F),
        (AHB2LPENR, 0x0000_0080),
        (APB1LPENR, 0x10E2_C80F),
        (APB2LPENR, 0x0017_7931),
        (BDCR, 0),
        (CSR, 0x0E00_0000),
        (DCKCFGR, 0),
    ];
    for (offset, value) in values {
        assert_eq!(b.read(offset), Ok(value), "{offset:#x}");
    }
    assert!(GATED.iter().all(|name| !b.gate(name)));
}

/// RM0383 rev 4 section 6.3: RCC takes word, half-word and byte accesses.
#[test]
fn rcc_takes_bytes_and_half_words() {
    let mut b = bench();
    assert_eq!(b.read_sized(CR, Size::Byte), Ok(0x83));
    assert_eq!(b.read_sized(CSR + 3, Size::Byte), Ok(0x0E));
    assert_eq!(b.read_sized(PLLCFGR, Size::Half), Ok(0x3010));
    b.write_sized(AHB1ENR + 2, Size::Byte, 1 << 6).unwrap(); // DMA2EN, bit 22
    assert!(b.gate("DMA2"));
}

/// The enable registers open the gates of their peripherals.
///
/// RM0383 rev 4 sections 6.3.9, 6.3.11 and 6.3.12: GPIOAEN is bit 0 of
/// RCC_AHB1ENR, GPIOHEN bit 7, DMA2EN bit 22, USART2EN bit 17 of RCC_APB1ENR,
/// PWREN bit 28, and USART1EN bit 4 of RCC_APB2ENR.
#[test]
fn the_enable_registers_switch_the_gates() {
    let mut b = bench();
    b.write(AHB1ENR, 1 << 22 | 1 << 7 | 1).unwrap();
    b.write(APB1ENR, 1 << 28 | 1 << 17).unwrap();
    b.write(APB2ENR, 1 << 4).unwrap();
    assert!(GATED.iter().all(|name| b.gate(name)));
    b.write(APB1ENR, 1 << 28).unwrap();
    assert!(!b.gate("USART2") && b.gate("PWR"));
    let reserved = refusal("setting a reserved bit in an RCC clock enable register");
    assert_eq!(b.write(AHB1ENR, 1 << 5), reserved);
}

/// RM0383 rev 4 sections 6.3.5 to 6.3.8: the reset registers have their bits
/// in the places of the enable registers.
#[test]
fn the_reset_registers_have_the_bits_of_the_enable_registers() {
    let mut b = bench();
    for (offset, bits) in
        [(AHB1RSTR, 1 << 22 | 1 << 7), (AHB2RSTR, 1 << 7), (APB1RSTR, 1 << 17), (APB2RSTR, 1 << 4)]
    {
        assert_eq!(b.write(offset, bits), Ok(()), "{offset:#x}");
        assert_eq!(b.read(offset), Ok(bits), "{offset:#x}");
    }
    let reserved = refusal("setting a reserved bit in a peripheral reset register of RCC");
    assert_eq!(b.write(AHB1RSTR, 1 << 5), reserved);
}

/// RM0383 rev 4 sections 6.3.13 to 6.3.16: the clocks in Sleep mode. The model
/// stops none there, so their registers may not change.
#[test]
fn the_clocks_in_sleep_mode_stay_as_after_reset() {
    let mut b = bench();
    let what = "a change of a peripheral's clock in Sleep mode (RCC_AHB1LPENR, RCC_AHB2LPENR, \
                RCC_APB1LPENR or RCC_APB2LPENR)";
    assert_eq!(b.write(AHB1LPENR, 0), refusal(what));
    assert_eq!(b.write(AHB1LPENR, 0x0061_909F), Ok(()));
}

/// A reset puts the registers back, but RCC_BDCR, which only a backup domain
/// reset resets, and RCC_CSR's reset flags, which only a power reset resets.
///
/// RM0383 rev 4 sections 6.3.17 and 6.3.18.
#[test]
fn a_system_reset_keeps_rcc_bdcr_and_the_reset_flags() {
    let mut b = bench();
    b.shared.dbp = true;
    b.write(BDCR, RTCSEL_LSI).unwrap();
    b.write(CFGR, APB1_2).unwrap();
    b.write(PLLCFGR, pll(0, 8, 100, 2)).unwrap();
    b.write(DCKCFGR, TIMPRE).unwrap();
    b.write(APB1ENR, 1 << 17).unwrap();
    b.reset(Reset::Software);
    assert_eq!(b.read(BDCR), Ok(RTCSEL_LSI));
    assert_eq!((b.read(CFGR), b.read(APB1ENR), b.read(DCKCFGR)), (Ok(0), Ok(0), Ok(0)));
    assert_eq!(b.read(PLLCFGR), Ok(0x2400_3010));
    assert_eq!(b.read(CSR), Ok(PORRSTF | PINRSTF | BORRSTF | SFTRSTF));
    b.reset(Reset::PowerOn);
    assert_eq!((b.read(BDCR), b.read(CSR)), (Ok(0), Ok(0x0E00_0000)));
}

/// RM0383 rev 4 section 6.3.1 has RCC_CR reset to 0x0000_XX83, HSEBYP clear.
/// On an STM32F411RET6, HSEBYP keeps its value over a reset by NRST and over a
/// software reset.
#[test]
fn only_a_power_on_reset_clears_hsebyp() {
    let mut b = bench();
    for (cause, kept) in [(Reset::External, HSEBYP), (Reset::Software, HSEBYP), (Reset::PowerOn, 0)]
    {
        b.write(CR, CR_RESET | HSEBYP).unwrap();
        b.reset(cause);
        assert_eq!(b.read(CR), Ok(CR_RESET | kept), "{cause:?}");
    }
    b.write(CR, CR_RESET).unwrap();
    b.reset(Reset::Software);
    assert_eq!(b.read(CR), Ok(CR_RESET));
}

/// RM0383 rev 4 section 6.3.2: bit 29 of RCC_PLLCFGR is reserved, and 1 after
/// reset. An STM32F411RET6 keeps a 0 that is written there.
#[test]
fn bit_29_of_pllcfgr_keeps_what_is_written() {
    let mut b = bench();
    b.write(PLLCFGR, 0x0400_3010).unwrap();
    assert_eq!(b.read(PLLCFGR), Ok(0x0400_3010));
    b.write(PLLCFGR, 0x2400_3010).unwrap();
    assert_eq!(b.read(PLLCFGR), Ok(0x2400_3010));
}

/// Each reset sets its flag, and PINRSTF, as every reset source acts "on the
/// NRST pin". RMVF clears them.
///
/// RM0383 rev 4 sections 6.1.2 and 6.3.18: SFTRSTF is bit 28, IWDGRSTF bit 29,
/// WWDGRSTF bit 30 and RMVF bit 24. An STM32F411RET6 sets the same flags, and
/// reads RMVF as 0.
#[test]
fn each_reset_sets_its_flag_and_rmvf_clears_them() {
    let mut b = bench();
    for (cause, flag) in [
        (Reset::External, PINRSTF),
        (Reset::Software, SFTRSTF | PINRSTF),
        (Reset::Watchdog, IWDGRSTF | PINRSTF),
        (Reset::WindowWatchdog, WWDGRSTF | PINRSTF),
    ] {
        b.write(CSR, RMVF).unwrap();
        assert_eq!(b.read(CSR), Ok(0));
        b.reset(cause);
        assert_eq!(b.read(CSR), Ok(flag), "{cause:?}");
    }
}

/// RM0383 rev 4 section 6.3.18: LSION switches the LSI, and LSIRDY rises once
/// it is stable. DS10314 rev 8 table 40: tsu(LSI) is 15 µs, typical.
#[test]
fn lsion_starts_the_lsi() {
    let mut b = bench();
    b.write(CSR, LSION).unwrap();
    b.cycle += us(15) - 1;
    assert!(!b.has(CSR, LSIRDY));
    b.cycle += 1;
    assert!(b.has(CSR, LSIRDY));
}

/// RM0383 rev 4 section 6.3.1: "After the HSION bit is cleared, HSIRDY goes low
/// after 6 HSI clock cycles." DS10314 rev 8 table 39: set again, the HSI is
/// ready after 2.2 µs, typical.
#[test]
fn hsirdy_drops_six_cycles_after_hsion_is_cleared() {
    let mut b = with_hse(16 * MHZ);
    b.write(CR, 0x81 | HSEON).unwrap();
    b.cycle += us(1_000);
    b.write(CFGR, HSE).unwrap();
    assert_eq!(b.read(CFGR), Ok(HSE << 2 | HSE));
    b.write(CR, 0x80 | HSEON).unwrap();
    b.cycle += 5;
    assert!(b.has(CR, HSIRDY));
    b.cycle += 1;
    assert!(!b.has(CR, HSIRDY));
    b.write(CR, 0x81 | HSEON).unwrap();
    // 2.2 µs are 35.2 cycles.
    b.cycle += 35;
    assert!(!b.has(CR, HSIRDY));
    b.cycle += 1;
    assert!(b.has(CR, HSIRDY));
}

/// PLLRDY drops after PLLON is cleared. RM0383 rev 4 does not say when, and
/// the model takes the 3 HSI cycles of an STM32F303. On an STM32F411RET6, one
/// or two reads right after the write still have it set.
#[test]
fn pllrdy_drops_after_pllon_is_cleared() {
    let mut b = bench();
    b.pll_start(pll(0, 8, 100, 2));
    assert!(b.has(CR, PLLRDY));
    b.write(CR, 0x81).unwrap();
    b.cycle += 2;
    assert!(b.has(CR, PLLRDY));
    b.cycle += 1;
    assert!(!b.has(CR, PLLRDY));
}

/// DS10314 rev 8 table 39: the HSI is off by -8 to 5.5 %. What is made from it
/// is off by as much, while the limits are for the nominal frequency: the PLL's
/// 100 MHz is allowed.
#[test]
fn every_clock_made_from_the_hsi_is_off_as_the_hsi_is() {
    use crate::stm32f411::{Config, Standalone};
    // The core sleeps.
    let elf = microsim_asm::thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
    );
    let program = microsim_loader::elf_parse(elf, microsim_loader::EM_ARM).unwrap();
    for (param, hsi) in [(Param::Minimum, 14_720_000), (Param::Maximum, 16_880_000)] {
        let config = Config::new(device()).skip_start_up().params(Param::Typical);
        let mut mcu = boot0_low(config.param("fHSI", param).unwrap()).unwrap();
        mcu.load(&program).unwrap();
        let rcc = 0x4002_3800;
        let rate = |mcu: &Standalone| mcu.chip.clock().rate();
        assert_eq!(rate(&mcu), Rate { hz: hsi, nominal_hz: 16 * MHZ });
        mcu.write(rcc + CFGR, Size::Word, 0b1000 << 4).unwrap();
        assert_eq!(rate(&mcu), Rate { hz: hsi / 2, nominal_hz: 8 * MHZ });
        // Scale 1 and 3 wait states, for 100 MHz.
        mcu.write(rcc + APB1ENR, Size::Word, 1 << 28).unwrap();
        mcu.write(0x4000_7000, Size::Word, 0b11 << 14).unwrap();
        mcu.write(0x4002_3C00, Size::Word, 3).unwrap();
        mcu.write(rcc + PLLCFGR, Size::Word, pll(0, 8, 100, 2)).unwrap();
        mcu.write(rcc + CR, Size::Word, 0x81 | PLLON).unwrap();
        mcu.write(rcc + CFGR, Size::Word, 0b100 << 10 | PLL).unwrap();
        mcu.run_until(Time::from_us(400)).unwrap();
        assert_eq!(rate(&mcu), Rate { hz: hsi * 100 / 16, nominal_hz: 100 * MHZ });
    }
}

/// RM0383 rev 4 section 6.3.1: HSION, HSEON and PLLON cannot be cleared while
/// their clock "is used directly or indirectly as the system clock".
#[test]
fn a_clock_that_drives_sysclk_may_not_be_stopped() {
    let mut b = with_hse(8 * MHZ);
    let hsi = "clearing HSION while the HSI clocks SYSCLK or is asked to";
    assert_eq!(b.write(CR, 0x80), refusal(hsi));
    b.pll_start(pll(PLLSRC, 8, 192, 6));
    b.shared.clocks.flash_latency_set(1).unwrap();
    b.write(CFGR, PLL).unwrap();
    assert_eq!(b.read(CFGR), Ok(PLL << 2 | PLL));
    let hse = "clearing HSEON while the HSE clocks SYSCLK or is asked to";
    assert_eq!(b.write(CR, 0x81 | PLLON), refusal(hse));
    let pll = "clearing PLLON while the PLL clocks SYSCLK or is asked to";
    assert_eq!(b.write(CR, 0x81 | HSEON), refusal(pll));
    assert_eq!(b.write(CR, 0x80 | HSEON | PLLON), Ok(()), "the HSI clocks nothing");
}

/// RM0383 rev 4 section 6.2.6: "A switch from one clock source to another
/// occurs only if the target clock source is ready", and SWS shows the clock in
/// use (section 6.3.3).
#[test]
fn switching_to_a_clock_that_is_not_ready_keeps_sws() {
    let mut b = with_hse(8 * MHZ);
    b.write(CR, 0x81 | HSEON).unwrap();
    b.write(CFGR, HSE).unwrap();
    assert_eq!((b.read(CFGR), b.switched), (Ok(HSE), None), "SWS is still the HSI");
    b.cycle += us(1_000) - 1;
    b.poll();
    assert_eq!(b.read(CFGR), Ok(HSE));
    b.cycle += 1;
    b.poll();
    assert_eq!(b.switched, Some(8 * MHZ));
    assert_eq!(b.read(CFGR), Ok(HSE << 2 | HSE));
}

/// The PLL gives 100 MHz, the most the AHB takes, from the 16 MHz HSI over 8
/// times 100 over 2, once it has locked. PCLK1 has to be divided to 50 MHz.
///
/// RM0383 rev 4 section 6.3.2: "f(VCO clock) = f(PLL clock input) × (PLLN /
/// PLLM)" and "f(PLL general clock output) = f(VCO clock) / PLLP". Section 6.2:
/// the AHB and APB2 go to 100 MHz and APB1 to 50 MHz. DS10314 rev 8 table 41:
/// tLOCK is at most 300 µs.
#[test]
fn the_pll_gives_100_mhz_from_the_hsi() {
    let mut b = bench();
    b.full_speed();
    b.write(PLLCFGR, pll(0, 8, 100, 2)).unwrap();
    b.write(CR, 0x81 | PLLON).unwrap();
    b.write(CFGR, APB1_2 | PLL).unwrap();
    b.cycle += us(LOCK) - 1;
    b.poll();
    assert!(!b.has(CR, PLLRDY));
    b.cycle += 1;
    b.poll();
    assert_eq!(b.switched, Some(100 * MHZ));
    assert!(b.has(CR, PLLRDY));
    assert_eq!(b.read(CFGR), Ok(APB1_2 | PLL << 2 | PLL));
    let clocks = &b.shared.clocks;
    assert_eq!((clocks.hclk(), clocks.apb_divider(), clocks.apb2_divider()), (100 * MHZ, 2, 1));
}

/// The PLL gives 100 MHz from an 8 MHz HSE over 4 times 100 over 2, and from a
/// 25 MHz one over 25 times 400 over 4. It locks tLOCK after the HSE is ready.
///
/// RM0383 rev 4 section 6.3.2: PLLSRC 1 is the HSE, and PLLP 01 divides by 4.
#[test]
fn the_pll_gives_100_mhz_from_the_hse() {
    for (hse, pllcfgr) in [(8, pll(PLLSRC, 4, 100, 2)), (25, pll(PLLSRC, 25, 400, 4))] {
        let mut b = with_hse(hse * MHZ);
        b.full_speed();
        b.pll_start(pllcfgr);
        b.cycle -= 1;
        assert!(!b.has(CR, PLLRDY));
        b.cycle += 1;
        b.write(CFGR, APB1_2 | PLL).unwrap();
        assert_eq!(b.switched, Some(100 * MHZ), "from {hse} MHz");
    }
}

/// PLLP divides the VCO's output by 2, 4, 6 or 8.
///
/// RM0383 rev 4 section 6.3.2.
#[test]
fn pllp_divides_the_vco_by_2_4_6_or_8() {
    for (n, p, mhz) in [(96, 2, 96), (96, 4, 48), (96, 6, 32), (96, 8, 24)] {
        let mut b = bench();
        b.full_speed();
        b.pll_start(pll(0, 8, n, p));
        b.write(CFGR, APB1_2 | PLL).unwrap();
        assert_eq!(b.switched, Some(mhz * MHZ), "PLLP {p}");
    }
}

/// DS10314 rev 8 table 41: the PLL takes 0.95 to 2.10 MHz, its VCO gives 100 to
/// 432 MHz and its output is 24 to 100 MHz.
#[test]
fn the_pll_starts_only_within_its_limits() {
    let input = "a PLL input outside 0.95 to 2.10 MHz (DS10314 rev 8 table 41)";
    let vco = "a PLL VCO output outside 100 to 432 MHz (DS10314 rev 8 table 41)";
    let output = "a PLL output outside 24 to 100 MHz (DS10314 rev 8 table 41)";
    for (pllcfgr, what) in [
        (pll(0, 17, 200, 4), input),  // 0.94 MHz
        (pll(0, 7, 100, 4), input),   // 2.29 MHz
        (pll(0, 16, 99, 2), vco),     // 99 MHz
        (pll(0, 8, 217, 6), vco),     // 434 MHz
        (pll(0, 16, 100, 6), output), // 16.7 MHz
        (pll(0, 16, 202, 2), output), // 101 MHz
    ] {
        let mut b = bench();
        b.write(PLLCFGR, pllcfgr).unwrap();
        assert_eq!(b.write(CR, 0x81 | PLLON), refusal(what), "{pllcfgr:#x}");
        assert!(!b.has(CR, PLLON));
    }
    for pllcfgr in [pll(0, 16, 100, 2), pll(0, 8, 216, 6)] {
        let mut b = bench();
        b.write(PLLCFGR, pllcfgr).unwrap();
        assert_eq!(b.write(CR, 0x81 | PLLON), Ok(()), "{pllcfgr:#x}");
    }
}

/// RM0383 rev 4 section 6.3.2: PLLM 0 and 1, PLLN under 50 and over 432, and
/// PLLQ 0 and 1 are a "wrong configuration".
#[test]
fn the_wrong_configurations_of_the_pll_are_refused() {
    let what = "a wrong configuration of the PLL: PLLM is 2 to 63, PLLN 50 to 432 and PLLQ 2 to \
                15 (RM0383 rev 4 section 6.3.2)";
    let q = |q: u32| pll(0, 8, 100, 2) & !PLLQ | q << 24;
    for pllcfgr in
        [pll(0, 0, 100, 2), pll(0, 1, 100, 2), pll(0, 8, 49, 2), pll(0, 8, 433, 8), q(0), q(1)]
    {
        let mut b = bench();
        b.write(PLLCFGR, pllcfgr).unwrap();
        assert_eq!(b.write(CR, 0x81 | PLLON), refusal(what), "{pllcfgr:#x}");
    }
}

/// RM0383 rev 4 section 6.2.3: "the main-PLL configuration parameters cannot be
/// changed once PLL is enabled".
#[test]
fn rcc_pllcfgr_stays_while_pllon_is_set() {
    let mut b = bench();
    b.pll_start(pll(0, 8, 100, 2));
    let what = "a change of RCC_PLLCFGR while PLLON is set";
    assert_eq!(b.write(PLLCFGR, pll(0, 8, 96, 2)), refusal(what));
    assert_eq!(b.write(PLLCFGR, pll(0, 8, 100, 2)), Ok(()), "it is no change");
}

/// RM0383 rev 4 section 6.3.2: "Only half-word and word accesses are allowed to
/// write" PLLN, bits 14:6.
#[test]
fn plln_takes_no_byte_writes() {
    let mut b = bench();
    let what = "a byte write to RCC_PLLCFGR's PLLN, which takes half-words and words (RM0383 rev \
                4 section 6.3.2)";
    assert_eq!(b.write_sized(PLLCFGR, Size::Byte, 8), refusal(what));
    assert_eq!(b.write_sized(PLLCFGR + 1, Size::Byte, 8), refusal(what));
    b.write_sized(PLLCFGR, Size::Half, 100 << 6 | 8).unwrap();
    b.write_sized(PLLCFGR + 3, Size::Byte, 0x27).unwrap(); // PLLQ 7
    assert_eq!(b.read(PLLCFGR), Ok(0x2700_1908));
}

/// RM0383 rev 4 section 6.2: "The maximum allowed frequency of the low-speed
/// APB1 domain is 50 MHz".
#[test]
fn pclk1_may_not_exceed_50_mhz() {
    let mut b = bench();
    b.full_speed();
    b.pll_start(pll(0, 8, 100, 2));
    let what = "a PCLK1 above 50 MHz (RM0383 rev 4 section 6.2)";
    assert_eq!(b.write(CFGR, PLL), refusal(what));
    assert_eq!(b.read(CFGR), Ok(0), "SW stays");
    assert_eq!(b.write(CFGR, APB1_2 | PLL), Ok(()));
}

/// The regulator's voltage scale limits HCLK to 100, 84 or 64 MHz.
///
/// RM0383 rev 4 section 5.4.1: "Scale 3 mode <= 64 MHz", "Scale 2 mode (reset
/// value) <= 84 MHz" and "Scale 1 mode <= 100 MHz".
#[test]
fn the_voltage_scale_limits_hclk() {
    let what = "an HCLK above what the regulator's voltage scale allows, 64 MHz in scale 3 or 84 \
                MHz in scale 2 (PWR_CR VOS, RM0383 rev 4 section 5.4.1)";
    for (scale, n, result) in [
        (1, 100, Ok(())),
        (2, 84, Ok(())),
        (2, 85, refusal(what)),
        (3, 64, Ok(())),
        (3, 65, refusal(what)),
    ] {
        let mut b = bench();
        b.full_speed();
        b.shared.voltage_scale = scale;
        b.pll_start(pll(0, 8, n, 2));
        assert_eq!(b.write(CFGR, APB1_2 | PLL), result, "scale {scale}, {n} MHz");
    }
}

/// FLASH_ACR's wait states limit HCLK by the supply: RM0383 rev 4 table 5
/// allows 30 MHz without one from 2.7 V, and 24 MHz from 2.4 V.
#[test]
fn hclk_is_limited_by_the_flash_wait_states_and_the_supply() {
    for (volts, n, result) in [
        (3.3, 60, Ok(())),
        (3.3, 62, refusal(TOO_FAST)),
        (2.5, 60, refusal(TOO_FAST)),
        (2.5, 56, refusal(TOO_FAST)),
    ] {
        let mut b = bench();
        b.shared.rails = Some(b.sim.supply_add("VDD2", "GND2", volts));
        b.pll_start(pll(0, 8, n, 4));
        assert_eq!(b.write(CFGR, PLL), result, "{volts} V, {} MHz", n / 2);
    }
}

/// HPRE, PPRE1 and PPRE2 divide SYSCLK, HCLK and HCLK: RM0383 rev 4 section
/// 6.3.3. HPRE 1000 divides by 2, 1100 by 64 and 1111 by 512. PPRE 101 divides
/// by 4, 111 by 16. PPRE1 is bits 12:10 and PPRE2 bits 15:13.
#[test]
fn the_prescalers_divide_the_clocks() {
    let mut b = bench();
    b.write(CFGR, 0b1000 << 4 | 0b101 << 10 | 0b111 << 13).unwrap();
    assert_eq!(b.switched, Some(8 * MHZ));
    let clocks = &b.shared.clocks;
    assert_eq!((clocks.apb_divider(), clocks.apb2_divider()), (4, 16));
    b.write(CFGR, 0b1100 << 4).unwrap();
    assert_eq!(b.switched, Some(250_000));
    b.write(CFGR, 0b1111 << 4).unwrap();
    assert_eq!(b.switched, Some(31_250));
}

/// RCC_CIR: a flag rises when its clock becomes ready while its enable is set,
/// RCC requests its interrupt then, and its clear bit clears it.
///
/// RM0383 rev 4 section 6.3.4: PLLRDYF is bit 4, PLLRDYIE bit 12 and PLLRDYC
/// bit 20. Table 37 has RCC's interrupt at 5.
#[test]
fn the_pll_ready_interrupt_follows_pllrdyie() {
    let mut b = bench();
    b.write(CIR, PLLRDYF << 8).unwrap();
    b.pll_start(pll(0, 8, 100, 2));
    b.cycle -= 1;
    assert_eq!(b.read(CIR), Ok(PLLRDYF << 8));
    assert_eq!(b.rcc.interrupts(b.cycle), 0);
    b.cycle += 1;
    assert_eq!(b.read(CIR), Ok(PLLRDYF << 8 | PLLRDYF));
    assert_eq!(b.rcc.interrupts(b.cycle), 1 << 5);
    b.write_sized(CIR + 2, Size::Byte, PLLRDYF).unwrap(); // PLLRDYC
    assert_eq!(b.read(CIR), Ok(PLLRDYF << 8));
    assert_eq!(b.rcc.interrupts(b.cycle), 0);
}

/// RM0383 rev 4 section 5.4.1: "the RCC_BDCR register" is "protected against
/// parasitic write access" until DBP is set. Section 6.3.17: LSEON is bit 0,
/// LSERDY bit 1, and RTCSEL 01 the LSE.
#[test]
fn rcc_bdcr_takes_writes_only_while_dbp_is_set() {
    let mut b = bench();
    crystal_add(&mut b.sim, b.shared.lse_pins.as_ref(), crystal::LSE_HZ, Time::from_ms(10));
    b.write(BDCR, RTCSEL_LSE | LSEMOD | LSEON).unwrap();
    assert_eq!(b.read(BDCR), Ok(0));
    b.shared.dbp = true;
    b.write(BDCR, RTCSEL_LSE | LSEMOD | LSEON).unwrap();
    assert_eq!(b.read(BDCR), Ok(RTCSEL_LSE | LSEMOD | LSEON));
    b.cycle += us(10_000);
    assert_eq!(b.read(BDCR), Ok(RTCSEL_LSE | LSEMOD | LSERDY | LSEON));
    assert_eq!(b.shared.rtc.source, Some(RtcClock::Lse));
}

/// RM0383 rev 4 section 6.3.17: RTCSEL "cannot be changed anymore unless the
/// Backup domain is reset". BDRST does that, and section 6.1.3 has it set
/// RCC_BDCR to its reset value, so a read-modify-write that sets BDRST may
/// write RTCSEL back.
#[test]
fn rtcsel_is_kept_until_bdrst() {
    let mut b = bench();
    b.shared.dbp = true;
    b.write(BDCR, RTCSEL_LSI).unwrap();
    let what = "a change of RCC_BDCR's RTCSEL once set, which only a backup domain reset allows";
    assert_eq!(b.write(BDCR, RTCSEL_LSE), refusal(what));
    b.write(BDCR, RTCSEL_LSI | BDRST).unwrap();
    assert_eq!(b.read(BDCR), Ok(BDRST));
    b.write(BDCR, 0).unwrap();
    b.write(BDCR, RTCSEL_LSE).unwrap();
    assert_eq!(b.read(BDCR), Ok(RTCSEL_LSE));
}

/// DS10314 rev 8 table 37: the HSE takes a crystal of 4 to 26 MHz.
#[test]
fn the_hse_takes_a_crystal_of_4_to_26_mhz() {
    let mut b = with_hse(27 * MHZ);
    let result = b.write(CR, 0x81 | HSEON);
    let Err(PeripheralFault::Circuit { what, .. }) = result else { panic!("{result:?}") };
    assert_eq!(what, "a crystal outside the HSE's 4 to 26 MHz (RCC_CR HSEON)");
    for mhz in [4, 26] {
        assert_eq!(with_hse(mhz * MHZ).write(CR, 0x81 | HSEON), Ok(()));
    }
}

/// Without a crystal on its pins, the HSE is refused.
#[test]
fn the_hse_without_a_crystal_is_refused() {
    let what = "the HSE on a board without an HSE crystal (RCC_CR HSEON)";
    assert_eq!(bench().write(CR, 0x81 | HSEON), refusal(what));
}

/// RM0383 rev 4 sections 6.3.3 and 6.3.21: RTCPRE, I2SSRC and TIMPRE are kept.
#[test]
fn the_settings_of_peripherals_without_a_model_are_kept() {
    let mut b = bench();
    b.write(CFGR, 25 << 16 | I2SSRC).unwrap();
    assert_eq!(b.read(CFGR), Ok(0x0099_0000));
}

/// What the model leaves out is a fault: RM0383 rev 4 sections 6.3.1 to 6.3.3,
/// 6.3.17 and 6.3.21. RCC_SSCGR is at 0x80, and RCC_PLLI2SCFGR at 0x84.
#[test]
fn what_is_not_modelled_is_refused() {
    let mut b = bench();
    b.shared.dbp = true;
    let cases = [
        (CR, 0x81 | CSSON, "the clock security system (RCC_CR CSSON)"),
        (CR, 0x81 | PLLI2SON, "the PLL of the I2S clock (RCC_CR PLLI2SON)"),
        (CR, 0x01 | 15 << 3, "trimming the HSI (RCC_CR HSITRIM)"),
        (CR, 0x81 | 1 << 2, RESERVED),
        (PLLCFGR, 1 << 15, RESERVED),
        (CFGR, 0b11, "SW = 11 in RCC_CFGR, which is not allowed"),
        (CFGR, 0b01 << 30, "the PLL of the I2S clock on MCO2 (RCC_CFGR MCO2)"),
        (CFGR, 1 << 8, RESERVED),
        (BDCR, 0b11 << 8, "the HSE as the RTC clock (RCC_BDCR RTCSEL)"),
        (BDCR, LSEBYP, "the LSE bypass, a clock on OSC32_IN (RCC_BDCR LSEBYP)"),
        (DCKCFGR, 1 << 23, RESERVED),
    ];
    for (offset, value, what) in cases {
        assert_eq!(b.write(offset, value), refusal(what), "{offset:#x} {value:#x}");
    }
    for (register, offset) in [("SSCGR", 0x80), ("PLLI2SCFGR", 0x84)] {
        let register = Some(register.into());
        assert_eq!(b.read(offset), Err(PeripheralFault::NoModel { register, offset }));
    }
}
