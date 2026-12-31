//! Tests of RCC on the STM32F303xE, on its own: RM0316 rev 10 chapter 9 and
//! DocID026415 rev 5.

use microsim_arm::mcu::Builder;
use microsim_arm::v7m::Config;
use microsim_core::sim::{Clock, Sim};

use super::*;
use crate::Param;
use crate::clocks::TOO_FAST;
use crate::hsi::Hsi;
use crate::lsi::Lsi;
use crate::stm32f303::device;
use crate::testing::crystal_add;

const MHZ: u64 = 1_000_000;

const APB2ENR: u32 = 0x18;
const APB1ENR: u32 = 0x1C;

/// The typical LSI of DocID026415 rev 5 table 41, which gives tsu(LSI) at most.
const LSI: Lsi = Lsi { hz: 40_000, start_up: Time::from_us(85) };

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
    /// The cycle of the accesses, at the chip's 8 MHz after reset.
    cycle: u64,
}

/// RCC of the STM32F303xE, with the longest tSU(HSI) and tLOCK.
fn bench() -> Bench {
    bench_of(Param::Maximum)
}

/// RCC of the STM32F303xE, with the tSU(HSI) and tLOCK that `param` chooses.
fn bench_of(param: Param) -> Bench {
    let device = device();
    let hz = device.reset_hz;
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let mut builder = Builder::new("TEST", Config::cortex_m4f(), hz);
    let mut chip = sim.component_build("U1", None).on(rails);
    let start_up = device.hsi_start_up.nearest(param, 0).unwrap();
    let hsi = Hsi { rate: device.family.hsi.hz.into(), start_up };
    let mut cx = Context::new(&mut chip, &mut builder, device.family, &device.gates, (hsi, LSI));
    let lock = device.parameters.iter().find(|parameter| parameter.symbol == "tLOCK");
    let lock = lock.and_then(microsim_desc::Parameter::time).unwrap().nearest(param, 0).unwrap();
    cx.times.insert("tLOCK".into(), lock);
    // In place of the ports, which take the pins on a whole chip.
    for pad in device.lse_pins.iter().chain(&device.hse_pins).flatten() {
        cx.pin(pad);
    }
    cx.shared.lse_pins = cx.crystal_pins(device, &device.lse_pins, Some(rails.gnd));
    cx.shared.hse_pins = cx.crystal_pins(device, &device.hse_pins, Some(rails.gnd));
    let names = ["GPIOA", "DMA1", "USART1", "USART2", "PWR"];
    let gates = names.map(|name| (name, cx.gate(name))).to_vec();
    let rcc = Rcc::new(device.peripheral("RCC").unwrap(), device, &cx);
    let shared = cx.shared;
    Bench { sim, rcc, clock: Clock::new(hz), shared, gates, switched: None, cycle: 1 }
}

/// RCC with an HSE crystal of `hz` that starts in 1 ms.
fn with_hse(hz: u64) -> Bench {
    with_hse_on(bench(), hz)
}

/// `b` with an HSE crystal of `hz` that starts in 1 ms.
fn with_hse_on(mut b: Bench, hz: u64) -> Bench {
    crystal_add(&mut b.sim, b.shared.hse_pins.as_ref(), hz, Time::from_ms(1));
    b
}

/// Cycles at 8 MHz in `us` microseconds.
fn us(us: u64) -> u64 {
    8 * us
}

impl Bench {
    fn read(&mut self, offset: u32) -> Result<u32, PeripheralFault> {
        self.read_sized(offset, Size::Word)
    }

    fn read_sized(&mut self, offset: u32, size: Size) -> Result<u32, PeripheralFault> {
        let mut effects = vec![];
        let mut cx = BusCx::new(self.cycle, self.sim.nets(), &self.clock, &mut effects)
            .with_shared(&mut self.shared);
        self.rcc.read(self.rcc.base + offset, size, &mut cx)
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        self.write_sized(offset, Size::Word, value)
    }

    fn write_sized(&mut self, offset: u32, size: Size, value: u32) -> Result<(), PeripheralFault> {
        let mut effects = vec![];
        let mut cx = BusCx::new(self.cycle, self.sim.nets(), &self.clock, &mut effects)
            .with_shared(&mut self.shared);
        let result = self.rcc.write(self.rcc.base + offset, size, value, &mut cx);
        self.switched = cx.frequency_take().map(|change| change.rate.hz);
        result
    }

    /// Poll RCC, as the chip does when RCC's wait ends.
    fn poll(&mut self) {
        let mut effects = vec![];
        let mut cx = BusCx::new(self.cycle, self.sim.nets(), &self.clock, &mut effects)
            .with_shared(&mut self.shared);
        self.rcc.poll(&mut cx);
        self.switched = cx.frequency_take().map(|change| change.rate.hz);
    }

    fn reset(&mut self, cause: Reset) {
        let mut effects = vec![];
        let mut cx = BusCx::new(self.cycle, self.sim.nets(), &self.clock, &mut effects)
            .with_shared(&mut self.shared);
        self.rcc.reset(cause, &mut cx).unwrap();
    }

    fn gate(&self, name: &str) -> bool {
        self.shared.gates.is_on(self.gates.iter().find(|(n, _)| *n == name).unwrap().1)
    }

    /// Give the flash the two wait states that 72 MHz needs (RM0316 rev 10
    /// section 4.5.1), as FLASH_ACR would.
    fn two_wait_states(&mut self) {
        self.shared.clocks.flash_latency_set(2).unwrap();
    }
}

/// RM0316 rev 10 section 9.4: the reset values. RCC_AHBENR has SRAMEN and
/// FLITFEN set, RCC_BDCR LSEDRV, and RCC_CSR PORRSTF and PINRSTF, and
/// V18PWRRSTF, which section 9.4.10's reset value of 0x0C00_0000 leaves out:
/// see [`a_power_on_reset_sets_v18pwrrstf`].
#[test]
fn registers_start_with_their_reset_values() {
    let mut b = bench();
    let values = [
        (CR, 0x0000_0083),
        (CFGR, 0),
        (CIR, 0),
        (APB2RSTR, 0),
        (APB1RSTR, 0),
        (AHBENR, 0x0000_0014),
        (APB2ENR, 0),
        (APB1ENR, 0),
        (BDCR, 0x0000_0018),
        (CSR, 0x0C80_0000),
        (AHBRSTR, 0),
        (CFGR2, 0),
        (CFGR3, 0),
    ];
    for (offset, value) in values {
        assert_eq!(b.read(offset), Ok(value), "{offset:#x}");
    }
    assert!(names().iter().all(|&name| !b.gate(name)));
}

fn names() -> [&'static str; 5] {
    ["GPIOA", "DMA1", "USART1", "USART2", "PWR"]
}

/// RM0316 rev 10 section 9.4: RCC takes word, half-word and byte accesses.
#[test]
fn rcc_takes_bytes_and_half_words() {
    let mut b = bench();
    assert_eq!(b.read_sized(CR, Size::Byte), Ok(0x83));
    assert_eq!(b.read_sized(CSR + 3, Size::Byte), Ok(0x0C));
    assert_eq!(b.read_sized(BDCR, Size::Half), Ok(0x0018));
    b.write_sized(AHBENR + 2, Size::Byte, 1 << 1).unwrap(); // GPIOAEN, bit 17
    assert_eq!(b.read(AHBENR), Ok(0x0002_0014));
    assert!(b.gate("GPIOA"));
}

/// The enable registers open the gates of their peripherals.
///
/// RM0316 rev 10 sections 9.4.6 to 9.4.8: GPIOAEN is bit 17 of RCC_AHBENR,
/// DMA1EN bit 0, USART1EN bit 14 of RCC_APB2ENR, USART2EN bit 17 and PWREN
/// bit 28 of RCC_APB1ENR.
#[test]
fn the_enable_registers_switch_the_gates() {
    let mut b = bench();
    b.write(AHBENR, 0x14 | 1 << 17 | 1).unwrap();
    b.write(APB2ENR, 1 << 14).unwrap();
    b.write(APB1ENR, 1 << 17 | 1 << 28).unwrap();
    assert!(names().iter().all(|&name| b.gate(name)));
    b.write(APB1ENR, 1 << 28).unwrap();
    assert!(!b.gate("USART2") && b.gate("PWR"));
}

/// RM0316 rev 10 section 9.4.6: FLITFEN and SRAMEN only clock the flash
/// interface and the SRAM "during Sleep mode", which the model does not
/// follow, so clearing either is refused.
#[test]
fn flitfen_and_sramen_stay_set() {
    let mut b = bench();
    let what = "stopping the clock of the flash interface or the SRAM in Sleep mode (RCC_AHBENR \
                FLITFEN or SRAMEN)";
    assert_eq!(b.write(AHBENR, 0x04), refusal(what));
    assert_eq!(b.write(AHBENR, 0x10), refusal(what));
    assert_eq!(b.read(AHBENR), Ok(0x14));
}

/// RM0316 rev 10 section 9.4.11: RCC_AHBRSTR has no bit for DMA1, DMA2 and
/// CRC, so setting one is a reserved bit. GPIOARST is bit 17, as GPIOAEN.
#[test]
fn rcc_ahbrstr_has_no_bit_for_the_dmas_and_crc() {
    let mut b = bench();
    let reserved = refusal("setting a reserved bit in a peripheral reset register of RCC");
    for bit in [0, 1, 6] {
        assert_eq!(b.write(AHBRSTR, 1 << bit), reserved, "bit {bit}");
    }
    assert_eq!(b.write(AHBRSTR, 1 << 17), Ok(()));
    assert_eq!(b.read(AHBRSTR), Ok(1 << 17));
}

/// RM0316 rev 10 sections 9.4.4 and 9.4.5: USART1RST is bit 14 of
/// RCC_APB2RSTR, as USART1EN, and USART2RST bit 17 of RCC_APB1RSTR.
#[test]
fn the_apb_reset_registers_have_the_bits_of_the_enable_registers() {
    let mut b = bench();
    b.write(APB2RSTR, 1 << 14).unwrap();
    b.write(APB1RSTR, 1 << 17).unwrap();
    assert_eq!((b.read(APB2RSTR), b.read(APB1RSTR)), (Ok(1 << 14), Ok(1 << 17)));
}

/// A reset puts the registers back, but RCC_BDCR, which only an RTC domain
/// reset resets, and RCC_CSR's reset flags, which only a power reset resets.
///
/// RM0316 rev 10 sections 9.4.9 and 9.4.10.
#[test]
fn a_system_reset_keeps_rcc_bdcr_and_the_reset_flags() {
    let mut b = bench();
    b.shared.dbp = true;
    b.write(BDCR, 0x18 | RTCSEL_LSI).unwrap();
    b.write(CFGR, 0b100 << 8).unwrap(); // PPRE1 2
    b.write(APB1ENR, 1 << 17).unwrap();
    b.reset(Reset::Software);
    assert_eq!(b.read(BDCR), Ok(0x18 | RTCSEL_LSI));
    assert_eq!((b.read(CFGR), b.read(APB1ENR)), (Ok(0), Ok(0)));
    assert_eq!(b.read(CSR), Ok(V18PWRRSTF | PORRSTF | PINRSTF | SFTRSTF));
    b.reset(Reset::PowerOn);
    assert_eq!((b.read(BDCR), b.read(CSR)), (Ok(0x18), Ok(V18PWRRSTF | PORRSTF | PINRSTF)));
}

/// RM0316 rev 10 section 9.4.10: V18PWRRSTF is "Set by hardware when a POR/PDR
/// of the 1.8 V domain occurred", though the section gives RCC_CSR the reset
/// value 0x0C00_0000, without it. A revision Y STM32F303RET6 on a NUCLEO-F303RE
/// reads 0x0C80_0000 after power-on, before any firmware runs.
#[test]
fn a_power_on_reset_sets_v18pwrrstf() {
    let mut b = bench();
    b.write(CSR, RMVF).unwrap();
    b.reset(Reset::PowerOn);
    assert_eq!(b.read(CSR), Ok(V18PWRRSTF | PORRSTF | PINRSTF));
}

/// RM0316 rev 10 section 9.4.10: RMVF is "Set by software to clear the reset
/// flags". A revision Y STM32F303RET6 on a NUCLEO-F303RE reads it as 0 after it
/// is written, with the flags clear.
#[test]
fn rmvf_clears_the_reset_flags_and_reads_0() {
    let mut b = bench();
    b.write(CSR, RMVF).unwrap();
    assert_eq!(b.read(CSR), Ok(0));
}

/// Each reset sets its flag, and PINRSTF, as every source of a system reset
/// acts "on the NRST pin". RMVF clears them.
///
/// RM0316 rev 10 sections 9.1.2 and 9.4.10: IWDGRSTF is bit 29, WWDGRSTF bit
/// 30, OBLRSTF bit 25 and RMVF bit 24. A revision Y STM32F303RET6 on a
/// NUCLEO-F303RE sets SFTRSTF and PINRSTF on a software reset.
// TODO: measure on hardware which flags a watchdog reset sets.
#[test]
fn each_reset_sets_its_flag_and_rmvf_clears_them() {
    let mut b = bench();
    for (cause, flag) in [
        (Reset::External, PINRSTF),
        (Reset::Software, SFTRSTF | PINRSTF),
        (Reset::Watchdog, IWDGRSTF | PINRSTF),
        (Reset::WindowWatchdog, WWDGRSTF | PINRSTF),
        (Reset::OptionBytes, OBLRSTF | PINRSTF),
    ] {
        b.write(CSR, RMVF).unwrap();
        b.reset(cause);
        assert_eq!(b.read(CSR), Ok(flag), "{cause:?}");
    }
}

/// RM0316 rev 10 section 9.4.10: LSION switches the LSI, and LSIRDY rises
/// once it is stable, tsu(LSI) later.
#[test]
fn lsion_starts_the_lsi() {
    let mut b = bench();
    b.write(CSR, LSION).unwrap();
    b.cycle += us(85) - 1;
    assert_eq!(b.read(CSR).map(|csr| csr & LSIRDY), Ok(0));
    b.cycle += 1;
    assert_eq!(b.read(CSR).map(|csr| csr & LSIRDY), Ok(LSIRDY));
}

/// RM0316 rev 10 section 9.4.1: clearing HSION stops the HSI, and "HSIRDY
/// goes low after 6 HSI oscillator clock cycles", 750 ns at 8 MHz. Setting
/// it again starts it, and DocID026415 rev 5 table 40 has it ready within 2
/// µs.
#[test]
fn hsirdy_drops_six_cycles_after_hsion_is_cleared() {
    let mut b = with_hse(8 * MHZ);
    b.write(CR, 0x80 | HSION | HSEON).unwrap();
    b.cycle += us(1_000);
    b.write(CFGR, HSE).unwrap();
    assert_eq!(b.read(CFGR), Ok(HSE << 2 | HSE));
    b.write(CR, 0x80 | HSEON).unwrap();
    let off = b.cycle;
    // 750 ns at the HSE's 8 MHz are 6 cycles.
    b.cycle = off + 5;
    assert_eq!(b.read(CR).map(|cr| cr & HSIRDY), Ok(HSIRDY));
    b.cycle = off + 6;
    assert_eq!(b.read(CR).map(|cr| cr & HSIRDY), Ok(0));
    b.write(CR, 0x80 | HSION | HSEON).unwrap();
    b.cycle += us(2) - 1;
    assert_eq!(b.read(CR).map(|cr| cr & HSIRDY), Ok(0));
    b.cycle += 1;
    assert_eq!(b.read(CR).map(|cr| cr & HSIRDY), Ok(HSIRDY));
}

/// HSIRDY rises this chip's tSU(HSI) after HSION, 1 to 2 µs by DocID026415
/// rev 5 table 40.
#[test]
fn hsirdy_rises_after_the_chips_own_start_up_time() {
    for (param, start_up) in [(Param::Minimum, us(1)), (Param::Maximum, us(2))] {
        let mut b = with_hse_on(bench_of(param), 8 * MHZ);
        b.write(CR, 0x80 | HSION | HSEON).unwrap();
        b.cycle += us(1_000);
        b.write(CFGR, HSE).unwrap();
        b.write(CR, 0x80 | HSEON).unwrap();
        b.cycle += us(1);
        b.write(CR, 0x80 | HSION | HSEON).unwrap();
        b.cycle += start_up - 1;
        assert_eq!(b.read(CR).map(|cr| cr & HSIRDY), Ok(0), "{param:?}");
        b.cycle += 1;
        assert_eq!(b.read(CR).map(|cr| cr & HSIRDY), Ok(HSIRDY), "{param:?}");
    }
}

/// PLLRDY stays set for 3 HSI cycles after PLLON is cleared.
///
/// RM0316 rev 10 section 9.2.3 says only to wait "until PLLRDY is cleared".
/// The cycles are those of a revision Y STM32F303RET6, with HCLK the HSI.
#[test]
fn pllrdy_drops_three_hsi_cycles_after_pllon_is_cleared() {
    let mut b = bench();
    b.write(CFGR, PLLSRC_HSI_2 | 0b0010 << 18).unwrap();
    b.write(CR, 0x83 | PLLON).unwrap();
    b.cycle += us(200);
    assert_eq!(b.read(CR).map(|cr| cr & PLLRDY), Ok(PLLRDY));
    b.write(CR, 0x83).unwrap();
    let off = b.cycle;
    b.cycle = off + 2;
    assert_eq!(b.read(CR).map(|cr| cr & PLLRDY), Ok(PLLRDY));
    b.cycle = off + 3;
    assert_eq!(b.read(CR).map(|cr| cr & PLLRDY), Ok(0));
}

/// RM0316 rev 10 section 9.4.1: HSION "cannot be reset if the HSI is used
/// directly or indirectly as system clock or is selected to become the system
/// clock".
#[test]
fn hsion_may_not_be_cleared_while_the_hsi_is_the_system_clock() {
    let mut b = with_hse(8 * MHZ);
    let what = "clearing HSION while the HSI clocks SYSCLK or is asked to";
    assert_eq!(b.write(CR, 0x80), refusal(what));
    // With the PLL from HSI/2 asked for as SYSCLK, at 24 MHz.
    b.write(CFGR, 0b0100 << 18).unwrap(); // PLLMUL x6
    b.write(CR, 0x80 | HSION | HSEON | PLLON).unwrap();
    b.write(CFGR, 0b0100 << 18 | PLL).unwrap();
    b.cycle += us(200);
    b.poll();
    assert_eq!(b.read(CFGR).map(|cfgr| cfgr & SWS), Ok(PLL << 2));
    assert_eq!(b.write(CR, 0x80 | HSEON | PLLON), refusal(what));
}

/// RM0316 rev 10 section 9.2.6: "A switch from one clock source to another
/// occurs only if the target clock source is ready", and SWS shows the clock
/// in use (section 9.4.2).
#[test]
fn switching_to_a_clock_that_is_not_ready_keeps_sws() {
    let mut b = with_hse(8 * MHZ);
    b.write(CR, 0x83 | HSEON).unwrap();
    b.write(CFGR, HSE).unwrap();
    assert_eq!((b.read(CFGR), b.switched), (Ok(HSE), None), "SWS is still the HSI");
    b.cycle += us(1_000) - 1;
    b.poll();
    assert_eq!(b.read(CFGR), Ok(HSE));
    b.cycle += 1;
    b.poll();
    assert_eq!(b.read(CFGR), Ok(HSE << 2 | HSE));
    assert_eq!(b.switched, None, "the HSE's 8 MHz are the HSI's");
}

/// The PLL multiplies the 8 MHz HSE by 9 to 72 MHz, the most the AHB takes,
/// once it has locked. PCLK1 has to be divided to 36 MHz.
///
/// RM0316 rev 10 section 9.4.2: PLLSRC 10 is the HSE through PREDIV, PLLMUL
/// 0111 multiplies by 9, PPRE1 100 divides by 2. Section 9.2: "The maximum
/// allowed frequency of the APB1 domain is 36 MHz." DocID026415 rev 5 table
/// 42: tLOCK at most 200 µs.
#[test]
fn the_pll_gives_72_mhz_from_the_hse_times_9() {
    let mut b = with_hse(8 * MHZ);
    b.two_wait_states();
    b.write(CR, 0x83 | HSEON).unwrap();
    let cfgr = PLLSRC_HSE | 0b0111 << 18 | 0b100 << 8;
    b.write(CFGR, cfgr).unwrap();
    b.write(CR, 0x83 | HSEON | PLLON).unwrap();
    let on = b.cycle;
    b.write(CFGR, cfgr | PLL).unwrap();
    // The HSE is ready after 1 ms, and the PLL locks 200 µs later.
    b.cycle = on + us(1_200) - 1;
    b.poll();
    assert_eq!(b.read(CR).map(|cr| cr & PLLRDY), Ok(0));
    b.cycle = on + us(1_200);
    b.poll();
    assert_eq!(b.read(CR).map(|cr| cr & PLLRDY), Ok(PLLRDY));
    assert_eq!(b.switched, Some(72 * MHZ));
    assert_eq!(b.read(CFGR), Ok(cfgr | PLL << 2 | PLL));
    let clocks = &b.shared.clocks;
    assert_eq!((clocks.hclk(), clocks.apb_divider(), clocks.apb2_divider()), (72 * MHZ, 2, 1));
}

/// PLLSRC 00 gives the PLL the HSI divided by 2, which 16 multiplies to
/// 64 MHz.
///
/// RM0316 rev 10 section 9.4.2: "00: HSI/2 used as PREDIV1 entry and PREDIV1
/// forced to div by 2", and PLLMUL 1110 multiplies by 16. Figure 14 has no
/// divider of the HSI but PREDIV. A revision Y STM32F303RET6 runs at 16 MHz
/// from PLLSRC 00 and PLLMUL x4, so the HSI is divided by 2, not by 4.
#[test]
fn the_pll_gives_64_mhz_from_hsi_over_2_times_16() {
    let mut b = bench();
    b.two_wait_states();
    let cfgr = PLLSRC_HSI_2 | 0b1110 << 18 | 0b100 << 8;
    b.write(CFGR, cfgr).unwrap();
    b.write(CR, 0x83 | PLLON).unwrap();
    b.write(CFGR, cfgr | PLL).unwrap();
    b.cycle += us(200);
    b.poll();
    assert_eq!((b.switched, b.read(CFGR)), (Some(64 * MHZ), Ok(cfgr | PLL << 2 | PLL)));
}

/// On the STM32F303xD/E, PLLSRC 01 gives the PLL the HSI through PREDIV, which
/// 9 multiplies to 72 MHz.
///
/// RM0316 rev 10 section 9.4.2: "01: HSI used as PREDIV1 entry".
#[test]
fn the_f303xe_pll_gives_72_mhz_from_the_hsi_times_9() {
    let mut b = bench();
    b.two_wait_states();
    let cfgr = PLLSRC_HSI | 0b0111 << 18 | 0b100 << 8;
    b.write(CFGR, cfgr).unwrap();
    b.write(CR, 0x83 | PLLON).unwrap();
    b.write(CFGR, cfgr | PLL).unwrap();
    b.cycle += us(200);
    b.poll();
    assert_eq!(b.switched, Some(72 * MHZ));
}

/// RM0316 rev 10 section 9.4.12: PREDIV divides the HSE by 1 to 16 for the
/// PLL, and its bit 0 is RCC_CFGR's PLLXTPRE.
#[test]
fn prediv_divides_the_hse_and_its_bit_0_is_pllxtpre() {
    let mut b = with_hse(16 * MHZ);
    b.two_wait_states();
    b.write(CFGR2, 0b0001).unwrap();
    assert_eq!(b.read(CFGR), Ok(PLLXTPRE));
    b.write(CFGR, 0).unwrap();
    assert_eq!(b.read(CFGR2), Ok(0));
    // 16 MHz / 2 x 9 = 72 MHz.
    let cfgr = PLLSRC_HSE | PLLXTPRE | 0b0111 << 18 | 0b100 << 8;
    b.write(CFGR, cfgr).unwrap();
    assert_eq!(b.read(CFGR2), Ok(1));
    b.write(CR, 0x83 | HSEON | PLLON).unwrap();
    b.write(CFGR, cfgr | PLL).unwrap();
    b.cycle += us(1_200);
    b.poll();
    assert_eq!(b.switched, Some(72 * MHZ));
}

/// DocID026415 rev 5 table 42: the PLL takes 1 to 24 MHz and gives 16 to
/// 72 MHz.
#[test]
fn the_pll_starts_only_within_its_limits() {
    let mut b = with_hse(8 * MHZ);
    b.write(CR, 0x83 | HSEON).unwrap();
    // x16: 128 MHz.
    b.write(CFGR, PLLSRC_HSE | 0b1110 << 18).unwrap();
    let output = refusal("a PLL output outside 16 to 72 MHz (DocID026415 rev 5 table 42)");
    assert_eq!(b.write(CR, 0x83 | HSEON | PLLON), output);
    // x2 of HSI/2: 8 MHz.
    b.write(CFGR, 0).unwrap();
    assert_eq!(b.write(CR, 0x83 | HSEON | PLLON), output);
    // 8 MHz / 16: 500 kHz.
    b.write(CFGR, PLLSRC_HSE | 0b0111 << 18).unwrap();
    b.write(CFGR2, 0b1111).unwrap();
    let input = refusal("a PLL input outside 1 to 24 MHz (DocID026415 rev 5 table 42)");
    assert_eq!(b.write(CR, 0x83 | HSEON | PLLON), input);
    assert_eq!(b.read(CR).map(|cr| cr & PLLON), Ok(0));
}

/// RM0316 rev 10 section 9.2.3: "Once the PLL is enabled, these parameters
/// cannot be changed."
#[test]
fn the_pll_configuration_stays_while_pllon_is_set() {
    let mut b = bench();
    let cfgr = 0b0110 << 18;
    b.write(CFGR, cfgr).unwrap();
    b.write(CR, 0x83 | PLLON).unwrap();
    assert_eq!(
        b.write(CFGR, 0b0111 << 18),
        refusal("a change of the PLL's configuration in RCC_CFGR while PLLON is set")
    );
    assert_eq!(b.write(CFGR2, 1), refusal("a change of RCC_CFGR2's PREDIV while PLLON is set"));
    assert_eq!(b.write(CFGR, cfgr | 0b1000 << 4), Ok(()), "the prescalers may change");
}

/// RM0316 rev 10 section 9.4.1: PLLON "can not be reset if the PLL clock is
/// used as system clock or is selected to become the system clock".
#[test]
fn pllon_may_not_be_cleared_while_the_pll_is_asked_for() {
    let mut b = bench();
    b.write(CFGR, 0b0100 << 18).unwrap();
    b.write(CR, 0x83 | PLLON).unwrap();
    b.write(CFGR, 0b0100 << 18 | PLL).unwrap();
    let what = "clearing PLLON while the PLL clocks SYSCLK or is asked to";
    assert_eq!(b.write(CR, 0x83), refusal(what), "before it locks");
    b.cycle += us(200);
    b.poll();
    assert_eq!(b.write(CR, 0x83), refusal(what));
}

/// RM0316 rev 10 section 9.2: "The maximum allowed frequency of the APB1
/// domain is 36 MHz."
#[test]
fn pclk1_may_not_exceed_36_mhz() {
    let mut b = bench();
    b.two_wait_states();
    let cfgr = PLLSRC_HSI_2 | 0b1110 << 18;
    b.write(CFGR, cfgr).unwrap();
    b.write(CR, 0x83 | PLLON).unwrap();
    b.cycle += us(200);
    let what = "a PCLK1 above 36 MHz (RM0316 rev 10 section 9.2)";
    assert_eq!(b.write(CFGR, cfgr | PLL), refusal(what));
    assert_eq!(b.read(CFGR), Ok(cfgr), "SW stays");
    assert_eq!(b.write(CFGR, cfgr | 0b100 << 8 | PLL), Ok(()));
    assert_eq!(b.shared.clocks.hclk(), 64 * MHZ);
}

/// HPRE, PPRE1 and PPRE2 divide SYSCLK, HCLK and HCLK: RM0316 rev 10 section
/// 9.4.2. HPRE 1000 divides by 2, 1100 by 64; PPRE 101 by 4, 111 by 16.
#[test]
fn the_prescalers_divide_the_clocks() {
    let mut b = bench();
    b.write(CFGR, 0b1000 << 4 | 0b101 << 8 | 0b111 << 11).unwrap();
    assert_eq!(b.switched, Some(4 * MHZ));
    let clocks = &b.shared.clocks;
    assert_eq!((clocks.apb_divider(), clocks.apb2_divider()), (4, 16));
    b.write(CFGR, 0b1100 << 4).unwrap();
    assert_eq!(b.switched, Some(125_000));
}

/// ES0261 rev 5 section 2.1.2: "The minimum frequency that can be used as CPU
/// clock is 100 kHz." HPRE 1101 divides the HSI by 128, to 62.5 kHz.
#[test]
fn an_hclk_below_100_khz_is_refused() {
    let mut b = bench();
    let refusal = refusal("an HCLK below 100 kHz (ES0261 rev 5 section 2.1.2)");
    assert_eq!(b.write(CFGR, 0b1101 << 4), refusal);
    assert_eq!(b.read(CFGR), Ok(0));
}

/// FLASH_ACR's wait states limit HCLK: RM0316 rev 10 section 4.5.1 allows 24
/// MHz without one.
#[test]
fn hclk_is_limited_by_the_flash_wait_states() {
    let mut b = bench();
    let cfgr = PLLSRC_HSI_2 | 0b0110 << 18; // 32 MHz
    b.write(CFGR, cfgr).unwrap();
    b.write(CR, 0x83 | PLLON).unwrap();
    b.cycle += us(200);
    assert_eq!(b.write(CFGR, cfgr | PLL), refusal(TOO_FAST));
}

/// RCC_CIR: a flag rises when its clock becomes ready while its enable is set,
/// RCC requests its interrupt then, and its clear bit clears it.
///
/// RM0316 rev 10 section 9.4.3: HSERDYF is bit 3, HSERDYIE bit 11 and HSERDYC
/// bit 19. Table 82 has RCC's interrupt at 5.
#[test]
fn the_hse_ready_interrupt_follows_hserdyie() {
    let mut b = with_hse(8 * MHZ);
    b.write(CIR, HSERDYF << 8).unwrap();
    b.write(CR, 0x83 | HSEON).unwrap();
    b.cycle += us(1_000) - 1;
    assert_eq!(b.read(CIR), Ok(HSERDYF << 8));
    assert_eq!(b.rcc.interrupts(b.cycle), 0);
    b.cycle += 1;
    assert_eq!(b.read(CIR), Ok(HSERDYF << 8 | HSERDYF));
    assert_eq!(b.rcc.interrupts(b.cycle), 1 << 5);
    b.write_sized(CIR + 2, Size::Byte, HSERDYF).unwrap(); // HSERDYC
    assert_eq!(b.read(CIR), Ok(HSERDYF << 8));
    assert_eq!(b.rcc.interrupts(b.cycle), 0);
}

/// RM0316 rev 10 section 9.4.3: HSIRDYF is set when the HSI "becomes stable
/// and HSIRDYE is set in a response to setting the HSION". After reset the HSI
/// is already stable.
#[test]
fn no_ready_flag_rises_for_the_hsi_of_reset() {
    let mut b = bench();
    b.write(CIR, HSIRDYF << 8).unwrap();
    b.cycle += 100;
    assert_eq!(b.read(CIR), Ok(HSIRDYF << 8));
}

/// RM0316 rev 10 section 9.4.9: "the DBP bit in the Power control register
/// (PWR_CR) has to be set before" LSEON, LSEBYP, RTCSEL and RTCEN "can be
/// modified".
#[test]
fn rcc_bdcr_takes_lseon_and_rtcsel_only_while_dbp_is_set() {
    let mut b = bench();
    crystal_add(&mut b.sim, b.shared.lse_pins.as_ref(), crystal::LSE_HZ, Time::from_ms(10));
    b.write(BDCR, 0x18 | RTCSEL_LSE | LSEON).unwrap();
    assert_eq!(b.read(BDCR), Ok(0x18));
    b.shared.dbp = true;
    b.write(BDCR, 0x18 | RTCSEL_LSE | LSEON).unwrap();
    assert_eq!(b.read(BDCR), Ok(0x18 | RTCSEL_LSE | LSEON));
    b.cycle += us(10_000);
    assert_eq!(b.read(BDCR), Ok(0x18 | RTCSEL_LSE | LSEON | LSERDY));
    assert_eq!(b.shared.rtc.source, Some(RtcClock::Lse));
}

/// RM0316 rev 10 section 9.4.9: RTCSEL "cannot be changed anymore unless the
/// RTC domain is reset", which BDRST does, putting LSEDRV back to 11.
#[test]
fn rtcsel_is_kept_until_bdrst() {
    let mut b = bench();
    b.shared.dbp = true;
    b.write(BDCR, RTCSEL_LSI).unwrap();
    assert_eq!(b.read(BDCR), Ok(RTCSEL_LSI), "LSEDRV may be lowered");
    assert_eq!(
        b.write(BDCR, RTCSEL_LSE),
        refusal("a change of RCC_BDCR's RTCSEL once set, which only an RTC domain reset allows")
    );
    b.write(BDCR, RTCSEL_LSI | BDRST).unwrap_err();
    b.write(BDCR, BDRST).unwrap();
    assert_eq!(b.read(BDCR), Ok(BDRST | 0x18));
    b.write(BDCR, 0x18).unwrap();
    b.write(BDCR, 0x18 | RTCSEL_LSE).unwrap();
    assert_eq!(b.read(BDCR), Ok(0x18 | RTCSEL_LSE));
}

/// DocID026415 rev 5 table 38: the HSE takes a crystal of 4 to 32 MHz.
#[test]
fn the_hse_takes_a_crystal_of_4_to_32_mhz() {
    let mut b = with_hse(40 * MHZ);
    let result = b.write(CR, 0x83 | HSEON);
    let Err(PeripheralFault::Circuit { what, .. }) = result else { panic!("{result:?}") };
    assert_eq!(what, "a crystal outside the HSE's 4 to 32 MHz (RCC_CR HSEON)");
    let mut b = with_hse(32 * MHZ);
    assert_eq!(b.write(CR, 0x83 | HSEON), Ok(()));
}

/// RM0316 rev 10 section 9.4.13: the kernel clocks of reset, PCLK for the
/// U(S)ARTs and the HSI for the I2Cs, are kept, and the others are not
/// modelled.
#[test]
fn rcc_cfgr3_keeps_the_kernel_clocks_of_reset() {
    let mut b = bench();
    assert_eq!(b.write(CFGR3, 0), Ok(()));
    assert_eq!(
        b.write(CFGR3, 0b01 << 16),
        refusal("a USART2 kernel clock other than PCLK1 (RCC_CFGR3 USART2SW)")
    );
    assert_eq!(b.write(CFGR3, 1 << 4), refusal("SYSCLK as an I2C kernel clock (RCC_CFGR3 I2CxSW)"));
    assert_eq!(b.write(CFGR3, 1 << 8), refusal("the PLL as a timer's clock (RCC_CFGR3 TIMxSW)"));
    assert_eq!(b.read(CFGR3), Ok(0));
}

/// What the model leaves out is a fault: RM0316 rev 10 sections 9.4.1, 9.4.2
/// and 9.4.9.
#[test]
fn what_is_not_modelled_is_refused() {
    let mut b = bench();
    b.shared.dbp = true;
    let cases = [
        (CR, 0x83 | CSSON, "the clock security system (RCC_CR CSSON)"),
        (CR, 0x03 | 15 << 3, "trimming the HSI (RCC_CR HSITRIM)"),
        (CFGR, 0b100 << 24, "the clock output MCO (RCC_CFGR MCO)"),
        (CFGR, 0b11, "SW = 11 in RCC_CFGR, which is not allowed"),
        (CFGR, 0b11 << 15, "a reserved PLLSRC value in RCC_CFGR"),
        (CFGR, 1 << 14, RESERVED),
        (BDCR, 0x18 | 0b11 << 8, "HSE/32 as the RTC clock (RCC_BDCR RTCSEL)"),
        (BDCR, 0x18 | LSEBYP, "the LSE bypass, a clock on OSC32_IN (RCC_BDCR LSEBYP)"),
    ];
    for (offset, value, what) in cases {
        assert_eq!(b.write(offset, value), refusal(what), "{offset:#x} {value:#x}");
    }
}

/// Without a crystal on its pins, the HSE is refused.
#[test]
fn the_hse_without_a_crystal_is_refused() {
    let mut b = bench();
    assert_eq!(
        b.write(CR, 0x83 | HSEON),
        refusal("the HSE on a board without an HSE crystal (RCC_CR HSEON)")
    );
}
