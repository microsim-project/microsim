//! Tests of DAC1 on the STM32U545, against RM0456 rev 7 chapter 35 and DS14216
//! rev 5 table 115.
//!
//! The chip is on 3.3 V, and typical. HCLK is 4 MHz, so a cycle is 250 ns,
//! unless a test says otherwise.

use microsim_core::units::{Capacitance, Resistance};
use microsim_core::{ComponentFault, Fault};

use super::*;
use crate::rcc::u5::hse_tests::with_crystal;
use crate::rcc::u5::kernels::tests::{hse_start, hsi16_start, lse_start, lsi_start, pll2_start};
use crate::rcc::u5::pll_tests::{at_160_mhz, to_160_mhz};
use crate::rcc::u5::tests::{chip, of, pass};
use crate::stm32u545::{Standalone, device};
use crate::{Config, Param};

mod dma;

const DAC: u32 = 0x4602_1800;
const PWR_SVMCR: u32 = 0x4602_0810;
const ASV: u32 = 1 << 30;
const AHB1ENR: u32 = 0x4602_0C88;
const AHB2ENR1: u32 = 0x4602_0C8C;
const AHB3ENR: u32 = 0x4602_0C94;
const APB1ENR1: u32 = 0x4602_0C9C;
const APB2ENR: u32 = 0x4602_0CA4;
const APB3ENR: u32 = 0x4602_0CA8;
const AHB3RSTR: u32 = 0x4602_0C6C;
const CCIPR3: u32 = 0x4602_0CE8;
const CFGR2: u32 = 0x4602_0C20;
/// DAC1EN in RCC_AHB3ENR, and DAC1RST in RCC_AHB3RSTR.
const DACEN: u32 = 1 << 6;
const LSI: u32 = 1 << 15;
const GPIOA: u32 = 0x4202_0000;
const TIM6: u32 = 0x4000_1000;

const VDDA: f64 = 3.3;
const DHR12R1: u32 = reg::DHR[0][0];
const DHR12R2: u32 = reg::DHR[1][0];
/// TSEL for TRGO of TIM6: table 342.
const BY_TIM6: u32 = TEN | 5 << 2;
/// MODEx 010 and 111.
const PIN: u32 = 0b010;
const INSIDE_HELD: u32 = 0b111;

struct Bench {
    mcu: Standalone,
}

fn bench() -> Bench {
    bench_of(chip())
}

/// The chip with what the DAC needs: its clock, and VDDA in use.
fn bench_of(mut mcu: Standalone) -> Bench {
    mcu.volts_set(VDDA);
    let mut b = Bench { mcu };
    b.or(AHB3ENR, DACEN | 1 << 2).put(PWR_SVMCR, ASV).us(1);
    b
}

impl Bench {
    #[track_caller]
    fn put(&mut self, address: u32, value: u32) -> &mut Self {
        self.mcu.write(address, Size::Word, value).unwrap();
        self
    }

    #[track_caller]
    fn or(&mut self, address: u32, bits: u32) -> &mut Self {
        let value = self.mcu.read(address, Size::Word).unwrap();
        self.put(address, value | bits)
    }

    /// Write a register of the DAC, and read one.
    #[track_caller]
    fn set(&mut self, register: u32, value: u32) -> &mut Self {
        self.put(DAC + register, value)
    }

    #[track_caller]
    fn get(&mut self, register: u32) -> u32 {
        self.mcu.read(DAC + register, Size::Word).unwrap()
    }

    #[track_caller]
    fn after(&mut self, time: Time) -> &mut Self {
        pass(&mut self.mcu, time);
        self
    }

    #[track_caller]
    fn us(&mut self, time: u64) -> &mut Self {
        self.after(Time::from_us(time))
    }

    /// Go on by cycles of HCLK.
    #[track_caller]
    fn cycles(&mut self, cycles: u64) -> &mut Self {
        let end = self.mcu.time_of_cycle(self.mcu.cycles() + cycles);
        self.mcu.advance_to(end).unwrap();
        self
    }

    /// Switch channel 1 on in `mode` with `cr`, and wait until it is ready.
    #[track_caller]
    fn on(&mut self, mode: u32, cr: u32) -> &mut Self {
        self.set(reg::MCR, mode).set(reg::CR, cr | EN).us(8)
    }

    /// Trigger channel 1 by software, and DOR1 after that.
    #[track_caller]
    fn trigger(&mut self) -> u32 {
        self.set(reg::SWTRGR, 1).us(1).get(reg::DOR[0])
    }

    fn volts(&self, net: NetId) -> Option<f64> {
        self.mcu.nets().voltage(net, self.mcu.rails.gnd)
    }

    fn pin(&self, pin: &str) -> Option<f64> {
        self.volts(self.mcu.pad(pin).unwrap())
    }

    fn inside(&self, which: usize) -> Option<f64> {
        self.volts(self.mcu.nets().find(OUTPUTS[which]).unwrap())
    }

    fn kinds(&self) -> Vec<FindingKind> {
        self.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }

    /// Whether the DAC requests its interrupt.
    fn interrupts(&mut self) -> bool {
        let cycle = self.mcu.cycles();
        self.mcu.chip.io.interrupts(cycle).contains(dma::IRQ)
    }

    /// What a write of a register is refused with.
    #[track_caller]
    fn refused(&mut self, register: u32, value: u32) -> &'static str {
        what(self.mcu.write(DAC + register, Size::Word, value).unwrap_err())
    }

    /// What the run stops at within the next `time`.
    #[track_caller]
    fn fault(&mut self, time: Time) -> &'static str {
        let until = self.mcu.sim.now() + time;
        what(self.mcu.advance_to(until).unwrap_err())
    }

    /// Have an update of TIM6 every `period` cycles as its TRGO.
    fn tim6(&mut self, period: u32) -> &mut Self {
        // TIM6_CR2's MMS, and TIM6_ARR.
        self.or(APB1ENR1, 1 << 4).put(TIM6 + 4, 0b010 << 4).put(TIM6 + 0x2C, period - 1)
    }

    /// Start TIM6.
    fn run(&mut self) -> &mut Self {
        self.put(TIM6, 1)
    }

    /// The times at which `signal` rose.
    fn rises(&self, signal: &str) -> Vec<Time> {
        let net = self.mcu.nets().find(signal).unwrap();
        let history = self.mcu.nets().history(net).iter();
        history.filter(|(_, level)| *level == Level::High).map(|&(time, _)| time).collect()
    }

    /// Put `element` on `pin` and ground.
    fn place(&mut self, pin: &str, element: impl FnOnce([NetId; 2]) -> Element) -> &mut Self {
        let ends = [self.mcu.pad(pin).unwrap(), self.mcu.rails.gnd];
        self.mcu.sim.component_build("X1", None).element_add(element(ends));
        self
    }
}

fn what(fault: Fault) -> &'static str {
    match fault {
        Fault::Component { fault: ComponentFault::Peripheral { fault, .. }, .. } => match fault {
            PeripheralFault::Undefined { what } | PeripheralFault::Unmodelled { what } => what,
            fault => panic!("{fault:?}"),
        },
        fault => panic!("{fault:?}"),
    }
}

#[track_caller]
fn assert_volts(volts: Option<f64>, expected: f64) {
    let volts = volts.expect("there is a voltage");
    assert!((volts - expected).abs() < 1e-5, "{volts} V, not {expected} V");
}

// ---- the data ----

/// Section 35.4.5: "the software has to load data into the DAC_DHR8Rx[7:0] bits
/// (stored into the DHRx[11:4] bits)", and the same for the other forms.
#[test]
fn data_is_written_in_three_forms() {
    for (which, registers) in reg::DHR.into_iter().enumerate() {
        for (form, value) in [(0, 0xABC), (1, 0xABC0), (2, 0xAB)] {
            let mut b = bench();
            b.set(registers[form], value).cycles(1);
            let dhr = if form == 2 { 0xAB0 } else { 0xABC };
            assert_eq!(b.get(reg::DOR[which]), dhr);
            assert_eq!(b.get(reg::DOR[1 - which]), 0);
            assert_eq!(registers.map(|at| b.get(at)), [dhr, dhr << 4, 0xAB]);
        }
    }
}

/// Section 35.4.5, figure 310.
#[test]
fn a_dual_register_has_the_data_of_both_channels() {
    for (form, value, dhr) in [
        (0, 0x0123_0ABC, [0xABC, 0x123]),
        (1, 0x1230_ABC0, [0xABC, 0x123]),
        (2, 0x12AB, [0xAB0, 0x120]),
    ] {
        let mut b = bench();
        b.set(reg::DHRD[form], value).cycles(1);
        assert_eq!(reg::DOR.map(|at| b.get(at)), dhr);
        assert_eq!(b.get(reg::DHRD[form]), value);
    }
}

/// Table 343, and section 35.4.5: "The four LSBs are simply ignored".
#[test]
fn signed_data_has_its_highest_bit_inverted() {
    let mut b = bench();
    b.set(reg::MCR, SINFORMAT);
    for (data, dor) in [(0x7FF, 0xFFF), (0x000, 0x800), (0xFFF, 0x7FF), (0x800, 0x000)] {
        b.set(DHR12R1, data).cycles(3);
        assert_eq!(b.get(reg::DOR[0]), dor);
        b.set(reg::DHR[0][1], data << 4 | 0xF).cycles(3);
        assert_eq!(b.get(reg::DOR[0]), dor);
        // Channel 2 is unsigned.
        b.set(DHR12R2, data).cycles(3);
        assert_eq!(b.get(reg::DOR[1]), data);
    }
}

/// Section 35.4.6: "automatically transferred to the DAC_DORx register after
/// one dac_hclk clock cycle".
#[test]
fn data_is_converted_a_cycle_after_a_write_without_a_trigger() {
    let mut b = bench();
    b.set(DHR12R1, 0xABC);
    assert_eq!(b.get(reg::DOR[0]), 0);
    assert_eq!(b.cycles(1).get(reg::DOR[0]), 0xABC);
    // So is the data that waited for a trigger, once TENx is clear.
    b.set(reg::CR, TEN).us(1).set(DHR12R1, 0x123).us(1);
    assert_eq!(b.get(reg::DOR[0]), 0xABC);
    assert_eq!(b.set(reg::CR, 0).get(reg::DOR[0]), 0xABC);
    assert_eq!(b.refused(DHR12R1, 0), TOO_SOON);
    assert_eq!(b.cycles(1).get(reg::DOR[0]), 0x123);
    b.us(1).set(DHR12R1, 0xABC).us(1);
    // DAC_DORx is read-only.
    assert_eq!(b.set(reg::DOR[0], 1).get(reg::DOR[0]), 0xABC);
}

/// Section 35.4.8: "When software trigger is selected, the transfer … takes
/// only one dac_hclk clock cycle". Section 35.7.2: DAC_SWTRGR is write-only.
#[test]
fn a_software_trigger_converts_after_a_cycle() {
    let mut b = bench();
    b.set(reg::CR, both([TEN; 2])).set(reg::DHRD[0], 0x0123_0ABC).us(2);
    assert_eq!(reg::DOR.map(|at| b.get(at)), [0, 0]);
    b.set(reg::SWTRGR, 0b10);
    assert_eq!((b.get(reg::SWTRGR), b.get(reg::DOR[1])), (0, 0));
    b.cycles(1);
    assert_eq!(reg::DOR.map(|at| b.get(at)), [0, 0x123]);
    b.set(reg::SWTRGR, 0b01).cycles(1);
    assert_eq!(b.get(reg::DOR[0]), 0xABC);
}

/// Table 342, but for LPTIM3 and EXTI.
#[test]
fn each_trigger_has_its_number() {
    // The timer, its enable bit, and its number.
    let timers = [
        ("TIM1", 0x4001_2C00, APB2ENR, 11, 1),
        ("TIM2", 0x4000_0000, APB1ENR1, 0, 2),
        ("TIM4", 0x4000_0800, APB1ENR1, 2, 3),
        ("TIM5", 0x4000_0C00, APB1ENR1, 3, 4),
        ("TIM6", TIM6, APB1ENR1, 4, 5),
        ("TIM7", 0x4000_1400, APB1ENR1, 5, 6),
        ("TIM8", 0x4001_3400, APB2ENR, 13, 7),
        ("TIM15", 0x4001_4000, APB2ENR, 16, 8),
    ];
    for (name, base, enable, bit, select) in timers {
        for selected in 1..9 {
            let mut b = bench();
            b.or(enable, 1 << bit).us(1).put(base + 4, 0b010 << 4);
            b.set(reg::CR, TEN | selected << 2).set(DHR12R1, 0xABC);
            // TIMx_EGR's UG.
            b.put(base + 0x14, 1).us(2);
            let expected = if selected == select { 0xABC } else { 0 };
            assert_eq!(b.get(reg::DOR[0]), expected, "{name}, {selected}");
        }
    }
}

/// Table 342: lptim1_ch1 and lptim3_ch1.
#[test]
fn the_lptims_trigger_a_channel() {
    // RCC_APB3ENR has both.
    for (base, bit, signal, select) in
        [(0x4600_4400, 11, "LPTIM1_CH1", 11), (0x4600_4800, 12, "LPTIM3_CH1", 12)]
    {
        let mut b = bench();
        b.or(APB3ENR, 1 << bit).or(0x4602_0C00, 1 << 4).us(10);
        b.set(reg::CR, TEN | select << 2).set(DHR12R1, 0xABC);
        // LPTIM_CCMR1's CC1E, LPTIM_CR, LPTIM_ARR and LPTIM_CCR1, and a start.
        b.put(base + 0x2C, 1 << 1).put(base + 0x10, 1).us(5);
        b.put(base + 0x18, 40).put(base + 0x14, 20).us(5);
        assert_eq!(b.get(reg::DOR[0]), 0);
        b.put(base + 0x10, 0b11).us(40);
        assert!(!b.rises(signal).is_empty());
        assert_eq!(b.get(reg::DOR[0]), 0xABC, "{signal}");
    }
}

/// Table 342: exti9, an "External pin".
#[test]
fn a_rising_edge_of_line_9_of_exti_triggers_a_channel() {
    let mut b = bench();
    // PA9 as an input, which EXTI_EXTICR3 has on line 9 after a reset.
    b.or(AHB2ENR1, 1).put(GPIOA, 0xABFF_FFFF & !(0b11 << 18));
    let net = b.mcu.pad("PA9").unwrap();
    let bench = b.mcu.sim.component_add("bench", None);
    b.mcu.sim.rails_set(bench, b.mcu.rails);
    let pa9 = b.mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    b.mcu.drive(pa9, Drive::High);
    b.us(2).set(reg::CR, TEN | 13 << 2).set(DHR12R1, 0xABC).us(2);
    b.mcu.drive(pa9, Drive::Low);
    assert_eq!(b.us(2).get(reg::DOR[0]), 0);
    b.mcu.drive(pa9, Drive::High);
    assert_eq!(b.us(2).get(reg::DOR[0]), 0xABC);
}

/// Section 35.4.8: "The DAC_DORx register is updated three dac_hclk cycles
/// after the trigger occurs", and table 344 for HFSEL. The request of the DMA
/// comes with the update: section 35.4.9.
#[test]
fn a_timer_converts_after_the_cycles_of_table_344() {
    for (hfsel, cycles) in [(0, 3), (1, 5), (2, 7)] {
        let mut b = bench();
        b.tim6(100).set(reg::MCR, hfsel << 14).set(reg::CR, BY_TIM6 | DMAEN);
        b.set(DHR12R1, 0xABC).run().us(24);
        assert_eq!(b.get(reg::DOR[0]), 0);
        assert_eq!(b.us(6).get(reg::DOR[0]), 0xABC);
        let latency = b.rises("DAC1_CH1_DMA")[0] - b.rises("TIM6_TRGO")[0];
        assert_eq!(latency, Time::from_ns(250) * cycles, "{hfsel}");
    }
}

/// Table 344, "Latency using dac_ker_ck clock": 4 with HFSEL at 00, and 5 and 6
/// above. RCC_CCIPR3's ADCDACSEL 100 is the HSI16 and 101 MSIK.
#[test]
fn a_kernel_clock_of_its_own_counts_the_latency() {
    for (adcdacsel, hz, hfsel, edges) in [
        (0b100, 16_000_000, 0, 4),
        (0b100, 16_000_000, 1, 5),
        (0b101, 4_000_000, 0, 4),
        (0b101, 4_000_000, 2, 6),
    ] {
        let mut b = bench_of(at_160_mhz());
        hsi16_start(&mut b.mcu);
        b.or(0x4602_0C00, 1 << 4).us(10).or(CCIPR3, adcdacsel << 12);
        b.tim6(400).set(reg::MCR, hfsel << 14).set(reg::CR, BY_TIM6 | DMAEN).run().us(9);
        // The first edge of the kernel clock comes within a period, and that of
        // HCLK within one of its own.
        let period = Time::from_ps(1_000_000_000_000 / hz);
        let hclk = Time::from_ps(6250);
        let latency = b.rises("DAC1_CH1_DMA")[0] - b.rises("TIM6_TRGO")[0];
        let least = period * edges;
        assert!(latency >= least && latency < least + period + hclk, "{adcdacsel}: {latency:?}");
    }
}

/// A clock that counts for the DAC stays as it is.
#[test]
fn the_kernel_clock_of_a_trigger_is_kept() {
    let mut b = bench();
    let what_of =
        |b: &mut Bench, address, value| what(b.mcu.write(address, Size::Word, value).unwrap_err());
    b.or(CCIPR3, 0b100 << 12).set(reg::CR, BY_TIM6).tim6(100).run();
    assert_eq!(b.fault(Time::from_us(30)), "the DAC with its kernel clock (ADCDACSEL) off");
    let mut b = bench();
    hsi16_start(&mut b.mcu);
    b.or(CCIPR3, 0b100 << 12).set(reg::CR, BY_TIM6);
    let changed = "a change of a clock of the ADCs or the DAC in RCC_CCIPR3 while it is in use";
    assert_eq!(what_of(&mut b, CCIPR3, 0), changed);
    let mut b = bench();
    hsi16_start(&mut b.mcu);
    b.or(CCIPR3, 0b100 << 12).set(reg::CR, BY_TIM6).set(reg::CR, TEN).put(CCIPR3, 0);
}

/// ADCDACSEL's 001 is SYSCLK, 010 the output R of PLL2 and 011 the HSE. HCLK is
/// a quarter of SYSCLK, by HPRE.
#[test]
fn sysclk_pll2_and_the_hse_count_the_latency() {
    for (adcdacsel, hz) in [(0b001, 4_000_000), (0b010, 16_000_000), (0b011, 8_000_000)] {
        let mut mcu = with_crystal(8_000_000);
        pll2_start(&mut mcu, 10);
        hse_start(&mut mcu);
        let mut b = bench_of(mcu);
        b.put(CFGR2, 0b1001).or(CCIPR3, adcdacsel << 12);
        b.tim6(100).set(reg::CR, BY_TIM6 | DMAEN).run().us(105);
        let (period, hclk) = (Time::from_ps(1_000_000_000_000 / hz), Time::from_us(1));
        let latency = b.rises("DAC1_CH1_DMA")[0] - b.rises("TIM6_TRGO")[0];
        // The next edge of HCLK after the four cycles, and one of the kernel
        // clock at most to begin with.
        let least = period * 4;
        assert!(latency >= least && latency < least + period + hclk, "{adcdacsel}: {latency:?}");
    }
}

/// Table 344: "DAC_DOR update rate up to 3 AHB clock cycles", 5 or 7. Section
/// 35.4.6: "If the data is updated or a software/hardware trigger event occurs
/// during the non-allowed period, the peripheral behavior is unpredictable."
#[test]
fn an_update_too_soon_after_the_last_is_a_fault() {
    for (hfsel, cycles) in [(0, 3), (1, 5), (2, 7)] {
        for (cr, register) in [(0, DHR12R1), (0, reg::DHRD[0]), (TEN, reg::SWTRGR)] {
            for wait in 0..10 {
                let mut b = bench();
                b.set(reg::MCR, hfsel << 14).set(reg::CR, cr).set(register, 1);
                let before = b.mcu.cycles();
                // The core may be on its way through an instruction.
                let passed = b.cycles(wait).mcu.cycles() - before;
                if passed < cycles {
                    assert_eq!(b.refused(DHR12R1, 2), TOO_SOON, "{hfsel}, {passed}");
                } else {
                    b.set(DHR12R1, 2);
                }
            }
            if register != reg::DHRD[0] {
                // The other channel is on its own.
                bench().set(reg::CR, cr).set(register, 1).set(DHR12R2, 2);
            }
        }
    }
}

/// Section 35.7.16: HFSEL 01 is for more than 80 MHz, and 10 for more than 160
/// MHz.
#[test]
fn hfsel_too_low_for_the_clock_is_a_finding() {
    for (hfsel, findings) in [(0, &[FindingKind::ClockFrequency][..]), (1, &[]), (2, &[])] {
        let mut b = bench_of(at_160_mhz());
        b.mcu.sim.allow(FindingKind::ClockFrequency);
        b.set(reg::MCR, hfsel << 14).set(DHR12R1, 1);
        assert_eq!(b.kinds(), findings);
    }
}

/// Table 339: 1 Msps.
#[test]
fn triggers_less_than_a_microsecond_apart_are_a_finding() {
    for (period, is_found) in [(4, false), (3, true)] {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::ClockFrequency);
        b.tim6(period).set(reg::CR, BY_TIM6).run().us(10);
        assert_eq!(!b.kinds().is_empty(), is_found);
        assert!(b.kinds().iter().all(|kind| *kind == FindingKind::ClockFrequency));
    }
}

// ---- the waves ----

/// Section 35.4.10 and figure 313: the LFSR starts at 0xAAA, and goes on to
/// 0xD55. Figure 312 has the bits that make the next.
#[test]
fn noise_is_added_with_the_lfsr() {
    let mut b = bench();
    b.set(reg::CR, TEN | NOISE | 11 << 8);
    let first: Vec<u32> = (0..4).map(|_| b.trigger()).collect();
    assert_eq!(first, [0xAAA, 0xD55, 0xEAA, 0xF55]);
    // Clearing WAVEx starts it again.
    b.set(reg::CR, TEN).set(reg::CR, TEN | NOISE | 11 << 8);
    assert_eq!(b.trigger(), 0xAAA);
}

/// Section 35.7.1, MAMPx, and section 35.4.10: "added up to the DAC_DHRx
/// contents without overflow".
#[test]
fn mamp_masks_the_noise() {
    for (mamp, mask) in [(0, 0b1), (1, 0b11), (3, 0xF), (10, 0x7FF), (15, 0xFFF)] {
        let mut b = bench();
        b.set(reg::CR, TEN | NOISE | mamp << 8).set(DHR12R1, 0x100);
        assert_eq!([b.trigger(), b.trigger()], [0x100 + (0xAAA & mask), 0x100 + (0xD55 & mask)]);
    }
    let mut b = bench();
    b.set(reg::CR, TEN | NOISE | 11 << 8).set(DHR12R1, 0x800);
    assert_eq!(b.trigger(), 0xFFF);
    // Section 35.7.1: WAVEx is "Only used if bit TEN1 = 1".
    b.set(reg::CR, NOISE | 11 << 8).set(DHR12R2, 0).us(1);
    assert_eq!(b.get(reg::DOR[0]), 0x800);
}

/// Section 35.4.11 and figures 314 and 315: "incremented as long as it is less
/// than the maximum amplitude", then "decremented down to 0". The sum has no
/// overflow.
#[test]
fn a_triangle_wave_is_added() {
    let mut b = bench();
    b.set(reg::CR, TEN | TRIANGLE | 1 << 8).set(DHR12R1, 0xABE);
    let wave: Vec<u32> = (0..9).map(|_| b.trigger() - 0xABE).collect();
    assert_eq!(wave, [0, 1, 2, 3, 2, 1, 0, 1, 2]);
    b.set(DHR12R1, 0xFFE);
    assert_eq!((0..3).map(|_| b.trigger()).collect::<Vec<_>>(), [0xFFF; 3]);
}

// ---- the outputs ----

/// Section 35.4.7: "DAC output = VREF × DOR / 4096". DS14216 rev 5 table 27 has
/// DAC1_OUT1 on PA4 and DAC1_OUT2 on PA5.
#[test]
fn an_output_has_its_part_of_vdda() {
    let mut b = bench();
    b.set(reg::CR, both([EN; 2])).us(8);
    for (first, second) in [(0x800, 0x400), (0x400, 0x801), (0x7FF, 0xC00)] {
        b.set(reg::DHRD[0], first | second << 16).us(4);
        assert_volts(b.pin("PA4"), VDDA * f64::from(first) / 4096.0);
        assert_volts(b.pin("PA5"), VDDA * f64::from(second) / 4096.0);
    }
    for volts in [3.0, 2.8, 3.2, 3.4] {
        b.mcu.volts_set(volts);
        b.us(4);
        assert_volts(b.pin("PA5"), volts * 0.75);
    }
    assert_eq!(b.kinds(), []);
}

/// Table 346, in the normal mode.
#[test]
fn modex_connects_the_output() {
    for (mode, pin, inside) in
        [(0b000, true, false), (0b001, true, true), (0b010, true, false), (0b011, false, true)]
    {
        let mut b = bench();
        b.set(reg::MCR, both([mode; 2])).set(reg::CR, both([EN; 2])).us(8);
        b.set(reg::DHRD[0], 0x0800_0800).us(4);
        for (which, name) in ["PA4", "PA5"].into_iter().enumerate() {
            assert_eq!(b.pin(name).is_some(), pin, "{mode}");
            assert_eq!(b.inside(which).is_some(), inside, "{mode}");
            assert_volts(b.pin(name).or(b.inside(which)), 1.65);
        }
        b.set(reg::CR, 0);
        assert_eq!((b.pin("PA4"), b.inside(0)), (None, None));
    }
}

/// DS14216 rev 5 table 115, VDAC_OUT: 0.2 V to VDDA - 0.2 V with the buffer,
/// and 0 to VREF+ without.
#[test]
fn an_output_stays_within_the_range_of_its_buffer() {
    for (mode, low, high) in [(0, 0.2, 3.1), (PIN, 0.0, VDDA * 4095.0 / 4096.0)] {
        let mut b = bench();
        b.on(mode, 0);
        for (dhr, expected) in [(0xFFF, high), (0, low)] {
            b.set(DHR12R1, dhr).us(4);
            assert_volts(b.pin("PA4"), expected);
        }
    }
}

/// DS14216 rev 5 table 115, RO and RL: 16 kΩ at most without the buffer, and a
/// load of at least 5 kΩ with it.
#[test]
fn an_output_without_its_buffer_has_16_kilohms() {
    for (mode, ohms, expected, findings) in [
        (PIN, 16_000, 0.825, &[][..]),
        (0, 5_000, 1.65, &[]),
        (0, 1_000, 1.65, &[FindingKind::Overcurrent]),
    ] {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::Overcurrent);
        let resistance = Resistance::from_ohms(ohms);
        b.place("PA4", |ends| Element::Resistor { ends, resistance });
        b.on(mode, 0).set(DHR12R1, 0x800).us(4);
        let volts = b.pin("PA4").unwrap();
        assert!((volts - expected).abs() < 0.002, "{volts} V, not {expected} V");
        assert_eq!(b.kinds(), findings);
    }
}

/// DS14216 rev 5 table 115, tSETTLING: 1.9 µs with the buffer and 1.7 µs
/// without, typical, and 3 µs at most, for the whole range. The model takes a
/// part of it for a part of the range.
#[test]
fn an_output_takes_the_settling_time() {
    for (param, mode, whole) in
        [(Param::Typical, 0, 1900), (Param::Typical, PIN, 1700), (Param::Maximum, PIN, 3000)]
    {
        let mcu = of(Config::new(device()).params(param));
        let mut b = bench_of(to_160_mhz(mcu));
        b.on(mode | 0b10 << 14, 0).set(DHR12R1, 0x400).us(4);
        for (dhr, before, after) in [(0xC00, 0.825, 2.475), (0x800, 2.475, 1.65)] {
            let part = f64::abs((after - before) / VDDA);
            let time = Time::from_ns((f64::from(whole) * part) as u64);
            b.set(DHR12R1, dhr).after(time - Time::from_ns(20));
            assert_volts(b.pin("PA4"), before);
            b.after(Time::from_ns(40));
            assert_volts(b.pin("PA4"), after);
        }
    }
}

/// DS14216 rev 5 table 115, tWAKEUP: 4.2 µs typical and 7.5 µs at most with the
/// buffer, 2 µs and 5 µs without. Section 35.4.4: DACxRDY is set then, and data
/// before it "is not allowed".
#[test]
fn a_channel_is_ready_after_the_wake_up_time() {
    for (mode, typical, longest) in [(0, 4200, 7500), (PIN, 2000, 5000)] {
        let ready = || {
            let mut b = bench();
            b.mcu.sim.allow(FindingKind::Busy);
            b.set(DHR12R1, 0x800).us(1).set(reg::MCR, mode).set(reg::CR, EN);
            b
        };
        let mut b = ready();
        b.after(Time::from_ns(typical - 1000));
        assert_eq!((b.get(reg::SR), b.pin("PA4")), (0, None));
        b.after(Time::from_ns(1500));
        assert_volts(b.pin("PA4"), 1.65);
        assert_eq!(b.get(reg::SR), RDY);
        // The firmware has seen it.
        b.set(DHR12R1, 0x400);
        assert_eq!(b.kinds(), []);
        // Without a look, another chip might not be ready.
        for (wait, findings) in [(longest - 1000, &[FindingKind::Busy][..]), (longest, &[])] {
            let mut b = ready();
            b.after(Time::from_ns(wait)).set(DHR12R1, 0x400);
            assert_eq!(b.kinds(), findings);
        }
        let mut b = ready();
        b.set(reg::CR, EN | TEN).set(reg::SWTRGR, 1);
        assert_eq!(b.kinds(), [FindingKind::Busy]);
        // It has to be waited for each time.
        b.us(1).set(reg::CR, 0).set(reg::CR, EN).us(1).set(DHR12R1, 0x800);
        assert_eq!(b.kinds(), [FindingKind::Busy; 2]);
        b.us(1).set(reg::CR, EN << 16).us(3);
        assert_eq!(b.get(reg::SR) & RDY, 0);
    }
}

/// Section 37.4.4 and table 355: INMSEL 0100 and 0101 are the channels of the
/// DAC.
#[test]
fn comp1_compares_with_a_channel() {
    for (which, inmsel) in [(0, 0b0100 << 4), (1, 0b0101 << 4)] {
        let mut b = bench();
        // Section 11.8.36: COMPEN and SYSCFGEN. SYSCFG_CFGR1's ANASWVDD.
        b.or(APB3ENR, 1 << 15 | 1 << 1).put(0x4600_0404, 1 << 9);
        b.set(reg::MCR, both([0b011; 2])).set(reg::CR, both([EN; 2])).us(8);
        let data = [0x0400_0800, 0x0800_0400][which];
        b.set(reg::DHRD[0], data).us(4);
        let (pb2, gnd) = (b.mcu.pad("PB2").unwrap(), b.mcu.rails.gnd);
        let source = b.mcu.sim.source_add(pb2, gnd, 1.64);
        // INPSEL 001 is PB2.
        b.put(0x4600_5400, 1 << 8 | inmsel | 1).us(10);
        assert_eq!(b.mcu.read(0x4600_5400, Size::Word).unwrap() >> 30, 0);
        let now = b.mcu.sim.now();
        b.mcu.nets_mut().source_set(source, 1.66, now);
        assert_eq!(b.us(1).mcu.read(0x4600_5400, Size::Word).unwrap() >> 30, 1);
        assert_eq!(b.kinds(), []);
    }
}

// ---- the sample and hold mode ----

/// The bench with the LSI running, 32 kHz, for the sample and hold mode.
fn holding() -> Bench {
    let mut b = bench();
    // PWR_DBPR's DBP, then RCC_BDCR's LSION.
    b.put(0x4602_0828, 1);
    lsi_start(&mut b.mcu);
    b.or(CCIPR3, LSI);
    b
}

/// Section 35.4.12: with MODEx 111 "an internal capacitor, CLint, holds the
/// voltage output of the DAC core". DS14216 rev 5 table 115: tSAMP is 2 µs
/// typical.
#[test]
fn a_channel_holds_its_voltage_inside_the_chip() {
    let mut b = holding();
    b.set(DHR12R1, 0x800).us(1).on(INSIDE_HELD, 0);
    assert_volts(b.inside(0), 1.65);
    b.set(DHR12R1, 0x400).us(1);
    assert_eq!(b.inside(0), None);
    b.us(2);
    assert_volts(b.inside(0), 0.825);
    b.us(2000);
    assert_volts(b.inside(0), 0.825);
    assert_eq!(b.pin("PA4"), None);
}

/// Table 345: 7 µs and ten times RBON × CSH with the buffer, 3 µs and ten times
/// RBOFF × CSH without. DS14216 rev 5 table 115: 1.5 kΩ and 16.5 kΩ at 2.7 V,
/// and 2.5 kΩ and 17.5 kΩ at 2.0 V.
#[test]
fn a_sample_phase_has_to_charge_the_capacitor() {
    // At 32 kHz, and 100 nF.
    for (mode, volts, us) in [
        (0b100, 3.3, 1507.0),
        (0b101, 3.3, 1507.0),
        (0b110, 3.3, 16_503.0),
        (0b100, 2.0, 2507.0),
        (0b110, 2.0, 17_503.0),
    ] {
        let least = f64::ceil(us * 0.032) as u32;
        let ready = |tsample| {
            let mut b = holding();
            b.mcu.volts_set(volts);
            let capacitance = Capacitance::from_nf(100);
            b.place("PA4", |ends| Element::Capacitor { ends, capacitance });
            b.set(reg::SHSR[0], tsample).us(100).set(reg::MCR, mode).set(reg::CR, EN);
            b
        };
        ready(least - 1).us(20);
        // Table 346, and the inside with 110 and 101 only.
        let mut b = ready(least - 1);
        b.us(20_000);
        // The nets do not solve one with a capacitor.
        let pa4 = b.mcu.pad("PA4").unwrap();
        assert_eq!((b.pin("PA4"), b.mcu.nets().level(pa4)), (None, Level::Unknown));
        assert_eq!(b.inside(0).is_some(), mode != 0b100);
        let what = "a sample phase of the DAC (DAC_SHSRx) too short for its capacitor";
        assert_eq!(ready(least - 2).fault(Time::from_us(20)), what, "{mode} at {volts} V");
    }
    let what = "the DAC's sample and hold mode on a pin without a capacitor to ground";
    for is_elsewhere in [false, true] {
        let mut b = holding();
        if is_elsewhere {
            let ends = [b.mcu.pad("PA4").unwrap(), b.mcu.pad("PA5").unwrap()];
            let capacitance = Capacitance::from_nf(100);
            let element = Element::Capacitor { ends, capacitance };
            b.mcu.sim.component_build("C1", None).element_add(element);
        }
        assert_eq!(b.set(reg::MCR, 0b100).set(reg::CR, EN).fault(Time::from_us(20)), what);
    }
}

/// Section 35.7.14: BWSTx is set after the sample and hold mode is enabled, and
/// after a write of DAC_SHSRx, for "about 3 LSI/LSE periods". Section 35.7.17:
/// a write meanwhile "is ignored".
#[test]
fn bwst_is_set_while_tsample_is_written() {
    let mut b = holding();
    b.set(reg::SHSR[0], 100).set(reg::SHSR[0], 200);
    assert_eq!((b.get(reg::SHSR[0]), b.get(reg::SR)), (100, BWST));
    // 3 periods of 32 kHz are 93.75 µs.
    assert_eq!(b.us(93).get(reg::SR), BWST);
    assert_eq!(b.us(1).get(reg::SR), 0);
    b.set(reg::SHSR[0], 200).set(reg::SHSR[1], 300);
    assert_eq!((b.get(reg::SHSR[0]), b.get(reg::SHSR[1])), (200, 300));
    assert_eq!(b.get(reg::SR), both([BWST; 2]));
    b.us(94).set(reg::MCR, INSIDE_HELD).set(reg::CR, EN);
    assert_eq!(b.get(reg::SR), BWST);
    assert_eq!(b.us(94).get(reg::SR), RDY);
}

/// Section 35.4.12: the clock "must not be stopped when the sample and hold
/// mode is enabled". RCC_CCIPR3's DAC1SEL has the LSE at 0.
#[test]
fn the_sample_and_hold_mode_needs_its_clock() {
    let off = "the DAC's sample and hold mode with its clock (DAC1SEL) off";
    let mut b = bench();
    assert_eq!(b.refused(reg::SHSR[0], 1), off);
    let mut b = bench();
    assert_eq!(b.set(reg::MCR, INSIDE_HELD).refused(reg::CR, EN), off);
    let mut b = bench();
    lse_start(&mut b.mcu);
    b.or(AHB3ENR, DACEN).set(reg::MCR, INSIDE_HELD).set(reg::CR, EN).us(100);
    // Clearing LSEON of RCC_BDCR, and changing DAC1SEL.
    assert!(b.mcu.write(0x4602_0CF0, Size::Word, 0).is_err());
    let mut b = holding();
    b.set(reg::MCR, INSIDE_HELD).set(reg::CR, EN).us(100);
    let changed = "a change of a clock of the ADCs or the DAC in RCC_CCIPR3 while it is in use";
    assert_eq!(what(b.mcu.write(CCIPR3, Size::Word, 0).unwrap_err()), changed);
    b.set(reg::CR, 0).put(CCIPR3, 0);
}

/// Sections 35.7.19 and 35.7.20: "These bits can be written only when the DAC
/// channel is disabled", and otherwise "the write operation is ignored".
#[test]
fn the_times_of_a_channel_that_is_on_stay() {
    let mut b = bench();
    b.set(reg::CR, both([0, EN])).us(8);
    for register in [reg::SHHR, reg::SHRR] {
        assert_eq!(b.get(register), 0x0001_0001);
        b.set(register, 0x0022_0033);
        assert_eq!(b.get(register), 0x0001_0033);
    }
}

// ---- the calibration ----

/// Section 35.4.13: CAL_FLAGx is 1 with an OTRIMx "equal or greater than the
/// offset correction value". DAC_CCR has the factory's after a reset, with
/// which the buffer works.
#[test]
fn a_calibration_finds_the_trimming_of_the_chip() {
    let mut b = bench();
    let factory = b.get(reg::CCR);
    for which in [0, 1] {
        let shift = 16 * which;
        b.set(reg::CR, CEN << shift);
        let trim = (0..32).find(|otrim| {
            b.set(reg::CCR, otrim << shift).us(50);
            b.get(reg::SR) >> shift & CAL_FLAG != 0
        });
        assert_eq!(trim, Some(factory >> shift & 0x1F));
        // Section 35.4.13: the output is in "tristate mode".
        assert_eq!(b.pin(["PA4", "PA5"][which as usize]), None);
        b.set(reg::CR, 0);
    }
    b.set(reg::CCR, factory).on(0, 0);
    let what = "the buffer of a DAC channel with an OTRIMx that is not its trimming";
    b.set(reg::CR, 0).set(reg::CCR, factory + 1).set(reg::CR, EN);
    assert_eq!(b.fault(Time::from_us(8)), what);
    // Without the buffer it "has no effect".
    let mut b = bench();
    b.set(reg::CCR, 0).on(PIN, 0);
}

/// DS14216 rev 5 table 115: tTRIM is at least 50 µs.
#[test]
fn cal_flag_read_within_the_trimming_time_is_a_fault() {
    for otrim in [None, Some(3)] {
        let mut b = bench();
        b.set(reg::CR, CEN);
        if let Some(otrim) = otrim {
            b.us(60).set(reg::CCR, otrim);
        }
        b.us(49);
        let fault = b.mcu.read(DAC + reg::SR, Size::Word).unwrap_err();
        assert_eq!(what(fault), "DAC_SR read within tTRIM of a write of OTRIMx or CENx");
        // The trimming of the other channel is on its own.
        let ccr = b.us(2).get(reg::CCR);
        b.set(reg::CCR, ccr ^ 1 << 16).get(reg::SR);
    }
}

/// Section 35.7.1: CENx "can be written only if EN2 bit is set to 0", or "the
/// write operation is ignored". Section 35.7.16 has the same for MODEx.
/// Section 35.4.13: "When CENx bit is set, it is not allowed to set ENx bit."
#[test]
fn a_channel_that_is_on_ignores_its_mode_and_calibration() {
    let mut b = bench();
    b.on(0b001, 0).set(reg::CR, EN | CEN).set(reg::MCR, both([PIN; 2]));
    assert_eq!((b.get(reg::CR), b.get(reg::MCR)), (EN, both([0b001, PIN])));
    let mut b = bench();
    b.set(reg::CR, CEN).set(reg::MCR, PIN);
    assert_eq!(b.get(reg::MCR), 0);
    assert_eq!(b.refused(reg::CR, CEN | EN), "ENx and CENx both set in DAC_CR");
}

// ---- what is a fault ----

#[test]
fn what_is_reserved_or_not_modelled_is_refused() {
    let double = "data for the DAC with DMADOUBLEx but no hardware trigger";
    let wave = "a wave of the DAC with DMADOUBLEx or SINFORMATx";
    let trigger = "a reserved trigger of DAC_CR's TSELx";
    for (mcr, register, value, expected) in [
        (0, reg::CR, 1 << 15, RESERVED),
        (0, reg::CR, 1 << 31, RESERVED),
        (0, reg::CR, TEN | WAVE, RESERVED),
        (0, reg::CR, TEN | 9 << 2, trigger),
        (0, reg::CR, TEN | 10 << 2, trigger),
        (0, reg::CR, TEN | 14 << 2, trigger),
        (0, reg::CR, (TEN | 15 << 2) << 16, trigger),
        (PIN, reg::CR, CEN, "the calibration of a DAC channel without its buffer"),
        (SINFORMAT, reg::CR, TEN | NOISE, wave),
        (DMADOUBLE, reg::CR, TEN | TRIANGLE, wave),
        (0, reg::SWTRGR, 1 << 2, RESERVED),
        (0, reg::SWTRGR, 1, "SWTRIGx without TENx and TSELx for it in DAC_CR"),
        (0, DHR12R1, 1 << 12, RESERVED),
        (0, reg::DHR[0][1], 1, RESERVED),
        (0, DHR12R1, 1 << 16, "DACCxDHRB without DMADOUBLEx in DAC_MCR"),
        (DMADOUBLE, reg::DHRD[0], 1, "the DAC's dual registers with DMADOUBLEx in DAC_MCR"),
        (0, reg::CCR, 1 << 5, RESERVED),
        (0, reg::MCR, 0b11 << 14, RESERVED),
        (0, reg::MCR, 1 << 3, RESERVED),
        (0, reg::SHSR[0], 1 << 10, RESERVED),
        (0, reg::SHHR, 1 << 10, RESERVED),
        (0, reg::SHRR, 1 << 8, RESERVED),
        (0, reg::AUTOCR, 1, RESERVED),
        (0, 0x50, 0, "the register at this offset"),
    ] {
        let mut b = bench();
        b.set(reg::MCR, mcr);
        if register == 0x50 {
            assert!(b.mcu.write(DAC + register, Size::Word, value).is_err());
            continue;
        }
        assert_eq!(b.refused(register, value), expected, "{register:#x}: {value:#x}");
    }
    let mut b = bench();
    b.set(reg::MCR, DMADOUBLE).set(DHR12R1, 1);
    assert_eq!(b.fault(Time::from_us(1)), double);
    let mut b = bench();
    let fault = b.mcu.write(DAC + DHR12R1, Size::Half, 1).unwrap_err();
    assert_eq!(what(fault), "a byte or half-word access to a DAC register");
    let mut b = bench();
    let enabled = b.mcu.read(AHB3ENR, Size::Word).unwrap();
    b.put(AHB3ENR, enabled & !DACEN);
    assert_eq!(b.refused(reg::CR, 0), "the DAC with its clock disabled in RCC_AHB3ENR");
}

/// Section 35.4.8: "TSELx[3:0] bit cannot be changed when the ENx bit is set",
/// section 35.4.11 has the same for MAMPx, and section 35.7.16 for DAC_MCR.
/// Section 35.4.9: "The DAC must be disabled" and "DMAEN bit must be cleared"
/// to change DMADOUBLEx.
#[test]
fn a_channel_that_is_on_keeps_its_settings() {
    for bits in [1 << 2, 1 << 8] {
        let what = "a change of TSELx or MAMPx in DAC_CR while ENx is set";
        assert_eq!(bench().on(0, 0).refused(reg::CR, EN | bits), what);
        assert_eq!(bench().on(0, 0).set(reg::CR, 0).set(reg::CR, bits).get(reg::CR), bits);
    }
    for (bits, cr, what) in [
        (SINFORMAT, EN, "a change of SINFORMATx in DAC_MCR while ENx is set"),
        (DMADOUBLE, EN, "a change of DMADOUBLEx in DAC_MCR with ENx or DMAENx set"),
        (DMADOUBLE, DMAEN, "a change of DMADOUBLEx in DAC_MCR with ENx or DMAENx set"),
        (1 << 14, EN, "a change of HFSEL in DAC_MCR while ENx is set"),
    ] {
        let mut b = bench();
        assert_eq!(b.set(reg::CR, cr).us(8).refused(reg::MCR, bits), what);
    }
}

/// DS14216 rev 5 table 115: VDDA from 1.6 V on. Section 10.4.1 has ASV isolate
/// it.
#[test]
fn a_channel_needs_vdda() {
    let low = "the DAC on with VDDA below 1.6 V";
    let isolated = "the DAC on with VDDA isolated (ASV in PWR_SVMCR clear)";
    for cr in [EN, CEN] {
        let mut b = bench();
        b.put(PWR_SVMCR, 0);
        let result = b.mcu.write(DAC + reg::CR, Size::Word, cr);
        let until = b.mcu.sim.now() + Time::from_us(8);
        assert_eq!(
            what(result.and_then(|()| b.mcu.advance_to(until).map(|_| ())).unwrap_err()),
            isolated
        );
    }
    let mut b = bench();
    b.on(0, 0);
    let result = b.mcu.write(PWR_SVMCR, Size::Word, 0);
    let until = b.mcu.sim.now() + Time::from_us(1);
    assert_eq!(
        what(result.and_then(|()| b.mcu.advance_to(until).map(|_| ())).unwrap_err()),
        isolated
    );
    for (volts, is_low) in [(1.61, false), (1.59, true)] {
        let chip = Standalone::wired(Config::new(device()), |sim, rails, chip| {
            let vdda = sim.net_add("VDDA");
            sim.source_add(vdda, rails.gnd, volts);
            chip.supply("13", vdda)
        });
        let mut b = bench_of(chip.unwrap());
        b.set(reg::CR, EN).set(DHR12R2, 0x800);
        let until = b.mcu.sim.now() + Time::from_us(8);
        let result = b.mcu.advance_to(until);
        assert_eq!(result.is_err(), is_low);
        if is_low {
            assert_eq!(what(result.unwrap_err()), low);
        }
    }
}

/// Section 13.3.14: the pin of an analog function is in analog mode.
#[test]
fn an_output_needs_its_pin_in_analog_mode() {
    let output = |mode| {
        let mut b = bench();
        // PA4 as an input.
        b.or(AHB2ENR1, 1).put(GPIOA, 0xABFF_FFFF & !(0b11 << 8));
        b.set(reg::MCR, mode).set(reg::CR, EN);
        b
    };
    output(0b011).us(8);
    let what = "an output of the DAC on a pin that is not in analog mode";
    for mode in 0b000..0b011 {
        assert_eq!(output(mode).fault(Time::from_us(8)), what);
    }
}

/// The DAC's digital part has no clock then, and its triggers would be lost.
#[test]
fn the_clock_of_a_dac_with_a_trigger_cannot_be_stopped() {
    let mut b = bench();
    b.on(0, 0).set(DHR12R1, 0x800).us(4);
    let enabled = b.mcu.read(AHB3ENR, Size::Word).unwrap();
    b.put(AHB3ENR, enabled & !DACEN).us(4);
    assert_volts(b.pin("PA4"), 1.65);
    b.put(AHB3ENR, enabled).set(reg::CR, EN | TEN);
    let fault = b.mcu.write(AHB3ENR, Size::Word, enabled & !DACEN).unwrap_err();
    assert_eq!(what(fault), "stopping the clock of a DAC with a trigger enabled (TENx)");
}

/// Section 11.8.22: DAC1RST.
#[test]
fn a_reset_by_rcc_switches_the_dac_off() {
    let mut b = bench();
    hsi16_start(&mut b.mcu);
    b.or(CCIPR3, 0b100 << 12);
    b.set(DHR12R1, 0x800).on(0b001, both([TEN, 0]));
    assert_volts(b.pin("PA4"), 1.65);
    b.set(reg::CR, both([EN, BY_TIM6])).put(AHB3RSTR, DACEN).us(1).put(AHB3RSTR, 0).us(1);
    assert_eq!((b.pin("PA4"), b.inside(0)), (None, None));
    assert_eq!([reg::CR, reg::DOR[0], DHR12R1, reg::MCR].map(|at| b.get(at)), [0; 4]);
    let enabled = b.mcu.read(AHB3ENR, Size::Word).unwrap();
    // It uses no kernel clock any more.
    b.put(AHB3ENR, enabled & !DACEN).put(CCIPR3, 0);
}
