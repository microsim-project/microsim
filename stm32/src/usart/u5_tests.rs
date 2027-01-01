//! Tests of the USARTs and the LPUART of the STM32U545, USART2 of the STM32U585
//! and USART6 of the STM32U595, on the whole chip, for what differs from the
//! other series: RM0456 rev 7 chapters 66 and 67.
//!
//! HCLK is the MSIS of 4 MHz. PCLK1 is a half of it, PCLK2 a quarter and PCLK3
//! an eighth.

use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Fault, Lines};

use super::*;
use crate::adc::u5::tests::what;
use crate::rcc::u5::kernels::tests::{hsi16_start, lse_start, select};
use crate::rcc::u5::tests::{chip, of, pass, refusal_of};
use crate::stm32u545::{Config, Param, Standalone};
use crate::{stm32u585, stm32u595};

const RCC: u32 = 0x4602_0C00;
const GPIOA: u32 = 0x4202_0000;

/// An instance and its pins.
struct Instance {
    name: &'static str,
    /// RM0456 rev 7 table 6.
    base: u32,
    /// Its bit in an RCC_APBxENR (sections 11.8.33 to 11.8.36).
    enable: (u32, u32),
    /// RM0456 rev 7 table 186.
    irq: u32,
    /// TX and RX, as the port and the pin, and their alternate function
    /// (DS14216 rev 5 tables 28 and 29, and DS13633 rev 3 table 27).
    tx: (u32, u32),
    rx: (u32, u32),
    af: u32,
    /// The HCLK cycles in one of its PCLK.
    divider: u64,
}

const USART1: Instance = Instance {
    name: "USART1",
    base: 0x4001_3800,
    enable: (0xA4, 14),
    irq: 61,
    tx: (0, 9),
    rx: (0, 10),
    af: 7,
    divider: 4,
};
const USART2: Instance = Instance {
    name: "USART2",
    base: 0x4000_4400,
    enable: (0x9C, 17),
    irq: 62,
    tx: (0, 2),
    rx: (0, 3),
    af: 7,
    divider: 2,
};
const USART3: Instance = Instance {
    name: "USART3",
    base: 0x4000_4800,
    enable: (0x9C, 18),
    irq: 63,
    tx: (2, 10),
    rx: (2, 11),
    af: 7,
    divider: 2,
};
const UART4: Instance = Instance {
    name: "UART4",
    base: 0x4000_4C00,
    enable: (0x9C, 19),
    irq: 64,
    tx: (0, 0),
    rx: (0, 1),
    af: 8,
    divider: 2,
};
const UART5: Instance = Instance {
    name: "UART5",
    base: 0x4000_5000,
    enable: (0x9C, 20),
    irq: 65,
    tx: (2, 12),
    rx: (3, 2),
    af: 8,
    divider: 2,
};
const LPUART1: Instance = Instance {
    name: "LPUART1",
    base: 0x4600_2400,
    enable: (0xA8, 6),
    irq: 66,
    tx: (0, 2),
    rx: (0, 3),
    af: 8,
    divider: 8,
};
const USART6: Instance = Instance {
    name: "USART6",
    base: 0x4000_6400,
    enable: (0x9C, 25),
    irq: 126,
    tx: (2, 9),
    rx: (2, 8),
    af: 7,
    divider: 2,
};
const ALL: [Instance; 7] = [USART1, USART2, USART3, UART4, UART5, LPUART1, USART6];

struct Bench {
    mcu: Standalone,
    instance: Instance,
    tx: NetId,
    /// A sender outside the chip, on RX.
    sender: DriverId,
}

/// The chip with the clock and the pins of `instance` set up, and RX held high.
fn bench(instance: Instance) -> Bench {
    let on = |device| of(Config::new(device).params(Param::Typical).skip_start_up());
    let mut mcu = match instance.name {
        "USART2" => on(stm32u585::device()),
        "USART6" => on(stm32u595::device()),
        _ => chip(),
    };
    let mut set = |addr: u32, mask: u32, value: u32| {
        let old = mcu.read(addr, Size::Word).unwrap();
        mcu.write(addr, Size::Word, old & !mask | value).unwrap();
    };
    // Sections 11.8.7 and 11.8.8: PPRE1 100, PPRE2 101 and PPRE3 110.
    set(RCC + 0x20, 0, 0b100 << 4 | 0b101 << 8);
    set(RCC + 0x24, 0, 0b110 << 4);
    // Ports A to D in RCC_AHB2ENR1.
    set(RCC + 0x8C, 0, 0xF);
    let (register, bit) = instance.enable;
    set(RCC + register, 0, 1 << bit);
    let pads = [instance.tx, instance.rx].map(|(port, pin)| {
        let gpio = GPIOA + port * 0x400;
        set(gpio + 0x20 + pin / 8 * 4, 0xF << (pin % 8 * 4), instance.af << (pin % 8 * 4));
        set(gpio, 0b11 << (2 * pin), 0b10 << (2 * pin));
        format!("P{}{pin}", ["A", "B", "C", "D"][port as usize])
    });
    let [tx, rx] = pads.map(|pad| mcu.pad(&pad).unwrap());
    let outside = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(outside, mcu.rails);
    let sender = mcu.nets_mut().driver_add(rx, outside, Electrical::PLACEHOLDER);
    mcu.drive(sender, Drive::High);
    Bench { mcu, instance, tx, sender }
}

impl Bench {
    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(self.instance.base + offset, Size::Word).unwrap()
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(self.instance.base + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) {
        self.write(offset, value).unwrap();
    }

    /// Whether the instance requests its own vector, and no other is requested.
    fn requested(&self) -> bool {
        let lines = self.mcu.chip.io.interrupts(self.mcu.cycles());
        *lines == Lines::line(self.instance.irq)
    }

    /// Enable the instance with `cr1` at 16 kernel cycles a bit, and give how
    /// long a bit is.
    fn enable(&mut self, cr1: u32) -> Time {
        let brr = if self.instance.name == "LPUART1" { 16 << 8 } else { 16 };
        self.set(reg::BRR, brr);
        self.set(reg::CR1, UE | cr1);
        Time::from_ns(16 * self.instance.divider * 250)
    }

    /// How long TX held each level but the last while `value` was sent, to the
    /// cycle of HCLK.
    fn sends(&mut self, value: u8, bit: Time) -> Vec<(u64, Level)> {
        let start = self.mcu.sim.now();
        self.set(reg::TDR, u32::from(value));
        pass(&mut self.mcu, bit * 25);
        let clock = self.mcu.chip.clock();
        let history = self.mcu.nets().history(self.tx).iter();
        let edges: Vec<_> = history
            .filter(|&&(time, _)| time > start)
            .map(|&(time, level)| (clock.edge_at_or_after(time), level))
            .collect();
        edges.windows(2).map(|pair| (pair[1].0 - pair[0].0, pair[0].1)).collect()
    }
}

/// RM0456 rev 7 sections 11.8.46 to 11.8.48: after reset, PCLK2 is the kernel
/// clock of USART1, PCLK1 that of USART2, USART3, UART4, UART5 and USART6, and
/// PCLK3 that of LPUART1. With oversampling by 16, the baud rate is
/// usart_ker_ck_pres / USARTDIV (section 66.5.8), and the LPUART's is 256 times
/// that (section 67.4.8).
#[test]
fn each_instance_sends_on_the_pclk_of_its_apb() {
    for instance in ALL {
        let cycles = 16 * instance.divider;
        let name = instance.name;
        let mut b = bench(instance);
        let bit = b.enable(TE);
        let (low, high) = ((cycles, Level::Low), (cycles, Level::High));
        // The start bit and 0x55, from bit 0 on.
        let expected = [low, high, low, high, low, high, low, high, low];
        assert_eq!(b.sends(0x55, bit), expected, "{name}");
    }
}

/// RM0456 rev 7 sections 11.8.46 to 11.8.48: 01 selects SYSCLK, 10 the HSI16
/// and 11 the LSE, and for LPUART1 100 MSIK. SYSCLK and MSIK run at 4 MHz.
#[test]
fn each_instance_sends_on_the_kernel_clock_that_rcc_selects() {
    let fields = [0b11, 0b11 << 2, 0b11 << 4, 0b11 << 6, 0b11 << 8].map(|field| (0xE0, field));
    let fields = fields.into_iter().chain([(0xE8, 7), (0xE4, 0b11 << 16)]);
    for (instance, (register, field)) in ALL.into_iter().zip(fields) {
        let clocks = [(0b01, 4_000_000), (0b10, 16_000_000), (0b11, 32_768), (0b100, 4_000_000)];
        let (name, enable) = (instance.name, (instance.enable.0, 1 << instance.enable.1));
        let mut b = bench(instance);
        hsi16_start(&mut b.mcu);
        lse_start(&mut b.mcu);
        for (value, hz) in clocks {
            if value == 0b100 && name != "LPUART1" {
                continue;
            }
            select(&mut b.mcu, enable, register, field, value);
            b.set(reg::CR1, 0);
            b.enable(TE);
            let start = b.mcu.sim.now();
            b.set(reg::TDR, 0x55);
            pass(&mut b.mcu, Time::from_ps(16 * 25 * (1_000_000_000_000 / hz)));
            let history = b.mcu.nets().history(b.tx).iter();
            let edges: Vec<_> = history.filter(|edge| edge.0 > start).map(|edge| edge.0).collect();
            assert_eq!(edges.len(), 10, "{name} {value:b}");
            let bit = 16 * 1_000_000_000_000 / hz;
            for (index, &edge) in edges.iter().enumerate() {
                let off = (edge - edges[0]).as_ps().abs_diff(index as u64 * bit);
                assert!(off < 1000, "{name} {value:b}: bit {index} is {off} ps off");
            }
            b.set(reg::CR1, 0);
        }
    }
}

/// SYSCLK comes from before the AHB prescaler (RM0456 rev 7 figure 38), so HPRE
/// changes HCLK, but not the bits of a USART on SYSCLK, also while it sends.
#[test]
fn a_usart_on_sysclk_does_not_follow_the_ahb_prescaler() {
    let mut b = bench(USART3);
    select(&mut b.mcu, (USART3.enable.0, 1 << USART3.enable.1), 0xE0, 0b11 << 4, 0b01);
    b.enable(TE);
    let start = b.mcu.sim.now();
    b.set(reg::TDR, 0x55);
    pass(&mut b.mcu, Time::from_us(50));
    // RCC_CFGR2's HPRE at 1001, 4.
    let old = b.mcu.read(RCC + 0x20, Size::Word).unwrap();
    b.mcu.write(RCC + 0x20, Size::Word, old | 0b1001).unwrap();
    pass(&mut b.mcu, Time::from_us(50));
    b.set(reg::TDR, 0x55);
    pass(&mut b.mcu, Time::from_us(80));
    let history = b.mcu.nets().history(b.tx).iter();
    let edges: Vec<_> = history.filter(|edge| edge.0 > start).map(|edge| edge.0).collect();
    assert_eq!(edges.len(), 20);
    for frame in edges.chunks(10) {
        for pair in frame.windows(2) {
            assert_eq!(pair[1] - pair[0], Time::from_us(4));
        }
    }
}

/// A reset puts SYSCLK back to 4 MHz (RM0456 rev 7 section 11.4.9), here from
/// 2 MHz with an AHB prescaler, and a USART that is put on it after that runs
/// at 4 MHz.
#[test]
fn after_a_reset_sysclk_runs_a_usart_at_4_mhz() {
    let mut b = bench(USART3);
    for (register, value) in [(0x20, 0b1000), (0x08, 0x5480_0000)] {
        let old = b.mcu.read(RCC + register, Size::Word).unwrap();
        b.mcu.write(RCC + register, Size::Word, old & 0xFFFF | value).unwrap();
        pass(&mut b.mcu, Time::from_us(10));
    }
    b.mcu.reset(Reset::Software).unwrap();
    pass(&mut b.mcu, Time::from_us(1));
    let enable = (USART3.enable.0, 1 << USART3.enable.1);
    select(&mut b.mcu, enable, 0xE0, 0b11 << 4, 0b01);
    b.enable(TE);
    // The idle frame that TE sends.
    pass(&mut b.mcu, Time::from_us(50));
    b.set(reg::TDR, 0x55);
    // The pins are inputs after the reset, so TC tells how long a frame takes:
    // 10 bits of 4 µs.
    let mut took = Time::ZERO;
    let start = b.mcu.sim.now();
    while b.read(reg::ISR) & TC == 0 && took < Time::from_us(100) {
        pass(&mut b.mcu, Time::from_us(1));
        took = b.mcu.sim.now() - start;
    }
    assert!(took >= Time::from_us(38) && took <= Time::from_us(43), "{took:?}");
}

/// On the HSI16, a USART receives with an HCLK that is slower.
#[test]
fn an_instance_receives_on_the_hsi16() {
    let mut b = bench(USART1);
    hsi16_start(&mut b.mcu);
    select(&mut b.mcu, (USART1.enable.0, 1 << USART1.enable.1), 0xE0, 0b11, 0b10);
    b.enable(RE | RXNEIE);
    let start = b.mcu.sim.now() + Time::from_us(1);
    b.mcu.advance_to(start).unwrap();
    for index in 0..10 {
        assert!(!b.requested(), "before bit {index}");
        let high = (0xA3 << 1 | 1 << 9) >> index & 1 != 0;
        b.mcu.drive(b.sender, if high { Drive::High } else { Drive::Low });
        b.mcu.advance_to(start + Time::from_us(index + 1)).unwrap();
    }
    assert!(b.requested());
    assert_eq!(b.read(reg::ISR) & (RXNE | FE | NE | ORE), RXNE);
    assert_eq!(b.read(reg::RDR), 0xA3);
}

/// RM0456 rev 7 table 186: each instance has a vector of its own.
#[test]
fn each_instance_receives_and_requests_its_own_interrupt() {
    for instance in ALL {
        let name = instance.name;
        let mut b = bench(instance);
        let bit = b.enable(RE | RXNEIE);
        pass(&mut b.mcu, bit);
        for index in 0..10 {
            assert!(!b.requested(), "{name} before bit {index}");
            // The start bit, 0xA3 and the stop bit.
            let high = (0xA3 << 1 | 1 << 9) >> index & 1 != 0;
            b.mcu.drive(b.sender, if high { Drive::High } else { Drive::Low });
            pass(&mut b.mcu, bit);
        }
        assert!(b.requested(), "{name}");
        assert_eq!(b.read(reg::ISR) & (RXNE | FE | NE | ORE), RXNE, "{name}");
        assert_eq!(b.read(reg::RDR), 0xA3, "{name}");
    }
}

/// RM0456 rev 7 section 66.8.4: bits 22 to 20 are reserved. Embassy sets the
/// two that are WUS on other chips.
#[test]
fn cr3_ignores_the_bits_of_wus() {
    for instance in ALL {
        let mut b = bench(instance);
        b.set(reg::CR3, EIE | 0b11 << 20);
        assert_eq!(b.read(reg::CR3), EIE);
        assert!(b.write(reg::CR3, 1 << 22).is_err());
    }
}

/// RM0456 rev 7 tables 674 and 686: every instance has the prescaler, those
/// with the basic feature set too. Section 66.8.15: 0b0010 divides by 4.
#[test]
fn every_instance_has_the_prescaler() {
    for instance in ALL {
        let cycles = 4 * 16 * instance.divider;
        let name = instance.name;
        let mut b = bench(instance);
        b.set(reg::PRESC, 0b0010);
        let bit = b.enable(TE) * 4;
        assert_eq!(b.sends(0xFF, bit), [(cycles, Level::Low)], "{name}");
    }
}

/// RM0456 rev 7 sections 66.8.16 and 67.7.14: USART_AUTOCR is 0x8000_0000 after
/// reset.
#[test]
fn the_autonomous_mode_is_refused() {
    for instance in ALL {
        let name = instance.name;
        let mut b = bench(instance);
        assert_eq!(b.read(reg::AUTOCR), 0x8000_0000, "{name}");
        b.set(reg::AUTOCR, 0x8000_0000);
        // TRIGEN.
        let refused = what(b.write(reg::AUTOCR, 0x8000_0000 | 1 << 17).unwrap_err());
        assert_eq!(refused, "the autonomous mode of a USART (USART_AUTOCR)", "{name}");
    }
}

/// RM0456 rev 7 sections 66.8.12 and 67.7.10: there is no WUCF at bit 20.
#[test]
fn icr_has_no_wucf() {
    for (instance, bits) in [(USART1, 0x0002_3BFF), (UART4, 0x0002_3BFF), (LPUART1, 0x0002_025F)] {
        let name = instance.name;
        let mut b = bench(instance);
        b.set(reg::ICR, bits);
        let refused = refusal_of(name, "a reserved bit of USART_ICR");
        assert_eq!(b.write(reg::ICR, 1 << 20), refused);
    }
}

/// ES0587 rev 6 section 2.17.1: the transmitter's bits jitter where the ratio
/// of its kernel clock to the baud rate "is not an integer, and is in the three
/// to four range".
#[test]
fn the_lpuart_refuses_to_send_at_a_fractional_ratio_below_four() {
    let mut b = bench(LPUART1);
    b.set(reg::BRR, 0x369);
    let error = b.write(reg::CR1, UE | TE).unwrap_err().to_string();
    assert!(error.contains("ES0587 rev 6 2.17.1"), "{error}");
}

/// RM0456 rev 7 table 674: each instance has the FIFOs, of 8.
#[test]
fn each_instance_has_the_fifos() {
    for instance in ALL {
        let name = instance.name;
        let mut b = bench(instance);
        let bit = b.enable(0);
        b.set(reg::CR1, 0);
        b.set(reg::CR1, UE | TE | FIFOEN);
        pass(&mut b.mcu, bit * 12);
        for word in 1..=9 {
            assert_eq!(b.read(reg::ISR) & TXE, TXE, "{name}: {word}");
            b.set(reg::TDR, word);
            pass(&mut b.mcu, Time::from_us(1));
        }
        assert_eq!(b.read(reg::ISR) & TXE, 0, "{name}");
    }
}
