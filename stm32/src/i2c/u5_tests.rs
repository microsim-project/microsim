//! Tests of what the STM32U5's I2Cs have of their own, on a whole STM32U545
//! whose core sleeps while the test reads and writes registers, as a debugger
//! would. A PCF8574 at address 0x20 is on the bus.
//!
//! HCLK and the PCLKs run at 4 MHz, as after a reset. [`TIMING`] gives tPRESC
//! = 1 cycle, tSCLL = 20 cycles and tSCLH = 16 cycles, and the model's tSYNC is
//! 3 cycles: SCL is low for 23 cycles, 5.75 µs.

use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::testing::{expander, port};
use super::*;
use crate::dma::u5 as dma;
use crate::dma::u5::reg as dma_reg;
use crate::rcc::u5::kernels::tests::{hsi16_start, select};
use crate::stm32u545::{Config, Standalone, device};
use crate::stm32u595;

mod autonomous;

/// PRESC 0, SCLDEL 4, SDADEL 2, SCLH 15, SCLL 19.
const TIMING: u32 = 0x0042_0F13;
/// The PCF8574's address in SADD[7:1].
const PCF8574: u32 = 0x20 << 1;

const RCC: u32 = 0x4602_0C00;
/// RCC_CFGR2 with PPRE1, RCC_CFGR3 with PPRE3, and the enables (RM0456 rev 7
/// sections 11.8.7, 11.8.8 and 11.8.30 to 11.8.36).
const CFGR2: u32 = RCC + 0x20;
const CFGR3: u32 = RCC + 0x24;
const AHB1ENR: u32 = RCC + 0x88;
const AHB2ENR1: u32 = RCC + 0x8C;
const AHB3ENR: u32 = RCC + 0x94;
const APB1ENR1: u32 = RCC + 0x9C;
const APB1ENR2: u32 = RCC + 0xA0;
const APB3ENR: u32 = RCC + 0xA8;
const GPIOB: u32 = 0x4202_0400;
const GPIOC: u32 = 0x4202_0800;
const GPIOD: u32 = 0x4202_0C00;
const GPIOF: u32 = 0x4202_1400;

/// An I2C: the chip it is tested on, its base (table 6), its enable, the port
/// and the pins of SCL and SDA, their AF (DS14216 rev 5 table 28, and DS13633
/// rev 3 table 27 for I2C5 and I2C6), and I2C_EV's interrupt (RM0456 rev 7
/// table 186).
struct Instance {
    device: fn() -> &'static Description,
    base: u32,
    enable: (u32, u32),
    port: (u32, char),
    pin: u32,
    sda: u32,
    af: u32,
    irq: u32,
}

const I2C1: Instance = Instance {
    device,
    base: 0x4000_5400,
    enable: (APB1ENR1, 1 << 21),
    port: (GPIOB, 'B'),
    pin: 6,
    sda: 7,
    af: 4,
    irq: 55,
};
const I2C2: Instance = Instance {
    device,
    base: 0x4000_5800,
    enable: (APB1ENR1, 1 << 22),
    port: (GPIOB, 'B'),
    pin: 13,
    sda: 14,
    af: 4,
    irq: 57,
};
const I2C3: Instance = Instance {
    device,
    base: 0x4600_2800,
    enable: (APB3ENR, 1 << 7),
    port: (GPIOC, 'C'),
    pin: 0,
    sda: 1,
    af: 4,
    irq: 88,
};
const I2C4: Instance = Instance {
    device,
    base: 0x4000_8400,
    enable: (APB1ENR2, 1 << 1),
    port: (GPIOB, 'B'),
    pin: 6,
    sda: 7,
    af: 5,
    irq: 101,
};
const I2C5: Instance = Instance {
    device: stm32u595::device,
    base: 0x4000_9800,
    enable: (APB1ENR2, 1 << 6),
    port: (GPIOD, 'D'),
    pin: 1,
    sda: 0,
    af: 4,
    irq: 128,
};
const I2C6: Instance = Instance {
    device: stm32u595::device,
    base: 0x4000_9C00,
    enable: (APB1ENR2, 1 << 7),
    port: (GPIOF, 'F'),
    pin: 1,
    sda: 0,
    af: 2,
    irq: 130,
};
const ALL: [Instance; 6] = [I2C1, I2C2, I2C3, I2C4, I2C5, I2C6];

struct Bench {
    mcu: Standalone,
    base: u32,
    irq: u32,
    scl: NetId,
    p: [NetId; 8],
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

/// The board running `firmware`, with the expander on the pins of `i2c`.
fn board(firmware: &[u8], i2c: &Instance) -> Bench {
    board_on((i2c.device)(), firmware, i2c)
}

fn board_on(device: &'static Description, firmware: &[u8], i2c: &Instance) -> Bench {
    let config = Config::new(device).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(firmware, EM_ARM).unwrap()).unwrap();
    let pad = |pin: u32| mcu.pad(&format!("P{}{pin}", i2c.port.1)).unwrap();
    let (scl, sda) = (pad(i2c.pin), pad(i2c.sda));
    let p = expander(&mut mcu.sim, mcu.rails, scl, sda);
    Bench { mcu, base: i2c.base, irq: i2c.irq, scl, p }
}

/// The board asleep, with `i2c` clocked, on its pins and with its timing.
fn bench(i2c: &Instance) -> Bench {
    bench_on((i2c.device)(), i2c)
}

fn bench_on(device: &'static Description, i2c: &Instance) -> Bench {
    let mut b = board_on(device, SLEEP, i2c);
    b.at(100);
    b.or(AHB2ENR1, 0b110 | 1 << (i2c.port.0 >> 10 & 0xF)).or(i2c.enable.0, i2c.enable.1);
    let (gpio, _) = i2c.port;
    for pin in [i2c.pin, i2c.sda] {
        let (moder, afr) = (gpio, gpio + 0x20 + 4 * (pin / 8));
        b.or(gpio + 0x04, 1 << pin); // OTYPER
        b.or(afr, i2c.af << (4 * (pin % 8)));
        let value = b.peek(moder) & !(0b11 << (2 * pin)) | 0b10 << (2 * pin);
        b.poke(moder, value);
    }
    b.set(reg::TIMINGR, TIMING);
    b
}

impl Bench {
    fn poke(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn peek(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    fn or(&mut self, addr: u32, bits: u32) -> &mut Self {
        let value = self.peek(addr);
        self.poke(addr, value | bits)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.poke(self.base + offset, value)
    }

    fn get(&mut self, offset: u32) -> u32 {
        self.peek(self.base + offset)
    }

    /// What the model refuses in writing `value` to the register at `addr`.
    fn refused(&mut self, addr: u32, value: u32) -> String {
        match self.mcu.write(addr, Size::Word, value).unwrap_err() {
            Fault::Component {
                fault:
                    ComponentFault::Peripheral { fault: PeripheralFault::Unmodelled { what }, .. },
                ..
            } => what.into(),
            fault => panic!("{fault:?}"),
        }
    }

    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        self
    }

    fn wait(&mut self, cycles: u64) -> &mut Self {
        self.at(self.mcu.cycles() + cycles)
    }

    /// Run until a bit of `flags` is set in I2C_ISR.
    #[track_caller]
    fn until(&mut self, flags: u32) {
        for _ in 0..100_000 {
            if self.get(reg::ISR) & flags != 0 {
                return;
            }
            self.wait(1);
        }
        panic!("I2C_ISR is {:#x}, without {flags:#x}", self.get(reg::ISR));
    }

    fn requested(&self) -> bool {
        self.mcu.chip.io.interrupts(self.mcu.cycles()).contains(self.irq)
    }

    fn clean(&self) {
        assert!(self.mcu.sim.findings().is_empty(), "{:?}", self.mcu.sim.findings());
    }
}

/// Each I2C writes to the expander and reads it back, and requests its I2C_EV
/// interrupt.
///
/// RM0456 rev 7 section 65.4.9, and table 186 for the vectors.
#[test]
fn each_i2c_writes_and_reads_the_expander() {
    for i2c in ALL {
        let mut b = bench(&i2c);
        b.set(reg::CR1, PE | TXIE | STOPIE | RXIE);
        b.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
        b.until(TXIS);
        assert!(!b.requested(), "from the next cycle");
        b.wait(1);
        assert!(b.requested(), "IRQ{}", i2c.irq);
        b.set(reg::TXDR, 0x5A).until(STOPF);
        b.set(reg::ICR, STOPCF).wait(100);
        assert!(!b.requested());
        assert_eq!(port(b.mcu.nets(), &b.p), 0x5A);
        b.set(reg::CR2, PCF8574 | RD_WRN | 1 << 16 | AUTOEND | START).until(RXNE);
        assert_eq!(b.get(reg::RXDR), 0x5A);
        b.until(STOPF);
        b.clean();
    }
}

/// I2CCLK is the PCLK of the APB that the I2C is on.
///
/// RM0456 rev 7 sections 11.8.46 and 11.8.48: "00: PCLK1 selected", and for
/// I2C3 "00: PCLK3 selected". Sections 11.8.7 and 11.8.8: PPRE1 divides APB1's
/// clock and PPRE3 APB3's.
#[test]
fn each_i2c_runs_on_its_own_pclk() {
    for (i2c, ppre, divider) in
        [(I2C1, CFGR3, 1), (I2C1, CFGR2, 2), (I2C3, CFGR2, 1), (I2C3, CFGR3, 2)]
    {
        let mut b = bench(&i2c);
        b.or(ppre, 0b100 << 4).set(reg::CR1, PE);
        let start = b.mcu.cycles();
        b.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START).until(TXIS);
        let clock = b.mcu.chip.clock();
        let history = b.mcu.nets().history(b.scl).iter();
        let edges = history.map(|&(time, _)| clock.edge_at_or_after(time));
        let edges: Vec<u64> = edges.filter(|&cycle| cycle > start).take(3).collect();
        assert_eq!(edges[1] - edges[0], 23 * divider, "low");
        assert_eq!(edges[2] - edges[1], 19 * divider, "high");
    }
}

/// RM0456 rev 7 sections 11.8.46 to 11.8.48: 01 selects SYSCLK, 10 the HSI16
/// and 11 MSIK, here at 2 MHz, whatever the prescaler of the APB.
///
/// With PRESC at 4, SCL is low for 20 times 5 cycles and high for 16 times 5,
/// and 3 cycles more each.
#[test]
fn each_i2c_runs_on_the_kernel_clock_that_rcc_selects() {
    let fields = [(0xE0, 10), (0xE0, 12), (0xE8, 6), (0xE0, 14), (0xE4, 24), (0xE4, 26)];
    for (i2c, (register, shift)) in ALL.into_iter().zip(fields) {
        let field = 0b11 << shift;
        for (value, presc, ns) in [(0b01, 0, 250.0), (0b10, 4, 62.5), (0b11, 0, 500.0)] {
            let mut b = bench(&i2c);
            // RCC_ICSCR1, with MSIK in range 5, 2 MHz.
            b.poke(RCC + 0x08, 0x4580_0000);
            hsi16_start(&mut b.mcu);
            b.or(CFGR2, 0b100 << 4).or(CFGR3, 0b100 << 4);
            select(&mut b.mcu, (i2c.enable.0 - RCC, i2c.enable.1), register, field, value);
            b.set(reg::TIMINGR, TIMING | presc << 28).set(reg::CR1, PE);
            let start = b.mcu.sim.now();
            b.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START).until(TXIS);
            let history = b.mcu.nets().history(b.scl).iter();
            let edges: Vec<_> = history.map(|edge| edge.0).filter(|&time| time > start).collect();
            for (index, cycles) in [20, 16].into_iter().enumerate() {
                let cycles = f64::from(cycles * (presc + 1) + 3);
                let took = (edges[index + 1] - edges[index]).as_ps() as f64 / 1000.0;
                assert!((took - cycles * ns).abs() < 1.0, "{value:b}: {took} ns");
            }
            b.set(reg::TXDR, 0x5A).until(STOPF);
            assert_eq!(port(b.mcu.nets(), &b.p), 0x5A);
            b.clean();
        }
    }
}

/// RM0456 rev 7 sections 65.9.1 and 65.9.12.
#[test]
fn reserved_bits_are_refused() {
    let mut b = bench(&I2C1);
    let (cr1, autocr) = (I2C1.base + reg::CR1, I2C1.base + reg::AUTOCR);
    for (addr, value, what) in [
        (cr1, 1 << 13, "a reserved bit of I2C_CR1"),
        (cr1, 1 << 25, "a reserved bit of I2C_CR1"),
        (autocr, 1 << 22, "a reserved bit of I2C_AUTOCR"),
    ] {
        assert_eq!(b.refused(addr, value), what);
    }
}

/// A START with ERRIE set is a finding.
///
/// ES0587 rev 6 section 2.15.2: "a bus error can be detected spuriously, with
/// the consequence of setting the BERR flag of the I2C_SR register and
/// generating bus error interrupt if such interrupt is enabled".
#[test]
fn a_start_with_errie_is_a_finding() {
    let mut b = bench(&I2C1);
    b.set(reg::CR1, PE | ERRIE).set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
    match b.mcu.advance_to(b.mcu.time_of_cycle(1000)).unwrap_err() {
        Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. } => {
            assert_eq!(kind, FindingKind::Erratum);
            assert!(by.contains("ES0587 rev 6 section 2.15.2"), "{by}");
        }
        fault => panic!("{fault:?}"),
    }
}

/// A reset by RCC ends a transfer, releases the bus and lets go of the
/// prescaler.
///
/// RM0456 rev 7 section 11.8.21: I2C1RST in RCC_APB1RSTR1.
#[test]
fn a_reset_by_rcc_ends_a_transfer() {
    let mut b = bench(&I2C1);
    b.set(reg::CR1, PE).set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START).until(TXIS);
    assert_eq!(b.mcu.nets().level(b.scl), Level::Low);
    let held = "changing the APB prescaler while a peripheral counts PCLK cycles";
    assert_eq!(b.refused(CFGR2, 0b100 << 4), held);
    // The PCF8574 minds an SCL that is low for less than its tLOW.
    b.wait(30);
    let rstr = APB1ENR1 - 0x28;
    b.poke(rstr, 1 << 21).poke(rstr, 0).poke(CFGR2, 0b100 << 4);
    assert_eq!((b.get(reg::CR1), b.get(reg::ISR), b.get(reg::TIMINGR)), (0, TXE, 0));
    assert_eq!(b.mcu.nets().level(b.scl), Level::High);
}

// ---- DMA ----

const GPDMA1: u32 = 0x4002_0000;
const LPDMA1: u32 = 0x4602_5000;

/// The DMAs feed and empty the I2Cs.
///
/// RM0456 rev 7 sections 65.7.1 and 65.7.2. Table 137: 12 to 23 are the
/// requests for reception, for transmission and for control events of I2C1 to
/// I2C4, and 115 to 120 those of I2C5 and I2C6. Table 148: 4 is i2c3_rx_dma and
/// 5 i2c3_tx_dma.
#[test]
fn the_dmas_serve_the_i2cs() {
    // SRAM1, and SRAM4 for the LPDMA.
    let cases = [
        (I2C1, GPDMA1, 12, 0x2000_1000),
        (I2C2, GPDMA1, 15, 0x2000_1000),
        (I2C3, GPDMA1, 18, 0x2000_1000),
        (I2C4, GPDMA1, 21, 0x2000_1000),
        (I2C5, GPDMA1, 115, 0x2000_1000),
        (I2C6, GPDMA1, 118, 0x2000_1000),
        (I2C3, LPDMA1, 4, 0x2800_0000),
    ];
    for (i2c, base, rx, memory) in cases {
        let mut b = bench(&i2c);
        b.or(AHB1ENR, 1 << 0).or(AHB3ENR, 1 << 9);
        // PCF8574 rev 5 figure 11: each byte goes to the pins, so the last
        // stays.
        b.poke(memory, 0x00C3_A511).set(reg::CR1, PE | TXDMAEN | RXDMAEN);
        let txdr = i2c.base + reg::TXDR;
        b.channel(
            base,
            dma::SINC,
            (rx + 1) | if base == GPDMA1 { dma::DREQ } else { 0 },
            memory,
            txdr,
        );
        b.set(reg::CR2, PCF8574 | 3 << 16 | AUTOEND | START).until(STOPF);
        b.set(reg::ICR, STOPCF).wait(100);
        assert_eq!(port(b.mcu.nets(), &b.p), 0xC3, "request {}", rx + 1);
        b.poke(base + dma_reg::FCR, dma::TCF);
        b.channel(base, dma::DINC, rx, i2c.base + reg::RXDR, memory + 0x100);
        b.set(reg::CR2, PCF8574 | RD_WRN | 3 << 16 | AUTOEND | START).until(STOPF);
        assert_eq!(b.peek(memory + 0x100) & 0xFF_FFFF, 0xC3_C3C3, "request {rx}");
        b.clean();
    }
}

impl Bench {
    /// Have the channel whose registers are at `base` move three bytes.
    fn channel(&mut self, base: u32, tr1: u32, tr2: u32, from: u32, to: u32) {
        self.poke(base + dma_reg::TR1, tr1).poke(base + dma_reg::TR2, tr2);
        self.poke(base + dma_reg::SAR, from).poke(base + dma_reg::DAR, to);
        self.poke(base + dma_reg::BR1, 3).poke(base + dma_reg::CR, dma::EN);
    }
}

// ---- firmware ----

/// Firmware writes a byte to the expander through I2C1 and reads it back.
///
/// PCF8574 rev 5 sections 8.1 and 8.3.
#[test]
fn firmware_writes_and_reads_the_expander() {
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x46020C80 @ RCC
            ldr r1, [r0, #0x0C]
            movs r2, #2
            orrs r1, r2
            str r1, [r0, #0x0C] @ AHB2ENR1: GPIOB
            ldr r1, =0x00200000
            str r1, [r0, #0x1C] @ APB1ENR1: I2C1
            ldr r0, =0x42020400 @ GPIOB
            movs r1, #0xC0
            str r1, [r0, #0x04] @ OTYPER: PB6 and PB7 open-drain
            ldr r1, =0x44000000
            str r1, [r0, #0x20] @ AFRL: AF4
            ldr r1, [r0]        @ MODER: alternate
            ldr r2, =0x5000
            bics r1, r2
            str r1, [r0]
            ldr r0, =0x40005400 @ I2C1
            ldr r1, =0x00420F13
            str r1, [r0, #0x10] @ TIMINGR
            movs r1, #1
            str r1, [r0]        @ CR1: PE
            movs r1, #0xA5
            str r1, [r0, #0x28] @ TXDR
            ldr r1, =0x02012040 @ CR2: AUTOEND, NBYTES 1, START, 0x20
            str r1, [r0, #4]
            movs r2, #0x20      @ STOPF
        1:
            ldr r1, [r0, #0x18]
            tst r1, r2
            beq 1b
            str r2, [r0, #0x1C] @ ICR: STOPCF
            ldr r1, =0x02012440 @ CR2: the same with RD_WRN
            str r1, [r0, #4]
        2:
            ldr r1, [r0, #0x18]
            tst r1, r2
            beq 2b
            ldr r1, [r0, #0x24] @ RXDR
            ldr r2, =0x20000800
            str r1, [r2]
        3:
            wfi
            b 3b
        "
    );
    let mut b = board(elf, &I2C1);
    assert_eq!(b.mcu.advance_to(Time::from_ms(2)), Ok(Stop::Deadline));
    b.clean();
    assert_eq!(port(b.mcu.nets(), &b.p), 0xA5);
    assert_eq!(b.peek(0x2000_0800), 0xA5);
}
