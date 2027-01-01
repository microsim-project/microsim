//! Tests of the I2Cs at work in Stop mode: RM0456 rev 7 sections 11.4.24 and
//! 65.4.16.

use std::sync::{Arc, Mutex};

use microsim_core::ComponentId;

use super::dma::{GPDMA1, LPDMA1, SRAM1, SRAM4};
use super::serial::{Clock, HSI16_START_UP};
use super::*;
use crate::dma::u5::{DINC, DREQ, SINC};
use crate::i2c::{
    ADDR, ADDRACLR, ADDRCF, ADDRIE, AUTOEND, BUSY, DNF, NACKF, PE, RXDMAEN, RXIE, START, STOPF,
    STOPFACLR, STOPIE, TCDMAEN, TRIGEN, TXDMAEN, WUPEN, reg as i2c,
};

/// RM0456 rev 7 table 6.
const I2C1: u32 = 0x4000_5400;
const I2C3: u32 = 0x4600_2800;
const GPIOB: u32 = 0x4202_0400;
const GPIOC: u32 = 0x4202_0800;
/// I2C1_EV's and I2C3_EV's vectors, 55 and 88, table 186.
const I2C1_IRQ: u32 = 1 << (55 - 32);
const I2C3_IRQ: u32 = 1 << (88 - 64);
/// RCC_SRDAMR's I2C3AMEN, section 11.8.45.
const I2C3AMEN: u32 = 1 << 7;
/// OA1EN in I2C_OAR1, and the own address.
const OA1EN: u32 = 1 << 15;
const OWN: u8 = 0x42;
/// I2C_CR2 for a write of a byte to that address.
const WRITE: u32 = (OWN as u32) << 1 | 1 << 16 | AUTOEND;
/// SCL of the bench's controller is high and low for this long, or more.
const HALF: Time = Time::from_us(5);

/// What the controller on the bench does.
#[derive(Clone, Copy)]
enum Step {
    /// A START, or a repeated one.
    Start,
    /// Send a byte, and note SDA in the ninth clock.
    Write(u8),
    /// Take a byte, note it, and answer it with an ACK or a NACK.
    Read(bool),
    Stop,
    /// A START, or a repeated one, and SCL low for 500 ns only.
    Quick,
    Wait(Time),
}

struct Bus {
    b: Bench,
    base: u32,
    part: ComponentId,
    scl: DriverId,
    sda: DriverId,
    pads: [&'static str; 2],
    /// What the controller noted: 0 for an ACK, 1 for a NACK, and bytes.
    noted: Arc<Mutex<Vec<u8>>>,
}

/// I2C1 on PB6 and PB7, or I2C3 with `smart_run` on PC0 and PC1, on `clock`,
/// with pull-ups and another controller on the bus.
fn bus(smart_run: bool, clock: Clock) -> Bus {
    let mut b = bench();
    // 400 kHz and more: tSCLL and tSCLH in periods of the HSI16 or MSIK.
    let (on, sel, timingr) = match clock {
        Clock::Hsi16 => (HSION, 0b10, 0x0042_0F13),
        Clock::Msik => (MSIKON, 0b11, 0x0010_0409),
        Clock::Lse => unreachable!("no I2C runs from the LSE"),
    };
    b.modify(RCC + rcc::CR, 0, on).after(Time::from_us(50)).modify(RCC + AHB2ENR1, 0, 0b110);
    let (base, gpio, pin, pads) = if smart_run {
        b.modify(RCC + rcc::CCIPR3, 0, sel << 6).modify(RCC + APB3ENR, 0, 1 << 7);
        b.modify(RCC + rcc::SRDAMR, 0, I2C3AMEN).set(ISER2, I2C3_IRQ);
        (I2C3, GPIOC, 0, ["PC0", "PC1"])
    } else {
        b.modify(RCC + rcc::CCIPR1, 0, sel << 10).modify(RCC + APB1ENR1, 0, 1 << 21);
        b.set(ISER1, I2C1_IRQ);
        (I2C1, GPIOB, 6, ["PB6", "PB7"])
    };
    let part = b.mcu.sim.component_add("controller", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let [scl, sda] = pads.map(|pad| {
        let net = b.mcu.pad(pad).unwrap();
        let pull_up = b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
        b.mcu.drive(pull_up, Drive::PullUp);
        b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER)
    });
    for pin in [pin, pin + 1] {
        b.modify(gpio + 0x04, 0, 1 << pin).modify(gpio + 0x20, 0xF << (4 * pin), 4 << (4 * pin));
        b.modify(gpio, 0b11 << (2 * pin), 0b10 << (2 * pin));
    }
    let after = if clock == Clock::Hsi16 { STOPKERWUCK } else { 0 };
    b.set(base + i2c::TIMINGR, timingr).modify(RCC + rcc::CFGR1, 0, after);
    Bus { b, base, part, scl, sda, pads, noted: Arc::default() }
}

impl Bus {
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.b.set(self.base + offset, value);
        self
    }

    fn get(&mut self, offset: u32) -> u32 {
        self.b.read(self.base + offset)
    }

    /// Set PE and WUPEN with `cr1`, and answer to [`OWN`].
    fn target(&mut self, cr1: u32) -> &mut Self {
        self.set(i2c::OAR1, OA1EN | u32::from(OWN) << 1).set(i2c::CR1, PE | WUPEN | cr1)
    }

    /// Have the controller outside do `steps` from now on.
    fn steps<const N: usize>(&mut self, steps: [Step; N]) {
        let (scl, sda, noted) = (self.scl, self.sda, self.noted.clone());
        let nets = self.pads.map(|pad| self.b.mcu.pad(pad).unwrap());
        self.b.mcu.sim.build(self.part).spawn(move |cx| async move {
            let line =
                |driver, high| cx.drive(driver, if high { Drive::HighZ } else { Drive::Low });
            let clock = async |bit: bool| {
                line(sda, bit);
                cx.delay(HALF).await;
                line(scl, true);
                cx.delay(Time::from_ns(100)).await;
                while cx.level(nets[0]) != Level::High {
                    cx.changed(nets[0]).await;
                }
                cx.delay(HALF).await;
                let read = cx.level(nets[1]) == Level::High;
                line(scl, false);
                cx.delay(Time::from_ns(500)).await;
                read
            };
            for step in steps {
                match step {
                    Step::Start => {
                        line(sda, true);
                        cx.delay(HALF).await;
                        line(scl, true);
                        cx.delay(HALF).await;
                        line(sda, false);
                        cx.delay(Time::from_ns(600)).await;
                        line(scl, false);
                        cx.delay(Time::from_ns(500)).await;
                    }
                    Step::Quick => {
                        line(sda, true);
                        cx.delay(HALF).await;
                        line(scl, true);
                        cx.delay(HALF).await;
                        line(sda, false);
                        cx.delay(Time::from_ns(300)).await;
                        line(scl, false);
                        cx.delay(Time::from_ns(500)).await;
                        line(scl, true);
                    }
                    Step::Write(byte) => {
                        for index in (0..8).rev() {
                            clock(byte >> index & 1 != 0).await;
                        }
                        let nack = clock(true).await;
                        noted.lock().unwrap().push(nack.into());
                    }
                    Step::Read(ack) => {
                        let mut byte = 0;
                        for _ in 0..8 {
                            byte = byte << 1 | u8::from(clock(true).await);
                        }
                        clock(!ack).await;
                        noted.lock().unwrap().push(byte);
                    }
                    Step::Stop => {
                        line(sda, false);
                        cx.delay(HALF).await;
                        line(scl, true);
                        cx.delay(HALF).await;
                        line(sda, true);
                        cx.delay(HALF).await;
                    }
                    Step::Wait(time) => cx.delay(time).await,
                }
            }
        });
    }

    fn noted(&self) -> Vec<u8> {
        self.noted.lock().unwrap().clone()
    }

    /// The changes of SCL since `from`.
    fn scl(&self, from: Time) -> Vec<(Time, Level)> {
        let history = self.b.mcu.nets().history(self.b.mcu.pad(self.pads[0]).unwrap());
        history.iter().copied().filter(|&(at, _)| at >= from).collect()
    }

    /// Whether the HSI16 runs.
    fn is_clocked(&mut self) -> bool {
        self.b.read(RCC + rcc::CR) & HSIRDY != 0
    }
}

/// The address byte of a write to `address`, and of a read.
const fn write_to(address: u8) -> Step {
    Step::Write(address << 1)
}

const fn read_from(address: u8) -> Step {
    Step::Write(address << 1 | 1)
}

/// The own address wakes the chip, which holds SCL low meanwhile, and the
/// transfer goes on after it.
///
/// RM0456 rev 7 section 65.4.16: "If an interrupt is generated, the device
/// wakes up from Stop mode." Table 653 has I2C1 in Stop 0 and Stop 1, and I2C3
/// in Stop 2 too.
#[test]
fn its_address_wakes_the_chip() {
    for (smart_run, clock, lpms) in [
        (false, Clock::Hsi16, 0),
        (false, Clock::Msik, 1),
        (true, Clock::Hsi16, 2),
        (true, Clock::Msik, 2),
    ] {
        let mut s = bus(smart_run, clock);
        s.target(ADDRIE).b.stop(lpms);
        s.steps([Step::Start, write_to(OWN), Step::Write(0xA5), Step::Stop]);
        s.b.after(Time::from_us(50));
        assert!(s.b.stopped(), "{clock:?} at {lpms}");
        s.b.after(Time::from_us(150));
        assert!(!s.b.stopped(), "{clock:?} at {lpms}");
        assert_eq!(s.get(i2c::ISR) & ADDR, ADDR);
        assert_eq!(s.b.level(s.pads[0]), Level::Low);
        s.set(i2c::ICR, ADDRCF).b.after(Time::from_us(200));
        assert_eq!(s.get(i2c::RXDR), 0xA5);
        assert_eq!(s.get(i2c::ISR) & (STOPF | BUSY), STOPF);
        assert_eq!(s.noted(), [0, 0]);
        assert!(s.b.mcu.sim.findings().is_empty());
    }
}

/// The clock starts with the START, and SCL is low until it runs. It stops
/// after an address that is not the I2C's, and starts again with a repeated
/// START.
///
/// RM0456 rev 7 section 65.4.16: "If the target is not addressed, the kernel
/// clock request is released after the address phase." RM0444 rev 6 section
/// 32.4.16, on the same peripheral, has the stretch: "Upon detecting START
/// condition, the I2C interface starts the HSI16 oscillator and stretches SCL
/// low until the oscillator wakes up."
#[test]
fn the_kernel_clock_runs_for_the_address_only() {
    let mut s = bus(false, Clock::Hsi16);
    s.target(ADDRIE).b.stop(1);
    let pause = Step::Wait(Time::from_us(100));
    let from = s.b.mcu.sim.now();
    // The bits of the first address are a START and nine clocks, of 10.6 µs.
    s.steps([
        Step::Start,
        write_to(0x13),
        Step::Write(0x84),
        pause,
        Step::Start,
        write_to(0x14),
        Step::Stop,
        pause,
        Step::Start,
        write_to(OWN),
    ]);
    assert!(!s.is_clocked());
    s.b.after(Time::from_us(50));
    assert!(s.is_clocked());
    s.b.after(Time::from_us(70));
    assert!(!s.is_clocked(), "after the address");
    // The controller waits for 100 µs with SCL low.
    s.b.after(Time::from_us(190));
    assert!(!s.is_clocked());
    s.b.after(Time::from_us(50));
    assert!(s.is_clocked(), "after the repeated START");
    s.b.after(Time::from_us(110));
    assert!(!s.is_clocked(), "after the STOP");
    assert!(s.b.stopped());
    s.b.after(Time::from_us(200));
    assert!(!s.b.stopped());
    assert_eq!(s.get(i2c::ISR) & ADDR, ADDR);
    assert_eq!(s.noted(), [1, 1, 1]);
    assert!(s.scl(from).len() > 30);
}

/// SCL stays low until the clock runs, for a controller that would have it high
/// before.
///
/// RM0444 rev 6 section 32.4.16, as above.
#[test]
fn scl_is_low_until_the_kernel_clock_runs() {
    let clocks = |s: &Bus, from| {
        let scl = s.scl(from);
        let &[.., (fell, Level::Low), (rose, Level::High)] = &scl[..] else { panic!("{scl:?}") };
        rose - fell
    };
    // The START is 300 ns before that SCL is low.
    let start_up = HSI16_START_UP - Time::from_ns(300);
    let mut s = bus(false, Clock::Hsi16);
    s.target(ADDRIE).b.stop(1);
    let from = s.b.mcu.sim.now();
    s.steps([Step::Quick]);
    s.b.after(Time::from_us(50));
    let took = clocks(&s, from);
    assert!(start_up <= took && took < start_up + Time::from_ns(300), "{took:?}");

    // A repeated START after the address of another.
    let mut s = bus(false, Clock::Hsi16);
    s.target(ADDRIE).b.stop(1);
    s.steps([Step::Start, write_to(0x13), Step::Quick]);
    s.b.after(Time::from_us(200));
    let took = clocks(&s, from);
    assert!(start_up <= took && took < start_up + Time::from_ns(300), "{took:?}");

    // In Run mode, and without its clock in RCC, the I2C holds nothing.
    for gated in [false, true] {
        let mut s = bus(false, Clock::Hsi16);
        s.target(ADDRIE);
        if gated {
            s.b.modify(RCC + APB1ENR1, 1 << 21, 0);
        }
        let from = s.b.mcu.sim.now();
        s.steps([Step::Quick]);
        s.b.after(Time::from_us(50));
        assert_eq!(clocks(&s, from), Time::from_ns(500), "{gated}");
    }
}

/// A target and a DMA take a block and send one, with neither ADDR nor STOPF to
/// serve, while the core sleeps until the DMA's interrupt.
///
/// RM0456 rev 7 section 65.4.16: "To optimize the functionality in target mode
/// by using only DMA transfers, it is possible to set the ADDRACLR and
/// STOPFACLR bits".
#[test]
fn a_target_and_a_dma_move_blocks_in_stop_mode() {
    // Tables 137 and 148 have the requests.
    let cases = [(false, GPDMA1, SRAM1, [12, 13 | DREQ], 1), (true, LPDMA1, SRAM4, [4, 5], 2)];
    for (smart_run, base, sram, [rx, tx], lpms) in cases {
        let mut s = bus(smart_run, Clock::Hsi16);
        let (rxdr, txdr) = (s.base + i2c::RXDR, s.base + i2c::TXDR);
        s.b.dmas().channel(base, [rxdr, sram, 3], DINC, rx);
        s.target(ADDRACLR | STOPFACLR | RXDMAEN).b.stop(lpms);
        s.steps([
            Step::Start,
            write_to(OWN),
            Step::Write(0x12),
            Step::Write(0x34),
            Step::Write(0x56),
            Step::Stop,
        ]);
        s.b.after(Time::from_us(350));
        assert!(s.b.stopped());
        s.b.after(Time::from_us(200));
        assert!(!s.b.stopped());
        assert_eq!(s.b.bytes(sram, 3), [0x12, 0x34, 0x56]);
        assert_eq!(s.noted(), [0; 4]);

        let mut s = bus(smart_run, Clock::Hsi16);
        s.b.dmas().set(sram, 0x0033_CCA5).channel(base, [sram, txdr, 3], SINC, tx);
        s.target(ADDRACLR | STOPFACLR | TXDMAEN).b.stop(lpms);
        s.steps([
            Step::Start,
            read_from(OWN),
            Step::Read(true),
            Step::Read(true),
            Step::Read(false),
            Step::Stop,
        ]);
        s.b.after(Time::from_us(600));
        assert!(!s.b.stopped());
        assert_eq!(s.noted(), [0, 0xA5, 0xCC, 0x33]);
    }
}

/// A trigger launches a transfer, on a clock that runs until its STOP. STOPF
/// wakes the chip, or it sleeps on.
///
/// RM0456 rev 7 section 65.4.16: the trigger "generates a kernel clock request
/// to allow the transfer, and launches a START condition", and "The kernel
/// clock is requested until the STOP condition occurs."
#[test]
fn a_trigger_launches_a_transfer_in_stop_mode() {
    for (smart_run, lpms, stopie) in [(false, 1, STOPIE), (true, 2, STOPIE), (true, 2, 0)] {
        let mut s = bus(smart_run, Clock::Hsi16);
        // PA5 is taken by the firmware, so line 9, or 8 for I2C3, on port A.
        let (line, id) = if smart_run { (8, 5) } else { (9, 5) };
        let net = s.b.mcu.pad(&format!("PA{line}")).unwrap();
        let pin = s.b.mcu.nets_mut().driver_add(net, s.part, Electrical::PLACEHOLDER);
        s.b.mcu.drive(pin, Drive::Low);
        s.b.modify(GPIOA, 0b11 << (2 * line), 0);
        s.set(i2c::CR2, WRITE).set(i2c::AUTOCR, TRIGEN | id << 16);
        s.set(i2c::CR1, PE | WUPEN | stopie);
        s.b.stop(lpms).after(Time::from_us(100));
        assert!(!s.is_clocked());
        s.b.mcu.drive(pin, Drive::High);
        let hit = s.b.mcu.sim.now();
        s.b.after(Time::from_us(10));
        assert!(s.is_clocked());
        // Nobody answers: nine clocks of 42 periods of the HSI16, and a STOP.
        s.b.after(Time::from_us(100));
        assert_eq!(s.b.stopped(), stopie == 0);
        assert_eq!(s.is_clocked(), stopie != 0, "STOPKERWUCK");
        let falls: Vec<_> = s.scl(hit).into_iter().filter(|it| it.1 == Level::Low).collect();
        assert_eq!(falls.len(), 10);
        let sda = s.b.mcu.nets().history(s.b.mcu.pad(s.pads[1]).unwrap());
        let &(start, _) = sda.iter().find(|&&(at, _)| at >= hit).unwrap();
        assert!(start - hit >= HSI16_START_UP, "{:?}", start - hit);
        assert_eq!(s.get(i2c::ISR) & (NACKF | STOPF | BUSY), NACKF | STOPF);
    }
}

/// A transfer that software started goes on in Stop mode.
///
/// RM0456 rev 7 table 670: "transfers in controller and in target modes are
/// functional".
#[test]
fn a_transfer_goes_on_in_stop_mode() {
    let mut s = bus(true, Clock::Msik);
    // 100 kHz and less.
    s.set(i2c::TIMINGR, 0x1021_1F3F).set(i2c::CR1, PE | WUPEN | STOPIE);
    let from = s.b.mcu.sim.now();
    s.set(i2c::CR2, WRITE | START).b.stop(2);
    s.b.after(Time::from_ms(1));
    assert!(!s.b.stopped());
    assert_eq!(s.get(i2c::ISR) & (NACKF | STOPF | BUSY), NACKF | STOPF);
    let falls: Vec<_> = s.scl(from).into_iter().filter(|it| it.1 == Level::Low).collect();
    assert_eq!(falls.len(), 10);
    let period = falls[1].0 - falls[0].0;
    assert!(falls.windows(2).all(|pair| pair[1].0 - pair[0].0 == period));
}

/// An I2C refuses a Stop mode in which it would not work, and one without
/// WUPEN any. WUPEN needs DNF to be clear.
///
/// RM0456 rev 7 section 65.4.16: "If wake-up from Stop mode is disabled (WUPEN
/// = 0), the I2C peripheral must be disabled before entering Stop mode (PE =
/// 0)", section 65.9.1: "WUPEN can be set only when DNF[3:0] = 0000", and table
/// 116.
#[test]
fn an_i2c_that_cannot_work_in_stop_mode_refuses_it() {
    let mut s = bus(false, Clock::Hsi16);
    let on = "Stop mode with the I2C on (I2C_CR1 PE), whose clock it stops";
    s.set(i2c::CR1, PE);
    assert_eq!(s.b.sleep(0), refusal_of("I2C1", on));
    let deep = "a Stop mode in which a peripheral has no function that is to work there: Stop 3, \
                and Stop 2 but for LPUART1, SPI3, I2C3 and ADF1";
    for (smart_run, lpms) in [(false, 2), (true, 3)] {
        let mut s = bus(smart_run, Clock::Hsi16);
        assert_eq!(s.target(0).b.sleep(lpms), refusal(deep));
    }

    let on_pclk = || {
        let mut s = bus(false, Clock::Hsi16);
        s.b.modify(RCC + APB1ENR1, 1 << 21, 0).modify(RCC + rcc::CCIPR1, 0b11 << 10, 0);
        s.b.modify(RCC + APB1ENR1, 0, 1 << 21);
        s
    };
    on_pclk().set(i2c::CR1, WUPEN).b.stop(0);
    // RCC_APB1RSTR1, section 11.8.25.
    on_pclk().target(0).b.set(RCC + 0x74, 1 << 21).set(RCC + 0x74, 0).stop(0);
    let what = "Stop mode with a peripheral that is to work there on PCLK or SYSCLK (RCC_CCIPR), \
                which stop";
    assert_eq!(on_pclk().target(0).b.sleep(0), refusal(what));

    let mut s = bus(false, Clock::Hsi16);
    let cr1 = s.b.mcu.write(I2C1 + i2c::CR1, Size::Word, WUPEN | DNF);
    assert_eq!(cr1, refusal_of("I2C1", "I2C_CR1's WUPEN set with a digital filter (DNF)"));
}

/// The clock stops once the interrupt is requested, though the NVIC has it wake
/// nothing.
///
/// RM0456 rev 7 section 65.4.16: "until the STOP condition occurs".
#[test]
fn the_kernel_clock_stops_after_the_interrupt() {
    let mut s = bus(false, Clock::Hsi16);
    s.target(ADDRACLR | STOPIE).b.set(ISER1, 0).stop(1);
    s.steps([Step::Start, write_to(OWN), Step::Stop]);
    s.b.after(Time::from_us(300));
    assert!(s.b.stopped());
    assert!(!s.is_clocked());
    assert!(s.b.mcu.chip.io.interrupts(s.b.mcu.cycles()).contains(55));
}

/// Clearing PE while another target is addressed has the I2C forget that, and a
/// repeated START after that address is taken in Run mode as in Stop mode.
///
/// RM0456 rev 7 section 65.4.6: "internal state machines are reset".
#[test]
fn a_transfer_to_another_target_leaves_nothing_behind() {
    let mut s = bus(false, Clock::Hsi16);
    s.target(0).steps([Step::Start, write_to(0x13), Step::Wait(Time::from_us(50)), Step::Stop]);
    s.b.after(Time::from_us(150));
    s.set(i2c::CR1, 0).b.after(Time::from_us(50));
    s.set(i2c::TIMINGR, 0x3042_3F3F).set(i2c::CR1, PE | WUPEN | STOPIE);
    s.set(i2c::CR2, WRITE | START).b.stop(1);
    s.b.after(Time::from_us(400));
    assert!(!s.b.stopped());
    assert_eq!(s.get(i2c::ISR) & (NACKF | STOPF), NACKF | STOPF);

    for stops in [false, true] {
        let mut s = bus(false, Clock::Hsi16);
        s.target(0);
        if stops {
            s.b.stop(1);
        }
        s.steps([Step::Start, write_to(0x13), Step::Start, write_to(OWN)]);
        s.b.after(Time::from_us(350));
        assert_eq!(s.get(i2c::ISR) & (ADDR | BUSY), ADDR | BUSY, "{stops}");
        assert_eq!(s.noted(), [1]);
    }
}

/// A trigger, a DMA and an I2C make two transfers in Stop mode, of which the
/// DMA writes the second command at TC.
///
/// RM0456 rev 7 section 65.4.16: "the I2C_CR2 register can be written thanks to
/// a DMA transfer, to program a new transfer (in TC event)".
#[test]
fn a_dma_programs_the_next_transfer_in_stop_mode() {
    let mut s = bus(true, Clock::Hsi16);
    // The I2C writes no bytes, so that the acknowledge of nobody has no NACK to
    // end it: the bench's controller lines answer the addresses.
    let next = u32::from(OWN) << 1 | START | AUTOEND;
    let cr2 = s.base + i2c::CR2;
    s.b.dmas().set(SRAM4, next).channel(LPDMA1, [SRAM4, cr2, 4], 0b10 | 0b10 << 16, 6);
    // A period of SCL of 32 µs.
    s.set(i2c::TIMINGR, 0x3042_3F3F)
        .set(i2c::AUTOCR, TCDMAEN)
        .set(i2c::CR1, PE | WUPEN | STOPIE | RXIE);
    let (sda, scl) = (s.sda, s.b.mcu.pad(s.pads[0]).unwrap());
    s.b.mcu.sim.build(s.part).spawn(move |cx| async move {
        // SDA is low in the ninth clock of the first address, and of the
        // second.
        for _ in 0..2 {
            for _ in 0..9 {
                while cx.level(scl) != Level::High {
                    cx.changed(scl).await;
                }
                while cx.level(scl) != Level::Low {
                    cx.changed(scl).await;
                }
            }
            cx.drive(sda, Drive::Low);
            cx.changed(scl).await;
            cx.changed(scl).await;
            cx.drive(sda, Drive::HighZ);
        }
    });
    let from = s.b.mcu.sim.now();
    s.set(i2c::CR2, u32::from(OWN) << 1 | START);
    s.b.stop(2);
    s.b.after(Time::from_us(700));
    assert!(!s.b.stopped());
    let falls = s.scl(from).into_iter().filter(|it| it.1 == Level::Low).count();
    assert_eq!(falls, 20);
    assert_eq!(s.get(i2c::ISR) & (NACKF | STOPF | BUSY), STOPF);
}
