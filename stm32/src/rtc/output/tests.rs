//! Tests of the outputs of the STM32G071's RTC, with the bench of its tests:
//! the LSI as RTCCLK from cycle 0, whose edge `k` is at cycle `1280 + 500 * k`,
//! and PC13, PA4 and PA0 with drivers outside, which drive nothing at first.

use microsim_core::Fault;
use microsim_core::sim::net::Level;

use super::super::g0_tests::{
    BDRST, FROM_LSI, RCC_BDCR, bench, enable, refused_by, unclocked_part,
};
use super::super::testing::{Bench, FAST, dr, tr};
use super::super::*;
use crate::exti::reg::{EXTICR4, IMR1, RPR1, RTSR1};
use crate::tamp::CR1_RESET as TAMP_CR1_RESET;

const RTC: u32 = 0x4000_2800;
const RCC_IOPENR: u32 = 0x4002_1034;
const GPIOA: u32 = 0x5000_0000;
const GPIOC: u32 = 0x5000_0800;
/// The offsets of MODER, IDR and BSRR. RM0444 rev 6 section 6.4.
const MODER: u32 = 0x00;
const IDR: u32 = 0x10;
const BSRR: u32 = 0x18;
const TAMP_CR1: u32 = 0x4000_B000;
const TAMP_SCR: u32 = 0x4000_B03C;
/// RTC_CR's OSEL for alarm A, alarm B and the wakeup timer. RM0444 rev 6
/// section 30.6.7.
const ALARM_A: u32 = 0b01 << 21;
const ALARM_B: u32 = 0b10 << 21;
const WAKES: u32 = 0b11 << 21;
/// RTC_CR's WUCKSEL for RTCCLK / 2.
const HALVED: u32 = 0b011;
/// Every field of an alarm masked: it matches at each second.
const EACH_SECOND: u32 = MSK4 | MSK3 | MSK2 | MSK1;

/// The pins that the drivers outside are on.
const PINS: [&str; 3] = ["PC13", "PA4", "PA0"];

struct Pins {
    b: Bench,
    drivers: [DriverId; 3],
}

fn pins() -> Pins {
    pins_on(bench())
}

fn pins_on(mut b: Bench) -> Pins {
    let part = b.mcu.sim.component_add("bench", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let drivers = PINS.map(|pin| {
        let net = b.mcu.pad(pin).unwrap();
        b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER)
    });
    let mut p = Pins { b, drivers };
    p.b.mcu.write(RCC_IOPENR, Size::Word, 0b101).unwrap();
    p.b.unlock();
    p
}

impl Pins {
    /// Drive pin `pin` of [`PINS`] from outside.
    fn drive(&mut self, pin: &str, drive: Drive) -> &mut Self {
        let i = PINS.iter().position(|name| *name == pin).unwrap();
        self.b.mcu.drive(self.drivers[i], drive);
        self.run()
    }

    fn run(&mut self) -> &mut Self {
        let cycle = self.b.mcu.cycles() + 4;
        self.b.at(cycle);
        self
    }

    fn level(&self, pin: &str) -> Level {
        self.b.mcu.nets().level(self.b.mcu.pad(pin).unwrap())
    }

    fn write(&mut self, addr: u32, value: u32) -> Result<(), Fault> {
        let written = self.b.mcu.write(addr, Size::Word, value);
        self.run();
        written
    }

    fn set(&mut self, addr: u32, value: u32) -> &mut Self {
        self.write(addr, value).unwrap();
        self
    }

    /// Set RTC_CR.
    fn cr(&mut self, cr: u32) -> &mut Self {
        self.set(RTC + reg::CR, cr)
    }

    /// Start the wakeup timer, with `cr` in RTC_CR besides, so that WUTF rises
    /// half a period before RTCCLK edges 40, 44 and on. A revision B STM32G071
    /// on a NUCLEO-G071RB drove TAMPALRM high at that falling edge.
    fn waking(&mut self, cr: u32) -> &mut Self {
        self.b.set(reg::WUTR, 1);
        let cycle = self.b.edge(33) + 10;
        self.b.at(cycle);
        self.cr(WUTE | HALVED | cr)
    }

    /// The cycle at which WUTF first rises after [`Pins::waking`].
    fn rise(&self) -> u64 {
        self.b.edge(40) - self.b.period / 2
    }

    /// The level of `pin` before WUTF first rises, with it, and after RTC_SCR
    /// clears it.
    fn levels(&mut self, pin: &str) -> [Level; 3] {
        let before = self.rise() - 20;
        self.b.at(before);
        let before = self.level(pin);
        let with = self.rise() + 20;
        self.b.at(with);
        let with = self.level(pin);
        self.set(RTC + reg::SCR, WUTF);
        [before, with, self.level(pin)]
    }
}

/// With OSEL at 11, TAMPALRM drives RTC_OUT1, PC13, high while WUTF is set,
/// and low while it is clear.
///
/// RM0444 rev 6 sections 30.3.7 and 30.6.7, and table 154. A revision B
/// STM32G071 on a NUCLEO-G071RB drives PC13 to 0 and to VDD.
#[test]
fn tampalrm_drives_rtc_out1_high_while_its_flag_is_set() {
    let mut p = pins();
    p.waking(WAKES);
    assert_eq!(p.levels("PC13"), [Level::Low, Level::High, Level::Low]);
}

/// POL inverts TAMPALRM.
///
/// RM0444 rev 6 section 30.6.7: "1: The pin is low when ALRAF/ALRBF/WUTF is
/// asserted". The chip above has it so.
#[test]
fn pol_inverts_tampalrm() {
    let mut p = pins();
    p.waking(WAKES | POL);
    assert_eq!(p.levels("PC13"), [Level::High, Level::Low, Level::High]);
}

/// With OSEL at 01 or 10, TAMPALRM is ALRAF or ALRBF, and not the other.
///
/// RM0444 rev 6 section 30.6.7: "01: Alarm A output enabled", "10: Alarm B
/// output enabled".
#[test]
fn osel_selects_the_flag_of_alarm_a_or_b() {
    for (enable, osel, shown) in [(ALRAE, ALARM_A, true), (ALRBE, ALARM_B, true)]
        .into_iter()
        .chain([(ALRAE, ALARM_B, false), (ALRBE, ALARM_A, false)])
    {
        let mut p = pins();
        p.b.set(reg::ALRMAR, EACH_SECOND).set(reg::ALRMBR, EACH_SECOND);
        let from = p.b.start(FAST, 0, tr(0x12, 0x34, 0x56), dr(0x24, 3, 0x12, 0x25));
        p.cr(enable | osel);
        // SS counts down from 3: the second rolls over at the fourth tick.
        let cycle = p.b.edge(from + 4) - 20;
        p.b.at(cycle);
        assert_eq!(p.level("PC13"), Level::Low, "{osel:#x} before");
        let cycle = p.b.edge(from + 4) + 20;
        p.b.at(cycle);
        let expected = if shown { Level::High } else { Level::Low };
        assert_eq!(p.level("PC13"), expected, "{enable:#x} {osel:#x}");
    }
}

/// With TAMPALRM_TYPE, TAMPALRM is open drain: it drives low, and lets go of
/// the pin for high, pulled up with TAMPALRM_PU.
///
/// RM0444 rev 6 sections 30.3.16 and 30.6.7. The chip above has PA4 float, and
/// with TAMPALRM_PU at about 96 % of VDD, where push-pull drives it to VDD.
#[test]
fn tampalrm_type_makes_tampalrm_open_drain() {
    for (cr, high) in [
        (TAMPALRM_TYPE, Level::Floating),
        (TAMPALRM_TYPE | TAMPALRM_PU, Level::High),
        (TAMPALRM_PU, Level::High),
    ] {
        let mut p = pins();
        p.waking(WAKES | POL | cr);
        assert_eq!(p.levels("PC13"), [high, Level::Low, high], "{cr:#x}");
    }
    // TAMPALRM_PU pulls, and push-pull drives: against a pull-down outside,
    // the pull-up leaves the pin at a voltage between the levels.
    for (cr, high) in [(TAMPALRM_TYPE | TAMPALRM_PU, Level::Unknown), (0, Level::High)] {
        let mut p = pins();
        p.drive("PC13", Drive::PullDown).cr(WAKES | POL | cr);
        assert_eq!(p.level("PC13"), high, "{cr:#x}");
    }
}

/// With TAMPOE, the flags of TAMP drive TAMPALRM too.
///
/// RM0444 rev 6 section 30.3.16: "all external and internal tamper flags are
/// ORed and routed to the TAMPALRM output". The chip above drives PC13 high
/// with TAMP2F, and low again after CTAMP2F.
#[test]
fn tampoe_adds_the_flags_of_tamp() {
    for (cr, shown) in [(TAMPOE, Level::High), (ALARM_A, Level::Low)] {
        let mut p = pins();
        p.drive("PA0", Drive::High).cr(cr);
        assert_eq!(p.level("PC13"), Level::Low, "{cr:#x}");
        // Enabling TAMP_IN2 at its active level sets TAMP2F.
        p.set(TAMP_CR1, TAMP_CR1_RESET | 1 << 1);
        assert_eq!(p.level("PC13"), shown, "{cr:#x}");
        p.set(TAMP_CR1, TAMP_CR1_RESET).set(TAMP_SCR, 1 << 1);
        assert_eq!(p.level("PC13"), Level::Low, "{cr:#x}");
    }
}

/// With OUT2EN, TAMPALRM is on RTC_OUT2, PA4, and the RTC lets go of PC13.
///
/// RM0444 rev 6 table 154 and section 30.6.7: "If (OSEL ≠ 00 or TAMPOE = 1)
/// and COE = 0: TAMPALRM is output on RTC_OUT2". The chip above has it so.
#[test]
fn out2en_puts_tampalrm_on_rtc_out2() {
    let mut p = pins();
    p.waking(WAKES | OUT2EN);
    assert_eq!(p.levels("PA4"), [Level::Low, Level::High, Level::Low]);
    assert_eq!(p.level("PC13"), Level::Floating);
}

/// The RTC drives its pin whatever the GPIO's setup, and the GPIO drives it
/// again once the output is off.
///
/// RM0444 rev 6 section 30.3.3: the GPIOs of the RTC domain are "directly
/// controlled by the peripherals providing functions on these I/Os, whatever
/// the GPIO configuration". The chip above has it so on PC13 and on PA4, in
/// output mode driving the other level, in input mode and in analog mode.
#[test]
fn the_rtc_drives_its_pin_whatever_the_gpio_setup() {
    for (port, pin, name, out2en) in [(GPIOC, 13, "PC13", 0), (GPIOA, 4, "PA4", OUT2EN)] {
        let mut p = pins();
        let moder = p.b.mcu.read(port + MODER, Size::Word).unwrap();
        p.set(port + BSRR, 1 << pin).set(port + MODER, moder & !(0b10 << (2 * pin)));
        p.waking(WAKES | out2en);
        assert_eq!(p.levels(name), [Level::Low, Level::High, Level::Low], "{name}");
        p.cr(WUTE | HALVED);
        assert_eq!(p.level(name), Level::High, "{name} back to its GPIO");
        assert_eq!(p.b.mcu.sim.findings(), [], "{name}");
    }
}

/// IDR reads 0 for a pin that the RTC drives, as its input buffer is off.
///
/// The chip above reads 0 for PC13 and PA4 in input mode while the RTC drives
/// them, at either level, and 1 for PC13, which the board pulls up, when it
/// lets go. RM0444 rev 6 section 5.2.15 has it so for LSCO: "its input buffer
/// is disabled by hardware".
#[test]
fn idr_reads_0_for_a_pin_that_the_rtc_drives() {
    let mut p = pins();
    p.drive("PC13", Drive::PullUp);
    let moder = p.b.mcu.read(GPIOC + MODER, Size::Word).unwrap();
    p.set(GPIOC + MODER, moder & !(0b11 << 26));
    let pc13 = |p: &mut Pins| p.b.mcu.read(GPIOC + IDR, Size::Word).unwrap() >> 13 & 1;
    assert_eq!(pc13(&mut p), 1);
    p.cr(WAKES | POL);
    assert_eq!((p.level("PC13"), pc13(&mut p)), (Level::High, 0));
    p.cr(0);
    assert_eq!(pc13(&mut p), 1);
}

/// A system reset leaves the outputs on, as the RTC domain keeps RTC_CR and
/// the flags.
///
/// RM0444 rev 6 section 30.3.10, and table 156, which has RTC_OUT1 and
/// RTC_OUT2 work in Standby and Shutdown too.
#[test]
fn a_system_reset_leaves_the_outputs_on() {
    let mut p = pins();
    p.waking(WAKES | OUT2EN);
    let cycle = p.rise() + 20;
    p.b.at(cycle);
    assert_eq!(p.level("PA4"), Level::High);
    p.b.mcu.reset(Reset::External).unwrap();
    enable(&mut p.b);
    p.run();
    assert_eq!(p.level("PA4"), Level::High);
    p.set(RTC + reg::SCR, WUTF);
    assert_eq!(p.level("PA4"), Level::Low);
}

/// A reset of the RTC domain switches the outputs off.
///
/// RM0444 rev 6 section 30.6.7: RTC_CR is 0 after a backup domain reset.
#[test]
fn an_rtc_domain_reset_switches_the_outputs_off() {
    let mut p = pins();
    p.cr(POL | WAKES);
    assert_eq!(p.level("PC13"), Level::High);
    p.set(RCC_BDCR, BDRST).set(RCC_BDCR, 0);
    assert_eq!(p.level("PC13"), Level::Floating);
}

fn refused<T>(what: &'static str) -> Result<T, Fault> {
    refused_by("RTC", what)
}

/// What the model leaves out of the outputs is refused: an output on a pin
/// that TAMP_IN1 or RTC_TS has, or the other way round, which RM0444 rev 6
/// table 153 orders.
#[test]
fn what_the_outputs_do_not_have_is_refused() {
    let mut p = pins();
    // As the board pulls PC13 up.
    p.drive("PC13", Drive::PullUp);
    let on_input = "an output of the RTC on a pin that a tamper input or RTC_TS has (RM0444 rev 6 table 153, RM0383 rev 4 table 25, RM0316 rev 10 table 136)";
    p.set(TAMP_CR1, TAMP_CR1_RESET | 1);
    assert_eq!(p.write(RTC + reg::CR, WAKES), refused(on_input));
    // On PA4 it may.
    p.cr(WAKES | OUT2EN).set(TAMP_CR1, TAMP_CR1_RESET);
    p.cr(WAKES);
    let under_output = "a tamper input on a pin that an output of the RTC drives (TAMP_CR1 TAMPxE)";
    assert_eq!(p.write(TAMP_CR1, TAMP_CR1_RESET | 1), refused_by("TAMP", under_output));
    p.cr(0);
    p.b.start(FAST, 0, tr(0x12, 0x34, 0x56), dr(0x24, 3, 0x12, 0x25));
    p.cr(TSE);
    assert_eq!(p.write(RTC + reg::CR, TSE | TAMPOE), refused(on_input));
}

/// EXTI sees nothing of a pin that the RTC drives, as its input buffer is off.
// TODO: measure on hardware. The model has it as for a pin in analog mode.
#[test]
fn exti_sees_nothing_of_a_pin_that_the_rtc_drives() {
    const EXTI: u32 = 0x4002_1800;
    for (cr, pending) in [(0, 1 << 13), (WAKES, 0)] {
        let mut p = pins();
        p.drive("PC13", Drive::PullDown);
        let moder = p.b.mcu.read(GPIOC + MODER, Size::Word).unwrap();
        p.set(GPIOC + MODER, moder & !(0b11 << 26)).cr(cr);
        // EXTI's line 13 on port C, on the rising edge.
        let imr1 = p.b.mcu.read(EXTI + IMR1, Size::Word).unwrap();
        p.set(EXTI + EXTICR4, 0x02 << 8);
        p.set(EXTI + RTSR1, 1 << 13);
        p.set(EXTI + IMR1, imr1 | 1 << 13);
        if cr == 0 {
            p.drive("PC13", Drive::PullUp);
        } else {
            p.waking(cr);
            let cycle = p.rise() + 20;
            p.b.at(cycle);
            assert_eq!(p.level("PC13"), Level::High);
        }
        let rpr1 = p.b.mcu.read(EXTI + RPR1, Size::Word).unwrap();
        assert_eq!(rpr1 & 1 << 13, pending, "{cr:#x}");
    }
}

/// RTC_PRER at its reset value: PREDIV_A 0x7F and PREDIV_S 0xFF.
const PRER: u32 = PRER_RESET;

impl Pins {
    /// Start the calendar with RTC_PRER `prer`, and return the RTCCLK edge from
    /// which it counts.
    fn counting(&mut self, prer: u32) -> u64 {
        let from = self.b.start(prer, 0, tr(0x12, 0x34, 0x56), dr(0x24, 3, 0x12, 0x25));
        self.run();
        from
    }

    /// The level of `pin` 20 cycles after RTCCLK edge `edge`.
    fn after_edge(&mut self, pin: &str, edge: u64) -> Level {
        let cycle = self.b.edge(edge) + 20;
        self.b.at(cycle);
        self.level(pin)
    }

    /// The levels of `pin` just after RTCCLK edge `from` and every `half` edges
    /// after it, `n` in all.
    fn halves(&mut self, pin: &str, from: u64, half: u64, n: u64) -> Vec<Level> {
        (0..n).map(|i| self.after_edge(pin, from + i * half)).collect()
    }
}

/// The levels of a clock's halves, from a high one on.
fn clock(n: usize) -> Vec<Level> {
    [Level::High, Level::Low].into_iter().cycle().take(n).collect()
}

/// With COE and COSEL clear, CALIB on RTC_OUT1 is RTCCLK over 64: bit 5 of a
/// counter that counts RTCCLK up from each tick of ck_apre, so that it rises
/// 32 edges after the calendar starts counting.
///
/// RM0444 rev 6 section 30.3.15: "If the COSEL bit in the RTC_CR register is
/// reset and PREDIV_A = 0x7F, the CALIB frequency is fRTCCLK/64", and "the
/// output of the 6th stage of the asynchronous prescaler". A revision B
/// STM32G071 on a NUCLEO-G071RB has a square wave of 512 Hz from an LSE of
/// 32.768 kHz with PREDIV_A at 0x7F and at 0x3F, which falls at each tick and
/// rises 32 edges later.
#[test]
fn calib_is_rtcclk_over_64() {
    for prediv_a in [0x7F, 0x3F] {
        let mut p = pins();
        let from = p.counting(prediv_a << 16 | 0xFF);
        p.cr(COE);
        assert_eq!(p.after_edge("PC13", from + 31), Level::Floating, "{prediv_a:#x}");
        assert_eq!(p.halves("PC13", from + 32, 32, 8), clock(8), "{prediv_a:#x}");
    }
}

/// With COSEL, CALIB is RTCCLK over 256 times PREDIV_A + 1: bit 7 of SS, which
/// rises as SS goes from 0 to 0xFF, a whole period after the calendar starts
/// counting.
///
/// RM0444 rev 6 section 30.3.15: "When COSEL is set and "PREDIV_S+1" is a
/// non-zero multiple of 256 (i.e: PREDIV_S[7:0] = 0xFF), the CALIB frequency
/// is fRTCCLK/(256 * (PREDIV_A+1))", "the output of the 8th stage of the
/// synchronous prescaler". The chip above has 1 Hz with the prescalers at
/// their reset values, high while SS is 0x80 or above.
#[test]
fn cosel_makes_calib_rtcclk_over_256_times_prediv_a() {
    for (prer, half) in [(0x00FF, 128), (0x0001_01FF, 256)] {
        let mut p = pins();
        let from = p.counting(prer);
        p.cr(COE | COSEL);
        let period = 2 * half;
        assert_eq!(p.after_edge("PC13", from + period - 1), Level::Floating, "{prer:#x}");
        assert_eq!(p.halves("PC13", from + period, half, 6), clock(6), "{prer:#x}");
    }
}

/// The RTC takes the pin at CALIB's first rising edge after COE is set. Until
/// then the GPIO drives it, and IDR reads it.
///
/// RM0444 rev 6 section 30.3.15: "When the CALIB output is selected, the
/// RTC_OUT1 or RTC_OUT2 pin is automatically configured." The chip above
/// keeps the GPIO's output on the pin until CALIB's first rising edge.
#[test]
fn calib_takes_its_pin_at_its_first_rising_edge() {
    let mut p = pins();
    let moder = p.b.mcu.read(GPIOC + MODER, Size::Word).unwrap();
    p.set(GPIOC + BSRR, 1 << 13);
    p.set(GPIOC + MODER, moder & !(0b11 << 26) | 0b01 << 26);
    let from = p.counting(PRER);
    let cycle = p.b.edge(from + 40);
    p.b.at(cycle);
    p.cr(COE);
    let idr = |p: &mut Pins| p.b.mcu.read(GPIOC + IDR, Size::Word).unwrap() >> 13 & 1;
    assert_eq!(p.after_edge("PC13", from + 64), Level::High);
    assert_eq!(idr(&mut p), 1);
    p.set(GPIOC + BSRR, 1 << 29);
    assert_eq!(p.after_edge("PC13", from + 95), Level::Low);
    assert_eq!(p.after_edge("PC13", from + 96), Level::High);
    assert_eq!(idr(&mut p), 0);
    assert_eq!(p.after_edge("PC13", from + 128), Level::Low);
}

/// CALIB is on RTC_OUT1, and with OUT2EN on RTC_OUT2, while TAMPALRM keeps
/// RTC_OUT1.
///
/// RM0444 rev 6 table 154. The chip above has TAMPALRM on PC13 and CALIB on
/// PA4 with OSEL, COE and OUT2EN.
#[test]
fn out2en_puts_calib_on_rtc_out2() {
    for (cr, calib, other) in
        [(COE, "PC13", "PA4"), (COE | OUT2EN, "PA4", "PC13"), (COE | OUT2EN | WAKES, "PA4", "PC13")]
    {
        let mut p = pins();
        let from = p.counting(PRER);
        p.cr(cr);
        assert_eq!(p.halves(calib, from + 32, 32, 4), clock(4), "{cr:#x}");
        let other_level = if cr & WAKES != 0 { Level::Low } else { Level::Floating };
        assert_eq!(p.level(other), other_level, "{cr:#x}");
    }
}

/// What the model leaves out of CALIB is refused: CALIB without a counting
/// calendar, with prescalers that do not make it a square wave, and leaving
/// its pin, as the chip above does at irregular times, which a change of
/// COSEL or initialisation mode would upset too.
///
/// The chip above has no regular wave with PREDIV_A at 0x5F, and none at all
/// at 0x1F.
#[test]
fn what_calib_does_not_have_is_refused() {
    let mut p = pins();
    let stopped = "the RTC's calibration output CALIB while the calendar does not count";
    assert_eq!(p.write(RTC + reg::CR, COE), refused(stopped));
    let irregular = "CALIB with prescalers that do not make it a square wave (RM0444 rev 6 section 30.3.15, RM0383 rev 4 section 17.3.14, RM0316 rev 10 section 27.3.15)";
    for (prer, cosel) in [(0x005F_00FF, 0), (0x001F_00FF, 0), (FAST, COSEL), (0x007F_017F, COSEL)] {
        let mut p = pins();
        p.counting(prer);
        assert_eq!(p.write(RTC + reg::CR, COE | cosel), refused(irregular), "{prer:#x}");
    }
    let mut p = pins();
    p.counting(PRER);
    p.cr(COE);
    for (cr, what) in [
        (0, "switching CALIB off (RTC_CR COE)"),
        (COE | COSEL, "a change of RTC_CR's COSEL while COE is set"),
        (
            COE | WAKES,
            "moving CALIB to another pin or off its pin while COE is set (RTC_CR OSEL, TAMPOE, \
             OUT2EN)",
        ),
        (
            COE | OUT2EN,
            "moving CALIB to another pin or off its pin while COE is set (RTC_CR OSEL, TAMPOE, \
             OUT2EN)",
        ),
    ] {
        assert_eq!(p.write(RTC + reg::CR, cr), refused(what), "{cr:#x}");
    }
    let init = "the RTC's initialisation mode while CALIB is on (RTC_CR COE)";
    assert_eq!(p.write(RTC + reg::ICSR, INIT), refused(init));
}

/// TAMP refuses a tamper input on a pin that the RTC takes for CALIB, before
/// CALIB's first rising edge too.
#[test]
fn a_tamper_input_on_the_pin_of_calib_is_refused() {
    let mut p = pins();
    p.drive("PC13", Drive::PullUp);
    p.counting(PRER);
    p.cr(COE);
    let under_output = "a tamper input on a pin that an output of the RTC drives (TAMP_CR1 TAMPxE)";
    assert_eq!(p.write(TAMP_CR1, TAMP_CR1_RESET | 1), refused_by("TAMP", under_output));
}

/// On a package that bonds PA4 and PC13 to one pin, two outputs on it are
/// refused, as both would drive it.
///
/// DS12232 rev 5 table 12 gives PA4's and PC13's functions to pin 11 of the
/// LQFP32.
#[test]
fn two_outputs_on_a_bonded_pin_are_refused() {
    let part = Box::leak(Box::new(crate::stm32g071::part("STM32G071KBT").unwrap()));
    let mut b = unclocked_part(part);
    b.mcu.write(RCC_BDCR, Size::Word, FROM_LSI).unwrap();
    let mut p = pins_on(b);
    p.counting(PRER);
    let both = "two outputs of the RTC on one pin, which carries RTC_OUT1 and RTC_OUT2 (RTC_CR \
                COE, OUT2EN)";
    let Err(Fault::Component { fault, .. }) = p.write(RTC + reg::CR, COE | OUT2EN | WAKES) else {
        panic!("two outputs on pin 11 are taken");
    };
    let Err(Fault::Component { fault: expected, .. }) = refused::<()>(both) else { unreachable!() };
    assert_eq!(fault, expected);
    p.cr(COE | OUT2EN);
}
