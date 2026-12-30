//! RTC tests, on a whole STM32U545RE whose core sleeps at MSIS's 4 MHz while
//! the test reads and writes registers at chosen cycles, as a debugger would.
//!
//! The clocks of PWR and the RTC and PWR_DBPR's DBP are on. RCC_BDCR gives the
//! RTC the LSE from cycle 0, on a crystal that starts in 1 ms: its edges are
//! about 122 cycles apart.

use microsim_core::param::Param;
use microsim_core::sim::Stop;
use microsim_core::{Component, ComponentFault, Fault};
use microsim_loader::{EM_ARM, elf_parse};

use super::tests::{FAST, dr, tr};
use super::*;
use crate::crystal::LSE_HZ;
use crate::stm32u545::{Config, PART, Standalone, device};
use crate::testing::crystal_place;

/// RM0456 rev 7 table 6.
const RTC: u32 = 0x4600_7800;
/// PWR_DBPR, section 10.10.12, whose bit 0 is DBP.
const PWR_DBPR: u32 = 0x4602_0828;
/// RCC_AHB3ENR's PWREN, RCC_APB3ENR's RTCAPBEN and RCC_BDCR, sections 11.8.31,
/// 11.8.36 and 11.8.49.
const RCC: u32 = 0x4602_0C00;
const AHB3ENR: u32 = RCC + 0x94;
const PWREN: u32 = 1 << 2;
const APB3ENR: u32 = RCC + 0xA8;
const RTCAPBEN: u32 = 1 << 21;
const RCC_CFGR3: u32 = RCC + 0x24;
const BDCR: u32 = RCC + 0xF0;
const LSEON: u32 = 1 << 0;
const FROM_LSE: u32 = 1 << 15 | 0b01 << 8 | LSEON;
const FROM_LSI: u32 = 1 << 15 | 0b10 << 8;
const BDRST: u32 = 1 << 16;
const LSIRDY: u32 = 1 << 27;

/// The vector RTC, RM0456 rev 7 table 186, and RTC_S.
const IRQ: u32 = 2;
const IRQ_S: u32 = 3;

/// The LSE's start-up, in picoseconds.
const LSE_READY: u64 = 1_000_000_000;
/// A cycle of the 4 MHz HCLK, in picoseconds.
const CYCLE: u64 = 250_000;

/// The RTC refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    refused_by("RTC", what)
}

fn refused_by<T>(peripheral: &str, what: &'static str) -> Result<T, Fault> {
    Err(Fault::Component {
        component: Component { reference: "U1".into(), value: Some(PART.into()) },
        fault: ComponentFault::Peripheral {
            peripheral: peripheral.into(),
            fault: PeripheralFault::Unmodelled { what },
        },
    })
}

struct Bench {
    mcu: Standalone,
}

/// A U545 sleeping in a WFI loop, with DBP set and the LSE as RTCCLK from cycle
/// 0.
fn bench() -> Bench {
    let mut b = unclocked();
    crystal_place(&mut b.mcu, ["PC14", "PC15"], LSE_HZ, Time::from_ms(1));
    b.mcu.write(BDCR, Size::Word, FROM_LSE).unwrap();
    b
}

/// As [`bench`], but without RTCCLK.
fn unclocked() -> Bench {
    let elf = microsim_asm::thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
    );
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let mut b = Bench { mcu };
    b.enable();
    b
}

impl Bench {
    /// Enable the clocks of PWR and the RTC and set DBP, which a system reset
    /// undoes.
    fn enable(&mut self) {
        for (register, bit) in [(AHB3ENR, PWREN), (APB3ENR, RTCAPBEN)] {
            let old = self.mcu.read(register, Size::Word).unwrap();
            self.mcu.write(register, Size::Word, old | bit).unwrap();
        }
        self.mcu.write(PWR_DBPR, Size::Word, 1).unwrap();
    }

    /// Set `bits` of the register at `addr`.
    fn modify(&mut self, addr: u32, bits: u32) -> &mut Self {
        let old = self.mcu.read(addr, Size::Word).unwrap();
        self.mcu.write(addr, Size::Word, old | bits).unwrap();
        self
    }

    /// Let `time` pass.
    fn after(&mut self, time: Time) -> &mut Self {
        let until = self.mcu.sim.now() + time;
        assert_eq!(self.mcu.advance_to(until), Ok(Stop::Deadline));
        self
    }

    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    fn read(&mut self, offset: u32) -> Result<u32, Fault> {
        self.mcu.read(RTC + offset, Size::Word)
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(RTC + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn icsr(&mut self) -> u32 {
        self.read(reg::ICSR).unwrap()
    }

    fn sr(&mut self) -> u32 {
        self.read(reg::SR).unwrap()
    }

    /// RTC_TR and RTC_DR, read as firmware does.
    fn time(&mut self) -> (u32, u32) {
        (self.read(reg::TR).unwrap(), self.read(reg::DR).unwrap())
    }

    fn unlock(&mut self) -> &mut Self {
        self.set(reg::WPR, KEY1).set(reg::WPR, KEY2)
    }

    /// The first cycle at or after the LSE's edge `k`.
    fn edge(&self, k: u64) -> u64 {
        let ps = LSE_READY + k * 1_000_000_000_000 / LSE_HZ;
        ps.div_ceil(CYCLE)
    }

    /// The first LSE edge after the cycle the chip is at.
    fn next_edge(&self) -> u64 {
        let ps = self.mcu.cycles() * CYCLE;
        let mut k = ps.saturating_sub(LSE_READY) * LSE_HZ / 1_000_000_000_000;
        while self.edge(k) <= self.mcu.cycles() {
            k += 1;
        }
        k
    }

    /// Unlock the registers, set INIT, and run to INITF: the second RTCCLK
    /// edge after the write.
    fn init_enter(&mut self) -> &mut Self {
        self.unlock().set(reg::ICSR, INIT);
        let initf = self.next_edge() + 1;
        self.at(self.edge(initf))
    }

    /// Set the calendar with RTC_PRER `prer` and leave initialisation mode. The
    /// edge from which the calendar counts: the fourth after INIT is cleared.
    fn start(&mut self, prer: u32, time: u32, date: u32) -> u64 {
        self.init_enter().set(reg::PRER, prer);
        self.set(reg::TR, time).set(reg::DR, date);
        let from = self.next_edge() + 3;
        self.set(reg::ICSR, 0);
        from
    }

    /// Whether the core sees interrupt `irq` requested.
    fn requests(&self, irq: u32) -> bool {
        self.mcu.chip.io.interrupts(self.mcu.cycles()).low() >> irq & 1 != 0
    }
}

/// RM0456 rev 7 sections 63.6.1 to 63.6.25.
#[test]
fn registers_read_their_reset_values_after_power_on() {
    let mut b = unclocked();
    for register in U5_REGISTERS {
        assert_eq!(b.read(register.offset).ok(), register.reset, "{}", register.name);
    }
    assert_eq!(b.read(reg::ICSR), Ok(0b111), "WUTWF, and two reserved bits");
}

/// RM0456 rev 7 section 63.3.11: "DBP bit must be set to enable RTC registers
/// write access." What becomes of the write, it does not say.
#[test]
fn a_write_needs_dbp() {
    let mut b = bench();
    b.mcu.write(PWR_DBPR, Size::Word, 0).unwrap();
    assert_eq!(
        b.write(reg::WPR, KEY1),
        refused("a write to the RTC while PWR_DBPR's DBP is clear")
    );
    assert_eq!(b.read(reg::PRER), Ok(PRER_RESET));
}

/// RM0456 rev 7 section 11.8.36.
#[test]
fn an_access_needs_rtcapben() {
    let mut b = bench();
    let old = b.mcu.read(APB3ENR, Size::Word).unwrap();
    b.mcu.write(APB3ENR, Size::Word, old & !RTCAPBEN).unwrap();
    assert_eq!(b.read(reg::TR), refused("the RTC with its clock disabled in RCC (RTCAPBEN)"));
}

/// RM0456 rev 7 section 63.3.11: "INITF is set around 2 RTCCLK cycles after
/// INIT bit is set", and "the counting restarts after 4 RTCCLK clock cycles".
#[test]
fn the_calendar_counts_from_the_fourth_edge_after_init_clears() {
    let mut b = bench();
    b.unlock().set(reg::ICSR, INIT);
    let initf = b.next_edge() + 1;
    b.at(b.edge(initf) - 1);
    assert_eq!(b.icsr() & INITF, 0);
    b.at(b.edge(initf));
    assert_eq!(b.icsr() & INITF, INITF);
    let from = b.start(PRER_RESET, tr(0x23, 0x59, 0x59), dr(0x24, 6, 0x02, 0x29));
    b.at(b.edge(from + 32_768) - 1);
    assert_eq!(b.time(), (tr(0x23, 0x59, 0x59), dr(0x24, 6, 0x02, 0x29)));
    b.at(b.edge(from + 32_768));
    assert_eq!(b.time(), (0, dr(0x24, 7, 0x03, 0x01)));
}

/// RM0456 rev 7 sections 63.3.9 and 63.5: with ALRAIE, ALRAF requests the
/// interrupt that is not secure. Table 186 has it at position 2.
#[test]
fn alarm_a_requests_the_interrupt_on_time_from_the_lse() {
    let mut b = bench();
    let from = b.start(PRER_RESET, tr(0x12, 0x34, 0x56), dr(0x24, 2, 0x12, 0x24));
    b.set(reg::ALRMAR, MSK4 | tr(0x12, 0x34, 0x57)).set(reg::CR, ALRAE | ALRAIE);
    let second = b.edge(from + 32_768);
    b.at(second - 1);
    assert_eq!((b.sr(), b.requests(IRQ)), (0, false));
    b.at(second);
    assert_eq!((b.sr(), b.read(reg::MISR)), (ALRAF, Ok(ALRAF)));
    assert_eq!(b.read(reg::SMISR), Ok(0));
    assert_eq!((b.requests(IRQ), b.requests(IRQ_S)), (true, false));
    b.set(reg::SCR, ALRAF);
    assert_eq!((b.sr(), b.requests(IRQ)), (0, false));
}

/// RM0456 rev 7 sections 63.6.18 and 63.6.20.
#[test]
fn alarm_b_sets_alrbf_and_requests_only_with_alrbie() {
    let mut b = bench();
    let from = b.start(FAST, tr(0x01, 0, 0), DR_RESET);
    b.set(reg::ALRMBR, MSK4 | tr(0x01, 0, 0x02)).set(reg::CR, ALRBE);
    b.at(b.edge(from + 8) - 1);
    assert_eq!(b.sr(), 0);
    b.at(b.edge(from + 8));
    assert_eq!((b.sr(), b.requests(IRQ)), (ALRBF, false));
    b.set(reg::CR, ALRBE | ALRBIE);
    assert!(b.requests(IRQ));
}

/// The alarms and the wakeup timer trigger the DMAs and the LPTIMs, without an
/// interrupt: RM0456 rev 7 tables 139, 150 and 604, and figure 773. Alarm A and
/// B are GPDMA1's triggers 18 and 19 and the wakeup timer 20, and LPDMA1's 14
/// to 16. An alarm is LPTIM1's trigger 1 or 2.
#[test]
fn the_events_of_the_rtc_are_triggers() {
    let (gpdma, lpdma) = (0x4002_0000, 0x4602_5000);
    let source = 0x2800_0000;
    for (event, flag) in [(ALRAE, ALRAF), (ALRBE, ALRBF), (WUTE, WUTF)] {
        let mut b = bench();
        // GPDMA1EN, LPDMA1EN and LPTIM1EN.
        b.modify(RCC + 0x88, 1).modify(AHB3ENR, 1 << 9).modify(APB3ENR, 1 << 11);
        let from = b.start(FAST, 0, DR_RESET);
        b.set(reg::ALRMAR, MSK4 | tr(0, 0, 0x02)).set(reg::ALRMBR, MSK4 | tr(0, 0, 0x02));
        // Eight periods of RTCCLK / 2, which is 2^WUCKSEL off its reset.
        b.set(reg::WUTR, 7);
        for (dma, first) in [(gpdma, 18), (lpdma, 14)] {
            let trigger = first + flag.trailing_zeros();
            // CxTR2 with SWREQ and a rising edge, CxBR1, CxSAR, CxDAR and EN.
            for (offset, value) in [
                (0x94, 1 << 9 | trigger << 16 | 0b01 << 24),
                (0x98, 1),
                (0x9C, source),
                (0xA0, source + 4),
                (0x64, 1),
            ] {
                b.mcu.write(dma + offset, Size::Word, value).unwrap();
            }
        }
        let lptim = 0x4600_4400;
        if flag != WUTF {
            let select = flag.trailing_zeros() + 1;
            // LPTIM_CFGR, ENABLE, LPTIM_ARR and CNTSTRT.
            for (offset, value) in
                [(0x0C, 0b01 << 17 | select << 13), (0x10, 1), (0x18, 0xFFFF), (0x10, 0b101)]
            {
                b.mcu.write(lptim + offset, Size::Word, value).unwrap();
            }
        }
        b.set(reg::CR, event);
        let edge = if flag == WUTF { None } else { Some(b.edge(from + 8)) };
        let done = |b: &mut Bench| {
            [gpdma, lpdma].map(|dma| b.mcu.read(dma + 0x64, Size::Word).unwrap() & 1 == 0)
        };
        if let Some(edge) = edge {
            b.at(edge - 1);
        }
        assert_eq!((b.sr(), done(&mut b)), (0, [false; 2]));
        let raised = match edge {
            Some(edge) => edge,
            None => (b.mcu.cycles()..).find(|&cycle| b.at(cycle).sr() != 0).unwrap(),
        };
        b.at(raised + 20);
        assert_eq!((b.sr(), done(&mut b)), (flag, [true; 2]));
        if flag != WUTF {
            // Detected at the first edge of MSIK, and started two after that.
            let count = b.mcu.read(lptim + 0x1C, Size::Word).unwrap();
            assert!((16..=17).contains(&count), "{count}");
        }
    }
}

/// RM0456 rev 7 section 63.6.17: MASKSS has six bits, and "From 32 to 63: All
/// 32 SS bits are compared", where "In BCD mode (BIN=00) the overflow bits of
/// the synchronous counter (bits 31:15) are never compared".
#[test]
fn the_alarm_compares_all_sub_seconds_with_maskss_from_32() {
    for maskss in [8, 31, 32, 63] {
        let mut b = bench();
        let from = b.start(PRER_RESET, 0, DR_RESET);
        b.set(reg::ALRABINR, 0xFFFF_8000);
        b.set(reg::ALRMAR, MSK4 | MSK3 | MSK2 | MSK1);
        b.set(reg::ALRMASSR, maskss << 24 | 200).set(reg::CR, ALRAE);
        // SS counts down from 255, once every 128 edges.
        let tick = b.edge(from + 55 * 128);
        b.at(tick - 1);
        assert_eq!(b.sr(), 0, "{maskss}");
        b.at(tick);
        assert_eq!((b.sr(), b.read(reg::SSR)), (ALRAF, Ok(200)), "{maskss}");
    }
}

/// RM0456 rev 7 sections 63.6.5 and 63.6.17: PREDIV_S has 15 bits, and with
/// MASKSS from 32 all of them are compared, SS\[14\] too.
#[test]
fn the_alarm_compares_the_highest_bit_of_the_sub_seconds() {
    let mut b = bench();
    let from = b.start(PREDIV_S, 0, DR_RESET);
    b.set(reg::ALRMAR, MSK4 | MSK3 | MSK2 | MSK1);
    b.set(reg::ALRMASSR, 32 << 24 | 200).set(reg::CR, ALRAE);
    let tick = b.edge(from + 0x7FFF - 200);
    b.at(tick - 1);
    assert_eq!(b.sr(), 0);
    b.at(tick);
    assert_eq!((b.sr(), b.read(reg::SSR)), (ALRAF, Ok(200)));
}

/// RM0456 rev 7 section 63.6.24: "SS[14:0] is the mirror of SS[14:0] in the
/// RTC_ALRMASSR".
#[test]
fn the_binary_alarm_registers_mirror_the_sub_seconds() {
    let mut b = unclocked();
    for (ssr, binr) in [(reg::ALRMASSR, reg::ALRABINR), (reg::ALRMBSSR, reg::ALRBBINR)] {
        b.set(ssr, 5 << 24 | 0x1234);
        assert_eq!(b.read(binr), Ok(0x1234));
        b.set(binr, 0xABCD_8765);
        assert_eq!((b.read(ssr), b.read(binr)), (Ok(5 << 24 | 0x0765), Ok(0xABCD_8765)));
    }
}

/// RM0456 rev 7 section 63.6.16: RTC_ALRMAR "can be written only when ALRAE is
/// reset".
#[test]
fn an_alarms_registers_take_no_write_while_it_is_enabled() {
    let mut b = bench();
    b.start(PRER_RESET, 0, DR_RESET);
    b.set(reg::ALRMAR, MSK4 | MSK3 | MSK2).set(reg::CR, ALRAE);
    let what = "a write to an alarm's registers while it is enabled, which the manual rules out";
    for register in [reg::ALRMAR, reg::ALRMASSR, reg::ALRABINR] {
        assert_eq!(b.write(register, 0), refused(what), "{register:#X}");
    }
    b.set(reg::ALRMBR, 1).set(reg::ALRMBSSR, 1).set(reg::ALRBBINR, 1);
    b.init_enter();
    assert_eq!(b.write(reg::ALRMAR, 0), refused(what), "in initialisation mode too");
}

/// RM0456 rev 7 sections 63.6.6 and 63.6.16 do not call RTC_WUTR and the
/// alarms' registers write protected, as sections 63.6.1 to 63.6.7 do the
/// others. RM0444 rev 6 has all of the STM32G0's behind the keys.
///
/// Those sections call all of RTC_ICSR and RTC_CR write protected, but section
/// 63.3.11 only "the bits INIT, BIN and BCDU in RTC_ICSR, and the bit FMT in
/// RTC_CR", and "the bits SUB1H, ADD1H, REFCKON in RTC_CR". ST's HAL agrees
/// with it: `HAL_RTC_SetAlarm_IT` sets ALRAE without the keys.
#[test]
fn only_the_registers_of_the_calendar_need_the_keys() {
    let mut b = bench();
    for register in [reg::WUTR, reg::ALRMAR, reg::ALRMASSR, reg::ALRMBR, reg::ALRMBSSR] {
        assert_eq!(b.set(register, 0x21).read(register), Ok(0x21), "{register:#X}");
    }
    b.set(reg::ICSR, INIT | BIN | BCDU);
    assert_eq!(b.icsr() & (INIT | BIN | BCDU), 0);
    b.set(reg::CR, BYPSHAD | ALRAIE | FMT | SUB1H | ADD1H | REFCKON);
    assert_eq!(b.read(reg::CR), Ok(BYPSHAD | ALRAIE));
    b.init_enter().set(reg::CR, FMT).set(reg::WPR, 0);
    b.set(reg::ICSR, 0).set(reg::CR, 0);
    assert_eq!((b.read(reg::CR), b.icsr() & INIT), (Ok(FMT), INIT), "kept");
}

/// RSF is not among the bits that RM0456 rev 7 section 63.3.11 has behind the
/// keys.
#[test]
fn rsf_clears_without_the_keys() {
    let mut b = bench();
    b.start(PRER_RESET, 0, DR_RESET);
    b.at(b.mcu.cycles() + 1000);
    assert_eq!(b.icsr() & RSF, RSF);
    b.set(reg::WPR, 0).set(reg::ICSR, 0);
    assert_eq!(b.icsr() & RSF, 0);
}

/// RM0456 rev 7 section 63.6.6: "the WUTF flag is set every (WUT\[15:0\] + 1)
/// ck_wut cycles", and "The first assertion of WUTF occurs between WUT and (WUT
/// +
/// 2) ck_wut cycles after WUTE is set". The model has it (WUT + 1) ck_wut and
///    two
/// RTCCLK cycles after the edge that takes WUTE.
#[test]
fn the_wakeup_timer_requests_the_interrupt_on_time_from_the_lse() {
    let mut b = bench();
    b.at(b.edge(10) + 5).unlock().set(reg::WUTR, 63);
    let s = b.next_edge();
    b.set(reg::CR, WUTE | WUTIE);
    let first = s + 16 * 64 + 2;
    b.at(b.edge(first) - 1);
    assert_eq!((b.sr(), b.requests(IRQ)), (0, false));
    b.at(b.edge(first));
    assert_eq!((b.sr(), b.requests(IRQ)), (WUTF, true));
    b.set(reg::SCR, WUTF);
    b.at(b.edge(first + 16 * 64) - 1);
    assert_eq!(b.sr(), 0);
    b.at(b.edge(first + 16 * 64));
    assert_eq!(b.sr(), WUTF);
}

/// RM0456 rev 7 section 63.3.11: WUTWF is cleared "around 1 ck_wut + 1 RTCCLK
/// cycles after WUTE bit is set" and set as long after it is cleared, or with
/// WUCKSEL\[2\] = 1 "up to 1 ck_apre + 1 RTCCLK cycles". The model counts from
/// the edge that takes the write.
#[test]
fn wutwf_follows_wute_a_period_of_the_timers_clock_later() {
    for (wucksel, period) in [(0b000, 16), (0b001, 8), (0b010, 4), (0b011, 2), (0b100, 128)] {
        let mut b = bench();
        b.start(PRER_RESET, 0, DR_RESET);
        b.at(b.mcu.cycles() + 1000);
        for (cr, before) in [(wucksel | WUTE, WUTWF), (wucksel, 0)] {
            let edge = b.next_edge() + period + 1;
            b.set(reg::CR, cr);
            b.at(b.edge(edge) - 1);
            assert_eq!(b.icsr() & WUTWF, before, "{wucksel} {cr:#X}");
            b.at(b.edge(edge));
            assert_eq!(b.icsr() & WUTWF, before ^ WUTWF, "{wucksel} {cr:#X}");
        }
    }
}

/// RM0456 rev 7 section 63.6.6: RTC_WUTR "can be written only when WUTWF is
/// set".
#[test]
fn rtc_wutr_takes_no_write_while_wute_is_set() {
    let mut b = bench();
    b.at(b.edge(10)).unlock().set(reg::CR, WUTE);
    let what = "a write to RTC_WUTR while WUTE is set or WUTWF clear";
    assert_eq!(b.write(reg::WUTR, 5), refused(what));
    b.at(b.edge(40));
    assert_eq!(b.write(reg::WUTR, 5), refused(what));
    b.set(reg::CR, 0);
    assert_eq!(b.write(reg::WUTR, 5), refused(what), "WUTWF is still clear");
}

/// RM0456 rev 7 section 63.3.13: a system reset resets the shadow registers,
/// INIT and RSF, while "the RTC keeps on running" and the other registers stay.
#[test]
fn the_calendar_counts_on_over_a_system_reset() {
    let mut b = bench();
    let from = b.start(PRER_RESET, 0, DR_RESET);
    b.set(reg::ALRMAR, MSK4 | tr(0, 0, 0x02)).set(reg::CR, ALRAE | ALRAIE);
    b.at(b.edge(from + 100));
    b.mcu.reset(Reset::External).unwrap();
    b.enable();
    assert_eq!((b.icsr() & (RSF | INIT), b.read(reg::CR)), (0, Ok(ALRAE | ALRAIE)));
    let second = b.edge(from + 2 * 32_768);
    b.at(second - 1);
    assert_eq!(b.sr(), 0);
    b.at(second);
    assert_eq!((b.sr(), b.time().0), (ALRAF, tr(0, 0, 0x02)));
}

/// RM0456 rev 7 section 63.3.13: "When a Backup domain reset occurs, the RTC is
/// stopped and all the RTC registers are set to their reset values." The model
/// has BDRST only with the LSE off, so the RTC is on the LSI here.
#[test]
fn a_backup_domain_reset_resets_the_rtc() {
    let mut b = unclocked();
    b.mcu.write(BDCR, Size::Word, FROM_LSI).unwrap();
    b.at(1200).init_enter_on_lsi();
    b.set(reg::TR, 0x12).set(reg::ICSR, 0).set(reg::WUTR, 7).set(reg::CR, BYPSHAD);
    b.mcu.write(BDCR, Size::Word, BDRST).unwrap();
    let held = "an access to the RTC while RCC_CSR1's RTCRST, or RCC_BDCR's BDRST, holds it in \
                reset";
    assert_eq!(b.read(reg::TR), refused(held));
    b.mcu.write(BDCR, Size::Word, 0).unwrap();
    for register in U5_REGISTERS {
        assert_eq!(b.read(register.offset).ok(), register.reset, "{}", register.name);
    }
}

/// RM0456 rev 7 section 63.3.13: a backup domain reset clears the flags, and
/// with them the interrupt request, though nothing accesses the RTC.
#[test]
fn a_backup_domain_reset_ends_the_interrupt_request() {
    let mut b = unclocked();
    b.mcu.write(BDCR, Size::Word, FROM_LSI).unwrap();
    b.at(1200).unlock().set(reg::WUTR, 1).set(reg::CR, WUTE | WUTIE | 0b011);
    b.at(5000);
    assert!(b.requests(IRQ));
    b.mcu.write(BDCR, Size::Word, BDRST).unwrap();
    b.at(5002);
    assert!(!b.requests(IRQ));
}

/// RM0456 rev 7 section 11.8.49: LSIRDY "is set when the LSI is used by IWDG or
/// RTC, even if LSION = 0", and the LSI's typical rate is 32 kHz (DS14216 rev 5
/// table 86).
#[test]
fn the_rtc_runs_the_lsi_without_lsion() {
    let mut b = unclocked();
    b.mcu.write(BDCR, Size::Word, FROM_LSI).unwrap();
    b.at(1200);
    assert_eq!(b.mcu.read(BDCR, Size::Word), Ok(FROM_LSI | LSIRDY));
    b.init_enter_on_lsi();
    b.set(reg::ICSR, 0);
    let start = b.mcu.cycles();
    // 256 ticks of 128 periods of 125 cycles are a second and a bit.
    b.at(start + 256 * 128 * 125 + 1000);
    assert_eq!(b.time().0, 1);
    // The LSI and the RTC run on over a system reset.
    b.mcu.reset(Reset::External).unwrap();
    b.enable();
    assert_eq!(b.mcu.read(BDCR, Size::Word), Ok(FROM_LSI | LSIRDY));
    b.at(start + 2 * 256 * 128 * 125 + 1000);
    assert_eq!(b.time().0, 2);
}

impl Bench {
    /// Enter initialisation mode, with the LSI as RTCCLK.
    fn init_enter_on_lsi(&mut self) {
        self.unlock().set(reg::ICSR, INIT);
        self.at(self.mcu.cycles() + 300);
        assert_eq!(self.icsr() & INITF, INITF);
    }
}

/// RCC refuses to take RTCCLK away while the calendar counts it, as the model
/// cannot follow that.
#[test]
fn rcc_keeps_rtcclk_while_the_calendar_counts() {
    let mut b = bench();
    b.start(PRER_RESET, 0, DR_RESET);
    let what = "a change of RTCCLK in RCC_BDCR while the RTC or the TAMP counts it";
    for value in [FROM_LSE & !LSEON, FROM_LSE & !(1 << 15)] {
        assert_eq!(b.mcu.write(BDCR, Size::Word, value), refused_by("RCC", what));
    }
}

/// RM0456 rev 7 section 63.3.12: "the APB clock frequency (fPCLK) must be equal
/// to or greater than seven times the RTC clock frequency", and "never be lower
/// than two times" it. The RTC is on APB3 (table 6), so PCLK3 counts.
#[test]
fn the_shadow_registers_need_pclk3_at_seven_times_rtcclk() {
    let mut b = bench();
    b.start(PRER_RESET, 0, DR_RESET);
    // PPRE3 at HCLK divided by 16: 250 kHz.
    b.mcu.write(RCC_CFGR3, Size::Word, 0b111 << 4).unwrap();
    assert!(b.read(reg::TR).is_ok());
    // HCLK at 2 MHz, and PCLK3 at 125 kHz.
    b.mcu.write(RCC + 0x20, Size::Word, 0b1000).unwrap();
    let what = "reading the RTC's shadow registers with PCLK below seven times RTCCLK, which the \
                manual rules out";
    assert_eq!(b.read(reg::TR), refused(what));
    // HCLK at 500 kHz, and PCLK3 at 31.25 kHz.
    b.mcu.write(RCC + 0x20, Size::Word, 0b1010).unwrap();
    assert_eq!(b.read(reg::CR), refused("PCLK below twice RTCCLK, which the manual rules out"));
}

/// A U545 whose calendar counts the HSE, 16 MHz, divided by 32 and by 500000.
fn on_hse() -> Bench {
    let mut b = unclocked();
    crystal_place(&mut b.mcu, ["PH0", "PH1"], 16_000_000, Time::from_ms(1));
    // HSEON, and RCC_AHB2ENR1's GPIOHEN.
    b.modify(RCC + 0x8C, 1 << 7).modify(RCC, 1 << 16);
    b.mcu.write(BDCR, Size::Word, 1 << 15 | 0b11 << 8).unwrap();
    b.after(Time::from_ms(2));
    b.unlock().set(reg::ICSR, INIT).after(Time::from_us(8));
    b.set(reg::PRER, 124 << 16 | 3999).set(reg::TR, 0).set(reg::ICSR, 0);
    b
}

/// RM0456 rev 7 section 11.8.49: RTCSEL 11 is "HSE oscillator clock divided by
/// 32".
#[test]
fn the_calendar_counts_the_hse_divided_by_32() {
    let mut b = on_hse();
    b.after(Time::from_ms(999));
    assert_eq!(b.time().0, 0);
    b.after(Time::from_ms(2));
    assert_eq!(b.time().0, 1);
    b.after(Time::from_secs(1));
    assert_eq!(b.time().0, 2);
}

/// RM0456 rev 7 section 11.4.14: "LSE and LSI clocks are in the backup domain,
/// whereas the HSE clock is not", and only with those "the RTC remains clocked
/// and functional under system reset". How the RTC goes on after its clock was
/// gone the manual does not say.
#[test]
fn the_hse_may_not_stop_while_the_rtc_counts_it() {
    let what = "the HSE stopping while the RTC or the TAMP counts it";
    let mut b = on_hse();
    let cr = b.mcu.read(RCC, Size::Word).unwrap();
    assert_eq!(b.mcu.write(RCC, Size::Word, cr & !(1 << 16)), refused_by("RCC", what));
    // CSSON, and a short of OSC_IN to ground.
    b.modify(RCC, 1 << 19);
    let (rails, net) = (b.mcu.rails, b.mcu.pad("PH0").unwrap());
    let mut u2 = b.mcu.sim.component_build("U2", None).on(rails);
    let driver = u2.driver_add(net, Electrical::PLACEHOLDER);
    b.mcu.sim.drive(driver, Drive::Low);
    let until = b.mcu.sim.now() + Time::from_us(10);
    assert_eq!(b.mcu.advance_to(until), refused_by("RCC", what));
    let mut b = on_hse();
    b.mcu.reset(Reset::Software).unwrap();
    let until = b.mcu.sim.now() + Time::from_us(10);
    let what = "a reset that stops the HSE while the RTC counts it";
    assert_eq!(b.mcu.advance_to(until), refused_by("RTC", what));
}

/// Without the calendar the HSE may stop, and RTCCLK starts again with it.
#[test]
fn the_hse_may_stop_while_the_rtc_does_not_count_it() {
    let mut b = unclocked();
    crystal_place(&mut b.mcu, ["PH0", "PH1"], 16_000_000, Time::from_ms(1));
    b.modify(RCC + 0x8C, 1 << 7);
    b.mcu.write(BDCR, Size::Word, 1 << 15 | 0b11 << 8).unwrap();
    b.unlock();
    let what = "the RTC's initialisation mode without RTCCLK";
    let cr = b.mcu.read(RCC, Size::Word).unwrap();
    for _ in 0..2 {
        assert_eq!(b.write(reg::ICSR, INIT), refused(what));
        b.mcu.write(RCC, Size::Word, cr | 1 << 16).unwrap();
        b.after(Time::from_ms(2));
        b.mcu.write(RCC, Size::Word, cr).unwrap();
        b.after(Time::from_us(10));
    }
    b.mcu.write(RCC, Size::Word, cr | 1 << 16).unwrap();
    b.after(Time::from_ms(2));
    b.set(reg::ICSR, INIT).after(Time::from_us(8));
    assert_ne!(b.icsr() & INITF, 0);
}

/// The parts of RM0456 rev 7 chapter 63 without a model.
#[test]
fn what_is_not_modelled_is_refused() {
    let binary = "the RTC's binary and mixed modes (RTC_ICSR BIN, BCDU)";
    let clears = "alarm flags that hardware clears (RTC_CR ALRAFCLR, ALRBFCLR)";
    let sscl = "clearing SSR on an alarm (RTC_ALRMASSR or RTC_ALRMBSSR SSCLR)";
    let timestamp = "the RTC's timestamp (RTC_CR TSE, ITSE, TAMPTS)";
    let outputs = "the RTC's outputs (RTC_CR OSEL, COE, OUT2EN)";
    for (register, value, what) in [
        (reg::ICSR, INIT | 0b01 << 8, binary),
        (reg::ICSR, INIT | 0b001 << 10, binary),
        (reg::CR, SSRUIE, "the RTC's interrupt of SSR's underflow (RTC_CR SSRUIE)"),
        (reg::CR, ALRAFCLR, clears),
        (reg::CR, ALRBFCLR, clears),
        (reg::CR, TSE, timestamp),
        (reg::CR, TAMPTS, timestamp),
        (reg::CR, COE, outputs),
        (reg::CR, TAMPOE, outputs),
        (reg::CR, ADD1H, "adding or subtracting an hour (RTC_CR ADD1H, SUB1H)"),
        (reg::ALRMASSR, SSCLR, sscl),
        (reg::ALRMBSSR, SSCLR, sscl),
        (reg::ALRMASSR, 1 << 30, "a reserved bit of RTC_ALRMASSR or RTC_ALRMBSSR"),
        (reg::WUTR, 1 << 16, "a WUTF that hardware clears (RTC_WUTR WUTOCLR)"),
        (reg::CALR, 1, "smooth calibration (RTC_CALR)"),
        (reg::SHIFTR, 1, "a shift of the RTC's calendar (RTC_SHIFTR)"),
        (reg::PRIVCFGR, 1, "privileged access only to the RTC (RTC_PRIVCFGR)"),
    ] {
        let mut b = bench();
        b.unlock();
        assert_eq!(b.write(register, value), refused(what), "{register:#X} {value:#X}");
    }
}

/// RM0456 rev 7 sections 63.6.9 and 63.6.22: RTC_SECCFGR takes writes of secure
/// code only, and TrustZone is off.
#[test]
fn the_registers_of_secure_code_ignore_writes() {
    let mut b = bench();
    b.set(reg::SECCFGR, u32::MAX).set(reg::SMISR, u32::MAX);
    assert_eq!((b.read(reg::SECCFGR), b.read(reg::SMISR)), (Ok(0), Ok(0)));
}
