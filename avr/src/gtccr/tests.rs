//! GTCCR, from the sections that `gtccr.rs` names.

use microsim_core::ComponentFault;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Electrical, Level};

use super::*;
use crate::asm::Asm;
use crate::chip::{Standalone, Stop};
use crate::power::PRR0;
use crate::testing::{Board, build_for, crystal, crystal_for, in_peripheral};
use crate::{atmega16u2, atmega32u4, atmega168p, atmega2560, timer8, timer16};

const GTCCR: u16 = 0x43;

fn mega328p() -> Board {
    crystal(16_000_000)
}

fn mega2560() -> Board {
    crystal_for(atmega2560::device(), 16_000_000).unprogram("JTAGEN")
}

fn mega32u4() -> Board {
    let config = Board::new(atmega32u4::device()).crystal(16_000_000).fuse("CKSEL", 0b1111);
    let config = config.fuse("SUT", 0b01).unprogram("CKDIV8").unprogram("JTAGEN");
    config.unprogram("HWBE").skip_start_up()
}

fn mega16u2() -> Board {
    Board::new(atmega16u2::device()).crystal(8_000_000).unprogram("CKDIV8").skip_start_up()
}

/// A timer: the addresses of TCCRnB and TCNTn, and its bit in GTCCR.
#[derive(Clone, Copy)]
struct Timer {
    tccrb: u16,
    tcnt: u16,
    bit: u8,
}

const TC0: Timer = Timer { tccrb: timer8::TCCR0B, tcnt: timer8::TCNT0, bit: PSRSYNC };
const TC1: Timer = Timer { tccrb: timer16::TCCR1B, tcnt: timer16::TCNT1L, bit: PSRSYNC };
const TC2: Timer = Timer { tccrb: 0xB1, tcnt: 0xB2, bit: PSRASY };

/// Each chip with its timers.
fn chips() -> Vec<(Board, Vec<Timer>)> {
    let tc = |tccrb, tcnt| Timer { tccrb, tcnt, bit: PSRSYNC };
    let (tc3, tc4, tc5) = (tc(0x91, 0x94), tc(0xA1, 0xA4), tc(0x121, 0x124));
    vec![
        (mega328p(), vec![TC0, TC1, TC2]),
        (crystal_for(atmega168p::device(), 16_000_000), vec![TC0, TC1, TC2]),
        (mega2560(), vec![TC0, TC1, TC2, tc3, tc4, tc5]),
        (mega32u4(), vec![TC0, TC1, tc3]),
        (mega16u2(), vec![TC0, TC1]),
    ]
}

/// Each chip with each of its timers.
fn timers() -> Vec<(Board, Timer)> {
    let each = |(config, timers): (Board, Vec<Timer>)| {
        timers.into_iter().map(move |timer| (config.clone(), timer))
    };
    chips().into_iter().flat_map(each).collect()
}

/// Write `value` to the register at `addr`, through r16.
fn set(a: &mut Asm, addr: u16, value: u8) {
    a.ldi(16, value).sts(addr, 16);
}

fn nops(a: &mut Asm, count: u32) {
    (0..count).for_each(|_| _ = a.nop());
}

/// A chip of `config` that has run what `program` writes.
fn ran(config: Board, program: impl FnOnce(&mut Asm)) -> Standalone {
    let mut mcu = build_for(config, |a| {
        program(a);
        a.halt();
    });
    assert_eq!(mcu.run(20_000), Ok(Stop::Halted));
    mcu
}

/// What a chip of `config` faults with as it runs what `program` writes.
fn fault_of(config: Board, program: impl FnOnce(&mut Asm)) -> ComponentFault {
    let mut mcu = build_for(config, |a| {
        program(a);
        a.halt();
    });
    match mcu.run(20_000) {
        Err(microsim_core::Fault::Component { fault, .. }) => fault,
        other => panic!("no fault: {other:?}"),
    }
}

/// "In this mode, the value that is written to the PSRASY and PSRSYNC bits is
/// kept", and "when the TSM bit is written to zero, the PSRASY and PSRSYNC bits
/// are cleared by hardware" (DS40002061B section 17.4.1). The other bits read
/// as 0 in the figures. Atmel-7799E section 14.5.1 has no PSRASY on the
/// ATmega16U2: "These bits are reserved and will always read as zero."
#[test]
fn the_prescaler_resets_are_kept_only_with_tsm() {
    for (config, _) in chips() {
        let name = &config.config.device.name;
        let bits = if name == "ATmega16U2" { 0x81 } else { 0x83 };
        let mcu = ran(config.clone(), |a| {
            a.lds(20, GTCCR);
            set(a, GTCCR, 0xFF);
            a.lds(21, GTCCR);
            set(a, GTCCR, TSM);
            a.lds(22, GTCCR);
            set(a, GTCCR, 0xFF);
            set(a, GTCCR, 0x7F);
            a.lds(23, GTCCR);
        });
        assert_eq!([20, 21, 22, 23].map(|r| mcu.cpu.r[r]), [0, bits, TSM, 0], "{name}");
    }
}

/// TSM with a timer's bit "ensures that the corresponding Timer/Counters are
/// halted" (DS40002061B section 17.4.1), at clk/1 and from the prescaler. The
/// other bit halts the other timers alone, and TSM without either none.
#[test]
fn tsm_halts_the_timers_whose_prescaler_it_holds() {
    for (config, Timer { tccrb, tcnt, bit }) in timers() {
        let what = format!("{} {tcnt:#x}", config.config.device.name);
        for cs in [0b001, 0b010] {
            let counted = |gtccr: u8| {
                let mcu = ran(config.clone(), |a| {
                    set(a, tccrb, cs);
                    set(a, GTCCR, gtccr);
                    a.lds(20, tcnt);
                    nops(a, 80);
                    a.lds(21, tcnt);
                });
                mcu.cpu.r[21] - mcu.cpu.r[20]
            };
            // The reads are 82 cycles apart.
            let running =
                |count: u8| if cs == 0b001 { count == 82 } else { [10, 11].contains(&count) };
            assert_eq!(counted(TSM | bit), 0, "{what}, CS {cs}");
            assert!(running(counted(TSM)), "{what}, CS {cs}");
            assert!(running(counted(TSM | PSRSYNC | PSRASY & !bit)) == (bit == PSRASY), "{what}");
            assert!(running(counted(TSM | (PSRSYNC | PSRASY) & !bit)), "{what}, CS {cs}");
        }
    }
}

/// The cycle at which the timer whose TCNTn is at `tcnt` first reads other than
/// 0, counted from the edge that ends the last instruction before `program`'s
/// read of it.
///
/// `program` gets the NOPs to put before the read.
fn first_count(config: &Board, tcnt: u16, program: impl Fn(&mut Asm)) -> u32 {
    (0..2000)
        .find(|&wait| {
            let mcu = ran(config.clone(), |a| {
                program(a);
                nops(a, wait);
                a.lds(20, tcnt);
            });
            mcu.cpu.r[20] != 0
        })
        // LDS reads in its second cycle.
        .map(|wait| wait + 1)
        .expect("the timer counts")
}

/// "When the TSM bit is written to zero, the PSRASY and PSRSYNC bits are
/// cleared by hardware, and the Timer/Counters start counting simultaneously"
/// (DS40002061B section 17.4.1): each a whole period of its clock later, as the
/// prescaler was held in reset. Timer/Counter2's CS22:0 of 2 is clk/8 too.
#[test]
fn the_timers_start_together_as_tsm_is_cleared() {
    for (config, Timer { tccrb, tcnt, .. }) in timers() {
        let what = format!("{} {tcnt:#x}", config.config.device.name);
        for held in [3, 6] {
            let first = first_count(&config, tcnt, |a| {
                a.ldi(17, 0);
                set(a, GTCCR, 0xFF);
                nops(a, held);
                set(a, tccrb, 0b010);
                nops(a, held);
                a.sts(GTCCR, 17);
            });
            assert_eq!(first, 8, "{what}");
        }
    }
}

/// "When this bit is one, Timer/Counter1 and Timer/Counter0 prescaler will be
/// Reset" (DS40002061B section 17.4.1), and PSRASY has Timer/Counter2's so
/// (section 18.11.9): without TSM, the count goes on from the write, a whole
/// period later.
#[test]
fn a_prescaler_reset_starts_the_period_again() {
    for (config, Timer { tccrb, tcnt, bit }) in timers() {
        let what = format!("{} {tcnt:#x}", config.config.device.name);
        for ran in [0, 3, 6] {
            let first = first_count(&config, tcnt, |a| {
                a.ldi(17, bit).ldi(18, 0);
                set(a, tccrb, 0b010);
                nops(a, ran);
                a.sts(GTCCR, 17).sts(tcnt, 18);
            });
            // The write of TCNTn, which clears it, ends 2 cycles after the
            // reset.
            assert_eq!(first, 8 - 2, "{what}, after {ran} NOPs");
        }
    }
}

/// The other prescaler's reset leaves a timer in step (DS40002061B sections
/// 17.4.1 and 18.11.9).
#[test]
fn a_prescaler_reset_leaves_the_other_prescaler_alone() {
    for (Timer { tccrb, tcnt, .. }, other) in [(TC0, PSRASY), (TC1, PSRASY), (TC2, PSRSYNC)] {
        let first = |value: u8| {
            first_count(&mega328p(), tcnt, |a| {
                a.ldi(17, value);
                set(a, tccrb, 0b010);
                a.sts(GTCCR, 17);
            })
        };
        assert_eq!(first(other), first(0), "{tcnt:#x}");
    }
}

/// The compare output and the interrupt of a timer come as its prescaler, once
/// reset, has them: the timer is waiting for both as GTCCR is written.
#[test]
fn a_prescaler_reset_moves_the_output_that_is_to_come() {
    // The cycles from the reset to OC0A's next change: CTC mode up to 1 at
    // clk/64, with OC0A toggled at each match.
    let toggles = |strobe: u8| {
        let mut mcu = build_for(mega328p(), |a| {
            a.ldi(17, strobe);
            set(a, 0x2A, 1 << 6);
            set(a, timer8::TCCR0A, 1 << 6 | 1 << 1);
            set(a, timer8::OCR0A, 1);
            set(a, timer8::TCCR0B, 0b011);
            nops(a, 300);
            a.sts(GTCCR, 17).halt();
        });
        assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
        let history = mcu.nets().history(mcu.pad("PD6").unwrap()).iter();
        let driven = history.filter(|(_, level)| [Level::High, Level::Low].contains(level));
        let changes: Vec<u64> = driven.map(|(time, _)| time.as_ps() / 62_500).skip(1).collect();
        // The three LDI and STS before the timer starts take 9 cycles, the LDI
        // and STS that start it 3, and the STS of the reset 2.
        let reset = 1 + 12 + 300 + 2;
        changes.into_iter().map(|cycle| cycle as i64 - reset).find(|&after| after > 0).unwrap()
    };
    let (moved, stayed) = (toggles(PSRSYNC), toggles(0));
    assert!([64, 128].contains(&moved), "{moved}");
    assert_ne!(moved, stayed);
}

/// The prescaler of a timer whose clock a power reduction register stops is
/// reset with the others', as they share it (DS40002061B section 17.2).
#[test]
fn a_prescaler_reset_reaches_a_timer_whose_clock_is_stopped() {
    // The reset is 2 cycles for the STS of PRR before the reads.
    let first = first_count(&mega328p(), TC0.tcnt, |a| {
        a.ldi(17, PSRSYNC).ldi(18, 1 << 5).ldi(19, 0).ldi(21, 0b010);
        a.sts(TC0.tccrb, 21).sts(TC0.tcnt, 19).sts(PRR0, 18);
        nops(a, 21);
        a.sts(GTCCR, 17).sts(PRR0, 19);
    });
    assert_eq!(first, 8 - 2);
}

/// Changing Timer/Counter2 from one divided clock to another is undefined
/// while its prescaler runs (`timer.rs`), but not while it is held in reset.
#[test]
fn timer2_can_change_its_division_while_its_prescaler_is_held() {
    let change = |a: &mut Asm| {
        set(a, TC2.tccrb, 0b111);
        set(a, TC2.tccrb, 0b010);
    };
    let what = "a change of the Timer/Counter's clock from one division to another (TCCRnB CSn)";
    let fault = in_peripheral("TC2", PeripheralFault::Undefined { what });
    assert_eq!(fault_of(mega328p(), change), fault);
    let first = first_count(&mega328p(), TC2.tcnt, |a| {
        a.ldi(17, 0);
        set(a, GTCCR, TSM | PSRASY);
        change(a);
        a.sts(GTCCR, 17);
    });
    assert_eq!(first, 8);
}

/// Whether a halted timer counts Tn, whose edges do not pass the prescaler
/// (DS40002061B figure 17-2), the datasheets do not say.
#[test]
fn halting_a_timer_that_counts_tn_is_undefined() {
    let run = |program: fn(&mut Asm)| {
        let mut mcu = build_for(mega328p(), |a| {
            program(a);
            a.halt();
        });
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let t0 = mcu.pad("PD4").unwrap();
        let driver = mcu.nets_mut().driver_add(t0, bench, Electrical::PLACEHOLDER);
        mcu.drive(driver, Drive::Low);
        mcu.run(1000)
    };
    let programs: [fn(&mut Asm); 2] = [
        |a| {
            set(a, TC0.tccrb, 0b111);
            set(a, GTCCR, TSM | PSRSYNC);
        },
        |a| {
            set(a, GTCCR, TSM | PSRSYNC);
            set(a, TC0.tccrb, 0b111);
        },
    ];
    let what = "a timer that counts Tn while GTCCR halts it (TSM, TCCRnB CSn)";
    let fault = in_peripheral("TC0", PeripheralFault::Undefined { what });
    for program in programs {
        match run(program) {
            Err(microsim_core::Fault::Component { fault: found, .. }) => assert_eq!(found, fault),
            other => panic!("no fault: {other:?}"),
        }
    }
    // Nor does a reset of the prescaler touch it, without TSM.
    let strobe = run(|a| {
        set(a, TC0.tccrb, 0b111);
        set(a, GTCCR, PSRSYNC);
    });
    assert_eq!(strobe, Ok(Stop::Halted));
}

/// "Initial Value 0": after a reset, the timers count again.
#[test]
fn a_reset_lets_the_timers_go() {
    let mut mcu = ran(mega328p(), |a| {
        for timer in [TC0, TC1, TC2] {
            set(a, timer.tccrb, 0b001);
        }
        nops(a, 10);
        for (register, timer) in [(20, TC0), (21, TC1), (22, TC2)] {
            a.lds(register, timer.tcnt);
        }
        set(a, GTCCR, TSM | PSRSYNC | PSRASY);
    });
    let counted = [20, 21, 22].map(|r| mcu.cpu.r[r]);
    mcu.reset(Reset::External).unwrap();
    assert_eq!(mcu.read(u32::from(GTCCR), Size::Byte), Ok(0));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!([20, 21, 22].map(|r| mcu.cpu.r[r]), counted);
    // The writes of TCCRnB are 3 cycles apart, and the LDS 2.
    assert_eq!(counted, [17, 16, 15]);
}
