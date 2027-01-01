//! The TWI of an ATtiny1614 at its pins. The test bench writes its registers,
//! as the program would. Section numbers are DS40002204A's.

use microsim_core::ComponentFault;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Drive::{HighZ, Low};
use microsim_core::sim::net::Level;

use crate::xt::errata::Erratum;
use crate::xt::testing::{Bench, assert_fault, of_u1};

mod master;
mod slave;

use microsim_asm::avr_asm;

const CTRLA: u32 = 0x810;
const DBGCTRL: u32 = 0x812;
const MCTRLA: u32 = 0x813;
const MCTRLB: u32 = 0x814;
const MSTATUS: u32 = 0x815;
const MBAUD: u32 = 0x816;
const MADDR: u32 = 0x817;
const MDATA: u32 = 0x818;
const SCTRLA: u32 = 0x819;
const SCTRLB: u32 = 0x81A;
const SSTATUS: u32 = 0x81B;
const SADDR: u32 = 0x81C;
const SDATA: u32 = 0x81D;
const SADDRMASK: u32 = 0x81E;
const PB0CTRL: u32 = 0x430;
const PB1CTRL: u32 = 0x431;
const PULLUPEN: u8 = 1 << 3;

const ENABLE: u8 = 1 << 0;
const SMEN: u8 = 1 << 1;
const ACKACT: u8 = 1 << 2;
const BUSERR: u8 = 1 << 2;

/// Table 5-1.
const SCL: &str = "PB0";
const SDA: &str = "PB1";

/// The address of a slave.
const ADDRESS: u8 = 0x42 << 1;
const READ: u8 = 1;

const IDLE: &[u8] = avr_asm!(mcu = "attiny1614", "rjmp .-2");

/// A chip with the program `elf` and the pull-ups of its port on the bus.
fn chip(elf: &[u8]) -> Bench {
    set_up(Bench::new(elf))
}

fn set_up(mut mcu: Bench) -> Bench {
    mcu.pin(SCL, HighZ);
    mcu.pin(SDA, HighZ);
    mcu.put(PB0CTRL, PULLUPEN).unwrap();
    mcu.put(PB1CTRL, PULLUPEN).unwrap();
    mcu.run_for(10);
    mcu
}

/// Run until `is_done`, for at most 5000 cycles.
#[track_caller]
fn run_until(mcu: &mut Bench, mut is_done: impl FnMut(&mut Bench) -> bool) {
    for _ in 0..5000 {
        if is_done(mcu) {
            return;
        }
        mcu.run_for(1);
    }
    panic!("not done after 5000 cycles");
}

/// The fault that the chip stops with in the next 5000 cycles.
#[track_caller]
fn fault(mcu: &mut Bench) -> ComponentFault {
    let time = mcu.time_of_cycle(mcu.cycles() + 5000);
    of_u1(mcu.advance_to(time).unwrap_err())
}

/// The fault that a read of `addr` gives.
#[track_caller]
fn read_fault(mcu: &mut Bench, addr: u32) -> ComponentFault {
    of_u1(mcu.read(addr, Size::Byte).unwrap_err())
}

/// The levels of SCL and SDA.
fn lines(mcu: &Bench) -> [Level; 2] {
    [mcu.level(SCL), mcu.level(SDA)]
}

/// The cycles in which the pin `name` went to `level`.
fn times(mcu: &Bench, name: &str, level: Level) -> Vec<u64> {
    let clock = mcu.chip.clock();
    let history = mcu.nets().history(mcu.pad(name).unwrap());
    let times = history.iter().filter(|&&(_, to)| to == level);
    times.map(|&(time, _)| clock.edge_at_or_after(time)).collect()
}

/// The master and the slave of one chip are on the same pins and work side by
/// side: section 26.1, "Simultaneous Master/Slave Operation".
#[test]
fn the_master_writes_to_and_reads_from_the_slave_of_the_same_chip() {
    let mut mcu = chip(IDLE);
    mcu.put(SADDR, ADDRESS).unwrap();
    mcu.put(SCTRLA, ENABLE).unwrap();
    mcu.put(MBAUD, 12).unwrap();
    mcu.put(MCTRLA, ENABLE).unwrap();
    mcu.run_for(4);
    mcu.put(MSTATUS, 1).unwrap();
    mcu.put(MADDR, ADDRESS).unwrap();
    run_until(&mut mcu, |mcu| mcu.get(SSTATUS) & 0x60 == 0x60);
    mcu.put(SCTRLB, 3).unwrap();
    run_until(&mut mcu, |mcu| mcu.get(MSTATUS) == 0x62);
    mcu.put(MDATA, 0x9A).unwrap();
    run_until(&mut mcu, |mcu| mcu.get(SSTATUS) & 0xA0 == 0xA0);
    assert_eq!(mcu.get(SDATA), 0x9A);
    mcu.put(SCTRLB, 3).unwrap();
    run_until(&mut mcu, |mcu| mcu.get(MSTATUS) == 0x62);
    mcu.put(MADDR, ADDRESS | READ).unwrap();
    run_until(&mut mcu, |mcu| mcu.get(SSTATUS) & 0x60 == 0x60);
    mcu.put(SCTRLB, 3).unwrap();
    run_until(&mut mcu, |mcu| mcu.get(SSTATUS) & 0xA0 == 0xA0);
    mcu.put(SDATA, 0x3C).unwrap();
    mcu.put(SCTRLB, 3).unwrap();
    run_until(&mut mcu, |mcu| mcu.get(MSTATUS) == 0xA2);
    assert_eq!(mcu.get(MDATA), 0x3C);
    mcu.put(MCTRLB, ACKACT | 3).unwrap();
    run_until(&mut mcu, |mcu| mcu.get(SSTATUS) & 0x90 == 0x90);
    mcu.put(SCTRLB, 2).unwrap();
    run_until(&mut mcu, |mcu| mcu.get(MSTATUS) == 0x01);
    assert_eq!(lines(&mcu), [Level::High; 2]);
}

/// Table 5-1 and section 16.3.2: PORTMUX moves SCL to PA2 and SDA to PA1.
#[test]
fn portmux_moves_the_bus_to_port_a() {
    let mut mcu = Bench::new(IDLE);
    for (addr, value) in
        [(0x201, 1 << 4), (0x411, PULLUPEN), (0x412, PULLUPEN), (MCTRLA, ENABLE), (MSTATUS, 1)]
    {
        mcu.put(addr, value).unwrap();
        mcu.run_for(4);
    }
    mcu.put(MADDR, ADDRESS).unwrap();
    run_until(&mut mcu, |mcu| mcu.level("PA1") == Level::Low);
    run_until(&mut mcu, |mcu| mcu.level("PA2") == Level::Low);
}

/// Section 26.2.2: SCL and SDA need pull-ups. Without them what the TWI reads
/// is luck.
#[test]
fn a_bus_without_pull_ups_is_a_finding() {
    let mut mcu = Bench::new(IDLE);
    mcu.put(MBAUD, 12).unwrap();
    mcu.put(MCTRLA, ENABLE).unwrap();
    mcu.run_for(4);
    mcu.pin(SDA, Low);
    mcu.pin(SCL, Low);
    mcu.run_for(4);
    mcu.pin(SDA, HighZ);
    assert!(fault(&mut mcu).to_string().contains("float"));
}

/// Section 26.3.2.1: SDASETUP, SDAHOLD and FMPEN "must be configured before
/// enabling the TWI device". The other bits read as 0: section 26.5.1.
#[test]
fn ctrla_is_written_before_the_twi_is_enabled() {
    let mut mcu = chip(IDLE);
    mcu.put(CTRLA, 0xFF).unwrap();
    assert_eq!(mcu.get(CTRLA), 0x1E);
    mcu.put(SCTRLA, ENABLE).unwrap();
    mcu.put(CTRLA, 0x1E).unwrap();
    assert_fault(&mcu.put(CTRLA, 0).unwrap_err(), "TWI0", "TWI.CTRLA");
}

/// Section 26.5.2.
#[test]
fn dbgctrl_has_dbgrun() {
    let mut mcu = chip(IDLE);
    mcu.put(DBGCTRL, 0xFF).unwrap();
    assert_eq!(mcu.get(DBGCTRL), 1);
}
