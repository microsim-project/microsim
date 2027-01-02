//! Tests of SWIO and of what a debugger reaches over it, against the QingKeV2
//! Debug Manual V1.0 ("DM"). The test drives PD1 itself, at the times it says.

use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{TaskCx, Time};

use super::{DATA0, DATA1};
use crate::ch32v003::Standalone;
use crate::testing::*;

/// The clock of the interface, DM section 2.4: "for example, CH32V003 defaults
/// to 3 divisions of the internal high-speed clock 24MHz for its clock, which
/// is 8MHz".
const T: Time = Time::from_ns(125);

const CPBR: u32 = 0x7C;
const CFGR: u32 = 0x7D;
const SHDWCFGR: u32 = 0x7E;
const DMCONTROL: u32 = 0x10;
const DMSTATUS: u32 = 0x11;

/// `eighths` of a period of the clock.
fn periods(eighths: u64) -> Time {
    Time::from_ps(T.as_ps() * eighths / 8)
}

/// The debugger's end of SWIO, which pulls it up.
#[derive(Clone)]
struct Wire {
    cx: TaskCx,
    net: NetId,
    driver: DriverId,
    /// How long a 1 and a 0 are low, how long both are high after that, and how
    /// long a stop bit is.
    one: Time,
    zero: Time,
    high: Time,
    stop: Time,
}

impl Wire {
    async fn drive(&self, drive: Drive, time: Time) {
        self.cx.drive(self.driver, drive);
        self.cx.delay(time).await;
    }

    async fn bit(&self, bit: bool) {
        self.drive(Drive::Low, if bit { self.one } else { self.zero }).await;
        self.drive(Drive::High, self.high).await;
    }

    /// The low `count` bits of `value`, the high one first.
    async fn bits(&self, value: u32, count: u32) {
        for n in (0..count).rev() {
            self.bit(value >> n & 1 != 0).await;
        }
    }

    async fn header(&self, address: u32, writes: bool) {
        self.bits(1 << 8 | address << 1 | u32::from(writes), 9).await;
    }

    async fn stop(&self) {
        self.drive(Drive::PullUp, self.stop).await;
    }

    /// Take 32 bits from the chip: start each, let go, and look at the wire
    /// after as long again as the low level of a 1.
    async fn data(&self) -> u32 {
        let mut value = 0;
        for _ in 0..32 {
            self.drive(Drive::Low, self.one).await;
            self.drive(Drive::PullUp, self.one).await;
            let level = self.cx.level(self.net);
            value = value << 1 | u32::from(level != Level::Low);
            if level == Level::Low {
                self.cx.changed(self.net).await;
                self.cx.delay(self.high).await;
            } else {
                // It has been high since the debugger let go.
                self.cx.delay(self.high - self.one).await;
            }
        }
        value
    }
}

/// A chip and the wire to it.
pub struct Bench {
    pub mcu: Standalone,
    wire: Wire,
}

impl Bench {
    /// A chip whose wire has just become high.
    fn wired() -> Bench {
        let mut mcu = chip();
        let (net, rails) = (mcu.pad("PD1").unwrap(), mcu.rails);
        let mut debugger = mcu.sim.component_build("debugger", None).on(rails);
        let driver = debugger.driver_add(net, Electrical::PLACEHOLDER);
        let cx = debugger.cx();
        let wire = Wire { cx, net, driver, one: T * 2, zero: T * 10, high: T * 4, stop: T * 20 };
        let mut bench = Bench { mcu, wire };
        // Not on an edge of the interface's clock.
        bench
            .run(|wire| async move { wire.drive(Drive::PullUp, Time::from_ns(10_050)).await })
            .unwrap();
        bench
    }

    /// A chip that has its output on.
    fn answering() -> Bench {
        let mut bench = Bench::wired();
        bench.write(SHDWCFGR, 0x5AA5_0400);
        bench.write(CFGR, 0x5AA5_0400);
        bench
    }

    /// One whose debug module is active too.
    pub fn active() -> Bench {
        let mut bench = Bench::answering();
        bench.write(DMCONTROL, 1);
        bench
    }

    /// Do something with the wire. The error is the fault's text.
    fn run<F, T>(&mut self, act: impl FnOnce(Wire) -> F) -> Result<T, String>
    where
        T: Send + 'static,
        F: Future<Output = T> + Send + 'static,
    {
        let (wire, rails) = (self.wire.clone(), self.mcu.rails);
        let mut debugger = self.mcu.sim.component_build("script", None).on(rails);
        let script = debugger.spawn(|_| act(wire));
        while !self.mcu.sim.is_finished(&script) {
            let until = self.mcu.now() + T;
            self.mcu.advance_to(until).map_err(|fault| fault.to_string())?;
        }
        Ok(self.mcu.sim.result_take(&script).expect("it is finished"))
    }

    pub fn write_try(&mut self, address: u32, value: u32) -> Result<(), String> {
        self.run(|wire| async move {
            wire.header(address, true).await;
            wire.bits(value, 32).await;
            wire.stop().await;
        })
    }

    #[track_caller]
    pub fn write(&mut self, address: u32, value: u32) {
        self.write_try(address, value).unwrap();
    }

    pub fn read_try(&mut self, address: u32) -> Result<u32, String> {
        self.run(|wire| async move {
            wire.header(address, false).await;
            let value = wire.data().await;
            wire.stop().await;
            value
        })
    }

    #[track_caller]
    pub fn read(&mut self, address: u32) -> u32 {
        self.read_try(address).unwrap()
    }

    /// The bits `bits`, and a stop bit.
    fn packet(&mut self, bits: &'static [(u32, u32)]) -> Result<(), String> {
        self.run(|wire| async move {
            for &(value, count) in bits {
                wire.bits(value, count).await;
            }
            wire.stop().await;
        })
    }

    /// Hold the wire low for `time`, and then have a stop bit.
    fn low(&mut self, time: Time) {
        let act = |wire: Wire| async move {
            wire.drive(Drive::Low, time).await;
            wire.stop().await;
        };
        self.run(act).unwrap();
    }
}

/// The header of a write to data0, and how many bits it has.
const DATA0_WRITE: (u32, u32) = (1 << 8 | 0x04 << 1 | 1, 9);

/// DM section 2.1: a new packet has a start bit of 1, the address, 1 for a
/// write and the data, each with its high bit first.
#[test]
fn a_new_packet_reads_or_writes_a_register() {
    let mut bench = Bench::active();
    bench.write(0x04, 0x8123_4567);
    bench.write(0x05, 0xFEDC_BA98);
    assert_eq!([DATA0, DATA1].map(|data| read(&mut bench.mcu, data)), [0x8123_4567, 0xFEDC_BA98]);
    set(&mut bench.mcu, DATA0, 0x7BCD_EF01);
    assert_eq!([0x04, 0x05].map(|data| bench.read(data)), [0x7BCD_EF01, 0xFEDC_BA98]);
}

/// DM section 2.1: "read/write bits and register addresses are the same as the
/// most recent New Packet transfer".
#[test]
fn a_bypass_packet_goes_where_the_last_new_one_went() {
    let mut bench = Bench::active();
    bench.write(0x05, 1);
    bench.packet(&[(0, 1), (0x1234_5678, 32)]).unwrap();
    assert_eq!(read(&mut bench.mcu, DATA1), 0x1234_5678);
    assert_eq!(bench.read(0x05), 0x1234_5678);
    set(&mut bench.mcu, DATA1, 5);
    let value = bench.run(|wire| async move {
        wire.bit(false).await;
        wire.data().await
    });
    assert_eq!(value, Ok(5));
}

/// The manual does not say where such a packet goes.
#[test]
fn a_bypass_packet_before_any_new_one_is_refused() {
    let fault = Bench::wired().packet(&[(0, 1)]).unwrap_err();
    assert!(fault.contains("bypass packet"), "{fault}");
}

/// DM section 2.2, normal mode: a 1 is low for T to 4T and a 0 for 6T to 64T,
/// and both are high for T to 16T.
#[test]
fn the_bits_have_the_lengths_of_the_normal_mode() {
    let ranges = [(9, 48, 9), (31, 48, 40), (16, 49, 127), (16, 505, 32)];
    for (n, (one, zero, high)) in (1..).zip(ranges) {
        let mut bench = Bench::active();
        let wire = &mut bench.wire;
        (wire.one, wire.zero, wire.high) = (periods(one), periods(zero), periods(high));
        bench.write(0x04, 0xA5A5_5A00 + n);
        assert_eq!(read(&mut bench.mcu, DATA0), 0xA5A5_5A00 + n, "{one} {zero} {high}");
    }
}

/// DM section 2.2 has nothing between 4T and 6T low, or 16T and 18T high.
#[test]
fn a_level_of_no_bit_is_a_finding() {
    for (low, high) in [(T * 5, T * 4), (T * 2, T * 17)] {
        let mut bench = Bench::wired();
        (bench.wire.one, bench.wire.high) = (low, high);
        let fault = bench.packet(&[(0b11, 2)]).unwrap_err();
        assert!(fault.contains("broke the protocol") && fault.contains("SWIO"), "{fault}");
    }
}

/// DM section 2.2: "a sustained high level of 18T will generate a stop bit".
#[test]
fn a_packet_takes_effect_with_its_stop_bit() {
    let mut bench = Bench::active();
    // The last bit is high for 4T already.
    bench.wire.stop = T * 12;
    bench.write(0x04, 7);
    assert_eq!(read(&mut bench.mcu, DATA0), 0);
    wait(&mut bench.mcu, T * 3);
    assert_eq!(read(&mut bench.mcu, DATA0), 7);
}

/// The manual does not have such a packet.
#[test]
fn a_packet_that_ends_early_does_nothing() {
    let mut bench = Bench::active();
    for packet in [&[DATA0_WRITE], &[DATA0_WRITE, (0x7FFF_FFFF, 31)][..]] {
        bench.packet(packet).unwrap();
        assert_eq!(read(&mut bench.mcu, DATA0), 0, "{packet:?}");
    }
    bench.write(0x04, 3);
    assert_eq!(read(&mut bench.mcu, DATA0), 3);
}

/// DM section 2.1 has one, but not which bits it covers.
#[test]
fn a_parity_bit_is_refused() {
    let mut bench = Bench::active();
    let fault = bench.packet(&[DATA0_WRITE, (0, 32), (0, 1)]).unwrap_err();
    assert!(fault.contains("a parity bit on SWIO"), "{fault}");
}

/// DM section 2.3: CPBR's OUTSTA is 0 after a reset, "the debug slave does not
/// have output function".
#[test]
fn the_chip_sends_nothing_before_its_output_is_on() {
    let mut bench = Bench::wired();
    assert_eq!(bench.read(CPBR), u32::MAX);
}

/// DM section 2.3: version 1, the output on and a division by 2.
#[test]
fn cpbr_shows_the_configuration() {
    assert_eq!(Bench::answering().read(CPBR), 0x0001_0401);
}

/// DM section 2.4, example 2, and 2.2, fast mode: a 1 is low for T to 2T, a 0
/// for 4T to 32T, both are high for T to 8T, and 10T is a stop bit.
#[test]
fn cfgr_sets_the_fast_mode_from_shdwcfgr() {
    let mut bench = Bench::active();
    bench.write(SHDWCFGR, 0x5AA5_0000);
    bench.write(CFGR, 0x5AA5_0003);
    for (one, zero, high) in [(9, 40, 9), (15, 248, 63)] {
        let wire = &mut bench.wire;
        (wire.one, wire.zero, wire.high) = (periods(one), periods(zero), periods(high));
        bench.wire.stop = T * 11;
        // The output is as it was.
        assert_eq!(bench.read(CPBR), 0x0001_0400);
        bench.write(0x04, 0x9669_0FF0);
        assert_eq!(bench.read(0x04), 0x9669_0FF0);
    }
}

/// DM section 2.4: a low level of "more than 32 times the time base" resets the
/// interface, "in IO_FREE mode", which is the only one. The time base is T, or
/// 2T in the normal mode.
#[test]
fn a_long_low_level_resets_the_interface() {
    let mut bench = Bench::active();
    bench.write(SHDWCFGR, 0x5AA5_0000);
    bench.write(CFGR, 0x5AA5_0003);
    bench.low(T * 34);
    // The speed is normal and the output off.
    assert_eq!(bench.read(CPBR), u32::MAX);
    bench.write(SHDWCFGR, 0x5AA5_0400);
    bench.write(CFGR, 0x5AA5_0400);
    assert_eq!(bench.read(CPBR), 0x0001_0401);
    bench.low(T * 62);
    assert_eq!(bench.read(CPBR), 0x0001_0401);
    bench.low(T * 66);
    assert_eq!(bench.read(CPBR), u32::MAX);
}

/// DM section 2.3: the key is 0x5AA5, and "the current version" has the other
/// functions in none of its modes.
#[test]
fn the_configuration_registers_refuse_what_they_do_not_have() {
    let what = [(0x0000_0400, "0x5AA5"), (0x5AA5_0100, "a function"), (0x5AA5_0800, "a function")];
    for register in [CFGR, SHDWCFGR] {
        for (value, text) in what {
            let fault = Bench::wired().write_try(register, value).unwrap_err();
            assert!(fault.contains(text), "{fault}");
        }
        let fault = Bench::answering().read_try(register).unwrap_err();
        assert!(fault.contains("key"), "{fault}");
    }
    let mut bench = Bench::wired();
    bench.write(SHDWCFGR, 0x5AA5_0002);
    let fault = bench.write_try(CFGR, 0x5AA5_0003).unwrap_err();
    assert!(fault.contains("reserved clock division"), "{fault}");
}

/// The manual does not say how the chip sends a 0. PicoRVD, a debugger for the
/// RP2040, has in `singlewire.pio` that the chip "will drive pin low starting
/// immediately and continue for ~800 ns to signal 0". It looks at the wire
/// after 480 ns, and needs it back after 822 ns for the stop bit.
// TODO: measure the length on hardware.
#[test]
fn the_chip_holds_the_wire_low_for_a_0() {
    let mut bench = Bench::active();
    let act = |wire: Wire| async move {
        wire.header(0x04, false).await;
        wire.drive(Drive::Low, T * 2).await;
        wire.stop().await;
    };
    bench.run(act).unwrap();
    let history = bench.mcu.nets().history(bench.mcu.pad("PD1").unwrap());
    let [.., (fell, Level::Low), (rose, Level::High)] = history else { panic!("{history:?}") };
    let held = *rose - *fell;
    assert!(held > T * 5 && held <= T * 6, "{held}");
}

/// The chip reads the wire by PD1's thresholds: CH32V003DS0 V1.8 table 3-16. A
/// Raspberry Pi Pico has a pull-down of at least 50 kΩ on the pin that a debug
/// probe uses, next to the pull-up of 1 kΩ on the wire. Of 3.3 V, 3.24 V are
/// left.
#[test]
fn a_strong_pull_up_outweighs_a_weak_pull_down_on_the_wire() {
    let mut bench = Bench::wired();
    let (net, rails) = (bench.mcu.pad("PD1").unwrap(), bench.mcu.rails);
    let mut board = bench.mcu.sim.component_build("board", None).on(rails);
    for (drive, ohms) in [(Drive::PullUp, 1_000.0), (Drive::PullDown, 50_000.0)] {
        let pulls = Electrical { pull_up: ohms, pull_down: ohms, ..Electrical::PLACEHOLDER };
        let driver = board.driver_add(net, pulls);
        board.drive(driver, drive);
    }
    bench.write(SHDWCFGR, 0x5AA5_0400);
    bench.write(CFGR, 0x5AA5_0400);
    // CPBR has OUTSTA, so the chip answers.
    assert_eq!(bench.read(CPBR), 0x0001_0401);
}

/// A debugger without a pull-up, that lets go of the wire in a packet.
#[test]
fn a_wire_that_floats_in_a_packet_is_a_finding() {
    let mut bench = Bench::wired();
    let act = |wire: Wire| async move {
        wire.drive(Drive::Low, T * 2).await;
        wire.drive(Drive::HighZ, T * 4).await;
    };
    let fault = bench.run(act).unwrap_err();
    assert!(fault.contains("floating") && fault.contains("SWIO"), "{fault}");
}

/// DM tables 3-4 to 3-7, 3-9 and 3-11, of a core that runs: dmstatus has both
/// running bits, AUTHENTICATED and version 2, and hartinfo two dscratch and two
/// data registers, in memory at 0x0F4.
#[test]
fn the_registers_describe_the_module_and_a_core_that_runs() {
    let mut bench = Bench::active();
    let expected = [
        (DMCONTROL, 1),
        (DMSTATUS, 0x0000_0C82),
        (0x12, 0x0021_20F4),
        (0x16, 0x0800_0002),
        (0x18, 0),
        (0x40, 0),
    ];
    for (register, value) in expected {
        assert_eq!(bench.read(register), value, "{register:#x}");
    }
    // minichlink turns off abstractauto before it prints, and a 1 clears a bit
    // of CMDERR.
    bench.write(0x18, 0);
    bench.write(0x16, 0x700);
}

/// Tables 3-1 and 3-4 to 3-11.
#[test]
fn what_the_module_does_not_have_is_refused_by_name() {
    let refused = [
        (DMCONTROL, 0x0000_0005, "reserved bit in dmcontrol"),
        (0x17, 0x00A2_1006, "reserved bit in command"),
        (0x17, 0x0002_1006, "8 or 16 bits"),
        (0x17, 0x0012_1006, "8 or 16 bits"),
        (0x16, 1, "abstractcs"),
        (DMSTATUS, 0, "read-only"),
        (0x13, 0, "does not list"),
    ];
    for (register, value, text) in refused {
        let fault = Bench::active().write_try(register, value).unwrap_err();
        assert!(fault.contains(text), "{fault}");
    }
    for (register, text) in [(0x17, "a read of command"), (0x7F, "does not list")] {
        let fault = Bench::active().read_try(register).unwrap_err();
        assert!(fault.contains(text), "{fault}");
    }
}

/// DM table 3-4: DMACTIVE at 1 is "Debug module works properly", and at 0
/// "Reset debug module".
#[test]
fn dmactive_turns_the_module_on_and_resets_it() {
    let mut bench = Bench::answering();
    let fault = bench.read_try(0x04).unwrap_err();
    assert!(fault.contains("DMACTIVE"), "{fault}");
    let mut bench = Bench::active();
    bench.write(0x04, 1);
    bench.write(DMCONTROL, 0);
    assert_eq!(bench.read(DMCONTROL), 0);
    assert_eq!(read(&mut bench.mcu, DATA0), 0);
}

/// DM tables 3-4, 3-5 and 3-17: the module goes on, and has ANYHAVERESET and
/// ALLHAVERESET until a 1 in ACKHAVERESET clears them.
#[test]
fn a_system_reset_shows_in_dmstatus_until_it_is_acknowledged() {
    let mut bench = Bench::active();
    bench.mcu.reset(Reset::Software).unwrap();
    // The parameter tRSTTEMPO(other) is 300 us.
    wait(&mut bench.mcu, Time::from_us(320));
    assert_eq!(bench.read(DMSTATUS), 0x000C_0C82);
    bench.write(DMCONTROL, 0x1000_0001);
    assert_eq!(bench.read(DMSTATUS), 0x0000_0C82);
}

/// RM section 7.3.2.1: SWCFG at 100 turns the interface off.
#[test]
fn the_chip_does_not_answer_once_pd1_is_a_gpio_pin() {
    let mut bench = Bench::active();
    set(&mut bench.mcu, AFIO_PCFR1, 0b100 << 24);
    assert_eq!(bench.read(CPBR), u32::MAX);
    set(&mut bench.mcu, AFIO_PCFR1, 0);
    assert_eq!(bench.read(CPBR), 0x0001_0401);
}

/// DM section 2.4: the clock of the interface is the HSI's.
#[test]
fn the_chip_does_not_answer_with_the_hsi_off() {
    let mut bench = Bench::active();
    crystal_add(&mut bench.mcu, 24 * MHZ);
    set(&mut bench.mcu, AFIO_PCFR1, 1 << 15);
    let ctlr = read(&mut bench.mcu, RCC_CTLR);
    set(&mut bench.mcu, RCC_CTLR, ctlr | 1 << 16);
    wait(&mut bench.mcu, Time::from_ms(10));
    set(&mut bench.mcu, RCC_CFGR0, 1);
    set(&mut bench.mcu, RCC_CTLR, (ctlr | 1 << 16) & !1);
    wait(&mut bench.mcu, Time::from_us(10));
    assert_eq!(bench.read(CPBR), u32::MAX);
    set(&mut bench.mcu, RCC_CTLR, ctlr | 1 << 16 | 1);
    wait(&mut bench.mcu, Time::from_us(100));
    assert_eq!(bench.read(CPBR), 0x0001_0401);
    assert!(bench.mcu.read(DATA0, Size::Word).is_ok());
}
