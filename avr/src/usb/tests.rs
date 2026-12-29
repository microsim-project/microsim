//! The USB controller at its registers, from Atmel-7766J chapters 21 and 22,
//! and Atmel-7799E chapters 20 and 21 for the controller without a VBUS pad.

use microsim_core::FindingKind;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::sim::{Clock, Effect, Sim};

use super::*;
use crate::pll::UsbClock;

/// The controller as on the ATmega32U4 at 16 MHz, with a net for its VBUS
/// pad that the bench drives.
struct Bench {
    sim: Sim,
    clock: Clock,
    usb: Usb,
    shared: Shared,
    dp: DriverId,
    dm: DriverId,
    vbus: DriverId,
    findings: Vec<Finding<()>>,
}

fn bench() -> Bench {
    bench_of(Kind::WithVbus)
}

/// The controller of `kind`, as on the ATmega32U4 or the ATmega16U2. The
/// VBUS pad's net is there either way, and the controller has it only if
/// `kind` has the pad.
fn bench_of(kind: Kind) -> Bench {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let pad = sim.nets_mut().add("VBUS");
    let vbus = sim.nets_mut().driver_add(pad, bench, Electrical::PLACEHOLDER);
    let [dp, dm] = ["D+", "D-"].map(|name| sim.nets_mut().add(name));
    let [dp_pull_up, dm_pull_up] =
        [dp, dm].map(|net| sim.nets_mut().driver_add(net, bench, PULL_UP));
    let layout = Layout::as_on_the_atmega328p();
    let (vectors, pad) = match kind {
        Kind::WithVbus => (Vectors::as_on_the_atmega32u4(), Some(pad)),
        Kind::WithoutVbus => (VECTORS_WITHOUT_VBUS, None),
    };
    let [attached, wake_up, heard] =
        ["ATTACHED", "WAKE-UP", "HEARD"].map(|name| sim.nets_mut().add(name));
    let [attached, wake_up] = [attached, wake_up]
        .map(|net| sim.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER));
    let pads = Pads { dp, dm, dp_pull_up, dm_pull_up, vbus: pad, attached, wake_up, heard };
    let usb = Usb::placed(kind, layout, vectors, pads);
    let [dp, dm] =
        [dp, dm].map(|net| sim.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER));
    let clock = Clock::new(16_000_000);
    let usb_endpoints = Endpoints::new(kind.dpram());
    let shared = Shared { usb_endpoints, ..Shared::default() };
    Bench { sim, clock, usb, shared, dp, dm, vbus, findings: Vec::new() }
}

impl Bench {
    /// Act on the controller at `cycle`.
    fn at<T>(&mut self, cycle: u64, act: impl FnOnce(&mut Usb, &mut BusCx) -> T) -> T {
        let mut effects = Vec::new();
        let cx = BusCx::new(cycle, self.sim.nets(), &self.clock, &mut effects);
        let mut cx = cx.with_shared(&mut self.shared);
        let result = act(&mut self.usb, &mut cx);
        for effect in effects {
            match effect {
                Effect::Finding(finding) => self.findings.push(finding),
                Effect::Drive { driver, drive, time } => {
                    self.sim.nets_mut().drive(driver, drive, time);
                }
                _ => {}
            }
        }
        result
    }

    fn read(&mut self, addr: u16, cycle: u64) -> Result<u8, PeripheralFault> {
        self.at(cycle, |usb, cx| usb.read(addr, cx))
    }

    fn write(&mut self, addr: u16, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        self.at(cycle, |usb, cx| usb.write(addr, value, cx))
    }

    /// Drive the VBUS pad at `cycle`, and let the controller take it up
    /// then, as its `async` function does.
    fn vbus(&mut self, drive: Drive, cycle: u64) {
        self.sim.nets_mut().drive(self.vbus, drive, self.clock.time_of_edge(cycle));
        self.at(cycle, Usb::catch_up);
    }

    /// The controller of `kind` with its clock from the PLL, attached to the
    /// bus at cycle 3.
    fn attached(kind: Kind) -> Bench {
        let mut bench = Bench::enabled_of(kind);
        bench.at(0, |_, cx| {
            bus::clock_from_pll(
                cx,
                UsbClock::Runs { hz: 48_000_000, from: Time::ZERO, is_rc: false },
            );
        });
        if kind == Kind::WithVbus {
            bench.write(USBCON, USBCON_USBE | USBCON_OTGPADE, 1).unwrap();
            bench.vbus(Drive::High, 1);
        }
        bench.bus(Drive::HighZ, Drive::PullDown, 2);
        bench.write(UDCON, 0, 3).unwrap();
        bench
    }

    /// Have the controller's side of the bus have heard something by `cycle`,
    /// and let the registers take it up then.
    fn hear(&mut self, heard: Heard, cycle: u64) {
        self.shared.usb.heard.push(heard);
        self.at(cycle, Usb::catch_up);
    }

    /// Drive D+ and D- at `cycle`, and let the controller take it up then.
    fn bus(&mut self, dp: Drive, dm: Drive, cycle: u64) {
        let time = self.clock.time_of_edge(cycle);
        self.sim.nets_mut().drive(self.dp, dp, time);
        self.sim.nets_mut().drive(self.dm, dm, time);
        self.at(cycle, Usb::catch_up);
    }

    /// What the controller's pull-up on D+ does.
    fn pull_up(&self) -> Drive {
        self.sim.nets().drive_of(self.usb.pads.dp_pull_up)
    }

    /// What the controller's pull-ups on D+ and D- do.
    fn pull_ups(&self) -> [Drive; 2] {
        let Pads { dp_pull_up, dm_pull_up, .. } = self.usb.pads;
        [dp_pull_up, dm_pull_up].map(|driver| self.sim.nets().drive_of(driver))
    }

    /// The controller enabled, with its clock running.
    fn enabled() -> Bench {
        Bench::enabled_of(Kind::WithVbus)
    }

    /// The controller of `kind` enabled, with its clock running.
    fn enabled_of(kind: Kind) -> Bench {
        let mut bench = bench_of(kind);
        bench.write(USBCON, USBCON_USBE, 0).unwrap();
        bench
    }
}

/// The ATmega16U2's vectors, USB General and USB Endpoint, which Atmel-7799E
/// table 11-1 numbers 12 and 13 from 1.
const VECTORS_WITHOUT_VBUS: Vectors = Vectors { general: 11, endpoint: 12 };

/// Sections 21.13.1 and 22.18.1 give the registers' values after reset:
/// FRZCLK set in USBCON, ID in USBSTA, which "is always read as 1", DETACH
/// in UDCON, and 0 in the others. Section 22.2: "Note that DETACH is set."
///
/// The text of UDIEN's EORSTE says "This bit is set after a reset", but
/// the register's table gives it as 0 after reset. No hardware test settles
/// which: the model follows the table.
#[test]
fn the_registers_reset_as_the_datasheet_gives() {
    let mut bench = bench();
    let expected = [
        (UHWCON, 0),
        (USBCON, 0b0010_0000),
        (USBSTA, 0b10),
        (USBINT, 0),
        (UDCON, 0b1),
        (UDINT, 0),
        (UDIEN, 0),
    ];
    for (addr, value) in expected {
        assert_eq!(bench.read(addr, 0), Ok(value), "{addr:#x}");
    }
    let mut bench = Bench::enabled();
    for addr in [UDADDR, UDFNUML, UDFNUMH, UDMFN] {
        assert_eq!(bench.read(addr, 0), Ok(0), "{addr:#x}");
    }
}

/// Section 21.11: the VBUS bit "is set when "Session_valid" signal is
/// active", and VBUSTI "is set each time the VBUS state changes", when the
/// pad rises and when it falls. Section 21.13.1: OTGPADE enables the pad,
/// which works "even if the USB macro is disable".
#[test]
fn vbus_follows_the_pad_and_each_change_sets_vbusti() {
    let mut bench = bench();
    bench.vbus(Drive::Low, 0);
    bench.write(USBCON, USBCON_FRZCLK | USBCON_OTGPADE, 0).unwrap();
    assert_eq!(bench.read(USBSTA, 1), Ok(USBSTA_ID));
    assert_eq!(bench.read(USBINT, 1), Ok(0));
    bench.vbus(Drive::High, 10);
    assert_eq!(bench.read(USBSTA, 10), Ok(USBSTA_ID | USBSTA_VBUS));
    assert_eq!(bench.read(USBINT, 10), Ok(USBINT_VBUSTI));
    bench.write(USBINT, 0, 11).unwrap();
    bench.vbus(Drive::Low, 20);
    assert_eq!(bench.read(USBSTA, 20), Ok(USBSTA_ID));
    assert_eq!(bench.read(USBINT, 20), Ok(USBINT_VBUSTI));
}

/// Section 21.13.1: OTGPADE enables the VBUS pad. The datasheet does not say
/// what VBUS reads while the pad is disabled. On an ATmega32U4 on a Pro Micro
/// board it reads 0, and enabling the pad with VBUS present sets VBUSTI.
#[test]
fn enabling_the_pad_with_vbus_present_sets_vbusti() {
    let mut bench = bench();
    bench.vbus(Drive::High, 0);
    assert_eq!(bench.read(USBSTA, 1), Ok(USBSTA_ID));
    assert_eq!(bench.read(USBINT, 1), Ok(0));
    bench.write(USBCON, USBCON_FRZCLK | USBCON_OTGPADE, 2).unwrap();
    assert_eq!(bench.read(USBSTA, 2), Ok(USBSTA_ID | USBSTA_VBUS));
    assert_eq!(bench.read(USBINT, 2), Ok(USBINT_VBUSTI));
}

/// A VBUS pad that floats reads as low, and is a finding: the model does
/// not know the pad's pull resistors (figure 21-13).
#[test]
fn a_floating_vbus_pad_is_a_finding() {
    let mut bench = bench();
    bench.write(USBCON, USBCON_FRZCLK | USBCON_OTGPADE, 0).unwrap();
    assert_eq!(bench.read(USBSTA, 1), Ok(USBSTA_ID));
    let kinds: Vec<_> = bench.findings.iter().map(|finding| finding.kind).collect();
    assert_eq!(kinds, [FindingKind::FloatingInput]);
}

/// Figure 21-9: VBUSTI requests the USB General interrupt, vector 10
/// counted from 0 (table 9-1), while VBUSTE is set, from the edge after the
/// one that raised it. Section 21.13.1: VBUSTI "shall be cleared by
/// software", so entering the handler leaves it set.
#[test]
fn vbusti_requests_the_general_interrupt_while_vbuste_is_set() {
    let mut bench = bench();
    bench.vbus(Drive::Low, 0);
    bench.write(USBCON, USBCON_FRZCLK | USBCON_OTGPADE, 0).unwrap();
    bench.vbus(Drive::High, 10);
    assert_eq!(bench.usb.interrupts(11), 0, "VBUSTE is clear");
    bench.write(USBCON, USBCON_FRZCLK | USBCON_OTGPADE | USBCON_VBUSTE, 11).unwrap();
    assert_eq!(bench.usb.interrupts(11), 1 << 10);
    bench.usb.acknowledge(10);
    assert_eq!(bench.usb.interrupts(12), 1 << 10);
    bench.write(USBINT, 0, 12).unwrap();
    assert_eq!(bench.usb.interrupts(13), 0);
}

/// Figure 21-9: with VBUSTE set before, VBUSTI requests the interrupt from
/// the edge after the one that raised it.
#[test]
fn vbusti_is_seen_from_the_edge_after_it_is_raised() {
    let mut bench = bench();
    bench.vbus(Drive::Low, 0);
    bench.write(USBCON, USBCON_FRZCLK | USBCON_OTGPADE | USBCON_VBUSTE, 0).unwrap();
    bench.vbus(Drive::High, 10);
    assert_eq!(bench.usb.interrupts(10), 0);
    assert_eq!(bench.usb.interrupts(11), 1 << 10);
}

/// Section 22.18.1: the flags of UDINT "shall be cleared by software.
/// Setting by software has no effect." UDIEN holds their enables.
#[test]
fn udints_flags_cannot_be_set_by_software() {
    let mut bench = Bench::enabled();
    bench.write(UDINT, UDINT_FLAGS, 0).unwrap();
    assert_eq!(bench.read(UDINT, 0), Ok(0));
    bench.write(UDIEN, UDINT_FLAGS, 0).unwrap();
    assert_eq!(bench.read(UDIEN, 0), Ok(UDINT_FLAGS));
    assert_eq!(bench.usb.interrupts(1), 0, "no flag is set");
}

/// Section 21.7.3: with FRZCLK set, "it is still possible to access to the
/// following registers: USBCON, USBSTA, USBINT, UDCON (detach, ..), UDINT,
/// UDIEN". Section 21.13.1: clearing USBE disables "the USB controller
/// clock inputs" too. The datasheet does not say what an access to the
/// other registers does then: it faults, but for those of the next test.
#[test]
fn registers_that_need_the_clock_fault_while_it_is_stopped() {
    let fault = |what| Err(PeripheralFault::Undefined { what });
    for usbcon in [USBCON_USBE | USBCON_FRZCLK, USBCON_FRZCLK, 0] {
        let mut bench = bench();
        bench.write(USBCON, usbcon, 0).unwrap();
        assert_eq!(bench.read(UDADDR, 0), fault(STOPPED_UDADDR), "{usbcon:#x}");
        assert_eq!(
            bench.write(UDADDR, 5, 0),
            Err(PeripheralFault::Undefined { what: STOPPED_UDADDR })
        );
        assert_eq!(bench.read(UDFNUML, 0), fault(STOPPED_UDFNUM), "{usbcon:#x}");
        assert_eq!(bench.read(UDFNUMH, 0), fault(STOPPED_UDFNUM), "{usbcon:#x}");
        assert_eq!(bench.read(UDMFN, 0), fault(STOPPED_UDMFN), "{usbcon:#x}");
        let frozen = usbcon & USBCON_USBE != 0;
        for addr in UEINTX..=UEINT {
            if !frozen || addr == UEDATX {
                assert_eq!(bench.read(addr, 0), fault(STOPPED_ENDPOINTS), "{addr:#x}");
            }
            if !frozen || addr != UENUM {
                assert_eq!(
                    bench.write(addr, 0, 0),
                    Err(PeripheralFault::Undefined { what: STOPPED_ENDPOINTS })
                );
            }
        }
        assert_eq!(bench.findings, []);
        for addr in [USBCON, USBSTA, USBINT, UDCON, UDINT, UDIEN] {
            assert!(bench.read(addr, 0).is_ok(), "{addr:#x}");
        }
    }
}

/// Section 21.7.3 leaves the endpoints' registers out of those accessible with
/// FRZCLK set. An ATmega32U4 on a Pro Micro board reads those of the selected
/// endpoint all the same, and loses a write of UENUM, for good.
#[test]
fn with_the_clock_frozen_the_endpoints_are_read_and_not_selected() {
    let mut bench = Bench::enabled();
    bench.write(UENUM, 3, 0).unwrap();
    bench.write(USBCON, USBCON_USBE | USBCON_FRZCLK, 0).unwrap();
    for addr in (UEINTX..=UEINT).filter(|addr| *addr != UEDATX) {
        assert!(bench.read(addr, 0).is_ok(), "{addr:#x}");
    }
    bench.write(UENUM, 3, 0).unwrap();
    assert_eq!(bench.findings, []);
    bench.write(UENUM, 1, 0).unwrap();
    let time = bench.findings[0].time;
    assert_eq!(bench.findings, [Finding::undefined_register(time, FROZEN_UENUM)]);
    assert_eq!(bench.read(UENUM, 0), Ok(3));
    bench.write(USBCON, USBCON_USBE, 0).unwrap();
    assert_eq!(bench.read(UENUM, 0), Ok(3));
}

/// Section 22.2: with USBE clear the device is held in reset. The datasheet
/// does not say whether its registers take a write then: one that would change
/// them faults.
#[test]
fn changing_the_device_while_it_is_disabled_faults() {
    let mut bench = bench();
    let fault = |what| Err(PeripheralFault::Undefined { what });
    assert_eq!(bench.write(UDCON, 0, 0), fault(DISABLED_UDCON));
    assert_eq!(bench.write(UDCON, UDCON_DETACH | UDCON_RSTCPU, 0), fault(DISABLED_UDCON));
    assert_eq!(bench.write(UDIEN, UDINT_SOFI, 0), fault(DISABLED_UDIEN));
}

/// A write of what the registers hold in reset gives the same whether or not
/// they take it. LUFA makes such writes of UDIEN and UDINT as it starts.
#[test]
fn writing_the_device_its_reset_values_while_it_is_disabled_does_nothing() {
    let mut bench = bench();
    for (addr, value) in [(UDCON, UDCON_DETACH), (UDINT, 0), (UDIEN, 0)] {
        bench.write(addr, value, 0).unwrap();
        assert_eq!(bench.read(addr, 0), Ok(value), "{addr:#x}");
    }
}

/// Section 21.6.2: clearing USBE "acts as an hardware reset", and section
/// 22.2 resets the device's registers, "Note that DETACH is set". Section
/// 22.18.1: RSTCPU "is reset when the USB controller is disabled". Section
/// 22.7: ADDEN is cleared "when the macro is disabled (USBE cleared)".
#[test]
fn clearing_usbe_resets_the_device() {
    let mut bench = Bench::enabled();
    bench.write(UDCON, UDCON_RSTCPU | UDCON_DETACH, 0).unwrap();
    bench.write(UDIEN, UDINT_FLAGS, 0).unwrap();
    bench.write(UDADDR, 5, 0).unwrap();
    bench.write(UDADDR, UDADDR_ADDEN | 5, 0).unwrap();
    bench.write(USBCON, USBCON_FRZCLK, 1).unwrap();
    bench.write(USBCON, USBCON_USBE, 2).unwrap();
    assert_eq!(bench.read(UDCON, 2), Ok(UDCON_DETACH));
    assert_eq!(bench.read(UDIEN, 2), Ok(0));
    assert_eq!(bench.read(UDADDR, 2), Ok(0));
}

/// Section 22.18.1: ADDEN is set by writing 1, and "Clearing by software
/// has no effect". Section 22.7: the firmware "records that address in
/// UADD, but keep ADDEN cleared", then sets ADDEN.
///
/// The register's table marks ADDEN write-only, but has hardware clear it,
/// which only something that reads it back could tell. The model reads it
/// back.
#[test]
fn adden_is_set_after_uadd_and_not_cleared_by_software() {
    let mut bench = Bench::enabled();
    bench.write(UDADDR, 0x2A, 0).unwrap();
    assert_eq!(bench.read(UDADDR, 0), Ok(0x2A));
    bench.write(UDADDR, UDADDR_ADDEN | 0x2A, 0).unwrap();
    assert_eq!(bench.read(UDADDR, 0), Ok(UDADDR_ADDEN | 0x2A));
    bench.write(UDADDR, 0x2A, 0).unwrap();
    assert_eq!(bench.read(UDADDR, 0), Ok(UDADDR_ADDEN | 0x2A));
}

/// Section 22.7: "ADDEN and UADD shall not be written at the same time". LUFA
/// writes them so once the status stage is over, and Arduino's firmware for the
/// Uno's ATmega16U2, which is built with it, takes its address on hardware. The
/// hardware wins: the write takes both.
#[test]
fn a_write_of_uadd_and_adden_together_takes_both() {
    let mut bench = Bench::enabled();
    bench.write(UDADDR, UDADDR_ADDEN | 0x2A, 0).unwrap();
    assert_eq!(bench.read(UDADDR, 0), Ok(UDADDR_ADDEN | 0x2A));
}

/// Sections 21.13.1 and 22.18.1: reserved bits are not to be set, "Do not
/// set these bits" or "Do not modify these bits". Setting one faults.
/// USBSTA, UDFNUM and UDMFN are read-only, and writing them does nothing.
#[test]
fn setting_a_reserved_bit_faults_and_read_only_registers_stay() {
    let mut bench = Bench::enabled();
    let fault = |what| Err(PeripheralFault::Undefined { what });
    for bit in 1..8 {
        assert_eq!(bench.write(UHWCON, 1 << bit, 0), fault("setting a reserved bit of UHWCON"));
        assert_eq!(bench.write(USBINT, 1 << bit, 0), fault("setting a reserved bit of USBINT"));
    }
    for bit in [6, 3, 2, 1] {
        let value = USBCON_USBE | 1 << bit;
        assert_eq!(bench.write(USBCON, value, 0), fault("setting a reserved bit of USBCON"));
    }
    for bit in 4..8 {
        let value = UDCON_DETACH | 1 << bit;
        assert_eq!(bench.write(UDCON, value, 0), fault("setting a reserved bit of UDCON"));
    }
    for bit in [7, 1] {
        assert_eq!(bench.write(UDINT, 1 << bit, 0), fault("setting a reserved bit of UDINT"));
        assert_eq!(bench.write(UDIEN, 1 << bit, 0), fault("setting a reserved bit of UDIEN"));
    }
    bench.write(UHWCON, UHWCON_UVREGE, 0).unwrap();
    assert_eq!(bench.read(UHWCON, 0), Ok(UHWCON_UVREGE));
    for addr in [USBSTA, UDFNUML, UDFNUMH, UDMFN] {
        bench.write(addr, 0xFF, 0).unwrap();
    }
    assert_eq!(bench.read(USBSTA, 0), Ok(USBSTA_ID));
    assert_eq!(bench.read(UDFNUML, 0), Ok(0));
    assert_eq!(bench.read(UDMFN, 0), Ok(0));
}

/// Section 21.8: LSM selects "an internal pull up on D- (Low Speed mode) or D+
/// (Full Speed mode)". Section 22.18.1: the pull-up is on once the device
/// attaches.
#[test]
fn lsm_selects_the_line_that_the_device_pulls_up() {
    let mut bench = Bench::enabled();
    bench.write(USBCON, USBCON_USBE | USBCON_OTGPADE, 1).unwrap();
    bench.vbus(Drive::High, 1);
    let off = [Drive::HighZ; 2];
    let speeds = [
        (UDCON_LSM, [Drive::HighZ, Drive::PullUp]),
        (0, [Drive::PullUp, Drive::HighZ]),
        (UDCON_LSM, [Drive::HighZ, Drive::PullUp]),
    ];
    for (cycle, (lsm, on)) in (10..).step_by(10).zip(speeds) {
        bench.write(UDCON, lsm | UDCON_DETACH, cycle).unwrap();
        assert_eq!(bench.pull_ups(), off);
        bench.write(UDCON, lsm, cycle + 1).unwrap();
        assert_eq!(bench.pull_ups(), on);
        assert_eq!(bench.read(UDCON, cycle + 1), Ok(lsm));
    }
    // Section 22.2: the reset of the device detaches it and selects full speed.
    bench.write(USBCON, USBCON_FRZCLK, 40).unwrap();
    assert_eq!(bench.pull_ups(), off);
    assert_eq!(bench.read(UDCON, 40), Ok(UDCON_DETACH));
}

/// The datasheet does not say what LSM does to a device that is attached:
/// changing it faults.
#[test]
fn changing_the_speed_of_an_attached_device_faults() {
    let fault = Err(PeripheralFault::Undefined { what: ATTACHED_SPEED });
    let mut bench = Bench::attached(Kind::WithVbus);
    assert_eq!(bench.write(UDCON, UDCON_LSM, 4), fault);
    bench.write(UDCON, UDCON_LSM | UDCON_DETACH, 5).unwrap();
    bench.write(UDCON, UDCON_LSM, 6).unwrap();
    assert_eq!(bench.write(UDCON, 0, 7), fault);
}

/// Section 22.8: WAKEUPI is raised by "non-idle patterns on the data lines". A
/// low-speed bus idles with D- high and D+ low (USB 2.0 section 7.1.7.1), so
/// both a K and the SE0 of a keep-alive are such.
#[test]
fn at_low_speed_the_bus_idles_with_d_minus_high() {
    let mut bench = Bench::attached(Kind::WithVbus);
    bench.write(UDCON, UDCON_DETACH, 4).unwrap();
    bench.bus(Drive::PullDown, Drive::HighZ, 5);
    bench.write(UDCON, UDCON_LSM, 6).unwrap();
    bench.write(UDINT, 0, 7).unwrap();
    assert_eq!(bench.read(UDINT, 8), Ok(0), "the pull-up is no signalling");
    let signals = [(Drive::High, Drive::Low), (Drive::Low, Drive::Low)];
    for (cycle, (dp, dm)) in (10..).step_by(10).zip(signals) {
        bench.bus(dp, dm, cycle);
        assert_eq!(bench.read(UDINT, cycle), Ok(UDINT_WAKEUPI));
        bench.bus(Drive::Low, Drive::High, cycle + 1);
        bench.write(UDINT, 0, cycle + 2).unwrap();
        assert_eq!(bench.read(UDINT, cycle + 3), Ok(0), "J is idle");
    }
}

/// Section 22.2: "The D+ or D- pull-up will be activated as soon as the DETACH
/// bit is cleared and VBUS is present." Section 21.11: "The USB peripheral
/// cannot attach to the bus while VBUS bit is not set."
#[test]
fn the_pull_up_is_on_while_detach_is_clear_and_vbus_is_set() {
    let mut bench = Bench::enabled();
    bench.vbus(Drive::Low, 0);
    bench.write(UDCON, 0, 1).unwrap();
    assert_eq!(bench.pull_up(), Drive::HighZ, "OTGPADE is clear");
    bench.write(USBCON, USBCON_USBE | USBCON_OTGPADE, 2).unwrap();
    assert_eq!(bench.pull_up(), Drive::HighZ, "VBUS is low");
    bench.vbus(Drive::High, 3);
    assert_eq!(bench.pull_up(), Drive::PullUp);
    bench.vbus(Drive::Low, 4);
    assert_eq!(bench.pull_up(), Drive::HighZ);
    bench.vbus(Drive::High, 5);
    bench.write(UDCON, UDCON_DETACH, 6).unwrap();
    assert_eq!(bench.pull_up(), Drive::HighZ, "DETACH is set");
}

/// Atmel-7799E section 21.2, of the controller without a VBUS pad: "The D+
/// pull-up will be activated as soon as the DETACH bit is cleared." Section
/// 21.9: "setting DETACH will disconnect the pull-up on the D+".
#[test]
fn without_vbus_the_pull_up_is_on_while_detach_is_clear() {
    let mut bench = Bench::enabled_of(Kind::WithoutVbus);
    assert_eq!(bench.pull_up(), Drive::HighZ);
    bench.write(UDCON, 0, 1).unwrap();
    assert_eq!(bench.pull_up(), Drive::PullUp);
    bench.write(UDCON, UDCON_DETACH, 2).unwrap();
    assert_eq!(bench.pull_up(), Drive::HighZ);
}

/// Section 22.2: clearing USBE resets the device, "Note that DETACH is set",
/// and "the D+ or D- pull up are not activated". Section 21.7.3: UDCON's DETACH
/// can be written with FRZCLK set.
#[test]
fn clearing_usbe_detaches_and_frzclk_does_not() {
    let mut bench = Bench::enabled_of(Kind::WithoutVbus);
    bench.write(USBCON, USBCON_USBE | USBCON_FRZCLK, 1).unwrap();
    bench.write(UDCON, 0, 2).unwrap();
    assert_eq!(bench.pull_up(), Drive::PullUp);
    bench.write(USBCON, USBCON_FRZCLK, 3).unwrap();
    assert_eq!(bench.pull_up(), Drive::HighZ);
}

/// Section 22.8: WAKEUPI is raised "as soon as there are non-idle patterns on
/// the data lines", and SUSPI and WAKEUPI each clear the other. What the bus
/// does while the device is detached raises neither.
#[test]
fn suspi_and_wakeupi_clear_each_other() {
    let mut bench = Bench::attached(Kind::WithoutVbus);
    bench.hear(Heard::Suspend, 4);
    assert_eq!(bench.read(UDINT, 4), Ok(UDINT_SUSPI));
    bench.bus(Drive::Low, Drive::High, 5);
    assert_eq!(bench.read(UDINT, 5), Ok(UDINT_WAKEUPI));
    bench.bus(Drive::HighZ, Drive::PullDown, 6);
    bench.hear(Heard::Suspend, 7);
    assert_eq!(bench.read(UDINT, 7), Ok(UDINT_SUSPI));

    let mut bench = Bench::enabled_of(Kind::WithoutVbus);
    bench.bus(Drive::Low, Drive::High, 1);
    bench.hear(Heard::EndOfReset, 2);
    assert_eq!(bench.read(UDINT, 2), Ok(0));
}

/// An ATmega32U4 on a Pro Micro board that slept through a resume with FRZCLK
/// clear has WAKEUPI clear as the watchdog wakes it. The next signal on the bus
/// sets it.
#[test]
fn what_the_bus_did_in_a_sleep_with_frzclk_clear_is_lost() {
    let mode = Some(sleep::Mode::PowerDown.code());
    let mut bench = Bench::attached(Kind::WithVbus);
    bench.at(4, |usb, cx| Registers::sleep(usb, mode, cx)).unwrap();
    bench.bus(Drive::Low, Drive::High, 5);
    bench.bus(Drive::HighZ, Drive::PullDown, 6);
    bench.at(7, |usb, cx| Registers::sleep(usb, None, cx)).unwrap();
    assert_eq!(bench.read(UDINT, 8), Ok(0));
    bench.bus(Drive::Low, Drive::High, 9);
    assert_eq!(bench.read(UDINT, 9), Ok(UDINT_WAKEUPI));
}

/// Section 22.17, figure 22-4: a flag of UDINT requests the USB General
/// interrupt while its enable in UDIEN is set. One raised at one clock edge is
/// seen from the next on, as the timers' flags are.
#[test]
fn udints_flags_request_the_interrupt_from_the_edge_after() {
    let general = 1 << VECTORS_WITHOUT_VBUS.general;
    let flags = [
        (Heard::EndOfReset, UDINT_EORSTI),
        (Heard::StartOfFrame(7), UDINT_SOFI),
        (Heard::Suspend, UDINT_SUSPI),
        (Heard::EndOfResume, UDINT_EORSMI),
    ];
    for (heard, flag) in flags {
        let mut bench = Bench::attached(Kind::WithoutVbus);
        bench.write(UDIEN, UDINT_FLAGS & !flag, 3).unwrap();
        bench.hear(heard, 4);
        assert_eq!(bench.read(UDINT, 4), Ok(flag), "{heard:?}");
        assert_eq!(bench.usb.interrupts(5), 0, "{heard:?} is not enabled");
        bench.write(UDINT, 0, 5).unwrap();
        bench.write(UDIEN, flag, 5).unwrap();
        bench.hear(heard, 6);
        assert_eq!([6, 7].map(|cycle| bench.usb.interrupts(cycle)), [0, general], "{heard:?}");
    }
}

/// Atmel-7799E section 21.18.2: clearing each flag but WAKEUPI needs "USB
/// clocks must be enabled before". It faults otherwise, where the flag is set.
#[test]
fn without_vbus_clearing_a_flag_needs_the_clock() {
    let mut bench = Bench::attached(Kind::WithoutVbus);
    bench.hear(Heard::EndOfReset, 4);
    bench.bus(Drive::Low, Drive::High, 5);
    bench.write(USBCON, USBCON_USBE | USBCON_FRZCLK, 6).unwrap();
    bench.write(UDINT, UDINT_EORSTI, 7).unwrap();
    assert_eq!(bench.read(UDINT, 7), Ok(UDINT_EORSTI));
    let fault = PeripheralFault::Undefined { what: STOPPED_FLAG };
    assert_eq!(bench.write(UDINT, 0, 8), Err(fault));
    bench.write(USBCON, USBCON_USBE, 9).unwrap();
    bench.write(UDINT, 0, 10).unwrap();
    assert_eq!(bench.read(UDINT, 10), Ok(0));
}

/// Atmel-7766J section 22.18.1 says of WAKEUPI that "USB clock inputs must be
/// enabled before" it is cleared. But the algorithm of section 6.10.2 clears it
/// first and unfreezes the clock last, which the model allows.
#[test]
fn with_vbus_wakeupi_can_be_cleared_with_the_clock_frozen() {
    let mut bench = Bench::attached(Kind::WithVbus);
    bench.write(USBCON, USBCON_USBE | USBCON_OTGPADE | USBCON_FRZCLK, 4).unwrap();
    bench.bus(Drive::Low, Drive::High, 5);
    assert_eq!(bench.read(UDINT, 5), Ok(UDINT_WAKEUPI));
    bench.write(UDINT, 0, 6).unwrap();
    assert_eq!(bench.read(UDINT, 6), Ok(0));
}

/// Atmel-7799E sections 20.10.1, 20.10.3 and 21.18.1 give the registers of
/// the controller without a VBUS pad after reset: FRZCLK set in USBCON,
/// DETACH in UDCON, and 0 in REGCR and the others.
#[test]
fn without_vbus_the_registers_reset_as_atmel_7799e_gives() {
    let mut bench = bench_of(Kind::WithoutVbus);
    let expected = [(REGCR, 0), (USBCON, 0b0010_0000), (UDCON, 0b1), (UDINT, 0), (UDIEN, 0)];
    for (addr, value) in expected {
        assert_eq!(bench.read(addr, 0), Ok(value), "{addr:#x}");
    }
    let mut bench = Bench::enabled_of(Kind::WithoutVbus);
    for addr in [UDADDR, UDFNUML, UDFNUMH, UDMFN] {
        assert_eq!(bench.read(addr, 0), Ok(0), "{addr:#x}");
    }
}

/// Atmel-7799E section 20.10.3: REGCR's REGDIS is read and written, and
/// bits 7 to 1 are reserved. Setting one faults. The register belongs to
/// the regulator, so it is there with the controller disabled and its clock
/// frozen.
#[test]
fn regcr_holds_regdis_and_its_reserved_bits_fault() {
    let mut bench = bench_of(Kind::WithoutVbus);
    bench.write(REGCR, 1, 0).unwrap();
    assert_eq!(bench.read(REGCR, 0), Ok(1));
    for bit in 1..8 {
        let fault = Err(PeripheralFault::Undefined { what: "setting a reserved bit of REGCR" });
        assert_eq!(bench.write(REGCR, 1 << bit, 0), fault);
    }
    bench.write(REGCR, 0, 0).unwrap();
    assert_eq!(bench.read(REGCR, 0), Ok(0));
}

/// Atmel-7799E section 20.10.1: USBCON has USBE at bit 7 and FRZCLK at bit
/// 5. Bits 6 and 4 to 0 are reserved, OTGPADE and VBUSTE among them, and
/// setting one faults.
#[test]
fn without_vbus_usbcon_has_only_usbe_and_frzclk() {
    let mut bench = Bench::enabled_of(Kind::WithoutVbus);
    for bit in [6, 4, 3, 2, 1, 0] {
        let fault = Err(PeripheralFault::Undefined { what: "setting a reserved bit of USBCON" });
        assert_eq!(bench.write(USBCON, USBCON_USBE | 1 << bit, 0), fault, "bit {bit}");
    }
    bench.write(USBCON, USBCON_USBE | USBCON_FRZCLK, 0).unwrap();
    assert_eq!(bench.read(USBCON, 0), Ok(USBCON_USBE | USBCON_FRZCLK));
}

/// Atmel-7799E section 21.18.1: UDCON has RSTCPU at bit 2, where the
/// ATmega32U4 has LSM, and bits 7 to 3 are reserved. RSTCPU "is reset when
/// the USB controller is disabled".
#[test]
fn without_vbus_udcon_has_rstcpu_at_bit_2_and_no_low_speed() {
    let mut bench = Bench::enabled_of(Kind::WithoutVbus);
    let rstcpu = 1 << 2;
    bench.write(UDCON, rstcpu | UDCON_DETACH, 0).unwrap();
    assert_eq!(bench.read(UDCON, 0), Ok(rstcpu | UDCON_DETACH));
    for bit in 3..8 {
        let fault = Err(PeripheralFault::Undefined { what: "setting a reserved bit of UDCON" });
        assert_eq!(bench.write(UDCON, UDCON_DETACH | 1 << bit, 0), fault, "bit {bit}");
    }
    bench.write(USBCON, USBCON_FRZCLK, 1).unwrap();
    bench.write(USBCON, USBCON_USBE, 2).unwrap();
    assert_eq!(bench.read(UDCON, 2), Ok(UDCON_DETACH));
}

/// Atmel-7799E section 20.10.2 and table 20-2: UPWE 00 disables direct
/// drive, and 01 and 11 are reserved. Bits 3 and 2 are reserved too.
/// Setting a reserved bit or mode faults. DPI and DMI are read-only, and
/// writing them does nothing.
#[test]
fn upoe_takes_direct_drive_off_and_its_reserved_settings_fault() {
    let mut bench = Bench::enabled_of(Kind::WithoutVbus);
    for value in [0, 0b0011_0000, 0b0000_0011] {
        assert_eq!(bench.write(UPOE, value, 0), Ok(()), "{value:#010b}");
    }
    let mode =
        Err(PeripheralFault::Undefined { what: "a reserved USB direct drive mode (UPOE UPWE)" });
    assert_eq!(bench.write(UPOE, 0b01 << 6, 0), mode);
    assert_eq!(bench.write(UPOE, 0b11 << 6, 0), mode);
    for bit in [3, 2] {
        let fault = Err(PeripheralFault::Undefined { what: "setting a reserved bit of UPOE" });
        assert_eq!(bench.write(UPOE, 1 << bit, 0), fault, "bit {bit}");
    }
}

/// Atmel-7799E section 20.8: "The USB controller has to be enabled to write
/// a value". Section 20.5.3 does not list UPOE among the registers that
/// FRZCLK leaves accessible. Writing it with the clock stopped faults.
#[test]
fn writing_upoe_with_the_clock_stopped_faults() {
    let what = "UPOE while the USB controller's clock is stopped (USBCON USBE, FRZCLK)";
    for usbcon in [USBCON_USBE | USBCON_FRZCLK, USBCON_FRZCLK, 0] {
        let mut bench = bench_of(Kind::WithoutVbus);
        bench.write(USBCON, usbcon, 0).unwrap();
        let fault = Err(PeripheralFault::Undefined { what });
        assert_eq!(bench.write(UPOE, 0, 0), fault, "{usbcon:#x}");
    }
}

/// Direct drive of D+ and D- (Atmel-7799E table 20-2) and reading them
/// (section 20.10.2) fault, naming UPOE's bits: the datasheet gives no
/// output or input levels for the USB pads.
#[test]
fn direct_drive_and_reading_d_plus_and_d_minus_fault() {
    let mut bench = Bench::enabled_of(Kind::WithoutVbus);
    let drive = PeripheralFault::Unmodelled { what: "driving D+ and D- directly (UPOE UPWE)" };
    assert_eq!(bench.write(UPOE, 0b10 << 6, 0), Err(drive));
    let read = PeripheralFault::Unmodelled { what: "reading D+ and D- (UPOE DPI, DMI)" };
    assert_eq!(bench.read(UPOE, 0), Err(read));
}

mod endpoints;
mod host;
mod low_speed;
mod transfers;
