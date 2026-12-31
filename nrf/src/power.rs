//! POWER, the power supply control, and APPROTECT, the access port protection.
//!
//! 4413_417 v1.11 sections 5.3 and 4.8.2.
//!
//! RESETREAS says what reset the chip, and gathers the reasons until firmware
//! clears them. Which registers a reset leaves alone is in section 5.3.6.8.
//! After a reset by the pin, more bits than RESETPIN "might also be set" on the
//! chip (4413_679 v1.4 section 3.9, erratum 136). Here they are not.
//!
//! The DC/DC converters and the sub-power modes have no effect here: the model
//! has no currents, and wakes the core from sleep at once, while the chip takes
//! 3 µs (tIDLE2CPU, section 5.3.8.3). The access port protection has none
//! either, as a test's accesses do not go through the debug port.
//!
//! # System OFF
//!
//! SYSTEMOFF holds the chip in reset, with the clocks stopped. The GPIO goes on
//! driving its pins, and the RAM's sections without RETENTION lose what they
//! hold. A DETECT signal that is high, or that rises, wakes the chip, and so
//! does the ANADETECT signal of the LPCOMP: after
//! [`OFF_TO_ON`] the core starts from its reset vector. The reset pin wakes it
//! too, as in any other reset.
//!
//! The debug interface mode, in which the chip only emulates System OFF, has no
//! model, and neither has the NFC, which can wake it too.
//!
//! # The USB supply
//!
//! VBUS is detected with the typical levels of section 5.3.8.7, which are
//! 0.4 V apart. USBDETECTED and USBREMOVED tell of a change. A VBUS that is
//! there when the chip leaves reset gives no event, as TinyUSB's driver has it,
//! so that firmware has to look at USBREGSTATUS too. A VBUS that rises wakes
//! the chip from System OFF as a DETECT signal does, and one that was there
//! before does not. A VBUS on no net is one of 0 V.
//!
//! The regulator is on while VBUS is detected and the USBD is enabled. After
//! [`USB_READY`] it is ready, which USBPWRRDY and OUTPUTRDY tell.
// TODO: check on hardware whether a VBUS that is there at power-on gives
// USBDETECTED, and whether one that is there keeps the chip from System OFF.
//!
//! # The power-fail comparator
//!
//! It has the nominal thresholds and the typical hysteresis (section 5.3.8.4),
//! and compares VDD, as the chip is always in normal voltage mode.
//!
//! It "is not active in [...] System ON when HFCLK is not running", which it is
//! while the core or the HFXO runs. While the core sleeps, a peripheral may
//! have it run or not, which the model does not know. So a supply that falls
//! below the threshold then is a fault, unless the HFXO is started.
// TODO: tell which peripherals have the HFCLK run.
//!
//! # What has no model, and faults
//!
//! Switching a section of the RAM off.

use microsim_core::peripheral::{BusCx, MemoryRequest, Reset, Signal};
use microsim_core::sim::net::{InputId, Level, NetId, Rails};
use microsim_core::sim::{self, Time};
use microsim_core::units::Voltage;

use crate::Shared;
use crate::interface::{Io, Refused, WAKE, WOKEN};
use crate::pads::Pads;

const CONSTLAT: u32 = 0x078;
const LOWPWR: u32 = 0x07C;
const RESETREAS: u32 = 0x400;
const RAMSTATUS: u32 = 0x428;
const SYSTEMOFF: u32 = 0x500;
const POFCON: u32 = 0x510;
const GPREGRET: u32 = 0x51C;
const GPREGRET2: u32 = 0x520;
const FORCEPROTECT: u32 = 0x550;
const DISABLE: u32 = 0x558;
const DCDCEN: u32 = 0x578;
const DCDCEN0: u32 = 0x580;
const USBREGSTATUS: u32 = 0x438;
const MAINREGSTATUS: u32 = 0x640;
/// RAM[0].POWER. RAM[0].POWERSET and RAM[0].POWERCLR follow, and the other
/// blocks, 0x10 apart.
const RAM: u32 = 0x900;
const RAM_END: u32 = RAM + 0x10 * RAMS as u32;
const RAMS: usize = 9;

const POFWARN: u32 = 0x108;
const SLEEPENTER: u32 = 0x114;
const SLEEPEXIT: u32 = 0x118;
const USBDETECTED: u32 = 0x11C;
const USBREMOVED: u32 = 0x120;
const USBPWRRDY: u32 = 0x124;

/// The bits of RESETREAS.
const RESETPIN: u32 = 1 << 0;
const DOG: u32 = 1 << 1;
const SREQ: u32 = 1 << 2;
const OFF: u32 = 1 << 16;
const LPCOMP: u32 = 1 << 17;
const VBUS: u32 = 1 << 20;
const REASONS: u32 = 0x001F_000F;

/// POF, THRESHOLD and THRESHOLDVDDH of POFCON.
const POF: u32 = 1;
const POFCON_BITS: u32 = 0xF1F;

/// What the RAM[n].POWER registers are after reset: every section has power,
/// and none is retained in System OFF.
const RAM_RESET: u32 = 0xFFFF;
/// Where RETENTION starts in RAM[n].POWER.
const RETENTION: u32 = 16;

/// tOFF2ON, "Time from OFF to CPU execute".
const OFF_TO_ON: Time = Time::from_ns(16_500);

/// tUSBPWRRDY, "Time from USB enabled to USBPWRRDY event triggered, VBUS supply
/// provided", typical (section 5.3.8.6).
const USB_READY: Time = Time::from_ms(1);

/// THRESHOLD of POFCON for 1.7 V, and that for 2.8 V. They are 100 mV apart.
/// "Values 0-3 set threshold below 1.7 V and should not be used".
const V17: u32 = 4;
const V28: u32 = 15;
const THRESHOLDS: usize = (V28 - V17 + 1) as usize;
/// VPOFHYST in millivolts.
const HYSTERESIS: i64 = 50;

/// The power-fail comparator: for each threshold what reads whether VDD is
/// above it, and whether it is above it by the hysteresis too.
#[derive(Clone)]
pub(crate) struct Comparator {
    vdd: NetId,
    inputs: [[InputId; 2]; THRESHOLDS],
}

impl Comparator {
    pub fn new(sim: &mut sim::Builder, rails: Rails) -> Comparator {
        let now = sim.now();
        let inputs = std::array::from_fn(|n| {
            let threshold = 1700 + 100 * n as i64;
            [threshold, threshold + HYSTERESIS].map(|millivolts| {
                let volts = Voltage::from_mv(millivolts);
                sim.nets_mut().crossing_add(rails.vcc, rails.gnd, volts, now)
            })
        });
        Comparator { vdd: rails.vcc, inputs }
    }
}

/// VBUS,DETECT and VBUS,REMOVE in millivolts.
const DETECT: i64 = 4000;
const REMOVE: i64 = 3600;

/// What detects the supply of the USB: whether VBUS is above the level at which
/// it is detected, and that at which it is removed.
#[derive(Clone)]
pub(crate) struct Detector {
    vbus: NetId,
    detect: InputId,
    remove: InputId,
}

impl Detector {
    /// That of a chip with VBUS on the net `vbus`.
    pub fn new(sim: &mut sim::Builder, vbus: NetId, rails: Rails) -> Detector {
        let now = sim.now();
        let [detect, remove] = [DETECT, REMOVE].map(|millivolts| {
            sim.nets_mut().crossing_add(vbus, rails.gnd, Voltage::from_mv(millivolts), now)
        });
        Detector { vbus, detect, remove }
    }
}

/// Where the regulator of the USB supply stands.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Regulator {
    Off,
    /// It is ready at this cycle.
    Settling(u64),
    Ready,
}

/// Where the chip stands in System OFF.
#[derive(Clone, Copy, PartialEq, Eq)]
enum SystemOff {
    No,
    /// The RAM has yet to lose what it does not retain.
    Entering,
    Asleep,
    /// The core starts at this cycle.
    Waking(u64),
}

#[derive(Clone)]
pub(crate) struct Power {
    /// The address of the RAM.
    ram_base: u32,
    comparator: Comparator,
    /// The supply fell below the threshold, and has not risen above it by the
    /// hysteresis since.
    is_below: bool,
    is_asleep: bool,
    /// `None` if the package has no VBUS.
    detector: Option<Detector>,
    /// Whether VBUS is detected. `None` until the detector has looked after a
    /// reset.
    vbus: Option<bool>,
    regulator: Regulator,
    /// The address of the USBD.
    usbd: u32,
    /// The address of the LPCOMP.
    lpcomp: u32,
    off: SystemOff,
    /// The pins as they were when the chip went into System OFF.
    pins: Option<Pads>,
    resetreas: u32,
    pofcon: u32,
    gpregret: [u32; 2],
    dcdcen: [u32; 2],
    ram: [u32; RAMS],
    forceprotect: u32,
    disable: u32,
}

/// The number and the size of the sections of a block of the RAM. Section 4.2:
/// RAM0 to RAM7 have 2 sections of 4 kB each, and RAM8 has 6 of 32 kB.
fn layout(block: usize) -> (u32, u32) {
    if block < 8 { (2, 0x1000) } else { (6, 0x8000) }
}

/// The bits of RAM[n].POWER for the power of the sections that the block has.
fn sections(block: usize) -> u32 {
    (1 << layout(block).0) - 1
}

impl Power {
    /// The POWER of a chip with its RAM at `ram_base`, its USBD at `usbd` and
    /// its LPCOMP at `lpcomp`.
    pub fn new(
        ram_base: u32,
        usbd: u32,
        lpcomp: u32,
        comparator: Comparator,
        detector: Option<Detector>,
    ) -> Power {
        Power {
            ram_base,
            usbd,
            lpcomp,
            regulator: Regulator::Off,
            comparator,
            is_below: false,
            is_asleep: false,
            detector,
            vbus: None,
            off: SystemOff::No,
            pins: None,
            resetreas: 0,
            pofcon: 0,
            gpregret: [0; 2],
            dcdcen: [0; 2],
            ram: [RAM_RESET; RAMS],
            forceprotect: !0,
            disable: 0,
        }
    }

    pub fn task(&mut self, task: u32) -> Result<(), Refused> {
        match task {
            CONSTLAT | LOWPWR => Ok(()),
            _ => Err(Refused::NoModel),
        }
    }

    /// The nets that the comparator, if it is enabled, and the detector wait
    /// for.
    pub fn nets(&self) -> Vec<NetId> {
        let vdd = (self.pofcon & POF != 0).then_some(self.comparator.vdd);
        vdd.into_iter().chain(self.detector.as_ref().map(|detector| detector.vbus)).collect()
    }

    /// Look at VBUS.
    pub fn vbus_detect(&mut self, io: &mut Io) -> Result<(), Refused> {
        let Some(detector) = &self.detector else { return Ok(()) };
        let was = self.vbus;
        let input = if was == Some(true) { detector.remove } else { detector.detect };
        let is = match io.bus.nets.reading_at(input, io.bus.time()) {
            Level::High => true,
            Level::Low | Level::Floating => false,
            _ => return Err(Refused::Unmodelled("a VBUS of a voltage that nobody knows")),
        };
        self.vbus = Some(is);
        match (was, is) {
            (Some(false), true) if self.off != SystemOff::No => self.wake_up(VBUS, io.bus),
            (Some(false), true) => io.event(USBDETECTED),
            (Some(true), false) if self.off == SystemOff::No => io.event(USBREMOVED),
            _ => {}
        }
        self.regulate(io.bus);
        Ok(())
    }

    /// Turn the regulator of the USB supply on or off.
    fn regulate(&mut self, bus: &mut BusCx) {
        let is_on = self.vbus == Some(true) && bus.shared::<Shared>().usb.is_enabled;
        match self.regulator {
            Regulator::Off if is_on => {
                let ready = bus.clock.edge_at_or_after(bus.time() + USB_READY);
                self.regulator = Regulator::Settling(ready);
            }
            Regulator::Settling(_) | Regulator::Ready if !is_on => {
                self.regulator = Regulator::Off;
                self.usb_power(false, bus);
            }
            _ => {}
        }
    }

    /// Tell the USBD whether it has its supply.
    fn usb_power(&self, is_powered: bool, bus: &mut BusCx) {
        bus.shared_mut::<Shared>().usb.is_powered = is_powered;
        bus.peripheral_signal(self.usbd, Signal { number: WAKE, data: [self.usbd, 0] });
    }

    /// Compare the supply with the threshold. `has_hfclk` if something other
    /// than the core has the HFCLK run.
    pub fn supply_compare(&mut self, has_hfclk: bool, io: &mut Io) -> Result<(), Refused> {
        let was_below = self.is_below;
        self.is_below = false;
        if self.pofcon & POF != 0 {
            let threshold = (self.pofcon >> 1 & 0xF) - V17;
            let input = self.comparator.inputs[threshold as usize][usize::from(was_below)];
            self.is_below = match io.bus.nets.reading_at(input, io.bus.time()) {
                Level::High => false,
                Level::Low => true,
                _ => {
                    return Err(Refused::Unmodelled(
                        "the power-fail comparator with a supply of a voltage that nobody knows",
                    ));
                }
            };
        }
        if self.is_below == was_below {
            return Ok(());
        }
        if self.is_below {
            if self.is_asleep && !has_hfclk {
                return Err(Refused::Unmodelled(
                    "a supply below the threshold of POFCON while the core sleeps without the HFXO",
                ));
            }
            io.event(POFWARN);
        }
        io.bus.shared_mut::<Shared>().pofwarn = self.is_below;
        Ok(())
    }

    /// The core has gone to sleep, or it wakes.
    pub fn sleep(&mut self, is_asleep: bool, io: &mut Io) {
        self.is_asleep = is_asleep;
        io.event(if is_asleep { SLEEPENTER } else { SLEEPEXIT });
    }

    /// A DETECT signal is high in System OFF.
    pub fn detected(&mut self, bus: &BusCx) {
        self.wake_up(OFF, bus);
    }

    /// The LPCOMP has given its ANADETECT signal in System OFF.
    pub fn compared(&mut self, bus: &BusCx) {
        self.wake_up(LPCOMP, bus);
    }

    /// Wake up from System OFF, for `reason`.
    fn wake_up(&mut self, reason: u32, bus: &BusCx) {
        if self.off == SystemOff::Asleep {
            self.resetreas |= reason;
            self.off = SystemOff::Waking(bus.clock.edge_at_or_after(bus.time() + OFF_TO_ON));
        }
    }

    /// The cycle at which System OFF goes on, or the regulator is ready.
    pub fn next(&self) -> Option<u64> {
        let off = match self.off {
            SystemOff::No | SystemOff::Asleep => None,
            SystemOff::Entering => Some(0),
            SystemOff::Waking(cycle) => Some(cycle),
        };
        let ready = match self.regulator {
            Regulator::Settling(cycle) => Some(cycle),
            _ => None,
        };
        off.into_iter().chain(ready).min()
    }

    /// Do what is due.
    pub fn step(&mut self, io: &mut Io) {
        if matches!(self.regulator, Regulator::Settling(ready) if ready <= io.bus.cycle) {
            self.regulator = Regulator::Ready;
            io.event(USBPWRRDY);
            self.usb_power(true, io.bus);
        }
        let bus = &mut *io.bus;
        match self.off {
            SystemOff::Entering => {
                self.ram_power_off(bus);
                self.off = SystemOff::Asleep;
            }
            SystemOff::Waking(cycle) if cycle <= bus.cycle => {
                self.off = SystemOff::No;
                bus.peripheral_signal(
                    self.lpcomp,
                    Signal { number: WOKEN, data: [self.lpcomp, 0] },
                );
                bus.reset_release();
            }
            _ => {}
        }
    }

    /// Have the sections of the RAM without RETENTION lose what they hold.
    fn ram_power_off(&self, bus: &mut BusCx) {
        let mut addr = self.ram_base;
        for (block, power) in self.ram.iter().enumerate() {
            let (count, len) = layout(block);
            for section in 0..count {
                if power >> (RETENTION + section) & 1 == 0 {
                    bus.memory(MemoryRequest::PowerOffPart { addr, len });
                }
                addr += len;
            }
        }
    }

    pub fn read(&self, offset: u32) -> Result<u32, Refused> {
        Ok(match offset {
            RESETREAS => self.resetreas,
            SYSTEMOFF => {
                return Err(Refused::Undefined("a read of SYSTEMOFF, which is write-only"));
            }
            // Every block is on.
            RAMSTATUS => 0xF,
            USBREGSTATUS => {
                let is_ready = self.regulator == Regulator::Ready;
                u32::from(self.vbus == Some(true)) | u32::from(is_ready) << 1
            }
            POFCON => self.pofcon,
            GPREGRET => self.gpregret[0],
            GPREGRET2 => self.gpregret[1],
            FORCEPROTECT => self.forceprotect,
            DISABLE => self.disable,
            DCDCEN => self.dcdcen[0],
            DCDCEN0 => self.dcdcen[1],
            // Normal voltage mode.
            MAINREGSTATUS => 0,
            RAM..RAM_END if offset % 0x10 < 0xC => self.ram[(offset - RAM) as usize / 0x10],
            _ => return Err(Refused::NoModel),
        })
    }

    pub fn write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        match offset {
            // "A field is cleared by writing '1' to it."
            RESETREAS => self.resetreas &= !value,
            SYSTEMOFF if value != 1 => {
                return Err(Refused::Undefined("a write of other than 1 to SYSTEMOFF"));
            }
            SYSTEMOFF => {
                self.pins = Some(bus.shared::<Shared>().pads.clone());
                bus.hold_in_reset(Reset::Standby);
            }
            POFCON if value & POF != 0 && value >> 1 & 0xF < V17 => {
                return Err(Refused::Undefined("a THRESHOLD of POFCON below that for 1.7 V"));
            }
            POFCON if value & !POFCON_BITS != 0 => {
                return Err(Refused::Undefined("a write of 1 to a reserved bit of POFCON"));
            }
            // The event "is also generated when the supply voltage is already
            // below the threshold at the time the power-fail comparator is
            // enabled, or if the threshold is re-configured to a level above
            // the supply voltage."
            POFCON if value != self.pofcon => {
                self.pofcon = value;
                self.is_below = false;
                bus.shared_mut::<Shared>().pofwarn = false;
            }
            POFCON => {}
            GPREGRET => self.gpregret[0] = value & 0xFF,
            GPREGRET2 => self.gpregret[1] = value & 0xFF,
            // "Write 0x0 to force enable APPROTECT mechanism".
            FORCEPROTECT if value == 0 => self.forceprotect = 0,
            FORCEPROTECT => {
                return Err(Refused::Undefined("a write of other than 0 to FORCEPROTECT"));
            }
            DISABLE => self.disable = value & 0xFF,
            DCDCEN => self.dcdcen[0] = value & 1,
            DCDCEN0 => self.dcdcen[1] = value & 1,
            RAM..RAM_END if offset % 0x10 < 0xC => {
                let block = (offset - RAM) as usize / 0x10;
                let power = match offset % 0x10 {
                    0x0 => value,
                    0x4 => self.ram[block] | value,
                    _ => self.ram[block] & !value,
                };
                if power & sections(block) != sections(block) {
                    return Err(Refused::Unmodelled("a section of the RAM without power"));
                }
                self.ram[block] = power;
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// The table of section 5.3.6.8: a soft reset and System OFF leave the
    /// retained registers, System OFF the GPIO too, and only one of the supply
    /// resets RESETREAS. Section 4.8.2: DISABLE "is reset after pin reset,
    /// power or brownout reset, watchdog reset, or wake from System OFF", and
    /// FORCEPROTECT "after any reset".
    pub fn reset(&mut self, initial: &Power, cause: Reset, bus: &mut BusCx) {
        let before = std::mem::replace(self, initial.clone());
        self.resetreas = match cause {
            Reset::External => before.resetreas | RESETPIN,
            Reset::Watchdog => before.resetreas | DOG,
            Reset::Software => before.resetreas | SREQ,
            Reset::Standby => before.resetreas,
            _ => 0,
        } & REASONS;
        if matches!(cause, Reset::Software | Reset::Standby) {
            self.gpregret = before.gpregret;
            self.ram = before.ram;
        }
        if cause == Reset::Software {
            self.disable = before.disable;
        }
        if cause == Reset::Standby {
            self.off = SystemOff::Entering;
            bus.shared_mut::<Shared>().kept = before.pins;
        }
    }
}
