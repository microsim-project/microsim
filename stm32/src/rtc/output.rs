//! The outputs of the STM32G0's RTC, RTC_OUT1 and RTC_OUT2: RM0444 rev 6
//! sections 30.3.3 and 30.3.16, and tables 153 and 154.
//!
//! TAMPALRM is the output of the alarms and the tamper flags. RTC_CR's OSEL
//! selects alarm A's ALRAF, alarm B's ALRBF or the wakeup timer's WUTF for
//! it, and TAMPOE adds the flags of TAMP, which TAMP tells the RTC of on
//! [`TAMPER_FLAGS`]. It is high while one of them is set, and low while POL is
//! set (section 30.6.7). With TAMPALRM_TYPE it is open drain: it drives low,
//! and lets go of the pin for high, with a pull-up while TAMPALRM_PU is set.
//!
//! TAMPALRM is on RTC_OUT1. With OUT2EN it is on RTC_OUT2, unless COE puts
//! CALIB there (table 154).
//!
//! The outputs are on the pads that the chip's description gives them, PC13
//! and PA4 on the G071 (DS12232 rev 5 table 12). While one is on, the RTC
//! drives its pad whatever the GPIO's setup, and the pad's input buffer is
//! off: IDR reads 0 for it, as for a pin in analog mode (see [`crate::gpio`]).
//! A revision B STM32G071 on a NUCLEO-G071RB has all of this on both pins,
//! with the GPIO in input, analog and output mode, open drain floating
//! whatever PUPDR says, and with TAMPALRM_PU pulled up, IDR at 0 whatever the
//! pin's level, and TAMPALRM on RTC_OUT1 with CALIB on RTC_OUT2. It lets go
//! of a pin within 1 ms (the model: at once).
// TODO: measure on hardware: what EXTI sees on a pin that the RTC drives (the
// model: nothing, as in analog mode), and how soon TAMPALRM follows a flag
// (the model: at once).
//!
//! Not modelled, and a fault: an output without a pin on the part's package,
//! and an output on a pin that TAMP has as a tamper input or the RTC as
//! RTC_TS, which table 153 gives a priority that the model does not follow.
//! So is CALIB (COE).

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};

use super::{COE, OSEL, OUT2EN, POL, Regs, TAMPALRM_PU, TAMPALRM_TYPE, TAMPOE, TSE};
use crate::{Context, Pin, PortInputs, Shared};

/// The signals by which the RTC tells the ports of RTC_OUT1 and RTC_OUT2 that
/// it drives the pin, while they are high.
pub const TAKEN: [&str; 2] = ["RTC_OUT1_TAKEN", "RTC_OUT2_TAKEN"];

/// The signal that TAMP drives high while one of its flags is set, for
/// TAMPALRM.
pub const TAMPER_FLAGS: &str = "TAMP_FLAGS";

/// An output of the RTC that a pin of the part's package carries.
#[derive(Clone, Copy, Debug)]
pub(super) struct Output {
    pin: Pin,
    /// Its pad's GPIO, by its port's letter and its number.
    gpio: (char, usize),
    /// The RTC's driver of the pin.
    driver: DriverId,
    /// The driver of its signal in [`TAKEN`].
    taken: DriverId,
    /// The RTC drives the pin.
    has: bool,
    /// What the RTC drives on it.
    drives: Drive,
}

impl Output {
    /// The output on pad `pad`, whose port tells of it on `signal`.
    fn new(pad: &str, signal: &str, cx: &mut Context) -> Output {
        let (pin, gpio) = super::pad_pin(pad, cx);
        let driver = cx.sim.add_driver(pin.net, cx.pad_drivers.of(pad));
        let net = cx.signal(signal);
        let taken = cx.sim.add_driver(net, Electrical::PLACEHOLDER);
        let now = cx.sim.now();
        cx.sim.nets_mut().drive(taken, Drive::Low, now);
        Output { pin, gpio, driver, taken, has: false, drives: Drive::HighZ }
    }

    /// Drive `drive` on the pin, taking it from its port, or let go of it.
    fn follow(&mut self, drive: Option<Drive>, cx: &mut BusCx) {
        let has = drive.is_some();
        if self.has != has {
            self.has = has;
            let (letter, number) = self.gpio;
            let inputs = cx.shared_mut::<Shared>().inputs.get_mut(&letter);
            let port = inputs.expect("the port of an output of the RTC is in the shared state");
            port.rtc_output = port.rtc_output & !(1 << number) | u16::from(has) << number;
            cx.drive(self.taken, if has { Drive::High } else { Drive::Low });
        }
        let drive = drive.unwrap_or(Drive::HighZ);
        if self.drives != drive {
            self.drives = drive;
            cx.drive(self.driver, drive);
        }
    }

    /// Note that a reset of the chip has put the drivers as at power-on, and
    /// with `again`, have the output take its pin again.
    pub(super) fn reset(&mut self, again: bool) {
        self.drives = Drive::HighZ;
        self.has &= !again;
    }
}

/// The outputs RTC_OUT1 and RTC_OUT2 on the pads of `pads`, each if the part's
/// package has a pin for it.
pub(super) fn outputs(pads: &[Option<String>; 2], cx: &mut Context) -> [Option<Output>; 2] {
    let mut outputs = [None; 2];
    for ((output, pad), signal) in outputs.iter_mut().zip(pads).zip(TAKEN) {
        *output = pad.as_ref().map(|pad| Output::new(pad, signal, cx));
    }
    outputs
}

/// The nets of the pins that the RTC drives as outputs, for TAMP.
pub fn driven_nets(shared: &Shared) -> Vec<NetId> {
    nets(shared, |port| port.rtc_output)
}

/// The nets of the pads that `bits` of each port's inputs give.
fn nets(shared: &Shared, bits: impl Fn(&PortInputs) -> u16) -> Vec<NetId> {
    let pads = shared.inputs.values().flat_map(|port| {
        let bits = bits(port);
        (0..16).filter(move |pad| bits >> pad & 1 != 0).map(|pad| port.pads[pad].net)
    });
    pads.collect()
}

/// What an output carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Carried {
    Tampalrm,
    Calib,
}

/// What RTC_OUT1 and RTC_OUT2 carry with RTC_CR at `cr`: table 154, and
/// OUT2EN in section 30.6.7, which adds TAMPOE to OSEL.
fn carried(cr: u32) -> [Option<Carried>; 2] {
    let tampalrm = cr & (OSEL | TAMPOE) != 0;
    match (cr & OUT2EN != 0, tampalrm, cr & COE != 0) {
        (false, true, _) => [Some(Carried::Tampalrm), None],
        (false, false, true) => [Some(Carried::Calib), None],
        (true, true, true) => [Some(Carried::Tampalrm), Some(Carried::Calib)],
        (true, true, false) => [None, Some(Carried::Tampalrm)],
        (true, false, true) => [None, Some(Carried::Calib)],
        (_, false, false) => [None, None],
    }
}

impl Regs {
    /// Whether a flag that TAMPALRM shows is set: the one that OSEL selects,
    /// or with TAMPOE one of TAMP's.
    fn tampalrm_flagged(&self, cx: &BusCx) -> bool {
        let osel = ((self.cr & OSEL) >> OSEL.trailing_zeros()) as usize;
        let alarm = osel != 0 && self.events[osel - 1].flag.is_some();
        let tampers = self.tamper_flags.is_some_and(|net| cx.nets.level(net) == Level::High);
        alarm || self.cr & TAMPOE != 0 && tampers
    }

    /// What TAMPALRM drives.
    fn tampalrm(&self, cx: &BusCx) -> Drive {
        let high = self.tampalrm_flagged(cx) != (self.cr & POL != 0);
        match (high, self.cr & TAMPALRM_TYPE != 0, self.cr & TAMPALRM_PU != 0) {
            (false, ..) => Drive::Low,
            (true, false, _) => Drive::High,
            (true, true, true) => Drive::PullUp,
            (true, true, false) => Drive::HighZ,
        }
    }

    /// Drive the outputs as RTC_CR and the flags have them.
    pub(super) fn follow_outputs(&mut self, cx: &mut BusCx) {
        let tampalrm = self.tampalrm(cx);
        for (output, carried) in self.outputs.iter_mut().zip(carried(self.cr)) {
            let Some(output) = output else { continue };
            let drive = match carried {
                Some(Carried::Tampalrm) => Some(tampalrm),
                Some(Carried::Calib) => unreachable!("the RTC refuses CALIB"),
                None => None,
            };
            output.follow(drive, cx);
        }
    }

    /// Refuse a setup of the outputs in RTC_CR `value` that the model does not
    /// have.
    pub(super) fn check_outputs(&self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        if value & (OSEL | COE | OUT2EN | TAMPOE) == 0 {
            return Ok(());
        }
        if !self.layout.outputs {
            return refuse("the RTC's outputs (RTC_CR OSEL, COE, OUT2EN)");
        }
        if value & COE != 0 {
            return refuse("the RTC's calibration output CALIB (RTC_CR COE)");
        }
        let mut nets = Vec::new();
        for (output, carried) in self.outputs.iter().zip(carried(value)) {
            match (output, carried) {
                (_, None) => {}
                (None, Some(_)) => {
                    return refuse(
                        "an output of the RTC on RTC_OUT1 or RTC_OUT2 without a pin on the \
                         part's package",
                    );
                }
                (Some(output), Some(_)) => nets.push(output.pin.net),
            }
        }
        let mut inputs = nets_of_tamper_inputs(cx.shared::<Shared>());
        if value & TSE != 0 {
            inputs.extend(self.timestamp_input.map(|input| input.pin.net));
        }
        if nets.iter().any(|net| inputs.contains(net)) {
            return refuse(
                "an output of the RTC on a pin that a tamper input or RTC_TS has (RM0444 rev 6 \
                 table 153)",
            );
        }
        Ok(())
    }
}

/// The nets of the pins that TAMP has as tamper inputs.
fn nets_of_tamper_inputs(shared: &Shared) -> Vec<NetId> {
    nets(shared, |port| port.tamper)
}

#[cfg(test)]
mod tests;
