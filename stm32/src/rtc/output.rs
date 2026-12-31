//! The outputs of the RTC. Those of the STM32G0 are RTC_OUT1 and RTC_OUT2:
//! RM0444 rev 6 sections 30.3.3 and 30.3.16, and tables 153 and 154.
//!
//! TAMPALRM is the output of the alarms and the tamper flags. RTC_CR's OSEL
//! selects alarm A's ALRAF, alarm B's ALRBF or the wakeup timer's WUTF for
//! it, and TAMPOE adds the flags of TAMP, which TAMP tells the RTC of on
//! [`TAMPER_FLAGS`]. It is high while one of them is set, and low while POL is
//! set (section 30.6.7). With TAMPALRM_TYPE it is open drain: it drives low,
//! and lets go of the pin for high, with a pull-up while TAMPALRM_PU is set.
//!
//! CALIB, with COE, is a clock from the prescalers (section 30.3.15). With
//! COSEL clear it is RTCCLK over 64, from the asynchronous prescaler, and with
//! COSEL RTCCLK over 256 times PREDIV_A + 1, from the synchronous one. The
//! RTC takes the pin at its first rising edge after COE is set. Until then, the
//! GPIO has it and IDR reads it. A revision B STM32G071 on a NUCLEO-G071RB has
//! both at 512 Hz and at 1 Hz with an LSE of 32.768 kHz, the first with
//! PREDIV_A at 0x7F and 0x3F.
//!
//! TAMPALRM is on RTC_OUT1, and CALIB too while TAMPALRM is off. With OUT2EN,
//! TAMPALRM is on RTC_OUT2, unless COE puts CALIB there (table 154).
//!
//! The outputs are on the pads that the chip's description gives them, PC13
//! and PA4 on the G071 (DS12232 rev 5 table 12). While one is on, the RTC
//! drives its pad whatever the GPIO's setup, and the pad's input buffer is
//! off: IDR reads 0 for it, as for a pin in analog mode (see [`crate::gpio`]).
//! A revision B STM32G071 on a NUCLEO-G071RB has all of this on both pins,
//! with the GPIO in input, analog and output mode, open drain floating
//! whatever PUPDR says, and with TAMPALRM_PU pulled up, IDR at 0 whatever the
//! pin's level, and TAMPALRM on RTC_OUT1 with CALIB on RTC_OUT2. It lets go
//! of a pin for TAMPALRM within 1 ms (the model: at once).
// TODO: measure on hardware: what EXTI sees on a pin that the RTC drives (the
// model: nothing, as in analog mode), and how soon TAMPALRM follows a flag
// (the model: at once).
//!
//! # The STM32F3 and the STM32F4
//!
//! Their one output, RTC_OUT on PC13, carries RTC_ALARM, which is TAMPALRM
//! without the tamper flags, or RTC_CALIB while OSEL is clear. RTC_ALARM is
//! open drain unless RTC_TAFCR's ALARMOUTTYPE is set, or PC13VALUE of the F3.
//! The F3's needs PC13 in input mode then, and another mode is a fault (RM0316
//! rev 10 section 27.3.2). Everything else is as measured on the G0.
// TODO: measure on hardware: whether IDR reads PC13 while the RTC drives it on
// these, as RM0383 rev 4 section 17.3.15 has RTC_OUT "automatically configured
// in output alternate function", which IDR reads (the model: it reads 0).
//!
//! # The STM32U5
//!
//! Its outputs are the G0's, with RTC_OUT1 on PC13 and RTC_OUT2 on PB2 (RM0456
//! rev 7 sections 63.3.3, 63.3.18 and 63.3.19, and tables 635 and 636). CALIB
//! is at RTCCLK over 64 with PREDIV_A at 0x7F alone. LPCAL leaves it as it is.
//!
//! # What faults
//!
//! Not modelled, and a fault: an output without a pin on the part's package,
//! two outputs on one pin of a package that bonds PA4 and PC13 together, and
//! an output on a pin that TAMP has as a tamper input or the RTC as RTC_TS,
//! which table 153 gives a priority that the model does not follow. So are
//! CALIB with prescalers that do not make it a square wave, while the
//! calendar does not count or in initialisation mode, a change of COSEL while
//! COE is set, and CALIB leaving its pin, as COE is cleared or OSEL, TAMPOE or
//! OUT2EN move it, which a revision B STM32G071 on a NUCLEO-G071RB does at
//! irregular times.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Square};
use microsim_core::units::Frequency;

use super::{
    ALARMOUTTYPE, COE, COSEL, LPCAL, Mode, OSEL, OUT2EN, POL, Regs, TAMPALRM_PU, TAMPALRM_TYPE,
    TAMPOE, TSE,
};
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
        let driver = cx.sim.driver_add(pin.net, cx.pad_drivers.of(pad));
        let net = cx.signal(signal);
        let taken = cx.sim.driver_add(net, Electrical::PLACEHOLDER);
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

/// The nets of the pins that the RTC drives as outputs, or takes for CALIB,
/// for TAMP.
pub fn driven_nets(shared: &Shared) -> Vec<NetId> {
    shared.rtc_outputs.into_iter().flatten().collect()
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
        let open_drain = match self.layout.tafcr {
            // RM0316 rev 10 section 27.6.16 and RM0383 rev 4 section 17.6.17.
            Some(_) => self.tafcr & ALARMOUTTYPE == 0,
            None => self.cr & TAMPALRM_TYPE != 0,
        };
        match (high, open_drain, self.cr & TAMPALRM_PU != 0) {
            (false, ..) => Drive::Low,
            (true, false, _) => Drive::High,
            (true, true, true) => Drive::PullUp,
            (true, true, false) => Drive::HighZ,
        }
    }

    /// CALIB as a clock, and the RTCCLK edges of its rising edges, from the
    /// first on, every so many: those of the 6th stage of the asynchronous
    /// prescaler, or with COSEL of the 8th stage of the synchronous one
    /// (section 30.3.15), while the calendar counts.
    ///
    /// With COSEL clear, it is bit 5 of a counter that counts RTCCLK up from
    /// each tick of ck_apre: it falls at the tick and rises 32 edges later.
    /// With COSEL, it is bit 7 of SS, which rises with SS at 0xFF, every 256
    /// ticks from the first after the calendar's start. Both are a
    /// square wave as the RTC refuses other prescalers.
    fn calib_wave(&self, cx: &BusCx) -> Option<(Square, u64, u64)> {
        let clock = Regs::rtcclk(cx)?;
        let counter = self.counter?;
        let from = counter.from?;
        let (first, every) = if self.cr & COSEL == 0 {
            (from + 32, 64)
        } else {
            let every = 256 * self.prediv_a();
            let tick = counter.base + u64::from(counter.ss & 0xFF) + 1;
            (from + tick * self.prediv_a(), every)
        };
        let divider = u32::try_from(every).expect("the prescalers are small");
        let square = Square::new(Frequency::from_hz(clock.hz()), clock.edge(first)?);
        Some((square.divided_by(divider), first, every))
    }

    /// The RTCCLK edge of CALIB's first rising edge after the cycle being
    /// processed, at which the RTC takes its pin.
    pub(super) fn calib_rise(&self, cx: &BusCx) -> Option<u64> {
        let (_, first, every) = self.calib_wave(cx)?;
        let next = Regs::next_edge(cx).max(first);
        Some(first + (next - first).div_ceil(every) * every)
    }

    /// Drive the outputs as RTC_CR and the flags have them.
    pub(super) fn outputs_follow(&mut self, cx: &mut BusCx) {
        let tampalrm = self.tampalrm(cx);
        let taken = self.calib.is_some_and(|at| Regs::edge(cx).is_some_and(|edge| edge >= at));
        let calib = self.calib_wave(cx).filter(|_| taken).map(|(square, ..)| Drive::Clock(square));
        let mut nets = [None; 2];
        for ((output, carried), net) in self.outputs.iter_mut().zip(carried(self.cr)).zip(&mut nets)
        {
            let Some(output) = output else { continue };
            let drive = match carried {
                Some(Carried::Tampalrm) => Some(tampalrm),
                Some(Carried::Calib) => calib,
                None => None,
            };
            *net = carried.map(|_| output.pin.net);
            output.follow(drive, cx);
        }
        cx.shared_mut::<Shared>().rtc_outputs = nets;
        if let Some(Output { gpio: (letter, number), .. }) = self.outputs[0] {
            let needs = self.needs_input(self.cr, self.tafcr);
            let inputs = cx.shared_mut::<Shared>().inputs.get_mut(&letter);
            let port = inputs.expect("the port of an output of the RTC is in the shared state");
            port.rtc_needs_input = u16::from(needs) << number;
        }
    }

    /// Refuse a setup of the outputs in RTC_CR `value` that the model does not
    /// have.
    pub(super) fn outputs_check(&self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        if (value | self.cr & COE) & (OSEL | COE | OUT2EN | TAMPOE) == 0 {
            return Ok(());
        }
        if !self.layout.outputs {
            return refuse("the RTC's outputs (RTC_CR OSEL, COE, OUT2EN)");
        }
        self.calib_check(value, cx)?;
        self.open_drain_check(value, self.tafcr, cx)?;
        let mut pins = Vec::new();
        for (output, carried) in self.outputs.iter().zip(carried(value)) {
            match (output, carried) {
                (_, None) => {}
                (None, Some(_)) => {
                    return refuse(
                        "an output of the RTC on RTC_OUT1 or RTC_OUT2 without a pin on the \
                         part's package",
                    );
                }
                (Some(output), Some(_)) => pins.push(output.pin.net),
            }
        }
        if pins.len() == 2 && pins[0] == pins[1] {
            return refuse(
                "two outputs of the RTC on one pin, which carries RTC_OUT1 and RTC_OUT2 \
                 (RTC_CR COE, OUT2EN)",
            );
        }
        let mut inputs = nets(cx.shared::<Shared>(), |port| port.tamper);
        if value & TSE != 0 {
            inputs.extend(self.timestamp_input.map(|input| input.pin.net));
        }
        if pins.iter().any(|net| inputs.contains(net)) {
            return refuse(
                "an output of the RTC on a pin that a tamper input or RTC_TS has (RM0444 rev 6 \
                 table 153, RM0383 rev 4 table 25, RM0316 rev 10 table 136)",
            );
        }
        Ok(())
    }
}

impl Regs {
    /// Whether RTC_CR `cr` and RTC_TAFCR `tafcr` put RTC_ALARM out in
    /// open-drain mode on a family where the GPIO then has to be in input mode.
    fn needs_input(&self, cr: u32, tafcr: u32) -> bool {
        let needs = self.layout.tafcr.is_some_and(|layout| layout.alarm_needs_input);
        needs && cr & OSEL != 0 && tafcr & ALARMOUTTYPE == 0
    }

    /// Refuse the STM32F3's RTC_ALARM in open-drain mode on a pin whose GPIO is
    /// not in input mode: "In this particular case, the GPIO must be configured
    /// as input" (RM0316 rev 10 section 27.3.2).
    pub(super) fn open_drain_check(
        &self,
        cr: u32,
        tafcr: u32,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        let Some(output) = self.outputs[0].filter(|_| self.needs_input(cr, tafcr)) else {
            return Ok(());
        };
        let (letter, number) = output.gpio;
        if cx.shared::<Shared>().inputs[&letter].input_mode >> number & 1 == 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the RTC_ALARM output in open-drain mode on a pin whose GPIO is not in \
                       input mode, which the manual rules out",
            });
        }
        Ok(())
    }

    /// Refuse a setup of CALIB in RTC_CR `value` that the model does not have.
    fn calib_check(&self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        let old = self.cr;
        if old & COE != 0 {
            if value & COE == 0 {
                // A revision B STM32G071 on a NUCLEO-G071RB lets go of the pin
                // at times that the measurements do not explain.
                return refuse("switching CALIB off (RTC_CR COE)");
            }
            if (value ^ old) & COSEL != 0 {
                return refuse("a change of RTC_CR's COSEL while COE is set");
            }
            let calib = |cr| carried(cr).iter().position(|&c| c == Some(Carried::Calib));
            if calib(value) != calib(old) {
                return refuse(
                    "moving CALIB to another pin or off its pin while COE is set (RTC_CR OSEL, \
                     TAMPOE, OUT2EN)",
                );
            }
        }
        if value & !old & COE == 0 {
            return Ok(());
        }
        let counts = self.counter.is_some_and(|counter| counter.from.is_some());
        if !counts || self.init.is_some() || Regs::rtcclk(cx).is_none() {
            return refuse("the RTC's calibration output CALIB while the calendar does not count");
        }
        if self.calr & !LPCAL != 0 || !self.calibration.is_regular() {
            return refuse("CALIB with the smooth calibration (RTC_CR COE, RTC_CALR)");
        }
        // Section 30.3.15 gives the frequencies for PREDIV_A at 0x7F, and with
        // COSEL for PREDIV_S + 1 a multiple of 256. A revision B STM32G071 on
        // a NUCLEO-G071RB has the same square wave with PREDIV_A at 0x3F, an
        // irregular one at 0x5F, and none at 0x1F. RM0316 rev 10 section
        // 27.3.15 and RM0383 rev 4 section 17.3.14 give 0x7F alone too.
        let square = if value & COSEL == 0 {
            // RM0456 rev 7 section 63.3.18 gives 0x7F alone for the U5 too.
            let measured = self.layout.tafcr.is_none() && !self.has_binary_mode();
            self.prediv_a() == 128 || measured && self.prediv_a() == 64
        } else {
            let bcd = self.mode() == Mode::Bcd;
            self.mode() == Mode::Mixed || bcd && (self.prediv_s() + 1).is_multiple_of(256)
        };
        if !square {
            return refuse(
                "CALIB with prescalers that do not make it a square wave (RM0444 rev 6 section \
                 30.3.15, RM0383 rev 4 section 17.3.14, RM0316 rev 10 section 27.3.15)",
            );
        }
        Ok(())
    }
}

#[cfg(all(test, feature = "stm32g0"))]
mod tests;
