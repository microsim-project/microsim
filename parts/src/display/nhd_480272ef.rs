//! The NHD-4.3-480272EF-ASXP: a TFT panel of 480 by 272 pixels with a parallel
//! RGB interface of 24 bits.
//!
//! Written from Newhaven Display's product specification, revision 10. Pages
//! are those printed on it. The driver in the panel is Sitronix's SC7283, whose
//! datasheet the model does not follow.
//!
//! The panel takes a pixel from R0 to B7 at each edge of CLKIN at which DEN is
//! high. A test reads the picture through the handle [`Screen`], once a frame
//! is complete.
//!
//! # Modes
//!
//! HSD, VSD and DEN select the mode (page 4). In DE mode HSD and VSD are low. A
//! frame begins with the first line after a vertical blanking, which is where
//! no line begins for longer than two of the longest take. In SYNC-DE mode
//! they have their pulses too, which the model holds to the table on page 6.
//! The pixels are where DEN has them in both.
//!
//! The figures on pages 7 and 8 have pulses of either polarity, which the
//! driver's HDPOL and VDPOL choose, and the document does not say which the
//! panel has. The model takes both. The back porch counts from the start of the
//! pulse: only so do the typical values on page 6 add up to the periods there,
//! as 43 + 480 + 8 = 531 and 12 + 272 + 8 = 292.
//!
//! SYNC mode, in which DEN is low, stops the run, as the panel then begins a
//! line where registers have it that the document does not give.
//!
//! # Which edge
//!
//! The table of the pins (page 4) has CLKIN with "Rising Edge". The figure of
//! the AC characteristics (page 6) measures the setup and hold times from the
//! falling edge, and in the figures of the modes (pages 7 to 9) the data change
//! at the rising one. The model takes the falling edge. [`Screen::latch_set`]
//! has it take the other.
// TODO: settle the edge and the polarities with the SC7283's datasheet or a
// panel.
//!
//! # Findings
//!
//! - CLKIN slower than 8 MHz or faster than 12 MHz, or with a duty cycle
//!   outside 40 % to 60 %.
//! - Less than 12 ns of setup or hold time, of which there is one finding for
//!   the data of each line.
//! - A line, a frame, a pulse or a porch outside the table on page 6. It also
//!   has a period of HSYNC of 55 to 65 µs, which a CLKIN of 12 MHz with its 485
//!   to 598 clocks does not meet, and which the model leaves out.
//! - STBYB high less than 10 ms after the supply (T1 on page 10).
//! - Data that float or that nobody knows, at a pixel.
//!
//! The model goes on as if the requirement had been met.
//!
//! # Not modelled
//!
//! The backlight, its supply and its place in the power sequences. The picture
//! is there as soon as its last pixel is, and stays when the signals stop.

use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use microsim_core::Finding;
use microsim_core::param::{Parameters, Table};
use microsim_core::part::{Document, Handle};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time, first};
use microsim_core::units::Voltage;

use super::Image;
use crate::description::{Column, Description, Supply, UNCONNECTED};

mod scan;

use scan::Scan;

/// The pixels of a line.
pub const WIDTH: usize = 480;
/// The lines.
pub const HEIGHT: usize = 272;

/// The setup and the hold time of every input, page 6.
const AROUND: Time = Time::from_ns(12);
/// T1 of the power-on sequence, page 10.
const WAKE: Time = Time::from_ms(10);

/// The least and the most of a count, page 6.
type Range = (u64, u64);
/// Fclk, in hertz.
const CLOCK: Range = (8_000_000, 12_000_000);
/// Th, Thb, Thfp and Thpw, in clocks.
const LINE: Range = (485, 598);
const LINE_BACK: Range = (3, 43);
const LINE_FRONT: Range = (2, 75);
const LINE_PULSE: Range = (2, 43);
/// Tv, Tvbp, Tvfp and Tvpw, in lines.
const FRAME: Range = (276, 321);
const FRAME_BACK: Range = (2, 12);
const FRAME_FRONT: Range = (2, 37);
const FRAME_PULSE: Range = (2, 12);

/// The edge of CLKIN at which the panel takes its inputs.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Latch {
    Rising,
    #[default]
    Falling,
}

/// The nets the panel's pins are on, by their names on page 4. The data lines
/// are from bit 0 on.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub red: [NetId; 8],
    pub green: [NetId; 8],
    pub blue: [NetId; 8],
    pub clkin: NetId,
    pub stbyb: NetId,
    pub hsd: NetId,
    pub vsd: NetId,
    pub den: NetId,
}

/// What a test sees of the panel: its handle.
#[derive(Clone, Debug, Default)]
pub struct Screen(Arc<Mutex<Shown>>);

#[derive(Debug, Default)]
struct Shown {
    image: Option<Image>,
    frames: u64,
    latch: Latch,
}

impl Screen {
    /// The picture of the last complete frame. `None` before the first, in
    /// standby and without a supply.
    pub fn image(&self) -> Option<Image> {
        self.shown().image.clone()
    }

    /// How many frames were complete since the simulation began. It tells a
    /// test that the picture is a new one.
    pub fn frames(&self) -> u64 {
        self.shown().frames
    }

    /// Have the panel take its inputs at the other edge than the model assumes,
    /// from the next line on.
    pub fn latch_set(&self, latch: Latch) {
        self.shown().latch = latch;
    }

    fn shown(&self) -> MutexGuard<'_, Shown> {
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }
}

/// Newhaven Display's NHD-4.3-480272EF-ASXP. Its pins are those of page 4, and
/// its supply that of page 5.
pub static NHD_4_3_480272EF_ASXP: Description = Description {
    names: &[("NHD-4.3-480272EF-ASXP", "FFC40")],
    pins: &[
        "LED-",
        "LED+",
        "GND",
        "VDD",
        "R0",
        "R1",
        "R2",
        "R3",
        "R4",
        "R5",
        "R6",
        "R7",
        "G0",
        "G1",
        "G2",
        "G3",
        "G4",
        "G5",
        "G6",
        "G7",
        "B0",
        "B1",
        "B2",
        "B3",
        "B4",
        "B5",
        "B6",
        "B7",
        "GND",
        "CLKIN",
        "STBYB",
        "HSD",
        "VSD",
        "DEN",
        UNCONNECTED,
        "GND",
        UNCONNECTED,
        UNCONNECTED,
        UNCONNECTED,
        UNCONNECTED,
    ],
    supply: Some(Supply { vcc: "VDD", ..Supply::vcc_to_gnd(3_000, 3_300, 3_600) }),
    outputs: &[],
    contents: None,
    documents: &[Document::new(
        "NHD-4.3-480272EF-ASXP",
        "10",
        "NHD-4.3-480272EF-ASXP 4.3 inch 480x272 TFT with 24-bit RGB interface, product \
         specification",
        "https://newhavendisplay.com/content/specs/NHD-4.3-480272EF-ASXP.pdf",
    )],
    symbols: &[],
    columns: &[Column {
        from: Voltage::from_mv(3_000),
        parameters: Table { rows: &[] },
        add: |sim, pin, _: &Parameters, _| Some(Handle::new(add(sim, pinout(pin)))),
    }],
};

/// The nets of the panel's pins, from the net on each by name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        red: ["R0", "R1", "R2", "R3", "R4", "R5", "R6", "R7"].map(pin),
        green: ["G0", "G1", "G2", "G3", "G4", "G5", "G6", "G7"].map(pin),
        blue: ["B0", "B1", "B2", "B3", "B4", "B5", "B6", "B7"].map(pin),
        clkin: pin("CLKIN"),
        stbyb: pin("STBYB"),
        hsd: pin("HSD"),
        vsd: pin("VSD"),
        den: pin("DEN"),
    }
}

/// Put the panel on the board.
pub fn add(sim: &mut Builder, pins: Pins) -> Screen {
    let screen = Screen::default();
    let handle = screen.clone();
    sim.powered_spawn(move |cx| panel(cx, pins, screen.clone()));
    handle
}

/// The picture goes with the supply.
struct Lit(Screen);

impl Drop for Lit {
    fn drop(&mut self) {
        self.0.shown().image = None;
    }
}

async fn panel(cx: TaskCx, pins: Pins, screen: Screen) {
    let lit = Lit(screen);
    let started = cx.now();
    loop {
        standby(cx, pins).await;
        if cx.now() - started < WAKE {
            let by = "STBYB high 10 ms after VDD (T1)";
            cx.report(Finding::setup_time(pins.stbyb, cx.now(), by));
        }
        let mut scan = Scan::new(cx, pins, &lit.0);
        while cx.level(pins.stbyb) == Level::High {
            let changes = [pins.den, pins.hsd, pins.vsd, pins.stbyb].map(|net| cx.changed(net));
            scan.step();
            first(changes).await;
        }
        lit.0.shown().image = None;
    }
}

/// Wait until STBYB is high. It may float until the firmware sets its pin up,
/// but not once there is something to show.
async fn standby(cx: TaskCx, pins: Pins) {
    while cx.level(pins.stbyb) != Level::High {
        let changes = [pins.stbyb, pins.den].map(|net| cx.changed(net));
        if cx.level(pins.den) == Level::High {
            let level = cx.level(pins.stbyb);
            let unclear = Finding::unclear_input(level, pins.stbyb, cx.now(), "STBYB");
            unclear.into_iter().for_each(|finding| cx.report(finding));
        }
        first(changes).await;
    }
}

#[cfg(test)]
mod tests;
