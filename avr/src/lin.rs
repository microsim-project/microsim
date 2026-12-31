//! The LIN and UART controller of the ATtiny87 and ATtiny167.
//!
//! DS40002167A chapter 15. LENA in LINCR turns the controller on, and LCMD
//! selects what it does: LIN commands with LCMD2 clear, the UART with it set.
//! It takes TXD, which idles high, and RXD over from their port while the
//! service that uses them is on. A bit lasts LBT × (LDIV + 1) cycles (section
//! 15.5.6.1), and a received one is the majority of three samples in its
//! middle.
//!
//! # UART
//!
//! A byte goes out as it is written to LINDAT, with LBUSY set up to the end of
//! its stop bit, where LTXOK is raised. LRXOK is raised as the stop bit of a
//! byte is sampled. A byte that comes in while LRXOK is set overwrites the one
//! before it, with LOVERR.
//!
//! # LIN
//!
//! After the command for a header the controller sends the break of 13 bits, a
//! delimiter of one, 0x55 and LINIDR, and raises LIDOK. With no command it
//! waits for the header of another node: a break of 10.5 to 28 bits, the synch
//! field, from whose falling edges it sets LBT unless LDISR is set, and the
//! identifier. The commands for a response then send the data buffer and the
//! checksum, or receive and check them. A sent bit that is not on RXD is a bit
//! error, so that RXD has to see the bus. A break ends a response, and starts
//! the next frame (section 15.5.11).
//!
//! The synch field is good to 2% (section 15.5.6.2), which LBT, counting from
//! 26 to 38, reaches by rounding to the nearest value. Each pair of bits may be
//! off by 20%.
//!
//! Only a response is checked for the frame time-out (sections 15.4.6.1 to
//! 15.4.6.3). It counts from the start of the break.
// TODO: measure on hardware when a frame starts after the write of LINDAT or
// LINCR, how long RXD is synchronised, which samples vote, whether LRXOK is
// raised with LFERR in UART mode, and whether a header alone can time out.
//!
//! Not decided by the datasheet, and a fault: a received byte with a wrong
//! parity bit in UART mode, a response without a header, a command that follows
//! an abort before the byte has ended, and changes of the timing or the format
//! while a byte is on its way.

use std::future::Future;
use std::pin::Pin;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId};
use microsim_core::sim::{first, join};
use microsim_core::{Finding, PeripheralFault};

use crate::layout::{Layout, ModelledRegister};
use crate::power;

#[cfg(test)]
mod tests;

// Data-space addresses.
pub const LINCR: u16 = 0xC8;
pub const LINSIR: u16 = 0xC9;
pub const LINENIR: u16 = 0xCA;
pub const LINERR: u16 = 0xCB;
pub const LINBTR: u16 = 0xCC;
pub const LINBRRL: u16 = 0xCD;
pub const LINBRRH: u16 = 0xCE;
pub const LINDLR: u16 = 0xCF;
pub const LINIDR: u16 = 0xD0;
pub const LINSEL: u16 = 0xD1;
pub const LINDAT: u16 = 0xD2;

/// The registers the model implements.
pub const REGISTERS: [ModelledRegister; 10] = [
    ModelledRegister { name: "LINCR", bytes: &[LINCR], reset: Some(0) },
    ModelledRegister { name: "LINSIR", bytes: &[LINSIR], reset: Some(0) },
    ModelledRegister { name: "LINENIR", bytes: &[LINENIR], reset: Some(0) },
    ModelledRegister { name: "LINERR", bytes: &[LINERR], reset: Some(0) },
    ModelledRegister { name: "LINBTR", bytes: &[LINBTR], reset: Some(NOMINAL_LBT as u32) },
    ModelledRegister { name: "LINBRR", bytes: &[LINBRRL, LINBRRH], reset: Some(0) },
    ModelledRegister { name: "LINDLR", bytes: &[LINDLR], reset: Some(0) },
    ModelledRegister { name: "LINIDR", bytes: &[LINIDR], reset: Some(0x80) },
    ModelledRegister { name: "LINSEL", bytes: &[LINSEL], reset: Some(0) },
    ModelledRegister { name: "LINDAT", bytes: &[LINDAT], reset: Some(0) },
];

// LINCR
const LSWRES: u8 = 1 << 7;
const LIN13: u8 = 1 << 6;
const LCONF: u8 = 0b11 << 4;
const LENA: u8 = 1 << 3;
const LCMD: u8 = 0b111;
/// LCMD2: the UART rather than LIN.
const UART: u8 = 0b100;
/// LCMD1 and LCMD0 in UART mode.
const UART_RX: u8 = 0b010;
const UART_TX: u8 = 0b001;
const LISTENING: u8 = 0b11 << 4;
// LCONF in LIN mode.
const NO_CHECKSUM: u8 = 0b01 << 4;
const NO_TIME_OUT: u8 = 0b10 << 4;
// LCONF in UART mode.
const EVEN_PARITY: u8 = 0b01 << 4;
const ODD_PARITY: u8 = 0b10 << 4;

// LINSIR, and LINENIR's lower bits.
const LBUSY: u8 = 1 << 4;
const LERR: u8 = 1 << 3;
const LIDOK: u8 = 1 << 2;
const LTXOK: u8 = 1 << 1;
const LRXOK: u8 = 1 << 0;

// LINERR
const LABORT: u8 = 1 << 7;
const LTOERR: u8 = 1 << 6;
const LOVERR: u8 = 1 << 5;
const LFERR: u8 = 1 << 4;
const LSERR: u8 = 1 << 3;
const LPERR: u8 = 1 << 2;
const LCERR: u8 = 1 << 1;
const LBERR: u8 = 1 << 0;

const LDISR: u8 = 1 << 7;
const LAINC: u8 = 1 << 3;

/// LBT after a reset, and as the controller waits for a header.
const NOMINAL_LBT: u8 = 32;
/// The least that LBT may be, by section 15.5.6.3.
const LEAST_LBT: u8 = 8;
const SYNCH: u8 = 0x55;
/// The bits of a break that is sent.
const BREAK_BITS: u64 = 13;

/// The interrupt vector numbers of the controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vectors {
    /// LIN_TC: a header or a response has ended.
    pub complete: u32,
    /// LIN_ERR.
    pub error: u32,
}

/// How the controller reaches its pins.
#[derive(Clone, Copy, Debug)]
pub struct Wires {
    /// A driver on a net that the port passes on to the TXD pin while the
    /// controller drives it.
    pub txd: DriverId,
    /// High while a receiver is on, which makes the port turn the RXD pin into
    /// an input.
    pub rxen: DriverId,
    /// The input that reads the RXD pin.
    pub rxd: InputId,
    /// What is sent, which the receiver reads in listening mode, where TXD does
    /// not have it.
    pub loopback: DriverId,
    /// The net of `loopback`.
    pub loopback_net: NetId,
}

/// The controller as a peripheral of the chip.
pub type Lin = Async<Regs>;

/// Create the controller.
pub fn placed(wires: Wires, layout: Layout, vectors: Vectors) -> Lin {
    Async::new(Regs::new(wires, layout, vectors), behaviour)
}

/// A future with others of its type to wait for the first of.
type Boxed<'a, T> = Pin<Box<dyn Future<Output = T> + Send + 'a>>;

/// Everything the controller does over time.
async fn behaviour(cx: Cx<Regs>) {
    let lin = service(&cx, |regs| regs.is_on(0, UART), || Box::pin(lin(&cx)));
    let receive = service(
        &cx,
        |regs| regs.is_on(UART | UART_RX, UART | UART_RX),
        || Box::pin(uart_receive(&cx)),
    );
    let send = service(
        &cx,
        |regs| regs.is_on(UART | UART_TX, UART | UART_TX),
        || Box::pin(uart_send(&cx)),
    );
    join(lin, join(receive, send)).await;
}

/// Run a service while it is on, from the start each time it is turned on.
async fn service<'a>(cx: &'a Cx<Regs>, is_on: fn(&Regs) -> bool, run: impl Fn() -> Boxed<'a, ()>) {
    loop {
        while !cx.regs(|regs| is_on(regs)) {
            cx.written().await;
        }
        let ended: Boxed<'_, ()> = Box::pin(async {
            while cx.regs(|regs| is_on(regs)) {
                cx.written().await;
            }
        });
        first([ended, run()]).await;
    }
}

// ---- lines ----

/// The level that the receiver sees.
fn line(cx: &Cx<Regs>) -> Level {
    let (wires, listening) = cx.regs(|regs| (regs.wires, regs.is_listening()));
    // Figure 15-6: what is sent and RXD in listening mode, RXD in the others.
    if listening && cx.level(wires.loopback_net) == Level::Low {
        return Level::Low;
    }
    cx.nets(|nets, _| nets.reading(wires.rxd))
}

fn is_high(cx: &Cx<Regs>) -> bool {
    line(cx) == Level::High
}

/// Wait until the line is at the level, or for `deadline`. Returns whether it
/// is at the level.
async fn line_until(cx: &Cx<Regs>, high: bool, deadline: Option<u64>) -> bool {
    let wires = cx.regs(|regs| regs.wires);
    let rxd = cx.nets(|nets, _| nets.input_net(wires.rxd));
    while is_high(cx) != high {
        let changes = [cx.changed(rxd), cx.changed(wires.loopback_net)];
        match deadline {
            Some(deadline) if deadline <= cx.now() => return false,
            Some(deadline) => _ = first(changes.into_iter().chain([cx.until(deadline)])).await,
            None => _ = first(changes).await,
        }
    }
    true
}

/// Wait for the line to fall. A line that is low already has to rise first.
async fn line_fall(cx: &Cx<Regs>) {
    line_until(cx, true, None).await;
    line_until(cx, false, None).await;
}

/// Send a level.
fn line_drive(cx: &Cx<Regs>, high: bool) {
    cx.access(|regs, bus| regs.line_drive(high, bus));
}

/// Sample the bit that started at the cycle `start`, by the majority of the
/// samples around its middle.
async fn bit_sample(cx: &Cx<Regs>, start: u64) -> bool {
    let (samples, period) = cx.regs(|regs| (u64::from(regs.lbt), regs.sample_cycles()));
    let mut highs = 0;
    for sample in samples / 2 - 1..=samples / 2 + 1 {
        cx.until(start + sample * period).await;
        let level = line(cx);
        highs += u8::from(level == Level::High);
        let net = cx.nets(|nets, _| nets.input_net(cx.regs(|regs| regs.wires.rxd)));
        let time = cx.nets(|_, clock| clock.time_of_edge(cx.now()));
        // A floating line reads as low, but on hardware it would be noise.
        let unclear = Finding::unclear_input(level, net, time, "the LIN/UART controller");
        let was_unclear =
            cx.regs(|regs| std::mem::replace(&mut regs.is_unclear, unclear.is_some()));
        if let Some(finding) = unclear.filter(|_| !was_unclear) {
            cx.report(finding);
        }
    }
    highs >= 2
}

/// The bits of a frame between its start and its stop bit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Received {
    byte: u8,
    parity: Option<bool>,
    /// Whether the stop bit was high.
    stop: bool,
}

/// Receive the frame whose start bit began at the cycle `start`, up to the
/// middle of its stop bit. Returns `None` if the start bit was noise.
async fn frame_receive(cx: &Cx<Regs>, start: u64, has_parity: bool) -> Option<Received> {
    let bit = cx.regs(|regs| {
        regs.is_receiving = true;
        regs.bit_cycles()
    });
    if bit_sample(cx, start).await {
        cx.regs(|regs| regs.is_receiving = false);
        return None;
    }
    let mut byte = 0;
    for n in 0..8 {
        byte |= u8::from(bit_sample(cx, start + (n + 1) * bit).await) << n;
    }
    let parity = if has_parity { Some(bit_sample(cx, start + 9 * bit).await) } else { None };
    let stop = bit_sample(cx, start + (9 + u64::from(has_parity)) * bit).await;
    cx.regs(|regs| regs.is_receiving = false);
    Some(Received { byte, parity, stop })
}

/// The parity bit that makes the ones of `byte` and it even or odd.
fn parity_of(lconf: u8, byte: u8) -> Option<bool> {
    let is_odd = !byte.count_ones().is_multiple_of(2);
    match lconf {
        EVEN_PARITY => Some(is_odd),
        ODD_PARITY => Some(!is_odd),
        _ => None,
    }
}

// ---- UART ----

async fn uart_send(cx: &Cx<Regs>) {
    loop {
        let Some(byte) = cx.regs(|regs| regs.uart_out) else {
            cx.written().await;
            continue;
        };
        let (bit, lconf) = cx.regs(|regs| (regs.bit_cycles(), regs.lincr & LCONF));
        let data = (0..8).map(|n| byte >> n & 1 != 0);
        let bits = std::iter::once(false).chain(data).chain(parity_of(lconf, byte)).chain([true]);
        for high in bits {
            line_drive(cx, high);
            cx.clocks(bit).await;
        }
        let now = cx.now();
        cx.regs(|regs| {
            regs.uart_out = None;
            regs.flag(LTXOK, now);
        });
    }
}

async fn uart_receive(cx: &Cx<Regs>) {
    loop {
        line_fall(cx).await;
        let lconf = cx.regs(|regs| regs.lincr & LCONF);
        let has_parity = [EVEN_PARITY, ODD_PARITY].contains(&lconf);
        let Some(received) = frame_receive(cx, cx.now(), has_parity).await else { continue };
        if received.parity != parity_of(lconf, received.byte) {
            cx.fault(PeripheralFault::Undefined {
                what: "a byte with a wrong parity bit in the LIN controller's UART mode",
            });
        }
        let now = cx.now();
        cx.regs(|regs| {
            if !received.stop {
                regs.error_flag(LFERR, now);
            }
            if regs.flags & LRXOK != 0 {
                regs.error_flag(LOVERR, now);
            }
            regs.uart_in = received.byte;
            regs.flag(LRXOK, now);
        });
    }
}

// ---- LIN ----

/// What the controller has been commanded to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Command {
    TxHeader = 0b001,
    RxResponse = 0b010,
    TxResponse = 0b011,
}

/// What ends the wait for a header.
enum Next {
    /// A break, which began at the cycle.
    Break(u64),
    /// The command to send one.
    Command,
}

async fn lin(cx: &Cx<Regs>) {
    let now = cx.now();
    cx.regs(|regs| regs.fell_at = now);
    let falls = async {
        loop {
            line_fall(cx).await;
            let now = cx.now();
            cx.regs(|regs| regs.fell_at = now);
        }
    };
    let frames = async {
        loop {
            let commanded = || async {
                while cx.regs(|regs| regs.running != Some(Command::TxHeader)) {
                    cx.written().await;
                }
                Next::Command
            };
            let responses = async {
                join(join(response_receive(cx), response_send(cx)), response_time_out(cx)).await;
                unreachable!("they do not end")
            };
            let waits: [Boxed<'_, Next>; 3] =
                [Box::pin(commanded()), Box::pin(break_receive(cx)), Box::pin(responses)];
            let next = first(waits).await.1;
            match next {
                Next::Command => header_send(cx).await,
                Next::Break(start) => {
                    let receive = async {
                        header_receive(cx, start).await;
                        Next::Break(start)
                    };
                    let waits: [Boxed<'_, Next>; 2] = [Box::pin(commanded()), Box::pin(receive)];
                    first(waits).await;
                }
            }
        }
    };
    join(falls, frames).await;
}

/// Wait for the end of a break of 10.5 to 28 bits, section 15.5.6.2.
async fn break_receive(cx: &Cx<Regs>) -> Next {
    loop {
        line_until(cx, false, None).await;
        line_until(cx, true, None).await;
        let now = cx.now();
        let (start, bit) = cx.regs(|regs| (regs.fell_at, regs.bit_cycles()));
        let halves = 2 * (now - start);
        if (21 * bit..=56 * bit).contains(&halves) {
            return Next::Break(start);
        }
    }
}

/// Receive the synch field and the identifier after a break.
async fn header_receive(cx: &Cx<Regs>, start: u64) {
    let now = cx.now();
    cx.access(|regs, bus| {
        // Section 15.5.11: "LBERR in case of Tx Response or LFERR in case of Rx
        // Response".
        match regs.running {
            Some(Command::RxResponse) => regs.fail(LFERR, now, bus),
            Some(Command::TxResponse) => regs.fail(LBERR, now, bus),
            Some(Command::TxHeader) | None => {}
        }
        regs.lbt_nominal();
        regs.header = None;
    });
    let received = async {
        line_fall(cx).await;
        synch_receive(cx).await?;
        loop {
            line_fall(cx).await;
            // Unless it was noise.
            if let Some(received) = frame_receive(cx, cx.now(), false).await {
                return if received.stop { Ok(received.byte) } else { Err(LFERR) };
            }
        }
    };
    let received = received.await;
    let now = cx.now();
    cx.access(|regs, bus| match received {
        Ok(byte) => regs.header_received(byte, start, now, bus),
        Err(error) => regs.fail(error, now, bus),
    });
}

/// Receive the synch field, which has just begun, and set LBT by it unless
/// LDISR is set. Returns the error that it has.
async fn synch_receive(cx: &Cx<Regs>) -> Result<(), u8> {
    let start = cx.now();
    let (bit, period, is_fixed) =
        cx.regs(|regs| (regs.bit_cycles(), regs.sample_cycles(), regs.is_fixed));
    if is_fixed {
        return match frame_receive(cx, start, false).await {
            Some(Received { stop: false, .. }) => Err(LFERR),
            Some(Received { byte: SYNCH, .. }) => Ok(()),
            _ => Err(LSERR),
        };
    }
    // 0x55 falls every second bit, five times with its start bit. Each may be
    // off by 20%.
    let mut last = start;
    for _ in 0..4 {
        let too_late = last + bit * 24 / 10 + 1;
        if !line_until(cx, true, Some(too_late)).await
            || !line_until(cx, false, Some(too_late)).await
        {
            return Err(LSERR);
        }
        let now = cx.now();
        if now - last < (bit * 16).div_ceil(10) {
            return Err(LSERR);
        }
        last = now;
    }
    let bit = cx.regs(|regs| {
        let samples = (last - start + 4 * period) / (8 * period);
        regs.lbt = samples as u8;
        regs.bit_cycles()
    });
    if bit_sample(cx, last + bit).await { Ok(()) } else { Err(LFERR) }
}

/// How a byte that was sent ended.
enum Sent {
    Whole,
    /// The bus did not have it.
    Wrong,
    /// It was given up before its end.
    Stopped,
}

/// Send bits while watching the bus, which is let go at the first that it does
/// not have. Returns after as many bits either way.
///
/// Section 15.5.9: "After detection of a LIN bit error the transmission is
/// aborted". Section 15.5.7.5: "Information on response (ex: error on byte) is
/// only available at the end of the serialization" of the byte.
async fn bits_send(cx: &Cx<Regs>, bits: impl IntoIterator<Item = bool>) -> Sent {
    let (bit, running) = cx.regs(|regs| (regs.bit_cycles(), regs.running));
    let mut is_wrong = false;
    for high in bits {
        let start = cx.now();
        if !is_wrong {
            line_drive(cx, high);
            is_wrong = bit_sample(cx, start).await != high;
            if cx.regs(|regs| regs.running != running) {
                return Sent::Stopped;
            }
            if is_wrong {
                line_drive(cx, true);
            }
        }
        cx.until(start + bit).await;
        if cx.regs(|regs| regs.running != running) {
            return Sent::Stopped;
        }
    }
    if is_wrong { Sent::Wrong } else { Sent::Whole }
}

/// Send a byte. Returns whether the command goes on after it.
async fn byte_send(cx: &Cx<Regs>, byte: u8) -> bool {
    let data = (0..8).map(move |n| byte >> n & 1 != 0);
    field_send(cx, std::iter::once(false).chain(data).chain([true])).await
}

async fn field_send(cx: &Cx<Regs>, bits: impl IntoIterator<Item = bool>) -> bool {
    let sent = bits_send(cx, bits).await;
    let now = cx.now();
    cx.access(|regs, bus| match sent {
        Sent::Stopped => false,
        Sent::Wrong => {
            regs.fail(LBERR, now, bus);
            false
        }
        Sent::Whole if regs.is_aborting => {
            regs.fail(LABORT, now, bus);
            false
        }
        Sent::Whole => true,
    })
}

/// Send a header, with a delimiter of one bit after the break: figure 15-12 has
/// 34 bits for it.
async fn header_send(cx: &Cx<Regs>) {
    let start = cx.now();
    let id = cx.regs(|regs| {
        regs.header = None;
        regs.protected_id()
    });
    let break_field = (0..=BREAK_BITS).map(|n| n == BREAK_BITS);
    if field_send(cx, break_field).await && byte_send(cx, SYNCH).await && byte_send(cx, id).await {
        let now = cx.now();
        cx.regs(|regs| {
            regs.running = None;
            regs.header_ended(start, now);
        });
    }
}

async fn response_send(cx: &Cx<Regs>) {
    loop {
        while cx.regs(|regs| regs.running != Some(Command::TxResponse)) {
            cx.written().await;
        }
        while let Some(byte) = cx.regs(|regs| regs.byte_out()) {
            if !byte_send(cx, byte).await {
                break;
            }
            let now = cx.now();
            cx.regs(|regs| regs.byte_done(byte, now));
        }
    }
}

async fn response_receive(cx: &Cx<Regs>) {
    loop {
        line_fall(cx).await;
        let Some(received) = frame_receive(cx, cx.now(), false).await else { continue };
        let now = cx.now();
        cx.access(|regs, bus| {
            if regs.running != Some(Command::RxResponse) {
                return;
            }
            if regs.is_aborting {
                regs.fail(LABORT, now, bus);
            } else if !received.stop {
                regs.fail(LFERR, now, bus);
            } else if regs.count < regs.length || regs.checksum() == received.byte {
                regs.byte_done(received.byte, now);
            } else {
                regs.fail(LCERR, now, bus);
            }
        });
    }
}

/// Give up a response that has not ended with the frame's greatest length.
async fn response_time_out(cx: &Cx<Regs>) {
    loop {
        let now = cx.now();
        match cx.regs(|regs| regs.deadline) {
            None => cx.written().await,
            Some(deadline) if now < deadline => {
                first([cx.until(deadline), cx.written()]).await;
            }
            Some(_) => cx.access(|regs, bus| regs.fail(LTOERR, now, bus)),
        }
    }
}

/// The registers and flags.
#[derive(Clone)]
pub struct Regs {
    wires: Wires,
    layout: Layout,
    vectors: Vectors,
    /// LINCR but for LSWRES. In LIN mode its LCMD is that of `running`.
    lincr: u8,
    /// LIDOK, LTXOK and LRXOK.
    flags: u8,
    /// LIDST as in LINSIR.
    status: u8,
    enabled: u8,
    errors: u8,
    /// The cycle at which each flag of LINSIR was last raised, from bit 0.
    raised_at: [u64; 4],
    /// LDISR.
    is_fixed: bool,
    lbt: u8,
    ldiv: u16,
    /// LTXDL and LRXDL.
    lengths: u8,
    id: u8,
    linsel: u8,
    buffer: [u8; 8],
    /// The last byte received in UART mode.
    uart_in: u8,
    /// The byte that is sent in UART mode.
    uart_out: Option<u8>,
    running: Option<Command>,
    /// LIN Abort waits for the end of a byte.
    is_aborting: bool,
    /// The start of the frame whose header has ended, until its response has.
    header: Option<u64>,
    /// How many bytes of data the response has, and has had.
    length: u8,
    count: u8,
    /// The sum of the response's bytes so far.
    sum: u8,
    deadline: Option<u64>,
    /// When the line last fell in LIN mode.
    fell_at: u64,
    /// A byte is coming in.
    is_receiving: bool,
    /// The last sample was of an unclear level, which has been reported.
    is_unclear: bool,
}

impl Regs {
    fn new(wires: Wires, layout: Layout, vectors: Vectors) -> Regs {
        Regs {
            wires,
            layout,
            vectors,
            lincr: 0,
            flags: 0,
            status: 0,
            enabled: 0,
            errors: 0,
            raised_at: [0; 4],
            is_fixed: false,
            lbt: NOMINAL_LBT,
            ldiv: 0,
            lengths: 0,
            id: 0,
            linsel: 0,
            buffer: [0; 8],
            uart_in: 0,
            uart_out: None,
            running: None,
            is_aborting: false,
            header: None,
            length: 0,
            count: 0,
            sum: 0,
            deadline: None,
            fell_at: 0,
            is_receiving: false,
            is_unclear: false,
        }
    }

    /// Whether it is enabled with the bits of LCMD in `mask` as in `command`.
    fn is_on(&self, command: u8, mask: u8) -> bool {
        self.lincr & LENA != 0 && self.lincr & mask == command
    }

    fn is_uart(&self) -> bool {
        self.lincr & UART != 0
    }

    fn is_listening(&self) -> bool {
        self.lincr & LCONF == LISTENING
    }

    /// Figure 15-7: a node is not busy while it receives a header. Section
    /// 15.5.5.2: "The busy signal is not generated during a byte reception".
    fn is_busy(&self) -> bool {
        self.running.is_some() || self.uart_out.is_some()
    }

    fn sample_cycles(&self) -> u64 {
        u64::from(self.ldiv) + 1
    }

    fn bit_cycles(&self) -> u64 {
        u64::from(self.lbt) * self.sample_cycles()
    }

    /// LINIDR, with the parity bits of section 15.6.8.
    fn protected_id(&self) -> u8 {
        let bit = |n: u8| self.id >> n & 1;
        let lp0 = bit(4) ^ bit(2) ^ bit(1) ^ bit(0);
        let lp1 = 1 ^ bit(1) ^ bit(3) ^ bit(4) ^ bit(5);
        lp1 << 7 | lp0 << 6 | self.id
    }

    // ---- flags ----

    fn flag(&mut self, flag: u8, cycle: u64) {
        if self.flags & flag == 0 {
            self.flags |= flag;
            self.raised_at[flag.trailing_zeros() as usize] = cycle;
        }
    }

    fn error_flag(&mut self, error: u8, cycle: u64) {
        if self.errors == 0 {
            self.raised_at[LERR.trailing_zeros() as usize] = cycle;
        }
        self.errors |= error;
    }

    /// LINSIR but for LIDST and LBUSY.
    fn requests(&self) -> u8 {
        self.flags | (u8::from(self.errors != 0) * LERR)
    }

    // ---- LIN ----

    /// Section 15.5.6.2: "When waiting for Rx Header, LBT[5:0] = 32".
    fn lbt_nominal(&mut self) {
        if !self.is_fixed {
            self.lbt = NOMINAL_LBT;
        }
    }

    /// Section 15.5.9: "After each LIN error, the LIN controller stops its
    /// previous activity and returns to its withdrawal mode".
    fn fail(&mut self, error: u8, cycle: u64, cx: &mut BusCx) {
        self.error_flag(error, cycle);
        self.command_end();
        self.header = None;
        self.lbt_nominal();
        self.line_drive(true, cx);
    }

    fn command_end(&mut self) {
        self.running = None;
        self.is_aborting = false;
        self.deadline = None;
    }

    fn header_received(&mut self, byte: u8, start: u64, cycle: u64, cx: &mut BusCx) {
        self.id = byte & 0x3F;
        if self.protected_id() == byte {
            self.header_ended(start, cycle);
            return;
        }
        // Section 15.5.9 has the application see to a parity error, which may
        // take the identifier for a known one and go on with the response.
        let lbt = self.lbt;
        self.fail(LPERR, cycle, cx);
        (self.lbt, self.header) = (lbt, Some(start));
    }

    fn header_ended(&mut self, start: u64, cycle: u64) {
        self.header = Some(start);
        self.status = if self.id >= 0x3C { (0b100 | self.id & 0b11) << 5 } else { 0 };
        if self.lincr & LIN13 != 0 {
            let length = [2, 2, 4, 8][usize::from(self.id >> 4)];
            self.lengths = length << 4 | length;
        }
        self.flag(LIDOK, cycle);
    }

    fn response_start(&mut self, command: Command) -> Result<(), PeripheralFault> {
        let Some(start) = self.header else {
            return Err(PeripheralFault::Undefined {
                what: "a LIN response that does not follow a header (LINCR LCMD)",
            });
        };
        let lconf = self.lincr & LCONF;
        let is_send = command == Command::TxResponse;
        let length = if is_send { self.lengths >> 4 } else { self.lengths & 0xF }.min(8);
        if length == 0 && lconf == NO_CHECKSUM {
            return Err(PeripheralFault::Undefined {
                what: "a LIN response without data and checksum (LINDLR, LINCR LCONF)",
            });
        }
        // The other length counts.
        self.lengths = if is_send { length << 4 } else { length };
        (self.length, self.count) = (length, 0);
        self.sum = if self.lincr & LIN13 == 0 { self.protected_id() } else { 0 };
        self.header = None;
        // Section 15.6.1 has no time-out for a frame without a checksum either,
        // which table 15-3 does not say.
        if ![NO_CHECKSUM, NO_TIME_OUT].contains(&lconf) {
            // Figure 15-12: 1.4 times 34 bits and 10 for each byte.
            let bits = 34 + 10 * (u64::from(length) + 1);
            self.deadline = Some(start + bits * 14 * self.bit_cycles() / 10);
        }
        self.running = Some(command);
        Ok(())
    }

    fn checksum(&self) -> u8 {
        !self.sum
    }

    /// The next byte of the response to send, unless it has ended.
    fn byte_out(&self) -> Option<u8> {
        self.running.filter(|&command| command == Command::TxResponse)?;
        let byte = self.buffer.get(usize::from(self.count)).filter(|_| self.count < self.length);
        Some(byte.copied().unwrap_or_else(|| self.checksum()))
    }

    /// A byte of the response has been sent or received.
    fn byte_done(&mut self, byte: u8, cycle: u64) {
        let is_send = self.running == Some(Command::TxResponse);
        let is_data = self.count < self.length;
        if is_data {
            // A sum with carry, section 15.5.12.
            let (sum, carry) = self.sum.overflowing_add(byte);
            self.sum = sum + u8::from(carry);
            self.buffer[usize::from(self.count)] = byte;
            self.count += 1;
            self.lengths = if is_send {
                self.lengths & 0xF0 | self.count
            } else {
                self.count << 4 | self.lengths & 0x0F
            };
        }
        let without_checksum = self.lincr & LCONF == NO_CHECKSUM;
        if !is_data || self.count == self.length && without_checksum {
            self.command_end();
            self.lbt_nominal();
            self.flag(if is_send { LTXOK } else { LRXOK }, cycle);
        }
    }

    // ---- pins ----

    /// Put a level on TXD, which is high in listening mode by figure 15-6.
    fn line_drive(&mut self, high: bool, cx: &mut BusCx) {
        let drive = |high| if high { Drive::High } else { Drive::Low };
        cx.drive(self.wires.loopback, drive(high));
        let is_on = self.is_on(0, UART) || self.is_on(UART | UART_TX, UART | UART_TX);
        let txd = if is_on { drive(high || self.is_listening()) } else { Drive::HighZ };
        cx.drive(self.wires.txd, txd);
    }

    /// Take the pins of what is on, and let the others go.
    fn pins_take(&mut self, cx: &mut BusCx) {
        if !self.is_busy() {
            self.line_drive(true, cx);
        }
        let listens = self.lincr & LENA != 0 && self.is_listening();
        let is_on = self.is_on(0, UART) || self.is_on(UART | UART_RX, UART | UART_RX) || listens;
        cx.drive(self.wires.rxen, if is_on { Drive::High } else { Drive::HighZ });
    }

    // ---- register access ----

    fn read(&mut self, addr: u16) -> u8 {
        match self.layout.model(addr) {
            LINCR => self.lincr | self.running_command(),
            LINSIR => self.status | (u8::from(self.is_busy()) * LBUSY) | self.requests(),
            LINENIR => self.enabled,
            LINERR => self.errors,
            LINBTR => (u8::from(self.is_fixed) * LDISR) | self.lbt,
            LINBRRL => self.ldiv as u8,
            LINBRRH => (self.ldiv >> 8) as u8,
            LINDLR => self.lengths,
            LINIDR => self.protected_id(),
            LINSEL => self.linsel,
            LINDAT if self.is_uart() => {
                self.flags &= !LRXOK;
                self.errors = 0;
                self.uart_in
            }
            LINDAT => self.buffer[self.index_next()],
            _ => unreachable!("not a register of the LIN controller: {addr:#x}"),
        }
    }

    /// LCMD in LIN mode, which goes back to 0 as a command ends.
    fn running_command(&self) -> u8 {
        self.running.filter(|_| !self.is_aborting).map_or(0, |command| command as u8)
    }

    /// LINDX, which each access of LINDAT advances unless LAINC is set.
    fn index_next(&mut self) -> usize {
        let index = self.linsel & 0b111;
        if self.linsel & LAINC == 0 {
            self.linsel = (index + 1) & 0b111;
        }
        index.into()
    }

    fn write(&mut self, addr: u16, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        let register = self.layout.model(addr);
        // Section 15.5.5.1: "When the busy signal is set, some registers are
        // locked".
        let locked = [LINBRRL, LINBRRH, LINDLR, LINIDR, LINDAT];
        if self.running.is_some() && locked.contains(&register) {
            return if self.is_aborting { Err(AFTER_ABORT) } else { Ok(()) };
        }
        match register {
            LINCR => return self.control_write(value, cycle),
            LINSIR => {
                self.flags &= !value;
                if value & LERR != 0 {
                    self.errors = 0;
                }
            }
            LINENIR => self.enabled = value & 0x0F,
            LINERR => {}
            // Figure 15-8, which has a write do nothing with LENA set.
            LINBTR if self.lincr & LENA != 0 => {}
            LINBTR => {
                self.is_fixed = value & LDISR != 0;
                self.lbt = if self.is_fixed { value & 0x3F } else { NOMINAL_LBT };
                if self.lbt < LEAST_LBT {
                    return Err(PeripheralFault::Undefined {
                        what: "a LIN bit of less than 8 samples (LINBTR LBT)",
                    });
                }
            }
            LINBRRL => self.divider_write(self.ldiv & 0xFF00 | u16::from(value))?,
            LINBRRH => {
                self.divider_write(u16::from(value & 0x0F) << 8 | self.ldiv & 0xFF)?;
            }
            // Section 15.5.7.6: "disables the writing in LINDLR register".
            LINDLR if self.is_uart() => {}
            LINDLR => self.lengths = value,
            LINIDR => self.id = value & 0x3F,
            LINSEL => self.linsel = value & 0x0F,
            LINDAT if !self.is_uart() => {
                let index = self.index_next();
                self.buffer[index] = value;
            }
            LINDAT if !self.is_on(UART | UART_TX, UART | UART_TX) => {
                return Err(PeripheralFault::Undefined {
                    what: "writing LINDAT in UART mode without the transmitter on (LINCR)",
                });
            }
            // Section 15.5.5.2: LINDAT is locked during a transmission.
            LINDAT if self.uart_out.is_some() => {}
            LINDAT => {
                self.flags &= !LTXOK;
                self.uart_out = Some(value);
            }
            _ => unreachable!("not a register of the LIN controller: {addr:#x}"),
        }
        Ok(())
    }

    fn divider_write(&mut self, ldiv: u16) -> Result<(), PeripheralFault> {
        if ldiv != self.ldiv && (self.uart_out.is_some() || self.is_receiving) {
            return Err(PeripheralFault::Undefined {
                what: "changing the LIN controller's baud rate while it sends or receives (LINBRR)",
            });
        }
        self.ldiv = ldiv;
        Ok(())
    }

    fn control_write(&mut self, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        if value & LSWRES != 0 {
            // Table 15-2.
            let new = Regs::new(self.wires, self.layout.clone(), self.vectors);
            *self = Regs { ldiv: self.ldiv, ..new };
            return Ok(());
        }
        let was_uart = self.is_uart();
        let is_uart = value & UART != 0;
        if value & LENA == 0 || is_uart != was_uart {
            // "The kill command is taken into account immediately".
            if value & LENA != 0 && self.is_busy() && (self.lincr ^ value) & (LIN13 | LCONF) != 0 {
                return Err(PeripheralFault::Undefined {
                    what: "changing LIN13 or LCONF in LINCR with the write that ends a transfer",
                });
            }
            self.command_end();
            (self.uart_out, self.header, self.is_receiving) = (None, None, false);
        }
        if is_uart {
            self.lengths = 0;
            return self.uart_control_write(value);
        }
        if let Some(running) = self.running {
            return self.busy_control_write(value & LCMD, running, cycle);
        }
        self.lincr = value & !LCMD;
        if value & LENA == 0 {
            return Ok(());
        }
        match value & LCMD {
            0b001 => self.running = Some(Command::TxHeader),
            0b010 => self.response_start(Command::RxResponse)?,
            0b011 => self.response_start(Command::TxResponse)?,
            _ => {}
        }
        Ok(())
    }

    fn uart_control_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if self.uart_out.is_some() {
            if value & UART_TX == 0 {
                return Err(PeripheralFault::Undefined {
                    what: "turning the UART transmitter of the LIN controller off while it sends \
                           (LINCR LCMD)",
                });
            }
            // LIN13 and LCONF are locked.
            self.lincr = self.lincr & !LCMD | value & LCMD;
        } else {
            if self.is_receiving && value & UART_RX != 0 && (self.lincr ^ value) & LCONF != 0 {
                return Err(PeripheralFault::Undefined {
                    what: "changing the LIN controller's UART format while it receives \
                           (LINCR LCONF)",
                });
            }
            self.lincr = value;
        }
        self.is_receiving &= value & UART_RX != 0;
        Ok(())
    }

    /// A LIN command while another runs. The rest of LINCR is locked.
    fn busy_control_write(
        &mut self,
        command: u8,
        running: Command,
        cycle: u64,
    ) -> Result<(), PeripheralFault> {
        if command == 0 {
            // Section 15.5.5.1: "the abort command is taken into account at the
            // end of the byte". Section 15.4.6.1 has it "immediately".
            self.is_aborting = true;
        } else if self.is_aborting {
            return Err(AFTER_ABORT);
        } else if command == running as u8 {
            return Err(PeripheralFault::Undefined {
                what: "writing the LIN command that runs again (LINCR LCMD)",
            });
        } else {
            self.error_flag(LOVERR, cycle);
        }
        Ok(())
    }
}

/// What depends on when an abort takes effect.
const AFTER_ABORT: PeripheralFault = PeripheralFault::Undefined {
    what: "using the LIN controller between an abort and the end of the byte (LINCR LCMD)",
};

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(Regs::read(self, addr as u16).into())
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Regs::write(self, addr as u16, value as u8, cx.cycle)?;
        if self.layout.model(addr as u16) == LINCR {
            if self.is_aborting && self.running == Some(Command::RxResponse) && !self.is_receiving {
                // There is no byte to wait for.
                self.fail(LABORT, cx.cycle, cx);
            }
            self.pins_take(cx);
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let active = (0..4).filter(|&bit| {
            self.requests() & self.enabled & 1 << bit != 0 && self.raised_at[bit] < cycle
        });
        active.fold(0, |vectors, bit| {
            let is_error = 1 << bit == LERR;
            vectors | 1 << if is_error { self.vectors.error } else { self.vectors.complete }
        })
    }

    /// See `power.rs`.
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal == power::STOP && self.lincr & LENA != 0 {
            cx.report(Finding::clock_stopped(cx.time(), "the enabled LIN/UART controller"));
        }
        Ok(())
    }
}
