//! What the QMI does on the pins: transfers for the address windows, and the
//! records of the direct mode.

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, DriverId};
use microsim_core::sim::{Time, first};

use super::window::{External, Miss};
use super::{Pace, rfmt, tx};
use crate::Shared;
use crate::line::{Line, level};

/// The place of SD0's pad among the pads of the QSPI bank. SD1 to SD3 follow
/// it.
const SD0: usize = 2;

const RELEASED: [Drive; 4] = [Drive::HighZ; 4];
/// The data lines while a single line sends nothing: "SD0/MOSI is held asserted
/// low during the dummy phase, and SD1...SD3 are tristated" (table 1407).
const SINGLE: [Drive; 4] = [Drive::Low, Drive::HighZ, Drive::HighZ, Drive::HighZ];

/// The lines that bring data at a width of 1, 2 or 4, the one with the highest
/// bit first: "higher-numbered data lines carry more-significant bits" (section
/// 12.14.2), and at serial width "the device responds with data" on SD1.
fn receiving(width: u32) -> &'static [usize] {
    match width {
        1 => &[1],
        2 => &[1, 0],
        _ => &[3, 2, 1, 0],
    }
}

/// How the transfers for the window are set up, by its TIMING, RFMT and RCMD.
#[derive(Clone, Copy)]
struct Setup {
    pace: Pace,
    timing: u32,
    format: u32,
    command: u32,
}

impl Setup {
    /// The width of the phase whose field in RFMT starts at `field`.
    fn width(&self, field: u32) -> u32 {
        1 << (self.format >> field & 3)
    }

    /// COOLDOWN: how long the chip select stays low after a transfer, for the
    /// next to go on from it, in cycles. None if it does not.
    fn cooldown(&self) -> Option<u64> {
        match self.timing >> 30 {
            0 => None,
            cooldown => Some(64 * u64::from(cooldown) + self.pace.half()),
        }
    }

    /// Whether a transfer that ends before `address` has reached the end of a
    /// page of PAGEBREAK.
    fn is_page_end(&self, address: u32) -> bool {
        let page = [0, 256, 1024, 4096][(self.timing >> 28 & 3) as usize];
        page != 0 && address.is_multiple_of(page)
    }

    fn select_setup(&self) -> u64 {
        (self.timing >> 25 & 1).into()
    }

    fn select_hold(&self) -> u64 {
        (self.timing >> 23 & 3).into()
    }

    /// MAX_SELECT: for how long the chip select may be low, in cycles.
    fn max_select(&self) -> Option<u64> {
        match self.timing >> 17 & 0x3F {
            0 => None,
            max => Some(64 * u64::from(max)),
        }
    }

    fn min_deselect(&self) -> u64 {
        (self.timing >> 12 & 0x1F).into()
    }
}

/// A transfer for the window that is over, with the chip select still low.
#[derive(Clone, Copy)]
struct Open {
    setup: Setup,
    /// The address after its last byte, where another can go on from it, if one
    /// can.
    next: Option<u32>,
    /// The cycle at which the chip select goes high, if nothing goes on from
    /// it.
    until: u64,
}

/// The QMI's outputs, and how the transfer in progress clocks them.
struct Wires<'a> {
    cx: &'a Cx<External>,
    clock: Line,
    select: Line,
    data: [Line; 4],
    /// The cycle at which the last period of the serial clock ended.
    ended: u64,
    /// The cycle by which its data had been sampled.
    sampled: u64,
    /// The cycle at which the chip select last went low for the window.
    selected: u64,
    /// The first cycle at which it may do so again.
    free: u64,
}

impl Wires<'_> {
    fn put(&mut self, out: [Drive; 4]) {
        for (line, drive) in self.data.iter_mut().zip(out) {
            line.set(drive, self.cx);
        }
    }

    /// Drive the chip select as the registers and the transfer have it.
    fn select(&mut self) {
        let selects = self.cx.regs(|external| external.qmi.block.selects());
        self.select.set(level(!selects), self.cx);
    }

    /// One period of the serial clock, which starts now, with `out` on the data
    /// lines. Returns what the lines in `lines` bring, the first of them in the
    /// highest bit.
    ///
    /// Section 12.14.3: the QMI captures "data on each rising edge" and "New
    /// data is asserted on each subsequent falling edge". Without `pulse` the
    /// clock stays low, and all else is the same.
    async fn cycle(&mut self, pace: Pace, out: [Drive; 4], lines: &[usize], pulse: bool) -> u32 {
        let start = self.cx.now();
        self.put(out);
        self.cx.until(start + pace.half()).await;
        self.clock.set(level(pulse), self.cx);
        self.select();
        // In halves of a cycle from the start.
        let sample = pace.period + pace.delay;
        self.sampled = start + sample.div_ceil(2);
        self.cx.until(self.sampled).await;
        let received = self.sample(lines, !sample.is_multiple_of(2));
        self.ended = start + pace.period;
        self.cx.until(self.ended).await;
        self.clock.set(Drive::Low, self.cx);
        self.select();
        received
    }

    /// The levels at the pads of the data lines in `lines` now, or half a cycle
    /// ago if `earlier`.
    fn sample(&self, lines: &[usize], earlier: bool) -> u32 {
        if lines.is_empty() {
            return 0;
        }
        self.cx.access(|_, bus| {
            let time = if earlier { half_cycle_ago(bus) } else { bus.time() };
            lines.iter().fold(0, |received, &line| {
                let pad = bus.shared::<Shared>().qspi[SD0 + line];
                let bit = pad.input_at("the QMI's receive data", time, bus);
                // The RP2350 sees a pad whose input is disabled as low.
                received << 1 | u32::from(bit.unwrap_or(false))
            })
        })
    }

    /// Send the lowest `bits` bits of `value`, the highest of them first, on
    /// `width` lines.
    async fn send(&mut self, pace: Pace, value: u32, bits: u32, width: u32) {
        for clock in (0..bits / width).rev() {
            self.cycle(pace, sending(value >> (width * clock), width), &[], true).await;
        }
    }

    /// The transfer of `miss`, which goes on from the last one if `goes_on`.
    /// Returns the data, and the transfer now that it is over.
    async fn read(&mut self, miss: Miss, goes_on: bool) -> (u64, Open) {
        let setup = self.cx.regs(|external| {
            let [timing, format, command, ..] = external.qmi.block.windows[0];
            let pace = Pace::of_window(timing).expect("the registers refuse one without a model");
            Setup { pace, timing, format, command }
        });
        if !goes_on {
            self.command(setup, miss.address).await;
        }
        let next = (miss.address + miss.bytes) & 0xFF_FFFF;
        let cooldown = setup.cooldown().filter(|_| !setup.is_page_end(next));
        let width = setup.width(rfmt::DATA_WIDTH);
        let out = if width == 1 { SINGLE } else { RELEASED };
        let (mut data, mut clocks) = (0, 8 * miss.bytes / width);
        for byte in 0..miss.bytes {
            let mut received = 0;
            for _ in 0..8 / width {
                clocks -= 1;
                // "suppressing the final clock pulse on reads" (section
                // 12.14.2) where no transfer can go on from this one.
                let pulse = cooldown.is_some() || clocks != 0;
                received =
                    received << width | self.cycle(setup.pace, out, receiving(width), pulse).await;
            }
            data |= u64::from(received) << (8 * byte);
        }
        let limit = setup.max_select().map_or(u64::MAX, |max| self.selected + max);
        let open = match cooldown.map(|cooldown| limit.min(self.ended + cooldown)) {
            Some(until) if until > self.ended => Open { setup, next: Some(next), until },
            _ => Open { setup, next: None, until: self.ended + setup.pace.half() },
        };
        (data, open)
    }

    /// Select the flash, and send it the phases of a read before the data.
    async fn command(&mut self, setup: Setup, address: u32) {
        self.cx.until(self.free).await;
        self.cx.regs(|external| external.qmi.block.selected = true);
        self.select();
        self.selected = self.cx.now();
        self.cx.clocks(setup.select_setup()).await;
        let Setup { pace, format, command, .. } = setup;
        if format & rfmt::PREFIX != 0 {
            self.send(pace, command, 8, setup.width(rfmt::PREFIX_WIDTH)).await;
        }
        self.send(pace, address, 24, setup.width(rfmt::ADDR_WIDTH)).await;
        if format >> rfmt::SUFFIX_LEN & 3 != 0 {
            self.send(pace, command >> 8, 8, setup.width(rfmt::SUFFIX_WIDTH)).await;
        }
        let width = setup.width(rfmt::DUMMY_WIDTH);
        for _ in 0..4 * (format >> rfmt::DUMMY_LEN & 7) / width {
            self.cycle(pace, if width == 1 { SINGLE } else { RELEASED }, &[], true).await;
        }
    }

    /// Drive the chip select high after the transfer `open`.
    ///
    /// Table 1406 has it low for "one system clock cycle" and SELECT_HOLD after
    /// "the last falling edge of SCK", or after "the point two cycles after the
    /// last RX data sample" if that is later. Where no transfer can go on from
    /// it, it is "always" "one half SCK period after the transfer finishes".
    async fn close(&mut self, open: Open) {
        let held = self.ended.max(self.sampled + 2) + 1 + open.setup.select_hold();
        let from = if open.next.is_none() { open.until } else { 0 };
        self.cx.until(held.max(from)).await;
        self.cx.regs(|external| external.qmi.block.selected = false);
        self.select();
        self.put(RELEASED);
        // "it remains deasserted for half an SCK cycle (rounded up to an
        // integer number of system clock cycles), plus MIN_DESELECT additional
        // system clock cycles".
        self.free = self.cx.now() + open.setup.pace.half() + open.setup.min_deselect();
    }

    /// Exchange the records of the direct mode, from `record` on, until there
    /// is none for half a period of the serial clock: "The BUSY flag stays high
    /// for half an SCK period after the transfer finishes" (section 12.14.5).
    async fn exchange(&mut self, record: u32) {
        self.cx.regs(|external| external.qmi.block.shifting = true);
        self.select();
        let mut next = Some(record);
        while let Some(record) = next {
            let pace = self.record(record).await;
            loop {
                next = self.cx.regs(|external| external.qmi.block.record_take());
                if next.is_some() || self.cx.now() >= self.ended + pace.half() {
                    break;
                }
                first([self.cx.until(self.ended + pace.half()), self.cx.written()]).await;
                self.select();
            }
        }
        self.cx.regs(|external| external.qmi.block.shifting = false);
        self.select();
        self.put(RELEASED);
    }

    /// Exchange a record: one byte, or two of which "the least-significant byte
    /// is transmitted first" (table 1404).
    ///
    /// "The serial interface will sample the latest clock divisor each time it
    /// begins the transmission of a new byte" (table 1403). Returns the last.
    async fn record(&mut self, record: u32) -> Pace {
        let width = 1 << (record >> tx::IWIDTH & 3);
        let drives = width == 1 || record & tx::OE != 0;
        let lines = if record & tx::NOPUSH == 0 { receiving(width) } else { &[] };
        let bytes = if record & tx::DWIDTH != 0 { 2 } else { 1 };
        let (mut received, mut pace) = (0, self.direct_pace());
        for byte in 0..bytes {
            pace = self.direct_pace();
            let sent = record >> (8 * byte);
            let mut seen = 0;
            for clock in (0..8 / width).rev() {
                let out = if drives { sending(sent >> (width * clock), width) } else { RELEASED };
                seen = seen << width | self.cycle(pace, out, lines, true).await;
            }
            received |= seen << (8 * byte);
        }
        if record & tx::NOPUSH == 0 {
            self.cx.regs(|external| external.qmi.block.rx.push_back(received));
        }
        pace
    }

    fn direct_pace(&self) -> Pace {
        let csr = self.cx.regs(|external| external.qmi.block.csr);
        Pace::direct(csr).expect("the registers refuse one without a model")
    }
}

/// The data lines with the lowest `width` bits of `bits` on them. The others
/// are "undriven during serial-SPI and dual-SPI width parts of a transfer".
fn sending(bits: u32, width: u32) -> [Drive; 4] {
    [0, 1, 2, 3].map(|line| match line < width {
        true => level(bits >> line & 1 != 0),
        false => Drive::HighZ,
    })
}

/// The time half a cycle of the system clock ago.
fn half_cycle_ago(bus: &BusCx) -> Time {
    let (now, before) = (bus.time(), bus.chip_clock().time_of_edge(bus.cycle - 1));
    before + Time::from_ps((now - before).as_ps() / 2)
}

/// Run the QMI for as long as the chip runs.
///
/// `outputs` are its drivers on the nets of its clock, its chip select and SD0
/// to SD3.
pub(crate) async fn run(cx: Cx<External>, outputs: [DriverId; 6]) {
    let [clock, select, data @ ..] = outputs.map(Line::new);
    let (ended, sampled, selected, free) = (0, 0, 0, 0);
    let mut wires = Wires { cx: &cx, clock, select, data, ended, sampled, selected, free };
    // "The clock is initially low" (section 12.14.5).
    wires.clock.set(Drive::Low, &cx);
    let mut open: Option<Open> = None;
    loop {
        wires.select();
        let (is_direct, missed) = cx.regs(|external| {
            let missed = external.miss.map(|miss| miss.address);
            (external.qmi.block.is_direct(), missed)
        });
        // "the next access must be in the same direction (read/write), access
        // the same memory window (chip select 0/1), and follow sequentially the
        // address of the last transfer" (table 1406).
        if let Some(last) = open
            && (is_direct || cx.now() >= last.until || missed.is_some() && missed != last.next)
        {
            open = None;
            wires.close(last).await;
        }
        if let Some(miss) = cx.regs(|external| external.miss.take()) {
            let access = cx.deferred().await;
            let (data, after) = wires.read(miss, open.is_some()).await;
            open = Some(after);
            let value = cx.regs(|external| external.answer(miss, data, access.addr, access.size));
            cx.answer(access, Ok(value));
        } else if let Some(record) = cx.regs(|external| external.qmi.block.record_take()) {
            wires.exchange(record).await;
        } else if let Some(last) = open {
            first([cx.until(last.until), cx.written()]).await;
        } else {
            cx.written().await;
        }
    }
}
