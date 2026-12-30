//! The parts of the flash that can each be busy or powered down while the
//! others are read: the two banks and the OTP area.

use microsim_core::peripheral::{BusCx, MemoryRequest};
use microsim_core::sim::Time;

/// A set of areas, a bit each.
pub type Set = u32;

/// Bank 1, which is bit 0, and bank 2.
pub const BANKS: Set = 0b11;
pub const OTP: Set = 1 << 2;

/// Where the OTP area is, and its size: RM0456 rev 7 table 51.
pub const OTP_START: u32 = 0x0BFA_0000;
pub const OTP_SIZE: u32 = 512;

/// How long a bank takes to wake from power-down.
///
/// RM0456 rev 7 section 7.3.4: "A penalty of 5 µs minimum is taken to wake up
/// the bank." The model takes the minimum. It is no parameter of a chip, as no
/// datasheet has it.
// TODO: measure on hardware how long it takes, with the HSI16 on and off.
pub const WAKE_UP: Time = Time::from_us(5);

/// The areas, and what keeps each from being read.
#[derive(Clone)]
pub struct Areas {
    /// The first address and the size of each.
    places: [(u32, u32); 3],
    /// The areas whose memory is closed.
    closed: Set,
    /// The banks in power-down.
    down: Set,
    /// When each bank that is waking is awake.
    waking: [Option<Time>; 2],
}

impl Areas {
    /// Those of a flash at `start` of `size` bytes.
    pub fn new((start, size): (u32, u32)) -> Areas {
        let bank = size / 2;
        let places = [(start, bank), (start + bank, bank), (OTP_START, OTP_SIZE)];
        Areas { places, closed: 0, down: 0, waking: [None; 2] }
    }

    /// The area at `addr`, if one is there. The accesses that reach the bus are
    /// aligned, so each is in one area.
    pub fn at(&self, addr: u32) -> Set {
        let mut areas = (0..).zip(self.places);
        let found = areas.find(|&(_, (start, size))| (start..start + size).contains(&addr));
        found.map_or(0, |(index, _)| 1 << index)
    }

    /// The banks in power-down, which does not include those that are waking.
    pub fn down(&self) -> Set {
        self.down
    }

    /// The banks that cannot be read, as they are in power-down or waking.
    pub fn asleep(&self) -> Set {
        let waking = (0..).zip(self.waking).filter(|(_, until)| until.is_some());
        waking.fold(self.down, |set, (index, _)| set | 1 << index)
    }

    /// Put `banks` in power-down.
    pub fn power_down(&mut self, banks: Set) {
        self.down |= banks;
    }

    /// Start to wake those of `areas` that are in power-down.
    pub fn wake(&mut self, areas: Set, now: Time) {
        for (index, waking) in self.waking.iter_mut().enumerate() {
            if self.down & areas & 1 << index != 0 {
                *waking = Some(now + WAKE_UP);
            }
        }
        self.down &= !areas;
    }

    /// When the last of `areas` is awake, if any of them is waking.
    pub fn awake_at(&self, areas: Set) -> Option<Time> {
        let waking = (0..).zip(self.waking).filter(|(index, _)| areas & 1 << index != 0);
        waking.filter_map(|(_, until)| until).max()
    }

    /// When the first of the banks that are waking is awake, if any is.
    pub fn next(&self) -> Option<Time> {
        self.waking.into_iter().flatten().min()
    }

    /// The banks that are awake at `now` are no longer waking.
    pub fn settle(&mut self, now: Time) {
        for waking in &mut self.waking {
            *waking = waking.filter(|&until| until > now);
        }
    }

    /// A reset wakes the banks. The next [`Areas::close`] opens them.
    pub fn reset(&mut self) {
        (self.down, self.waking) = (0, [None; 2]);
    }

    /// Close the memory of those that sleep and of `changing`, which an
    /// operation changes, and open that of the others.
    pub fn close(&mut self, changing: Set, cx: &mut BusCx) {
        let closed = changing | self.asleep();
        for (index, (start, _)) in self.places.into_iter().enumerate() {
            let bit = 1 << index;
            if (closed ^ self.closed) & bit != 0 {
                let close = closed & bit != 0;
                let request = if close { MemoryRequest::Close } else { MemoryRequest::Open };
                cx.memory(request(start));
            }
        }
        self.closed = closed;
    }
}
