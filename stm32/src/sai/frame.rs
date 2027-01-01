//! What a block of an SAI makes of the bits of a frame: RM0456 rev 7 sections
//! 69.4.6, 69.4.7, 69.4.13 and 69.4.14.

use microsim_core::PeripheralFault;

use super::{
    Block, CKSTR, DS, FBOFF, FIFO, FRL, FSALL, FSDEF, FSOFF, FSPOL, LSBFIRST, MONO, MUTE, MUTECNT,
    MUTEDET, MUTEVAL, NBSLOT, OVRUDR, SLOTEN, SLOTSZ, TRIS, field, undefined,
};

/// The bits of a sample, by DS. 000 and 001 are reserved.
const SIZES: [u32; 8] = [0, 0, 8, 10, 16, 20, 24, 32];

/// How a frame looks on the lines, as the registers have it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Format {
    /// The bits of a frame.
    pub bits: u32,
    slots: u32,
    slot_bits: u32,
    data_bits: u32,
    /// The bits of a slot before its sample.
    offset: u32,
    /// The slots that are active, bit 0 for the first.
    active: u32,
    lsb_first: bool,
    /// FS tells the two halves of a frame apart, and each has half the slots.
    pub has_sides: bool,
    /// FS comes with the last bit of the frame before.
    pub early: bool,
    /// How many bits FS is active for.
    pub sync: u32,
    /// Whether FS is high while it is active.
    pub active_high: bool,
    /// Whether the lines are read as SCK rises. They change at the other edge.
    pub samples_rising: bool,
}

impl Format {
    pub fn of(block: &Block) -> Format {
        let data_bits = SIZES[field(block.cr1, DS) as usize];
        Format {
            bits: field(block.frcr, FRL) + 1,
            slots: field(block.slotr, NBSLOT) + 1,
            slot_bits: match field(block.slotr, SLOTSZ) {
                0 => data_bits,
                1 => 16,
                _ => 32,
            },
            data_bits,
            offset: field(block.slotr, FBOFF),
            active: field(block.slotr, SLOTEN),
            lsb_first: block.cr1 & LSBFIRST != 0,
            has_sides: block.frcr & FSDEF != 0,
            early: block.frcr & FSOFF != 0,
            sync: field(block.frcr, FSALL) + 1,
            active_high: block.frcr & FSPOL != 0,
            samples_rising: block.cr1 & CKSTR != 0,
        }
    }

    /// Refuse a frame that breaks a rule of the manual.
    pub fn check(&self) -> Result<(), PeripheralFault> {
        if self.data_bits == 0 {
            return undefined("an SAI with a reserved data size (SAI_xCR1 DS)");
        }
        if self.bits < 8 {
            return undefined("an SAI with a frame of fewer than 8 bits (SAI_xFRCR FRL)");
        }
        if self.data_bits + self.offset > self.slot_bits {
            return undefined(
                "an SAI with a sample that does not fit its slot (RM0456 rev 7 section 69.4.7)",
            );
        }
        if self.slots * self.slot_bits > self.bits {
            return undefined(
                "an SAI with slots that do not fit the frame (RM0456 rev 7 section 69.4.7)",
            );
        }
        if self.has_sides && !(self.slots | self.bits).is_multiple_of(2) {
            return undefined("an SAI with FSDEF and an odd number of slots or of bits in a frame");
        }
        Ok(())
    }

    /// The slot that `bit` of the frame is in and its place there, or `None`
    /// for a bit after the slots.
    fn slot(&self, bit: u32) -> Option<(u32, u32)> {
        let sides = if self.has_sides { 2 } else { 1 };
        let (side, bit) = (bit / (self.bits / sides), bit % (self.bits / sides));
        let (slot, place) = (bit / self.slot_bits, bit % self.slot_bits);
        let slots = self.slots / sides;
        (slot < slots).then_some((side * slots + slot, place))
    }

    fn is_active(&self, slot: u32) -> bool {
        self.active >> (slot % self.slots) & 1 != 0
    }

    /// Where in a sample the bit is that is sent after `sent` others.
    fn weight(&self, sent: u32) -> u32 {
        if self.lsb_first { sent } else { self.data_bits - 1 - sent }
    }

    /// Whether the master has FS active in `bit`. With [`Format::early`], the
    /// last one has the FS of the next frame if one `follows`.
    pub fn sync_at(&self, bit: u32, follows: bool) -> bool {
        let after = bit + u32::from(self.early);
        if after == self.bits { follows } else { after < self.sync }
    }
}

/// A level that a transmitter has on SD, or `None` as it lets go of it.
type Output = Option<bool>;

/// What a block has of the frames since it was enabled.
#[derive(Clone, Debug, Default)]
pub(super) struct Progress {
    /// The sample of the slot under way.
    sample: u32,
    /// What the last frame had in the first two slots.
    last: [u32; 2],
    /// The frame under way is a mute frame.
    is_mute: bool,
    /// The slot whose sample the FIFO did not have, or had no place for.
    stuck: Option<u32>,
    /// A slot of the frame that arrives was not 0.
    is_loud: bool,
    /// The mute frames received in a row.
    mute_frames: u32,
}

impl Block {
    fn is_mono(&self, format: &Format) -> bool {
        self.cr1 & MONO != 0 && format.slots == 2
    }

    /// What a transmitter has on SD in `bit` of the frame.
    pub fn bit_send(&mut self, bit: u32) -> Output {
        let format = Format::of(self);
        if bit == 0 {
            // "The mute mode bit is strobed only at the end of the frame."
            self.progress.is_mute = self.cr2 & MUTE != 0;
        }
        let released = if self.cr2 & TRIS != 0 { None } else { Some(false) };
        let Some((slot, place)) = format.slot(bit) else { return released };
        if !format.is_active(slot) {
            return released;
        }
        if place == 0 {
            self.sample_take(slot, &format);
        }
        match place.checked_sub(format.offset) {
            None => Some(false),
            Some(sent) if sent < format.data_bits => {
                Some(self.progress.sample >> format.weight(sent) & 1 != 0)
            }
            // "SD output line is released (HI-Z) at the end of the last data
            // bit of the last active slot if the next one is inactive."
            Some(_) if format.is_active(slot + 1) => Some(false),
            Some(_) => released,
        }
    }

    /// Have the sample of `slot` in [`Progress::sample`].
    fn sample_take(&mut self, slot: u32, format: &Format) {
        if slot == 1 && self.is_mono(format) {
            // "slot 0 data are duplicated on slot 1".
            return;
        }
        let is_due = self.progress.stuck.is_none_or(|stuck| stuck == slot);
        // "FIFO pointers are still incremented in mute mode."
        let sample = if is_due { self.fifo.pop_front() } else { None };
        if sample.is_some() {
            self.progress.stuck = None;
        } else if is_due {
            self.progress.stuck = Some(slot);
            self.flags |= OVRUDR;
        }
        let last = self.progress.last.get(slot as usize).copied();
        let repeats = self.cr2 & MUTEVAL != 0 && format.slots <= 2;
        let sample = match sample {
            _ if self.progress.is_mute => last.filter(|_| repeats).unwrap_or(0),
            sample => sample.unwrap_or(0),
        };
        self.progress.sample = sample;
        if let Some(last) = self.progress.last.get_mut(slot as usize) {
            *last = sample;
        }
    }

    /// Whether a receiver reads `bit` of the frame.
    pub fn bit_is_read(&self, bit: u32) -> bool {
        let format = Format::of(self);
        format.slot(bit).is_some_and(|(slot, place)| {
            let samples = format.offset..format.offset + format.data_bits;
            format.is_active(slot) && samples.contains(&place)
        })
    }

    /// A receiver has read `level` in `bit` of the frame, if it reads that.
    pub fn bit_take(&mut self, bit: u32, level: bool) {
        let format = Format::of(self);
        if let Some((slot, place)) = format.slot(bit)
            && self.bit_is_read(bit)
        {
            let sent = place - format.offset;
            if sent == 0 {
                self.progress.sample = 0;
            }
            self.progress.sample |= u32::from(level) << format.weight(sent);
            self.progress.is_loud |= level;
            if sent == format.data_bits - 1 && !(slot == 1 && self.is_mono(&format)) {
                self.sample_store(slot);
            }
        }
        if bit == format.bits - 1 {
            self.mute_count(&format);
        }
    }

    fn sample_store(&mut self, slot: u32) {
        if self.progress.stuck.is_some_and(|stuck| stuck != slot) {
            return;
        }
        if self.fifo.len() < FIFO {
            self.fifo.push_back(self.progress.sample);
            self.progress.stuck = None;
        } else {
            self.progress.stuck = Some(slot);
            self.flags |= OVRUDR;
        }
    }

    /// A frame has arrived.
    ///
    /// "The interrupt is generated just once, when the counter reaches the
    /// value specified in the MUTECNT[5:0] bits."
    fn mute_count(&mut self, format: &Format) {
        let is_loud = std::mem::take(&mut self.progress.is_loud);
        if is_loud || format.active & ((1 << format.slots) - 1) == 0 {
            self.progress.mute_frames = 0;
            return;
        }
        self.progress.mute_frames = self.progress.mute_frames.saturating_add(1);
        if self.progress.mute_frames == field(self.cr2, MUTECNT) {
            self.flags |= MUTEDET;
        }
    }
}
