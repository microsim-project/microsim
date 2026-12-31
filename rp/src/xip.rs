//! The XIP address window, through which the flash chip on the board is
//! read as memory, and its cache: RP2040 datasheet section 2.6.3.
//!
//! "Bus reads to a 16 MB memory window starting at 0x10000000 are
//! translated into a serial flash transfer, and the result is returned to
//! the master that initiated the read." The transfer is the SSI's, on the
//! pins, as SPI_CTRLR0 sets it up (see [`crate::ssi`]). The access waits
//! for it. The window is there four times, and the four differ in how
//! they use the cache:
//!
//! - at 0x10 a read looks in the cache, and a miss puts what it read there,
//! - at 0x11 a read looks in the cache, and a miss leaves it alone,
//! - at 0x12 a read does not look, and puts what it read there,
//! - at 0x13 a read has nothing to do with the cache.
//!
//! With the cache disabled in XIP_CTRL all four are as at 0x13. A hit is
//! answered at once, from what the cache holds, whatever the flash holds
//! by then. A write at 0x10 removes the line of its address from the
//! cache. A flush empties the cache, and an access during the flush waits
//! for its end.
//!
//! The cache is "16 kB, two way set-associative", with "8 bytes per line"
//! (sections 2.6.3.1 and 2.6.3.2): 1024 sets of two lines. The datasheet
//! does not say how much of a line a miss fills, nor which line of a full
//! set a new one replaces. In the model a miss reads the word of 32 bits
//! around the address and fills that half of the line, and the lines of a
//! full set are replaced in turn.
//!
//! Not modelled, and faults: a write at 0x11 to 0x13, and the cache as
//! SRAM at 0x15.
// TODO: check on hardware how much of a line a miss fills, which line is
// replaced, and how long after the transfer the access is answered. The
// counters of XIP_CTRL can tell the first two.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::Registers;
use microsim_core::peripheral::{BusCx, MemoryMapped, PeekCx, Size};

use crate::Shared;
use crate::bus::Bus;
use crate::ssi::Ssi;

/// "The eight MSBs of the system address are used for segment decode,
/// leaving 24 bits for flash addressing" (section 2.6.3.1). The model
/// reads the flash a word at a time.
const WORD: u32 = 0x00FF_FFFC;

/// The sets of the cache: 16 kB in lines of 8 bytes, two to a set.
const SETS: usize = 1024;

fn unmodelled(what: &'static str) -> PeripheralFault {
    PeripheralFault::Unmodelled { what }
}

/// The bytes of `word` that an access of `size` at `address` reads.
pub(crate) fn lanes(word: u32, address: u32, size: Size) -> u32 {
    let lanes = word >> (8 * (address & 3));
    match size {
        Size::Byte => lanes & 0xFF,
        Size::Half => lanes & 0xFFFF,
        Size::Word => lanes,
    }
}

/// A line of the cache: 8 bytes of the flash, as two words.
#[derive(Clone, Copy, Default)]
struct Line {
    /// The bits of the flash address above those that choose the set and
    /// the place in the line.
    tag: u32,
    /// Which of the two words the line holds. A line with neither is
    /// free.
    valid: [bool; 2],
    words: [u32; 2],
}

impl Line {
    fn holds(&self, tag: u32) -> bool {
        self.tag == tag && self.valid != [false; 2]
    }
}

#[derive(Clone, Copy, Default)]
struct Set {
    lines: [Line; 2],
    /// The line that the next new one replaces, if neither is free.
    next: usize,
}

/// The XIP cache.
#[derive(Clone)]
struct Cache {
    sets: Vec<Set>,
}

impl Cache {
    fn new() -> Cache {
        Cache { sets: vec![Set::default(); SETS] }
    }

    /// The set, the tag and the place in the line of the word at the
    /// flash address `word`.
    fn place(word: u32) -> (usize, u32, usize) {
        ((word >> 3) as usize % SETS, word >> 13, (word >> 2 & 1) as usize)
    }

    fn get(&self, word: u32) -> Option<u32> {
        let (set, tag, half) = Cache::place(word);
        let line = self.sets[set].lines.iter().find(|line| line.holds(tag))?;
        line.valid[half].then_some(line.words[half])
    }

    /// Put `data` in as the word at the flash address `word`: in the line
    /// of its address if there is one, else in a free line, else in place
    /// of the line whose turn it is.
    fn fill(&mut self, word: u32, data: u32) {
        let (set, tag, half) = Cache::place(word);
        let set = &mut self.sets[set];
        let free = |line: &Line| line.valid == [false; 2];
        let line = match set.lines.iter().position(|line| line.holds(tag)) {
            Some(line) => line,
            None => {
                let line = set.lines.iter().position(free).unwrap_or_else(|| {
                    set.next ^= 1;
                    set.next ^ 1
                });
                set.lines[line] = Line { tag, ..Line::default() };
                line
            }
        };
        set.lines[line].valid[half] = true;
        set.lines[line].words[half] = data;
    }

    /// Remove the line of the flash address `word`, if the cache holds
    /// it.
    fn remove(&mut self, word: u32) {
        let (set, tag, _) = Cache::place(word);
        for line in &mut self.sets[set].lines {
            if line.holds(tag) {
                line.valid = [false; 2];
            }
        }
    }
}

/// A read of the flash that an access to the window waits for.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Miss {
    /// The flash address of the word to read.
    pub word: u32,
    /// Whether the cache takes what was read.
    fill: bool,
}

/// The XIP hardware on the bus: the SSI's registers, and the address
/// window with its cache. The function that runs alongside is
/// [`crate::ssi::shift`], which reads the flash for the window too.
#[derive(Clone)]
pub(crate) struct Xip {
    pub ssi: Bus<Ssi>,
    cache: Cache,
    /// The end of the flush that last emptied the cache.
    flushed: u64,
    /// The read of the flash that an access waits for, until the function
    /// takes it.
    pub miss: Option<Miss>,
}

impl Xip {
    pub(crate) fn new(ssi: Bus<Ssi>) -> Xip {
        Xip { ssi, cache: Cache::new(), flushed: 0, miss: None }
    }

    /// Empty the cache if XIP_CTRL has flushed it since it was last
    /// looked at. Returns whether the cache is enabled, and the cycle the
    /// last flush is over at.
    fn flush(&mut self, cx: &BusCx) -> (bool, u64) {
        let control = cx.shared::<Shared>().cache;
        if control.flushed != self.flushed {
            self.flushed = control.flushed;
            self.cache = Cache::new();
        }
        (control.enabled, control.flushed)
    }

    /// The cycle from which the flash can be read for the window: the end
    /// of a flush, during which a master "will be stalled until
    /// completion" (section 2.6.3.2).
    pub(crate) fn ready(&mut self, cx: &BusCx) -> u64 {
        self.flush(cx).1
    }

    /// The flash has been read for `miss`, and gave `data`.
    pub(crate) fn fill(&mut self, miss: Miss, data: u32, cx: &BusCx) {
        self.flush(cx);
        if miss.fill {
            self.cache.fill(miss.word, data);
        }
    }

    fn window_read(
        &mut self,
        address: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        let (enabled, _) = self.flush(cx);
        let (alias, word) = (address >> 24 & 3, address & WORD);
        if enabled
            && alias & 2 == 0
            && let Some(data) = self.cache.get(word)
        {
            return Ok(lanes(data, address, size));
        }
        if let Err(what) = self.ssi.block.xip() {
            return Err(unmodelled(what));
        }
        cx.defer()?;
        self.miss = Some(Miss { word, fill: enabled && alias & 1 == 0 });
        Ok(0)
    }

    /// "A write to the 0x10… mirror will look up the addressed location
    /// in the cache, and delete any matching entry found" (section
    /// 2.6.3.2).
    fn window_write(&mut self, address: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if address >> 24 & 3 != 0 {
            return Err(unmodelled("a write to the XIP address window at 0x11 to 0x13"));
        }
        let (_, flushed) = self.flush(cx);
        cx.core_halt(flushed.saturating_sub(cx.cycle));
        self.cache.remove(address & WORD);
        Ok(())
    }
}

/// What has no model about the cache as SRAM: "Access to the 0x15…
/// segment produces a bus error unless the cache is disabled", and "Once
/// the cache is disabled, this region behaves as an additional 16 kB SRAM
/// bank" (section 2.6.3.1).
const CACHE_AS_SRAM: &str = "the XIP cache as SRAM";

impl MemoryMapped for Xip {
    /// A read that the cache answers does nothing else. XIP_CTRL's
    /// counters of accesses and hits have no model.
    fn peek(&self, address: u32, size: Size, cx: &PeekCx) -> Option<u32> {
        let control = cx.shared::<Shared>().cache;
        let cached = matches!(address >> 24, 0x10 | 0x11) && control.enabled;
        // A flush that the cache has not seen yet is for a read to see.
        if !cached || control.flushed != self.flushed {
            return None;
        }
        Some(lanes(self.cache.get(address & WORD)?, address, size))
    }

    fn read(&mut self, address: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match address >> 24 {
            0x10..=0x13 => self.window_read(address, size, cx),
            0x15 => Err(unmodelled(CACHE_AS_SRAM)),
            _ => MemoryMapped::read(&mut self.ssi, address, size, cx),
        }
    }

    fn write(
        &mut self,
        address: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match address >> 24 {
            0x10..=0x13 => self.window_write(address, cx),
            0x15 => Err(unmodelled(CACHE_AS_SRAM)),
            _ => MemoryMapped::write(&mut self.ssi, address, size, value, cx),
        }
    }
}

impl Registers for Xip {}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_asm::thumb_asm;
    use microsim_core::peripheral::Size;
    use microsim_core::sim::net::Level;
    use microsim_core::sim::{Stop, Time};
    use microsim_core::{ComponentFault, Fault};

    use crate::tests::{chip_with_flash_running, code, in_u1, release};

    const IO_QSPI: u32 = 0x4001_8000;
    const PADS_QSPI: u32 = 0x4002_0000;
    const XIP_CTRL: u32 = 0x1400_0000;
    const FLUSH: u32 = 0x1400_0004;
    const SSI: u32 = 0x1800_0000;
    const SRAM: u32 = 0x2000_0000;

    /// SPI_CTRLR0 for the W25Q16JV's Fast Read Quad I/O, with its
    /// instruction on every read: XIP_CMD is EBh, an instruction of 8
    /// bits on one line, an address of 24 bits on four, and 6 wait
    /// cycles. The flash takes its mode bits in the first two of those,
    /// from the pads' pull-ups.
    const WITH_INSTRUCTION: u32 = 0xEB << 24 | 6 << 11 | 2 << 8 | 6 << 2 | 1;

    /// SPI_CTRLR0 as the second stage of the boot loader leaves it:
    /// XIP_CMD is A0h, no instruction, an address of 32 bits on four
    /// lines, and 4 wait cycles.
    const CONTINUED: u32 = 0xA0 << 24 | 4 << 11 | 8 << 2 | 2;

    /// Four reads of a word, from the addresses in `r0` to `r3` into
    /// `r4` to `r7`.
    const READS: &[u8] = thumb_asm!(
        "
            ldr r4, [r0]
            ldr r5, [r1]
            ldr r6, [r2]
            ldr r7, [r3]
            b .
        "
    );

    /// A read from the address in `r0`, a write of `r1` to the address
    /// in `r2`, and reads from the addresses in `r0` and `r3`.
    const READ_WRITE_READS: &[u8] = thumb_asm!(
        "
            ldr r4, [r0]
            str r1, [r2]
            ldr r5, [r0]
            ldr r6, [r3]
            b .
        "
    );

    /// A flash image in which each byte tells its address.
    fn image() -> Vec<u8> {
        (0..0x8000u32).map(|address| (address ^ address >> 8 ^ 0x5A) as u8).collect()
    }

    /// The word that [`image`] has at `address`, as a little-endian
    /// processor reads it.
    fn word(address: u32) -> u32 {
        let address = (address & 0x00FF_FFFC) as usize;
        u32::from_le_bytes(image()[address..address + 4].try_into().unwrap())
    }

    /// Give the pins of the QSPI bank the XIP function and the data pins
    /// pull-ups, and set the SSI up for reads of a word in the quad
    /// format as `spi_ctrlr0` has them, at a sixth of the system clock.
    fn set_up(chip: &mut Standalone, spi_ctrlr0: u32) {
        release(chip, "IO_QSPI");
        release(chip, "PADS_QSPI");
        for pin in 0..6 {
            chip.write(IO_QSPI + 4 + 8 * pin, Size::Word, 0).unwrap();
        }
        // SD0 to SD3: the reset value, 0x52, with PUE.
        for pad in 0..4 {
            chip.write(PADS_QSPI + 8 + 4 * pad, Size::Word, 0x5A).unwrap();
        }
        chip.write(SSI + 0xF4, Size::Word, spi_ctrlr0).unwrap();
        // The quad format, EEPROM read, and frames of 32 bits.
        chip.write(SSI, Size::Word, 2 << 21 | 31 << 16 | 3 << 8).unwrap();
        chip.write(SSI + 0x14, Size::Word, 6).unwrap();
        chip.write(SSI + 0x10, Size::Word, 1).unwrap();
        chip.write(SSI + 0x08, Size::Word, 1).unwrap();
    }

    /// A chip on a board with a flash that holds [`image`], set up to
    /// read it with its instruction, with `program` in its ROM and
    /// `registers` in `r0` to `r3`.
    fn chip(program: &[u8], registers: [u32; 4]) -> Standalone {
        let mut chip = chip_with_flash_running(&image(), &code(program));
        set_up(&mut chip, WITH_INSTRUCTION);
        chip.cpu.r[..4].copy_from_slice(&registers);
        chip
    }

    /// How often the flash was selected: the transfers there were.
    fn transfers(chip: &Standalone) -> usize {
        let history = chip.nets().history(chip.pad("QSPI_SS").unwrap());
        history.iter().filter(|&&(_, level)| level == Level::Low).count()
    }

    fn unmodelled(what: &'static str) -> Fault {
        let fault = super::unmodelled(what);
        in_u1(ComponentFault::Peripheral { peripheral: "XIP_SSI".into(), fault })
    }

    /// A read from the XIP window reads the flash at its address through an SSI
    /// transfer.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f section 2.6.3: "Bus reads to a 16 MB
    /// memory window starting at 0x10000000 are translated into a serial flash
    /// transfer, and the result is returned to the master that initiated the
    /// read." Section 4.10.3: "XIP accesses are byte-swapped, such that the
    /// least-addressed byte is in the least-significant position", and
    /// with an instruction the SSI "will first issue eight command bits", "then
    /// issue 24 address bits, then clock in the data bits".
    #[test]
    fn a_read_from_the_window_reads_the_flash() {
        let addresses = [0x1000_0000, 0x1000_0124, 0x1000_7FFC, 0x1000_2468];
        let mut chip = chip(READS, addresses);
        assert_eq!(chip.run(10_000), Ok(Stop::Halted));
        assert_eq!(chip.cpu.r[4..8], addresses.map(word));
        assert_eq!(transfers(&chip), 4);
    }

    /// Between two reads of the flash, the slave select is high for a period of
    /// the serial clock.
    ///
    /// The datasheet does not say how long the SSI deselects the flash between
    /// two reads for the window. This is the model's choice, and a question for
    /// a test on hardware. W25Q16JV datasheet revision H section 10.6: /CS has
    /// to be high for 10 ns after a read (tSHSL1). With a BAUDR of 6 a period
    /// is six cycles of the system clock, and the core's next read comes
    /// sooner.
    #[test]
    fn reads_that_follow_each_other_leave_the_flash_deselected_for_a_serial_clock_period() {
        let addresses = [0x1000_0000, 0x1000_0124, 0x1000_7FFC, 0x1000_2468];
        let mut chip = chip(READS, addresses);
        assert_eq!(chip.run(10_000), Ok(Stop::Halted));
        let history = chip.nets().history(chip.pad("QSPI_SS").unwrap());
        // In cycles of the system clock of 6.5 MHz, rounded.
        let highs: Vec<_> = history
            .windows(2)
            .filter(|pair| pair[0].1 == Level::High && pair[1].1 == Level::Low)
            .map(|pair| ((pair[1].0 - pair[0].0).as_ps() * 13 + 1_000_000) / 2_000_000)
            .collect();
        // The first is the time from reset to the first read.
        assert_eq!(highs[1..], [6; 3]);
    }

    /// A read of a byte or a halfword from the window gives the bytes of the
    /// flash at its address.
    ///
    /// Section 4.10.3: the byte swap "allows mixed-size accesses by a
    /// little-endian busmaster".
    #[test]
    fn a_narrow_read_reads_its_bytes_of_the_flash() {
        let program = thumb_asm!(
            "
                ldrh r4, [r0]
                ldrb r5, [r1]
                ldrb r6, [r2]
                ldrh r7, [r3]
                b .
            "
        );
        let addresses = [0x1000_0102, 0x1000_0201, 0x1000_0307, 0x1000_0400];
        let mut chip = chip(program, addresses);
        assert_eq!(chip.run(10_000), Ok(Stop::Halted));
        let image = image();
        let half = |address: usize| u32::from(image[address]) | u32::from(image[address + 1]) << 8;
        assert_eq!(chip.cpu.r[4], half(0x102));
        assert_eq!(chip.cpu.r[5], image[0x201].into());
        assert_eq!(chip.cpu.r[6], image[0x307].into());
        assert_eq!(chip.cpu.r[7], half(0x400));
    }

    /// A read during the flush after reset waits for the flush to end and then
    /// for its transfer.
    ///
    /// Section 2.6.3.2: "Cache flushes are triggered" "automatically when the
    /// XIP block is brought out of reset", a flush "takes just over 1024 clock
    /// cycles", and "any master accessing flash data while the flush is in
    /// progress will be stalled until completion". Not settled: the
    /// datasheet says just over 1024 cycles, the model takes 1024.
    ///
    /// The transfer is 8 clocks for the instruction, 6 for the address, 6 wait
    /// cycles and 8 for the data, each of 6 cycles of the system clock.
    #[test]
    fn a_read_during_a_flush_waits_for_its_end_and_then_for_the_transfer() {
        let mut chip = chip(READS, [0x1000_0000; 4]);
        let select = chip.pad("QSPI_SS").unwrap();
        chip.cpu.r[4] = 0xDEAD_BEEF;
        while chip.cpu.r[4] == 0xDEAD_BEEF {
            chip.step().unwrap();
        }
        let selected: Vec<_> =
            chip.nets().history(select).iter().skip(1).map(|&(time, _)| time).collect();
        assert_eq!(selected, [1024, 1024 + 28 * 6].map(|cycle| chip.time_of_cycle(cycle)));
    }

    /// A second read of a word at 0x10 is answered by the cache, without a
    /// transfer.
    ///
    /// Section 2.6.3.1: the cache is "1 cycle hit", and at 0x10 the window is
    /// "cacheable, allocating - Normal cache operation".
    #[test]
    fn a_second_read_of_a_word_is_answered_by_the_cache() {
        let mut chip = chip(READS, [0x1000_0040, 0x1000_0040, 0x1000_0044, 0x1000_0040]);
        assert_eq!(chip.run(10_000), Ok(Stop::Halted));
        assert_eq!(chip.cpu.r[4..8], [0x40, 0x40, 0x44, 0x40].map(word));
        // One for each of the two words.
        assert_eq!(transfers(&chip), 2);
    }

    /// The aliases at 0x11, 0x12 and 0x13 differ from 0x10 in whether they look
    /// in the cache and fill it.
    ///
    /// Section 2.6.3.1: at 0x11 the window is "cacheable, non-allocating":
    /// "Check for hit, don't update cache on miss". At 0x12 it is
    /// "non-cacheable, allocating": "Don't check for hit, always update cache".
    /// At 0x13 it is "non-cacheable, non-allocating": "Bypass cache completely"
    /// .
    #[test]
    fn the_aliases_of_the_window_differ_in_how_they_use_the_cache() {
        let transfers_for = |addresses: [u32; 4]| {
            let mut chip = chip(READS, addresses);
            assert_eq!(chip.run(10_000), Ok(Stop::Halted));
            assert_eq!(chip.cpu.r[4..8], addresses.map(word));
            transfers(&chip)
        };
        // 0x11 finds what 0x10 put in the cache.
        assert_eq!(transfers_for([0x1000_0040, 0x1100_0040, 0x1100_0040, 0x1100_0040]), 1);
        // 0x11 puts nothing there itself.
        assert_eq!(transfers_for([0x1100_0040, 0x1100_0040, 0x1000_0040, 0x1000_0040]), 3);
        // 0x12 does not look, and puts there what it reads.
        assert_eq!(transfers_for([0x1200_0040, 0x1200_0040, 0x1000_0040, 0x1100_0040]), 2);
        // 0x13 neither looks nor puts anything there.
        assert_eq!(transfers_for([0x1300_0040, 0x1300_0040, 0x1000_0040, 0x1300_0040]), 4);
    }

    /// With the cache disabled, every read from the window is a transfer.
    ///
    /// Section 2.6.3.1: "If the cache is disabled, via the CTRL.EN register
    /// bit, then all four of the XIP aliases (0x10 to 0x13) will bypass the
    /// cache, and access the flash directly."
    #[test]
    fn with_the_cache_disabled_every_read_reads_the_flash() {
        let mut chip = chip(READ_WRITE_READS, [0x1000_0040, 0, XIP_CTRL, 0x1100_0040]);
        assert_eq!(chip.run(10_000), Ok(Stop::Halted));
        assert_eq!(chip.cpu.r[4..7], [word(0x40); 3]);
        assert_eq!(transfers(&chip), 3);
    }

    /// A write to FLUSH empties the cache, so the next read is a transfer.
    ///
    /// Section 2.6.3.2: "The FLUSH register allows the entire cache contents to
    /// be flushed."
    #[test]
    fn a_flush_empties_the_cache() {
        let mut chip = chip(READ_WRITE_READS, [0x1000_0040, 1, FLUSH, 0x1000_0040]);
        assert_eq!(chip.run(10_000), Ok(Stop::Halted));
        assert_eq!(chip.cpu.r[4..7], [word(0x40); 3]);
        // Before the flush, after it, and then the cache has the word.
        assert_eq!(transfers(&chip), 2);
    }

    /// A write at 0x10 removes the line of its address from the cache, and
    /// leaves other lines.
    ///
    /// Section 2.6.3.2: "A write to the 0x10… mirror will look up the addressed
    /// location in the cache, and delete any matching entry found." The lines
    /// are of "8 bytes".
    #[test]
    fn a_write_to_the_window_removes_the_line_of_its_address_from_the_cache() {
        let transfers_for = |written: u32, then: u32| {
            let mut chip = chip(READ_WRITE_READS, [0x1000_0040, 0, written, then]);
            assert_eq!(chip.run(10_000), Ok(Stop::Halted));
            assert_eq!(chip.cpu.r[4..7], [word(0x40), word(0x40), word(then)]);
            transfers(&chip)
        };
        assert_eq!(transfers_for(0x1000_0040, 0x1000_0040), 2);
        // The other word of the line goes with it.
        assert_eq!(transfers_for(0x1000_0044, 0x1000_0040), 2);
        // A write elsewhere leaves the line alone.
        assert_eq!(transfers_for(0x1000_0048, 0x1000_0040), 1);
    }

    /// Two lines whose addresses are 8 kB apart fit in the cache together, and
    /// a third replaces one of them.
    ///
    /// Section 2.6.3.1: the cache is "16 kB, two way set-associative". With
    /// lines of 8 bytes, addresses 8 kB apart share a set, which holds two of
    /// them.
    ///
    /// Which line a third one replaces, the datasheet does not say.
    #[test]
    fn two_lines_whose_addresses_are_8_kb_apart_fit_in_the_cache_and_a_third_replaces_one() {
        let (first, second, third) = (0x1000_0040, 0x1000_2040, 0x1000_4040);
        let transfers_for = |addresses: [u32; 4]| {
            let mut chip = chip(READS, addresses);
            assert_eq!(chip.run(10_000), Ok(Stop::Halted));
            assert_eq!(chip.cpu.r[4..8], addresses.map(word));
            transfers(&chip)
        };
        assert_eq!(transfers_for([first, second, first, second]), 2);
        let (then_first, then_second) = (
            transfers_for([first, second, third, first]),
            transfers_for([first, second, third, second]),
        );
        assert_eq!(then_first + then_second, 3 + 4);
        assert_eq!(transfers_for([first, second, third, third]), 3);
    }

    /// The processor runs code from the window, fetching it through the cache.
    ///
    /// Section 2.6.3: "a processor can execute code from the external flash
    /// without first copying the code to internal memory".
    #[test]
    fn the_processor_runs_code_from_the_flash() {
        let in_flash = code(thumb_asm!(
            "
                movs r4, #42
                ldr r5, 1f
                str r5, [r1]
                b .
                .p2align 2
            1:  .word 0x12345678
            "
        ));
        let mut image = image();
        image[0x100..0x100 + in_flash.len()].copy_from_slice(&in_flash);
        let mut chip = chip_with_flash_running(&image, &code(thumb_asm!("bx r0")));
        set_up(&mut chip, WITH_INSTRUCTION);
        (chip.cpu.r[0], chip.cpu.r[1]) = (0x1000_0101, SRAM);
        // The loop at the end is in the cache, so nothing happens any
        // more.
        assert_eq!(chip.run(10_000), Ok(Stop::Halted));
        assert_eq!(chip.cpu.r[4], 42);
        assert_eq!(chip.read(SRAM, Size::Word), Ok(0x1234_5678));
        assert_eq!(chip.cpu.pc, 0x1000_0106);
        // The code is 12 bytes from 0x100: a word in one line and two in
        // the next.
        assert_eq!(transfers(&chip), 3);
    }

    /// Without an instruction, a read sends the address and then the XIP
    /// command as continuation bits.
    ///
    /// Section 4.10.3: "When SPI_CTRLR0_INST_L is 0, the XIP instruction field
    /// is appended to the end of the address for XIP accesses". "For each XIP
    /// access, the DW_apb_ssi will issue 32 "address" bits, consisting of the
    /// 24 LSBs of the RP2040 system bus address, followed by the
    /// 8-bit continuation code".
    #[test]
    fn without_an_instruction_the_command_follows_the_address() {
        let mut chip = crate::tests::chip_running(&code(READS));
        set_up(&mut chip, CONTINUED);
        chip.cpu.r[..4].copy_from_slice(&[0x1012_3454, SRAM, SRAM, SRAM]);
        assert_eq!(chip.run(10_000), Ok(Stop::Halted));
        let net = |pin| chip.nets().history(chip.pad(pin).unwrap());
        let level_at = |pin, time| {
            let history = net(pin);
            history.iter().rev().find(|&&(since, _)| since <= time).expect("a level").1
        };
        // The data lines at each rising edge of the clock.
        let sent = net("QSPI_SCLK").iter().filter(|&&(_, level)| level == Level::High).fold(
            0u128,
            |sent, &(time, _)| {
                ["QSPI_SD3", "QSPI_SD2", "QSPI_SD1", "QSPI_SD0"].iter().fold(sent, |sent, pin| {
                    sent << 1 | u128::from(level_at(pin, time) == Level::High)
                })
            },
        );
        // 8 clocks for the address and the command, 4 wait cycles and 8
        // clocks of data, with the lines pulled up from the address on.
        assert_eq!(sent, 0x1234_54A0_FFFF_FFFF_FFFF);
        assert_eq!(chip.cpu.r[4], 0xFFFF_FFFF);
    }

    /// A read from the window while the SSI is not set up for XIP reads faults,
    /// naming what is missing.
    ///
    /// Section 4.10.10.6.1: "The XIP operation is supported only in enhanced
    /// SPI modes (Dual, Quad) of operation", with a "data frame size" of up to
    /// 32. What the window does with an SSI that is not ready to read, the
    /// datasheet does not say.
    #[test]
    fn a_read_that_the_ssi_is_not_set_up_for_is_not_modelled() {
        let fault_after = |change: &dyn Fn(&mut Standalone)| {
            let mut chip = chip(READS, [0x1000_0000; 4]);
            chip.write(SSI + 0x08, Size::Word, 0).unwrap();
            change(&mut chip);
            chip.run(10_000).unwrap_err()
        };
        assert_eq!(
            fault_after(&|_| ()),
            unmodelled("a read through the XIP address window while the SSI is disabled")
        );
        let enable = |chip: &mut Standalone| chip.write(SSI + 0x08, Size::Word, 1).unwrap();
        assert_eq!(
            fault_after(&|chip| {
                chip.write(SSI, Size::Word, 31 << 16).unwrap();
                enable(chip);
            }),
            unmodelled("a read through the XIP address window in the standard SPI frame format")
        );
        assert_eq!(
            fault_after(&|chip| {
                chip.write(SSI, Size::Word, 2 << 21 | 15 << 16 | 3 << 8).unwrap();
                enable(chip);
            }),
            unmodelled(
                "a read through the XIP address window of other than one data frame of 32 bits"
            )
        );
        assert_eq!(
            fault_after(&|chip| {
                chip.write(SSI + 0x10, Size::Word, 0).unwrap();
                enable(chip);
            }),
            unmodelled(
                "a read through the XIP address window without a slave selected and a clock"
            )
        );
    }

    /// An access to the cache as SRAM, and a write at 0x11 to 0x13, fault.
    ///
    /// Section 2.6.3.1: "0x15… Use XIP cache as SRAM bank". Table 156:
    /// ERR_BADWRITE decides whether "writes to any alias other than 0x0" "will
    /// produce a bus fault" or "are silently ignored".
    #[test]
    fn the_cache_as_sram_and_writes_at_the_other_aliases_are_not_modelled() {
        let fault_for = |program: &[u8], address: u32| {
            let mut chip = chip(program, [address, 0, address, address]);
            chip.run(10_000).unwrap_err()
        };
        let sram = unmodelled("the XIP cache as SRAM");
        assert_eq!(fault_for(READS, 0x1500_0000), sram);
        assert_eq!(fault_for(READS, 0x15FF_FFFC), sram);
        let write = thumb_asm!("str r1, [r0]");
        assert_eq!(fault_for(write, 0x1500_0000), sram);
        let bad_write = unmodelled("a write to the XIP address window at 0x11 to 0x13");
        assert_eq!(fault_for(write, 0x1100_0000), bad_write);
        assert_eq!(fault_for(write, 0x13FF_FFFC), bad_write);
    }

    /// A read from outside the core that the cache cannot answer is refused,
    /// and one it can is answered.
    ///
    /// A debugger's read has no instruction that could wait for the flash. See
    /// [`BusCx::defer`].
    #[test]
    fn a_read_from_outside_the_core_that_the_cache_cannot_answer_is_refused() {
        let mut chip = chip(READS, [0x1000_0040, SRAM, SRAM, SRAM]);
        let outside = unmodelled("an access from outside the core that is answered later");
        assert_eq!(chip.read(0x1000_0040, Size::Word), Err(outside));
        assert_eq!(chip.run(10_000), Ok(Stop::Halted));
        assert_eq!(chip.read(0x1000_0040, Size::Word), Ok(word(0x40)));
    }

    const DMA: u32 = 0x5000_0000;
    /// DMA CTRL (table 125): EN, DATA_SIZE of a word, INCR_READ and INCR_WRITE.
    const EN: u32 = 1 << 0;
    const SIZE_WORD: u32 = 2 << 2;
    const INCR_READ: u32 = 1 << 4;
    const INCR_WRITE: u32 = 1 << 5;
    /// TREQ_SEL: "Permanent request, for unpaced transfers", and
    /// DREQ_UART0_TX (table 120).
    const PERMANENT: u32 = 0x3F << 15;
    const DREQ_UART0_TX: u32 = 20 << 15;

    /// Have DMA channel 0 transfer `count` times from `from` to `to`.
    fn dma(chip: &mut Standalone, (from, to): (u32, u32), count: u32, ctrl: u32) {
        release(chip, "DMA");
        for (register, value) in [(0x00, from), (0x04, to), (0x08, count), (0x0C, EN | ctrl)] {
            chip.write(DMA + register, Size::Word, value).unwrap();
        }
    }

    fn run_for(chip: &mut Standalone, cycles: u64) {
        let end = chip.cycles() + cycles;
        chip.advance_to(chip.time_of_cycle(end)).unwrap();
    }

    fn sram(chip: &mut Standalone, words: u32) -> Vec<u32> {
        (0..words).map(|index| chip.read(SRAM + 4 * index, Size::Word).unwrap()).collect()
    }

    /// The DMA reads the flash through the window, and waits for each transfer.
    ///
    /// Section 2.6.3: the result of a transfer "is returned to the master that
    /// initiated the read".
    #[test]
    fn the_dma_copies_from_the_flash() {
        for alias in [0x1000_0000, 0x1300_0000] {
            let mut chip = chip(thumb_asm!("b ."), [0; 4]);
            let ctrl = SIZE_WORD | INCR_READ | INCR_WRITE | PERMANENT;
            dma(&mut chip, (alias + 0x120, SRAM), 16, ctrl);
            run_for(&mut chip, 1024 + 16 * 200);
            let copied: Vec<_> = (0..16).map(|index| word(0x120 + 4 * index)).collect();
            assert_eq!(sram(&mut chip, 16), copied);
            assert_eq!(transfers(&chip), 16);
        }
    }

    /// The DMA and the processor share the flash: each gets what it read, with
    /// a transfer for each miss.
    ///
    /// Section 2.1: the flash XIP is one of the crossbar's "10 downstream
    /// ports". Section 2.1.1: a port's arbiter manages "concurrent requests to
    /// a downstream port".
    #[test]
    fn the_dma_copies_from_the_flash_while_the_processor_runs_from_it() {
        // Add up the 16 words from r1 on, and write the sum to r2.
        let in_flash = code(thumb_asm!(
            "
                movs r3, #16
                movs r4, #0
            1:  ldr r5, [r1]
                adds r4, r4, r5
                adds r1, #4
                subs r3, #1
                bne 1b
                str r4, [r2]
                b .
            "
        ));
        let mut image = image();
        image[0x100..0x100 + in_flash.len()].copy_from_slice(&in_flash);
        let mut chip = chip_with_flash_running(&image, &code(thumb_asm!("bx r0")));
        set_up(&mut chip, WITH_INSTRUCTION);
        let sum = SRAM + 0x100;
        chip.cpu.r[..3].copy_from_slice(&[0x1000_0101, 0x1000_0800, sum]);
        let ctrl = SIZE_WORD | INCR_READ | INCR_WRITE | PERMANENT;
        dma(&mut chip, (0x1300_0400, SRAM), 32, ctrl);
        run_for(&mut chip, 1024 + 60 * 200);
        let copied: Vec<_> = (0..32).map(|index| word(0x400 + 4 * index)).collect();
        assert_eq!(sram(&mut chip, 32), copied);
        let added = (0..16).fold(0u32, |sum, index| sum.wrapping_add(word(0x800 + 4 * index)));
        assert_eq!(chip.read(sum, Size::Word), Ok(added));
        // The DMA's, the processor's 16 words, and its code of 18 bytes.
        assert_eq!(transfers(&chip), 32 + 16 + 5);
    }

    /// The DMA fills a transmit FIFO from the flash and no more, though each
    /// transfer writes long after it was issued.
    ///
    /// Section 2.5.3.2: "the counter is decremented when the transfer is issued
    /// to the address FIFOs", so that it does not issue more than the
    /// peripheral has room for.
    #[test]
    fn the_dma_does_not_overfill_a_fifo_from_the_flash() {
        const UART0: u32 = 0x4003_4000;
        let mut chip = chip(thumb_asm!("b ."), [0; 4]);
        chip.write(0x4000_8048, Size::Word, 1 << 11).unwrap();
        release(&mut chip, "UART0");
        run_for(&mut chip, 1);
        // A divisor of 1024: a character takes 164000 cycles. UARTDMACR's
        // TXDMAE.
        for (register, value) in [(0x24, 1024), (0x2C, 0x70), (0x48, 2), (0x30, 0x301)] {
            chip.write(UART0 + register, Size::Word, value).unwrap();
        }
        dma(&mut chip, (0x1300_0000, UART0), 40, INCR_READ | DREQ_UART0_TX);
        run_for(&mut chip, 40 * 200 + 1024);
        // The FIFO has 32 characters, and one is on its way out.
        assert_eq!(chip.read(DMA + 0x08, Size::Word), Ok(40 - 33));
        assert_eq!(transfers(&chip), 33);
    }

    /// A program that runs from the ROM erases a sector of the flash, programs
    /// a page of it and reads that back through the window.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f, table 167 in section 2.8.3.1.3: the
    /// boot ROM's functions for this "set up the SSI for serial-mode
    /// operations" and use "the IO forcing logic to drive the CS pin, which
    /// must be cleared before returning the SSI to XIP mode". This program does
    /// as much, and flushes the cache. W25Q16JV datasheet revision H pages 22,
    /// 23, 33 and 35: Write Enable (06h), Read Status Register-1 (05h) until
    /// BUSY is 0, Page Program (02h) and Sector Erase (20h).
    #[test]
    fn a_program_erases_programs_and_reads_back_the_flash() {
        let program = thumb_asm!(
            "
                @ r0: the SSI, r1: GPIO_QSPI_SS_CTRL, r2: the window, r3: FLUSH.
                ldr r4, [r2]
                movs r5, #0
                str r5, [r0, #8]        @ SSIENR
                ldr r5, =0x00070000     @ frames of 8 bits, transmit and receive
                str r5, [r0]            @ CTRLR0
                movs r5, #1
                str r5, [r0, #8]
                adr r7, commands
            command:
                ldrb r6, [r7]
                adds r7, #1
                cmp r6, #0
                beq read_back
                bl transfer
                mov r8, r7
            busy:
                movs r5, #255           @ about 5 ms
                lsls r5, r5, #5
            3:  subs r5, #1
                bne 3b
                adr r7, status
                movs r6, #2
                bl transfer
                lsrs r5, r5, #1         @ BUSY
                bcs busy
                mov r7, r8
                b command

            read_back:
                movs r5, #0
                str r5, [r0, #8]
                ldr r5, =0x005F0300     @ as the test had it
                str r5, [r0]
                movs r5, #0
                str r5, [r1]
                movs r5, #1
                str r5, [r0, #8]
                str r5, [r3]
                ldr r5, [r2]
                ldr r6, [r2, #4]
                b .

            transfer:                   @ r6 bytes at r7, and the last answer in r5
                movs r5, #2             @ OUTOVER: low
                lsls r5, r5, #8
                str r5, [r1]
            1:  ldrb r5, [r7]
                adds r7, #1
                str r5, [r0, #0x60]     @ DR0
            2:  ldr r5, [r0, #0x28]     @ SR
                lsrs r5, r5, #4         @ RFNE
                bcc 2b
                ldr r5, [r0, #0x60]
                subs r6, #1
                bne 1b
                mov r9, r5
                movs r5, #3             @ OUTOVER: high
                lsls r5, r5, #8
                str r5, [r1]
                mov r5, r9
                bx lr

                .align 2
            status:
                .byte 0x05, 0
                .align 2
            commands:
                .byte 1, 0x06
                .byte 4, 0x20, 0x00, 0x10, 0x00
                .byte 1, 0x06
                .byte 8, 0x02, 0x00, 0x10, 0x00, 0x78, 0x56, 0x34, 0x12
                .byte 0
                .align 2
            "
        );
        let mut chip = chip(program, [SSI, IO_QSPI + 0x0C, 0x1000_1000, FLUSH]);
        assert_eq!(chip.run(20_000_000), Ok(Stop::Halted));
        assert_eq!(chip.cpu.r[4..7], [word(0x1000), 0x1234_5678, 0xFFFF_FFFF]);
        // tSE is at most 400 ms and tPP 3 ms, and the model takes them.
        assert!(chip.now() > Time::from_ms(403) && chip.now() < Time::from_ms(440));
    }
}
