//! The external flash as memory: its two SPI controllers, the cache in front of
//! it and the MMU. TRM 1.4 section 3.3.3.
//!
//! SPI0 reads the flash for the cache, and SPI1 sends it the commands of the
//! firmware. Both use the same pins, one after the other. They are one
//! peripheral here, with the registers of the cache (EXTMEM), the table of the
//! MMU and the addresses at which the CPU sees the flash.
//!
//! # Sources
//!
//! The manual has no chapter on the controllers, and no registers of the cache
//! but those of the permissions. Their registers are as Espressif's
//! `esp32c3.svd` and ESP-IDF v5.5.2 have them, in `spi_mem_reg.h` and
//! `extmem_reg.h`. What follows cites those headers, and the functions of
//! ESP-IDF and of the boot ROM that rely on a behaviour. The MMU's table is
//! from `ext_mem_defs.h` and `mmu_ll.h`.
//!
//! # The MMU
//!
//! A page has 64 KB. Each of the 128 entries maps one on both buses, at
//! 0x3C00_0000 for data and at 0x4200_0000 for instructions: "the instruction
//! bus address space (8MB) and the data bus address space (8 MB) is always
//! shared". Bits 0 to 7 of an entry are the page in the flash, and with bit 8
//! the entry maps nothing, as after a reset.
//!
//! # The cache
//!
//! It is "a read-only uniform cache which is eight-way set-associative, its
//! size is 16 KB and its block size is 32 bytes". It keeps what it has read
//! when the MMU or the flash changes, until it is invalidated.
//!
//! What follows was measured on an ESP32-C3 of revision 0.4:
//!
//! - A miss reads its block from the first word on. The CPU goes on once its
//!   own word has arrived, and the rest follows. Until the end of it another
//!   access to the block gets what has arrived, or waits for its word. One that
//!   misses in another block waits for the end.
//! - The two buses share the blocks, but for the one that is being read: an
//!   access to it on the other bus waits for the end, and then reads it again.
//! - To invalidate the block that is being read takes effect at that end.
//! - Of a full set the block goes that was read first, whether or not it was
//!   used since.
//!
//! A block takes a way that is free, if there is one, and never a locked one
//! while there is another.
//!
//! The chip reads 0 at a page that is not mapped, and sets bit 5 of
//! EXTMEM_CACHE_ILG_INT_ST. Here that is a fault.
// TODO: measure on hardware:
// - whether a block takes a free way before it replaces one
// - a preload. That of one block was over after 1195 cycles of a CPU at 160 MHz, in which half of
//   it had arrived. Here it takes as long as the block.
// - how long a miss takes at other clocks of the controllers and the CPU
// - what the MMU's table has after power-on
//!
//! # The controllers
//!
//! The chip select falls CS_SETUP_TIME + 1 periods of SPICLK before the first
//! bit, and rises CS_HOLD_TIME + 1 periods after the last, or at once with
//! CS_SETUP and CS_HOLD clear. ESP-IDF's `spimem_flash_ll_set_hold` and
//! `spimem_flash_ll_set_cs_setup` have the numbers so. A bit changes as SPICLK
//! falls, and is sampled as it falls again, as a flash at 80 MHz is too slow
//! for the rising edge.
//!
//! Between two transfers the chip select is high for SPI_MEM_CS_HOLD_DELAY + 1
//! cycles of the controllers' clock, as the header has it, and one more, in
//! which a controller takes the next one on. The header's minimum alone is 12.5
//! ns as ESP-IDF sets it up, which is less than many flashes allow.
//!
//! SPIWP and SPIHD are high but while a transfer uses four lines. SPID and SPIQ
//! are released between transfers.
//!
//! The controllers run from the PLL at 80, 120 or 160 MHz, or from APB_CLK when
//! the CPU does not run from the PLL.
// TODO: measure on hardware:
// - when the input is sampled, and the times of the chip select
// - the clock of the controllers when the CPU runs from the crystal
// - what the data lines do between transfers
//!
//! # Not modelled
//!
//! A fault:
//!
//! - an access to the flash's addresses that the hardware reports with an
//!   interrupt: a write, one to a page that is not mapped, and one while the
//!   cache or its bus is off
//! - the permissions of the flash's addresses, and the counters of accesses
//! - encryption, the CRC and the automatic suspending of an erase
//! - a clock of another polarity or phase, delays of the signals, and SPICS1
//! - lengths that are not whole bytes, and commands of more than 8 bits
//! - of the commands with a bit of their own, FLASH_READ, FLASH_HPM, and the ID
//!   that FLASH_RES reads with RESANDRES
//! - the autoload of the cache, and its freeze while an access waits

mod cache;
mod run;
mod spi;

use cache::Cache;
use microsim_core::PeripheralFault;
use microsim_core::chip::OscillatorSource;
use microsim_core::peripheral::task::Registers as Behaviour;
use microsim_core::peripheral::{BusCx, MemoryMapped, PeekCx, Reset, Signal, Size};
use microsim_core::sim::Time;
pub(crate) use run::run;
use spi::{Spi, Transfer};

use crate::block::{CLOCK_OFF, Names, Place, Refused, WAKE, lanes};
use crate::clocks::{Source, XTAL_HZ};
use crate::registers::Registers;
use crate::{Shared, pads, system};

/// The data bus and the instruction bus, as their first and last addresses.
/// Table 3.3-2.
pub(crate) const WINDOWS: [(u32, u32); 2] =
    [(0x3C00_0000, 0x3C7F_FFFF), (0x4200_0000, 0x427F_FFFF)];

/// The bits of an address of theirs that the MMU and the cache see.
const LINEAR: u32 = 0x7F_FFFF;

/// The bytes of a word, in which a block arrives.
const WORD: usize = 4;

/// The MMU's table: `DR_REG_MMU_TABLE` of ESP-IDF's `reg_base.h`.
pub(crate) const MMU: (u32, u32) = (0x600C_5000, 0x600C_51FF);

/// The cycles that the model has in one of the controllers' module clock: two,
/// so that half a period of SPICLK is a cycle at any divider.
const CYCLES: u64 = 2;

/// The rate of the model's clock after a reset.
pub(crate) const HZ: u64 = CYCLES * XTAL_HZ / 2;

/// An access that waits for its word.
#[derive(Clone, Copy, Debug)]
struct Miss {
    address: u32,
    size: Size,
    /// The address of its block in the flash.
    flash: u32,
    /// Whether the block is the one that is being read.
    is_coming: bool,
}

/// Part of the peripheral, by the address of an access.
#[derive(Clone, Copy)]
enum Part {
    Spi(usize),
    Cache,
    Mmu,
    Window,
}

/// SPI0, SPI1, the cache and the MMU.
#[derive(Clone)]
pub(crate) struct External {
    /// The names and the addresses of the registers of SPI0, of SPI1 and of the
    /// cache.
    names: [Names; 3],
    spi: [Spi; 2],
    cache: Cache,
    /// The access that waits, until its word is there.
    miss: Option<Miss>,
    /// The interrupt source of SPI1.
    source: u32,
    /// The rate of the model's clock.
    hz: u64,
}

impl External {
    /// The peripherals at `places`: SPI0, SPI1 and EXTMEM.
    pub fn new(places: [&Place; 3], source: u32) -> External {
        let registers = places.map(|place| Registers::new(place.peripherals[0]));
        let [spi0, spi1, cache] = registers;
        External {
            names: places.map(Place::names),
            spi: [Spi::new(0, spi0), Spi::new(1, spi1)],
            cache: Cache::new(cache),
            miss: None,
            source,
            hz: HZ,
        }
    }

    fn part(&self, address: u32) -> Part {
        let index = self.names.iter().position(|names| names.base() == address & !0xFFF);
        match index {
            Some(2) => Part::Cache,
            Some(index) => Part::Spi(index),
            None if address & !0xFFF == MMU.0 => Part::Mmu,
            None => Part::Window,
        }
    }

    fn fault(&self, address: u32, refused: Refused) -> PeripheralFault {
        let names = match self.part(address) {
            Part::Spi(index) => &self.names[index],
            _ => &self.names[2],
        };
        names.fault(address, refused)
    }

    /// Have the model's clock follow the controllers' module clock: see
    /// SPI_MEM_CORE_CLK_SEL_REG.
    fn clock_follow(&mut self, bus: &mut BusCx) -> Result<(), Refused> {
        let selected = self.spi[0].clock_selected();
        let clocks = &bus.shared::<Shared>().clocks;
        let module = match (clocks.source, selected, clocks.pll()) {
            (Source::Pll, 1, Some(480_000_000)) => 120_000_000,
            (Source::Pll, 2, _) => 160_000_000,
            (Source::Pll, 3, _) => return Err(Refused::Undefined("a SPI01_CLK_SEL of 3")),
            (Source::Pll, ..) => 80_000_000,
            _ => clocks.apb.beat().hz(),
        };
        let hz = CYCLES * module;
        if self.hz != hz {
            self.hz = hz;
            let domain = clocks.flash.expect("the flash's clock was added");
            let source = OscillatorSource::Phased { hz, phase: Time::ZERO, lead: None };
            bus.oscillator_switch(domain, source);
        }
        Ok(())
    }

    /// Read the flash at `address` of one of [`WINDOWS`].
    fn window_read(&mut self, address: u32, size: Size, bus: &mut BusCx) -> Result<u32, Refused> {
        self.cache.access_check(address, bus)?;
        if let Some(value) = self.cache.get(address, size) {
            return Ok(value);
        }
        let flash = self.cache.flash_address(address)?;
        let is_coming = self.cache.is_filling(address);
        if !is_coming {
            self.cache.miss_check()?;
        }
        self.spi[0].block_read(flash)?;
        bus.defer().map_err(|_| {
            Refused::Unmodelled("a read of the flash from outside the CPU that the cache has not")
        })?;
        self.miss = Some(Miss { address, size, flash, is_coming });
        Ok(0)
    }

    fn word_read(&mut self, address: u32, bus: &mut BusCx) -> Result<u32, Refused> {
        match self.part(address) {
            Part::Spi(index) => self.spi[index].read(address & 0xFFF),
            Part::Cache => self.cache.read(address & 0xFFF, bus.cycle),
            Part::Mmu => self.cache.entry(address),
            Part::Window => self.window_read(address, Size::Word, bus),
        }
    }

    fn word_write(&mut self, address: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        match self.part(address) {
            Part::Spi(index) => {
                let [spi0, spi1] = &mut self.spi;
                match (index, address & 0xFFF) {
                    (1, spi::CMD) => spi1.command(value, spi0)?,
                    (1, offset) => spi1.write(offset, value)?,
                    (_, offset) => spi0.write(offset, value)?,
                }
                self.clock_follow(bus)
            }
            Part::Cache => self.cache.write(address & 0xFFF, value, bus.cycle),
            Part::Mmu => self.cache.entry_set(address, value),
            Part::Window => Err(Refused::Undefined("a write to the flash through the cache")),
        }
    }

    /// Refuse an access while the clock of what it reaches is off.
    fn gate_check(&self, address: u32, bus: &BusCx) -> Result<(), Refused> {
        match self.part(address) {
            Part::Spi(_) if !system::SPI01.is_open(bus) => Err(Refused::Undefined(
                "an access while the peripheral's clock is off (SYSTEM_PERIP_CLK_EN)",
            )),
            _ => Ok(()),
        }
    }

    /// What the function is to do next, if there is anything: to read a block
    /// for an access, to carry out a command, or to read a block ahead.
    fn work_take(&mut self) -> Option<Work> {
        let (address, flash) = if let Some(miss) = &mut self.miss {
            miss.is_coming = true;
            (miss.address, miss.flash)
        } else if let Some(transfer) = self.spi[1].transfer_take() {
            return Some(Work::Command(transfer));
        } else {
            self.cache.preload_next()?
        };
        Some(match self.spi[0].block_read(flash) {
            Ok(transfer) => {
                self.cache.fill_start(address);
                Work::Fill { transfer, is_miss: self.miss.is_some() }
            }
            Err(why) => Work::Refused(self.names[0].fault(self.names[0].base(), why)),
        })
    }

    /// A word of the block that is being read arrives. Returns what the access
    /// that waits reads, if it is there now.
    fn word_arrive(&mut self, word: [u8; WORD]) -> Option<u32> {
        self.cache.fill_word(word);
        let miss = self.miss.filter(|miss| miss.is_coming)?;
        let value = self.cache.get(miss.address, miss.size)?;
        self.miss = None;
        Some(value)
    }
}

/// What the function does with the pins.
enum Work {
    /// To read a block for the cache, as an access missed or ahead of one.
    Fill {
        transfer: Transfer,
        is_miss: bool,
    },
    Command(Transfer),
    /// To stop the run, as SPI0 does not read the block.
    Refused(PeripheralFault),
}

impl MemoryMapped for External {
    /// A hit of the cache does nothing else.
    fn peek(&self, address: u32, size: Size, cx: &PeekCx) -> Option<u32> {
        if !matches!(self.part(address), Part::Window) {
            return None;
        }
        self.cache.access_check_with(address, cx.shared::<Shared>()).ok()?;
        self.cache.get(address, size)
    }

    fn read(&mut self, address: u32, size: Size, bus: &mut BusCx) -> Result<u32, PeripheralFault> {
        let refuse = |external: &External, why| external.fault(address, why);
        if matches!(self.part(address), Part::Window) {
            return self.window_read(address, size, bus).map_err(|why| refuse(self, why));
        }
        self.gate_check(address, bus).map_err(|why| refuse(self, why))?;
        let word = self.word_read(address & !3, bus).map_err(|why| refuse(self, why))?;
        Ok(lanes(word, address, size))
    }

    fn write(
        &mut self,
        address: u32,
        size: Size,
        value: u32,
        bus: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let result = self.gate_check(address, bus).and_then(|()| match size {
            Size::Word => self.word_write(address, value, bus),
            _ => Err(Refused::Undefined("a write of less than a word to a peripheral")),
        });
        result.map_err(|why| self.fault(address, why))
    }
}

impl Behaviour for External {
    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.spi[1].requests()) << self.source
    }

    /// The system registers have changed the clock or turned it off, or reset
    /// the cache.
    fn signal(&mut self, signal: Signal, bus: &mut BusCx) -> Result<(), PeripheralFault> {
        let result = match signal.number {
            WAKE => {
                if bus.shared::<Shared>().clocks.cache & system::ICACHE_RESET != 0 {
                    self.cache.clear();
                }
                self.clock_follow(bus)
            }
            CLOCK_OFF if self.spi[1].is_busy() => {
                Err(Refused::Unmodelled("the clock of SPI1 turned off during a command"))
            }
            CLOCK_OFF if self.cache.is_busy() => {
                Err(Refused::Unmodelled("the clock of SPI0 turned off as it reads the flash"))
            }
            _ => Ok(()),
        };
        result.map_err(|why| self.names[0].fault(self.names[0].base(), why))
    }

    /// SYSTEM_SPI01_RST resets the controllers, and leaves the cache and the
    /// MMU.
    // TODO: measure on hardware.
    fn reset_alone(&mut self, initial: &Self, bus: &mut BusCx) -> Result<(), PeripheralFault> {
        self.spi.clone_from(&initial.spi);
        self.cache.fill_drop();
        for (signal, output) in pads::FLASH_IDLE.into_iter().enumerate() {
            pads::flash_output_set(bus, signal, output);
        }
        pads::pins_drive(bus);
        self.clock_follow(bus).map_err(|why| self.names[0].fault(self.names[0].base(), why))
    }

    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        // The chip has its clock run at [`HZ`] again.
        self.clone_from(initial);
    }
}
