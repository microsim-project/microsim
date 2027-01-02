//! Tests of the memories, without a core. Those with one are in the crates of
//! the cores.

use super::*;
use crate::PeripheralFault;
use crate::chip::Memory as _;
use crate::chip::wait_states::DataRead;
use crate::peripheral::{BusCx, MemoryMapped};

const FLASH: u32 = 0x0800_0000;
const RAM: u32 = 0x2000_0000;

/// A chip with 16 bytes of flash, which address 0 shows too, and 16 of RAM.
fn builder() -> Builder<()> {
    let mut builder = Builder::new("chip", (), 1_000_000);
    builder.memory("flash", FLASH, 16, false, 0xFF).memory("ram", RAM, 16, true, 0xAA);
    builder.alias(0, "flash");
    builder
}

fn memory(builder: Builder<()>) -> Memory {
    builder.into_parts().1.mem
}

#[test]
fn an_alias_shows_the_region_it_names() {
    let mut mem = memory(builder());
    mem.load(&[Segment { addr: FLASH + 4, data: vec![1, 2, 3, 4] }]).unwrap();
    assert_eq!(mem.fetch(4, Size::Word), Some(0x0403_0201));
}

#[test]
fn a_region_is_found_before_an_alias_at_its_addresses() {
    let mut builder = builder();
    builder.memory("boot", 0, 8, false, 0x55);
    let mem = memory(builder);
    assert_eq!(mem.fetch(4, Size::Word), Some(0x5555_5555));
    assert_eq!(mem.fetch(8, Size::Word), Some(u32::MAX));
}

#[test]
fn an_alias_that_shows_a_part_of_a_region_ends_where_that_does() {
    let mut mem = memory(builder());
    mem.load(&[Segment { addr: RAM + 8, data: vec![1, 2, 3, 4, 5, 6, 7, 8] }]).unwrap();
    mem.request(MemoryRequest::Show { at: 0, addr: RAM + 8 }).unwrap();
    assert_eq!(mem.fetch(4, Size::Word), Some(0x0807_0605));
    assert_eq!(mem.fetch(6, Size::Word), None);
    assert_eq!(mem.fetch(8, Size::Byte), None);
}

/// The STM32U595 with TrustZone has more than 128: the pages of its SRAMs, each
/// also in the code area, and the Secure aliases of both.
#[test]
fn a_chip_may_have_hundreds_of_memories_and_aliases() {
    let mut builder = builder();
    for n in 0..200 {
        let name: &str = Box::leak(format!("page {n}").into_boxed_str());
        builder.memory(name, 0x3000_0000 + 0x100 * n, 0x100, true, n as u8);
        builder.alias(0x4000_0000 + 0x100 * n, name);
    }
    let mem = memory(builder);
    for n in 0..200 {
        for base in [0x3000_0000, 0x4000_0000] {
            assert_eq!(mem.fetch(base + 0x100 * n + 0xFF, Size::Byte), Some(n), "{base:#x}");
        }
    }
    assert_eq!(mem.fetch(0x3000_0000 + 0x100 * 200, Size::Byte), None);
}

#[test]
fn a_region_is_found_at_all_of_its_addresses() {
    let mut builder = builder();
    builder.memory("sdram", 0x90FF_FFF0, 0x0200_0020, true, 0x11);
    let mem = memory(builder);
    for addr in [0x90FF_FFF0, 0x9100_0000, 0x9200_0000, 0x9300_000C] {
        assert_eq!(mem.fetch(addr, Size::Word), Some(0x1111_1111), "{addr:#x}");
    }
    assert_eq!(mem.fetch(0x90FF_FFEC, Size::Word), None);
    assert_eq!(mem.fetch(0x9300_0010, Size::Word), None);
}

#[test]
fn firmware_is_loaded_at_the_addresses_of_an_alias_too() {
    let mut mem = memory(builder());
    mem.load(&[Segment { addr: 4, data: vec![1, 2, 3, 4] }]).unwrap();
    assert_eq!(mem.fetch(FLASH + 4, Size::Word), Some(0x0403_0201));
    // It does not go on past the end of the region.
    let error = mem.load(&[Segment { addr: 14, data: vec![1, 2, 3] }]).unwrap_err();
    assert_eq!(error, LoadError::OutOfRange { addr: 14, len: 3 });
}

#[test]
fn an_access_past_the_end_of_a_region_finds_no_memory() {
    let mut mem = memory(builder());
    assert_eq!(mem.fetch(RAM + 14, Size::Half), Some(0xAAAA));
    assert_eq!(mem.fetch(RAM + 14, Size::Word), None);
    assert_eq!(mem.store(RAM + 14, Size::Word, 0), None);
}

#[test]
fn a_store_to_flash_that_nothing_programs_faults() {
    let mut mem = memory(builder());
    let fault = ComponentFault::Unmodelled { what: "writing to flash" };
    assert_eq!(mem.store(FLASH, Size::Byte, 0), Some(Err(fault)));
}

#[test]
fn a_bus_master_finds_nothing_in_the_ram_of_the_core() {
    let mut builder = builder();
    builder.core_ram("ccm", 0x1000_0000, 16, 0);
    let mut mem = memory(builder);
    assert_eq!(mem.fetch(0x1000_0000, Size::Word), Some(0));
    assert_eq!(mem.master_read(0x1000_0000, Size::Word), None);
}

#[test]
fn only_code_in_a_private_area_reads_it() {
    let mut mem = memory(builder());
    let guard = Guard {
        private: Some((FLASH, FLASH + 7)),
        own_code: false,
        read_only: Vec::new(),
        what: "a read of protected flash",
    };
    mem.request(MemoryRequest::Guard { addr: FLASH, guard: Some(guard) }).unwrap();
    mem.code_enter(FLASH + 2).unwrap();
    assert_eq!(mem.access_check(FLASH, Size::Word, false), Ok(()));
    mem.code_enter(FLASH + 8).unwrap();
    let fault = ComponentFault::Unmodelled { what: "a read of protected flash" };
    assert_eq!(mem.access_check(FLASH, Size::Word, false), Err(fault));
}

/// The reads, writes and fetches that `mem` lets the core make of a half-word
/// at `addr`.
fn allowed(mem: &mut Memory, addr: u32) -> [bool; 3] {
    let data = [false, true].map(|writes| mem.access_check(addr, Size::Half, writes));
    let results = [data[0].clone(), data[1].clone(), mem.code_enter(addr)];
    results.map(|result| match result {
        Ok(()) => true,
        Err(fault) => {
            assert_eq!(fault, ComponentFault::Unmodelled { what: "a refused access" });
            false
        }
    })
}

#[test]
fn an_area_allows_the_core_what_it_says_at_its_addresses() {
    let mut mem = memory(builder());
    let area = |first, last, [read, write, execute]: [bool; 3]| Area {
        first,
        last,
        read,
        write,
        execute,
        what: "a refused access",
    };
    let areas =
        vec![area(RAM, RAM + 3, [true, false, true]), area(RAM + 4, RAM + 7, [false, true, false])];
    mem.request(MemoryRequest::Restrict { addr: RAM, areas }).unwrap();
    assert_eq!(allowed(&mut mem, RAM + 2), [true, false, true]);
    assert_eq!(allowed(&mut mem, RAM + 4), [false, true, false]);
    assert_eq!(allowed(&mut mem, RAM + 8), [true; 3]);
    // One that touches both needs both to allow it.
    assert_eq!(allowed(&mut mem, RAM + 3), [false; 3]);
    // A bus master is none of their business.
    assert!(mem.master_read(RAM + 4, Size::Word).unwrap().is_ok());
    // Others take their place.
    let areas = vec![area(RAM + 8, RAM + 9, [false; 3])];
    mem.request(MemoryRequest::Restrict { addr: RAM, areas }).unwrap();
    assert_eq!(allowed(&mut mem, RAM + 4), [true; 3]);
    assert_eq!(allowed(&mut mem, RAM + 8), [false; 3]);
}

const NONE: Rights = Rights { secure: false, privileged: false };
const SECURE: Rights = Rights { secure: true, privileged: false };
const PRIVILEGED: Rights = Rights { secure: false, privileged: true };

/// Which accesses `mem` lets read and write data, and fetch, at `addr`: of
/// those without rights, Secure, privileged, and both.
fn taken(mem: &Memory, addr: u32, size: Size) -> ([bool; 4], [bool; 4]) {
    let who = [NONE, SECURE, PRIVILEGED, Rights::ALL];
    let what = "a fetch from memory that refuses code of its state or privilege";
    let fetches = who.map(|rights| match mem.fetch_check(addr, size, || rights) {
        Ok(()) => true,
        Err(fault) => {
            assert_eq!(fault, ComponentFault::Unmodelled { what });
            false
        }
    });
    (who.map(|rights| !mem.refuses(addr, size, || rights)), fetches)
}

/// The flash in blocks of 4 bytes: one for Secure data and privileged code,
/// one that takes nothing, and one for Non-secure data and any code. The rest
/// has no rules.
fn partitioned() -> Memory {
    let mut mem = memory(builder());
    let block = |data, code| Block { data, code };
    let nothing = Allowed::by(|_| false);
    let blocks = vec![
        block(Allowed::by(|rights| rights.secure), Allowed::by(|rights| rights.privileged)),
        block(nothing, nothing),
        block(Allowed::by(|rights| !rights.secure), Allowed::by(|_| true)),
    ];
    let partition = Some(Partition { size: 4, blocks });
    mem.request(MemoryRequest::Partition { addr: FLASH + 6, partition }).unwrap();
    mem
}

const ALL: [bool; 4] = [true; 4];

#[test]
fn a_block_takes_the_accesses_that_its_rules_allow() {
    let mem = partitioned();
    // The flash is at 0 too.
    for base in [FLASH, 0] {
        for (addr, size) in [(0, Size::Word), (3, Size::Byte)] {
            let expected = ([false, true, false, true], [false, false, true, true]);
            assert_eq!(taken(&mem, base + addr, size), expected);
        }
        assert_eq!(taken(&mem, base + 4, Size::Word), ([false; 4], [false; 4]));
        let expected = ([true, false, true, false], ALL);
        assert_eq!(taken(&mem, base + 8, Size::Word), expected);
        assert_eq!(taken(&mem, base + 12, Size::Word), (ALL, ALL), "after the last block");
    }
    assert_eq!(taken(&mem, RAM, Size::Word), (ALL, ALL), "another memory");
    assert_eq!(taken(&mem, FLASH + 14, Size::Word), (ALL, ALL), "no memory");
}

#[test]
fn an_access_across_two_blocks_needs_both_to_take_it() {
    let mem = partitioned();
    assert_eq!(taken(&mem, FLASH + 2, Size::Word), ([false; 4], [false; 4]));
    assert_eq!(taken(&mem, FLASH + 6, Size::Word), ([false; 4], [false; 4]));
    assert_eq!(taken(&mem, FLASH + 10, Size::Word), ([true, false, true, false], ALL));
}

#[test]
fn a_memory_is_partitioned_anew_or_not_at_all() {
    let mut mem = partitioned();
    let nothing = Allowed::by(|_| false);
    let blocks = vec![Block { data: Allowed::by(|_| true), code: nothing }];
    let partition = Some(Partition { size: 4, blocks });
    mem.request(MemoryRequest::Partition { addr: FLASH, partition }).unwrap();
    assert_eq!(taken(&mem, FLASH, Size::Word), (ALL, [false; 4]));
    assert_eq!(taken(&mem, FLASH + 4, Size::Word), (ALL, ALL));
    mem.request(MemoryRequest::Partition { addr: FLASH, partition: None }).unwrap();
    assert_eq!(taken(&mem, FLASH, Size::Word), (ALL, ALL));
}

#[test]
fn partitioning_where_there_is_no_memory_faults() {
    let mut mem = memory(builder());
    let request = MemoryRequest::Partition { addr: 0x1000_0000, partition: None };
    let fault = ComponentFault::BadDataAddress { addr: 0x1000_0000 };
    assert_eq!(mem.request(request), Err(fault));
}

/// A bus master is refused as the core is, but for the memory of the core
/// alone, which it never reaches.
#[test]
fn a_block_refuses_bus_masters_too() {
    let mut builder = builder();
    builder.core_ram("ccm", 0x1000_0000, 16, 0);
    let mut mem = memory(builder);
    for addr in [RAM, 0x1000_0000] {
        let secure = Allowed::by(|rights| rights.secure);
        let blocks = vec![Block { data: secure, code: secure }];
        let partition = Some(Partition { size: 4, blocks });
        mem.request(MemoryRequest::Partition { addr, partition }).unwrap();
    }
    for addr in [RAM, 0x1000_0000, RAM + 4] {
        for access in [IoAccess::Read(addr, Size::Word), IoAccess::Write(addr, Size::Word, 0)] {
            assert!(!mem.master_refused(access, Rights::ALL));
            assert_eq!(mem.master_refused(access, PRIVILEGED), addr == RAM);
        }
    }
}

/// A peripheral that programs a memory.
struct Programmer;

impl MemoryMapped for Programmer {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Peripheral for Programmer {
    fn poll(&mut self, _: &mut BusCx) {}
}

/// The memory of [`builder`], whose flash has pages of 8 bytes.
fn paged() -> Memory {
    let mut builder = builder();
    let id = builder.peripheral("programmer", 0x4000_0000, 0x4000_0003, Programmer);
    builder.programs(id, "flash").pages("flash", 8);
    memory(builder)
}

#[test]
fn a_blank_page_reads_as_nothing_until_firmware_is_loaded_into_it() {
    let mut mem = paged();
    assert_eq!((mem.fetch(FLASH, Size::Word), mem.debug_read(FLASH, Size::Word)), (None, None));
    mem.load(&[Segment { addr: FLASH + 2, data: vec![1] }]).unwrap();
    assert_eq!(mem.fetch(FLASH, Size::Word), Some(0xFF01_FFFF));
    assert_eq!(mem.debug_read(0, Size::Word), Some(0xFF01_FFFF));
    assert_eq!(mem.fetch(FLASH + 7, Size::Byte), Some(0xFF));
    // It takes only one of the two pages to be blank.
    assert_eq!(mem.fetch(FLASH + 7, Size::Half), None);
    assert_eq!(mem.fetch(FLASH + 8, Size::Byte), None);
    assert_eq!(mem.peek(FLASH + 8, Size::Byte), Some(0xFF));
}

#[test]
fn a_page_that_the_factory_programs_is_not_blank() {
    let mut builder = builder();
    let id = builder.peripheral("programmer", 0x4000_0000, 0x4000_0003, Programmer);
    builder.programs(id, "flash").pages("flash", 8).contents(FLASH + 8, vec![7; 8]);
    let mem = memory(builder);
    assert_eq!(mem.fetch(FLASH, Size::Word), None);
    assert_eq!(mem.fetch(FLASH + 8, Size::Word), Some(0x0707_0707));
}

#[test]
fn a_page_is_blank_after_its_erase_and_not_once_programmed() {
    let mut mem = paged();
    mem.load(&[Segment { addr: FLASH, data: vec![0; 16] }]).unwrap();
    mem.request(MemoryRequest::Erase { addr: FLASH + 8, len: 8 }).unwrap();
    assert_eq!(mem.fetch(FLASH + 4, Size::Word), Some(0));
    assert_eq!(mem.fetch(FLASH + 8, Size::Word), None);
    mem.request(MemoryRequest::Program { addr: FLASH + 8, data: vec![5; 8] }).unwrap();
    assert_eq!(mem.fetch(FLASH + 8, Size::Word), Some(0x0505_0505));
}

#[test]
fn a_hidden_page_keeps_what_it_holds() {
    let mut mem = paged();
    let hide = |hidden| MemoryRequest::Hide { addr: FLASH + 8, len: 8, hidden };
    mem.load(&[Segment { addr: FLASH, data: vec![3; 16] }]).unwrap();
    mem.request(hide(true)).unwrap();
    assert_eq!(mem.fetch(FLASH + 4, Size::Word), Some(0x0303_0303));
    assert_eq!(mem.fetch(FLASH + 8, Size::Word), None);
    mem.request(hide(true)).unwrap();
    mem.request(hide(false)).unwrap();
    assert_eq!(mem.fetch(FLASH + 8, Size::Word), Some(0x0303_0303));
}

/// A page that is erased while it is hidden is blank, and one that is
/// programmed is neither.
#[test]
fn a_page_is_hidden_until_it_changes() {
    let mut mem = paged();
    let hide = |hidden| MemoryRequest::Hide { addr: FLASH, len: 16, hidden };
    mem.load(&[Segment { addr: FLASH, data: vec![0; 16] }]).unwrap();
    mem.request(hide(true)).unwrap();
    mem.request(MemoryRequest::Erase { addr: FLASH, len: 8 }).unwrap();
    mem.request(MemoryRequest::Program { addr: FLASH + 8, data: vec![5; 8] }).unwrap();
    assert_eq!(mem.fetch(FLASH + 8, Size::Word), Some(0x0505_0505));
    mem.request(hide(false)).unwrap();
    assert_eq!(mem.fetch(FLASH, Size::Word), None);
}

#[test]
fn hiding_what_is_not_there_is_a_fault() {
    let mut mem = paged();
    let request = MemoryRequest::Hide { addr: FLASH + 8, len: 0x1000_0000, hidden: true };
    assert!(mem.request(request).is_err());
}

/// A write ends the reservation of whoever did not make it. The writes of a bus
/// master, and those from outside the chip, are of neither core.
#[test]
fn a_write_by_another_ends_a_cores_reservation() {
    let mut mem = memory(builder());
    for core in [0, 1] {
        let reserve = |mem: &mut Memory| mem.reservation_set(core, Some(RAM + 4..=RAM + 7));
        reserve(&mut mem);
        assert!(!mem.reservations_end(Some(core), RAM + 4, Size::Word));
        assert!(!mem.reservations_end(Some(1 - core), RAM, Size::Word));
        assert!(!mem.reservations_end(Some(1 - core), RAM + 8, Size::Byte));
        assert!(mem.has_reservation(core));
        assert!(mem.reservations_end(Some(1 - core), RAM + 7, Size::Byte));
        assert!(!mem.has_reservation(core));
        assert!(!mem.reservations_end(Some(1 - core), RAM + 7, Size::Byte), "it has ended");
        reserve(&mut mem);
        mem.master_write(RAM + 4, Size::Half, 0).unwrap().unwrap();
        assert!(!mem.has_reservation(core));
        let lost = [0, 1].map(|one| one == core);
        assert_eq!(mem.reservations_lost_take(), lost, "for the chip to send it an event");
        assert_eq!(mem.reservations_lost_take(), [false; 2]);
        reserve(&mut mem);
        mem.debug_write(RAM + 4, Size::Half, 0).unwrap().unwrap();
        assert!(!mem.has_reservation(core));
    }
}

#[test]
fn each_core_has_a_reservation_of_its_own() {
    let mut mem = memory(builder());
    mem.reservation_set(0, Some(RAM..=RAM + 3));
    mem.reservation_set(1, Some(RAM..=RAM + 3));
    assert!(mem.reservations_end(Some(1), RAM, Size::Word));
    assert_eq!([0, 1].map(|core| mem.has_reservation(core)), [false, true]);
    mem.reservation_set(1, None);
    assert!(!mem.has_reservation(1));
}

/// A model that has the cycles of a fetch set.
struct Waits(u32);

impl WaitStates for Waits {
    fn control(&mut self, control: u32) {
        self.0 = control;
    }

    fn fetch(&mut self, _: u32, at: i64, _: i64) -> i64 {
        at + i64::from(self.0)
    }

    fn read(&mut self, _: u32, at: i64) -> DataRead {
        DataRead { arrives: at + 1, delays_fetch: 0 }
    }

    fn misses(&self, _: u32) -> bool {
        true
    }
}

/// Only between the memories that are named, and not if there are none.
#[test]
fn a_load_waits_after_a_store_to_the_memories_that_say_so() {
    let mut builder = builder();
    builder.memory("other", 0x1000_0000, 16, true, 0);
    builder.store_delays(&["ram", "other"]);
    let mem = memory(builder);
    assert!(mem.store_delays_load(RAM, RAM + 4));
    assert!(mem.store_delays_load(RAM, 0x1000_0000));
    assert!(!mem.store_delays_load(RAM, FLASH));
    assert!(!mem.store_delays_load(0x4000_0000, RAM));
    assert!(!memory(self::builder()).store_delays_load(RAM, RAM));
}

#[test]
fn several_memories_share_a_model_of_their_wait_states() {
    let mut builder = builder();
    builder.memory("other", 0x1000_0000, 16, true, 0);
    builder.wait_states(&["flash", "ram"], Waits(1));
    let mut mem = memory(builder);
    let waiting = [FLASH, 0, RAM, 0x1000_0000].map(|addr| mem.has_wait_states(addr));
    assert_eq!(waiting, [true, true, true, false]);
    for (addr, control) in [(FLASH, 3), (RAM, 5)] {
        mem.request(MemoryRequest::WaitStates { addr, control }).unwrap();
        assert_eq!(mem.wait_states().unwrap().fetch(0, 10, 10), 10 + i64::from(control));
    }
    let request = MemoryRequest::WaitStates { addr: 0x1000_0000, control: 1 };
    let fault = ComponentFault::BadDataAddress { addr: 0x1000_0000 };
    assert_eq!(mem.request(request), Err(fault));
}
