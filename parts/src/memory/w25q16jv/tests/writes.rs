//! Tests of the programs, the erases and what protects the memory from them.

use super::super::protection::{Locks, is_protected};
use super::*;

/// BUSY and WEL in Status Register-1, page 11.
const BUSY: u8 = 0b01;
const WEL: u8 = 0b10;

/// The result of `act`, which uses the bus of a `part` on [`wide_bench`]'s
/// board, and what the memory holds then.
pub fn acted<T, F>(part: Part, act: impl FnOnce(Wide) -> F) -> (T, Vec<u8>)
where
    T: Send + 'static,
    F: Future<Output = T> + Send + 'static,
{
    let (mut sim, flash, task) = begun(part, act);
    assert_eq!(sim.run_until(Time::from_ms(60_000)), Ok(Stop::Deadline));
    (sim.result_take(&task).expect("the bench is done"), flash.memory(&mut sim))
}

/// What the run stops with, as `act` uses the bus.
pub fn faulted<F>(part: Part, act: impl FnOnce(Wide) -> F) -> ComponentFault
where
    F: Future<Output = ()> + Send + 'static,
{
    let (mut sim, ..) = begun(part, act);
    of_u1(sim.run_until(Time::from_ms(60_000)).expect_err("the run stops with a fault"))
}

fn begun<T, F>(part: Part, act: impl FnOnce(Wide) -> F) -> (Sim, Flash, Task<T>)
where
    T: Send + 'static,
    F: Future<Output = T> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (wide, flash) = flash_bench(&mut sim, part, rails);
    let act = act(wide);
    let task = sim.build(wide.bench).spawn(move |_| act);
    (sim, flash, task)
}

impl Wide {
    /// One instruction without an answer.
    pub async fn tell(self, bytes: &[u8]) {
        self.controller.ask(bytes, 0).await;
    }

    /// `bytes` after a Write Enable (06h).
    pub async fn write(self, bytes: &[u8]) {
        self.tell(&[0x06]).await;
        self.tell(bytes).await;
    }

    /// `bytes` after a Write Enable (06h), and until the chip is no longer
    /// busy.
    pub async fn written(self, bytes: &[u8]) {
        self.write(bytes).await;
        self.ready().await;
    }

    /// Wait until BUSY is clear.
    pub async fn ready(self) {
        while self.status().await & BUSY != 0 {
            self.controller.cx.delay(Time::from_ms(1)).await;
        }
    }

    /// One byte that the chip answers `bytes` with.
    pub async fn byte(self, bytes: &[u8]) -> Option<u8> {
        self.controller.ask(bytes, 1).await[0]
    }

    /// Status Register-1.
    pub async fn status(self) -> u8 {
        self.byte(&[0x05]).await.expect("it is always read")
    }

    /// `clocks` clocks with the bits of `bytes` on DI, in one instruction.
    async fn clocked(self, bytes: &[u8], clocks: usize) {
        self.controller.select().await;
        for clock in 0..clocks {
            self.controller.clock(bytes[clock / 8] >> (7 - clock % 8) & 1 != 0).await;
        }
        self.controller.deselect().await;
    }
}

/// The image of the benches with `change` applied.
fn changed(change: impl FnOnce(&mut [u8])) -> Vec<u8> {
    let mut memory: Vec<u8> = (0..1024).map(image_byte).collect();
    memory.resize(SIZE, 0xFF);
    change(&mut memory);
    memory
}

/// Page 22: Write Enable "sets the Write Enable Latch (WEL) bit in the Status
/// Register to a 1". Page 23: Write Disable "resets" it "to a 0". Page 19: an
/// instruction that writes "must complete on a byte boundary".
#[test]
fn write_enable_sets_wel_and_write_disable_clears_it() {
    let (statuses, _) = acted(Part::Iq, |wide| async move {
        let mut statuses = vec![wide.status().await];
        for (code, clocks) in [(0x06, 7), (0x06, 9), (0x06, 8), (0x04, 7), (0x04, 8)] {
            wide.clocked(&[code, 0], clocks).await;
            statuses.push(wide.status().await);
        }
        statuses
    });
    assert_eq!(statuses, [0, 0, 0, WEL, WEL, 0]);
}

/// Page 33: "one byte to 256 bytes (a page) of data to be programmed", which
/// needs WEL, sets BUSY for tPP, at most 3 ms (page 62), and clears WEL after
/// it. Page 11: "During this time the device will ignore further instructions
/// except for the Read Status Register".
#[test]
fn a_page_program_takes_tpp_and_needs_wel() {
    let (seen, memory) = acted(Part::Iq, |wide| async move {
        let cx = wide.controller.cx;
        let program = [0x02, 0x00, 0x10, 0x04, 0x12, 0x34];
        wide.tell(&program).await;
        let without = wide.byte(&[0x03, 0x00, 0x10, 0x04]).await;
        wide.write(&program).await;
        let began = cx.now() - HALF;
        let busy = (wide.status().await, wide.byte(&[0x03, 0x00, 0x10, 0x04]).await);
        wide.write(&[0x02, 0x00, 0x10, 0x04, 0x00]).await;
        wide.controller.select().await;
        wide.controller.send(&[0x05]).await;
        while wide.controller.receive().await != Some(0) {}
        let took = cx.now() - began;
        wide.controller.deselect().await;
        (without, busy, took, wide.controller.ask(&[0x03, 0x00, 0x10, 0x03], 4).await)
    });
    let (without, busy, took, after) = seen;
    assert_eq!(without, Some(0xFF));
    assert_eq!(busy, (BUSY | WEL, None));
    let longest = Time::from_ms(3);
    assert!(took >= longest && took < longest + Time::from_us(4), "{took:?}");
    assert_eq!(after, [Some(0xFF), Some(0x12), Some(0x34), Some(0xFF)]);
    assert!(memory == changed(|memory| memory[0x1004..0x1006].copy_from_slice(&[0x12, 0x34])));
}

/// Page 33: "the addressing will wrap to the beginning of the page", and of
/// more than 256 bytes the last ones count.
#[test]
fn a_page_program_wraps_in_its_page() {
    let (_, memory) = acted(Part::Iq, |wide| async move {
        wide.written(&[0x02, 0x00, 0x20, 0xFE, 1, 2, 3]).await;
        let mut long = vec![0x02, 0x00, 0x30, 0x00];
        long.extend((0..=255).chain([0xA0, 0xA1]));
        wide.written(&long).await;
    });
    let expected = changed(|memory| {
        memory[0x20FE..0x2100].copy_from_slice(&[1, 2]);
        memory[0x2000] = 3;
        for (place, byte) in memory[0x3000..0x3100].iter_mut().enumerate() {
            *byte = place as u8;
        }
        memory[0x3000..0x3002].copy_from_slice(&[0xA0, 0xA1]);
    });
    assert!(memory == expected);
}

/// Page 33 programs "previously erased (FFh) memory locations", and page 35 has
/// an erase alone set bits to 1. So a program clears bits and sets none.
#[test]
fn a_program_only_clears_bits() {
    let (byte, _) = acted(Part::Iq, |wide| async move {
        wide.written(&[0x02, 0x00, 0x20, 0x00, 0b1100_1010]).await;
        wide.written(&[0x02, 0x00, 0x20, 0x00, 0b1010_1100]).await;
        wide.byte(&[0x03, 0x00, 0x20, 0x00]).await
    });
    assert_eq!(byte, Some(0b1000_1000));
}

/// Pages 33 and 35: "the /CS pin must be driven high after the eighth bit of
/// the last byte has been latched. If this is not done", the instruction "will
/// not be executed". WEL stays set.
#[test]
fn a_write_that_ends_within_a_byte_is_ignored() {
    let (statuses, memory) = acted(Part::Iq, |wide| async move {
        wide.tell(&[0x06]).await;
        let mut statuses = vec![];
        for (bytes, clocks) in [
            (&[0x02, 0, 0, 0, 0, 0][..], 41),
            (&[0x20, 0, 0, 0, 0], 33),
            (&[0x52, 0, 0, 0], 31),
            (&[0xD8, 0, 0, 0, 0], 40),
            (&[0xC7, 0], 9),
        ] {
            wide.clocked(bytes, clocks).await;
            statuses.push(wide.status().await);
        }
        statuses
    });
    assert_eq!(statuses, [WEL; 5]);
    assert!(memory == changed(|_| {}));
}

/// Pages 35 to 38: the erases set a sector, a block of 32 or 64 Kbyte or all of
/// the memory to FFh. Page 62: tSE, tBE1, tBE2 and tCE.
#[test]
fn the_erases_set_their_part_of_the_memory_to_ffh() {
    for (code, address, erased, ms) in [
        (0x20, 0x01_2345, 0x01_2000..0x01_3000, 400),
        (0x52, 0x01_2345, 0x01_0000..0x01_8000, 1_600),
        (0xD8, 0x01_F345, 0x01_0000..0x02_0000, 2_000),
        (0xC7, 0, 0..SIZE, 25_000),
        (0x60, 0, 0..SIZE, 25_000),
    ] {
        let programmed = [0x00_0400, 0x00_FF00, 0x01_2300, 0x01_3000, 0x01_8000, 0x02_0000];
        let (busy, memory) = acted(Part::Iq, move |wide| async move {
            for address in programmed {
                let [_, high, middle, low] = u32::to_be_bytes(address);
                wide.written(&[0x02, high, middle, low, 0]).await;
            }
            let [_, high, middle, low] = u32::to_be_bytes(address);
            let bytes = [code, high, middle, low];
            wide.write(if ms == 25_000 { &bytes[..1] } else { &bytes }).await;
            // The deselect after the instruction has taken HALF of it.
            wide.controller.cx.delay(Time::from_ms(ms) - Time::from_us(3)).await;
            let before = wide.status().await;
            wide.controller.cx.delay(Time::from_us(3)).await;
            [before, wide.status().await]
        });
        assert_eq!(busy, [BUSY | WEL, 0], "{code:#x}");
        let expected = changed(|memory| {
            programmed.iter().for_each(|&address| memory[address as usize] = 0);
            memory[erased].fill(0xFF);
        });
        assert!(memory == expected, "{code:#x}");
    }
}

/// The tables on pages 16 and 17: SEC, TB and BP2 to BP0, and the first and the
/// last address protected with CMP at 0. With CMP at 1 it is the others.
#[test]
fn the_block_protect_bits_protect_what_the_tables_have() {
    let is_protected = |at: usize, [sec, tb, bp, cmp]: [u8; 4]| {
        let status = [sec << 6 | tb << 5 | bp << 2, cmp << 6, 0];
        is_protected(at..at + 1, status, Locks::ALL)
    };
    let mut rows = vec![];
    for sec in [0, 1] {
        for tb in [0, 1] {
            rows.push((sec, tb, 0, None));
            rows.extend([6, 7].map(|bp| (sec, tb, bp, Some((0, 0x1F_FFFF)))));
        }
    }
    for (bp, top, bottom) in [
        (1, 0x1F_0000, 0x00_FFFF),
        (2, 0x1E_0000, 0x01_FFFF),
        (3, 0x1C_0000, 0x03_FFFF),
        (4, 0x18_0000, 0x07_FFFF),
        (5, 0x10_0000, 0x0F_FFFF),
    ] {
        rows.extend([(0, 0, bp, Some((top, 0x1F_FFFF))), (0, 1, bp, Some((0, bottom)))]);
    }
    for (bp, top, bottom) in [
        (1, 0x1F_F000, 0x00_0FFF),
        (2, 0x1F_E000, 0x00_1FFF),
        (3, 0x1F_C000, 0x00_3FFF),
        (4, 0x1F_8000, 0x00_7FFF),
        (5, 0x1F_8000, 0x00_7FFF),
    ] {
        rows.extend([(1, 0, bp, Some((top, 0x1F_FFFF))), (1, 1, bp, Some((0, bottom)))]);
    }
    assert_eq!(rows.len(), 32);
    for (sec, tb, bp, protected) in rows {
        let ends = protected.map_or(vec![], |(first, last): (usize, usize)| {
            [first.wrapping_sub(1), first, last, last + 1]
                .into_iter()
                .filter(|&at| at < SIZE)
                .collect()
        });
        for at in ends.into_iter().chain([0, 0x0F_0000, SIZE - 1]) {
            let is_in = protected.is_some_and(|(first, last)| (first..=last).contains(&at));
            for cmp in [0, 1] {
                let row = [sec, tb, bp, cmp];
                assert_eq!(is_protected(at, row), is_in != (cmp == 1), "{row:?} at {at:#x}");
            }
        }
    }
}

/// Note 3 on page 16: "If any Erase or Program command specifies a memory
/// region that contains protected data portion, this command will be ignored."
#[test]
fn an_erase_that_reaches_protected_memory_is_ignored() {
    // TB and BP0 with SEC: the lowest sector.
    let (_, memory) = acted(Part::Iq, |wide| async move {
        wide.written(&[0x02, 0x00, 0x10, 0x00, 0]).await;
        wide.written(&[0x01, 1 << 6 | 1 << 5 | 1 << 2]).await;
        for erase in [&[0x20, 0, 0, 0][..], &[0x52, 0, 0x7F, 0], &[0xD8, 0, 0, 0], &[0xC7]] {
            wide.write(erase).await;
            assert_eq!(wide.status().await & BUSY, 0);
        }
        wide.write(&[0x02, 0x00, 0x0F, 0xFF, 0]).await;
        assert_eq!(wide.status().await & (BUSY | WEL), WEL);
        wide.written(&[0x20, 0x00, 0x10, 0x00]).await;
    });
    assert!(memory == changed(|_| {}));
}

/// Page 18: with WPS at 1, one lock for each sector of the first and the last
/// block and for each block between them, "set to 1 by default". Pages 52 to
/// 55: the instructions that set and read them need WEL, but for the read.
#[test]
fn with_wps_the_individual_locks_protect_the_memory() {
    let (locks, memory) = acted(Part::Iq, |wide| async move {
        let mut locks = vec![];
        wide.written(&[0x11, 1 << 2]).await;
        wide.write(&[0x02, 0x01, 0x00, 0x00, 1]).await;
        wide.tell(&[0x04]).await;
        wide.tell(&[0x39, 0x01, 0x00, 0x00]).await;
        locks.push(wide.byte(&[0x3D, 0x01, 0x00, 0x00]).await);
        for unlocked in [[0x01, 0x23, 0x45], [0x00, 0x10, 0x00], [0x1F, 0xF0, 0x00]] {
            wide.write(&[0x39, unlocked[0], unlocked[1], unlocked[2]]).await;
        }
        for read in [
            [0x01, 0xFF, 0xFF],
            [0x02, 0x00, 0x00],
            [0x00, 0x1F, 0xFF],
            [0x00, 0x20, 0x00],
            [0x1F, 0xF0, 0x00],
            [0x1F, 0xE0, 0x00],
            [0x1E, 0xF0, 0x00],
        ] {
            locks.push(wide.byte(&[0x3D, read[0], read[1], read[2]]).await);
        }
        wide.written(&[0x02, 0x01, 0x00, 0x00, 2]).await;
        wide.write(&[0x36, 0x01, 0x00, 0x00]).await;
        wide.written(&[0x02, 0x01, 0x00, 0x00, 0]).await;
        wide.write(&[0x98]).await;
        locks.push(wide.byte(&[0x3D, 0x10, 0x00, 0x00]).await);
        wide.written(&[0x02, 0x10, 0x00, 0x00, 3]).await;
        wide.write(&[0x7E]).await;
        locks.push(wide.byte(&[0x3D, 0x10, 0x00, 0x00]).await);
        locks
    });
    assert_eq!(locks, [1, 0, 1, 0, 1, 0, 1, 1, 0, 1].map(Some));
    let expected = changed(|memory| (memory[0x01_0000], memory[0x10_0000]) = (2, 3));
    assert!(memory == expected);
}

/// Page 34: "All other functions of Quad Page Program are identical to standard
/// Page Program", with the data on "four pins".
#[test]
fn a_quad_page_program_takes_its_data_on_four_lines() {
    let (_, memory) = acted(Part::Iq, |wide| async move {
        for (address, half) in [(0x20, false), (0x30, true)] {
            wide.tell(&[0x06]).await;
            wide.controller.select().await;
            wide.controller.send(&[0x32, 0x00, address, 0xFF]).await;
            wide.quad_send(&[0x12, 0x34]).await;
            if half {
                wide.quad_clock(Some(0)).await;
            }
            wide.controller.cx.drive(wide.io[1], Drive::HighZ);
            wide.controller.deselect().await;
            wide.controller.cx.drive(wide.io[2], Drive::High);
            wide.controller.cx.drive(wide.io[3], Drive::High);
            wide.ready().await;
        }
    });
    assert!(memory == changed(|memory| (memory[0x20FF], memory[0x2000]) = (0x12, 0x34)));
}

/// Page 61: tSHSL2, "/CS Deselect Time (for Erase or Program or Write)", is
/// 50 ns, and tSHSL1 for the others 10 ns.
#[test]
fn a_short_deselect_after_a_write_is_a_finding() {
    let deselected = |enable, bytes: &'static [u8], high: Time| {
        let (mut sim, ..) = begun(Part::Iq, move |wide| async move {
            let Controller { cx, cs, .. } = wide.controller;
            wide.tell(&[enable]).await;
            wide.controller.select().await;
            wide.controller.send(bytes).await;
            cx.drive(cs, Drive::High);
            cx.delay(high).await;
            cx.drive(cs, Drive::Low);
            cx.delay(HALF).await;
        });
        sim.run_until(Time::from_ms(1)).map_err(of_u1).err()
    };
    // A program, and a volatile write of a status register.
    let writes: [(u8, &[u8]); 2] = [(0x06, &[0x02, 0, 0x10, 0, 0]), (0x50, &[0x01, 0])];
    for (enable, write) in writes {
        assert_eq!(deselected(enable, write, ns(50)), None);
        assert!(matches!(
            deselected(enable, write, ns(49)),
            Some(ComponentFault::Finding {
                kind: FindingKind::PulseDuration,
                by: "/CS high after a write",
                ..
            })
        ));
    }
    assert_eq!(deselected(0x06, &[0x05], ns(10)), None);
}

/// What the datasheet does not describe stops the run: a program or an erase of
/// addresses that the memory does not have, a program without the byte of
/// data that note 3 on page 21 requires, and a reset during a write, of which
/// page 56 says "Data corruption may happen".
#[test]
fn a_write_that_the_datasheet_leaves_open_is_undefined() {
    let after_enable = |bytes: &'static [u8]| {
        faulted(Part::Iq, move |wide| async move {
            wide.write(bytes).await;
            wide.tell(&[0x66]).await;
            wide.tell(&[0x99]).await;
        })
    };
    let beyond = "a program or an erase of a W25Q16JV beyond its memory";
    let cases: [(&[u8], _); 5] = [
        (&[0x02, 0x20, 0, 0, 0], beyond),
        (&[0x20, 0x20, 0, 0], beyond),
        (&[0x36, 0x20, 0, 0], "a lock of a W25Q16JV beyond its memory"),
        (&[0x02, 0, 0x10, 0], "a program of a W25Q16JV without data"),
        (&[0x02, 0, 0x10, 0, 0], "Reset Device (99h) of a W25Q16JV that is busy"),
    ];
    for (bytes, what) in cases {
        assert_eq!(after_enable(bytes), ComponentFault::Undefined { what }, "{bytes:x?}");
    }
}

/// Page 39: Suspend is accepted "while a Sector or Block Erase or a Page
/// Program operation is on-going", and ignored otherwise. Page 40: so is Resume
/// while SUS is 0.
#[test]
fn a_suspend_has_no_model_where_it_is_not_ignored() {
    let what = "the W25Q16JV's Erase / Program Suspend (75h)";
    let writes: [&[u8]; 2] = [&[0x02, 0, 0x10, 0, 0], &[0x20, 0, 0x10, 0]];
    for bytes in writes {
        let fault = faulted(Part::Iq, move |wide| async move {
            wide.write(bytes).await;
            wide.tell(&[0x75]).await;
        });
        assert_eq!(fault, ComponentFault::Unmodelled { what });
    }
    let (status, _) = acted(Part::Iq, |wide| async move {
        wide.tell(&[0x75]).await;
        wide.tell(&[0x7A]).await;
        wide.write(&[0xC7]).await;
        wide.tell(&[0x75]).await;
        wide.status().await
    });
    assert_eq!(status, BUSY | WEL);
}

/// The datasheet does not say what a write does that a loss of power cuts
/// short. One that is over keeps its data.
#[test]
fn a_loss_of_power_during_a_write_stops_the_run_when_it_returns() {
    for (ms, is_cut) in [(2, true), (4, false)] {
        let (mut bench, controller) = described(3.3);
        bench.sim.build(bench.component).spawn(move |_| async move {
            controller.ask(&[0x06], 0).await;
            controller.ask(&[0x02, 0, 0, 0, 0], 0).await;
        });
        bench.run(Time::from_ms(ms));
        bench.power(false);
        bench.sim.run_until(Time::from_ms(10)).unwrap();
        bench.power(true);
        let result = bench.sim.run_until(Time::from_ms(11));
        let what = "a write that a loss of power cut short";
        match result {
            Err(Fault::Component { fault, .. }) if is_cut => {
                assert_eq!(fault, ComponentFault::Unmodelled { what });
            }
            result => assert_eq!((result, is_cut), (Ok(Stop::Deadline), false)),
        }
    }
}
