//! Tests of the programs, the erases and what protects the memory from them.

use super::super::super::serial_nor::is_block_protected;
use super::*;

/// Section 10.2 and 10.3: 06h sets WEL and 04h resets it. Section 8: "the CS#
/// must go high exactly at the byte boundary; otherwise, the instruction will
/// be rejected".
#[test]
fn write_enable_sets_wel_and_write_disable_clears_it() {
    let (statuses, _) = acted(|wide| async move {
        let mut statuses = vec![wide.status().await];
        for (code, clocks) in [(0x06, 7), (0x06, 9), (0x06, 8), (0x04, 7), (0x04, 8)] {
            wide.clocked(&[code, 0], clocks).await;
            statuses.push(wide.status().await);
        }
        statuses
    });
    assert_eq!(statuses, [0, 0, 0, WEL, WEL, 0]);
}

/// Section 10.24: a program needs WEL, sets WIP for tPP, at most 3 ms (table
/// 5-4), and resets WEL after it. Section 8: "to access the memory array is
/// neglected" until then. The program clears bits and sets none.
#[test]
fn a_page_program_takes_tpp_and_needs_wel() {
    let (seen, memory) = acted(|wide| async move {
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
        wide.written(&[0x02, 0x00, 0x10, 0x04, 0x30]).await;
        (without, busy, took)
    });
    let (without, busy, took) = seen;
    assert_eq!((without, busy), (Some(0xFF), (WIP | WEL, None)));
    let longest = Time::from_ms(3);
    assert!(took >= longest && took < longest + Time::from_us(4), "{took:?}");
    assert!(memory == changed(|memory| memory[0x1004..0x1006].copy_from_slice(&[0x10, 0x34])));
}

/// Section 10.24: data "beyond the end of the current page are programmed from
/// the start address of the same page", and of more than 256 bytes the last 256
/// count. Section 10.6: with DP at 1 "the page size is 512bytes", also for the
/// page erase.
#[test]
fn a_page_program_wraps_in_its_page_of_256_or_512_bytes() {
    let long: Vec<u8> = (0..258).map(|n| (n % 251) as u8).collect();
    let bytes = [&[0x02, 0x00, 0x30, 0x00][..], &long].concat();
    let (_, memory) = acted(|wide| async move {
        wide.written(&[0x02, 0x00, 0x20, 0xFE, 1, 2, 3]).await;
        wide.written(&bytes).await;
        wide.written(&[0x31, 0x80]).await;
        wide.written(&[0x02, 0x00, 0x40, 0xFE, 1, 2, 3]).await;
        wide.written(&[0x02, 0x00, 0x51, 0xFF, 4, 5]).await;
        wide.written(&[0x81, 0x00, 0x01, 0x55]).await;
    });
    let expected = changed(|memory| {
        memory[0x20FE..0x2100].copy_from_slice(&[1, 2]);
        memory[0x2000] = 3;
        memory[0x3000..0x3100].copy_from_slice(&long[..256]);
        memory[0x3000..0x3002].copy_from_slice(&long[256..]);
        memory[0x40FE..0x4101].copy_from_slice(&[1, 2, 3]);
        (memory[0x51FF], memory[0x5000]) = (4, 5);
        memory[0..0x200].fill(0xFF);
    });
    assert!(memory == expected);
}

/// Sections 10.25 and 10.26: DPP takes its data on SIO0 and SIO1, and QPP on
/// four lines.
#[test]
fn a_program_takes_its_data_on_two_or_four_lines() {
    let (_, memory) = acted(|wide| async move {
        wide.quad_enable().await;
        for (code, address, half) in
            [(0xA2, 0x20, false), (0xA2, 0x30, true), (0x32, 0x40, false), (0x32, 0x50, true)]
        {
            wide.tell(&[0x06]).await;
            wide.controller.select().await;
            wide.controller.send(&[code, 0x00, address, 0xFF]).await;
            if code == 0xA2 {
                wide.dual_send(&[0x12, 0x34]).await;
            } else {
                wide.quad_send(&[0x12, 0x34]).await;
            }
            if half {
                wide.quad_clock(Some(0)).await;
            }
            wide.freed().await;
            wide.ready().await;
        }
    });
    let expected = changed(|memory| {
        (memory[0x20FF], memory[0x2000]) = (0x12, 0x34);
        (memory[0x40FF], memory[0x4000]) = (0x12, 0x34);
    });
    assert!(memory == expected);
}

/// Sections 10.19 to 10.23: the erases set a page, a sector, a block of 32 or
/// 64 Kbyte or all of the memory to FFh, each in at most 20 ms (table 5-4).
#[test]
fn the_erases_set_their_part_of_the_memory_to_ffh() {
    for (code, address, erased) in [
        (0x81, 0x01_2345, 0x01_2300..0x01_2400),
        (0x20, 0x01_2345, 0x01_2000..0x01_3000),
        (0x52, 0x01_2345, 0x01_0000..0x01_8000),
        (0xD8, 0x01_F345, 0x01_0000..0x02_0000),
        (0xC7, 0, 0..SIZE),
        (0x60, 0, 0..SIZE),
    ] {
        let programmed = [
            0x00_0400, 0x00_FF00, 0x01_22FF, 0x01_2345, 0x01_2400, 0x01_3000, 0x01_8000, 0x02_0000,
        ];
        let (busy, memory) = acted(move |wide| async move {
            for address in programmed {
                let [_, high, middle, low] = u32::to_be_bytes(address);
                wide.written(&[0x02, high, middle, low, 0]).await;
            }
            let [_, high, middle, low] = u32::to_be_bytes(address);
            let bytes = [code, high, middle, low];
            wide.write(if matches!(code, 0xC7 | 0x60) { &bytes[..1] } else { &bytes }).await;
            // The deselect after the instruction has taken HALF of it.
            wide.controller.cx.delay(Time::from_ms(20) - Time::from_us(3)).await;
            let before = wide.status().await;
            wide.controller.cx.delay(Time::from_us(3)).await;
            [before, wide.status().await]
        });
        assert_eq!(busy, [WIP | WEL, 0], "{code:#x}");
        let expected = changed(|memory| {
            programmed.iter().for_each(|&address| memory[address as usize] = 0);
            memory[erased].fill(0xFF);
        });
        assert!(memory == expected, "{code:#x}");
    }
}

/// Section 8: "the CS# must go high exactly at the byte boundary". WEL stays
/// set.
#[test]
fn a_write_that_ends_within_a_byte_is_ignored() {
    let (statuses, memory) = acted(|wide| async move {
        wide.tell(&[0x06]).await;
        let mut statuses = vec![];
        for (bytes, clocks) in [
            (&[0x02, 0, 0, 0, 0, 0][..], 41),
            (&[0x81, 0, 0, 0, 0], 33),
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
    assert_eq!(statuses, [WEL; 6]);
    assert!(memory == changed(|_| {}));
}

/// Table 6-1: BP4 to BP0, and the first and the last address protected with CMP
/// at 0. With CMP at 1 it is the others.
#[test]
fn the_block_protect_bits_protect_what_the_table_has() {
    let last = SIZE - 1;
    let mut rows = vec![];
    for high in 0..4 {
        rows.push((high << 3, None));
        rows.extend([6, 7].map(|low| (high << 3 | low, Some((0, last)))));
    }
    for (low, first, end) in [
        (1, 0x1F_0000, 0x00_FFFF),
        (2, 0x1E_0000, 0x01_FFFF),
        (3, 0x1C_0000, 0x03_FFFF),
        (4, 0x18_0000, 0x07_FFFF),
        (5, 0x10_0000, 0x0F_FFFF),
    ] {
        rows.extend([(low, Some((first, last))), (0b01 << 3 | low, Some((0, end)))]);
    }
    for (low, first, end) in [
        (1, 0x1F_F000, 0x00_0FFF),
        (2, 0x1F_E000, 0x00_1FFF),
        (3, 0x1F_C000, 0x00_3FFF),
        (4, 0x1F_8000, 0x00_7FFF),
        (5, 0x1F_8000, 0x00_7FFF),
    ] {
        rows.extend([(0b10 << 3 | low, Some((first, last))), (0b11 << 3 | low, Some((0, end)))]);
    }
    assert_eq!(rows.len(), 32);
    for (bits, protected) in rows {
        let ends = protected.map_or(vec![], |(first, last): (usize, usize)| {
            vec![first.wrapping_sub(1), first, last, last + 1]
        });
        for at in ends.into_iter().chain([0, 0x0F_0000, last]).filter(|&at| at < SIZE) {
            let is_in = protected.is_some_and(|(first, last)| (first..=last).contains(&at));
            for (cmp, expected) in [(0, is_in), (CMP, !is_in)] {
                let found = is_block_protected(&(at..at + 1), [bits << 2, cmp], SIZE);
                assert_eq!(found, expected, "{bits:05b} {cmp:#x} at {at:#x}");
            }
        }
    }
}

/// Note 2 of table 6-1: a command for "a memory that contains protected data
/// portion" is "ignored". Section 10.21, of 52h alone: "the WEL bit still be
/// reset".
#[test]
fn an_erase_that_reaches_protected_memory_is_ignored() {
    // BP4, BP3 and BP0: the lowest sector.
    let (statuses, memory) = acted(|wide| async move {
        wide.written(&[0x01, 0b11001 << 2]).await;
        let mut statuses = vec![];
        for write in [
            &[0x81, 0, 0x0F, 0][..],
            &[0x20, 0, 0, 0],
            &[0xD8, 0, 0, 0],
            &[0xC7],
            &[0x02, 0x00, 0x0F, 0xFF, 0],
            &[0x52, 0, 0x7F, 0],
        ] {
            wide.write(write).await;
            statuses.push(wide.status().await & (WIP | WEL));
        }
        wide.written(&[0x02, 0x00, 0x10, 0x00, 0]).await;
        statuses
    });
    assert_eq!(statuses, [WEL, WEL, WEL, WEL, WEL, 0]);
    assert!(memory == changed(|memory| memory[0x1000] = 0));
}

/// What the datasheet does not describe stops the run: a program or an erase of
/// addresses that the memory does not have, a program without data, and a reset
/// during a write, after which data "could be damaged or lost" (section 10.40).
#[test]
fn a_write_that_the_datasheet_leaves_open_is_undefined() {
    let beyond = "a program or an erase of a P25Q16H beyond its memory";
    let cases: [(&[&[u8]], _); 4] = [
        (&[&[0x06], &[0x02, 0x20, 0, 0, 0]], beyond),
        (&[&[0x06], &[0x20, 0x20, 0, 0]], beyond),
        (&[&[0x06], &[0x02, 0, 0x10, 0]], "a program of a P25Q16H without data"),
        (
            &[&[0x06], &[0x02, 0, 0x10, 0, 0], &[0x66], &[0x99]],
            "a reset (99h) of a P25Q16H that is busy",
        ),
    ];
    for (instructions, what) in cases {
        let fault = faulted_by(instructions);
        assert_eq!(fault, ComponentFault::Undefined { what }, "{instructions:x?}");
    }
}

/// Section 10.36: Suspend "interrupts a Page Program, Sector Erase, or Block
/// Erase operation". Without one there is nothing to suspend or resume.
#[test]
fn a_suspend_has_no_model_where_there_is_something_to_suspend() {
    let what = "the P25Q16H's Program/Erase Suspend (75h, B0h)";
    let suspended: [&[&[u8]]; 2] =
        [&[&[0x06], &[0x02, 0, 0x10, 0, 0], &[0x75]], &[&[0x06], &[0x20, 0, 0x10, 0], &[0xB0]]];
    for instructions in suspended {
        assert_eq!(faulted_by(instructions), ComponentFault::Unmodelled { what });
    }
    let (status, _) = acted(|wide| async move {
        for code in [0x75, 0xB0, 0x7A, 0x30, 0x06, 0xC7, 0x75] {
            wide.tell(&[code]).await;
        }
        wide.status().await
    });
    assert_eq!(status, WIP | WEL);
}

/// The datasheet does not say what a write does that a loss of power cuts
/// short. One that is over keeps its data.
#[test]
fn a_loss_of_power_during_a_write_stops_the_run_when_it_returns() {
    for (ms, is_cut) in [(2, true), (4, false)] {
        let mut bench = Bench::at(&P25Q16H, 3.3, None);
        let [cs, clk, di, r#do] = ["CS", "SCLK", "SI", "SO"].map(|name| bench.pin(name));
        bench.set(&["WP", "HOLD"], true);
        let pins = spi::Pins { cs, clk, di, r#do };
        let controller = Controller::on(&mut bench.sim.build(bench.component), pins);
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
