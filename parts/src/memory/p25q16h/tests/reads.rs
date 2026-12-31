//! Tests of the reads, the IDs, deep power-down and reset.

use super::*;

/// Sections 10.10 to 10.16: READ, FAST_READ, DREAD, 2READ, QREAD and 4READ,
/// with one dummy byte where figure 10-1 has it, or the mode bits and four
/// dummy clocks. SPI modes 0 and 3 both work (section 8).
#[test]
fn the_reads_give_the_memory_on_one_two_and_four_lines() {
    let (data, _) = acted(|wide| async move {
        wide.quad_enable().await;
        let Wide { controller, .. } = wide;
        let mut data = vec![
            controller.ask(&[0x03, 0, 0, 0xFF], 3).await,
            controller.ask(&[0x0B, 0, 0, 0xFF, 0], 3).await,
        ];
        for (code, is_wide) in [(0x3B, false), (0xBB, false), (0x6B, true), (0xEB, true)] {
            controller.select().await;
            controller.send(&[code]).await;
            match code {
                0xBB => wide.dual_send(&[0, 0, 0xFF, 0]).await,
                0xEB => wide.quad_send(&[0, 0, 0xFF, 0]).await,
                _ => controller.send(&[0, 0, 0xFF]).await,
            }
            for _ in 0..[8, 0, 8, 4][data.len() - 2] {
                wide.quad_clock(None).await;
            }
            let mut bytes = vec![];
            for _ in 0..3 {
                bytes.push(if is_wide {
                    wide.quad_receive().await
                } else {
                    wide.dual_receive().await
                });
            }
            wide.released().await;
            data.push(bytes);
        }
        data
    });
    assert_eq!(data, vec![image(0xFF, 3); 6]);
}

/// Section 10.15: "A Quad Enable (QE) bit of status Register must be set to "1"
/// before". Nothing says what the chip does without it.
#[test]
fn an_instruction_on_four_lines_without_quad_enable_is_undefined() {
    let what = "what a P25Q16H does with an instruction on four data lines while Quad Enable is 0";
    for code in [0x6B, 0xEB, 0x32, 0x77, 0x94] {
        let fault = faulted(move |wide| async move { wide.tell(&[code]).await });
        assert_eq!(fault, ComponentFault::Undefined { what }, "{code:#x}");
    }
}

/// Section 10.10: "The address counter rolls over to 0 when the highest address
/// has been reached."
#[test]
fn a_read_goes_on_at_address_0_after_the_last() {
    let (data, _) =
        acted(|wide| async move { wide.controller.ask(&[0x03, 0x1F, 0xFF, 0xFF], 3).await });
    assert_eq!(data, [Some(0xFF), Some(image_byte(0)), Some(image_byte(1))]);
}

/// The datasheet does not say what A23 to A21 do.
#[test]
fn nobody_knows_what_is_read_from_an_address_beyond_the_memory() {
    let (level, _) = acted(|wide| async move {
        wide.controller.select().await;
        wide.controller.send(&[0x03, 0x20, 0, 0]).await;
        wide.controller.clock(false).await
    });
    assert_eq!(level, Level::Unknown);
}

impl Wide {
    /// A read of a byte with its address and `mode` on two or four lines, after
    /// `code` if there is one.
    async fn mode_read(self, code: Option<u8>, address: u8, mode: u8, four: bool) -> Option<u8> {
        self.controller.select().await;
        if let Some(code) = code {
            self.controller.send(&[code]).await;
        }
        let byte = if four {
            let (_, data) = self.quad_read(address.into(), mode, 1).await;
            data[0]
        } else {
            self.dual_send(&[0, 0, address, mode]).await;
            self.dual_receive().await
        };
        self.freed().await;
        byte
    }
}

/// Sections 10.14 and 10.17: with M5 and M4 at 1 and 0 "the next" read of the
/// same kind "does not require the" code, until they are not.
#[test]
fn a_read_with_m5_and_m4_at_1_and_0_has_the_next_come_without_its_code() {
    for (code, four) in [(0xBB, false), (0xEB, true)] {
        for (goes_on, ends) in [(0x20, 0x00), (0xA5, 0xF0), (0xEF, 0x1F), (0x20, 0x30)] {
            let (seen, _) = acted(move |wide| async move {
                wide.quad_enable().await;
                [
                    wide.mode_read(Some(code), 0x10, goes_on, four).await,
                    wide.mode_read(None, 0x20, goes_on, four).await,
                    wide.mode_read(None, 0x30, ends, four).await,
                    wide.byte(&[0x9F]).await,
                ]
            });
            let read = [0x10, 0x20, 0x30].map(|address| Some(image_byte(address)));
            assert_eq!(seen, [read[0], read[1], read[2], Some(0x85)], "{code:#x} {goes_on:#x}");
        }
    }
}

/// Figure 10-1: FFh is the "Release from read enhanced", which the controller
/// sends on SI, with the other lines high here.
#[test]
fn ffh_ends_a_continuous_read() {
    for (code, four) in [(0xBB, false), (0xEB, true)] {
        let (seen, _) = acted(move |wide| async move {
            wide.quad_enable().await;
            wide.mode_read(Some(code), 0x10, 0xA0, four).await;
            wide.controller.cx.drive(wide.io[1], Drive::High);
            wide.tell(&[0xFF]).await;
            wide.controller.cx.drive(wide.io[1], Drive::HighZ);
            wide.byte(&[0x9F]).await
        });
        assert_eq!(seen, Some(0x85), "{code:#x}");
    }
}

/// Nothing says which mode the chip is in after it.
#[test]
fn a_continuous_read_that_ends_before_its_mode_bits_is_undefined() {
    let what = "which mode a P25Q16H in continuous read is in after CS# rises before the mode bits";
    for (code, four) in [(0xBB, false), (0xEB, true)] {
        let fault = faulted(move |wide| async move {
            wide.quad_enable().await;
            wide.mode_read(Some(code), 0x10, 0x20, four).await;
            wide.controller.select().await;
            wide.quad_send(&[0, 0]).await;
            wide.controller.deselect().await;
        });
        assert_eq!(fault, ComponentFault::Undefined { what });
    }
}

/// Section 10.18: W6 and W5 give a section of 8, 16, 32 or 64 bytes, in which
/// 4READ wraps, until W4 is 1. The other reads do not wrap.
#[test]
fn a_burst_wraps_in_its_section() {
    for (bits, length) in [(0x00, 8), (0x20, 16), (0x40, 32), (0x60, 64)] {
        let (data, _) = acted(move |wide| async move {
            wide.quad_enable().await;
            let mut data = vec![];
            for bits in [bits, 0x10] {
                wide.controller.select().await;
                wide.controller.send(&[0x77]).await;
                wide.quad_send(&[0, 0, 0, bits]).await;
                wide.freed().await;
                data.push(wide.quad_read_whole(0x145, length + 1).await);
                data.push(wide.controller.ask(&[0x03, 0, 1, 0x45], length + 1).await);
            }
            data
        });
        let start = 0x145 & !(length - 1);
        let wrapped = (0..=length).map(|n| Some(image_byte(start + (0x145 - start + n) % length)));
        assert_eq!(data[0], wrapped.collect::<Vec<_>>(), "{length}");
        assert_eq!(data[1..], vec![image(0x145, length + 1); 3]);
    }
}

/// Section 10.35: 85h, 60h and 15h for RDID, and nothing about what follows.
#[test]
fn read_identification_names_puya_and_the_part() {
    let (seen, _) = acted(|wide| async move {
        wide.controller.select().await;
        wide.controller.send(&[0x9F]).await;
        let mut id = vec![];
        for _ in 0..3 {
            id.push(wide.controller.receive().await);
        }
        (id, wide.controller.clock(false).await)
    });
    assert_eq!(seen, ([0x85, 0x60, 0x15].map(Some).to_vec(), Level::Unknown));
}

/// Sections 10.31 to 10.35: the device ID is 14h. The "address byte" chooses
/// which ID comes first, and they alternate. RES repeats its ID.
#[test]
fn the_other_ids_name_puya_and_the_device_in_either_order() {
    let (seen, _) = acted(|wide| async move {
        wide.quad_enable().await;
        let Wide { controller, .. } = wide;
        let mut seen = vec![controller.ask(&[0xAB, 0, 0, 0], 4).await];
        for address in [0, 1] {
            seen.push(controller.ask(&[0x90, 0, 0, address], 4).await);
            controller.select().await;
            controller.send(&[0x92]).await;
            wide.dual_send(&[0, 0, address, 0]).await;
            let mut ids = vec![];
            for _ in 0..4 {
                ids.push(wide.dual_receive().await);
            }
            wide.freed().await;
            seen.push(ids);
            controller.select().await;
            controller.send(&[0x94]).await;
            let (_, ids) = wide.quad_read(address.into(), 0, 4).await;
            wide.freed().await;
            seen.push(ids);
        }
        seen
    });
    let first = [0x85, 0x14, 0x85, 0x14].map(Some).to_vec();
    let second = [0x14, 0x85, 0x14, 0x85].map(Some).to_vec();
    assert_eq!(seen[0], [Some(0x14); 4]);
    assert_eq!(seen[1..4], vec![first; 3]);
    assert_eq!(seen[4..], vec![second; 3]);
}

/// Sections 10.32 and 10.33 have addresses 0 and 1, and no continuous read.
#[test]
fn an_id_that_the_datasheet_leaves_open_is_undefined() {
    let what = "the IDs of a P25Q16H at another address than 0 and 1";
    assert_eq!(faulted_by(&[&[0x90, 0, 0, 2]]), ComponentFault::Undefined { what });
    let fault = faulted(|wide| async move {
        wide.mode_read(Some(0x92), 0, 0x20, false).await;
    });
    let what = "what a P25Q16H does with M5 and M4 at 1 and 0 in an instruction that has no \
                continuous read";
    assert_eq!(fault, ComponentFault::Undefined { what });
}

/// Section 10.41: four dummy bytes, and "128bit Unique ID Out", here the one
/// that the test gives as the parameter `UID`.
#[test]
fn read_unique_id_shifts_out_the_128_bit_id_it_is_given() {
    let id = "0102030405060708090A0B0C0D0E0F10";
    let parameters = Parameters::new(P25Q16H.parameters(&P25Q16H.columns[0]))
        .params(Param::Maximum)
        .param("UID", id)
        .unwrap();
    let mut bench = Bench::with(&P25Q16H, 3.3, None, &parameters);
    let [cs, clk, di, r#do] = ["CS", "SCLK", "SI", "SO"].map(|name| bench.pin(name));
    bench.set(&["WP", "HOLD"], true);
    let pins = spi::Pins { cs, clk, di, r#do };
    let controller = Controller::on(&mut bench.sim.build(bench.component), pins);
    let task = bench
        .sim
        .build(bench.component)
        .spawn(move |_| async move { controller.ask(&[0x4B, 0, 0, 0, 0], 16).await });
    assert_eq!(bench.finish(&task), (1..=16).map(Some).collect::<Vec<_>>());
}

/// Section 10.42 and figure 10-44: the signature is "SFDP", and the headers say
/// where the two tables are and how long. The first word of JEDEC's table has
/// the erase of 4 Kbyte, and its second the density, 16 Mbit less one. Puya's
/// ends with CBFCH and FFFFH. What is between them is not given.
#[test]
fn read_sfdp_gives_the_parameter_tables() {
    let (seen, _) = acted(|wide| async move {
        let read = async |at, count| wide.controller.ask(&[0x5A, 0, 0, at, 0], count).await;
        let mut seen = vec![];
        for (at, count) in [(0x00, 4), (0x08, 8), (0x10, 8), (0x30, 8), (0x4C, 8), (0x64, 8)] {
            seen.push(read(at, count).await);
        }
        wide.controller.select().await;
        wide.controller.send(&[0x5A, 0, 0, 0x18, 0]).await;
        assert_eq!(wide.controller.clock(false).await, Level::Unknown);
        seen
    });
    let expected: [&[u8]; 6] = [
        b"SFDP",
        &[0x00, 0x00, 0x01, 0x09, 0x30, 0x00, 0x00, 0xFF],
        &[0x85, 0x00, 0x01, 0x03, 0x60, 0x00, 0x00, 0xFF],
        &[0xE5, 0x20, 0xF1, 0xFF, 0xFF, 0xFF, 0xFF, 0x00],
        &[0x0C, 0x20, 0x0F, 0x52, 0x10, 0xD8, 0x08, 0x81],
        &[0x9E, 0xF9, 0x77, 0x64, 0xFC, 0xCB, 0xFF, 0xFF],
    ];
    for (seen, expected) in seen.iter().zip(expected) {
        assert_eq!(*seen, expected.iter().copied().map(Some).collect::<Vec<_>>());
    }
}

/// Section 10.30: "Once the DP instruction is set, all instruction will be
/// ignored except" RDP and RES. Section 10.31: the CS# of the first "must go
/// high exactly at the byte boundary", and the second is ended "after the ID
/// been read out at least once".
#[test]
fn deep_power_down_ignores_all_but_its_release() {
    let releases: [(&[u8], usize, bool); 4] = [
        (&[0xAB], 0, true),
        (&[0xAB, 0, 0, 0], 1, true),
        (&[0xAB, 0], 0, false),
        (&[0x66], 0, false),
    ];
    for (release, count, is_up) in releases {
        let (seen, _) = acted(move |wide| async move {
            let Controller { cx, .. } = wide.controller;
            wide.tell(&[0xB9]).await;
            cx.delay(Time::from_us(3)).await;
            let down = [wide.byte(&[0x05]).await, wide.byte(&[0x9F]).await];
            wide.controller.ask(release, count).await;
            cx.delay(Time::from_us(8)).await;
            (down, wide.byte(&[0x9F]).await)
        });
        assert_eq!(seen, ([None; 2], is_up.then_some(0x85)), "{release:x?}");
    }
}

/// Section 10.40: "All the volatile bits and settings will be cleared then",
/// and Reset needs Reset Enable right before it. Section 10.39: NOP ends that
/// too.
#[test]
fn a_reset_needs_its_enable_and_ends_the_volatile_settings() {
    let resets: [(&[u8], bool); 4] = [
        (&[0x99], false),
        (&[0x66, 0x9F, 0x99], false),
        (&[0x66, 0x00, 0x99], false),
        (&[0x66, 0x99], true),
    ];
    for (codes, is_reset) in resets {
        let (seen, _) = acted(move |wide| async move {
            wide.tell(&[0x50]).await;
            wide.tell(&[0x01, 0x04, QE]).await;
            wide.controller.select().await;
            wide.controller.send(&[0x77]).await;
            wide.quad_send(&[0; 4]).await;
            wide.freed().await;
            wide.tell(&[0x06]).await;
            for &code in codes {
                wide.tell(&[code]).await;
            }
            wide.controller.cx.delay(Time::from_us(30)).await;
            let status = [wide.byte(&[0x05]).await, wide.byte(&[0x35]).await];
            wide.quad_enable().await;
            (status, wide.quad_read_whole(0x147, 2).await)
        });
        let expected = if is_reset {
            ([Some(0), Some(0)], image(0x147, 2))
        } else {
            ([Some(0x06), Some(QE)], vec![Some(image_byte(0x147)), Some(image_byte(0x140))])
        };
        assert_eq!(seen, expected, "{codes:x?}");
    }
}
