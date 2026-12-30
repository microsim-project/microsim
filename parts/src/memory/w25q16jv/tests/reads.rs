//! Tests of the fast reads, the IDs, power-down and reset.

use super::writes::{acted, faulted};
use super::*;

impl Wide {
    /// One clock with two bits on IO1 and IO0, or none. What they show.
    async fn dual_clock(self, bits: Option<u8>) -> [Level; 2] {
        let Controller { cx, clk, half, .. } = self.controller;
        for (n, driver) in self.io[..2].iter().enumerate() {
            let drive = match bits {
                Some(bits) if bits >> n & 1 != 0 => Drive::High,
                Some(_) => Drive::Low,
                None => Drive::HighZ,
            };
            cx.drive(*driver, drive);
        }
        cx.delay(half).await;
        cx.drive(clk, Drive::High);
        let levels = [self.nets[0], self.nets[1]].map(|net| cx.level(net));
        cx.delay(half).await;
        cx.drive(clk, Drive::Low);
        levels
    }

    async fn dual_send(self, bytes: &[u8]) {
        for byte in bytes {
            for shift in [6, 4, 2, 0] {
                self.dual_clock(Some(byte >> shift & 0b11)).await;
            }
        }
    }

    async fn dual_receive(self) -> Option<u8> {
        let mut byte = 0;
        for _ in 0..4 {
            let [io0, io1] = self.dual_clock(None).await;
            byte = byte << 2 | u8::from(io1.bit()?) << 1 | u8::from(io0.bit()?);
        }
        Some(byte)
    }

    /// End an instruction whose answer came on more lines, with /WP and /HOLD
    /// high.
    async fn released(self) {
        self.controller.deselect().await;
        for io in [2, 3] {
            self.controller.cx.drive(self.io[io], Drive::High);
        }
    }

    /// A Fast Read Quad I/O of `count` bytes at `address`.
    async fn quad_read_whole(self, address: u32, count: usize) -> Vec<Option<u8>> {
        self.controller.select().await;
        self.controller.send(&[0xEB]).await;
        let (_, data) = self.quad_read(address, 0xF0, count).await;
        self.released().await;
        data
    }
}

/// Pages 27 to 30: the fast reads give what Read Data does, after eight dummy
/// clocks, or after the mode bits with the address on two lines.
#[test]
fn the_fast_reads_give_the_memory_on_one_two_and_four_lines() {
    let (data, _) = acted(Part::Iq, |wide| async move {
        let mut data = vec![wide.controller.ask(&[0x0B, 0, 0, 0xFF, 0], 3).await];
        let Wide { controller, .. } = wide;
        controller.select().await;
        controller.send(&[0x3B, 0, 0, 0xFF]).await;
        for _ in 0..8 {
            wide.dual_clock(None).await;
        }
        let mut dual = vec![];
        for _ in 0..3 {
            dual.push(wide.dual_receive().await);
        }
        controller.deselect().await;
        data.push(dual);
        controller.select().await;
        controller.send(&[0xBB]).await;
        wide.dual_send(&[0, 0, 0xFF, 0xF0]).await;
        let mut dual = vec![];
        for _ in 0..3 {
            dual.push(wide.dual_receive().await);
        }
        controller.deselect().await;
        data.push(dual);
        controller.select().await;
        controller.send(&[0x6B, 0, 0, 0xFF]).await;
        for _ in 0..8 {
            wide.quad_clock(None).await;
        }
        let mut quad = vec![];
        for _ in 0..3 {
            quad.push(wide.quad_receive().await);
        }
        wide.released().await;
        data.push(quad);
        data
    });
    assert_eq!(data, vec![image(0xFF, 3); 4]);
}

/// Page 26: Read Data "allows clock rates from D.C. to a maximum of fR", 50 MHz
/// (page 61). Page 27: Fast Read "can operate at the highest possible frequency
/// of FR".
#[test]
fn a_fast_read_takes_a_faster_clock_than_read_data() {
    let findings = |bytes: &'static [u8]| {
        let (mut bench, controller) = described(3.3);
        bench.sim.allow(FindingKind::PulseDuration);
        let controller = Controller { half: ns(5), ..controller };
        bench.sim.build(bench.component).spawn(move |_| async move {
            controller.ask(bytes, 1).await;
        });
        bench.run(Time::from_us(2));
        !bench.findings().is_empty()
    };
    assert!(findings(&[0x03, 0, 0, 0]));
    assert!(!findings(&[0x0B, 0, 0, 0, 0]));
}

/// Page 30: "M7-M0 should be set to Fxh".
#[test]
fn a_dual_read_with_other_mode_bits_is_undefined() {
    let fault = faulted(Part::Iq, |wide| async move {
        wide.controller.select().await;
        wide.controller.send(&[0xBB]).await;
        wide.dual_send(&[0, 0, 0, 0xA0]).await;
    });
    let what = "what a W25Q16JV does with mode bits other than Fxh in an instruction that has no \
                continuous read";
    assert_eq!(fault, ComponentFault::Undefined { what });
}

/// Page 32, "Set Burst with Wrap (77h)": W6 and W5 give a section of 8, 16, 32
/// or 64 bytes, in which Fast Read Quad I/O wraps. W4 at 1 ends that.
#[test]
fn a_burst_wraps_in_its_section() {
    for (bits, length) in [(0x00, 8), (0x20, 16), (0x40, 32), (0x60, 64)] {
        let (data, _) = acted(Part::Iq, move |wide| async move {
            let mut data = vec![];
            for bits in [bits, 0x10] {
                wide.controller.select().await;
                wide.controller.send(&[0x77]).await;
                wide.quad_send(&[0, 0, 0, bits]).await;
                wide.released().await;
                wide.controller.cx.drive(wide.io[1], Drive::HighZ);
                data.push(wide.quad_read_whole(0x145, length + 1).await);
            }
            // The other reads do not wrap.
            data.push(wide.controller.ask(&[0x03, 0, 1, 0x45], length + 1).await);
            data
        });
        let start = 0x145 & !(length - 1);
        let wrapped = (0..=length).map(|n| Some(image_byte(start + (0x145 - start + n) % length)));
        assert_eq!(data[0], wrapped.collect::<Vec<_>>(), "{length}");
        assert_eq!(data[1..], [image(0x145, length + 1), image(0x145, length + 1)]);
    }
}

/// Page 32: the wrap is for Fast Read Quad I/O alone. Page 56: a reset ends
/// "Wrap Bit setting (W6-W4)", and the individual locks are "set to 1 by
/// default" (page 18).
#[test]
fn a_wrap_is_for_fast_read_quad_io_and_ends_with_a_reset() {
    let (seen, _) = acted(Part::Iq, |wide| async move {
        let Controller { cx, .. } = wide.controller;
        wide.tell(&[0x06]).await;
        wide.tell(&[0x98]).await;
        wide.controller.select().await;
        wide.controller.send(&[0x77]).await;
        wide.quad_send(&[0; 4]).await;
        wide.released().await;
        cx.drive(wide.io[1], Drive::HighZ);
        wide.controller.select().await;
        wide.controller.send(&[0x6B, 0, 1, 0x47]).await;
        for _ in 0..8 {
            wide.quad_clock(None).await;
        }
        let output = [wide.quad_receive().await, wide.quad_receive().await];
        wide.released().await;
        let mut seen = vec![output.to_vec(), wide.quad_read_whole(0x147, 2).await];
        wide.tell(&[0x66]).await;
        wide.tell(&[0x99]).await;
        cx.delay(Time::from_us(30)).await;
        seen.extend([
            wide.quad_read_whole(0x147, 2).await,
            vec![wide.byte(&[0x3D, 0, 0, 0]).await],
        ]);
        seen
    });
    let wrapped = vec![Some(image_byte(0x147)), Some(image_byte(0x140))];
    assert_eq!(seen, [image(0x147, 2), wrapped, image(0x147, 2), vec![Some(1)]]);
}

/// Pages 42 to 45 and page 19: the manufacturer ID is EFh, and the device ID
/// 14h for all parts. Those on two and four lines repeat, and so does that of
/// ABh.
#[test]
fn the_other_ids_name_winbond_and_the_device() {
    for part in [Part::Iq, Part::Im] {
        let (ids, _) = acted(part, move |wide| async move {
            let Wide { controller, .. } = wide;
            let mut ids = vec![controller.ask(&[0x90, 0, 0, 0], 2).await];
            controller.select().await;
            controller.send(&[0x92]).await;
            wide.dual_send(&[0, 0, 0, 0xF0]).await;
            for _ in 0..2 {
                ids.push(vec![wide.dual_receive().await, wide.dual_receive().await]);
            }
            controller.deselect().await;
            if part == Part::Iq {
                controller.select().await;
                controller.send(&[0x94]).await;
                wide.quad_send(&[0, 0, 0, 0xF0]).await;
                for _ in 0..4 {
                    wide.quad_clock(None).await;
                }
                for _ in 0..2 {
                    ids.push(vec![wide.quad_receive().await, wide.quad_receive().await]);
                }
                wide.released().await;
            }
            (ids, controller.ask(&[0xAB, 0, 0, 0], 3).await)
        });
        assert_eq!(ids.0, vec![vec![Some(0xEF), Some(0x14)]; if part == Part::Iq { 5 } else { 3 }]);
        assert_eq!(ids.1, [Some(0x14); 3]);
    }
}

/// Page 43: the address is 000000h.
#[test]
fn an_id_at_another_address_is_undefined() {
    let what = "a Manufacturer/Device ID of a W25Q16JV at another address than 0";
    assert_eq!(fault_of(Part::Iq, &[0x90, 0, 0, 1]), ComponentFault::Undefined { what });
}

/// Page 41: in power-down "only the Release Power-down / Device ID (ABh)
/// instruction" is recognised. Pages 42 and 62: after it the chip takes tRES1,
/// at most 3 µs, or with the ID tRES2, at most 1.8 µs.
#[test]
fn power_down_ignores_all_but_its_release() {
    for (release, bytes, busy) in [(&[0xAB][..], 0, 3_000), (&[0xAB, 0, 0, 0], 1, 1_800)] {
        for early in [true, false] {
            let release = release.to_vec();
            let (answers, _) = acted(Part::Iq, move |wide| async move {
                let Controller { cx, .. } = wide.controller;
                wide.tell(&[0xB9]).await;
                let down = (wide.byte(&[0x05]).await, wide.byte(&[0x9F]).await);
                wide.controller.ask(&release, bytes).await;
                // The deselect waited HALF, and the next select does.
                cx.delay(ns(busy) - HALF * 2 - ns(u64::from(early))).await;
                (down, wide.byte(&[0x9F]).await)
            });
            assert_eq!(answers, ((None, None), if early { None } else { Some(0xEF) }));
        }
    }
}

/// Page 56: a reset needs Enable Reset (66h) right before it, takes
/// "tRST=30us", and ends "all the current volatile settings".
#[test]
fn a_reset_needs_its_enable_and_ends_the_volatile_settings() {
    let (seen, _) = acted(Part::Iq, |wide| async move {
        let Controller { cx, .. } = wide.controller;
        wide.tell(&[0x50]).await;
        wide.tell(&[0x01, 0x04]).await;
        wide.tell(&[0x06]).await;
        let mut seen = vec![];
        for reset in [&[0x99][..], &[0x66, 0x9F, 0x99], &[0x66, 0x99]] {
            for &code in reset {
                wide.tell(&[code]).await;
            }
            cx.delay(Time::from_us(29)).await;
            let early = wide.byte(&[0x9F]).await;
            cx.delay(Time::from_us(1)).await;
            seen.push((early, wide.byte(&[0x05]).await));
        }
        seen
    });
    let kept = (Some(0xEF), Some(0x06));
    assert_eq!(seen, [kept, kept, (None, Some(0x00))]);
}
