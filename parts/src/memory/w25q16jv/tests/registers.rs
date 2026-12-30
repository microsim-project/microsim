//! Tests of the writes of the status registers, and of the security registers.

use super::writes::{acted, faulted};
use super::*;

impl Wide {
    /// The three status registers.
    async fn statuses(self) -> [u8; 3] {
        let mut statuses = [0; 3];
        for (status, code) in statuses.iter_mut().zip([0x05, 0x35, 0x15]) {
            *status = self.byte(&[code]).await.expect("it is always read");
        }
        statuses
    }

    /// Reset the chip, and wait for it.
    async fn reset(self) {
        self.tell(&[0x66]).await;
        self.tell(&[0x99]).await;
        self.controller.cx.delay(Time::from_us(30)).await;
    }
}

/// Pages 11 to 15: the bits that can be written, and page 15 the default of 25%
/// for the driver strength. Page 25: 01h with two bytes writes Status
/// Register-2 too, and with one it does not. QE is fixed for the IQ parts.
/// Page 62: tW is at most 15 ms.
#[test]
fn a_write_of_the_status_registers_lasts() {
    let (seen, _) = acted(Part::Iq, |wide| async move {
        let mut seen = vec![wide.statuses().await];
        // Without Write Enable.
        wide.tell(&[0x01, 0x04]).await;
        seen.push(wide.statuses().await);
        wide.write(&[0x01, 0x7F]).await;
        let began = wide.controller.cx.now();
        assert_eq!(wide.status().await, 0x7F);
        wide.ready().await;
        let took = wide.controller.cx.now() - began;
        assert!(took > Time::from_ms(14) && took < Time::from_ms(16), "{took:?}");
        seen.push(wide.statuses().await);
        wide.written(&[0x01, 0x24, 0x44]).await;
        wide.written(&[0x11, 0xBF]).await;
        seen.push(wide.statuses().await);
        wide.reset().await;
        seen.push(wide.statuses().await);
        seen
    });
    let last = [0x24, 0x42, 0x24];
    assert_eq!(seen, [[0, 2, 0x60], [0, 2, 0x60], [0x7C, 2, 0x60], last, last]);
}

/// Page 24: after Volatile SR Write Enable (50h), a write changes the registers
/// at once, without WEL and BUSY, and a reset or a loss of power restores "the
/// non-volatile Status Register bit values".
#[test]
fn a_volatile_write_of_the_status_registers_does_not() {
    let (seen, _) = acted(Part::Im, |wide| async move {
        wide.tell(&[0x50]).await;
        assert_eq!(wide.status().await, 0);
        wide.tell(&[0x31, 0x02]).await;
        let mut seen = vec![wide.statuses().await];
        // 50h was for that one write.
        wide.tell(&[0x01, 0x04]).await;
        seen.push(wide.statuses().await);
        // The non-volatile value of the other registers stays.
        wide.written(&[0x01, 0x04]).await;
        seen.push(wide.statuses().await);
        wide.reset().await;
        seen.push(wide.statuses().await);
        seen
    });
    assert_eq!(seen, [[0, 2, 0x60], [0, 2, 0x60], [4, 2, 0x60], [4, 0, 0x60]]);
}

/// Page 13: with SRP at 1, "When /WP pin is low the Status Register locked".
/// Page 7: "When QE=1, the /WP pin becomes IO2".
#[test]
fn wp_locks_the_status_registers_with_srp_unless_it_is_io2() {
    for (part, locks) in [(Part::Im, true), (Part::Iq, false)] {
        let (seen, _) = acted(part, |wide| async move {
            let wp = |drive| wide.controller.cx.drive(wide.io[2], drive);
            let mut seen = vec![];
            wp(Drive::Low);
            wide.written(&[0x01, 0x80]).await;
            seen.push(wide.byte(&[0x05]).await);
            wide.written(&[0x01, 0x84]).await;
            seen.push(wide.byte(&[0x05]).await.map(|status| status & 0xFC));
            wp(Drive::High);
            wide.written(&[0x01, 0x88]).await;
            seen.push(wide.byte(&[0x05]).await);
            seen
        });
        let locked = if locks { 0x80 } else { 0x84 };
        assert_eq!(seen, [0x80, locked, 0x88].map(Some));
    }
}

/// Page 13: with SRL at 1, "Status Register is protected and cannot be written
/// to again until the next power-down, power-up cycle", which "will change SRL
/// =0 state".
#[test]
fn srl_locks_the_status_registers_until_a_power_cycle() {
    let (mut bench, controller) = described(3.3);
    let task = bench.sim.build(bench.component).spawn(move |cx| async move {
        let mut seen = vec![];
        controller.ask(&[0x06], 0).await;
        controller.ask(&[0x31, 0x01], 0).await;
        cx.until(Time::from_ms(20)).await;
        controller.ask(&[0x66], 0).await;
        controller.ask(&[0x99], 0).await;
        cx.until(Time::from_ms(21)).await;
        for at in [40, 80] {
            controller.ask(&[0x06], 0).await;
            controller.ask(&[0x01, 0x04], 0).await;
            cx.until(Time::from_ms(at)).await;
            seen.push(controller.ask(&[0x05], 1).await[0].map(|status| status & 0xFC));
            seen.push(controller.ask(&[0x35], 1).await[0]);
            cx.until(Time::from_ms(at + 20)).await;
        }
        seen
    });
    bench.run(Time::from_ms(45));
    bench.power(false);
    bench.run(Time::from_ms(5));
    bench.power(true);
    bench.run(Time::from_ms(60));
    assert_eq!(bench.sim.result_take(&task).unwrap(), [0, 3, 4, 2].map(Some));
}

/// Page 21, note 5, and pages 49 to 51: three registers of 256 bytes, which are
/// erased in tSE, programmed in tPP, and read with a wrap. Page 14: LB1 to LB3
/// lock one each for good.
#[test]
fn the_security_registers_are_erased_programmed_read_and_locked() {
    let (seen, memory) = acted(Part::Iq, |wide| async move {
        let mut seen = vec![];
        for (which, byte) in [(0x10, 1), (0x20, 2), (0x30, 3)] {
            wide.written(&[0x42, 0, which, 0xFF, byte, byte + 0x10]).await;
        }
        let read = async |which| wide.controller.ask(&[0x48, 0, which, 0xFF, 0], 3).await;
        seen.push(read(0x10).await);
        seen.push(read(0x20).await);
        seen.push(read(0x30).await);
        wide.written(&[0x44, 0, 0x10, 0x55]).await;
        seen.push(read(0x10).await);
        // LB2, which a write of 0 does not clear.
        wide.written(&[0x31, 1 << 4]).await;
        wide.written(&[0x31, 0]).await;
        assert_eq!(wide.byte(&[0x35]).await, Some(1 << 4 | 2));
        for write in [&[0x44, 0, 0x20, 0][..], &[0x42, 0, 0x20, 0xFF, 0]] {
            wide.write(write).await;
            assert_eq!(wide.status().await, 0b10);
        }
        seen.push(read(0x20).await);
        wide.written(&[0x44, 0, 0x30, 0]).await;
        seen.push(read(0x30).await);
        seen
    });
    let holds = |bytes: [u8; 3]| bytes.map(Some).to_vec();
    assert_eq!(
        seen,
        [
            holds([1, 0x11, 0xFF]),
            holds([2, 0x12, 0xFF]),
            holds([3, 0x13, 0xFF]),
            holds([0xFF; 3]),
            holds([2, 0x12, 0xFF]),
            holds([0xFF; 3]),
        ]
    );
    assert_eq!(memory[0x10FF], 0xFF);
}

/// What the datasheet does not describe stops the run.
#[test]
fn a_register_write_that_the_datasheet_leaves_open_is_undefined() {
    let bytes = "a write of a W25Q16JV's status registers with too few or many bytes";
    let both = "a write of a W25Q16JV's status registers after both Write Enable (06h) and \
                Volatile SR Write Enable (50h)";
    let security = "a security register of a W25Q16JV at an address without one";
    let cases: [(&[&[u8]], _); 7] = [
        (&[&[0x06], &[0x01]], bytes),
        (&[&[0x06], &[0x01, 0, 0, 0]], bytes),
        (&[&[0x06], &[0x31, 0, 0]], bytes),
        (&[&[0x06], &[0x50], &[0x01, 0]], both),
        (&[&[0x50], &[0x31, 1 << 3]], "setting a W25Q16JV's LB3 to LB1 as volatile bits"),
        (&[&[0x48, 0, 0x40, 0]], security),
        (&[&[0x44, 0, 0x11, 0]], security),
    ];
    for (instructions, what) in cases {
        let fault = faulted(Part::Iq, move |wide| async move {
            for instruction in instructions {
                wide.tell(instruction).await;
            }
        });
        assert_eq!(fault, ComponentFault::Undefined { what }, "{instructions:x?}");
    }
}
