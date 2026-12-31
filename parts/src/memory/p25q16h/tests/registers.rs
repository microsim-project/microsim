//! Tests of the status register, the configure register and the security
//! registers.

use super::*;

impl Wide {
    /// The two bytes of the status register and the configure register.
    async fn registers(self) -> [u8; 3] {
        let mut registers = [0; 3];
        for (register, code) in registers.iter_mut().zip([0x05, 0x35, 0x15]) {
            *register = self.byte(&[code]).await.expect("it is always read");
        }
        registers
    }
}

/// Section 5.5, "Initial Delivery State": "The Status Register contains 00h".
/// Section 10.6: DP is 0 by default. Section 10.8: a write of one byte or two
/// has "no effect on S15, S10, S1 and S0", takes tW, at most 12 ms, and with
/// one byte clears CMP, QE and SRP1.
#[test]
fn a_write_of_the_status_register_lasts() {
    let (seen, _) = acted(|wide| async move {
        let mut seen = vec![wide.registers().await];
        // Without Write Enable, and with a ninth bit.
        wide.tell(&[0x01, 0x04]).await;
        wide.tell(&[0x06]).await;
        wide.clocked(&[0x01, 0x04, 0], 17).await;
        wide.tell(&[0x01, 0x04, 0, 0]).await;
        seen.push(wide.registers().await);
        wide.tell(&[0x01, 0x7F, 0xC6]).await;
        let began = wide.controller.cx.now();
        assert_eq!(wide.status().await, 0x7F);
        wide.ready().await;
        let took = wide.controller.cx.now() - began;
        assert!(took > Time::from_ms(11) && took < Time::from_ms(13), "{took:?}");
        seen.push(wide.registers().await);
        wide.written(&[0x01, 0x24]).await;
        seen.push(wide.registers().await);
        seen
    });
    assert_eq!(seen, [[0, 0, 0], [WEL, 0, 0], [0x7C, CMP | QE, 0], [0x24, 0, 0]]);
}

/// Section 10.4: after 50h, a write changes "the volatile Status Register bit
/// values" at once, "will not set the Write Enable Latch bit", and a reset
/// returns the others (section 10.40).
#[test]
fn a_volatile_write_of_the_status_register_does_not() {
    let (seen, _) = acted(|wide| async move {
        wide.tell(&[0x50]).await;
        assert_eq!(wide.status().await, 0);
        wide.tell(&[0x01, 0x04, QE]).await;
        let mut seen = vec![wide.registers().await];
        // 50h was for that one write.
        wide.tell(&[0x01, 0x08]).await;
        seen.push(wide.registers().await);
        wide.tell(&[0x66]).await;
        wide.tell(&[0x99]).await;
        wide.controller.cx.delay(Time::from_us(30)).await;
        seen.push(wide.registers().await);
        seen
    });
    assert_eq!(seen, [[4, QE, 0], [4, QE, 0], [0, 0, 0]]);
}

/// Section 10.5: with SRP0 at 1 "WP#=0, the Status Register locked", unless QE
/// makes WP# IO2.
#[test]
fn wp_locks_the_status_register_with_srp0_unless_it_is_io2() {
    for (quad, locks) in [(0, true), (QE, false)] {
        let (seen, _) = acted(move |wide| async move {
            let wp = |drive| wide.controller.cx.drive(wide.io[2], drive);
            let mut seen = vec![];
            wp(Drive::Low);
            wide.written(&[0x01, 0x80, quad]).await;
            seen.push(wide.status().await);
            wide.written(&[0x01, 0x84, quad]).await;
            seen.push(wide.status().await & 0xFC);
            wp(Drive::High);
            wide.written(&[0x01, 0x88, quad]).await;
            seen.push(wide.status().await);
            seen
        });
        assert_eq!(seen, [0x80, if locks { 0x80 } else { 0x84 }, 0x88]);
    }
}

/// Section 10.5: with SRP1 at 1 and SRP0 at 0 the register "cannot be written
/// to again until the next Power-Down, Power-Up cycle", which "will change
/// SRP1, SRP0 to (0, 0) state". The memory, QE and DP last.
#[test]
fn srp1_locks_the_status_register_until_a_power_cycle() {
    let mut bench = Bench::at(&P25Q16H, 3.3, None);
    let [cs, clk, di, r#do] = ["CS", "SCLK", "SI", "SO"].map(|name| bench.pin(name));
    bench.set(&["WP", "HOLD"], true);
    let pins = spi::Pins { cs, clk, di, r#do };
    let controller = Controller::on(&mut bench.sim.build(bench.component), pins);
    let task = bench.sim.build(bench.component).spawn(move |cx| async move {
        let mut seen = vec![];
        for (at, write) in [
            (15, &[0x31, 0x80][..]),
            (30, &[0x02, 0, 0, 0, 0x12]),
            (45, &[0x01, 0, 1 | QE]),
            (60, &[0x01, 0x04, 0]),
            (90, &[0x01, 0x08, 0]),
        ] {
            if at == 60 {
                controller.ask(&[0x66], 0).await;
                controller.ask(&[0x99], 0).await;
                cx.delay(Time::from_us(30)).await;
            }
            if at == 90 {
                seen.push(controller.ask(&[0x35], 1).await[0]);
                seen.push(controller.ask(&[0x15], 1).await[0]);
                seen.push(controller.ask(&[0x03, 0, 0, 0], 1).await[0]);
            }
            controller.ask(&[0x06], 0).await;
            controller.ask(write, 0).await;
            cx.until(Time::from_ms(at)).await;
            seen.push(controller.ask(&[0x05], 1).await[0].map(|status| status & 0xFC));
            if at == 60 {
                cx.until(Time::from_ms(75)).await;
            }
        }
        seen
    });
    bench.run(Time::from_ms(65));
    bench.power(false);
    bench.run(Time::from_ms(5));
    bench.power(true);
    bench.run(Time::from_ms(40));
    let seen = bench.sim.result_take(&task).unwrap();
    assert_eq!(seen, [0, 0, 0, 0, QE, 0x80, 0x12, 0x08].map(Some));
}

/// Section 10.9: 31h writes the configure register, with Write Enable, "exactly
/// at the 8 bits data boundary". Section 10.6: DP is its one bit.
#[test]
fn the_configure_register_keeps_dp() {
    let (seen, _) = acted(|wide| async move {
        wide.tell(&[0x31, 0xFF]).await;
        wide.write(&[0x31, 0xFF, 0xFF]).await;
        wide.clocked(&[0x31, 0xFF, 0], 17).await;
        let mut seen = vec![wide.registers().await];
        wide.written(&[0x31, 0xFF]).await;
        seen.push(wide.registers().await);
        wide.tell(&[0x66]).await;
        wide.tell(&[0x99]).await;
        wide.controller.cx.delay(Time::from_us(30)).await;
        seen.push(wide.registers().await);
        seen
    });
    assert_eq!(seen, [[WEL, 0, 0], [0, 0, 0x80], [0, 0, 0x80]]);
}

/// Sections 10.27 to 10.29: three registers of 512 bytes, erased and programmed
/// "individually", and read with a wrap after 1FFh. Section 10.5: LB1 to LB3
/// lock one each for good.
#[test]
fn the_security_registers_are_erased_programmed_read_and_locked() {
    let (seen, memory) = acted(|wide| async move {
        let mut seen = vec![];
        for (which, byte) in [(0x11, 1), (0x21, 2), (0x31, 3)] {
            // The page wraps, so the second byte is at 100h.
            wide.written(&[0x42, 0, which, 0xFF, byte, byte + 0x10]).await;
        }
        let read = async |high, low| wide.controller.ask(&[0x48, 0, high, low, 0], 2).await;
        for which in [0x11, 0x21, 0x31] {
            seen.push(read(which, 0xFF).await);
            seen.push(read(which, 0x00).await);
        }
        wide.written(&[0x44, 0, 0x10, 0x55]).await;
        seen.push(read(0x11, 0xFF).await);
        // LB2, which a write of 0 does not clear.
        wide.written(&[0x01, 0, 1 << 4]).await;
        wide.written(&[0x01, 0, 0]).await;
        assert_eq!(wide.byte(&[0x35]).await, Some(1 << 4));
        for write in [&[0x44, 0, 0x20, 0][..], &[0x42, 0, 0x21, 0xFF, 0]] {
            wide.write(write).await;
            assert_eq!(wide.status().await, WEL);
        }
        seen.push(read(0x21, 0xFF).await);
        wide.written(&[0x44, 0, 0x30, 0]).await;
        seen.push(read(0x31, 0xFF).await);
        seen
    });
    let expected = [
        [1, 0xFF],
        [0x11, 0xFF],
        [2, 0xFF],
        [0x12, 0xFF],
        [3, 0xFF],
        [0x13, 0xFF],
        [0xFF, 0xFF],
        [2, 0xFF],
        [0xFF, 0xFF],
    ];
    assert_eq!(seen, expected.map(|bytes| bytes.map(Some).to_vec()));
    assert_eq!(memory[0x11FF], 0xFF);
}

/// What the datasheet does not describe stops the run, and so does the lock for
/// good, which "is available on special order" (section 10.5).
#[test]
fn a_register_write_that_the_datasheet_leaves_open_stops_the_run() {
    let both = "a write of a P25Q16H's status register after both Write Enable (06h) and Write \
                Enable for Volatile Status Register (50h)";
    let security = "a security register of a P25Q16H at an address without one";
    let cases: [(&[&[u8]], _); 5] = [
        (&[&[0x06], &[0x50], &[0x01, 0]], both),
        (&[&[0x50], &[0x01, 0, 1 << 3]], "setting a P25Q16H's LB3 to LB1 as volatile bits"),
        (&[&[0x48, 0, 0x40, 0]], security),
        (&[&[0x44, 0, 0x12, 0]], security),
        (
            &[&[0x50], &[0x01, 0, 1], &[0x06], &[0x31, 0]],
            "a write of a P25Q16H's configure register while SRP1 and SRP0 lock the status \
             register",
        ),
    ];
    for (instructions, what) in cases {
        let fault = faulted_by(instructions);
        assert_eq!(fault, ComponentFault::Undefined { what }, "{instructions:x?}");
    }
    let what = "SRP1 and SRP0 at 1 in a P25Q16H, which lock its status register for good in parts \
                of special order";
    assert_eq!(faulted_by(&[&[0x06], &[0x01, 0x80, 1]]), ComponentFault::Unmodelled { what });
}
