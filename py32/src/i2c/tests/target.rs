//! The I2C as a target, against section 25.3.4 of the PY32F030 Reference
//! Manual V1.6 ("RM"), with a controller from `microsim-logic` on the bus at
//! 100 kHz.
//!
//! A quarter of its period of SCL is 20 cycles. The GPIO passes a change of a
//! line on to the I2C, and of the I2C's on to the line, at the next edge of
//! HCLK.

use microsim_core::sim::{Task, Time};
use microsim_logic::i2c;
use microsim_logic::i2c::testing::Controller;

use super::*;

/// I2C_OAR1, and the address byte for a write. One more is the one for a read.
const OWN: u8 = 0x42;

/// The board with the I2C listening to [`OWN`], and `cr1` set in I2C_CR1.
fn target(cr1: u32) -> Board {
    let mut board = board();
    board.b.set(reg::OAR1, u32::from(OWN)).set(reg::CR1, PE | cr1);
    board
}

impl Board {
    /// A controller that runs `script` from 10 µs on.
    fn script<T, F>(&mut self, script: impl FnOnce(Controller) -> F + Send + 'static) -> Task<T>
    where
        T: Send + 'static,
        F: Future<Output = T> + Send + 'static,
    {
        let rails = self.b.mcu.rails;
        let component = self.b.mcu.sim.add_component("M", Some("I2C controller"));
        self.b.mcu.sim.set_rails(component, rails);
        let mut sim = self.b.mcu.sim.build(component);
        let controller = Controller::on(&mut sim, i2c::Pins { scl: self.scl, sda: self.sda });
        sim.spawn(move |cx| async move {
            cx.delay(Time::from_us(10)).await;
            script(controller).await
        })
    }

    /// What the script returned, once it is done and the target has seen it.
    #[track_caller]
    fn done<T: 'static>(&mut self, task: &Task<T>) -> T {
        for _ in 0..50_000 {
            if let Some(result) = self.b.mcu.sim.take_result(task) {
                self.wait(2);
                return result;
            }
            self.wait(1);
        }
        panic!("the controller waits: I2C_SR1 is {:#x}", self.b.read(reg::SR1));
    }

    /// Read a byte from I2C_DR once RxNE is set.
    #[track_caller]
    fn take(&mut self) -> u32 {
        self.until(RXNE);
        self.b.read(reg::DR)
    }

    fn sr(&mut self) -> (u32, u32) {
        (self.b.read(reg::SR1), self.b.read(reg::SR2))
    }
}

/// A target takes the bytes that a controller sends to its address. ADDR, RxNE
/// and STOPF come in turn, and the sequences of figure 25-4 clear them.
///
/// RM figure 25-4: "EV1: ADDR = 1, by reading SR1 first, then SR2, the ADDR is
/// cleared", "EV2: RxNE = 1, read the DR register to clear this bit", "EV4:
/// STOPF = 1, clear this bit by first reading the SR1 register and then writing
/// the CR1 register."
#[test]
fn a_target_receives_bytes() {
    let mut board = target(ACK);
    let script = board.script(|c| async move {
        c.start().await;
        let answers = [c.send(OWN).await, c.send(0x5A).await, c.send(0xC3).await];
        c.stop().await;
        answers
    });
    board.until(ADDR);
    assert_eq!(board.sr(), (ADDR, BUSY), "a receiver, and no controller");
    board.wait(1);
    assert_eq!(board.b.read(reg::SR1), 0, "ADDR is cleared");
    assert_eq!(board.take(), 0x5A);
    assert_eq!(board.b.read(reg::SR1), 0);
    assert_eq!(board.take(), 0xC3);
    board.until(STOPF);
    assert_eq!(board.sr(), (STOPF, 0));
    board.b.set(reg::CR1, PE | ACK);
    assert_eq!(board.b.read(reg::SR1), 0);
    assert_eq!(board.done(&script), [true; 3]);
    board.no_findings();
}

/// A target sends bytes to a controller that reads from its address, until a
/// NACK, which sets AF. The STOP after it does not set STOPF.
///
/// RM figure 25-3: "EV3-1: TxE = 1, shift register empty, data register empty,
/// write Data1 to DR register", "EV3-2: AF = 1, software write 0 to AF bit to
/// clear this bit". Section 25.5.5: "The STOPF bit is not set after a NACK is
/// received", and TxE "is not set if a NACK is received".
#[test]
fn a_target_sends_bytes_until_a_nack() {
    let mut board = target(ACK);
    let script = board.script(|c| async move {
        c.start().await;
        (c.send(OWN + 1).await, c.receive_all(3).await)
    });
    board.until(ADDR);
    assert_eq!(board.sr(), (ADDR, BUSY | TRA));
    assert_eq!(board.b.read(reg::SR1), TXE);
    // SDA changes three cycles after SCL fell, with the byte.
    board.send(0x5A).wait(4);
    assert_eq!(board.b.read(reg::SR1), TXE, "the first byte is in the shift register");
    board.send(0xC3).send(0x99);
    board.until(AF);
    assert_eq!(board.sr(), (AF, BUSY | TRA));
    board.b.set(reg::SR1, !AF & 0xDF1F);
    assert_eq!(board.done(&script), (true, vec![0x5A, 0xC3, 0x99]));
    assert_eq!(board.sr(), (0, 0), "no STOPF");
    board.no_findings();
}

/// A target ignores the address of another, and its own with ACK clear, but
/// BUSY tells of the transfer.
///
/// RM section 25.3.4: "Header or address mismatch: The I2C interface ignores it
/// and waits for another start condition", and "If ACK is set to '1' by
/// software, an acknowledge pulse is generated".
#[test]
fn a_target_ignores_other_addresses_and_its_own_without_ack() {
    for (ack, address) in [(ACK, 0x44), (ACK, 0x00), (0, OWN)] {
        let mut board = target(ack);
        let script = board.script(move |c| async move {
            c.start().await;
            let answers = [c.send(address).await, c.send(OWN).await];
            c.stop().await;
            answers
        });
        board.wait(1000);
        assert_eq!(board.sr(), (0, BUSY), "{address:#x}");
        assert_eq!(board.done(&script), [false; 2], "{address:#x}");
        assert_eq!(board.sr(), (0, 0), "{address:#x}");
        board.no_findings();
    }
}

/// With ENGC a target answers the general call, 00h, and sets GENCALL until the
/// transfer ends. It does not answer 01h, which the I²C specification has for
/// the START byte.
///
/// RM section 25.5.1, ENGC: "Allow general calls. Responds to address 00h with
/// an ACK". Section 25.5.6, GENCALL: "Hardware clears this register when a STOP
/// condition or a repeated START condition occurs". UM10204 rev 7.0 section
/// 3.1.15: "No device is allowed to acknowledge the START byte".
#[test]
fn a_target_answers_the_general_call() {
    let mut board = target(ACK | ENGC);
    board.b.set(reg::OAR1, 0);
    let script = board.script(|c| async move {
        c.start().await;
        let start_byte = c.send(0x01).await;
        c.start().await;
        let answers = [c.send(0x00).await, c.send(0x06).await];
        c.stop().await;
        (start_byte, answers)
    });
    board.until(ADDR);
    assert_eq!(board.sr(), (ADDR, BUSY | GENCALL));
    assert_eq!(board.take(), 0x06);
    assert_eq!(board.b.read(reg::SR2), BUSY | GENCALL);
    board.until(STOPF);
    assert_eq!(board.b.read(reg::SR2), 0);
    assert_eq!(board.done(&script), (false, [true; 2]));
    board.no_findings();
}

/// A target holds SCL low until ADDR is cleared, and to send until there is a
/// byte in I2C_DR.
///
/// RM section 25.3.4.1: "Slave pulls SCL low until the ADDR bit is cleared and
/// the data to be transmitted has been written to the DR register." Figure
/// 25-4, note 1: "EV1 event pulls down SCL until the end of the corresponding
/// software sequence."
#[test]
fn a_target_holds_scl_low_after_its_address() {
    for read in [false, true] {
        let mut board = target(ACK);
        board.script(move |c| async move {
            c.start().await;
            c.send(OWN + u8::from(read)).await;
            c.receive(false).await
        });
        board.until(ADDR);
        let from = board.now();
        board.wait(500);
        assert_eq!(board.edges(board.scl, from), [], "ADDR is set");
        board.addressed();
        let mut from = board.now();
        if read {
            board.wait(500);
            assert_eq!(board.edges(board.scl, from), [], "I2C_DR is empty");
            assert_eq!(board.b.read(reg::SR1), TXE, "no BTF before the first byte");
            board.b.set(reg::DR, 0x80);
            from = board.now();
        }
        board.wait(20);
        let edges = board.edges(board.scl, from - 1);
        assert_eq!((edges.len(), edges[0].1), (1, Level::High));
        if read {
            // SDA is high already. SCL follows 300 ns after it could change.
            assert!((3..6).contains(&(edges[0].0 - from)), "{edges:?}");
        }
    }
}

/// A receiver whose I2C_DR is not read by the end of the next byte sets BTF and
/// holds SCL low until it is. No byte is lost.
///
/// RM section 25.3.4.2: "If RxNE is set and the DR register is not read before
/// the end of receiving new data, the BTF bit is set, and the slave keeps
/// pulling SCL low until the BTF is cleared (the I2C_DR register is read after
/// I2C_SR1)."
#[test]
fn a_receiver_that_is_full_holds_scl_low() {
    let mut board = target(ACK);
    let script = board.script(|c| async move {
        c.start().await;
        let answers = [c.send(OWN).await, c.send(1).await, c.send(2).await, c.send(3).await];
        c.stop().await;
        answers
    });
    board.addressed().until(BTF);
    let from = board.now();
    board.wait(500);
    assert_eq!(board.b.read(reg::SR1), BTF | RXNE);
    assert_eq!(board.edges(board.scl, from), []);
    assert_eq!(board.b.read(reg::DR), 1);
    assert_eq!(board.b.read(reg::SR1), RXNE, "the second byte moved up");
    assert_eq!((board.take(), board.take()), (2, 3));
    assert_eq!(board.done(&script), [true; 4]);
    board.no_findings();
}

/// A sender without a byte at the end of the last sets BTF and holds SCL low
/// until it has one.
///
/// RM section 25.3.4.1: "If the TxE bit is set, but no new data is written to
/// the I2C_DR register before the end of the next data transmission, the BTF
/// bit is set. Slave pulls SCL low until the BTF bit is cleared".
#[test]
fn a_sender_that_is_empty_holds_scl_low() {
    let mut board = target(ACK);
    let script = board.script(|c| async move {
        c.start().await;
        c.send(OWN + 1).await;
        c.receive_all(2).await
    });
    board.addressed().send(0x12).until(BTF);
    let from = board.now();
    board.wait(500);
    assert_eq!(board.b.read(reg::SR1), BTF | TXE);
    assert_eq!(board.edges(board.scl, from), []);
    board.b.set(reg::DR, 0x34);
    board.wait(1);
    assert_eq!(board.b.read(reg::SR1), TXE);
    assert_eq!(board.done(&script), [0x12, 0x34]);
    board.no_findings();
}

/// A byte that is still in I2C_DR at the NACK does not go out in the next
/// transfer.
///
/// AN1065 V1.6 section 5 has a target's software set its buffer's pointer back
/// at the next address, as it is one too far by then.
#[test]
fn a_byte_that_did_not_go_out_is_dropped() {
    let mut board = target(ACK);
    let script = board.script(|c| async move {
        let mut bytes = Vec::new();
        for _ in 0..2 {
            c.start().await;
            c.send(OWN + 1).await;
            bytes.extend(c.receive_all(1).await);
        }
        bytes
    });
    board.addressed().send(1).wait(10).send(2).until(AF);
    board.b.set(reg::SR1, 0);
    board.addressed().send(3);
    assert_eq!(board.done(&script), [1, 3]);
    board.no_findings();
}

/// A repeated START ends one transfer without STOPF and begins the next.
///
/// RM section 25.5.6, TRA: cleared at "a repeatedSTART condition".
#[test]
fn a_repeated_start_begins_another_transfer() {
    let mut board = target(ACK);
    let script = board.script(|c| async move {
        c.start().await;
        let answers = [c.send(OWN).await, c.send(0x11).await];
        c.start().await;
        let again = c.send(OWN + 1).await;
        (answers, again, c.receive_all(1).await)
    });
    board.addressed();
    assert_eq!(board.take(), 0x11);
    board.until(ADDR);
    assert_eq!(board.sr(), (ADDR, BUSY | TRA));
    board.send(0x22);
    assert_eq!(board.done(&script), ([true; 2], true, vec![0x22]));
    assert_eq!(board.sr(), (AF, 0));
    board.no_findings();
}

/// A receiver answers a byte with a NACK if ACK is clear, and then waits for
/// the STOP, which does not set STOPF.
///
/// RM section 25.3.4.2: "If the ACK bit is set, an acknowledge pulse is
/// generated". Section 25.5.5, STOPF: "After an acknowledgment (if ACK = 1)".
#[test]
fn a_receiver_answers_with_a_nack_without_ack() {
    let mut board = target(ACK);
    let script = board.script(|c| async move {
        c.start().await;
        c.send(OWN).await;
        let answers = [c.send(1).await, c.send(2).await, c.send(3).await];
        c.stop().await;
        answers
    });
    board.addressed();
    assert_eq!(board.take(), 1);
    board.clear(reg::CR1, ACK);
    assert_eq!(board.take(), 2, "a byte with a NACK still comes in");
    assert_eq!(board.done(&script), [true, false, false]);
    assert_eq!(board.sr(), (0, 0), "neither the third byte nor STOPF");
    board.no_findings();
}

/// With NOSTRETCH a byte that comes while I2C_DR is full is lost and sets OVR,
/// and the target never holds SCL low.
///
/// RM section 25.3.6.4: "The last received data is discarded". Section 25.5.5,
/// BTF: only "when slave mode, NOSTRETCH = 0".
#[test]
fn a_receiver_without_stretching_loses_a_byte() {
    let mut board = target(ACK | NOSTRETCH);
    let script = board.script(|c| async move {
        let from = c.cx.now();
        c.start().await;
        let answers = [c.send(OWN).await, c.send(1).await, c.send(2).await];
        (answers, c.cx.now() - from)
    });
    let (answers, time) = board.done(&script);
    assert_eq!(answers, [true; 3]);
    assert_eq!(time, Time::from_us(10 + 27 * 10), "no clock is stretched");
    assert_eq!(board.sr(), (ADDR | RXNE | OVR, BUSY));
    assert_eq!(board.b.read(reg::DR), 1);
    board.b.set(reg::SR1, 0);
    assert_eq!(board.b.read(reg::SR1), 0, "OVR is cleared by writing 0");
    board.no_findings();
}

/// With NOSTRETCH a sender without a new byte as SCL rises sends the one before
/// again and sets OVR. A byte written before the rise goes out.
///
/// RM section 25.3.6.4: "The previous byte in the DR register will be
/// repeated", and "the DR register must be written to after clearing ADDR and
/// before the first rising edge of SCL".
#[test]
fn a_sender_without_stretching_repeats_a_byte() {
    let mut board = target(ACK | NOSTRETCH);
    let script = board.script(|c| async move {
        c.start().await;
        c.send(OWN + 1).await;
        c.receive_all(3).await
    });
    board.addressed().send(0x95);
    let next = board.until(OVR);
    assert_eq!(board.b.read(reg::SR1), OVR | TXE, "no BTF");
    board.b.set(reg::SR1, 0);
    // The last bit of a byte is over eight clocks after its first.
    board.b.at(next + 8 * 80 + 30);
    board.b.set(reg::DR, 0x6A);
    assert_eq!(board.done(&script), [0x95, 0x95, 0x6A]);
    assert_eq!(board.b.read(reg::SR1), AF);
    board.no_findings();
}

/// A START or STOP in the middle of a byte sets BERR. The byte is lost, and the
/// START and STOP act as others do.
///
/// RM section 25.3.6.1: "the data is discarded, the hardware releases the bus:
/// If it is a wrong Start condition, the slave considers a Restart and waits
/// for an address or a stop condition. If it is a wrong Stop condition, the
/// slave operates according to the normal stop condition".
#[test]
fn a_start_or_stop_in_a_byte_is_a_bus_error() {
    let mut board = target(ACK);
    let script = board.script(|c| async move {
        c.start().await;
        c.send(OWN).await;
        c.clock(true).await;
        c.clock(false).await;
        c.start().await;
        let again = c.send(OWN).await;
        c.clock(true).await;
        c.stop().await;
        again
    });
    board.addressed().until(BERR);
    assert_eq!(board.sr(), (BERR, BUSY));
    board.b.set(reg::SR1, 0);
    board.addressed().until(STOPF);
    assert_eq!(board.sr(), (BERR | STOPF, 0));
    assert!(board.done(&script));
    board.no_findings();
}

/// ITEVTEN lets STOPF request the interrupt, and ITERREN lets BERR and OVR.
///
/// RM table 25-1.
#[test]
fn a_targets_flags_request_the_interrupt() {
    let mut board = target(ACK | NOSTRETCH);
    board.script(|c| async move {
        c.start().await;
        c.send(OWN).await;
        c.send(1).await;
        c.send(2).await;
        c.stop().await;
        c.start().await;
        c.clock(true).await;
        c.stop().await;
    });
    board.addressed().until(OVR);
    board.or(reg::CR2, ITERREN).wait(1);
    assert!(board.b.requests(IRQ), "OVR");
    board.b.set(reg::SR1, 0);
    board.until(STOPF);
    assert!(!board.wait(1).b.requests(IRQ), "STOPF is no error");
    board.or(reg::CR2, ITEVTEN);
    assert!(board.wait(1).b.requests(IRQ), "STOPF");
    board.or(reg::CR1, ACK);
    assert!(!board.wait(1).b.requests(IRQ));
    board.until(BERR);
    assert!(board.wait(1).b.requests(IRQ), "BERR");
}

/// The DMA moves a target's bytes, both ways.
///
/// RM section 25.3.8: "In master or slave mode, when clock stretching is
/// enabled, the DMAEN bit can be set during an ADDR event before clearing
/// ADDR."
#[test]
fn the_dma_moves_a_targets_bytes() {
    let mut board = target(ACK);
    board.poke(0x2000_0100, 0x6655_4433);
    board.dma(1, 0x2000_0100, 4, 1 << 4);
    board.dma(2, 0x2000_0200, 4, 0);
    let script = board.script(|c| async move {
        c.start().await;
        c.send(OWN).await;
        for byte in [1, 2, 3, 4] {
            c.send(byte).await;
        }
        c.start().await;
        c.send(OWN + 1).await;
        c.receive_all(4).await
    });
    board.until(ADDR);
    board.or(reg::CR2, DMAEN).addressed();
    board.wait(1000).addressed();
    assert_eq!(board.done(&script), [0x33, 0x44, 0x55, 0x66]);
    assert_eq!(board.b.mcu.read(0x2000_0200, Size::Word), Ok(0x0403_0201));
    board.no_findings();
}

/// BUSY is set by a line that is low and cleared by a STOP, with PE clear too.
/// START waits for the bus to be free, and for the bus free time.
///
/// RM section 25.5.6, BUSY: "Set by hardware when SDA or SCL is detected low",
/// "this information is still updated when the interface is disabled (PE = 0)".
/// Section 25.5.1, START, in slave mode: "When the bus is idle, generate a
/// start generation".
#[test]
fn a_start_waits_for_another_controllers_stop() {
    let mut board = target(0);
    board.b.set(reg::CR1, 0);
    let script = board.script(|c| async move {
        c.start().await;
        c.send(0x44).await;
        c.stop().await;
    });
    board.wait(200);
    assert_eq!(board.b.read(reg::SR2), BUSY);
    board.b.set(reg::CR1, PE);
    assert_eq!(board.b.read(reg::SR2), BUSY);
    board.b.set(reg::CR1, PE | START);
    let from = board.now();
    board.until(SB);
    assert_eq!(board.b.read(reg::SR2), MSL | BUSY);
    board.b.mcu.sim.take_result(&script).expect("the other's STOP came first");
    let sda = board.edges(board.sda, from);
    let [.., (stop, Level::High), (start, Level::Low)] = sda[..] else { panic!("{sda:?}") };
    assert!((40..43).contains(&(start - stop)), "{sda:?}");
    board.stop().no_findings();
}

/// A line that goes low and high without a STOP leaves BUSY set until SWRST.
///
/// RM section 25.5.1, SWRST: "This bit can be used to reinitialize I2C in error
/// or locked state. If the BUSY bit is 1, no stop condition is detected on the
/// bus."
#[test]
fn swrst_clears_a_busy_that_is_stuck() {
    let mut board = target(0);
    let [scl, _] = board.other;
    for drive in [Drive::Low, Drive::HighZ] {
        board.b.mcu.drive(scl, drive);
        board.wait(100);
    }
    assert_eq!(board.b.read(reg::SR2), BUSY);
    board.b.set(reg::CR1, SWRST).set(reg::CR1, 0);
    board.wait(10);
    assert_eq!(board.b.read(reg::SR2), 0);
    board.standard();
    board.address(WRITE).addressed().stop().no_findings();
}

/// What the manual leaves open about a target is a fault, and so is a FREQ that
/// is not PCLK's.
///
/// RM section 25.5.1, STOP: "Release the SCL and SDA lines after the current
/// byte transfer", and PE: "after the current communication ends, the I2C
/// module is disabled". Section 25.3.4: "the input clock to this module must be
/// programmed in the I2C_CR2 register".
#[test]
fn unmodelled_settings_of_a_target_are_faults() {
    let script = |c: Controller| async move {
        c.start().await;
        c.send(OWN).await;
    };
    let mut board = target(ACK);
    board.script(script);
    board.addressed();
    let text = board.b.refused(reg::CR1, PE | STOP);
    assert!(text.contains("setting STOP as an I2C target"), "{text}");
    let text = board.b.refused(reg::CR1, 0);
    assert!(text.contains("clearing PE during an I2C transfer"), "{text}");

    let mut board = board_with(true);
    board.b.set(reg::OAR1, u32::from(OWN)).set(reg::CR1, PE | ACK);
    board.script(script);
    let text = board.stopped_within(2000);
    assert!(text.contains("FREQ that is not PCLK's frequency"), "{text}");
}
