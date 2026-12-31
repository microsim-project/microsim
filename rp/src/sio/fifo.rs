//! The FIFOs between the processors: RP2040 datasheet section 2.3.1.4.
//!
//! There are two of eight words, one for each direction. A processor writes to
//! the one and reads from the other. Its interrupt is requested while it has a
//! word to read, or one of its two error flags is set.
//!
//! The datasheet does not say what the FIFO_RD of an empty FIFO reads as, so
//! that read is a finding. The first read that processor 1 makes after its
//! reset is none: it is the boot ROM's, which empties the FIFO by a read before
//! it looks at the status, and does not use the word. That sets ROE too, so the
//! flag is set after every start of the chip until firmware clears it.
// TODO: check on hardware that ROE of processor 1 is set after its boot.
// TODO: check on hardware how long after a write the other processor finds the
// word, and gets the interrupt. The model has the word there for an access that
// comes after the write in the order of the SIO, in which processor 0 is first
// of two in one cycle, and requests the interrupt from the next edge.

use std::collections::VecDeque;

use microsim_core::Finding;
use microsim_core::peripheral::BusCx;

use crate::Shared;
use crate::bus::{Refused, Requests};

const ST: u32 = 0x050;
const WR: u32 = 0x054;
const RD: u32 = 0x058;

/// The first and the last register of the FIFOs.
pub(super) const FIRST: u32 = ST;
pub(super) const LAST: u32 = RD;

// FIFO_ST, table 37.
const VLD: u32 = 1 << 0;
const RDY: u32 = 1 << 1;
const WOF: u32 = 1 << 2;
const ROE: u32 = 1 << 3;

/// "Each FIFO is 32 bits wide, and eight entries deep."
const WORDS: usize = 8;

#[derive(Default)]
pub(super) struct Fifos {
    /// What each processor has to read, the oldest word first.
    incoming: [VecDeque<u32>; 2],
    /// The error flags of each processor, WOF and ROE.
    errors: [u32; 2],
    /// How often processor 1 alone had been reset when it last read FIFO_RD, if
    /// it has since the chip's reset.
    read_after: Option<u32>,
    /// The processors whose interrupt is requested, one bit each.
    requests: Requests,
}

impl Fifos {
    /// As after a reset of the SIO alone, not of the processors.
    pub(super) fn after_reset(&self) -> Fifos {
        Fifos { read_after: self.read_after, ..Fifos::default() }
    }

    /// What FIFO_ST reads as for processor `core`.
    fn status(&self, core: usize) -> u32 {
        let valid = if self.incoming[core].is_empty() { 0 } else { VLD };
        let room = if self.incoming[1 - core].len() < WORDS { RDY } else { 0 };
        valid | room | self.errors[core]
    }

    /// Request the interrupts as the status has them, from the edge after
    /// `cycle`: "the logical OR of the VLD, ROE and WOF bits in that core's
    /// FIFO_ST register".
    fn request(&mut self, cycle: u64) {
        let requested = |core: usize| u32::from(self.status(core) & (VLD | ROE | WOF) != 0);
        self.requests.set(cycle, requested(0) | requested(1) << 1);
    }

    /// The processors whose interrupt is requested at the edge `cycle`, one bit
    /// each.
    pub(super) fn requested(&self, cycle: u64) -> u32 {
        self.requests.at(cycle)
    }

    pub(super) fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let core = cx.core();
        match offset {
            ST => Ok(self.status(core)),
            // Its type is WF in table 38, which does not say what a read
            // returns.
            WR => Err(Refused::Unmodelled("a read of the write-only FIFO_WR")),
            RD => {
                let resets = Some(cx.shared::<Shared>().core_1_resets);
                let boot_roms = core == 1 && self.read_after != resets;
                if boot_roms {
                    self.read_after = resets;
                }
                let word = self.incoming[core].pop_front().unwrap_or_else(|| {
                    self.errors[core] |= ROE;
                    if !boot_roms {
                        let by = "the SIO's empty FIFO_RD";
                        cx.report(Finding::undefined_register(cx.time(), by));
                    }
                    0
                });
                self.request(cx.cycle);
                Ok(word)
            }
            _ => Err(Refused::NoModel),
        }
    }

    pub(super) fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let core = cx.core();
        match offset {
            // "The ROE and WOF flags are cleared by writing any value to
            // FIFO_ST" (section 2.3.1.4), but table 37 has them as WC, which a
            // write of 1 to their bit clears. The model takes a write on which
            // the two agree.
            ST if self.errors[core] & !value == 0 => self.errors[core] = 0,
            ST => {
                let what = "a write to FIFO_ST that does not name every error flag that is set";
                return Err(Refused::Unmodelled(what));
            }
            WR => match &mut self.incoming[1 - core] {
                full if full.len() == WORDS => self.errors[core] |= WOF,
                fifo => fifo.push_back(value),
            },
            // Its type is RF in table 39, which does not say what a write does.
            RD => return Err(Refused::Unmodelled("a write to the read-only FIFO_RD")),
            _ => return Err(Refused::NoModel),
        }
        self.request(cx.cycle);
        Ok(())
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_arm::scs::exception::IRQ0;
    use microsim_asm::thumb_asm;
    use microsim_core::peripheral::Size;
    use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};

    use super::*;
    use crate::tests::{both_running, code, in_u1};

    const SIO: u32 = 0xD000_0000;
    /// Where the programs keep what they read, processor 1 from 0x80 on.
    const RAM: u32 = 0x2000_0000;

    fn peek(chip: &mut Standalone, address: u32) -> u32 {
        chip.read(address, Size::Word).unwrap()
    }

    fn unmodelled(what: &'static str) -> Fault {
        in_u1(ComponentFault::Peripheral {
            peripheral: "SIO".into(),
            fault: PeripheralFault::Unmodelled { what },
        })
    }

    /// Step until both cores wait in their last loop.
    fn settle(chip: &mut Standalone) {
        chip.run(400).unwrap();
    }

    /// Each FIFO passes eight words in order to the other processor, and its
    /// status tells both sides of the words and of the room.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f section 2.3.1.4: "Each FIFO is 32
    /// bits wide, and eight entries deep. One of the FIFOs can only be written
    /// by core 0, and read by core 1. The other can only be written by core 1,
    /// and read by core 0". Table 37: VLD, bit 0, "is 1 if this core's RX FIFO
    /// is not empty", and RDY, bit 1, "is 1 if this core's TX FIFO is not
    /// full". Table 17 has FIFO_ST, FIFO_WR and FIFO_RD at 0x050 to 0x058.
    #[test]
    fn each_fifo_passes_eight_words_in_order_to_the_other_processor() {
        // Each processor sends eight words of its own, waits until the other
        // has too, and reads eight. The status is taken at the start, with
        // both FIFOs full, and at the end.
        let mut chip = both_running(&code(thumb_asm!(
            "
                ldr r0, =0xD0000000
                ldr r1, [r0]
                ldr r2, =0x20000000
                lsls r1, r1, #7
                adds r2, r2, r1
                ldr r3, [r0, #0x50]
                str r3, [r2, #0x40]
                movs r4, #8
            1:  adds r1, r1, #1
                str r1, [r0, #0x54]
                subs r4, r4, #1
                bne 1b
                movs r4, #50
            2:  subs r4, r4, #1
                bne 2b
                ldr r3, [r0, #0x50]
                str r3, [r2, #0x44]
                movs r4, #50
            3:  subs r4, r4, #1
                bne 3b
                movs r4, #8
            4:  ldr r3, [r0, #0x58]
                stm r2!, {r3}
                subs r4, r4, #1
                bne 4b
                movs r4, #50
            5:  subs r4, r4, #1
                bne 5b
                ldr r3, [r0, #0x50]
                str r3, [r2, #0x28]
                b .
            "
        )));
        chip.run(1500).unwrap();
        for (at, from) in [(RAM, 0x80), (RAM + 0x80, 0)] {
            let words = [0, 1, 2, 3, 4, 5, 6, 7].map(|word| peek(&mut chip, at + 4 * word));
            assert_eq!(words, [1, 2, 3, 4, 5, 6, 7, 8].map(|word| from + word));
            assert_eq!(peek(&mut chip, at + 0x40), RDY, "empty");
            assert_eq!(peek(&mut chip, at + 0x44), VLD, "full");
            assert_eq!(peek(&mut chip, at + 0x48), RDY, "empty again");
        }
    }

    /// A write to a full FIFO is lost and sets WOF, for the processor that
    /// made it only.
    ///
    /// Section 2.3.1.4: "Writing to the outgoing FIFO while full, or reading
    /// from the incoming FIFO while empty, does not affect the FIFO state", "so
    /// a sticky error flag is raised". Table 37: WOF is bit 2.
    #[test]
    fn a_write_to_a_full_fifo_is_lost_and_sets_wof() {
        let mut chip = both_running(&code(thumb_asm!(
            "
                ldr r0, =0xD0000000
                ldr r1, [r0]
                cmp r1, #0
                beq .
                movs r2, #60
            1:  subs r2, r2, #1
                bne 1b
                ldr r3, [r0, #0x50]
                ldr r4, =0x20000000
            2:  ldr r5, [r0, #0x58]
                stm r4!, {r5}
                ldr r5, [r0, #0x50]
                lsrs r5, r5, #1
                bcs 2b
                b .
            "
        )));
        for word in 1..=9 {
            assert_eq!(chip.read(SIO + ST, Size::Word), Ok(if word < 9 { RDY } else { 0 }));
            chip.write(SIO + WR, Size::Word, word).unwrap();
        }
        assert_eq!(chip.read(SIO + ST, Size::Word), Ok(WOF));
        settle(&mut chip);
        assert_eq!(chip.core(1).r[3], RDY | VLD);
        assert_eq!(chip.core(1).r[4], RAM + 32, "eight words");
        assert_eq!(peek(&mut chip, RAM + 28), 8);
        assert_eq!(chip.read(SIO + ST, Size::Word), Ok(RDY | WOF), "sticky");
    }

    /// A read of an empty FIFO is a finding, and sets ROE if the finding is
    /// allowed.
    ///
    /// Section 2.3.1.4: "this does represent some loss of data or reception of
    /// invalid data by the software accessing the FIFO, so a sticky error flag
    /// is raised". What the data is, it does not say.
    /// Table 37: ROE is bit 3.
    #[test]
    fn a_read_of_an_empty_fifo_is_a_finding_and_sets_roe() {
        let mut chip = crate::tests::chip();
        let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) =
            chip.read(SIO + RD, Size::Word)
        else {
            panic!("no finding");
        };
        assert_eq!((kind, by), (FindingKind::UndefinedRegister, "the SIO's empty FIFO_RD"));

        let mut chip = crate::tests::chip();
        chip.sim.allow(FindingKind::UndefinedRegister);
        chip.read(SIO + RD, Size::Word).unwrap();
        assert_eq!(chip.read(SIO + ST, Size::Word), Ok(RDY | ROE));
    }

    /// The first read that processor 1 makes of its empty FIFO after a reset
    /// sets ROE and is no finding, and the second is one.
    ///
    /// The boot ROM of a B2 chip reads FIFO_RD at 0x14C, and at 0x14E FIFO_ST
    /// into the same register. Section 2.8.2: processor 1 can be there after
    /// a "system reset, or explicitly resetting just processor core 1".
    #[test]
    fn the_boot_roms_read_of_an_empty_fifo_is_no_finding() {
        const FRCE_OFF: u32 = 0x4001_0004;
        // Processor 1 reads FIFO_RD, and once more if the word at the start of
        // the SRAM is set.
        let mut chip = both_running(&code(thumb_asm!(
            "
                ldr r0, =0xD0000000
                ldr r1, [r0]
                cmp r1, #0
                beq .
                ldr r1, [r0, #0x58]
                ldr r7, [r0, #0x50]
                ldr r2, =0x20000000
            1:  ldr r3, [r2]
                cmp r3, #0
                beq 1b
                ldr r1, [r0, #0x58]
                b .
            "
        )));
        for _ in 0..2 {
            chip.run(40).unwrap();
            assert_eq!(chip.core(1).r[7], RDY | ROE);
            chip.core_mut(1).r[7] = 0;
            chip.write(FRCE_OFF, Size::Word, 1 << 16).unwrap();
            chip.write(FRCE_OFF, Size::Word, 0).unwrap();
        }
        chip.run(40).unwrap();
        chip.write(RAM, Size::Word, 1).unwrap();
        assert!(chip.run(40).is_err());
    }

    /// A write to FIFO_ST that names the error flags clears them, and one that
    /// leaves out a flag that is set is not modelled.
    ///
    /// Section 2.3.1.4: "The ROE and WOF flags are cleared by writing any value
    /// to FIFO_ST". Table 37 has them as WC, which appendix A.2.2 has as
    /// cleared by a write of 1. The two disagree on a write of 0, and
    /// no test on hardware settles it.
    #[test]
    fn a_write_that_names_the_error_flags_clears_them() {
        let mut chip = crate::tests::chip();
        chip.sim.allow(FindingKind::UndefinedRegister);
        chip.write(SIO + ST, Size::Word, 0).unwrap();
        chip.read(SIO + RD, Size::Word).unwrap();
        let what = "a write to FIFO_ST that does not name every error flag that is set";
        assert_eq!(chip.write(SIO + ST, Size::Word, WOF), Err(unmodelled(what)));
        assert_eq!(chip.read(SIO + ST, Size::Word), Ok(RDY | ROE));
        chip.write(SIO + ST, Size::Word, 0xFF).unwrap();
        assert_eq!(chip.read(SIO + ST, Size::Word), Ok(RDY));
    }

    /// A read of FIFO_WR and a write to FIFO_RD are not modelled.
    ///
    /// Tables 38 and 39 have the types WF and RF, and do not say what the other
    /// access does.
    #[test]
    fn the_fifos_ends_are_one_way() {
        let mut chip = crate::tests::chip();
        assert_eq!(
            chip.read(SIO + WR, Size::Word),
            Err(unmodelled("a read of the write-only FIFO_WR"))
        );
        assert_eq!(
            chip.write(SIO + RD, Size::Word, 0),
            Err(unmodelled("a write to the read-only FIFO_RD"))
        );
    }

    /// A word that waits requests the interrupt of the processor it is for, and
    /// an error flag that of the processor that has it.
    ///
    /// Section 2.3.1.4: "The SIO has a FIFO IRQ output for each core, mapped to
    /// system IRQ numbers 15 and 16", which "is the logical OR of the VLD, ROE
    /// and WOF bits in that core's FIFO_ST register". Section 2.3.2: "Each NVIC
    /// has the same interrupts routed to it", so each gets both.
    #[test]
    fn a_waiting_word_requests_the_readers_interrupt_and_an_error_its_own() {
        let program = code(thumb_asm!(
            "
                b .
            "
        ));
        let pending = |chip: &Standalone| {
            [0, 1].map(|core| {
                [15, 16].map(|line| u8::from(chip.core(core).scs.is_pending(IRQ0 + line)))
            })
        };
        let mut chip = both_running(&program);
        chip.run(10).unwrap();
        assert_eq!(pending(&chip), [[0, 0]; 2]);
        chip.write(SIO + WR, Size::Word, 1).unwrap();
        chip.run(4).unwrap();
        assert_eq!(pending(&chip), [[0, 1]; 2]);

        let mut chip = both_running(&program);
        chip.sim.allow(FindingKind::UndefinedRegister);
        chip.read(SIO + RD, Size::Word).unwrap();
        chip.run(4).unwrap();
        assert_eq!(pending(&chip), [[1, 0]; 2]);
    }

    /// The interrupt is over once the word is read and the flags are clear.
    ///
    /// Section 2.3.1.4: "the IRQ is asserted if any of these three bits is
    /// high, and clears again when they are all low".
    #[test]
    fn the_interrupt_is_over_once_the_word_is_read() {
        // Processor 1 takes one interrupt for each word it is sent: its handler
        // reads one word and counts in r7.
        let mut chip = both_running(&code(thumb_asm!(
            "
                ldr r0, =0xD0000000
                ldr r1, [r0]
                cmp r1, #0
                beq .
                ldr r2, =0x20000000     @ a vector table with the handler
                adr r3, 1f
                adds r3, r3, #1
                movs r4, #0x80
                str r3, [r2, r4]
                ldr r4, =0xE000ED08     @ VTOR
                str r2, [r4]
                ldr r4, =0xE000E100     @ NVIC_ISER
                ldr r5, =0x10000        @ interrupt 16
                str r5, [r4]
                b .
                .balign 4
            1:  ldr r6, [r0, #0x58]
                adds r7, r7, #1
                bx lr
            "
        )));
        chip.run(60).unwrap();
        for sent in 1..=3 {
            chip.write(SIO + WR, Size::Word, sent).unwrap();
            chip.run(60).unwrap();
            assert_eq!((chip.core(1).r[6], chip.core(1).r[7]), (sent, sent));
        }
    }

    /// A reset of the SIO through the power-on state machine empties the FIFOs
    /// and ends their interrupts, before anything touches the SIO again.
    ///
    /// Table 37: FIFO_ST resets to RDY.
    #[test]
    fn a_reset_of_the_sio_empties_the_fifos() {
        const PSM: u32 = 0x4001_0000;
        let mut chip = both_running(&code(thumb_asm!("b .")));
        chip.write(SIO + WR, Size::Word, 1).unwrap();
        // PROC0 is forced on, and the SIO and PROC1 off.
        chip.write(PSM, Size::Word, 1 << 15).unwrap();
        chip.write(PSM + 4, Size::Word, 1 << 14 | 1 << 16).unwrap();
        chip.write(PSM + 4, Size::Word, 0).unwrap();
        // What an NVIC has pending outlasts the request.
        let pending = |chip: &Standalone| chip.core(1).scs.is_pending(IRQ0 + 16);
        chip.run(4).unwrap();
        assert!(!pending(&chip), "processor 1 was reset too");
        chip.write(SIO + WR, Size::Word, 1).unwrap();
        chip.run(4).unwrap();
        assert!(pending(&chip));
        chip.write(PSM + 4, Size::Word, 1 << 14 | 1 << 16).unwrap();
        chip.write(PSM + 4, Size::Word, 0).unwrap();
        assert_eq!(chip.read(SIO + ST, Size::Word), Ok(RDY));
    }
}
