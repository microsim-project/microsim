//! The silicon errata of the tinyAVR 0-, 1- and 2-series, by chip and silicon
//! revision.
//!
//! An erratum is modelled in the peripheral that it is of, which asks
//! [`Errata::has`] where the silicon does otherwise than its datasheet. Those
//! that every revision of every chip of a series has are not here: the models
//! have them without asking. The documents number the errata differently, so
//! that faults and findings name them by their titles.
//!
//! # Not modelled
//!
//! - The false triggers of the analog comparator, and its coupling through the
//!   pins.
//! - The drift of the 16/20 MHz oscillator "at High Supply and High
//!   Temperature", as the simulation has no temperature.
//! - "IDD Power-Down Current Consumption", as the simulation has no currents.
//! - "The Temperature Sensor is Not Calibrated on Parts with Date Code 727, 728
//!   and 1728", as no document says what TEMPSENSE0 and TEMPSENSE1 read there.
//! - "ADC Wake-Up with WCMP": the ADC starts anew after standby mode whatever
//!   wakes the chip.

/// An erratum that some of the silicon has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Erratum {
    /// "AC Interrupt Flag Not Set Unless Interrupt is Enabled".
    AcFlag,
    /// "SAMPDLY and ASDV Does Not Work Together With SAMPLEN".
    AdcSampleLength,
    /// "Pending Event Stuck When Disabling the ADC".
    AdcPendingEvent,
    /// "ADC Interrupt Flags Cleared When Reading RESH".
    AdcResultHigh,
    /// "Changing ADC Control Bits During Free-Running Mode not Working".
    AdcFreeRunning,
    /// "Low Latency Mode Must Be Set Before Changing ADC Configuration".
    AdcLowLatency,
    /// "The PGA Initialization Delay Does Not Work Outside Low Latency Mode".
    AdcAmplifierDelay,
    /// "Connecting LUTs in Linked Mode Requires OUTEN Set to '1'".
    CclLink,
    /// "D-latch is Not Functional".
    CclLatch,
    /// "Running CRC Scan on Part of The Flash is Non-Functional".
    CrcscanPart,
    /// "Wrong Reset Value of NVMCTRL.CTRLA Register".
    NvmctrlCommand,
    /// "Selecting Alternative Output Pin for TCA0 Waveform Output 0-2 also
    /// Changes Waveform Output 3-5".
    PortmuxWaveforms,
    /// "Write Operation Lost if Consecutive Writes to Specific Address Spaces".
    LostWrite,
    /// "Any Write to the RTC.CTRLA Register Resets the RTC and PIT Prescaler".
    RtcPrescaler,
    /// Of [`Erratum::RtcPrescaler`], that "the next count occurs ½ prescaler
    /// period after the reset", which DS80000886C does not say.
    RtcHalfPeriod,
    /// "Disabling the RTC Stops the PIT".
    RtcStopsPit,
    /// "The TCB Interrupt Flag is Cleared When Reading CCMPH".
    TcbCaptureHigh,
    /// "TCB Input Capture Frequency and Pulse-Width Measurement Mode Not
    /// Working with Prescaled Clock".
    TcbPrescaledClock,
    /// "TCD Auto-Update Not Working".
    TcdAutoUpdate,
    /// "TCD Event Output Lines May Give False Events".
    TcdFalseEvents,
    /// "TWI Smart Mode Gives Extra Clock Pulse".
    TwiExtraPulse,
    /// "The TWI Master Enable Quick Command is Not Accessible".
    TwiQuickCommand,
    /// "TWI Master Mode Wrongly Detects the Start Bit as a Stop Bit".
    TwiStart,
    /// "TIMEOUT Bits in the TWI.MCTRLA Register are Not Accessible".
    TwiTimeOut,
    /// "Frame Error on a Previous Message May Cause False Start Bit Detection".
    UsartFalseStart,
    /// "Full Range Duty Cycle Not Supported When Validating LIN Sync Field".
    UsartSyncField,
    /// "Receiver Non-Functional after Detection of Inconsistent Synchronization
    /// Field".
    UsartDeafAfterSync,
    /// "Open-Drain Mode Does not Work When TXD Is Configured as Output", of the
    /// 2-series. Every chip of the others has it.
    UsartOpenDrain,
    /// "Start-of-Frame Detection Can Unintentionally Be Triggered in Active
    /// Mode".
    UsartStartOfFrame,
}

use Erratum::{
    AcFlag, AdcAmplifierDelay, AdcFreeRunning, AdcLowLatency, AdcPendingEvent, AdcResultHigh,
    AdcSampleLength, CclLatch, CclLink, CrcscanPart, LostWrite, NvmctrlCommand, PortmuxWaveforms,
    RtcHalfPeriod, RtcPrescaler, RtcStopsPit, TcbCaptureHigh, TcbPrescaledClock, TcdAutoUpdate,
    TcdFalseEvents, TwiExtraPulse, TwiQuickCommand, TwiStart, TwiTimeOut, UsartDeafAfterSync,
    UsartFalseStart, UsartOpenDrain, UsartStartOfFrame, UsartSyncField,
};

/// Each erratum of a document with the silicon revisions that have it.
type Table = &'static [(Erratum, &'static str)];

/// The tables with the chips that each is of. A chip may have several.
const TABLES: &[(&[&str], Table)] = &[
    (&["ATtiny212", "ATtiny214", "ATtiny412", "ATtiny414", "ATtiny416"], ATTINY212_214_412_414_416),
    (&["ATtiny214", "ATtiny414", "ATtiny416"], ATTINY214_414_416),
    (&["ATtiny417", "ATtiny814", "ATtiny816", "ATtiny817"], ATTINY417_814_816_817),
    (&["ATtiny1614", "ATtiny1616", "ATtiny1617"], ATTINY1614_1616_1617),
    (&["ATtiny3216", "ATtiny3217"], ATTINY3216_3217),
    (&["ATtiny202", "ATtiny204", "ATtiny402", "ATtiny404", "ATtiny406"], ATTINY202_204_402_404_406),
    (
        &["ATtiny804", "ATtiny806", "ATtiny807", "ATtiny1604", "ATtiny1606", "ATtiny1607"],
        ATTINY804_806_807_1604_1606_1607,
    ),
    (&["ATtiny1624", "ATtiny1626", "ATtiny1627"], ATTINY1624_1626_1627),
    (
        &["ATtiny424", "ATtiny426", "ATtiny427", "ATtiny824", "ATtiny826", "ATtiny827"],
        ATTINY424_426_427_824_826_827,
    ),
    (&["ATtiny3224", "ATtiny3226", "ATtiny3227"], ATTINY3224_3226_3227),
];

/// DS80000933D chapter 1, but for the erratum that those with 8 pins do not
/// have.
const ATTINY212_214_412_414_416: Table = &[
    (AcFlag, "A"),
    (AdcSampleLength, "A"),
    (AdcPendingEvent, "ABC"),
    (AdcResultHigh, "A"),
    (AdcFreeRunning, "A"),
    (CclLink, "ABC"),
    (CclLatch, "ABC"),
    (LostWrite, "ABC"),
    (NvmctrlCommand, "ABC"),
    (RtcPrescaler, "ABC"),
    (RtcHalfPeriod, "ABC"),
    (RtcStopsPit, "ABC"),
    (TcbCaptureHigh, "A"),
    (TcbPrescaledClock, "A"),
    (TwiTimeOut, "A"),
    (TwiStart, "A"),
    (TwiExtraPulse, "A"),
    (TwiQuickCommand, "A"),
    (UsartFalseStart, "ABC"),
    (UsartSyncField, "ABC"),
];

/// DS80000933D section 2.7.1, which is "Not applicable to 8-pin devices".
const ATTINY214_414_416: Table = &[(PortmuxWaveforms, "ABC")];

/// DS80000934B chapter 1. Revision B is the only one.
const ATTINY417_814_816_817: Table = &[
    (AcFlag, "B"),
    (AdcPendingEvent, "B"),
    (AdcResultHigh, "B"),
    (AdcFreeRunning, "B"),
    (CclLink, "B"),
    (CclLatch, "B"),
    (LostWrite, "B"),
    (NvmctrlCommand, "B"),
    (RtcPrescaler, "B"),
    (RtcHalfPeriod, "B"),
    (RtcStopsPit, "B"),
    (TcbCaptureHigh, "B"),
    (TcbPrescaledClock, "B"),
    (TcdAutoUpdate, "B"),
    (TcdFalseEvents, "B"),
    (TwiTimeOut, "B"),
    (TwiStart, "B"),
    (TwiExtraPulse, "B"),
    (TwiQuickCommand, "B"),
    (UsartFalseStart, "B"),
    (UsartSyncField, "B"),
];

/// DS80000886C table 2-1.
const ATTINY1614_1616_1617: Table = &[
    (AcFlag, "AB"),
    (AdcSampleLength, "AB"),
    (AdcPendingEvent, "AB"),
    (AdcResultHigh, "AB"),
    (AdcFreeRunning, "AB"),
    (CclLink, "AB"),
    (CclLatch, "AB"),
    (RtcPrescaler, "AB"),
    (RtcStopsPit, "AB"),
    (TcbCaptureHigh, "AB"),
    (TcbPrescaledClock, "AB"),
    (TcdFalseEvents, "AB"),
    (TcdAutoUpdate, "A"),
    (TwiTimeOut, "AB"),
    (TwiStart, "AB"),
    (TwiExtraPulse, "AB"),
    (TwiQuickCommand, "AB"),
    (UsartFalseStart, "AB"),
    (UsartSyncField, "AB"),
];

/// DS80000887C chapter 1. Revision B "was never released to production".
const ATTINY3216_3217: Table = &[
    (AdcPendingEvent, "A"),
    (CclLink, "A"),
    (CclLatch, "A"),
    (LostWrite, "AC"),
    (NvmctrlCommand, "AC"),
    (RtcPrescaler, "A"),
    (RtcHalfPeriod, "A"),
    (RtcStopsPit, "A"),
    (UsartFalseStart, "A"),
    (UsartSyncField, "A"),
    (UsartStartOfFrame, "C"),
    (UsartDeafAfterSync, "C"),
];

/// DS80000956C chapter 1. Unlike DS80000933D, it gives the chips with 8 pins
/// the erratum of PORTMUX too.
const ATTINY202_204_402_404_406: Table = &[
    (AdcPendingEvent, "BC"),
    (CclLink, "BC"),
    (CclLatch, "BC"),
    (LostWrite, "BC"),
    (NvmctrlCommand, "BC"),
    (PortmuxWaveforms, "BC"),
    (RtcPrescaler, "BC"),
    (RtcHalfPeriod, "BC"),
    (RtcStopsPit, "BC"),
    (UsartFalseStart, "BC"),
    (UsartSyncField, "BC"),
];

/// DS80000951A chapter 1. Revision A is the only one.
const ATTINY804_806_807_1604_1606_1607: Table = &[
    (AdcPendingEvent, "A"),
    (CclLink, "A"),
    (CclLatch, "A"),
    (RtcPrescaler, "A"),
    (RtcStopsPit, "A"),
    (UsartStartOfFrame, "A"),
];

/// DS80000902F chapter 1. Revision E is the only one.
const ATTINY1624_1626_1627: Table = &[
    (NvmctrlCommand, "E"),
    (UsartOpenDrain, "E"),
    (UsartStartOfFrame, "E"),
    (UsartDeafAfterSync, "E"),
];

/// DS80000955D chapter 1. Revision A is the only one.
const ATTINY424_426_427_824_826_827: Table =
    &[(NvmctrlCommand, "A"), (UsartStartOfFrame, "A"), (UsartDeafAfterSync, "A")];

/// DS40002342C chapter 1. Revision A is the only one.
const ATTINY3224_3226_3227: Table = &[
    (AdcLowLatency, "A"),
    (AdcAmplifierDelay, "A"),
    (CrcscanPart, "A"),
    (LostWrite, "A"),
    (NvmctrlCommand, "A"),
    (UsartStartOfFrame, "A"),
    (UsartDeafAfterSync, "A"),
];

/// The errata that a chip has, one bit each.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Errata(u32);

impl Errata {
    /// Those of the silicon revision `revision` of `chip`, or that its document
    /// is not known.
    pub fn of(chip: &str, revision: &str) -> Result<Errata, String> {
        let mut tables = TABLES.iter().filter(|(chips, _)| chips.contains(&chip)).peekable();
        if tables.peek().is_none() {
            return Err(format!("the errata of {chip} are not known"));
        }
        let listed = tables.flat_map(|(_, table)| *table);
        let had = listed.filter(|(_, revisions)| revisions.contains(revision));
        Ok(had.fold(Errata(0), |errata, &(erratum, _)| errata.with(erratum)))
    }

    pub fn has(self, erratum: Erratum) -> bool {
        self.0 >> erratum as u32 & 1 != 0
    }

    #[must_use]
    pub fn with(self, erratum: Erratum) -> Errata {
        Errata(self.0 | 1 << erratum as u32)
    }

    /// For the tests of what the silicon does without the erratum.
    #[cfg(test)]
    #[must_use]
    pub fn without(self, erratum: Erratum) -> Errata {
        Errata(self.0 & !(1 << erratum as u32))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// DS80000886C table 2-1: revision A alone has the erratum of AUPDATE, and
    /// both have that of LINK.
    #[test]
    fn a_revision_has_the_errata_that_its_document_lists() {
        let has = |revision, erratum| Errata::of("ATtiny1614", revision).unwrap().has(erratum);
        assert!(has("A", TcdAutoUpdate) && !has("B", TcdAutoUpdate));
        assert!(has("A", CclLink) && has("B", CclLink));
        assert!(!has("B", LostWrite));
    }

    /// DS80000934B chapter 1 has neither the erratum of SAMPLEN nor that of the
    /// start-of-frame detection.
    #[test]
    fn a_chip_has_no_errata_that_its_document_leaves_out() {
        let errata = Errata::of("ATtiny817", "B").unwrap();
        assert!(errata.has(LostWrite) && errata.has(TcdAutoUpdate));
        assert!(!errata.has(AdcSampleLength) && !errata.has(UsartStartOfFrame));
    }

    /// DS80000887C chapter 1.
    #[test]
    fn a_later_revision_may_have_an_erratum_that_the_first_has_not() {
        let has = |revision, erratum| Errata::of("ATtiny3217", revision).unwrap().has(erratum);
        assert!(!has("A", UsartStartOfFrame) && has("C", UsartStartOfFrame));
        assert!(has("A", RtcStopsPit) && !has("C", RtcStopsPit));
        assert!(has("A", LostWrite) && has("C", LostWrite));
    }

    /// DS80000933D chapter 1 and section 2.7.1.
    #[test]
    fn the_erratum_of_portmux_is_not_that_of_a_chip_with_8_pins() {
        for (chip, expected) in [("ATtiny212", false), ("ATtiny412", false), ("ATtiny416", true)] {
            for revision in ["A", "B", "C"] {
                let errata = Errata::of(chip, revision).unwrap();
                assert_eq!(errata.has(PortmuxWaveforms), expected, "{chip} {revision}");
                assert!(errata.has(CclLink) && !errata.has(TcdAutoUpdate), "{chip} {revision}");
                assert_eq!(errata.has(TwiStart), revision == "A", "{chip} {revision}");
            }
        }
    }

    /// DS80000951A chapter 1, and section 2.5.2, which does not say when the
    /// next count occurs.
    #[test]
    fn the_chips_of_the_0_series_have_the_errata_of_their_document() {
        let errata = Errata::of("ATtiny1607", "A").unwrap();
        for erratum in
            [AdcPendingEvent, CclLink, CclLatch, RtcPrescaler, RtcStopsPit, UsartStartOfFrame]
        {
            assert!(errata.has(erratum), "{erratum:?}");
        }
        for erratum in [LostWrite, PortmuxWaveforms, RtcHalfPeriod, TwiStart, UsartFalseStart] {
            assert!(!errata.has(erratum), "{erratum:?}");
        }
    }

    /// DS80000956C chapter 1, and section 2.6.1, which leaves out no chip.
    #[test]
    fn the_chips_of_the_0_series_with_8_pins_have_the_erratum_of_portmux() {
        for chip in ["ATtiny202", "ATtiny204", "ATtiny402", "ATtiny404", "ATtiny406"] {
            for revision in ["B", "C"] {
                let errata = Errata::of(chip, revision).unwrap();
                for erratum in
                    [PortmuxWaveforms, LostWrite, RtcPrescaler, RtcHalfPeriod, UsartFalseStart]
                {
                    assert!(errata.has(erratum), "{chip} {revision} {erratum:?}");
                }
                assert!(!errata.has(UsartStartOfFrame) && !errata.has(TwiStart), "{chip}");
            }
        }
    }

    /// Chapter 1 of DS80000902F, DS80000955D and DS40002342C.
    #[test]
    fn the_chips_of_the_2_series_have_the_errata_of_their_documents() {
        let common =
            Errata(0).with(NvmctrlCommand).with(UsartStartOfFrame).with(UsartDeafAfterSync);
        let of_32_kb = [AdcLowLatency, AdcAmplifierDelay, CrcscanPart, LostWrite];
        for pins in [4, 6, 7] {
            let of = |flash: u32, revision| Errata::of(&format!("ATtiny{flash}2{pins}"), revision);
            assert_eq!(of(16, "E").unwrap(), common.with(UsartOpenDrain));
            assert_eq!(of(4, "A").unwrap(), common);
            assert_eq!(of(8, "A").unwrap(), common);
            assert_eq!(of(32, "A").unwrap(), of_32_kb.into_iter().fold(common, Errata::with));
        }
    }

    #[test]
    fn a_chip_without_a_document_is_refused() {
        let why = Errata::of("ATtiny3228", "A").unwrap_err();
        assert!(why.contains("ATtiny3228"), "{why}");
    }

    /// DS80000933D section 2.6.1, DS80000934B section 2.6.1, DS80000887C
    /// section 2.5.1 and DS80000956C section 2.5.1. DS80000886C and DS80000951A
    /// do not have it.
    #[test]
    fn the_erratum_of_nvmctrl_is_that_of_every_revision_of_some_chips() {
        for (chip, revisions, expected) in [
            ("ATtiny212", "ABC", true),
            ("ATtiny416", "ABC", true),
            ("ATtiny817", "B", true),
            ("ATtiny3217", "AC", true),
            ("ATtiny402", "BC", true),
            ("ATtiny1614", "AB", false),
            ("ATtiny1607", "A", false),
        ] {
            for revision in revisions.chars() {
                let errata = Errata::of(chip, &revision.to_string()).unwrap();
                assert_eq!(errata.has(NvmctrlCommand), expected, "{chip} {revision}");
            }
        }
    }
}
