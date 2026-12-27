use std::fmt;

/// A counter kept by the applet. Reading does not reset it, and it may start at any
/// value, so compare two readings.
///
/// The widths come from the vendor's manual for this applet (document AW001882,
/// version 02, applet 2.4.8.0). `PulsesOut` starts again at 0 after 65535, which was
/// measured on a board. For the other counters without an overflow flag it is unknown
/// whether they start again or stay at their maximum.
/// [`Board::counter_maximum`](crate::Board::counter_maximum) asks the installed applet.
///
/// | Counter | Counting bits | Overflow flag | Scope |
/// | --- | --- | --- | --- |
/// | `PulsesOut`, `PulsesIn` | 16 | none | channel |
/// | `PacketBufferOverflows` | 12 | none | channel |
/// | `FramesLost`, `FramesCorrupt` | 24 | bit 24 | channel |
/// | `TriggerAcksMissing`, `TriggersSkipped` | 12 | bit 12 | CoaXPress connector |
/// | `ErrorsCorrected`, `ErrorsUncorrected` | 12 | bit 12 | CoaXPress connector |
/// | `CrcErrors` | 13 | none | CoaXPress connector |
///
/// For a connector, the reading is that of the camera's master link. The last three
/// concern packets that the board receives. Damage to a packet on its way to the camera,
/// such as a trigger, does not show in them. A camera can have counters of its own, see
/// [`Board::link_errors`](crate::Board::link_errors).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Counter {
    /// Pulses of the source selected by
    /// [`TRIGGER_OUT_STATISTICS_SOURCE`](crate::parameter::TRIGGER_OUT_STATISTICS_SOURCE).
    ///
    /// On a board that had sent pulses before, opening it raised the count by two. Later
    /// steps up to the start of the generator, and closing, added none. Take the first
    /// reading after acquisition has started and before the generator runs.
    PulsesOut,
    /// Pulses at the trigger input.
    PulsesIn,
    PacketBufferOverflows,
    /// Frames that never reached the applet.
    FramesLost,
    /// Frames delivered with damaged pixels.
    FramesCorrupt,
    /// Trigger packets that the camera did not acknowledge in time.
    ///
    /// A camera that never got the packet sends no image for this pulse. The next image has
    /// the next [`Frame::number`](crate::Frame::number) without a gap, so the numbers of two
    /// cameras no longer belong to the same pulses.
    ///
    /// This count alone does not tell that an image is missing. With two packets per pulse it
    /// also rose when none was. With one, as [`Board::open`](crate::Board::open) sets it, 8
    /// acknowledgements and 8 images were missing in 54,004 pulses of one trial. Compare the
    /// number of images with `PulsesOut`, and see
    /// [`Board::missed_events`](crate::Board::missed_events).
    TriggerAcksMissing,
    /// Triggers that the board did not send, because it was still sending the packet of the
    /// one before.
    TriggersSkipped,
    /// Errors in the header or trailer of received packets that the board corrected.
    ErrorsCorrected,
    /// Errors in the header or trailer of received packets that it could not correct.
    ErrorsUncorrected,
    /// Received stream and control packets whose checksum was wrong.
    CrcErrors,
}

/// The documented size of a [`Counter`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CounterWidth {
    pub bits: u32,
    /// The bit above the count tells that the count overflowed.
    pub overflow_flag: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Count {
    Valid(u32),
    /// The counter overflowed, which leaves its count without meaning.
    Overflowed,
}

impl Counter {
    pub const ALL: [Self; 10] = [
        Self::PulsesOut,
        Self::PulsesIn,
        Self::PacketBufferOverflows,
        Self::FramesLost,
        Self::FramesCorrupt,
        Self::TriggerAcksMissing,
        Self::TriggersSkipped,
        Self::ErrorsCorrected,
        Self::ErrorsUncorrected,
        Self::CrcErrors,
    ];

    /// The vendor's name for this counter.
    pub const fn name(self) -> &'static str {
        match self {
            Self::PulsesOut => "TriggerOutStatisticsPulseCount",
            Self::PulsesIn => "TriggerInStatisticsPulseCount",
            Self::PacketBufferOverflows => "SystemmonitorPacketbufferOverflowCount",
            Self::FramesLost => "CxpCameraFrameLostCount",
            Self::FramesCorrupt => "CxpCameraFrameCorruptCount",
            Self::TriggerAcksMissing => "CxpTriggerAckMissingCount",
            Self::TriggersSkipped => "CxpOvertriggerRequestPulseCount",
            Self::ErrorsCorrected => "CxpErrorCorrected",
            Self::ErrorsUncorrected => "CxpErrorUncorrected",
            Self::CrcErrors => "SystemmonitorRxPacketCrcErrorCount",
        }
    }

    /// The applet has one entry per connector, whichever channel the camera uses.
    pub(crate) const fn is_per_connector(self) -> bool {
        match self {
            Self::PulsesOut
            | Self::PulsesIn
            | Self::PacketBufferOverflows
            | Self::FramesLost
            | Self::FramesCorrupt => false,
            Self::TriggerAcksMissing
            | Self::TriggersSkipped
            | Self::ErrorsCorrected
            | Self::ErrorsUncorrected
            | Self::CrcErrors => true,
        }
    }

    pub const fn width(self) -> CounterWidth {
        let (bits, overflow_flag) = match self {
            Self::PulsesOut | Self::PulsesIn => (16, false),
            Self::PacketBufferOverflows => (12, false),
            Self::FramesLost | Self::FramesCorrupt => (24, true),
            Self::TriggerAcksMissing
            | Self::TriggersSkipped
            | Self::ErrorsCorrected
            | Self::ErrorsUncorrected => (12, true),
            Self::CrcErrors => (13, false),
        };
        CounterWidth {
            bits,
            overflow_flag,
        }
    }

    /// `None` if the register holds more than the documented width.
    pub(crate) fn decode(self, register: u32) -> Option<Count> {
        let width = self.width();
        match register >> width.bits {
            0 => Some(Count::Valid(register)),
            1 if width.overflow_flag => Some(Count::Overflowed),
            _ => None,
        }
    }
}

impl fmt::Display for Counter {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_register_is_read_within_its_documented_width() {
        for (counter, register, expected) in [
            (Counter::PulsesOut, 65_535, Some(Count::Valid(65_535))),
            (Counter::PulsesOut, 65_536, None),
            (
                Counter::PacketBufferOverflows,
                4_095,
                Some(Count::Valid(4_095)),
            ),
            (Counter::PacketBufferOverflows, 4_096, None),
            (
                Counter::FramesLost,
                0xff_ffff,
                Some(Count::Valid(0xff_ffff)),
            ),
            (Counter::FramesLost, 0x100_0003, Some(Count::Overflowed)),
            (Counter::FramesCorrupt, 0x200_0000, None),
            (Counter::TriggerAcksMissing, 0x1fff, Some(Count::Overflowed)),
            (Counter::TriggerAcksMissing, 0x2000, None),
            (Counter::TriggersSkipped, 0x1000, Some(Count::Overflowed)),
            (Counter::ErrorsCorrected, 0xfff, Some(Count::Valid(0xfff))),
            (Counter::ErrorsUncorrected, 0x1001, Some(Count::Overflowed)),
            (Counter::CrcErrors, 0x1fff, Some(Count::Valid(0x1fff))),
            (Counter::CrcErrors, 0x2000, None),
        ] {
            assert_eq!(counter.decode(register), expected, "{counter} {register}");
        }
    }
}
