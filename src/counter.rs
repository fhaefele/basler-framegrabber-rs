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
/// | `TriggerAcksMissing` | 12 | bit 12 | CoaXPress connector |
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
    /// This count alone does not tell that an image is missing, because it also rose when
    /// none was. Compare the number of images with `PulsesOut`, and see
    /// [`Board::missed_events`](crate::Board::missed_events).
    TriggerAcksMissing,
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
    pub const ALL: [Self; 6] = [
        Self::PulsesOut,
        Self::PulsesIn,
        Self::PacketBufferOverflows,
        Self::FramesLost,
        Self::FramesCorrupt,
        Self::TriggerAcksMissing,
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
        }
    }

    pub const fn width(self) -> CounterWidth {
        let (bits, overflow_flag) = match self {
            Self::PulsesOut | Self::PulsesIn => (16, false),
            Self::PacketBufferOverflows => (12, false),
            Self::FramesLost | Self::FramesCorrupt => (24, true),
            Self::TriggerAcksMissing => (12, true),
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
        ] {
            assert_eq!(counter.decode(register), expected, "{counter} {register}");
        }
    }
}
