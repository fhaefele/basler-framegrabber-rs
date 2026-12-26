use crate::board::{Board, Channel, lock};
use crate::error::{Error, Result, Value};
use crate::parameter::link_errors::{SELECTOR, VALUE};
use std::fmt;

/// The errors that one camera has counted on its side of the link, see
/// [`Board::link_errors`].
#[derive(Clone, Debug, PartialEq)]
pub struct LinkErrors {
    channel: u32,
    counts: Vec<LinkErrorCount>,
}

/// One of the counters.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct LinkErrorCount {
    /// The camera's own name for it.
    pub name: String,
    /// The value alone says little, see [`LinkErrors::since`]. If it could not be read, the
    /// error is [`Error::LinkErrorCount`].
    pub count: Result<u64>,
}

/// What happened between two readings of all counters, see [`LinkErrors::since`].
#[derive(Clone, Debug, PartialEq, Eq)]
#[must_use]
#[non_exhaustive]
pub enum LinkErrorDifference {
    /// The camera has no counters, so nobody knows how many errors it had.
    NoCounters,
    /// One entry for each counter, and at least one. No counter that was read both times fell.
    /// If an entry is `None`, that counter may have fallen, and then the numbers of the others
    /// are wrong too, see [`Restarted`](Self::Restarted).
    Rises(Vec<LinkErrorRise>),
    /// The counter `fell` is lower than before. The counters of a camera seem to begin anew
    /// together, so nothing is known about the others either, not even about one that has the
    /// same value as before.
    Restarted { fell: String },
    /// The readings are of two cameras.
    OtherCamera,
}

/// The errors that one counter counted between two readings.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct LinkErrorRise {
    /// The camera's own name for the counter.
    pub name: String,
    /// `None` if one of the two values could not be read.
    pub errors: Option<u64>,
}

impl fmt::Display for LinkErrorDifference {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Rises(rises) => {
                for (index, rise) in rises.iter().enumerate() {
                    let separator = if index == 0 { "" } else { ", " };
                    write!(f, "{separator}{rise}")?;
                }
                let unknown = rises.iter().filter(|rise| rise.errors.is_none()).count();
                if (1..rises.len()).contains(&unknown) {
                    f.write_str(", so the other numbers are not certain")?;
                }
                Ok(())
            }
            Self::NoCounters => {
                f.write_str("unknown, because the camera has no counters for errors of the link")
            }
            Self::Restarted { fell } => {
                write!(f, "unknown, because the counters began anew ({fell} fell)")
            }
            Self::OtherCamera => f.write_str("unknown, because the readings are of two cameras"),
        }
    }
}

impl fmt::Display for LinkErrorRise {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.errors {
            Some(errors) => write!(f, "{} {errors}", self.name),
            None => write!(f, "{} unknown because a reading failed", self.name),
        }
    }
}

impl LinkErrors {
    /// The DMA channel of the camera.
    pub fn channel(&self) -> u32 {
        self.channel
    }

    /// One entry for each counter that the camera has, in its own order. Empty if it has none.
    pub fn counts(&self) -> &[LinkErrorCount] {
        &self.counts
    }

    /// What the counters counted since an `earlier` reading of the same camera.
    ///
    /// Only this tells how good a link is, and the values alone do not even tell which of two
    /// links is worse. In one trial a counter stood at 140 on the camera that missed triggers and
    /// at 19,888 on the other one. During the next 5,000 images it rose by 668 on the first and
    /// not at all on the second.
    ///
    /// The counters seem to begin anew when the link comes up. This gives
    /// [`LinkErrorDifference::Restarted`], unless each counter that could be read has reached
    /// its earlier value again, which does not show. What a counter does at its largest value
    /// is not known.
    pub fn since(&self, earlier: &LinkErrors) -> LinkErrorDifference {
        if earlier.channel != self.channel {
            return LinkErrorDifference::OtherCamera;
        }
        if self.counts.is_empty() {
            return LinkErrorDifference::NoCounters;
        }
        let mut rises = vec![];
        for now in &self.counts {
            let before = earlier.counts.iter().find(|before| before.name == now.name);
            let name = now.name.clone();
            let errors = match (before.map(|before| &before.count), &now.count) {
                (Some(Ok(before)), Ok(now)) if now < before => {
                    return LinkErrorDifference::Restarted { fell: name };
                }
                (Some(Ok(before)), Ok(now)) => Some(now - before),
                _ => None,
            };
            rises.push(LinkErrorRise { name, errors });
        }
        LinkErrorDifference::Rises(rises)
    }
}

impl Board {
    /// Reads all counters that the camera has for errors on its side of the CoaXPress link.
    ///
    /// The board counts errors only in what it receives, with
    /// [`ErrorsCorrected`](crate::Counter::ErrorsCorrected),
    /// [`ErrorsUncorrected`](crate::Counter::ErrorsUncorrected) and
    /// [`CrcErrors`](crate::Counter::CrcErrors). A trigger that is lost on its way to the camera
    /// shows in [`TriggerAcksMissing`](crate::Counter::TriggerAcksMissing), but not what went
    /// wrong. These counters of the camera may show more. Which ones exist depends on the camera,
    /// and one without any gives an empty list. The vendor's description of a camera names them,
    /// but does not explain which event each one counts.
    ///
    /// Read them twice and use [`LinkErrors::since`]. A rise means something only over a time
    /// in which images were transferred: on one camera that missed triggers, a counter rose by
    /// 14 to 37 per second during recordings, in four settings by about 0.12 per image. It did
    /// not rise in the pauses of a few tenths of a second between them, while the channel was
    /// stopped. So 0 on an idle board does not show that a link is good.
    ///
    /// # When to call this
    ///
    /// Before the first pulse and after the last image. The channel may be started, and in
    /// one trial both cameras answered then. Nobody has tried it while pulses are sent. Each
    /// counter has to be selected in the camera first, so this sends several commands over the
    /// link that also carries the triggers, and it is not known whether that can disturb them.
    /// This call does not check whether a generator runs.
    ///
    /// Settings of this camera, and a start or stop of its channel, wait until this call ends.
    /// The first call for a camera also reads its description, which takes longer.
    ///
    /// # Errors
    ///
    /// A counter that cannot be read has its error in [`LinkErrorCount::count`], and the
    /// others are still read. This call itself fails if the counters cannot be listed, or if
    /// the camera's selection could not be set back to what it was. The selection has no
    /// effect on images.
    pub fn link_errors(&self, channel: u32) -> Result<LinkErrors> {
        let channel = self.channel(channel)?;
        let dma = channel.camera.dma;
        let mut control = lock(&channel.control);
        self.driver.ownership().usable()?;
        let names = match &control.link_error_names {
            Some(names) => names,
            None => {
                let names = self.link_error_names(channel)?;
                control.link_error_names.insert(names)
            }
        };
        if names.is_empty() {
            return Ok(LinkErrors {
                channel: dma,
                counts: vec![],
            });
        }
        let selected = self.load(channel, SELECTOR)?;
        let count = |name: &String| LinkErrorCount {
            name: name.clone(),
            count: self
                .link_error_count(channel, name)
                .map_err(|cause| Error::LinkErrorCount {
                    channel: dma,
                    name: name.clone(),
                    cause: Box::new(cause),
                }),
        };
        let counts = names.iter().map(count).collect();
        self.store(channel, SELECTOR, selected)?;
        Ok(LinkErrors {
            channel: dma,
            counts,
        })
    }

    fn link_error_count(&self, channel: &Channel, name: &str) -> Result<u64> {
        // Reads the selection back, so that no value gets the name of another.
        self.store(channel, SELECTOR, name.into())?;
        let count = self.load(channel, VALUE)?;
        count.try_into().map_err(|_| Error::UnexpectedValue {
            channel: channel.camera.dma,
            parameter: VALUE.name(),
            value: Value::Int(count),
        })
    }

    /// The vendor's library has no call that lists the values of an enumeration.
    fn link_error_names(&self, channel: &Channel) -> Result<Vec<String>> {
        let description = self.description(channel)?;
        let description = String::from_utf8_lossy(&description);
        // Otherwise an unusable or cut text would look like a camera without counters.
        for part in ["<RegisterDescription", "</RegisterDescription>"] {
            if !description.contains(part) {
                return Err(Error::UnexpectedValue {
                    channel: channel.camera.dma,
                    parameter: "camera description",
                    value: Value::Text(format!("a text without {part}")),
                });
            }
        }
        Ok(entries(&description, SELECTOR.name()))
    }
}

/// The names of the values that a GenICam description declares for an enumeration. Empty if
/// it does not have it. Reads only what this needs of XML.
fn entries(description: &str, enumeration: &str) -> Vec<String> {
    let mut found = vec![];
    let mut inside = false;
    let mut rest = description;
    while let Some((_, piece)) = rest.split_once('<') {
        if let Some(comment) = piece.strip_prefix("!--") {
            rest = comment.split_once("-->").map_or("", |(_, after)| after);
            continue;
        }
        let Some((tag, after)) = piece.split_once('>') else {
            break;
        };
        rest = after;
        let (element, attributes) = tag.split_once(char::is_whitespace).unwrap_or((tag, ""));
        match element {
            "Enumeration" => inside = attribute(attributes, "Name") == Some(enumeration),
            "/Enumeration" => inside = false,
            "EnumEntry" if inside => {
                found.extend(attribute(attributes, "Name").map(String::from));
            }
            _ => {}
        }
    }
    found
}

fn attribute<'a>(attributes: &'a str, name: &str) -> Option<&'a str> {
    let mut rest = attributes;
    while let Some((key, after)) = rest.split_once('=') {
        let after = after.trim_start();
        let quote = after.chars().next().filter(|c| matches!(c, '"' | '\''))?;
        let (value, next) = after[1..].split_once(quote)?;
        if key.trim() == name {
            return Some(value);
        }
        rest = next;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::driver::simulated::{Simulated, camera};
    use crate::parameter::Raw;
    use crate::{Library, Operation};
    use std::sync::Arc;
    use std::time::Duration;

    /// Two counters and what must not be taken for one.
    const DESCRIPTION: &str = r#"<?xml version="1.0"?><RegisterDescription ModelName="x">
<Enumeration Name="Other"><EnumEntry Name="Wrong"/></Enumeration>
<!-- <Enumeration Name="CxpErrorCounterSelector"><EnumEntry Name="Comment"/></Enumeration> -->
<Enumeration NameSpace="Standard" Name = 'CxpErrorCounterSelector'><DisplayName>a &lt; b</DisplayName>
  <EnumEntry DisplayName="Wrong" Name="First" NameSpace="Standard"><Value>0</Value></EnumEntry>
  <EnumEntry
    Name="Second"><Value>1</Value></EnumEntry>
</Enumeration>
<Enumeration Name="Last"><EnumEntry Name="Wrong"/></Enumeration></RegisterDescription>"#;

    fn set(sim: &Simulated, camera: usize, name: &str, count: i64) {
        let name = format!("CxpErrorCounterValue[{name}]");
        let features = &mut sim.state().cameras[camera].features;
        features.insert(name, Raw::Int(count));
    }

    /// Two cameras, on channel 1 and 0, whose selector is on the first counter.
    fn board() -> (Arc<Simulated>, Board) {
        let sim = Simulated::new(vec![camera("cam-x", 1, 0), camera("cam-y", 0, 3)]);
        sim.state().xml = DESCRIPTION.into();
        for camera in [0, 1] {
            set(&sim, camera, "First", 5);
            set(&sim, camera, "Second", 20_000);
            let selector = ("CxpErrorCounterSelector".into(), Raw::Text("First".into()));
            sim.state().cameras[camera].features.extend([selector]);
        }
        let board = Board::open_with(sim.clone(), None, &[]).unwrap();
        sim.take_steps();
        (sim, board)
    }

    fn rise(name: &str, errors: u64) -> LinkErrorRise {
        LinkErrorRise {
            name: name.into(),
            errors: Some(errors),
        }
    }

    fn selected(sim: &Simulated) -> Raw {
        sim.state().cameras[0].features["CxpErrorCounterSelector"].clone()
    }

    fn values(errors: &LinkErrors) -> Vec<(&str, Option<u64>)> {
        let counts = errors.counts().iter();
        counts
            .map(|count| (&*count.name, count.count.clone().ok()))
            .collect()
    }

    #[test]
    fn every_counter_is_read_by_name_and_the_selection_comes_back() {
        let (sim, board) = board();
        board.start(1, 3).unwrap();
        sim.take_steps();
        for round in 0..2 {
            let errors = board.link_errors(1).unwrap();
            assert_eq!(errors.channel(), 1);
            assert_eq!(
                values(&errors),
                [("First", Some(5)), ("Second", Some(20_000))]
            );
            assert_eq!(selected(&sim), Raw::Text("First".into()));
            let steps = sim.take_steps();
            let writes = |step: &&crate::driver::simulated::Step| {
                step.operation == Operation::WriteParameter
            };
            let writes: Vec<_> = steps.iter().filter(writes).collect();
            assert_eq!(writes.len(), 3);
            for write in writes {
                assert!(write.detail.starts_with("CxpErrorCounterSelector "));
            }
            // The description does not change, and it is long.
            let reads = steps
                .iter()
                .filter(|step| step.operation == Operation::ReadCameraXml);
            assert_eq!(reads.count(), if round == 0 { 2 } else { 0 });
        }
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn a_camera_without_counters_is_no_error_but_an_unusable_description_is() {
        let (sim, board) = board();
        sim.state().xml = b"\0\0PK".into();
        let unusable = board.link_errors(1);
        assert!(
            matches!(
                unusable,
                Err(Error::UnexpectedValue {
                    channel: 1,
                    parameter: "camera description",
                    ..
                })
            ),
            "{unusable:?}"
        );
        sim.state().xml = b"<RegisterDescription></RegisterDescription>".into();
        sim.take_steps();
        let errors = board.link_errors(1).unwrap();
        assert_eq!(errors.counts(), []);
        let difference = board.link_errors(1).unwrap().since(&errors);
        assert_eq!(difference, LinkErrorDifference::NoCounters);
        assert_eq!(
            difference.to_string(),
            "unknown, because the camera has no counters for errors of the link"
        );
        assert_eq!(sim.count_steps(Operation::ReadParameter), 0);
        assert_eq!(sim.count_steps(Operation::WriteParameter), 0);
    }

    #[test]
    fn a_failure_names_its_counter_and_the_others_are_read() {
        let (sim, board) = board();
        let before = board.link_errors(1).unwrap();
        let value = "CxpErrorCounterValue[First]";
        sim.state().cameras[0].features.remove(value);
        let errors = board.link_errors(1).unwrap();
        assert_eq!(values(&errors), [("First", None), ("Second", Some(20_000))]);
        let error = errors.counts()[0].count.clone().unwrap_err().to_string();
        assert!(
            error.contains("First") && error.contains("CxpErrorCounterValue"),
            "{error}"
        );
        assert_eq!(selected(&sim), Raw::Text("First".into()));
        let unknown = LinkErrorRise {
            name: "First".into(),
            errors: None,
        };
        let difference = errors.since(&before);
        assert_eq!(
            difference.to_string(),
            "First unknown because a reading failed, Second 0, so the other numbers are not certain"
        );
        assert_eq!(
            difference,
            LinkErrorDifference::Rises(vec![unknown, rise("Second", 0)])
        );

        // A count is never taken for that of another counter.
        set(&sim, 0, "First", -1);
        assert_eq!(values(&board.link_errors(1).unwrap())[0], ("First", None));
        set(&sim, 0, "First", 5);
        let stuck = (1, "CxpErrorCounterSelector".to_owned());
        sim.state().stuck.insert(stuck, Raw::Text("Second".into()));
        let errors = board.link_errors(1).unwrap();
        assert_eq!(values(&errors), [("First", None), ("Second", Some(20_000))]);
    }

    #[test]
    fn a_selection_that_does_not_come_back_is_an_error() {
        let (sim, board) = board();
        board.link_errors(1).unwrap();
        // After the selection was read, and both counters were selected, checked and read.
        sim.fail_call(7, -1015);
        assert_eq!(
            board.link_errors(1),
            Err(Error::Rejected {
                channel: 1,
                parameter: "CxpErrorCounterSelector",
                requested: Value::Text("First".into()),
                fault: crate::driver::simulated::fault(
                    Operation::WriteParameter,
                    Library::SisoGenicam,
                    -1015
                ),
            })
        );
    }

    #[test]
    fn no_difference_is_known_if_one_counter_fell() {
        let (sim, board) = board();
        let read = |first, second| {
            set(&sim, 0, "First", first);
            set(&sim, 0, "Second", second);
            board.link_errors(1).unwrap()
        };
        let before = read(0, 20_000);
        assert_eq!(
            read(26, 20_000).since(&before),
            LinkErrorDifference::Rises(vec![rise("First", 26), rise("Second", 0)])
        );
        // They began anew. The first one was 0 before and is again, or has risen since.
        for first in [0, 26] {
            let fell = "Second".into();
            assert_eq!(
                read(first, 3_000).since(&before),
                LinkErrorDifference::Restarted { fell }
            );
        }
        let other = board.link_errors(0).unwrap();
        assert_eq!(other.since(&before), LinkErrorDifference::OtherCamera);
    }

    #[test]
    fn a_cut_description_does_not_look_like_a_camera_without_counters() {
        let (sim, board) = board();
        let end = DESCRIPTION.find("<Enumeration").unwrap();
        sim.state().xml = DESCRIPTION[..end].into();
        let cut = board.link_errors(1);
        assert!(matches!(cut, Err(Error::UnexpectedValue { .. })), "{cut:?}");
        sim.state().xml = DESCRIPTION.into();
        assert_eq!(board.link_errors(1).unwrap().counts().len(), 2);
    }

    #[test]
    fn a_second_reading_waits_for_the_first() {
        let (sim, board) = board();
        std::thread::scope(|scope| {
            // Between the selection of a counter and its value.
            let hold = sim.hold(Operation::ReadParameter);
            let first = scope.spawn(|| board.link_errors(1).unwrap());
            hold.reached();
            let second = scope.spawn(|| board.link_errors(1).unwrap());
            std::thread::sleep(Duration::from_millis(50));
            assert!(!second.is_finished(), "it can select another counter");
            drop(hold);
            for reading in [first, second] {
                assert_eq!(
                    values(&reading.join().unwrap()),
                    [("First", Some(5)), ("Second", Some(20_000))]
                );
            }
        });
        assert_eq!(selected(&sim), Raw::Text("First".into()));
    }

    #[test]
    fn nothing_is_selected_on_an_unusable_board() {
        let (sim, board) = board();
        board.start(0, 3).unwrap();
        sim.fail(Operation::StopDma, 0, -2042);
        board.stop(0).unwrap_err();
        sim.take_steps();
        let refused = board.link_errors(1);
        assert!(
            matches!(refused, Err(Error::BoardUnusable { .. })),
            "{refused:?}"
        );
        assert_eq!(sim.take_steps(), []);
        board.close().unwrap_err();
    }
}
