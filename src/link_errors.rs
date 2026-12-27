use crate::board::{Board, Channel, lock};
use crate::error::{Error, Result, Value};
use crate::parameter::link_errors::{SELECTOR, VALUE};
use roxmltree::{Document, Node, ParsingOptions};
use std::fmt;

/// Many times what the cameras measured have: 1 MB of description with about 60,000 nodes, and
/// 3 counters with names of up to 30 bytes. One node takes less than 100 bytes of memory.
const MAX_NODES: u32 = 500_000;
/// Without its children. The longest one of those cameras has about 600.
const MAX_ELEMENT_BYTES: usize = 16 * 1024;
const MAX_COUNTERS: usize = 64;
const MAX_NAME_BYTES: usize = 128;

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
    /// Before the first pulse and after the last image. On hardware it was only tried then,
    /// with two cameras whose channels were started, and on an idle board. Nothing is proven
    /// about a call while pulses are sent or images are transferred. Each counter has to be
    /// selected in the camera first, so this sends several commands over the link that also
    /// carries the triggers, and it is not known whether that can disturb triggers or images.
    /// This call does not check whether a generator runs, nor does it keep one from starting.
    ///
    /// Settings of this camera, and a start or stop of its channel, wait until this call ends.
    /// The first call for a camera also reads its description, which takes longer.
    ///
    /// # Errors
    ///
    /// A counter that cannot be read has its error in [`LinkErrorCount::count`], and the
    /// others are still read. This call itself fails if the counters cannot be listed, or if
    /// the camera's selection could not be set back to what it was. The selection has no
    /// effect on images. If the board becomes unusable meanwhile, no more counters are read,
    /// but the selection is still set back.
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
        let (mut counts, mut unusable) = (vec![], None);
        for name in names {
            // Another channel may have made the board unusable meanwhile.
            if let Err(error) = self.driver.ownership().usable() {
                unusable = Some(error);
                break;
            }
            let count = self.link_error_count(channel, name);
            counts.push(LinkErrorCount {
                name: name.clone(),
                count: count.map_err(|cause| Error::LinkErrorCount {
                    channel: dma,
                    name: name.clone(),
                    cause: Box::new(cause),
                }),
            });
        }
        // On an unusable board too, because the camera outlives this process.
        let restored = match counts.is_empty() {
            true => Ok(()),
            false => self.store(channel, SELECTOR, selected).map(drop),
        };
        match unusable {
            Some(error) => return Err(error.with_failures(Vec::from_iter(restored.err()))),
            None => restored?,
        }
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
        counter_names(&self.description(channel)?).map_err(|reason| Error::UnexpectedValue {
            channel: channel.camera.dma,
            parameter: "camera description",
            value: Value::Text(reason),
        })
    }
}

/// The names of the counters that a camera's description declares. Empty if it has none. A
/// damaged description must be an error, or it would look like a camera without counters.
fn counter_names(description: &[u8]) -> std::result::Result<Vec<String>, String> {
    let text = str::from_utf8(description).map_err(|error| error.to_string())?;
    // The time for the attributes of one element grows with the square of their number.
    if text
        .split('<')
        .any(|element| element.len() > MAX_ELEMENT_BYTES)
    {
        return Err(format!(
            "an element has more than {MAX_ELEMENT_BYTES} bytes"
        ));
    }
    let options = ParsingOptions {
        nodes_limit: MAX_NODES,
        ..ParsingOptions::default()
    };
    let document =
        Document::parse_with_options(text, options).map_err(|error| error.to_string())?;
    let root = document.root_element();
    if root.tag_name().name() != "RegisterDescription" {
        return Err("its root is not RegisterDescription".into());
    }
    let selector = |node: &Node| {
        node.tag_name().name() == "Enumeration" && node.attribute("Name") == Some(SELECTOR.name())
    };
    let entries = root.descendants().filter(selector);
    let entries = entries.flat_map(|selector| selector.children());
    let mut names: Vec<String> = vec![];
    for entry in entries.filter(|node| node.tag_name().name() == "EnumEntry") {
        let name = entry.attribute("Name").unwrap_or_default();
        if !(1..=MAX_NAME_BYTES).contains(&name.len()) {
            return Err(format!("a counter has a name of {} bytes", name.len()));
        }
        if names.iter().any(|known| known == name) {
            return Err(format!("two counters have the name {name}"));
        }
        if names.len() == MAX_COUNTERS {
            return Err(format!("it has more than {MAX_COUNTERS} counters"));
        }
        names.push(name.into());
    }
    // Then the name of the selector is damaged.
    if names.is_empty() && text.contains(VALUE.name()) {
        return Err(format!("it has {} but no counters", VALUE.name()));
    }
    Ok(names)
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
    fn a_comment_cannot_complete_a_cut_description() {
        let (sim, board) = board();
        sim.state().xml = b"<RegisterDescription><!-- </RegisterDescription> -->".into();
        let cut = board.link_errors(1);
        assert!(matches!(cut, Err(Error::UnexpectedValue { .. })), "{cut:?}");
        sim.state().xml = DESCRIPTION.into();
        assert_eq!(board.link_errors(1).unwrap().counts().len(), 2);
    }

    #[test]
    fn a_damaged_name_does_not_look_like_a_camera_without_counters() {
        let (sim, board) = board();
        // The value of the counters is still described.
        let value = r#"<Integer Name="CxpErrorCounterValue"/></RegisterDescription>"#;
        let whole = DESCRIPTION.replace("</RegisterDescription>", value);
        sim.state().xml = whole.replace("CounterSelector", "CounterSelectos").into();
        let damaged = board.link_errors(1);
        assert!(
            matches!(damaged, Err(Error::UnexpectedValue { .. })),
            "{damaged:?}"
        );
        sim.state().xml = whole.into();
        assert_eq!(board.link_errors(1).unwrap().counts().len(), 2);
    }

    #[test]
    fn another_document_or_one_with_too_many_nodes_is_refused() {
        let other = DESCRIPTION.replace("RegisterDescription", "Other");
        assert!(counter_names(other.as_bytes()).is_err());
        let with_nodes = |count| {
            let nodes = "<a/>".repeat(count);
            DESCRIPTION.replace(
                "</RegisterDescription>",
                &format!("{nodes}</RegisterDescription>"),
            )
        };
        let limit = MAX_NODES as usize;
        assert_eq!(
            counter_names(with_nodes(limit / 2).as_bytes())
                .unwrap()
                .len(),
            2
        );
        assert!(counter_names(with_nodes(limit).as_bytes()).is_err());
    }

    #[test]
    fn a_name_can_contain_character_references() {
        let (sim, board) = board();
        let written = DESCRIPTION.replace("CounterSelector", "CounterSelect&#111;r");
        sim.state().xml = written.into();
        assert_eq!(board.link_errors(1).unwrap().counts().len(), 2);
    }

    #[test]
    fn nothing_is_selected_for_an_unreasonable_list_of_counters() {
        let (sim, board) = board();
        let list = |names: &[&str]| {
            let entry = |name: &&str| format!(r#"<EnumEntry Name="{name}"/>"#);
            let entries: String = names.iter().map(entry).collect();
            let selector = r#"<Enumeration Name="CxpErrorCounterSelector">"#;
            format!("<RegisterDescription>{selector}{entries}</Enumeration></RegisterDescription>")
        };
        let numbers: Vec<_> = (0..65).map(|number| format!("E{number}")).collect();
        let numbers: Vec<_> = numbers.iter().map(String::as_str).collect();
        for names in [
            &["X"; 600_000][..],
            &numbers,
            &["First", "Second", "First"],
            &["First", &"x".repeat(129)],
            &["First", ""],
        ] {
            sim.state().xml = list(names).into();
            sim.take_steps();
            let refused = board.link_error_names(board.channel(1).unwrap());
            assert!(refused.is_err(), "{} names", names.len());
            assert!(board.link_errors(1).is_err(), "{} names", names.len());
            assert_eq!(sim.count_steps(Operation::WriteParameter), 0);
        }
        let model = format!(r#"ModelName="{}"#, "x".repeat(MAX_ELEMENT_BYTES));
        sim.state().xml = DESCRIPTION.replace(r#"ModelName="x"#, &model).into();
        assert!(board.link_errors(1).is_err());
        // The limits themselves are allowed.
        let longest = "x".repeat(128);
        for names in [&numbers[1..], &[&*longest]] {
            sim.state().xml = list(names).into();
            let read = board.link_error_names(board.channel(1).unwrap());
            assert_eq!(read.unwrap(), names);
        }
    }

    #[test]
    fn a_board_that_becomes_unusable_ends_the_reading() {
        for restored in [true, false] {
            let (sim, board) = board();
            board.start(0, 3).unwrap();
            board.link_errors(1).unwrap();
            sim.fail(Operation::StopDma, 0, -2042);
            std::thread::scope(|scope| {
                // The first counter is selected and not read yet.
                let hold = sim.hold(Operation::ReadParameter);
                let reading = scope.spawn(|| board.link_errors(1));
                hold.reached();
                board.stop(0).unwrap_err();
                if !restored {
                    sim.fail_parameter(
                        Operation::WriteParameter,
                        1,
                        "CxpErrorCounterSelector",
                        -1015,
                    );
                }
                sim.take_steps();
                drop(hold);
                let error = reading.join().unwrap().unwrap_err();
                let selects = |step: &crate::driver::simulated::Step, name| {
                    step.detail.starts_with("CxpErrorCounterSelector ")
                        && step.detail.contains(name)
                };
                let steps = sim.take_steps();
                assert!(
                    !steps.iter().any(|step| selects(step, "Second")),
                    "{steps:?}"
                );
                assert!(steps.iter().any(|step| selects(step, "First")), "{steps:?}");
                match (restored, &error) {
                    (true, Error::BoardUnusable { .. }) => {}
                    (
                        false,
                        Error::Cleanup {
                            cause: Some(cause),
                            failures,
                        },
                    ) => {
                        assert!(matches!(**cause, Error::BoardUnusable { .. }), "{error}");
                        assert!(matches!(failures[..], [Error::Rejected { .. }]), "{error}");
                    }
                    _ => panic!("{error}"),
                }
            });
            assert_eq!(selected(&sim), Raw::Text("First".into()));
            board.close().unwrap_err();
        }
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
