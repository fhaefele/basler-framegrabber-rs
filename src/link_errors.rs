use crate::board::{Board, CHANNELS, Channel, lock};
use crate::error::{Error, Refused, Result, Value};
use crate::parameter::link_errors::{SELECTOR, VALUE};
use std::fmt;

/// The values of the camera's selector. The vendor's library has no call that lists them.
const COUNTERS: [&str; 3] = [
    "ConnectionLockLoss",
    "ControlPacketCrc",
    "DuplicatedCharactersUncorrected",
];
/// The vendor's code for a feature that the camera does not have.
const INVALID_FEATURE: i32 = -1102;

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
    /// The vendor's name for it.
    pub name: &'static str,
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
    Restarted { fell: &'static str },
    /// The readings are of two cameras.
    OtherCamera,
}

/// The errors that one counter counted between two readings.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct LinkErrorRise {
    /// The vendor's name for the counter.
    pub name: &'static str,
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

    /// One entry for each counter, or none if the camera has no such counters.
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
            let name = now.name;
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
    /// Reads the counters that the camera has for errors on its side of the CoaXPress link.
    ///
    /// The board counts errors only in what it receives, with
    /// [`ErrorsCorrected`](crate::Counter::ErrorsCorrected),
    /// [`ErrorsUncorrected`](crate::Counter::ErrorsUncorrected) and
    /// [`CrcErrors`](crate::Counter::CrcErrors). A trigger that is lost on its way to the camera
    /// shows in [`TriggerAcksMissing`](crate::Counter::TriggerAcksMissing), but not what went
    /// wrong. These counters of the camera may show more.
    ///
    /// They are `ConnectionLockLoss`, `ControlPacketCrc` and `DuplicatedCharactersUncorrected`.
    /// The vendor's [reference] names these three for its ace 2, boost and racer 2 cameras with
    /// CoaXPress, but does not explain which event each one counts. If a camera has another
    /// counter, it is not seen here. A camera without any gives an empty list.
    ///
    /// [reference]: https://docs.baslerweb.com/pylonapi/net/T_Basler_Pylon_PLCamera_CxpErrorCounterSelectorEnum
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
    ///
    /// So no pulse may be sent, and none can be started, while the camera is asked. First the
    /// states of the generators of all four channels are read from the board, one after
    /// another, whether this camera listens to them or not. It does not matter how one was
    /// started. If one is not in [`SyncStop`](crate::parameter::TriggerState::SyncStop), this call is
    /// refused with [`Error::TriggersRunning`], also after
    /// [`AsyncStop`](crate::parameter::TriggerState::AsyncStop).
    ///
    /// From the moment a generator was found in `SyncStop`, this library does not set it to
    /// `Active`, on any thread, see [`Error::TriggersKeptStopped`]. That lasts until the last
    /// command to the camera has ended, which is the one that sets the selection back and
    /// verifies it. So a generator can start a moment before this call returns. Meanwhile
    /// those of channels with a camera can still be set to `AsyncStop`, which sends nothing. A
    /// call sends about 12 commands to the camera.
    ///
    /// Two things are not noticed. After a stop with `SyncStop` pending pulses may still be
    /// sent, and the last image arrives later than its pulse. Wait for that image before this
    /// call. And a camera can send images without a trigger from the board, if it is set to do
    /// so.
    ///
    /// Settings of this camera, and a start or stop of its channel, wait until this call ends.
    ///
    /// # Errors
    ///
    /// A counter that cannot be read has its error in [`LinkErrorCount::count`], and the
    /// others are still read. A counter that the camera does not have gives such an error too,
    /// because the vendor does not document how to tell the two cases apart.
    ///
    /// This call itself fails if the state of a generator could not be read. The
    /// [`Error::Unreadable`] then names the channel of that generator, not this one, and
    /// nothing was changed.
    ///
    /// It also fails if the camera's selection could not be read first, for example
    /// with [`Error::Unreadable`]. Then nothing was changed. If the selection could not be set
    /// back to what it was, that is [`Error::Cleanup`], and the errors of single counters are not
    /// given. The camera may then keep another selection, which has no effect on images.
    ///
    /// If the board becomes unusable meanwhile, this call fails too, and the errors of single
    /// counters are not given. It begins no other reading, but one that has begun can still
    /// end. Setting the selection back is still tried. If that fails, the result is
    /// [`Error::Cleanup`] with both errors. If a check of a generator or the first reading had
    /// failed, it is [`Error::Several`] with both.
    pub fn link_errors(&self, channel: u32) -> Result<LinkErrors> {
        let channel = self.channel(channel)?;
        let _serialized = lock(&channel.control);
        self.driver.ownership().usable()?;
        let result = self.read_link_errors(channel);
        // Another channel can have made the board unusable meanwhile, whatever was read.
        let Err(unusable) = self.driver.ownership().usable() else {
            return result;
        };
        Err(match result {
            Ok(_) | Err(Error::BoardUnusable { .. }) => unusable,
            Err(Error::Cleanup { failures, .. }) => unusable.with_failures(failures),
            // A generator runs or could not be checked, or the first reading failed. In each
            // case nothing was selected.
            Err(error) => Error::Several {
                errors: vec![unusable, error],
            },
        })
    }

    fn read_link_errors(&self, channel: &Channel) -> Result<LinkErrors> {
        let dma = channel.camera.dma;
        let _stopped = self.keep_stopped(Refused::LinkErrors, dma, 0..CHANNELS)?;
        // Another channel can have made the board unusable during these checks.
        self.driver.ownership().usable()?;
        let selected = match self.load(channel, SELECTOR) {
            Err(Error::Unreadable { fault, .. }) if fault.code == INVALID_FEATURE => {
                return Ok(LinkErrors {
                    channel: dma,
                    counts: vec![],
                });
            }
            selected => selected?,
        };
        let counts = COUNTERS.map(|name| LinkErrorCount {
            name,
            count: self
                .link_error_count(channel, name)
                .map_err(|cause| Error::LinkErrorCount {
                    channel: dma,
                    name,
                    cause: Box::new(cause),
                }),
        });
        // On an unusable board too, because the camera outlives this process.
        let restored = self.store(channel, SELECTOR, selected);
        Error::from_failures(Vec::from_iter(restored.err()))?;
        Ok(LinkErrors {
            channel: dma,
            counts: counts.into(),
        })
    }

    fn link_error_count(&self, channel: &Channel, name: &str) -> Result<u64> {
        // Another channel can make the board unusable at any time.
        self.driver.ownership().usable()?;
        // Reads the selection back, so that no value gets the name of another.
        self.store(channel, SELECTOR, name.into())?;
        self.driver.ownership().usable()?;
        let count = self.load(channel, VALUE)?;
        count.try_into().map_err(|_| Error::UnexpectedValue {
            channel: channel.camera.dma,
            parameter: VALUE.name(),
            value: Value::Int(count),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::driver::simulated::{Simulated, camera, fault};
    use crate::driver::{Applet, Driver, Symbol};
    use crate::parameter::{Generator, LinkTriggerSource, Raw};
    use crate::parameter::{LINK_TRIGGER_SOURCE, TRIGGER_STATE, TriggerState};
    use crate::{Library, Operation};
    use std::sync::Arc;
    use std::time::Duration;

    const VALUES: [i64; 3] = [5, 0, 20_000];

    fn set(sim: &Simulated, camera: usize, values: [i64; 3]) {
        let features = &mut sim.state().cameras[camera].features;
        for (name, value) in COUNTERS.into_iter().zip(values) {
            features.insert(format!("CxpErrorCounterValue[{name}]"), Raw::Int(value));
        }
    }

    fn select(sim: &Simulated, camera: usize, name: &str) {
        let selector = (SELECTOR.name().into(), Raw::Text(name.into()));
        sim.state().cameras[camera].features.extend([selector]);
    }

    /// Two cameras, on channel 1 and 0, whose selector is on the first counter.
    fn board() -> (Arc<Simulated>, Board) {
        let sim = Simulated::new(vec![camera("cam-x", 1, 0), camera("cam-y", 0, 3)]);
        for camera in [0, 1] {
            set(&sim, camera, VALUES);
            select(&sim, camera, COUNTERS[0]);
        }
        let board = Board::open_with(sim.clone(), None, &[]).unwrap();
        sim.take_steps();
        (sim, board)
    }

    fn selected(sim: &Simulated) -> Raw {
        sim.state().cameras[0].features[SELECTOR.name()].clone()
    }

    /// The readable values, in the order of [`COUNTERS`].
    fn values(errors: &LinkErrors) -> [Option<u64>; 3] {
        let counts: [_; 3] = errors.counts().to_vec().try_into().unwrap();
        assert_eq!(counts.each_ref().map(|count| count.name), COUNTERS);
        counts.map(|count| count.count.ok())
    }

    fn rises(errors: [Option<u64>; 3]) -> LinkErrorDifference {
        let rises = COUNTERS.into_iter().zip(errors);
        let rises = rises.map(|(name, errors)| LinkErrorRise { name, errors });
        LinkErrorDifference::Rises(rises.collect())
    }

    #[test]
    fn every_counter_is_read_by_name_and_the_selection_comes_back() {
        let (sim, board) = board();
        board.start(1, 3).unwrap();
        for old in COUNTERS {
            select(&sim, 0, old);
            sim.take_steps();
            let errors = board.link_errors(1).unwrap();
            assert_eq!(errors.channel(), 1);
            assert_eq!(values(&errors), [Some(5), Some(0), Some(20_000)]);
            assert_eq!(selected(&sim), Raw::Text(old.into()));
            // Nothing else is changed in the camera.
            for step in sim.take_steps() {
                assert!(step.detail.starts_with("CxpErrorCounterSelector "));
            }
        }
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn a_camera_without_counters_has_a_result_of_its_own() {
        let (sim, board) = board();
        sim.state().cameras[0].features.remove(SELECTOR.name());
        let errors = board.link_errors(1).unwrap();
        assert_eq!(errors.counts(), []);
        assert_eq!(sim.take_steps(), []);
        let difference = errors.since(&errors);
        assert_eq!(difference, LinkErrorDifference::NoCounters);
        assert_eq!(
            difference.to_string(),
            "unknown, because the camera has no counters for errors of the link"
        );

        // Another failure does not mean that.
        select(&sim, 0, COUNTERS[0]);
        sim.fail_parameter(Operation::ReadParameter, 1, SELECTOR.name(), -1015);
        let failed = board.link_errors(1);
        assert!(
            matches!(failed, Err(Error::Unreadable { .. })),
            "{failed:?}"
        );
    }

    #[test]
    fn a_failure_names_its_counter_and_the_others_are_read() {
        let (sim, board) = board();
        let before = board.link_errors(1).unwrap();
        // The camera does not have the second one. A count is never taken for that of another.
        let missing = format!("CxpErrorCounterValue[{}]", COUNTERS[1]);
        sim.state().cameras[0].features.remove(&missing);
        let errors = board.link_errors(1).unwrap();
        assert_eq!(values(&errors), [Some(5), None, Some(20_000)]);
        let error = errors.counts()[1].count.clone().unwrap_err().to_string();
        assert!(error.contains(COUNTERS[1]), "{error}");
        assert_eq!(selected(&sim), Raw::Text(COUNTERS[0].into()));
        let difference = errors.since(&before);
        assert_eq!(difference, rises([Some(0), None, Some(0)]));
        assert_eq!(
            difference.to_string(),
            "ConnectionLockLoss 0, ControlPacketCrc unknown because a reading failed, DuplicatedCharactersUncorrected 0, so the other numbers are not certain"
        );

        set(&sim, 0, [-1, 0, 0]);
        let errors = board.link_errors(1).unwrap();
        assert_eq!(values(&errors), [None, Some(0), Some(0)]);
        let stuck = (1, SELECTOR.name().to_owned());
        sim.state()
            .stuck
            .insert(stuck, Raw::Text(COUNTERS[0].into()));
        set(&sim, 0, VALUES);
        let errors = board.link_errors(1).unwrap();
        assert_eq!(values(&errors), [Some(5), None, None]);
    }

    #[test]
    fn a_selection_that_does_not_come_back_is_told_from_one_that_cannot_be_read() {
        let (sim, board) = board();
        let unreadable = Error::Unreadable {
            channel: 1,
            parameter: SELECTOR.name(),
            fault: fault(Operation::ReadParameter, Library::SisoGenicam, -1015),
        };
        // After the states of the generators.
        sim.fail_call(4, -1015);
        assert_eq!(board.link_errors(1), Err(unreadable.clone()));

        // After each counter was selected, checked and read.
        let rejected = Error::Rejected {
            channel: 1,
            parameter: SELECTOR.name(),
            requested: Value::Text(COUNTERS[0].into()),
            fault: fault(Operation::WriteParameter, Library::SisoGenicam, -1015),
        };
        for (call, failure) in [(14, rejected), (15, unreadable)] {
            sim.fail_call(call, -1015);
            assert_eq!(
                board.link_errors(1),
                Err(Error::Cleanup {
                    cause: None,
                    failures: vec![failure],
                })
            );
        }
    }

    #[test]
    fn no_difference_is_known_if_one_counter_fell() {
        let (sim, board) = board();
        let read = |values| {
            set(&sim, 0, values);
            board.link_errors(1).unwrap()
        };
        let before = read([0, 0, 20_000]);
        let after = read([26, 0, 20_000]);
        assert_eq!(after.since(&before), rises([Some(26), Some(0), Some(0)]));
        // They began anew. The first one was 0 before and is again, or has risen since.
        for first in [0, 26] {
            let fell = COUNTERS[2];
            assert_eq!(
                read([first, 0, 3_000]).since(&before),
                LinkErrorDifference::Restarted { fell }
            );
        }
        let other = board.link_errors(0).unwrap();
        assert_eq!(other.since(&before), LinkErrorDifference::OtherCamera);
    }

    fn running(channel: u32, generator: u32) -> Result<LinkErrors> {
        let refused = Refused::LinkErrors;
        Err(Error::TriggersRunning {
            refused,
            channel,
            generator,
        })
    }

    #[test]
    fn nothing_is_selected_while_a_generator_runs() {
        let (sim, board) = board();
        let source = LinkTriggerSource(Generator::A);
        board.write(1, LINK_TRIGGER_SOURCE, source).unwrap();
        let switch = |channel, state| board.write(channel, TRIGGER_STATE, state).unwrap();
        // The generator of the camera, that of another one, and the one it listens to.
        for (channel, generator) in [(0, 0), (0, 1), (1, 0)] {
            switch(generator, TriggerState::Active);
            sim.take_steps();
            let refused = board.link_errors(channel);
            assert_eq!(refused, running(channel, generator));
            let text = refused.unwrap_err().to_string();
            let stop = format!(
                "DMA channel {channel}: link errors cannot be read, stop the triggers of channel {generator} with SyncStop first"
            );
            assert_eq!(text, stop);
            assert_eq!(sim.take_steps(), []);
            // Only the other way to stop it counts.
            switch(generator, TriggerState::AsyncStop);
            assert_eq!(board.link_errors(channel), running(channel, generator));
            switch(generator, TriggerState::SyncStop);
            board.link_errors(channel).unwrap();
        }
    }

    #[test]
    fn a_generator_runs_if_the_board_says_so() {
        let (sim, board) = board();
        // Not started by this library, and on a channel without a camera.
        let active = sim.code(Symbol::TriggerState(TriggerState::Active));
        let register = (3, Applet::TriggerState);
        let stopped = sim.state().words.insert(register, active).unwrap();
        assert_eq!(board.link_errors(1), running(1, 3));
        // Only a new process can stop that one.
        let stop = board.write(3, TRIGGER_STATE, TriggerState::SyncStop);
        assert_eq!(stop, Err(Error::UnknownChannel { channel: 3 }));
        sim.state().words.insert(register, stopped);
        board.link_errors(1).unwrap();

        // A stop that failed.
        board.write(0, TRIGGER_STATE, TriggerState::Active).unwrap();
        let name = TRIGGER_STATE.name();
        sim.fail_parameter(Operation::WriteParameter, 0, name, -2042);
        let stop = || board.write(0, TRIGGER_STATE, TriggerState::SyncStop);
        stop().unwrap_err();
        assert_eq!(board.link_errors(1), running(1, 0));
        sim.heal();
        stop().unwrap();

        sim.fail_parameter(Operation::ReadParameter, 2, name, -2042);
        sim.take_steps();
        let unknown = board.link_errors(1);
        assert!(
            matches!(unknown, Err(Error::Unreadable { channel: 2, .. })),
            "{unknown:?}"
        );
        assert_eq!(sim.take_steps(), []);
    }

    #[test]
    fn no_generator_starts_while_counters_are_read() {
        let (sim, board) = board();
        let switch = |channel, state| board.write(channel, TRIGGER_STATE, state).map(drop);
        for fails in [false, true] {
            if fails {
                sim.fail_parameter(Operation::ReadParameter, 1, SELECTOR.name(), -1015);
            }
            std::thread::scope(|scope| {
                // Where the camera is asked for its selection.
                let hold = sim.hold(Operation::ReadParameter);
                let reading = scope.spawn(|| board.link_errors(1));
                hold.reached();
                for channel in [0, 1] {
                    let refused = Error::TriggersKeptStopped { channel };
                    let text = refused.to_string();
                    assert_eq!(switch(channel, TriggerState::Active), Err(refused));
                    assert!(text.ends_with("try again afterwards"), "{text}");
                    assert_eq!(switch(channel, TriggerState::SyncStop), Ok(()));
                }
                drop(hold);
                let result = reading.join().unwrap();
                assert_eq!(result.is_err(), fails, "{result:?}");
            });
            for channel in [0, 1] {
                switch(channel, TriggerState::Active).unwrap();
                switch(channel, TriggerState::SyncStop).unwrap();
            }
        }
    }

    /// Another channel fails to stop while a counter is selected.
    #[test]
    fn no_counter_is_read_once_the_board_is_unusable() {
        for (position, restored) in [(0, true), (1, true), (2, true), (2, false)] {
            let (sim, board) = board();
            board.start(0, 3).unwrap();
            sim.fail(Operation::StopDma, 0, -2042);
            std::thread::scope(|scope| {
                let mut hold = sim.hold(Operation::WriteParameter);
                let reading = scope.spawn(|| board.link_errors(1));
                hold.reached();
                for _ in 0..position {
                    // Lets the last one go on.
                    hold = sim.hold(Operation::WriteParameter);
                    hold.reached();
                }
                board.stop(0).unwrap_err();
                sim.take_all_steps();
                if !restored {
                    let name = SELECTOR.name();
                    sim.fail_parameter(Operation::WriteParameter, 1, name, -1015);
                }
                drop(hold);
                let error = reading.join().unwrap().unwrap_err();
                let steps = sim.take_all_steps();
                let read = |step: &crate::driver::simulated::Step| step.detail == VALUE.name();
                assert!(!steps.iter().any(read), "{steps:?}");
                // The one that was held, and the old selection.
                let write = |step: &&crate::driver::simulated::Step| {
                    step.operation == Operation::WriteParameter
                };
                let writes = steps.iter().filter(write).map(|step| &*step.detail);
                let expected = [COUNTERS[position], COUNTERS[0]]
                    .map(|name| format!("{} {:?}", SELECTOR.name(), Raw::Text(name.into())));
                assert_eq!(writes.collect::<Vec<_>>(), expected);
                match (restored, &error) {
                    (true, Error::BoardUnusable { .. }) => {
                        assert_eq!(selected(&sim), Raw::Text(COUNTERS[0].into()));
                    }
                    (
                        false,
                        Error::Cleanup {
                            cause: Some(cause),
                            failures,
                        },
                    ) => {
                        assert!(matches!(**cause, Error::BoardUnusable { .. }), "{error}");
                        assert!(matches!(failures[..], [Error::Rejected { .. }]), "{error}");
                        // It was only tried.
                        assert_ne!(selected(&sim), Raw::Text(COUNTERS[0].into()));
                    }
                    _ => panic!("{error}"),
                }
            });
            board.close().unwrap_err();
        }
    }

    #[test]
    fn no_camera_is_asked_if_the_board_became_unusable_during_the_checks() {
        for unreadable in [false, true] {
            let (sim, board) = board();
            board.start(0, 3).unwrap();
            sim.fail(Operation::StopDma, 0, -2042);
            if unreadable {
                let name = TRIGGER_STATE.name();
                sim.fail_parameter(Operation::ReadParameter, 3, name, -2070);
            }
            sim.take_all_steps();
            let error = std::thread::scope(|scope| {
                let last_generator = lock(board.generator(3));
                let reading = scope.spawn(|| board.link_errors(1));
                sim.await_steps(Operation::ReadParameter, 3);
                board.stop(0).unwrap_err();
                drop(last_generator);
                reading.join().unwrap().unwrap_err()
            });
            match (unreadable, &error) {
                (false, Error::BoardUnusable { .. }) => {}
                (true, Error::Several { errors }) => assert!(
                    matches!(
                        errors[..],
                        [
                            Error::BoardUnusable { .. },
                            Error::Unreadable { channel: 3, .. }
                        ]
                    ),
                    "{error}"
                ),
                _ => panic!("{error}"),
            }
            let steps = sim.take_all_steps();
            let asked =
                |step: &crate::driver::simulated::Step| step.detail.starts_with(SELECTOR.name());
            assert!(!steps.iter().any(asked), "{steps:?}");
            board.close().unwrap_err();
        }
    }

    #[test]
    fn a_failed_first_reading_does_not_hide_an_unusable_board() {
        for missing in [true, false] {
            let (sim, board) = board();
            board.start(0, 3).unwrap();
            if missing {
                sim.state().cameras[0].features.remove(SELECTOR.name());
            } else {
                sim.fail_parameter(Operation::ReadParameter, 1, SELECTOR.name(), -1015);
            }
            sim.fail(Operation::StopDma, 0, -2042);
            let error = std::thread::scope(|scope| {
                let hold = sim.hold(Operation::ReadParameter);
                let reading = scope.spawn(|| board.link_errors(1));
                hold.reached();
                board.stop(0).unwrap_err();
                drop(hold);
                reading.join().unwrap().unwrap_err()
            });
            match (missing, &error) {
                (true, Error::BoardUnusable { .. }) => {}
                (false, Error::Several { errors }) => assert!(
                    matches!(
                        errors[..],
                        [Error::BoardUnusable { .. }, Error::Unreadable { .. }]
                    ),
                    "{error}"
                ),
                _ => panic!("{error}"),
            }
            // Nothing had been changed.
            let text = error.to_string();
            assert!(!text.contains("cleanup failed"), "{text}");
            assert_eq!(text.contains(SELECTOR.name()), !missing, "{text}");
            board.close().unwrap_err();
        }
    }

    #[test]
    fn a_second_reading_waits_for_the_first() {
        let (sim, board) = board();
        std::thread::scope(|scope| {
            let mut hold = sim.hold(Operation::ReadParameter);
            let first = scope.spawn(|| board.link_errors(1).unwrap());
            hold.reached();
            // The old selection is read, then the new one, and then the value.
            for _ in 0..2 {
                hold = sim.hold(Operation::ReadParameter);
                hold.reached();
            }
            let second = scope.spawn(|| board.link_errors(1).unwrap());
            std::thread::sleep(Duration::from_millis(50));
            assert!(!second.is_finished(), "it can select another counter");
            drop(hold);
            for reading in [first, second] {
                let errors = reading.join().unwrap();
                assert_eq!(values(&errors), [Some(5), Some(0), Some(20_000)]);
            }
        });
        assert_eq!(selected(&sim), Raw::Text(COUNTERS[0].into()));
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
