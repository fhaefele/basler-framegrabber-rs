use crate::board::{Board, Channel, lock};
use crate::error::{Error, Result};
use std::sync::atomic::Ordering;

impl Board {
    /// Counts from now on, from 0, how often the channel's generator sent a pulse that
    /// no frame answered. Does nothing if counting is on already. After an error
    /// nothing is counted, and calling this again starts anew.
    pub fn enable_missed_events(&self, channel: u32) -> Result<()> {
        let channel = self.channel(channel)?;
        let dma = channel.camera.dma;
        let mut control = lock(&channel.control);
        self.driver.ownership().usable()?;
        if channel.counted_event.load(Ordering::Relaxed) != 0 {
            return Ok(());
        }
        let event = self.driver.event_mask(
            self.grabber(),
            &format!("FG_MISSING_CAM{dma}_FRAME_RESPONSE"),
        );
        if !event.is_power_of_two() {
            return Err(Error::MissedEventsUnavailable { channel: dma });
        }
        self.driver.events().reset(event);
        // Only now, because a failed stop of another channel waits for it.
        let permit = self.driver.ownership().permit()?;
        self.driver
            .register_event(permit, self.grabber(), event)
            .map_err(|fault| fault.on(dma))?;
        control.registered_event = event;
        let enabled = self.driver.ownership().permit().and_then(|permit| {
            self.driver
                .enable_event(permit, self.grabber(), event)
                .map_err(|fault| fault.on(dma))
        });
        if let Err(error) = enabled {
            let removed = self.driver.remove_event(self.grabber(), event);
            if removed.is_ok() {
                control.registered_event = 0;
            }
            let failures = removed.err().map(|fault| fault.on(dma));
            return Err(error.with_failures(failures.into_iter().collect()));
        }
        channel.counted_event.store(event, Ordering::Release);
        Ok(())
    }

    /// Unanswered pulses since [`Board::enable_missed_events`]. Counted in software
    /// with 64 bits. Never waits for another thread.
    ///
    /// For the channel whose generator runs, this shows pulses for which its camera sent no
    /// image. In 20 runs on a board it was equal to the number of missing images. For a
    /// camera that listens to the generator of another channel it says nothing. There,
    /// compare the number of images with [`Counter::PulsesOut`](crate::Counter::PulsesOut)
    /// of the channel that sends the pulses.
    pub fn missed_events(&self, channel: u32) -> Result<u64> {
        let channel = self.channel(channel)?;
        match channel.counted_event.load(Ordering::Acquire) {
            0 => Err(Error::MissedEventsUnavailable {
                channel: channel.camera.dma,
            }),
            event => Ok(self.driver.events().get(event)),
        }
    }

    pub(crate) fn disable_missed_events(&self, channel: &Channel) -> Vec<Error> {
        let mut control = lock(&channel.control);
        let event = control.registered_event;
        if event == 0 {
            return vec![];
        }
        channel.counted_event.store(0, Ordering::Release);
        let disabled = self.driver.disable_event(self.grabber(), event);
        let removed = self.driver.remove_event(self.grabber(), event);
        if removed.is_ok() {
            control.registered_event = 0;
        }
        let faults = [disabled.err(), removed.err()].into_iter().flatten();
        faults.map(|fault| fault.on(channel.camera.dma)).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::driver::simulated::{Simulated, camera, fault, summary};
    use crate::{Library, Operation};
    use std::sync::Arc;
    use std::time::{Duration, Instant};

    fn board() -> (Arc<Simulated>, Board) {
        let sim = Simulated::new(vec![camera("cam-x", 1, 0), camera("cam-y", 0, 3)]);
        let board = Board::open_with(sim.clone(), None, &[]).unwrap();
        (sim, board)
    }

    /// The event that is registered with the driver, or 0.
    fn event(board: &Board, channel: u32) -> u64 {
        lock(&board.channel(channel).unwrap().control).registered_event
    }

    #[test]
    fn missed_responses_are_counted_per_channel_from_zero() {
        let (sim, board) = board();
        assert_eq!(
            board.missed_events(1),
            Err(Error::MissedEventsUnavailable { channel: 1 })
        );
        board.enable_missed_events(0).unwrap();
        board.enable_missed_events(1).unwrap();
        sim.raise(event(&board, 1));
        sim.raise(event(&board, 1) | event(&board, 0));
        board.enable_missed_events(1).unwrap();
        assert_eq!(
            [0, 1].map(|channel| board.missed_events(channel)),
            [Ok(1), Ok(2)]
        );
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn an_applet_without_the_event_is_reported() {
        let (sim, board) = board();
        sim.state().events_exist = false;
        assert_eq!(
            board.enable_missed_events(1),
            Err(Error::MissedEventsUnavailable { channel: 1 })
        );
    }

    #[test]
    fn nothing_is_registered_after_another_channel_failed_to_stop() {
        let (sim, board) = board();
        board.start(0, 3).unwrap();
        sim.fail(Operation::StopDma, 0, -2042);
        std::thread::scope(|scope| {
            let hold = sim.hold(Operation::RegisterEvent);
            let enable = scope.spawn(|| board.enable_missed_events(1));
            hold.reached();
            // Does not wait for the slow lookup of the event.
            let stop = scope.spawn(|| board.stop(0));
            let limit = Instant::now() + Duration::from_secs(10);
            while !stop.is_finished() {
                assert!(Instant::now() < limit, "the stop waits for the lookup");
                std::thread::yield_now();
            }
            stop.join().unwrap().unwrap_err();
            drop(hold);
            let enabled = enable.join().unwrap();
            assert!(
                matches!(enabled, Err(Error::BoardUnusable { .. })),
                "{enabled:?}"
            );
        });
        assert_eq!(sim.count_steps(Operation::RegisterEvent), 0);
        board.close().unwrap_err();
    }

    #[test]
    fn a_partial_registration_is_undone_and_can_be_repeated() {
        let (sim, board) = board();
        let enable = Error::Driver {
            channel: Some(1),
            fault: fault(Operation::EnableEvent, Library::Fglib5, -5),
        };
        let remove = Error::Driver {
            channel: Some(1),
            fault: fault(Operation::RemoveEvent, Library::Fglib5, -6),
        };
        sim.fail(Operation::EnableEvent, None, -5);
        assert_eq!(board.enable_missed_events(1), Err(enable.clone()));
        assert_eq!(event(&board, 1), 0);

        sim.fail(Operation::RemoveEvent, None, -6);
        assert_eq!(
            board.enable_missed_events(1),
            Err(Error::Cleanup {
                cause: Some(Box::new(enable)),
                failures: vec![remove],
            })
        );
        let unavailable = Err(Error::MissedEventsUnavailable { channel: 1 });
        assert_eq!(board.missed_events(1), unavailable);
        sim.heal();
        assert_eq!(board.missed_events(1), unavailable);
        sim.take_steps();
        board.enable_missed_events(1).unwrap();
        assert_eq!(
            summary(&sim.take_steps()),
            ["register an event", "enable an event"]
        );
        sim.raise(event(&board, 1));
        assert_eq!(board.missed_events(1), Ok(1));

        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn a_callback_that_was_never_enabled_is_removed_at_release() {
        let (sim, board) = board();
        sim.fail(Operation::EnableEvent, None, -5);
        sim.fail(Operation::RemoveEvent, None, -6);
        board.enable_missed_events(1).unwrap_err();
        sim.heal();
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn a_callback_that_stays_registered_is_a_release_failure() {
        let (sim, board) = board();
        board.enable_missed_events(1).unwrap();
        sim.fail(Operation::RemoveEvent, None, -6);
        sim.take_steps();
        assert_eq!(
            board.close(),
            Err(Error::Cleanup {
                cause: None,
                failures: vec![Error::Driver {
                    channel: Some(1),
                    fault: fault(Operation::RemoveEvent, Library::Fglib5, -6),
                }],
            })
        );
        // The driver can still call it, so the grabber stays. The cameras do not need it.
        assert_eq!(
            summary(&sim.take_steps()),
            [
                "disable an event",
                "remove an event",
                "disconnect the camera 1",
                "disconnect the camera 0",
            ]
        );
        assert_eq!(sim.state().violations, Vec::<String>::new());
    }
}
