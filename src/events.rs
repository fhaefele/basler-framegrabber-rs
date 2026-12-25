use crate::board::{Board, Channel, lock};
use crate::error::{Error, Result};

impl Board {
    /// Counts from now on, from 0, how often the channel's generator sent a pulse that
    /// no frame answered. Does nothing if counting is on already.
    pub fn enable_missed_events(&self, channel: u32) -> Result<()> {
        let channel = self.channel(channel)?;
        let dma = channel.camera.dma;
        let mut control = lock(&channel.control);
        if control.missed_event != 0 {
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
        self.driver
            .register_event(self.grabber(), event)
            .map_err(|fault| fault.on(dma))?;
        if let Err(fault) = self.driver.enable_event(self.grabber(), event) {
            let removed = self.driver.remove_event(self.grabber(), event);
            if removed.is_err() {
                // Try again when the board is released.
                control.missed_event = event;
            }
            let failures = removed.err().map(|fault| fault.on(dma));
            return Err(fault.on(dma).with_failures(failures.into_iter().collect()));
        }
        control.missed_event = event;
        Ok(())
    }

    /// Unanswered pulses since [`Board::enable_missed_events`]. Counted in software
    /// with 64 bits.
    pub fn missed_events(&self, channel: u32) -> Result<u64> {
        let channel = self.channel(channel)?;
        match lock(&channel.control).missed_event {
            0 => Err(Error::MissedEventsUnavailable {
                channel: channel.camera.dma,
            }),
            event => Ok(self.driver.events().get(event)),
        }
    }

    pub(crate) fn disable_missed_events(&self, channel: &Channel) -> Vec<Error> {
        let mut control = lock(&channel.control);
        let event = control.missed_event;
        if event == 0 {
            return vec![];
        }
        let failures: Vec<_> = [
            self.driver.disable_event(self.grabber(), event),
            self.driver.remove_event(self.grabber(), event),
        ]
        .into_iter()
        .filter_map(|result| result.err().map(|fault| fault.on(channel.camera.dma)))
        .collect();
        if failures.is_empty() {
            control.missed_event = 0;
        }
        failures
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Operation;
    use crate::driver::simulated::{Simulated, camera, fault};
    use std::sync::Arc;

    fn board() -> (Arc<Simulated>, Board) {
        let sim = Simulated::new(vec![camera("cam-x", 1, 0), camera("cam-y", 0, 3)]);
        let board = Board::open_with(sim.clone(), None, &[]).unwrap();
        (sim, board)
    }

    fn event(board: &Board, channel: u32) -> u64 {
        lock(&board.channel(channel).unwrap().control).missed_event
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

        let board = Board::open_with(sim.clone(), None, &[]).unwrap();
        board.enable_missed_events(1).unwrap();
        assert_eq!(board.missed_events(1), Ok(0));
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
    fn a_partial_registration_is_undone_or_retried_at_release() {
        let (sim, board) = board();
        let enable = Error::Driver {
            channel: Some(1),
            fault: fault(Operation::EnableEvent, -5),
        };
        let remove = Error::Driver {
            channel: Some(1),
            fault: fault(Operation::RemoveEvent, -6),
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
        sim.heal();
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn a_callback_that_stays_registered_is_a_release_failure() {
        let (sim, board) = board();
        board.enable_missed_events(1).unwrap();
        sim.fail(Operation::RemoveEvent, None, -6);
        assert_eq!(
            board.close(),
            Err(Error::Cleanup {
                cause: None,
                failures: vec![Error::Driver {
                    channel: Some(1),
                    fault: fault(Operation::RemoveEvent, -6),
                }],
            })
        );
    }
}
