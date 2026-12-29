use super::{Board, CHANNELS, Channel};
use crate::driver::{Call, Driver};
use crate::parameter::{LINK_TRIGGER_1_SOURCE, LinkTrigger1Source};
use crate::{Error, Refused, Result};
use std::thread;

pub(super) enum Connections {
    Serial,
    Parallel,
    #[cfg(test)]
    NoWorker,
}

impl Board {
    pub(super) fn connect(
        &mut self,
        expected: Option<&str>,
        required: &[String],
        mode: Connections,
    ) -> Result<()> {
        let mut selected = self.discover(expected, required)?;
        selected.retain(|(camera, _)| required.is_empty() || required.contains(&camera.serial));
        let channels = selected.into_iter().map(|(camera, handle)| Channel {
            camera,
            handle,
            control: Default::default(),
            stream: Default::default(),
            counted_event: Default::default(),
        });
        if matches!(mode, Connections::Serial) || channels.len() != 2 {
            return self.connect_serial(channels);
        }

        let pair: Vec<_> = channels.collect();
        if pair[0].handle.same_as(&pair[1].handle) {
            return Err(Error::AmbiguousCameras);
        }
        // Opening is exclusive. No applet write can occur after this check
        // until both connects finish, even after the guard is dropped.
        self.stop_unconfirmed = true;
        drop(self.keep_stopped(Refused::Connect, pair[0].camera.dma, 0..CHANNELS)?);
        self.stop_unconfirmed = false;

        self.channels = pair;
        let mut pending = Pending {
            channels: &mut self.channels,
            keep: [false; 2],
        };
        let [first, second] = pending.channels.as_slice() else {
            unreachable!("exactly two selected cameras");
        };
        let [a, b] = &mut pending.keep;
        let driver = &*self.driver;
        let results = thread::scope(|scope| {
            let worker = match mode {
                #[cfg(test)]
                Connections::NoWorker => Err(std::io::Error::other("no worker")),
                _ => thread::Builder::new().spawn_scoped(scope, || connect(driver, second, b)),
            };
            let worker = worker.ok()?;
            let left = connect(driver, first, a);
            let right = worker
                .join()
                .unwrap_or_else(|panic| std::panic::resume_unwind(panic));
            Some((left, right))
        });
        let Some(results) = results else {
            // Neither call was attempted. Use the same path as Board::open.
            let channels = std::mem::take(pending.channels);
            drop(pending);
            return self.connect_serial(channels);
        };
        let left = first.camera.dma;
        let right = second.camera.dma;
        drop(pending);
        match results {
            (Err(a), Err(b)) => {
                return Err(Error::CameraConnections {
                    failures: [(left, a), (right, b)],
                });
            }
            (Err(fault), _) => return Err(fault.on(left)),
            (_, Err(fault)) => return Err(fault.on(right)),
            (Ok(()), Ok(())) => {}
        }
        for channel in &self.channels {
            self.ground_link(channel)?;
        }
        Ok(())
    }

    fn connect_serial(&mut self, channels: impl IntoIterator<Item = Channel>) -> Result<()> {
        for channel in channels {
            // Register before the call, including on the worker fallback path.
            self.channels.push(channel);
            let channel = self.channels.last().expect("it was just added");
            if let Err(fault) = self.driver.connect_camera(&channel.handle) {
                let error = fault.on(channel.camera.dma);
                self.channels.pop();
                return Err(error);
            }
            self.ground_link(channel)?;
        }
        Ok(())
    }

    fn ground_link(&self, channel: &Channel) -> Result<()> {
        // Otherwise a camera on its own generator gets a second packet per pulse.
        self.store(channel, LINK_TRIGGER_1_SOURCE, LinkTrigger1Source::Ground)?;
        Ok(())
    }
}

// Each worker has its own handle and keep flag. A panic may follow a successful
// connection, so only a definite error cancels the obligation to disconnect.
fn connect(driver: &dyn Driver, channel: &Channel, keep: &mut bool) -> Call<()> {
    *keep = true;
    let result = driver.connect_camera(&channel.handle);
    *keep = result.is_ok();
    result
}

/// Board release must see the connected cameras in discovery order, including
/// when either thread unwinds. The scope joins the worker before this drops.
struct Pending<'a> {
    channels: &'a mut Vec<Channel>,
    keep: [bool; 2],
}

impl Drop for Pending<'_> {
    fn drop(&mut self) {
        let mut keep = self.keep.into_iter();
        self.channels.retain(|_| keep.next().unwrap_or(true));
    }
}
