mod connect;

use crate::driver::{
    self, BoardInfo, CameraControl, CameraHandle, CameraIndex, CameraText, Driver, Grabber,
};
use crate::error::{Error, OpenFailure, OutputState, Result};
use crate::parameter::{self, TriggerState};
use crate::stream::Stream;
use connect::Connections;
use std::io::Write;
use std::path::Path;
use std::sync::atomic::AtomicU64;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::Instant;

/// Channels, connectors and therefore cameras of a board.
pub(crate) const CHANNELS: u32 = 4;
const SCANS: u32 = 2;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Camera {
    pub serial: String,
    pub model: String,
    /// CoaXPress connector of the master link, from 0.
    pub port: u32,
    /// DMA channel, which identifies the camera in all calls. Unrelated to `port`.
    pub dma: u32,
}

/// One connected camera with its DMA channel.
///
/// Take `control` before `stream`. Only `stream` is held while an image is taken, and none
/// while images are read or waited for.
pub(crate) struct Channel {
    pub camera: Camera,
    pub handle: CameraHandle,
    pub control: Mutex<Control>,
    pub stream: Mutex<Option<Stream>>,
    /// The event for missing camera responses while it is being counted, or 0.
    /// Changed only under `control`.
    pub counted_event: AtomicU64,
}

/// What this board changed on a channel and has to undo.
#[derive(Default)]
pub(crate) struct Control {
    pub camera: Sending,
    /// How often acquisition was started.
    pub starts: u64,
    /// The event for missing camera responses while the driver may still have its
    /// callback, or 0. Tells what to remove, not whether counting works.
    pub registered_event: u64,
}

/// Whether the camera of a channel sends images. Independent of DMA, because a camera that
/// lost its link never confirms a stop.
#[derive(Clone, Copy, Default)]
pub(crate) enum Sending {
    /// It was not started.
    #[default]
    Never,
    /// It was started, even if that failed, and has not confirmed a stop since.
    Possible,
    /// It confirmed its stop at this time or before it.
    Ended(Instant),
}

/// The generator of one channel.
#[derive(Default)]
pub(crate) struct GeneratorState {
    /// Has to be stopped at the release.
    pub may_run: bool,
    /// How many calls are in progress that need it stopped.
    pub kept_stopped: u32,
}

/// Tells which channels started without a pulse in between, see [`Frame::session`].
///
/// [`Frame::session`]: crate::Frame::session
pub(crate) struct Session {
    number: u64,
    /// Pulses may have come since the first start of this session.
    pulsed: bool,
}

impl Session {
    /// Call this before a generator starts.
    pub fn pulse(&mut self) {
        self.pulsed = true;
    }

    /// An image was taken from a channel that started in `session`. One from an earlier
    /// session tells nothing about this one.
    pub fn image(&mut self, session: u64) {
        self.pulsed |= session == self.number;
    }

    /// The session of a channel that starts now, with its triggers stopped.
    pub fn join(&mut self) -> u64 {
        if std::mem::take(&mut self.pulsed) {
            self.number += 1;
        }
        self.number
    }
}

impl Default for Session {
    fn default() -> Self {
        Self {
            number: 1,
            pulsed: false,
        }
    }
}

pub(crate) fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    // Every change is recorded before the call that makes it, so the state is usable
    // even after a panic elsewhere.
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// The only board of this process.
///
/// Use [`Board::close`] to release it and to see what failed. Dropping it does the same,
/// but can only print failures to standard error. In both cases the next [`Board::open`]
/// returns them again.
pub struct Board {
    pub(crate) driver: Arc<dyn Driver>,
    libraries: bool,
    grabber: Option<Grabber>,
    camera_control: Option<CameraControl>,
    channels: Vec<Channel>,
    /// Opening the grabber was tried, which resets its outputs.
    touched: bool,
    /// Opening normally stops the generators. Did their readback cast doubt on that?
    stop_unconfirmed: bool,
    /// The release was tried, whether it succeeded or not.
    released: bool,
    /// Whether each front output may be at another level than ground. All channels reach
    /// the same two registers. Hold only the lock of the register being written through
    /// readback, so the other output can still be grounded if a call stalls.
    pub(crate) not_grounded: [Mutex<bool>; 2],
    /// By DMA channel, because a camera can listen to the generator of any channel. The
    /// trigger state of a channel is written, and read to see whether it runs, only under its
    /// lock. It can be taken while the locks of a channel are held, and no camera is called
    /// and no other lock is taken under it.
    generators: [Mutex<GeneratorState>; CHANNELS as usize],
    /// Locked only for a moment. Any other lock can be held meanwhile.
    pub(crate) session: Mutex<Session>,
    pub serial: String,
    pub model: String,
    /// Version of the Framegrabber SDK.
    pub version: String,
}

impl Board {
    /// Opens the board and connects the cameras with the `required` serial numbers, or
    /// every camera if there are none. A missing camera is searched twice, which takes
    /// several seconds.
    ///
    /// `expected` is the serial number of the board. Another board is refused.
    ///
    /// Opening stops all generators and connects both front outputs to one of them, which
    /// is the vendor's default. The outputs are therefore set to ground and read back as the
    /// first step after it, before the search for cameras. For the short time in between,
    /// which was not measured, their level is that of the default. That level was not
    /// measured either, and is probably high. [`OpenFailure::outputs`] tells what is known
    /// about the outputs after a failure.
    ///
    /// Each camera gets no packet at the end of a pulse, see
    /// [`LINK_TRIGGER_1_SOURCE`](crate::parameter::LINK_TRIGGER_1_SOURCE).
    ///
    /// A process can open the board only once, also if opening fails, because a second
    /// opening crashed inside the vendor's library. To try again, start a new process.
    pub fn open(
        expected: Option<&str>,
        required: &[String],
    ) -> std::result::Result<Self, OpenFailure> {
        Self::open_with(driver::installed()?, expected, required)
    }

    /// Like [`Board::open`], but when exactly two cameras are selected, tries to
    /// connect them concurrently. Use [`Board::open`] for a serial opening.
    ///
    /// Both cameras must have distinct handles, serials, ports and DMA channels.
    /// All four generators must read back as stopped before either connection,
    /// otherwise [`OpenFailure::outputs`] is [`OutputState::Unknown`]. If the
    /// worker cannot start, the caller connects the cameras in order.
    ///
    /// When the worker starts, both calls finish before link trigger setup or
    /// disconnection. If both calls fail, [`Error::CameraConnections`] identifies
    /// both DMA channels and faults. [`Board::cameras`] keeps discovery order.
    pub fn open_parallel(
        expected: Option<&str>,
        required: &[String],
    ) -> std::result::Result<Self, OpenFailure> {
        Self::open_cameras(
            driver::installed()?,
            expected,
            required,
            Connections::Parallel,
        )
    }

    /// Opens the board and lists camera identities without connecting the cameras.
    ///
    /// The returned vector holds the cameras found by one port scan. A camera may
    /// identify itself even if connecting to its GenICam features would fail.
    /// [`Board::cameras`] is empty on this board. It has no connected channels, so
    /// channel settings and acquisition return [`Error::UnknownChannel`]. Board-wide
    /// front connector settings remain available.
    ///
    /// The same ownership, board serial check and output reset as [`Board::open`]
    /// apply. This consumes the process's one opening. Release the board with
    /// [`Board::close`] and check the result even when the vector is empty.
    pub fn scan(expected: Option<&str>) -> std::result::Result<(Self, Vec<Camera>), OpenFailure> {
        Self::scan_with(driver::installed()?, expected)
    }

    fn scan_with(
        driver: Arc<dyn Driver>,
        expected: Option<&str>,
    ) -> std::result::Result<(Self, Vec<Camera>), OpenFailure> {
        Self::initialize(driver, |board| {
            let found = board.discover(expected, &[])?;
            Ok(found.into_iter().map(|(camera, _)| camera).collect())
        })
    }

    pub(crate) fn open_with(
        driver: Arc<dyn Driver>,
        expected: Option<&str>,
        required: &[String],
    ) -> std::result::Result<Self, OpenFailure> {
        Self::open_cameras(driver, expected, required, Connections::Serial)
    }

    fn open_cameras(
        driver: Arc<dyn Driver>,
        expected: Option<&str>,
        required: &[String],
        mode: Connections,
    ) -> std::result::Result<Self, OpenFailure> {
        let repeated = |(i, serial): (usize, &String)| required[..i].contains(serial);
        if required.len() > CHANNELS as usize
            || required.iter().any(String::is_empty)
            || required.iter().enumerate().any(repeated)
        {
            return Err(Error::InvalidSelection.into());
        }
        Self::initialize(driver, |board| board.connect(expected, required, mode))
            .map(|(board, ())| board)
    }

    /// Both ways of opening consume the same ownership and report any failure
    /// together with the result of releasing the partially initialized board.
    fn initialize<T>(
        driver: Arc<dyn Driver>,
        setup: impl FnOnce(&mut Self) -> Result<T>,
    ) -> std::result::Result<(Self, T), OpenFailure> {
        driver.ownership().take()?;
        let mut board = Self {
            driver,
            libraries: false,
            grabber: None,
            camera_control: None,
            channels: vec![],
            touched: false,
            stop_unconfirmed: false,
            released: false,
            not_grounded: [const { Mutex::new(true) }; 2],
            generators: Default::default(),
            session: Mutex::default(),
            serial: String::new(),
            model: String::new(),
            version: String::new(),
        };
        match setup(&mut board) {
            Ok(result) => Ok((board, result)),
            Err(cause) => {
                let error = cause.with_failures(board.release());
                let outputs = if !board.touched {
                    OutputState::Untouched
                } else if board.stop_unconfirmed
                    || board.not_grounded.iter().any(|output| *lock(output))
                {
                    OutputState::Unknown
                } else {
                    OutputState::Grounded
                };
                Err(OpenFailure { error, outputs })
            }
        }
    }

    fn discover(
        &mut self,
        expected: Option<&str>,
        required: &[String],
    ) -> Result<Vec<(Camera, CameraHandle)>> {
        let driver = self.driver.clone();
        driver.initialize_libraries()?;
        self.libraries = true;
        self.version = driver.version()?;
        if !crate::supports_sdk(&self.version) {
            return Err(Error::UnsupportedSdk {
                version: self.version.clone(),
            });
        }
        let found = driver.board_info(BoardInfo::BoardCount)?;
        if found != "1" {
            return Err(Error::BoardCount { found });
        }
        self.model = driver.board_model()?;
        if self.model != "imaWorx CXP-12 Quad" {
            return Err(Error::UnsupportedBoard {
                model: self.model.clone(),
            });
        }
        self.serial = driver
            .board_info(BoardInfo::Serial)?
            .trim_start_matches("0x")
            .to_lowercase();
        if let Some(expected) = expected
            && !expected.eq_ignore_ascii_case(&self.serial)
        {
            return Err(Error::UnexpectedBoard {
                expected: expected.into(),
                found: self.serial.clone(),
            });
        }
        let found = driver.find_applet()?;
        if !is_supported_applet(&found) {
            return Err(Error::UnsupportedApplet { found });
        }

        self.touched = true;
        self.grabber = Some(driver.open_grabber()?);
        // First, because both outputs now follow a generator. The release tries again what
        // fails here, and reports it.
        if let Some(failure) = self.ground_outputs().into_iter().next() {
            return Err(failure);
        }
        let grabber = self.grabber();
        let found = format!("{:x}", driver.grabber_serial(grabber));
        if found != self.serial {
            return Err(Error::UnexpectedBoard {
                expected: self.serial.clone(),
                found,
            });
        }
        let control = driver.open_camera_control(grabber)?;
        let control = self.camera_control.insert(control);
        find_cameras(&*driver, control, required)
    }

    /// The connected cameras.
    pub fn cameras(&self) -> impl Iterator<Item = &Camera> {
        self.channels.iter().map(|channel| &channel.camera)
    }

    pub(crate) fn channel(&self, dma: u32) -> Result<&Channel> {
        self.channels
            .iter()
            .find(|channel| channel.camera.dma == dma)
            .ok_or(Error::UnknownChannel { channel: dma })
    }

    /// `channel` is one of the four of the board, with or without a camera.
    pub(crate) fn generator(&self, channel: u32) -> &Mutex<GeneratorState> {
        &self.generators[channel as usize]
    }

    pub(crate) fn grabber(&self) -> &Grabber {
        self.grabber
            .as_ref()
            .expect("settings and channels are used only while the grabber is open")
    }

    /// Stops triggers and acquisition, sets the front outputs to ground and gives the board
    /// back. All steps are tried, and the error names each that failed.
    ///
    /// If DMA did not stop, a camera did not confirm its stop or buffers could not be freed,
    /// the board stays open with this memory, because it may still write to it. If a camera
    /// did not disconnect or a callback for events could not be removed, the board stays open
    /// as well, because they still use it. End the process then.
    ///
    /// Buffers are freed at the earliest 100 ms after both DMA and the camera of their channel
    /// have stopped, so this call can take that long.
    ///
    /// The vendor library leaves threads running in the process.
    pub fn close(mut self) -> Result<()> {
        Error::from_failures(self.release())
    }

    /// Does nothing the second time.
    fn release(&mut self) -> Vec<Error> {
        if std::mem::replace(&mut self.released, true) {
            return vec![];
        }
        let mut failures = self.release_all();
        let ownership = self.driver.ownership();
        if let Err(unusable) = ownership.usable() {
            // It was so before these failures. The next open names both.
            for failure in &failures {
                ownership.condemn(failure.clone());
            }
            failures.push(unusable);
            return failures;
        }
        match Error::from_failures(failures.clone()) {
            Ok(()) => ownership.close(),
            Err(error) => ownership.condemn(error),
        }
        failures
    }

    /// Does not mention that the board is unusable.
    fn release_all(&mut self) -> Vec<Error> {
        let mut failures = vec![];
        // Any channel can use the generator of any other. Stop all of them before the
        // first channel loses its buffers.
        for channel in &self.channels {
            if lock(self.generator(channel.camera.dma)).may_run {
                let stopped = self.store(channel, parameter::TRIGGER_STATE, TriggerState::SyncStop);
                failures.extend(stopped.err());
            }
        }
        if self.grabber.is_some() {
            failures.extend(self.ground_outputs());
        }
        for channel in &self.channels {
            failures.extend(self.stop_channel(channel, &mut lock(&channel.control)));
            failures.extend(self.disable_missed_events(channel));
        }
        for channel in &self.channels {
            let (control, mut stream) = (lock(&channel.control), lock(&channel.stream));
            // SAFETY: Images borrow the board, which is borrowed exclusively here. A count
            // of held images can only come from forgotten ones, which nothing reads.
            failures.extend(unsafe { self.free_buffers(channel, &control, &mut stream) }.err());
        }
        let allocated = |channel: &Channel| lock(&channel.stream).is_some();
        if self.driver.ownership().usable().is_err() || self.channels.iter().any(allocated) {
            // The vendor's release frees all buffers without knowing whether DMA has
            // stopped. The handles have no destructor, so nothing is released.
            return failures;
        }
        let mut called_back = false;
        self.channels.retain(|channel| {
            called_back |= lock(&channel.control).registered_event != 0;
            let disconnected = self.driver.disconnect_camera(&channel.handle);
            let failure = disconnected.err().map(|fault| fault.on(channel.camera.dma));
            let stays = failure.is_some();
            failures.extend(failure);
            stays
        });
        // A camera that is still connected uses camera control, and that uses the grabber.
        if self.channels.is_empty()
            && let Some(control) = self.camera_control.take()
        {
            // SAFETY: The channels held the only camera handles and are gone.
            unsafe { self.driver.free_camera_control(control) };
        }
        // The driver uses the grabber as well for as long as it has a callback.
        if self.camera_control.is_none()
            && !called_back
            && let Some(grabber) = self.grabber.take()
        {
            // SAFETY: Camera control, all channels and all callbacks are gone, and all
            // buffers are free, so no DMA is left.
            let freed = unsafe { self.driver.free_grabber(grabber) };
            failures.extend(freed.err().map(Error::from));
        }
        if self.grabber.is_none() && std::mem::take(&mut self.libraries) {
            // SAFETY: No handle is left.
            unsafe { self.driver.free_libraries() };
        }
        failures
    }
}

impl Drop for Board {
    fn drop(&mut self) {
        if let Err(error) = Error::from_failures(self.release()) {
            // `eprintln` would panic without a standard error.
            let _ = writeln!(
                std::io::stderr(),
                "basler-framegrabber: a dropped board was not released: {error}"
            );
        }
    }
}

fn is_supported_applet(path: &str) -> bool {
    let name = Path::new(path).file_name().and_then(|name| name.to_str());
    let Some(name) = name else { return false };
    let stem = name
        .strip_suffix(".so")
        .or_else(|| name.strip_suffix(".dll"))
        .unwrap_or(name);
    stem.strip_prefix("lib").unwrap_or(stem) == crate::APPLET
}

/// Scans until all required cameras answer, or gives up.
fn find_cameras(
    driver: &dyn Driver,
    control: &CameraControl,
    required: &[String],
) -> Result<Vec<(Camera, CameraHandle)>> {
    let mut remaining = SCANS;
    loop {
        remaining -= 1;
        driver.scan_ports(control)?;
        let cameras = identify_cameras(driver, control)?;
        let missing: Vec<_> = required
            .iter()
            .filter(|serial| !cameras.iter().any(|(camera, _)| &camera.serial == *serial))
            .cloned()
            .collect();
        if missing.is_empty() {
            return Ok(cameras);
        }
        if remaining == 0 {
            return Err(Error::MissingCameras {
                missing,
                found: cameras
                    .into_iter()
                    .map(|(camera, _)| camera.serial)
                    .collect(),
            });
        }
    }
}

fn identify_cameras(
    driver: &dyn Driver,
    control: &CameraControl,
) -> Result<Vec<(Camera, CameraHandle)>> {
    let mut cameras: Vec<(Camera, CameraHandle)> = vec![];
    for index in 0..driver.camera_count(control)? {
        let handle = driver.camera(control, index)?;
        // First, because it tells in later errors which camera failed.
        let dma = driver.camera_index(&handle, CameraIndex::Channel)?;
        if dma >= CHANNELS {
            return Err(Error::AmbiguousCameras);
        }
        let text = |text| {
            let text = driver.camera_text(&handle, text);
            text.map_err(|fault| fault.on(dma))
        };
        let camera = Camera {
            serial: text(CameraText::Serial)?,
            model: text(CameraText::Model)?,
            port: driver
                .camera_index(&handle, CameraIndex::Connector)
                .map_err(|fault| fault.on(dma))?,
            dma,
        };
        let conflict = cameras.iter().any(|(other, _)| {
            other.serial == camera.serial || other.dma == camera.dma || other.port == camera.port
        });
        if conflict || camera.serial.is_empty() || camera.port >= CHANNELS {
            return Err(Error::AmbiguousCameras);
        }
        cameras.push((camera, handle));
    }
    Ok(cameras)
}

#[cfg(test)]
mod tests {
    mod parallel;

    use super::*;
    use crate::driver::simulated::{Simulated, SimulatedCamera, State, camera, fault, summary};
    use crate::driver::{Applet, Symbol};
    use crate::parameter::{
        FRONT_INPUTS, FRONT_OUTPUT_1, FrontOutput, LINK_TRIGGER_1_SOURCE, LinkTrigger1Source, Raw,
        Reading, TRIGGER_STATE,
    };
    use crate::{Fault, Library, Operation, Value};

    fn pair() -> Vec<SimulatedCamera> {
        // The channel follows neither the connector nor the order of discovery.
        vec![camera("cam-x", 1, 0), camera("cam-y", 0, 3)]
    }

    fn serials(names: &[&str]) -> Vec<String> {
        names.iter().map(|name| name.to_string()).collect()
    }

    fn open_failure(sim: &Arc<Simulated>, required: &[&str]) -> OpenFailure {
        Board::open_with(sim.clone(), None, &serials(required))
            .err()
            .expect("the board must not open")
    }

    fn scan_failure(sim: &Arc<Simulated>, expected: Option<&str>) -> OpenFailure {
        Board::scan_with(sim.clone(), expected)
            .err()
            .expect("the scan must fail")
    }

    fn open_error(sim: &Arc<Simulated>, required: &[&str]) -> Error {
        open_failure(sim, required).error
    }

    #[test]
    fn a_board_can_be_shared_between_threads() {
        fn shared<T: Send + Sync>() {}
        shared::<Board>();
    }

    #[test]
    fn cameras_keep_the_channel_that_the_sdk_reports() {
        let sim = Simulated::new(pair());
        let board = Board::open_with(sim.clone(), Some("ab12"), &[]).unwrap();
        let found: Vec<_> = board
            .cameras()
            .map(|c| (c.serial.as_str(), c.dma, c.port))
            .collect();
        assert_eq!(found, [("cam-x", 1, 0), ("cam-y", 0, 3)]);
        assert_eq!(board.serial, "ab12");
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn scan_reports_identities_without_connecting_or_configuring_channels() {
        let sim = Simulated::new(pair());
        let (board, found) = Board::scan_with(sim.clone(), Some("ab12")).unwrap();
        assert_eq!(board.serial, "ab12");
        let ids: Vec<_> = found
            .iter()
            .map(|c| (c.serial.as_str(), c.dma, c.port))
            .collect();
        assert_eq!(ids, [("cam-x", 1, 0), ("cam-y", 0, 3)]);
        assert!(found.iter().all(|c| c.model == "simulated camera"));
        assert_eq!(board.cameras().count(), 0);
        assert_eq!(board.start(1, 2), Err(Error::UnknownChannel { channel: 1 }));
        assert!(outputs_are_grounded(&sim));
        assert_eq!(open_error(&sim, &[]), Error::BoardInUse);
        board.close().unwrap();
        assert_eq!(open_error(&sim, &[]), Error::BoardClosed);
        sim.assert_released();

        // The entire discovery sequence must match an ordinary open through
        // identification. The only step that follows is release.
        let steps = sim.take_all_steps();
        let full = Simulated::new(pair());
        Board::open_with(full.clone(), Some("ab12"), &[])
            .unwrap()
            .close()
            .unwrap();
        let calls = full.take_all_steps();
        let connected = calls
            .iter()
            .position(|s| s.operation == Operation::ConnectCamera)
            .unwrap();
        assert_eq!(steps[..connected], calls[..connected]);
        assert_eq!(summary(&steps[connected..]), ["free the grabber"]);
        full.assert_released();
    }

    #[test]
    fn scan_refuses_the_wrong_board_before_opening_and_after_reset() {
        for (expected, outputs) in [
            ("cd34", OutputState::Untouched),
            ("ab12", OutputState::Grounded),
        ] {
            let sim = Simulated::new(pair());
            sim.state().grabber_serial = 0xab13;
            let failure = scan_failure(&sim, Some(expected));
            assert!(matches!(failure.error, Error::UnexpectedBoard { .. }));
            assert_eq!(failure.outputs, outputs);
            assert!(
                !sim.take_steps()
                    .iter()
                    .any(|s| s.operation == Operation::ScanPorts)
            );
            sim.assert_released();
        }
    }

    #[test]
    fn scan_stops_before_search_if_output_readback_fails() {
        let sim = Simulated::new(pair());
        sim.state()
            .stuck
            .insert((0, "FrontOutput1".to_owned()), Raw::Word(60));
        let failure = scan_failure(&sim, None);
        assert_eq!(failure.outputs, OutputState::Unknown);
        assert!(
            !sim.take_steps()
                .iter()
                .any(|s| s.operation == Operation::ScanPorts)
        );
        sim.assert_released();
    }

    #[test]
    fn empty_scan_still_reports_a_failed_release() {
        let sim = Simulated::new(vec![]);
        let (board, cameras) = Board::scan_with(sim.clone(), None).unwrap();
        assert!(cameras.is_empty());
        sim.fail(Operation::FreeGrabber, None, -28);
        assert!(matches!(
            board.close(),
            Err(Error::Cleanup { cause: None, .. })
        ));
        assert!(matches!(open_error(&sim, &[]), Error::BoardUnusable { .. }));
        sim.assert_released();
    }

    #[test]
    fn only_required_cameras_are_connected() {
        let sim = Simulated::new(pair());
        let board = Board::open_with(sim.clone(), None, &serials(&["cam-y"])).unwrap();
        assert_eq!(board.cameras().count(), 1);
        assert_eq!(
            board.read(1, TRIGGER_STATE),
            Err(Error::UnknownChannel { channel: 1 })
        );
        drop(board);
        sim.assert_released();
    }

    #[test]
    fn an_invalid_selection_is_refused_before_the_sdk_is_touched() {
        let sim = Simulated::new(pair());
        for required in [&["a", "a"][..], &["a", ""], &["a", "b", "c", "d", "e"]] {
            assert_eq!(open_error(&sim, required), Error::InvalidSelection);
        }
        assert_eq!(sim.take_steps(), []);
    }

    #[test]
    fn a_process_opens_the_board_only_once() {
        let sim = Simulated::new(pair());
        let board = Board::open_with(sim.clone(), None, &[]).unwrap();
        sim.take_steps();
        assert_eq!(open_error(&sim, &[]), Error::BoardInUse);
        board.close().unwrap();
        assert!(!sim.take_steps().is_empty());
        assert_eq!(open_error(&sim, &[]), Error::BoardClosed);
        assert_eq!(sim.take_steps(), []);
        sim.assert_released();

        let sim = Simulated::new(pair());
        assert!(matches!(
            open_error(&sim, &["cam-z"]),
            Error::MissingCameras { .. }
        ));
        sim.take_steps();
        assert_eq!(open_error(&sim, &[]), Error::BoardClosed);
        assert_eq!(sim.take_steps(), []);
    }

    #[test]
    fn failures_of_a_dropped_board_are_reported_by_the_next_open() {
        for dropped in [false, true] {
            let sim = Simulated::new(pair());
            let board = Board::open_with(sim.clone(), None, &[]).unwrap();
            sim.fail(Operation::DisconnectCamera, 0, -1015);
            let failed = Error::Cleanup {
                cause: None,
                failures: vec![Error::Driver {
                    channel: Some(0),
                    fault: fault(Operation::DisconnectCamera, Library::SisoGenicam, -1015),
                }],
            };
            if dropped {
                drop(board);
            } else {
                assert_eq!(board.close(), Err(failed.clone()));
            }
            assert_eq!(
                open_error(&sim, &[]),
                Error::BoardUnusable {
                    cause: Box::new(failed)
                }
            );
        }
    }

    #[test]
    fn failures_of_a_dropped_board_are_printed() {
        const CHILD: &str = "BASLER_FRAMEGRABBER_TEST_DROP";
        if std::env::var_os(CHILD).is_some() {
            let sim = Simulated::new(pair());
            let board = Board::open_with(sim.clone(), None, &[]).unwrap();
            sim.fail(Operation::DisconnectCamera, 0, -1015);
            drop(board);
            return;
        }
        // Only another process shows what goes to its standard error.
        let child = std::process::Command::new(std::env::current_exe().unwrap())
            .args(["--exact", "--nocapture"])
            .arg("board::tests::failures_of_a_dropped_board_are_printed")
            .env(CHILD, "1")
            .output()
            .unwrap();
        let printed = String::from_utf8(child.stderr).unwrap();
        assert!(child.status.success(), "{printed}");
        assert!(
            printed.contains("could not disconnect the camera (siso_genicam -1015"),
            "{printed}"
        );
    }

    #[test]
    fn a_late_camera_is_found_by_the_second_scan() {
        let sim = Simulated::new(pair());
        sim.state().blind_scans = 1;
        Board::open_with(sim.clone(), None, &serials(&["cam-x"])).unwrap();
        sim.assert_released();
    }

    #[test]
    fn missing_cameras_are_named() {
        let sim = Simulated::new(pair());
        assert_eq!(
            open_error(&sim, &["cam-x", "cam-z"]),
            Error::MissingCameras {
                missing: serials(&["cam-z"]),
                found: serials(&["cam-x", "cam-y"]),
            }
        );
        sim.assert_released();
    }

    #[test]
    fn contradictory_camera_mappings_are_refused() {
        for (serial, dma, port) in [
            ("cam-x", 0, 3),
            ("cam-y", 1, 3),
            ("cam-y", 0, 0),
            ("cam-y", 4, 3),
            ("cam-y", 0, 4),
            ("", 0, 3),
        ] {
            let pair = || Simulated::new(vec![camera("cam-x", 1, 0), camera(serial, dma, port)]);
            let sim = pair();
            assert_eq!(open_error(&sim, &[]), Error::AmbiguousCameras);
            sim.assert_released();

            let sim = pair();
            let failure = scan_failure(&sim, None);
            assert_eq!(failure.error, Error::AmbiguousCameras);
            assert_eq!(failure.outputs, OutputState::Grounded);
            sim.assert_released();
        }
    }

    #[test]
    fn the_loaded_sdk_is_checked_before_the_board_is_touched() {
        let sim = Simulated::new(pair());
        sim.state().version = "5.11.5.78961".into();
        let failure = open_failure(&sim, &[]);
        assert_eq!(failure.outputs, OutputState::Untouched);
        assert!(failure.error.to_string().contains("5.11.10 or later"));
        sim.assert_released();

        for version in ["5.11.10.81396-b816d1532", "5.12.0.0"] {
            let sim = Simulated::new(pair());
            sim.state().version = version.into();
            let board = Board::open_with(sim.clone(), None, &[]).unwrap();
            assert_eq!(board.version, version);
            drop(board);
            sim.assert_released();
        }
    }

    #[test]
    fn unsupported_installations_are_told_apart() {
        type Change = fn(&mut State);
        let cases: [(Change, Error); 5] = [
            (
                |s| s.version = "5.11.9.99999".into(),
                Error::UnsupportedSdk {
                    version: "5.11.9.99999".into(),
                },
            ),
            (
                |s| s.board_count = "2".into(),
                Error::BoardCount { found: "2".into() },
            ),
            (
                |s| s.model = "another board".into(),
                Error::UnsupportedBoard {
                    model: "another board".into(),
                },
            ),
            (
                |s| s.applet = "/applets/libAcq_QuadCXP12Line.so".into(),
                Error::UnsupportedApplet {
                    found: "/applets/libAcq_QuadCXP12Line.so".into(),
                },
            ),
            (
                |s| s.grabber_serial = 0xab13,
                Error::UnexpectedBoard {
                    expected: "ab12".into(),
                    found: "ab13".into(),
                },
            ),
        ];
        for (change, expected) in cases {
            let sim = Simulated::new(pair());
            change(&mut sim.state());
            assert_eq!(open_error(&sim, &[]), expected);
            sim.assert_released();
        }
        let sim = Simulated::new(pair());
        assert_eq!(
            Board::open_with(sim.clone(), Some("cd34"), &[]).err(),
            Some(OpenFailure {
                error: Error::UnexpectedBoard {
                    expected: "cd34".into(),
                    found: "ab12".into(),
                },
                outputs: OutputState::Untouched,
            })
        );
        sim.assert_released();
    }

    #[test]
    fn every_failing_step_of_open_is_reported_and_releases_the_rest() {
        for (operation, library) in [
            (Operation::InitializeLibraries, Library::Fglib5),
            (Operation::ReadVersion, Library::Fglib5),
            (Operation::ReadBoardInformation, Library::Fglib5),
            (Operation::FindApplet, Library::Fglib5),
            (Operation::OpenGrabber, Library::Fglib5),
            (Operation::InitializeCameraControl, Library::SisoGenicam),
            (Operation::ScanPorts, Library::SisoGenicam),
            (Operation::CountCameras, Library::SisoGenicam),
            (Operation::GetCamera, Library::SisoGenicam),
            (Operation::IdentifyCamera, Library::SisoGenicam),
        ] {
            let sim = Simulated::new(pair());
            sim.fail(operation, None, -77);
            assert_eq!(
                open_error(&sim, &[]),
                Error::Driver {
                    channel: None,
                    fault: fault(operation, library, -77),
                }
            );
            sim.assert_released();
        }
    }

    const GROUND: [&str; 2] = [
        "write a parameter 0: FrontOutput0 FrontOutput(Ground)",
        "write a parameter 0: FrontOutput1 FrontOutput(Ground)",
    ];

    /// The meaning of both output registers.
    fn outputs_are_grounded(sim: &Simulated) -> bool {
        let ground = sim.code(Symbol::FrontOutput(FrontOutput::Ground));
        let state = sim.state();
        let outputs = [Applet::FrontOutput0, Applet::FrontOutput1];
        outputs.map(|output| state.words[&(0, output)]) == [ground; 2]
    }

    #[test]
    fn no_camera_gets_a_packet_at_the_end_of_a_pulse() {
        let sim = Simulated::new(pair());
        let board = Board::open_with(sim.clone(), None, &[]).unwrap();
        let cameras: Vec<_> = board.cameras().map(|camera| camera.dma).collect();
        assert_eq!(cameras.len(), 2);
        for dma in cameras {
            let ground = Ok(Reading::Known(LinkTrigger1Source::Ground));
            assert_eq!(board.read(dma, LINK_TRIGGER_1_SOURCE), ground);
        }
        board.close().unwrap();
        sim.assert_released();

        // A camera that may still get both packets is not used.
        let sim = Simulated::new(pair());
        let stuck = (1, "LinkTrigger1Source".to_owned());
        sim.state().stuck.insert(stuck, Raw::Word(6));
        let error = open_error(&sim, &[]);
        assert!(
            matches!(
                error,
                Error::Readback {
                    channel: 1,
                    parameter: "CxpLinkTrigger1Source",
                    ..
                }
            ),
            "{error:?}"
        );
        sim.assert_released();
    }

    #[test]
    fn both_outputs_are_grounded_before_the_search_for_cameras() {
        for (cameras, required) in [
            (pair(), &[][..]),
            // The outputs do not depend on any camera.
            (vec![], &[]),
            (pair(), &["cam-z"]),
        ] {
            let sim = Simulated::new(cameras);
            let opened = Board::open_with(sim.clone(), None, &serials(required));
            assert!(outputs_are_grounded(&sim));
            match opened {
                Ok(board) => board.close().unwrap(),
                Err(failure) => assert_eq!(failure.outputs, OutputState::Grounded),
            }
            let steps = summary(&sim.take_steps());
            let opened = steps.iter().position(|step| step == "open the grabber");
            let after = opened.unwrap() + 1;
            assert_eq!(steps[after..after + 2], GROUND);
            assert_eq!(
                steps
                    .iter()
                    .filter(|step| GROUND.contains(&&***step))
                    .count(),
                2
            );
            sim.assert_released();
        }
    }

    #[test]
    fn a_failed_open_tells_what_is_known_about_the_outputs() {
        for (operation, outputs) in [
            (Operation::InitializeLibraries, OutputState::Untouched),
            (Operation::FindApplet, OutputState::Untouched),
            // The vendor may have reset them before it failed.
            (Operation::OpenGrabber, OutputState::Unknown),
            (Operation::InitializeCameraControl, OutputState::Grounded),
            (Operation::ScanPorts, OutputState::Grounded),
            (Operation::ConnectCamera, OutputState::Grounded),
        ] {
            let sim = Simulated::new(pair());
            sim.fail(operation, None, -77);
            assert_eq!(open_failure(&sim, &[]).outputs, outputs, "{operation}");
            // A later try did not touch the board.
            let again = open_failure(&sim, &[]);
            assert_eq!(again.error, Error::BoardClosed);
            assert_eq!(again.outputs, OutputState::Untouched);
        }
    }

    #[test]
    fn an_output_that_does_not_reach_ground_fails_the_open() {
        for output in ["FrontOutput0", "FrontOutput1"] {
            let sim = Simulated::new(pair());
            let stuck = (0, output.to_owned());
            sim.state().stuck.insert(stuck, Raw::Word(60));
            let failure = open_failure(&sim, &[]);
            assert_eq!(failure.outputs, OutputState::Unknown);
            let not_grounded = |error: &Error| matches!(error, Error::Readback { requested: Value::Text(text), .. } if text == "GND");
            let Error::Cleanup {
                cause: Some(cause),
                failures,
            } = &failure.error
            else {
                panic!("the release must report it as well: {failure:?}");
            };
            assert!(not_grounded(cause) && failures.iter().all(not_grounded));
            // The other one is grounded, and the cameras are not even searched.
            let steps = summary(&sim.take_steps());
            assert!(
                GROUND
                    .iter()
                    .all(|ground| steps.iter().any(|step| step == ground))
            );
            assert!(!steps.iter().any(|step| step == "scan the camera ports"));
        }
    }

    #[test]
    fn front_connectors_need_no_camera() {
        let sim = Simulated::new(vec![]);
        let board = Board::open_with(sim.clone(), None, &[]).unwrap();
        sim.state().words.insert((0, Applet::FrontInputs), 0b1011);
        for channel in 0..4 {
            assert_eq!(board.read(channel, FRONT_INPUTS), Ok(0b1011));
        }
        let output = FrontOutput::FrontInput1;
        assert_eq!(board.write(3, FRONT_OUTPUT_1, output), Ok(output));
        assert_eq!(
            board.read(0, FRONT_OUTPUT_1),
            Ok(Reading::Known(FrontOutput::FrontInput1))
        );
        let unknown = Error::UnknownChannel { channel: 4 };
        assert_eq!(board.write(4, FRONT_OUTPUT_1, output), Err(unknown.clone()));
        assert_eq!(board.read(4, FRONT_INPUTS), Err(unknown));
        // Other settings belong to a channel, which exists only with its camera.
        assert_eq!(
            board.read(3, TRIGGER_STATE),
            Err(Error::UnknownChannel { channel: 3 })
        );
        board.close().unwrap();
        assert!(outputs_are_grounded(&sim));
        sim.assert_released();
    }

    #[test]
    fn a_camera_that_cannot_be_identified_is_named_by_its_channel() {
        for (property, known) in [
            ("Serial", true),
            ("Model", true),
            ("Connector", true),
            // Without the mapping there is no channel to name.
            ("Channel", false),
        ] {
            for channel in [0, 1] {
                let sim = Simulated::new(pair());
                sim.fail_parameter(Operation::IdentifyCamera, channel, property, -77);
                assert_eq!(
                    open_error(&sim, &[]),
                    Error::Driver {
                        channel: known.then_some(channel),
                        fault: fault(Operation::IdentifyCamera, Library::SisoGenicam, -77),
                    },
                    "{property}"
                );
                sim.assert_released();
            }
        }
    }

    #[test]
    fn an_impossible_channel_is_not_named_by_a_later_error() {
        let sim = Simulated::new(vec![camera("cam-x", 4, 0)]);
        sim.fail_parameter(Operation::IdentifyCamera, 4, "Serial", -77);
        assert_eq!(open_error(&sim, &[]), Error::AmbiguousCameras);
        sim.assert_released();
    }

    #[test]
    fn a_camera_that_does_not_connect_is_named_and_the_other_released() {
        let sim = Simulated::new(pair());
        sim.fail(Operation::ConnectCamera, 0, -1207);
        assert_eq!(
            open_error(&sim, &[]),
            Error::Driver {
                channel: Some(0),
                fault: fault(Operation::ConnectCamera, Library::SisoGenicam, -1207),
            }
        );
        sim.assert_released();
    }

    #[test]
    fn a_failed_release_after_a_failed_open_keeps_both_errors() {
        let failing = || {
            let sim = Simulated::new(pair());
            sim.fail(Operation::ScanPorts, None, -1015);
            sim.fail(Operation::FreeGrabber, None, -28);
            sim
        };
        let on_board = |operation, library, code| Error::Driver {
            channel: None,
            fault: fault(operation, library, code),
        };
        let expected = Error::Cleanup {
            cause: Some(Box::new(on_board(
                Operation::ScanPorts,
                Library::SisoGenicam,
                -1015,
            ))),
            failures: vec![on_board(Operation::FreeGrabber, Library::Fglib5, -28)],
        };
        let sim = failing();
        assert_eq!(open_error(&sim, &[]), expected);
        sim.assert_released();
        let sim = failing();
        let failure = scan_failure(&sim, None);
        assert_eq!(failure.error, expected);
        assert_eq!(failure.outputs, OutputState::Grounded);
        sim.assert_released();
    }

    #[test]
    fn release_stops_every_generator_before_the_first_stream() {
        let sim = Simulated::new(pair());
        let board = Board::open_with(sim.clone(), None, &[]).unwrap();
        for channel in [0, 1] {
            board.enable_missed_events(channel).unwrap();
            board.start(channel, 2).unwrap();
        }
        board.write(0, TRIGGER_STATE, TriggerState::Active).unwrap();
        board.write(1, TRIGGER_STATE, TriggerState::Active).unwrap();
        board
            .write(0, FRONT_OUTPUT_1, FrontOutput::FrontInput1)
            .unwrap();
        sim.take_steps();
        board.close().unwrap();
        assert_eq!(
            summary(&sim.take_steps()),
            [
                "write a parameter 1: TriggerState TriggerState(SyncStop)",
                "write a parameter 0: TriggerState TriggerState(SyncStop)",
                "write a parameter 0: FrontOutput1 FrontOutput(Ground)",
                "stop the camera 1",
                "stop DMA 1",
                "disable an event",
                "remove an event",
                "stop the camera 0",
                "stop DMA 0",
                "disable an event",
                "remove an event",
                "free DMA buffers",
                "free DMA buffers",
                "disconnect the camera 1",
                "disconnect the camera 0",
                "free the grabber",
            ]
        );
        sim.assert_released();
    }

    #[test]
    fn close_continues_after_failures_and_names_each_one() {
        let sim = Simulated::new(pair());
        let board = Board::open_with(sim.clone(), None, &[]).unwrap();
        for channel in [0, 1] {
            board.start(channel, 2).unwrap();
            board
                .write(channel, TRIGGER_STATE, TriggerState::Active)
                .unwrap();
        }
        sim.fail_parameter(Operation::WriteParameter, 1, "TriggerState", -2075);
        sim.fail(Operation::DisconnectCamera, 0, -1015);
        sim.take_steps();
        let Err(Error::Cleanup {
            cause: None,
            failures,
        }) = board.close()
        else {
            panic!("close must report the failures");
        };
        let [
            Error::Rejected {
                channel: 1,
                parameter: "TriggerState",
                fault: Fault { code: -2075, .. },
                ..
            },
            Error::Driver {
                channel: Some(0),
                fault:
                    Fault {
                        operation: Operation::DisconnectCamera,
                        ..
                    },
            },
        ] = &failures[..]
        else {
            panic!("unexpected failures: {failures:?}");
        };
        let steps = summary(&sim.take_steps());
        for expected in [
            "write a parameter 0: TriggerState TriggerState(SyncStop)",
            "stop DMA 0",
            "stop DMA 1",
            "disconnect the camera 1",
        ] {
            assert!(steps.iter().any(|step| step == expected), "{expected}");
        }
        // The camera that is still connected needs its control and the grabber.
        assert!(!steps.iter().any(|step| step == "free the grabber"));
        assert_eq!(sim.state().violations, Vec::<String>::new());
    }

    #[test]
    fn the_next_open_names_every_failure_of_an_unusable_board() {
        for stopped in [false, true] {
            let sim = Simulated::new(pair());
            let board = Board::open_with(sim.clone(), None, &[]).unwrap();
            for channel in [0, 1] {
                board.start(channel, 2).unwrap();
            }
            sim.fail(Operation::StopDma, None, -2042);
            sim.fail(Operation::StopCamera, 0, -1015);
            if stopped {
                board.stop(1).unwrap_err();
                board.stop(1).unwrap_err();
            }
            drop(board);
            let Error::BoardUnusable { cause } = open_error(&sim, &[]) else {
                panic!("the board must stay unusable");
            };
            let driver = |channel, operation, library, code| Error::Driver {
                channel: Some(channel),
                fault: fault(operation, library, code),
            };
            // Each of them once, and the first one as the cause.
            assert_eq!(
                *cause,
                Error::Cleanup {
                    cause: Some(Box::new(driver(
                        1,
                        Operation::StopDma,
                        Library::Fglib5,
                        -2042
                    ))),
                    failures: vec![
                        driver(0, Operation::StopDma, Library::Fglib5, -2042),
                        driver(0, Operation::StopCamera, Library::SisoGenicam, -1015),
                    ],
                }
            );
        }
    }

    #[cfg(not(feature = "sdk"))]
    #[test]
    fn without_the_sdk_open_says_so() {
        assert_eq!(
            Board::open(None, &[]).err(),
            Some(OpenFailure {
                error: Error::BuiltWithoutSdk,
                outputs: OutputState::Untouched,
            })
        );
    }
}
