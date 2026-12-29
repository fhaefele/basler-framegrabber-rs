//! A board without hardware. It follows the vendor's rules for the order of calls,
//! records violations and fails on request.

use super::*;
use crate::error::{Library, Operation};
use crate::parameter::Raw;
use std::collections::{HashMap, VecDeque};
use std::fmt::Debug;
use std::num::NonZero;
use std::sync::Arc;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::time::{Duration, Instant};

const GRABBER: usize = 1;
const CONTROL: usize = 2;
const FIRST_CAMERA: usize = 16;
const FIRST_RING: usize = 1024;
const INVALID_PARAMETER: i32 = -2070;
const NOT_AVAILABLE: i32 = -12;
const TIMEOUT: &str = "FG_TIMEOUT";
/// Seconds, on every freshly opened board.
const DEFAULT_TIMEOUT: i32 = 1_000_000;
pub const ERROR_TEXT: &str = "simulated failure";

pub struct Simulated {
    ownership: Ownership,
    events: EventCounts,
    state: Mutex<State>,
}

/// One SDK call. `detail` names the parameter, and the value of a write.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Step {
    pub operation: Operation,
    pub channel: Option<u32>,
    pub detail: String,
}

struct InjectedFault {
    operation: Operation,
    channel: Option<u32>,
    /// A parameter name, or empty for all.
    name: String,
    code: i32,
}

pub struct SimulatedCamera {
    pub serial: String,
    pub channel: u32,
    pub connector: u32,
    pub features: HashMap<String, Raw>,
    connected: bool,
    acquiring: bool,
    stopped: Option<Instant>,
}

pub struct State {
    pub version: String,
    pub board_count: String,
    pub board_serial: String,
    pub model: String,
    pub applet: String,
    /// The serial number that the opened grabber reports.
    pub grabber_serial: u32,
    /// Scans that find no camera before the first one that does.
    pub blind_scans: u32,
    /// Unwind after connecting the camera on this DMA channel.
    pub panic_after_connect: Option<u32>,
    pub cameras: Vec<SimulatedCamera>,
    pub words: HashMap<(u32, Applet), u32>,
    /// By channel. A missing entry stands for the default.
    timeouts: HashMap<u32, i32>,
    pub reals: HashMap<(u32, Applet), f64>,
    /// One entry per connector.
    pub fields: HashMap<(Applet, u32), u32>,
    pub bounds: HashMap<(Applet, Bound), Call<String>>,
    pub float_limits: FloatLimits,
    pub clock: u64,
    pub xml: Vec<u8>,
    /// How long a camera takes to stop.
    pub camera_stop_delay: Duration,
    /// How often a camera was told to stop.
    pub camera_stops: usize,
    /// How long the board may write after DMA was told to stop.
    pub dma_stop_delay: Duration,
    /// Values that a device keeps whatever is written, by channel and parameter.
    pub stuck: HashMap<(u32, String), Raw>,
    pub events_exist: bool,
    /// How long reading an applet parameter takes.
    pub read_delay: Duration,
    /// Symbols in the order of their codes.
    symbols: Vec<Symbol>,
    faults: Vec<InjectedFault>,
    /// Calls until the one that fails once, and its code.
    failing_call: Option<(usize, i32)>,
    steps: Vec<Step>,
    pub violations: Vec<String>,
    libraries: bool,
    grabber: bool,
    /// The grabber was open at some time.
    opened: bool,
    control: bool,
    rings: HashMap<usize, Ring>,
    next_ring: usize,
    registered: u64,
    enabled: u64,
    /// Runs after each start of a generator.
    pub on_trigger: Option<OnTrigger>,
    /// Calls that wait for the end of a [`Hold`].
    held: Vec<(Operation, Sender<()>, Receiver<()>)>,
}

pub type OnTrigger = Box<dyn FnMut(&Simulated) + Send>;

/// Keeps the next call of one operation from doing anything until this is dropped.
pub struct Hold {
    reached: Receiver<()>,
    _resume: Sender<()>,
}

impl Hold {
    /// Waits until the call has begun.
    pub fn reached(&self) {
        let limit = Duration::from_secs(10);
        self.reached.recv_timeout(limit).expect("no such call");
    }
}

struct Ring {
    /// Where DMA runs.
    channel: Option<u32>,
    /// Where DMA ran last, and since when it is stopping.
    stopped: Option<(u32, Instant)>,
    images: Vec<Image>,
    /// Positions in `images` that wait to be taken, oldest first.
    waiting: VecDeque<usize>,
    delivered: u64,
    lost: u64,
    /// The next image was already directed to the driver's spare buffer.
    spare_next: bool,
}

struct Image {
    pixels: Box<[u8]>,
    number: u64,
    ticks: u64,
    bytes: u64,
    /// The driver must not write to it.
    taken: bool,
    /// The library may read it.
    readable: bool,
}

/// What the grabber says about an image. The default is a correct image.
#[derive(Default)]
pub struct Metadata {
    pub number: Option<u64>,
    pub ticks: Option<u64>,
    pub bytes: Option<u64>,
}

fn address(id: usize) -> NonNull<c_void> {
    NonNull::without_provenance(NonZero::new(id).expect("identifiers start at 1"))
}

/// Where an applet parameter is stored. The front connectors exist once per board.
fn register(channel: u32, parameter: Applet) -> (u32, Applet) {
    match parameter {
        Applet::FrontOutput0 | Applet::FrontOutput1 | Applet::FrontInputs => (0, parameter),
        _ => (channel, parameter),
    }
}

/// Which library the vendor's driver uses for a call that concerns no camera feature.
fn library(operation: Operation) -> Library {
    match operation {
        Operation::InitializeCameraControl
        | Operation::ScanPorts
        | Operation::CountCameras
        | Operation::GetCamera => Library::SisoGenicam,
        _ => Library::Fglib5,
    }
}

pub fn fault(operation: Operation, library: Library, code: i32) -> Fault {
    Fault {
        operation,
        library,
        code,
        message: ERROR_TEXT.into(),
    }
}

fn camera_fault(operation: Operation, code: i32) -> Fault {
    fault(operation, Library::SisoGenicam, code)
}

/// A camera with an image of 4 x 2 pixels.
pub fn camera(serial: &str, channel: u32, connector: u32) -> SimulatedCamera {
    let text = |value: &str| Raw::Text(value.into());
    let features = [
        ("Width", Raw::Int(4)),
        ("Height", Raw::Int(2)),
        ("OffsetX", Raw::Int(0)),
        ("ExposureTime", Raw::Float(1000.)),
        ("Gain", Raw::Float(0.)),
        ("Gamma", Raw::Float(1.)),
        ("BlackLevel", Raw::Float(0.)),
        ("ReverseX", Raw::Bool(false)),
        ("PixelFormat", text("Mono8")),
        ("TriggerMode", text("Off")),
    ];
    SimulatedCamera {
        serial: serial.into(),
        channel,
        connector,
        features: features.map(|(name, v)| (name.into(), v)).into(),
        connected: false,
        acquiring: false,
        stopped: None,
    }
}

impl Simulated {
    pub fn new(cameras: Vec<SimulatedCamera>) -> Arc<Self> {
        let simulated = Self {
            ownership: Ownership::new(),
            events: EventCounts::new(),
            state: Mutex::new(State {
                version: "5.11.10.0".into(),
                board_count: "1".into(),
                board_serial: "0xAB12".into(),
                model: "imaWorx CXP-12 Quad".into(),
                applet: "/applets/libAcq_QuadCXP12Area.so".into(),
                grabber_serial: 0xab12,
                blind_scans: 0,
                panic_after_connect: None,
                cameras,
                words: HashMap::new(),
                timeouts: HashMap::new(),
                reals: HashMap::new(),
                fields: HashMap::new(),
                bounds: HashMap::new(),
                float_limits: FloatLimits {
                    min: 0.,
                    max: 36.,
                    step: 0.5,
                },
                clock: 1_000_000_000,
                xml: b"<camera/>\0\0".to_vec(),
                stuck: HashMap::new(),
                events_exist: true,
                read_delay: Duration::ZERO,
                camera_stop_delay: Duration::ZERO,
                camera_stops: 0,
                dma_stop_delay: Duration::from_millis(100),
                symbols: vec![],
                faults: vec![],
                failing_call: None,
                steps: vec![],
                violations: vec![],
                libraries: false,
                grabber: false,
                opened: false,
                control: false,
                rings: HashMap::new(),
                next_ring: FIRST_RING,
                registered: 0,
                enabled: 0,
                on_trigger: None,
                held: vec![],
            }),
        };
        simulated.power_on();
        Arc::new(simulated)
    }

    /// Sets the registers to the defaults in the vendor's manual. Three of them are codes
    /// that this crate does not name.
    fn power_on(&self) {
        let named = [
            (
                Applet::TriggerState,
                Symbol::TriggerState(TriggerState::SyncStop),
            ),
            (
                Applet::AreaTriggerMode,
                Symbol::AreaTriggerMode(AreaTriggerMode::Generator),
            ),
            (
                Applet::StatisticsSource,
                Symbol::StatisticsSource(StatisticsSource::PulseGenerator0),
            ),
            (
                Applet::OverflowEvents,
                Symbol::OverflowEvents(OverflowEvents::IncompleteLost),
            ),
        ]
        .map(|(parameter, symbol)| (parameter, self.code(symbol)));
        let mut state = self.state();
        for channel in 0..4 {
            let words = named.map(|(parameter, code)| ((channel, parameter), code));
            state.words.extend(words);
            state.words.insert((channel, Applet::LinkTriggerSource), 0);
            state.words.insert((channel, Applet::LinkTrigger1Source), 6);
            state.reals.extend([
                ((channel, Applet::TriggerOutputFrequency), 8.),
                ((channel, Applet::PulseGeneratorWidth), 4.),
            ]);
        }
        state.words.extend([
            ((0, Applet::FrontOutput0), 60),
            ((0, Applet::FrontOutput1), 64),
        ]);
    }

    pub fn state(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Lets an operation fail from now on, on one channel or everywhere.
    pub fn fail(&self, operation: Operation, channel: impl Into<Option<u32>>, code: i32) {
        self.fail_parameter(operation, channel, "", code);
    }

    pub fn fail_parameter(
        &self,
        operation: Operation,
        channel: impl Into<Option<u32>>,
        name: &str,
        code: i32,
    ) {
        self.state().faults.push(InjectedFault {
            operation,
            channel: channel.into(),
            name: name.into(),
            code,
        });
    }

    /// Lets one call fail, whichever it is, after `index` others.
    pub fn fail_call(&self, index: usize, code: i32) {
        self.state().failing_call = Some((index, code));
    }

    /// Ends all failures.
    pub fn heal(&self) {
        self.state().faults.clear();
    }

    pub fn hold(&self, operation: Operation) -> Hold {
        let (begin, reached) = channel();
        let (resume, end) = channel();
        self.state().held.push((operation, begin, end));
        Hold {
            reached,
            _resume: resume,
        }
    }

    /// Where a call can be held.
    fn pause(&self, operation: Operation) {
        let mut state = self.state();
        let position = state.held.iter().position(|held| held.0 == operation);
        let held = position.map(|position| state.held.remove(position));
        drop(state);
        if let Some((_, begin, end)) = held {
            let _ = begin.send(());
            // Ends with an error when the other side is dropped.
            let _ = end.recv();
        }
    }

    /// The calls since the last time, without those that only read.
    pub fn take_steps(&self) -> Vec<Step> {
        let mut steps = self.take_all_steps();
        steps.retain(|step| {
            !matches!(
                step.operation,
                Operation::ReadParameter | Operation::ReadStatus | Operation::ReadImageField
            )
        });
        steps
    }

    pub fn take_all_steps(&self) -> Vec<Step> {
        std::mem::take(&mut self.state().steps)
    }

    /// How often an operation was called since the steps were last taken.
    pub fn count_steps(&self, operation: Operation) -> usize {
        let state = self.state();
        let same = |step: &&Step| step.operation == operation;
        state.steps.iter().filter(same).count()
    }

    /// Waits until other threads have called an operation `count` times.
    pub fn await_steps(&self, operation: Operation, count: usize) {
        let limit = Instant::now() + Duration::from_secs(10);
        while self.count_steps(operation) < count {
            assert!(Instant::now() < limit, "too few calls to {operation}");
            std::thread::yield_now();
        }
    }

    /// An event of the running board. Ignored unless registered and enabled.
    pub fn raise(&self, event: u64) {
        let state = self.state();
        self.events.record(event & state.registered & state.enabled);
    }

    /// The driver ends a transfer without being asked.
    pub fn end_dma(&self, channel: u32) {
        let mut state = self.state();
        let mut rings = state.rings.values_mut();
        let ring = rings.find(|ring| ring.channel == Some(channel));
        ring.expect("DMA runs on this channel").stop();
    }

    /// The ring in which DMA runs on a channel, and how many images it was sent.
    pub fn ring(&self, channel: u32) -> Option<(usize, u64)> {
        let state = self.state();
        let ring = state.rings.iter();
        let mut running = ring.filter(|(_, ring)| ring.channel == Some(channel));
        running.next().map(|(id, ring)| (*id, ring.delivered))
    }

    /// The number of rings that were not freed.
    pub fn allocated(&self) -> usize {
        self.state().rings.len()
    }

    /// A camera sends an image.
    pub fn deliver(&self, channel: u32, pixels: &[u8]) {
        self.deliver_with(channel, pixels, Metadata::default());
    }

    pub fn deliver_with(&self, channel: u32, pixels: &[u8], metadata: Metadata) {
        let mut state = self.state();
        let ring = state
            .rings
            .values_mut()
            .find(|ring| ring.channel == Some(channel))
            .expect("DMA runs on this channel");
        ring.delivered += 1;
        let free =
            (0..ring.images.len()).find(|i| !ring.images[*i].taken && !ring.waiting.contains(i));
        // As measured on a board: the image after an overflow is lost as well, even if
        // buffers were returned in between.
        let spare = std::mem::replace(&mut ring.spare_next, free.is_none());
        let Some(position) = free.filter(|_| !spare) else {
            ring.lost += 1;
            return;
        };
        let image = &mut ring.images[position];
        image.pixels.copy_from_slice(pixels);
        image.number = metadata.number.unwrap_or(ring.delivered);
        image.ticks = metadata.ticks.unwrap_or(1000 * ring.delivered);
        image.bytes = metadata.bytes.unwrap_or(pixels.len() as u64);
        ring.waiting.push_back(position);
    }

    /// Nothing is left open and no call broke the vendor's rules.
    pub fn assert_released(&self) {
        let state = self.state();
        assert_eq!(state.violations, Vec::<String>::new());
        assert!(!state.libraries && !state.grabber && !state.control);
        assert!(state.rings.is_empty(), "buffers are still allocated");
        assert!(state.cameras.iter().all(|c| !c.connected && !c.acquiring));
        assert_eq!((state.registered, state.enabled), (0, 0));
        let reopened = self.ownership.take();
        assert!(reopened != Err(Error::BoardInUse), "the board has an owner");
    }

    fn call(
        &self,
        operation: Operation,
        channel: Option<u32>,
        detail: impl Into<String>,
    ) -> Call<MutexGuard<'_, State>> {
        self.library_call(operation, library(operation), channel, detail)
    }

    /// Records a call and lets it fail if requested.
    fn library_call(
        &self,
        operation: Operation,
        library: Library,
        channel: Option<u32>,
        detail: impl Into<String>,
    ) -> Call<MutexGuard<'_, State>> {
        let mut state = self.state();
        let detail = detail.into();
        let name = detail.split(' ').next().unwrap_or_default().to_owned();
        state.steps.push(Step {
            operation,
            channel,
            detail,
        });
        if let Some((index, code)) = state.failing_call.take() {
            if index == 0 {
                return Err(fault(operation, library, code));
            }
            state.failing_call = Some((index - 1, code));
        }
        let injected = state.faults.iter().find(|injected| {
            injected.operation == operation
                && (injected.channel.is_none() || injected.channel == channel)
                && (injected.name.is_empty() || injected.name == name)
        });
        match injected {
            Some(injected) => Err(fault(operation, library, injected.code)),
            None => Ok(state),
        }
    }

    fn grabber_call(
        &self,
        operation: Operation,
        channel: impl Into<Option<u32>>,
        detail: impl Into<String>,
    ) -> Call<MutexGuard<'_, State>> {
        let mut state = self.call(operation, channel.into(), detail)?;
        let open = state.grabber;
        state.require(open, operation, "the grabber is closed");
        Ok(state)
    }

    /// Returns the camera's position too.
    fn camera_call(
        &self,
        operation: Operation,
        camera: &CameraHandle,
        detail: impl Into<String>,
    ) -> Call<(MutexGuard<'_, State>, usize)> {
        let position = camera.0.addr().get() - FIRST_CAMERA;
        let channel = self.state().cameras[position].channel;
        let library = Library::SisoGenicam;
        let mut state = self.library_call(operation, library, Some(channel), detail)?;
        let open = state.control;
        state.require(open, operation, "camera control is closed");
        Ok((state, position))
    }

    fn feature(&self, camera: &CameraHandle, name: &str) -> Call<Raw> {
        let (state, position) = self.camera_call(Operation::ReadParameter, camera, name)?;
        let camera = &state.cameras[position];
        let stuck = |name: &str| state.stuck.get(&(camera.channel, name.into()));
        // This value depends on what is selected.
        let selector = "CxpErrorCounterSelector";
        let selected = stuck(selector).or_else(|| camera.features.get(selector));
        let entry = match selected {
            Some(Raw::Text(entry)) if name == "CxpErrorCounterValue" => format!("{name}[{entry}]"),
            _ => name.into(),
        };
        stuck(name)
            .or_else(|| camera.features.get(&entry))
            .cloned()
            .ok_or_else(|| camera_fault(Operation::ReadParameter, -1102))
    }

    fn set_feature(&self, camera: &CameraHandle, name: &str, value: Raw) -> Call<()> {
        let detail = format!("{name} {value:?}");
        let (mut state, position) = self.camera_call(Operation::WriteParameter, camera, detail)?;
        // What the vendor's library answers to an unknown entry is not documented. This is its
        // code for an exception of the GenICam layer.
        if let ("CxpErrorCounterSelector", Raw::Text(entry)) = (name, &value)
            && let counter = format!("CxpErrorCounterValue[{entry}]")
            && !state.cameras[position].features.contains_key(&counter)
        {
            return Err(camera_fault(Operation::WriteParameter, -1999));
        }
        match state.cameras[position].features.get_mut(name) {
            Some(feature) => {
                *feature = value;
                Ok(())
            }
            None => Err(camera_fault(Operation::WriteParameter, -1102)),
        }
    }

    fn ring_call<T>(
        &self,
        operation: Operation,
        channel: Option<u32>,
        buffers: &Buffers,
        detail: impl Into<String>,
        act: impl FnOnce(&mut Ring) -> Call<T>,
    ) -> Call<T> {
        let mut state = self.grabber_call(operation, channel, detail)?;
        match state.rings.get_mut(&buffers.0.addr().get()) {
            Some(ring) => act(ring),
            None => {
                state.require(false, operation, "the buffers are gone");
                Err(fault(operation, Library::Fglib5, -2060))
            }
        }
    }
}

impl Ring {
    /// Returns the channel that DMA ran on.
    fn stop(&mut self) -> Option<u32> {
        let channel = self.channel.take()?;
        self.stopped = Some((channel, Instant::now()));
        Some(channel)
    }
}

impl State {
    fn require(&mut self, rule: bool, operation: Operation, violation: &str) {
        if !rule {
            self.violations.push(format!("{operation}: {violation}"));
        }
    }

    fn timeout(&self, channel: u32) -> i32 {
        match self.stuck.get(&(channel, TIMEOUT.into())) {
            Some(Raw::Int(stuck)) => *stuck as i32,
            _ => *self.timeouts.get(&channel).unwrap_or(&DEFAULT_TIMEOUT),
        }
    }

    /// The value for a symbol, as the applet stores it.
    pub fn code(&mut self, symbol: Symbol) -> u32 {
        match symbol {
            Symbol::Flag(flag) => return flag.into(),
            Symbol::OwnGenerator => return 0,
            _ => {}
        }
        let position = self.symbols.iter().position(|known| *known == symbol);
        let position = position.unwrap_or_else(|| {
            self.symbols.push(symbol);
            self.symbols.len() - 1
        });
        100 + position as u32
    }

    /// The meaning of a code, for readable steps.
    fn meaning(&self, code: u32) -> String {
        let symbol = code
            .checked_sub(100)
            .and_then(|i| self.symbols.get(i as usize));
        symbol.map_or_else(|| code.to_string(), |symbol| format!("{symbol:?}"))
    }
}

fn number<T: Copy + Debug>(raw: Raw, pick: impl FnOnce(&Raw) -> Option<T>) -> Call<T> {
    pick(&raw).ok_or_else(|| camera_fault(Operation::ReadParameter, -1990))
}

impl Driver for Simulated {
    fn ownership(&self) -> &Ownership {
        &self.ownership
    }
    fn events(&self) -> &EventCounts {
        &self.events
    }
    fn code(&self, symbol: Symbol) -> u32 {
        self.state().code(symbol)
    }

    fn initialize_libraries(&self) -> Call<()> {
        self.call(Operation::InitializeLibraries, None, "")?
            .libraries = true;
        Ok(())
    }
    unsafe fn free_libraries(&self) {
        let mut state = self.state();
        let closed = !state.grabber && !state.control;
        state.require(closed, Operation::FreeGrabber, "libraries freed while open");
        state.libraries = false;
    }
    fn version(&self) -> Call<String> {
        Ok(self.call(Operation::ReadVersion, None, "")?.version.clone())
    }
    fn board_info(&self, info: BoardInfo) -> Call<String> {
        let state = self.call(Operation::ReadBoardInformation, None, format!("{info:?}"))?;
        Ok(match info {
            BoardInfo::BoardCount => state.board_count.clone(),
            BoardInfo::Serial => state.board_serial.clone(),
        })
    }
    fn board_model(&self) -> Call<String> {
        let state = self.call(Operation::ReadBoardInformation, None, "Model")?;
        Ok(state.model.clone())
    }
    fn find_applet(&self) -> Call<String> {
        Ok(self.call(Operation::FindApplet, None, "")?.applet.clone())
    }

    fn open_grabber(&self) -> Call<Grabber> {
        let operation = Operation::OpenGrabber;
        let mut state = self.call(operation, None, "")?;
        let first = !std::mem::replace(&mut state.opened, true);
        state.require(first, operation, "opened twice in one process");
        state.grabber = true;
        Ok(Grabber::new(address(GRABBER)))
    }
    unsafe fn free_grabber(&self, _: Grabber) -> Call<()> {
        // The handle is gone even if the vendor reports a problem.
        let mut state = self.state();
        for (rule, violation) in [
            (!state.control, "camera control is open"),
            (state.rings.is_empty(), "buffers are still allocated"),
            (state.registered == 0, "an event callback is registered"),
        ] {
            state.require(rule, Operation::FreeGrabber, violation);
        }
        state.grabber = false;
        state.rings.clear();
        drop(state);
        self.call(Operation::FreeGrabber, None, "").map(drop)
    }
    fn grabber_serial(&self, _: &Grabber) -> u32 {
        self.state().grabber_serial
    }

    fn open_camera_control(&self, _: &Grabber) -> Call<CameraControl> {
        self.grabber_call(Operation::InitializeCameraControl, None, "")?
            .control = true;
        Ok(CameraControl::new(address(CONTROL)))
    }
    unsafe fn free_camera_control(&self, _: CameraControl) {
        let mut state = self.state();
        let disconnected = state.cameras.iter().all(|camera| !camera.connected);
        let operation = Operation::DisconnectCamera;
        state.require(disconnected, operation, "camera control freed before");
        state.control = false;
    }
    fn scan_ports(&self, _: &CameraControl) -> Call<()> {
        self.grabber_call(Operation::ScanPorts, None, "").map(drop)
    }
    fn camera_count(&self, _: &CameraControl) -> Call<u32> {
        let mut state = self.grabber_call(Operation::CountCameras, None, "")?;
        if state.blind_scans > 0 {
            state.blind_scans -= 1;
            return Ok(0);
        }
        Ok(state.cameras.len() as u32)
    }
    fn camera(&self, _: &CameraControl, index: u32) -> Call<CameraHandle> {
        self.grabber_call(Operation::GetCamera, None, "")
            .map(drop)?;
        Ok(CameraHandle::new(address(FIRST_CAMERA + index as usize)))
    }
    fn camera_text(&self, camera: &CameraHandle, text: CameraText) -> Call<String> {
        let (state, position) =
            self.camera_call(Operation::IdentifyCamera, camera, format!("{text:?}"))?;
        Ok(match text {
            CameraText::Serial => state.cameras[position].serial.clone(),
            CameraText::Model => "simulated camera".into(),
        })
    }
    fn camera_index(&self, camera: &CameraHandle, index: CameraIndex) -> Call<u32> {
        let (state, position) =
            self.camera_call(Operation::IdentifyCamera, camera, format!("{index:?}"))?;
        Ok(match index {
            CameraIndex::Channel => state.cameras[position].channel,
            CameraIndex::Connector => state.cameras[position].connector,
        })
    }
    fn connect_camera(&self, camera: &CameraHandle) -> Call<()> {
        self.pause(Operation::ConnectCamera);
        let (mut state, position) = self.camera_call(Operation::ConnectCamera, camera, "")?;
        state.cameras[position].connected = true;
        if state.panic_after_connect == Some(state.cameras[position].channel) {
            drop(state);
            panic!("simulated panic after connect");
        }
        Ok(())
    }
    fn disconnect_camera(&self, camera: &CameraHandle) -> Call<()> {
        let (mut state, position) = self.camera_call(Operation::DisconnectCamera, camera, "")?;
        state.cameras[position].connected = false;
        Ok(())
    }
    fn start_camera(&self, _: Permit, camera: &CameraHandle) -> Call<()> {
        let operation = Operation::StartCamera;
        self.pause(operation);
        let (mut state, position) = self.camera_call(operation, camera, "")?;
        let channel = Some(state.cameras[position].channel);
        let listening = state.rings.values().any(|ring| ring.channel == channel);
        state.require(listening, operation, "DMA must start first");
        state.cameras[position].acquiring = true;
        Ok(())
    }
    fn stop_camera(&self, camera: &CameraHandle) -> Call<()> {
        self.pause(Operation::StopCamera);
        let mut state = self.state();
        state.camera_stops += 1;
        let delay = state.camera_stop_delay;
        drop(state);
        std::thread::sleep(delay);
        let (mut state, position) = self.camera_call(Operation::StopCamera, camera, "")?;
        let camera = &mut state.cameras[position];
        if std::mem::take(&mut camera.acquiring) {
            camera.stopped = Some(Instant::now());
        }
        Ok(())
    }

    fn integer(&self, camera: &CameraHandle, name: &str) -> Call<i64> {
        self.pause(Operation::ReadParameter);
        number(self.feature(camera, name)?, |raw| match raw {
            Raw::Int(v) => Some(*v),
            _ => None,
        })
    }
    fn set_integer(&self, camera: &CameraHandle, name: &str, value: i64) -> Call<()> {
        self.set_feature(camera, name, Raw::Int(value))
    }
    fn integer_limits(&self, camera: &CameraHandle, name: &str) -> Call<[i64; 3]> {
        self.camera_call(Operation::ReadLimits, camera, name)
            .map(drop)?;
        Ok([16, 2448, 16])
    }
    fn float(&self, camera: &CameraHandle, name: &str) -> Call<f64> {
        number(self.feature(camera, name)?, |raw| match raw {
            Raw::Float(v) => Some(*v),
            _ => None,
        })
    }
    fn set_float(&self, camera: &CameraHandle, name: &str, value: f64) -> Call<()> {
        self.set_feature(camera, name, Raw::Float(value))
    }
    fn float_limits(&self, camera: &CameraHandle, name: &str) -> (FloatLimits, Call<()>) {
        let result = self.camera_call(Operation::ReadLimits, camera, name);
        let result = result.map(drop);
        (self.state().float_limits, result)
    }
    fn boolean(&self, camera: &CameraHandle, name: &str) -> Call<bool> {
        number(self.feature(camera, name)?, |raw| match raw {
            Raw::Bool(v) => Some(*v),
            _ => None,
        })
    }
    fn set_boolean(&self, camera: &CameraHandle, name: &str, value: bool) -> Call<()> {
        self.set_feature(camera, name, Raw::Bool(value))
    }
    fn enumeration(&self, camera: &CameraHandle, name: &str) -> Call<String> {
        self.pause(Operation::ReadParameter);
        match self.feature(camera, name)? {
            Raw::Text(v) => Ok(v),
            _ => Err(camera_fault(Operation::ReadParameter, -1990)),
        }
    }
    fn set_enumeration(&self, camera: &CameraHandle, name: &str, value: &str) -> Call<()> {
        self.pause(Operation::WriteParameter);
        self.set_feature(camera, name, Raw::Text(value.into()))
    }
    fn camera_xml(&self, camera: &CameraHandle, buffer: Option<&mut [u8]>) -> Call<usize> {
        let (state, _) = self.camera_call(Operation::ReadCameraXml, camera, "")?;
        if let Some(buffer) = buffer {
            buffer[..state.xml.len()].copy_from_slice(&state.xml);
        }
        Ok(state.xml.len())
    }

    fn word(&self, _: &Grabber, channel: u32, parameter: Applet) -> Call<u32> {
        if matches!(parameter, Applet::FrontOutput0 | Applet::FrontOutput1) {
            self.pause(Operation::ReadParameter);
        }
        let delay = self.state().read_delay;
        std::thread::sleep(delay);
        let name = format!("{parameter:?}");
        let state = self.grabber_call(Operation::ReadParameter, channel, &*name)?;
        if let Some(Raw::Word(stuck)) = state.stuck.get(&(channel, name)) {
            return Ok(*stuck);
        }
        Ok(state
            .words
            .get(&register(channel, parameter))
            .copied()
            .unwrap_or(0))
    }
    fn set_word(&self, _: &Grabber, channel: u32, parameter: Applet, value: u32) -> Call<()> {
        self.pause(Operation::WriteParameter);
        let detail = format!("{parameter:?} {}", self.state().meaning(value));
        let mut state = self.grabber_call(Operation::WriteParameter, channel, detail)?;
        state.words.insert(register(channel, parameter), value);
        let active = state.code(Symbol::TriggerState(TriggerState::Active));
        if (parameter, value) == (Applet::TriggerState, active)
            && let Some(mut on_trigger) = state.on_trigger.take()
        {
            drop(state);
            on_trigger(self);
            self.state().on_trigger = Some(on_trigger);
        }
        Ok(())
    }
    fn real(&self, _: &Grabber, channel: u32, parameter: Applet) -> Call<f64> {
        let name = format!("{parameter:?}");
        let state = self.grabber_call(Operation::ReadParameter, channel, &*name)?;
        if let Some(Raw::Float(stuck)) = state.stuck.get(&(channel, name)) {
            return Ok(*stuck);
        }
        Ok(state
            .reals
            .get(&(channel, parameter))
            .copied()
            .unwrap_or(0.))
    }
    fn set_real(&self, _: &Grabber, channel: u32, parameter: Applet, value: f64) -> Call<()> {
        let detail = format!("{parameter:?} {value}");
        self.grabber_call(Operation::WriteParameter, channel, detail)?
            .reals
            .insert((channel, parameter), value);
        Ok(())
    }
    fn field_entry(&self, _: &Grabber, parameter: Applet, index: u32) -> Call<u32> {
        let state = self.grabber_call(Operation::ReadParameter, None, format!("{parameter:?}"))?;
        Ok(state.fields.get(&(parameter, index)).copied().unwrap_or(0))
    }
    fn bound(&self, _: &Grabber, channel: u32, parameter: Applet, bound: Bound) -> Call<String> {
        let operation = Operation::ReadLimits;
        let state = self.grabber_call(operation, channel, format!("{parameter:?}"))?;
        let text = state.bounds.get(&(parameter, bound)).cloned();
        text.unwrap_or_else(|| Err(fault(operation, Library::Fglib5, -2070)))
    }
    fn clock_frequency(&self, _: &Grabber, channel: u32) -> Call<u64> {
        Ok(self.grabber_call(Operation::ReadClock, channel, "")?.clock)
    }

    fn disable_timeout(&self, _: &Grabber, channel: u32) -> Call<()> {
        self.grabber_call(Operation::WriteParameter, channel, TIMEOUT)?
            .timeouts
            .insert(channel, NO_TIMEOUT);
        Ok(())
    }
    fn timeout(&self, _: &Grabber, channel: u32) -> Call<i32> {
        let state = self.grabber_call(Operation::ReadParameter, channel, TIMEOUT)?;
        Ok(state.timeout(channel))
    }

    fn allocate_buffers(
        &self,
        _: AllocationPermit,
        _: &Grabber,
        bytes: usize,
        count: u32,
    ) -> Call<Buffers> {
        let operation = Operation::AllocateBuffers;
        self.pause(operation);
        let mut state = self.grabber_call(operation, None, "")?;
        let image = || Image {
            pixels: vec![0; bytes / count as usize].into(),
            number: 0,
            ticks: 0,
            bytes: 0,
            taken: false,
            readable: false,
        };
        let ring = Ring {
            channel: None,
            stopped: None,
            images: (0..count).map(|_| image()).collect(),
            waiting: VecDeque::new(),
            delivered: 0,
            lost: 0,
            spare_next: false,
        };
        let id = state.next_ring;
        state.next_ring += 1;
        state.rings.insert(id, ring);
        Ok(Buffers::new(address(id)))
    }
    unsafe fn free_buffers(&self, _: Permit, _: &Grabber, buffers: &Buffers) -> Call<()> {
        let operation = Operation::FreeBuffers;
        self.pause(operation);
        let mut state = self.grabber_call(operation, None, "")?;
        let ring = state.rings.remove(&buffers.0.addr().get());
        let Some(ring) = ring else {
            state.require(false, operation, "the buffers are gone");
            return Ok(());
        };
        state.require(ring.channel.is_none(), operation, "DMA is running");
        if let Some((channel, since)) = ring.stopped {
            let ended = since.elapsed() >= state.dma_stop_delay;
            state.require(ended, operation, "DMA is still stopping");
            let of_channel = |camera: &&SimulatedCamera| camera.channel == channel;
            if let Some(camera) = state.cameras.iter().find(of_channel) {
                // What it sent last can still be on its way.
                let recent = |since: Instant| since.elapsed() < state.dma_stop_delay;
                let sends = camera.acquiring || camera.stopped.is_some_and(recent);
                state.require(!sends, operation, "the camera may still send");
            }
        }
        let readable = ring.images.iter().any(|image| image.readable);
        state.require(!readable, operation, "an image is in use");
        Ok(())
    }
    fn start_dma(&self, _: Permit, _: &Grabber, channel: u32, buffers: &Buffers) -> Call<()> {
        self.pause(Operation::StartDma);
        let timeout = self.state().timeout(channel);
        // Not a violation for the end of the test: this could hang a real machine.
        assert_eq!(timeout, NO_TIMEOUT, "channel {channel} can time out");
        let operation = Operation::StartDma;
        let readable = self.ring_call(operation, Some(channel), buffers, "", |ring| {
            // As the driver does: every buffer is empty again, and all counts restart.
            ring.channel = Some(channel);
            ring.stopped = None;
            ring.waiting.clear();
            (ring.delivered, ring.lost, ring.spare_next) = (0, 0, false);
            let mut readable = false;
            for image in &mut ring.images {
                image.taken = false;
                readable |= image.readable;
            }
            Ok(readable)
        })?;
        self.state()
            .require(!readable, operation, "an image is in use");
        Ok(())
    }
    fn stop_dma(&self, _: &Grabber, channel: u32, buffers: &Buffers) -> Call<()> {
        let operation = Operation::StopDma;
        let foreign = self.ring_call(operation, Some(channel), buffers, "", |ring| {
            match ring.channel {
                None => return Err(fault(operation, Library::Fglib5, TRANSFER_NOT_ACTIVE)),
                Some(running) if running != channel => return Ok(true),
                Some(_) => ring.stop(),
            };
            Ok(false)
        })?;
        if foreign {
            self.state()
                .require(false, operation, "the buffers belong to another channel");
            return Err(fault(operation, Library::Fglib5, INVALID_PARAMETER));
        }
        Ok(())
    }
    fn status(&self, _: &Grabber, channel: u32, buffers: &Buffers, status: Status) -> Call<u64> {
        self.ring_call(
            Operation::ReadStatus,
            Some(channel),
            buffers,
            format!("{status:?}"),
            |ring| {
                Ok(match status {
                    Status::Lost => ring.lost,
                    Status::Waiting => ring.waiting.len() as u64,
                })
            },
        )
    }
    fn take_image(&self, _: &Grabber, channel: u32, buffers: &Buffers) -> Call<i64> {
        let operation = Operation::TakeImage;
        self.ring_call(operation, Some(channel), buffers, "", |ring| {
            let position = ring.waiting.pop_front();
            let position =
                position.ok_or_else(|| fault(operation, Library::Fglib5, NOT_AVAILABLE))?;
            ring.images[position].taken = true;
            ring.images[position].readable = true;
            Ok(position as i64 + 1)
        })
    }
    fn image_field(
        &self,
        _: &Grabber,
        channel: u32,
        buffers: &Buffers,
        index: i64,
        field: ImageField,
    ) -> Call<u64> {
        self.ring_call(
            Operation::ReadImageField,
            Some(channel),
            buffers,
            format!("{field:?}"),
            |ring| {
                let image = &ring.images[index as usize - 1];
                Ok(match field {
                    ImageField::Bytes => image.bytes,
                    ImageField::Number => image.number,
                    ImageField::Ticks => image.ticks,
                })
            },
        )
    }
    fn image(&self, _: &Grabber, channel: u32, buffers: &Buffers, index: i64) -> Call<NonNull<u8>> {
        self.ring_call(Operation::LocateImage, Some(channel), buffers, "", |ring| {
            Ok(NonNull::from(&mut *ring.images[index as usize - 1].pixels).cast())
        })
    }
    unsafe fn return_buffer(
        &self,
        _: &Grabber,
        channel: u32,
        buffers: &Buffers,
        index: i64,
    ) -> Call<()> {
        let operation = Operation::ReturnBuffer;
        // Even a failed call ends the use of the image.
        if let Some(ring) = self.state().rings.get_mut(&buffers.0.addr().get()) {
            ring.images[index as usize - 1].readable = false;
        }
        let was_taken = self.ring_call(
            operation,
            Some(channel),
            buffers,
            index.to_string(),
            |ring| Ok(std::mem::take(&mut ring.images[index as usize - 1].taken)),
        )?;
        self.state()
            .require(was_taken, operation, "the image was not taken");
        Ok(())
    }

    fn event_mask(&self, _: &Grabber, name: &str) -> u64 {
        // Has no operation of its own. It only comes before the registration.
        self.pause(Operation::RegisterEvent);
        let channel = name
            .strip_prefix("FG_MISSING_CAM")
            .and_then(|rest| rest.strip_suffix("_FRAME_RESPONSE"))
            .and_then(|channel| channel.parse::<u32>().ok());
        match channel {
            Some(channel) if self.state().events_exist => 1 << (40 + channel),
            _ => 0,
        }
    }
    fn register_event(&self, _: Permit, _: &Grabber, mask: u64) -> Call<()> {
        self.grabber_call(Operation::RegisterEvent, None, "")?
            .registered |= mask;
        Ok(())
    }
    fn remove_event(&self, _: &Grabber, mask: u64) -> Call<()> {
        self.grabber_call(Operation::RemoveEvent, None, "")?
            .registered &= !mask;
        Ok(())
    }
    fn enable_event(&self, _: Permit, _: &Grabber, mask: u64) -> Call<()> {
        self.grabber_call(Operation::EnableEvent, None, "")?.enabled |= mask;
        Ok(())
    }
    fn disable_event(&self, _: &Grabber, mask: u64) -> Call<()> {
        self.grabber_call(Operation::DisableEvent, None, "")?
            .enabled &= !mask;
        Ok(())
    }
}

/// One line per step, for comparing the order of calls.
pub fn summary(steps: &[Step]) -> Vec<String> {
    let describe = |step: &Step| {
        let channel = step.channel.map_or(String::new(), |c| format!(" {c}"));
        let detail = match &*step.detail {
            "" => String::new(),
            detail => format!(": {detail}"),
        };
        format!("{}{channel}{detail}", step.operation)
    };
    steps.iter().map(describe).collect()
}

mod tests {
    use super::*;

    fn permit(sim: &Simulated) -> Permit<'_> {
        sim.ownership.permit().unwrap()
    }

    #[test]
    fn only_running_dma_can_be_stopped() {
        let sim = Simulated::new(vec![]);
        let grabber = sim.open_grabber().unwrap();
        let buffers = sim
            .allocate_buffers(AllocationPermit(()), &grabber, 8, 2)
            .unwrap();
        let not_active = Err(fault(
            Operation::StopDma,
            Library::Fglib5,
            TRANSFER_NOT_ACTIVE,
        ));
        assert_eq!(sim.stop_dma(&grabber, 1, &buffers), not_active);
        sim.disable_timeout(&grabber, 1).unwrap();
        sim.start_dma(permit(&sim), &grabber, 1, &buffers).unwrap();
        assert_eq!(sim.stop_dma(&grabber, 1, &buffers), Ok(()));
        assert_eq!(sim.stop_dma(&grabber, 1, &buffers), not_active);
    }

    #[test]
    fn buffers_may_be_freed_only_when_nothing_can_write_to_them() {
        let sim = Simulated::new(vec![camera("cam-x", 1, 0)]);
        let grabber = sim.open_grabber().unwrap();
        let control = sim.open_camera_control(&grabber).unwrap();
        let camera = sim.camera(&control, 0).unwrap();
        let delay = sim.state().dma_stop_delay;
        sim.disable_timeout(&grabber, 1).unwrap();
        let stopping = "free DMA buffers: DMA is still stopping";
        let sends = "free DMA buffers: the camera may still send";
        let [early, late] = [Some(false), Some(true)];
        for (camera_stops, waits, violations) in [
            (early, true, &[][..]),
            (early, false, &[stopping, sends]),
            (late, true, &[sends]),
            (None, true, &[sends]),
        ] {
            let buffers = sim
                .allocate_buffers(AllocationPermit(()), &grabber, 8, 2)
                .unwrap();
            // Starting again while DMA is still stopping is allowed.
            for _ in 0..2 {
                sim.start_dma(permit(&sim), &grabber, 1, &buffers).unwrap();
                sim.start_camera(permit(&sim), &camera).unwrap();
                sim.stop_dma(&grabber, 1, &buffers).unwrap();
            }
            if camera_stops == early {
                sim.stop_camera(&camera).unwrap();
            }
            if waits {
                std::thread::sleep(delay);
            }
            if camera_stops == late {
                sim.stop_camera(&camera).unwrap();
            }
            // SAFETY: The simulated handles point to nothing.
            unsafe { sim.free_buffers(permit(&sim), &grabber, &buffers) }.unwrap();
            assert_eq!(std::mem::take(&mut sim.state().violations), violations);
        }
    }

    #[test]
    #[should_panic(expected = "channel 1 can time out")]
    fn a_start_with_a_timeout_that_can_expire_fails_the_test() {
        let sim = Simulated::new(vec![]);
        let grabber = sim.open_grabber().unwrap();
        let buffers = sim
            .allocate_buffers(AllocationPermit(()), &grabber, 8, 2)
            .unwrap();
        // Each channel has its own.
        sim.disable_timeout(&grabber, 0).unwrap();
        let _ = sim.start_dma(permit(&sim), &grabber, 1, &buffers);
    }

    #[test]
    fn dma_cannot_be_stopped_through_another_channel() {
        let sim = Simulated::new(vec![]);
        let grabber = sim.open_grabber().unwrap();
        let buffers = sim
            .allocate_buffers(AllocationPermit(()), &grabber, 8, 2)
            .unwrap();
        sim.disable_timeout(&grabber, 1).unwrap();
        sim.start_dma(permit(&sim), &grabber, 1, &buffers).unwrap();
        assert!(sim.stop_dma(&grabber, 0, &buffers).is_err());
        assert_eq!(
            sim.state().violations,
            ["stop DMA: the buffers belong to another channel"]
        );
        assert_eq!(sim.stop_dma(&grabber, 1, &buffers), Ok(()));
    }

    #[test]
    fn freeing_a_grabber_in_use_is_a_violation() {
        let sim = Simulated::new(vec![]);
        let grabber = sim.open_grabber().unwrap();
        let _control = sim.open_camera_control(&grabber).unwrap();
        sim.allocate_buffers(AllocationPermit(()), &grabber, 8, 2)
            .unwrap();
        sim.register_event(permit(&sim), &grabber, 1).unwrap();
        // SAFETY: The simulated handles point to nothing.
        unsafe { sim.free_grabber(grabber) }.unwrap();
        assert_eq!(
            sim.state().violations,
            [
                "free the grabber: camera control is open",
                "free the grabber: buffers are still allocated",
                "free the grabber: an event callback is registered",
            ]
        );
    }

    #[test]
    fn freeing_camera_control_before_disconnecting_is_a_violation() {
        let sim = Simulated::new(vec![camera("cam-x", 2, 3)]);
        let grabber = sim.open_grabber().unwrap();
        let control = sim.open_camera_control(&grabber).unwrap();
        let handle = sim.camera(&control, 0).unwrap();
        sim.connect_camera(&handle).unwrap();
        // SAFETY: The simulated handles point to nothing.
        unsafe { sim.free_camera_control(control) };
        assert_eq!(
            sim.state().violations,
            ["disconnect the camera: camera control freed before"]
        );
    }
}
