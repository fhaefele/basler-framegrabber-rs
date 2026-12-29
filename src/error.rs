use crate::ImageLayout;
use crate::parameter::Tolerance;
use std::fmt;

pub type Result<T> = std::result::Result<T, Error>;

/// Why a request failed. Match on the variant to decide what to do; the texts are
/// for people and may change.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum Error {
    /// The crate was built without the `sdk` feature.
    BuiltWithoutSdk,
    /// More than four camera serial numbers, or an empty or repeated one.
    InvalidSelection,
    /// This process already holds the board.
    BoardInUse,
    /// This process opened the board before. Each process can do so only once, because a
    /// second opening crashed inside the vendor's library. Start a new process.
    BoardClosed,
    /// After `cause` the board cannot be used until this process ends. Generators can still
    /// be stopped, front outputs set to ground, and settings and counters read. Buffers
    /// stay allocated and the board stays open if images could still be written.
    BoardUnusable {
        cause: Box<Error>,
    },
    UnsupportedSdk {
        version: String,
    },
    /// Exactly one board must be installed.
    BoardCount {
        found: String,
    },
    UnsupportedBoard {
        model: String,
    },
    /// Another board than the requested one, or the board changed while opening.
    UnexpectedBoard {
        expected: String,
        found: String,
    },
    UnsupportedApplet {
        found: String,
    },
    /// Required cameras that did not answer. A new process may find them.
    MissingCameras {
        missing: Vec<String>,
        found: Vec<String>,
    },
    /// Two cameras share an identity or a channel, or one is outside the board's four.
    AmbiguousCameras,
    /// No connected camera uses this DMA channel.
    UnknownChannel {
        channel: u32,
    },
    /// An SDK call failed that concerns no single parameter.
    Driver {
        channel: Option<u32>,
        fault: Fault,
    },
    /// Both logical connections failed in [parallel](crate::Board::open_parallel).
    /// Each pair identifies a DMA channel and its failure, in discovery order.
    CameraConnections {
        failures: [(u32, Fault); 2],
    },
    /// A parameter could not be read.
    Unreadable {
        channel: u32,
        parameter: &'static str,
        fault: Fault,
    },
    /// The camera or the applet refused a value.
    Rejected {
        channel: u32,
        parameter: &'static str,
        requested: Value,
        fault: Fault,
    },
    /// A write was accepted, but a different value is in effect.
    Readback {
        channel: u32,
        parameter: &'static str,
        requested: Value,
        actual: Value,
        /// The difference that would have been accepted, or `None` if the values had to
        /// be equal.
        tolerance: Option<Tolerance>,
    },
    /// The SDK reported a value outside the documented set or range.
    UnexpectedValue {
        channel: u32,
        parameter: &'static str,
        value: Value,
    },
    /// The value is not a finite number, or a text that contains a zero byte. Nothing
    /// was sent to the device.
    InvalidValue {
        channel: u32,
        parameter: &'static str,
        value: Value,
    },
    /// The request needs a stopped channel.
    Acquiring {
        channel: u32,
    },
    /// The request needs a running channel.
    NotAcquiring {
        channel: u32,
    },
    /// Triggers must be stopped with [`SyncStop`](crate::parameter::TriggerState::SyncStop)
    /// first. For a start this means those of the channel itself and of the ones whose
    /// generators its camera listens to, and for [`Board::open_parallel`](crate::Board::open_parallel)
    /// and [`Board::link_errors`](crate::Board::link_errors)
    /// those of all channels. `generator` is the one that is not stopped.
    ///
    /// The library cannot stop the generator of a channel without a camera. Only opening the
    /// board again does that, in a new process.
    TriggersRunning {
        refused: Refused,
        channel: u32,
        generator: u32,
    },
    /// The generator of this channel cannot run while a channel that listens to it starts, or
    /// while link errors are read, until the last command to the camera has ended. Try again
    /// after [`Board::start`](crate::Board::start) or
    /// [`Board::link_errors`](crate::Board::link_errors) has returned.
    TriggersKeptStopped {
        channel: u32,
    },
    /// The image size and buffer count cannot be allocated.
    InvalidLayout {
        channel: u32,
        width: i64,
        height: i64,
        buffers: u32,
    },
    /// The camera reported a different image layout at [start](crate::Board::start_checked).
    LayoutMismatch {
        channel: u32,
        expected: ImageLayout,
        actual: ImageLayout,
    },
    /// The destination does not have the size of one image.
    DestinationSize {
        channel: u32,
        expected: usize,
        actual: usize,
    },
    /// The channel cannot be stopped while `count` of its images are held. It gives no
    /// more images. Release those and stop again.
    ImagesBorrowed {
        channel: u32,
        count: usize,
    },
    /// Image numbers must rise from 1 after each start. A gap is no error, see
    /// [`Frame::missing_before`](crate::Frame::missing_before).
    Discontinuity {
        channel: u32,
        previous: u64,
        actual: u64,
    },
    /// An image has another size than the configured layout.
    TransferSize {
        channel: u32,
        number: u64,
        expected: u64,
        actual: u64,
    },
    /// An image has no transfer timestamp.
    MissingTimestamp {
        channel: u32,
        number: u64,
    },
    /// The buffer of an image did not go back to the driver, so the ring has one buffer
    /// less until the channel is stopped.
    BufferNotReturned {
        channel: u32,
        fault: Fault,
    },
    /// [`Board::enable_missed_events`](crate::Board::enable_missed_events) was not
    /// called, or the applet has no such event.
    MissedEventsUnavailable {
        channel: u32,
    },
    /// The counter `name` of a camera could not be read, see
    /// [`Board::link_errors`](crate::Board::link_errors).
    LinkErrorCount {
        channel: u32,
        name: &'static str,
        cause: Box<Error>,
    },
    /// These failed in the same call, none because of another, and nothing had to be undone.
    Several {
        errors: Vec<Error>,
    },
    /// Stopping or releasing failed in these places, or a camera's selection of an error
    /// counter could not be set back. `cause` is the error that made the cleanup necessary or
    /// came before it, if there was one.
    Cleanup {
        cause: Option<Box<Error>>,
        failures: Vec<Error>,
    },
}

/// What needs stopped triggers, see [`Error::TriggersRunning`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Refused {
    /// [`Board::open_parallel`](crate::Board::open_parallel)
    Connect,
    /// [`Board::start`](crate::Board::start)
    Start,
    /// [`Board::link_errors`](crate::Board::link_errors)
    LinkErrors,
}

impl fmt::Display for Refused {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Connect => "the cameras cannot be connected",
            Self::Start => "acquisition cannot start",
            Self::LinkErrors => "link errors cannot be read",
        })
    }
}

/// Why opening or scanning the board failed, and what it did to the outputs.
#[derive(Clone, Debug, PartialEq)]
pub struct OpenFailure {
    pub error: Error,
    /// The front outputs before the board was given back.
    pub outputs: OutputState,
}

/// What is known about the levels of both front outputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutputState {
    /// This call did not get as far as the board, so they are as they were before.
    Untouched,
    /// Both were set to ground, which was read back while the board was still open. Whether
    /// they keep this level after the board was given back is not known.
    Grounded,
    /// At least one output could not be set to ground, or the check before
    /// parallel connection could not confirm that all generators were stopped.
    Unknown,
}

/// A failed SDK call as the vendor library reported it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Fault {
    pub operation: Operation,
    pub library: Library,
    /// The vendor's code, or 0 if a call reported success without a usable result.
    pub code: i32,
    pub message: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Library {
    /// The grabber, its applet and DMA.
    Fglib5,
    /// The cameras.
    SisoGenicam,
}

/// A parameter value of any type, for reporting.
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    Int(i64),
    Float(f64),
    Bool(bool),
    Text(String),
}

macro_rules! operations {
    ($($name:ident => $text:literal,)*) => {
        /// What the SDK was asked to do.
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        #[non_exhaustive]
        pub enum Operation {
            $($name,)*
        }
        impl fmt::Display for Operation {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str(match self {
                    $(Self::$name => $text,)*
                })
            }
        }
    };
}
operations! {
    InitializeLibraries => "initialize the libraries",
    ReadVersion => "read the SDK version",
    ReadBoardInformation => "read the board information",
    FindApplet => "find the applet",
    OpenGrabber => "open the grabber",
    FreeGrabber => "free the grabber",
    InitializeCameraControl => "initialize camera control",
    ScanPorts => "scan the camera ports",
    CountCameras => "count the cameras",
    GetCamera => "get a camera",
    IdentifyCamera => "identify a camera",
    ConnectCamera => "connect the camera",
    DisconnectCamera => "disconnect the camera",
    ReadParameter => "read a parameter",
    WriteParameter => "write a parameter",
    ReadLimits => "read parameter limits",
    ReadCameraXml => "read the camera description",
    ReadClock => "read the transfer clock frequency",
    AllocateBuffers => "allocate DMA buffers",
    FreeBuffers => "free DMA buffers",
    StartDma => "start DMA",
    StopDma => "stop DMA",
    StartCamera => "start the camera",
    StopCamera => "stop the camera",
    ReadStatus => "read the DMA status",
    TakeImage => "take the next image",
    ReadImageField => "read image metadata",
    LocateImage => "locate the image",
    ReturnBuffer => "return a buffer",
    RegisterEvent => "register an event",
    RemoveEvent => "remove an event",
    EnableEvent => "enable an event",
    DisableEvent => "disable an event",
}

impl Fault {
    pub(crate) fn on(self, channel: u32) -> Error {
        Error::Driver {
            channel: Some(channel),
            fault: self,
        }
    }
}

impl From<Fault> for Error {
    fn from(fault: Fault) -> Self {
        Self::Driver {
            channel: None,
            fault,
        }
    }
}

impl Error {
    /// Success if nothing failed.
    pub(crate) fn from_failures(failures: Vec<Self>) -> Result<()> {
        if failures.is_empty() {
            return Ok(());
        }
        Err(Self::Cleanup {
            cause: None,
            failures,
        })
    }

    /// `self`, together with what then failed while cleaning up.
    pub(crate) fn with_failures(self, failures: Vec<Self>) -> Self {
        if failures.is_empty() {
            return self;
        }
        Self::Cleanup {
            cause: Some(Box::new(self)),
            failures,
        }
    }
}

/// For what failed before the board was touched.
impl From<Error> for OpenFailure {
    fn from(error: Error) -> Self {
        Self {
            error,
            outputs: OutputState::Untouched,
        }
    }
}

impl From<OpenFailure> for Error {
    fn from(failure: OpenFailure) -> Self {
        failure.error
    }
}

impl std::error::Error for Error {}
impl std::error::Error for OpenFailure {}
impl std::error::Error for Fault {}

impl fmt::Display for OpenFailure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let outputs = match self.outputs {
            OutputState::Untouched => "were not touched",
            OutputState::Grounded => "were at ground",
            OutputState::Unknown => "may be at any level",
        };
        write!(f, "{} (the front outputs {outputs})", self.error)
    }
}

impl fmt::Display for Library {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Fglib5 => "fglib5",
            Self::SisoGenicam => "siso_genicam",
        })
    }
}

impl fmt::Display for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self {
            operation,
            library,
            code,
            message,
        } = self;
        write!(f, "could not {operation} ({library} {code}: {message})")
    }
}

impl fmt::Display for Value {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Int(v) => write!(f, "{v}"),
            Self::Float(v) => write!(f, "{v}"),
            Self::Bool(v) => write!(f, "{v}"),
            Self::Text(v) => f.write_str(v),
        }
    }
}

fn write_list(f: &mut fmt::Formatter<'_>, errors: &[Error]) -> fmt::Result {
    for (index, error) in errors.iter().enumerate() {
        let separator = if index == 0 { "" } else { "; " };
        write!(f, "{separator}{error}")?;
    }
    Ok(())
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::BuiltWithoutSdk => f.write_str("built without the Framegrabber SDK"),
            Self::InvalidSelection => {
                f.write_str("select up to four distinct camera serial numbers")
            }
            Self::BoardInUse => f.write_str("this process already uses the frame grabber"),
            Self::BoardClosed => {
                f.write_str("this process already used the frame grabber once, start a new process")
            }
            Self::BoardUnusable { cause } => write!(
                f,
                "the frame grabber is unusable until this process ends: {cause}"
            ),
            Self::UnsupportedSdk { version } => {
                write!(
                    f,
                    "unsupported Framegrabber SDK {version}, need 5.11.10 or later"
                )
            }
            Self::BoardCount { found } => write!(f, "expected one frame grabber, found {found}"),
            Self::UnsupportedBoard { model } => write!(f, "unsupported frame grabber {model}"),
            Self::UnexpectedBoard { expected, found } => {
                write!(f, "expected frame grabber {expected}, found {found}")
            }
            Self::UnsupportedApplet { found } => {
                write!(f, "expected applet {}, found {found}", crate::APPLET)
            }
            Self::MissingCameras { missing, found } => {
                write!(f, "missing cameras {missing:?}, found {found:?}")
            }
            Self::AmbiguousCameras => f.write_str("ambiguous mapping of cameras to channels"),
            Self::UnknownChannel { channel } => {
                write!(f, "no connected camera on DMA channel {channel}")
            }
            Self::Driver {
                channel: None,
                fault,
            } => write!(f, "{fault}"),
            Self::Driver {
                channel: Some(channel),
                fault,
            } => write!(f, "DMA channel {channel}: {fault}"),
            Self::CameraConnections {
                failures: [(first, left), (second, right)],
            } => write!(
                f,
                "DMA channel {first}: {left}; DMA channel {second}: {right}"
            ),
            Self::Unreadable {
                channel,
                parameter,
                fault,
            } => write!(f, "DMA channel {channel}: {parameter}: {fault}"),
            Self::Rejected {
                channel,
                parameter,
                requested,
                fault,
            } => write!(
                f,
                "DMA channel {channel}: {parameter} rejected {requested}: {fault}"
            ),
            Self::Readback {
                channel,
                parameter,
                requested,
                actual,
                tolerance: _,
            } => write!(
                f,
                "DMA channel {channel}: {parameter} requested {requested} but read back {actual}"
            ),
            Self::UnexpectedValue {
                channel,
                parameter,
                value,
            } => write!(
                f,
                "DMA channel {channel}: {parameter} has the unexpected value {value}"
            ),
            Self::InvalidValue {
                channel,
                parameter,
                value,
            } => write!(f, "DMA channel {channel}: {parameter} cannot be {value}"),
            Self::Acquiring { channel } => {
                write!(f, "DMA channel {channel}: stop acquisition first")
            }
            Self::NotAcquiring { channel } => {
                write!(f, "DMA channel {channel}: acquisition is stopped")
            }
            Self::TriggersRunning {
                refused,
                channel,
                generator,
            } => write!(
                f,
                "DMA channel {channel}: {refused}, stop the triggers of channel {generator} with SyncStop first"
            ),
            Self::TriggersKeptStopped { channel } => write!(
                f,
                "DMA channel {channel}: the triggers cannot run while acquisition starts or link errors are read, try again afterwards"
            ),
            Self::InvalidLayout {
                channel,
                width,
                height,
                buffers,
            } => write!(
                f,
                "DMA channel {channel}: cannot use {buffers} buffers of {width} x {height} pixels"
            ),
            Self::LayoutMismatch {
                channel,
                expected,
                actual,
            } => write!(
                f,
                "DMA channel {channel}: expected {expected} at start, camera reports {actual}"
            ),
            Self::DestinationSize {
                channel,
                expected,
                actual,
            } => write!(
                f,
                "DMA channel {channel}: the destination has {actual} bytes, an image {expected}"
            ),
            Self::ImagesBorrowed { channel, count } => write!(
                f,
                "DMA channel {channel}: release the {count} images in use before stopping"
            ),
            Self::Discontinuity {
                channel,
                previous,
                actual,
            } => write!(
                f,
                "DMA channel {channel}: image {actual} followed image {previous}"
            ),
            Self::TransferSize {
                channel,
                number,
                expected,
                actual,
            } => write!(
                f,
                "DMA channel {channel}: image {number} has {actual} bytes instead of {expected}"
            ),
            Self::MissingTimestamp { channel, number } => {
                write!(f, "DMA channel {channel}: image {number} has no timestamp")
            }
            Self::BufferNotReturned { channel, fault } => {
                write!(f, "DMA channel {channel}: {fault}")
            }
            Self::MissedEventsUnavailable { channel } => write!(
                f,
                "DMA channel {channel}: events for missing camera responses are unavailable"
            ),
            Self::LinkErrorCount {
                channel,
                name,
                cause,
            } => write!(
                f,
                "DMA channel {channel}: link error counter {name}: {cause}"
            ),
            Self::Cleanup { cause, failures } => {
                if let Some(cause) = cause {
                    write!(f, "{cause}; ")?;
                }
                f.write_str("cleanup failed: ")?;
                write_list(f, failures)
            }
            Self::Several { errors } => write_list(f, errors),
        }
    }
}
