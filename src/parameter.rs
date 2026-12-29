//! Settings of the cameras and the applet.
//!
//! Each constant carries the type of its value, and only a [`ReadWrite`] parameter
//! can be written. Names and units are those of the vendor.

use crate::driver::{Applet, Driver, Symbol};
use crate::error::Value;
use std::{fmt, marker::PhantomData};

/// A setting with values of type `T`.
///
/// Only the constants in this module exist. In particular there is none for `FG_TIMEOUT`,
/// which can hang the machine, and no way to make one:
///
/// ```compile_fail,E0624
/// use basler_framegrabber::parameter::Parameter;
/// let timeout: Parameter<u32> = Parameter::new("FG_TIMEOUT", todo!());
/// ```
pub struct Parameter<T, A = ReadWrite> {
    pub(crate) spec: Spec,
    marker: PhantomData<fn() -> (T, A)>,
}

/// Marks a [`Parameter`] that can be written.
pub enum ReadWrite {}
/// Marks a [`Parameter`] that can only be read.
pub enum ReadOnly {}

#[derive(Clone, Copy)]
pub(crate) struct Spec {
    pub name: &'static str,
    pub source: Source,
    /// `None` if only an equal value is accepted.
    pub tolerance: Option<Tolerance>,
}

/// Where a parameter lives and which SDK function family reaches it.
#[derive(Clone, Copy)]
pub(crate) enum Source {
    CameraInteger,
    CameraFloat,
    CameraBoolean,
    CameraEnumeration,
    AppletWord(Applet),
    AppletFloat(Applet),
}

impl<T, A> Parameter<T, A> {
    const fn new(name: &'static str, source: Source) -> Self {
        Self {
            spec: Spec {
                name,
                source,
                tolerance: None,
            },
            marker: PhantomData,
        }
    }

    const fn within(mut self, absolute: f64) -> Self {
        self.spec.tolerance = Some(Tolerance {
            absolute,
            relative: RELATIVE_TOLERANCE,
        });
        self
    }

    pub const fn name(&self) -> &'static str {
        self.spec.name
    }

    /// How far the value in effect may be from a requested one, or `None` if it must be
    /// equal.
    pub const fn tolerance(&self) -> Option<Tolerance> {
        self.spec.tolerance
    }
}

const GAMMA_STEP: f64 = 1. / 65536.;
/// Microseconds.
const PULSE_WIDTH_STEP: f64 = 0.0032;

/// Covers only the rounding of floating-point conversions. The rate of the generator,
/// which has no step, came back within 1e-15 of its size on a board. The margin above
/// that stays far below half a step even for the longest pulse of 68 s.
const RELATIVE_TOLERANCE: f64 = 1e-12;

/// The accepted difference between a requested number and the one in effect. The larger
/// of the two bounds counts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tolerance {
    /// In the unit of the parameter.
    pub absolute: f64,
    /// As a fraction of the larger number.
    pub relative: f64,
}

impl Tolerance {
    pub fn accepts(&self, requested: f64, actual: f64) -> bool {
        let difference = (requested - actual).abs();
        let relative = self.relative * requested.abs().max(actual.abs());
        // The relative bound of an infinite number is infinite too.
        difference.is_finite() && difference <= relative.max(self.absolute)
    }
}

impl<T, A> Clone for Parameter<T, A> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<T, A> Copy for Parameter<T, A> {}

use Source::*;

/// The binning stage, such as `Sensor` or `Region1`. The available stages depend
/// on the camera. Each stage can have its own horizontal and vertical factors.
pub const BINNING_SELECTOR: Parameter<String> =
    Parameter::new("BinningSelector", CameraEnumeration);
/// Columns combined at the selected stage. A factor of one leaves them separate.
pub const BINNING_HORIZONTAL: Parameter<i64> = Parameter::new("BinningHorizontal", CameraInteger);
/// Rows combined at the selected stage. Binning can change the allowed image size.
pub const BINNING_VERTICAL: Parameter<i64> = Parameter::new("BinningVertical", CameraInteger);

pub const WIDTH: Parameter<i64> = Parameter::new("Width", CameraInteger);
pub const HEIGHT: Parameter<i64> = Parameter::new("Height", CameraInteger);
pub const OFFSET_X: Parameter<i64> = Parameter::new("OffsetX", CameraInteger);
pub const OFFSET_Y: Parameter<i64> = Parameter::new("OffsetY", CameraInteger);
pub const WIDTH_MAX: Parameter<i64, ReadOnly> = Parameter::new("WidthMax", CameraInteger);
pub const HEIGHT_MAX: Parameter<i64, ReadOnly> = Parameter::new("HeightMax", CameraInteger);
pub const SENSOR_WIDTH: Parameter<i64, ReadOnly> = Parameter::new("SensorWidth", CameraInteger);
pub const SENSOR_HEIGHT: Parameter<i64, ReadOnly> = Parameter::new("SensorHeight", CameraInteger);
/// Bytes per image on the link.
pub const PAYLOAD_SIZE: Parameter<i64, ReadOnly> = Parameter::new("PayloadSize", CameraInteger);

/// Left shift of the digital samples in bits.
pub const DIGITAL_SHIFT: Parameter<i64> = Parameter::new("DigitalShift", CameraInteger);
/// The camera's lookup table, such as `Luminance`.
pub const LUT_SELECTOR: Parameter<String> = Parameter::new("LUTSelector", CameraEnumeration);
/// Whether the camera applies the selected lookup table.
pub const LUT_ENABLE: Parameter<bool> = Parameter::new("LUTEnable", CameraBoolean);

/// Microseconds. The camera rounds to whole steps, 1 µs on the cameras measured, and a
/// request between two steps is refused as [`Error::Readback`](crate::Error::Readback).
pub const EXPOSURE_TIME: Parameter<f64> = Parameter::new("ExposureTime", CameraFloat).within(1e-3);
/// Decibels. The tolerance covers the camera's rounding, at most 0.000066 dB on the
/// cameras measured.
pub const GAIN: Parameter<f64> = Parameter::new("Gain", CameraFloat).within(1e-4);
/// The camera rounds to steps, 1/16 on the cameras measured, and a request between two
/// steps is refused as [`Error::Readback`](crate::Error::Readback).
pub const BLACK_LEVEL: Parameter<f64> = Parameter::new("BlackLevel", CameraFloat).within(1e-4);
/// The camera rounds to steps of 1/65536, which the tolerance covers.
pub const GAMMA: Parameter<f64> =
    Parameter::new("Gamma", CameraFloat).within(GAMMA_STEP / 2. + 1e-9);
/// Microseconds.
pub const SENSOR_READOUT_TIME: Parameter<f64, ReadOnly> =
    Parameter::new("SensorReadoutTime", CameraFloat);
/// Highest frame rate of the sensor with the current settings, in hertz.
pub const RESULTING_ACQUISITION_FRAME_RATE: Parameter<f64, ReadOnly> =
    Parameter::new("BslResultingAcquisitionFrameRate", CameraFloat);
/// Highest frame rate of the link with the current settings, in hertz.
pub const RESULTING_TRANSFER_FRAME_RATE: Parameter<f64, ReadOnly> =
    Parameter::new("BslResultingTransferFrameRate", CameraFloat);

/// The speed and the number of the links in use, in the camera's own words, such as
/// `CXP12_X1`. The vendor's pylon reference lists the names under
/// `CxpLinkConfigurationStatusEnum`. A link slower than expected limits the frame rate.
pub const LINK_CONFIGURATION_STATUS: Parameter<String, ReadOnly> =
    Parameter::new("CxpLinkConfigurationStatus", CameraEnumeration);

/// Moves the offsets, so write it before them.
pub const REVERSE_X: Parameter<bool> = Parameter::new("ReverseX", CameraBoolean);
/// Moves the offsets, so write it before them.
pub const REVERSE_Y: Parameter<bool> = Parameter::new("ReverseY", CameraBoolean);
pub const ACQUISITION_FRAME_RATE_ENABLE: Parameter<bool> =
    Parameter::new("AcquisitionFrameRateEnable", CameraBoolean);

pub const PIXEL_FORMAT: Parameter<PixelFormat> = Parameter::new("PixelFormat", CameraEnumeration);
// The camera model decides which names the following enumerations accept.
pub const TRIGGER_SELECTOR: Parameter<String> =
    Parameter::new("TriggerSelector", CameraEnumeration);
/// Delay in microseconds for the trigger selected with [`TRIGGER_SELECTOR`].
/// The value read back must match exactly, including when removing a delay.
pub const TRIGGER_DELAY: Parameter<f64> = Parameter::new("TriggerDelay", CameraFloat);
pub const TRIGGER_MODE: Parameter<String> = Parameter::new("TriggerMode", CameraEnumeration);
/// `CxpTrigger0` is the signal of [`LINK_TRIGGER_SOURCE`]. `CxpTrigger1` is that of
/// [`LINK_TRIGGER_1_SOURCE`], which [`Board::open`](crate::Board::open) turns off. A camera that
/// waits for it sends no image, and no error says why, until that setting is written.
pub const TRIGGER_SOURCE: Parameter<String> = Parameter::new("TriggerSource", CameraEnumeration);
pub const TRIGGER_ACTIVATION: Parameter<String> =
    Parameter::new("TriggerActivation", CameraEnumeration);
/// With a mode in which the end of the pulse ends the exposure, the camera needs a packet that
/// [`Board::open`](crate::Board::open) turns off. Write [`LINK_TRIGGER_1_SOURCE`] to get it.
pub const EXPOSURE_MODE: Parameter<String> = Parameter::new("ExposureMode", CameraEnumeration);
pub const EXPOSURE_AUTO: Parameter<String> = Parameter::new("ExposureAuto", CameraEnumeration);
pub const GAIN_AUTO: Parameter<String> = Parameter::new("GainAuto", CameraEnumeration);
pub const TEST_PATTERN: Parameter<String> = Parameter::new("TestPattern", CameraEnumeration);

/// Runs or stops the channel's trigger system. Activate it only after acquisition
/// has started. Can be written while images arrive.
pub const TRIGGER_STATE: Parameter<TriggerState> =
    Parameter::new("TriggerState", AppletWord(Applet::TriggerState));
pub const AREA_TRIGGER_MODE: Parameter<AreaTriggerMode> =
    Parameter::new("AreaTriggerMode", AppletWord(Applet::AreaTriggerMode));
/// Rate of the channel's generator in hertz.
pub const TRIGGER_OUTPUT_FREQUENCY: Parameter<f64> = Parameter::new(
    "TriggerOutputFrequency",
    AppletFloat(Applet::TriggerOutputFrequency),
)
.within(1e-5);
/// Width of the generated pulses in microseconds. The applet rounds to steps of 0.0032 µs,
/// which the tolerance covers.
pub const PULSE_GENERATOR_WIDTH: Parameter<f64> = Parameter::new(
    "TriggerPulseFormGenerator0Width",
    AppletFloat(Applet::PulseGeneratorWidth),
)
.within(PULSE_WIDTH_STEP / 2. + 1e-6);
/// The signal sent to the camera as CoaXPress trigger 0. After [`Board::open`](crate::Board::open)
/// it is the generator of the camera's own channel. The board has a code of its own for this
/// default, so it is read as [`Reading::Unlisted`] with the value 0.
pub const LINK_TRIGGER_SOURCE: Parameter<LinkTriggerSource> = Parameter::new(
    "CxpLinkTrigger0Source",
    AppletWord(Applet::LinkTriggerSource),
);
/// The signal sent to the camera as CoaXPress trigger 1.
///
/// Trigger 0 marks the start of a pulse and trigger 1 its end, each with a packet of its
/// own. By the vendor's manual a camera whose [`EXPOSURE_MODE`] is `Timed` needs only trigger
/// 0, provided that its [`TRIGGER_SOURCE`] is `CxpTrigger0`. So
/// [`Board::open`](crate::Board::open) sets this to [`LinkTrigger1Source::Ground`] for every
/// camera. A camera whose exposure ends with the pulse needs the falling edge of the generator
/// that sends trigger 0.
///
/// The vendor's default is the falling edge of the channel's own generator. A camera that
/// listens to its own channel then gets two packets for each pulse, and one that listens to
/// another channel only the first.
pub const LINK_TRIGGER_1_SOURCE: Parameter<LinkTrigger1Source> = Parameter::new(
    "CxpLinkTrigger1Source",
    AppletWord(Applet::LinkTrigger1Source),
);
/// The signal counted by [`Counter::PulsesOut`](crate::Counter::PulsesOut).
pub const TRIGGER_OUT_STATISTICS_SOURCE: Parameter<StatisticsSource> = Parameter::new(
    "TriggerOutStatisticsSource",
    AppletWord(Applet::StatisticsSource),
);
pub const OVERFLOW_EVENT_SELECT: Parameter<OverflowEvents> =
    Parameter::new("OverflowEventSelect", AppletWord(Applet::OverflowEvents));
/// Signal on front output 0. The board has one such output, whichever channel is
/// used to set it, with or without a camera. Can be written while images arrive.
/// [`Board::open`](crate::Board::open) sets it to ground.
pub const FRONT_OUTPUT_0: Parameter<FrontOutput> = Parameter::new(
    "TriggerOutSelectFrontGPO0",
    AppletWord(Applet::FrontOutput0),
);
/// Signal on front output 1, otherwise like [`FRONT_OUTPUT_0`].
pub const FRONT_OUTPUT_1: Parameter<FrontOutput> = Parameter::new(
    "TriggerOutSelectFrontGPO1",
    AppletWord(Applet::FrontOutput1),
);
/// Levels of the four front inputs, bit 0 for input 0.
pub const FRONT_INPUTS: Parameter<u32, ReadOnly> =
    Parameter::new("FrontGPI", AppletWord(Applet::FrontInputs));
/// An input pulse came earlier than the trigger rate allows. Stays set.
pub const TRIGGER_EXCEEDED_PERIOD_LIMITS: Parameter<bool, ReadOnly> = Parameter::new(
    "TriggerExceededPeriodLimits",
    AppletWord(Applet::ExceededPeriodLimits),
);
/// The channel's generator sent a pulse that no frame answered. Stays set, and is
/// set as well if the camera listens to the generator of another channel.
pub const MISSING_CAMERA_FRAME_RESPONSE: Parameter<bool, ReadOnly> = Parameter::new(
    "MissingCameraFrameResponse",
    AppletWord(Applet::MissingFrameResponse),
);

/// Settings of the DMA side, which follow the camera's image layout.
pub(crate) mod buffer {
    use super::*;
    pub const FORMAT: Parameter<BufferFormat> =
        Parameter::new("DmaFormat", AppletWord(Applet::BufferFormat));
    pub const PIXEL_FORMAT: Parameter<LinkFormat> =
        Parameter::new("DmaPixelFormat", AppletWord(Applet::LinkFormat));
    pub const BIT_ALIGNMENT: Parameter<BitAlignment> =
        Parameter::new("DmaBitAlignment", AppletWord(Applet::BitAlignment));
    pub const WIDTH: Parameter<u32> = Parameter::new("DmaWidth", AppletWord(Applet::BufferWidth));
    pub const HEIGHT: Parameter<u32> =
        Parameter::new("DmaHeight", AppletWord(Applet::BufferHeight));
}

/// The counters that a camera has for errors of the link. The selector tells which one the
/// value belongs to.
pub(crate) mod link_errors {
    use super::*;
    pub const SELECTOR: Parameter<String> =
        Parameter::new("CxpErrorCounterSelector", CameraEnumeration);
    pub const VALUE: Parameter<i64, ReadOnly> =
        Parameter::new("CxpErrorCounterValue", CameraInteger);
}

/// A value as it crosses the SDK boundary.
#[derive(Clone, Debug, PartialEq)]
pub enum Raw {
    Int(i64),
    Float(f64),
    Bool(bool),
    Text(String),
    Word(u32),
}

mod sealed {
    use super::*;

    pub trait Setting: Sized {
        /// What reading a parameter of this type returns.
        type Reading;
        fn encode(&self, driver: &dyn Driver) -> Raw;
        fn decode(raw: &Raw, driver: &dyn Driver) -> Option<Self>;
        /// `None` if the raw value has no meaning at all for this type.
        fn reading(raw: &Raw, driver: &dyn Driver) -> Option<Self::Reading>;
        fn value(&self) -> Value;
    }
    pub trait Number: Setting + Copy + PartialOrd {
        const ZERO: Self;
    }
}
pub(crate) use sealed::Setting as Codec;

/// A type that a [`Parameter`] can have.
///
/// Reading a parameter returns `T::Reading`. This is [`Reading<T>`] for the enumerations
/// in this module and `T` itself for numbers, booleans and text.
pub trait Setting: sealed::Setting {}
impl<T: sealed::Setting> Setting for T {}

/// The current value of an enumeration.
///
/// The devices know more values than this crate can write, and a board starts with some
/// of them, for example a front output on a signal that is not in [`FrontOutput`].
#[derive(Clone, Debug, PartialEq)]
pub enum Reading<T> {
    Known(T),
    /// The vendor's code in the applet, or the name in the camera.
    Unlisted(Value),
}

impl<T> Reading<T> {
    pub fn known(self) -> Option<T> {
        match self {
            Self::Known(value) => Some(value),
            Self::Unlisted(_) => None,
        }
    }
}

/// An unlisted value differs from every known one.
impl<T: PartialEq> PartialEq<T> for Reading<T> {
    fn eq(&self, other: &T) -> bool {
        matches!(self, Self::Known(value) if value == other)
    }
}

impl<T: fmt::Display> fmt::Display for Reading<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Known(value) => value.fmt(f),
            Self::Unlisted(value) => value.fmt(f),
        }
    }
}

/// A numeric type with [`Limits`].
pub trait Number: sealed::Number {}
impl<T: sealed::Number> Number for T {}

/// The accepted range of a numeric parameter with the current settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits<T> {
    pub min: T,
    pub max: T,
    /// Distance between accepted values, or `None` for a continuous range.
    pub increment: Option<T>,
}

impl Raw {
    /// Without knowing the type of the parameter.
    fn value(&self) -> Value {
        match self {
            Self::Int(v) => Value::Int(*v),
            Self::Float(v) => Value::Float(*v),
            Self::Bool(v) => Value::Bool(*v),
            Self::Text(v) => Value::Text(v.clone()),
            Self::Word(v) => Value::Int((*v).into()),
        }
    }
}

/// What `raw` means as a value of type `T`, or the bare code if it means nothing.
pub(crate) fn describe<T: Codec>(raw: &Raw, driver: &dyn Driver) -> Value {
    T::decode(raw, driver).map_or_else(|| raw.value(), |value| value.value())
}

impl Spec {
    pub(crate) fn accepts(&self, requested: &Raw, actual: &Raw) -> bool {
        match (self.tolerance, requested, actual) {
            (Some(tolerance), Raw::Float(requested), Raw::Float(actual)) => {
                tolerance.accepts(*requested, *actual)
            }
            _ => requested == actual,
        }
    }
}

impl sealed::Setting for i64 {
    type Reading = Self;
    fn reading(raw: &Raw, driver: &dyn Driver) -> Option<Self> {
        Self::decode(raw, driver)
    }
    fn encode(&self, _: &dyn Driver) -> Raw {
        Raw::Int(*self)
    }
    fn decode(raw: &Raw, _: &dyn Driver) -> Option<Self> {
        match raw {
            Raw::Int(v) => Some(*v),
            _ => None,
        }
    }
    fn value(&self) -> Value {
        Value::Int(*self)
    }
}
impl sealed::Number for i64 {
    const ZERO: Self = 0;
}
impl sealed::Setting for f64 {
    type Reading = Self;
    fn reading(raw: &Raw, driver: &dyn Driver) -> Option<Self> {
        Self::decode(raw, driver)
    }
    fn encode(&self, _: &dyn Driver) -> Raw {
        Raw::Float(*self)
    }
    fn decode(raw: &Raw, _: &dyn Driver) -> Option<Self> {
        match raw {
            Raw::Float(v) if v.is_finite() => Some(*v),
            _ => None,
        }
    }
    fn value(&self) -> Value {
        Value::Float(*self)
    }
}
impl sealed::Number for f64 {
    const ZERO: Self = 0.;
}
impl sealed::Setting for u32 {
    type Reading = Self;
    fn reading(raw: &Raw, driver: &dyn Driver) -> Option<Self> {
        Self::decode(raw, driver)
    }
    fn encode(&self, _: &dyn Driver) -> Raw {
        Raw::Word(*self)
    }
    fn decode(raw: &Raw, _: &dyn Driver) -> Option<Self> {
        match raw {
            Raw::Word(v) => Some(*v),
            _ => None,
        }
    }
    fn value(&self) -> Value {
        Value::Int((*self).into())
    }
}
/// A boolean on the camera, a yes or no code in the applet.
impl sealed::Setting for bool {
    type Reading = Self;
    fn reading(raw: &Raw, driver: &dyn Driver) -> Option<Self> {
        Self::decode(raw, driver)
    }
    fn encode(&self, _: &dyn Driver) -> Raw {
        Raw::Bool(*self)
    }
    fn decode(raw: &Raw, driver: &dyn Driver) -> Option<Self> {
        match raw {
            Raw::Bool(v) => Some(*v),
            Raw::Word(code) => [false, true]
                .into_iter()
                .find(|v| driver.code(Symbol::Flag(*v)) == *code),
            _ => None,
        }
    }
    fn value(&self) -> Value {
        Value::Bool(*self)
    }
}
impl sealed::Setting for String {
    type Reading = Self;
    fn reading(raw: &Raw, driver: &dyn Driver) -> Option<Self> {
        Self::decode(raw, driver)
    }
    fn encode(&self, _: &dyn Driver) -> Raw {
        Raw::Text(self.clone())
    }
    fn decode(raw: &Raw, _: &dyn Driver) -> Option<Self> {
        match raw {
            Raw::Text(v) => Some(v.clone()),
            _ => None,
        }
    }
    fn value(&self) -> Value {
        Value::Text(self.clone())
    }
}

/// Pixel formats that DMA can deliver.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PixelFormat {
    Mono8,
    Mono10,
    Mono12,
}

impl PixelFormat {
    const ALL: [Self; 3] = [Self::Mono8, Self::Mono10, Self::Mono12];

    /// Bytes per pixel in a delivered image.
    pub const fn bytes(self) -> usize {
        match self {
            Self::Mono8 => 1,
            Self::Mono10 | Self::Mono12 => 2,
        }
    }

    pub const fn name(self) -> &'static str {
        match self {
            Self::Mono8 => "Mono8",
            Self::Mono10 => "Mono10",
            Self::Mono12 => "Mono12",
        }
    }
}
impl fmt::Display for PixelFormat {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}
impl sealed::Setting for PixelFormat {
    type Reading = Reading<Self>;
    fn reading(raw: &Raw, driver: &dyn Driver) -> Option<Reading<Self>> {
        Some(
            Self::decode(raw, driver)
                .map_or_else(|| Reading::Unlisted(raw.value()), Reading::Known),
        )
    }
    fn encode(&self, _: &dyn Driver) -> Raw {
        Raw::Text(self.name().into())
    }
    fn decode(raw: &Raw, _: &dyn Driver) -> Option<Self> {
        let Raw::Text(name) = raw else { return None };
        Self::ALL.into_iter().find(|format| format.name() == name)
    }
    fn value(&self) -> Value {
        Value::Text(self.to_string())
    }
}

/// The applet stores these as vendor codes that only the driver knows.
macro_rules! symbolic {
    ($type:ident, $all:expr) => {
        impl sealed::Setting for $type {
            type Reading = Reading<Self>;
            fn reading(raw: &Raw, driver: &dyn Driver) -> Option<Reading<Self>> {
                Some(
                    Self::decode(raw, driver)
                        .map_or_else(|| Reading::Unlisted(raw.value()), Reading::Known),
                )
            }
            fn encode(&self, driver: &dyn Driver) -> Raw {
                Raw::Word(driver.code(Symbol::$type(*self)))
            }
            fn decode(raw: &Raw, driver: &dyn Driver) -> Option<Self> {
                let Raw::Word(code) = raw else { return None };
                $all.into_iter()
                    .find(|value| driver.code(Symbol::$type(*value)) == *code)
            }
            fn value(&self) -> Value {
                Value::Text(self.to_string())
            }
        }
    };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TriggerState {
    Active,
    /// Stops at once and may cut a pulse short.
    AsyncStop,
    /// Stops after pending pulses.
    SyncStop,
}
symbolic!(
    TriggerState,
    [Self::Active, Self::AsyncStop, Self::SyncStop]
);
impl fmt::Display for TriggerState {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(self, f)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum AreaTriggerMode {
    /// The channel's own generator makes the pulses.
    Generator,
    External,
}
symbolic!(AreaTriggerMode, [Self::Generator, Self::External]);
impl fmt::Display for AreaTriggerMode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(self, f)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum StatisticsSource {
    /// Pulse generator 0 of the channel.
    PulseGenerator0,
}
symbolic!(StatisticsSource, [Self::PulseGenerator0]);
impl fmt::Display for StatisticsSource {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(self, f)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum OverflowEvents {
    IncompleteLost,
}
symbolic!(OverflowEvents, [Self::IncompleteLost]);
impl fmt::Display for OverflowEvents {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(self, f)
    }
}

/// Pulse generator 0 of one of the four channels, which every channel can use.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Generator {
    A,
    B,
    C,
    D,
}
impl Generator {
    const ALL: [Self; 4] = [Self::A, Self::B, Self::C, Self::D];

    /// The generator that belongs to a DMA channel.
    pub fn of_channel(channel: u32) -> Option<Self> {
        Self::ALL.get(usize::try_from(channel).ok()?).copied()
    }

    /// The DMA channel that this generator belongs to.
    pub const fn channel(self) -> u32 {
        self as u32
    }
}
impl fmt::Display for Generator {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Cam{self:?}PulseGenerator0")
    }
}

/// The rising edge of a generator starts an exposure.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct LinkTriggerSource(pub Generator);
symbolic!(LinkTriggerSource, Generator::ALL.map(Self));
impl fmt::Display for LinkTriggerSource {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}RisingEdge", self.0)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum LinkTrigger1Source {
    /// Sends nothing.
    Ground,
    /// The end of each pulse of a generator.
    FallingEdge(Generator),
}
symbolic!(
    LinkTrigger1Source,
    [Self::Ground]
        .into_iter()
        .chain(Generator::ALL.map(Self::FallingEdge))
);
impl LinkTrigger1Source {
    pub(crate) fn generator(self) -> Option<Generator> {
        match self {
            Self::Ground => None,
            Self::FallingEdge(generator) => Some(generator),
        }
    }
}
impl fmt::Display for LinkTrigger1Source {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Ground => f.write_str("GND"),
            Self::FallingEdge(generator) => write!(f, "{generator}FallingEdge"),
        }
    }
}

/// The signal on a front output.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FrontOutput {
    Ground,
    FrontInput0,
    FrontInput1,
    InvertedFrontInput1,
    Generator(Generator),
}
symbolic!(
    FrontOutput,
    [
        Self::Ground,
        Self::FrontInput0,
        Self::FrontInput1,
        Self::InvertedFrontInput1,
    ]
    .into_iter()
    .chain(Generator::ALL.map(Self::Generator))
);
impl fmt::Display for FrontOutput {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Ground => f.write_str("GND"),
            Self::FrontInput0 => f.write_str("BypassFrontGPI0"),
            Self::FrontInput1 => f.write_str("BypassFrontGPI1"),
            Self::InvertedFrontInput1 => f.write_str("NotBypassFrontGPI1"),
            Self::Generator(generator) => generator.fmt(f),
        }
    }
}

/// Pixel size in DMA memory. Formats above 8 bits use 16 bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BufferFormat {
    Gray8,
    Gray16,
}
symbolic!(BufferFormat, [Self::Gray8, Self::Gray16]);
impl fmt::Display for BufferFormat {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(self, f)
    }
}

/// The pixel format that the applet expects from the camera.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinkFormat(pub PixelFormat);
symbolic!(LinkFormat, PixelFormat::ALL.map(Self));
impl fmt::Display for LinkFormat {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.0.fmt(f)
    }
}

/// Where the significant bits sit in a 16-bit pixel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BitAlignment {
    Left,
}
symbolic!(BitAlignment, [Self::Left]);
impl fmt::Display for BitAlignment {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(self, f)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_infinite_difference_is_never_within_the_tolerance() {
        let tolerance = GAIN.tolerance().unwrap();
        assert!(tolerance.accepts(5., 5.));
        for (requested, actual) in [
            (5., f64::INFINITY),
            (f64::INFINITY, 5.),
            (f64::NEG_INFINITY, f64::INFINITY),
        ] {
            assert!(
                !tolerance.accepts(requested, actual),
                "{requested} {actual}"
            );
        }
    }
}
