use crate::board::{Board, CHANNELS, Channel, lock};
use crate::driver::{Applet, Bound, CameraHandle, Driver, Symbol};
use crate::error::{Error, Result, Value};
use crate::parameter::{
    self, Codec, FrontOutput, Limits, Number, Parameter, Raw, ReadWrite, Setting, Source, Spec,
    TriggerState, describe,
};
use crate::{Count, Counter};

const MAX_XML_BYTES: usize = 16 * 1024 * 1024;

/// SDK 5.11 fills both bounds of these continuous features and then reports this
/// code, because they have no step.
const NO_STEP: i32 = -1999;
const CONTINUOUS: [&str; 3] = [
    parameter::GAIN.name(),
    parameter::GAMMA.name(),
    parameter::BLACK_LEVEL.name(),
];

impl Source {
    fn is_camera(self) -> bool {
        !matches!(self, Self::AppletWord(_) | Self::AppletFloat(_))
    }

    /// The number of the front output that this parameter switches.
    fn front_output(self) -> Option<usize> {
        match self {
            Self::AppletWord(Applet::FrontOutput0) => Some(0),
            Self::AppletWord(Applet::FrontOutput1) => Some(1),
            _ => None,
        }
    }

    fn is_trigger(self) -> bool {
        matches!(self, Self::AppletWord(Applet::TriggerState))
    }

    /// The front connector exists once per board, whichever channel reaches it.
    fn is_board_wide(self) -> bool {
        self.front_output().is_some() || matches!(self, Self::AppletWord(Applet::FrontInputs))
    }
}

/// Where a parameter is accessed.
#[derive(Clone, Copy)]
pub(crate) struct Place<'a> {
    dma: u32,
    /// `None` for what belongs to the whole board.
    camera: Option<&'a CameraHandle>,
}

impl Place<'_> {
    pub(crate) const BOARD: Self = Self {
        dma: 0,
        camera: None,
    };
}

impl<'a> From<&'a Channel> for Place<'a> {
    fn from(channel: &'a Channel) -> Self {
        Self {
            dma: channel.camera.dma,
            camera: Some(&channel.handle),
        }
    }
}

/// Only an initial read may report an optional camera feature as unavailable.
/// Keep every failed write and its readback as an error.
pub(crate) fn optional_read<T>(reading: Result<T>) -> Result<Option<T>> {
    // ERR_SGC_INVALID_FEATURE in the camera library. The same number in
    // the frame grabber library has no such meaning.
    const INVALID_FEATURE: i32 = -1102;
    match reading {
        Err(Error::Unreadable { fault, .. })
            if fault.library == crate::Library::SisoGenicam
                && fault.operation == crate::Operation::ReadParameter
                && fault.code == INVALID_FEATURE =>
        {
            Ok(None)
        }
        other => other.map(Some),
    }
}

impl Board {
    /// Reads a setting. An enumeration can have a value that this crate cannot write,
    /// see [`Reading`](parameter::Reading).
    ///
    /// The front inputs and outputs belong to the whole board. They can be read, and the
    /// outputs written, through each of the four channels, even if it has no camera.
    pub fn read<T: Setting, A>(
        &self,
        channel: u32,
        parameter: Parameter<T, A>,
    ) -> Result<T::Reading> {
        let source = parameter.spec.source;
        if source.is_board_wide() {
            return self.load(board_place(channel)?, parameter);
        }
        let channel = self.channel(channel)?;
        let _serialized = source.is_camera().then(|| lock(&channel.control));
        self.load(channel, parameter)
    }

    /// Like [`Board::read`], but returns `Ok(None)` when the camera library reports
    /// `ERR_SGC_INVALID_FEATURE` for the parameter. Other errors remain errors.
    /// Use [`Board::read`] for a feature known to exist or needed for acquisition.
    ///
    /// Selectors vary between models. If a selector exists, choose its value before
    /// reading the setting it controls. Keep other threads from changing the selector
    /// between calls. [`Board::write`] always requires a successful readback.
    pub fn read_optional<T: Setting, A>(
        &self,
        channel: u32,
        parameter: Parameter<T, A>,
    ) -> Result<Option<T::Reading>> {
        optional_read(self.read(channel, parameter))
    }

    /// Writes a setting, reads it back and returns the value in effect.
    ///
    /// A difference is [`Error::Readback`], except for a number within
    /// [`Parameter::tolerance`].
    ///
    /// While a channel acquires, only its trigger state and the front outputs can be
    /// written. These writes wait neither for a camera nor for a start or stop of a channel.
    /// A generator does not start while [`Board::start`] or [`Board::link_errors`] needs it
    /// stopped, see [`Error::TriggersKeptStopped`].
    ///
    /// After [`Error::BoardUnusable`] the generators can still be stopped and the outputs set
    /// to ground. Every other write is refused.
    ///
    /// The value is converted first, so the conversion may use the board.
    pub fn write<T: Setting>(
        &self,
        channel: u32,
        parameter: Parameter<T, ReadWrite>,
        value: impl Into<T>,
    ) -> Result<T> {
        if let Some(output) = parameter.spec.source.front_output() {
            let place = board_place(channel)?;
            let value = value.into();
            let ground = Symbol::FrontOutput(FrontOutput::Ground);
            let grounds = value.encode(&*self.driver) == Raw::Word(self.driver.code(ground));
            let mut not_grounded = lock(&self.not_grounded[output]);
            // A failed stop on another channel waits for a write that can raise an output.
            let _permit = match grounds {
                true => None,
                false => Some(self.driver.ownership().permit()?),
            };
            *not_grounded = true;
            let applied = self.store(place, parameter, value)?;
            *not_grounded = !grounds;
            return Ok(applied);
        }
        let channel = self.channel(channel)?;
        let value = value.into();
        if parameter.spec.source.is_trigger() {
            return self.switch_generator(channel, parameter, value);
        }
        let _serialized = lock(&channel.control);
        if self.may_acquire(channel) {
            return Err(Error::Acquiring {
                channel: channel.camera.dma,
            });
        }
        self.driver.ownership().usable()?;
        self.store(channel, parameter, value)
    }

    /// Writes the trigger state. Waits for no call to a camera, so that pulses can be
    /// stopped at any time.
    fn switch_generator<T: Setting>(
        &self,
        channel: &Channel,
        parameter: Parameter<T, ReadWrite>,
        value: T,
    ) -> Result<T> {
        let active = Symbol::TriggerState(TriggerState::Active);
        let activates = value.encode(&*self.driver) == Raw::Word(self.driver.code(active));
        let mut generator = lock(self.generator(channel.camera.dma));
        // Stopping a generator is allowed on every board.
        let _permit = match activates {
            true => Some(self.driver.ownership().permit()?),
            false => None,
        };
        if activates {
            if generator.kept_stopped > 0 {
                return Err(Error::TriggersKeptStopped {
                    channel: channel.camera.dma,
                });
            }
            // Remember what to undo before the write, because a failed write may still
            // have an effect.
            generator.may_run = true;
            lock(&self.session).pulse();
        }
        let applied = self.store(channel, parameter, value);
        // After an error the generator may run, even if this was a stop.
        generator.may_run = activates || applied.is_err();
        applied
    }

    /// The range that a numeric setting accepts at the moment.
    pub fn limits<T: Number, A>(
        &self,
        channel: u32,
        parameter: Parameter<T, A>,
    ) -> Result<Limits<T>> {
        let channel = self.channel(channel)?;
        let _serialized = parameter
            .spec
            .source
            .is_camera()
            .then(|| lock(&channel.control));
        let [min, max, step] = self.load_limits(channel, &parameter.spec)?;
        let unexpected = |raw| unexpected::<T>(channel.into(), &parameter.spec, raw, &*self.driver);
        let bound = |raw| T::decode(raw, &*self.driver).ok_or_else(|| unexpected(raw));
        let increment = bound(&step)?;
        if increment < T::ZERO {
            return Err(unexpected(&step));
        }
        let (lowest, highest) = (bound(&min)?, bound(&max)?);
        if lowest > highest {
            return Err(unexpected(&max));
        }
        Ok(Limits {
            min: lowest,
            max: highest,
            increment: Some(increment).filter(|step| *step > T::ZERO),
        })
    }

    /// The current reading of a counter. Never waits for another thread.
    pub fn counter(&self, channel: u32, counter: Counter) -> Result<Count> {
        let channel = self.channel(channel)?;
        let parameter = Applet::Counter(counter);
        let register = if counter.is_per_connector() {
            self.driver
                .field_entry(self.grabber(), parameter, channel.camera.port)
        } else {
            self.driver
                .word(self.grabber(), channel.camera.dma, parameter)
        }
        .map_err(|fault| Error::Unreadable {
            channel: channel.camera.dma,
            parameter: counter.name(),
            fault,
        })?;
        counter
            .decode(register)
            .ok_or_else(|| Error::UnexpectedValue {
                channel: channel.camera.dma,
                parameter: counter.name(),
                value: Value::Int(register.into()),
            })
    }

    /// The largest register value that the installed applet states for a counter,
    /// including an overflow flag. Compare it with [`Counter::width`].
    pub fn counter_maximum(&self, channel: u32, counter: Counter) -> Result<u32> {
        let channel = self.channel(channel)?;
        let text = self
            .driver
            .bound(
                self.grabber(),
                channel.camera.dma,
                Applet::Counter(counter),
                Bound::Max,
            )
            .map_err(|fault| Error::Unreadable {
                channel: channel.camera.dma,
                parameter: counter.name(),
                fault,
            })?;
        text.trim().parse().map_err(|_| Error::UnexpectedValue {
            channel: channel.camera.dma,
            parameter: counter.name(),
            value: Value::Text(text),
        })
    }

    /// Ticks per second of the clock behind [`Frame::ticks`](crate::Frame::ticks).
    pub fn frequency(&self, channel: u32) -> Result<u64> {
        let dma = self.channel(channel)?.camera.dma;
        match self.driver.clock_frequency(self.grabber(), dma) {
            Ok(0) => Err(Error::UnexpectedValue {
                channel: dma,
                parameter: "transfer clock frequency",
                value: Value::Int(0),
            }),
            Ok(frequency) => Ok(frequency),
            Err(fault) => Err(fault.on(dma)),
        }
    }

    /// The feature description of the connected camera.
    pub fn camera_xml(&self, channel: u32) -> Result<Vec<u8>> {
        let channel = self.channel(channel)?;
        let dma = channel.camera.dma;
        let _serialized = lock(&channel.control);
        let read = |buffer: Option<&mut [u8]>| {
            self.driver
                .camera_xml(&channel.handle, buffer)
                .map_err(|fault| fault.on(dma))
        };
        let size = read(None)?;
        if !(1..=MAX_XML_BYTES).contains(&size) {
            return Err(Error::UnexpectedValue {
                channel: dma,
                parameter: "camera description size",
                value: Value::Int(size.try_into().unwrap_or(i64::MAX)),
            });
        }
        let mut xml = vec![0; size];
        let written = read(Some(&mut xml))?;
        xml.truncate(written);
        while xml.last() == Some(&0) {
            xml.pop();
        }
        Ok(xml)
    }

    /// Writes ground to every front output that may be at another level, and reads it
    /// back.
    pub(crate) fn ground_outputs(&self) -> Vec<Error> {
        let outputs = [parameter::FRONT_OUTPUT_0, parameter::FRONT_OUTPUT_1];
        let mut failures = vec![];
        for (state, output) in self.not_grounded.iter().zip(outputs) {
            let mut not_grounded = lock(state);
            if *not_grounded {
                match self.store(Place::BOARD, output, FrontOutput::Ground) {
                    Ok(_) => *not_grounded = false,
                    Err(error) => failures.push(error),
                }
            }
        }
        failures
    }

    /// Reads without taking a lock.
    pub(crate) fn load<'a, T: Setting, A>(
        &self,
        place: impl Into<Place<'a>>,
        parameter: Parameter<T, A>,
    ) -> Result<T::Reading> {
        let (place, spec) = (place.into(), parameter.spec);
        let raw = self.load_raw(place, &spec)?;
        T::reading(&raw, &*self.driver)
            .ok_or_else(|| unexpected::<T>(place, &spec, &raw, &*self.driver))
    }

    /// Writes and verifies without taking a lock or noting what to undo.
    pub(crate) fn store<'a, T: Setting>(
        &self,
        place: impl Into<Place<'a>>,
        parameter: Parameter<T, ReadWrite>,
        value: T,
    ) -> Result<T> {
        let (place, spec) = (place.into(), parameter.spec);
        let requested = value.encode(&*self.driver);
        let valid = match &requested {
            Raw::Float(number) => number.is_finite(),
            // The vendor library takes C strings. The names of parameters are constants.
            Raw::Text(text) => !text.contains('\0'),
            Raw::Int(_) | Raw::Bool(_) | Raw::Word(_) => true,
        };
        if !valid {
            return Err(Error::InvalidValue {
                channel: place.dma,
                parameter: spec.name,
                value: value.value(),
            });
        }
        self.store_raw(place, &spec, &requested)
            .map_err(|fault| Error::Rejected {
                channel: place.dma,
                parameter: spec.name,
                requested: value.value(),
                fault,
            })?;
        let actual = self.load_raw(place, &spec)?;
        match T::decode(&actual, &*self.driver) {
            Some(applied) if spec.accepts(&requested, &actual) => Ok(applied),
            _ => Err(Error::Readback {
                channel: place.dma,
                parameter: spec.name,
                requested: value.value(),
                actual: describe::<T>(&actual, &*self.driver),
                tolerance: spec.tolerance,
            }),
        }
    }

    fn load_raw(&self, Place { dma, camera }: Place, spec: &Spec) -> Result<Raw> {
        let (driver, name) = (&self.driver, spec.name);
        let camera = || camera.expect("camera settings are read through their channel");
        match spec.source {
            Source::CameraInteger => driver.integer(camera(), name).map(Raw::Int),
            Source::CameraFloat => driver.float(camera(), name).map(Raw::Float),
            Source::CameraBoolean => driver.boolean(camera(), name).map(Raw::Bool),
            Source::CameraEnumeration => driver.enumeration(camera(), name).map(Raw::Text),
            Source::AppletWord(id) => driver.word(self.grabber(), dma, id).map(Raw::Word),
            Source::AppletFloat(id) => driver.real(self.grabber(), dma, id).map(Raw::Float),
        }
        .map_err(|fault| Error::Unreadable {
            channel: dma,
            parameter: name,
            fault,
        })
    }

    fn store_raw(
        &self,
        Place { dma, camera }: Place,
        spec: &Spec,
        value: &Raw,
    ) -> crate::driver::Call<()> {
        let (driver, name) = (&self.driver, spec.name);
        let camera = || camera.expect("camera settings are written through their channel");
        match (spec.source, value) {
            (Source::CameraInteger, Raw::Int(v)) => driver.set_integer(camera(), name, *v),
            (Source::CameraFloat, Raw::Float(v)) => driver.set_float(camera(), name, *v),
            (Source::CameraBoolean, Raw::Bool(v)) => driver.set_boolean(camera(), name, *v),
            (Source::CameraEnumeration, Raw::Text(v)) => driver.set_enumeration(camera(), name, v),
            (Source::AppletWord(id), Raw::Word(v)) => driver.set_word(self.grabber(), dma, id, *v),
            (Source::AppletFloat(id), Raw::Float(v)) => {
                driver.set_real(self.grabber(), dma, id, *v)
            }
            _ => unreachable!("the type of a writable parameter fits its source"),
        }
    }

    /// Smallest, largest and step.
    fn load_limits(&self, channel: &Channel, spec: &Spec) -> Result<[Raw; 3]> {
        let (driver, camera, name) = (&self.driver, &channel.handle, spec.name);
        let dma = channel.camera.dma;
        let unreadable = |fault| Error::Unreadable {
            channel: dma,
            parameter: name,
            fault,
        };
        match spec.source {
            Source::CameraInteger => driver
                .integer_limits(camera, name)
                .map(|limits| limits.map(Raw::Int))
                .map_err(unreadable),
            Source::CameraFloat => {
                let (limits, result) = driver.float_limits(camera, name);
                match result {
                    Err(fault)
                        if fault.code != NO_STEP
                            || !CONTINUOUS.contains(&name)
                            || !(limits.min.is_finite()
                                && limits.max.is_finite()
                                && limits.min <= limits.max) =>
                    {
                        Err(unreadable(fault))
                    }
                    Err(_) => Ok([limits.min, limits.max, 0.].map(Raw::Float)),
                    Ok(()) => Ok([limits.min, limits.max, limits.step].map(Raw::Float)),
                }
            }
            Source::AppletFloat(id) => {
                let bound = |bound| -> Result<Raw> {
                    let text = driver
                        .bound(self.grabber(), dma, id, bound)
                        .map_err(unreadable)?;
                    text.trim()
                        .parse()
                        .map(Raw::Float)
                        .map_err(|_| Error::UnexpectedValue {
                            channel: dma,
                            parameter: name,
                            value: Value::Text(text),
                        })
                };
                let step = match bound(Bound::Step) {
                    // The applet does not state a step for every parameter. The vendor
                    // does not document a code for that, so any code has to count as no
                    // step. Code 0 stands for an unusable text.
                    Err(Error::Unreadable { fault, .. }) if fault.code != 0 => Raw::Float(0.),
                    step => step?,
                };
                Ok([bound(Bound::Min)?, bound(Bound::Max)?, step])
            }
            Source::CameraBoolean | Source::CameraEnumeration | Source::AppletWord(_) => {
                unreachable!("only integers and floats are numbers")
            }
        }
    }
}

/// Accepts every channel of the board, with or without a camera.
fn board_place(channel: u32) -> Result<Place<'static>> {
    if channel >= CHANNELS {
        return Err(Error::UnknownChannel { channel });
    }
    Ok(Place {
        dma: channel,
        camera: None,
    })
}

fn unexpected<T: Codec>(place: Place, spec: &Spec, raw: &Raw, driver: &dyn Driver) -> Error {
    Error::UnexpectedValue {
        channel: place.dma,
        parameter: spec.name,
        value: describe::<T>(raw, driver),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::driver::FloatLimits;
    use crate::driver::simulated::{Simulated, camera, fault, summary};
    use crate::parameter::*;
    use crate::{Library, Operation};
    use std::panic::{AssertUnwindSafe, catch_unwind};
    use std::sync::{Arc, Barrier, mpsc};
    use std::time::Duration;

    /// One camera on channel 2 and connector 3.
    fn board() -> (Arc<Simulated>, Board) {
        let sim = Simulated::new(vec![camera("cam-x", 2, 3)]);
        let board = Board::open_with(sim.clone(), None, &[]).unwrap();
        (sim, board)
    }

    /// Makes a call on another thread, so that a call that waits for a lock of this
    /// thread fails the test instead of hanging it.
    fn without_waiting<T: Send + 'static>(
        board: &Arc<Board>,
        call: impl FnOnce(&Board) -> T + Send + 'static,
    ) -> T {
        let (sender, result) = mpsc::channel();
        let board = board.clone();
        std::thread::spawn(move || sender.send(call(&board)));
        result
            .recv_timeout(Duration::from_secs(5))
            .expect("the call must finish without waiting for a lock")
    }

    fn stick(sim: &Simulated, name: &str, value: Raw) {
        sim.state().stuck.insert((2, name.into()), value);
    }

    #[test]
    fn every_kind_of_setting_is_written_and_read_back() {
        let (sim, board) = board();
        assert_eq!(board.write(2, WIDTH, 2448), Ok(2448));
        assert_eq!(board.write(2, EXPOSURE_TIME, 4000.5), Ok(4000.5));
        assert_eq!(board.write(2, REVERSE_X, true), Ok(true));
        assert_eq!(board.write(2, TRIGGER_MODE, "On"), Ok("On".into()));
        assert_eq!(
            board.write(2, PIXEL_FORMAT, PixelFormat::Mono12),
            Ok(PixelFormat::Mono12)
        );
        assert_eq!(board.write(2, TRIGGER_OUTPUT_FREQUENCY, 200.), Ok(200.));
        for generator in [Generator::A, Generator::D] {
            let source = LinkTriggerSource(generator);
            assert_eq!(board.write(2, LINK_TRIGGER_SOURCE, source), Ok(source));
            assert_eq!(
                board.read(2, LINK_TRIGGER_SOURCE),
                Ok(Reading::Known(source))
            );
            for source in [
                LinkTrigger1Source::FallingEdge(generator),
                LinkTrigger1Source::Ground,
            ] {
                assert_eq!(board.write(2, LINK_TRIGGER_1_SOURCE, source), Ok(source));
                assert_eq!(
                    board.read(2, LINK_TRIGGER_1_SOURCE),
                    Ok(Reading::Known(source))
                );
            }
        }
        assert_eq!(board.read(2, WIDTH), Ok(2448));
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn a_different_readback_is_an_error_for_every_kind_of_setting() {
        let (sim, board) = board();
        let running = sim.state().code(Symbol::TriggerState(TriggerState::Active));
        for (name, value) in [
            ("Width", Raw::Int(2432)),
            ("ExposureTime", Raw::Float(4000.4)),
            ("ReverseX", Raw::Bool(false)),
            ("TriggerMode", Raw::Text("Off".into())),
            ("PixelFormat", Raw::Text("Mono12p".into())),
            ("TriggerOutputFrequency", Raw::Float(199.9)),
            ("TriggerState", Raw::Word(running)),
            ("LinkTriggerSource", Raw::Word(7)),
        ] {
            stick(&sim, name, value);
        }
        let text = |text: &str| Value::Text(text.into());
        let readback = |parameter, requested, actual| {
            Some(Error::Readback {
                channel: 2,
                parameter,
                requested,
                actual,
                tolerance: None,
            })
        };
        assert_eq!(
            board.write(2, WIDTH, 2448).err(),
            readback("Width", Value::Int(2448), Value::Int(2432))
        );
        assert_eq!(
            board.write(2, EXPOSURE_TIME, 4000.).err(),
            Some(Error::Readback {
                channel: 2,
                parameter: "ExposureTime",
                requested: Value::Float(4000.),
                actual: Value::Float(4000.4),
                tolerance: EXPOSURE_TIME.tolerance(),
            })
        );
        assert_eq!(
            board.write(2, REVERSE_X, true).err(),
            readback("ReverseX", Value::Bool(true), Value::Bool(false))
        );
        assert_eq!(
            board.write(2, TRIGGER_MODE, "On").err(),
            readback("TriggerMode", text("On"), text("Off"))
        );
        assert_eq!(
            board.write(2, PIXEL_FORMAT, PixelFormat::Mono8).err(),
            readback("PixelFormat", text("Mono8"), text("Mono12p"))
        );
        assert_eq!(
            board.write(2, TRIGGER_OUTPUT_FREQUENCY, 200.).err(),
            Some(Error::Readback {
                channel: 2,
                parameter: "TriggerOutputFrequency",
                requested: Value::Float(200.),
                actual: Value::Float(199.9),
                tolerance: TRIGGER_OUTPUT_FREQUENCY.tolerance(),
            })
        );
        assert_eq!(
            board.write(2, TRIGGER_STATE, TriggerState::SyncStop).err(),
            readback("TriggerState", text("SyncStop"), text("Active"))
        );
        assert_eq!(
            board
                .write(2, LINK_TRIGGER_SOURCE, LinkTriggerSource(Generator::B))
                .err(),
            readback(
                "CxpLinkTrigger0Source",
                text("CamBPulseGenerator0RisingEdge"),
                Value::Int(7)
            )
        );
    }

    #[test]
    fn a_number_rounded_to_the_next_device_step_is_accepted_and_returned() {
        let (sim, board) = board();
        // Requested values and what a device with the named resolution stores.
        for (requested, stored) in [(1., 1.0016), (5., 5.0016), (4., 4.)] {
            stick(&sim, "PulseGeneratorWidth", Raw::Float(stored));
            assert_eq!(board.write(2, PULSE_GENERATOR_WIDTH, requested), Ok(stored));
        }
        for (requested, stored) in [(40000.001, 40000.), (40000.0016, 40000.0032)] {
            stick(&sim, "PulseGeneratorWidth", Raw::Float(stored));
            assert_eq!(board.write(2, PULSE_GENERATOR_WIDTH, requested), Ok(stored));
        }
        // More than the absolute tolerance, but only rounding for a number of this size.
        let (requested, stored) = (30_000_000., 30_000_000.000_015);
        stick(&sim, "TriggerOutputFrequency", Raw::Float(stored));
        assert_eq!(
            board.write(2, TRIGGER_OUTPUT_FREQUENCY, requested),
            Ok(stored)
        );
        for requested in [0.45, 0.7, 2.2_f64] {
            let stored = (requested * 65536.).round() / 65536.;
            assert_ne!(stored, requested);
            stick(&sim, "Gamma", Raw::Float(stored));
            assert_eq!(board.write(2, GAMMA, requested), Ok(stored));
        }
        stick(&sim, "Gain", Raw::Float(6.000066));
        assert_eq!(board.write(2, GAIN, 6.), Ok(6.000066));
    }

    #[test]
    fn a_number_changed_by_more_than_rounding_is_refused() {
        let (sim, board) = board();
        stick(&sim, "PulseGeneratorWidth", Raw::Float(4.0032));
        assert!(board.write(2, PULSE_GENERATOR_WIDTH, 4.).is_err());
        stick(&sim, "Gamma", Raw::Float(1. + 1. / 65536.));
        assert!(board.write(2, GAMMA, 1.).is_err());
        stick(&sim, "ExposureTime", Raw::Float(4000.));
        assert!(board.write(2, EXPOSURE_TIME, 4000.4).is_err());
        // Half a step stays the limit for large numbers.
        for (requested, stored) in [(40000., 40000.0032), (68000000., 67999999.9968)] {
            stick(&sim, "PulseGeneratorWidth", Raw::Float(stored));
            assert!(board.write(2, PULSE_GENERATOR_WIDTH, requested).is_err());
        }
        stick(&sim, "ExposureTime", Raw::Float(9_999_999.));
        assert!(board.write(2, EXPOSURE_TIME, 10_000_000.).is_err());
        stick(&sim, "BlackLevel", Raw::Float(1.0625));
        assert!(board.write(2, BLACK_LEVEL, 1.05).is_err());
    }

    #[test]
    fn a_readback_error_states_the_tolerance() {
        let (sim, board) = board();
        stick(&sim, "Gain", Raw::Float(6.5));
        let tolerance = Tolerance {
            absolute: 1e-4,
            relative: 1e-12,
        };
        assert_eq!(GAIN.tolerance(), Some(tolerance));
        assert_eq!(WIDTH.tolerance(), None);
        assert_eq!(
            board.write(2, GAIN, 6.),
            Err(Error::Readback {
                channel: 2,
                parameter: "Gain",
                requested: Value::Float(6.),
                actual: Value::Float(6.5),
                tolerance: Some(tolerance),
            })
        );
    }

    #[test]
    fn a_refused_value_differs_from_a_failed_readback() {
        let (sim, board) = board();
        sim.fail_parameter(Operation::WriteParameter, 2, "Gain", -1009);
        assert_eq!(
            board.write(2, GAIN, 99.),
            Err(Error::Rejected {
                channel: 2,
                parameter: "Gain",
                requested: Value::Float(99.),
                fault: fault(Operation::WriteParameter, Library::SisoGenicam, -1009),
            })
        );
        sim.heal();
        sim.fail_parameter(Operation::ReadParameter, 2, "Gain", -1015);
        assert_eq!(
            board.write(2, GAIN, 6.),
            Err(Error::Unreadable {
                channel: 2,
                parameter: "Gain",
                fault: fault(Operation::ReadParameter, Library::SisoGenicam, -1015),
            })
        );
    }

    #[test]
    fn a_fault_names_the_library_that_was_called() {
        let (sim, board) = board();
        let library = |error: Option<Error>| match error {
            Some(Error::Rejected { fault, .. } | Error::Unreadable { fault, .. }) => fault.library,
            other => panic!("no fault: {other:?}"),
        };
        for operation in [Operation::WriteParameter, Operation::ReadParameter] {
            sim.fail(operation, 2, -1);
            let camera = board.write(2, GAIN, 6.).err();
            assert_eq!(library(camera), Library::SisoGenicam);
            let applet = board.write(2, TRIGGER_OUTPUT_FREQUENCY, 6.).err();
            assert_eq!(library(applet), Library::Fglib5);
            sim.heal();
        }
        sim.fail(Operation::ReadLimits, 2, -1);
        let camera = board.limits(2, WIDTH).err();
        assert_eq!(library(camera), Library::SisoGenicam);
        let applet = board.limits(2, TRIGGER_OUTPUT_FREQUENCY).err();
        assert_eq!(library(applet), Library::Fglib5);
    }

    #[test]
    fn a_number_that_is_not_finite_never_reaches_the_camera() {
        let (sim, board) = board();
        sim.take_steps();
        for value in [f64::NAN, f64::INFINITY] {
            assert!(matches!(
                board.write(2, GAIN, value),
                Err(Error::InvalidValue {
                    parameter: "Gain",
                    ..
                })
            ));
        }
        assert_eq!(sim.take_steps(), []);
    }

    #[test]
    fn a_text_with_a_zero_byte_never_reaches_the_camera() {
        let (sim, board) = board();
        sim.take_steps();
        assert_eq!(
            board.write(2, TRIGGER_MODE, "On\0Off"),
            Err(Error::InvalidValue {
                channel: 2,
                parameter: "TriggerMode",
                value: Value::Text("On\0Off".into()),
            })
        );
        assert_eq!(sim.take_steps(), []);
    }

    #[test]
    fn a_freshly_powered_board_can_be_read_and_used() {
        let (sim, board) = board();
        assert_eq!(
            board.read(2, TRIGGER_STATE),
            Ok(Reading::Known(TriggerState::SyncStop))
        );
        assert_eq!(
            board.read(2, AREA_TRIGGER_MODE),
            Ok(Reading::Known(AreaTriggerMode::Generator))
        );
        assert_eq!(
            board.read(2, TRIGGER_OUT_STATISTICS_SOURCE),
            Ok(Reading::Known(StatisticsSource::PulseGenerator0))
        );
        assert_eq!(
            board.read(2, OVERFLOW_EVENT_SELECT),
            Ok(Reading::Known(OverflowEvents::IncompleteLost))
        );
        assert_eq!(
            board.read(2, LINK_TRIGGER_SOURCE),
            Ok(Reading::Unlisted(Value::Int(0)))
        );
        for output in [FRONT_OUTPUT_0, FRONT_OUTPUT_1] {
            let ground = Ok(Reading::Known(FrontOutput::Ground));
            assert_eq!(board.read(2, output), ground);
        }
        board
            .write(2, FRONT_OUTPUT_1, FrontOutput::FrontInput1)
            .unwrap();
        board.close().unwrap();
        sim.assert_released();
        let ground = sim.code(Symbol::FrontOutput(FrontOutput::Ground));
        let state = sim.state();
        assert_eq!(state.words[&(0, Applet::FrontOutput0)], ground);
        assert_eq!(state.words[&(0, Applet::FrontOutput1)], ground);
    }

    #[test]
    fn an_unlisted_value_is_reported_for_every_enumeration() {
        let (sim, board) = board();
        fn unlisted<T: Setting<Reading = Reading<T>>>(
            sim: &Simulated,
            board: &Board,
            parameter: Parameter<T>,
            register: &str,
        ) {
            stick(sim, register, Raw::Word(9));
            let reading = board.read(2, parameter);
            assert!(
                matches!(reading, Ok(Reading::Unlisted(Value::Int(9)))),
                "{register}"
            );
        }
        unlisted(&sim, &board, TRIGGER_STATE, "TriggerState");
        unlisted(&sim, &board, AREA_TRIGGER_MODE, "AreaTriggerMode");
        unlisted(&sim, &board, LINK_TRIGGER_SOURCE, "LinkTriggerSource");
        unlisted(&sim, &board, LINK_TRIGGER_1_SOURCE, "LinkTrigger1Source");
        unlisted(
            &sim,
            &board,
            TRIGGER_OUT_STATISTICS_SOURCE,
            "StatisticsSource",
        );
        unlisted(&sim, &board, OVERFLOW_EVENT_SELECT, "OverflowEvents");
        unlisted(&sim, &board, FRONT_OUTPUT_0, "FrontOutput0");
        unlisted(&sim, &board, FRONT_OUTPUT_1, "FrontOutput1");

        stick(&sim, "PixelFormat", Raw::Text("Mono12p".into()));
        assert_eq!(
            board.read(2, PIXEL_FORMAT),
            Ok(Reading::Unlisted(Value::Text("Mono12p".into())))
        );
    }

    #[test]
    fn a_flag_is_either_yes_or_no() {
        let (sim, board) = board();
        stick(&sim, "MissingFrameResponse", Raw::Word(2));
        assert_eq!(
            board.read(2, MISSING_CAMERA_FRAME_RESPONSE),
            Err(Error::UnexpectedValue {
                channel: 2,
                parameter: "MissingCameraFrameResponse",
                value: Value::Int(2),
            })
        );
    }

    fn processing_controls() -> (Arc<Simulated>, Board) {
        let (sim, board) = board();
        let features = [
            ("TriggerSelector", Raw::Text("AcquisitionStart".into())),
            ("TriggerDelay", Raw::Float(5.5)),
            ("BinningSelector", Raw::Text("Region1".into())),
            ("BinningHorizontal", Raw::Int(2)),
            ("BinningVertical", Raw::Int(4)),
            ("DigitalShift", Raw::Int(3)),
            ("LUTSelector", Raw::Text("Luminance".into())),
            ("LUTEnable", Raw::Bool(true)),
        ];
        sim.state().cameras[0]
            .features
            .extend(features.map(|(name, value)| (name.to_owned(), value)));
        (sim, board)
    }

    #[test]
    fn delay_binning_shift_and_lookup_table_are_read_back() {
        fn check<T: Setting<Reading = T> + Clone + PartialEq + std::fmt::Debug>(
            board: &Board,
            parameter: Parameter<T>,
            previous: T,
            value: T,
        ) {
            assert_eq!(board.read_optional(2, parameter), Ok(Some(previous)));
            assert_eq!(board.write(2, parameter, value.clone()), Ok(value.clone()));
            assert_eq!(board.read(2, parameter), Ok(value));
        }
        let (sim, board) = processing_controls();
        check(
            &board,
            TRIGGER_SELECTOR,
            "AcquisitionStart".into(),
            "FrameStart".into(),
        );
        check(&board, TRIGGER_DELAY, 5.5, 0.);
        check(&board, BINNING_SELECTOR, "Region1".into(), "Sensor".into());
        check(&board, BINNING_HORIZONTAL, 2, 1);
        check(&board, BINNING_VERTICAL, 4, 1);
        check(&board, DIGITAL_SHIFT, 3, 0);
        check(&board, LUT_SELECTOR, "Luminance".into(), "Luminance".into());
        check(&board, LUT_ENABLE, true, false);
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn only_a_missing_camera_feature_is_optional() {
        let (sim, board) = board();
        assert_eq!(board.read_optional(2, TRIGGER_DELAY), Ok(None));
        assert_eq!(board.read_optional(2, BINNING_SELECTOR), Ok(None));
        assert_eq!(board.read_optional(2, BINNING_HORIZONTAL), Ok(None));
        assert_eq!(board.read_optional(2, BINNING_VERTICAL), Ok(None));
        assert_eq!(board.read_optional(2, DIGITAL_SHIFT), Ok(None));
        assert_eq!(board.read_optional(2, LUT_SELECTOR), Ok(None));
        assert_eq!(board.read_optional(2, LUT_ENABLE), Ok(None));
        assert_eq!(
            board.read_optional(0, TRIGGER_DELAY),
            Err(Error::UnknownChannel { channel: 0 })
        );
        sim.fail_parameter(Operation::ReadParameter, 2, "TriggerDelay", -1999);
        assert!(matches!(
            board.read_optional(2, TRIGGER_DELAY),
            Err(Error::Unreadable { .. })
        ));
        sim.heal();
        sim.fail_parameter(Operation::ReadParameter, 2, "TriggerState", -1102);
        assert!(matches!(
            board.read_optional(2, TRIGGER_STATE),
            Err(Error::Unreadable { .. })
        ));
        sim.heal();
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn optional_controls_still_require_successful_writes_and_exact_readback() {
        let (sim, board) = processing_controls();
        sim.fail_parameter(Operation::WriteParameter, 2, "DigitalShift", -1102);
        assert!(matches!(
            board.write(2, DIGITAL_SHIFT, 0),
            Err(Error::Rejected { .. })
        ));
        sim.heal();
        sim.fail_parameter(Operation::ReadParameter, 2, "LUTEnable", -1102);
        assert!(matches!(
            board.write(2, LUT_ENABLE, false),
            Err(Error::Unreadable { .. })
        ));
        sim.heal();
        stick(&sim, "TriggerDelay", Raw::Float(0.0001));
        assert!(matches!(
            board.write(2, TRIGGER_DELAY, 0.),
            Err(Error::Readback { .. })
        ));
        stick(&sim, "BinningSelector", Raw::Text("Region1".into()));
        assert!(matches!(
            board.write(2, BINNING_SELECTOR, "Sensor"),
            Err(Error::Readback { .. })
        ));
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn an_absent_camera_feature_carries_the_vendor_code() {
        let (_sim, board) = board();
        assert_eq!(
            board.read(2, ACQUISITION_FRAME_RATE_ENABLE),
            Err(Error::Unreadable {
                channel: 2,
                parameter: "AcquisitionFrameRateEnable",
                fault: fault(Operation::ReadParameter, Library::SisoGenicam, -1102),
            })
        );
    }

    #[test]
    fn a_running_channel_accepts_only_trigger_and_output_changes() {
        let (sim, board) = board();
        board.start(2, 2).unwrap();
        sim.take_steps();
        assert_eq!(
            board.write(2, GAIN, 1.),
            Err(Error::Acquiring { channel: 2 })
        );
        assert_eq!(sim.take_steps(), []);
        board
            .write(2, FRONT_OUTPUT_0, FrontOutput::Generator(Generator::C))
            .unwrap();
        board.write(2, TRIGGER_STATE, TriggerState::Active).unwrap();
        board.stop(2).unwrap();
        board.write(2, GAIN, 1.).unwrap();
    }

    #[test]
    fn a_failed_trigger_start_is_still_undone() {
        let (sim, board) = board();
        sim.fail_parameter(Operation::ReadParameter, 2, "TriggerState", -2070);
        board
            .write(2, TRIGGER_STATE, TriggerState::Active)
            .unwrap_err();
        sim.heal();
        board.close().unwrap();
        let state = sim.state();
        let register = state.words[&(2, Applet::TriggerState)];
        drop(state);
        assert_eq!(
            register,
            sim.code(Symbol::TriggerState(TriggerState::SyncStop))
        );
    }

    #[test]
    fn a_failed_trigger_stop_is_repeated_at_release() {
        let stop = "write a parameter 2: TriggerState TriggerState(SyncStop)";
        for keeps_running in [false, true] {
            let (sim, board) = board();
            let active = sim.code(Symbol::TriggerState(TriggerState::Active));
            stick(&sim, "TriggerState", Raw::Word(active));
            let still_running = Error::Readback {
                channel: 2,
                parameter: "TriggerState",
                requested: Value::Text("SyncStop".into()),
                actual: Value::Text("Active".into()),
                tolerance: None,
            };
            // This board never activated the generator itself.
            assert_eq!(
                board.write(2, TRIGGER_STATE, TriggerState::SyncStop),
                Err(still_running.clone())
            );
            if !keeps_running {
                sim.state().stuck.clear();
            }
            sim.take_steps();
            let closed = board.close();
            assert!(summary(&sim.take_steps()).iter().any(|step| step == stop));
            let expected = Error::Cleanup {
                cause: None,
                failures: vec![still_running],
            };
            assert_eq!(closed, if keeps_running { Err(expected) } else { Ok(()) });
        }
    }

    #[test]
    fn an_output_whose_write_or_readback_failed_is_still_grounded() {
        for failing in [Operation::WriteParameter, Operation::ReadParameter] {
            let (sim, board) = board();
            sim.fail_parameter(failing, 2, "FrontOutput1", -2070);
            board
                .write(2, FRONT_OUTPUT_1, FrontOutput::FrontInput1)
                .unwrap_err();
            sim.heal();
            sim.take_steps();
            board.close().unwrap();
            let grounded = "write a parameter 0: FrontOutput1 FrontOutput(Ground)";
            let steps = summary(&sim.take_steps());
            assert!(steps.iter().any(|step| step == grounded), "{failing}");
            let ground = sim.code(Symbol::FrontOutput(FrontOutput::Ground));
            assert_eq!(sim.state().words[&(0, Applet::FrontOutput1)], ground);
        }
    }

    #[test]
    fn threads_can_switch_an_output_through_different_channels() {
        let sim = Simulated::new(vec![camera("cam-x", 2, 3), camera("cam-y", 0, 1)]);
        let board = Board::open_with(sim.clone(), None, &[]).unwrap();
        // Leaves time for the other thread between a write and its readback.
        sim.state().read_delay = Duration::from_micros(300);
        let start = Barrier::new(2);
        for register in [FRONT_OUTPUT_0, FRONT_OUTPUT_1] {
            std::thread::scope(|scope| {
                for (channel, output) in [(2, FrontOutput::FrontInput1), (0, FrontOutput::Ground)] {
                    let (board, start) = (&board, &start);
                    scope.spawn(move || {
                        start.wait();
                        for _ in 0..20 {
                            assert_eq!(board.write(channel, register, output), Ok(output));
                        }
                    });
                }
            });
        }
    }

    #[test]
    fn grounding_either_front_output_does_not_wait_for_the_other() {
        let ground = FrontOutput::Ground;
        for (slow, other) in [
            (FRONT_OUTPUT_0, FRONT_OUTPUT_1),
            (FRONT_OUTPUT_1, FRONT_OUTPUT_0),
        ] {
            for held in [Operation::WriteParameter, Operation::ReadParameter] {
                let (sim, board) = board();
                let board = Arc::new(board);
                for output in [slow, other] {
                    board.write(2, output, FrontOutput::FrontInput1).unwrap();
                }
                std::thread::scope(|scope| {
                    let hold = sim.hold(held);
                    let first = scope.spawn(|| board.write(2, slow, ground));
                    hold.reached();
                    let second =
                        without_waiting(&board, move |board| board.write(2, other, ground));
                    assert_eq!(second, Ok(ground));
                    drop(hold);
                    assert_eq!(first.join().unwrap(), Ok(ground));
                });
            }
        }
    }

    #[test]
    fn a_front_output_does_not_wait_for_a_busy_channel() {
        let (_sim, board) = board();
        let board = Arc::new(board);
        let channel = board.channel(2).unwrap();
        let _control = lock(&channel.control);
        let _stream = lock(&channel.stream);
        let output = FrontOutput::FrontInput1;
        let written = without_waiting(&board, move |board| board.write(2, FRONT_OUTPUT_1, output));
        assert_eq!(written, Ok(output));
    }

    #[test]
    fn converting_a_value_may_use_the_board() {
        struct CurrentGain<'a>(&'a Board);
        impl From<CurrentGain<'_>> for f64 {
            fn from(CurrentGain(board): CurrentGain) -> Self {
                board.read(2, GAIN).unwrap()
            }
        }
        struct AfterOtherOutput<'a>(&'a Board);
        impl From<AfterOtherOutput<'_>> for FrontOutput {
            fn from(AfterOtherOutput(board): AfterOtherOutput) -> Self {
                board.write(2, FRONT_OUTPUT_0, Self::Ground).unwrap()
            }
        }
        let (_sim, board) = board();
        let board = Arc::new(board);
        let gain = without_waiting(&board, |board| board.write(2, GAIN, CurrentGain(board)));
        assert_eq!(gain, Ok(0.));
        let output = without_waiting(&board, |board| {
            board.write(2, FRONT_OUTPUT_1, AfterOtherOutput(board))
        });
        assert_eq!(output, Ok(FrontOutput::Ground));
    }

    #[test]
    fn an_output_stays_untouched_if_the_conversion_panics() {
        struct Broken;
        impl From<Broken> for FrontOutput {
            fn from(_: Broken) -> Self {
                panic!("no value")
            }
        }
        let (sim, board) = board();
        let write = AssertUnwindSafe(|| board.write(2, FRONT_OUTPUT_1, Broken));
        assert!(catch_unwind(write).is_err());
        sim.take_steps();
        board.close().unwrap();
        let steps = sim.take_steps();
        assert!(
            steps
                .iter()
                .all(|step| step.operation != Operation::WriteParameter)
        );
    }

    #[test]
    fn the_link_configuration_is_read_as_text() {
        let (sim, board) = board();
        // The simulated camera does not know it at first.
        let missing = board.read(2, LINK_CONFIGURATION_STATUS);
        assert!(
            matches!(
                missing,
                Err(Error::Unreadable {
                    channel: 2,
                    parameter: "CxpLinkConfigurationStatus",
                    ..
                })
            ),
            "{missing:?}"
        );
        let text = "CXP12_X1".to_owned();
        for camera in &mut sim.state().cameras {
            let feature = ("CxpLinkConfigurationStatus".into(), Raw::Text(text.clone()));
            camera.features.extend([feature]);
        }
        assert_eq!(board.read(2, LINK_CONFIGURATION_STATUS), Ok(text));
    }

    #[test]
    fn counters_of_a_link_are_read_at_the_connector() {
        let (sim, board) = board();
        let acks = Applet::Counter(Counter::TriggerAcksMissing);
        // The camera on channel 2 is at connector 3.
        for counter in Counter::ALL {
            let register = Applet::Counter(counter);
            let mut state = sim.state();
            state
                .fields
                .extend([((register, 2), 5), ((register, 3), 11)]);
            state
                .words
                .extend([((2, register), 6), ((3, register), 12)]);
        }
        let at = |count| {
            let counters = Counter::ALL.into_iter();
            let read = |counter: &Counter| board.counter(2, *counter) == Ok(Count::Valid(count));
            counters.filter(read).collect::<Vec<_>>()
        };
        assert_eq!(at(11), Counter::ALL[5..]);
        assert_eq!(at(6), Counter::ALL[..5]);
        sim.state().fields.insert((acks, 3), 0x1002);
        assert_eq!(
            board.counter(2, Counter::TriggerAcksMissing),
            Ok(Count::Overflowed)
        );
    }

    #[test]
    fn a_counter_wider_than_documented_is_an_error() {
        let (sim, board) = board();
        let pulses = Applet::Counter(Counter::PulsesOut);
        sim.state().words.insert((2, pulses), 65_536);
        sim.state()
            .bounds
            .insert((pulses, Bound::Max), Ok("4294967295".into()));
        assert_eq!(
            board.counter(2, Counter::PulsesOut),
            Err(Error::UnexpectedValue {
                channel: 2,
                parameter: "TriggerOutStatisticsPulseCount",
                value: Value::Int(65_536),
            })
        );
        assert_eq!(
            board.counter_maximum(2, Counter::PulsesOut),
            Ok(4_294_967_295)
        );
    }

    #[test]
    fn counters_and_inputs_are_readable_while_the_channel_is_busy() {
        let (_sim, board) = board();
        board.enable_missed_events(2).unwrap();
        let board = Arc::new(board);
        let channel = board.channel(2).unwrap();
        let _control = lock(&channel.control);
        let _stream = lock(&channel.stream);
        let count = without_waiting(&board, |board| board.counter(2, Counter::PulsesIn));
        assert_eq!(count, Ok(Count::Valid(0)));
        let missed = without_waiting(&board, |board| board.missed_events(2));
        assert_eq!(missed, Ok(0));
        let inputs = without_waiting(&board, |board| board.read(2, FRONT_INPUTS));
        assert_eq!(inputs, Ok(0));
    }

    #[test]
    fn limits_keep_the_type_of_the_setting() {
        let (sim, board) = board();
        let rate = Applet::TriggerOutputFrequency;
        for (bound, text) in [(Bound::Min, "0.03"), (Bound::Max, "1500.5")] {
            sim.state().bounds.insert((rate, bound), Ok(text.into()));
        }
        assert_eq!(
            board.limits(2, WIDTH),
            Ok(Limits {
                min: 16,
                max: 2448,
                increment: Some(16)
            })
        );
        assert_eq!(
            board.limits(2, TRIGGER_OUTPUT_FREQUENCY),
            Ok(Limits {
                min: 0.03,
                max: 1500.5,
                increment: None
            })
        );
    }

    #[test]
    fn a_minimum_above_the_maximum_is_an_error() {
        let (sim, board) = board();
        sim.state().float_limits = FloatLimits {
            min: 36.,
            max: 0.,
            step: 0.5,
        };
        assert_eq!(
            board.limits(2, GAIN),
            Err(Error::UnexpectedValue {
                channel: 2,
                parameter: "Gain",
                value: Value::Float(0.),
            })
        );
    }

    #[test]
    fn a_step_that_is_not_a_number_is_an_error() {
        let (sim, board) = board();
        let width = Applet::PulseGeneratorWidth;
        let state = |bound, text: &str| {
            let text = Ok(text.into());
            sim.state().bounds.insert((width, bound), text);
        };
        state(Bound::Min, "0.0032");
        state(Bound::Max, "68000000");
        let increment = || {
            let limits = board.limits(2, PULSE_GENERATOR_WIDTH);
            limits.map(|limits| limits.increment)
        };
        assert_eq!(increment(), Ok(None));
        state(Bound::Step, "0.0032");
        assert_eq!(increment(), Ok(Some(0.0032)));
        state(Bound::Step, "0");
        assert_eq!(increment(), Ok(None));
        for (text, value) in [
            ("broken", Value::Text("broken".into())),
            ("", Value::Text("".into())),
            ("inf", Value::Float(f64::INFINITY)),
            ("-0.0032", Value::Float(-0.0032)),
        ] {
            state(Bound::Step, text);
            assert_eq!(
                increment(),
                Err(Error::UnexpectedValue {
                    channel: 2,
                    parameter: "TriggerPulseFormGenerator0Width",
                    value,
                })
            );
        }
        let unusable = fault(Operation::ReadLimits, Library::Fglib5, 0);
        let step = (width, Bound::Step);
        sim.state().bounds.insert(step, Err(unusable.clone()));
        assert_eq!(
            increment(),
            Err(Error::Unreadable {
                channel: 2,
                parameter: "TriggerPulseFormGenerator0Width",
                fault: unusable,
            })
        );
    }

    #[test]
    fn a_continuous_range_is_accepted_only_with_both_bounds() {
        let (sim, board) = board();
        sim.fail(Operation::ReadLimits, 2, NO_STEP);
        assert_eq!(
            board.limits(2, GAIN),
            Ok(Limits {
                min: 0.,
                max: 36.,
                increment: None
            })
        );
        assert!(board.limits(2, EXPOSURE_TIME).is_err());
        sim.state().float_limits.max = f64::NAN;
        assert!(board.limits(2, GAIN).is_err());
    }

    #[test]
    fn the_camera_description_loses_its_padding() {
        let (sim, board) = board();
        assert_eq!(board.camera_xml(2).unwrap(), b"<camera/>");
        sim.state().xml.clear();
        assert!(matches!(
            board.camera_xml(2),
            Err(Error::UnexpectedValue { .. })
        ));
    }

    #[test]
    fn a_stopped_transfer_clock_is_an_error() {
        let (sim, board) = board();
        assert_eq!(board.frequency(2), Ok(1_000_000_000));
        sim.state().clock = 0;
        assert!(board.frequency(2).is_err());
    }
}
