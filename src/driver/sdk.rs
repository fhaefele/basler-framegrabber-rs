//! The installed vendor library. No decisions here: it can only be exercised with a
//! board.

use super::*;
use crate::error::{Library, Operation};
use crate::parameter::{Generator, PixelFormat};
use basler_framegrabber_sys as sdk;
use std::ffi::{CStr, CString, c_char, c_int, c_void};
use std::ptr::{null, null_mut};

/// The only board index that is used.
const BOARD: u32 = 0;
const ALL_PORTS: u32 = 0b1111;
const SCAN_TIMEOUT_MS: i32 = 3000;
const _: () = assert!(NO_TIMEOUT as u32 == sdk::FG_TIMEOUT_INFINITE);
const _: () = assert!(TRANSFER_NOT_ACTIVE == sdk::FG_TRANSFER_NOT_ACTIVE);

static OWNERSHIP: Ownership = Ownership::new();
static EVENTS: EventCounts = EventCounts::new();

/// Runs on a vendor thread, possibly after the board was released, so it touches
/// nothing but the static counts.
unsafe extern "C" fn count(events: u64, _: *mut c_void, _: *const sdk::fg_event_info) -> c_int {
    EVENTS.record(events);
    0
}

pub struct Sdk;

/// # Safety
/// `text` is null or a C string that nobody changes during the call.
unsafe fn copy(text: *const c_char) -> Option<String> {
    if text.is_null() {
        return None;
    }
    // SAFETY: Not null, otherwise as promised by the caller.
    Some(
        unsafe { CStr::from_ptr(text) }
            .to_string_lossy()
            .into_owned(),
    )
}

fn unusable(operation: Operation, library: Library, message: impl Into<String>) -> Fault {
    Fault {
        operation,
        library,
        code: 0,
        message: message.into(),
    }
}

fn buffer_text(operation: Operation, library: Library, buffer: &[u8]) -> Call<String> {
    CStr::from_bytes_until_nul(buffer)
        .map(|text| text.to_string_lossy().into_owned())
        .map_err(|_| unusable(operation, library, "unterminated text"))
}

fn c_name(operation: Operation, library: Library, name: &str) -> Call<CString> {
    CString::new(name).map_err(|_| unusable(operation, library, "text contains a zero byte"))
}

fn grabber_fault(operation: Operation, code: i32) -> Fault {
    // SAFETY: Takes any code and returns static text.
    let message = unsafe { copy(sdk::getErrorDescription(code)) };
    Fault {
        operation,
        library: Library::Fglib5,
        code,
        message: message.unwrap_or_default(),
    }
}

/// For calls that report failure only by returning null.
fn last_grabber_fault(operation: Operation, grabber: *mut sdk::Fg_Struct) -> Fault {
    // SAFETY: Null asks for the last error without a grabber.
    let code = unsafe { sdk::Fg_getLastErrorNumber(grabber) };
    grabber_fault(operation, code)
}

/// Grabber functions return negative codes on failure.
fn grabber_call(operation: Operation, code: i32) -> Call<()> {
    if code < 0 {
        Err(grabber_fault(operation, code))
    } else {
        Ok(())
    }
}

fn camera_fault(operation: Operation, code: i32) -> Fault {
    // SAFETY: Takes any code and returns static text.
    let message = unsafe { copy(sdk::Sgc_getErrorDescription(code)) };
    Fault {
        operation,
        library: Library::SisoGenicam,
        code,
        message: message.unwrap_or_default(),
    }
}

/// Camera functions return 0 on success and nothing else.
fn camera_call(operation: Operation, code: i32) -> Call<()> {
    if code == 0 {
        Ok(())
    } else {
        Err(camera_fault(operation, code))
    }
}

/// Signed results that carry a negative code on failure.
fn index_or_fault(operation: Operation, result: i64) -> Fault {
    match i32::try_from(result) {
        Ok(code) if code < 0 => grabber_fault(operation, code),
        _ => unusable(
            operation,
            Library::Fglib5,
            format!("unexpected result {result}"),
        ),
    }
}

fn parameter_id(parameter: Applet) -> i32 {
    let id = match parameter {
        Applet::TriggerState => sdk::FG_TRIGGERSTATE,
        Applet::AreaTriggerMode => sdk::FG_AREATRIGGERMODE,
        Applet::TriggerOutputFrequency => sdk::FG_TRIGGER_FRAMESPERSECOND,
        Applet::PulseGeneratorWidth => sdk::FG_TRIGGER_PULSEFORMGEN0_WIDTH,
        Applet::LinkTriggerSource => sdk::FG_TRIGGERCAMERA_SOURCE_CXP0,
        Applet::LinkTrigger1Source => sdk::FG_TRIGGERCAMERA_SOURCE_CXP1,
        Applet::StatisticsSource => sdk::FG_TRIGGEROUT_STATS_SOURCE,
        Applet::OverflowEvents => sdk::FG_OVERFLOW_EVENT_SELECT,
        Applet::FrontOutput0 => sdk::FG_TRIGGEROUT_SELECT_FRONT_GPO_0,
        Applet::FrontOutput1 => sdk::FG_TRIGGEROUT_SELECT_FRONT_GPO_1,
        Applet::FrontInputs => sdk::FG_FRONT_GPI,
        Applet::ExceededPeriodLimits => sdk::FG_TRIGGER_EXCEEDED_PERIOD_LIMITS,
        Applet::MissingFrameResponse => sdk::FG_MISSING_CAMERA_FRAME_RESPONSE,
        Applet::BufferFormat => sdk::FG_FORMAT,
        Applet::LinkFormat => sdk::FG_PIXELFORMAT,
        Applet::BitAlignment => sdk::FG_BITALIGNMENT,
        Applet::BufferWidth => sdk::FG_WIDTH,
        Applet::BufferHeight => sdk::FG_HEIGHT,
        Applet::Counter(counter) => match counter {
            Counter::PulsesOut => sdk::FG_TRIGGEROUT_STATS_PULSECOUNT,
            Counter::PulsesIn => sdk::FG_TRIGGERIN_STATS_PULSECOUNT,
            Counter::PacketBufferOverflows => sdk::FG_SYSTEMMONITOR_PACKETBUFFER_OVERFLOW_COUNT,
            Counter::FramesLost => sdk::FG_CXP_CAMERA_FRAME_LOST_COUNT,
            Counter::FramesCorrupt => sdk::FG_CXP_CAMERA_FRAME_CORRUPT_COUNT,
            Counter::TriggerAcksMissing => sdk::FG_CXP_TRIGGER_ACK_MISSING_COUNT,
            Counter::TriggersSkipped => sdk::FG_CXP_OVERTRIGGER_REQUEST_PULSECOUNT,
            Counter::ErrorsCorrected => sdk::FG_CXP_ERROR_CORRECTED,
            Counter::ErrorsUncorrected => sdk::FG_CXP_ERROR_UNCORRECTED,
            Counter::CrcErrors => sdk::FG_SYSTEMMONITOR_RX_PACKET_CRC_ERROR_COUNT,
        },
    };
    id as i32
}

fn generator_code(generator: Generator) -> u32 {
    match generator {
        Generator::A => sdk::CAM_A_PULSEGEN0,
        Generator::B => sdk::CAM_B_PULSEGEN0,
        Generator::C => sdk::CAM_C_PULSEGEN0,
        Generator::D => sdk::CAM_D_PULSEGEN0,
    }
}

impl Grabber {
    fn raw(&self) -> *mut sdk::Fg_Struct {
        self.0.as_ptr().cast()
    }
}
impl CameraControl {
    fn raw(&self) -> *mut sdk::SgcBoardHandle {
        self.0.as_ptr().cast()
    }
}
impl CameraHandle {
    fn raw(&self) -> *mut sdk::SgcCameraHandle {
        self.0.as_ptr().cast()
    }
}
impl Buffers {
    fn raw(&self) -> *mut sdk::dma_mem {
        self.0.as_ptr().cast()
    }
}

/// # Safety
/// `T` is the C type that belongs to `kind`.
unsafe fn get<T>(
    grabber: &Grabber,
    channel: u32,
    parameter: Applet,
    kind: sdk::FgParamTypes,
    value: &mut T,
) -> Call<()> {
    // SAFETY: The handle is live and `value` has the type named by `kind`.
    let code = unsafe {
        sdk::Fg_getParameterWithType(
            grabber.raw(),
            parameter_id(parameter),
            (&raw mut *value).cast(),
            channel,
            kind,
        )
    };
    grabber_call(Operation::ReadParameter, code)
}

/// # Safety
/// `T` is the C type that belongs to `kind`.
unsafe fn set<T>(
    grabber: &Grabber,
    channel: u32,
    parameter: Applet,
    kind: sdk::FgParamTypes,
    value: &T,
) -> Call<()> {
    // SAFETY: The handle is live and `value` has the type named by `kind`.
    let code = unsafe {
        sdk::Fg_setParameterWithType(
            grabber.raw(),
            parameter_id(parameter),
            (&raw const *value).cast(),
            channel,
            kind,
        )
    };
    grabber_call(Operation::WriteParameter, code)
}

/// A camera feature name for a call of the camera library.
fn feature(operation: Operation, name: &str) -> Call<CString> {
    c_name(operation, Library::SisoGenicam, name)
}

impl Driver for Sdk {
    fn ownership(&self) -> &Ownership {
        &OWNERSHIP
    }

    fn events(&self) -> &EventCounts {
        &EVENTS
    }

    fn code(&self, symbol: Symbol) -> u32 {
        match symbol {
            Symbol::TriggerState(TriggerState::Active) => sdk::TS_ACTIVE,
            Symbol::TriggerState(TriggerState::AsyncStop) => sdk::TS_ASYNC_STOP,
            Symbol::TriggerState(TriggerState::SyncStop) => sdk::TS_SYNC_STOP,
            Symbol::AreaTriggerMode(AreaTriggerMode::Generator) => sdk::ATM_GENERATOR,
            Symbol::AreaTriggerMode(AreaTriggerMode::External) => sdk::ATM_EXTERNAL,
            Symbol::LinkTriggerSource(LinkTriggerSource(generator)) => generator_code(generator),
            Symbol::OwnGenerator => sdk::PULSEGEN0,
            Symbol::LinkTrigger1Source(LinkTrigger1Source::Ground) => sdk::GND,
            Symbol::LinkTrigger1Source(LinkTrigger1Source::FallingEdge(generator)) => {
                match generator {
                    Generator::A => sdk::CAM_A_NOT_PULSEGEN0,
                    Generator::B => sdk::CAM_B_NOT_PULSEGEN0,
                    Generator::C => sdk::CAM_C_NOT_PULSEGEN0,
                    Generator::D => sdk::CAM_D_NOT_PULSEGEN0,
                }
            }
            Symbol::StatisticsSource(StatisticsSource::PulseGenerator0) => sdk::PULSEGEN0,
            Symbol::OverflowEvents(OverflowEvents::IncompleteLost) => {
                sdk::FG_OVERFLOW_EVENT_INCOMPLETE_LOST
            }
            Symbol::FrontOutput(FrontOutput::Ground) => sdk::GND,
            Symbol::FrontOutput(FrontOutput::FrontInput0) => sdk::BYPASS_FRONT_GPI_0,
            Symbol::FrontOutput(FrontOutput::FrontInput1) => sdk::BYPASS_FRONT_GPI_1,
            Symbol::FrontOutput(FrontOutput::InvertedFrontInput1) => sdk::NOT_BYPASS_FRONT_GPI_1,
            Symbol::FrontOutput(FrontOutput::Generator(generator)) => generator_code(generator),
            Symbol::BufferFormat(BufferFormat::Gray8) => sdk::FG_MONO8,
            Symbol::BufferFormat(BufferFormat::Gray16) => sdk::FG_MONO16,
            Symbol::LinkFormat(LinkFormat(PixelFormat::Mono8)) => sdk::Mono8,
            Symbol::LinkFormat(LinkFormat(PixelFormat::Mono10)) => sdk::Mono10,
            Symbol::LinkFormat(LinkFormat(PixelFormat::Mono12)) => sdk::Mono12,
            Symbol::BitAlignment(BitAlignment::Left) => sdk::FG_LEFT_ALIGNED,
            Symbol::Flag(true) => sdk::FG_YES,
            Symbol::Flag(false) => sdk::FG_NO,
        }
    }

    fn initialize_libraries(&self) -> Call<()> {
        // SAFETY: Null selects the installation from the environment.
        let code = unsafe { sdk::Fg_InitLibraries(null()) };
        grabber_call(Operation::InitializeLibraries, code)
    }

    unsafe fn free_libraries(&self) {
        // SAFETY: The caller gave up all handles.
        unsafe { sdk::Fg_FreeLibraries() }
    }

    fn version(&self) -> Call<String> {
        // SAFETY: Returns static text or null.
        unsafe { copy(sdk::Fg_getSWVersion()) }
            .ok_or_else(|| last_grabber_fault(Operation::ReadVersion, null_mut()))
    }

    fn board_info(&self, info: BoardInfo) -> Call<String> {
        let selector = match info {
            BoardInfo::BoardCount => sdk::INFO_NR_OF_BOARDS,
            BoardInfo::Serial => sdk::INFO_BOARDSERIALNO,
        };
        let mut buffer = [0u8; 256];
        let mut size = buffer.len() as u32;
        // SAFETY: `size` is the size of `buffer`. No grabber is needed.
        let code = unsafe {
            sdk::Fg_getSystemInformation(
                null_mut(),
                selector,
                sdk::PROP_ID_VALUE,
                BOARD as i32,
                buffer.as_mut_ptr().cast(),
                &mut size,
            )
        };
        grabber_call(Operation::ReadBoardInformation, code)?;
        buffer_text(Operation::ReadBoardInformation, Library::Fglib5, &buffer)
    }

    fn board_model(&self) -> Call<String> {
        // SAFETY: Both take plain numbers. The name is static text or null.
        unsafe {
            copy(sdk::Fg_getBoardNameByType(
                sdk::Fg_getBoardType(BOARD as i32),
                0,
            ))
        }
        .ok_or_else(|| last_grabber_fault(Operation::ReadBoardInformation, null_mut()))
    }

    fn find_applet(&self) -> Call<String> {
        let mut path = [0u8; 4096];
        // SAFETY: The size belongs to `path`.
        let code = unsafe { sdk::Fg_findApplet(BOARD, path.as_mut_ptr().cast(), path.len()) };
        grabber_call(Operation::FindApplet, code)?;
        buffer_text(Operation::FindApplet, Library::Fglib5, &path)
    }

    fn open_grabber(&self) -> Call<Grabber> {
        let applet = c_name(Operation::OpenGrabber, Library::Fglib5, crate::APPLET)?;
        // SAFETY: `applet` is a C string that outlives the call.
        let grabber = unsafe { sdk::Fg_Init(applet.as_ptr(), BOARD) };
        NonNull::new(grabber.cast())
            .map(Grabber::new)
            .ok_or_else(|| last_grabber_fault(Operation::OpenGrabber, null_mut()))
    }

    unsafe fn free_grabber(&self, grabber: Grabber) -> Call<()> {
        // SAFETY: The caller gave up everything that depends on this grabber.
        let code = unsafe { sdk::Fg_FreeGrabber(grabber.raw()) };
        grabber_call(Operation::FreeGrabber, code)
    }

    fn grabber_serial(&self, grabber: &Grabber) -> u32 {
        // SAFETY: The handle is live.
        unsafe { sdk::Fg_getSerialNumber(grabber.raw()) }
    }

    fn open_camera_control(&self, grabber: &Grabber) -> Call<CameraControl> {
        let operation = Operation::InitializeCameraControl;
        let mut control = null_mut();
        // SAFETY: The handle is live and `control` receives the result.
        let code = unsafe { sdk::Sgc_initBoard(grabber.raw(), 0, &mut control) };
        camera_call(operation, code)?;
        NonNull::new(control.cast())
            .map(CameraControl::new)
            .ok_or_else(|| unusable(operation, Library::SisoGenicam, "no handle"))
    }

    unsafe fn free_camera_control(&self, control: CameraControl) {
        // SAFETY: The caller gave up all cameras of this control.
        unsafe { sdk::Sgc_freeBoard(control.raw()) }
    }

    fn scan_ports(&self, control: &CameraControl) -> Call<()> {
        // SAFETY: The handle is live.
        let code = unsafe {
            sdk::Sgc_scanPorts(
                control.raw(),
                ALL_PORTS,
                SCAN_TIMEOUT_MS,
                sdk::LINK_SPEED_NONE as i32,
            )
        };
        camera_call(Operation::ScanPorts, code)
    }

    fn camera_count(&self, control: &CameraControl) -> Call<u32> {
        // SAFETY: The handle is live.
        let count = unsafe { sdk::Sgc_getCameraCount(control.raw()) };
        u32::try_from(count).map_err(|_| camera_fault(Operation::CountCameras, count))
    }

    fn camera(&self, control: &CameraControl, index: u32) -> Call<CameraHandle> {
        let mut camera = null_mut();
        // SAFETY: The handle is live and `camera` receives the result.
        let code = unsafe { sdk::Sgc_getCameraByIndex(control.raw(), index, &mut camera) };
        camera_call(Operation::GetCamera, code)?;
        NonNull::new(camera.cast())
            .map(CameraHandle::new)
            .ok_or_else(|| unusable(Operation::GetCamera, Library::SisoGenicam, "no handle"))
    }

    fn camera_text(&self, camera: &CameraHandle, text: CameraText) -> Call<String> {
        let name: &[u8] = match text {
            CameraText::Serial => sdk::CAM_PROP_SERIAL_NUMBER,
            CameraText::Model => sdk::CAM_PROP_MODEL_NAME,
        };
        let mut buffer = [0u8; 512];
        let mut size = buffer.len() as u32;
        let mut kind = sdk::SGC_PROPERTY_TYPE_STRING;
        // SAFETY: For text the last argument points to the size of the buffer as an
        // unsigned int.
        let code = unsafe {
            sdk::Sgc_getCameraPropertyWithType(
                camera.raw(),
                name.as_ptr().cast(),
                buffer.as_mut_ptr().cast(),
                &mut kind,
                (&raw mut size).cast(),
            )
        };
        camera_call(Operation::IdentifyCamera, code)?;
        buffer_text(Operation::IdentifyCamera, Library::SisoGenicam, &buffer)
    }

    fn camera_index(&self, camera: &CameraHandle, index: CameraIndex) -> Call<u32> {
        let name: &[u8] = match index {
            CameraIndex::Channel => sdk::CAM_PROP_APPLETOPERATORINDEX,
            CameraIndex::Connector => sdk::CAM_PROP_MASTERPORT,
        };
        let mut value = 0u32;
        let mut kind = sdk::SGC_PROPERTY_TYPE_UINT;
        // SAFETY: `value` is the unsigned int named by `kind`, which needs no size.
        let code = unsafe {
            sdk::Sgc_getCameraPropertyWithType(
                camera.raw(),
                name.as_ptr().cast(),
                (&raw mut value).cast(),
                &mut kind,
                null_mut(),
            )
        };
        camera_call(Operation::IdentifyCamera, code)?;
        Ok(value)
    }

    fn connect_camera(&self, camera: &CameraHandle) -> Call<()> {
        // SAFETY: The handle is live.
        let code = unsafe { sdk::Sgc_connectCamera(camera.raw()) };
        camera_call(Operation::ConnectCamera, code)
    }

    fn disconnect_camera(&self, camera: &CameraHandle) -> Call<()> {
        // SAFETY: The handle is live.
        let code = unsafe { sdk::Sgc_disconnectCamera(camera.raw()) };
        camera_call(Operation::DisconnectCamera, code)
    }

    fn start_camera(&self, _: Permit, camera: &CameraHandle) -> Call<()> {
        // SAFETY: The handle is live. 1 also starts the camera itself.
        let code = unsafe { sdk::Sgc_startAcquisition(camera.raw(), 1) };
        camera_call(Operation::StartCamera, code)
    }

    fn stop_camera(&self, camera: &CameraHandle) -> Call<()> {
        // SAFETY: The handle is live. 1 also stops the camera itself.
        let code = unsafe { sdk::Sgc_stopAcquisition(camera.raw(), 1) };
        camera_call(Operation::StopCamera, code)
    }

    fn integer(&self, camera: &CameraHandle, name: &str) -> Call<i64> {
        let name = feature(Operation::ReadParameter, name)?;
        let mut value = 0;
        // SAFETY: The handle is live and `value` receives the result.
        let code = unsafe { sdk::Sgc_getIntegerValue(camera.raw(), name.as_ptr(), &mut value) };
        camera_call(Operation::ReadParameter, code)?;
        Ok(value)
    }

    fn set_integer(&self, camera: &CameraHandle, name: &str, value: i64) -> Call<()> {
        let name = feature(Operation::WriteParameter, name)?;
        // SAFETY: The handle is live.
        let code = unsafe { sdk::Sgc_setIntegerValue(camera.raw(), name.as_ptr(), value) };
        camera_call(Operation::WriteParameter, code)
    }

    fn integer_limits(&self, camera: &CameraHandle, name: &str) -> Call<[i64; 3]> {
        let name = feature(Operation::ReadLimits, name)?;
        let [mut min, mut max, mut step] = [0; 3];
        // SAFETY: The handle is live and the results have their own variables.
        let code = unsafe {
            sdk::Sgc_getIntegerValueLimits(
                camera.raw(),
                name.as_ptr(),
                &mut min,
                &mut max,
                &mut step,
            )
        };
        camera_call(Operation::ReadLimits, code)?;
        Ok([min, max, step])
    }

    fn float(&self, camera: &CameraHandle, name: &str) -> Call<f64> {
        let name = feature(Operation::ReadParameter, name)?;
        let mut value = 0.;
        // SAFETY: The handle is live and `value` receives the result.
        let code = unsafe { sdk::Sgc_getFloatValue(camera.raw(), name.as_ptr(), &mut value) };
        camera_call(Operation::ReadParameter, code)?;
        Ok(value)
    }

    fn set_float(&self, camera: &CameraHandle, name: &str, value: f64) -> Call<()> {
        let name = feature(Operation::WriteParameter, name)?;
        // SAFETY: The handle is live.
        let code = unsafe { sdk::Sgc_setFloatValue(camera.raw(), name.as_ptr(), value) };
        camera_call(Operation::WriteParameter, code)
    }

    fn float_limits(&self, camera: &CameraHandle, name: &str) -> (FloatLimits, Call<()>) {
        // Shows whether the call filled a bound.
        let mut limits = FloatLimits {
            min: f64::NAN,
            max: f64::NAN,
            step: 0.,
        };
        let name = match feature(Operation::ReadLimits, name) {
            Ok(name) => name,
            Err(fault) => return (limits, Err(fault)),
        };
        // SAFETY: The handle is live and the results have their own fields.
        let code = unsafe {
            sdk::Sgc_getFloatValueLimits(
                camera.raw(),
                name.as_ptr(),
                &mut limits.min,
                &mut limits.max,
                &mut limits.step,
            )
        };
        (limits, camera_call(Operation::ReadLimits, code))
    }

    fn boolean(&self, camera: &CameraHandle, name: &str) -> Call<bool> {
        let name = feature(Operation::ReadParameter, name)?;
        let mut value = 0;
        // SAFETY: The handle is live and `value` receives the result.
        let code = unsafe { sdk::Sgc_getBooleanValue(camera.raw(), name.as_ptr(), &mut value) };
        camera_call(Operation::ReadParameter, code)?;
        Ok(value != 0)
    }

    fn set_boolean(&self, camera: &CameraHandle, name: &str, value: bool) -> Call<()> {
        let name = feature(Operation::WriteParameter, name)?;
        // SAFETY: The handle is live.
        let code = unsafe { sdk::Sgc_setBooleanValue(camera.raw(), name.as_ptr(), value.into()) };
        camera_call(Operation::WriteParameter, code)
    }

    fn enumeration(&self, camera: &CameraHandle, name: &str) -> Call<String> {
        let name = feature(Operation::ReadParameter, name)?;
        let mut value = null();
        // SAFETY: The handle is live and `value` receives the result.
        let code = unsafe {
            sdk::Sgc_getEnumerationValueAsString(camera.raw(), name.as_ptr(), &mut value)
        };
        camera_call(Operation::ReadParameter, code)?;
        // SAFETY: The text belongs to the camera's cache and is copied before the next
        // call for this camera, because the board uses each camera from one thread at a
        // time.
        let text = unsafe { copy(value) };
        // Every request adds a text to this cache, so it would grow for as long as the
        // process runs.
        // SAFETY: The handle is live, and the only text in use was copied.
        let code = unsafe { sdk::Sgc_clearStringCache(camera.raw()) };
        camera_call(Operation::ReadParameter, code)?;
        text.ok_or_else(|| unusable(Operation::ReadParameter, Library::SisoGenicam, "no text"))
    }

    fn set_enumeration(&self, camera: &CameraHandle, name: &str, value: &str) -> Call<()> {
        let name = feature(Operation::WriteParameter, name)?;
        let value = feature(Operation::WriteParameter, value)?;
        // SAFETY: The handle is live and both texts outlive the call.
        let code =
            unsafe { sdk::Sgc_setEnumerationValue(camera.raw(), name.as_ptr(), value.as_ptr()) };
        camera_call(Operation::WriteParameter, code)
    }

    fn camera_xml(&self, camera: &CameraHandle, buffer: Option<&mut [u8]>) -> Call<usize> {
        let mut size = buffer.as_ref().map_or(0, |buffer| buffer.len());
        let target = buffer.map_or(null_mut(), |buffer| buffer.as_mut_ptr());
        // SAFETY: Null asks for the size only. Otherwise `size` is the buffer's size.
        let code = unsafe { sdk::Sgc_getGenICamXML(camera.raw(), target.cast(), &mut size) };
        camera_call(Operation::ReadCameraXml, code)?;
        Ok(size)
    }

    fn word(&self, grabber: &Grabber, channel: u32, parameter: Applet) -> Call<u32> {
        let mut value = 0u32;
        // SAFETY: The type and its name match.
        unsafe {
            get(
                grabber,
                channel,
                parameter,
                sdk::FG_PARAM_TYPE_UINT32_T,
                &mut value,
            )
        }?;
        Ok(value)
    }

    fn set_word(&self, grabber: &Grabber, channel: u32, parameter: Applet, value: u32) -> Call<()> {
        // SAFETY: The type and its name match.
        unsafe {
            set(
                grabber,
                channel,
                parameter,
                sdk::FG_PARAM_TYPE_UINT32_T,
                &value,
            )
        }
    }

    fn real(&self, grabber: &Grabber, channel: u32, parameter: Applet) -> Call<f64> {
        let mut value = 0f64;
        // SAFETY: The type and its name match.
        unsafe {
            get(
                grabber,
                channel,
                parameter,
                sdk::FG_PARAM_TYPE_DOUBLE,
                &mut value,
            )
        }?;
        Ok(value)
    }

    fn set_real(&self, grabber: &Grabber, channel: u32, parameter: Applet, value: f64) -> Call<()> {
        // SAFETY: The type and its name match.
        unsafe {
            set(
                grabber,
                channel,
                parameter,
                sdk::FG_PARAM_TYPE_DOUBLE,
                &value,
            )
        }
    }

    fn field_entry(&self, grabber: &Grabber, parameter: Applet, index: u32) -> Call<u32> {
        let mut entry = sdk::FieldParameterInt { value: 0, index };
        // SAFETY: The type and its name match.
        unsafe {
            get(
                grabber,
                0,
                parameter,
                sdk::FG_PARAM_TYPE_STRUCT_FIELDPARAMINT,
                &mut entry,
            )
        }?;
        Ok(entry.value)
    }

    fn bound(
        &self,
        grabber: &Grabber,
        channel: u32,
        parameter: Applet,
        bound: Bound,
    ) -> Call<String> {
        let property = match bound {
            Bound::Min => sdk::PROP_ID_MIN,
            Bound::Max => sdk::PROP_ID_MAX,
            Bound::Step => sdk::PROP_ID_STEP,
        };
        let mut buffer = [0u8; 256];
        let mut size = buffer.len() as i32;
        // SAFETY: `size` is the size of `buffer`.
        let code = unsafe {
            sdk::Fg_getParameterPropertyEx(
                grabber.raw(),
                parameter_id(parameter),
                property,
                channel as i32,
                buffer.as_mut_ptr().cast(),
                &mut size,
            )
        };
        grabber_call(Operation::ReadLimits, code)?;
        buffer_text(Operation::ReadLimits, Library::Fglib5, &buffer)
    }

    fn clock_frequency(&self, grabber: &Grabber, channel: u32) -> Call<u64> {
        let mut value = 0u64;
        // SAFETY: The frequency is a 64-bit value that belongs to no buffer.
        let code = unsafe {
            sdk::Fg_getParameterEx(
                grabber.raw(),
                sdk::FG_TIMESTAMP_LONG_FREQUENCY as i32,
                (&raw mut value).cast(),
                channel,
                null_mut(),
                0,
            )
        };
        grabber_call(Operation::ReadClock, code)?;
        Ok(value)
    }

    fn disable_timeout(&self, grabber: &Grabber, channel: u32) -> Call<()> {
        let seconds = NO_TIMEOUT;
        // SAFETY: The handle is live, and the vendor defines this parameter as an int.
        let code = unsafe {
            sdk::Fg_setParameterWithType(
                grabber.raw(),
                sdk::FG_TIMEOUT as i32,
                (&raw const seconds).cast(),
                channel,
                sdk::FG_PARAM_TYPE_INT32_T,
            )
        };
        grabber_call(Operation::WriteParameter, code)
    }

    fn timeout(&self, grabber: &Grabber, channel: u32) -> Call<i32> {
        let mut seconds = 0i32;
        // SAFETY: The handle is live, and the vendor defines this parameter as an int.
        let code = unsafe {
            sdk::Fg_getParameterWithType(
                grabber.raw(),
                sdk::FG_TIMEOUT as i32,
                (&raw mut seconds).cast(),
                channel,
                sdk::FG_PARAM_TYPE_INT32_T,
            )
        };
        grabber_call(Operation::ReadParameter, code)?;
        Ok(seconds)
    }

    fn allocate_buffers(
        &self,
        _: AllocationPermit,
        grabber: &Grabber,
        bytes: usize,
        count: u32,
    ) -> Call<Buffers> {
        // SAFETY: The handle is live.
        let buffers = unsafe { sdk::Fg_AllocMemEx(grabber.raw(), bytes, count.into()) };
        NonNull::new(buffers.cast())
            .map(Buffers::new)
            .ok_or_else(|| last_grabber_fault(Operation::AllocateBuffers, grabber.raw()))
    }

    unsafe fn free_buffers(&self, _: Permit, grabber: &Grabber, buffers: &Buffers) -> Call<()> {
        // SAFETY: The caller no longer reads the buffers.
        let code = unsafe { sdk::Fg_FreeMemEx(grabber.raw(), buffers.raw()) };
        grabber_call(Operation::FreeBuffers, code)
    }

    fn start_dma(&self, _: Permit, grabber: &Grabber, channel: u32, buffers: &Buffers) -> Call<()> {
        // SAFETY: The handles are live, and the board frees the buffers only after a stop.
        let code = unsafe {
            sdk::Fg_AcquireEx(
                grabber.raw(),
                channel,
                sdk::GRAB_INFINITE.into(),
                sdk::ACQ_BLOCK as i32,
                buffers.raw(),
            )
        };
        grabber_call(Operation::StartDma, code)
    }

    fn stop_dma(&self, grabber: &Grabber, channel: u32, buffers: &Buffers) -> Call<()> {
        // SAFETY: The handles are live. 0 stops without waiting for the current image.
        let code = unsafe { sdk::Fg_stopAcquireEx(grabber.raw(), channel, buffers.raw(), 0) };
        grabber_call(Operation::StopDma, code)
    }

    fn status(
        &self,
        grabber: &Grabber,
        channel: u32,
        buffers: &Buffers,
        status: Status,
    ) -> Call<u64> {
        let id = match status {
            Status::Lost => sdk::NUMBER_OF_BLOCK_LOST_IMAGES,
            Status::Waiting => sdk::NUMBER_OF_IMAGES_IN_PROGRESS,
        };
        // SAFETY: The handles are live.
        let value =
            unsafe { sdk::Fg_getStatusEx(grabber.raw(), id as i32, 0, channel, buffers.raw()) };
        u64::try_from(value).map_err(|_| index_or_fault(Operation::ReadStatus, value))
    }

    fn take_image(&self, grabber: &Grabber, channel: u32, buffers: &Buffers) -> Call<i64> {
        // SAFETY: The handles are live. A limit of 0 seconds makes the call return at once.
        let index = unsafe {
            sdk::Fg_getImageEx(
                grabber.raw(),
                sdk::SEL_NEXT_IMAGE as i32,
                0,
                channel,
                0,
                buffers.raw(),
            )
        };
        // Also keeps a wrong index out of `return_buffer`, where a negative one would
        // return every buffer at once.
        if index > 0 {
            Ok(index)
        } else {
            Err(index_or_fault(Operation::TakeImage, index))
        }
    }

    fn image_field(
        &self,
        grabber: &Grabber,
        channel: u32,
        buffers: &Buffers,
        index: i64,
        field: ImageField,
    ) -> Call<u64> {
        let id = match field {
            ImageField::Bytes => sdk::FG_TRANSFER_LEN,
            ImageField::Number => sdk::FG_IMAGE_NUMBER,
            ImageField::Ticks => sdk::FG_TIMESTAMP_LONG,
        };
        let mut value = 0u64;
        // SAFETY: The handles are live and all three values are 64 bits wide.
        let code = unsafe {
            sdk::Fg_getParameterEx(
                grabber.raw(),
                id as i32,
                (&raw mut value).cast(),
                channel,
                buffers.raw(),
                index,
            )
        };
        grabber_call(Operation::ReadImageField, code)?;
        Ok(value)
    }

    fn image(
        &self,
        grabber: &Grabber,
        channel: u32,
        buffers: &Buffers,
        index: i64,
    ) -> Call<NonNull<u8>> {
        // SAFETY: The handles are live.
        let image = unsafe { sdk::Fg_getImagePtrEx(grabber.raw(), index, channel, buffers.raw()) };
        NonNull::new(image.cast())
            .ok_or_else(|| last_grabber_fault(Operation::LocateImage, grabber.raw()))
    }

    unsafe fn return_buffer(
        &self,
        grabber: &Grabber,
        channel: u32,
        buffers: &Buffers,
        index: i64,
    ) -> Call<()> {
        // SAFETY: The handles are live, and the caller no longer reads this image.
        let code = unsafe {
            sdk::Fg_setStatusEx(
                grabber.raw(),
                sdk::FG_UNBLOCK as i32,
                index,
                channel,
                buffers.raw(),
            )
        };
        grabber_call(Operation::ReturnBuffer, code)
    }

    fn event_mask(&self, grabber: &Grabber, name: &str) -> u64 {
        let Ok(name) = CString::new(name) else {
            return 0;
        };
        // SAFETY: The handle is live and `name` outlives the call.
        unsafe { sdk::Fg_getEventMask(grabber.raw(), name.as_ptr()) }
    }

    fn register_event(&self, _: Permit, grabber: &Grabber, mask: u64) -> Call<()> {
        // SAFETY: The handle is live. The callback ignores its arguments except the mask.
        let code = unsafe {
            sdk::Fg_registerEventCallback(
                grabber.raw(),
                mask,
                Some(count),
                null_mut(),
                0,
                null_mut(),
            )
        };
        grabber_call(Operation::RegisterEvent, code)
    }

    fn remove_event(&self, grabber: &Grabber, mask: u64) -> Call<()> {
        // SAFETY: The handle is live. No handler removes the registered one.
        let code = unsafe {
            sdk::Fg_registerEventCallback(grabber.raw(), mask, None, null_mut(), 0, null_mut())
        };
        grabber_call(Operation::RemoveEvent, code)
    }

    fn enable_event(&self, _: Permit, grabber: &Grabber, mask: u64) -> Call<()> {
        // SAFETY: The handle is live.
        let code = unsafe { sdk::Fg_activateEvents(grabber.raw(), mask, 1) };
        grabber_call(Operation::EnableEvent, code)
    }

    fn disable_event(&self, grabber: &Grabber, mask: u64) -> Call<()> {
        // SAFETY: The handle is live.
        let code = unsafe { sdk::Fg_activateEvents(grabber.raw(), mask, 0) };
        grabber_call(Operation::DisableEvent, code)
    }
}
