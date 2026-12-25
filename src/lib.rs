//! Exclusive access to an imaWorx Quad board with the area scan applet.
//! The caller owns image storage. No DMA address leaves this crate.
//!
//! Build on Linux x86-64 with libclang, the Basler driver and Framegrabber
//! SDK 5.11.5 installed separately. Set BASLER_FG_SDK_DIR to the SDK root
//! and put its lib64 and bin/impl directories on LD_LIBRARY_PATH. The build
//! generates the selected C declarations locally. Basler software remains
//! subject to the vendor's Framegrabber SDK license.
//!
//! Run `cargo run --example inspect` on an idle board to inspect the live
//! camera settings. The capture example takes two camera serials, changes
//! routing, and requires cameras configured for CxpTrigger0 at 60 Hz.
//! Set STALL_TEST=1 to intentionally exhaust the DMA queue after capture.
//!
//! Keep triggers stopped until all streams have started. Call [Board::ready]
//! to inspect unread frames and [Board::try_copy] to consume one. The frame
//! number is local to the DMA acquisition and the timestamp describes a
//! transfer. Neither proves physical exposure alignment.
use basler_framegrabber_sys as sdk;
use sdk::*;
use std::ffi::{CStr, c_char};
use std::ptr::{null, null_mut};
use std::sync::atomic::{AtomicBool, Ordering};
mod controls;
mod events;
mod stream;
pub use controls::{Limits, Value};
pub use stream::Frame;

pub type Result<T> = std::result::Result<T, String>;
pub const APPLET: &str = "Acq_QuadCXP12Area";
static OWNED: AtomicBool = AtomicBool::new(false);

#[derive(Clone, Debug)]
pub struct Camera {
    pub serial: String,
    pub model: String,
    pub port: u32,
    pub dma: u32,
}
struct Device {
    info: Camera,
    handle: *mut SgcCameraHandle,
    connected: bool,
    stream: Option<stream::Stream>,
    mask: u64,
    active: bool,
    routed: [bool; 2],
}

/// Only one session may own the process-wide SDK runtime. Every SDK operation
/// is serialized, including access from a GPIO worker.
pub struct Board {
    fg: *mut Fg_Struct,
    sg: *mut SgcBoardHandle,
    devices: Vec<Device>,
    pub serial: String,
    pub model: String,
    pub version: String,
    initialized: bool,
}
// The handles are process resources, never shared by reference across threads.
// Callbacks access only static atomic counters.
unsafe impl Send for Board {}

fn text(bytes: &[u8]) -> Result<String> {
    CStr::from_bytes_until_nul(bytes)
        .map(|s| s.to_string_lossy().into_owned())
        .map_err(|e| e.to_string())
}
unsafe fn string(p: *const c_char) -> Result<String> {
    if p.is_null() {
        return Err("SDK returned a null string".into());
    }
    Ok(unsafe { CStr::from_ptr(p) }.to_string_lossy().into_owned())
}
fn check(rc: i32, action: &str) -> Result<()> {
    if rc < 0 {
        Err(format!("{action} failed (fglib5 {rc})"))
    } else {
        Ok(())
    }
}
fn camera_check(rc: i32, action: &str) -> Result<()> {
    if rc == 0 {
        return Ok(());
    }
    let detail = unsafe { string(Sgc_getErrorDescription(rc)) }.unwrap_or_default();
    Err(format!("{action} failed (siso_genicam {rc}) {detail}"))
}
fn system(key: Fg_Info_Selector) -> Result<String> {
    let mut buf = [0u8; 256];
    let mut len = buf.len() as u32;
    check(
        unsafe {
            Fg_getSystemInformation(
                null_mut(),
                key,
                PROP_ID_VALUE,
                0,
                buf.as_mut_ptr().cast(),
                &mut len,
            )
        },
        "board information",
    )?;
    text(&buf)
}
fn property(handle: *mut SgcCameraHandle, key: &'static [u8]) -> Result<String> {
    let mut buf = [0u8; 512];
    let mut size = buf.len() as u32;
    let mut ty = SGC_PROPERTY_TYPE_STRING;
    camera_check(
        unsafe {
            Sgc_getCameraPropertyWithType(
                handle,
                key.as_ptr().cast(),
                buf.as_mut_ptr().cast(),
                &mut ty,
                (&mut size as *mut u32).cast(),
            )
        },
        "camera identification",
    )?;
    text(&buf)
}
fn channel(handle: *mut SgcCameraHandle, key: &'static [u8]) -> Result<u32> {
    let mut ty = SGC_PROPERTY_TYPE_UINT;
    let mut value = 0u32;
    camera_check(
        unsafe {
            Sgc_getCameraPropertyWithType(
                handle,
                key.as_ptr().cast(),
                (&mut value as *mut u32).cast(),
                &mut ty,
                null_mut(),
            )
        },
        "channel mapping",
    )?;
    if value >= 4 {
        return Err(format!("invalid quad channel {value}"));
    }
    Ok(value)
}
impl Board {
    /// Discover a single board. Refuse ambiguous installations and never
    /// substitute a different board when a serial was requested.
    pub fn open(expected: Option<&str>, required: &[String]) -> Result<Self> {
        if required.len() > 4
            || required
                .iter()
                .enumerate()
                .any(|(i, id)| id.is_empty() || required[..i].contains(id))
        {
            return Err("select up to four distinct camera serial numbers".into());
        }
        if OWNED.swap(true, Ordering::AcqRel) {
            return Err("frame grabber already open".into());
        }
        let mut b = Self {
            fg: null_mut(),
            sg: null_mut(),
            devices: vec![],
            serial: String::new(),
            model: String::new(),
            version: String::new(),
            initialized: false,
        };
        unsafe {
            check(Fg_InitLibraries(null()), "initialize libraries")?;
            b.initialized = true;
            b.version = string(Fg_getSWVersion())?;
            if !b.version.starts_with("5.11.") {
                return Err(format!("unsupported Framegrabber SDK {}", b.version));
            }
            if system(INFO_NR_OF_BOARDS)? != "1" {
                return Err("expected one frame grabber".into());
            }
            b.model = string(Fg_getBoardNameByType(Fg_getBoardType(0), 0))?;
            if b.model != "imaWorx CXP-12 Quad" {
                return Err(format!("unsupported board {}", b.model));
            }
            let raw = system(INFO_BOARDSERIALNO)?;
            b.serial = raw.trim_start_matches("0x").to_lowercase();
            if let Some(id) = expected
                && !id.eq_ignore_ascii_case(&b.serial)
            {
                return Err(format!("expected board {id}, found {}", b.serial));
            }
            let mut path = [0u8; 4096];
            check(
                Fg_findApplet(0, path.as_mut_ptr().cast(), path.len()),
                "find applet",
            )?;
            let found = text(&path)?;
            let filename = std::path::Path::new(&found)
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or_default();
            if !matches!(
                filename,
                "Acq_QuadCXP12Area"
                    | "Acq_QuadCXP12Area.dll"
                    | "Acq_QuadCXP12Area.so"
                    | "libAcq_QuadCXP12Area.so"
            ) {
                return Err(format!("expected {APPLET}, found {found}"));
            }
            b.fg = Fg_Init(c"Acq_QuadCXP12Area".as_ptr(), 0);
            if b.fg.is_null() {
                return Err(format!(
                    "open applet: {}",
                    string(Fg_getLastErrorDescription(null_mut()))?
                ));
            }
            if format!("{:x}", Fg_getSerialNumber(b.fg)) != b.serial {
                return Err("board identity changed".into());
            }
            camera_check(
                Sgc_initBoard(b.fg, 0, &mut b.sg),
                "initialize camera control",
            )?;
        }
        b.scan(required)?;
        Ok(b)
    }
    fn scan(&mut self, required: &[String]) -> Result<()> {
        for attempt in 0..2 {
            self.devices.clear();
            unsafe {
                camera_check(
                    Sgc_scanPorts(self.sg, 15, 3000, LINK_SPEED_NONE as i32),
                    "scan CXP ports",
                )?;
                let count = Sgc_getCameraCount(self.sg);
                if !(0..=4).contains(&count) {
                    return Err(format!("invalid camera count {count}"));
                }
                for index in 0..count {
                    let mut handle = null_mut();
                    camera_check(
                        Sgc_getCameraByIndex(self.sg, index as u32, &mut handle),
                        "get camera",
                    )?;
                    if handle.is_null() {
                        return Err("SDK returned no camera handle".into());
                    }
                    let info = Camera {
                        serial: property(handle, CAM_PROP_SERIAL_NUMBER)?,
                        model: property(handle, CAM_PROP_MODEL_NAME)?,
                        dma: channel(handle, CAM_PROP_APPLETOPERATORINDEX)?,
                        port: channel(handle, CAM_PROP_MASTERPORT)?,
                    };
                    if info.serial.is_empty()
                        || self.devices.iter().any(|d| {
                            d.info.serial == info.serial
                                || d.info.dma == info.dma
                                || d.info.port == info.port
                        })
                    {
                        return Err("ambiguous CXP camera mapping".into());
                    }
                    self.devices.push(Device {
                        info,
                        handle,
                        connected: false,
                        stream: None,
                        mask: 0,
                        active: false,
                        routed: [false; 2],
                    });
                }
            }
            if required
                .iter()
                .all(|s| self.devices.iter().any(|d| &d.info.serial == s))
            {
                break;
            }
            if attempt == 1 {
                return Err(format!("missing required cameras, expected {required:?}"));
            }
        }
        for d in &mut self.devices {
            if required.is_empty() || required.contains(&d.info.serial) {
                camera_check(unsafe { Sgc_connectCamera(d.handle) }, "connect camera")?;
                d.connected = true;
            }
        }
        Ok(())
    }
    pub fn cameras(&self) -> impl Iterator<Item = &Camera> {
        self.devices.iter().filter(|d| d.connected).map(|d| &d.info)
    }
    fn device(&self, dma: u32) -> Result<&Device> {
        self.devices
            .iter()
            .find(|d| d.connected && d.info.dma == dma)
            .ok_or_else(|| format!("unknown DMA channel {dma}"))
    }
    fn device_mut(&mut self, dma: u32) -> Result<&mut Device> {
        self.devices
            .iter_mut()
            .find(|d| d.connected && d.info.dma == dma)
            .ok_or_else(|| format!("unknown DMA channel {dma}"))
    }
    fn release(&mut self) -> Result<()> {
        let mut errors = vec![];
        let mut attempt = |r: Result<()>| {
            if let Err(e) = r {
                errors.push(e)
            }
        };
        // The shared generator can belong to any DMA channel. Stop every
        // generator before retiring even the first follower's buffers.
        let channels: Vec<_> = self.cameras().map(|cam| cam.dma).collect();
        for &ch in &channels {
            if self.device(ch)?.active {
                attempt(self.write(ch, "TriggerState", Value::Enum("SyncStop".into())))
            }
        }
        for ch in channels {
            let routed = self.device(ch)?.routed;
            for (i, key) in ["TriggerOutSelectFrontGPO0", "TriggerOutSelectFrontGPO1"]
                .iter()
                .enumerate()
            {
                if routed[i] {
                    attempt(self.write(ch, key, Value::Enum("GND".into())))
                }
            }
            attempt(self.stop(ch));
            attempt(self.disable_events(ch));
        }
        unsafe {
            for d in self.devices.drain(..) {
                if d.connected {
                    attempt(camera_check(
                        Sgc_disconnectCamera(d.handle),
                        "disconnect camera",
                    ))
                }
            }
            if !self.sg.is_null() {
                Sgc_freeBoard(self.sg);
                self.sg = null_mut();
            }
            if !self.fg.is_null() {
                attempt(check(Fg_FreeGrabber(self.fg), "release grabber"));
                self.fg = null_mut();
            }
            if self.initialized {
                Fg_FreeLibraries();
                self.initialized = false;
            }
        }
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors.join(", "))
        }
    }
    pub fn close(mut self) -> Result<()> {
        self.release()
    }
}
impl Drop for Board {
    fn drop(&mut self) {
        let _ = self.release();
        OWNED.store(false, Ordering::Release);
    }
}
