#[cfg(not(feature = "sdk"))]
fn main() {}

#[cfg(feature = "sdk")]
fn main() {
    generate::run();
}

#[cfg(feature = "sdk")]
#[path = "src/version.rs"]
mod version;

#[cfg(feature = "sdk")]
mod generate {
    use std::{
        env,
        path::{Path, PathBuf},
        process::Command,
    };

    pub fn run() {
        println!("cargo:rerun-if-env-changed=BASLER_FG_SDK_DIR");
        let sdk = PathBuf::from(
            env::var_os("BASLER_FG_SDK_DIR")
                .expect("Set BASLER_FG_SDK_DIR to the installed Framegrabber SDK root"),
        );
        assert_eq!(
            env::var("TARGET").as_deref(),
            Ok("x86_64-unknown-linux-gnu"),
            "the SDK driver supports Linux on x86-64 only"
        );
        // A custom installation need not name its version. Board::open checks
        // the loaded library even when the build directory looks supported.
        fn named(path: &Path) -> Option<&str> {
            path.file_name()?
                .to_str()?
                .strip_prefix("FramegrabberSDK")
                .filter(|v| !v.is_empty())
        }
        let real = sdk.canonicalize().ok();
        if let Some(version) = real.as_deref().and_then(named).or_else(|| named(&sdk)) {
            assert!(
                super::version::supports_sdk(version),
                "unsupported Framegrabber SDK {version}. Set BASLER_FG_SDK_DIR to SDK 5.11.10 or later"
            );
        }
        let include = sdk.join("include");
        println!(
            "cargo:rustc-link-search=native={}",
            sdk.join("lib64").display()
        );
        for name in ["fglib5", "siso_genicam"] {
            println!("cargo:rustc-link-lib=dylib={name}");
        }
        let output = PathBuf::from(env::var_os("OUT_DIR").expect("Cargo sets OUT_DIR"));
        bindgen::Builder::default()
            .header_contents(
                "sdk.h",
                "#include <basler_fg.h>\n#include <siso_genicam.h>\n",
            )
            .clang_arg(format!("-I{}", include.display()))
            .clang_args(compiler_headers())
            .parse_callbacks(Box::new(bindgen::CargoCallbacks::new()))
            .allowlist_function(concat!(
                "Fg_AcquireEx|Fg_AllocMemEx|Fg_FreeGrabber",
                "|Fg_FreeLibraries|Fg_FreeMemEx|Fg_Init",
                "|Fg_InitLibraries|Fg_activateEvents|Fg_findApplet",
                "|Fg_getBoardNameByType|Fg_getBoardType|Fg_getEventMask",
                "|Fg_getImageEx|Fg_getImagePtrEx",
                "|Fg_getLastErrorNumber|getErrorDescription",
                "|Fg_getParameterEx|Fg_getParameterPropertyEx|Fg_getParameterWithType",
                "|Fg_getSWVersion|Fg_getSerialNumber|Fg_getStatusEx",
                "|Fg_getSystemInformation|Fg_registerEventCallback|Fg_setParameterWithType",
                "|Fg_setStatusEx|Fg_stopAcquireEx|Sgc_clearStringCache|Sgc_connectCamera",
                "|Sgc_disconnectCamera|Sgc_freeBoard|Sgc_getBooleanValue",
                "|Sgc_getCameraByIndex|Sgc_getCameraCount|Sgc_getCameraPropertyWithType",
                "|Sgc_getEnumerationValueAsString|Sgc_getErrorDescription|Sgc_getFloatValue",
                "|Sgc_getFloatValueLimits|Sgc_getGenICamXML|Sgc_getIntegerValue",
                "|Sgc_getIntegerValueLimits|Sgc_initBoard|Sgc_scanPorts",
                "|Sgc_setBooleanValue|Sgc_setEnumerationValue|Sgc_setFloatValue",
                "|Sgc_setIntegerValue|Sgc_startAcquisition|Sgc_stopAcquisition"
            ))
            .allowlist_var(concat!(
                "ACQ_BLOCK|ATM_EXTERNAL|ATM_GENERATOR",
                "|BYPASS_FRONT_GPI_0|BYPASS_FRONT_GPI_1|CAM_A_PULSEGEN0",
                "|CAM_B_PULSEGEN0|CAM_C_PULSEGEN0|CAM_D_PULSEGEN0",
                "|CAM_A_NOT_PULSEGEN0|CAM_B_NOT_PULSEGEN0|CAM_C_NOT_PULSEGEN0|CAM_D_NOT_PULSEGEN0",
                "|CAM_PROP_APPLETOPERATORINDEX|CAM_PROP_MASTERPORT|CAM_PROP_MODEL_NAME",
                "|CAM_PROP_SERIAL_NUMBER|FG_AREATRIGGERMODE|FG_BITALIGNMENT",
                "|FG_CXP_CAMERA_FRAME_CORRUPT_COUNT|FG_CXP_CAMERA_FRAME_LOST_COUNT|FG_CXP_TRIGGER_ACK_MISSING_COUNT",
                "|FG_CXP_ERROR_CORRECTED|FG_CXP_ERROR_UNCORRECTED|FG_CXP_OVERTRIGGER_REQUEST_PULSECOUNT",
                "|FG_SYSTEMMONITOR_RX_PACKET_CRC_ERROR_COUNT",
                "|FG_FORMAT|FG_FRONT_GPI|FG_HEIGHT",
                "|FG_IMAGE_NUMBER|FG_LEFT_ALIGNED",
                "|FG_MISSING_CAMERA_FRAME_RESPONSE|FG_MONO16|FG_MONO8",
                "|FG_OVERFLOW_EVENT_INCOMPLETE_LOST|FG_OVERFLOW_EVENT_SELECT|FG_PARAM_TYPE_DOUBLE",
                "|FG_PARAM_TYPE_STRUCT_FIELDPARAMINT|FG_PARAM_TYPE_INT32_T|FG_PARAM_TYPE_UINT32_T|FG_PIXELFORMAT|FG_SYSTEMMONITOR_PACKETBUFFER_OVERFLOW_COUNT",
                "|FG_TIMEOUT|FG_TIMEOUT_INFINITE|FG_TRANSFER_NOT_ACTIVE",
                "|FG_TIMESTAMP_LONG|FG_TIMESTAMP_LONG_FREQUENCY|FG_TRANSFER_LEN",
                "|FG_TRIGGERCAMERA_SOURCE_CXP0|FG_TRIGGERCAMERA_SOURCE_CXP1|FG_TRIGGERIN_STATS_PULSECOUNT|FG_TRIGGEROUT_SELECT_FRONT_GPO_0",
                "|FG_TRIGGEROUT_SELECT_FRONT_GPO_1|FG_TRIGGEROUT_STATS_PULSECOUNT|FG_TRIGGEROUT_STATS_SOURCE",
                "|FG_NO|FG_YES|FG_TRIGGERSTATE|FG_TRIGGER_EXCEEDED_PERIOD_LIMITS|FG_TRIGGER_FRAMESPERSECOND",
                "|FG_TRIGGER_PULSEFORMGEN0_WIDTH|FG_UNBLOCK|FG_WIDTH",
                "|GND|GRAB_INFINITE|LINK_SPEED_NONE",
                "|NOT_BYPASS_FRONT_GPI_1|NUMBER_OF_BLOCK_LOST_IMAGES|NUMBER_OF_IMAGES_IN_PROGRESS",
                "|PULSEGEN0|SEL_NEXT_IMAGE|SGC_PROPERTY_TYPE_STRING",
                "|SGC_PROPERTY_TYPE_UINT|TS_ACTIVE|TS_ASYNC_STOP",
                "|TS_SYNC_STOP"
            ))
            .allowlist_type("FieldParameterInt|PixelFormatNamingConvention|OverflowEventSelect|FgProperty|FgParamTypes|Fg_Info_Selector")
            .prepend_enum_name(false)
            .generate_comments(false)
            .layout_tests(false)
            .generate()
            .expect("cannot read the SDK headers")
            .write_to_file(output.join("ffi.rs"))
            .expect("cannot write the generated declarations");
    }

    /// Distributions package libclang without the compiler's own headers such as
    /// `stddef.h`. The C compiler that links Rust programs always has a set.
    fn compiler_headers() -> Vec<String> {
        let complete = bindgen::Builder::default()
            .header_contents("probe.h", "#include <stddef.h>\n#include <stdint.h>\n")
            .generate()
            .is_ok();
        if complete {
            return vec![];
        }
        let compiler = env::var("CC").unwrap_or_else(|_| "cc".into());
        println!("cargo:rerun-if-env-changed=CC");
        // CC may hold arguments or a wrapper, as in `ccache gcc -m64`.
        let mut words = compiler.split_whitespace();
        let directory = Command::new(words.next().unwrap_or("cc"))
            .args(words)
            .arg("-print-file-name=include")
            .output()
            .ok()
            .filter(|found| found.status.success())
            .and_then(|found| String::from_utf8(found.stdout).ok())
            .map(|text| PathBuf::from(text.trim()))
            .filter(|path| path.join("stddef.h").is_file());
        let Some(directory) = directory else {
            panic!(
                "libclang has no stddef.h and `{compiler}` names none. Install a C compiler \
                 or pass the directory in BINDGEN_EXTRA_CLANG_ARGS"
            );
        };
        vec!["-idirafter".into(), directory.display().to_string()]
    }
}
