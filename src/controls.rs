use super::*;
use std::ffi::CString;

#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    Int(i64),
    Float(f64),
    Bool(bool),
    Enum(String),
}
pub type Limits = (f64, f64, Option<f64>);

enum Kind {
    Integer,
    Real,
    Boolean,
    Choice,
    Number(u32),
    PortField(u32),
    Rate(u32),
    Route(u32, &'static [(&'static str, u32)]),
}
const PULSES: &[(&str, u32)] = &[
    ("CamAPulseGenerator0RisingEdge", CAM_A_PULSEGEN0),
    ("CamBPulseGenerator0RisingEdge", CAM_B_PULSEGEN0),
    ("CamCPulseGenerator0RisingEdge", CAM_C_PULSEGEN0),
    ("CamDPulseGenerator0RisingEdge", CAM_D_PULSEGEN0),
];
const OUTPUTS: &[(&str, u32)] = &[
    ("GND", GND),
    ("BypassFrontGPI0", BYPASS_FRONT_GPI_0),
    ("BypassFrontGPI1", BYPASS_FRONT_GPI_1),
    ("NotBypassFrontGPI1", NOT_BYPASS_FRONT_GPI_1),
    ("CamAPulseGenerator0", CAM_A_PULSEGEN0),
    ("CamBPulseGenerator0", CAM_B_PULSEGEN0),
    ("CamCPulseGenerator0", CAM_C_PULSEGEN0),
    ("CamDPulseGenerator0", CAM_D_PULSEGEN0),
];
fn kind(name: &str) -> Result<Kind> {
    use Kind::*;
    Ok(match name {
        "Width" | "Height" | "WidthMax" | "HeightMax" | "SensorWidth" | "SensorHeight"
        | "OffsetX" | "OffsetY" | "PayloadSize" => Integer,
        "ExposureTime"
        | "Gain"
        | "Gamma"
        | "BlackLevel"
        | "SensorReadoutTime"
        | "BslResultingAcquisitionFrameRate"
        | "BslResultingTransferFrameRate" => Real,
        "ReverseX" | "ReverseY" | "AcquisitionFrameRateEnable" => Boolean,
        "PixelFormat" | "TriggerSelector" | "TriggerMode" | "TriggerSource"
        | "TriggerActivation" | "ExposureMode" | "ExposureAuto" | "GainAuto" | "TestPattern" => {
            Choice
        }
        "TriggerState" => Route(
            FG_TRIGGERSTATE,
            &[
                ("SyncStop", TS_SYNC_STOP),
                ("Active", TS_ACTIVE),
                ("AsyncStop", TS_ASYNC_STOP),
            ],
        ),
        "AreaTriggerMode" => Route(
            FG_AREATRIGGERMODE,
            &[("Generator", ATM_GENERATOR), ("External", ATM_EXTERNAL)],
        ),
        "TriggerOutputFrequency" => Rate(FG_TRIGGER_FRAMESPERSECOND),
        "TriggerPulseFormGenerator0Width" => Rate(FG_TRIGGER_PULSEFORMGEN0_WIDTH),
        "CxpLinkTrigger0Source" => Route(FG_TRIGGERCAMERA_SOURCE_CXP0, PULSES),
        "TriggerOutStatisticsSource" => Route(
            FG_TRIGGEROUT_STATS_SOURCE,
            &[("PulseGenerator0", PULSEGEN0)],
        ),
        "OverflowEventSelect" => Route(
            FG_OVERFLOW_EVENT_SELECT,
            &[("IncompleteLost", FG_OVERFLOW_EVENT_INCOMPLETE_LOST)],
        ),
        "TriggerOutSelectFrontGPO0" => Route(FG_TRIGGEROUT_SELECT_FRONT_GPO_0, OUTPUTS),
        "TriggerOutSelectFrontGPO1" => Route(FG_TRIGGEROUT_SELECT_FRONT_GPO_1, OUTPUTS),
        "FrontGPI" => Number(FG_FRONT_GPI),
        "TriggerOutStatisticsPulseCount" => Number(FG_TRIGGEROUT_STATS_PULSECOUNT),
        "TriggerInStatisticsPulseCount" => Number(FG_TRIGGERIN_STATS_PULSECOUNT),
        "SystemmonitorPacketbufferOverflowCount" => {
            Number(FG_SYSTEMMONITOR_PACKETBUFFER_OVERFLOW_COUNT)
        }
        "CxpCameraFrameLostCount" => Number(FG_CXP_CAMERA_FRAME_LOST_COUNT),
        "CxpCameraFrameCorruptCount" => Number(FG_CXP_CAMERA_FRAME_CORRUPT_COUNT),
        "CxpTriggerAckMissingCount" => PortField(FG_CXP_TRIGGER_ACK_MISSING_COUNT),
        "TriggerExceededPeriodLimits" => Number(FG_TRIGGER_EXCEEDED_PERIOD_LIMITS),
        "MissingCameraFrameResponse" => Number(FG_MISSING_CAMERA_FRAME_RESPONSE),
        _ => return Err(format!("unknown feature {name}")),
    })
}
fn name_c(name: &str) -> Result<CString> {
    CString::new(name).map_err(|e| e.to_string())
}
impl Board {
    fn number(&self, ch: u32, id: u32) -> Result<u32> {
        let mut v = 0u32;
        check(
            unsafe {
                Fg_getParameterWithType(
                    self.fg,
                    id as i32,
                    (&mut v as *mut u32).cast(),
                    ch,
                    FG_PARAM_TYPE_UINT32_T,
                )
            },
            "read numeric parameter",
        )?;
        Ok(v)
    }
    pub(super) fn set_number(&self, ch: u32, id: u32, v: u32) -> Result<()> {
        check(
            unsafe {
                Fg_setParameterWithType(
                    self.fg,
                    id as i32,
                    (&v as *const u32).cast(),
                    ch,
                    FG_PARAM_TYPE_UINT32_T,
                )
            },
            "set numeric parameter",
        )?;
        if self.number(ch, id)? != v {
            return Err(format!("parameter {id} rejected {v}"));
        }
        Ok(())
    }
    pub fn read(&self, ch: u32, name: &str) -> Result<Value> {
        use Kind::*;
        let h = self.device(ch)?.handle;
        let key = name_c(name)?;
        let p = key.as_ptr();
        unsafe {
            Ok(match kind(name)? {
                Integer => {
                    let mut v = 0;
                    camera_check(Sgc_getIntegerValue(h, p, &mut v), name)?;
                    Value::Int(v)
                }
                Real => {
                    let mut v = 0.;
                    camera_check(Sgc_getFloatValue(h, p, &mut v), name)?;
                    Value::Float(v)
                }
                Boolean => {
                    let mut v = 0;
                    camera_check(Sgc_getBooleanValue(h, p, &mut v), name)?;
                    Value::Bool(v != 0)
                }
                Choice => {
                    let mut v = null();
                    camera_check(Sgc_getEnumerationValueAsString(h, p, &mut v), name)?;
                    Value::Enum(string(v)?)
                }
                Number(id) => Value::Int(self.number(ch, id)?.into()),
                PortField(id) => {
                    // Quad area applet section 18.6. This is a four-entry
                    // field indexed by CXP connector, not a scalar per DMA.
                    let mut field = FieldParameterInt {
                        value: 0,
                        index: self.device(ch)?.info.port,
                    };
                    check(
                        Fg_getParameterWithType(
                            self.fg,
                            id as i32,
                            (&mut field as *mut FieldParameterInt).cast(),
                            0,
                            FG_PARAM_TYPE_STRUCT_FIELDPARAMINT,
                        ),
                        name,
                    )?;
                    Value::Int(field.value.into())
                }
                Rate(id) => {
                    let mut v = 0.;
                    check(
                        Fg_getParameterWithType(
                            self.fg,
                            id as i32,
                            (&mut v as *mut f64).cast(),
                            ch,
                            FG_PARAM_TYPE_DOUBLE,
                        ),
                        name,
                    )?;
                    Value::Float(v)
                }
                Route(id, options) => {
                    let v = self.number(ch, id)?;
                    Value::Enum(
                        options
                            .iter()
                            .find(|(_, code)| *code == v)
                            .map(|(s, _)| s.to_string())
                            .unwrap_or_else(|| format!("unknown({v})")),
                    )
                }
            })
        }
    }
    pub fn write(&mut self, ch: u32, name: &str, value: Value) -> Result<()> {
        use Kind::*;
        let d = self.device(ch)?;
        if d.stream.is_some()
            && !matches!(
                name,
                "TriggerState" | "TriggerOutSelectFrontGPO0" | "TriggerOutSelectFrontGPO1"
            )
        {
            return Err("stop acquisition before reconfiguration".into());
        }
        let h = d.handle;
        let key = name_c(name)?;
        let p = key.as_ptr();
        unsafe {
            match (kind(name)?, value) {
                (Integer, Value::Int(v)) => camera_check(Sgc_setIntegerValue(h, p, v), name),
                (Real, Value::Float(v)) if v.is_finite() => {
                    camera_check(Sgc_setFloatValue(h, p, v), name)
                }
                (Boolean, Value::Bool(v)) => {
                    camera_check(Sgc_setBooleanValue(h, p, v.into()), name)
                }
                (Choice, Value::Enum(v)) => {
                    camera_check(Sgc_setEnumerationValue(h, p, name_c(&v)?.as_ptr()), name)
                }
                (Rate(id), Value::Float(v)) if v.is_finite() => check(
                    Fg_setParameterWithType(
                        self.fg,
                        id as i32,
                        (&v as *const f64).cast(),
                        ch,
                        FG_PARAM_TYPE_DOUBLE,
                    ),
                    name,
                ),
                (Route(id, options), Value::Enum(v)) => {
                    let code = options
                        .iter()
                        .find(|(s, _)| *s == v)
                        .ok_or_else(|| format!("unsupported {name} value {v}"))?
                        .1;
                    // Arm cleanup before a write, even if subsequent readback fails.
                    let d = self.device_mut(ch)?;
                    match id {
                        FG_TRIGGERSTATE if code == TS_ACTIVE => d.active = true,
                        FG_TRIGGEROUT_SELECT_FRONT_GPO_0 => d.routed[0] = true,
                        FG_TRIGGEROUT_SELECT_FRONT_GPO_1 => d.routed[1] = true,
                        _ => (),
                    }
                    self.set_number(ch, id, code)?;
                    if id == FG_TRIGGERSTATE {
                        self.device_mut(ch)?.active = code == TS_ACTIVE;
                    }
                    Ok(())
                }
                _ => Err(format!("invalid value or read-only feature {name}")),
            }
        }
    }
    pub fn limits(&self, ch: u32, name: &str) -> Result<Limits> {
        let h = self.device(ch)?.handle;
        let key = name_c(name)?;
        let (min, max, step) = unsafe {
            match kind(name)? {
                Kind::Integer => {
                    let (mut a, mut b, mut c) = (0, 0, 0);
                    camera_check(
                        Sgc_getIntegerValueLimits(h, key.as_ptr(), &mut a, &mut b, &mut c),
                        name,
                    )?;
                    (a as f64, b as f64, c as f64)
                }
                Kind::Real => {
                    let (mut a, mut b, mut c) = (f64::NAN, f64::NAN, 0.);
                    let rc = Sgc_getFloatValueLimits(h, key.as_ptr(), &mut a, &mut b, &mut c);
                    // In SDK 5.11 these continuous nodes populate both bounds then
                    // report GetInc() unsupported. Never accept untouched outputs.
                    if rc == -1999
                        && matches!(name, "Gain" | "Gamma" | "BlackLevel")
                        && a.is_finite()
                        && b.is_finite()
                        && a <= b
                    {
                        (a, b, 0.)
                    } else {
                        camera_check(rc, name)?;
                        (a, b, c)
                    }
                }
                Kind::Rate(id) => {
                    let get = |prop| -> Result<f64> {
                        let mut buf = [0u8; 256];
                        let mut len = buf.len() as i32;
                        check(
                            Fg_getParameterPropertyEx(
                                self.fg,
                                id as i32,
                                prop,
                                ch as i32,
                                buf.as_mut_ptr().cast(),
                                &mut len,
                            ),
                            name,
                        )?;
                        text(&buf)?
                            .parse()
                            .map_err(|_| format!("invalid {name} limits"))
                    };
                    (
                        get(PROP_ID_MIN)?,
                        get(PROP_ID_MAX)?,
                        get(PROP_ID_STEP).unwrap_or(0.),
                    )
                }
                _ => return Err(format!("{name} has no numeric range")),
            }
        };
        Ok((min, max, (step.is_finite() && step > 0.).then_some(step)))
    }
}
impl Board {
    /// Return the connected camera's live feature description.
    pub fn camera_xml(&self, ch: u32) -> Result<Vec<u8>> {
        let handle = self.device(ch)?.handle;
        let mut size = 0usize;
        camera_check(
            unsafe { Sgc_getGenICamXML(handle, null_mut(), &mut size) },
            "get camera XML length",
        )?;
        if !(1..=16 * 1024 * 1024).contains(&size) {
            return Err(format!("invalid camera XML size {size}"));
        }
        let mut buf = vec![0u8; size];
        camera_check(
            unsafe { Sgc_getGenICamXML(handle, buf.as_mut_ptr().cast(), &mut size) },
            "read camera XML",
        )?;
        buf.truncate(size);
        while buf.last() == Some(&0) {
            buf.pop();
        }
        Ok(buf)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn missing_acknowledgements_are_a_connector_field() {
        assert!(matches!(
            kind("CxpTriggerAckMissingCount").unwrap(),
            Kind::PortField(FG_CXP_TRIGGER_ACK_MISSING_COUNT)
        ));
        assert!(matches!(
            kind("CxpCameraFrameLostCount").unwrap(),
            Kind::Number(FG_CXP_CAMERA_FRAME_LOST_COUNT)
        ));
    }
}
