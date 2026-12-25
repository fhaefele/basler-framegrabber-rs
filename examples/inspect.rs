use basler_framegrabber::{Board, Result};
fn main() -> Result<()> {
    let b = Board::open(None, &[])?;
    println!("{} {} SDK {}", b.model, b.serial, b.version);
    for cam in b.cameras() {
        let ch = cam.dma;
        println!("{cam:?}, {} ticks/s", b.frequency(ch)?);
        for name in [
            "Width",
            "Height",
            "OffsetX",
            "OffsetY",
            "ExposureTime",
            "Gain",
            "BlackLevel",
            "Gamma",
            "TriggerOutputFrequency",
            "TriggerPulseFormGenerator0Width",
        ] {
            println!("{name}: {:?} {:?}", b.read(ch, name), b.limits(ch, name));
        }
        for name in [
            "PixelFormat",
            "TriggerSource",
            "TriggerMode",
            "TriggerActivation",
            "TriggerState",
            "AreaTriggerMode",
            "CxpLinkTrigger0Source",
            "FrontGPI",
            "TriggerOutSelectFrontGPO1",
            "TriggerOutStatisticsPulseCount",
            "MissingCameraFrameResponse",
            "SensorReadoutTime",
            "BslResultingTransferFrameRate",
            "AcquisitionFrameRateEnable",
            "TestPattern",
        ] {
            println!("{name}: {:?}", b.read(ch, name));
        }
    }
    b.close()
}
