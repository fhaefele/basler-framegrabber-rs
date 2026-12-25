//! Run on an idle, preconfigured two-camera rig. Pass both serials explicitly.
//! Uses the internal generator and disables both front outputs.
use basler_framegrabber::{Board, Result, Value::*};
use std::thread::sleep;
use std::time::{Duration, Instant};
fn main() -> Result<()> {
    let t = Instant::now();
    let mut ids: Vec<_> = std::env::args().skip(1).collect();
    if ids.len() != 2 || ids[0] == ids[1] {
        return Err("pass two different camera serial numbers".into());
    }
    ids.sort();
    let mut b = Board::open(None, &ids)?;
    let channels: Vec<_> = ids
        .iter()
        .map(|id| b.cameras().find(|c| &c.serial == id).unwrap().dma)
        .collect();
    let owner = channels[0];
    let mut images = vec![];
    let mut original = vec![];
    for &ch in &channels {
        if b.read(ch, "TriggerSource")? != Enum("CxpTrigger0".into())
            || b.read(ch, "TriggerSelector")? != Enum("FrameStart".into())
        {
            return Err("configure CxpTrigger0 and FrameStart first".into());
        }
        let (Int(w), Int(h), Enum(fmt)) = (
            b.read(ch, "Width")?,
            b.read(ch, "Height")?,
            b.read(ch, "PixelFormat")?,
        ) else {
            unreachable!()
        };
        images.push(vec![
            0u8;
            (w * h) as usize * if fmt == "Mono8" { 1 } else { 2 }
        ]);
        original.push(b.read(ch, "TriggerMode")?);
        b.write(ch, "TriggerState", Enum("SyncStop".into()))?;
    }
    let run = (|| -> Result<()> {
        for key in ["TriggerOutSelectFrontGPO0", "TriggerOutSelectFrontGPO1"] {
            b.write(owner, key, Enum("GND".into()))?
        }
        for &ch in &channels {
            for (key, value) in [
                ("TriggerMode", Enum("On".into())),
                ("AreaTriggerMode", Enum("Generator".into())),
                ("TriggerOutputFrequency", Float(60.)),
                ("TriggerPulseFormGenerator0Width", Float(4.)),
                (
                    "CxpLinkTrigger0Source",
                    Enum(format!(
                        "Cam{}PulseGenerator0RisingEdge",
                        char::from(b'A' + owner as u8)
                    )),
                ),
                ("TriggerOutStatisticsSource", Enum("PulseGenerator0".into())),
                ("OverflowEventSelect", Enum("IncompleteLost".into())),
            ] {
                b.write(ch, key, value).map_err(|e| format!("{key}: {e}"))?;
            }
            b.enable_missed_events(ch)?;
            b.start(ch, 10)?;
        }
        let before = b.read(owner, "TriggerOutStatisticsPulseCount")?;
        println!("acquisition {:?}, baseline {before:?}", t.elapsed());
        b.write(owner, "TriggerState", Enum("Active".into()))?;
        for i in 1..=120 {
            let deadline = Instant::now() + Duration::from_secs(2);
            for (&ch, buf) in channels.iter().zip(&mut images) {
                loop {
                    if let Some(frame) = b.try_copy(ch, buf)? {
                        if i == 1 || i == 120 {
                            println!("channel {ch} {frame:?} elapsed {:?}", t.elapsed());
                        }
                        break;
                    }
                    if Instant::now() >= deadline {
                        return Err(format!("timeout on channel {ch}"));
                    }
                    sleep(Duration::from_micros(100));
                }
            }
        }
        b.write(owner, "TriggerState", Enum("SyncStop".into()))?;
        sleep(Duration::from_millis(40));
        println!(
            "final pulses {:?}",
            b.read(owner, "TriggerOutStatisticsPulseCount")?
        );
        for &ch in &channels {
            println!(
                "DMA {ch} missed events: {}, ACK field: {:?}",
                b.missed_events(ch)?,
                b.read(ch, "CxpTriggerAckMissingCount")?
            );
            if b.ready(ch)? != 0 {
                return Err("unexpected queued frame".into());
            }
        }
        if std::env::var_os("STALL_TEST").is_some() {
            b.write(owner, "TriggerState", Enum("Active".into()))?;
            // Continue consuming the owner's stream while leaving the other
            // ten-slot ring entirely full. Loss must be attributed locally.
            let deadline = Instant::now() + Duration::from_secs(2);
            let mut consumed = 0;
            while consumed < 18 {
                if b.try_copy(owner, &mut images[0])?.is_some() {
                    consumed += 1;
                } else if Instant::now() >= deadline {
                    return Err("unblocked channel stalled".into());
                } else {
                    sleep(Duration::from_micros(100));
                }
            }
            b.write(owner, "TriggerState", Enum("SyncStop".into()))?;
            sleep(Duration::from_millis(40));
            let other = channels[1];
            let healthy = b.lost(owner)?;
            let stalled = b.lost(other)?;
            println!("continued DMA {owner} lost {healthy}, stalled DMA {other} lost {stalled}");
            if healthy != 0 || stalled == 0 || b.ready(other).is_ok() {
                return Err("channel loss was not isolated".into());
            }
        }
        Ok(())
    })();
    for (&ch, mode) in channels.iter().zip(original) {
        b.write(ch, "TriggerState", Enum("SyncStop".into()))?;
        b.stop(ch)?;
        b.write(ch, "TriggerMode", mode)?;
    }
    b.close()?;
    run
}
