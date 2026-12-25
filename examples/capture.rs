//! Run on an idle, preconfigured two-camera rig. Pass both serials explicitly.
//! Uses the internal generator and disables both front outputs.
use basler_framegrabber::parameter::*;
use basler_framegrabber::{Board, Counter};
use std::error::Error;
use std::thread::sleep;
use std::time::{Duration, Instant};
fn main() -> Result<(), Box<dyn Error>> {
    let t = Instant::now();
    let mut ids: Vec<_> = std::env::args().skip(1).collect();
    if ids.len() != 2 || ids[0] == ids[1] {
        return Err("pass two different camera serial numbers".into());
    }
    ids.sort();
    let b = Board::open(None, &ids)?;
    let channels: Vec<_> = ids
        .iter()
        .map(|id| b.cameras().find(|c| &c.serial == id).unwrap().dma)
        .collect();
    let owner = channels[0];
    let mut images = vec![];
    let mut original = vec![];
    for &ch in &channels {
        if b.read(ch, TRIGGER_SOURCE)? != "CxpTrigger0"
            || b.read(ch, TRIGGER_SELECTOR)? != "FrameStart"
        {
            return Err("configure CxpTrigger0 and FrameStart first".into());
        }
        let pixels = b.read(ch, WIDTH)? * b.read(ch, HEIGHT)?;
        let format = b.read(ch, PIXEL_FORMAT)?.known();
        let format = format.ok_or("configure Mono8, Mono10 or Mono12 first")?;
        images.push(vec![0u8; pixels as usize * format.bytes()]);
        original.push(b.read(ch, TRIGGER_MODE)?);
        b.write(ch, TRIGGER_STATE, TriggerState::SyncStop)?;
    }
    let run = (|| -> Result<(), Box<dyn Error>> {
        for output in [FRONT_OUTPUT_0, FRONT_OUTPUT_1] {
            b.write(owner, output, FrontOutput::Ground)?;
        }
        let generator = Generator::of_channel(owner).ok_or("no generator")?;
        for &ch in &channels {
            b.write(ch, TRIGGER_MODE, "On")?;
            b.write(ch, AREA_TRIGGER_MODE, AreaTriggerMode::Generator)?;
            b.write(ch, TRIGGER_OUTPUT_FREQUENCY, 60.)?;
            b.write(ch, PULSE_GENERATOR_WIDTH, 4.)?;
            b.write(ch, LINK_TRIGGER_SOURCE, LinkTriggerSource(generator))?;
            b.write(
                ch,
                TRIGGER_OUT_STATISTICS_SOURCE,
                StatisticsSource::PulseGenerator0,
            )?;
            b.write(ch, OVERFLOW_EVENT_SELECT, OverflowEvents::IncompleteLost)?;
            b.enable_missed_events(ch)?;
            b.start(ch, 10)?;
        }
        let before = b.counter(owner, Counter::PulsesOut)?;
        println!("acquisition {:?}, baseline {before:?}", t.elapsed());
        b.write(owner, TRIGGER_STATE, TriggerState::Active)?;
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
                        return Err(format!("timeout on channel {ch}").into());
                    }
                    sleep(Duration::from_micros(100));
                }
            }
        }
        b.write(owner, TRIGGER_STATE, TriggerState::SyncStop)?;
        sleep(Duration::from_millis(40));
        println!("final pulses {:?}", b.counter(owner, Counter::PulsesOut)?);
        for &ch in &channels {
            println!(
                "DMA {ch} missed events: {}, missing acknowledgements: {:?}",
                b.missed_events(ch)?,
                b.counter(ch, Counter::TriggerAcksMissing)?
            );
            if b.ready(ch)? != 0 {
                return Err("unexpected queued frame".into());
            }
        }
        if std::env::var_os("STALL_TEST").is_some() {
            b.write(owner, TRIGGER_STATE, TriggerState::Active)?;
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
            b.write(owner, TRIGGER_STATE, TriggerState::SyncStop)?;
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
    // Print what fails here, so that it cannot hide why the run ended.
    let mut clean = true;
    let mut finish = |step: &str, result: basler_framegrabber::Result<()>| {
        if let Err(error) = result {
            eprintln!("{step}: {error}");
            clean = false;
        }
    };
    for (&ch, mode) in channels.iter().zip(original) {
        let stopped = b.write(ch, TRIGGER_STATE, TriggerState::SyncStop);
        finish("stop triggers", stopped.map(drop));
        finish("stop acquisition", b.stop(ch));
        finish(
            "restore trigger mode",
            b.write(ch, TRIGGER_MODE, mode).map(drop),
        );
    }
    finish("close", b.close());
    run?;
    if clean {
        Ok(())
    } else {
        Err("cleanup failed".into())
    }
}
