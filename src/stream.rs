use super::*;

pub(super) struct Stream {
    mem: *mut dma_mem,
    bytes: usize,
    shift: u32,
    last: u64,
    dma_started: bool,
    camera_started: bool,
}

#[derive(Debug)]
pub struct Frame {
    pub number: u64,
    pub ticks: u64,
    pub bytes: usize,
}
fn payload(w: i64, h: i64, format: &str) -> Result<(usize, u32, u32, u32)> {
    let (bpp, shift, source, output) = match format {
        "Mono8" => (1, 0, Mono8, FG_MONO8),
        "Mono10" => (2, 6, Mono10, FG_MONO16),
        "Mono12" => (2, 4, Mono12, FG_MONO16),
        _ => return Err(format!("unsupported format {format}")),
    };
    let bytes = w
        .checked_mul(h)
        .and_then(|v| v.checked_mul(bpp))
        .filter(|_| w > 0 && h > 0 && w <= u32::MAX as i64 && h <= u32::MAX as i64)
        .ok_or("invalid image dimensions")?;
    Ok((bytes as usize, shift, source, output))
}

fn contiguous(last: u64, number: u64) -> bool {
    // This is a per-acquisition delivery counter, not a wrapping CXP tag.
    last.checked_add(1) == Some(number)
}

impl Board {
    pub fn frequency(&self, ch: u32) -> Result<u64> {
        self.device(ch)?;
        let mut freq = 0u64;
        check(
            unsafe {
                Fg_getParameterEx(
                    self.fg,
                    FG_TIMESTAMP_LONG_FREQUENCY as i32,
                    (&mut freq as *mut u64).cast(),
                    ch,
                    null_mut(),
                    0,
                )
            },
            "timestamp frequency",
        )?;
        if freq == 0 {
            return Err("zero clock frequency".into());
        }
        Ok(freq)
    }
    pub fn start(&mut self, ch: u32, count: u32) -> Result<()> {
        if self.device(ch)?.stream.is_some() || count < 2 {
            return Err("already running or insufficient buffers".into());
        }
        if self.read(ch, "TriggerState")? != Value::Enum("SyncStop".into()) {
            return Err("stop triggers before starting DMA".into());
        }
        let (Value::Int(w), Value::Int(h), Value::Enum(format)) = (
            self.read(ch, "Width")?,
            self.read(ch, "Height")?,
            self.read(ch, "PixelFormat")?,
        ) else {
            return Err("invalid camera layout".into());
        };
        let (bytes, shift, source, output) = payload(w, h, &format)?;
        let total = bytes
            .checked_mul(count as usize)
            .filter(|n| *n <= isize::MAX as usize)
            .ok_or("DMA allocation overflow")?;
        for (id, v) in [
            (FG_FORMAT, output),
            (FG_PIXELFORMAT, source),
            (FG_BITALIGNMENT, FG_LEFT_ALIGNED),
            (FG_WIDTH, w as u32),
            (FG_HEIGHT, h as u32),
        ] {
            self.set_number(ch, id, v)
                .map_err(|e| format!("DMA layout parameter {id}: {e}"))?;
        }
        let fg = self.fg;
        let d = self.device_mut(ch)?;
        unsafe {
            let mem = Fg_AllocMemEx(fg, total, count.into());
            if mem.is_null() {
                return Err("DMA allocation failed".into());
            }
            let stream = d.stream.insert(Stream {
                mem,
                bytes,
                shift,
                last: 0,
                dma_started: false,
                camera_started: false,
            });
            check(
                Fg_AcquireEx(fg, ch, GRAB_INFINITE.into(), ACQ_BLOCK as i32, mem),
                "start DMA",
            )?;
            stream.dma_started = true;
            stream.camera_started = true;
            camera_check(Sgc_startAcquisition(d.handle, 1), "start camera")
        }
    }
    pub fn stop(&mut self, ch: u32) -> Result<()> {
        let fg = self.fg;
        let d = self.device_mut(ch)?;
        let Some(s) = d.stream.as_mut() else {
            return Ok(());
        };
        let mut errors = vec![];
        unsafe {
            if s.camera_started {
                match camera_check(Sgc_stopAcquisition(d.handle, 1), "stop camera") {
                    Ok(()) => s.camera_started = false,
                    Err(e) => errors.push(e),
                }
            }
            if s.dma_started {
                match check(Fg_stopAcquireEx(fg, ch, s.mem, 0), "stop DMA") {
                    Ok(()) => s.dma_started = false,
                    Err(e) => errors.push(e),
                }
            }
            if !s.dma_started && !s.camera_started {
                check(Fg_FreeMemEx(fg, s.mem), "release buffers")?;
                d.stream = None;
            }
        }
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors.join(", "))
        }
    }
    fn status(&self, ch: u32, key: u32) -> Result<u64> {
        let s = self
            .device(ch)?
            .stream
            .as_ref()
            .filter(|s| s.camera_started && s.dma_started)
            .ok_or("acquisition stopped")?;
        let n = unsafe { Fg_getStatusEx(self.fg, key as i32, 0, ch, s.mem) };
        n.try_into()
            .map_err(|_| format!("DMA {ch} status {key} failed ({n})"))
    }
    pub fn lost(&self, ch: u32) -> Result<u64> {
        self.status(ch, NUMBER_OF_BLOCK_LOST_IMAGES)
    }
    pub fn ready(&self, ch: u32) -> Result<u64> {
        let lost = self.lost(ch)?;
        if lost != 0 {
            return Err(format!(
                "DMA {ch} lost {lost} images while buffers were occupied"
            ));
        }
        self.status(ch, NUMBER_OF_IMAGES_IN_PROGRESS)
    }
    /// Nonblocking. ACQ_BLOCK keeps this exact slot stable until FG_UNBLOCK.
    /// No user code or allocation is involved in borrowing the image memory.
    pub fn try_copy(&mut self, ch: u32, out: &mut [u8]) -> Result<Option<Frame>> {
        if self.ready(ch)? == 0 {
            return Ok(None);
        }
        let fg = self.fg;
        let s = self
            .device_mut(ch)?
            .stream
            .as_mut()
            .ok_or("acquisition stopped")?;
        if out.len() != s.bytes {
            return Err("destination length mismatch".into());
        }
        let index = unsafe { Fg_getImageEx(fg, SEL_NEXT_IMAGE as i32, 0, ch, 0, s.mem) };
        if index <= 0 {
            return Err(format!("DMA {ch} could not block queued image ({index})"));
        }
        let copied = (|| {
            let field = |id: u32| -> Result<u64> {
                let mut value = 0u64;
                check(
                    unsafe {
                        Fg_getParameterEx(
                            fg,
                            id as i32,
                            (&mut value as *mut u64).cast(),
                            ch,
                            s.mem,
                            index,
                        )
                    },
                    "frame metadata",
                )?;
                Ok(value)
            };
            let bytes = field(FG_TRANSFER_LEN)? as usize;
            let number = field(FG_IMAGE_NUMBER)?;
            let ticks = field(FG_TIMESTAMP_LONG)?;
            if bytes != s.bytes || ticks == 0 || !contiguous(s.last, number) {
                return Err(format!(
                    "invalid DMA {ch} delivery after {}: {number} ({bytes} bytes, tick {ticks})",
                    s.last
                ));
            }
            // The transfer length matches the allocation and the SDK owns
            // this buffer exclusively until the unblock below.
            let source = unsafe { Fg_getImagePtrEx(fg, index, ch, s.mem) };
            if source.is_null() {
                return Err("null DMA image".into());
            }
            let pixels = unsafe { std::slice::from_raw_parts(source.cast::<u8>(), bytes) };
            unpack(pixels, out, s.shift);
            s.last = number;
            Ok(Frame {
                number,
                ticks,
                bytes,
            })
        })();
        check(
            unsafe { Fg_setStatusEx(fg, FG_UNBLOCK as i32, index, ch, s.mem) },
            "release image",
        )?;
        copied.map(Some)
    }
}
fn unpack(src: &[u8], dst: &mut [u8], shift: u32) {
    if shift == 0 {
        dst.copy_from_slice(src);
        return;
    }
    for (input, output) in src
        .as_chunks::<2>()
        .0
        .iter()
        .zip(dst.as_chunks_mut::<2>().0)
    {
        let value = u16::from_le_bytes(*input) >> shift;
        output.copy_from_slice(&value.to_ne_bytes());
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reject_gaps_repeats_resets_and_wrap_within_a_stream() {
        assert!(contiguous(0, 1));
        assert!(contiguous(u32::MAX.into(), u32::MAX as u64 + 1));
        for (prev, next) in [(0, 0), (3, 5), (3, 3), (3, 1), (u64::MAX, 0)] {
            assert!(!contiguous(prev, next));
        }
    }
    #[test]
    fn layout() {
        assert_eq!(payload(4, 3, "Mono8").unwrap().0, 12);
        assert!(payload(0, 3, "Mono10").is_err());
        assert!(payload(i64::MAX, 3, "Mono12").is_err());
        assert!(payload(4, 3, "Mono12p").is_err());
    }
    #[test]
    fn all_codes() {
        for fmt in ["Mono10", "Mono12"] {
            let shift = payload(4, 3, fmt).unwrap().1;
            for x in 0u16..=(u16::MAX >> shift) {
                let mut out = [0u8; 2];
                unpack(&(x << shift).to_le_bytes(), &mut out, shift);
                assert_eq!(u16::from_ne_bytes(out), x);
            }
        }
    }
}
