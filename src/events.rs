use super::*;
use std::sync::atomic::AtomicU64;

// SDK callbacks can run concurrently with shutdown. Static counters have no
// borrowed context to invalidate. Only one Board can register callbacks.
static COUNTS: [AtomicU64; 64] = [const { AtomicU64::new(0) }; 64];
unsafe extern "C" fn count(
    mut events: u64,
    _: *mut std::ffi::c_void,
    _: *const fg_event_info,
) -> i32 {
    while events != 0 {
        COUNTS[events.trailing_zeros() as usize].fetch_add(1, Ordering::Relaxed);
        events &= events - 1;
    }
    0
}
impl Board {
    pub fn enable_missed_events(&mut self, ch: u32) -> Result<()> {
        if self.device(ch)?.mask != 0 {
            return Ok(());
        }
        let name = std::ffi::CString::new(format!("FG_MISSING_CAM{ch}_FRAME_RESPONSE")).unwrap();
        let mask = unsafe { Fg_getEventMask(self.fg, name.as_ptr()) };
        if !mask.is_power_of_two() {
            return Err(format!("missing response event unavailable on DMA {ch}"));
        }
        COUNTS[mask.trailing_zeros() as usize].store(0, Ordering::Relaxed);
        unsafe {
            check(
                Fg_registerEventCallback(self.fg, mask, Some(count), null_mut(), 0, null_mut()),
                "register missing response event",
            )?;
            if let Err(e) = check(
                Fg_activateEvents(self.fg, mask, 1),
                "enable missing response event",
            ) {
                Fg_registerEventCallback(self.fg, mask, None, null_mut(), 0, null_mut());
                return Err(e);
            }
            self.device_mut(ch)?.mask = mask;
            Ok(())
        }
    }
    pub fn missed_events(&self, ch: u32) -> Result<u64> {
        let mask = self.device(ch)?.mask;
        if mask == 0 {
            return Err("missing response event unavailable".into());
        }
        Ok(COUNTS[mask.trailing_zeros() as usize].load(Ordering::Relaxed))
    }
    pub(super) fn disable_events(&mut self, ch: u32) -> Result<()> {
        let mask = self.device(ch)?.mask;
        if mask == 0 {
            return Ok(());
        }
        unsafe {
            let rc = Fg_activateEvents(self.fg, mask, 0);
            check(
                Fg_registerEventCallback(self.fg, mask, None, null_mut(), 0, null_mut()),
                "remove missing response callback",
            )?;
            check(rc, "disable missing response event")
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn simultaneous_channels_are_counted_independently() {
        unsafe {
            count(0x5, null_mut(), null());
            count(0x4, null_mut(), null());
        }
        assert_eq!(COUNTS[0].load(Ordering::Relaxed), 1);
        assert_eq!(COUNTS[1].load(Ordering::Relaxed), 0);
        assert_eq!(COUNTS[2].load(Ordering::Relaxed), 2);
    }
}
