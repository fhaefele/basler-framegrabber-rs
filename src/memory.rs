//! DMA memory that cannot be separated from the layout of the images it was allocated for.

use crate::driver::{AllocationPermit, Buffers, Call, Driver, Grabber};
use crate::parameter::PixelFormat;

/// The images that a ring of buffers takes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    pub width: u32,
    pub height: u32,
    pub format: PixelFormat,
    /// Bytes of one image.
    pub bytes: usize,
    /// The number of buffers.
    pub count: u32,
    /// Bytes of all buffers.
    pub total: usize,
}

impl Layout {
    /// `None` if there is no such image or its buffers have no address space.
    pub fn new(width: i64, height: i64, format: PixelFormat, buffers: u32) -> Option<Self> {
        let width = u32::try_from(width).ok().filter(|width| *width > 0)?;
        let height = u32::try_from(height).ok().filter(|height| *height > 0)?;
        let bytes = usize::try_from(width)
            .ok()?
            .checked_mul(usize::try_from(height).ok()?)?
            .checked_mul(format.bytes())?;
        // The driver keeps one buffer in use, so a single one could never be read.
        let total = usize::try_from(buffers)
            .ok()
            .filter(|buffers| *buffers >= 2)?
            .checked_mul(bytes)
            .filter(|total| isize::try_from(*total).is_ok())?;
        Some(Self {
            width,
            height,
            format,
            bytes,
            count: buffers,
            total,
        })
    }
}

/// A ring of buffers whose size always fits its layout.
pub struct Memory {
    buffers: Buffers,
    layout: Layout,
}

impl Memory {
    pub fn allocate(
        permit: AllocationPermit,
        driver: &dyn Driver,
        grabber: &Grabber,
        layout: Layout,
    ) -> Call<Self> {
        let buffers = driver.allocate_buffers(permit, grabber, layout.total, layout.count)?;
        Ok(Self { buffers, layout })
    }

    /// Changes the layout if as many images of the same length fit. Otherwise returns
    /// `false` and leaves everything as it is.
    #[must_use]
    pub fn adopt(&mut self, layout: Layout) -> bool {
        let fits = (self.layout.count, self.layout.total) == (layout.count, layout.total);
        if fits {
            self.layout = layout;
        }
        fits
    }

    pub fn buffers(&self) -> &Buffers {
        &self.buffers
    }

    pub fn layout(&self) -> &Layout {
        &self.layout
    }
}
