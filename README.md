# basler-framegrabber

Control an **imaWorx CXP-12 Quad** and borrow images directly from its DMA buffers in Rust.
The crate calls Basler’s Framegrabber SDK directly. You can discover CoaXPress cameras,
configure exposure and triggers, acquire images and check for frame loss without installing pylon.

Supported hardware is one board with the `Acq_QuadCXP12Area` applet and up to four cameras
using Mono8, Mono10 or Mono12 on x86-64 Linux (GNU).

## Build

With Rust 1.100 or later, run `cargo test --locked --workspace` in this checkout without
a board or SDK. Run `cargo doc --no-deps --open` for the API reference.
Without the `sdk` feature, `Board::open` returns an `OpenFailure` whose `error` field
is `Error::BuiltWithoutSdk`.

For hardware access, install **Basler Framegrabber SDK 5.11.10 or later** with its
headers and the menable driver. The build uses libclang and a C compiler to generate
bindings from the installed headers. Set the SDK path for your installation, then
build the crate with the `sdk` feature.

```sh
export BASLER_FG_SDK_DIR=/opt/Basler/FramegrabberSDK5.11.10.81396
export LD_LIBRARY_PATH="$BASLER_FG_SDK_DIR/lib64:$BASLER_FG_SDK_DIR/bin/impl${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cargo build --locked --features sdk
```

If bindgen cannot find `stddef.h`, add its directory to `BINDGEN_EXTRA_CLANG_ARGS`
with `-I`. To use the crate in your application, add this to `Cargo.toml`.

```toml
[dependencies.basler-framegrabber]
git = "https://github.com/fhaefele/basler-framegrabber-rs"
rev = "627ab500948b3e6470b8c40a061d8cb699b439b3"
features = ["sdk"]
```

## Borrow an image

For a running channel, `try_image` takes the oldest available image. It returns
`None` if the queue is empty. This example reads the bytes in place and returns
the buffer to the driver, reporting any release error immediately.

```rust
use basler_framegrabber::{Board, Frame, Result};

pub fn receive(board: &Board, channel: u32, inspect: impl FnOnce(&[u8])) -> Result<Option<Frame>> {
    let Some(image) = board.try_image(channel)? else {
        return Ok(None);
    };
    let frame = image.frame();
    inspect(image.raw());
    image.release()?;
    Ok(Some(frame))
}
```

Keep `inspect` short. The board cannot reuse a borrowed buffer. Check
`frame.missing_before` for gaps. For Mono10 and Mono12, `raw()` keeps the samples in
the high bits of little-endian 16-bit words. Use `copy_to` for right-aligned values.

## Before opening the board

Read the [process and driver constraints](src/lib.rs) first, including for the examples.

- Give one helper process exclusive control. Even `Board::scan` consumes the single
  open allowed per process. Retry in a fresh process. Check `Board::close` for errors.
- Opening stops generators and can briefly drive the front outputs high before
  grounding them. Generators and outputs can stay active after a crash.
  Keep triggers stopped until all channels have started.
- With menable 5.6.0, keep the device open in a separate process without using it
  from before the helper starts until about a second after it exits. This protects
  DMA memory if the helper dies during a transfer.
- **Never set a finite `FG_TIMEOUT`.** Its expiry can hang the machine with that driver.
  The crate disables it and checks image deadlines in software.

See [inspect](examples/inspect.rs) for camera settings and counters,
[capture](examples/capture.rs) for two-camera acquisition and
[patterns](examples/patterns.rs) for checking pixel values.

## License

Choose [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE) for this crate.
Basler licenses the SDK separately. Keep its headers and generated bindings local.
