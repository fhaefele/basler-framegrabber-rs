# basler-framegrabber

[![CI][ci-badge]][ci]
[![Rust 1.100+][rust-badge]](Cargo.toml)
[![MIT or Apache-2.0][license-badge]](LICENSE)

A Rust interface to the **Basler imaWorx CXP-12 Quad**. Configure CoaXPress cameras
and triggers, borrow images directly from DMA buffers, and detect dropped
frames. The crate calls the Framegrabber SDK without pylon.

[Setup](#build) · [Board safety](#before-opening-the-board) · [Examples](#examples)

## Read a pixel without copying the frame

On a running channel, `try_image` takes the oldest queued image or returns
`None` if the queue is empty. This example keeps only the frame metadata
and the top eight bits of the center pixel.

```rust
use basler_framegrabber::{Board, Frame, Result};

pub fn sample_center(
    board: &Board,
    channel: u32,
) -> Result<Option<(Frame, u8)>> {
    let Some(image) = board.try_image(channel)? else {
        return Ok(None);
    };

    let width = image.width() as usize;
    let height = image.height() as usize;
    let center = (height / 2) * width + width / 2;

    // Take the high byte for all three formats.
    let bytes = image.format().bytes();
    let end = (center + 1) * bytes;
    let brightness = image.raw()[end - 1];
    let frame = image.frame();
    image.release()?;

    Ok(Some((frame, brightness)))
}
```

**Keep the borrow short.** The driver can reuse the buffer as soon as
`release()` succeeds. Dropping the image also returns it, but defers any
release error to the next receive or stop on that channel.

Mono8 uses one byte per pixel. Mono10 and Mono12 occupy the high bits of
little-endian 16-bit words. Here is how the crate represents a Mono12 pixel
with value `0xABC`.

| Operation | Result |
| --- | --- |
| Borrow with `image.raw()` | Bytes `[0xC0, 0xAB]` |
| Sample as above | Brightness `0xAB` |
| Copy with `image.copy_to(&mut dst)?` | Native `u16` value `0x0ABC` |

Use a destination of `frame.bytes` bytes to keep the full image after release.

<details>
<summary><strong>Check for gaps and compare channels</strong></summary>

- `frame.missing_before` counts skipped images since the previous delivery,
  including rejected transfers. `Board::lost` counts images discarded because
  all buffers were occupied. The counts overlap.
- Compare frame numbers across channels only when `frame.session` matches.
  `frame.ticks` marks the end of the transfer. Neither matching numbers
  nor transfer timestamps prove simultaneous exposure.

See [Frame and Image](src/stream.rs) for the full definitions.

</details>

## Build

Run the tests and open the API reference from the checkout without a board
or SDK.

```sh
cargo test --locked --workspace
cargo doc --locked --no-deps --open
```

The `sdk` feature enables hardware access. Without it, `Board::open`
returns an `OpenFailure` with `error` set to `Error::BuiltWithoutSdk`.

### Hardware support

- One imaWorx CXP-12 Quad running `Acq_QuadCXP12Area`
- Up to four CoaXPress cameras in Mono8, Mono10 or Mono12
- x86-64 Linux (GNU), Framegrabber SDK **5.11.10 or later** and the menable driver

Install the SDK with its headers, the menable driver, libclang and a C
compiler. The build generates bindings locally. Adjust the SDK path for
your installation.

```sh
export BASLER_FG_SDK_DIR=/opt/Basler/FramegrabberSDK5.11.10.81396
sdk_libs="$BASLER_FG_SDK_DIR/lib64:$BASLER_FG_SDK_DIR/bin/impl"
export LD_LIBRARY_PATH="$sdk_libs${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cargo build --locked --features sdk
```

If bindgen cannot find `stddef.h`, add its directory to
`BINDGEN_EXTRA_CLANG_ARGS` with `-I`.

### Cargo dependency

After setting up the SDK, add this to your application’s `Cargo.toml`.

```toml
[dependencies.basler-framegrabber]
git = "https://github.com/fhaefele/basler-framegrabber-rs"
rev = "e6ef83fe044ad3a411e4719b0400004a595a3e4e"
features = ["sdk"]
```

## Before opening the board

> [!WARNING]
> Opening the board stops generators and can briefly drive the front outputs
> high before grounding them. After a crash, generators and outputs can stay
> active. Keep triggers stopped until every channel has started.

Read the [process and driver constraints](src/lib.rs) before running
even the inspection example.

1. Give one helper process exclusive control. `Board::scan`, `Board::open`
   and `Board::open_parallel` share a limit of **one open per process**.
   Even a failed open requires a fresh process to retry. Check
   `OpenFailure::outputs` on failure and `Board::close` on shutdown.
2. With menable 5.6.0, keep the device open in a separate process without
   using it, from before the helper starts until about a second after it
   exits. This protects DMA memory if the helper dies during a transfer.
3. **Never set a finite `FG_TIMEOUT`.** Its expiry can hang the machine
   with that driver. The crate disables it. Use `Board::wait_image` for
   a deadline checked in software.

## Examples

The three hardware examples below require exclusive access to the board.

| Source | What it does |
| --- | --- |
| [inspect](examples/inspect.rs) | Read camera settings, ranges and counters. Opening the board changes its state. |
| [capture](examples/capture.rs) | Acquire from two cameras, deliberately overflow the buffers and restart acquisition. |
| [patterns](examples/patterns.rs) | Check pixel values and verify that a borrowed image stays unchanged. |

The [offline comparison](examples/compare.rs) plans paired attempts and checks
recorded measurements without opening a board. Run
`cargo run --locked --example compare -- plan 4` to see the order.

For a complete recording application, see
[cam-recorder](https://github.com/fhaefele/cam-recorder).

## License

Choose [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE) for this crate.
Basler licenses the SDK separately. Keep its headers and generated bindings local.

[ci]: https://github.com/fhaefele/basler-framegrabber-rs/actions/workflows/ci.yml
[ci-badge]: https://github.com/fhaefele/basler-framegrabber-rs/actions/workflows/ci.yml/badge.svg?branch=main
[rust-badge]: https://img.shields.io/badge/rust-1.100%2B-93450a
[license-badge]: https://img.shields.io/badge/license-MIT%20or%20Apache--2.0-blue
