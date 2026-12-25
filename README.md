# basler-framegrabber

A Rust library for recording with several cameras on one Basler imaWorx CXP-12 Quad frame grabber. It wraps the parts of the vendor's Framegrabber SDK that this needs: finding the cameras, changing settings, generating triggers, reading fault counters and copying images out of DMA memory.

Every write is read back, and errors name the operation, the channel and the vendor's code.

## Supported hardware

- One imaWorx CXP-12 Quad per computer, with the applet `Acq_QuadCXP12Area`
- Up to four CoaXPress cameras in `Mono8`, `Mono10` or `Mono12`, tested with two
- Linux on x86-64 with Framegrabber SDK 5.11 and its driver

Other boards, applets and SDK versions are refused when the board is opened.

## Build

The library builds and its tests run without the SDK and without a board. A simulated driver replaces the vendor's library in the tests. Outside the tests, `Board::open` then returns `Error::BuiltWithoutSdk`.

```sh
cargo test --workspace
```

The feature `sdk` links the real library. It needs the installed SDK, `libclang` and a C compiler. The declarations are generated from the installed headers during the build.

```sh
export BASLER_FG_SDK_DIR=/opt/Basler/FramegrabberSDK5.11.5.78961
export LD_LIBRARY_PATH=$BASLER_FG_SDK_DIR/lib64:$BASLER_FG_SDK_DIR/bin/impl
cargo build --features sdk
```

If the build cannot find `stddef.h`, pass its directory in `BINDGEN_EXTRA_CLANG_ARGS`.

## Examples

Both need the board to themselves.

`inspect` prints settings, their ranges and all counters, and changes nothing.

```sh
cargo run --features sdk --example inspect
```

`capture` records 120 frames at 60 Hz from two cameras with the internal generator. It overwrites trigger settings and sets both front outputs to ground. The cameras must already use `TriggerSource` = `CxpTrigger0` and `TriggerSelector` = `FrameStart`. With `STALL_TEST=1` it then overflows the buffers of one camera on purpose.

```sh
cargo run --features sdk --example capture -- SERIAL_1 SERIAL_2
```

## License

This library is available under the [MIT](LICENSE-MIT) or [Apache 2.0](LICENSE-APACHE) license, at your option.

The Framegrabber SDK is not part of this repository. It belongs to Basler and has its own license, which you accept when you install it. Do not publish its headers or the declarations generated from them.
