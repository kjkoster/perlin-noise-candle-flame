# Candle

Candle flicker effect for the BBC micro:bit V1.5+, driven by Perlin noise and
the onboard LSM303AGR accelerometer. Motion quickens the flicker and brightens the flame.

The code is inspired by [Matt Parker](https://standupmaths.com/)'s, excellent video [This random noise won an Oscar](https://www.youtube.com/watch?v=JrLSfSh43oA). When I watched that video, I just had to make something with Perlin noise.

## Requirements

- Rust with the `thumbv6m-none-eabi` target
- `probe-rs` for flashing and RTT log output
- `flip-link` for stack-overflow detection
- Python 3 to generate the patterns

Install the Rust toolchain components:

```sh
rustup target add thumbv6m-none-eabi
cargo install flip-link probe-rs-tools
```

## Generating the pattern

The firmware reads brightness values from `src/pattern.rs`, which is generated offline and checked in. Regenerate it when you want a different pattern.

Perlin noise (production):

```sh
python3 -m venv venv
source venv/bin/activate
python gen_perlin_noise.py
```

Sawtooth (testing — four LEDs sweep through their brightness range in sequence, useful for verifying the PWM and brightness mapping before switching to Perlin noise. It is also much smaller, making for quick test cycles):

```sh
python3 gen_sawtooth.py
```

Both scripts overwrite `src/pattern.rs`.

## Building and flashing

```sh
cargo run --release
```

This builds, flashes via `probe-rs`, and streams RTT log output to the
terminal. The board must be connected over USB with a debug probe (or the
micro:bit's on-board CMSIS-DAP interface).

For a debug build with full logging:

```sh
cargo run
```

**NOTE:** When running development builds, the leds will flicker noticiably. The code is designed to run at the very edge of what the Micro:bit v1.5+ can do. Only release builds will give a smooth visual effect.