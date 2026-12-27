# CH582 clock ladder

`no_std` runtime clock-scaling example for `ch5xx-hal` on CH582 (QingKe V4A).

This example lives in its own package without an Embassy time driver because it
changes Fsys at runtime: `rcc::set_config()` requires active timers to be
stopped, and the TMR3 time driver assumes the startup clock.

Run commands **from this directory**; `.cargo/config.toml` selects the RISC-V
target, `build-std`, and the probe runner.

```console
cd examples/ch582-clock-ladder
cargo build --release --bin clock_ladder
cargo run --release --bin clock_ladder
```

`cargo run` uses `probe-rs run --chip CH582` to flash, reset, and stream
`defmt` over RTT. With several WCH-Links attached, select yours with
`PROBE_RS_PROBE=<VID:PID:SERIAL>`.

## Binaries

| Binary | Description |
| --- | --- |
| `clock_ladder` | Walk the CH58x clock tree at runtime and check each step against SysTick |
