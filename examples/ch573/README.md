# CH573 examples

`no_std` example binaries for `ch5xx-hal` on CH573 (QingKe V3A).

Run commands **from this directory**; `.cargo/config.toml` selects the RISC-V
target, `build-std`, and the probe runner.

```console
cd examples/ch573
cargo build --release --bin bringup
cargo run --release --bin bringup --no-default-features
```

`cargo run` uses `probe-rs run --chip CH573` to flash, reset, and stream
`defmt` over RTT. With several WCH-Links attached, select yours with
`PROBE_RS_PROBE=<VID:PID:SERIAL>`.

## Binaries

| Binary | Description | Wiring |
| --- | --- | --- |
| `bringup` | Reset cause, `CLK_CFG` readback, measured vs nominal `Fsys`, 1 s delay against the RTC, down-counter proof, PLL 60 MHz switch | none |
| `gpio_selftest` | Port register readback, internal pull-up/pull-down, KEY button state | none |
| `pwm_selftest` | PWM4-PWM11 register readback for all eight cycles and the four stagger pairs | none |
| `rtc_calendar` | Calendar write/read, alarm and interval flags | none |
| `adc_temp` | Internal temperature channel | none |
| `watchdog` | Overflow reset and the overflow flag | none |
| `timer_counter` | TMR0-TMR3 counting against the RTC, `CYCLE_END` | none |
| `uart_loopback` | UART1 at three bit rates plus a `split()` stream | PA8 to PA9 |
| `spi_loopback` | SPI0 in both clock modes, two bit rates, in-place transfer | PA14 to PA15 |
| `pwm_measure` | PWM5 period and duty sampled back through a GPIO input | PA13 to PA15 |
| `embassy_time` | Embassy timebase on the V3A SysTick or on TMR0 | see below |

`embassy_time` needs a time driver feature; the crate defaults to
`time-driver-systick`:

```console
cargo run --release --bin embassy_time
cargo run --release --bin embassy_time --no-default-features --features time-driver-tmr0
```

The other binaries run with `--no-default-features` so `Delay` uses the raw
down-counter; with a time driver they would run through the driver instead.

CH573 notes: no I2C block; PWM has one pin per channel and no `PIN_PWMX`
remap; the external reset pin (PB23) is also PWM11; PB22 is the boot pin and
PB4 is the KEY button on the evaluation board.
