---
created_at: "2027-01-01T02:35:59+08:00"
updated_at: "2027-01-02T01:39:02+08:00"
---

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
| `bringup` | Reset cause, clock settings, delay in timer ticks, estimated RTC rate, PLL 60 MHz switch | none |
| `gpio_selftest` | Port register readback, internal pull-up/pull-down, KEY button state | none |
| `pwm_selftest` | PWM4 and PWM6 register readback, all eight cycles and four stagger pairs | none |
| `rtc_calendar` | Calendar write/read, alarm and interval flags | none |
| `adc_temp` | Internal temperature channel | none |
| `watchdog` | Overflow reset and the overflow flag | none |
| `timer_counter` | TMR0-TMR3 tick counts against SysTick, `CYCLE_END` | none |
| `uart_loopback` | UART1 at three bit rates plus a `split()` stream | PA8 to PA9 |
| `spi_loopback` | SPI0 in both clock modes, two bit rates, in-place transfer | PA14 to PA15 |
| `pwm_measure` | PWM5 period and duty sampled back through a GPIO input | PA13 to PA15 |
| `embassy_time` | Embassy timebase on the V3A SysTick or on TMR0 | see below |
| `usb_cdc_echo` | CDC ACM echo with `PING`/`PATTERN` commands (USB device) | USB-C connector |

`embassy_time` and `usb_cdc_echo` need a time driver feature; the crate defaults to
`time-driver-systick`:

```console
cargo run --release --bin embassy_time
cargo run --release --bin embassy_time --no-default-features --features time-driver-tmr0
```

Use `--no-default-features` for the other examples to keep SysTick available
for `Delay` and enable the PLL check in `bringup`. Build `embassy_time` on
its own when selecting a TMR because `timer_counter` needs all four timers.

## USB CDC

Connect the USB-C data port on PB11 (D+) and PB10 (D−). The example runs the
system PLL at 60 MHz and uses the 48 MHz USB clock. Wait for the host to
enumerate the device. Send `PING` in one packet for `PONG`, or `PATTERN 16`
for the bytes 0x00 through 0x0f. Other packets echo unchanged. Try `PATTERN 64`
and `PATTERN 128` to check that each reply arrives without a second request.
The device sends a zero-length packet after a full final 64-byte packet.

## Clocks

Clock changes run from SRAM while flash timing is updated. The HAL enables
`qingke-rt/highcode` automatically with `ch573` and `rt`. Custom runtimes must
copy `.highcode` into executable SRAM before calling `init`.

The RTC advances one calendar second every 32,768 ticks. The default LSI can
run at 20–48 kHz before calibration. `measured_sysclk()` scales the measured
SysTick/RTC ratio by 32,768 and leaves the LSI trim unchanged. `bringup`
checks delay cycles with a separate timer and estimates the RTC rate from
nominal `Fsys`. Absolute accuracy requires an external reference.

## Pin limits

- With RTT, use SPI0 on PA13/PA14/PA15. Two-wire debug reserves PB14 (TIO)
  and PB15 (TCK) exclusively until disabled in ISP. Unplugging the probe
  does not free these pins for GPIO or SPI0 remap 1 on PB13/PB14/PB15.
- CH573Q (QFN32) exposes PB0/PWM6 and PB6/PWM8. CH573F (QFN28) has neither
  pad. `pwm_selftest` verifies PWM6 registers only. Use `pwm_measure` to
  check the PWM5 waveform on PA13.
- Remove loopback jumpers for the GPIO and PWM register checks. Power-cycle
  between SPI and PWM tests if SPI0 still owns PA13 after a debugger reset.

## DMA window (CH573 only)

The CH573/CH571 DMA engines keep only the low 14 bits of a buffer address, so
they reach only the last 16 KiB of SRAM (`0x2000_4000..0x2000_8000`, end
exclusive). See the CH573 datasheet, section 17.3 and the V1.10 revision notes.
The CDC example supplies the USB driver with a buffer in `.dma_buffer`.
The example's `build.rs` reserves the top 1 KiB of SRAM for that section,
moves `_stack_start` below it, and checks the bounds at link time.

Copy the linker fragment from `build.rs` when using DMA. Both USB constructors
return `Error::InvalidMemory` if any part of the buffer lies outside the window.
Timer, SPI and ADC descriptors also check their exclusive end address, which
must be below `0x2000_8000`. The section is `NOLOAD`, so initialize storage
on every boot before taking the buffer.

```rust
use ch5xx_hal::dma::StaticSampleBuffer;
use core::mem::MaybeUninit;

#[link_section = ".dma_buffer"]
static mut SAMPLES: MaybeUninit<StaticSampleBuffer<256>> = MaybeUninit::uninit();

// SAFETY: run once at startup before sharing the buffer or starting DMA.
let storage = unsafe { &mut *core::ptr::addr_of_mut!(SAMPLES) };
let samples = storage.write(StaticSampleBuffer::new([0; 256])).take().unwrap();
```
