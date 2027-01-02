//! Draw on a 128×64 SSD1306 at 0x3C using PA12 (SCL) and PA13 (SDA).

#![no_std]
#![no_main]

use core::convert::Infallible;

use ch5xx_hal as hal;
use ch5xx_hal::soft_i2c::{Config, Error, SoftI2c};
use defmt_rtt as _;
use embedded_graphics::geometry::Angle;
use embedded_graphics::mono_font::ascii::FONT_6X10;
use embedded_graphics::mono_font::MonoTextStyle;
use embedded_graphics::pixelcolor::BinaryColor;
use embedded_graphics::prelude::*;
use embedded_graphics::primitives::{Arc, Circle, PrimitiveStyle, Rectangle};
use embedded_graphics::text::Text;
use hal::delay::Delay;
use hal::rcc::Config as ClockConfig;
use panic_halt as _;
use qingke_rt::entry;

/// 7-bit address the scan found.
const ADDRESS: u8 = 0x3c;
const WIDTH: i32 = 128;
const HEIGHT: i32 = 64;

/// Commands, with the leading `0x00` that marks the rest of the write as
/// commands. The charge pump has to be on or the panel stays dark.
const INIT: &[u8] = &[
    0x00, 0xAE, // display off
    0xD5, 0x80, // clock divide
    0xA8, 0x3F, // multiplex ratio, 64 rows
    0xD3, 0x00, // display offset
    0x40, // start line 0
    0x8D, 0x14, // charge pump on
    0x20, 0x00, // horizontal addressing
    0xA1, // segment remap
    0xC8, // scan from COM63
    0xDA, 0x12, // COM pins
    0x81, 0xCF, // contrast
    0xD9, 0xF1, // pre-charge
    0xDB, 0x40, // VCOMH
    0xA4, // use the frame buffer
    0xA6, // normal, not inverted
    0xAF, // display on
];

/// Column and page window covering the whole panel. Sent before every frame so
/// a short write cannot leave the pointer mid-page.
const WINDOW: &[u8] = &[0x00, 0x21, 0x00, 0x7F, 0x22, 0x00, 0x07];

/// One byte per eight vertical pixels, 128 columns by 8 pages.
static mut FRAME: [u8; (WIDTH as usize) * (HEIGHT as usize) / 8] = [0; (WIDTH as usize) * (HEIGHT as usize) / 8];

fn error_code(error: Error) -> u8 {
    match error {
        Error::Bus => 1,
        Error::ArbitrationLoss => 2,
        Error::NoAcknowledge(_) => 3,
        Error::Overrun => 4,
        Error::Timeout => 5,
        Error::Address | Error::ZeroLength => 6,
        _ => 0,
    }
}

#[entry]
fn main() -> ! {
    // The 6.4 MHz reset default makes every bit-bang GPIO switch crawl; the
    // panel wants a faster bus anyway, so run the PLL at 60 MHz.
    let p = hal::init(hal::Config {
        rcc: ClockConfig::PLL_60MHZ,
        ..Default::default()
    });
    let mut bus = SoftI2c::new(
        p.PA12,
        p.PA13,
        Config {
            frequency: 400_000,
            // The bench wiring has no external pull-ups; real buses should
            // use `Pull::None` with 4.7 kOhm resistors instead.
            pull: hal::gpio::Pull::Up,
            ..Default::default()
        },
    );
    let frame = unsafe { &mut *core::ptr::addr_of_mut!(FRAME) };
    let mut screen = Screen { frame };
    let mut delay = Delay;

    if let Err(error) = bus.blocking_write(ADDRESS, INIT) {
        defmt::error!("oled init failed: {}", error_code(error));
        halt();
    }
    defmt::info!("oled initialised, drawing at 400 kHz");

    defmt::info!(
        "sysclk nominal {} measured {}, half {} us",
        hal::rcc::clocks().sysclk.0,
        hal::delay::measured_sysclk().0,
        bus.half_period_us()
    );
    let start = embassy_time::Instant::now();
    for _ in 0..10 {
        let _ = bus.blocking_write(ADDRESS, WINDOW);
    }
    let per_window_us = start.elapsed().as_micros() / 10;
    defmt::info!(
        "window write {} us ({} bits, expect ~{} us)",
        per_window_us,
        110,
        110 * 5 / 2
    );

    let mut blink = false;
    loop {
        let start = embassy_time::Instant::now();
        screen.draw(&mut bus, blink);
        let frame_us = start.elapsed().as_micros();
        defmt::info!("frame {} us ({} fps)", frame_us, 1_000_000 / frame_us.max(1));
        blink = !blink;
        delay.delay_ms(if blink { 200 } else { 2_000 });
    }
}

fn halt() -> ! {
    loop {
        unsafe { core::arch::asm!("wfi") };
    }
}

struct Screen {
    frame: &'static mut [u8],
}

impl Screen {
    /// Smiley on the left, title on the right. `blink` closes the eyes into
    /// lines for one frame every few seconds.
    fn draw(&mut self, bus: &mut SoftI2c, blink: bool) {
        self.frame.fill(0);
        let on = PrimitiveStyle::with_fill(BinaryColor::On);
        let stroke = PrimitiveStyle::with_stroke(BinaryColor::On, 2);

        // Head outline and eyes. The head circle spans x 6..46, y 12..52.
        let _ = Circle::new(Point::new(6, 12), 40).into_styled(stroke).draw(self);
        if blink {
            let _ = Rectangle::new(Point::new(14, 25), Size::new(10, 2))
                .into_styled(on)
                .draw(self);
            let _ = Rectangle::new(Point::new(30, 25), Size::new(10, 2))
                .into_styled(on)
                .draw(self);
        } else {
            let _ = Circle::new(Point::new(14, 22), 8).into_styled(on).draw(self);
            let _ = Circle::new(Point::new(30, 22), 8).into_styled(on).draw(self);
        }

        // Smile: the bottom arc of a smaller circle around the head centre.
        let _ = Arc::with_center(
            Point::new(26, 32),
            30,
            Angle::from_degrees(30.0),
            Angle::from_degrees(120.0),
        )
        .into_styled(PrimitiveStyle::with_stroke(BinaryColor::On, 3))
        .draw(self);

        let note = MonoTextStyle::new(&FONT_6X10, BinaryColor::On);
        let _ = Text::new("CH592", Point::new(60, 28), note).draw(self);
        let _ = Text::new("soft I2C", Point::new(60, 44), note).draw(self);

        self.flush(bus);
    }

    /// Push the frame buffer to the panel: window once, then one page per
    /// transaction with the data control byte in front.
    fn flush(&self, bus: &mut SoftI2c) {
        if let Err(error) = bus.blocking_write(ADDRESS, WINDOW) {
            defmt::error!("oled window failed: {}", error_code(error));
            halt();
        }
        let mut page = [0u8; WIDTH as usize + 1];
        page[0] = 0x40;
        for band in 0..HEIGHT as usize / 8 {
            let start = band * WIDTH as usize;
            page[1..].copy_from_slice(&self.frame[start..start + WIDTH as usize]);
            if let Err(error) = bus.blocking_write(ADDRESS, &page) {
                defmt::error!("oled page {} failed: {}", band, error_code(error));
                halt();
            }
        }
    }
}

impl DrawTarget for Screen {
    type Color = BinaryColor;
    type Error = Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Self::Color>>,
    {
        for Pixel(point, color) in pixels {
            if point.x < 0 || point.y < 0 || point.x >= WIDTH || point.y >= HEIGHT {
                continue;
            }
            let x = point.x as usize;
            let y = point.y as usize;
            let index = x + (y / 8) * WIDTH as usize;
            let mask = 1u8 << (y % 8);
            if color.is_on() {
                self.frame[index] |= mask;
            } else {
                self.frame[index] &= !mask;
            }
        }
        Ok(())
    }
}

impl OriginDimensions for Screen {
    fn size(&self) -> Size {
        Size::new(WIDTH as u32, HEIGHT as u32)
    }
}
