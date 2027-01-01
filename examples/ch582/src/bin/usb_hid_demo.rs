//! CH582 composite USB keyboard and mouse example using the `USB` peripheral.
//!
//! Connect the host to the board's USB controller pins, not the debug probe.
//! The driver is experimental; EP0 DMA can race a new SETUP packet.
//!
//! The device repeatedly clicks the left mouse button under the pointer and
//! types "wch" into the focused host window, so it can disrupt an active
//! desktop session while testing.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use ch5xx_hal::peripherals::USB;
use ch5xx_hal::usb::{Driver, InterruptHandler};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_time::Timer;
use embassy_usb::class::hid::{Config, HidBootProtocol, HidSubclass, HidWriter, State};
use embassy_usb::driver::EndpointError;
use panic_halt as _;

hal::bind_interrupts!(struct Irqs {
    USB => InterruptHandler<USB>;
});

// The input report follows the boot keyboard layout: a modifier byte,
// a reserved byte and six keycodes.
// The interface uses report protocol only.
const KEYBOARD_DESCRIPTOR: &[u8] = &[
    0x05, 0x01, // Generic Desktop
    0x09, 0x06, // Keyboard
    0xa1, 0x01, // Application
    0x05, 0x07, // Keyboard/Keypad
    0x19, 0xe0, 0x29, 0xe7, // Modifier usages
    0x15, 0x00, 0x25, 0x01, // Logical range 0..1
    0x75, 0x01, 0x95, 0x08, // Eight one-bit modifier fields
    0x81, 0x02, // Data, variable, absolute
    0x75, 0x08, 0x95, 0x01, // One reserved byte
    0x81, 0x01, // Constant
    0x19, 0x00, 0x29, 0x65, // Key usages
    0x15, 0x00, 0x25, 0x65, // Logical range 0..101
    0x75, 0x08, 0x95, 0x06, // Six one-byte keycodes
    0x81, 0x00, // Data, array, absolute
    0xc0, // End application
];

// Three buttons and two relative axes.
const MOUSE_DESCRIPTOR: &[u8] = &[
    0x05, 0x01, // Generic Desktop
    0x09, 0x02, // Mouse
    0xa1, 0x01, // Application
    0x09, 0x01, // Pointer
    0xa1, 0x00, // Physical
    0x05, 0x09, // Buttons
    0x19, 0x01, 0x29, 0x03, // Button usages
    0x15, 0x00, 0x25, 0x01, // Logical range 0..1
    0x75, 0x01, 0x95, 0x03, // Three one-bit buttons
    0x81, 0x02, // Data, variable, absolute
    0x75, 0x05, 0x95, 0x01, // Five padding bits
    0x81, 0x01, // Constant
    0x05, 0x01, // Generic Desktop
    0x09, 0x30, 0x09, 0x31, // X, Y
    0x15, 0x81, 0x25, 0x7f, // Logical range -127..127
    0x75, 0x08, 0x95, 0x02, // Two eight-bit axes
    0x81, 0x06, // Data, variable, relative
    0xc0, 0xc0, // End physical and application
];

// The keycodes for 'w', 'c' and 'h'.
const KEYCODES_WCH: [u8; 3] = [0x1a, 0x06, 0x0b];

type UsbDriver<'d> = Driver<'d, USB>;
type Keyboard<'d> = HidWriter<'d, UsbDriver<'d>, 8>;
type Mouse<'d> = HidWriter<'d, UsbDriver<'d>, 3>;

fn hid_config(report_descriptor: &[u8], max_packet_size: u16) -> Config<'_> {
    Config {
        report_descriptor,
        request_handler: None,
        poll_ms: 10,
        max_packet_size,
        hid_subclass: HidSubclass::No,
        hid_boot_protocol: HidBootProtocol::None,
    }
}

/// Send a left click, then type "wch".
async fn click_and_type(mouse: &mut Mouse<'_>, keyboard: &mut Keyboard<'_>) -> Result<(), EndpointError> {
    Timer::after_millis(1_000).await;
    mouse.write(&[1, 0, 0]).await?;
    Timer::after_millis(100).await;
    mouse.write(&[0; 3]).await?;

    Timer::after_millis(1_200).await;
    for key in KEYCODES_WCH {
        keyboard.write(&[0, 0, key, 0, 0, 0, 0, 0]).await?;
        Timer::after_millis(100).await;
        keyboard.write(&[0; 8]).await?;
        Timer::after_millis(200).await;
    }

    Ok(())
}

async fn demo(mut mouse: Mouse<'_>, mut keyboard: Keyboard<'_>) -> ! {
    loop {
        mouse.ready().await;
        keyboard.ready().await;
        // Stop the sequence if a write finds a disabled endpoint.
        // Start again at the click when both report endpoints are enabled.
        let _ = click_and_type(&mut mouse, &mut keyboard).await;
    }
}

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(_spawner: Spawner) {
    let p = hal::init(hal::Config {
        rcc: hal::rcc::Config::PLL_48MHZ,
    });
    // EP0 (64 B) + keyboard IN (8 B) + mouse IN (3 B -> 4 B aligned).
    const EP_MEM: usize = hal::usb::buffer_size(&[8, 3], 0);
    static ENDPOINT_MEMORY: hal::dma::StaticByteBuffer<EP_MEM> = hal::dma::StaticByteBuffer::new([0; EP_MEM]);
    let driver = Driver::new(p.USB, Irqs, ENDPOINT_MEMORY.take().unwrap()).unwrap();
    let mut config = embassy_usb::Config::new(0xc0de, 0xca58);
    // Both HID interfaces declare their own class; neither needs an IAD.
    config.device_class = 0;
    config.device_sub_class = 0;
    config.device_protocol = 0;
    config.composite_with_iads = false;
    config.manufacturer = Some("ch5xx-hal");
    config.product = Some("CH582 keyboard and mouse demo");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    let mut config_descriptor = [0; 128];
    let mut bos_descriptor = [0; 64];
    let mut control_buffer = [0; 64];
    let mut keyboard_state = State::new();
    let mut mouse_state = State::new();
    let mut builder = embassy_usb::Builder::new(
        driver,
        config,
        &mut config_descriptor,
        &mut bos_descriptor,
        &mut [],
        &mut control_buffer,
    );
    let keyboard = Keyboard::new(&mut builder, &mut keyboard_state, hid_config(KEYBOARD_DESCRIPTOR, 8));
    let mouse = Mouse::new(&mut builder, &mut mouse_state, hid_config(MOUSE_DESCRIPTOR, 3));
    let mut usb = builder.build();

    join(usb.run(), demo(mouse, keyboard)).await;
}
