//! CDC ACM echo on PB11 (D+) and PB10 (D−). Supports PING and PATTERN requests.

#![no_std]
#![no_main]

use core::mem::MaybeUninit;

use ch5xx_hal as hal;
use defmt_rtt as _;
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::driver::EndpointError;
use embassy_usb::{Builder, UsbDevice};
use hal::peripherals::USB;
use hal::rcc::Config as ClockConfig;
use hal::usb::{Driver, InterruptHandler};
use panic_halt as _;
use qingke_rt::entry;

hal::bind_interrupts!(struct Irqs {
    USB => InterruptHandler<USB>;
});

const BULK_SIZE: usize = 64;
type CdcDriver = Driver<'static, USB>;

#[embassy_executor::task]
async fn usb_task(mut device: UsbDevice<'static, CdcDriver>) -> ! {
    device.run().await
}

#[entry]
fn main() -> ! {
    let p = hal::init(hal::Config {
        rcc: ClockConfig::PLL_60MHZ,
    });

    // Registers survive a chip reset, so the last run's D+ pull-up is still on
    // and the host would not re-enumerate. Drop it; the driver reconnects below.
    hal::pac::SYS.pin_analog_ie().modify(|w| {
        w.set_pin_usb_ie(false);
        w.set_pin_usb_dp_pu(false);
    });
    // Hold the bus detached long enough for the host to notice.
    hal::delay::Delay.delay_ms(100);

    // EP0, notification IN, bulk IN and bulk OUT. The linker places this
    // NOLOAD section in the last 16 KiB of SRAM, so initialize it on each boot.
    const EP_MEM: usize = hal::usb::buffer_size(&[8, BULK_SIZE as u16], 1);
    #[link_section = ".dma_buffer"]
    static mut ENDPOINT_MEMORY: MaybeUninit<[u8; EP_MEM]> = MaybeUninit::uninit();
    // SAFETY: main runs once and gives the driver sole access to this storage.
    let storage = unsafe { &mut *core::ptr::addr_of_mut!(ENDPOINT_MEMORY) };
    let driver = Driver::new(p.USB, Irqs, storage.write([0; EP_MEM])).unwrap();
    defmt::info!("usb cdc echo ready");

    let mut config = embassy_usb::Config::new(0x1a86, 0x55f1);
    config.manufacturer = Some("ch5xx-hal");
    config.product = Some("CH573 CDC echo");
    config.serial_number = Some("0001");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    // The device task outlives this stack frame, so the descriptor buffers and
    // the class state are static, like the executor below.
    static mut CONFIG_DESCRIPTOR: [u8; 256] = [0; 256];
    static mut BOS_DESCRIPTOR: [u8; 256] = [0; 256];
    static mut MSOS_DESCRIPTOR: [u8; 0] = [];
    static mut CONTROL_BUF: [u8; 64] = [0; 64];
    static mut STATE: Option<State<'static>> = None;

    let config_descriptor = unsafe { &mut *core::ptr::addr_of_mut!(CONFIG_DESCRIPTOR) };
    let bos_descriptor = unsafe { &mut *core::ptr::addr_of_mut!(BOS_DESCRIPTOR) };
    let msos_descriptor = unsafe { &mut *core::ptr::addr_of_mut!(MSOS_DESCRIPTOR) };
    let control_buf = unsafe { &mut *core::ptr::addr_of_mut!(CONTROL_BUF) };
    let state = unsafe { &mut *core::ptr::addr_of_mut!(STATE) }.insert(State::new());
    let mut builder = Builder::new(
        driver,
        config,
        config_descriptor,
        bos_descriptor,
        msos_descriptor,
        control_buf,
    );

    let class = CdcAcmClass::new(&mut builder, state, BULK_SIZE as u16);
    let usb = builder.build();

    // `Executor::new` is not `const`, so it must be built at runtime. This
    // function never returns, so the storage lives for the rest of the program.
    static mut EXECUTOR: Option<embassy_executor::Executor> = None;
    #[allow(static_mut_refs)]
    let executor = unsafe {
        let slot = &mut *core::ptr::addr_of_mut!(EXECUTOR);
        slot.insert(embassy_executor::Executor::new())
    };

    executor.run(move |spawner| {
        spawner.spawn(usb_task(usb).unwrap());
        spawner.spawn(echo(class).unwrap());
    })
}

#[embassy_executor::task]
async fn echo(mut class: CdcAcmClass<'static, CdcDriver>) -> ! {
    loop {
        class.wait_connection().await;
        defmt::info!("cdc connected");
        let _ = echo_packets(&mut class).await;
        defmt::info!("cdc disconnected");
    }
}

async fn echo_packets(class: &mut CdcAcmClass<'static, CdcDriver>) -> Result<(), EndpointError> {
    let mut buf = [0u8; BULK_SIZE];
    loop {
        let n = class.read_packet(&mut buf).await?;
        let packet = &buf[..n];
        let response_len = if n == 0 {
            continue;
        } else if let Some(len) = pattern_length(packet) {
            write_pattern(class, len).await?;
            len
        } else {
            let reply = if packet == b"PING" { b"PONG" } else { packet };
            class.write_packet(reply).await?;
            reply.len()
        };

        // A short packet ends a CDC transfer. A full final packet needs a ZLP.
        if response_len != 0 && response_len % BULK_SIZE == 0 {
            class.write_packet(&[]).await?;
        }
    }
}

/// `PATTERN <decimal length>`, bounded so a typo cannot run forever.
fn pattern_length(packet: &[u8]) -> Option<usize> {
    let digits = packet.strip_prefix(b"PATTERN ")?;
    if digits.is_empty() || !digits.iter().all(u8::is_ascii_digit) {
        return None;
    }
    let mut len = 0usize;
    for digit in digits {
        len = len.checked_mul(10)?.checked_add((digit - b'0') as usize)?;
    }
    (len <= 65_536).then_some(len)
}

async fn write_pattern(class: &mut CdcAcmClass<'static, CdcDriver>, len: usize) -> Result<(), EndpointError> {
    let mut offset = 0;
    let mut packet = [0u8; BULK_SIZE];
    while offset < len {
        let count = (len - offset).min(packet.len());
        for (index, byte) in packet[..count].iter_mut().enumerate() {
            *byte = (offset + index) as u8;
        }
        class.write_packet(&packet[..count]).await?;
        offset += count;
    }
    Ok(())
}
