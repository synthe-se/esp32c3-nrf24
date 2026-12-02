//! Sends a counter to `E7 E7 E7 E7 E7` on channel 76 (2476 MHz), 8-byte payloads, and prints on
//! USB the first two payload bytes of every frame heard to `C2 C2 C2 C2 C2` on that channel.
//!
//! Its peer is any nRF24L01+ set to 1 Mbit/s, CRC 2 bytes, auto acknowledgement off, a static
//! payload of 8: listening on pipe 0 at `E7E7E7E7E7`, it receives the counter; sending to
//! `C2C2C2C2C2`, it is heard here.
//!
//! `cargo run --release --example ping`, then read the port (one line per frame heard).

#![no_std]
#![no_main]
// Embassy's main task is made by its macro: one core, one executor, the task never moves.
#![allow(
    clippy::future_not_send,
    clippy::used_underscore_binding,
    reason = "one core, one executor"
)]

use core::cell::{Cell, RefCell};

use critical_section::Mutex;
use embassy_time::{Duration, Timer};
use embedded_io_async::Write as _;
use esp_hal::clock::CpuClock;
use esp_hal::timer::timg::TimerGroup;
use esp_hal::usb::usb_serial_jtag::UsbSerialJtag;
use esp_radio::ble::controller::BleConnector;
use esp32c3_nrf24::air::sync_for_payload;
use esp32c3_nrf24::{Capture, Config, MAX_PAYLOAD, Micros, Next};

#[panic_handler]
#[expect(
    clippy::missing_const_for_fn,
    reason = "a panic handler is called, never evaluated"
)]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}

esp_bootloader_esp_idf::esp_app_desc!();

const CHANNEL: u8 = 76;
const TO_PEER: [u8; 5] = [0xE7; 5];
const FROM_PEER: [u8; 5] = [0xC2; 5];

/// The count sent (no atomic read-modify-write on this core: a critical section).
static COUNTER: Mutex<Cell<u32>> = Mutex::new(Cell::new(0));
/// The last capture, for the main loop to print.
static HEARD: Mutex<RefCell<Option<Capture>>> = Mutex::new(RefCell::new(None));

/// A window's end, in the radio's interrupt: keep what was heard, send the next count.
fn step(heard: Option<Capture>, _now: Micros) -> Next {
    let count = critical_section::with(|cs| {
        if heard.is_some() {
            *HEARD.borrow_ref_mut(cs) = heard;
        }
        let count = COUNTER.borrow(cs);
        count.set(count.get().wrapping_add(1));
        count.get()
    });
    let mut payload = [0_u8; MAX_PAYLOAD];
    payload[..4].copy_from_slice(&count.to_be_bytes());
    Next::new(Some(payload), CHANNEL, sync_for_payload(FROM_PEER))
}

fn hex(byte: u8) -> [u8; 2] {
    const DIGITS: &[u8; 16] = b"0123456789abcdef";
    [
        DIGITS[usize::from(byte >> 4)],
        DIGITS[usize::from(byte & 15)],
    ]
}

#[esp_rtos::main]
async fn main(_spawner: embassy_executor::Spawner) -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 64 * 1024);
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);
    let mut usb = UsbSerialJtag::new(peripherals.USB_DEVICE).into_async();

    let channels = [CHANNEL];
    let mut config = Config::new(TO_PEER, &channels);
    config.sync = sync_for_payload(FROM_PEER);
    let mut ble = BleConnector::new(peripherals.BT, esp_radio::ble::Config::default())
        .expect("the Bluetooth controller");
    // SAFETY: an ESP32-C3, `ble` its controller's HCI just made, used for nothing else.
    #[expect(unsafe_code, reason = "start's contract, kept above")]
    let started = unsafe { esp32c3_nrf24::start(&mut ble, &config, step) };
    if started.is_err() {
        let _ = usb.write_all(b"the radio did not start\r\n").await;
    }

    loop {
        if let Some(capture) = critical_section::with(|cs| HEARD.borrow_ref_mut(cs).take()) {
            let [a, b] = capture.bytes;
            let mut line = *b"heard xx xx\r\n";
            line[6..8].copy_from_slice(&hex(a));
            line[9..11].copy_from_slice(&hex(b));
            let _ = usb.write_all(&line).await;
        }
        Timer::after(Duration::from_millis(5)).await;
    }
}
