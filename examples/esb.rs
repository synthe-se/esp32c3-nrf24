//! An Enhanced `ShockBurst` node for the bench, set at build time, that accounts for every
//! packet so that its peer's view can be checked against its own.
//!
//! - `ESB_ROLE`: `tx` (default) sends `ESB_COUNT` packets (1000) one at a time, each numbered in
//!   its first four bytes (big-endian), and waits for each to be acknowledged or to run out of
//!   retries; `rx` receives, acknowledges, and keeps which numbers came (as the bench's
//!   `nrf24-pi tx --inc` numbers them);
//! - `ESB_ADDR` (hex, 3 to 5 bytes, on-air order, default `123456785a`), `ESB_CH` (76),
//!   `ESB_HOP` (a channel to move to right after start), `ESB_RATE` (`1` or `2`), `ESB_CRC`
//!   (`0`, `1`, `2`); `ESB_PIPES` (hex: the last address byte of pipes 1 to 5), the receiver
//!   counting what came on each;
//! - `ESB_SB=1` plain `ShockBurst`; `ESB_AA=0` no acknowledgements; `ESB_LEN=n` static payloads
//!   of `n` bytes (dynamic otherwise, of `ESB_SIZE` bytes, 8 by default); `ESB_NOACK=1` sends
//!   without asking acknowledgements; `ESB_ACKPAY=hex` the receiver's acknowledgement payload,
//!   one waiting per pipe up to three (its first byte the pipe's number, its second the
//!   packets heard, modulo 256), or the transmitter's expected one (its length, and the first
//!   byte it counts);
//!   `ESB_RETRIES`, `ESB_ARD` (µs); `ESB_GAP` (µs between packets, default 0);
//! - `ESB_STOP=s`: after `s` seconds, stops the radio and advertises as `nrf24-stop` over
//!   Bluetooth, to show the controller given back.
//!
//! It prints a line a second, and once the transmitter is done (or the receiver has heard
//! nothing for two seconds) a summary and, as hex bitmaps (bit `n % 8` of byte `n / 8`), which
//! numbers were acknowledged (`tx`) or received (`rx`).
//!
//! Its peer: the bench's `nrf24-pi` (`bench/`), or any nRF24L01+ set alike.

#![no_std]
#![no_main]
#![allow(
    clippy::future_not_send,
    clippy::used_underscore_binding,
    clippy::cast_possible_truncation,
    reason = "one core, one executor (its spawner unused); numbers from the build's settings, \
              checked by hand"
)]

use core::fmt::Write as _;

use embassy_time::{Duration, Instant, Timer};
use embedded_io_async::Write as _;
use esp_hal::clock::CpuClock;
use esp_hal::timer::timg::TimerGroup;
use esp_hal::usb::usb_serial_jtag::UsbSerialJtag;
use esp_radio::ble::controller::BleConnector;
use esp32c3_nrf24::air::{Crc, Rate};
use esp32c3_nrf24::esb::{self, Role, Settings, Status};

#[panic_handler]
#[expect(
    clippy::missing_const_for_fn,
    reason = "a panic handler is called, never evaluated"
)]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}

esp_bootloader_esp_idf::esp_app_desc!();

const fn digit(c: u8) -> u8 {
    match c {
        b'0'..=b'9' => c - b'0',
        b'a'..=b'f' => c - b'a' + 10,
        b'A'..=b'F' => c - b'A' + 10,
        _ => panic!("not hex"),
    }
}

/// Up to 32 bytes of hex, and how many.
const fn unhex(text: &str) -> ([u8; 32], usize) {
    let text = text.as_bytes();
    let mut out = [0_u8; 32];
    let mut at = 0;
    while at + 1 < text.len() && at / 2 < 32 {
        out[at / 2] = (digit(text[at]) << 4) | digit(text[at + 1]);
        at += 2;
    }
    (out, at / 2)
}

const fn number(text: Option<&str>, default: u32) -> u32 {
    let Some(text) = text else {
        return default;
    };
    let text = text.as_bytes();
    let mut value = 0;
    let mut at = 0;
    while at < text.len() {
        value = value * 10 + (text[at] - b'0') as u32;
        at += 1;
    }
    value
}

const ADDRESS: ([u8; 32], usize) = unhex(match option_env!("ESB_ADDR") {
    Some(text) => text,
    None => "123456785a",
});
/// A receiver's pipes 1 to 5: their last address bytes, hex.
const PIPES: ([u8; 32], usize) = unhex(match option_env!("ESB_PIPES") {
    Some(text) => text,
    None => "",
});
const ACK_PAYLOAD: ([u8; 32], usize) = unhex(match option_env!("ESB_ACKPAY") {
    Some(text) => text,
    None => "",
});
const RECEIVER: bool = matches!(option_env!("ESB_ROLE"), Some(role) if role.as_bytes()[0] == b'r');
const CHANNEL: u8 = number(option_env!("ESB_CH"), 76) as u8;
/// A channel to move to right after start (`set_channel`), 0: none.
const HOP: u8 = number(option_env!("ESB_HOP"), 0) as u8;
const LEN: u32 = number(option_env!("ESB_LEN"), 0);
const SIZE: usize = if LEN != 0 {
    LEN as usize
} else {
    number(option_env!("ESB_SIZE"), 8) as usize
};
const GAP: u64 = number(option_env!("ESB_GAP"), 0) as u64;
const STOP: u64 = number(option_env!("ESB_STOP"), 0) as u64;
const NO_ACK: bool = number(option_env!("ESB_NOACK"), 0) != 0;
const COUNT: u32 = number(option_env!("ESB_COUNT"), 1000);
/// Numbers the bitmaps cover.
const SPAN: usize = 4096;

fn settings() -> Settings<'static> {
    let mut settings = Settings::new(&ADDRESS.0[..ADDRESS.1], CHANNEL);
    settings.pipes = &PIPES.0[..PIPES.1];
    settings.rate = if number(option_env!("ESB_RATE"), 1) == 2 {
        Rate::Mbps2
    } else {
        Rate::Mbps1
    };
    settings.crc = match number(option_env!("ESB_CRC"), 2) {
        0 => Crc::None,
        1 => Crc::One,
        _ => Crc::Two,
    };
    settings.enhanced = number(option_env!("ESB_SB"), 0) == 0;
    settings.auto_ack = settings.enhanced && number(option_env!("ESB_AA"), 1) != 0;
    if LEN != 0 || !settings.enhanced {
        settings.dynamic_payload = false;
        settings.payload_len = SIZE as u8;
    }
    settings.ack_payloads = settings.dynamic_payload && ACK_PAYLOAD.1 > 0;
    settings.ack_len = ACK_PAYLOAD.1 as u8;
    settings.retries = number(option_env!("ESB_RETRIES"), 3) as u8;
    settings.retry_delay = u64::from(number(option_env!("ESB_ARD"), 500));
    settings
}

/// HCI commands, for the advertising after `stop`.
fn hci<H: embedded_io::Read + embedded_io::Write>(ble: &mut H, packet: &[u8]) -> bool {
    let _ = ble.write(packet);
    let start = Instant::now();
    let mut buffer = [0_u8; 64];
    while start.elapsed() < Duration::from_millis(100) {
        let read = ble.read(&mut buffer).unwrap_or(0);
        if read >= 7 && buffer[0] == 0x04 && buffer[1] == 0x0E && buffer[4..6] == packet[1..3] {
            return buffer[6] == 0;
        }
    }
    false
}

fn advertise<H: embedded_io::Read + embedded_io::Write>(ble: &mut H) -> bool {
    // Parameters: 100 ms, connectable undirected, public address, all channels.
    let params = [
        0x01, 0x06, 0x20, 15, 0xA0, 0x00, 0xA0, 0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x07, 0,
    ];
    // Data: flags, then the complete local name.
    let mut data = [0_u8; 36];
    data[..4].copy_from_slice(&[0x01, 0x08, 0x20, 32]);
    let name = b"nrf24-stop";
    data[4] = 3 + 2 + name.len() as u8;
    data[5..8].copy_from_slice(&[2, 0x01, 0x06]);
    data[8] = 1 + name.len() as u8;
    data[9] = 0x09;
    data[10..10 + name.len()].copy_from_slice(name);
    hci(ble, &params) && hci(ble, &data) && hci(ble, &[0x01, 0x0A, 0x20, 1, 1])
}

/// Which numbers, as a bitmap.
struct Bitmap([u8; SPAN / 8]);

impl Bitmap {
    /// Sets `n`: whether it was already.
    fn set(&mut self, n: u32) -> bool {
        let Some(byte) = self.0.get_mut(n as usize / 8) else {
            return false;
        };
        let bit = 1 << (n % 8);
        let was = *byte & bit != 0;
        *byte |= bit;
        was
    }
}

async fn print(usb: &mut UsbSerialJtag<'_, esp_hal::Async>, text: &str) {
    let _ = usb.write_all(text.as_bytes()).await;
}

/// The bitmap's bytes up to `count` numbers, in hex, 64 bytes a line.
async fn dump(usb: &mut UsbSerialJtag<'_, esp_hal::Async>, name: &str, map: &Bitmap, count: u32) {
    let bytes = &map.0[..(count as usize).div_ceil(8).min(SPAN / 8)];
    for chunk in bytes.chunks(64) {
        let mut line = heapless::String::<160>::new();
        let _ = write!(line, "{name} ");
        for byte in chunk {
            let _ = write!(line, "{byte:02x}");
        }
        let _ = line.push_str("\r\n");
        print(usb, &line).await;
    }
}

#[esp_rtos::main]
async fn main(_spawner: embassy_executor::Spawner) -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 64 * 1024);
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);
    let mut usb = UsbSerialJtag::new(peripherals.USB_DEVICE).into_async();
    Timer::after(Duration::from_millis(1500)).await;

    let settings = settings();
    let mut ble = BleConnector::new(peripherals.BT, esp_radio::ble::Config::default())
        .expect("the Bluetooth controller");
    let role = if RECEIVER {
        Role::Receiver
    } else {
        Role::Transmitter
    };
    // SAFETY: an ESP32-C3, `ble` its controller's HCI just made, used for nothing else.
    #[expect(unsafe_code, reason = "start's contract, kept above")]
    let started = unsafe { esb::start(&mut ble, &settings, role) };
    let mut line = heapless::String::<256>::new();
    let hopped = (HOP != 0).then(|| esb::set_channel(HOP));
    let _ = write!(line, "start {started:?} rx={RECEIVER} hop={hopped:?}\r\n");
    print(&mut usb, &line).await;

    let mut map = Bitmap([0; SPAN / 8]);
    // Transmitter: the packet in flight, packets done, acknowledged, lost, retransmissions.
    let (mut next, mut in_flight, mut ok, mut lost, mut retransmitted) =
        (0_u32, None::<(u32, Instant)>, 0_u32, 0_u32, 0_u32);
    let mut acks_with_payload = 0_u32;
    // Receiver: packets received, repeats among them, the last time one came.
    let (mut heard, mut repeats, mut last) = (0_u32, 0_u32, None::<Instant>);
    let mut per_pipe = [0_u32; 6];
    let mut waiting = [false; 3];
    let mut done = false;
    let mut restarted = false;
    let begin = Instant::now();
    let mut report = Instant::now();
    let mut due = Instant::now();
    loop {
        if RECEIVER {
            while let Some(received) = esb::receive() {
                heard += 1;
                if let Some(count) = per_pipe.get_mut(usize::from(received.pipe)) {
                    *count += 1;
                }
                // A new packet on a pipe: its acknowledgement payload went out and left.
                if let Some(slot) = waiting.get_mut(usize::from(received.pipe)) {
                    *slot = false;
                }
                last = Some(Instant::now());
                if let [a, b, c, d, ..] = *received.payload()
                    && map.set(u32::from_be_bytes([a, b, c, d]))
                {
                    repeats += 1;
                }
            }
            // One acknowledgement payload waiting per pipe (three at most, the FIFO's depth),
            // its first byte the pipe's number, its second the packets heard.
            for (pipe, waits) in waiting.iter_mut().enumerate().take(PIPES.1 + 1) {
                if ACK_PAYLOAD.1 > 0 && !*waits {
                    let mut payload = ACK_PAYLOAD.0;
                    payload[0] = pipe as u8;
                    payload[1] = heard as u8;
                    *waits = esb::ack_payload(pipe as u8, &payload[..ACK_PAYLOAD.1]).is_ok();
                }
            }
            esb::clear(Status {
                rx_dr: true,
                ..Status::default()
            });
            done = done
                || last.is_some_and(|last| last.elapsed() > Duration::from_secs(2))
                || begin.elapsed() > Duration::from_secs(40);
        } else if !done {
            let status = esb::status();
            if let Some((n, _)) = in_flight
                && (status.tx_ds || status.max_rt)
            {
                retransmitted += u32::from(esb::observe().retransmitted);
                if status.tx_ds {
                    ok += 1;
                    map.set(n);
                    // Counted when its first byte is the one ESB_ACKPAY says the receiver sends.
                    if esb::take_ack().is_some_and(|ack| ack.first == Some(ACK_PAYLOAD.0[0])) {
                        acks_with_payload += 1;
                    }
                } else {
                    lost += 1;
                    esb::flush_tx();
                }
                esb::clear(Status {
                    tx_ds: true,
                    max_rt: true,
                    ..Status::default()
                });
                in_flight = None;
                due = Instant::now() + Duration::from_micros(GAP);
            }
            if in_flight.is_none() && next < COUNT && Instant::now() >= due {
                let mut payload = [0_u8; 32];
                payload[..4].copy_from_slice(&next.to_be_bytes());
                let sent = if NO_ACK {
                    esb::send_no_ack(&payload[..SIZE])
                } else {
                    esb::send(&payload[..SIZE])
                };
                if sent.is_ok() {
                    in_flight = Some((next, Instant::now()));
                    next += 1;
                }
            }
            // A packet that never finishes is the driver's fault: said, and given up.
            if let Some((n, since)) = in_flight
                && since.elapsed() > Duration::from_millis(500)
            {
                line.clear();
                let _ = write!(line, "stuck packet {n}: status {:?}\r\n", esb::status());
                print(&mut usb, &line).await;
                esb::flush_tx();
                lost += 1;
                in_flight = None;
            }
            done = next >= COUNT && in_flight.is_none();
        }
        if report.elapsed() >= Duration::from_secs(1) || done {
            report = Instant::now();
            line.clear();
            if RECEIVER {
                let _ = write!(
                    line,
                    "rx heard={heard} repeats={repeats} pipes={per_pipe:?}\r\n"
                );
            } else {
                let _ = write!(
                    line,
                    "tx sent={next} ok={ok} lost={lost} retransmitted={retransmitted} \
                     ack_payloads={acks_with_payload}\r\n",
                );
            }
            print(&mut usb, &line).await;
            if done {
                let count = if RECEIVER { SPAN as u32 } else { COUNT };
                dump(
                    &mut usb,
                    if RECEIVER { "got" } else { "acked" },
                    &map,
                    count,
                )
                .await;
                print(&mut usb, "end\r\n").await;
                if STOP == 0 || restarted {
                    loop {
                        Timer::after(Duration::from_secs(1)).await;
                    }
                }
            }
            if STOP != 0 && !restarted && begin.elapsed() >= Duration::from_secs(STOP) {
                // Stopped, the controller given to Bluetooth (it advertises), then the link
                // started again: the run goes on from where it was.
                // SAFETY: as at start.
                #[expect(unsafe_code, reason = "stop's contract, kept above")]
                let stopped = unsafe { esp32c3_nrf24::stop(&mut ble) };
                let advertising = stopped.is_ok() && advertise(&mut ble);
                line.clear();
                let _ = write!(line, "stop {stopped:?} advertising={advertising}\r\n");
                print(&mut usb, &line).await;
                Timer::after(Duration::from_secs(2)).await;
                // SAFETY: as at start: `start` resets the controller first.
                #[expect(unsafe_code, reason = "start's contract, kept above")]
                let started = unsafe { esb::start(&mut ble, &settings, role) };
                line.clear();
                let _ = write!(line, "restart {started:?}\r\n");
                print(&mut usb, &line).await;
                restarted = true;
                // The time stopped is not silence from the transmitter.
                if last.is_some() {
                    last = Some(Instant::now());
                }
                // The packet in flight went with the link.
                if in_flight.take().is_some() {
                    lost += 1;
                }
            }
        }
        Timer::after(Duration::from_micros(100)).await;
    }
}
