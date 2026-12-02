# esp32c3-nrf24

[![crates.io](https://img.shields.io/crates/v/esp32c3-nrf24.svg)](https://crates.io/crates/esp32c3-nrf24)
[![docs.rs](https://docs.rs/esp32c3-nrf24/badge.svg)](https://docs.rs/esp32c3-nrf24)
[![CI](https://github.com/synthe-se/esp32c3-nrf24/actions/workflows/ci.yml/badge.svg)](https://github.com/synthe-se/esp32c3-nrf24/actions/workflows/ci.yml)

nRF24L01+-compatible frames on the **ESP32-C3's own Bluetooth radio**. No nRF24 module, no
wiring. A `no_std` Rust crate on `esp-hal`, with the `esp-radio` of your choice.

The C3's Bluetooth controller runs from ROM through a function table in RAM. Hooking that table
turns it into a raw 1 Mbit/s transceiver that sends nRF24 frames bit-exact, from 2400 up to
**2525 MHz**, and hears nRF24 devices answer.

Verified with a genuine nRF24L01+ and nRF24-based devices: presence, polling, pairing, channel
switching.

## Use

```rust
use esp32c3_nrf24::{Capture, Config, Micros, Next, MAX_PAYLOAD, air::sync_for_payload};

// Called at each window's end, in the radio's interrupt: keep it short.
fn step(heard: Option<Capture>, now: Micros) -> Next {
    let mut payload = [0; MAX_PAYLOAD];
    payload[0] = 42;
    Next::new(Some(payload), 76, sync_for_payload([0xC2; 5]))
}

let config = Config::new([0xE7; 5], &[76]);
// SAFETY: an ESP32-C3, its controller's HCI freshly made, used for nothing else.
unsafe { esp32c3_nrf24::start(&mut ble_connector, &config, step)? };
```

Full firmware: `examples/ping.rs` (`cargo run --release --example ping`). Your own firmware needs
the usual esp-hal `build.rs` (`-Tlinkall.x`).

## Limits

- **Sends** fixed-length frames: 5-byte address, 0–32 byte payload, CRC-16, no auto-ack.
- **Receives two bytes per frame**, the ones after a 4-byte sync word you choose, with no CRC.
  Believe a value heard twice.
- **Loops by itself** (send, listen, send): a frame goes out two rounds after you give it.
- Up to 4 channels, set at start. 1 Mbit/s only. ESP32-C3 only.
- `start` checks the controller and libphy first, and refuses with `UnknownController` or
  `UnknownPhy` rather than crash. Checked: libphy 1235 (`esp-radio` 1.0.0-beta.1). Feature
  `unchecked-phy` lets a newer libphy through, at your own risk.
- Checked on an ESP32-C3 revision v0.4. The ROM differs between revisions: on one whose link
  layer is not the one hooked here, `start` should refuse with `UnknownController`.
- Licence-exempt devices may use 2400–2483.5 MHz in most countries: above it, check your
  regulations.

## Credits

Built on **ESPwn32: Hacking with ESP32 System-on-Chips** (Cayre, Cauquil, Francillon, WOOT 2023):
[paper](https://wootconference.org/papers/woot23-paper22.pdf) ·
[code](https://homepages.laas.fr/rcayre/tools/espwn32/). Also
[RaemondBW/esp32-ant](https://github.com/RaemondBW/esp32-ant), the same idea for ANT.

## License

MIT or Apache-2.0, at your option ([LICENSE-MIT](LICENSE-MIT),
[LICENSE-APACHE](LICENSE-APACHE)).
