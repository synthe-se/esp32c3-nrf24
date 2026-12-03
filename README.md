# esp32c3-nrf24

[![crates.io](https://img.shields.io/crates/v/esp32c3-nrf24.svg)](https://crates.io/crates/esp32c3-nrf24)
[![docs.rs](https://docs.rs/esp32c3-nrf24/badge.svg)](https://docs.rs/esp32c3-nrf24)
[![CI](https://github.com/synthe-se/esp32c3-nrf24/actions/workflows/ci.yml/badge.svg)](https://github.com/synthe-se/esp32c3-nrf24/actions/workflows/ci.yml)

nRF24L01+-compatible frames on the **ESP32-C3's own Bluetooth radio**. No nRF24 module, no
wiring. A `no_std` Rust crate on `esp-hal`, with the `esp-radio` of your choice.

The C3's Bluetooth controller runs from ROM through a function table in RAM. Hooking that table
turns it into a 1 and 2 Mbit/s transceiver for nRF24 frames, bit-exact, from 2400 up to
**2525 MHz**, and on top of it the nRF24's own link: **ShockBurst and Enhanced ShockBurst**,
with auto-acknowledgement, retransmissions, packet ids, dynamic payloads and acknowledgement
payloads, both as transmitter and as receiver.

Verified against a genuine nRF24L01+, both ways, packet by packet: as a transmitter, every
packet delivered and acknowledged with the nRF24's default retry settings; as a receiver, every
packet received and acknowledged, none acknowledged but lost while the link runs. Also with nRF24-based devices:
presence, polling, pairing, channel switching.

## Use

The nRF24 link, register by register (`esb`):

```rust
use esp32c3_nrf24::esb::{self, Role, Settings};

let settings = Settings::new(&[0x12, 0x34, 0x56, 0x78, 0x5A], 76);
// SAFETY: an ESP32-C3, its controller's HCI freshly made, used for nothing else.
unsafe { esb::start(&mut ble_connector, &settings, Role::Transmitter)? };
esb::send(b"hello")?;
// ... later: esb::status().tx_ds, esb::clear(..), esb::receive() on a receiver.
```

Full firmware: `examples/esb.rs`. The raw loop underneath (`start`), for anything nRF24-like:

```rust
use esp32c3_nrf24::{Capture, Config, Micros, Next, MAX_PAYLOAD, air::sync_for_payload};

// Called at each window's end, in the radio's interrupt: keep it short.
fn step(heard: Option<Capture>, now: Micros) -> Next {
    let mut payload = [0; MAX_PAYLOAD];
    payload[0] = 42;
    Next::new(Some(payload), 76, sync_for_payload([0xC2; 5]))
}

let config = Config::new([0xE7; 5], 76);
// SAFETY: an ESP32-C3, its controller's HCI freshly made, used for nothing else.
unsafe { esp32c3_nrf24::start(&mut ble_connector, &config, step)? };
```

Full firmware: `examples/ping.rs` (`cargo run --release --example ping`). Your own firmware needs
the usual esp-hal `build.rs` (`-Tlinkall.x`). `stop` gives the controller back to Bluetooth.

## Limits

The Bluetooth radio is not an nRF24; `esb`'s documentation lists every difference. The main ones:

- **A receiver acknowledges a retransmission**, 2.5 to 3.5 ms after the first frame (it cannot
  turn round in 130 µs): give the nRF24 transmitter `ARC` 15. The nRF24's defaults (3 retries,
  250 µs) are not enough.
- Past 8 bytes of payload, a packet the receiver hears only in the transmitter's last retries
  (it started late, say) can leave the next one acknowledged but not received, unless the
  payload's last 16 bytes differ from packet to packet.
- Up to six pipes, which differ only in their address's last byte (pipe 1 too, unlike an
  nRF24's), with the same settings; one pipe with a 3-byte address. 5-byte addresses hear
  every frame; with 4 bytes a few kinds of frame are cut, with 3 bytes the payload's first
  bits decide.
- A transmitter learns an acknowledgement payload's length and first byte only; after a 3-byte
  address whose first two bits differ, it hears no acknowledgement payloads.
- The radio saturates on strong signals: keep nRF24s at low power or a little away.
- The raw loop hears two bytes per frame, after a 4-byte sync word you choose, with no CRC.
- ESP32-C3 only.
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
