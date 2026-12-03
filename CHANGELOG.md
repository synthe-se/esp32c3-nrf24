# Changelog

## 0.3.0 (unreleased)

### Added

- `esb`: the nRF24L01+'s own link, ShockBurst and Enhanced ShockBurst, register by register
  (`Settings`, `start`, `send`, `send_no_ack`, `ack_payload`, `receive`, `take_ack`, `status`,
  `clear`, `observe`, `flush_tx`, `flush_rx`, `set_role`, `set_channel`):
  - a transmitter with a 3-deep TX FIFO, auto-acknowledgement, retransmissions (`ARC`,
    `ARD`), packet ids stepped per payload sent (acknowledged or flushed), `MAX_RT` holding the
    head until cleared or flushed;
  - a receiver that acknowledges, drops repeats (same id and CRC), answers with
    acknowledgement payloads; it catches the transmitter's first retransmission and answers it
    on time (`air::answer`), the radio being unable to turn round in 130 µs;
  - 1 and 2 Mbit/s, CRC of 1 or 2 bytes, static or dynamic payloads, 3- to 5-byte addresses.
  Checked packet by packet against a genuine nRF24L01+.
- Every channel, 0 to 125, is calibrated as the radio starts (a table of the synthesiser's
  settings per MHz, ~92 ms): `set_channel` and `Next::channel` move to any, while running.
- `esb`: pipes 1 to 5 (`Settings::pipes`, `EN_RXADDR`), sharing the address's bytes but
  its last; `Received::pipe` (`RX_P_NO`); `ack_payload` takes the pipe, as `W_ACK_PAYLOAD`
  does. `air::Layout::pipes`, `air::Decoded::pipe`.
- `stop`: ends the radio and gives the controller back to Bluetooth; `start` works again
  after it.
- `Config::rate`: 2 Mbit/s for the raw loop too.
- `Fault::NotStarted`.
- `air`: `Packet`, `Control`, `Crc`, `Rate`, `Frame::build`, `Frame::end_aligned`, `Layout`
  (listening sync, decoding), `Decoded`, `answer`, `answer_lead_us`, `ack_sync`, `pid_at`,
  `fold_into_core_crc`, `core_crc_start`, `STATIC_LENGTH_FIELD`.

### Changed

- `Config::channels` and `Settings::channels` (up to 4 channels, calibrated at start) are now
  `channel`, the one at start (`RF_CH`); `MAX_CHANNELS` is gone, and `Config` has no lifetime.
  `Config::new` and `Settings::new` take the channel.
- `esb::ack_payload` takes the pipe, as `W_ACK_PAYLOAD` does.

- `Config::new`'s receive window is `0x0020` (was `0x8004`): ~1,750 rounds a second instead of
  ~90, an acknowledgement still caught.
- `air::MAX_FRAME` makes room for the packet control field.
- With static payloads, frames carry 0x33 in their length field, as a genuine nRF24L01+'s do
  (seen on the bench, acknowledgements included).
- Whitening is turned off by the core's own `WHIT_DSB` bit; bits that meant other things on
  this core are no longer set.
- A sending event asked to stop is asked again at each window's end: the core drops an abort
  it cannot take at once, and the event could run on for good.
- Frames a transmitter sends end where the core stops: their last three bytes are the
  core's own CRC-24 (`air::fold_into_core_crc`), so the acknowledgement comes 24 bits sooner
  after the core turns to listening. Acknowledgement payloads are now heard at 2 Mbit/s and
  after 3- and 4-byte addresses (length and first byte), caught at once instead of about
  every other time.
- A receiver stops listening as soon as it heard a frame, processes it once the event ended,
  and runs its reception path from RAM: it answers 2.5 to 3.5 ms after the first frame
  instead of 4 to 5 (on the bench at `ARD` 250 µs, the 5th retransmission instead of the 9th).
- `stop` asks the core again at each window's end to end its event while the test ends: the
  ROM's own abort could be dropped, and a transmitter's `stop` then went unanswered (once in
  four on the bench).
- `air::answer` and decoding are faster (one pass over the frame's words); the listening sync takes the 0x33
  length field of static payloads into account, and prefers the shortest receptions among
  those that keep every frame whole.

## 0.2.0 (2026-12-02)

### Breaking

- `start` is an `unsafe fn`: it writes to the Bluetooth controller's memory, which its `ble`
  argument stands for but cannot prove. Its contract is in its `# Safety` section.
- `Config`, `Next` and `Fault` are `#[non_exhaustive]`. Build a `Next` with `Next::new` rather
  than a struct literal; match `Fault` with a wildcard arm.

### Added

- `Next::new`.
- `Fault` implements `Display` and `core::error::Error`.
- Licensed under MIT or Apache-2.0, at your option (was MIT only).

### Changed

- esp-hal's `unstable` feature is no longer turned on: nothing here needs it, and a library
  that turns it on imposes it on every firmware.
- `rust-version` is 1.95, esp-hal's own floor (was 1.100).

## 0.1.0 (2026-12-02)

First release.
