//! nRF24L01+-compatible frames on the ESP32-C3's own Bluetooth radio.
//!
//! The ESP32-C3's Bluetooth controller is Espressif's, in mask ROM: its link layer is called
//! through a table of function pointers kept in RAM, and its packet engine is driven by control
//! structures the CPU can write. Hooking that table (the approach of `ESPwn32`, Cayre, Cauquil
//! and Francillon, WOOT 2023) turns the controller to the nRF24's formats, at 1 and 2 Mbit/s,
//! on any channel from 2400 to 2525 MHz, with no nRF24 module.
//!
//! Two ways to drive it (feature `esp32c3`, on by default), one at a time, each ended by
//! [`stop`], which gives the controller back to Bluetooth:
//!
//! - **[`esb`]**: the nRF24's own link, `ShockBurst` and Enhanced `ShockBurst`. A transmitter
//!   with a TX FIFO, acknowledgements and retransmissions; a receiver that acknowledges, drops
//!   repeats, answers with acknowledgement payloads; status, flushes, `OBSERVE_TX`. Each nRF24
//!   register and command has its counterpart; what the Bluetooth radio cannot do is in the
//!   module's documentation.
//! - **[`start`]**: the raw loop. The radio sends, listens a window, sends again; at each
//!   window's end your [`Step`] runs in the controller's interrupt, gets the two bytes the
//!   window kept after a sync word of your choice, and says what the next round sends
//!   ([`Next`]). A frame written at a window's end goes out two rounds later.
//!
//! [`air`] builds and reads the frames, on any target.

#![cfg_attr(not(test), no_std)]

pub mod air;
#[cfg(feature = "esp32c3")]
pub mod esb;
#[cfg(feature = "esp32c3")]
mod radio;

#[cfg(feature = "esp32c3")]
pub use radio::{start, stop};

pub use air::{ADDRESS_LEN, MAX_PAYLOAD, Rate};

/// Microseconds since boot.
pub type Micros = u64;

/// How many channels a loop can move between: each is calibrated before the radio starts.
pub const MAX_CHANNELS: usize = 4;

/// How the radio is set up: made by [`Config::new`], then its fields changed as needed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Config<'a> {
    /// The address frames are sent to, on-air order (the nRF24's `TX_ADDR` read backwards).
    pub address: [u8; ADDRESS_LEN],
    /// The address of the frame sent when [`Next::payload`] is `None`: one no receiver has.
    pub idle_address: [u8; ADDRESS_LEN],
    /// The payload's length, fixed for the radio's life: 0 to [`MAX_PAYLOAD`].
    pub payload_len: u8,
    /// The nRF24 channels (MHz above 2400, 0 to 125) the loop may use, the first one at start:
    /// 1 to [`MAX_CHANNELS`].
    pub channels: &'a [u8],
    /// The sync word listened for at start, first on air first.
    pub sync: [u8; 4],
    /// 1 or 2 Mbit/s, both ways.
    pub rate: Rate,
    /// The core's receive window setting (`RXWINCNTL`): bit 15 widens it. On the bench, `0x0020`
    /// gave ~1,750 rounds a second and still caught an acknowledgement; `0x8004` ~90 rounds.
    pub rx_window: u16,
    /// Weaker than this (dBm), what a window kept is dropped as noise.
    pub rssi_floor: i8,
}

impl Config<'_> {
    /// Defaults around an address: an idle address of `0x55`s, an 8-byte payload, listening for
    /// the first two payload bytes of frames to that same address.
    #[must_use]
    pub const fn new(address: [u8; ADDRESS_LEN], channels: &[u8]) -> Config<'_> {
        Config {
            address,
            idle_address: [0x55; ADDRESS_LEN],
            payload_len: 8,
            channels,
            sync: air::sync_for_payload(address),
            rate: Rate::Mbps1,
            rx_window: 0x0020,
            rssi_floor: -90,
        }
    }
}

/// The two bytes a window kept after the sync word, in air order, and the signal's strength.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capture {
    /// The two bytes.
    pub bytes: [u8; 2],
    /// The received strength, dBm.
    pub rssi: i8,
}

/// What the next round of the raw loop does: made by [`Next::new`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Next {
    /// The payload it sends (its first [`Config::payload_len`] bytes), or none: the radio then
    /// sends a frame to [`Config::idle_address`].
    pub payload: Option<[u8; MAX_PAYLOAD]>,
    /// The channel, one of [`Config::channels`]; any other keeps the current one.
    pub channel: u8,
    /// What the receiver syncs on, first on air first. A change restarts the radio's event,
    /// which costs ~1.5 ms: keep it steady when you can.
    pub sync: [u8; 4],
}

impl Next {
    /// The next round: `payload` sent (or the idle frame), on `channel`, listening for `sync`.
    #[must_use]
    pub const fn new(payload: Option<[u8; MAX_PAYLOAD]>, channel: u8, sync: [u8; 4]) -> Self {
        Self {
            payload,
            channel,
            sync,
        }
    }
}

/// The step the radio calls at each window's end, in its interrupt.
///
/// It takes what the window kept (if anything) and the time, and says what the next round
/// sends. It runs in an interrupt: no blocking, no allocation, keep it short.
///
/// A plain function, not a closure: the controller's interrupt calls it for the chip's life,
/// so it can borrow nothing. What it shares with the rest of the firmware lives in statics
/// (`critical_section::Mutex`, as in `examples/ping.rs`).
pub type Step = fn(Option<Capture>, Micros) -> Next;

/// What went wrong while the radio started.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Fault {
    /// The configuration is out of bounds (payload length, channels).
    Config,
    /// The radio already runs: [`stop`] it first.
    AlreadyStarted,
    /// The radio does not run: nothing to stop.
    NotStarted,
    /// The link layer's table does not hold the ROM functions this crate hooks: an esp-radio
    /// that patched them. Nothing was changed.
    UnknownController,
    /// libphy is not a version checked on a bench (feature `unchecked-phy` lets it through).
    /// Nothing was changed.
    UnknownPhy,
    /// A controller command (its HCI opcode) did not complete, or completed with this status.
    Command(u16, Option<u8>),
}

impl core::fmt::Display for Fault {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Config => f.write_str("the configuration is out of bounds"),
            Self::AlreadyStarted => f.write_str("the radio already runs"),
            Self::NotStarted => f.write_str("the radio does not run"),
            Self::UnknownController => {
                f.write_str("the link layer's table does not hold the ROM's functions")
            }
            Self::UnknownPhy => f.write_str("libphy is not a version checked on a bench"),
            Self::Command(opcode, Some(status)) => {
                write!(
                    f,
                    "controller command {opcode:#06x} failed with status {status:#04x}"
                )
            }
            Self::Command(opcode, None) => {
                write!(f, "controller command {opcode:#06x} did not complete")
            }
        }
    }
}

impl core::error::Error for Fault {}
