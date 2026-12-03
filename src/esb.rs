//! Enhanced `ShockBurst` as an nRF24L01+ runs it.
//!
//! A transmitter that sends from a FIFO, waits for acknowledgements and retransmits, a receiver
//! that acknowledges, drops repeats and answers with acknowledgement payloads.
//!
//! The nRF24's registers and commands map onto it:
//!
//! | nRF24                          | here                                       |
//! |--------------------------------|--------------------------------------------|
//! | `CONFIG.PRIM_RX`               | [`Role`], [`set_role`]                     |
//! | `EN_CRC`, `CRCO`               | [`Settings::crc`]                          |
//! | `EN_AA`                        | [`Settings::auto_ack`]                     |
//! | `SETUP_AW`, `TX_ADDR`, `RX_ADDR_P0` | [`Settings::address`]               |
//! | `EN_RXADDR`, `RX_ADDR_P1` to `P5` | [`Settings::pipes`] (sharing the address's other bytes) |
//! | `SETUP_RETR` (`ARD`, `ARC`)    | [`Settings::retry_delay`], [`Settings::retries`] |
//! | `RF_CH`                        | [`Settings::channel`], [`set_channel`]     |
//! | `RF_SETUP.RF_DR`               | [`Settings::rate`] (1 and 2 Mbit/s)        |
//! | `RX_PW_P0`                     | [`Settings::payload_len`]                  |
//! | `FEATURE.EN_DPL`, `EN_ACK_PAY` | [`Settings::dynamic_payload`], [`Settings::ack_payloads`] |
//! | `W_TX_PAYLOAD`, `W_TX_PAYLOAD_NOACK` | [`send`], [`send_no_ack`]            |
//! | `W_ACK_PAYLOAD`                | [`ack_payload`]                            |
//! | `R_RX_PAYLOAD`, `STATUS.RX_P_NO` | [`receive`], [`Received::pipe`]          |
//! | `STATUS` (`RX_DR`, `TX_DS`, `MAX_RT`) | [`status`], [`clear`]               |
//! | `OBSERVE_TX`                   | [`observe`]                                |
//! | `FLUSH_TX`, `FLUSH_RX`         | [`flush_tx`], [`flush_rx`]                 |
//!
//! What differs, from the Bluetooth radio's own limits (the README's « Limits »):
//!
//! - pipes 1 to 5 share the address's bytes but its last ([`Settings::pipes`]): pipe 1 too,
//!   unlike an nRF24's `RX_ADDR_P1`, since the radio listens on one sync, taken in the bytes
//!   every pipe has (a 3-byte address leaves too few: one pipe only). They share the
//!   settings too (`EN_AA`, `DYNPD`, `RX_PW_Px` the same for all). On the bench, six pipes
//!   at once, every packet received and acknowledged as with one;
//! - **a receiver acknowledges the transmitter's first repeat, not its first frame.** The
//!   radio cannot turn round in the nRF24's 130 µs; it catches a retransmission instead, bit
//!   for bit the same, and answers it on time ([`crate::air::answer`]). The radio stops
//!   listening as soon as it heard the frame, and the next listening event, placed by the
//!   Bluetooth core no sooner than ~2 ms after, catches the repeat: the answer comes 2.5 to
//!   3.5 ms after the first frame, so the transmitter must still be retrying by then. On the
//!   bench, 200 packets a point, accepted at the 5th retransmission with `ARD` 250 µs and 16
//!   or 32 bytes of dynamic payload (6th with 8 bytes of zeros), the 4th with 8 static bytes
//!   at 500 µs (3rd with 32), the 3rd at 1 ms, the 1st at 4 ms; at 2 Mbit/s, the 4th at
//!   500 µs. The nRF24's defaults (`ARC` 3, `ARD` 250 µs) fall short: give `ARC` 15;
//! - the receiver tells the repeat from the next packet by the two bytes the radio checks
//!   after its sync, which hold the packet id up to 8 bytes of payload. Past that they are
//!   payload bytes: should the transmitter give up (`MAX_RT`) while the receiver waits for the
//!   repeat, and its next packet hold the same bytes there, that packet is answered as the
//!   repeat, acknowledged but not received. Retries enough that `MAX_RT` does not happen
//!   rule it out, as does a payload whose last 16 bytes change from packet to packet (a
//!   counter at its end: the bytes checked lie there, a counter at its start does not reach
//!   them). Seen on the bench when the receiver started while a packet was in flight, heard
//!   only in the transmitter's last retries;
//! - a frame with no place to catch its repeat on time (a 32-byte payload of zeros: every
//!   stretch late enough repeats an earlier one, where the radio would sync first) is
//!   received, but not acknowledged;
//! - a transmitter learns of an acknowledgement's payload only its length and first byte
//!   ([`take_ack`]): the radio keeps two bytes of what it hears while sending. With a 3-byte
//!   address, or a 4-byte one the radio's own sync would hold, the length must be the expected
//!   one ([`Settings::ack_len`]); with a 3-byte address whose first two bits differ, no
//!   payload can be heard ([`crate::air::ack_sync`]);
//! - when the radio listens, it keeps as many bytes as the byte 40 bits after its sync says
//!   (read backwards): the sync starts as far in as every frame of the layout is still kept
//!   whole ([`crate::air::Layout::listen_sync`]), and the radio syncs better the more of the
//!   preamble it has before it. With a 5-byte address every frame is kept whole (on the bench,
//!   300 of 300 with static payloads of 4 bytes, the whole preamble left; 285 to 297 with
//!   dynamic payloads, three bits of it). With 4 bytes, that byte is the packet control field:
//!   a few pairs of length and id are cut (an 8-byte payload with id 0, on the bench). With 3,
//!   it is the payload's first bits: a payload starting with a zero byte is never heard;
//! - with dynamic payloads, that byte says more than the frame holds: the radio hears on for
//!   ~1 ms past the frame, deaf meanwhile;
//! - a frame goes out two rounds of the radio's loop (~0.5 ms each) after it is written, so a
//!   transmitter may send a packet once more after its acknowledgement: the receiver, nRF24 or
//!   this one, drops that repeat as it drops any;
//! - the radio's receiver saturates on strong signals: on the bench, every frame at −47 dBm,
//!   86 % at −39 dBm, almost none from −28 dBm (an nRF24 at 0 dBm a few centimetres away).
//!
//! Everything here runs either in the radio's interrupt or in a critical section.

use core::cell::RefCell;

use critical_section::Mutex;
use embedded_io::{Read, Write};

use crate::air::{
    ADDRESS_LEN, AckSync, Control, Crc, Decoded, Frame, Layout, MAX_PAYLOAD, Packet, Rate,
    STATIC_LENGTH_FIELD, Sync, ack_sync, answer, pid_at,
};
use crate::radio::{self, Driver, Engine, Heard, PathDelay, Wire};
use crate::{Fault, Micros};

/// Which side of the link: the nRF24's `PRIM_RX`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Role {
    /// Sends from the TX FIFO and waits for acknowledgements (`PRIM_RX` 0).
    Transmitter,
    /// Listens, fills the RX FIFO, acknowledges (`PRIM_RX` 1).
    Receiver,
}

/// The link, as an nRF24's registers set it: made by [`Settings::new`], then changed as needed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
#[expect(clippy::struct_excessive_bools, reason = "the nRF24's own flags")]
pub struct Settings<'a> {
    /// The address, 3 to 5 bytes, on-air order (`TX_ADDR` and `RX_ADDR_P0` read backwards).
    pub address: &'a [u8],
    /// A receiver's pipes 1 to 5, up to five (`EN_RXADDR`): each one's last address byte on
    /// air, its least significant (`RX_ADDR_P2` to `P5`'s one byte), its others the
    /// address's. Unlike an nRF24's `RX_ADDR_P1`, pipe 1 shares them too: the radio listens on
    /// one sync, the bytes all pipes have. Every pipe takes the same settings (`EN_AA`,
    /// `DYNPD`, `RX_PW_Px`). Empty: pipe 0 only.
    pub pipes: &'a [u8],
    /// The channel at start (MHz above 2400, 0 to 125). Every channel is calibrated as the
    /// radio starts: [`set_channel`] moves to any.
    pub channel: u8,
    /// 1 or 2 Mbit/s.
    pub rate: Rate,
    /// The CRC: one or two bytes, or none (`ShockBurst` only).
    pub crc: Crc,
    /// Enhanced `ShockBurst`'s packet control field: off, plain `ShockBurst` (no
    /// acknowledgement, a fixed length).
    pub enhanced: bool,
    /// Acknowledgements (`EN_AA`): asked by the transmitter, sent by the receiver.
    pub auto_ack: bool,
    /// The length from the packet control field (`EN_DPL`); otherwise [`Settings::payload_len`].
    pub dynamic_payload: bool,
    /// The fixed payload length a receiver expects (`RX_PW_P0`), without dynamic payloads.
    pub payload_len: u8,
    /// Acknowledgements with payloads (`EN_ACK_PAY`).
    pub ack_payloads: bool,
    /// Retransmissions before giving up (`ARC`): 0 to 15.
    pub retries: u8,
    /// The wait between retransmissions (`ARD`), µs: at least the radio's round (~0.5 ms).
    pub retry_delay: Micros,
    /// The acknowledgement payload length a transmitter expects with `ack_payloads` when its
    /// sync must know it: with a 3-byte address, or a 4-byte one whose last 31 bits, after the
    /// opposite of their first, are the whole address. Otherwise any length is heard.
    pub ack_len: u8,
    /// Weaker than this (dBm), what the radio hears is dropped as noise.
    pub rssi_floor: i8,
}

impl Settings<'_> {
    /// A link around an address: Enhanced `ShockBurst` at 1 Mbit/s, CRC 2 bytes,
    /// acknowledgements and dynamic payloads on, acknowledgement payloads off, 3 retries every
    /// 500 µs (the nRF24's reset `ARD` is 250 µs, shorter than this radio's round).
    #[must_use]
    pub const fn new(address: &[u8], channel: u8) -> Settings<'_> {
        Settings {
            address,
            pipes: &[],
            channel,
            rate: Rate::Mbps1,
            crc: Crc::Two,
            enhanced: true,
            auto_ack: true,
            dynamic_payload: true,
            payload_len: 32,
            ack_payloads: false,
            retries: 3,
            retry_delay: 500,
            ack_len: 0,
            rssi_floor: -90,
        }
    }

    /// Whether an nRF24 could be set so: 3 to 5 address bytes, a CRC with Enhanced
    /// `ShockBurst`, acknowledgements and dynamic payloads with it only, ack payloads with
    /// dynamic payloads only, at most 15 retries, payload lengths up to [`MAX_PAYLOAD`].
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.layout().is_valid()
            && (self.enhanced || !(self.auto_ack || self.dynamic_payload))
            && (!self.ack_payloads || self.dynamic_payload)
            && self.retries <= 15
            && usize::from(self.ack_len) <= MAX_PAYLOAD
    }

    fn layout(&self) -> Layout<'_> {
        Layout {
            address: self.address,
            pipes: self.pipes,
            enhanced: self.enhanced,
            payload_len: (!self.dynamic_payload).then_some(self.payload_len),
            crc: self.crc,
        }
    }
}

/// A payload received.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Received {
    payload: [u8; MAX_PAYLOAD],
    len: u8,
    /// The received strength, dBm.
    pub rssi: i8,
    /// When the frame was heard (µs since boot).
    pub at: Micros,
    /// The pipe it came on (`RX_P_NO`): 0 for [`Settings::address`], `k` for the
    /// `k`-th of [`Settings::pipes`].
    pub pipe: u8,
}

impl Received {
    /// The payload.
    #[must_use]
    pub fn payload(&self) -> &[u8] {
        &self.payload[..usize::from(self.len)]
    }
}

/// What a transmitter heard of an acknowledgement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ack {
    /// Its payload's length, when the sync leaves the field to read (1 Mbit/s, 5-byte address).
    pub len: Option<u8>,
    /// Its payload's first byte, when it has one and the field is read.
    pub first: Option<u8>,
    /// The received strength, dBm.
    pub rssi: i8,
}

/// The nRF24's `STATUS`, and its FIFOs' fill.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[allow(clippy::struct_excessive_bools, reason = "the nRF24's status bits")]
pub struct Status {
    /// A payload came into the RX FIFO (`RX_DR`).
    pub rx_dr: bool,
    /// A packet left: acknowledged, or sent without asking one (`TX_DS`).
    pub tx_ds: bool,
    /// A packet ran out of retries (`MAX_RT`): sending stops, the packet still at the TX
    /// FIFO's head, until [`clear`] clears it (it is tried again) or [`flush_tx`].
    pub max_rt: bool,
    /// The TX FIFO is full (`TX_FULL`).
    pub tx_full: bool,
    /// The RX FIFO is empty (`FIFO_STATUS.RX_EMPTY`).
    pub rx_empty: bool,
    /// The TX FIFO is empty (`FIFO_STATUS.TX_EMPTY`).
    pub tx_empty: bool,
}

/// The nRF24's `OBSERVE_TX`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Observe {
    /// Packets lost, 0 to 15 (`PLOS_CNT`): reset by [`set_channel`].
    pub lost: u8,
    /// Retransmissions of the current or last packet (`ARC_CNT`).
    pub retransmitted: u8,
}

/// Why a command was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    /// The link is not started.
    NotStarted,
    /// The FIFO is full.
    Full,
    /// Longer than [`MAX_PAYLOAD`], or not the fixed length.
    Length,
    /// Not with these settings (no acknowledgements, no acknowledgement payloads, a pipe not
    /// set), or a channel above 125.
    Unsupported,
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::NotStarted => "the link is not started",
            Self::Full => "the FIFO is full",
            Self::Length => "the payload's length does not fit",
            Self::Unsupported => "not with these settings",
        })
    }
}

impl core::error::Error for Error {}

/// The nRF24's FIFO depth.
const DEPTH: usize = 3;

/// A first-in first-out queue of three, as the nRF24's.
#[derive(Clone, Copy)]
struct Fifo<T: Copy> {
    items: [Option<T>; DEPTH],
}

impl<T: Copy> Fifo<T> {
    const fn new() -> Self {
        Self {
            items: [None; DEPTH],
        }
    }
    fn push(&mut self, item: T) -> bool {
        self.items
            .iter_mut()
            .find(|slot| slot.is_none())
            .map(|slot| *slot = Some(item))
            .is_some()
    }
    const fn head(&self) -> Option<T> {
        self.items[0]
    }
    const fn pop(&mut self) -> Option<T> {
        let head = self.items[0];
        self.items.rotate_left(1);
        self.items[DEPTH - 1] = None;
        head
    }
    fn is_full(&self) -> bool {
        self.items.iter().all(Option::is_some)
    }
    /// The oldest item that `wanted` picks.
    fn find(&self, wanted: impl Fn(&T) -> bool) -> Option<T> {
        self.items
            .iter()
            .flatten()
            .find(|item| wanted(item))
            .copied()
    }
    /// Takes out the oldest item that `wanted` picks, the others kept in order.
    fn remove(&mut self, wanted: impl Fn(&T) -> bool) {
        if let Some(at) = self
            .items
            .iter()
            .position(|item| item.as_ref().is_some_and(&wanted))
        {
            self.items[at] = None;
            self.items[at..].rotate_left(1);
        }
    }
    const fn is_empty(&self) -> bool {
        self.items[0].is_none()
    }
    const fn clear(&mut self) {
        self.items = [None; DEPTH];
    }
}

/// A payload waiting in the TX FIFO.
#[derive(Clone, Copy)]
struct Outgoing {
    payload: [u8; MAX_PAYLOAD],
    len: u8,
    no_ack: bool,
    /// A receiver's: the pipe whose acknowledgements carry it.
    pipe: u8,
}

impl Outgoing {
    fn payload(&self) -> &[u8] {
        &self.payload[..usize::from(self.len)]
    }
}

/// The packet a transmitter is sending.
#[derive(Clone, Copy)]
struct Current {
    frame: Frame,
    pid: u8,
    wants_ack: bool,
    /// The sync its acknowledgement is caught on.
    ack: Option<AckSync>,
    /// Times written to the radio (0: not yet, at the next window's end).
    sent: u8,
    /// When last written.
    written: Micros,
    /// Rounds since last written: the radio sends it two rounds after.
    rounds: u8,
    /// The latest reception's time when first written: its acknowledgement comes after (an
    /// older one, with the same id four packets back, is not it).
    since: u32,
}

/// The settings, copied (the address held whole).
#[derive(Clone, Copy)]
#[expect(clippy::struct_excessive_bools, reason = "the nRF24's own flags")]
struct Fixed {
    address: [u8; ADDRESS_LEN],
    width: usize,
    pipes: [u8; PIPES],
    pipe_count: usize,
    rate: Rate,
    crc: Crc,
    enhanced: bool,
    auto_ack: bool,
    dynamic_payload: bool,
    payload_len: u8,
    ack_payloads: bool,
    retries: u8,
    retry_delay: Micros,
    ack_len: u8,
    rssi_floor: i8,
}

impl Fixed {
    fn address(&self) -> &[u8] {
        &self.address[..self.width]
    }
    fn pipes(&self) -> &[u8] {
        &self.pipes[..self.pipe_count]
    }
    /// Pipe `pipe`'s address (0: the address).
    fn pipe_address(&self, pipe: u8) -> Option<[u8; ADDRESS_LEN]> {
        let mut address = self.address;
        if pipe > 0 {
            address[self.width - 1] = *self.pipes().get(usize::from(pipe) - 1)?;
        }
        Some(address)
    }
    fn layout(&self) -> Layout<'_> {
        Layout {
            address: self.address(),
            pipes: self.pipes(),
            enhanced: self.enhanced,
            payload_len: (!self.dynamic_payload).then_some(self.payload_len),
            crc: self.crc,
        }
    }
    /// The frame for `payload` on pipe `pipe`, with its packet control field when enhanced.
    #[esp_hal::ram]
    fn frame(&self, pipe: u8, payload: &[u8], pid: u8, no_ack: bool) -> Option<Frame> {
        let address = self.pipe_address(pipe)?;
        Frame::build(&Packet {
            address: &address[..self.width],
            control: self.enhanced.then_some(Control {
                pid,
                no_ack,
                length: (!self.dynamic_payload).then_some(STATIC_LENGTH_FIELD),
            }),
            payload,
            crc: self.crc,
        })
        .map(|frame| frame.end_aligned())
    }
}

impl Current {
    const fn retransmit(&mut self, now: Micros) {
        self.sent = self.sent.saturating_add(1);
        self.written = now;
        self.rounds = 0;
    }
}

/// A receiver's pipes past pipe 0, as an nRF24's.
const PIPES: usize = 5;

/// Rounds a frame takes from being written to going out, and its acknowledgement to be read:
/// past this, a packet's last copy has been answered or never will.
const PIPELINE: u8 = 3;
/// Windows (each wide enough for a transmitter's longest retransmission delay) a receiver
/// waits for the repeat it answers before listening again.
const ACK_ROUNDS: u8 = 2;
/// Rounds of idle frames before a transmitter with nothing to send stops sending.
const IDLE_ROUNDS: u8 = 2;

struct State {
    fixed: Fixed,
    role: Role,
    /// Sending (the looping format) rather than listening.
    sending: bool,
    tx: Fifo<Outgoing>,
    rx: Fifo<Received>,
    status: Status,
    observe: Observe,
    /// Transmitter: the next packet id, the packet in flight, the last acknowledgement,
    /// rounds of idle frames.
    pid: u8,
    /// Whether the TX FIFO's head went on air under `pid`: the next payload takes the next id,
    /// whether the head leaves acknowledged or flushed (the nRF24 steps it for each new
    /// payload sent).
    pid_used: bool,
    current: Option<Current>,
    ack: Option<Ack>,
    idle: u8,
    /// The latest reception's time seen.
    stamp: u32,
    /// Receiver: each pipe's last frame's id and CRC (repeats are acknowledged, not kept),
    /// the pipes whose acknowledgement payload went out (one bit each: it leaves on the
    /// pipe's next new packet), an acknowledgement on air.
    last: [Option<(u8, u16)>; PIPES + 1],
    ack_payload_out: u8,
    acking: bool,
    ack_rounds: u8,
    /// The answer's place in the last packet acknowledged (its id and CRC), if it has one.
    answer_for: Option<(u8, u16, Option<crate::air::Answer>)>,
    listen: Sync,
}

static STATE: Mutex<RefCell<Option<State>>> = Mutex::new(RefCell::new(None));
/// Whether the core's time `stamp` (28 bits of half-slots) comes after `since`.
const fn newer(stamp: u32, since: u32) -> bool {
    let ahead = stamp.wrapping_sub(since) & 0x0FFF_FFFF;
    ahead != 0 && ahead < 0x0800_0000
}

/// The idle frame: a byte no receiver syncs on, padded to the core's shortest.
fn idle_wire() -> Wire {
    let mut bytes = [0_u8; crate::air::MAX_FRAME];
    bytes[..2].copy_from_slice(&[0, 0]);
    Wire::raw(bytes, 2)
}

impl State {
    /// The listening sync for the receiver, the address's otherwise (heard frames are dropped).
    fn listen(&mut self) {
        radio::set_eager(self.role == Role::Receiver && self.fixed.enhanced && self.fixed.auto_ack);
        radio::set_sync(self.listen.word);
        radio::set_window(radio::listen_window());
        self.sending = false;
        radio::set_sending(false);
    }

    /// The TX FIFO's head made the packet in flight, when nothing is and nothing blocks it.
    ///
    /// A frame is written only at a window's end (`at_end`): the radio reads its buffer for a
    /// round some time before, so a frame written between would go out in pieces. From
    /// listening, the radio starts sending the idle frame, and the packet goes in at the first
    /// window's end: a frame in the buffer as sending starts goes out twice, which plain
    /// `ShockBurst` cannot tell from two packets.
    fn kick(&mut self, now: Micros, at_end: bool) {
        if self.role != Role::Transmitter || self.current.is_some() || self.status.max_rt {
            return;
        }
        let Some(next) = self.tx.head() else {
            return;
        };
        let fixed = self.fixed;
        let wants_ack = fixed.enhanced && fixed.auto_ack && !next.no_ack;
        let pid = self.pid;
        let Some(frame) = fixed.frame(0, next.payload(), pid, !wants_ack) else {
            // Checked when queued: cannot happen; dropped rather than stalling the FIFO.
            self.tx.pop();
            return;
        };
        let ack = if wants_ack {
            ack_sync(
                fixed.address(),
                pid,
                fixed.rate,
                fixed.crc,
                fixed.dynamic_payload,
                fixed.ack_payloads,
                fixed.ack_len,
            )
        } else {
            None
        };
        if let Some(ack) = ack {
            radio::set_sync(ack.sync.word);
        }
        self.current = Some(Current {
            frame,
            pid,
            wants_ack,
            ack,
            sent: 0,
            written: now,
            rounds: 0,
            since: self.stamp,
        });
        self.observe.retransmitted = 0;
        self.idle = 0;
        if !self.sending {
            radio::put_wire(&idle_wire());
            radio::set_window(radio::SEND_WINDOW);
            self.sending = true;
            radio::set_sending(true);
        } else if at_end {
            self.write(now);
        }
    }

    /// The packet in flight into the radio's buffer (at a window's end).
    fn write(&mut self, now: Micros) {
        if let Some(current) = self.current.as_mut() {
            if current.sent == 0 {
                current.since = self.stamp;
            }
            radio::put(&current.frame);
            current.retransmit(now);
            self.pid_used = true;
            self.observe.retransmitted = current.sent.saturating_sub(1);
        }
    }

    /// The id of the next payload sent, once the head's has gone on air.
    const fn next_pid(&mut self) {
        if self.pid_used {
            self.pid = (self.pid + 1) & 3;
            self.pid_used = false;
        }
    }

    /// The packet in flight left: acknowledged, or sent without one. The next goes in now,
    /// or the idle frame.
    fn done(&mut self, now: Micros) {
        self.tx.pop();
        self.current = None;
        self.status.tx_ds = true;
        self.next_pid();
        self.kick(now, true);
        if self.current.is_none() {
            radio::put_wire(&idle_wire());
        }
    }

    /// A transmitter's window ended: what it caught, and the next frame.
    fn transmitter_round(&mut self, windows: &[Option<Heard>], now: Micros) {
        let latest = windows
            .iter()
            .flatten()
            .fold(self.stamp, |latest, window| match *window {
                Heard::Window { status, stamp, .. } if status & 1 == 0 && newer(stamp, latest) => {
                    stamp
                }
                _ => latest,
            });
        let Some(current) = self.current.as_mut() else {
            // Nothing in flight: idle frames, then listening.
            radio::put_wire(&idle_wire());
            self.idle = self.idle.saturating_add(1);
            if self.sending && self.idle > IDLE_ROUNDS {
                self.listen();
            }
            return;
        };
        if current.sent == 0 {
            self.write(now);
            return;
        }
        current.rounds = current.rounds.saturating_add(1);
        let current = *current;
        if !current.wants_ack {
            // Written once: it goes out once.
            self.done(now);
            return;
        }
        let heard = current.ack.and_then(|ack| {
            windows.iter().flatten().find_map(|window| match *window {
                Heard::Window {
                    bytes,
                    status,
                    rssi,
                    stamp,
                    ..
                } if status & 1 == 0
                    && rssi >= self.fixed.rssi_floor
                    && newer(stamp, current.since) =>
                {
                    self.read_ack(ack, bytes, current.pid, rssi)
                }
                _ => None,
            })
        });
        self.stamp = latest;
        if let Some(heard) = heard {
            self.ack = Some(heard);
            self.done(now);
            return;
        }
        let retry_due = now.saturating_sub(current.written) >= self.fixed.retry_delay;
        if current.sent <= self.fixed.retries {
            if retry_due {
                self.write(now);
            } else {
                radio::put_wire(&idle_wire());
            }
            return;
        }
        radio::put_wire(&idle_wire());
        if current.rounds >= PIPELINE && retry_due {
            // Out of retries: the packet stays at the head until cleared or flushed.
            self.current = None;
            self.status.max_rt = true;
            self.observe.lost = (self.observe.lost + 1).min(15);
            self.listen();
        }
    }

    /// The acknowledgement in a window's two bytes, if it answers packet `pid`.
    fn read_ack(&self, ack: AckSync, bytes: [u8; 2], pid: u8, rssi: i8) -> Option<Ack> {
        if !ack.header {
            // The sync held the id (or the CRC of an empty acknowledgement): it is ours, the
            // CRC after it checked where it is whole there.
            if ack.exact && bytes != ack.empty {
                return None;
            }
            // With payloads, the sync held the length: the expected one.
            let len = self.fixed.ack_payloads.then_some(self.fixed.ack_len);
            let first = ack
                .first_at
                .map(|at| (u16::from_be_bytes(bytes) << at).to_be_bytes()[0]);
            return Some(Ack { len, first, rssi });
        }
        // After the sync: the length's five low bits, the id, the no-ack flag, the payload's
        // first byte (or the CRC's).
        let [field, next] = bytes;
        if (field >> 1) & 3 != pid {
            return None;
        }
        let len = field >> 3;
        if (len == 0 && bytes != ack.empty) || (len != 0 && !self.fixed.ack_payloads) {
            return None;
        }
        Some(Ack {
            len: Some(len),
            first: (len > 0).then_some(next),
            rssi,
        })
    }

    /// A receiver heard a frame.
    #[esp_hal::ram]
    fn receiver_heard(&mut self, bytes: &[u8], rssi: i8, now: Micros) {
        if rssi < self.fixed.rssi_floor {
            return;
        }
        let Some(decoded) = self.fixed.layout().decode(self.listen, bytes) else {
            return;
        };

        let pipe = usize::from(decoded.pipe);
        let repeat = self.fixed.enhanced
            && self.last.get(pipe).copied().flatten() == Some((decoded.pid, decoded.crc));
        // A repeat of the frame being acknowledged (a listening event read late): the
        // answer is already waiting for the next.
        if repeat && self.acking {
            return;
        }
        if !repeat {
            // Room for it, or it is neither kept nor acknowledged (the nRF24's full RX FIFO).
            if self.rx.is_full() {
                return;
            }
            self.keep(&decoded, rssi, now);
            let bit = 1 << decoded.pipe;
            if self.ack_payload_out & bit != 0 {
                self.tx.remove(|item| item.pipe == decoded.pipe);
                self.ack_payload_out &= !bit;
            }
        }
        if self.fixed.enhanced && self.fixed.auto_ack && !decoded.no_ack {
            self.acknowledge(&decoded);
        }
    }

    #[esp_hal::ram]
    fn keep(&mut self, decoded: &Decoded, rssi: i8, now: Micros) {
        let mut payload = [0_u8; MAX_PAYLOAD];
        let len = decoded.payload().len();
        payload[..len].copy_from_slice(decoded.payload());
        self.rx.push(Received {
            payload,
            len: u8::try_from(len).unwrap_or(0),
            rssi,
            at: now,
            pipe: decoded.pipe,
        });
        self.status.rx_dr = true;
        if self.fixed.enhanced
            && let Some(last) = self.last.get_mut(usize::from(decoded.pipe))
        {
            *last = Some((decoded.pid, decoded.crc));
        }
    }

    /// The acknowledgement of `heard`, with the TX FIFO's head as payload if asked.
    ///
    /// It goes out once, on time, on the transmitter's repeat: the sending event's window holds
    /// a sync taken from the frame itself ([`answer`]), so that it catches the repeat (bit for
    /// bit the same) with a reception ending where the core's turnaround puts the answer when
    /// the transmitter listens. Until then the event sends the idle frame, which no nRF24
    /// takes; the acknowledgement is written in the interrupt that caught the repeat, once its
    /// header is checked, and taken back as soon as it went out.
    #[esp_hal::ram]
    fn acknowledge(&mut self, heard: &Decoded) {
        let fixed = self.fixed;
        let queued = if fixed.ack_payloads {
            self.tx.find(|item| item.pipe == heard.pipe)
        } else {
            None
        };
        let payload = queued.as_ref().map_or(&[][..], Outgoing::payload);
        let Some(frame) = fixed.frame(heard.pipe, payload, heard.pid, false) else {
            return;
        };
        let Some(address) = fixed.pipe_address(heard.pipe) else {
            return;
        };
        // The repeat, bit for bit what was heard: where to catch it.
        let Some(repeat) = Frame::build(&Packet {
            address: &address[..fixed.width],
            control: Some(Control {
                pid: heard.pid,
                no_ack: heard.no_ack,
                length: Some(heard.length),
            }),
            payload: heard.payload(),
            crc: fixed.crc,
        }) else {
            return;
        };
        // Where to catch the repeat: worked out once a packet (a search over the frame).
        let at = match self.answer_for {
            Some((pid, crc, at)) if (pid, crc) == (heard.pid, heard.crc) => at,
            _ => {
                let at = answer(
                    &repeat,
                    fixed.rate,
                    radio::MAX_ADVANCE_US,
                    Some(pid_at(fixed.address().len())),
                );
                self.answer_for = Some((heard.pid, heard.crc, at));
                at
            }
        };
        let Some(at) = at else {
            return;
        };
        radio::set_sync(at.sync.word);
        radio::set_path_delay(PathDelay::Advance(at.advance_us));
        radio::set_answer(Some(radio::Answer {
            wire: Wire::new(&frame),
            header: at.header,
            max_buf: at.max_buf,
        }));
        if queued.is_some() {
            self.ack_payload_out |= 1 << heard.pipe;
        }
        self.ack_rounds = 0;
        radio::set_window(radio::ACK_WINDOW);
        self.acking = true;
        self.sending = true;
        radio::send_now();
    }

    /// A receiver's window ended: the transmitter's repeat caught and answered (once: the
    /// transmitter moves on), or not; back to listening after the answer, or after a few
    /// empty windows (the transmitter gave up).
    fn receiver_round(&mut self, answered: bool) {
        if !self.acking {
            return;
        }
        // A window that answered nothing (it timed out, or caught another frame).
        if !answered {
            self.ack_rounds = self.ack_rounds.saturating_add(1);
        }
        if answered || self.ack_rounds >= ACK_ROUNDS {
            self.acking = false;
            radio::set_answer(None);
            radio::set_path_delay(PathDelay::Own);
            self.listen();
        }
    }
}

/// A frame heard while listening (the radio's interrupt).

#[esp_hal::ram]
pub(crate) fn heard(heard: Heard) {
    let now = radio::now();
    critical_section::with(|cs| {
        let mut state = STATE.borrow_ref_mut(cs);
        let Some(state) = state.as_mut() else {
            return;
        };
        if let Heard::Frame { bytes, rssi } = heard
            && state.role == Role::Receiver
        {
            state.receiver_heard(&bytes, rssi, now);
        }
    });
}

/// A window's end while sending (the radio's interrupt), with what the core finished since
/// the last.
pub(crate) fn window_end(windows: &[Option<Heard>], answered: bool) {
    let now = radio::now();
    critical_section::with(|cs| {
        let mut state = STATE.borrow_ref_mut(cs);
        let Some(state) = state.as_mut() else {
            return;
        };
        match state.role {
            Role::Transmitter => state.transmitter_round(windows, now),
            Role::Receiver => state.receiver_round(answered),
        }
    });
}

/// Starts the link: the radio's loop, driven by this module.
///
/// The radio is the one [`crate::start`] runs, under the same contract; the two do not run at
/// once. [`crate::stop`] ends it.
///
/// # Safety
/// As [`crate::start`]'s.
///
/// # Errors
/// [`Fault::Config`] when the settings are not ones an nRF24 takes, or ones this radio cannot
/// hear acknowledgements with (payloads after a 3-byte address whose first two bits differ:
/// [`crate::air::ack_sync`]); as [`crate::start`] otherwise.
#[expect(
    unsafe_code,
    reason = "the radio's contract, which `crate::start` states"
)]
pub unsafe fn start<H: Read + Write>(
    ble: &mut H,
    settings: &Settings<'_>,
    role: Role,
) -> Result<(), Fault> {
    if !settings.is_valid() {
        return Err(Fault::Config);
    }
    let listen = settings.layout().listen_sync().ok_or(Fault::Config)?;
    if settings.enhanced
        && settings.auto_ack
        && (0..4).any(|pid| {
            ack_sync(
                settings.address,
                pid,
                settings.rate,
                settings.crc,
                settings.dynamic_payload,
                settings.ack_payloads,
                settings.ack_len,
            )
            .is_none()
        })
    {
        return Err(Fault::Config);
    }
    let mut address = [0_u8; ADDRESS_LEN];
    address[..settings.address.len()].copy_from_slice(settings.address);
    let mut pipes = [0_u8; PIPES];
    pipes[..settings.pipes.len()].copy_from_slice(settings.pipes);
    let fixed = Fixed {
        address,
        width: settings.address.len(),
        pipes,
        pipe_count: settings.pipes.len(),
        rate: settings.rate,
        crc: settings.crc,
        enhanced: settings.enhanced,
        auto_ack: settings.auto_ack,
        dynamic_payload: settings.dynamic_payload,
        payload_len: settings.payload_len,
        ack_payloads: settings.ack_payloads,
        retries: settings.retries,
        retry_delay: settings.retry_delay,
        ack_len: settings.ack_len,
        rssi_floor: settings.rssi_floor,
    };
    critical_section::with(|cs| {
        *STATE.borrow_ref_mut(cs) = Some(State {
            fixed,
            role,
            sending: false,
            tx: Fifo::new(),
            rx: Fifo::new(),
            status: Status::default(),
            observe: Observe::default(),
            pid: 0,
            pid_used: false,
            current: None,
            ack: None,
            idle: 0,
            stamp: 0,
            last: [None; PIPES + 1],
            ack_payload_out: 0,
            acking: false,
            ack_rounds: 0,
            answer_for: None,
            listen,
        });
    });
    let started = radio::run(
        ble,
        &Engine {
            channel: settings.channel,
            rate: settings.rate,
            rx_window: radio::LISTEN_WINDOW,
            sync: listen.word,
            first: idle_wire(),
            listen: true,
            early_window: role == Role::Transmitter,
            driver: Driver::Esb,
        },
    );
    if started.is_err() {
        critical_section::with(|cs| *STATE.borrow_ref_mut(cs) = None);
    }
    started
}

/// Forgets the link: the radio stopped ([`crate::stop`]).
pub(crate) fn reset() {
    critical_section::with(|cs| *STATE.borrow_ref_mut(cs) = None);
}

/// Runs `f` on the started link.
fn with<T>(f: impl FnOnce(&mut State) -> T) -> Result<T, Error> {
    critical_section::with(|cs| {
        STATE
            .borrow_ref_mut(cs)
            .as_mut()
            .map(f)
            .ok_or(Error::NotStarted)
    })
}

fn queue(payload: &[u8], no_ack: bool, pipe: u8) -> Result<(), Error> {
    with(|state| {
        let fixed = state.fixed;
        if payload.len() > MAX_PAYLOAD
            || (!fixed.dynamic_payload && payload.len() != usize::from(fixed.payload_len))
        {
            return Err(Error::Length);
        }
        let mut bytes = [0_u8; MAX_PAYLOAD];
        bytes[..payload.len()].copy_from_slice(payload);
        let item = Outgoing {
            payload: bytes,
            len: u8::try_from(payload.len()).map_err(|_| Error::Length)?,
            no_ack,
            pipe,
        };
        if !state.tx.push(item) {
            return Err(Error::Full);
        }
        state.kick(radio::now(), false);
        Ok(())
    })?
}

/// Queues a packet (`W_TX_PAYLOAD`): a transmitter sends it, acknowledged if
/// [`Settings::auto_ack`].
///
/// # Errors
/// [`Error::Full`] with three waiting, [`Error::Length`] past [`MAX_PAYLOAD`] or, without
/// dynamic payloads, not [`Settings::payload_len`].
pub fn send(payload: &[u8]) -> Result<(), Error> {
    queue(payload, false, 0)
}

/// Queues a packet the receiver must not acknowledge (`W_TX_PAYLOAD_NOACK`).
///
/// # Errors
/// As [`send`]'s, and [`Error::Unsupported`] without Enhanced `ShockBurst`.
pub fn send_no_ack(payload: &[u8]) -> Result<(), Error> {
    if with(|state| state.fixed.enhanced)? {
        queue(payload, true, 0)
    } else {
        Err(Error::Unsupported)
    }
}

/// Queues the payload of a receiver's next acknowledgements on `pipe` (`W_ACK_PAYLOAD`).
///
/// Sent with each repeat of a packet on that pipe, it leaves the FIFO when the pipe's next
/// new packet comes. Pipe 0 is [`Settings::address`], `k` the `k`-th of [`Settings::pipes`].
///
/// # Errors
/// As [`send`]'s, and [`Error::Unsupported`] without [`Settings::ack_payloads`] or for a pipe
/// not set.
pub fn ack_payload(pipe: u8, payload: &[u8]) -> Result<(), Error> {
    if with(|state| state.fixed.ack_payloads && usize::from(pipe) <= state.fixed.pipe_count)? {
        queue(payload, false, pipe)
    } else {
        Err(Error::Unsupported)
    }
}

/// The RX FIFO's oldest payload (`R_RX_PAYLOAD`).
#[must_use]
pub fn receive() -> Option<Received> {
    with(|state| state.rx.pop()).ok().flatten()
}

/// What the transmitter heard of the last acknowledgement, taken.
#[must_use]
pub fn take_ack() -> Option<Ack> {
    with(|state| state.ack.take()).ok().flatten()
}

/// `STATUS` and the FIFOs (all clear before start).
#[must_use]
pub fn status() -> Status {
    with(|state| Status {
        tx_full: state.tx.is_full(),
        tx_empty: state.tx.is_empty(),
        rx_empty: state.rx.is_empty(),
        ..state.status
    })
    .unwrap_or_default()
}

/// Clears the flags set in `flags` (writing 1s to `STATUS`). Clearing `max_rt` sends the
/// packet at the TX FIFO's head again.
pub fn clear(flags: Status) {
    let _ = with(|state| {
        state.status.rx_dr &= !flags.rx_dr;
        state.status.tx_ds &= !flags.tx_ds;
        if flags.max_rt && state.status.max_rt {
            state.status.max_rt = false;
            state.kick(radio::now(), false);
        }
    });
}

/// `OBSERVE_TX`.
#[must_use]
pub fn observe() -> Observe {
    with(|state| state.observe).unwrap_or_default()
}

/// Empties the TX FIFO (`FLUSH_TX`), the packet in flight with it.
pub fn flush_tx() {
    let _ = with(|state| {
        state.tx.clear();
        state.current = None;
        state.next_pid();
        state.ack_payload_out = 0;
    });
}

/// Empties the RX FIFO (`FLUSH_RX`).
pub fn flush_rx() {
    let _ = with(|state| state.rx.clear());
}

/// Switches sides (`PRIM_RX`): what is in flight is dropped, the FIFOs kept.
///
/// # Errors
/// [`Error::NotStarted`].
pub fn set_role(role: Role) -> Result<(), Error> {
    with(|state| {
        if state.role == role {
            return;
        }
        state.role = role;
        state.current = None;
        state.acking = false;
        radio::set_answer(None);
        radio::set_path_delay(match role {
            Role::Transmitter => PathDelay::None,
            Role::Receiver => PathDelay::Own,
        });
        state.ack_payload_out = 0;
        state.last = [None; PIPES + 1];
        state.listen();
        state.kick(radio::now(), false);
    })
}

/// Moves to `channel` (`RF_CH`, 0 to 125), and resets the lost count. The synthesiser takes
/// it at the radio's next event.
///
/// # Errors
/// [`Error::Unsupported`] for a channel above 125.
pub fn set_channel(channel: u8) -> Result<(), Error> {
    with(|state| {
        if radio::set_channel(channel) {
            state.observe.lost = 0;
            Ok(())
        } else {
            Err(Error::Unsupported)
        }
    })?
}
