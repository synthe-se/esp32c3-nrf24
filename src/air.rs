//! nRF24L01+ frames as they go on air.
//!
//! Two layouts, both of the nRF24L01+'s product specification (§7.3):
//!
//! - **`ShockBurst`** (auto acknowledgement and dynamic payloads off): preamble, address,
//!   payload, CRC;
//! - **Enhanced `ShockBurst`**: preamble, address, a 9-bit packet control field (payload
//!   length, packet id, no-acknowledgement flag), payload, CRC. The field shifts what follows
//!   off byte boundaries: the CRC is computed over bits, and the frame padded to whole bytes.
//!
//! Plain Rust, tested on the host.

/// Address bytes: five, the nRF24's default width.
pub const ADDRESS_LEN: usize = 5;
/// The longest payload an nRF24 takes.
pub const MAX_PAYLOAD: usize = 32;
/// The longest frame: preamble, address, packet control field (9 bits, padded), payload, CRC.
pub const MAX_FRAME: usize = 1 + ADDRESS_LEN + 2 + MAX_PAYLOAD + 2;

/// How a frame is checked: the nRF24's CRC is one or two bytes, or none (`ShockBurst` only).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Crc {
    /// No CRC.
    None,
    /// CRC-8, polynomial 0x07, initial value 0xFF.
    One,
    /// CRC-16-CCITT, polynomial 0x1021, initial value 0xFFFF.
    Two,
}

/// Enhanced `ShockBurst`'s packet control field, but for the length (the payload's).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Control {
    /// The packet id, 0 to 3: a receiver drops a frame whose id and CRC repeat the last one's
    /// (and acknowledges it again). Step it for each new payload.
    pub pid: u8,
    /// Whether the receiver must not acknowledge it (the nRF24's `W_TX_PAYLOAD_NOACK`).
    pub no_ack: bool,
    /// The length field as sent: `None` for the payload's (dynamic payloads). With static
    /// payloads an nRF24L01+ sends [`STATIC_LENGTH_FIELD`] whatever the length.
    pub length: Option<u8>,
}

/// The length field of an nRF24L01+'s frames with static payloads (`EN_DPL` off).
///
/// 0x33 at every length, seen on the bench from a genuine chip (4, 8 and 32 bytes), in its
/// acknowledgements too. A receiver with static payloads ignores it, but the CRC covers it.
pub const STATIC_LENGTH_FIELD: u8 = 0x33;

/// What a frame carries and how.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packet<'a> {
    /// The address, 3 to 5 bytes, on-air order (the nRF24's `TX_ADDR` read backwards).
    pub address: &'a [u8],
    /// The packet control field: `Some` for Enhanced `ShockBurst`, `None` for `ShockBurst`.
    pub control: Option<Control>,
    /// The payload, 0 to [`MAX_PAYLOAD`] bytes.
    pub payload: &'a [u8],
    /// The CRC.
    pub crc: Crc,
}

/// Bits written most significant first into a frame's bytes.
struct Bits {
    bytes: [u8; MAX_FRAME],
    len: usize,
}

/// A word's low 32 bits.
const fn low_word(wide: u64) -> u32 {
    let [.., a, b, c, d] = wide.to_be_bytes();
    u32::from_be_bytes([a, b, c, d])
}

impl Bits {
    const fn new() -> Self {
        Self {
            bytes: [0; MAX_FRAME],
            len: 0,
        }
    }

    /// Writes the `count` (up to 32) low bits of `value`, the most significant first.
    #[cfg_attr(feature = "esp32c3", esp_hal::ram)]
    fn push(&mut self, value: u32, count: usize) {
        if count == 0 {
            return;
        }
        // The bits at the top of a 40-bit field that starts on the current byte.
        let top = u64::from(value) << (64 - count) >> 24;
        let wide = top >> (self.len % 8);
        let first = self.len / 8;
        for (at, slot) in self.bytes.iter_mut().skip(first).take(5).enumerate() {
            // The byte at its place.
            *slot |= (wide >> (32 - 8 * at)).to_le_bytes()[0];
        }
        self.len += count;
    }

    /// Appends the first `count` bits of `bytes` (each byte most significant bit first), a
    /// byte at a time; what does not fit is dropped.
    #[cfg_attr(feature = "esp32c3", esp_hal::ram)]
    fn append(&mut self, bytes: &[u8], count: usize) {
        let shift = self.len % 8;
        for (at, &byte) in bytes.iter().enumerate().take(count.div_ceil(8)) {
            let take = (count - 8 * at).min(8);
            let byte = byte
                & !(0xFF_u8
                    .checked_shr(u32::try_from(take).unwrap_or(8))
                    .unwrap_or(0));
            let index = self.len / 8;
            if let Some(slot) = self.bytes.get_mut(index) {
                *slot |= byte >> shift;
            }
            if shift != 0
                && let Some(slot) = self.bytes.get_mut(index + 1)
            {
                *slot |= byte << (8 - shift);
            }
            self.len += take;
        }
        self.len = self.len.min(8 * MAX_FRAME);
    }

    /// The `count` bits (up to 32) from `index`, the first the most significant.
    #[cfg_attr(feature = "esp32c3", esp_hal::ram)]
    fn take(&self, index: usize, count: usize) -> u32 {
        let mut wide = 0_u64;
        for at in index / 8..index / 8 + 5 {
            wide = wide << 8 | u64::from(self.bytes.get(at).copied().unwrap_or(0));
        }
        let word = low_word(wide >> (8 - index % 8));
        word.checked_shr(u32::try_from(32 - count).unwrap_or(32))
            .unwrap_or(0)
    }

    /// The bit at `index`.
    #[cfg_attr(feature = "esp32c3", esp_hal::ram)]
    fn get(&self, index: usize) -> bool {
        self.bytes
            .get(index / 8)
            .is_some_and(|byte| byte & (0x80 >> (index % 8)) != 0)
    }
}

/// A frame as it goes on air, first byte first, each byte most significant bit first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    bytes: [u8; MAX_FRAME],
    len: u8,
    /// Bits of the frame proper, from the preamble's first; the rest of the last byte is
    /// padding.
    bits: u16,
}

impl Frame {
    /// The frame carrying `payload` to `address` (on-air order: the byte sent first first, which
    /// is the *last* byte of the nRF24's `TX_ADDR` register). `None` past [`MAX_PAYLOAD`].
    #[must_use]
    pub fn new(address: [u8; ADDRESS_LEN], payload: &[u8]) -> Option<Self> {
        if payload.len() > MAX_PAYLOAD {
            return None;
        }
        let mut bytes = [0_u8; MAX_FRAME];
        let end = 1 + ADDRESS_LEN + payload.len();
        bytes[0] = preamble(address);
        bytes[1..=ADDRESS_LEN].copy_from_slice(&address);
        bytes[1 + ADDRESS_LEN..end].copy_from_slice(payload);
        let crc = crc16(&bytes[1..end]);
        bytes[end..end + 2].copy_from_slice(&crc.to_be_bytes());
        Some(Self {
            bytes,
            len: u8::try_from(end + 2).ok()?,
            bits: u16::try_from((end + 2) * 8).ok()?,
        })
    }

    /// The frame of `packet`, in either layout. `None` when the address is not 3 to 5 bytes,
    /// the payload longer than [`MAX_PAYLOAD`], the packet id past 3, or Enhanced
    /// `ShockBurst` asked without a CRC (the nRF24 requires one).
    #[must_use]
    #[cfg_attr(feature = "esp32c3", esp_hal::ram)]
    pub fn build(packet: &Packet<'_>) -> Option<Self> {
        let Packet {
            address,
            control,
            payload,
            crc,
        } = *packet;
        if !(3..=ADDRESS_LEN).contains(&address.len())
            || payload.len() > MAX_PAYLOAD
            || control.is_some_and(|control| control.pid > 3 || crc == Crc::None)
        {
            return None;
        }
        let mut bits = Bits::new();
        bits.push(u32::from(preamble_for(address.first().copied()?)), 8);
        let covered_from = bits.len;
        for &byte in address {
            bits.push(u32::from(byte), 8);
        }
        if let Some(control) = control {
            let length = match control.length {
                Some(length) => length,
                None => u8::try_from(payload.len()).ok()?,
            };
            if length > 0x3F {
                return None;
            }
            bits.push(u32::from(length), 6);
            bits.push(u32::from(control.pid), 2);
            bits.push(u32::from(control.no_ack), 1);
        }
        for &byte in payload {
            bits.push(u32::from(byte), 8);
        }
        let covered = covered_from..bits.len;
        match crc {
            Crc::None => {}
            Crc::One => {
                let value = crc8_bits(covered.map(|index| bits.get(index)));
                bits.push(u32::from(value), 8);
            }
            Crc::Two => {
                let value = crc16_bits(covered.map(|index| bits.get(index)));
                bits.push(u32::from(value), 16);
            }
        }
        Some(Self {
            bytes: bits.bytes,
            len: u8::try_from(bits.len.div_ceil(8)).ok()?,
            bits: u16::try_from(bits.len).ok()?,
        })
    }

    /// The same frame ending on a byte boundary: its padding moved before the preamble, as
    /// bits that carry on the preamble's alternation. A receiver syncs on the preamble and the
    /// address wherever they start, so it reads the same frame; a sender stops on the frame's
    /// last bit, which brings what answers it (an acknowledgement, 130 µs later) earlier by
    /// up to 7 bits.
    #[must_use]
    pub fn end_aligned(&self) -> Self {
        let shift = (8 - usize::from(self.bits) % 8) % 8;
        if shift == 0 {
            return *self;
        }
        let mut out = Bits::new();
        // The preamble's first bit is its first byte's high bit; before it, the opposite.
        let first = self.bytes[0] >> 7;
        for at in 0..shift {
            let bit = (u32::from(first) + u32::try_from(shift - at).unwrap_or(0)) & 1;
            out.push(bit, 1);
        }
        let source = Bits {
            bytes: self.bytes,
            len: usize::from(self.bits),
        };
        for at in 0..usize::from(self.bits) {
            out.push(u32::from(source.get(at)), 1);
        }
        Self {
            bytes: out.bytes,
            len: u8::try_from(out.len.div_ceil(8)).unwrap_or(self.len),
            bits: u16::try_from(out.len).unwrap_or(self.bits),
        }
    }

    /// The frame's bytes.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }

    /// Bits of the frame proper, from the preamble's first: the last byte's rest is padding.
    #[must_use]
    pub const fn bits(&self) -> usize {
        self.bits as usize
    }

    /// The 32 bits from bit `start`, as a sync word (first on air first).
    #[cfg_attr(feature = "esp32c3", esp_hal::ram)]
    pub(crate) fn window(&self, start: usize) -> [u8; 4] {
        let mut wide = 0_u64;
        for at in start / 8..start / 8 + 5 {
            wide = wide << 8 | u64::from(self.bytes.get(at).copied().unwrap_or(0));
        }
        // The stretch's 32 bits.
        low_word(wide >> (8 - start % 8)).to_be_bytes()
    }
}

/// The nRF24's data rates the Bluetooth radio also has: 1 and 2 Mbit/s. (Its 250 kbit/s has no
/// Bluetooth counterpart.)
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Rate {
    /// 1 Mbit/s, the nRF24's `RF_DR` 0 (Bluetooth's LE 1M).
    #[default]
    Mbps1,
    /// 2 Mbit/s, the nRF24's `RF_DR_HIGH` (Bluetooth's LE 2M).
    Mbps2,
}

/// 32 bits of a frame as the core's sync word: where they start (bits from the preamble's
/// first) and the bits, first on air first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sync {
    /// The first bit's place in the frame.
    pub start: u16,
    /// The bits, first on air first.
    pub word: [u8; 4],
}

/// What a receiver expects of a frame: its address, layout and check.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout<'a> {
    /// The address, 3 to 5 bytes, on-air order: pipe 0's.
    pub address: &'a [u8],
    /// Pipes 1 to 5, up to five: each one's last address byte on air (its least significant,
    /// the nRF24's `RX_ADDR_P2` to `P5`), the others the address's. Empty: pipe 0 only.
    pub pipes: &'a [u8],
    /// Enhanced `ShockBurst` (a packet control field) or `ShockBurst`.
    pub enhanced: bool,
    /// The payload's length when fixed: `ShockBurst`'s always, Enhanced `ShockBurst`'s
    /// without dynamic payloads (the nRF24's `RX_PW_Px`). `None`: the control field's length.
    pub payload_len: Option<u8>,
    /// The CRC.
    pub crc: Crc,
}

/// A frame received, its CRC checked.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Decoded {
    payload: [u8; MAX_PAYLOAD],
    len: u8,
    /// The packet id (0 for `ShockBurst`).
    pub pid: u8,
    /// Whether the sender asked for no acknowledgement (always for `ShockBurst`).
    pub no_ack: bool,
    /// The frame's CRC: with the id, how a receiver tells a repeat (0 without a CRC).
    pub crc: u16,
    /// The packet control field's length as sent (`Enhanced ShockBurst`; 0 otherwise): with
    /// static payloads, not the payload's.
    pub length: u8,
    /// The pipe it came on (`RX_P_NO`): 0 for the address, `k` for the `k`-th of [`Layout::pipes`].
    pub pipe: u8,
}

impl Decoded {
    /// The payload.
    #[must_use]
    pub fn payload(&self) -> &[u8] {
        &self.payload[..usize::from(self.len)]
    }
}

/// Where a frame's packet control field starts: past the preamble and the address.
const fn field_start(width: usize) -> usize {
    8 + 8 * width
}

/// The packet id's first bit in a frame with a `width`-byte address.
#[must_use]
pub const fn pid_at(width: usize) -> usize {
    field_start(width) + 6
}

impl Layout<'_> {
    /// Whether an nRF24 could send this: 3 to 5 address bytes, at most [`MAX_PAYLOAD`], a CRC
    /// for Enhanced `ShockBurst`, a fixed length for `ShockBurst`; at most five more pipes, no
    /// two the same.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        (3..=ADDRESS_LEN).contains(&self.address.len())
            && self.pipes.len() < 6
            && self
                .lasts()
                .enumerate()
                .all(|(at, last)| self.lasts().take(at).all(|earlier| earlier != last))
            && self
                .payload_len
                .is_none_or(|len| usize::from(len) <= MAX_PAYLOAD)
            && if self.enhanced {
                self.crc != Crc::None
            } else {
                self.payload_len.is_some()
            }
    }

    const fn crc_bits(&self) -> usize {
        match self.crc {
            Crc::None => 0,
            Crc::One => 8,
            Crc::Two => 16,
        }
    }

    /// The longest frame of this layout, in bits.
    #[must_use]
    pub fn max_bits(&self) -> usize {
        let payload = self.payload_len.map_or(MAX_PAYLOAD, usize::from);
        field_start(self.address.len())
            + if self.enhanced { 9 } else { 0 }
            + 8 * payload
            + self.crc_bits()
    }

    /// The last address byte of each pipe, pipe 0's first.
    fn lasts(&self) -> impl Iterator<Item = u8> + '_ {
        self.address.last().into_iter().chain(self.pipes).copied()
    }

    /// The preamble and the address, the part of every frame a receiver knows: without the
    /// address's last byte when the pipes differ there.
    #[cfg_attr(feature = "esp32c3", esp_hal::ram)]
    fn prefix(&self) -> Bits {
        let shared = self.address.len() - usize::from(!self.pipes.is_empty());
        let mut bits = Bits::new();
        if let Some(&first) = self.address.first() {
            bits.push(u32::from(preamble_for(first)), 8);
        }
        for &byte in self.address.get(..shared).unwrap_or_default() {
            bits.push(u32::from(byte), 8);
        }
        bits
    }

    /// The sync a listening receiver uses.
    ///
    /// The core reads, after its sync, two header bytes and as many bytes more as the second
    /// one says (least significant bit first): a frame whose bits there say too few is cut
    /// short. And the radio syncs better the more of the preamble it has before its sync
    /// word. On the bench, frames heard of 300 (−47 dBm, three runs each), by the sync's first
    /// bit: 0, 278 to 290; 3 and 4, 285 to 298; 5 and 6, 295 to 299; 7 and 8, 299 to 300.
    ///
    /// So the sync starts as far into the frame as the frame's known part (the preamble and
    /// the address) allows while every frame of this layout is read whole: any length, id and
    /// no-acknowledgement flag, the payload's and the CRC's bits (unknown) counted as zeros,
    /// which say the fewest bytes. A layout no start reads whole gets the start that reads
    /// the most kinds of frame whole, the furthest among equals.
    #[must_use]
    pub fn listen_sync(&self) -> Option<Sync> {
        if !self.is_valid() {
            return None;
        }
        let prefix = self.prefix();
        let known = prefix.len;
        let prefix = Frame {
            bytes: prefix.bytes,
            len: 0,
            bits: u16::try_from(known).ok()?,
        };
        // The one that reads the most kinds of frame whole; then the shortest receptions on
        // average over the kinds, every length as likely (the radio is deaf until one ends,
        // and a receiver answers no sooner); then the furthest start, the most bits before
        // the sync. On the bench, a sync from the frame's first bit is caught as well as one
        // three bits in.
        let start = (0..=known.checked_sub(32)?).max_by_key(|&start| {
            let (whole, reach) = self.frame_kinds().fold(
                (0_usize, 0_usize),
                |(whole, reach), (last, len, pid, no_ack)| {
                    let head = self.head(last, len, pid, no_ack);
                    (
                        whole + usize::from(self.read_whole(start, &head, len)),
                        reach.saturating_add(Self::reach(start, &head, true).unwrap_or(usize::MAX)),
                    )
                },
            );
            (whole, usize::MAX - reach, start)
        })?;
        Some(Sync {
            start: u16::try_from(start).ok()?,
            word: prefix.window(start),
        })
    }

    /// Every (pipe's last address byte, payload length, id, no-acknowledgement flag) a frame
    /// of this layout can have.
    fn frame_kinds(&self) -> impl Iterator<Item = (u8, usize, u8, bool)> + '_ {
        let lens = self
            .payload_len
            .map_or(0..=MAX_PAYLOAD, |len| usize::from(len)..=usize::from(len));
        let ids = if self.enhanced { 3 } else { 0 };
        self.lasts().flat_map(move |last| {
            lens.clone().flat_map(move |len| {
                (0..=ids).flat_map(move |pid| {
                    [false, true]
                        .into_iter()
                        .filter(move |&no_ack| self.enhanced || no_ack)
                        .map(move |no_ack| (last, len, pid, no_ack))
                })
            })
        })
    }

    /// Whether a core synced from bit `start` reads a whole frame that begins with `head`
    /// ([`Self::head`]) and carries `len` payload bytes, its payload and CRC bits all zeros
    /// (the fewest bytes its header can say).
    fn read_whole(&self, start: usize, head: &Bits, len: usize) -> bool {
        let total = head.len + 8 * len + self.crc_bits();
        Self::reach(start, head, false).is_some_and(|reach| reach >= total)
    }

    /// A frame's first bits, up to its payload (left zeros): preamble, address (its last byte
    /// `last`, the pipe's), control field.
    fn head(&self, last: u8, len: usize, pid: u8, no_ack: bool) -> Bits {
        let mut bits = Bits::new();
        if let Some(&first) = self.address.first() {
            bits.push(u32::from(preamble_for(first)), 8);
        }
        let width = self.address.len();
        for &byte in self.address.get(..width - 1).unwrap_or_default() {
            bits.push(u32::from(byte), 8);
        }
        bits.push(u32::from(last), 8);
        if self.enhanced {
            // The length field as sent: with static payloads, the nRF24L01+'s constant.
            let field = if self.payload_len.is_some() {
                usize::from(STATIC_LENGTH_FIELD)
            } else {
                len
            };
            bits.push(u32::try_from(field).unwrap_or(0), 6);
            bits.push(u32::from(pid), 2);
            bits.push(u32::from(no_ack), 1);
        }
        bits
    }

    /// Where a reception synced from bit `start` ends (bits from the frame's start), the frame's
    /// first bits in `bits`: as far as the length byte the core reads 40 bits after the sync
    /// says, past the two header bytes. Air bit `start + 40 + k` is the byte's bit `k`, so the
    /// payload's, unknown, are its high bits: `worst` counts them set (the longest), else clear
    /// (the shortest, which still tells whether a frame is read whole whatever its payload).
    fn reach(start: usize, bits: &Bits, worst: bool) -> Option<usize> {
        let frame = Frame {
            bytes: bits.bytes,
            len: 0,
            bits: u16::try_from(start + 48).ok()?,
        };
        let [_, length, ..] = frame.window(start + 32);
        let mut length = length.reverse_bits();
        if worst {
            for k in 0..8 {
                if start + 40 + k >= bits.len {
                    length |= 1 << k;
                }
            }
        }
        Some(8 * usize::from(length) + start + 48)
    }

    /// The frame whose bits after `sync` the core kept in `after` (air order: each byte most
    /// significant bit first), if its CRC holds. A sync found in the address more than once
    /// (an address of repeated bytes) is tried at each place.
    #[must_use]
    #[cfg_attr(feature = "esp32c3", esp_hal::ram)]
    pub fn decode(&self, sync: Sync, after: &[u8]) -> Option<Decoded> {
        if !self.is_valid() {
            return None;
        }
        let prefix = self.prefix();
        let known = prefix.len;
        let prefix_frame = Frame {
            bytes: prefix.bytes,
            len: 0,
            bits: u16::try_from(known).ok()?,
        };
        let declared = usize::from(sync.start);
        (0..=known.saturating_sub(32))
            .filter(|&start| start == declared || prefix_frame.window(start) == sync.word)
            .find_map(|start| self.parse(&prefix, start + 32, after))
    }

    /// The frame from its first `known` bits (ours) and the bits the core kept after them.
    #[cfg_attr(feature = "esp32c3", esp_hal::ram)]
    fn parse(&self, prefix: &Bits, known: usize, after: &[u8]) -> Option<Decoded> {
        let mut bits = Bits::new();
        bits.append(&prefix.bytes, known);
        bits.append(after, (8 * after.len()).min(8 * MAX_FRAME - known) / 8 * 8);
        let mut reader = Reader { bits: &bits, at: 8 };
        let width = self.address.len();
        for &byte in self.address.get(..width - 1)? {
            if reader.read(8)? != u32::from(byte) {
                return None;
            }
        }
        let last = reader.read(8)?;
        let pipe = self.lasts().position(|byte| u32::from(byte) == last)?;
        let (field_len, pid, no_ack) = if self.enhanced {
            let len = reader.read(6)?;
            let pid = reader.read(2)?;
            let no_ack = reader.read(1)? != 0;
            (Some(len), pid, no_ack)
        } else {
            (None, 0, true)
        };
        let len = match self.payload_len {
            Some(len) => usize::from(len),
            None => usize::try_from(field_len?).ok()?,
        };
        if len > MAX_PAYLOAD {
            return None;
        }
        let mut payload = [0_u8; MAX_PAYLOAD];
        for byte in &mut payload[..len] {
            *byte = u8::try_from(reader.read(8)?).ok()?;
        }
        let covered = 8..reader.at;
        let crc = match self.crc {
            Crc::None => 0,
            Crc::One => {
                let ours = crc8_over(&bits, covered);
                if reader.read(8)? != u32::from(ours) {
                    return None;
                }
                u16::from(ours)
            }
            Crc::Two => {
                let ours = crc16_over(&bits, covered);
                if reader.read(16)? != u32::from(ours) {
                    return None;
                }
                ours
            }
        };
        Some(Decoded {
            payload,
            len: u8::try_from(len).ok()?,
            pid: u8::try_from(pid).ok()?,
            no_ack,
            crc,
            pipe: u8::try_from(pipe).ok()?,
            length: field_len
                .and_then(|len| u8::try_from(len).ok())
                .unwrap_or(0),
        })
    }
}

/// Bits read in order from a frame.
struct Reader<'a> {
    bits: &'a Bits,
    at: usize,
}

impl Reader<'_> {
    /// The next `count` bits, the first the most significant; `None` past the frame's end.
    #[cfg_attr(feature = "esp32c3", esp_hal::ram)]
    fn read(&mut self, count: usize) -> Option<u32> {
        if self.at + count > self.bits.len {
            return None;
        }
        let value = self.bits.take(self.at, count);
        self.at += count;
        Some(value)
    }
}

/// How a receiver catches a transmitter's repeat to answer it when an nRF24 waits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Answer {
    /// The sync, taken from the repeat itself.
    pub sync: Sync,
    /// The two bytes after the sync in the repeat (air order): the header the core reads,
    /// checked exactly (the sync is not: the radio allows it a few bits wrong).
    pub header: [u8; 2],
    /// The most bytes the core takes after the header (`RXMAXBUF`): one fewer than the
    /// header's length byte says, so that the reception ends there (`LEN_ERR`); that byte
    /// itself when it is 0 or 1 (a limit of 0 is none: nothing cuts the reception).
    pub max_buf: u8,
    /// How much earlier than usual the answer must start, µs.
    pub advance_us: u8,
}

/// Microseconds from the end of the reception that caught a repeat to the end of the repeat.
///
/// The ones for an answer that comes when an nRF24 transmitter listens, for a reception
/// `whole` (the header's length byte 0 or 1: nothing cuts it, and it ends after the header,
/// that many bytes and a 3-byte CRC) or cut after its header; `None` where none was measured.
///
/// Measured on the bench, 40 packets a point, at `ARD`s of 250 µs and 1 ms, the ranges kept
/// inside what worked at both:
/// - 1 Mbit/s, cut: 16 to 80 worked at 1 ms, 48 to 80 at 250 µs (the transmitter then stops
///   listening sooner), 8, 40 and 96 did not;
/// - 1 Mbit/s, whole (length 0): 47 to 79 worked at both, 39 did not at 250 µs, 87 lost some;
/// - 2 Mbit/s, cut: 40 to 56 worked at both, 32 lost a quarter, 64 all.
#[must_use]
pub const fn answer_lead_us(rate: Rate, whole: bool) -> Option<core::ops::RangeInclusive<usize>> {
    match (rate, whole) {
        (Rate::Mbps1, false) => Some(52..=76),
        (Rate::Mbps1, true) => Some(48..=76),
        (Rate::Mbps2, false) => Some(42..=54),
        (Rate::Mbps2, true) => None,
    }
}

/// Bits by which a sync differs, at least, from every stretch of its frame before it. The
/// core syncs on the first stretch that matches (its correlator allows a few bits wrong): one
/// before the sync's own place would cut the frame elsewhere, its header the wrong bytes.
const SYNC_DISTANCE: u32 = 4;

/// Where to catch the repeat of `frame` (the transmitter sends it again, bit for bit, when no
/// acknowledgement came) so that the answer comes on time; `None` when no place does.
///
/// An nRF24 transmitter listens from 130 µs after its frame and gives up when no address comes
/// within 250 µs (product specification, §7.4.2), far sooner than the core can start an
/// event; but in a sending event the core sends again a fixed turnaround after what its window
/// received. So the sync is taken where the reception it starts, cut after its header or whole,
/// ends [`answer_lead_us`] before the frame's end; an answer that would come late is advanced
/// by up to `max_advance_us`.
///
/// Among those places, only the ones whose word differs from every stretch before it by four
/// bits at least (the core then syncs there and nowhere earlier); first the ones whose header
/// holds the packet id at `pid_at`, which the next packet changes (its frame cannot pass for
/// this one's repeat: the transmitter takes any acknowledgement); then an answer on time
/// unadvanced; then the one nearest the middle of the range.
#[must_use]
pub fn answer(
    frame: &Frame,
    rate: Rate,
    max_advance_us: u8,
    pid_at: Option<usize>,
) -> Option<Answer> {
    let bits = frame.bits();
    let last = bits.checked_sub(48)?;
    // Every 32-bit stretch, by its first bit.
    let mut words = [0_u32; MAX_FRAME * 8];
    let mut word = 0_u32;
    for at in 0..bits {
        let bit = frame
            .bytes
            .get(at / 8)
            .map_or(0, |byte| byte >> (7 - at % 8) & 1);
        word = word << 1 | u32::from(bit);
        if let Some(start) = (at + 1).checked_sub(32) {
            words[start] = word;
        }
    }
    let per_us = match rate {
        Rate::Mbps1 => 1,
        Rate::Mbps2 => 2,
    };
    let cut = answer_lead_us(rate, false);
    let whole = answer_lead_us(rate, true);
    // A place that answers on time: its reception's limit, the advance, and its rank (the
    // packet id checked, then an answer unadvanced, then nearest the middle of the range)
    // packed in a word.
    let place = |start: usize| -> Option<(u32, u8, usize)> {
        // The length byte, as the core reads it (first bit on air the least significant).
        // From 2, a limit one below cuts the reception after the header; below, nothing does
        // (a limit of 0 is none), and it ends after the header, that many bytes and a CRC.
        let len = words[start + 16].to_be_bytes()[3].reverse_bits();
        let (range, received, max_buf) = if len < 2 {
            (whole.as_ref()?, start + 72 + 8 * usize::from(len), len)
        } else {
            (cut.as_ref()?, start + 48, len - 1)
        };
        let lead = bits.checked_sub(received)? / per_us;
        let middle = (range.start() + range.end()) / 2;
        let advance = if lead < *range.start() {
            (middle - lead).min(usize::from(max_advance_us))
        } else {
            0
        };
        if !range.contains(&(lead + advance)) {
            return None;
        }
        // The packet id in the bytes checked exactly: the next packet's differs.
        let pid = pid_at.is_some_and(|at| start + 32 <= at && at + 2 <= start + 48);
        let off = u32::try_from((lead + advance).abs_diff(middle))
            .ok()?
            .min(0xFFFF);
        let rank = u32::from(pid) << 17 | u32::from(advance == 0) << 16 | (0xFFFF - off);
        Some((rank, max_buf, advance))
    };
    // The places, best first (the earliest of equals).
    let mut ranked = [(0_u32, 0_u16); MAX_FRAME * 8];
    let mut count = 0;
    for start in 0..=last {
        if let Some((rank, ..)) = place(start)
            && let (Some(slot), Ok(start)) = (ranked.get_mut(count), u16::try_from(start))
        {
            *slot = (rank, start);
            count += 1;
        }
    }
    let ranked = &mut ranked[..count];
    ranked.sort_unstable_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
    // The first the core would not sync on before its place: it syncs on the first stretch
    // that matches, so none before may come within [`SYNC_DISTANCE`] bits of its word. A
    // stretch that matched an earlier one is likely followed by one that matches the stretch
    // after it (a payload that repeats itself): that one is looked at first.
    let mut twin: Option<(usize, usize)> = None;
    let &(_, start) = ranked.iter().find(|&&(_, start)| {
        let start = usize::from(start);
        let own = words[start];
        let hint = twin
            .and_then(|(rejected, earlier)| (earlier + start).checked_sub(rejected))
            .filter(|&earlier| earlier < start);
        if hint.is_some_and(|earlier| near(words[earlier] ^ own)) {
            return false;
        }
        let earlier = words[..start]
            .iter()
            .position(|&earlier| near(earlier ^ own));
        if let Some(earlier) = earlier {
            twin = Some((start, earlier));
        }
        earlier.is_none()
    })?;
    let (_, max_buf, advance) = place(usize::from(start))?;
    let [first, second] = words[usize::from(start) + 16].to_be_bytes()[2..] else {
        return None;
    };
    Some(Answer {
        sync: Sync {
            start,
            word: words[usize::from(start)].to_be_bytes(),
        },
        header: [first, second],
        max_buf,
        advance_us: u8::try_from(advance).ok()?,
    })
}

/// Whether two words that differ by `difference` are within [`SYNC_DISTANCE`] bits: its bits
/// cleared one by one (no bit count instruction on the chip).
const fn near(mut difference: u32) -> bool {
    let mut left = SYNC_DISTANCE;
    while left > 0 {
        if difference == 0 {
            return true;
        }
        difference &= difference - 1;
        left -= 1;
    }
    false
}

/// How a sender waiting for an acknowledgement syncs on it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AckSync {
    /// The sync word.
    pub sync: Sync,
    /// Whether the word changes with the packet id (a new word each packet).
    pub per_pid: bool,
    /// Whether the two bytes after it are the control field's rest (the length's low five
    /// bits, the id, the no-ack flag) and the payload's first byte.
    pub header: bool,
    /// The two bytes after it in the empty acknowledgement: with `header`, the field's rest
    /// and the CRC's first eight bits; with `exact`, the CRC.
    pub empty: [u8; 2],
    /// Whether the acknowledgement is empty for sure and `empty` its CRC: checked.
    pub exact: bool,
    /// Without `header`, with a payload expected: the bit, in the two bytes after the sync,
    /// where its first byte begins (the length in the sync), if that byte is whole there.
    pub first_at: Option<u8>,
}

/// Whether a sync, which the core sends as its access address before every frame it sends
/// (after a preamble whose last bit is the opposite of the sync's first), holds `address`
/// whole: an nRF24 that hears it there takes what follows for a frame, and misses the real one
/// behind it.
fn exposes(word: u32, address: &[u8]) -> bool {
    let width = 8 * address.len();
    if width > 33 {
        return false;
    }
    let wanted = address
        .iter()
        .fold(0_u64, |bits, &byte| bits << 8 | u64::from(byte));
    let sent = u64::from(!word >> 31 & 1) << 32 | u64::from(word);
    let mask = (1_u64 << width) - 1;
    (0..=33 - width).any(|shift| (sent >> shift) & mask == wanted)
}

/// The sync on the acknowledgement of a packet with id `pid`: `None` when it cannot be had.
///
/// With `payloads` (`EN_ACK_PAY`), an acknowledgement may carry one, of `ack_len` bytes where
/// the sync must know it; without, it is empty. With static payloads (not `dynamic`), its
/// length field is [`STATIC_LENGTH_FIELD`], as in every frame.
///
/// The core listens from a fixed time after it stops sending, and an nRF24 answers 130 µs
/// after a frame's end. Frames are sent [`Frame::end_aligned`] and folded into the core's
/// CRC ([`fold_into_core_crc`]), so the core stops where they end. Measured on the bench
/// before that fold, 150 packets a point, the transmitter's retransmissions by the sync's
/// first bit: at 1 Mbit/s, none heard from bits 9 and 13, 90 to 180 from bit 17, at most 2
/// from bits 21 to 37; at 2 Mbit/s, none from bits 21 and 25, 30 to 34 from 29 and 33. With
/// it, the acknowledgement comes 24 bits sooner: heard from bit 9 at both rates (0 to 2
/// retransmissions in 150). And the sync holds none of the payload's bits, which the sender
/// does not know, nor the whole address: the core sends its sync before each frame, where an
/// nRF24 would take it for the frame's start.
///
/// With payloads, the sync is the address's last 31 bits and the length's highest: one sync
/// for every acknowledgement up to 31 bytes, whatever its id, the two bytes after it the field's
/// rest and the payload's first byte. Otherwise (or where that sync would hold the address)
/// it takes in the control field, so the length must be the expected one and the id changes
/// it, or the CRC of an empty acknowledgement: from bit 25 at 1 Mbit/s, 33 at 2 Mbit/s, or as
/// late as the payload allows.
#[must_use]
pub fn ack_sync(
    address: &[u8],
    pid: u8,
    rate: Rate,
    crc: Crc,
    dynamic: bool,
    payloads: bool,
    ack_len: u8,
) -> Option<AckSync> {
    let width = address.len();
    let len = if payloads { usize::from(ack_len) } else { 0 };
    let length = (!dynamic).then_some(STATIC_LENGTH_FIELD);
    let frame = Frame::build(&Packet {
        address,
        control: Some(Control {
            pid,
            no_ack: false,
            length,
        }),
        payload: [0_u8; MAX_PAYLOAD].get(..len)?,
        crc,
    })?;
    let empty = Frame::build(&Packet {
        address,
        control: Some(Control {
            pid,
            no_ack: false,
            length,
        }),
        payload: &[],
        crc,
    })?;
    let after = |start: usize| {
        let [a, b, ..] = empty.window(start + 32);
        [a, b]
    };
    let any = field_start(width) - 31;
    if dynamic
        && payloads
        && len < MAX_PAYLOAD
        && !exposes(u32::from_be_bytes(frame.window(any)), address)
    {
        return Some(AckSync {
            sync: Sync {
                start: u16::try_from(any).ok()?,
                word: frame.window(any),
            },
            per_pid: false,
            header: true,
            empty: after(any),
            exact: false,
            first_at: None,
        });
    }
    let (earliest, best) = match rate {
        Rate::Mbps1 => (9, 25),
        Rate::Mbps2 => (9, 33),
    };
    // The payload's bits, unknown, are out of the sync.
    let end = if len > 0 {
        field_start(width) + 9
    } else {
        frame.bits()
    };
    let start = (earliest..=best.min(end.checked_sub(32)?))
        .rev()
        .find(|&start| !exposes(u32::from_be_bytes(frame.window(start)), address))?;
    Some(AckSync {
        sync: Sync {
            start: u16::try_from(start).ok()?,
            word: frame.window(start),
        },
        per_pid: true,
        header: false,
        empty: after(start),
        // The CRC, whole in the two bytes after the sync.
        exact: len == 0 && start + 48 == frame.bits(),
        first_at: (len > 0)
            .then(|| end - (start + 32))
            .filter(|&at| at <= 8)
            .and_then(|at| u8::try_from(at).ok()),
    })
}

/// The preamble: `0xAA` before an address whose first bit is 1, `0x55` otherwise, so that the
/// bits alternate into the address.
#[must_use]
pub const fn preamble(address: [u8; ADDRESS_LEN]) -> u8 {
    preamble_for(address[0])
}

/// The preamble before an address whose first byte on air is `first`.
const fn preamble_for(first: u8) -> u8 {
    if first & 0x80 == 0 { 0x55 } else { 0xAA }
}

/// The two-byte CRC over a stream of bits, the first first.
fn crc16_bits(bits: impl Iterator<Item = bool>) -> u16 {
    bits.fold(0xFFFF_u16, |crc, bit| {
        let feedback = (crc & 0x8000 != 0) ^ bit;
        let crc = crc << 1;
        if feedback { crc ^ 0x1021 } else { crc }
    })
}

/// The two-byte CRC over `bits`' range `covered`, starting on a byte: its whole bytes, then the
/// bits left.
#[cfg_attr(feature = "esp32c3", esp_hal::ram)]
fn crc16_over(bits: &Bits, covered: core::ops::Range<usize>) -> u16 {
    let whole = (covered.end - covered.start) / 8;
    let first = covered.start / 8;
    let crc = bits.bytes[first..first + whole]
        .iter()
        .fold(0xFFFF_u16, |crc, &byte| {
            (0..8).fold(crc ^ (u16::from(byte) << 8), |crc, _| {
                if crc & 0x8000 == 0 {
                    crc << 1
                } else {
                    (crc << 1) ^ 0x1021
                }
            })
        });
    (covered.start + 8 * whole..covered.end).fold(crc, |crc, index| {
        let feedback = (crc & 0x8000 != 0) ^ bits.get(index);
        let crc = crc << 1;
        if feedback { crc ^ 0x1021 } else { crc }
    })
}

/// The one-byte CRC, as [`crc16_over`].
#[cfg_attr(feature = "esp32c3", esp_hal::ram)]
fn crc8_over(bits: &Bits, covered: core::ops::Range<usize>) -> u8 {
    let whole = (covered.end - covered.start) / 8;
    let first = covered.start / 8;
    let crc = bits.bytes[first..first + whole]
        .iter()
        .fold(0xFF_u8, |crc, &byte| {
            (0..8).fold(crc ^ byte, |crc, _| {
                if crc & 0x80 == 0 {
                    crc << 1
                } else {
                    (crc << 1) ^ 0x07
                }
            })
        });
    (covered.start + 8 * whole..covered.end).fold(crc, |crc, index| {
        let feedback = (crc & 0x80 != 0) ^ bits.get(index);
        let crc = crc << 1;
        if feedback { crc ^ 0x07 } else { crc }
    })
}

/// The Bluetooth core's CRC-24 (polynomial `x^24 + x^10 + x^9 + x^6 + x^4 + x^3 + x + 1`): one
/// bit on air into its register. It goes out after each frame the core sends, its high bit
/// first.
const fn core_crc_bit(state: u32, bit: u32) -> u32 {
    let feedback = (state >> 23 ^ bit) & 1;
    let shifted = (state << 1) & 0x00FF_FFFF;
    if feedback == 0 {
        shifted
    } else {
        shifted ^ CORE_CRC_POLY
    }
}

/// The core's CRC-24 register before `bit`, from the one after.
const fn core_crc_unbit(state: u32, bit: u32) -> u32 {
    let feedback = state & 1;
    let shifted = if feedback == 0 {
        state
    } else {
        state ^ CORE_CRC_POLY
    };
    shifted >> 1 | ((feedback ^ bit) & 1) << 23
}

const CORE_CRC_POLY: u32 = 0x065B;

/// The core's CRC-24 register after its own `header` (each byte least significant bit first,
/// as it sends them) from `init`: where it stands as the bytes it was given begin.
#[must_use]
pub const fn core_crc_start(header: [u8; 2], init: u32) -> u32 {
    let mut state = init;
    let mut at = 0;
    while at < 16 {
        state = core_crc_bit(state, (header[at / 8] >> (at % 8)) as u32 & 1);
        at += 1;
    }
    state
}

/// `bytes` (on air, most significant bit first) made so the core's CRC-24 sends their end.
///
/// Three bytes go before them, and their last three are left out: the CRC the core appends is
/// those. The frame ends where the core stops sending, 24 bits sooner than with the CRC after
/// it, the same length in all; a receiver ignores the three bytes before its preamble. The
/// acknowledgement, 130 µs after the frame's end, then comes that much sooner after the core
/// turns to listening. `start`: the CRC's register as the bytes begin ([`core_crc_start`]).
/// `None` for fewer than three bytes or more than a frame.
#[must_use]
pub fn fold_into_core_crc(bytes: &[u8], start: u32) -> Option<([u8; MAX_FRAME], usize)> {
    let len = bytes.len();
    if !(3..=MAX_FRAME).contains(&len) {
        return None;
    }
    let (body, tail) = bytes.split_at(len - 3);
    // The register wanted before the last three bytes: theirs, run back over the body.
    let mut need = tail
        .iter()
        .fold(0_u32, |word, &byte| word << 8 | u32::from(byte));
    for &byte in body.iter().rev() {
        for bit in 0..8 {
            need = core_crc_unbit(need, u32::from(byte >> bit & 1));
        }
    }
    // Over 24 bits, the start shifts out; the register is the sum of the polynomial shifted
    // by 23 - k for each step k whose feedback is set: solved from its low bits up.
    let mut feedback = 0_u32;
    let mut sum = 0_u32;
    for step in (0..24).rev() {
        let at = 23 - step;
        if (need ^ sum) >> at & 1 != 0 {
            feedback |= 1 << step;
            sum ^= (CORE_CRC_POLY << at) & 0x00FF_FFFF;
        }
    }
    // The bits that give that feedback.
    let mut state = start;
    let mut free = 0_u32;
    for step in 0..24 {
        let wanted = feedback >> step & 1;
        let bit = (state >> 23 ^ wanted) & 1;
        free = free << 1 | bit;
        state = core_crc_bit(state, bit);
    }
    let mut out = [0_u8; MAX_FRAME];
    out[..3].copy_from_slice(&free.to_be_bytes()[1..]);
    out[3..len].copy_from_slice(body);
    Some((out, len))
}

/// The one-byte CRC over a stream of bits, the first first.
fn crc8_bits(bits: impl Iterator<Item = bool>) -> u8 {
    bits.fold(0xFF_u8, |crc, bit| {
        let feedback = (crc & 0x80 != 0) ^ bit;
        let crc = crc << 1;
        if feedback { crc ^ 0x07 } else { crc }
    })
}

/// The nRF24's two-byte CRC over the address and the payload: CRC-16-CCITT, polynomial 0x1021,
/// initial value 0xFFFF, sent most significant byte first.
#[must_use]
pub fn crc16(bytes: &[u8]) -> u16 {
    bytes.iter().fold(0xFFFF_u16, |crc, &byte| {
        (0..8).fold(crc ^ (u16::from(byte) << 8), |crc, _| {
            if crc & 0x8000 == 0 {
                crc << 1
            } else {
                (crc << 1) ^ 0x1021
            }
        })
    })
}

/// The sync word that makes the radio keep a frame's first two payload bytes: the address's
/// last four bytes on air. See [`crate::Next::sync`].
#[must_use]
pub const fn sync_for_payload(address: [u8; ADDRESS_LEN]) -> [u8; 4] {
    [address[1], address[2], address[3], address[4]]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_is_ccitt_false() {
        // The catalogue's check value for CRC-16/CCITT-FALSE (CRC-16/IBM-3740).
        assert_eq!(crc16(b"123456789"), 0x29B1);
    }

    #[test]
    fn preamble_follows_the_first_bit() {
        assert_eq!(preamble([0xE7; 5]), 0xAA);
        assert_eq!(preamble([0x12; 5]), 0x55);
    }

    #[test]
    fn frame_layout() {
        let address = [0xE7, 0xE7, 0xE7, 0xE7, 0xC5];
        let payload = [1, 2, 3, 4, 5, 6, 7, 8];
        let frame = Frame::new(address, &payload).unwrap();
        let bytes = frame.as_bytes();
        assert_eq!(bytes.len(), 16);
        assert_eq!(bytes[0], 0xAA);
        assert_eq!(&bytes[1..6], &address);
        assert_eq!(&bytes[6..14], &payload);
        let mut covered = [0_u8; 13];
        covered[..5].copy_from_slice(&address);
        covered[5..].copy_from_slice(&payload);
        assert_eq!(&bytes[14..], &crc16(&covered).to_be_bytes());
        // Over the frame and its own CRC, a CRC-16 leaves no remainder.
        assert_eq!(crc16(&bytes[1..]), 0);
    }

    /// The bench's encoder, received bit-exact by an nRF24L01+: 8-byte payloads, preamble
    /// `0xAA`, every byte bit-swapped for the core. Kept verbatim as the reference.
    fn reference(address: [u8; 5], payload: [u8; 8]) -> [u8; 16] {
        let mut frame = [0_u8; 16];
        let (head, rest) = frame.split_at_mut(6);
        let (body, tail) = rest.split_at_mut(8);
        head.copy_from_slice(&[
            0xAA, address[0], address[1], address[2], address[3], address[4],
        ]);
        body.copy_from_slice(&payload);
        let mut covered = [0_u8; 13];
        covered[..5].copy_from_slice(&address);
        covered[5..].copy_from_slice(&payload);
        tail.copy_from_slice(&crc16(&covered).to_be_bytes());
        frame.map(u8::reverse_bits)
    }

    #[test]
    fn matches_the_bench_encoder() {
        let address = [0xE7, 0xE7, 0xE7, 0xE7, 0xC5];
        let mut seed = 0x1234_5678_u32;
        for _ in 0..1000 {
            let mut payload = [0_u8; 8];
            for byte in &mut payload {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                *byte = seed.to_be_bytes()[0];
            }
            let ours = Frame::new(address, &payload).unwrap();
            let swapped: Vec<u8> = ours.as_bytes().iter().map(|b| b.reverse_bits()).collect();
            assert_eq!(swapped, reference(address, payload));
        }
    }

    fn bits_of(bytes: &[u8]) -> impl Iterator<Item = bool> + '_ {
        bytes
            .iter()
            .flat_map(|&byte| (0..8).rev().map(move |bit| byte >> bit & 1 != 0))
    }

    #[test]
    fn bit_crcs_match_the_byte_crc_and_leave_no_remainder() {
        let data = b"123456789";
        assert_eq!(crc16_bits(bits_of(data)), crc16(data));
        assert_eq!(crc16_bits(bits_of(data)), 0x29B1);
        // CRC-8 with polynomial 0x07 and initial value 0xFF: the catalogue's CRC-8/ROHC is
        // reflected; the nRF24's is not. Check its defining property instead.
        let crc = crc8_bits(bits_of(data));
        let mut with = data.to_vec();
        with.push(crc);
        assert_eq!(crc8_bits(bits_of(&with)), 0);
    }

    #[test]
    fn shockburst_build_is_new() {
        let address = [0xE7, 0xE7, 0xE7, 0xE7, 0xC5];
        let payload = [1, 2, 3, 4, 5, 6, 7, 8];
        let built = Frame::build(&Packet {
            address: &address,
            control: None,
            payload: &payload,
            crc: Crc::Two,
        })
        .unwrap();
        assert_eq!(built, Frame::new(address, &payload).unwrap());
    }

    #[test]
    fn enhanced_shockburst_layout() {
        let address = [0x12, 0x34, 0x56];
        let payload = [0xA5, 0x0F];
        let frame = Frame::build(&Packet {
            address: &address,
            control: Some(Control {
                pid: 2,
                no_ack: true,
                length: None,
            }),
            payload: &payload,
            crc: Crc::Two,
        })
        .unwrap();
        let bits: Vec<bool> = bits_of(frame.as_bytes()).collect();
        let read = |from: usize, count: usize| {
            bits[from..from + count]
                .iter()
                .fold(0_u32, |value, &bit| value << 1 | u32::from(bit))
        };
        // Preamble 0x55 (the address starts with a 0), the address, then the field: length 2,
        // id 2, no acknowledgement.
        assert_eq!(read(0, 8), 0x55);
        assert_eq!(read(8, 24), 0x12_3456);
        assert_eq!(read(32, 6), 2);
        assert_eq!(read(38, 2), 2);
        assert_eq!(read(40, 1), 1);
        assert_eq!(read(41, 16), 0xA50F);
        // The CRC covers address, field and payload: over them and itself, no remainder.
        assert_eq!(crc16_bits(bits[8..57 + 16].iter().copied()), 0);
        // 8 + 24 + 9 + 16 + 16 = 73 bits: 10 bytes, the last padded with zeros.
        assert_eq!(frame.as_bytes().len(), 10);
        assert_eq!(read(73, 7), 0);
    }

    #[test]
    fn build_refuses_what_an_nrf24_cannot_send() {
        let packet = |address: &'static [u8], pid, crc| Packet {
            address,
            control: Some(Control {
                pid,
                no_ack: false,
                length: None,
            }),
            payload: &[],
            crc,
        };
        assert!(Frame::build(&packet(&[1, 2], 0, Crc::Two)).is_none());
        assert!(Frame::build(&packet(&[1, 2, 3, 4, 5, 6], 0, Crc::Two)).is_none());
        assert!(Frame::build(&packet(&[1, 2, 3], 4, Crc::Two)).is_none());
        assert!(Frame::build(&packet(&[1, 2, 3], 0, Crc::None)).is_none());
        assert!(Frame::build(&packet(&[1, 2, 3], 3, Crc::One)).is_some());
    }

    #[test]
    fn end_aligned_moves_the_padding_ahead() {
        let address = [0x12, 0x34, 0x56, 0x78, 0x5A];
        let frame = Frame::build(&Packet {
            address: &address,
            control: Some(Control {
                pid: 1,
                no_ack: false,
                length: None,
            }),
            payload: &[1, 2, 3, 4, 5, 6, 7, 8],
            crc: Crc::Two,
        })
        .unwrap();
        // 8 + 40 + 9 + 64 + 16 = 137 bits: 18 bytes, 7 bits of padding.
        assert_eq!(frame.as_bytes().len(), 18);
        let aligned = frame.end_aligned();
        assert_eq!(aligned.as_bytes().len(), 18);
        let before: Vec<bool> = bits_of(frame.as_bytes()).take(137).collect();
        let after: Vec<bool> = bits_of(aligned.as_bytes()).collect();
        assert_eq!(&after[7..], &before[..]);
        // Seven bits alternating into the preamble (0x55: its first bit 0).
        let lead: Vec<u8> = after[..8].iter().map(|&bit| u8::from(bit)).collect();
        assert_eq!(lead, [1, 0, 1, 0, 1, 0, 1, 0]);
        // Already whole: unchanged.
        let whole = Frame::new([0xE7; 5], &[0; 8]).unwrap();
        assert_eq!(whole.end_aligned(), whole);
    }

    /// What the core keeps of `frame` after a sync matched at bit `start`: the following bits,
    /// packed most significant first, then noise.
    fn kept_after(frame: &Frame, start: usize) -> Vec<u8> {
        let bits: Vec<bool> = bits_of(frame.as_bytes()).collect();
        let mut kept: Vec<u8> = bits[start + 32..]
            .chunks(8)
            .map(|chunk| {
                chunk
                    .iter()
                    .enumerate()
                    .fold(0_u8, |byte, (at, &bit)| byte | u8::from(bit) << (7 - at))
            })
            .collect();
        kept.extend_from_slice(&[0x5A, 0xC3, 0x0F]);
        kept
    }

    #[test]
    fn listen_sync_reads_every_frame_whole_and_soonest_done() {
        let address = [0x12, 0x34, 0x56, 0x78, 0x5A];
        let layout = |payload_len| Layout {
            address: &address,
            pipes: &[],
            enhanced: true,
            payload_len,
            crc: Crc::Two,
        };
        let whole = |layout: &Layout<'_>, start: u16| {
            layout.frame_kinds().all(|(last, len, pid, no_ack)| {
                let head = layout.head(last, len, pid, no_ack);
                layout.read_whole(usize::from(start), &head, len)
            })
        };
        // 4-byte payloads (the length field 0x33): every start up to the address's fourth bit
        // reads them whole. From bit 4 the core reads a length of 53 bytes whatever the id;
        // from the whole preamble, the id is the length's high bits: 51 to 243 bytes, a
        // reception up to 2 ms long, deaf.
        let four = layout(Some(4));
        assert!((0..=11).all(|start| whole(&four, start)));
        assert_eq!(four.listen_sync().unwrap().start, 4);
        // Any length: a sync from bit 4 on reads a 32-byte payload's length field as 1 to 31
        // bytes, too few. From bits 0 to 3, the address's last bits say enough for all. From
        // bit 0 the length read is the address's last byte, 90 whatever the frame; from bit 1,
        // the length field's first bit is its high bit: 45, but 173 for 32 bytes. The fewest
        // on average.
        let any = layout(None);
        let sync = any.listen_sync().unwrap();
        assert_eq!(sync.start, 1);
        assert!((0..=3).all(|start| whole(&any, start)));
        assert!(!(4..=16).any(|start| whole(&any, start)));
        // Three bytes: the sync is the preamble and the address, the only 32 bits known.
        let short = Layout {
            address: &address[..3],
            pipes: &[],
            ..any
        };
        assert_eq!(
            short.listen_sync().unwrap(),
            Sync {
                start: 0,
                word: [0x55, 0x12, 0x34, 0x56]
            }
        );
    }

    #[test]
    fn folded_frames_end_with_the_core_crc() {
        // On the bench: a ShockBurst frame without CRC (address 12 34 56 78 5A, eight zero
        // bytes) as the core sent it, its CRC-24 after it read by an nRF24L01+: 6C 9A 9C.
        let start = core_crc_start([0x06, 42], 0x0055_5555);
        assert_eq!(start, 0x00E4_E15B);
        let frame = [0x55, 0x12, 0x34, 0x56, 0x78, 0x5A, 0, 0, 0, 0, 0, 0, 0, 0];
        let crc = |bytes: &[u8]| {
            bytes.iter().fold(start, |state, &byte| {
                (0..8).fold(state, |state, bit| {
                    core_crc_bit(state, u32::from(byte >> (7 - bit) & 1))
                })
            })
        };
        assert_eq!(crc(&frame), 0x006C_9A9C);
        // Folded, the CRC is the frame's last three bytes.
        let mut seed = 0x1234_5678_u32;
        for len in 3..=MAX_FRAME {
            for _ in 0..50 {
                let bytes: [u8; MAX_FRAME] = core::array::from_fn(|_| {
                    seed ^= seed << 13;
                    seed ^= seed >> 17;
                    seed ^= seed << 5;
                    seed.to_be_bytes()[0]
                });
                let (folded, out) = fold_into_core_crc(&bytes[..len], start).unwrap();
                assert_eq!(out, len);
                assert_eq!(folded[3..len], bytes[..len - 3]);
                let tail = u32::from_be_bytes([0, bytes[len - 3], bytes[len - 2], bytes[len - 1]]);
                assert_eq!(crc(&folded[..len]), tail);
            }
        }
    }

    #[test]
    fn pipes_share_one_sync_and_decode_apart() {
        let address = [0x12, 0x34, 0x56, 0x78, 0x5A];
        let pipes = [0x11, 0x22, 0xC3, 0xE7, 0x00];
        for payload_len in [None, Some(8)] {
            let layout = Layout {
                address: &address,
                pipes: &pipes,
                enhanced: true,
                payload_len,
                crc: Crc::Two,
            };
            assert!(layout.is_valid());
            // The sync within the preamble and the four bytes every pipe has.
            let sync = layout.listen_sync().unwrap();
            assert!(usize::from(sync.start) + 32 <= 40, "{sync:?}");
            for (pipe, last) in core::iter::once(&0x5A).chain(&pipes).enumerate() {
                let mut on = address;
                on[4] = *last;
                let payload = [0xC3, 0x00, 0xFF, 0x12, 0x80, 0x01, 0x02, 0x03];
                let frame = Frame::build(&Packet {
                    address: &on,
                    control: Some(Control {
                        pid: 2,
                        no_ack: false,
                        length: payload_len.map(|_| STATIC_LENGTH_FIELD),
                    }),
                    payload: &payload,
                    crc: Crc::Two,
                })
                .unwrap();
                let decoded = layout
                    .decode(sync, &kept_after(&frame, usize::from(sync.start)))
                    .unwrap();
                assert_eq!(
                    (usize::from(decoded.pipe), decoded.payload()),
                    (pipe, &payload[..])
                );
            }
            // Another last byte is no pipe of ours.
            let frame = Frame::build(&Packet {
                address: &[0x12, 0x34, 0x56, 0x78, 0x99],
                control: Some(Control {
                    pid: 2,
                    no_ack: false,
                    length: payload_len.map(|_| STATIC_LENGTH_FIELD),
                }),
                payload: &[1; 8],
                crc: Crc::Two,
            })
            .unwrap();
            assert!(
                layout
                    .decode(sync, &kept_after(&frame, usize::from(sync.start)))
                    .is_none()
            );
        }
        // Twice the same last byte, or six more pipes: no nRF24 has that.
        let layout = |pipes| Layout {
            address: &address,
            pipes,
            enhanced: true,
            payload_len: None,
            crc: Crc::Two,
        };
        assert!(!layout(&[0x5A]).is_valid());
        assert!(!layout(&[1, 2, 3, 4, 5, 6]).is_valid());
        // Three bytes: the shared part is shorter than a sync.
        let three = Layout {
            address: &address[..3],
            pipes: &[0x11],
            enhanced: true,
            payload_len: None,
            crc: Crc::Two,
        };
        assert!(three.listen_sync().is_none());
    }

    #[test]
    fn decode_reads_back_what_build_sends() {
        let address = [0x12, 0x34, 0x56, 0x78, 0x5A];
        for (enhanced, payload_len, crc) in [
            (true, None, Crc::Two),
            (true, None, Crc::One),
            (true, Some(6), Crc::Two),
            (false, Some(6), Crc::Two),
            (false, Some(6), Crc::None),
        ] {
            let layout = Layout {
                address: &address,
                pipes: &[],
                enhanced,
                payload_len,
                crc,
            };
            let payload = [0xC3, 0x00, 0xFF, 0x12, 0x80, 0x01];
            let frame = Frame::build(&Packet {
                address: &address,
                control: enhanced.then_some(Control {
                    pid: 3,
                    no_ack: true,
                    length: None,
                }),
                payload: &payload,
                crc,
            })
            .unwrap();
            let sync = layout.listen_sync().unwrap();
            let decoded = layout
                .decode(sync, &kept_after(&frame, usize::from(sync.start)))
                .unwrap();
            assert_eq!(decoded.payload(), &payload);
            assert_eq!(decoded.pid, if enhanced { 3 } else { 0 });
            assert!(decoded.no_ack);
        }
    }

    #[test]
    fn decode_refuses_a_flipped_bit_and_a_short_frame() {
        let address = [0x12, 0x34, 0x56, 0x78, 0x5A];
        let layout = Layout {
            address: &address,
            pipes: &[],
            enhanced: true,
            payload_len: None,
            crc: Crc::Two,
        };
        let frame = Frame::build(&Packet {
            address: &address,
            control: Some(Control {
                pid: 1,
                no_ack: false,
                length: None,
            }),
            payload: &[1, 2, 3, 4],
            crc: Crc::Two,
        })
        .unwrap();
        let sync = layout.listen_sync().unwrap();
        let start = usize::from(sync.start);
        let mut kept = kept_after(&frame, start);
        assert!(layout.decode(sync, &kept).is_some());
        kept[4] ^= 0x10;
        assert!(layout.decode(sync, &kept).is_none());
        let kept = kept_after(&frame, start);
        assert!(layout.decode(sync, &kept[..5]).is_none());
    }

    #[test]
    fn decode_finds_a_repeated_address_sync_where_the_core_did() {
        // An address of one repeated byte, synced on its last 32 bits: the core may match
        // them one byte earlier.
        let address = [0x10; 5];
        let layout = Layout {
            address: &address,
            pipes: &[],
            enhanced: true,
            payload_len: None,
            crc: Crc::Two,
        };
        let sync = Sync {
            start: 16,
            word: [0x10; 4],
        };
        let frame = Frame::build(&Packet {
            address: &address,
            control: Some(Control {
                pid: 2,
                no_ack: false,
                length: None,
            }),
            payload: &[9, 8, 7],
            crc: Crc::Two,
        })
        .unwrap();
        for start in [8, 16] {
            let decoded = layout.decode(sync, &kept_after(&frame, start)).unwrap();
            assert_eq!(decoded.payload(), &[9, 8, 7]);
        }
    }

    #[test]
    fn ack_syncs_match_the_bench() {
        let address = [0x12, 0x34, 0x56, 0x78, 0x5A];
        // With payloads, bit 17 at 1 Mbit/s: the same for every id and length below 32.
        for pid in 0..4 {
            let ack = ack_sync(&address, pid, Rate::Mbps1, Crc::Two, true, true, 0).unwrap();
            assert_eq!(
                ack.sync,
                Sync {
                    start: 17,
                    word: [0x68, 0xAC, 0xF0, 0xB4]
                }
            );
            assert!(!ack.per_pid && ack.header);
        }
        assert_eq!(
            ack_sync(&address, 0, Rate::Mbps1, Crc::Two, true, true, 31)
                .unwrap()
                .sync
                .word,
            [0x68, 0xAC, 0xF0, 0xB4]
        );
        // Without, bit 25: through the control field, the CRC checked after it.
        let ack = ack_sync(&address, 2, Rate::Mbps1, Crc::Two, true, false, 0).unwrap();
        assert_eq!(usize::from(ack.sync.start), 25);
        assert!(ack.per_pid && !ack.header && ack.exact);
        let empty = Frame::build(&Packet {
            address: &address,
            control: Some(Control {
                pid: 2,
                no_ack: false,
                length: None,
            }),
            payload: &[],
            crc: Crc::Two,
        })
        .unwrap();
        assert_eq!(ack.sync.word, empty.window(25));
        assert_eq!(ack.empty, [empty.window(57)[0], empty.window(57)[1]]);
        // Bit 33 at 2 Mbit/s, caught on the bench for id 0: into the CRC, so per id.
        let ack = ack_sync(&address, 0, Rate::Mbps2, Crc::Two, true, false, 0).unwrap();
        assert_eq!(
            ack.sync,
            Sync {
                start: 33,
                word: [0xF0, 0xB4, 0x00, 0xA0]
            }
        );
        assert!(ack.per_pid && !ack.header && !ack.exact);
        // With the core's CRC folded into the frame ([`fold_into_core_crc`]), the
        // acknowledgement comes 24 bits sooner after the core stops: payloads at 2 Mbit/s, the
        // same sync as at 1 Mbit/s.
        let two = ack_sync(&address, 3, Rate::Mbps2, Crc::Two, true, true, 1).unwrap();
        assert!(usize::from(two.sync.start) == 17 && two.header && !two.per_pid);
        // Four bytes: from bit 9, any length, unless the core's access address (the sync after
        // a preamble bit) would then hold the address whole; then per id, the length known.
        let four = ack_sync(&address[..4], 1, Rate::Mbps1, Crc::Two, true, true, 5).unwrap();
        assert!(usize::from(four.sync.start) == 9 && four.header);
        let exposed = [0x52, 0x34, 0x56, 0x78];
        let four = ack_sync(&exposed, 1, Rate::Mbps1, Crc::Two, true, true, 4).unwrap();
        assert!(four.per_pid && !four.header && four.first_at.is_some());
        assert!(!exposes(u32::from_be_bytes(four.sync.word), &exposed));
        // Three bytes: per id, the payload's first byte right after the sync.
        for rate in [Rate::Mbps1, Rate::Mbps2] {
            let three = ack_sync(&address[..3], 0, rate, Crc::Two, true, true, 4).unwrap();
            assert_eq!((three.sync.start, three.first_at), (9, Some(0)));
            assert!(ack_sync(&address[..3], 0, rate, Crc::Two, true, false, 0).is_some());
        }
        // Unless the address's first two bits differ: the core's sync would hold it whole.
        assert!(ack_sync(&[0x52, 0x34, 0x56], 0, Rate::Mbps1, Crc::Two, true, true, 4).is_none());
    }

    #[test]
    fn answer_catches_a_first_occurrence_on_time() {
        let address = [0x12, 0x34, 0x56, 0x78, 0x5A];
        let random = [
            0xA5, 0x3C, 0x96, 0xF0, 0x1E, 0x87, 0x2D, 0xC3, 0x5A, 0x69, 0xB4, 0x0F, 0xE1, 0x78,
            0x4B, 0xD2,
        ];
        for payload in [&[][..], &[0; 8], &[0, 0, 0, 7, 0, 0, 0, 0], &random] {
            for pid in 0..4 {
                let frame = Frame::build(&Packet {
                    address: &address,
                    control: Some(Control {
                        pid,
                        no_ack: false,
                        length: None,
                    }),
                    payload,
                    crc: Crc::Two,
                })
                .unwrap();
                let at = answer(&frame, Rate::Mbps1, 32, Some(pid_at(5))).unwrap();
                let start = usize::from(at.sync.start);
                assert_eq!(at.sync.word, frame.window(start));
                let after = frame.window(start + 32);
                assert_eq!(at.header, [after[0], after[1]]);
                // No stretch before it within reach of the correlator.
                let word = u32::from_be_bytes(at.sync.word);
                assert!((0..start).all(|earlier| {
                    (u32::from_be_bytes(frame.window(earlier)) ^ word).count_ones() >= SYNC_DISTANCE
                }));
                // The reception's end, on time once advanced.
                let len = at.header[1].reverse_bits();
                let (received, range) = if len < 2 {
                    assert_eq!(at.max_buf, len);
                    (
                        72 + 8 * usize::from(len),
                        answer_lead_us(Rate::Mbps1, true).unwrap(),
                    )
                } else {
                    assert_eq!(at.max_buf, len - 1);
                    (48, answer_lead_us(Rate::Mbps1, false).unwrap())
                };
                let lead = frame.bits() - start - received + usize::from(at.advance_us);
                assert!(range.contains(&lead), "{lead}");
                // Short frames but the empty one: the packet id in the bytes checked exactly.
                if !payload.is_empty() && payload.len() <= 8 {
                    assert!(start + 32 <= pid_at(5) && pid_at(5) + 2 <= start + 48);
                }
            }
        }
        // A payload ending in a long run of zeros has no place: every stretch late enough to
        // answer on time has an equal one before it.
        let padded = Frame::build(&Packet {
            address: &address,
            control: Some(Control {
                pid: 0,
                no_ack: false,
                length: None,
            }),
            payload: &[0; 32],
            crc: Crc::Two,
        })
        .unwrap();
        assert_eq!(answer(&padded, Rate::Mbps1, 32, Some(pid_at(5))), None);
    }

    #[test]
    fn payload_bounds() {
        assert!(Frame::new([0; 5], &[0; MAX_PAYLOAD]).is_some());
        assert!(Frame::new([0; 5], &[0; MAX_PAYLOAD + 1]).is_none());
        assert_eq!(Frame::new([0; 5], &[]).unwrap().as_bytes().len(), 8);
    }
}
