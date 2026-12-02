//! nRF24L01+ frames as they go on air.
//!
//! The layout the receiver expects when auto acknowledgement and dynamic payloads are off
//! (`ShockBurst`, no packet control field): preamble, address, payload, CRC-16. Plain Rust,
//! tested on the host.

/// Address bytes: five, the nRF24's default width.
pub const ADDRESS_LEN: usize = 5;
/// The longest payload an nRF24 takes.
pub const MAX_PAYLOAD: usize = 32;
/// The longest frame: preamble, address, payload, CRC.
pub const MAX_FRAME: usize = 1 + ADDRESS_LEN + MAX_PAYLOAD + 2;

/// A frame as it goes on air, first byte first, each byte most significant bit first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    bytes: [u8; MAX_FRAME],
    len: u8,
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
        })
    }

    /// The frame's bytes.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }
}

/// The preamble: `0xAA` before an address whose first bit is 1, `0x55` otherwise, so that the
/// bits alternate into the address.
#[must_use]
pub const fn preamble(address: [u8; ADDRESS_LEN]) -> u8 {
    if address[0] & 0x80 == 0 { 0x55 } else { 0xAA }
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

    #[test]
    fn payload_bounds() {
        assert!(Frame::new([0; 5], &[0; MAX_PAYLOAD]).is_some());
        assert!(Frame::new([0; 5], &[0; MAX_PAYLOAD + 1]).is_none());
        assert_eq!(Frame::new([0; 5], &[]).unwrap().as_bytes().len(), 8);
    }
}
