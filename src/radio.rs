//! The ESP32-C3's Bluetooth controller turned to nRF24 frames.
//!
//! Everything here was measured on a bench and rests on Espressif's ROM and libphy as
//! `esp-radio` ships them:
//!
//! - the synthesiser takes its settings per channel from a frequency memory that libphy fills
//!   for 2400 to 2484 MHz; the entries around 2440 MHz are rewritten with the settings of the
//!   wanted channel, which moves the test channel there (out of the band if need be) at the next
//!   packet;
//! - one LE receiver test, started once and never ended (ending a test within ~16 ms of its
//!   start faults the ROM), is the radio's only activity. Each of its events takes one of two
//!   formats: the TX test's, in which the core loops by itself (it sends its buffer, listens a
//!   window, sends again), or the RX test's, in which it only listens;
//! - sending, the core keeps of what it hears only the two bytes after its sync word, in a
//!   receive descriptor's header. Listening, it keeps a whole frame: two header bytes, then as
//!   many as the second says (least significant bit first), in one of nine buffers;
//! - the sync, the format and the rate are taken as an event starts: a change aborts the event
//!   (`RFTEST_ABORT`) and the next one, four half-slots later, takes it. Earlier faults the ROM
//!   when the frames are long;
//! - a frame's length is the RF test's own register (`RFTESTCNTL`'s `TXLENGTHSRC`), read at
//!   each frame: no new event for a new length;
//! - whitening is off, and every byte is bit-swapped (the core sends least significant bit
//!   first, the nRF24 most significant first); the core's own CRC, 24 bits after each frame
//!   it sends, is noise to an nRF24, and its verdict on what it receives is not looked at;
//! - at each window's end (the receive interrupt) the next frame goes into the buffer, and goes
//!   out two rounds later.
//!
//! Hooks run in the controller's interrupt: in RAM, no allocation, no blocking.

#![expect(
    unsafe_code,
    reason = "the controller is driven through its ROM's function table and its exchange memory"
)]
#![expect(
    clippy::cast_ptr_alignment,
    reason = "exchange memory's descriptors and the scheduling element are word-aligned: the \
              controller's own layout"
)]

use core::cell::UnsafeCell;
use core::ptr::{read_volatile, write_volatile};

use embedded_io::{Read, Write};

use crate::air::{ADDRESS_LEN, Frame, MAX_FRAME, MAX_PAYLOAD, Rate};
use crate::{Capture, Config, Fault, MAX_CHANNELS, Micros, Next, Step};

// ---------------------------------------------------------------- the ROM and libphy

unsafe extern "C" {
    /// The ROM's own link-layer functions the hooks stand in front of, at fixed addresses.
    fn r_lld_test_evt_start_cbk();
    fn r_lld_test_freq2chnl();
    fn r_lld_test_rx_isr();
    fn r_sch_arb_insert();
    /// libphy's version, « number,hash,date,time ».
    fn get_phy_version_str() -> *const u8;
    /// The link layer's function table (a pointer to it, in the ROM's data).
    static mut r_ip_funcs_p: *mut *const ();
    /// The LE test's scheduling element.
    static lld_test_env: *mut u32;
    /// libphy's own function table.
    static g_phyFuns: *const *const ();
    /// libphy's parameters; byte 243 is the crystal's choice.
    static phy_param: [u8; 256];
    fn r_emi_get_mem_addr_by_offset(offset: u16) -> *mut u8;
    fn r_ble_util_buf_adv_tx_alloc(size: u16) -> u16;
    fn set_rfpll_freq(xtal: u8, mhz: u32, offset: u32, out: *mut u8);
    fn rfpll_set_freq(mhz: u32, xtal: u8, offset: u32, out: *mut u8);
    fn wr_rf_freq_mem(index: u8, words: *mut u32);
    fn rom2_read_pll_cap() -> u32;
}

/// Offsets in exchange memory: the frequency table, the test's control structure, the
/// receive descriptors.
const EM_FREQ_TABLE: u16 = 0x100;
const EM_CS: u16 = 0x400;
const EM_RX_DESC: u16 = 0x1000;
/// Receive descriptors: ten of 20 bytes in a ring, each half-word 0 holding the next one's
/// offset (bits 13:0) and its done flag (bit 15), half-word 9 its buffer (`RXDATAPTR`, an
/// exchange-memory offset), as in CEVA's `reg_em_ble_rx_desc.h`.
const RX_DESCRIPTORS: usize = 10;
/// Half-word 0 of a receive descriptor: the next one's offset, and whether it is done.
const RX_NEXT: u16 = 0x3FFF;
const RX_DONE: u32 = 0x8000;
/// Bytes of the control structure.
const CS_CNTL: usize = 0;
const CS_RATE: usize = 4;
const CS_SYNC: usize = 12;
const CS_HOP: usize = 22;
const CS_RXWIN: usize = 26;
const CS_TXDESC: usize = 28;
const CS_RXMAXBUF: usize = 40;
const FORMAT_TEST_RX: u8 = 0x1D;
const FORMAT_TEST_TX: u8 = 0x1E;
/// The core's control register: whitening off (`WHIT_DSB`, which the RF test sets itself:
/// kept so); the RF test's abort.
const RWBLECNTL: *mut u32 = 0x6003_1000 as *mut u32;
const WHITENING_OFF: u32 = 1 << 14;
const RFTEST_ABORT: u32 = 1 << 26;
/// The RF test's control register: the frame's length from its own field (`TXLENGTHSRC`),
/// the field (`TXLENGTH`, bits 8 to 0).
const RFTESTCNTL: *mut u32 = 0x6003_10D0 as *mut u32;
const TXLENGTHSRC: u32 = 1 << 14;
const TXLENGTH: u32 = 0x1FF;
/// The core's clock (`SLOTCLK`, half-slots), sampled by setting `SAMP`, and the half-µs left
/// of the current half-slot (`FINETIMECNT`).
const SLOTCLK: *mut u32 = 0x6003_101C as *mut u32;
const SLOTCLK_SAMP: u32 = 1 << 31;
const FINETIMECNT: *const u32 = 0x6003_1020 as *const u32;
/// The RF test's count of frames sent (`RFTESTTXSTAT`), kept while `TXPKTCNTEN` is set.
const TXPKTCNTEN: u32 = 1 << 11;
const RFTESTTXSTAT: *const u32 = 0x6003_10D4 as *const u32;
/// The radio's timings for LE 1M and LE 2M: the send path's delay in bits 6 to 0, which at 0
/// opens the window after a frame some 8 µs sooner.
const RADIOTXRXTIM: [*mut u32; 2] = [0x6003_1090 as *mut u32, 0x6003_1094 as *mut u32];
const TXPATHDLY: u32 = 0x7F;
/// The test's channel index, and the frequency its table entry names: 2440 MHz, whose
/// synthesiser entry (40) the frames go out on; the receiver takes a neighbouring one.
const TEST_CHANNEL: u8 = 39;
const BASE_MHZ: u32 = 2440;
const TX_ENTRY: u8 = 40;
/// The nRF24 channel of 2440 MHz, whose band is the entries' own.
const BASE_MHZ_CHANNEL: u8 = 40;
/// The entries moved with it: 2430 to 2450 MHz.
const SPAN: u8 = 10;
/// The link layer's functions hooked, by index in its table.
const IPF_EVT_START: usize = 127;
const IPF_FREQ2CHNL: usize = 128;
const IPF_RX_ISR: usize = 132;
const IPF_FRM_ISR: usize = 130;
const IPF_INSERT: usize = 428;
const IPF_ERROR: usize = 465;
/// The highest nRF24 channel.
const MAX_CHANNEL: u8 = 125;
/// The RF test's payload type (the HCI command's), the first byte of the header the core sends
/// before the buffer.
const TEST_PAYLOAD_TYPE: u8 = 0x06;
/// The core's CRC-24 register as the buffer begins: from the RF test's initial value 0x555555
/// over its header (the payload type, the descriptor's length). Measured on the bench.
#[expect(clippy::cast_possible_truncation, reason = "MAX_FRAME is 42")]
const CORE_CRC_START: u32 =
    crate::air::core_crc_start([TEST_PAYLOAD_TYPE, MAX_FRAME as u8], 0x0055_5555);
/// The TX buffer allocated from the controller.
const TX_BUFFER: u16 = 64;
/// How far ahead of now an event after an abort is placed: four half-slots (1.25 ms). Two
/// fault the ROM when the frames are long.
const RESTART_HALF_SLOTS: u32 = 4;
/// `RXWINCNTL`: bit 15 (`RXWIDE`) counts the size in slots of 625 µs, else in 2 µs
/// (`lld_con.c`). A listening receiver's: 38 slots, the RF test's own (`lld_test.c`), the
/// radio open all along (a short window is open a tenth of each round, and a frame's sync
/// must fall in it).
pub const LISTEN_WINDOW: u16 = RXWIDE | 0x26;
const RXWIDE: u16 = 1 << 15;
/// An answering receiver's: 0x900 times 2 µs, 4.6 ms (rounds of 5 ms with the frame sent
/// before it), more than an nRF24 transmitter's longest retransmission period (4 ms of delay
/// and a frame).
pub const ACK_WINDOW: u16 = 0x0900;
/// A transmitter's window (`RXWINCNTL`, not widened): rounds of ~0.5 ms, each catching an
/// acknowledgement that starts in it (the window stays open while a sync is coming in), so that
/// retransmissions keep to `ARD`.
pub const SEND_WINDOW: u16 = 0x0020;
/// The same, for an acknowledgement.
const ACK_HALF_SLOTS: u32 = 4;
/// Bytes of a received frame kept past its two header bytes: the longest frame's rest.
pub const FRAME_TAIL: usize = 40;

// ---------------------------------------------------------------- shared with the hooks

/// A value written by one side (the controller's interrupt, or code holding a critical section
/// or running before the hooks are in) and read by the other with volatile accesses: one core,
/// no atomics on this target.
pub struct Shared<T>(UnsafeCell<T>);

// SAFETY: one core; each value is written by one side only, or inside a critical section
// (which the controller's interrupt cannot enter), word-sized or copied whole.
unsafe impl<T> Sync for Shared<T> {}

impl<T: Copy> Shared<T> {
    /// A cell holding `value`.
    pub(crate) const fn new(value: T) -> Self {
        Self(UnsafeCell::new(value))
    }
    /// The value.
    pub fn get(&self) -> T {
        // SAFETY: a valid, initialised cell; see `Sync` above.
        unsafe { read_volatile(self.0.get()) }
    }
    /// Replaces the value.
    pub(crate) fn set(&self, value: T) {
        // SAFETY: as `get`.
        unsafe { write_volatile(self.0.get(), value) }
    }
}

/// Settings of the synthesiser for the 21 entries around the test channel, for one channel.
type Band = [[u32; 3]; 2 * SPAN as usize + 1];
const NO_BAND: Band = [[0; 3]; 2 * SPAN as usize + 1];

/// A frame ready for the core: its bytes bit-swapped, and its length.
#[derive(Clone, Copy)]
pub struct Wire {
    bytes: [u8; MAX_FRAME],
    len: usize,
}

impl Wire {
    pub(crate) fn new(frame: &Frame) -> Self {
        let mut bytes = [0_u8; MAX_FRAME];
        let source = frame.as_bytes();
        for (to, from) in bytes.iter_mut().zip(source) {
            *to = from.reverse_bits();
        }
        Self {
            bytes,
            len: source.len(),
        }
    }
    /// A frame that ends where the core stops sending: its last three bytes the core's CRC
    /// ([`crate::air::fold_into_core_crc`]).
    pub(crate) fn folded(frame: &Frame) -> Self {
        let Some((air, len)) = crate::air::fold_into_core_crc(frame.as_bytes(), CORE_CRC_START)
        else {
            return Self::new(frame);
        };
        let mut bytes = [0_u8; MAX_FRAME];
        for (to, from) in bytes.iter_mut().zip(&air[..len]) {
            *to = from.reverse_bits();
        }
        Self { bytes, len }
    }

    /// Bytes as they go to the core (already bit-swapped).
    pub(crate) const fn raw(bytes: [u8; MAX_FRAME], len: usize) -> Self {
        Self { bytes, len }
    }
    fn as_bytes(&self) -> &[u8] {
        self.bytes.get(..self.len).unwrap_or_default()
    }
}

/// Who decides the rounds: nobody yet, a [`Step`] (the 0.2 loop), or the Enhanced
/// `ShockBurst` driver.
#[derive(Clone, Copy)]
pub enum Driver {
    None,
    Raw(Step),
    Esb,
}

/// What a round heard.
#[derive(Clone, Copy)]
pub enum Heard {
    /// Sending: the two bytes a window kept after the sync (air order), the descriptor's
    /// status, the strength (dBm).
    Window {
        bytes: [u8; 2],
        status: u16,
        rssi: i8,
        /// The reception's time: the core's half-slot count, 28 bits.
        stamp: u32,
        /// The sync's time on the core's clock, µs (low 32 bits).
        sync_us: u32,
    },
    /// Listening: a frame's bytes after the sync, its two header bytes then its buffer's (air
    /// order), and the strength.
    Frame {
        bytes: [u8; 2 + FRAME_TAIL],
        rssi: i8,
    },
}

static HOOKED: Shared<bool> = Shared::new(false);
static DRIVER: Shared<Driver> = Shared::new(Driver::None);
static RX_TEST: Shared<bool> = Shared::new(false);
/// The format the next event takes: sending (the TX test's) or listening.
static WANT_TX: Shared<bool> = Shared::new(false);
/// The format the running event took.
static LISTENING: Shared<bool> = Shared::new(false);
/// An abort issued and its event not yet followed by the next.
static ABORTING: Shared<bool> = Shared::new(false);
/// Half-slots from now to the event after an abort.
static MARGIN: Shared<u32> = Shared::new(RESTART_HALF_SLOTS);
/// 0 for LE 1M, 1 for LE 2M.
static RATE: Shared<u8> = Shared::new(0);
static ADDRESS: Shared<[u8; ADDRESS_LEN]> = Shared::new([0; ADDRESS_LEN]);
static PAYLOAD_LEN: Shared<usize> = Shared::new(0);
static IDLE: Shared<Wire> = Shared::new(Wire {
    bytes: [0; MAX_FRAME],
    len: 0,
});
static RX_WINDOW: Shared<u16> = Shared::new(0);
static LISTENING_WINDOW: Shared<u16> = Shared::new(0);
static RSSI_FLOOR: Shared<i8> = Shared::new(0);
static TX_DATA: Shared<usize> = Shared::new(0);
static TX_DESC: Shared<u16> = Shared::new(0);
/// The TX test's length, the descriptor's.
static TEST_LEN: Shared<u8> = Shared::new(0);
static SYNC: Shared<[u8; 4]> = Shared::new([0; 4]);
static CHANNELS: Shared<[Option<u8>; MAX_CHANNELS]> = Shared::new([None; MAX_CHANNELS]);
static CHANNEL: Shared<u8> = Shared::new(0);
static BANDS: [Shared<Band>; MAX_CHANNELS] = [const { Shared::new(NO_BAND) }; MAX_CHANNELS];
static EVENT_HS: Shared<u32> = Shared::new(0);
static EVENT_US: Shared<u64> = Shared::new(0);
/// Whether the event before the current one listened: what it received can finish after the
/// current one started, and is read as its own.
static PREV_LISTENING: Shared<bool> = Shared::new(false);
static LAST_DESC: Shared<[[u32; 5]; RX_DESCRIPTORS]> = Shared::new([[0; 5]; RX_DESCRIPTORS]);
static OLD: Shared<[Option<Hook>; 5]> = Shared::new([None; 5]);
/// What `start` changes and `stop` puts back: the error handler's entry, the frequency table's
/// entry, the core's control and timing registers, the RF test's control.
static SAVED_ERROR: Shared<usize> = Shared::new(0);
static SAVED_FREQ: Shared<u8> = Shared::new(0);
static SAVED_CNTL: Shared<u32> = Shared::new(0);
static SAVED_TIM: Shared<[u32; 2]> = Shared::new([0; 2]);
/// The timing registers as the running test set them.
static OWN_TIM: Shared<[u32; 2]> = Shared::new([0; 2]);
/// The acknowledgement the sending events give, and the two bytes after its sync that the
/// repeat it answers carries.
static ANSWER: Shared<Option<Answer>> = Shared::new(None);
static SAVED_TEST: Shared<u32> = Shared::new(0);
static ERRORS: Shared<u32> = Shared::new(0);
/// Whether a listening event ends at the first window that delivered a frame: a receiver that
/// answers on the repeat, which comes sooner the sooner the next event starts. An abort asked
/// at the window's interrupt's entry is taken; asked later in it, after the frame's
/// processing, the core drops it and the event runs on to a later window (~1 ms more, on the
/// bench).
static EAGER: Shared<bool> = Shared::new(false);
/// The frames of a listening event ended early, processed as it ends (`frm_isr_hook`), once
/// the core placed the next event: placed from the end, which waits for the interrupt they
/// were heard in.
static PENDING: Shared<[Option<Heard>; RX_DESCRIPTORS]> = Shared::new([None; RX_DESCRIPTORS]);
/// Between an event's end and the next one's start: that one takes the format, sync and
/// answer held by then, no abort needed (one would end it).
static BETWEEN: Shared<bool> = Shared::new(false);

/// While `stop` ends the test: the ROM's own abort, asked as the test ends, can be dropped as
/// ours can, and a sending event would then run on with the command unanswered (seen on the
/// bench, once in four stops of a transmitter). Asked again at each window's end.
static ENDING: Shared<bool> = Shared::new(false);

/// Whether listening events end at their first frame ([`EAGER`]).
pub fn set_eager(eager: bool) {
    EAGER.set(eager);
}

type Hook = extern "C" fn(u32, u32, u32, u32, u32, u32) -> u32;

/// The controller's own function a hook stands in front of, called with the hook's arguments:
/// the table's entry `hook` saved in `slot` (0 were there none, which `start` rules out).
fn old(slot: usize, a0: u32, a1: u32, a2: u32, a3: u32, a4: u32, a5: u32) -> u32 {
    OLD.get()
        .get(slot)
        .copied()
        .flatten()
        .map_or(0, |function| function(a0, a1, a2, a3, a4, a5))
}

fn em(offset: u16) -> *mut u8 {
    // SAFETY: a ROM function mapping an exchange-memory offset to an address.
    unsafe { r_emi_get_mem_addr_by_offset(offset) }
}

fn cs_write(at: usize, value: u8) {
    // SAFETY: inside the test's control structure (a few dozen bytes long).
    unsafe { write_volatile(em(EM_CS).add(at), value) }
}

fn cs_read(at: usize) -> u8 {
    // SAFETY: as `cs_write`.
    unsafe { read_volatile(em(EM_CS).add(at)) }
}

/// The core's time, µs (its low 32 bits), from its half-slots of 312.5 µs (28 bits) and its
/// fine count (the half-µs left of the half-slot, from 624 down).
#[expect(clippy::cast_possible_truncation, reason = "the time's low 32 bits")]
#[esp_hal::ram]
pub fn core_us(hs: u32, fine: u16) -> u32 {
    let hs = u64::from(hs & 0x0FFF_FFFF);
    u64::midpoint(hs * 625, u64::from(624_u16.saturating_sub(fine & 0x3FF))) as u32
}

/// The core's time now, µs, sampled as `r_rwip_time_get` does.
#[esp_hal::ram]
pub fn core_now() -> u32 {
    // SAFETY: the core's clock registers: `SAMP` set samples the clock, and clears itself.
    unsafe {
        write_volatile(SLOTCLK, read_volatile(SLOTCLK) | SLOTCLK_SAMP);
        while read_volatile(SLOTCLK) & SLOTCLK_SAMP != 0 {}
        let fine = u16::try_from(read_volatile(FINETIMECNT) & 0x3FF).unwrap_or(0);
        core_us(read_volatile(SLOTCLK), fine)
    }
}
pub fn now() -> Micros {
    esp_hal::time::Instant::now()
        .duration_since_epoch()
        .as_micros()
}

// ---------------------------------------------------------------- frames and frequencies

/// A frame already bit-swapped into the TX buffer: the idle frame.
pub fn put_wire(wire: &Wire) {
    write_frame(wire);
}

/// The frame in the TX buffer, kept here too: a listening event's receptions write over the
/// buffer, so each sending event starts by writing it again.
static SENT: Shared<Wire> = Shared::new(Wire {
    bytes: [0; MAX_FRAME],
    len: 0,
});

#[esp_hal::ram]
fn write_frame(wire: &Wire) {
    SENT.set(*wire);
    copy_frame(wire);
}

/// The frame into the TX buffer, its length into the RF test's register.
#[esp_hal::ram]
fn copy_frame(wire: &Wire) {
    let data = TX_DATA.get() as *mut u8;
    for (at, &byte) in wire.as_bytes().iter().enumerate() {
        // SAFETY: the TX buffer the controller allocated, `TX_BUFFER` bytes, longer than any
        // frame (`MAX_FRAME`).
        unsafe { write_volatile(data.add(at), byte) }
    }
    let len = u32::try_from(wire.len).unwrap_or(0) & TXLENGTH;
    // SAFETY: the RF test's control register, its length fields only.
    unsafe {
        write_volatile(
            RFTESTCNTL,
            (read_volatile(RFTESTCNTL) & !TXLENGTH) | TXLENGTHSRC | TXPKTCNTEN | len,
        );
    }
}

/// The frame of `next`: its payload to the address, or the idle frame.
fn wire(payload: Option<[u8; MAX_PAYLOAD]>) -> Wire {
    payload
        .and_then(|payload| {
            let len = PAYLOAD_LEN.get();
            Frame::new(ADDRESS.get(), payload.get(..len)?)
        })
        .map_or_else(|| IDLE.get(), |frame| Wire::new(&frame))
}

/// The frequency-memory words that tune the synthesiser to `mhz`, as libphy's
/// `get_rf_freq_init` builds them (ESP-IDF 4.4 and esp-radio's alike). Calibrates at `mhz`:
/// before the radio works.
fn calibrate(mhz: u32) -> [u32; 3] {
    // SAFETY: libphy's own functions, called as get_rf_freq_init calls them; its table's
    // entries 110 (an analog register read) and 10 (a clamp) have these signatures.
    unsafe {
        let funcs = g_phyFuns;
        let xtal = *core::ptr::addr_of!(phy_param).cast::<u8>().add(243);
        let read_mask: extern "C" fn(u8, u8, u8, u8, u8) -> u8 =
            core::mem::transmute(*funcs.add(110));
        let clamp: extern "C" fn(i16, i16, i16) -> i16 = core::mem::transmute(*funcs.add(10));
        let s2 = read_mask(98, 1, 6, 3, 0);
        let mut pll = [0_u8; 4];
        set_rfpll_freq(xtal, mhz, 0, pll.as_mut_ptr());
        let cap = i16::try_from(rom2_read_pll_cap()).unwrap_or(0);
        rfpll_set_freq(mhz, xtal, 0, pll.as_mut_ptr());
        let v = clamp(cap, 511, 0).to_le_bytes();
        let high = (v[1] << 4) | s2 | 0x80;
        [
            u32::from(high) << 8 | u32::from(v[0]),
            u32::from(pll[0]) << 16 | u32::from(pll[1]) << 8 | u32::from(pll[2]),
            0,
        ]
    }
}

/// The 21 entries' settings for `channel`: entry 40 on the channel, its neighbours around it.
fn band(channel: u8) -> Band {
    let mut band = NO_BAND;
    for (step, words) in (0_u32..).zip(band.iter_mut()) {
        *words = calibrate(2400 + u32::from(channel) + step - u32::from(SPAN));
    }
    band
}

fn tune(band: &Band) {
    for (entry, words) in (TX_ENTRY - SPAN..).zip(band) {
        let mut words = *words;
        // SAFETY: libphy's writer of one frequency-memory entry (85 of them, 3 words each).
        unsafe { wr_rf_freq_mem(entry, words.as_mut_ptr()) }
    }
}

/// The band calibrated for `channel`, if it is one of the configured.
fn band_of(channel: u8) -> Option<&'static Shared<Band>> {
    let index = CHANNELS.get().iter().position(|&c| c == Some(channel))?;
    BANDS.get(index)
}

// ---------------------------------------------------------------- the engine's controls

/// Aborts the running event: the next one takes the format, sync and rate held now.
#[esp_hal::ram]
fn abort() {
    if BETWEEN.get() {
        return;
    }
    ABORTING.set(true);
    set_descriptor_len();
    request_abort();
}

/// The abort bit, which clears itself.
#[esp_hal::ram]
fn request_abort() {
    // SAFETY: the core's control register.
    unsafe { write_volatile(RWBLECNTL, read_volatile(RWBLECNTL) | RFTEST_ABORT) };
}

/// The TX descriptor's length byte back to the test's: the ROM checks one against the other as
/// an event starts after an abort.
#[esp_hal::ram]
fn set_descriptor_len() {
    let descriptor = TX_DESC.get();
    if descriptor == 0 {
        return;
    }
    // SAFETY: the TX descriptor's header half-word (byte 2), the length in its high byte.
    unsafe {
        let header = em(descriptor).add(2).cast::<u16>();
        let low = read_volatile(header) & 0xFF;
        write_volatile(header, (u16::from(TEST_LEN.get()) << 8) | low);
    }
}

/// The frame the next rounds send. In the controller's interrupt, or in a critical section.
pub fn put(frame: &Frame) {
    write_frame(&Wire::folded(frame));
}

/// Sending (the looping TX format) or listening (the RX format): a new event when it changes.
/// In the controller's interrupt, or in a critical section.
#[esp_hal::ram]
pub fn set_sending(send: bool) {
    if WANT_TX.get() != send {
        WANT_TX.set(send);
        MARGIN.set(RESTART_HALF_SLOTS);
        abort();
    }
}

/// Sending an acknowledgement now: the next event as soon as the ROM takes it (two
/// half-slots), for a short frame written in the interrupt that heard the packet.
#[esp_hal::ram]
pub fn send_now() {
    if !WANT_TX.get() {
        WANT_TX.set(true);
        MARGIN.set(ACK_HALF_SLOTS);
        abort();
    }
}

/// The sync word the next events hold: a new event when it changes. In the controller's
/// interrupt, or in a critical section.
#[esp_hal::ram]
pub fn set_sync(sync: [u8; 4]) {
    if SYNC.get() != sync {
        SYNC.set(sync);
        abort();
    }
}

/// How early the radio starts sending, against the path from the core to the antenna
/// (`RADIOTXRXTIM*.TXPATHDLY`, µs: the core starts that much ahead). The receive path's delay
/// (`RXPATHDLY`) is no lever: raised, it moves the reception's timestamps, not the answer, up
/// to some 40 µs; past that the core misses its turnaround and answers 250 µs late.
#[derive(Clone, Copy)]
pub enum PathDelay {
    /// The controller's own: what it sends starts on time.
    Own,
    /// None: what it sends starts late, and the window after it opens earlier.
    None,
    /// The controller's own plus this many µs (at most [`MAX_ADVANCE_US`]): what it sends
    /// starts earlier.
    Advance(u8),
}

/// The most a send can be advanced: 40 µs of path delay in all. Tried on the bench at a lead
/// of 60 µs, 40 packets each: an advance of 32 µs was answered every time, 40 to 64 never.
pub const MAX_ADVANCE_US: u8 = 32;

/// Sets the send path's delay, at both rates. Anywhere: the registers are the core's.
#[esp_hal::ram]
pub fn set_path_delay(delay: PathDelay) {
    let own = OWN_TIM.get();
    for (register, own) in RADIOTXRXTIM.into_iter().zip(own) {
        let base = own & TXPATHDLY;
        let value = match delay {
            PathDelay::Own => base,
            PathDelay::None => 0,
            PathDelay::Advance(us) => (base + u32::from(us.min(MAX_ADVANCE_US))).min(TXPATHDLY),
        };
        // SAFETY: the radio's timing registers, the send path's delay only.
        unsafe { write_volatile(register, (read_volatile(register) & !TXPATHDLY) | value) };
    }
}

/// An acknowledgement given on a caught repeat.
#[derive(Clone, Copy)]
pub struct Answer {
    /// The acknowledgement.
    pub wire: Wire,
    /// The two bytes after the sync in the repeat (air order): a window that caught others
    /// caught another frame, and goes unanswered.
    pub header: [u8; 2],
    /// The window's `RXMAXBUF`, which cuts the repeat after the header.
    pub max_buf: u8,
}

/// Whether the next sending events answer, and with what. While they do, each window is cut
/// after the header following its sync (`RXMAXBUF` of 1), so that what the event sends next
/// comes a fixed time after the sync whatever the frame's data; and the buffer holds the idle
/// frame but for the one send that follows a caught repeat, written in its interrupt. In the
/// controller's interrupt, or in a critical section.
#[esp_hal::ram]
pub fn set_answer(answer: Option<Answer>) {
    ANSWER.set(answer);
}

/// The receive window the next events hold (taken as an event starts). In the controller's
/// interrupt, or in a critical section.
#[esp_hal::ram]
pub fn set_window(window: u16) {
    RX_WINDOW.set(window);
}

/// The listening window set at start.
pub fn listen_window() -> u16 {
    LISTENING_WINDOW.get()
}

/// Moves to `channel`, one of those calibrated at start: `false` otherwise. In the
/// controller's interrupt, or in a critical section.
pub fn set_channel(channel: u8) -> bool {
    if channel == CHANNEL.get() {
        return true;
    }
    let Some(band) = band_of(channel) else {
        return false;
    };
    CHANNEL.set(channel);
    tune(&band.get());
    true
}

// ---------------------------------------------------------------- the hooks

/// `r_lld_test_freq2chnl`: as a test starts, its control structure.
#[esp_hal::ram]
extern "C" fn freq2chnl_hook(a0: u32, a1: u32, a2: u32, a3: u32, a4: u32, a5: u32) -> u32 {
    // SAFETY: the frequency table (40 entries) and registers named above.
    unsafe {
        write_volatile(
            em(EM_FREQ_TABLE).add(usize::from(TEST_CHANNEL)),
            u8::try_from(BASE_MHZ - 2402).unwrap_or(0),
        );
    }
    if RX_TEST.get() {
        cs_write(CS_CNTL, FORMAT_TEST_RX);
        write_rate();
        cs_write(CS_HOP, TEST_CHANNEL);
        cs_write(CS_HOP + 1, 0);
        cs_write(CS_RXMAXBUF, 0xFF);
        // SAFETY: the core's control register.
        unsafe { write_volatile(RWBLECNTL, read_volatile(RWBLECNTL) | WHITENING_OFF) };
    } else {
        cs_write(CS_CNTL, FORMAT_TEST_TX);
        let descriptor = u16::from_le_bytes([cs_read(CS_TXDESC), cs_read(CS_TXDESC + 1)]);
        // SAFETY: the TX descriptor the test set up: its data pointer at byte 4, then the
        // test's buffer, as long as the length the test was started with (the first frame's).
        unsafe {
            let data = em(read_volatile(em(descriptor).add(4).cast::<u16>()));
            for (at, &byte) in IDLE.get().as_bytes().iter().enumerate() {
                write_volatile(data.add(at), byte);
            }
        }
    }
    old(1, a0, a1, a2, a3, a4, a5)
}

/// The rate into the control structure (`THRCNTL_RATECNTL`: both directions, `ESPwn32`'s).
fn write_rate() {
    let rate = RATE.get();
    cs_write(CS_RATE, (rate << 2) | rate);
    cs_write(CS_RATE + 1, 0x10);
}

/// `r_lld_test_evt_start_cbk`: each event of the test, as the link layer programs it.
#[esp_hal::ram]
extern "C" fn evt_start_hook(a0: u32, a1: u32, a2: u32, a3: u32, a4: u32, a5: u32) -> u32 {
    // SAFETY: `lld_test_env` holds the test's element (time in half-slots at word 1), which
    // is the argument when it is ours.
    unsafe {
        if a0 == lld_test_env as u32 {
            EVENT_HS.set(read_volatile((a0 as *const u32).add(1)));
            EVENT_US.set(now());
        }
    }
    let result = old(0, a0, a1, a2, a3, a4, a5);
    if RX_TEST.get() {
        for (at, byte) in SYNC.get().into_iter().enumerate() {
            cs_write(CS_SYNC + at, byte.reverse_bits());
        }
        let [low, high] = RX_WINDOW.get().to_le_bytes();
        cs_write(CS_RXWIN, low);
        cs_write(CS_RXWIN + 1, high);
        write_rate();
        cs_write(CS_RXMAXBUF, 0xFF);
        let send = WANT_TX.get();
        PREV_LISTENING.set(LISTENING.get());
        LISTENING.set(!send);
        if send {
            // Answering: nothing valid goes out but the answer, written as its repeat is caught.
            copy_frame(&if ANSWER.get().is_some() {
                IDLE.get()
            } else {
                SENT.get()
            });
            cs_write(
                CS_RXMAXBUF,
                ANSWER.get().map_or(0xFF, |answer| answer.max_buf),
            );
            cs_write(CS_CNTL, FORMAT_TEST_TX);
            let [low, high] = TX_DESC.get().to_le_bytes();
            cs_write(CS_TXDESC, low);
            cs_write(CS_TXDESC + 1, high);
        } else {
            cs_write(CS_CNTL, FORMAT_TEST_RX);
        }
    }
    result
}

/// `r_lld_test_rx_isr`: a window's end, or a frame heard. What it kept goes to the driver,
/// whose answer goes out next.
#[esp_hal::ram]
extern "C" fn rx_isr_hook(a0: u32, a1: u32, a2: u32, a3: u32, a4: u32, a5: u32) -> u32 {
    // An aborted event's window, before the event's end: no round (the event that follows
    // starts over).
    let aborted = ABORTING.get();
    if aborted || ENDING.get() {
        // The core drops an abort it cannot take where it is (the bit clears itself all the
        // same): a sending event asked to stop could run on for good. Asked again at each
        // window's end, until the event ends (`frm_isr_hook`), or the test does ([`ENDING`]).
        request_abort();
    }
    let listening = LISTENING.get();
    let mut heard = [None; RX_DESCRIPTORS];
    collect(listening, &mut heard);
    if EAGER.get()
        && listening
        && !aborted
        && heard
            .iter()
            .flatten()
            .any(|heard| matches!(heard, Heard::Frame { .. }))
    {
        MARGIN.set(ACK_HALF_SLOTS);
        abort();
        deliver_pending();
        PENDING.set(heard);
        return old(2, a0, a1, a2, a3, a4, a5);
    }
    deliver_pending();
    match DRIVER.get() {
        Driver::None => {}
        Driver::Raw(step) => {
            let floor = RSSI_FLOOR.get();
            let capture = heard
                .iter()
                .flatten()
                .fold(None, |kept, heard| match *heard {
                    Heard::Window {
                        bytes,
                        status,
                        rssi,
                        ..
                    } if status & 1 == 0 && rssi >= floor => Some(Capture { bytes, rssi }),
                    _ => kept,
                });
            apply(step(capture, now()));
        }
        Driver::Esb => {
            // The answer first, its time counted from the repeat's sync; then the frames the
            // listening events finished, whenever they are read; then the sending event's
            // windows.
            let answered = !listening && !aborted && answer(&heard);
            for heard in heard.iter().flatten() {
                if matches!(heard, Heard::Frame { .. }) {
                    crate::esb::heard(*heard);
                }
            }
            if !listening && !aborted {
                crate::esb::window_end(&heard, answered);
            }
        }
    }
    old(2, a0, a1, a2, a3, a4, a5)
}

/// The latest a caught repeat's answer is written, after the sync (µs): the core reads the
/// buffer as it starts sending, some 200 µs after the sync (the interrupt comes 25 µs after).
const ANSWER_DEADLINE_US: u32 = 140;
/// The longest an answer takes to go out once written: the turnaround and the longest
/// acknowledgement (41 bytes at 1 Mbit/s), with margin.
const ANSWER_SEND_US: u32 = 800;

/// The answer to a repeat a window caught, when one did and in time: the acknowledgement into
/// the buffer for the one send that follows, then, once it went out (the RF test's count of
/// frames sent moved on), the idle frame back. A window that caught anything else is answered
/// with the idle frame: its frame is not the one acknowledged. Whether the answer went out.
#[esp_hal::ram]
fn answer(heard: &[Option<Heard>; RX_DESCRIPTORS]) -> bool {
    let Some(answer) = ANSWER.get() else {
        return false;
    };
    let caught = heard.iter().flatten().any(|heard| {
        matches!(*heard, Heard::Window { bytes, status, sync_us, .. }
            if status & 1 == 0
                && bytes == answer.header
                && core_now().wrapping_sub(sync_us) < ANSWER_DEADLINE_US)
    });
    if !caught {
        return false;
    }
    // SAFETY: the RF test's status register, read only.
    let count = || unsafe { read_volatile(RFTESTTXSTAT) };
    let before = count();
    copy_frame(&answer.wire);
    let start = core_now();
    let mut sent = false;
    while core_now().wrapping_sub(start) < ANSWER_SEND_US {
        if count() != before {
            sent = true;
            break;
        }
    }
    copy_frame(&IDLE.get());
    sent
}

/// Whether the core's time `stamp` (half-slots, 28 bits) is at or after the current event's
/// start.
fn since_event(stamp: u32) -> bool {
    stamp.wrapping_sub(EVENT_HS.get()) & 0x0FFF_FFFF < 0x0800_0000
}

/// The descriptors the core finished since the last look, read into `heard`: header bytes
/// sending, whole frames listening.
#[esp_hal::ram]
fn collect(listening: bool, heard: &mut [Option<Heard>; RX_DESCRIPTORS]) {
    let descriptors = em(EM_RX_DESC).cast::<u32>();
    let mut last = LAST_DESC.get();
    for (index, (seen, slot)) in last.iter_mut().zip(heard.iter_mut()).enumerate() {
        let mut words = [0_u32; 5];
        for (at, word) in words.iter_mut().enumerate() {
            // SAFETY: eight descriptors of five words at EM_RX_DESC.
            *word = unsafe { read_volatile(descriptors.add(index * 5 + at)) };
        }
        if words == *seen {
            continue;
        }
        // Done (`RXDONE`), not yet freed by the ROM: its buffer still named in it.
        if words[0] & RX_DONE == 0 {
            continue;
        }
        let status = u16::try_from(words[0] >> 16).unwrap_or(0);
        // The same reception seen again (its timestamps unchanged).
        let again = words[2] == seen[2] && words[3] == seen[3];
        *seen = words;
        if again {
            continue;
        }
        let [first, second, rssi, _] = words[1].to_le_bytes();
        let rssi = i8::from_le_bytes([rssi]);
        let header = [first.reverse_bits(), second.reverse_bits()];
        // A reception from before the current event started is the event before's.
        let listening = if since_event(words[2]) {
            listening
        } else {
            PREV_LISTENING.get()
        };
        let pointer = u16::try_from(words[4] >> 16).unwrap_or(0);
        *slot = if listening {
            (pointer != 0)
                .then(|| em(pointer).cast_const())
                .map(|buffer| {
                    let mut bytes = [0_u8; 2 + FRAME_TAIL];
                    bytes[..2].copy_from_slice(&header);
                    for (at, byte) in bytes[2..].iter_mut().enumerate() {
                        // SAFETY: a receive buffer of the ROM's pool, read only.
                        *byte = unsafe { read_volatile(buffer.add(at)) }.reverse_bits();
                    }
                    Heard::Frame { bytes, rssi }
                })
        } else {
            Some(Heard::Window {
                bytes: header,
                status,
                rssi,
                stamp: words[2],
                sync_us: core_us(words[2], u16::try_from(words[3] & 0xFFFF).unwrap_or(0)),
            })
        };
    }
    LAST_DESC.set(last);
}

/// The next round of a [`Step`]'s loop: the frame in the buffer, the channel in the frequency
/// memory, and a new event when the sync changes.
fn apply(next: Next) {
    write_frame(&wire(next.payload));
    set_channel(next.channel);
    set_sync(next.sync);
}

/// The arbiter's insert: once the loop runs, the test's next event four half-slots from now
/// rather than « as soon as possible », which waits for the aborted event's planned end. Not
/// as a test starts: the controller's own time is the right one then (ours faulted it).
#[esp_hal::ram]
extern "C" fn insert_hook(a0: u32, a1: u32, a2: u32, a3: u32, a4: u32, a5: u32) -> u32 {
    // SAFETY: as in `evt_start_hook`; half-word 10 of the element is its « as soon as
    // possible » setting.
    unsafe {
        if a0 == lld_test_env as u32 && !matches!(DRIVER.get(), Driver::None) && EVENT_US.get() != 0
        {
            let since = now().saturating_sub(EVENT_US.get());
            let half_slots = u32::try_from(since * 2 / 625).unwrap_or(u32::MAX);
            let at = EVENT_HS
                .get()
                .wrapping_add(half_slots)
                .wrapping_add(MARGIN.get())
                & 0x0FFF_FFFF;
            write_volatile((a0 as *mut u32).add(1), at);
            write_volatile((a0 as *mut u16).add(10), 0);
        }
    }
    old(3, a0, a1, a2, a3, a4, a5)
}

#[esp_hal::ram]
/// `r_lld_test_frm_isr`: an event's end. An aborted event ends here: the interrupts after
/// it are the next event's.
extern "C" fn frm_isr_hook(a0: u32, a1: u32, a2: u32, a3: u32, a4: u32, a5: u32) -> u32 {
    ABORTING.set(false);
    let result = old(4, a0, a1, a2, a3, a4, a5);
    BETWEEN.set(true);
    deliver_pending();
    BETWEEN.set(false);
    result
}

/// The frames put aside by an early end, to the driver.
#[esp_hal::ram]
fn deliver_pending() {
    let pending = PENDING.get();
    if pending.iter().all(Option::is_none) {
        return;
    }
    PENDING.set([None; RX_DESCRIPTORS]);
    if matches!(DRIVER.get(), Driver::Esb) {
        for heard in pending.iter().flatten() {
            if matches!(heard, Heard::Frame { .. }) {
                crate::esb::heard(*heard);
            }
        }
    }
}

/// `r_rwble_isr`'s error handler, which the controller leaves empty (it asserts): counted,
/// for a debugger.
#[esp_hal::ram]
extern "C" fn error_hook(_kind: u32) -> u32 {
    ERRORS.set(ERRORS.get().wrapping_add(1));
    0
}

fn table() -> *mut *const () {
    // SAFETY: the ROM's pointer to the link layer's table, set before the controller runs.
    unsafe { *core::ptr::addr_of!(r_ip_funcs_p) }
}

fn hook(index: usize, slot: usize, function: *const ()) {
    // SAFETY: an index inside the table (738 entries); the saved entry is the controller's own
    // function, which takes at most six register words (or null, which becomes `None`), and is
    // called by ours.
    unsafe {
        let entry = table().add(index);
        let mut saved = OLD.get();
        if let Some(saved) = saved.get_mut(slot) {
            *saved = core::mem::transmute::<*const (), Option<Hook>>(*entry);
        }
        OLD.set(saved);
        *entry = function;
    }
}

// ---------------------------------------------------------------- the controller's commands

/// The libphy versions checked on a bench: the first field of `get_phy_version_str`.
const KNOWN_PHY: &[&str] = &["1235"];

/// The controller and libphy as this crate knows them, before anything is hooked: each table
/// entry hooked still the ROM's own function (an esp-radio that patched one would be hooked
/// wrong), and a libphy whose frequency memory was checked.
fn known_controller() -> Result<(), Fault> {
    let expected: [(usize, usize); 4] = [
        (
            IPF_EVT_START,
            r_lld_test_evt_start_cbk as *const () as usize,
        ),
        (IPF_FREQ2CHNL, r_lld_test_freq2chnl as *const () as usize),
        (IPF_RX_ISR, r_lld_test_rx_isr as *const () as usize),
        (IPF_INSERT, r_sch_arb_insert as *const () as usize),
    ];
    for (index, function) in expected {
        // SAFETY: an index inside the table (738 entries), read only.
        let entry = unsafe { read_volatile(table().add(index)) } as usize;
        if entry != function {
            return Err(Fault::UnknownController);
        }
    }
    // The receive descriptors' ring: RX_DESCRIPTORS of them, back to the first.
    let mut at = EM_RX_DESC;
    for index in 0..RX_DESCRIPTORS {
        let expected = EM_RX_DESC + u16::try_from(index * 20).unwrap_or(0);
        // SAFETY: a descriptor's first half-word, inside the exchange memory, read only.
        let next = unsafe { read_volatile(em(at).cast::<u16>()) } & RX_NEXT;
        if at != expected {
            return Err(Fault::UnknownController);
        }
        at = next;
    }
    if at != EM_RX_DESC {
        return Err(Fault::UnknownController);
    }
    // SAFETY: libphy's version, a static NUL-terminated string.
    let version = unsafe { core::ffi::CStr::from_ptr(get_phy_version_str().cast()) };
    let number = version
        .to_bytes()
        .split(|&b| b == b',')
        .next()
        .unwrap_or_default();
    if cfg!(feature = "unchecked-phy") || KNOWN_PHY.iter().any(|known| known.as_bytes() == number) {
        Ok(())
    } else {
        Err(Fault::UnknownPhy)
    }
}

/// One HCI command, waited for 50 ms at most (start-up only).
fn command<H: Read + Write>(ble: &mut H, packet: &[u8], opcode: u16) -> Result<(), Fault> {
    let _ = ble.write(packet);
    let start = now();
    let mut buffer = [0_u8; 64];
    while now().saturating_sub(start) < 50_000 {
        let read = ble.read(&mut buffer).unwrap_or(0);
        if let [0x04, 0x0E, _, _, low, high, status, ..] = buffer[..read.min(64)]
            && u16::from_le_bytes([low, high]) == opcode
        {
            return if status == 0 {
                Ok(())
            } else {
                Err(Fault::Command(opcode, Some(status)))
            };
        }
    }
    Err(Fault::Command(opcode, None))
}

/// A busy wait, start-up only: the ROM needs a test held before it is ended.
fn wait(micros: u64) {
    let start = now();
    while now().saturating_sub(start) < micros {}
}

// ---------------------------------------------------------------- starting

/// What the engine starts with, whoever drives it.
pub struct Engine<'a> {
    /// The channels calibrated, the first one at start.
    pub channels: &'a [u8],
    pub rate: Rate,
    pub rx_window: u16,
    pub sync: [u8; 4],
    /// The frame in the buffer at start, whose length the TX test is started with.
    pub first: Wire,
    /// Listening (the RX format) from the start, rather than sending.
    pub listen: bool,
    /// The send path's delay at 0, for the window after a frame to open sooner.
    pub early_window: bool,
    pub driver: Driver,
}

/// The channels checked and calibrated, where the hooks read them.
fn calibrate_channels(channels: &[u8]) -> Result<(), Fault> {
    if channels.is_empty()
        || channels.len() > MAX_CHANNELS
        || channels.iter().any(|&channel| channel > MAX_CHANNEL)
    {
        return Err(Fault::Config);
    }
    let mut slots = [None; MAX_CHANNELS];
    for ((slot, &channel), shared) in slots.iter_mut().zip(channels).zip(&BANDS) {
        *slot = Some(channel);
        shared.set(band(channel));
    }
    CHANNELS.set(slots);
    CHANNEL.set(channels[0]);
    Ok(())
}

/// Starts the engine: see [`start`]'s contract, which every caller holds.
pub fn run<H: Read + Write>(ble: &mut H, engine: &Engine<'_>) -> Result<(), Fault> {
    if !matches!(DRIVER.get(), Driver::None) {
        return Err(Fault::AlreadyStarted);
    }
    // Before anything is touched; once hooked, the table holds ours.
    if !HOOKED.get() {
        known_controller()?;
    }
    RX_TEST.set(false);
    WANT_TX.set(false);
    command(ble, &[0x01, 0x03, 0x0C, 0], 0x0C03)?;
    calibrate_channels(engine.channels)?;
    save();
    RATE.set(match engine.rate {
        Rate::Mbps1 => 0,
        Rate::Mbps2 => 1,
    });
    RX_WINDOW.set(engine.rx_window);
    LISTENING_WINDOW.set(engine.rx_window);
    SYNC.set(engine.sync);
    IDLE.set(engine.first);
    if let Some(band) = band_of(CHANNEL.get()) {
        tune(&band.get());
    }
    // Once: hooked twice, a hook would save itself as the function it calls, and recurse.
    if !HOOKED.get() {
        HOOKED.set(true);
        hook(IPF_EVT_START, 0, evt_start_hook as *const ());
        hook(IPF_FREQ2CHNL, 1, freq2chnl_hook as *const ());
        hook(IPF_RX_ISR, 2, rx_isr_hook as *const ());
        hook(IPF_INSERT, 3, insert_hook as *const ());
        hook(IPF_FRM_ISR, 4, frm_isr_hook as *const ());
        // SAFETY: an index inside the table; the controller leaves it empty.
        unsafe { *table().add(IPF_ERROR) = error_hook as *const () };
    }

    // A TX test first, for its descriptor: held 20 ms, since ending a test sooner faults the
    // ROM. Its length the longest frame's: the core fetches no more of the buffer than the
    // descriptor says, whatever length the RF test's register then sends.
    let len = u8::try_from(MAX_FRAME).unwrap_or(u8::MAX);
    command(
        ble,
        &[0x01, 0x34, 0x20, 4, TEST_CHANNEL, len, TEST_PAYLOAD_TYPE, 1],
        0x2034,
    )?;
    wait(20_000);
    command(ble, &[0x01, 0x1F, 0x20, 0], 0x201F)?;
    let descriptor = u16::from_le_bytes([cs_read(CS_TXDESC), cs_read(CS_TXDESC + 1)]);
    TX_DESC.set(descriptor);
    TEST_LEN.set(len);
    // A buffer of the controller's own keeps its exchange-memory mapping (the test's loses it
    // when the test ends).
    // SAFETY: the ROM's allocator; the descriptor's header at byte 2, data pointer at byte 4.
    unsafe {
        let buffer = r_ble_util_buf_adv_tx_alloc(TX_BUFFER);
        TX_DATA.set(em(buffer) as usize);
        let entry = em(descriptor);
        let header = read_volatile(entry.add(2).cast::<u16>());
        write_volatile(entry.add(4).cast::<u16>(), buffer);
        write_volatile(
            entry.add(2).cast::<u16>(),
            (u16::from(len) << 8) | (header & 0xFF),
        );
    }
    write_frame(&engine.first);

    // The one receiver test, then its events in the format asked.
    RX_TEST.set(true);
    command(ble, &[0x01, 0x33, 0x20, 3, TEST_CHANNEL, 1, 0], 0x2033)?;
    wait(50_000);
    // Once the test runs: starting it sets the timings, the send path's delay among them.
    // SAFETY: the radio's timing registers, read.
    OWN_TIM.set(RADIOTXRXTIM.map(|register| unsafe { read_volatile(register) }));
    set_path_delay(if engine.early_window {
        PathDelay::None
    } else {
        PathDelay::Own
    });
    DRIVER.set(engine.driver);
    WANT_TX.set(!engine.listen);
    abort();
    Ok(())
}

/// What `start` changes, kept for `stop`.
fn save() {
    // SAFETY: the frequency table's test entry and the registers named above, read only.
    unsafe {
        SAVED_FREQ.set(read_volatile(
            em(EM_FREQ_TABLE).add(usize::from(TEST_CHANNEL)),
        ));
        SAVED_CNTL.set(read_volatile(RWBLECNTL));
        SAVED_TIM.set([
            read_volatile(RADIOTXRXTIM[0]),
            read_volatile(RADIOTXRXTIM[1]),
        ]);
        SAVED_TEST.set(read_volatile(RFTESTCNTL));
        if !HOOKED.get() {
            SAVED_ERROR.set(*table().add(IPF_ERROR) as usize);
        }
    }
}

/// Ends the radio and gives the controller back.
///
/// The test ended, the hooks out, the registers, the frequency memory and the frequency table
/// as they were, the controller reset. It can then serve a Bluetooth stack, or [`start`] the
/// radio again.
///
/// # Safety
/// As [`start`]'s, `ble` the same controller's HCI.
///
/// # Errors
/// [`Fault::NotStarted`] when the radio does not run; [`Fault::Command`] when a controller
/// command fails (the hooks are out and the registers back all the same).
pub unsafe fn stop<H: Read + Write>(ble: &mut H) -> Result<(), Fault> {
    if matches!(DRIVER.get(), Driver::None) {
        return Err(Fault::NotStarted);
    }
    // The hooks step aside: the controller's own test from here on.
    critical_section::with(|_| {
        DRIVER.set(Driver::None);
        RX_TEST.set(false);
        WANT_TX.set(false);
        ENDING.set(true);
    });
    let ended = command(ble, &[0x01, 0x1F, 0x20, 0], 0x201F);
    ENDING.set(false);
    wait(10_000);
    // SAFETY: the table's entries this crate hooked, given back the functions saved from them;
    // the registers and memory `save` read.
    unsafe {
        let saved = OLD.get();
        for (index, slot) in [
            (IPF_EVT_START, 0),
            (IPF_FREQ2CHNL, 1),
            (IPF_RX_ISR, 2),
            (IPF_INSERT, 3),
            (IPF_FRM_ISR, 4),
        ] {
            if let Some(Some(function)) = saved.get(slot) {
                *table().add(index) = *function as *const ();
            }
        }
        *table().add(IPF_ERROR) = SAVED_ERROR.get() as *const ();
        OLD.set([None; 5]);
        HOOKED.set(false);
        write_volatile(RWBLECNTL, SAVED_CNTL.get() & !RFTEST_ABORT);
        let [one, two] = SAVED_TIM.get();
        write_volatile(RADIOTXRXTIM[0], one);
        write_volatile(RADIOTXRXTIM[1], two);
        write_volatile(RFTESTCNTL, SAVED_TEST.get());
        write_volatile(
            em(EM_FREQ_TABLE).add(usize::from(TEST_CHANNEL)),
            SAVED_FREQ.get(),
        );
    }
    // The synthesiser's entries back on their own frequencies.
    tune(&band(BASE_MHZ_CHANNEL));
    CHANNEL.set(0);
    CHANNELS.set([None; MAX_CHANNELS]);
    EVENT_US.set(0);
    LAST_DESC.set([[0; 5]; RX_DESCRIPTORS]);
    crate::esb::reset();
    let reset = command(ble, &[0x01, 0x03, 0x0C, 0], 0x0C03);
    ended.and(reset)
}

/// Starts the radio's loop: from then on `step` decides every round, in the controller's
/// interrupt.
///
/// The channels calibrated, the hooks in, the one receiver test switched to the looping
/// format. One radio at a time (this or [`crate::esb::start`]): [`stop`] ends it and gives the
/// controller back. A start that failed may be tried again.
///
/// `ble` is the controller's HCI: esp-radio's `BleConnector`, freshly made. Its `read` must
/// return 0 at once when nothing is waiting, as `BleConnector`'s does.
///
/// # Safety
/// `start` writes to the Bluetooth controller's memory and registers, which `ble` stands for
/// but cannot prove:
///
/// - the chip is an ESP32-C3 whose Bluetooth controller is initialised and running, and `ble`
///   is its HCI (holding esp-radio's `BleConnector` is that);
/// - the controller is used for nothing else while the radio runs (from `start` to [`stop`]): no
///   advertising, no scan, no connection, no other HCI traffic.
///
/// # Errors
/// When the configuration is out of bounds, the radio already started, the controller or
/// libphy is not one this crate knows, or a controller command fails.
pub unsafe fn start<H: Read + Write>(
    ble: &mut H,
    config: &Config<'_>,
    step: Step,
) -> Result<(), Fault> {
    let payload_len = usize::from(config.payload_len);
    if payload_len > MAX_PAYLOAD {
        return Err(Fault::Config);
    }
    let idle =
        Frame::new(config.idle_address, &[0; MAX_PAYLOAD][..payload_len]).ok_or(Fault::Config)?;
    ADDRESS.set(config.address);
    PAYLOAD_LEN.set(payload_len);
    RSSI_FLOOR.set(config.rssi_floor);
    run(
        ble,
        &Engine {
            channels: config.channels,
            rate: config.rate,
            rx_window: config.rx_window,
            sync: config.sync,
            first: Wire::new(&idle),
            listen: false,
            early_window: false,
            driver: Driver::Raw(step),
        },
    )
}
