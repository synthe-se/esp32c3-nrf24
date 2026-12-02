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
//!   start faults the ROM), is the radio's only activity; its events are switched to the TX
//!   test's format, in which the core loops by itself: it sends its buffer, listens a window
//!   (`RXWINCNTL`), sends again;
//! - in that format the core keeps, of what it hears, only the two bytes after its sync word,
//!   in a receive descriptor's header; the sync is taken as an event starts, so a change of sync
//!   aborts the event (`RFTEST_ABORT`) and the next one takes it;
//! - CRC checking and whitening are off, and every byte is bit-swapped (the core sends least
//!   significant bit first, the nRF24 most significant first);
//! - at each window's end (the receive interrupt) the next frame goes into the buffer, decided
//!   by the step given to [`start`].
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

use crate::air::{ADDRESS_LEN, Frame, MAX_FRAME, MAX_PAYLOAD};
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
/// receive descriptors (eight, 20 bytes each).
const EM_FREQ_TABLE: u16 = 0x100;
const EM_CS: u16 = 0x400;
const EM_RX_DESC: u16 = 0x1000;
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
/// The core's control register: CRC checking and whitening off; the RF test's abort.
const RWBLECNTL: *mut u32 = 0x6003_1000 as *mut u32;
const CRC_WHITENING_OFF: u32 = (1 << 16) | (1 << 17) | (1 << 18);
const RFTEST_ABORT: u32 = 1 << 26;
/// The test's channel index, and the frequency its table entry names: 2440 MHz, whose
/// synthesiser entry (40) the frames go out on; the receiver takes a neighbouring one.
const TEST_CHANNEL: u8 = 39;
const BASE_MHZ: u32 = 2440;
const TX_ENTRY: u8 = 40;
/// The entries moved with it: 2430 to 2450 MHz.
const SPAN: u8 = 10;
/// The link layer's functions hooked, by index in its table.
const IPF_EVT_START: usize = 127;
const IPF_FREQ2CHNL: usize = 128;
const IPF_RX_ISR: usize = 132;
const IPF_INSERT: usize = 428;
const IPF_ERROR: usize = 465;
/// The highest nRF24 channel.
const MAX_CHANNEL: u8 = 125;
/// The TX buffer allocated from the controller.
const TX_BUFFER: u16 = 64;

// ---------------------------------------------------------------- shared with the hooks

/// A value written by one side (the controller's interrupt, or the start before it runs) and
/// read by the other with volatile accesses: one core, no atomics on this target.
struct Shared<T>(UnsafeCell<T>);

// SAFETY: one core; each value is written by one side only, word-sized or copied whole while
// the other side does not run (before the hooks are in, or inside the interrupt).
unsafe impl<T> Sync for Shared<T> {}

impl<T: Copy> Shared<T> {
    const fn new(value: T) -> Self {
        Self(UnsafeCell::new(value))
    }
    fn get(&self) -> T {
        // SAFETY: a valid, initialised cell; see `Sync` above.
        unsafe { read_volatile(self.0.get()) }
    }
    fn set(&self, value: T) {
        // SAFETY: as `get`.
        unsafe { write_volatile(self.0.get(), value) }
    }
}

/// Settings of the synthesiser for the 21 entries around the test channel, for one channel.
type Band = [[u32; 3]; 2 * SPAN as usize + 1];
const NO_BAND: Band = [[0; 3]; 2 * SPAN as usize + 1];

/// A frame ready for the core: its bytes bit-swapped, and its length.
#[derive(Clone, Copy)]
struct Wire {
    bytes: [u8; MAX_FRAME],
    len: usize,
}

impl Wire {
    fn new(frame: &Frame) -> Self {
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
    fn as_bytes(&self) -> &[u8] {
        self.bytes.get(..self.len).unwrap_or_default()
    }
}

static HOOKED: Shared<bool> = Shared::new(false);
static STEP: Shared<Option<Step>> = Shared::new(None);
static RX_TEST: Shared<bool> = Shared::new(false);
static WANT_TX: Shared<bool> = Shared::new(false);
static ADDRESS: Shared<[u8; ADDRESS_LEN]> = Shared::new([0; ADDRESS_LEN]);
static PAYLOAD_LEN: Shared<usize> = Shared::new(0);
static IDLE: Shared<Wire> = Shared::new(Wire {
    bytes: [0; MAX_FRAME],
    len: 0,
});
static RX_WINDOW: Shared<u16> = Shared::new(0);
static RSSI_FLOOR: Shared<i8> = Shared::new(0);
static TX_DATA: Shared<usize> = Shared::new(0);
static TX_DESC: Shared<u16> = Shared::new(0);
static SYNC: Shared<[u8; 4]> = Shared::new([0; 4]);
static CHANNELS: Shared<[Option<u8>; MAX_CHANNELS]> = Shared::new([None; MAX_CHANNELS]);
static CHANNEL: Shared<u8> = Shared::new(0);
static BANDS: [Shared<Band>; MAX_CHANNELS] = [const { Shared::new(NO_BAND) }; MAX_CHANNELS];
static EVENT_HS: Shared<u32> = Shared::new(0);
static EVENT_US: Shared<u64> = Shared::new(0);
static LAST_DESC: Shared<[[u32; 5]; 8]> = Shared::new([[0; 5]; 8]);
static OLD: Shared<[Option<Hook>; 4]> = Shared::new([None; 4]);
static ERRORS: Shared<u32> = Shared::new(0);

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

fn now() -> Micros {
    esp_hal::time::Instant::now()
        .duration_since_epoch()
        .as_micros()
}

// ---------------------------------------------------------------- frames and frequencies

fn write_frame(wire: &Wire) {
    let data = TX_DATA.get() as *mut u8;
    for (at, &byte) in wire.as_bytes().iter().enumerate() {
        // SAFETY: the TX buffer the controller allocated, `TX_BUFFER` bytes, longer than any
        // frame (`MAX_FRAME`).
        unsafe { write_volatile(data.add(at), byte) }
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
        cs_write(CS_RATE, 0);
        cs_write(CS_RATE + 1, 0x10);
        cs_write(CS_HOP, TEST_CHANNEL);
        cs_write(CS_HOP + 1, 0);
        cs_write(CS_RXMAXBUF, 0xFF);
        // SAFETY: the core's control register.
        unsafe { write_volatile(RWBLECNTL, read_volatile(RWBLECNTL) | CRC_WHITENING_OFF) };
    } else {
        cs_write(CS_CNTL, FORMAT_TEST_TX);
        let descriptor = u16::from_le_bytes([cs_read(CS_TXDESC), cs_read(CS_TXDESC + 1)]);
        // SAFETY: the TX descriptor the test set up: its data pointer at byte 4, then the
        // test's buffer, as long as the length the test was started with (the idle frame's).
        unsafe {
            let data = em(read_volatile(em(descriptor).add(4).cast::<u16>()));
            for (at, &byte) in IDLE.get().as_bytes().iter().enumerate() {
                write_volatile(data.add(at), byte);
            }
        }
    }
    old(1, a0, a1, a2, a3, a4, a5)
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
        if WANT_TX.get() {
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

/// `r_lld_test_rx_isr`: a window's end. What it kept goes to the step, whose answer goes out
/// next.
#[esp_hal::ram]
extern "C" fn rx_isr_hook(a0: u32, a1: u32, a2: u32, a3: u32, a4: u32, a5: u32) -> u32 {
    let heard = take_capture();
    if let Some(step) = STEP.get() {
        apply(step(heard, now()));
    }
    old(2, a0, a1, a2, a3, a4, a5)
}

/// The receive descriptor finished since the last window, if any, read once: a finished
/// descriptor is touched again later with the same reception's timestamps (words 2 and 3).
fn take_capture() -> Option<Capture> {
    let descriptors = em(EM_RX_DESC).cast::<u32>();
    let mut last = LAST_DESC.get();
    let mut heard = None;
    for (index, seen) in last.iter_mut().enumerate() {
        let mut words = [0_u32; 5];
        for (at, word) in words.iter_mut().enumerate() {
            // SAFETY: eight descriptors of five words at EM_RX_DESC.
            *word = unsafe { read_volatile(descriptors.add(index * 5 + at)) };
        }
        if words == *seen {
            continue;
        }
        let status = words[0] >> 16;
        if status & 0x8000 == 0 {
            continue;
        }
        let again = words[2] == seen[2] && words[3] == seen[3];
        *seen = words;
        let [first, second, rssi, _] = words[1].to_le_bytes();
        let rssi = i8::from_le_bytes([rssi]);
        if again || status & 1 != 0 || rssi < RSSI_FLOOR.get() {
            continue;
        }
        heard = Some(Capture {
            bytes: [first.reverse_bits(), second.reverse_bits()],
            rssi,
        });
    }
    LAST_DESC.set(last);
    heard
}

/// The next round of the loop: the frame in the buffer, the channel in the frequency memory,
/// and a new event when the sync changes.
fn apply(next: Next) {
    write_frame(&wire(next.payload));
    if next.channel != CHANNEL.get()
        && let Some(band) = band_of(next.channel)
    {
        CHANNEL.set(next.channel);
        tune(&band.get());
    }
    if next.sync != SYNC.get() {
        SYNC.set(next.sync);
        abort();
    }
}

fn abort() {
    // SAFETY: the core's control register; the abort bit clears itself.
    unsafe { write_volatile(RWBLECNTL, read_volatile(RWBLECNTL) | RFTEST_ABORT) };
}

/// The arbiter's insert: once the loop runs, the test's next event two half-slots from now
/// rather than « as soon as possible », which waits for the aborted event's planned end. Not
/// as a test starts: the controller's own time is the right one then (ours faulted it).
#[esp_hal::ram]
extern "C" fn insert_hook(a0: u32, a1: u32, a2: u32, a3: u32, a4: u32, a5: u32) -> u32 {
    // SAFETY: as in `evt_start_hook`; half-word 10 of the element is its « as soon as
    // possible » setting.
    unsafe {
        if a0 == lld_test_env as u32 && STEP.get().is_some() && EVENT_US.get() != 0 {
            let since = now().saturating_sub(EVENT_US.get());
            let half_slots = u32::try_from(since * 2 / 625).unwrap_or(u32::MAX);
            let at = EVENT_HS.get().wrapping_add(half_slots).wrapping_add(2) & 0x0FFF_FFFF;
            write_volatile((a0 as *mut u32).add(1), at);
            write_volatile((a0 as *mut u16).add(10), 0);
        }
    }
    old(3, a0, a1, a2, a3, a4, a5)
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

/// The configuration checked and copied where the hooks read it.
fn configure(config: &Config<'_>) -> Result<(), Fault> {
    let payload_len = usize::from(config.payload_len);
    let channels = config.channels;
    if payload_len > MAX_PAYLOAD
        || channels.is_empty()
        || channels.len() > MAX_CHANNELS
        || channels.iter().any(|&channel| channel > MAX_CHANNEL)
    {
        return Err(Fault::Config);
    }
    let idle =
        Frame::new(config.idle_address, &[0; MAX_PAYLOAD][..payload_len]).ok_or(Fault::Config)?;
    ADDRESS.set(config.address);
    PAYLOAD_LEN.set(payload_len);
    IDLE.set(Wire::new(&idle));
    RX_WINDOW.set(config.rx_window);
    RSSI_FLOOR.set(config.rssi_floor);
    SYNC.set(config.sync);
    let mut slots = [None; MAX_CHANNELS];
    for ((slot, &channel), shared) in slots.iter_mut().zip(channels).zip(&BANDS) {
        *slot = Some(channel);
        shared.set(band(channel));
    }
    CHANNELS.set(slots);
    CHANNEL.set(channels[0]);
    Ok(())
}

/// Starts the radio.
///
/// The channels calibrated, the hooks in, the one receiver test switched to the looping
/// format: from then on `step` decides every round, in the controller's interrupt. Once per
/// boot: the hooks stay in for the chip's life. A start that failed may be tried again.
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
/// - the controller is used for nothing else, before or after: no advertising, no scan, no
///   connection, no other HCI traffic, for the chip's life.
///
/// # Errors
/// When the configuration is out of bounds, the radio already started, the controller or
/// libphy is not one this crate knows, or a controller command fails.
pub unsafe fn start<H: Read + Write>(
    ble: &mut H,
    config: &Config<'_>,
    step: Step,
) -> Result<(), Fault> {
    if STEP.get().is_some() {
        return Err(Fault::AlreadyStarted);
    }
    // Before anything is touched; once hooked, the table holds ours.
    if !HOOKED.get() {
        known_controller()?;
    }
    RX_TEST.set(false);
    WANT_TX.set(false);
    command(ble, &[0x01, 0x03, 0x0C, 0], 0x0C03)?;
    configure(config)?;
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
        // SAFETY: an index inside the table; the controller leaves it empty.
        unsafe { *table().add(IPF_ERROR) = error_hook as *const () };
    }

    // A TX test first, for its descriptor: held 20 ms, since ending a test sooner faults the
    // ROM. Its length is the frame's, for the radio's life.
    let len = u8::try_from(IDLE.get().len).map_err(|_| Fault::Config)?;
    command(
        ble,
        &[0x01, 0x34, 0x20, 4, TEST_CHANNEL, len, 0x06, 1],
        0x2034,
    )?;
    wait(20_000);
    command(ble, &[0x01, 0x1F, 0x20, 0], 0x201F)?;
    let descriptor = u16::from_le_bytes([cs_read(CS_TXDESC), cs_read(CS_TXDESC + 1)]);
    TX_DESC.set(descriptor);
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
    write_frame(&IDLE.get());

    // The one receiver test, then its events in the looping TX format.
    RX_TEST.set(true);
    command(ble, &[0x01, 0x33, 0x20, 3, TEST_CHANNEL, 1, 0], 0x2033)?;
    wait(50_000);
    STEP.set(Some(step));
    WANT_TX.set(true);
    abort();
    Ok(())
}
