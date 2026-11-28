//! `AA 55 ... XOR` wire protocol shared with the STM32H7 master.
//!
//! Frame layout (identical to the H7, PSE84E and the original ESP-IDF firmware):
//!
//! ```text
//! AA 55 LEN TYPE PAYLOAD... XOR
//! LEN = 1 + payload.len()           (TYPE counts as one byte)
//! XOR = TYPE ^ PAYLOAD[0] ^ ...    (the LEN byte itself is not included)
//! ```
//!
//! The H7 command frame has `TYPE = 0x02` and a 10-byte payload:
//! `command, target_id, param1 (i32 LE), param2 (i32 LE)`.
//! The ESP32 result frame also uses `TYPE = 0x02` but has an 18-byte payload:
//! `target_id, x_mm (i32 LE), y_mm, pan, tilt, lost`.
//! `TYPE = 0x03` is a text upload and `TYPE = 0x04` a browser command.

/// First frame header byte.
pub const FRAME_HEADER1: u8 = 0xAA;
/// Second frame header byte.
pub const FRAME_HEADER2: u8 = 0x55;

/// H7 → ESP32 command frame type and ESP32 → H7 result frame type.
pub const FRAME_TYPE_COMMAND: u8 = 0x02;
/// H7 → ESP32 text upload frame type.
pub const FRAME_TYPE_UPLOAD: u8 = 0x03;
/// ESP32 → H7 browser command relay frame type.
pub const FRAME_TYPE_BROWSER_COMMAND: u8 = 0x04;

/// Maximum payload bytes (the length byte covers `TYPE` plus payload and is
/// limited to 64, so the payload itself can be at most 63 bytes).
pub const FRAME_MAX_PAYLOAD: usize = 63;
/// Maximum encoder output size: 2 header + 1 length + 1 type + 63 payload + 1 xor.
pub const MAX_FRAME_LEN: usize = 68;
/// Minimum frame size for an empty payload.
pub const MIN_FRAME_LEN: usize = 5;

/// Fixed command payload length from the H7.
pub const COMMAND_PAYLOAD_LEN: usize = 10;
/// Fixed result payload length sent to the H7.
pub const RESULT_PAYLOAD_LEN: usize = 18;

/// H7 command codes.
pub mod cmd {
    pub const TRACK: u8 = 0x10;
    pub const ASSIST_POS: u8 = 0x11;
    pub const RELOCK: u8 = 0x12;
    pub const RELEASE: u8 = 0x13;
    pub const UPLOAD_DATA: u8 = 0x14;
}

/// Errors produced while encoding a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameError {
    /// The payload does not fit into a wire frame.
    PayloadTooLong,
    /// The caller-provided output buffer is too small.
    BufferTooSmall,
}

/// Errors produced while interpreting a frame as a command/result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProtocolError {
    /// The frame type does not match the expected one.
    WrongFrameType,
    /// The payload is shorter than the fixed wire layout.
    ShortPayload,
}

impl core::fmt::Display for FrameError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::PayloadTooLong => f.write_str("frame payload too long"),
            Self::BufferTooSmall => f.write_str("frame output buffer too small"),
        }
    }
}

impl core::fmt::Display for ProtocolError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::WrongFrameType => f.write_str("unexpected frame type"),
            Self::ShortPayload => f.write_str("frame payload too short"),
        }
    }
}

/// XOR over the supplied bytes.
#[inline]
pub fn checksum(data: &[u8]) -> u8 {
    data.iter().fold(0, |acc, byte| acc ^ byte)
}

/// A parsed or to-be-encoded frame.
#[derive(Debug, Clone, Copy)]
pub struct Frame {
    kind: u8,
    payload: [u8; FRAME_MAX_PAYLOAD],
    payload_len: u8,
}

impl Frame {
    /// Create a frame from a type and a payload.
    pub fn new(kind: u8, payload: &[u8]) -> Result<Self, FrameError> {
        if payload.len() > FRAME_MAX_PAYLOAD {
            return Err(FrameError::PayloadTooLong);
        }
        let mut storage = [0u8; FRAME_MAX_PAYLOAD];
        storage[..payload.len()].copy_from_slice(payload);
        Ok(Self {
            kind,
            payload: storage,
            payload_len: payload.len() as u8,
        })
    }

    /// Frame type (`0x02` for commands/results, `0x03` upload, `0x04` browser).
    #[inline]
    pub const fn kind(&self) -> u8 {
        self.kind
    }

    /// Payload bytes (without type or checksum).
    #[inline]
    pub fn payload(&self) -> &[u8] {
        &self.payload[..self.payload_len as usize]
    }

    /// Payload length in bytes.
    #[inline]
    pub const fn payload_len(&self) -> usize {
        self.payload_len as usize
    }

    /// Encode this frame into `out` and return the number of bytes written.
    pub fn encode_into(&self, out: &mut [u8]) -> Result<usize, FrameError> {
        encode_frame(self.kind, self.payload(), out)
    }
}

/// Encode a frame into `out`; returns the total wire length.
pub fn encode_frame(kind: u8, payload: &[u8], out: &mut [u8]) -> Result<usize, FrameError> {
    if payload.len() > FRAME_MAX_PAYLOAD {
        return Err(FrameError::PayloadTooLong);
    }
    let total = MIN_FRAME_LEN + payload.len();
    if out.len() < total {
        return Err(FrameError::BufferTooSmall);
    }

    out[0] = FRAME_HEADER1;
    out[1] = FRAME_HEADER2;
    out[2] = (payload.len() + 1) as u8;
    out[3] = kind;
    out[4..4 + payload.len()].copy_from_slice(payload);
    out[4 + payload.len()] = checksum(&out[3..4 + payload.len()]);
    Ok(total)
}

/// Receiver-side statistics, matching the counters the C firmware exposed.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct ParserStats {
    /// Frames that passed the XOR check.
    pub frames: u32,
    /// Frames dropped because the XOR did not match.
    pub xor_errors: u32,
    /// Frames dropped because the length byte was 0 or greater than 64.
    pub bad_len: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ParserState {
    Idle,
    Header,
    Length,
    Body,
}

/// Incremental, allocation-free frame parser.
///
/// Feed one UART byte at a time; `feed` returns `Some(Frame)` exactly when a
/// complete, checksum-valid frame has been received.
#[derive(Debug)]
pub struct FrameParser {
    state: ParserState,
    buf: [u8; MAX_FRAME_LEN],
    pos: usize,
    stats: ParserStats,
}

impl Default for FrameParser {
    fn default() -> Self {
        Self::new()
    }
}

impl FrameParser {
    pub const fn new() -> Self {
        Self {
            state: ParserState::Idle,
            buf: [0; MAX_FRAME_LEN],
            pos: 0,
            stats: ParserStats {
                frames: 0,
                xor_errors: 0,
                bad_len: 0,
            },
        }
    }

    /// Access the accumulated statistics.
    #[inline]
    pub const fn stats(&self) -> ParserStats {
        self.stats
    }

    /// Clear the receive state machine without resetting the statistics.
    pub fn reset_rx(&mut self) {
        self.state = ParserState::Idle;
        self.pos = 0;
    }

    /// Feed one byte. Returns a frame when the byte completes a valid one.
    pub fn feed(&mut self, byte: u8) -> Option<Frame> {
        match self.state {
            ParserState::Idle => {
                if byte == FRAME_HEADER1 {
                    self.state = ParserState::Header;
                }
            }
            ParserState::Header => match byte {
                FRAME_HEADER2 => self.state = ParserState::Length,
                // `AA AA 55 ...` is still a valid prefix.
                FRAME_HEADER1 => {}
                _ => self.state = ParserState::Idle,
            },
            ParserState::Length => {
                if (1..=FRAME_MAX_PAYLOAD as u8 + 1).contains(&byte) {
                    self.buf[0] = byte;
                    self.pos = 1;
                    self.state = ParserState::Body;
                } else {
                    self.stats.bad_len = self.stats.bad_len.saturating_add(1);
                    self.state = ParserState::Idle;
                }
            }
            ParserState::Body => {
                self.buf[self.pos] = byte;
                self.pos += 1;
                let length = self.buf[0] as usize;
                // TYPE + payload + XOR = length + 1 bytes follow the LEN byte.
                if self.pos == length + 2 {
                    let kind = self.buf[1];
                    let payload_end = 1 + length;
                    let received = self.buf[payload_end];
                    let calculated = checksum(&self.buf[1..payload_end]);
                    self.reset_rx();
                    if received == calculated {
                        self.stats.frames = self.stats.frames.saturating_add(1);
                        return Frame::new(kind, &self.buf[2..payload_end]).ok();
                    }
                    self.stats.xor_errors = self.stats.xor_errors.saturating_add(1);
                }
            }
        }
        None
    }
}

/// A decoded H7 command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Command {
    /// Raw command code (`0x10` track, `0x11` assist, `0x12` relock,
    /// `0x13` release, `0x14` upload).
    pub code: u8,
    /// Target identifier assigned by the H7.
    pub target_id: u8,
    /// Command-specific parameter 1. For TRACK/ASSIST it is the relative
    /// angle in whole degrees; the H7 already truncated its float to int32.
    pub param1: i32,
    /// Command-specific parameter 2. For TRACK/ASSIST it is the distance in
    /// whole centimetres (<= 0 means "no prediction, scan the full frame").
    pub param2: i32,
}

/// Semantic command code, including a forward-compatible unknown variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommandKind {
    Track,
    AssistPos,
    Relock,
    Release,
    UploadData,
    Unknown(u8),
}

impl Command {
    /// Interpret a frame as an H7 command.
    pub fn parse(frame: &Frame) -> Result<Self, ProtocolError> {
        if frame.kind != FRAME_TYPE_COMMAND {
            return Err(ProtocolError::WrongFrameType);
        }
        let payload = frame.payload();
        if payload.len() < COMMAND_PAYLOAD_LEN {
            return Err(ProtocolError::ShortPayload);
        }
        let param1 = i32::from_le_bytes([payload[2], payload[3], payload[4], payload[5]]);
        let param2 = i32::from_le_bytes([payload[6], payload[7], payload[8], payload[9]]);
        Ok(Self {
            code: payload[0],
            target_id: payload[1],
            param1,
            param2,
        })
    }

    /// Semantic command kind.
    pub const fn kind(&self) -> CommandKind {
        match self.code {
            cmd::TRACK => CommandKind::Track,
            cmd::ASSIST_POS => CommandKind::AssistPos,
            cmd::RELOCK => CommandKind::Relock,
            cmd::RELEASE => CommandKind::Release,
            cmd::UPLOAD_DATA => CommandKind::UploadData,
            other => CommandKind::Unknown(other),
        }
    }

    /// Encode as a wire frame. Useful for tests and for a future PC simulator.
    pub fn encode_into(&self, out: &mut [u8]) -> Result<usize, FrameError> {
        let mut payload = [0u8; COMMAND_PAYLOAD_LEN];
        payload[0] = self.code;
        payload[1] = self.target_id;
        payload[2..6].copy_from_slice(&self.param1.to_le_bytes());
        payload[6..10].copy_from_slice(&self.param2.to_le_bytes());
        encode_frame(FRAME_TYPE_COMMAND, &payload, out)
    }
}

/// Result sent from the ESP32 to the H7 after every processed frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TrackResult {
    pub target_id: u8,
    /// Target centre X in the tracker's pseudo-millimetre unit (pixel × 1.875).
    pub x_mm: i32,
    /// Target centre Y in the tracker's pseudo-millimetre unit.
    pub y_mm: i32,
    /// PID pan output, clamped by the controller to ±400.
    pub pan: i32,
    /// PID tilt output, clamped by the controller to ±400.
    pub tilt: i32,
    /// `true` means the target is currently considered lost.
    pub lost: bool,
}

impl TrackResult {
    /// Encode as the 18-byte result payload and frame it.
    pub fn encode_into(&self, out: &mut [u8]) -> Result<usize, FrameError> {
        let mut payload = [0u8; RESULT_PAYLOAD_LEN];
        payload[0] = self.target_id;
        payload[1..5].copy_from_slice(&self.x_mm.to_le_bytes());
        payload[5..9].copy_from_slice(&self.y_mm.to_le_bytes());
        payload[9..13].copy_from_slice(&self.pan.to_le_bytes());
        payload[13..17].copy_from_slice(&self.tilt.to_le_bytes());
        payload[17] = u8::from(self.lost);
        encode_frame(FRAME_TYPE_COMMAND, &payload, out)
    }

    /// Decode a result frame (used by host-side integration tests and the H7
    /// simulator).
    pub fn parse(frame: &Frame) -> Result<Self, ProtocolError> {
        if frame.kind != FRAME_TYPE_COMMAND {
            return Err(ProtocolError::WrongFrameType);
        }
        let payload = frame.payload();
        if payload.len() < RESULT_PAYLOAD_LEN {
            return Err(ProtocolError::ShortPayload);
        }
        Ok(Self {
            target_id: payload[0],
            x_mm: i32::from_le_bytes([payload[1], payload[2], payload[3], payload[4]]),
            y_mm: i32::from_le_bytes([payload[5], payload[6], payload[7], payload[8]]),
            pan: i32::from_le_bytes([payload[9], payload[10], payload[11], payload[12]]),
            tilt: i32::from_le_bytes([payload[13], payload[14], payload[15], payload[16]]),
            lost: payload[17] != 0,
        })
    }
}

/// Convert a relative angle + distance from the H7 into a seed pixel.
///
/// Mirrors `angle_dist_to_px` from the C firmware:
/// horizontal FOV 50°, 160 px wide, camera centre (80, 60). A distance <= 0 or
/// an angle outside (-25°, 25°) means "no prediction"; the tracker then builds
/// its model over the full frame.
pub fn angle_distance_to_pixel(angle_deg: i32, distance_cm: i32) -> Option<(i32, i32)> {
    const FOV_H_DEG: f32 = 50.0;
    const PX_PER_DEG: f32 = IMAGE_WIDTH as f32 / FOV_H_DEG;
    const CENTER_X: i32 = IMAGE_WIDTH as i32 / 2;
    const CENTER_Y: i32 = IMAGE_HEIGHT as i32 / 2;

    if distance_cm <= 0 || angle_deg <= -25 || angle_deg >= 25 {
        return None;
    }
    let px = (CENTER_X as f32 + angle_deg as f32 * PX_PER_DEG) as i32;
    let px = px.clamp(0, IMAGE_WIDTH as i32 - 1);
    Some((px, CENTER_Y))
}

// `angle_distance_to_pixel` needs the image constants; importing them here
// keeps the protocol module independent from the tracker implementation.
use crate::vision::{IMAGE_HEIGHT, IMAGE_WIDTH};

#[cfg(test)]
mod tests {
    use super::*;

    fn feed_all(parser: &mut FrameParser, bytes: &[u8]) -> Option<Frame> {
        let mut found = None;
        for &byte in bytes {
            if let Some(frame) = parser.feed(byte) {
                found = Some(frame);
            }
        }
        found
    }

    #[test]
    fn command_roundtrip_preserves_negative_parameters() {
        let command = Command {
            code: cmd::TRACK,
            target_id: 2,
            param1: -7,
            param2: 231,
        };
        let mut bytes = [0u8; MAX_FRAME_LEN];
        let len = command.encode_into(&mut bytes).unwrap();
        assert_eq!(bytes[0], 0xAA);
        assert_eq!(bytes[1], 0x55);
        assert_eq!(bytes[2], 11); // type + 10 payload bytes
        let mut parser = FrameParser::new();
        let frame = feed_all(&mut parser, &bytes[..len]).unwrap();
        assert_eq!(Command::parse(&frame).unwrap(), command);
        assert_eq!(parser.stats().frames, 1);
        assert_eq!(parser.stats().xor_errors, 0);
    }

    #[test]
    fn exact_h7_command_payload_layout() {
        let command = Command {
            code: cmd::TRACK,
            target_id: 2,
            param1: -7,
            param2: 231,
        };
        let mut bytes = [0u8; MAX_FRAME_LEN];
        let len = command.encode_into(&mut bytes).unwrap();
        assert_eq!(
            &bytes[..len],
            &[
                0xAA, 0x55, 0x0B, 0x02, 0x10, 0x02, 0xF9, 0xFF, 0xFF, 0xFF, 0xE7, 0x00, 0x00, 0x00,
                0xF1
            ]
        );
    }

    #[test]
    fn parser_recovers_after_junk_and_bad_checksum() {
        let mut parser = FrameParser::new();
        let junk = [
            0x12, 0xAA, 0x00, 0x55, 0xAA, 0x55, 0x0B, 0x02, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 0xFF,
        ];
        assert!(feed_all(&mut parser, &junk).is_none());
        assert_eq!(parser.stats().xor_errors, 1);
        // A length byte of zero is illegal; the parser must recover and still
        // accept the following valid frame.
        assert!(feed_all(&mut parser, &[0xAA, 0x55, 0x00]).is_none());
        assert_eq!(parser.stats().bad_len, 1);

        let release = Command {
            code: cmd::RELEASE,
            target_id: 0,
            param1: 0,
            param2: 0,
        };
        let mut bytes = [0u8; MAX_FRAME_LEN];
        let len = release.encode_into(&mut bytes).unwrap();
        let frame = feed_all(&mut parser, &bytes[..len]).unwrap();
        assert_eq!(Command::parse(&frame).unwrap(), release);
        assert_eq!(parser.stats().frames, 1);
    }

    #[test]
    fn bad_length_is_counted_and_parser_recovers() {
        let mut parser = FrameParser::new();
        assert!(feed_all(&mut parser, &[0xAA, 0x55, 0x00]).is_none());
        assert_eq!(parser.stats().bad_len, 1);
        let command = Command {
            code: cmd::RELEASE,
            target_id: 0,
            param1: 0,
            param2: 0,
        };
        let mut bytes = [0u8; MAX_FRAME_LEN];
        let len = command.encode_into(&mut bytes).unwrap();
        let frame = feed_all(&mut parser, &bytes[..len]).unwrap();
        assert_eq!(Command::parse(&frame).unwrap(), command);
    }

    #[test]
    fn result_roundtrip_and_layout() {
        let result = TrackResult {
            target_id: 3,
            x_mm: 184,
            y_mm: 112,
            pan: 37,
            tilt: -5,
            lost: false,
        };
        let mut bytes = [0u8; MAX_FRAME_LEN];
        let len = result.encode_into(&mut bytes).unwrap();
        assert_eq!(len, 5 + RESULT_PAYLOAD_LEN);
        assert_eq!(
            &bytes[..len],
            &[
                0xAA, 0x55, 0x13, 0x02, // header, length (type + 18 payload), type
                3,    // target id
                184, 0, 0, 0, // x_mm
                112, 0, 0, 0, // y_mm
                37, 0, 0, 0, // pan
                0xFB, 0xFF, 0xFF, 0xFF, // tilt = -5
                0,    // lost
                0xE8, // XOR over type + payload
            ]
        );
        let mut parser = FrameParser::new();
        let frame = feed_all(&mut parser, &bytes[..len]).unwrap();
        assert_eq!(TrackResult::parse(&frame).unwrap(), result);
    }

    #[test]
    fn upload_payload_max_is_accepted() {
        let payload = [b'A'; FRAME_MAX_PAYLOAD];
        let mut bytes = [0u8; MAX_FRAME_LEN];
        let len = encode_frame(FRAME_TYPE_UPLOAD, &payload, &mut bytes).unwrap();
        assert_eq!(len, MIN_FRAME_LEN + FRAME_MAX_PAYLOAD);
        let mut parser = FrameParser::new();
        let frame = feed_all(&mut parser, &bytes[..len]).unwrap();
        assert_eq!(frame.kind(), FRAME_TYPE_UPLOAD);
        assert_eq!(frame.payload(), &payload);
    }

    #[test]
    fn interleaved_channels_do_not_mix() {
        let mut a = FrameParser::new();
        let mut b = FrameParser::new();
        let command = Command {
            code: cmd::TRACK,
            target_id: 1,
            param1: 0,
            param2: 0,
        };
        let mut frame_a = [0u8; MAX_FRAME_LEN];
        let len_a = command.encode_into(&mut frame_a).unwrap();
        let command_b = Command {
            code: cmd::RELEASE,
            target_id: 0,
            param1: 0,
            param2: 0,
        };
        let mut frame_b = [0u8; MAX_FRAME_LEN];
        let len_b = command_b.encode_into(&mut frame_b).unwrap();

        let mut found_a = None;
        let mut found_b = None;
        for i in 0..len_a.max(len_b) {
            if i < len_a
                && let Some(frame) = a.feed(frame_a[i])
            {
                found_a = Some(frame);
            }
            if i < len_b
                && let Some(frame) = b.feed(frame_b[i])
            {
                found_b = Some(frame);
            }
        }
        assert_eq!(
            Command::parse(&found_a.unwrap()).unwrap(),
            Command {
                code: cmd::TRACK,
                target_id: 1,
                param1: 0,
                param2: 0
            }
        );
        assert_eq!(
            Command::parse(&found_b.unwrap()).unwrap().code,
            cmd::RELEASE
        );
    }

    #[test]
    fn angle_distance_seed_conversion() {
        assert_eq!(angle_distance_to_pixel(0, 200), Some((80, 60)));
        assert_eq!(angle_distance_to_pixel(-10, 200), Some((48, 60)));
        assert_eq!(angle_distance_to_pixel(10, 200), Some((112, 60)));
        assert_eq!(angle_distance_to_pixel(25, 200), None);
        assert_eq!(angle_distance_to_pixel(0, 0), None);
    }
}
