//! Core lifting motor driver.
//!
//! Behaviour mirrors the reference Python driver
//! (`SerialLiftingMotor.py`) so that frames sent and positions computed are
//! identical:
//!
//! - encoder counts per revolution: 32768 (`RATIO_K_2`)
//! - millimetres travelled per revolution: 0.63636364 (`RATIO_K_1`)
//! - position limits: `[0, 36044800]` (32768 * 1100 revolutions == 700 mm)
//! - millimetre commands are clamped to a configurable `[min, max]` window
//!   (default 250..=700 mm) before conversion
//! - encoder -> mm conversion truncates towards zero (like Python `int()`)

use std::thread;
use std::time::Duration;

use anyhow::{Context, Result};

use crate::modbus::{decode_position, frame_read_position, frame_set_position, init_frames};
use crate::transport::Transport;

/// Millimetres travelled by the screw per encoder revolution.
pub const RATIO_K_1: f64 = 0.636_363_64;

/// Encoder counts reported per revolution.
pub const RATIO_K_2: f64 = 32_768.0;

/// Lowest accepted raw motor position.
pub const MIN_MOTOR_POSITION: i32 = 0;

/// Highest accepted raw motor position (32768 * 1100 revolutions == 700 mm).
pub const MAX_MOTOR_POSITION: i32 = 36_044_800;

/// Default lower bound of the position command window, in millimetres.
pub const DEFAULT_MIN_POSITION_MM: f64 = 250.0;

/// Default upper bound of the position command window, in millimetres.
pub const DEFAULT_MAX_POSITION_MM: f64 = 700.0;

/// Pause between the individual motor-init frames.
const INIT_FRAME_DELAY: Duration = Duration::from_millis(200);

/// Driver for the Adora lifting (leadscrew) motor.
pub struct LiftingMotor<T: Transport> {
    transport: T,
    min_position_mm: f64,
    max_position_mm: f64,
    position_mm: i64,
}

impl<T: Transport> LiftingMotor<T> {
    /// Create a driver around an already-open transport.
    pub fn new(transport: T) -> Self {
        Self {
            transport,
            min_position_mm: DEFAULT_MIN_POSITION_MM,
            max_position_mm: DEFAULT_MAX_POSITION_MM,
            position_mm: 0,
        }
    }

    /// Override the `[min, max]` window (millimetres) used to clamp position
    /// commands (defaults: 250..=700).
    pub fn with_position_limits(mut self, min_mm: f64, max_mm: f64) -> Self {
        self.min_position_mm = min_mm;
        self.max_position_mm = max_mm;
        self
    }

    /// The most recently decoded position, in millimetres.
    pub fn position_mm(&self) -> i64 {
        self.position_mm
    }

    /// Send the four motor initialization frames (enable Modbus, enable the
    /// motor, acceleration 5000, speed 1500) with 200 ms pauses, matching the
    /// reference driver.
    pub fn init(&mut self) -> Result<()> {
        for frame in init_frames() {
            self.transport.send(&frame).context("motor init failed")?;
            thread::sleep(INIT_FRAME_DELAY);
        }
        Ok(())
    }

    /// Send a raw (already clamped) motor position command.
    pub fn set_position_raw(&mut self, position: i32) -> Result<()> {
        let clamped = position.clamp(MIN_MOTOR_POSITION, MAX_MOTOR_POSITION);
        let frame = frame_set_position(clamped);
        self.transport
            .send(&frame)
            .context("failed to send position command")
    }

    /// Move the screw to `mm` millimetres from zero.
    ///
    /// The command is first clamped to the configured `[min, max]` window
    /// (default 250..=700 mm), then converted to encoder counts, then clamped
    /// again to the raw position limits inside [`Self::set_position_raw`].
    pub fn set_position_mm(&mut self, mm: f64) -> Result<()> {
        let clamped_mm = mm.clamp(self.min_position_mm, self.max_position_mm);
        let encoder = (clamped_mm / RATIO_K_1 * RATIO_K_2) as i32;
        self.set_position_raw(encoder)
    }

    /// Ask the motor for its global position (does not wait for a reply).
    pub fn request_position(&mut self) -> Result<()> {
        self.transport
            .send(&frame_read_position())
            .context("failed to request motor position")
    }

    /// Read one position reply, if available.
    ///
    /// The buffer may contain multiple back-to-back replies (e.g. the `0x06`
    /// init frames echoed in front of the position frame), so the response is
    /// located by scanning for the position frame pattern instead of matching
    /// the whole buffer. Returns `Ok(None)` when no complete response is
    /// pending. On success the decoded millimetre value is cached in
    /// [`Self::position_mm`].
    pub fn poll_position(&mut self) -> Result<Option<i64>> {
        let Some(reply) = self.transport.recv()? else {
            return Ok(None);
        };
        for start in 0..=reply.len().saturating_sub(7) {
            let window = &reply[start..];
            if crate::modbus::is_position_response(window) {
                let encoder = decode_position(window) as f64;
                let mm = (encoder / RATIO_K_2 * RATIO_K_1) as i64;
                self.position_mm = mm;
                return Ok(Some(mm));
            }
        }
        Ok(None)
    }

    /// Convenience: request the position and read one reply.
    ///
    /// Returns `Ok(None)` if no reply arrived within the transport timeout.
    pub fn read_position(&mut self) -> Result<Option<i64>> {
        self.request_position()?;
        self.poll_position()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transport::LoopbackTransport;

    #[test]
    fn init_sends_four_frames_in_order() {
        let t = LoopbackTransport::new();
        let mut motor = LiftingMotor::new(t);
        motor.init().unwrap();
        let frames = motor.transport.sent_frames();
        assert_eq!(frames.len(), 4);
        assert_eq!(frames[0][..6], [0x01, 0x06, 0x00, 0x00, 0x00, 0x01]);
        assert_eq!(frames[1][..6], [0x01, 0x06, 0x00, 0x01, 0x00, 0x01]);
        assert_eq!(frames[2][..6], [0x01, 0x06, 0x00, 0x03, 0x13, 0x88]);
        assert_eq!(frames[3][..6], [0x01, 0x06, 0x00, 0x02, 0x05, 0xDC]);
    }

    #[test]
    fn set_position_raw_clamps_to_limits() {
        let t = LoopbackTransport::new();
        let mut motor = LiftingMotor::new(t);

        motor.set_position_raw(-100).unwrap();
        let f = motor.transport.sent_frames().last().unwrap().clone();
        assert_eq!(f, crate::modbus::frame_set_position(0));

        motor.set_position_raw(100_000_000).unwrap();
        let f = motor.transport.sent_frames().last().unwrap().clone();
        assert_eq!(f, crate::modbus::frame_set_position(MAX_MOTOR_POSITION));

        motor.set_position_raw(36_044_800).unwrap();
        let f = motor.transport.sent_frames().last().unwrap().clone();
        assert_eq!(f, crate::modbus::frame_set_position(36_044_800));
    }

    #[test]
    fn set_position_mm_converts_and_clamps() {
        let t = LoopbackTransport::new();
        let mut motor = LiftingMotor::new(t);

        // default window is 250..=700 mm: below min clamps to 250
        let expected = (250.0 / RATIO_K_1 * RATIO_K_2) as i32;
        motor.set_position_mm(0.0).unwrap();
        assert_eq!(
            motor.transport.sent_frames().last().unwrap(),
            &crate::modbus::frame_set_position(expected)
        );
        motor.set_position_mm(200.0).unwrap();
        assert_eq!(
            motor.transport.sent_frames().last().unwrap(),
            &crate::modbus::frame_set_position(expected)
        );

        // in-window value passes through unchanged
        let expected = (500.0 / RATIO_K_1 * RATIO_K_2) as i32;
        motor.set_position_mm(500.0).unwrap();
        assert_eq!(
            motor.transport.sent_frames().last().unwrap(),
            &crate::modbus::frame_set_position(expected)
        );

        // above max clamps to 700
        let clamped = (700.0 / RATIO_K_1 * RATIO_K_2) as i32;
        motor.set_position_mm(10_000.0).unwrap();
        assert_eq!(
            motor.transport.sent_frames().last().unwrap(),
            &crate::modbus::frame_set_position(clamped)
        );
    }

    #[test]
    fn set_position_mm_respects_custom_window() {
        let t = LoopbackTransport::new();
        let mut motor = LiftingMotor::new(t).with_position_limits(100.0, 400.0);

        motor.set_position_mm(50.0).unwrap();
        let expected = (100.0 / RATIO_K_1 * RATIO_K_2) as i32;
        assert_eq!(
            motor.transport.sent_frames().last().unwrap(),
            &crate::modbus::frame_set_position(expected)
        );

        motor.set_position_mm(900.0).unwrap();
        let expected = (400.0 / RATIO_K_1 * RATIO_K_2) as i32;
        assert_eq!(
            motor.transport.sent_frames().last().unwrap(),
            &crate::modbus::frame_set_position(expected)
        );

        motor.set_position_mm(250.0).unwrap();
        let expected = (250.0 / RATIO_K_1 * RATIO_K_2) as i32;
        assert_eq!(
            motor.transport.sent_frames().last().unwrap(),
            &crate::modbus::frame_set_position(expected)
        );
    }

    #[test]
    fn read_position_decodes_and_caches_mm() {
        let t = LoopbackTransport::new();

        // 36044800 encoder counts == 1100 revolutions == 700 mm
        // Decoder reassembles [f5, f6, f3, f4] = 02 26 00 00
        t.inject(vec![0x01, 0x03, 0x04, 0x00, 0x00, 0x02, 0x26, 0x00, 0x00]);
        let mut motor = LiftingMotor::new(t);

        let mm = motor.read_position().unwrap();
        assert_eq!(mm, Some(700));
        assert_eq!(motor.position_mm(), 700);
    }

    #[test]
    fn poll_position_ignores_garbage_and_returns_none() {
        let t = LoopbackTransport::new();
        t.inject(vec![0xDE, 0xAD, 0xBE, 0xEF]);
        let mut motor = LiftingMotor::new(t);
        assert_eq!(motor.poll_position().unwrap(), None);
        assert_eq!(motor.position_mm(), 0);
    }

    #[test]
    fn poll_position_finds_frame_in_multiplexed_buffer() {
        // Reproduces the real-world case: the motor's `0x06` replies are
        // echoed back in front of the position reply, all in one read.
        let mut buf = Vec::new();
        for frame in crate::modbus::init_frames() {
            buf.extend_from_slice(&frame);
        }
        // position reply: 01 03 04 00 00 02 26 + crc -> 700 mm
        buf.extend_from_slice(&[0x01, 0x03, 0x04, 0x00, 0x00, 0x02, 0x26, 0x00, 0x00]);

        let t = LoopbackTransport::new();
        t.inject(buf);
        let mut motor = LiftingMotor::new(t);

        let mm = motor.poll_position().unwrap();
        assert_eq!(mm, Some(700));
        assert_eq!(motor.position_mm(), 700);
    }
}
