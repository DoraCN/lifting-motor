//! Driver for the Adora robot lifting (leadscrew) motor.
//!
//! The motor speaks a Modbus-RTU-like protocol over a serial port
//! (`/dev/ttyACM0` @ 19200 baud) or UDP (`192.168.1.30:1232`). This crate
//! provides:
//!
//! - [`modbus`]: pure framing helpers (CRC16, request/response frames)
//! - [`transport`]: serial and UDP transports behind a common trait
//! - [`LiftingMotor`]: the high-level driver (init, position read/write,
//!   unit conversion and limit clamping)
//!
//! The protocol behaviour is a faithful port of the reference Python driver
//! `SerialLiftingMotor.py` used in the Adora robot stack.
//!
//! # Example
//!
//! ```
//! use lifting_motor::{LiftingMotor, UdpTransport};
//!
//! # fn run() -> anyhow::Result<()> {
//! let transport = UdpTransport::open("192.168.1.30", 1232)?;
//! let mut motor = LiftingMotor::new(transport);
//! motor.init()?;
//! motor.set_position_mm(0.0)?; // always home to zero on first use
//! # Ok(())
//! # }
//! ```

pub mod modbus;
pub mod motor;
pub mod transport;

pub use motor::{
    DEFAULT_MAX_LIFTING_DISTANCE_MM, LiftingMotor, MAX_MOTOR_POSITION, MIN_MOTOR_POSITION,
    RATIO_K_1, RATIO_K_2,
};
pub use transport::{
    DEFAULT_SERIAL_BAUD, DEFAULT_SERIAL_PORT, DEFAULT_UDP_IP, DEFAULT_UDP_PORT, SerialTransport,
    Transport, UdpTransport,
};
