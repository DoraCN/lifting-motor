//! Command-line interface for the Adora lifting motor.
//!
//! Standalone replacement for the Python `SerialLiftingMotor.py` test loop.
//! Starts the motor (init), then either runs an interactive command loop or
//! continuously reports the screw position.

use std::io::{self, BufRead, Write};

use anyhow::{Context, Result};
use clap::{Parser, Subcommand, ValueEnum};

use lifting_motor::{
    DEFAULT_MAX_POSITION_MM, DEFAULT_MIN_POSITION_MM, DEFAULT_SERIAL_BAUD, DEFAULT_SERIAL_PORT,
    DEFAULT_UDP_IP, DEFAULT_UDP_PORT, LiftingMotor, SerialTransport, Transport, UdpTransport,
};

/// Read a position window bound from the environment (millimetres), falling
/// back to `default` when unset or unparseable.
fn read_env_mm(name: &str, default: f64) -> f64 {
    std::env::var(name)
        .ok()
        .and_then(|v| v.parse::<f64>().ok())
        .unwrap_or(default)
}

#[derive(Parser, Debug)]
#[command(
    name = "lifting-motor",
    version,
    about = "Adora leadscrew (lifting) motor driver"
)]
struct Cli {
    /// Communication mode: serial port or UDP gateway.
    #[arg(long, value_enum, default_value_t = Mode::Serial)]
    mode: Mode,

    /// Serial device path (mode=serial).
    #[arg(long, default_value = DEFAULT_SERIAL_PORT)]
    serial_port: String,

    /// Serial baud rate (mode=serial).
    #[arg(long, default_value_t = DEFAULT_SERIAL_BAUD)]
    serial_baud: u32,

    /// UDP target IP (mode=udp).
    #[arg(long, default_value = DEFAULT_UDP_IP)]
    udp_ip: String,

    /// UDP target port (mode=udp).
    #[arg(long, default_value_t = DEFAULT_UDP_PORT)]
    udp_port: u16,

    /// Skip the motor init sequence (enable commands).
    #[arg(long)]
    no_init: bool,

    /// Print every frame sent and received as hex (diagnostics).
    #[arg(long)]
    debug: bool,

    /// Run `command` once and exit; without it an interactive loop starts.
    #[command(subcommand)]
    command: Option<Command>,
}

/// Wraps a transport and prints every frame in hex for diagnostics.
struct DebugTransport<T: Transport> {
    inner: T,
}

impl<T: Transport> DebugTransport<T> {
    fn new(inner: T) -> Self {
        Self { inner }
    }
}

impl<T: Transport> Transport for DebugTransport<T> {
    fn send(&mut self, frame: &[u8]) -> Result<()> {
        println!(">>> {}", hex(frame));
        self.inner.send(frame)
    }

    fn recv(&mut self) -> Result<Option<Vec<u8>>> {
        match self.inner.recv()? {
            Some(data) => {
                println!("<<< {}", hex(&data));
                Ok(Some(data))
            }
            None => Ok(None),
        }
    }
}

fn hex(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|b| format!("{b:02X}"))
        .collect::<Vec<_>>()
        .join(" ")
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum Mode {
    Serial,
    Udp,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Enable the motor and configure acceleration/speed.
    Init,
    /// Print the current position in millimetres and exit.
    Read,
    /// Move the screw to <mm> and exit.
    Pos { mm: f64 },
    /// Move the screw to the zero position (always do this first) and exit.
    Zero,
    /// Continuously print the position every <ms> (default 90, like the Dora tick).
    Watch { ms: u64 },
}

fn open_transport(cli: &Cli) -> Result<Box<dyn Transport>> {
    match cli.mode {
        Mode::Serial => {
            let t = SerialTransport::open(&cli.serial_port, cli.serial_baud)?;
            Ok(Box::new(t))
        }
        Mode::Udp => {
            let t = UdpTransport::open(&cli.udp_ip, cli.udp_port)?;
            Ok(Box::new(t))
        }
    }
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let transport = open_transport(&cli)?;
    let transport: Box<dyn Transport> = if cli.debug {
        Box::new(DebugTransport::new(transport))
    } else {
        transport
    };
    let min_mm = read_env_mm("LIFTING_MOTOR_MIN_MM", DEFAULT_MIN_POSITION_MM);
    let max_mm = read_env_mm("LIFTING_MOTOR_MAX_MM", DEFAULT_MAX_POSITION_MM);
    let mut motor = LiftingMotor::new(transport).with_position_limits(min_mm, max_mm);

    if !cli.no_init {
        motor.init().context("motor init failed")?;
    }

    match &cli.command {
        Some(Command::Init) => {}
        Some(Command::Read) => match motor.read_position()? {
            Some(mm) => println!("position: {mm} mm"),
            None => println!("position: <no reply>"),
        },
        Some(Command::Pos { mm }) => {
            motor.set_position_mm(*mm)?;
            println!("set position: {mm} mm");
        }
        Some(Command::Zero) => {
            motor.set_position_raw(0)?;
            println!("set position: 0 mm (zero)");
        }
        Some(Command::Watch { ms }) => loop {
            if let Some(mm) = motor.read_position()? {
                println!("position: {mm} mm");
            }
            std::thread::sleep(std::time::Duration::from_millis(*ms));
        },
        None => interactive(&mut motor)?,
    }
    Ok(())
}

fn interactive(motor: &mut LiftingMotor<Box<dyn Transport>>) -> Result<()> {
    let stdin = io::stdin();
    let mut stdout = io::stdout();
    println!("lifting-motor interactive shell. Commands: init | read | pos <mm> | zero | quit");
    loop {
        print!("> ");
        stdout.flush()?;
        let mut line = String::new();
        if stdin.lock().read_line(&mut line)? == 0 {
            break;
        }
        let line = line.trim();
        if line.is_empty() {
            continue;
        }
        match line {
            "init" => motor.init()?,
            "read" => match motor.read_position()? {
                Some(mm) => println!("position: {mm} mm"),
                None => println!("position: <no reply>"),
            },
            "zero" => {
                motor.set_position_raw(0)?;
                println!("set position: 0 mm (zero)");
            }
            "quit" | "exit" => break,
            _ if line.starts_with("pos") => {
                let mm: f64 = line
                    .split_whitespace()
                    .nth(1)
                    .context("usage: pos <mm>")?
                    .parse()
                    .context("usage: pos <mm>")?;
                motor.set_position_mm(mm)?;
                println!("set position: {mm} mm");
            }
            other => println!("unknown command: {other}"),
        }
    }
    Ok(())
}
