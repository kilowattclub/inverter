//! Modbus transports.
//!
//! [`ModbusBus`] abstracts serial RTU and Modbus TCP connections. Concrete
//! transports require the `serial` or `tcp` feature.

use std::time::Duration;

use crate::register::{RegKind, RegisterDef};
use crate::Error;

const ATTEMPTS: u32 = 3;
const BACKOFF: Duration = Duration::from_millis(500);

/// A Modbus connection to one unit.
pub trait ModbusBus: Send {
    /// Read `words` input registers starting at `address`.
    fn read_input(&mut self, address: u16, words: u8) -> Result<Vec<u16>, Error>;
    /// Read `words` holding registers starting at `address`.
    fn read_holding(&mut self, address: u16, words: u8) -> Result<Vec<u16>, Error>;
    /// Write one holding register.
    fn write_holding(&mut self, address: u16, value: u16) -> Result<(), Error>;
}

/// Read the exact number of words in a register definition.
pub fn read_words(bus: &mut dyn ModbusBus, reg: &RegisterDef) -> Result<Vec<u16>, Error> {
    let words = match reg.kind {
        RegKind::Input => bus.read_input(reg.address, reg.words)?,
        RegKind::Holding => bus.read_holding(reg.address, reg.words)?,
    };
    if words.len() != reg.words as usize {
        return Err(Error::Comm(format!(
            "short modbus reply for {}: got {} words, expected {}",
            reg.name,
            words.len(),
            reg.words
        )));
    }
    Ok(words)
}

/// Run up to three attempts, with 500 ms and 1 s delays between failures.
/// A lost connection returns immediately; callers must start a fresh operation.
pub fn with_retries<B: ModbusBus + ?Sized, R>(
    bus: &mut B,
    log_target: &str,
    operation: &str,
    mut run: impl FnMut(&mut B) -> Result<R, Error>,
) -> Result<R, Error> {
    let mut attempt = 1;
    let mut delay = BACKOFF;
    loop {
        let error = match run(bus) {
            Ok(value) => return Ok(value),
            Err(error) => error,
        };
        log::warn!(
            target: log_target,
            "modbus operation failed: operation={operation} attempt={attempt} error={error}"
        );
        // A retry must not reopen a connection in the middle of a
        // telemetry sample or replay part of an old control command.
        if attempt == ATTEMPTS || matches!(error, Error::Disconnected(_)) {
            return Err(error);
        }
        std::thread::sleep(delay);
        attempt += 1;
        delay *= 2;
    }
}

#[cfg(any(feature = "serial", feature = "tcp"))]
pub(crate) mod stream {
    use std::io::{Read, Write};
    use std::time::{Duration, Instant};

    use rmodbus::client::ModbusRequest;
    use rmodbus::ModbusProto;

    use super::ModbusBus;
    use crate::register::RegKind;
    use crate::Error;

    /// Longest wait for any one read or write.
    pub(super) const IO_TIMEOUT: Duration = Duration::from_secs(2);
    /// Once a reply has taken this long, no further read starts.
    const READ_DEADLINE: Duration = Duration::from_secs(3);
    /// The longest reply that either framing's header can announce.
    const MAX_FRAME: usize = 260;

    /// A byte stream carrying Modbus frames.
    pub(super) trait ModbusStream: Read + Write + Send {
        /// Drop buffered input left over from an abandoned transaction.
        fn discard_input(&mut self) {}
    }

    /// Modbus over any byte stream, framed by `proto`.
    pub(super) struct StreamBus<S> {
        pub(super) stream: S,
        unit: u8,
        proto: ModbusProto,
        transaction_id: u16,
    }

    impl<S: ModbusStream> StreamBus<S> {
        pub(super) fn new(stream: S, unit: u8, proto: ModbusProto) -> Self {
            Self {
                stream,
                unit,
                proto,
                transaction_id: 0,
            }
        }

        fn request(&mut self) -> ModbusRequest {
            self.transaction_id = self.transaction_id.wrapping_add(1);
            let mut request = ModbusRequest::new(self.unit, self.proto);
            request.tr_id = self.transaction_id;
            request
        }

        /// Send `request` and return the complete reply frame.
        fn transact(&mut self, request: &[u8]) -> Result<Vec<u8>, Error> {
            // A timed-out transaction may leave bytes belonging to an earlier reply.
            self.stream.discard_input();
            self.stream
                .write_all(request)
                .map_err(|e| Error::Comm(format!("modbus write failed: {e}")))?;
            self.stream
                .flush()
                .map_err(|e| Error::Comm(format!("modbus flush failed: {e}")))?;

            // The first bytes of a frame give its length.
            let deadline = Instant::now() + READ_DEADLINE;
            let mut frame = Vec::with_capacity(MAX_FRAME);
            let frame_len = if self.proto == ModbusProto::TcpUdp {
                self.read_to_len(&mut frame, 6, deadline)?;
                let length = usize::from(u16::from_be_bytes([frame[4], frame[5]]));
                if frame[2..4] != [0, 0] || !(3..=254).contains(&length) {
                    return Err(Error::Comm("invalid modbus TCP header".into()));
                }
                6 + length
            } else {
                self.read_to_len(&mut frame, 3, deadline)?;
                match frame[1] {
                    3 | 4 => 5 + usize::from(frame[2]),
                    6 => 8,
                    0x80..=0xff => 5,
                    _ => return Err(Error::Comm("invalid modbus response function".into())),
                }
            };
            self.read_to_len(&mut frame, frame_len, deadline)?;
            Ok(frame)
        }

        /// Read until `frame` is `len` bytes long; replies arrive in pieces.
        fn read_to_len(
            &mut self,
            frame: &mut Vec<u8>,
            len: usize,
            deadline: Instant,
        ) -> Result<(), Error> {
            let mut chunk = [0; MAX_FRAME];
            while frame.len() < len {
                if Instant::now() >= deadline {
                    return Err(Error::Comm(format!(
                        "incomplete modbus response ({} bytes) before deadline",
                        frame.len()
                    )));
                }
                let n = self
                    .stream
                    .read(&mut chunk[..len - frame.len()])
                    .map_err(|e| Error::Comm(format!("modbus read failed: {e}")))?;
                if n == 0 {
                    return Err(Error::Comm("empty modbus response".into()));
                }
                frame.extend_from_slice(&chunk[..n]);
            }
            Ok(())
        }

        fn read_registers(
            &mut self,
            kind: RegKind,
            address: u16,
            words: u8,
        ) -> Result<Vec<u16>, Error> {
            let count = u16::from(words);
            if !(1..=125).contains(&count) || address.checked_add(count - 1).is_none() {
                return Err(Error::Range("invalid modbus register range".into()));
            }
            let mut builder = self.request();
            let mut request = Vec::new();
            match kind {
                RegKind::Input => builder.generate_get_inputs(address, count, &mut request),
                RegKind::Holding => builder.generate_get_holdings(address, count, &mut request),
            }
            .map_err(|e| Error::Comm(format!("frame build failed: {e:?}")))?;
            let reply = self.transact(&request)?;
            let payload = builder
                .parse_slice(&reply)
                .map_err(|e| Error::Comm(format!("modbus read error at {address}: {e:?}")))?;

            // rmodbus accepts a payload shorter or longer than was asked for,
            // or one that disagrees with the frame's own byte count.
            let byte_count = if self.proto == ModbusProto::TcpUdp {
                reply[8]
            } else {
                reply[2]
            };
            let expected = usize::from(count) * 2;
            if payload.len() != expected || usize::from(byte_count) != expected {
                return Err(Error::Comm(format!(
                    "invalid modbus read length at {address}: expected {expected} bytes"
                )));
            }
            Ok(payload
                .chunks_exact(2)
                .map(|word| u16::from_be_bytes([word[0], word[1]]))
                .collect())
        }
    }

    impl<S: ModbusStream> ModbusBus for StreamBus<S> {
        fn read_input(&mut self, address: u16, words: u8) -> Result<Vec<u16>, Error> {
            self.read_registers(RegKind::Input, address, words)
        }

        fn read_holding(&mut self, address: u16, words: u8) -> Result<Vec<u16>, Error> {
            self.read_registers(RegKind::Holding, address, words)
        }

        fn write_holding(&mut self, address: u16, value: u16) -> Result<(), Error> {
            let mut builder = self.request();
            let mut request = Vec::new();
            builder
                .generate_set_holding(address, value, &mut request)
                .map_err(|e| Error::Comm(format!("frame build failed: {e:?}")))?;
            let reply = self.transact(&request)?;
            let echo = builder
                .parse_slice(&reply)
                .map_err(|e| Error::Comm(format!("modbus write error at {address}: {e:?}")))?;
            if echo != [address.to_be_bytes(), value.to_be_bytes()].concat() {
                return Err(Error::Readback(format!(
                    "modbus write acknowledgement does not match register {address} value {value}"
                )));
            }
            Ok(())
        }
    }

    /// CRC-16/MODBUS, sent low byte first.
    #[cfg(any(test, all(feature = "mock", feature = "serial")))]
    pub(crate) fn crc16(bytes: &[u8]) -> u16 {
        let mut crc = 0xffff_u16;
        for &byte in bytes {
            crc ^= u16::from(byte);
            for _ in 0..8 {
                crc = if crc & 1 == 1 {
                    (crc >> 1) ^ 0xa001
                } else {
                    crc >> 1
                };
            }
        }
        crc
    }
}

#[cfg(feature = "serial")]
pub(crate) mod serial {
    use std::time::{Duration, Instant};

    use rmodbus::ModbusProto;
    use serialport::{ClearBuffer, DataBits, Parity, SerialPort, StopBits};

    use super::stream::{ModbusStream, StreamBus, IO_TIMEOUT};
    use super::ModbusBus;
    use crate::Error;

    const MIN_BACKOFF: Duration = Duration::from_millis(500);
    const MAX_BACKOFF: Duration = Duration::from_secs(30);

    type Connection = StreamBus<Box<dyn SerialPort>>;

    /// Open `port` with the 8N1 framing every supported device uses.
    pub(crate) fn open_port(
        port: &str,
        baud_rate: u32,
        timeout: Duration,
    ) -> serialport::Result<Box<dyn SerialPort>> {
        serialport::new(port, baud_rate)
            .data_bits(DataBits::Eight)
            .parity(Parity::None)
            .stop_bits(StopBits::One)
            .timeout(timeout)
            .open()
    }

    impl ModbusStream for Box<dyn SerialPort> {
        fn discard_input(&mut self) {
            let _ = self.clear(ClearBuffer::Input);
        }
    }

    /// Modbus RTU over a serial port.
    ///
    /// Use a stable `/dev/serial/by-id/...` path rather than `/dev/ttyUSB0`,
    /// whose number changes across boots and when another adapter is present.
    /// A failed transaction closes the handle and returns `Error::Disconnected`.
    /// Subsequent reads reopen the configured path with 0.5–30 second backoff.
    /// Writes never reopen or replay an interrupted operation.
    pub struct SerialBus {
        port: String,
        baud_rate: u32,
        unit_id: u8,
        bus: Option<Connection>,
        next_open: Instant,
        backoff: Duration,
    }

    impl SerialBus {
        /// Open `port` at `baud_rate`, addressing unit `unit_id`.
        pub fn open(port: &str, baud_rate: u32, unit_id: u8) -> Result<Self, Error> {
            Ok(Self {
                port: port.into(),
                baud_rate,
                unit_id,
                bus: Some(Self::connect(port, baud_rate, unit_id)?),
                next_open: Instant::now(),
                backoff: MIN_BACKOFF,
            })
        }

        fn connect(port: &str, baud_rate: u32, unit_id: u8) -> Result<Connection, Error> {
            let stream = open_port(port, baud_rate, IO_TIMEOUT)
                .map_err(|e| Error::Comm(format!("could not open serial port {port}: {e}")))?;
            Ok(StreamBus::new(stream, unit_id, ModbusProto::Rtu))
        }

        /// The open connection. Only reads may reopen a lost one.
        fn open_for_read(&mut self) -> Result<&mut Connection, Error> {
            let bus = match self.bus.take() {
                Some(bus) => bus,
                None => self.reopen()?,
            };
            Ok(self.bus.insert(bus))
        }

        fn reopen(&mut self) -> Result<Connection, Error> {
            if Instant::now() < self.next_open {
                return Err(Error::Disconnected("waiting to reopen serial port".into()));
            }
            let bus = Self::connect(&self.port, self.baud_rate, self.unit_id)
                .map_err(|error| self.disconnect(error))?;
            log::info!(target: "inverter.serial", "reopened {}; reading fresh telemetry", self.port);
            Ok(bus)
        }

        /// Drop the connection after `error` and delay the next attempt.
        fn disconnect(&mut self, error: Error) -> Error {
            // Dropping the handle matters: the same by-id symlink can
            // now point at a new tty after a USB disconnect/reconnect.
            self.bus = None;
            self.next_open = Instant::now() + self.backoff;
            self.backoff = (self.backoff * 2).min(MAX_BACKOFF);
            Error::Disconnected(error.to_string())
        }

        fn finish<T>(&mut self, result: Result<T, Error>) -> Result<T, Error> {
            match result {
                Ok(value) => {
                    self.backoff = MIN_BACKOFF;
                    Ok(value)
                }
                Err(error @ Error::Comm(_)) => Err(self.disconnect(error)),
                Err(error) => Err(error),
            }
        }
    }

    impl ModbusBus for SerialBus {
        fn read_input(&mut self, address: u16, words: u8) -> Result<Vec<u16>, Error> {
            let result = self.open_for_read()?.read_input(address, words);
            self.finish(result)
        }
        fn read_holding(&mut self, address: u16, words: u8) -> Result<Vec<u16>, Error> {
            let result = self.open_for_read()?.read_holding(address, words);
            self.finish(result)
        }
        fn write_holding(&mut self, address: u16, value: u16) -> Result<(), Error> {
            let bus = self.bus.as_mut().ok_or_else(|| {
                Error::Disconnected("read fresh telemetry before writing after a disconnect".into())
            })?;
            let result = bus.write_holding(address, value);
            self.finish(result)
        }
    }

    // macOS's serial driver requires modem ioctls that pseudo-terminals do
    // not support. Exercise USB replacement with Linux PTYs (the Pi's OS).
    #[cfg(all(test, target_os = "linux"))]
    mod tests {
        use std::io::{Read, Write};
        use std::path::PathBuf;
        use std::sync::atomic::{AtomicUsize, Ordering};

        use serialport::TTYPort;

        use super::super::{stream::crc16, with_retries};
        use super::*;

        /// The inverter's end of a PTY, and the end the driver opens by path.
        fn pty() -> (TTYPort, TTYPort) {
            let (mut master, mut slave) = TTYPort::pair().unwrap();
            master.set_timeout(Duration::from_secs(3)).unwrap();
            slave.set_exclusive(false).unwrap();
            (master, slave)
        }

        /// A stable path to whichever PTY is plugged in.
        struct Adapter {
            path: PathBuf,
        }

        impl Adapter {
            fn new() -> Self {
                static ID: AtomicUsize = AtomicUsize::new(0);
                let path = std::env::temp_dir().join(format!(
                    "inverter-serial-{}-{}",
                    std::process::id(),
                    ID.fetch_add(1, Ordering::Relaxed)
                ));
                Self { path }
            }

            fn plug_in(&self, slave: TTYPort) {
                let _ = std::fs::remove_file(&self.path);
                std::os::unix::fs::symlink(slave.name().unwrap(), &self.path).unwrap();
            }

            fn open(&self) -> SerialBus {
                SerialBus::open(self.path.to_str().unwrap(), 9600, 1).unwrap()
            }
        }

        impl Drop for Adapter {
            fn drop(&mut self) {
                let _ = std::fs::remove_file(&self.path);
            }
        }

        fn reply(master: &mut TTYPort) {
            let mut request = [0u8; 8];
            master.read_exact(&mut request).unwrap();
            // The first operation on a reopened connection must be a read,
            // never the interrupted write to register 44002.
            assert_eq!(request[1], 3);
            let mut response = vec![request[0], 3, 2, 0, 42];
            response.extend(crc16(&response).to_le_bytes());
            master.write_all(&response).unwrap();
        }

        #[test]
        fn usb_replacement_reopens_stable_path_without_replaying_a_failed_write() {
            let adapter = Adapter::new();
            let (old, old_slave) = pty();
            adapter.plug_in(old_slave);
            let original_path = std::fs::read_link(&adapter.path).unwrap();
            let mut bus = adapter.open();
            // Allocate the replacement while the old PTY still exists, so its
            // number cannot be reused when other tests release their PTYs.
            let (mut new, new_slave) = pty();
            drop(old); // USB removed, leaving the existing handle unusable.
            assert!(matches!(
                with_retries(&mut bus, "test", "write", |bus| bus
                    .write_holding(44002, 2000)),
                Err(Error::Disconnected(_))
            ));
            assert!(bus.bus.is_none());

            // Device remains absent: reads fail, with bounded reopen attempts.
            bus.next_open = Instant::now();
            assert!(matches!(
                bus.read_holding(31000, 1),
                Err(Error::Disconnected(_))
            ));
            let scheduled = bus.next_open;
            assert!(matches!(
                bus.read_holding(31000, 1),
                Err(Error::Disconnected(_))
            ));
            assert_eq!(
                bus.next_open, scheduled,
                "backoff must prevent an immediate reopen"
            );

            adapter.plug_in(new_slave);
            assert_ne!(std::fs::read_link(&adapter.path).unwrap(), original_path);
            bus.next_open = Instant::now();
            assert!(matches!(
                bus.write_holding(44002, 2000),
                Err(Error::Disconnected(_))
            ));
            assert!(bus.bus.is_none(), "writes must never reopen the adapter");
            let (done, wait) = std::sync::mpsc::channel();
            let device = std::thread::spawn(move || {
                reply(&mut new);
                wait.recv_timeout(Duration::from_secs(3)).unwrap();
            });
            assert_eq!(bus.read_holding(31000, 1).unwrap(), vec![42]);
            done.send(()).unwrap();
            device.join().unwrap();
        }

        #[test]
        fn disconnected_read_is_returned_to_the_caller_without_hidden_reconnection() {
            let adapter = Adapter::new();
            let (master, slave) = pty();
            adapter.plug_in(slave);
            let mut bus = adapter.open();
            drop(master);
            let mut calls = 0;
            let result = with_retries(&mut bus, "test", "read", |bus| {
                calls += 1;
                bus.read_input(100, 1)
            });
            assert!(matches!(result, Err(Error::Disconnected(_))));
            assert_eq!(
                calls, 1,
                "a partial sample must not continue on a new connection"
            );
        }
    }
}

#[cfg(feature = "serial")]
pub use serial::SerialBus;

#[cfg(feature = "tcp")]
mod tcp {
    use std::net::TcpStream;

    use rmodbus::ModbusProto;

    use super::stream::{ModbusStream, StreamBus, IO_TIMEOUT};
    use super::ModbusBus;
    use crate::Error;

    // A TCP socket cannot be flushed of stale input the way a serial buffer
    // can; rmodbus rejects a reply whose transaction id does not match, so a
    // desynchronised socket surfaces as an error rather than a bad decode.
    impl ModbusStream for TcpStream {}

    /// Modbus TCP, for a serial bridge beside the inverter.
    ///
    /// The bridge must be configured for Modbus TCP, not raw RTU over TCP.
    pub struct TcpBus(StreamBus<TcpStream>);

    impl TcpBus {
        /// Connect to `addr` (typically `host:502`), addressing unit `unit_id`.
        pub fn connect(addr: &str, unit_id: u8) -> Result<Self, Error> {
            let stream = TcpStream::connect(addr)
                .map_err(|e| Error::Comm(format!("could not connect to {addr}: {e}")))?;
            stream
                .set_read_timeout(Some(IO_TIMEOUT))
                .and_then(|()| stream.set_write_timeout(Some(IO_TIMEOUT)))
                .map_err(|e| Error::Comm(format!("could not set timeouts on {addr}: {e}")))?;
            // Modbus frames are small and latency-sensitive.
            let _ = stream.set_nodelay(true);
            Ok(Self(StreamBus::new(stream, unit_id, ModbusProto::TcpUdp)))
        }
    }

    impl ModbusBus for TcpBus {
        fn read_input(&mut self, address: u16, words: u8) -> Result<Vec<u16>, Error> {
            self.0.read_input(address, words)
        }
        fn read_holding(&mut self, address: u16, words: u8) -> Result<Vec<u16>, Error> {
            self.0.read_holding(address, words)
        }
        fn write_holding(&mut self, address: u16, value: u16) -> Result<(), Error> {
            self.0.write_holding(address, value)
        }
    }
}

#[cfg(feature = "tcp")]
pub use tcp::TcpBus;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::register::RegisterDef;

    /// Always returns the same words, whatever was asked for.
    struct CannedBus(Vec<u16>);

    impl ModbusBus for CannedBus {
        fn read_input(&mut self, _address: u16, _words: u8) -> Result<Vec<u16>, Error> {
            Ok(self.0.clone())
        }
        fn read_holding(&mut self, _address: u16, _words: u8) -> Result<Vec<u16>, Error> {
            Ok(self.0.clone())
        }
        fn write_holding(&mut self, _address: u16, _value: u16) -> Result<(), Error> {
            Ok(())
        }
    }

    #[test]
    fn read_words_rejects_a_short_reply_instead_of_decoding_zeroes() {
        let two_words = RegisterDef::input("wide", 100).words(2);
        let err = read_words(&mut CannedBus(vec![7]), &two_words).unwrap_err();
        assert!(err.to_string().contains("short modbus reply"), "{err}");
    }

    #[test]
    fn read_words_accepts_an_exact_reply_for_both_register_kinds() {
        assert_eq!(
            read_words(&mut CannedBus(vec![7]), &RegisterDef::input("in", 1)).unwrap(),
            vec![7]
        );
        assert_eq!(
            read_words(&mut CannedBus(vec![9]), &RegisterDef::holding("hold", 1)).unwrap(),
            vec![9]
        );
    }

    #[test]
    fn with_retries_recovers_from_a_transient_failure() {
        let mut calls = 0;
        let words = with_retries(&mut CannedBus(vec![42]), "test", "read", |bus| {
            calls += 1;
            if calls == 1 {
                return Err(Error::Comm("injected failure".into()));
            }
            bus.read_input(1, 1)
        });
        assert_eq!(words.unwrap(), vec![42]);
        assert_eq!(calls, 2, "one failure, one success");
    }

    #[test]
    fn with_retries_gives_up_after_three_attempts_with_the_last_error() {
        let mut calls = 0;
        let result: Result<(), _> = with_retries(&mut CannedBus(vec![]), "test", "read", |_| {
            calls += 1;
            Err(Error::Comm(format!("injected failure {calls}")))
        });
        assert_eq!(calls, 3, "exactly three attempts");
        let err = result.unwrap_err();
        assert!(err.to_string().contains("injected failure 3"), "{err}");
    }

    #[cfg(any(feature = "serial", feature = "tcp"))]
    mod framing {
        use super::super::stream::{crc16, ModbusStream, StreamBus};
        use super::super::ModbusBus;
        use rmodbus::ModbusProto::{self, Rtu, TcpUdp};
        use std::collections::VecDeque;
        use std::io::{Read, Write};

        /// Replays canned chunks, one per read call; empty means EOF.
        struct ScriptedStream {
            chunks: VecDeque<Vec<u8>>,
            written: Vec<u8>,
        }

        impl Read for ScriptedStream {
            fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
                match self.chunks.pop_front() {
                    Some(chunk) => {
                        let n = buf.len().min(chunk.len());
                        buf[..n].copy_from_slice(&chunk[..n]);
                        if n < chunk.len() {
                            self.chunks.push_front(chunk[n..].to_vec());
                        }
                        Ok(n)
                    }
                    None => Ok(0),
                }
            }
        }

        impl Write for ScriptedStream {
            fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
                self.written.extend_from_slice(buf);
                Ok(buf.len())
            }
            fn flush(&mut self) -> std::io::Result<()> {
                Ok(())
            }
        }

        impl ModbusStream for ScriptedStream {}

        /// Unit 1 behind a stream that replies with `chunks`.
        fn scripted_bus(proto: ModbusProto, chunks: &[&[u8]]) -> StreamBus<ScriptedStream> {
            let stream = ScriptedStream {
                chunks: chunks.iter().map(|chunk| chunk.to_vec()).collect(),
                written: Vec::new(),
            };
            StreamBus::new(stream, 1, proto)
        }

        /// A reply from unit 1; RTU has no use for `transaction`.
        fn frame(proto: ModbusProto, transaction: u16, pdu: &[u8]) -> Vec<u8> {
            if proto == TcpUdp {
                let mut frame = transaction.to_be_bytes().to_vec();
                frame.extend_from_slice(&[0, 0]);
                frame.extend_from_slice(&((pdu.len() + 1) as u16).to_be_bytes());
                frame.push(1);
                frame.extend_from_slice(pdu);
                frame
            } else {
                let mut frame = vec![1];
                frame.extend_from_slice(pdu);
                frame.extend(crc16(&frame).to_le_bytes());
                frame
            }
        }

        #[test]
        fn write_acknowledgements_must_echo_the_register_and_value() {
            for proto in [Rtu, TcpUdp] {
                for (pdu, accepted) in [
                    ([6, 0, 100, 0, 42], true),
                    ([6, 0, 101, 0, 42], false),
                    ([6, 0, 100, 0, 43], false),
                ] {
                    let response = frame(proto, 1, &pdu);
                    let mut bus = scripted_bus(proto, &[&response]);
                    assert_eq!(bus.write_holding(100, 42).is_ok(), accepted);
                }
            }
        }

        #[test]
        fn reads_reject_empty_short_odd_and_extra_payloads() {
            for proto in [Rtu, TcpUdp] {
                for pdu in [
                    vec![4, 0],
                    vec![4, 1, 42],
                    vec![4, 2, 0, 42],
                    vec![4, 3, 0, 42, 0],
                    vec![4, 6, 0, 42, 0, 43, 0, 44],
                ] {
                    let response = frame(proto, 1, &pdu);
                    let mut bus = scripted_bus(proto, &[&response]);
                    assert!(bus.read_input(100, 2).is_err(), "{pdu:?}");
                }
            }
        }

        #[test]
        fn invalid_register_ranges_do_not_write_to_the_stream() {
            for (address, words) in [(0, 0), (0, 126), (u16::MAX, 2)] {
                let mut bus = scripted_bus(Rtu, &[]);
                assert!(matches!(
                    bus.read_input(address, words),
                    Err(crate::Error::Range(_))
                ));
                assert!(bus.stream.written.is_empty());
            }
        }

        #[test]
        fn tcp_requests_use_distinct_transaction_ids_and_reject_stale_replies() {
            let response = frame(TcpUdp, 1, &[4, 2, 0, 42]);
            let mut bus = scripted_bus(TcpUdp, &[&response, &response]);
            assert_eq!(bus.read_input(100, 1).unwrap(), vec![42]);
            assert!(bus.read_input(101, 1).is_err());
            assert_eq!(&bus.stream.written[..2], &[0, 1]);
            assert_eq!(&bus.stream.written[12..14], &[0, 2]);
        }

        #[test]
        fn coalesced_tcp_frames_are_read_separately() {
            let mut responses = frame(TcpUdp, 1, &[4, 2, 0, 42]);
            responses.extend(frame(TcpUdp, 2, &[4, 2, 0, 43]));
            let mut bus = scripted_bus(TcpUdp, &[&responses]);
            assert_eq!(bus.read_input(100, 1).unwrap(), vec![42]);
            assert_eq!(bus.read_input(101, 1).unwrap(), vec![43]);
        }

        #[test]
        fn malformed_tcp_lengths_return_errors_without_panicking() {
            for length in [0u16, 2, 255, u16::MAX] {
                let [hi, lo] = length.to_be_bytes();
                let mut bus = scripted_bus(TcpUdp, &[&[0, 1, 0, 0, hi, lo]]);
                assert!(bus.read_input(100, 1).is_err());
            }
        }

        #[test]
        fn a_reply_decodes_however_its_bytes_are_split() {
            // Regression: probing an incomplete buffer for the frame length
            // must not panic, however few bytes have arrived.
            for proto in [Rtu, TcpUdp] {
                let reply = frame(proto, 1, &[4, 2, 0xbe, 0xef]);
                for size in 1..=reply.len() {
                    let mut bus = scripted_bus(proto, &reply.chunks(size).collect::<Vec<_>>());
                    assert_eq!(bus.read_input(100, 1).unwrap(), vec![0xbeef], "{size}");
                }
            }
        }

        #[test]
        fn a_closed_stream_is_an_error_not_a_zero() {
            let mut bus = scripted_bus(Rtu, &[]);
            let err = bus.read_input(100, 1).unwrap_err();
            assert!(err.to_string().contains("empty modbus response"), "{err}");
        }

        #[test]
        fn a_modbus_exception_reply_surfaces_as_an_error() {
            // Function 0x84 = exception response to a read-input request.
            let mut bus = scripted_bus(Rtu, &[&frame(Rtu, 1, &[0x84, 2])]);
            assert!(bus.read_input(100, 1).is_err());
        }

        #[test]
        fn a_corrupt_crc_surfaces_as_an_error() {
            let mut reply = frame(Rtu, 1, &[4, 2, 0x12, 0x34]);
            *reply.last_mut().unwrap() ^= 0xff;
            let mut bus = scripted_bus(Rtu, &[&reply]);
            assert!(bus.read_input(100, 1).is_err());
        }
    }

    #[cfg(feature = "serial")]
    #[test]
    fn opening_a_missing_serial_port_fails_with_the_port_in_the_error() {
        let err = SerialBus::open("/definitely/not/a/port", 9600, 1)
            .err()
            .expect("opening a missing port must fail");
        assert!(err.to_string().contains("/definitely/not/a/port"), "{err}");
    }

    #[cfg(feature = "tcp")]
    #[test]
    fn tcp_bus_round_trips_a_read_against_a_real_socket() {
        use std::io::{Read as _, Write as _};
        use std::net::TcpListener;

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let server = std::thread::spawn(move || {
            let (mut sock, _) = listener.accept().unwrap();
            // Read-input request: 7-byte MBAP header + 5-byte PDU.
            let mut request = [0u8; 12];
            sock.read_exact(&mut request).unwrap();
            assert_eq!(request[7], 0x04, "expected a read-input request");
            // Echo the transaction id and unit; reply with one register, 0x2A.
            let response = [
                request[0], request[1], 0, 0, 0, 5, request[6], 0x04, 0x02, 0x00, 0x2A,
            ];
            sock.write_all(&response).unwrap();
        });

        let mut bus = TcpBus::connect(&addr.to_string(), 1).unwrap();
        assert_eq!(bus.read_input(100, 1).unwrap(), vec![0x2A]);
        server.join().unwrap();
    }
}
