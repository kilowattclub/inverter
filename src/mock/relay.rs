//! A mock inverter whose current mode is shown on a Waveshare 4-channel relay.

use std::io::{Read, Write};
use std::time::Duration;

use serialport::{ClearBuffer, SerialPort};

use super::MockInverter;
use crate::modbus::{serial::open_port, stream::crc16};
use crate::{Applied, Capabilities, Command, DischargeTarget, Error, Inverter, Mode, Telemetry};

const PASSIVE_MASK: u8 = 1 << 0;
const CHARGE_MASK: u8 = 1 << 1;
const DISCHARGE_MASK: u8 = 1 << 2;
const EXPORT_MASK: u8 = 1 << 3;
const ALL_CHANNELS_MASK: u8 = 0x0f;
const SERIAL_TIMEOUT: Duration = Duration::from_millis(750);

trait RelayTransport: Send {
    /// Send `request`, then fill `response`.
    fn exchange(&mut self, request: &[u8], response: &mut [u8]) -> Result<(), Error>;
}

impl RelayTransport for Box<dyn SerialPort> {
    fn exchange(&mut self, request: &[u8], response: &mut [u8]) -> Result<(), Error> {
        let _ = self.clear(ClearBuffer::Input);
        self.write_all(request)
            .and_then(|()| self.flush())
            .map_err(|error| Error::Comm(format!("mock relay write failed: {error}")))?;
        self.read_exact(response)
            .map_err(|error| Error::Comm(format!("mock relay response failed: {error}")))
    }
}

struct WaveshareRelay {
    transport: Box<dyn RelayTransport>,
    slave: u8,
}

impl WaveshareRelay {
    fn open(port: &str, baud_rate: u32, slave: u8) -> Result<Self, Error> {
        if slave == 0 {
            return Err(Error::Range(
                "mock relay slave must be in the range 1..=255".into(),
            ));
        }
        let transport = open_port(port, baud_rate, SERIAL_TIMEOUT).map_err(|error| {
            Error::Comm(format!(
                "could not open mock relay serial port {port}: {error}"
            ))
        })?;
        Ok(Self {
            transport: Box::new(transport),
            slave,
        })
    }

    fn set_mask(&mut self, mask: u8) -> Result<(), Error> {
        let request = with_crc(vec![self.slave, 0x0f, 0x00, 0x00, 0x00, 0x04, 0x01, mask]);
        let mut response = [0; 8];
        self.transport.exchange(&request, &mut response)?;
        check_response(&response, self.slave, 0x0f)?;
        // The acknowledgement repeats the request's slave, function, first
        // coil and coil count.
        if response[..6] != request[..6] {
            return Err(Error::Readback(
                "mock relay did not acknowledge coils 0..3".into(),
            ));
        }
        let actual = self.read_mask()?;
        if actual != mask {
            return Err(Error::Readback(format!(
                "mock relay mask is 0x{actual:x}, expected 0x{mask:x}"
            )));
        }
        Ok(())
    }

    fn read_mask(&mut self) -> Result<u8, Error> {
        let request = with_crc(vec![self.slave, 0x01, 0x00, 0x00, 0x00, 0x04]);
        let mut response = [0; 6];
        self.transport.exchange(&request, &mut response)?;
        check_response(&response, self.slave, 0x01)?;
        if response[2] != 1 || response[3] & !ALL_CHANNELS_MASK != 0 {
            return Err(Error::Readback(format!(
                "invalid mock relay coil response: {response:02x?}"
            )));
        }
        Ok(response[3])
    }

    fn show(&mut self, command: Command) -> Result<(), Error> {
        self.set_mask(mask_for(command))
    }
}

/// A [`MockInverter`] that displays its current command on a Waveshare
/// Modbus RTU Relay 4CH.
///
/// Channel 1 is passive, channel 2 force charge, channel 3 house-only
/// discharge, and channel 4 grid export. All channels off means hold. The
/// relay is an indicator only: all battery telemetry and command-expiry
/// behaviour still come from the mock.
pub struct RelayMockInverter {
    mock: MockInverter,
    relay: WaveshareRelay,
}

impl MockInverter {
    /// Attach a Waveshare Modbus RTU Relay 4CH mode indicator.
    ///
    /// The serial port opens immediately and channel 1 is selected to show the
    /// mock's initial passive state. Each write is verified by reading all four
    /// coils back from the relay.
    pub fn with_waveshare_relay(
        self,
        port: &str,
        baud_rate: u32,
        slave: u8,
    ) -> Result<RelayMockInverter, Error> {
        let mut relay = WaveshareRelay::open(port, baud_rate, slave)?;
        relay.show(Command::passive())?;
        Ok(RelayMockInverter { mock: self, relay })
    }
}

impl RelayMockInverter {
    fn refresh_indicator(&mut self) -> Result<(), Error> {
        self.relay.show(self.mock.active_command())
    }

    /// Advance simulated time and refresh the relay, without sleeping.
    pub fn advance(&mut self, elapsed: Duration) -> Result<(), Error> {
        self.mock.advance(elapsed);
        self.refresh_indicator()
    }

    /// Return the mock command currently in force, including TTL expiry.
    #[must_use]
    pub fn active_command(&self) -> Command {
        self.mock.active_command()
    }
}

impl Inverter for RelayMockInverter {
    fn capabilities(&self) -> Capabilities {
        let mut capabilities = self.mock.capabilities();
        capabilities.model = "mock + Waveshare relay";
        capabilities
    }

    fn read_telemetry(&mut self) -> Result<Telemetry, Error> {
        let telemetry = self.mock.read_telemetry()?;
        self.refresh_indicator()?;
        Ok(telemetry)
    }

    fn apply(&mut self, command: Command) -> Result<Applied, Error> {
        let applied = self.mock.apply(command)?;
        self.relay.show(command)?;
        Ok(applied)
    }

    fn mode(&mut self) -> Result<Mode, Error> {
        let mode = self.mock.mode()?;
        self.refresh_indicator()?;
        Ok(mode)
    }

    fn close(&mut self) {
        if let Err(error) = self.relay.set_mask(0) {
            log::warn!(target: "inverter.mock", "could not switch mock relay off: {error}");
        }
        self.mock.close();
    }
}

fn mask_for(command: Command) -> u8 {
    match (command.mode, command.target) {
        (Mode::Passive, _) => PASSIVE_MASK,
        (Mode::Hold, _) => 0,
        (Mode::ForceCharge, _) => CHARGE_MASK,
        (Mode::ForceDischarge, DischargeTarget::HouseOnly) => DISCHARGE_MASK,
        (Mode::ForceDischarge, DischargeTarget::GridExport) => EXPORT_MASK,
    }
}

fn with_crc(mut frame: Vec<u8>) -> Vec<u8> {
    frame.extend(crc16(&frame).to_le_bytes());
    frame
}

fn check_response(frame: &[u8], slave: u8, function: u8) -> Result<(), Error> {
    let (body, crc) = frame.split_at(frame.len() - 2);
    let received_crc = u16::from_le_bytes([crc[0], crc[1]]);
    let expected_crc = crc16(body);
    if received_crc != expected_crc {
        return Err(Error::Comm(format!(
            "mock relay response has CRC 0x{received_crc:04x}, expected 0x{expected_crc:04x}"
        )));
    }
    if frame[0] != slave {
        return Err(Error::Comm(format!(
            "mock relay response came from slave {}, expected {slave}",
            frame[0]
        )));
    }
    if frame[1] == function | 0x80 {
        return Err(Error::Comm(format!(
            "mock relay returned Modbus exception 0x{:02x}",
            frame[2]
        )));
    }
    if frame[1] != function {
        return Err(Error::Comm(format!(
            "mock relay response used function 0x{:02x}, expected 0x{function:02x}",
            frame[1]
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};

    use super::*;

    struct RecordingTransport {
        mask: Arc<Mutex<u8>>,
    }

    impl RelayTransport for RecordingTransport {
        fn exchange(&mut self, request: &[u8], response: &mut [u8]) -> Result<(), Error> {
            check_response(request, 1, request[1])?;
            let mut mask = self.mask.lock().unwrap();
            let reply = match request[1] {
                0x0f => {
                    *mask = request[7];
                    with_crc(vec![1, 0x0f, 0, 0, 0, 4])
                }
                0x01 => with_crc(vec![1, 0x01, 1, *mask]),
                function => panic!("unexpected function 0x{function:02x}"),
            };
            // Panics unless the driver expects exactly this many bytes.
            response.copy_from_slice(&reply);
            Ok(())
        }
    }

    fn indicated_mock() -> (RelayMockInverter, Arc<Mutex<u8>>) {
        let mask = Arc::new(Mutex::new(0));
        let transport = RecordingTransport {
            mask: Arc::clone(&mask),
        };
        let relay = WaveshareRelay {
            transport: Box::new(transport),
            slave: 1,
        };
        let mock = MockInverter::new();
        (RelayMockInverter { mock, relay }, mask)
    }

    #[test]
    fn command_modes_select_the_four_relay_channels() {
        let ttl = Duration::from_secs(60);
        let (mut mock, mask) = indicated_mock();
        for (command, expected) in [
            (Command::passive(), PASSIVE_MASK),
            (Command::hold(ttl), 0),
            (Command::charge(2, ttl), CHARGE_MASK),
            (Command::discharge(2, ttl), DISCHARGE_MASK),
            (Command::export(2, ttl), EXPORT_MASK),
        ] {
            mock.apply(command).unwrap();
            assert_eq!(*mask.lock().unwrap(), expected);
        }
    }

    #[test]
    fn ttl_expiry_returns_the_indicator_to_passive() {
        let (mut mock, mask) = indicated_mock();
        mock.apply(Command::charge(2, Duration::from_secs(5)))
            .unwrap();
        mock.advance(Duration::from_secs(5)).unwrap();
        assert_eq!(*mask.lock().unwrap(), PASSIVE_MASK);
        assert_eq!(mock.active_command().mode, Mode::Passive);
    }

    #[test]
    fn close_switches_every_channel_off() {
        let (mut mock, mask) = indicated_mock();
        mock.apply(Command::passive()).unwrap();
        mock.close();
        assert_eq!(*mask.lock().unwrap(), 0);
    }

    #[test]
    fn crc_matches_the_waveshare_protocol_example() {
        assert_eq!(
            with_crc(vec![1, 0x01, 0, 0, 0, 4]),
            vec![1, 0x01, 0, 0, 0, 4, 0x3d, 0xc9]
        );
    }
}
