//! The BrainAlive driver.
//!
//! BLE, through `crate::ble` (the one module that names a `webbluetooth`
//! version). The headset is found by name (`BA_FLEX…`, or
//! `params.serial_number` exactly, or `params.mac_address` as the platform's
//! device id), and talks over two characteristics:
//!
//! - **write** (`…fe41…`): hex commands, e.g. `0a036007000d` asks for the EEG
//!   configuration, `0a038100000d` starts 250 Hz streaming, `0a034000000d`
//!   stops it.
//! - **notify** (`…fe42…`): an 8-byte handshake `0A ?? 07 ig eg ref_hi ref_lo
//!   0D` with the gains and reference voltage the µV scale comes from, then
//!   220-byte packets of five 44-byte samples.

use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use uuid::Uuid;

use crate::ble::{self, Char, Sighting};
use crate::core::{
    cast_16bit_to_int32, cast_24bit_to_int32, timestamp, Board, Buffers, Error, InputParams, Result,
};
use crate::descr::{self, BoardDescr, Preset};

pub const WRITE_CHAR: Uuid = Uuid::from_u128(0x0000fe41_8e22_4541_9d4c_21edae82ed19);
pub const NOTIFY_CHAR: Uuid = Uuid::from_u128(0x0000fe42_8e22_4541_9d4c_21edae82ed19);

pub const START_BYTE: u8 = 0x0A;
pub const STOP_BYTE: u8 = 0x0D;
pub const PACKET_SIZE: usize = 220;
pub const SINGLE_PACKET_SIZE: usize = 44;
pub const HANDSHAKE_PACKET_SIZE: usize = 8;
pub const HANDSHAKE_COMMAND: u8 = 7;
/// Full-scale range of the 24-bit samples.
pub const FSR_VALUE: f64 = 8_388_607.0;

const PACKET_INDEX: usize = SINGLE_PACKET_SIZE - 3;
const EEG_START: usize = 4;
const EEG_END: usize = EEG_START + 24;
const ACCEL_END: usize = EEG_END + 6;
const GYRO_END: usize = ACCEL_END + 6;

/// The name prefix BrainAlive headsets advertise.
pub const NAME_PREFIX: &str = "BA_FLEX";

/// Asks for the EEG configuration (the handshake).
pub const GET_CONFIG_COMMAND: &str = "0a036007000d";
/// Starts streaming at 250 Hz.
pub const START_COMMAND: &str = "0a038100000d";
/// Stops streaming.
pub const STOP_COMMAND: &str = "0a034000000d";

/// The gains and reference voltage of a handshake notification, if `data`
/// is one: `(internal_gain, external_gain, reference_voltage)`.
pub fn parse_handshake(data: &[u8]) -> Option<(u8, u8, u16)> {
    (data.len() == HANDSHAKE_PACKET_SIZE
        && data[0] == START_BYTE
        && data[data.len() - 1] == STOP_BYTE
        && data[2] == HANDSHAKE_COMMAND)
        .then(|| {
            (
                data[3],
                data[4],
                u16::from(data[5]) << 8 | u16::from(data[6]),
            )
        })
}

/// µV per count, or 0 when any factor is missing.
pub fn eeg_scale(internal_gain: u8, external_gain: u8, reference_voltage: u16) -> f64 {
    if internal_gain > 0 && external_gain > 0 && reference_voltage > 0 {
        (f64::from(reference_voltage) * 1000.0)
            / (f64::from(internal_gain) * f64::from(external_gain) * FSR_VALUE)
    } else {
        0.0
    }
}

/// The rows of a 220-byte data notification (timestamps left at 0).
pub fn decode_packet(data: &[u8], scale: f64, d: &BoardDescr) -> Vec<Vec<f64>> {
    if data.len() != PACKET_SIZE {
        log::warn!("unknown size of BrainAlive Data {}", data.len());
        return Vec::new();
    }
    data.as_chunks::<SINGLE_PACKET_SIZE>()
        .0
        .iter()
        .map(|s| {
            let mut row = vec![0.0; d.num_rows];
            row[d.package_num_channel.expect("package_num_channel")] = f64::from(s[PACKET_INDEX]);
            for (k, j) in (EEG_START..EEG_END).step_by(3).enumerate() {
                row[d.eeg_channels[k]] = scale * f64::from(cast_24bit_to_int32(&s[j..]));
            }
            for (k, j) in (EEG_END..ACCEL_END).step_by(2).enumerate() {
                row[d.accel_channels[k]] = f64::from(cast_16bit_to_int32(&s[j..]));
            }
            for (k, j) in (ACCEL_END..GYRO_END).step_by(2).enumerate() {
                row[d.gyro_channels[k]] = f64::from(cast_16bit_to_int32(&s[j..]));
            }
            // The device's marker byte; the marker queue overwrites it when
            // the row is pushed.
            row[d.marker_channel] = f64::from(s[PACKET_INDEX + 1]);
            row
        })
        .collect()
}

/// Hex string to bytes, two characters per byte.
pub fn hex_to_bytes(config: &str) -> Result<Vec<u8>> {
    (0..config.len() / 2)
        .map(|i| {
            config
                .get(i * 2..i * 2 + 2)
                .and_then(|b| u8::from_str_radix(b, 16).ok())
                .ok_or_else(|| Error::InvalidArguments(format!("not hex: {config}")))
        })
        .collect()
}

/// Whether a scanned device is the one asked for.
pub(crate) fn matches(sighting: &Sighting, params: &InputParams) -> bool {
    let name = sighting.name.as_deref().unwrap_or("");
    if !params.mac_address.is_empty() {
        sighting.id.eq_ignore_ascii_case(&params.mac_address)
    } else if !params.serial_number.is_empty() {
        name == params.serial_number
    } else {
        name.starts_with(NAME_PREFIX)
    }
}

#[derive(Debug, Default)]
struct Shared {
    scale: Mutex<f64>,
    ready: Condvar,
}

/// A BrainAlive headset. `params.timeout` is the scan and handshake timeout
/// in seconds (5 by default).
pub struct BrainAlive {
    params: InputParams,
    buffers: Buffers,
    rt: tokio::runtime::Runtime,
    device: Option<ble::Device>,
    write: Option<Char>,
    notify: Option<Char>,
    task: Option<tokio::task::JoinHandle<()>>,
    shared: Arc<Shared>,
    is_streaming: bool,
}

impl BrainAlive {
    pub fn new(params: InputParams) -> Self {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .expect("tokio runtime");
        Self {
            params,
            buffers: Buffers::new(descr::BRAINALIVE),
            rt,
            device: None,
            write: None,
            notify: None,
            task: None,
            shared: Arc::default(),
            is_streaming: false,
        }
    }

    /// µV per count from the last handshake (0 before one).
    pub fn eeg_scale(&self) -> f64 {
        *self.shared.scale.lock().expect("scale lock")
    }

    fn set_scale(shared: &Shared, scale: f64) {
        *shared.scale.lock().expect("scale lock") = scale;
        shared.ready.notify_all();
    }

    fn send(&self, config: &str) -> Result<()> {
        let write = self.write.as_ref().ok_or(Error::BoardNotCreated)?;
        let bytes = hex_to_bytes(config)?;
        self.rt
            .block_on(write.write_without_response(&bytes))
            .map_err(|e| {
                Error::BoardWrite(format!("failed to send command {config} to device: {e}"))
            })
    }

    fn connect(&mut self) -> Result<()> {
        let timeout = Duration::from_secs(self.params.timeout as u64);
        let params = self.params.clone();
        let device = self.rt.block_on(async {
            ble::ready()
                .await
                .map_err(|e| Error::UnableToOpenPort(format!("{e:#}")))?;
            let found = ble::first_sighting(&[], timeout, |s, _| matches(s, &params))
                .await
                .map_err(|e| Error::UnableToOpenPort(format!("{e:#}")))?
                .ok_or_else(|| Error::BoardNotReady("Failed to find BrainAlive Device".into()))?;
            log::info!("Found BrainAlive device");
            let device = ble::adopt_unrestricted(&found.id)
                .await
                .map_err(|e| Error::BoardNotReady(format!("{e:#}")))?;
            let mut connected = false;
            for i in 0..3 {
                match tokio::time::timeout(Duration::from_secs(10), device.connect()).await {
                    Ok(Ok(())) => {
                        log::info!("Connected to BrainAlive Device");
                        connected = true;
                        break;
                    }
                    _ => {
                        log::warn!("Failed to connect to BrainAlive Device: {i}/3");
                        tokio::time::sleep(Duration::from_secs(1)).await;
                    }
                }
            }
            if connected {
                Ok(device)
            } else {
                device.disconnect();
                Err(Error::BoardNotReady(
                    "Failed to connect to BrainAlive Device".into(),
                ))
            }
        })?;

        let chars = self
            .rt
            .block_on(device.link().characteristics())
            .map_err(|e| Error::BoardNotReady(format!("service discovery failed: {e:#}")))?;
        let write = chars.iter().find(|c| c.uuid() == WRITE_CHAR).cloned();
        let notify = chars.iter().find(|c| c.uuid() == NOTIFY_CHAR).cloned();
        self.device = Some(device);
        let (Some(write), Some(notify)) = (write, notify) else {
            return Err(Error::BoardNotReady(
                "BrainAlive characteristics not found".into(),
            ));
        };
        log::info!("found control characteristic");

        let mut notifications = self
            .rt
            .block_on(notify.notifications())
            .map_err(|e| Error::General(format!("Failed to notify: {e:#}")))?;
        let shared = Arc::clone(&self.shared);
        let buffers = self.buffers.clone();
        let d = self.buffers.descr(Preset::Default).expect("default preset");
        self.task = Some(self.rt.spawn(async move {
            while let Some((_, data)) = notifications.next().await {
                if let Some((ig, eg, vref)) = parse_handshake(&data) {
                    Self::set_scale(&shared, eeg_scale(ig, eg, vref));
                    continue;
                }
                let scale = *shared.scale.lock().expect("scale lock");
                if scale <= 0.0 {
                    log::warn!(
                        "Discarding BrainAlive data without valid gain and reference voltage"
                    );
                    continue;
                }
                for mut row in decode_packet(&data, scale, d) {
                    row[d.timestamp_channel] = timestamp();
                    buffers.push_package(&mut row, Preset::Default);
                }
            }
        }));
        self.write = Some(write);
        self.notify = Some(notify);
        Ok(())
    }
}

impl Board for BrainAlive {
    fn board_id(&self) -> i32 {
        descr::BRAINALIVE_ID
    }

    fn buffers(&self) -> &Buffers {
        &self.buffers
    }

    fn is_prepared(&self) -> bool {
        self.write.is_some()
    }

    fn prepare_session(&mut self) -> Result<()> {
        if self.is_prepared() {
            log::info!("Session is already prepared");
            return Ok(());
        }
        Self::set_scale(&self.shared, 0.0);
        if self.params.timeout < 1 {
            self.params.timeout = 5;
        }
        log::info!("Use timeout for discovery: {}", self.params.timeout);
        if let Err(e) = self.connect() {
            let _ = self.release_session();
            return Err(e);
        }
        match self.send(GET_CONFIG_COMMAND) {
            Ok(()) => log::debug!("Get config command send"),
            Err(e) => log::debug!("Failed to send get config command: {e}"),
        }
        Ok(())
    }

    /// Waits up to `params.timeout` for the handshake, then starts 250 Hz
    /// streaming.
    fn start_stream(&mut self, buffer_size: usize, streamer_params: &str) -> Result<()> {
        if !self.is_prepared() {
            return Err(Error::BoardNotCreated);
        }
        let timeout = Duration::from_secs(self.params.timeout.max(0) as u64);
        let scale = self.shared.scale.lock().expect("scale lock");
        let (scale, _) = self
            .shared
            .ready
            .wait_timeout_while(scale, timeout, |s| *s <= 0.0)
            .expect("scale lock");
        if *scale <= 0.0 {
            return Err(Error::BoardNotReady(
                "Timed out waiting for valid BrainAlive gain and reference voltage".into(),
            ));
        }
        drop(scale);
        self.buffers.prepare(buffer_size, streamer_params)?;
        self.send(START_COMMAND)?;
        log::debug!("Start command Send 250sps");
        self.is_streaming = true;
        Ok(())
    }

    fn stop_stream(&mut self) -> Result<()> {
        if self.device.is_none() {
            return Err(Error::BoardNotCreated);
        }
        let res = if self.is_streaming {
            self.send(STOP_COMMAND)
        } else {
            Err(Error::StreamAlreadyRunning)
        };
        self.is_streaming = false;
        res
    }

    fn release_session(&mut self) -> Result<()> {
        if self.is_prepared() {
            // Stop, let in-flight notifications drain, then
            // unsubscribe, twice if the first unsubscribe fails.
            for _ in 0..2 {
                let _ = self.stop_stream();
                std::thread::sleep(Duration::from_secs(2));
                let Some(notify) = &self.notify else { break };
                match self.rt.block_on(notify.stop_notifications()) {
                    Ok(()) => break,
                    Err(e) => log::error!("failed to unsubscribe: {e:#}"),
                }
            }
            self.buffers.free();
        }
        if let Some(task) = self.task.take() {
            task.abort();
        }
        if let Some(device) = self.device.take() {
            if device.connected() {
                device.disconnect();
            }
        }
        self.write = None;
        self.notify = None;
        Self::set_scale(&self.shared, 0.0);
        Ok(())
    }

    /// Sends a hex-encoded command (`"0a036007000d"`) to the write
    /// characteristic. There is no answer to return.
    fn config_board(&mut self, config: &str) -> Result<String> {
        if !self.is_prepared() {
            return Err(Error::BoardNotCreated);
        }
        self.send(config)?;
        Ok(String::new())
    }
}

impl Drop for BrainAlive {
    fn drop(&mut self) {
        let _ = self.release_session();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn handshake() {
        let h = [0x0A, 0x00, 0x07, 6, 2, 0x12, 0x34, 0x0D];
        assert_eq!(parse_handshake(&h), Some((6, 2, 0x1234)));
        assert_eq!(parse_handshake(&h[..7]), None);
        let mut other = h;
        other[2] = 8;
        assert_eq!(parse_handshake(&other), None);
        assert_eq!(eeg_scale(6, 2, 4500), 4_500_000.0 / (12.0 * FSR_VALUE));
        assert_eq!(eeg_scale(0, 2, 4500), 0.0);
    }

    #[test]
    fn packet() {
        let d = &descr::BRAINALIVE[0].1;
        let mut data = vec![0u8; PACKET_SIZE];
        for (k, s) in data
            .as_chunks_mut::<SINGLE_PACKET_SIZE>()
            .0
            .iter_mut()
            .enumerate()
        {
            s[4..7].copy_from_slice(&[0xFF, 0xFF, 0xFF]); // channel 1 = -1
            s[28..30].copy_from_slice(&[0x00, 0x05]); // accel x = 5
            s[34..36].copy_from_slice(&[0xFF, 0xFE]); // gyro x = -2
            s[PACKET_INDEX] = k as u8;
            s[PACKET_INDEX + 1] = 9;
        }
        let rows = decode_packet(&data, 0.5, d);
        assert_eq!(rows.len(), 5);
        assert_eq!(rows[3][0], 3.0);
        assert_eq!(rows[0][1], -0.5);
        assert_eq!(rows[0][9], 5.0);
        assert_eq!(rows[0][12], -2.0);
        assert_eq!(rows[0][15], 9.0);
        assert!(decode_packet(&data[..100], 0.5, d).is_empty());
    }

    #[test]
    fn hex() {
        assert_eq!(
            hex_to_bytes(START_COMMAND).unwrap(),
            vec![0x0a, 0x03, 0x81, 0x00, 0x00, 0x0d]
        );
        assert!(hex_to_bytes("zz").is_err());
    }

    #[test]
    fn matching() {
        let s = |name: &str| Sighting {
            id: "AA:BB".into(),
            name: Some(name.into()),
        };
        assert!(matches(&s("BA_FLEX_123"), &InputParams::default()));
        assert!(!matches(&s("Other"), &InputParams::default()));
        let by_serial = InputParams {
            serial_number: "BA_FLEX_9".into(),
            ..Default::default()
        };
        assert!(!matches(&s("BA_FLEX_123"), &by_serial));
        let by_mac = InputParams {
            mac_address: "aa:bb".into(),
            ..Default::default()
        };
        assert!(matches(&s("whatever"), &by_mac));
    }
}
