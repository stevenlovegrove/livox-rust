//! A Livox SDK2 device (e.g. Mid-360): control over UDP, plus one receive
//! thread per data stream (point cloud, IMU) that decodes packets and hands
//! them to the caller over a bounded channel.
//!
//! Each datagram's host receive time is the kernel's timestamp where the OS
//! provides one (Linux), else read just after `recv` (see `rx_time`). It is
//! what a recording stores as the capture time, and what
//! [`Device::open_timed`] hands over with each packet.

use std::{
    io::{Cursor, ErrorKind},
    fs::File,
    io::BufWriter,
    net::{Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket},
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, AtomicU64, Ordering::Relaxed},
        mpsc::{Receiver, SyncSender, TrySendError},
        Arc, Mutex, RwLock,
    },
    thread::JoinHandle,
    time::{Duration, Instant},
};

use anyhow::{anyhow, bail, Context};
use binrw::BinRead;
use socket2::{Domain, Protocol, Socket, Type};

use crate::{
    control_packet::{CommandID, CommandType, ControlCommandPacket, ControlCommandParamConfigAck},
    data_packet::{self, Packet},
    datatype::{ImuRate, ImuSensorCfg, RetCode, WorkState},
    key::{Key, KeyValueList},
    params::{packet_query, packet_set_params, params_imu_enable, params_imu_sensor_cfg, params_work_mode, parse_query_ack},
    pcap,
    rx_time::{self, RxClock},
};

type Recorder = Arc<Mutex<pcap::Writer<BufWriter<File>>>>;
type SharedSink = Arc<RwLock<Option<DatagramSink>>>;

/// Where to hand every datagram from the lidar as it arrives, before it is
/// parsed (`Config::record_sink`): its host receive time (ns since the Unix
/// epoch, as `Received::host_ns`), the lidar's address, the local address
/// it arrived on, and its bytes. Called on the receive threads, so it
/// should be quick (queue the bytes, say).
#[derive(Clone)]
pub struct DatagramSink(pub Arc<dyn Fn(u64, SocketAddrV4, SocketAddrV4, &[u8]) + Send + Sync>);

impl std::fmt::Debug for DatagramSink {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("DatagramSink")
    }
}

#[derive(Debug, Clone)]
pub struct Config {
    pub lidar_ip: Ipv4Addr,
    /// Local interface to bind; `UNSPECIFIED` binds all of them.
    pub host_ip: Ipv4Addr,
    pub lidar_cmd_port: u16,
    pub host_cmd_port: u16,
    pub host_point_port: u16,
    pub host_imu_port: u16,
    /// Requested SO_RCVBUF per data socket. The OS default (tens of KB on
    /// macOS) holds only a few ms of point data.
    pub recv_buffer_bytes: usize,
    /// Packets buffered between the receive threads and the consumer before
    /// new ones are dropped (and counted in `Stats::dropped`).
    pub queue_packets: usize,
    pub ack_timeout: Duration,
    /// Record every datagram from the lidar, as received, to this pcap file
    /// (replay it with `replay::ReplayLidar`).
    pub record: Option<PathBuf>,
    /// Hand every datagram from the lidar, as received, to this (to record
    /// it some other way than as pcap); changed on an open device with
    /// `Device::set_record_sink`.
    pub record_sink: Option<DatagramSink>,
    /// The IMU output rate `start` sets (`Device::set_imu_rate`); None
    /// leaves the lidar's as it is.
    pub imu_rate: Option<ImuRate>,
}

impl Config {
    /// Mid-360 default ports.
    pub fn new(lidar_ip: Ipv4Addr) -> Self {
        Self {
            lidar_ip,
            host_ip: Ipv4Addr::UNSPECIFIED,
            lidar_cmd_port: 56100,
            host_cmd_port: 56101,
            host_point_port: 56301,
            host_imu_port: 56401,
            recv_buffer_bytes: 8 << 20,
            queue_packets: 16384,
            ack_timeout: Duration::from_secs(1),
            record: None,
            record_sink: None,
            imu_rate: None,
        }
    }
}

/// Counters for one data stream.
#[derive(Debug, Default)]
pub struct StreamStats {
    pub packets: AtomicU64,
    pub points: AtomicU64,
    pub parse_errors: AtomicU64,
    /// Packets whose `udp_cnt` did not follow the previous one: packets were
    /// lost on the wire or in the socket buffer.
    pub seq_gaps: AtomicU64,
    /// Packets after a pause in the stream (100 ms or more: the lidar
    /// stopped sampling and started again) whose `udp_cnt` did not follow:
    /// not in `seq_gaps`. A Mid-360 skips one there, the one it counted
    /// as it went to standby and didn't send.
    pub skips_across_pauses: AtomicU64,
    /// Packets decoded but discarded because the consumer fell behind.
    pub dropped: AtomicU64,
}

#[derive(Debug, Default)]
pub struct Stats {
    pub points: StreamStats,
    pub imu: StreamStats,
}

/// A packet and when the host received it.
#[derive(Debug)]
pub struct Received {
    pub packet: Packet,
    /// Host receive time, ns since the Unix epoch (CLOCK_REALTIME).
    pub host_ns: u64,
    /// Whether `host_ns` is the kernel's timestamp or read after `recv`.
    pub clock: RxClock,
}

/// Where the receive threads send packets.
#[derive(Clone)]
enum Sink {
    Plain(SyncSender<Packet>),
    Timed(SyncSender<Received>),
}

impl Sink {
    /// Hands over a packet; false if the channel was full (it is dropped).
    fn send(&self, packet: Packet, host_ns: u64, clock: RxClock) -> bool {
        let result = match self {
            Sink::Plain(tx) => tx.try_send(packet).map_err(|e| matches!(e, TrySendError::Full(_))),
            Sink::Timed(tx) => tx.try_send(Received { packet, host_ns, clock }).map_err(|e| matches!(e, TrySendError::Full(_))),
        };
        // Disconnected: nobody is listening; keep draining the socket until shutdown.
        !matches!(result, Err(true))
    }
}

pub struct Device {
    cfg: Config,
    cmd: UdpSocket,
    seq_num: u32,
    sampling: bool,
    running: Arc<AtomicBool>,
    stats: Arc<Stats>,
    threads: Vec<JoinHandle<()>>,
    recorder: Option<Recorder>,
    record_sink: SharedSink,
}

impl Device {
    /// Binds the sockets and starts the receive threads. Packets arrive on the
    /// returned channel once the lidar is sampling (see `start`).
    pub fn open(cfg: Config) -> anyhow::Result<(Self, Receiver<Packet>)> {
        let (tx, rx) = std::sync::mpsc::sync_channel(cfg.queue_packets);
        Ok((Self::open_with(cfg, Sink::Plain(tx))?, rx))
    }

    /// As [`open`](Self::open), with each packet's host receive time.
    pub fn open_timed(cfg: Config) -> anyhow::Result<(Self, Receiver<Received>)> {
        let (tx, rx) = std::sync::mpsc::sync_channel(cfg.queue_packets);
        Ok((Self::open_with(cfg, Sink::Timed(tx))?, rx))
    }

    fn open_with(cfg: Config, sink: Sink) -> anyhow::Result<Self> {
        let cmd = UdpSocket::bind(SocketAddrV4::new(cfg.host_ip, cfg.host_cmd_port))
            .context("binding control socket")?;
        cmd.connect(SocketAddrV4::new(cfg.lidar_ip, cfg.lidar_cmd_port))?;
        cmd.set_read_timeout(Some(cfg.ack_timeout))?;

        let running = Arc::new(AtomicBool::new(true));
        let stats = Arc::new(Stats::default());
        let recorder = match &cfg.record {
            Some(path) => Some(Arc::new(Mutex::new(
                pcap::Writer::create(path).with_context(|| format!("creating {}", path.display()))?,
            ))),
            None => None,
        };

        let record_sink: SharedSink = Arc::new(RwLock::new(cfg.record_sink.clone()));
        let mut threads = Vec::new();
        for (port, name) in [(cfg.host_point_port, "livox-points"), (cfg.host_imu_port, "livox-imu")] {
            let socket = bind_data_socket(SocketAddrV4::new(cfg.host_ip, port), cfg.recv_buffer_bytes)
                .with_context(|| format!("binding {name} socket on port {port}"))?;
            let clock = rx_time::enable(&socket);
            let ctx = RecvContext {
                socket,
                clock,
                lidar_ip: cfg.lidar_ip,
                tx: sink.clone(),
                running: running.clone(),
                stats: stats.clone(),
                recorder: recorder.clone(),
                sink: record_sink.clone(),
            };
            threads.push(std::thread::Builder::new().name(name.into()).spawn(move || ctx.run())?);
        }

        let device = Self {
            cfg,
            cmd,
            seq_num: 0,
            sampling: false,
            running,
            stats,
            threads,
            recorder,
            record_sink,
        };
        Ok(device)
    }

    /// Sets the IMU rate (if `Config::imu_rate`), enables the IMU stream and
    /// starts sampling.
    pub fn start(&mut self) -> anyhow::Result<()> {
        if let Some(rate) = self.cfg.imu_rate {
            self.set_imu_rate(rate)?;
        }
        self.set_params(params_imu_enable(true))?;
        self.set_params(params_work_mode(WorkState::Sampling))?;
        self.sampling = true;
        Ok(())
    }

    pub fn stop(&mut self) -> anyhow::Result<()> {
        self.set_params(params_work_mode(WorkState::IDLE))?;
        self.sampling = false;
        Ok(())
    }

    /// Hands every datagram from now on to `sink` instead (None: to none),
    /// without reopening the device. Once it returns, the sink it replaced
    /// is called no more: a call in progress on a receive thread finishes
    /// first.
    pub fn set_record_sink(&self, sink: Option<DatagramSink>) {
        *self.record_sink.write().unwrap() = sink;
    }

    /// Live counters, shareable with other threads.
    pub fn stats(&self) -> Arc<Stats> {
        self.stats.clone()
    }

    /// Writes `params` and waits for the lidar to acknowledge them.
    pub fn set_params(&mut self, params: KeyValueList) -> anyhow::Result<()> {
        self.seq_num = self.seq_num.wrapping_add(1);
        let seq_num = self.seq_num;
        let data = self.request(seq_num, CommandID::LidarParamInfoConfig, &packet_set_params(seq_num, params)?)?;
        let ack = ControlCommandParamConfigAck::read(&mut Cursor::new(&data)).map_err(|e| anyhow!("malformed ack: {e}"))?;
        if ack.ret_code != RetCode::LvxRetSuccess {
            bail!("lidar rejected key 0x{:04X}: {:?}", ack.error_key, ack.ret_code);
        }
        Ok(())
    }

    /// Reads `keys` (raw little-endian values, in the lidar's order).
    pub fn query(&mut self, keys: &[Key]) -> anyhow::Result<Vec<(u16, Vec<u8>)>> {
        self.seq_num = self.seq_num.wrapping_add(1);
        let seq_num = self.seq_num;
        let data = self.request(seq_num, CommandID::LidarInquireInfo, &packet_query(seq_num, keys)?)?;
        parse_query_ack(&data)
    }

    /// The IMU's output rate and ranges (key 0x002B); None if the lidar
    /// doesn't report them (firmware without the key).
    pub fn imu_sensor_cfg(&mut self) -> anyhow::Result<Option<ImuSensorCfg>> {
        self.seq_num = self.seq_num.wrapping_add(1);
        let seq_num = self.seq_num;
        let data = self.request(seq_num, CommandID::LidarInquireInfo, &packet_query(seq_num, &[Key::ImuSensorCfg])?)?;
        // A lidar that doesn't know the key refuses the query.
        if data.first().is_some_and(|&ret| ret != 0) {
            return Ok(None);
        }
        let items = parse_query_ack(&data)?;
        let Some((_, value)) = items.iter().find(|(k, _)| *k == Key::ImuSensorCfg as u16) else { return Ok(None) };
        anyhow::ensure!(value.len() == 3, "imu_sensor_cfg is {} bytes, not 3", value.len());
        Ok(Some(ImuSensorCfg { output_rate: value[0], accel_range: value[1], gyro_range: value[2] }))
    }

    /// Sets the IMU's output rate, keeping its ranges as the lidar reports
    /// them (the key sets all three); returns the configuration now. A
    /// lidar that doesn't report the key runs at 200 Hz only: asking it for
    /// that is no change (None), any other rate an error.
    pub fn set_imu_rate(&mut self, rate: ImuRate) -> anyhow::Result<Option<ImuSensorCfg>> {
        let Some(now) = self.imu_sensor_cfg()? else {
            anyhow::ensure!(rate == ImuRate::Hz200, "the lidar doesn't report its IMU configuration (key 0x002B), so can't be set to {} Hz", rate.hz());
            return Ok(None);
        };
        if now.output_rate == rate.code() {
            return Ok(Some(now));
        }
        let cfg = ImuSensorCfg { output_rate: rate.code(), ..now };
        self.set_params(params_imu_sensor_cfg(cfg))?;
        Ok(Some(cfg))
    }

    /// The lidar's own view of its time synchronisation.
    pub fn time_sync(&mut self) -> anyhow::Result<TimeSync> {
        let items = self.query(&[Key::TimeSyncType, Key::LocalTimeNow, Key::LastSyncTime, Key::TimeOffset])?;
        let get = |key: Key| items.iter().find(|(k, _)| *k == key as u16).map(|(_, v)| v.as_slice());
        let u64_of = |key: Key| get(key).and_then(|v| v.try_into().ok()).map(u64::from_le_bytes);
        Ok(TimeSync {
            sync_type: get(Key::TimeSyncType).and_then(|v| v.first().copied()),
            local_time_ns: u64_of(Key::LocalTimeNow),
            last_sync_time_ns: u64_of(Key::LastSyncTime),
            offset_ns: u64_of(Key::TimeOffset).map(|v| v as i64),
        })
    }

    /// Sends a command and waits for its ack; returns the ack's body.
    fn request(&mut self, seq_num: u32, cmd_id: CommandID, packet: &[u8]) -> anyhow::Result<Vec<u8>> {
        self.cmd.send(packet)?;

        let deadline = Instant::now() + self.cfg.ack_timeout;
        let mut buf = [0u8; 1500];
        while Instant::now() < deadline {
            let len = match self.cmd.recv(&mut buf) {
                Ok(len) => len,
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => break,
                Err(e) => return Err(e).context("waiting for ack"),
            };
            let Ok(reply) = ControlCommandPacket::read(&mut Cursor::new(&buf[..len])) else {
                continue;
            };
            let h = &reply.header;
            if h.seq_num != seq_num || !matches!(h.cmd_type, CommandType::Ack) || std::mem::discriminant(&h.cmd_id) != std::mem::discriminant(&cmd_id) {
                continue;
            }
            return Ok(reply.data);
        }
        // Which local address the OS would use to reach the lidar: if it is on
        // another subnet, the lidar's link is down or has no address.
        let route = UdpSocket::bind("0.0.0.0:0")
            .and_then(|s| s.connect((self.cfg.lidar_ip, 9)).and(s.local_addr()))
            .map(|a| a.ip().to_string())
            .unwrap_or_else(|_| "none".into());
        bail!(
            "no ack from lidar at {}:{} within {:?} (packets to it leave from {route}). \
             Check it is powered and that a wired interface has an address on its subnet \
             (the lidar sends data to its configured host IP, 192.168.1.50 by default).",
            self.cfg.lidar_ip,
            self.cfg.lidar_cmd_port,
            self.cfg.ack_timeout
        )
    }
}

/// Time synchronisation as the lidar reports it (keys 0x800C, 0x8009,
/// 0x800A, 0x800B). For PTP, `last_sync_time_ns` is the master time in the
/// last Follow_Up the lidar used, and `offset_ns` its local minus master time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimeSync {
    /// 0 none, 1 PTP/gPTP, 2 GPS.
    pub sync_type: Option<u8>,
    pub local_time_ns: Option<u64>,
    pub last_sync_time_ns: Option<u64>,
    pub offset_ns: Option<i64>,
}

impl Drop for Device {
    fn drop(&mut self) {
        if self.sampling {
            if let Err(e) = self.stop() {
                eprintln!("livox: failed to stop lidar: {e:#}");
            }
        }
        self.running.store(false, Relaxed);
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
        if let Some(recorder) = &self.recorder {
            if let Err(e) = recorder.lock().unwrap().flush() {
                eprintln!("livox: failed to finish recording: {e}");
            }
        }
    }
}

fn bind_data_socket(addr: SocketAddrV4, recv_buffer_bytes: usize) -> anyhow::Result<UdpSocket> {
    let socket = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP))?;
    // The OS caps the size (kern.ipc.maxsockbuf on macOS, net.core.rmem_max on
    // Linux) and rejects or clamps larger requests, so back off until accepted.
    let mut size = recv_buffer_bytes;
    while size >= 64 << 10 && socket.set_recv_buffer_size(size).is_err() {
        size /= 2;
    }
    let actual = socket.recv_buffer_size()?;
    if actual < recv_buffer_bytes / 2 {
        eprintln!(
            "livox: receive buffer on port {} is {} KiB (asked for {} KiB); raise the OS limit to avoid drops",
            addr.port(),
            actual >> 10,
            recv_buffer_bytes >> 10
        );
    }
    socket.bind(&SocketAddr::V4(addr).into())?;
    let socket: UdpSocket = socket.into();
    // Bounds how long shutdown waits for a thread to notice `running`.
    socket.set_read_timeout(Some(Duration::from_millis(100)))?;
    Ok(socket)
}

/// Whether a stream's packets follow on, by their `udp_cnt` (each socket
/// carries one stream).
#[derive(Default)]
struct SeqTracker {
    /// The last packet's (frame_cnt, udp_cnt, host_ns).
    last: Option<(u8, u16, u64)>,
}

#[derive(Debug, PartialEq)]
enum Seq {
    Follows,
    /// Packets lost while the stream ran.
    Gap,
    /// The count skipped while the stream paused (see
    /// [`StreamStats::skips_across_pauses`]).
    SkipAcrossPause,
}

/// A pause between packets this long is the stream stopping and starting
/// again, not it running on: packets come every 0.5 ms (points) to 20 ms
/// (IMU at 50 Hz).
const PAUSE_NS: u64 = 100_000_000;

impl SeqTracker {
    fn next(&mut self, frame: u8, udp: u16, host_ns: u64) -> Seq {
        let seq = match self.last {
            None => Seq::Follows,
            // udp_cnt counts packets; it may also restart at 0 when a new frame starts.
            Some((f, u, _)) if udp == u.wrapping_add(1) || (frame != f && udp == 0) => Seq::Follows,
            Some((_, _, t)) if host_ns.saturating_sub(t) >= PAUSE_NS => Seq::SkipAcrossPause,
            Some(_) => Seq::Gap,
        };
        self.last = Some((frame, udp, host_ns));
        seq
    }
}

struct RecvContext {
    socket: UdpSocket,
    clock: RxClock,
    lidar_ip: Ipv4Addr,
    tx: Sink,
    running: Arc<AtomicBool>,
    stats: Arc<Stats>,
    recorder: Option<Recorder>,
    sink: SharedSink,
}

impl RecvContext {
    fn run(self) {
        let local = match self.socket.local_addr() {
            Ok(SocketAddr::V4(a)) => a,
            _ => SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, 0),
        };
        let mut recorder = self.recorder.clone();
        let mut buf = vec![0u8; 65536];
        let mut seq = SeqTracker::default();
        while self.running.load(Relaxed) {
            let (len, from, host_ns) = match rx_time::recv(&self.socket, &mut buf) {
                Ok(r) => r,
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => continue,
                Err(e) => {
                    eprintln!("livox: recv failed: {e}");
                    std::thread::sleep(Duration::from_millis(100));
                    continue;
                }
            };
            let SocketAddr::V4(from) = from else { continue };
            if *from.ip() != self.lidar_ip {
                continue;
            }
            let buf = &buf[..len];
            if let Some(r) = &recorder {
                let result = r.lock().unwrap().write(host_ns, from, local, buf);
                if let Err(e) = result {
                    eprintln!("livox: recording stopped: {e}");
                    recorder = None;
                }
            }
            // Read-locked while called: `set_record_sink` waits for it.
            if let Some(sink) = self.sink.read().unwrap().as_ref() {
                (sink.0)(host_ns, from, local, buf);
            }
            let packet = match data_packet::parse(buf) {
                Ok(p) => p,
                Err(_) => {
                    // Unknown until parsed, so charge the stream this socket carries.
                    self.stats.points.parse_errors.fetch_add(1, Relaxed);
                    continue;
                }
            };
            let header = packet.header();
            let stats = match packet {
                Packet::Points(_) => &self.stats.points,
                Packet::Imu { .. } => &self.stats.imu,
            };
            stats.packets.fetch_add(1, Relaxed);
            stats.points.fetch_add(header.dot_num as u64, Relaxed);
            match seq.next(header.frame_cnt, header.udp_cnt, host_ns) {
                Seq::Follows => {}
                Seq::Gap => {
                    stats.seq_gaps.fetch_add(1, Relaxed);
                }
                Seq::SkipAcrossPause => {
                    stats.skips_across_pauses.fetch_add(1, Relaxed);
                }
            }

            if !self.tx.send(packet, host_ns, self.clock) {
                stats.dropped.fetch_add(1, Relaxed);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_skip_across_a_pause_is_not_a_gap_but_a_lost_packet_is() {
        const MS: u64 = 1_000_000;
        let mut s = SeqTracker::default();
        // Sampling: packets every 0.5 ms, counting up and wrapping.
        assert_eq!(s.next(0, 65_534, 0), Seq::Follows);
        assert_eq!(s.next(0, 65_535, MS / 2), Seq::Follows);
        assert_eq!(s.next(0, 0, MS), Seq::Follows);
        // One lost while it runs.
        assert_eq!(s.next(0, 2, 2 * MS), Seq::Gap);
        // Stopped, then sampling again 14 s later, one count skipped (as a
        // Mid-360 does, measured): not a loss.
        assert_eq!(s.next(0, 4, 14_000 * MS), Seq::SkipAcrossPause);
        assert_eq!(s.next(0, 5, 14_000 * MS + MS / 2), Seq::Follows);
        // Following on after a pause is just following.
        assert_eq!(s.next(0, 6, 15_000 * MS), Seq::Follows);
        // A new frame starting at 0 follows.
        assert_eq!(s.next(1, 0, 15_000 * MS + MS / 2), Seq::Follows);
    }
}
