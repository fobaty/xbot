//! Live STL-27L transport for the mission service.
//!
//! The LiDAR is perception only: this task owns the USB serial port, keeps the
//! motor spinning and publishes the newest revolution into shared state. It
//! never touches the mission link, so a missing or failing sensor cannot disarm
//! the robot or stall the control loop.
//!
//! The sensor fills about 92 % of the 921 600 baud line, so the read loop must
//! never wait for anything else. Parsing and revolution assembly run inline on
//! each chunk; the shared state is written once per chunk, not per frame.
//! Failure policy, angle convention and the wire format live in `docs/lidar.md`.

use std::io;
use std::sync::Arc;
use std::time::{Duration, Instant};

use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};
use tokio::sync::Notify;
use tokio::time::MissedTickBehavior;
use tokio_serial::{DataBits, FlowControl, Parity, SerialPortBuilderExt, StopBits};
use xbot_lidar::{Frame, FrameParser, ScanBuilder, ScanConfig};
use xbot_nav_core::scan_period_s;

use crate::state::{MissionState, LIDAR_BAUD};

/// One read is about 87 frames; the port delivers data faster than a smaller
/// buffer would justify waking the task.
const READ_BUFFER: usize = 4096;
/// Frames collected from one read, before they are folded into the builder.
const FRAME_CAPACITY: usize = READ_BUFFER / xbot_lidar::FRAME_LEN + 1;
/// Legacy rotation-on byte from the vendor adapter protocol. The assembled
/// CP2102-only adapter does not wire this byte to the LiDAR PWM input.
const ROTATION_START: &[u8] = b"1";
/// Legacy rotation-off byte sent on shutdown; inert on the CP2102 adapter.
const ROTATION_STOP: &[u8] = b"0";
/// Re-assert the legacy rotation byte on the schedule the vendor protocol
/// expects; the assembled adapter does not act on it.
const ROTATION_REASSERT: Duration = Duration::from_secs(5);
const REOPEN_MIN: Duration = Duration::from_millis(500);
const REOPEN_MAX: Duration = Duration::from_secs(4);
const RATE_WINDOW: Duration = Duration::from_secs(1);
/// How often an open session checks that the sensor is still producing valid
/// frames. A port opened during boot can stay open while the stream is at the
/// wrong framing or absent; without this watchdog it would never recover.
const WATCHDOG_PERIOD: Duration = Duration::from_millis(500);
/// No valid frame for this long means the open port is not usable and must be
/// reopened. It stays above the 5 s legacy rotation reassert so a quiet port
/// still gets its scheduled command before the session is recycled.
const NO_FRAMES_TIMEOUT: Duration = Duration::from_secs(6);

/// Why a session ended. `Shutdown` is deliberate and must not be retried.
#[derive(Clone, Debug, PartialEq, Eq)]
enum SessionEnd {
    Shutdown,
    Lost(String),
}

/// Keeps the port open for the life of the service. Every failure is a retry
/// with backoff; none of them stops the process or the mission link.
pub async fn run(
    state: Arc<MissionState>,
    device: String,
    scan_config: ScanConfig,
    shutdown: Arc<Notify>,
) {
    drive(state, &device, scan_config, shutdown, || {
        open(&device).map_err(|error| format!("cannot open {device}: {error}"))
    })
    .await;
}

/// The retry loop, with the port supplied by the caller so a test can replug a
/// duplex pipe instead of a USB adapter. `open` is called once per attempt and
/// returns a fresh, already-open port, or the reason the attempt failed.
async fn drive<S, F>(
    state: Arc<MissionState>,
    device: &str,
    scan_config: ScanConfig,
    shutdown: Arc<Notify>,
    mut open: F,
) where
    S: AsyncRead + AsyncWrite + Unpin,
    F: FnMut() -> Result<S, String>,
{
    // The parser and builder outlive one open port: their counters must keep
    // growing across reopens, and a partial revolution is dropped explicitly
    // when a session dies.
    let mut parser = FrameParser::new();
    let mut builder = match ScanBuilder::new(scan_config) {
        Ok(builder) => builder,
        Err(error) => {
            state
                .lidar_error(format!("scan config refused: {error:?}"))
                .await;
            return;
        }
    };
    let mut delay = REOPEN_MIN;
    loop {
        match open() {
            Ok(stream) => {
                state.lidar_opened(Instant::now(), device).await;
                match session(stream, state.clone(), &mut parser, &mut builder, &shutdown).await {
                    SessionEnd::Shutdown => return,
                    SessionEnd::Lost(reason) => {
                        parser.reset_stream();
                        builder.reset_revolution();
                        state.lidar_lost(Instant::now(), &reason).await;
                    }
                }
                delay = REOPEN_MIN;
            }
            Err(error) => {
                // The retry loop repeats this message; only the page and the
                // last-error field need it, not one event per attempt.
                state.lidar_error(error).await;
            }
        }
        tokio::select! {
            _ = shutdown.notified() => return,
            _ = tokio::time::sleep(delay) => {}
        }
        delay = (delay * 2).min(REOPEN_MAX);
    }
}

fn open(device: &str) -> tokio_serial::Result<tokio_serial::SerialStream> {
    tokio_serial::new(device, LIDAR_BAUD)
        .data_bits(DataBits::Eight)
        .parity(Parity::None)
        .stop_bits(StopBits::One)
        .flow_control(FlowControl::None)
        .open_native_async()
}

/// One open port: start the motor, drain the stream into scans, answer the
/// shutdown signal.
async fn session<S>(
    stream: S,
    state: Arc<MissionState>,
    parser: &mut FrameParser,
    builder: &mut ScanBuilder,
    shutdown: &Notify,
) -> SessionEnd
where
    S: AsyncRead + AsyncWrite + Unpin,
{
    let (mut reader, mut writer) = tokio::io::split(stream);
    if let Err(error) = write_command(&mut writer, ROTATION_START).await {
        return SessionEnd::Lost(format!("rotation start: {error}"));
    }

    let mut buffer = [0u8; READ_BUFFER];
    let mut frames: Vec<Frame> = Vec::with_capacity(FRAME_CAPACITY);
    let mut ticker = tokio::time::interval_at(
        tokio::time::Instant::now() + ROTATION_REASSERT,
        ROTATION_REASSERT,
    );
    ticker.set_missed_tick_behavior(MissedTickBehavior::Delay);
    let mut watchdog = tokio::time::interval(WATCHDOG_PERIOD);
    watchdog.set_missed_tick_behavior(MissedTickBehavior::Delay);
    let mut last_valid = tokio::time::Instant::now();
    let mut rate_at = Instant::now();
    let mut rate_frames = 0u64;
    let mut frames_per_second = 0u32;
    let mut coverage = 0.0f32;
    let mut last_scan_stamp = None;

    loop {
        tokio::select! {
            _ = shutdown.notified() => {
                let _ = write_command(&mut writer, ROTATION_STOP).await;
                return SessionEnd::Shutdown;
            }
            _ = ticker.tick() => {
                if let Err(error) = write_command(&mut writer, ROTATION_START).await {
                    return SessionEnd::Lost(format!("rotation reassert: {error}"));
                }
            }
            _ = watchdog.tick() => {
                if last_valid.elapsed() >= NO_FRAMES_TIMEOUT {
                    return SessionEnd::Lost(format!(
                        "no valid frames for {} ms",
                        NO_FRAMES_TIMEOUT.as_millis()
                    ));
                }
            }
            result = reader.read(&mut buffer) => {
                let count = match result {
                    Ok(0) => return SessionEnd::Lost("port closed".to_owned()),
                    Ok(count) => count,
                    Err(error) => return SessionEnd::Lost(format!("read: {error}")),
                };
                frames.clear();
                parser.feed(&buffer[..count], &mut frames);
                if !frames.is_empty() {
                    last_valid = tokio::time::Instant::now();
                }
                let now = Instant::now();
                let now_ms = state.uptime_ms(now);
                let mut scan = None;
                let mut scan_attitude = None;
                let mut scan_attitude_timeline = Vec::new();
                for frame in &frames {
                    if let Some(completed) = builder.push(frame, now_ms) {
                        // Capture condition once per revolution so the saved
                        // scan and the live mapper use the same tilt over the
                        // actual revolution window.
                        let period_s = scan_period_s(last_scan_stamp, completed.stamp_ms);
                        last_scan_stamp = Some(completed.stamp_ms);
                        let (attitude, attitude_timeline) =
                            state.capture_attitude_window(now, period_s).await;
                        // Every revolution reaches the file, not just the last
                        // one in this chunk: a read spans more than one turn.
                        state.record_scan_timed(&completed, attitude, &attitude_timeline);
                        coverage = completed.coverage();
                        scan = Some(completed);
                        scan_attitude = attitude;
                        scan_attitude_timeline = attitude_timeline;
                    }
                }
                let elapsed = now.saturating_duration_since(rate_at);
                if elapsed >= RATE_WINDOW {
                    let parser_stats = parser.stats();
                    frames_per_second = ((parser_stats.frames - rate_frames) as f64
                        / elapsed.as_secs_f64())
                    .round() as u32;
                    rate_at = now;
                    rate_frames = parser_stats.frames;
                    state.record_health(
                        now,
                        parser_stats,
                        builder.stats(),
                        frames_per_second,
                        coverage,
                    );
                }
                state
                    .lidar_update(
                        now,
                        parser.stats(),
                        builder.stats(),
                        frames_per_second,
                        scan,
                        scan_attitude,
                        scan_attitude_timeline,
                    )
                    .await;
            }
        }
    }
}

async fn write_command<W>(writer: &mut W, command: &[u8]) -> io::Result<()>
where
    W: AsyncWrite + Unpin,
{
    writer.write_all(command).await?;
    writer.flush().await
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::LidarConfig;
    use crate::state::LIDAR_SCAN_STALE_MS;
    use xbot_lidar::crc::crc8;
    use xbot_lidar::{ParserStats, Scan, ScanStats};
    use xbot_lidar::{FRAME_LEN, HEADER, POINTS_PER_FRAME, VERSION_LEN};

    fn state() -> Arc<MissionState> {
        MissionState::new(crate::state::ServiceOptions {
            logging: crate::config::LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            ..crate::state::ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        })
    }

    /// Encodes one frame exactly as the vendor layout defines it, so the test
    /// exercises the real parser without a committed capture.
    fn encode(start_deg: f32, span_deg: f32, timestamp_ms: u16) -> [u8; FRAME_LEN] {
        let mut bytes = [0u8; FRAME_LEN];
        bytes[0] = HEADER;
        bytes[1] = VERSION_LEN;
        bytes[2..4].copy_from_slice(&3600u16.to_le_bytes());
        bytes[4..6].copy_from_slice(&((start_deg * 100.0).round() as u16).to_le_bytes());
        for index in 0..POINTS_PER_FRAME {
            let offset = 6 + index * 3;
            bytes[offset..offset + 2].copy_from_slice(&2000u16.to_le_bytes());
        }
        bytes[42..44]
            .copy_from_slice(&(((start_deg + span_deg) * 100.0).round() as u16).to_le_bytes());
        bytes[44..46].copy_from_slice(&timestamp_ms.to_le_bytes());
        bytes[46] = crc8(&bytes[..FRAME_LEN - 1]);
        bytes
    }

    fn config() -> ScanConfig {
        ScanConfig {
            bins: 720,
            min_range_mm: 30,
            max_range_mm: 8000,
            mirror: true,
            mount_yaw_deg: 0.0,
        }
    }

    /// One full revolution: 180 frames at 2 degrees plus the closing frame that
    /// crosses zero and closes the turn.
    fn revolution_bytes() -> Vec<u8> {
        let mut stream = Vec::new();
        for index in 0..180 {
            stream.extend_from_slice(&encode(index as f32 * 2.0, 2.0, index as u16));
        }
        stream.extend_from_slice(&encode(0.0, 2.0, 0));
        stream
    }

    /// The driver task is separate from the test, and a reopen costs the
    /// backoff delay, so waiting is the only honest way to read its effect.
    async fn wait_revolutions(state: &Arc<MissionState>, revolutions: u64) -> bool {
        for _ in 0..300 {
            if state.snapshot(Instant::now()).await.lidar.revolutions >= revolutions {
                return true;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        false
    }

    #[tokio::test]
    async fn a_rewritten_stream_yields_a_scan_and_keeps_the_motor_running() {
        let state = state();
        state.lidar_opened(Instant::now(), "/dev/test").await;
        let (port, feed) = tokio::io::duplex(256 * 1024);
        let shutdown = Arc::new(Notify::new());
        let task_state = state.clone();
        let task_shutdown = shutdown.clone();
        let task = tokio::spawn(async move {
            let mut parser = FrameParser::new();
            let mut builder = ScanBuilder::new(config()).expect("test config");
            session(port, task_state, &mut parser, &mut builder, &task_shutdown).await
        });

        let (mut commands, mut inbound) = tokio::io::split(feed);
        inbound.write_all(&revolution_bytes()).await.unwrap();
        inbound.flush().await.unwrap();

        // Give the reader a chance to fold the stream in.
        for _ in 0..100 {
            if state.snapshot(Instant::now()).await.lidar.revolutions > 0 {
                break;
            }
            tokio::task::yield_now().await;
        }

        let snapshot = state.snapshot(Instant::now()).await;
        assert!(snapshot.lidar.open);
        assert!(snapshot.lidar.reconnects >= 1);
        assert_eq!(snapshot.lidar.revolutions, 1);
        assert_eq!(snapshot.lidar.bins, 720);
        assert!((snapshot.lidar.coverage - 1.0).abs() < f32::EPSILON);
        assert!(!snapshot.lidar.stale);
        assert!(snapshot.lidar.frames >= 181);
        assert_eq!(snapshot.lidar.crc_errors, 0);
        assert!(snapshot.lidar.scan_age_ms.is_some());

        let mut command = [0u8; 8];
        let count = commands.read(&mut command).await.unwrap();
        assert_eq!(&command[..count], b"1");

        shutdown.notify_one();
        assert_eq!(task.await.unwrap(), SessionEnd::Shutdown);
        let count = commands.read(&mut command).await.unwrap();
        assert_eq!(&command[..count], b"0");
    }

    #[tokio::test]
    async fn a_closed_port_ends_the_session_with_a_reason() {
        let state = state();
        let (port, feed) = tokio::io::duplex(1024);
        let shutdown = Arc::new(Notify::new());
        let task = tokio::spawn(async move {
            let mut parser = FrameParser::new();
            let mut builder = ScanBuilder::new(config()).expect("test config");
            session(port, state, &mut parser, &mut builder, &shutdown).await
        });
        drop(feed);
        // Whichever direction notices first, the session must end as lost and
        // never look like a deliberate shutdown.
        let end = task.await.unwrap();
        assert!(matches!(end, SessionEnd::Lost(_)), "{end:?}");
    }

    #[tokio::test]
    async fn crc_errors_are_counted_without_losing_the_stream() {
        let state = state();
        let (port, feed) = tokio::io::duplex(4096);
        let shutdown = Arc::new(Notify::new());
        let task_state = state.clone();
        let task_shutdown = shutdown.clone();
        let task = tokio::spawn(async move {
            let mut parser = FrameParser::new();
            let mut builder = ScanBuilder::new(config()).expect("test config");
            session(port, task_state, &mut parser, &mut builder, &task_shutdown).await
        });

        let (mut _commands, mut inbound) = tokio::io::split(feed);
        let mut bad = encode(0.0, 2.0, 0);
        bad[FRAME_LEN - 1] ^= 0xFF;
        let mut stream = bad.to_vec();
        stream.extend_from_slice(&encode(2.0, 2.0, 1));
        inbound.write_all(&stream).await.unwrap();
        inbound.flush().await.unwrap();

        for _ in 0..100 {
            if state.snapshot(Instant::now()).await.lidar.frames >= 1 {
                break;
            }
            tokio::task::yield_now().await;
        }
        let snapshot = state.snapshot(Instant::now()).await;
        assert_eq!(snapshot.lidar.crc_errors, 1);
        assert_eq!(snapshot.lidar.frames, 1);
        shutdown.notify_one();
        let _ = task.await;
    }

    #[tokio::test]
    async fn a_lost_port_is_reopened_without_losing_the_counters() {
        let state = state();
        let shutdown = Arc::new(Notify::new());
        let (first, first_feed) = tokio::io::duplex(64 * 1024);
        let (second, mut second_feed) = tokio::io::duplex(64 * 1024);
        let mut ports = vec![first, second].into_iter();
        let task_state = state.clone();
        let task_shutdown = shutdown.clone();
        let task = tokio::spawn(async move {
            drive(
                task_state,
                "/dev/test",
                config(),
                task_shutdown,
                move || ports.next().ok_or_else(|| "no more ports".to_owned()),
            )
            .await
        });

        let mut first_feed = first_feed;
        first_feed.write_all(&revolution_bytes()).await.unwrap();
        first_feed.flush().await.unwrap();
        assert!(
            wait_revolutions(&state, 1).await,
            "the first port produced no scan"
        );

        // Unplug: a reader that sees zero bytes is how a replugged adapter
        // looks to the driver, and it must not be mistaken for a shutdown.
        drop(first_feed);
        second_feed.write_all(&revolution_bytes()).await.unwrap();
        second_feed.flush().await.unwrap();
        assert!(
            wait_revolutions(&state, 2).await,
            "the reopened port produced no scan"
        );

        // The motor command is re-sent on the new port, not only on the first.
        let mut command = [0u8; 4];
        let count = second_feed.read(&mut command).await.unwrap();
        assert_eq!(&command[..count], b"1");

        let snapshot = state.snapshot(Instant::now()).await;
        assert!(snapshot.lidar.open);
        assert_eq!(snapshot.lidar.reconnects, 2);
        assert_eq!(snapshot.lidar.revolutions, 2);
        assert_eq!(snapshot.lidar.crc_errors, 0);
        assert!(snapshot.lidar.frames >= 362, "{:?}", snapshot.lidar.frames);
        assert_eq!(snapshot.lidar.last_error, None);

        shutdown.notify_one();
        assert_eq!(task.await.unwrap(), ());
    }

    #[tokio::test]
    async fn a_partial_revolution_before_the_unplug_is_dropped() {
        let state = state();
        let shutdown = Arc::new(Notify::new());
        let (first, first_feed) = tokio::io::duplex(64 * 1024);
        let (second, mut second_feed) = tokio::io::duplex(64 * 1024);
        let mut ports = vec![first, second].into_iter();
        let task_state = state.clone();
        let task_shutdown = shutdown.clone();
        let task = tokio::spawn(async move {
            drive(
                task_state,
                "/dev/test",
                config(),
                task_shutdown,
                move || ports.next().ok_or_else(|| "no more ports".to_owned()),
            )
            .await
        });

        // Half a turn, then the cable comes out.
        let mut first_feed = first_feed;
        for index in 0..90 {
            first_feed
                .write_all(&encode(index as f32 * 2.0, 2.0, index as u16))
                .await
                .unwrap();
        }
        first_feed.flush().await.unwrap();
        tokio::time::sleep(Duration::from_millis(50)).await;
        drop(first_feed);

        second_feed.write_all(&revolution_bytes()).await.unwrap();
        second_feed.flush().await.unwrap();
        assert!(
            wait_revolutions(&state, 1).await,
            "the reopened port produced no scan"
        );

        // 180 frames of 12 points, the closing frame already belongs to the next
        // revolution: the half turn from before the unplug is not in this scan.
        // A merged revolution would carry 1080 + 2160 points.
        let snapshot = state.snapshot(Instant::now()).await;
        assert_eq!(snapshot.lidar.revolutions, 1);
        assert_eq!(snapshot.lidar.points, 180 * 12);

        shutdown.notify_one();
        assert_eq!(task.await.unwrap(), ());
    }

    #[tokio::test(start_paused = true)]
    async fn a_missing_device_is_retried_with_a_growing_backoff() {
        let state = state();
        let shutdown = Arc::new(Notify::new());
        let attempts = Arc::new(std::sync::Mutex::new(Vec::new()));
        let task_state = state.clone();
        let task_shutdown = shutdown.clone();
        let task_attempts = attempts.clone();
        let task = tokio::spawn(async move {
            drive::<tokio::io::DuplexStream, _>(
                task_state,
                "/dev/test",
                config(),
                task_shutdown,
                move || {
                    task_attempts
                        .lock()
                        .expect("attempt log")
                        .push(tokio::time::Instant::now());
                    Err("cannot open /dev/test: no such file".to_owned())
                },
            )
            .await
        });

        // The paused clock jumps to the next timer whenever every task sleeps,
        // so five seconds of retries cost no wall time.
        tokio::time::sleep(Duration::from_secs(5)).await;

        let attempts = attempts.lock().expect("attempt log").clone();
        assert!(attempts.len() >= 4, "{attempts:?}");
        let gap = |index: usize| attempts[index + 1] - attempts[index];
        assert_eq!(gap(0), REOPEN_MIN);
        assert_eq!(gap(1), REOPEN_MIN * 2);
        assert_eq!(gap(2), REOPEN_MIN * 4);

        shutdown.notify_one();
        tokio::time::timeout(Duration::from_secs(1), task)
            .await
            .expect("the retry loop must answer the shutdown")
            .expect("join");
    }

    #[tokio::test]
    async fn shutdown_is_answered_while_the_device_cannot_be_opened() {
        let state = state();
        let shutdown = Arc::new(Notify::new());
        let task_state = state.clone();
        let task_shutdown = shutdown.clone();
        let task = tokio::spawn(async move {
            drive::<tokio::io::DuplexStream, _>(
                task_state,
                "/dev/test",
                config(),
                task_shutdown,
                || Err("cannot open /dev/test: no such file".to_owned()),
            )
            .await
        });

        // The first attempt runs before the loop waits, so the reason is
        // published before the shutdown arrives.
        tokio::time::sleep(Duration::from_millis(20)).await;
        shutdown.notify_one();
        tokio::time::timeout(Duration::from_secs(1), task)
            .await
            .expect("a missing device must not hold the shutdown")
            .expect("join");

        let snapshot = state.snapshot(Instant::now()).await;
        assert!(!snapshot.lidar.open);
        assert_eq!(
            snapshot.lidar.last_error.as_deref(),
            Some("cannot open /dev/test: no such file")
        );
        assert_eq!(snapshot.lidar.reconnects, 0);
    }

    #[tokio::test(start_paused = true)]
    async fn a_port_without_valid_frames_is_reopened() {
        let state = state();
        let shutdown = Arc::new(Notify::new());
        let (first, first_feed) = tokio::io::duplex(64 * 1024);
        let (second, second_feed) = tokio::io::duplex(64 * 1024);
        let mut ports = vec![first, second].into_iter();
        let task_state = state.clone();
        let task_shutdown = shutdown.clone();
        let task = tokio::spawn(async move {
            drive(
                task_state,
                "/dev/test",
                config(),
                task_shutdown,
                move || ports.next().ok_or_else(|| "no more ports".to_owned()),
            )
            .await
        });

        // The first port opens but only delivers bytes that never form a valid
        // frame, as happens when the adapter is opened at the wrong moment.
        let mut first_feed = first_feed;
        first_feed.write_all(b"not a lidar stream").await.unwrap();
        first_feed.flush().await.unwrap();
        // The replacement port is already streaming when it gets opened.
        let mut second_feed = second_feed;
        second_feed.write_all(&revolution_bytes()).await.unwrap();
        second_feed.flush().await.unwrap();

        tokio::time::sleep(NO_FRAMES_TIMEOUT + REOPEN_MIN + Duration::from_secs(1)).await;
        assert!(
            wait_revolutions(&state, 1).await,
            "the reopened port produced no scan"
        );

        let snapshot = state.snapshot(Instant::now()).await;
        assert!(snapshot.lidar.open);
        assert_eq!(snapshot.lidar.reconnects, 2);
        assert_eq!(snapshot.lidar.revolutions, 1);
        assert_eq!(snapshot.lidar.last_error, None);

        shutdown.notify_one();
        assert_eq!(task.await.unwrap(), ());
    }

    #[tokio::test(start_paused = true)]
    async fn the_rotation_command_is_reasserted_while_the_motor_is_quiet() {
        let state = state();
        state.lidar_opened(Instant::now(), "/dev/test").await;
        let (port, feed) = tokio::io::duplex(64 * 1024);
        let shutdown = Arc::new(Notify::new());
        let task_state = state.clone();
        let task_shutdown = shutdown.clone();
        let task = tokio::spawn(async move {
            let mut parser = FrameParser::new();
            let mut builder = ScanBuilder::new(config()).expect("test config");
            session(port, task_state, &mut parser, &mut builder, &task_shutdown).await
        });

        let (mut commands, _inbound) = tokio::io::split(feed);
        let mut command = [0u8; 4];
        let count = commands.read(&mut command).await.unwrap();
        assert_eq!(&command[..count], b"1");

        // The legacy rotation byte must come back on its own while the port
        // stays open.
        tokio::time::advance(ROTATION_REASSERT).await;
        let count = tokio::time::timeout(Duration::from_secs(1), commands.read(&mut command))
            .await
            .expect("the rotation command was not re-sent")
            .unwrap();
        assert_eq!(&command[..count], b"1");

        shutdown.notify_one();
        assert_eq!(task.await.unwrap(), SessionEnd::Shutdown);
    }

    #[tokio::test]
    async fn an_old_revolution_is_reported_stale() {
        let state = state();
        let now = Instant::now();
        let scan = Scan {
            ranges_mm: vec![1000; 720],
            intensities: vec![0; 720],
            stamp_ms: 0,
            lidar_timestamp_ms: 0,
            frames: 180,
            points: 2160,
        };
        state.lidar_opened(now, "/dev/test").await;
        state
            .lidar_update(
                now,
                ParserStats::default(),
                ScanStats::default(),
                1800,
                Some(scan),
                None,
                Vec::new(),
            )
            .await;

        let fresh = state
            .snapshot(now + Duration::from_millis(LIDAR_SCAN_STALE_MS / 2))
            .await;
        assert!(!fresh.lidar.stale);

        let old = state
            .snapshot(now + Duration::from_millis(LIDAR_SCAN_STALE_MS + 1))
            .await;
        assert!(old.lidar.stale);
        assert_eq!(old.lidar.frames_per_second, 0);
        assert_eq!(old.lidar.scan_age_ms, Some(LIDAR_SCAN_STALE_MS + 1));
    }

    #[tokio::test]
    async fn a_disabled_driver_reports_no_scan() {
        let state = MissionState::new(crate::state::ServiceOptions {
            lidar: LidarConfig {
                enabled: false,
                ..Default::default()
            },
            logging: crate::config::LoggingConfig {
                enabled: false,
                ..Default::default()
            },
            ..crate::state::ServiceOptions::new(
                "test-password".to_owned(),
                "test".to_owned(),
                "/dev/null".to_owned(),
            )
        });
        let snapshot = state.snapshot(Instant::now()).await;
        assert!(!snapshot.lidar.enabled);
        assert!(snapshot.lidar.stale);
        assert_eq!(snapshot.lidar.scan_age_ms, None);
    }
}
