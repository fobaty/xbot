//! Versioned recording of scans, odometry and health for offline SLAM.
//!
//! A run is one append-only file with one JSON object per line. The format is
//! chosen in N2 together with odometry: a map needs pose, so there is no point
//! recording scans alone. Shape and volume are documented in
//! `docs/navigation.md`; the encoder here is the only writer.
//!
//! Everything is I/O-free except [`Reader`] and [`Writer`], and both are thin
//! wrappers over `Write`/`BufRead`, so the codec can be tested without a run.

#![forbid(unsafe_code)]

mod record;
mod stream;

pub use record::{
    OdomInfo, Record, RecordError, ScanAttitude, ScanAttitudeSample, ScanInfo, FORMAT_VERSION,
};
pub use stream::{Reader, Writer};
