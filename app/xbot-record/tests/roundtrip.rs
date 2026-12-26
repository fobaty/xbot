//! End-to-end check of the file path: write a small run, read it back, then
//! simulate a crash tail.

use std::fs;
use std::io::BufWriter;
use std::path::PathBuf;

use xbot_record::{OdomInfo, Reader, Record, ScanAttitude, ScanInfo, Writer};

fn run_path(name: &str) -> PathBuf {
    let mut path = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
    path.push(name);
    path
}

fn full_scan(stamp_ms: u64) -> Record {
    // A 720-bin revolution with a plausible mix of returns and blind bins.
    let ranges: Vec<u16> = (0..720)
        .map(|bin| {
            if bin % 7 == 0 {
                0
            } else {
                400 + bin as u16 * 3
            }
        })
        .collect();
    let intensities: Vec<u8> = (0..720).map(|bin| (bin % 200) as u8).collect();
    Record::scan_with_attitude(
        stamp_ms,
        42,
        180,
        2160,
        ranges,
        intensities,
        Some(ScanAttitude {
            pitch_rad: 0.025,
            roll_rad: -0.04,
        }),
    )
}

fn small_run() -> Vec<Record> {
    vec![
        Record::meta(
            1_700_000_000_000,
            "xbot-mission 0.1.13".to_owned(),
            ScanInfo {
                bins: 720,
                min_range_mm: 30,
                max_range_mm: 8000,
                mirror: true,
                mount_yaw_deg: 0.0,
                mount_z_m: 0.375,
            },
            OdomInfo {
                wheel_radius_m: Some(0.0825),
                wheelbase_m: None,
                ticks_per_rev: None,
            },
        ),
        Record::odom(10, -120, 340, 1.25),
        full_scan(120),
        Record::health(1000, 0, 3, 1, 1800, 10, 0.97),
        Record::event(1001, "armed".to_owned()),
    ]
}

#[test]
fn a_run_survives_the_file_and_a_crash_tail() {
    let path = run_path("roundtrip.jsonl");
    let records = small_run();

    {
        let file = fs::File::create(&path).expect("create");
        let mut writer = Writer::new(BufWriter::new(file));
        for record in &records {
            writer.write(record).expect("write");
        }
        writer.flush().expect("flush");
    }

    let line_count = fs::read_to_string(&path)
        .expect("read text")
        .lines()
        .count();
    assert_eq!(line_count, records.len());

    let read_back = |path: &PathBuf| {
        let file = fs::File::open(path).expect("open");
        let mut reader = Reader::new(std::io::BufReader::new(file));
        let mut decoded = Vec::new();
        while let Some(record) = reader.next_record() {
            decoded.push(record.expect("record"));
        }
        decoded
    };

    assert_eq!(read_back(&path), records);

    // A crash in the middle of a write leaves a partial line behind.
    let mut text = fs::read_to_string(&path).expect("read text");
    text.push_str("{\"kind\":\"scan\",\"v\":1,\"stamp_ms\":130,\"ranges_mm\":[1,");
    fs::write(&path, text).expect("append tail");

    assert_eq!(read_back(&path), records);
    fs::remove_file(&path).expect("remove");
}

#[test]
fn a_full_revolution_line_stays_within_its_size_budget() {
    let line = full_scan(0).to_line().expect("encode");
    // 720 ranges and 720 intensities as decimal JSON. The budget documents the
    // ~57 kB/s a live 10 Hz recording costs; a format change that blows it must
    // be a deliberate decision, not a surprise on the SD card.
    assert!(line.len() < 8_000, "one scan line is {} bytes", line.len());
}
