//! Line-oriented writer and reader.
//!
//! The container is deliberately dumb: one record per line and nothing else, so
//! a recording can be inspected with ordinary text tools and a crash costs at
//! most the line that was being written. The reader treats that torn tail as
//! end of file, but a malformed *complete* line is an error: silently skipping
//! it would hide a corrupt file behind a shorter run.

use std::io::{self, BufRead, Write};

use crate::record::{Record, RecordError};

/// Appends records to a writer.
pub struct Writer<W: Write> {
    inner: W,
}

impl<W: Write> Writer<W> {
    pub fn new(inner: W) -> Self {
        Self { inner }
    }

    /// Writes one record and its newline. Errors are returned, not swallowed:
    /// a full card must be visible to the caller that owns the run.
    pub fn write(&mut self, record: &Record) -> io::Result<()> {
        let line = record
            .to_line()
            .map_err(|error| io::Error::new(io::ErrorKind::InvalidData, error))?;
        self.inner.write_all(line.as_bytes())?;
        self.inner.write_all(b"\n")
    }

    pub fn flush(&mut self) -> io::Result<()> {
        self.inner.flush()
    }

    pub fn into_inner(self) -> W {
        self.inner
    }
}

/// Reads records back, tolerating a torn last line.
pub struct Reader<R: BufRead> {
    inner: R,
    finished: bool,
}

impl<R: BufRead> Reader<R> {
    pub fn new(inner: R) -> Self {
        Self {
            inner,
            finished: false,
        }
    }

    /// Next record, or `None` at end of file and after a torn tail.
    pub fn next_record(&mut self) -> Option<io::Result<Record>> {
        while !self.finished {
            let mut buffer = Vec::new();
            match self.inner.read_until(b'\n', &mut buffer) {
                Ok(0) => {
                    self.finished = true;
                    return None;
                }
                Ok(_) => {}
                Err(error) => {
                    self.finished = true;
                    return Some(Err(error));
                }
            }

            let terminated = buffer.last() == Some(&b'\n');
            if terminated {
                buffer.pop();
            }
            if buffer.last() == Some(&b'\r') {
                buffer.pop();
            }
            if buffer.is_empty() {
                if terminated {
                    continue;
                }
                self.finished = true;
                return None;
            }

            let line = match std::str::from_utf8(&buffer) {
                Ok(line) => line,
                Err(_) => {
                    return Some(Err(invalid("record is not UTF-8".to_owned())));
                }
            };

            if !terminated {
                // A crash leaves a partial last line. Keep it when it happens to
                // be complete and drop it otherwise; either way the run ends
                // here instead of reporting an error nobody can act on.
                self.finished = true;
                return Record::from_line(line).ok().map(Ok);
            }

            return Some(
                Record::from_line(line).map_err(|error: RecordError| invalid(error.to_string())),
            );
        }
        None
    }
}

fn invalid(message: String) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(record: &Record) -> String {
        let mut text = record.to_line().expect("encode");
        text.push('\n');
        text
    }

    fn odom(stamp_ms: u64) -> Record {
        Record::odom(stamp_ms, 0, 0, 0.0)
    }

    fn read_all(text: &str) -> Result<Vec<Record>, io::Error> {
        let mut reader = Reader::new(text.as_bytes());
        let mut records = Vec::new();
        while let Some(record) = reader.next_record() {
            records.push(record?);
        }
        Ok(records)
    }

    #[test]
    fn records_come_back_in_order() {
        let text = line(&odom(1)) + &line(&odom(2)) + &line(&odom(3));
        let records = read_all(&text).expect("read");

        assert_eq!(records.len(), 3);
        assert_eq!(records[1].stamp_ms(), 2);
    }

    #[test]
    fn a_torn_last_line_is_dropped() {
        let text = line(&odom(1)) + "{\"kind\":\"odom\",\"v\":1,\"stamp";
        let records = read_all(&text).expect("read");

        assert_eq!(records, vec![odom(1)]);
    }

    #[test]
    fn an_unterminated_complete_record_is_kept() {
        let text = line(&odom(1)) + odom(2).to_line().expect("encode").as_str();
        let records = read_all(&text).expect("read");

        assert_eq!(records, vec![odom(1), odom(2)]);
    }

    #[test]
    fn a_malformed_complete_line_is_an_error() {
        let text = line(&odom(1)) + "{}\n" + &line(&odom(2));
        let error = read_all(&text).expect_err("broken line");

        assert_eq!(error.kind(), io::ErrorKind::InvalidData);
    }

    #[test]
    fn blank_lines_are_ignored() {
        let text = "\n\n".to_owned() + &line(&odom(1)) + "\r\n";
        let records = read_all(&text).expect("read");

        assert_eq!(records, vec![odom(1)]);
    }

    #[test]
    fn a_non_utf8_line_is_an_error() {
        let mut text = line(&odom(1)).into_bytes();
        text.extend_from_slice(&[0xff, 0xfe, b'\n']);
        let mut reader = Reader::new(text.as_slice());
        assert!(reader.next_record().expect("first").is_ok());
        let error = reader.next_record().expect("second").expect_err("bad line");
        assert_eq!(error.kind(), io::ErrorKind::InvalidData);
    }

    #[test]
    fn the_writer_emits_one_newline_per_record() {
        let mut bytes = Vec::new();
        let mut writer = Writer::new(&mut bytes);
        writer.write(&odom(1)).expect("write");
        writer.write(&odom(2)).expect("write");
        writer.flush().expect("flush");

        let text = String::from_utf8(bytes).expect("utf-8");
        assert_eq!(text.lines().count(), 2);
        assert!(text.ends_with('\n'));
    }
}
