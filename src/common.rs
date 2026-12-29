// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2025 Au-Zone Technologies. All Rights Reserved.

use clap::ValueEnum;
use edgefirst_schemas::builtin_interfaces::Time;
use std::{fmt, str::FromStr, time::Duration};
use zenoh::{
    Session,
    time::{NTP64, Timestamp, TimestampId},
};

#[cfg(target_os = "linux")]
use log::warn;

#[derive(Copy, Clone, Debug, PartialEq, ValueEnum)]
pub enum TimestampMode {
    Internal,
    SyncPulse,
    Ptp1588,
}

impl fmt::Display for TimestampMode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            TimestampMode::Internal => write!(f, "TIME_FROM_INTERNAL_OSC"),
            TimestampMode::SyncPulse => write!(f, "TIME_FROM_SYNC_PULSE_IN"),
            TimestampMode::Ptp1588 => write!(f, "TIME_FROM_PTP_1588"),
        }
    }
}

impl FromStr for TimestampMode {
    type Err = String;

    fn from_str(value: &str) -> Result<Self, Self::Err> {
        match value {
            "TIME_FROM_INTERNAL_OSC" => Ok(TimestampMode::Internal),
            "TIME_FROM_SYNC_PULSE_IN" => Ok(TimestampMode::SyncPulse),
            "TIME_FROM_PTP_1588" => Ok(TimestampMode::Ptp1588),
            _ => Err(format!("Invalid timestamp mode: {}", value)),
        }
    }
}

#[cfg(target_os = "linux")]
pub fn set_process_priority() {
    let mut param = libc::sched_param { sched_priority: 10 };
    let pid = unsafe { libc::pthread_self() };
    let err = unsafe {
        libc::pthread_setschedparam(pid, libc::SCHED_FIFO, &mut param as *mut libc::sched_param)
    };
    if err != 0 {
        let err = std::io::Error::last_os_error();
        warn!("unable to set udp_read real-time fifo scheduler: {}", err);
    }
}

#[cfg(not(target_os = "linux"))]
pub fn set_process_priority() {}

/// Returns the Zenoh timestamp source ID of the session.
pub fn timestamp_id(session: &Session) -> TimestampId {
    *session.new_timestamp().get_id()
}

/// Builds the Zenoh sample timestamp for a message stamp so the sample
/// timestamp and `header.stamp` denote the same instant. NTP64 quantizes the
/// fraction to 2^-32 s (about 0.23 ns), so the round trip is exact only to
/// within a nanosecond.
pub fn zenoh_timestamp(id: TimestampId, stamp: &Time) -> Timestamp {
    let time = Duration::new(stamp.sec.max(0) as u64, stamp.nanosec);
    Timestamp::new(NTP64::from(time), id)
}

/// Scans handled between two reports of a [`ScanCounter`].
const SCAN_REPORT_INTERVAL: u64 = 100;

/// Counts the scans published on one topic since the service started.
pub struct ScanCounter {
    topic: String,
    published: u64,
    failed: u64,
}

impl ScanCounter {
    /// Creates a counter for `topic` with both totals at zero.
    pub fn new(topic: &str) -> Self {
        Self {
            topic: topic.to_string(),
            published: 0,
            failed: 0,
        }
    }

    /// Counts one scan, as published or as failed. Logs the totals and
    /// returns true after every 100th scan.
    pub fn record(&mut self, published: bool) -> bool {
        if published {
            self.published += 1;
        } else {
            self.failed += 1;
        }
        let report = (self.published + self.failed).is_multiple_of(SCAN_REPORT_INTERVAL);
        if report {
            tracing::info!("scans {self}");
        }
        report
    }
}

impl fmt::Display for ScanCounter {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{}: published={} failed={}",
            self.topic, self.published, self.failed
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn round_trip(stamp: Time) -> Duration {
        zenoh_timestamp(TimestampId::rand(), &stamp)
            .get_time()
            .to_duration()
    }

    #[test]
    fn zenoh_timestamp_matches_stamp() {
        for nanosec in [0, 1, 123_456_789, 500_000_000, 999_999_999] {
            let stamp = Time {
                sec: 1_790_000_000,
                nanosec,
            };
            let expected = Duration::new(stamp.sec as u64, stamp.nanosec);
            let diff = round_trip(stamp).abs_diff(expected);
            assert!(diff <= Duration::from_nanos(1), "{nanosec}: {diff:?}");
        }
    }

    #[test]
    fn zenoh_timestamp_clamps_negative_seconds() {
        let stamp = Time {
            sec: -5,
            nanosec: 7,
        };
        assert!(round_trip(stamp) <= Duration::from_nanos(8));
    }

    #[test]
    fn scan_counter_reports_totals_every_100_scans() {
        let mut scans = ScanCounter::new("lidar/points");
        for i in 1..=250u64 {
            assert_eq!(scans.record(i != 7), i == 100 || i == 200, "scan {i}");
        }
        assert_eq!(scans.to_string(), "lidar/points: published=249 failed=1");
    }
}
