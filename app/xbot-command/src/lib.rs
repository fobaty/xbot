//! Command-post operations over the robot mission service.
//!
//! Mapping and navigation run on the command post. The robot streams raw scans
//! and odometry through the authenticated observation feed and executes gated
//! wheel-speed proposals; it keeps balancing and zeroes motion if the host
//! disappears. No algorithm in this crate holds control authority.

#![forbid(unsafe_code)]

pub mod client;
pub mod feed;

pub use client::{ClientConfig, ClientError, HttpsClient, SetpointOutcome};
pub use feed::{FeedTimeline, MapSession, NavSession};
