//! Everything specific to the GNSS receiver and its serial protocol (spec p. 4-5; the
//! configuration messages are on p. 9).

pub mod config;
pub mod crc;
pub mod fix;
pub mod framer;
pub mod timeline;
