//! Nav sensor gateway: turns raw GNSS and compass data into a navigation solution.
//!
//! This library is `no_std` and never allocates: all storage has a fixed size.

#![no_std]

#[cfg(test)]
extern crate std;

pub mod gnss;
