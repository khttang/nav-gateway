//! Nav sensor gateway: turns raw GNSS and compass data into a navigation solution.
//!
//! "Spec p. N" in comments is the page number printed at the bottom of the spec's pages.
//!
//! This library is `no_std` and never allocates. Large storage is lent to it by the caller.
//! That is how it meets the rule that it must never crash, hang, or let its memory grow
//! without bound, whatever input it receives (spec p. 3).

#![no_std]

#[cfg(test)]
extern crate std;

pub mod compass;
pub mod error;
pub mod fusion;
pub mod gateway;
pub mod gnss;
pub mod ring;
pub mod uplink;
