//! Core library for the `hestiad` daemon.
#![cfg_attr(test, allow(clippy::field_reassign_with_default))]

//!
//! Domain evaluation is pure and deterministic. Network and SQLite adapters are
//! kept at the edges so tests never need a live Home Assistant or MQTT broker.

pub mod clock;
pub mod config;
pub mod domain;
pub mod ha;
pub mod influx;
pub mod notify;
pub mod runtime;
pub mod store;
