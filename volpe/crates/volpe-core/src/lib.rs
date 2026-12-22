//! Core data for the Fox scanner family.
//!
//! Device tables, serial-number rules, brightness levels, Sonix flash protocol,
//! calibration parsing, typed application settings, host system utilities
//! (logging, system information, single-instance guard), a scene object tree,
//! a command-pattern undo/redo stack and a live scanning session state machine.

pub mod brightness;
pub mod calib;
pub mod device;
pub mod i18n;
pub mod lan_transfer;
pub mod scene;
pub mod session;
pub mod settings;
pub mod sonix;
pub mod system;
pub mod turntable;
pub mod undo;
