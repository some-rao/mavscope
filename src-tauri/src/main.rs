//! Binary entry point for the desktop app.
//!
//! Kept to four lines on purpose: everything testable lives in the library, and
//! everything about the window lives in `tauri.conf.json` and `../ui`.
//!
//! In a release build `windows_subsystem = "windows"` prevents a console window
//! from appearing behind the dashboard. In a debug build the console stays, so
//! the `eprintln!` messages from the receive loop are visible while developing.

#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

fn main() {
    if let Err(err) = mavscope_app::run() {
        eprintln!("mavscope: cannot start the window: {err}");
        std::process::exit(1);
    }
}
