//! Binary entry point for the desktop app.
//!
//! Kept to four lines on purpose: everything testable lives in the library, and
//! everything about the window lives in `tauri.conf.json` and `../ui`.
//!
//! On Windows the executable is a GUI-subsystem binary in **every** build.
//! `windows_subsystem = "windows"` is what stops the operating system from
//! creating a console window behind the dashboard. It used to be limited to
//! release builds so debug runs could show `eprintln!` output; that is no longer
//! useful now that the window is verified through its DOM, and an extra black
//! terminal next to the app is confusing. Diagnostics belong in the dashboard.

#![cfg_attr(windows, windows_subsystem = "windows")]

fn main() {
    if let Err(err) = mavscope_app::run() {
        eprintln!("mavscope: cannot start the window: {err}");
        std::process::exit(1);
    }
}
