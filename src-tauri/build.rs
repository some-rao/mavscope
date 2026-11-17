//! Build script for the desktop shell.
//!
//! `tauri_build::build()` does three things at compile time: it embeds the
//! frontend assets listed in `tauri.conf.json`, generates the permission schema
//! for the window's capabilities, and attaches the Windows manifest and icon to
//! the executable. It must run before the crate (and only the crate) is built.

fn main() {
    tauri_build::build();
}
