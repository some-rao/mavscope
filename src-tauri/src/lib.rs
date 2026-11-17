//! MavScope desktop shell.
//!
//! A Tauri 2.0 window around the `mavscope` library. The library still does all
//! of the protocol work; this crate adds three things and nothing else:
//!
//! * [`view`] - the serialisable shape the window consumes.
//! * [`control`] - the two commands that start and stop the receiver task.
//! * the window itself, described in `tauri.conf.json` and drawn by `../ui`.
//!
//! # Why the library is a path dependency
//!
//! So there is exactly one decoder. A second copy of the parsing code inside the
//! UI crate would be the classic ground-station bug: the terminal and the
//! dashboard disagreeing about what the aircraft just said.

pub mod control;
pub mod view;

use control::Receiver;

/// Build the window and run until it is closed.
///
/// Returns the failure instead of panicking: a missing WebView2 runtime or an
/// unusable display is an environment problem, and the caller should be able to
/// print it and exit non-zero.
pub fn run() -> Result<(), tauri::Error> {
    tauri::Builder::default()
        .manage(Receiver::default())
        .invoke_handler(tauri::generate_handler![control::start, control::stop])
        .run(tauri::generate_context!())
}
