//! Starting and stopping the UDP receiver from the window.
//!
//! # One decoder, two front ends
//!
//! The window does not have its own parsing loop. It calls
//! [`mavscope::link::serve_with`] - the same function the terminal uses - and
//! passes an observer that forwards each session to the webview as an event. The
//! only difference between the two front ends is what they do with a session.
//!
//! # Why the receive loop is a task
//!
//! `serve_with` waits on a socket, so it must not run on the thread that owns
//! the window: a blocked webview thread is a frozen window. Tauri's async
//! runtime owns the task, and stopping is an abort of that task, after which the
//! socket is dropped and the port is free again.

use std::sync::Mutex;
use std::time::{Duration, Instant, SystemTime};

use mavscope::link::{self, LiveConfig};
use tauri::{AppHandle, Emitter, State};

use crate::view::SessionView;

/// Event carrying a fresh [`SessionView`]. The window subscribes to this name.
pub const TELEMETRY_EVENT: &str = "mavscope://telemetry";

/// Event sent when the receiver is no longer running.
pub const STOPPED_EVENT: &str = "mavscope://stopped";

/// Shortest gap between two telemetry events.
///
/// A 200 Hz stream would otherwise force 200 webview layouts a second. Twenty a
/// second is already faster than the eye can read, so the rest would be pure
/// wasted work on the UI thread. Throttling here, in the observer, keeps the
/// receive loop itself unaware of the window's frame rate.
const EMIT_PERIOD: Duration = Duration::from_millis(50);

/// The running receive task, if any.
///
/// Held in Tauri's managed state so both commands can reach it. The mutex is
/// only ever locked for the length of a `take()`, never across an `await`.
#[derive(Debug, Default)]
pub struct Receiver {
    task: Mutex<Option<tauri::async_runtime::JoinHandle<()>>>,
}

impl Receiver {
    /// Stop the running task, if there is one, and wait for it to finish.
    ///
    /// Aborting is asynchronous: it only takes effect at the task's next await
    /// point. Awaiting the handle afterwards is what guarantees the socket has
    /// been dropped, so a restart on the same port cannot fail with "address in
    /// use" simply because the old task had not been scheduled yet.
    async fn stop_running(&self) -> Result<(), String> {
        let task = self
            .task
            .lock()
            .map_err(|_| "receiver state is poisoned".to_string())?
            .take();

        if let Some(handle) = task {
            handle.abort();
            let _ = handle.await;
        }
        Ok(())
    }
}

/// Bind `port` and start pushing telemetry to the window.
///
/// Binding happens here rather than inside the spawned task so that "address
/// already in use" reaches the window immediately, as a failed command the user
/// can act on, instead of vanishing into a background task.
#[tauri::command]
pub async fn start(app: AppHandle, receiver: State<'_, Receiver>, port: u16) -> Result<(), String> {
    receiver.stop_running().await?;

    let socket = link::open_live(port)
        .await
        .map_err(|err| format!("cannot listen on udp://127.0.0.1:{port}: {err}"))?;

    // `quiet` because nobody is watching a console; errors still reach stderr.
    let config = LiveConfig {
        quiet: true,
        ..LiveConfig::default()
    };
    let task_app = app.clone();

    let handle = tauri::async_runtime::spawn(async move {
        let mut last_emit: Option<Instant> = None;
        let observer_app = task_app.clone();

        let outcome = link::serve_with(socket, config, move |session| {
            // The first update is emitted immediately so the window fills as
            // soon as the first datagram arrives; later ones are rate limited.
            let due = match last_emit {
                None => true,
                Some(at) => at.elapsed() >= EMIT_PERIOD,
            };
            if !due {
                return;
            }
            last_emit = Some(Instant::now());

            let view = SessionView::capture(session, SystemTime::now());
            if let Err(err) = observer_app.emit(TELEMETRY_EVENT, view) {
                // A failed emit means the window is gone. There is nothing to
                // retry, but silence would make a frozen dashboard look healthy,
                // so say it on stderr.
                eprintln!("mavscope: cannot push telemetry to the window: {err}");
            }
        })
        .await;

        if let Err(err) = outcome {
            eprintln!("mavscope: receive loop stopped: {err}");
        }
        let _ = task_app.emit(STOPPED_EVENT, ());
    });

    *receiver
        .task
        .lock()
        .map_err(|_| "receiver state is poisoned".to_string())? = Some(handle);
    Ok(())
}

/// Stop the receiver, if it is running, and tell the window.
#[tauri::command]
pub async fn stop(app: AppHandle, receiver: State<'_, Receiver>) -> Result<(), String> {
    receiver.stop_running().await?;
    let _ = app.emit(STOPPED_EVENT, ());
    Ok(())
}
