//! A newer KAT in the status bar, and `:update` to install it (the work: src/update.rs).

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{mpsc, Arc};
use std::time::Duration;

use super::App;
use crate::update::{self, Installed, Release, Version};

/// How long the check may take before it is given up.
const CHECK_TIMEOUT: Duration = Duration::from_secs(20);

/// Where KAT's update stands.
#[derive(Default)]
pub(crate) enum UpdateState {
    /// Not asked: `update_check = off`, or the check at start failed (which says nothing; a
    /// network may well be absent).
    #[default]
    Idle,
    /// Asking GitHub; `then_install` when `:update` asked.
    Checking { reply: mpsc::Receiver<anyhow::Result<Release>>, then_install: bool },
    /// The running KAT is the newest release, or newer.
    Newest,
    /// A newer KAT is out.
    Available(Release),
    /// `:update` downloads and installs it: bytes so far and the download's size (0: unknown).
    Installing { release: Release, got: Arc<AtomicU64>, size: Arc<AtomicU64>, reply: mpsc::Receiver<anyhow::Result<Installed>> },
    /// Installed: it starts with the next start of KAT.
    Installed(Installed),
}

impl App {
    /// At start (main.rs), unless config.ini's `update_check` is off: ask GitHub in the
    /// background whether a newer KAT is out.
    pub fn start_update_check(&mut self) {
        if self.storage.config.update_check {
            self.check_for_update(false);
        }
    }

    fn check_for_update(&mut self, then_install: bool) {
        let (tx, reply) = mpsc::channel();
        let spawned = std::thread::Builder::new().name("kat-update".into()).spawn(move || {
            let _ = tx.send(update::latest(CHECK_TIMEOUT));
        });
        match spawned {
            Ok(_) => self.update = UpdateState::Checking { reply, then_install },
            Err(e) if then_install => self.last_error = Some(format!("Could not check for an update: {e}")),
            Err(_) => {}
        }
    }

    /// `:update`: install the newest KAT (asking GitHub first when it has not been asked).
    pub(crate) fn update_command(&mut self, args: &[&str]) {
        if !args.is_empty() {
            self.last_error = Some("Usage: :update (installs the newest KAT from GitHub)".to_string());
            return;
        }
        // A build of the source tree, or a platform with no release build: said before GitHub
        // is asked, not after a download.
        if let Err(e) = update::updatable() {
            self.last_error = Some(format!("{e:#}"));
            return;
        }
        match &mut self.update {
            UpdateState::Checking { then_install, .. } => {
                *then_install = true;
                self.status_message = Some("Asking GitHub for the newest KAT…".to_string());
            }
            UpdateState::Installing { release, .. } => {
                self.status_message = Some(format!("Already updating to KAT {}", release.version));
            }
            UpdateState::Installed(installed) => {
                self.status_message = Some(format!("KAT {} is installed: quit and start KAT again to use it", installed.version));
            }
            UpdateState::Available(release) => {
                let release = release.clone();
                self.start_install(release);
            }
            UpdateState::Idle | UpdateState::Newest => {
                self.check_for_update(true);
                if matches!(self.update, UpdateState::Checking { .. }) {
                    self.status_message = Some("Asking GitHub for the newest KAT…".to_string());
                }
            }
        }
    }

    fn start_install(&mut self, release: Release) {
        let got = Arc::new(AtomicU64::new(0));
        let size = Arc::new(AtomicU64::new(0));
        let (tx, reply) = mpsc::channel();
        let (job, got_in, size_in) = (release.clone(), got.clone(), size.clone());
        let spawned = std::thread::Builder::new().name("kat-update".into()).spawn(move || {
            let result = update::install(&job, &mut |bytes, total| {
                got_in.store(bytes, Ordering::Relaxed);
                size_in.store(total, Ordering::Relaxed);
            });
            let _ = tx.send(result);
        });
        match spawned {
            Ok(_) => {
                self.status_message = Some(format!("Downloading KAT {}…", release.version));
                self.update = UpdateState::Installing { release, got, size, reply };
            }
            Err(e) => {
                self.last_error = Some(format!("The update to KAT {} failed: {e}", release.version));
                self.update = UpdateState::Available(release);
            }
        }
    }

    /// Each pass of the main loop: the check's answer, the install's.
    pub fn poll_update(&mut self) {
        match &self.update {
            UpdateState::Checking { reply, then_install } => {
                let then_install = *then_install;
                let answer = match reply.try_recv() {
                    Ok(answer) => answer,
                    Err(mpsc::TryRecvError::Empty) => return,
                    Err(mpsc::TryRecvError::Disconnected) => Err(anyhow::anyhow!("the check stopped")),
                };
                match answer {
                    Ok(release) if release.is_newer() => {
                        if then_install {
                            self.start_install(release);
                        } else {
                            tracing::info!("KAT {} is out (this is {})", release.version, Version::current());
                            // Said once in the bar, unless something else is being said; the
                            // bar's title keeps it.
                            if self.status_message.is_none() && self.last_error.is_none() {
                                self.status_message = Some(format!(
                                    "KAT {} is out (this is {}): :whatsnew to see it, :update to install",
                                    release.version,
                                    Version::current()
                                ));
                            }
                            self.update = UpdateState::Available(release);
                            // Show the changelog once, now, if the user is not busy; otherwise it
                            // waits for `:whatsnew` (the bar keeps the hint).
                            self.update_notes_auto_shown = false;
                            self.maybe_show_update_notes();
                        }
                    }
                    Ok(release) => {
                        if then_install {
                            self.status_message = Some(format!("KAT {} is the newest release", Version::current().max(release.version)));
                        }
                        self.update = UpdateState::Newest;
                    }
                    Err(e) => {
                        tracing::info!("Update check: {e:#}");
                        if then_install {
                            self.last_error = Some(format!("Could not check for an update: {e:#}"));
                        }
                        self.update = UpdateState::Idle;
                    }
                }
            }
            UpdateState::Installing { release, reply, .. } => {
                let answer = match reply.try_recv() {
                    Ok(answer) => answer,
                    Err(mpsc::TryRecvError::Empty) => return,
                    Err(mpsc::TryRecvError::Disconnected) => Err(anyhow::anyhow!("the download stopped")),
                };
                let release = release.clone();
                match answer {
                    Ok(installed) => {
                        tracing::info!("Installed KAT {} in {}", installed.version, installed.path.display());
                        self.status_message =
                            Some(format!("KAT {} is installed in {}: quit and start KAT again to use it", installed.version, installed.path.display()));
                        self.update = UpdateState::Installed(installed);
                    }
                    Err(e) => {
                        tracing::warn!("Update to KAT {}: {e:#}", release.version);
                        self.last_error = Some(format!("The update to KAT {} failed: {e:#}", release.version));
                        self.update = UpdateState::Available(release);
                    }
                }
            }
            _ => {}
        }
        // Open the "what's new" popup once, as soon as the user is back at a quiet screen (the
        // check may have landed while a menu or prompt was open).
        self.maybe_show_update_notes();
    }

    /// The newer release's notes (the changelog it was published with), for the "what's new"
    /// popup; None unless an update is available with notes.
    pub(crate) fn update_notes(&self) -> Option<&str> {
        match &self.update {
            UpdateState::Available(release) if !release.notes.is_empty() => Some(&release.notes),
            _ => None,
        }
    }

    /// The title of the "what's new" popup (the available version).
    pub(crate) fn update_notes_title(&self) -> String {
        match &self.update {
            UpdateState::Available(release) => format!("KAT {} is available — what's new", release.version),
            _ => "What's new".to_string(),
        }
    }

    /// Open the "what's new" popup automatically the first time an update is found, but only from
    /// a quiet Normal screen (never interrupting a menu, a prompt or typing).
    fn maybe_show_update_notes(&mut self) {
        if !self.update_notes_auto_shown
            && self.input_mode == crate::app::InputMode::Normal
            && self.update_notes().is_some()
        {
            self.update_notes_auto_shown = true;
            self.open_update_notes();
        }
    }

    /// `:whatsnew`: open the available update's changelog popup, or say there is none.
    pub(crate) fn show_update_notes(&mut self) {
        if self.update_notes().is_some() {
            self.open_update_notes();
        } else if matches!(self.update, UpdateState::Newest) {
            self.status_message = Some(format!("KAT {} is the newest release", Version::current()));
        } else {
            self.status_message = Some("No update available (or its notes have not loaded yet)".to_string());
        }
    }

    fn open_update_notes(&mut self) {
        self.update_notes_auto_shown = true;
        self.overlay_scroll = 0;
        self.input_mode = crate::app::InputMode::UpdateNotes;
    }

    /// The status bar title's word on it: a newer KAT, the download, the restart it waits for.
    pub fn update_notice(&self) -> Option<String> {
        match &self.update {
            UpdateState::Available(release) => Some(format!("KAT {} is out: :whatsnew · :update", release.version)),
            UpdateState::Installing { release, got, size, .. } => {
                let (got, size) = (got.load(Ordering::Relaxed), size.load(Ordering::Relaxed));
                Some(match got.checked_mul(100).and_then(|g| g.checked_div(size)) {
                    Some(percent) => format!("Updating to KAT {} {percent}%", release.version),
                    None => format!("Updating to KAT {}", release.version),
                })
            }
            UpdateState::Installed(installed) => Some(format!("KAT {} installed: restart KAT", installed.version)),
            _ => None,
        }
    }

    /// Downloading or installing (for the quit prompt).
    pub fn update_running(&self) -> Option<Version> {
        match &self.update {
            UpdateState::Installing { release, .. } => Some(release.version),
            _ => None,
        }
    }
}
