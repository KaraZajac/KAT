//! KAT's updates from its GitHub releases. (KAT-GUI's `update.rs` is the same with its own names: what is fixed in one
//! belongs in the other.)
//!
//! At start KAT asks GitHub which release is the newest (unless `update_check = off` in
//! config.ini), and when it is newer than the running KAT the status bar says so. `:update` (or
//! `kat --update`) then downloads this platform's archive, checks it against the SHA-256 the
//! release gives for it, unpacks the binary (on Windows also the DLLs next to it), checks that it
//! starts here (`--version`) and puts it in place of the running one. The running KAT goes on as
//! it is; the new version starts with the next start of KAT.
//!
//! Only GitHub is contacted (api.github.com for the release, or github.com where that does not
//! answer; github.com for its files and the host GitHub sends a download to), over HTTPS with Mozilla's root certificates; nothing is sent
//! but KAT's version, in the User-Agent.

use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::Arc;
use std::time::{Duration, Instant};

use anyhow::{anyhow, bail, Context, Result};
use serde::Deserialize;
use sha2::{Digest, Sha256};

/// Where KAT's releases are, for a download by hand.
pub const RELEASES_PAGE: &str = "https://github.com/KaraZajac/KAT/releases/latest";
/// The newest release, as GitHub's API gives it (never a draft or a pre-release).
const LATEST_RELEASE: &str = "https://api.github.com/repos/KaraZajac/KAT/releases/latest";
/// A release's page: `<this><tag>`. The website sends whoever asks for [RELEASES_PAGE] to the newest one's.
const RELEASE_PAGE: &str = "https://github.com/KaraZajac/KAT/releases/tag/";
/// A release's files: `<this><tag>/<file>`.
const DOWNLOADS: &str = "https://github.com/KaraZajac/KAT/releases/download/";
/// The most an archive, or a file in it, may be (a release's archives are about 10 MB).
const MAX_FILE: u64 = 256 << 20;
/// How long the new binary's `--version` may take.
const VERSION_RUN_LIMIT: Duration = Duration::from_secs(30);

/// A release's version: major, minor, patch.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Version(pub u32, pub u32, pub u32);

impl Version {
    /// `1.43.0` or `v1.43.0`; what follows a `-` or `+` (`1.44.0-dev`) is left out.
    pub fn parse(text: &str) -> Option<Self> {
        let core = text.strip_prefix('v').unwrap_or(text).split(['-', '+']).next()?;
        let mut parts = core.split('.').map(|p| {
            if p.is_empty() || !p.bytes().all(|b| b.is_ascii_digit()) {
                None
            } else {
                p.parse::<u32>().ok()
            }
        });
        let version = Version(parts.next()??, parts.next()??, parts.next()??);
        parts.next().is_none().then_some(version)
    }

    /// The running KAT's.
    pub fn current() -> Self {
        Self::parse(env!("CARGO_PKG_VERSION")).expect("the package version is major.minor.patch")
    }
}

impl std::fmt::Display for Version {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}.{}.{}", self.0, self.1, self.2)
    }
}

/// This build's platform as the release files name it (`kat-v1.43.0-x86_64-linux.tar.gz`); None
/// where there is no release build (a KAT built there is updated from its source).
pub fn platform() -> Option<&'static str> {
    platform_of(std::env::consts::ARCH, std::env::consts::OS)
}

fn platform_of(arch: &str, os: &str) -> Option<&'static str> {
    match (arch, os) {
        ("x86_64", "linux") => Some("x86_64-linux"),
        ("aarch64", "linux") => Some("aarch64-linux"),
        ("aarch64", "macos") => Some("aarch64-macos"),
        ("x86_64", "windows") => Some("x86_64-windows"),
        _ => None,
    }
}

/// A release's archive for a platform: a .zip for Windows, a .tar.gz for the others.
fn archive_name(version: Version, platform: &str) -> String {
    let extension = if platform.ends_with("-windows") { "zip" } else { "tar.gz" };
    format!("kat-v{version}-{platform}.{extension}")
}

/// The newest release, and its archive for this platform.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Release {
    pub version: Version,
    /// This platform's archive; None when the release has none (yet: its builds are uploaded
    /// a few minutes after it is published).
    archive: Option<Archive>,
    /// The release notes GitHub holds for it (the changelog KAT published with the release), for
    /// the "what's new" popup; empty when the release has none.
    pub notes: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct Archive {
    name: String,
    /// GitHub's own SHA-256 of the file (the API's `digest`), when it gives one.
    digest: Option<[u8; 32]>,
    /// The release has the `<archive>.sha256` file KAT's release workflow publishes with it.
    checksum_file: bool,
}

impl Release {
    /// Newer than the running KAT.
    pub fn is_newer(&self) -> bool {
        self.version > Version::current()
    }
}

/// Ask GitHub for the newest release: its API, and where that gives no answer its website. Each may take `timeout`.
pub fn latest(timeout: Duration) -> Result<Release> {
    // The API answers 60 requests an hour from one address, which an office, a mobile carrier or a build machine shares
    // among many. The website has no such limit.
    from_api(timeout).or_else(|refused| from_website(timeout).map_err(|_| refused))
}

fn from_api(timeout: Duration) -> Result<Release> {
    let mut response = agent(Some(timeout))
        .get(LATEST_RELEASE)
        .header("Accept", "application/vnd.github+json")
        .header("X-GitHub-Api-Version", "2022-11-28")
        .call()
        .map_err(http_error)?;
    let json = response.body_mut().with_config().limit(1 << 20).read_to_string().map_err(http_error)?;
    parse_release(&json, platform())
}

/// The newest release as GitHub's website names it: the page it sends [RELEASES_PAGE] to. It has no notes to give but that
/// page's address.
fn from_website(timeout: Duration) -> Result<Release> {
    let agent = agent(Some(timeout));
    let response = agent.get(RELEASES_PAGE).config().max_redirects(0).build().call().map_err(http_error)?;
    let page = response.headers().get("location").and_then(|to| to.to_str().ok()).unwrap_or_default();
    let version = version_of_page(page).ok_or_else(|| anyhow!("GitHub's website names no release"))?;
    let archive = match platform().map(|platform| archive_name(version, platform)) {
        // Its checksum file is there once the archive is.
        Some(name) => match agent.get(&format!("{DOWNLOADS}v{version}/{name}.sha256")).call() {
            Ok(_) => Some(Archive { name, digest: None, checksum_file: true }),
            Err(ureq::Error::StatusCode(404)) => None,
            Err(e) => return Err(http_error(e)),
        },
        None => None,
    };
    Ok(Release { version, archive, notes: format!("What is new: {page}") })
}

/// The version of a release's page, which must be this repository's: the version goes into the download's address.
fn version_of_page(page: &str) -> Option<Version> {
    let tag = page.strip_prefix(RELEASE_PAGE)?;
    Version::parse(tag).filter(|v| tag == format!("v{v}"))
}

/// GitHub's description of a release (`/releases/latest`).
fn parse_release(json: &str, platform: Option<&str>) -> Result<Release> {
    #[derive(Deserialize)]
    struct Json {
        tag_name: String,
        #[serde(default)]
        draft: bool,
        #[serde(default)]
        prerelease: bool,
        #[serde(default)]
        assets: Vec<Asset>,
        #[serde(default)]
        body: String,
    }
    #[derive(Deserialize)]
    struct Asset {
        name: String,
        #[serde(default)]
        digest: Option<String>,
    }

    let json: Json = serde_json::from_str(json).context("GitHub's answer is not a release")?;
    // `v1.43.0` exactly: the tag goes into the download's address.
    let version = Version::parse(&json.tag_name)
        .filter(|v| json.tag_name == format!("v{v}"))
        .ok_or_else(|| anyhow!("the newest release's tag {:?} is not a version", json.tag_name))?;
    if json.draft || json.prerelease {
        bail!("the newest release, v{version}, is a draft or a pre-release");
    }
    let archive = platform.and_then(|platform| {
        let name = archive_name(version, platform);
        let asset = json.assets.iter().find(|a| a.name == name)?;
        let digest = asset.digest.as_deref().and_then(|d| d.strip_prefix("sha256:")).and_then(parse_sha256);
        let checksum_file = json.assets.iter().any(|a| a.name == format!("{name}.sha256"));
        Some(Archive { name, digest, checksum_file })
    });
    Ok(Release { version, archive, notes: clean_notes(&json.body) })
}

/// The release notes for the popup: GitHub's CRLF line endings normalised, and KAT's trailing
/// "Generated with Claude Code" attribution dropped (it is not news to the reader).
fn clean_notes(body: &str) -> String {
    let body = body.replace("\r\n", "\n");
    let body = body.split("\n🤖").next().unwrap_or(&body);
    body.trim().to_string()
}

/// A SHA-256 in hex (64 digits).
fn parse_sha256(text: &str) -> Option<[u8; 32]> {
    let text = text.trim();
    if text.len() != 64 || !text.bytes().all(|b| b.is_ascii_hexdigit()) {
        return None;
    }
    let mut sum = [0u8; 32];
    for (i, byte) in sum.iter_mut().enumerate() {
        *byte = u8::from_str_radix(&text[2 * i..2 * i + 2], 16).ok()?;
    }
    Some(sum)
}

/// The SHA-256 a `.sha256` file gives for `name`: sha256sum's `<hex>  <name>` (`*<name>` in
/// binary mode), or the hex alone.
fn checksum_in_file(text: &str, name: &str) -> Option<[u8; 32]> {
    text.lines().find_map(|line| {
        let mut words = line.split_whitespace();
        let sum = parse_sha256(words.next()?)?;
        match words.next().map(|w| w.trim_start_matches('*')) {
            None => Some(sum),
            Some(file) if file == name => Some(sum),
            Some(_) => None,
        }
    })
}

/// HTTPS only, rustls over ring with Mozilla's root certificates, a User-Agent with KAT's
/// version (GitHub's API asks for one) and nothing else about the user. `timeout`: the whole
/// request; a download has none, but gives up when nothing arrives for 30 s.
fn agent(timeout: Option<Duration>) -> ureq::Agent {
    use ureq::tls::{RootCerts, TlsConfig, TlsProvider};
    // ring builds on every platform KAT is released for with no more than a C compiler (aws-lc,
    // rustls' other provider, needs more on Windows' MSYS2 build). rustls 0.23.48 deprecates it
    // for its lack of post-quantum key exchange, which protects secrets for decades to come: a
    // public release, checked against its SHA-256, is none.
    #[allow(deprecated)]
    let crypto = Arc::new(rustls::crypto::ring::default_provider());
    let tls = TlsConfig::builder()
        .provider(TlsProvider::Rustls)
        .root_certs(RootCerts::WebPki)
        .unversioned_rustls_crypto_provider(crypto)
        .build();
    ureq::Agent::config_builder()
        .tls_config(tls)
        .https_only(true)
        .user_agent(format!("KAT/{}", env!("CARGO_PKG_VERSION")))
        .timeout_global(timeout)
        .timeout_connect(Some(Duration::from_secs(15)))
        .timeout_per_read(Some(Duration::from_secs(30)))
        .build()
        .new_agent()
}

/// A failed request in words.
fn http_error(e: ureq::Error) -> anyhow::Error {
    match e {
        // GitHub's API answers 60 requests an hour from one address without an account.
        ureq::Error::StatusCode(403 | 429) => anyhow!("GitHub refused: too many requests from this network for now, try again later"),
        ureq::Error::StatusCode(404) => anyhow!("GitHub has no such file (HTTP 404)"),
        ureq::Error::StatusCode(code) => anyhow!("GitHub answered HTTP {code}"),
        ureq::Error::Timeout(_) => anyhow!("GitHub did not answer in time"),
        ureq::Error::HostNotFound | ureq::Error::ConnectionFailed => anyhow!("cannot reach GitHub (no network?)"),
        ureq::Error::BodyExceedsLimit(_) => anyhow!("GitHub sent more than a release can be"),
        e => anyhow!("cannot reach GitHub: {e}"),
    }
}

/// What [install] did.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Installed {
    pub version: Version,
    /// The binary it replaced.
    pub path: PathBuf,
}

/// Whether this KAT can be updated (before GitHub is asked): the file it runs from, or why not
/// (a build of the source tree, a platform with no release build).
pub fn updatable() -> Result<PathBuf> {
    release_platform()?;
    running_binary()
}

fn release_platform() -> Result<&'static str> {
    platform().ok_or_else(|| {
        anyhow!("there is no KAT release for {} on {}: update KAT from its source", std::env::consts::ARCH, std::env::consts::OS)
    })
}

/// Download `release` for this platform, check it, and put its binary in place of the running
/// KAT's. `progress` gets the bytes downloaded so far and the archive's size (0 if not known).
pub fn install(release: &Release, progress: &mut dyn FnMut(u64, u64)) -> Result<Installed> {
    let exe = updatable()?;
    install_to(release, &exe, progress)
}

/// [install], replacing `exe` (the running KAT's file, or a test's).
fn install_to(release: &Release, exe: &Path, progress: &mut dyn FnMut(u64, u64)) -> Result<Installed> {
    let platform = release_platform()?;
    let archive = release
        .archive
        .as_ref()
        .ok_or_else(|| anyhow!("KAT {} has no download for {platform} yet; see {RELEASES_PAGE}", release.version))?;
    let url = |file: &str| format!("{DOWNLOADS}v{}/{file}", release.version);
    let agent = agent(None);

    // Every SHA-256 the release gives for the archive must match, and it must give one: GitHub's
    // own (the API's digest) and the .sha256 file published with it.
    let mut sums: Vec<[u8; 32]> = archive.digest.into_iter().collect();
    if archive.checksum_file {
        let file = format!("{}.sha256", archive.name);
        let text = agent
            .get(&url(&file))
            .call()
            .and_then(|mut r| r.body_mut().with_config().limit(4096).read_to_string())
            .map_err(http_error)?;
        sums.push(checksum_in_file(&text, &archive.name).ok_or_else(|| anyhow!("{file} gives no SHA-256 for {}", archive.name))?);
    }
    if sums.is_empty() {
        bail!("the release gives no SHA-256 for {}, so it is not installed; download it from {RELEASES_PAGE}", archive.name);
    }

    let bytes = download(&agent, &url(&archive.name), progress)?;
    let sum: [u8; 32] = Sha256::digest(&bytes).into();
    if sums.iter().any(|s| *s != sum) {
        bail!("{} does not match its SHA-256, so it is not installed", archive.name);
    }
    let files = unpack(&bytes, &archive.name)?;
    put_in_place(exe, &files, release.version)?;
    Ok(Installed { version: release.version, path: exe.to_path_buf() })
}

fn download(agent: &ureq::Agent, url: &str, progress: &mut dyn FnMut(u64, u64)) -> Result<Vec<u8>> {
    let mut response = agent.get(url).call().map_err(http_error)?;
    let size = response.body().content_length().unwrap_or(0);
    if size > MAX_FILE {
        bail!("the download is {size} bytes, more than a release can be");
    }
    let mut reader = response.body_mut().with_config().limit(MAX_FILE).reader();
    let mut bytes = Vec::with_capacity(size as usize);
    let mut buffer = vec![0u8; 64 * 1024];
    loop {
        let n = reader.read(&mut buffer).context("the download stopped")?;
        if n == 0 {
            break;
        }
        bytes.extend_from_slice(&buffer[..n]);
        progress(bytes.len() as u64, size);
    }
    if size > 0 && bytes.len() as u64 != size {
        bail!("the download stopped after {} of {size} bytes", bytes.len());
    }
    Ok(bytes)
}

/// A file of the release an update writes: its name, and what it holds.
#[derive(Debug)]
struct Unpacked {
    name: String,
    bytes: Vec<u8>,
}

/// The binary of a release archive (`kat`, or `kat.exe` and the DLLs beside it in a .zip),
/// by its file name alone: the folders in the archive never become paths.
fn unpack(archive: &[u8], name: &str) -> Result<Vec<Unpacked>> {
    let windows = name.ends_with(".zip");
    let mut files = Vec::new();
    if windows {
        let mut zip = zip::ZipArchive::new(std::io::Cursor::new(archive)).context("the download is not a .zip archive")?;
        for i in 0..zip.len() {
            let mut entry = zip.by_index(i).context("the .zip archive is damaged")?;
            if !entry.is_file() {
                continue;
            }
            let path = entry.name().context("the .zip archive is damaged")?.into_owned();
            let file = path.rsplit(['/', '\\']).next().unwrap_or_default().to_string();
            if writes(&file, true) {
                files.push(Unpacked { bytes: read_limited(&mut entry)?, name: file });
            }
        }
    } else {
        let mut tar = tar::Archive::new(flate2::read::GzDecoder::new(archive));
        for entry in tar.entries().context("the download is not a .tar.gz archive")? {
            let mut entry = entry.context("the .tar.gz archive is damaged")?;
            if entry.header().entry_type() != tar::EntryType::Regular {
                continue;
            }
            let file = entry.path()?.file_name().map(|f| f.to_string_lossy().into_owned()).unwrap_or_default();
            if writes(&file, false) {
                files.push(Unpacked { bytes: read_limited(&mut entry)?, name: file });
            }
        }
    }
    let binary = if windows { "kat.exe" } else { "kat" };
    match files.iter().filter(|f| f.name == binary).count() {
        1 => Ok(files),
        0 => bail!("{name} holds no {binary}"),
        _ => bail!("{name} holds {binary} more than once"),
    }
}

/// The files of a release an update writes: the binary, and on Windows the DLLs it loads (the
/// README, licences and changelog stay as they are). Plain names only.
fn writes(file: &str, windows: bool) -> bool {
    let plain = !file.is_empty() && !file.starts_with('.') && file.bytes().all(|b| b.is_ascii_alphanumeric() || b"._+-".contains(&b));
    plain && if windows { file == "kat.exe" || file.to_ascii_lowercase().ends_with(".dll") } else { file == "kat" }
}

fn read_limited(reader: &mut impl Read) -> Result<Vec<u8>> {
    let mut bytes = Vec::new();
    reader.take(MAX_FILE + 1).read_to_end(&mut bytes).context("the archive is damaged")?;
    if bytes.len() as u64 > MAX_FILE {
        bail!("a file in the archive is larger than a release's can be");
    }
    Ok(bytes)
}

/// The running KAT's file (symlinks followed), which an update replaces; an error for Cargo's
/// build of a source tree, which `git pull` and `cargo build` update.
fn running_binary() -> Result<PathBuf> {
    let exe = std::env::current_exe().context("cannot find the running KAT's file")?;
    // Windows' canonical form is `\\?\C:\…`: a symlink there is rare, the path is shown.
    #[cfg(not(windows))]
    let exe = exe.canonicalize().unwrap_or(exe);
    if built_from_source(&exe) {
        bail!("this KAT was built from source ({}): update it with git pull and cargo build --release", exe.display());
    }
    Ok(exe)
}

/// `…/target/release/kat` (or debug, or under a target triple) below a folder with a Cargo.toml.
fn built_from_source(exe: &Path) -> bool {
    exe.ancestors()
        .skip(1)
        .any(|dir| dir.file_name().is_some_and(|n| n == "target") && dir.parent().is_some_and(|p| p.join("Cargo.toml").is_file()))
}

/// The new file's name while it is written, next to the one it replaces.
fn staging_name(file: &str) -> String {
    format!(".{file}.update-{}", std::process::id())
}

/// Put the new files in place of `exe` (and the DLLs beside it), after making sure the new binary
/// starts and is `version`. Every file is first written next to the one it replaces, so each
/// swap is a rename on the same disk.
fn put_in_place(exe: &Path, files: &[Unpacked], version: Version) -> Result<()> {
    let dir = exe.parent().filter(|d| !d.as_os_str().is_empty()).unwrap_or(Path::new("."));
    let mut staged: Vec<(PathBuf, PathBuf)> = Vec::new();
    let result = (|| -> Result<()> {
        for file in files {
            let binary = file.name == "kat" || file.name == "kat.exe";
            let target = if binary { exe.to_path_buf() } else { dir.join(&file.name) };
            let temp = dir.join(staging_name(&file.name));
            write_new(&temp, &file.bytes, binary.then_some(exe)).map_err(|e| cannot_write(dir, e))?;
            // The binary first: on Unix it is checked before anything is replaced.
            if binary {
                staged.insert(0, (temp, target));
            } else {
                staged.push((temp, target));
            }
        }
        if cfg!(windows) {
            swap_aside(&staged, exe, version)
        } else {
            // A running binary's file can be replaced on Unix (the process keeps the old one).
            let (temp, target) = &staged[0];
            check_starts(temp, version)?;
            std::fs::rename(temp, target).map_err(|e| cannot_write(dir, e))
        }
    })();
    for (temp, _) in &staged {
        let _ = std::fs::remove_file(temp);
    }
    result
}

/// Windows: a running .exe (and a DLL it loaded) cannot be overwritten, but can be renamed. Each
/// file in use moves aside to `<name>.old` (deleted at the next start, [remove_old_files]), the
/// new one takes its name, and the new binary is run; if it does not start, everything goes back.
fn swap_aside(staged: &[(PathBuf, PathBuf)], exe: &Path, version: Version) -> Result<()> {
    let mut done: Vec<(&Path, Option<PathBuf>)> = Vec::new();
    let result = (|| -> Result<()> {
        for (temp, target) in staged {
            let aside = if target.exists() {
                let aside = old_name(target);
                rename_patiently(target, &aside).with_context(|| format!("cannot move {} aside", target.display()))?;
                Some(aside)
            } else {
                None
            };
            done.push((target, aside));
            rename_patiently(temp, target).with_context(|| format!("cannot write {}", target.display()))?;
        }
        check_starts(exe, version)
    })();
    if result.is_err() {
        for (target, aside) in done.into_iter().rev() {
            let _ = std::fs::remove_file(target);
            if let Some(aside) = aside {
                let _ = rename_patiently(&aside, target);
            }
        }
    }
    result
}

/// A rename, tried again for a second when it is refused: on Windows a virus scanner holds a file
/// it was just written for a moment.
fn rename_patiently(from: &Path, to: &Path) -> std::io::Result<()> {
    let mut tries = 0;
    loop {
        match std::fs::rename(from, to) {
            Err(e) if e.kind() == std::io::ErrorKind::PermissionDenied && tries < 5 => {
                tries += 1;
                std::thread::sleep(Duration::from_millis(200));
            }
            other => return other,
        }
    }
}

/// `<file>.old`, or `<file>.old.<n>` while an older one is still in use.
fn old_name(file: &Path) -> PathBuf {
    let mut name = file.as_os_str().to_owned();
    name.push(".old");
    let first = PathBuf::from(&name);
    if !first.exists() || std::fs::remove_file(&first).is_ok() {
        return first;
    }
    (1..)
        .map(|n| {
            let mut other = name.clone();
            other.push(format!(".{n}"));
            PathBuf::from(other)
        })
        .find(|p| !p.exists() || std::fs::remove_file(p).is_ok())
        .expect("a free name")
}

/// Write a new file (replacing a leftover of an update that was cut short), executable like
/// `like` when one is given, and on the disk before it is used.
fn write_new(path: &Path, bytes: &[u8], like: Option<&Path>) -> std::io::Result<()> {
    let _ = std::fs::remove_file(path);
    let mut file = std::fs::OpenOptions::new().write(true).create_new(true).open(path)?;
    file.write_all(bytes)?;
    #[cfg(unix)]
    if let Some(like) = like {
        use std::os::unix::fs::PermissionsExt;
        let mode = std::fs::metadata(like).map(|m| m.permissions().mode() & 0o777).unwrap_or(0o755) | 0o100;
        file.set_permissions(std::fs::Permissions::from_mode(mode))?;
    }
    #[cfg(not(unix))]
    let _ = like;
    file.sync_all()
}

/// An error writing next to the binary, with what to do about it.
fn cannot_write(dir: &Path, e: std::io::Error) -> anyhow::Error {
    if e.kind() == std::io::ErrorKind::PermissionDenied {
        let how = if cfg!(windows) { "run kat --update as administrator" } else { "run sudo kat --update" };
        anyhow!("cannot write to {}: permission denied; {how}, or download KAT from {RELEASES_PAGE}", dir.display())
    } else {
        anyhow!("cannot write to {}: {e}", dir.display())
    }
}

/// Run `binary --version` and expect `kat <version>`: the new KAT starts on this machine (it is
/// built for this processor, the libraries it needs are here) and is the release it should be.
fn check_starts(binary: &Path, version: Version) -> Result<()> {
    let mut child = spawn_version(binary).with_context(|| format!("the new KAT does not start here ({})", binary.display()))?;
    let started = Instant::now();
    let status = loop {
        if let Some(status) = child.try_wait()? {
            break status;
        }
        if started.elapsed() > VERSION_RUN_LIMIT {
            let _ = child.kill();
            let _ = child.wait();
            bail!("the new KAT did not answer --version");
        }
        std::thread::sleep(Duration::from_millis(20));
    };
    let mut out = String::new();
    let mut err = String::new();
    if let Some(mut s) = child.stdout.take() {
        let _ = s.read_to_string(&mut out);
    }
    if let Some(mut s) = child.stderr.take() {
        let _ = s.read_to_string(&mut err);
    }
    if !status.success() {
        let why = err.lines().find(|l| !l.trim().is_empty()).map(|l| format!(": {}", l.trim())).unwrap_or_default();
        bail!("the new KAT does not start here{why}");
    }
    if out.trim() != format!("kat {version}") {
        bail!("the new binary says {:?}, not kat {version}", out.trim());
    }
    Ok(())
}

/// Start `binary --version`. A file just written can be "busy" for a moment on Linux (another
/// thread's child, between its fork and exec, still holds it open): tried a few times.
fn spawn_version(binary: &Path) -> std::io::Result<std::process::Child> {
    let mut tries = 0;
    loop {
        let spawned = Command::new(binary).arg("--version").stdin(Stdio::null()).stdout(Stdio::piped()).stderr(Stdio::piped()).spawn();
        match spawned {
            // ETXTBSY
            Err(e) if e.raw_os_error() == Some(26) && cfg!(unix) && tries < 10 => {
                tries += 1;
                std::thread::sleep(Duration::from_millis(50));
            }
            other => return other,
        }
    }
}

/// When the TUI starts (never for `--version`, which an update runs while its files are beside
/// the binary): delete what an earlier update left there, the old files moved aside on Windows
/// ([swap_aside]) and new files whose writing was cut short (an hour old, so never those of an
/// update another KAT is making). Quietly; a file still in use stays for the next start.
pub fn remove_old_files() {
    let Ok(exe) = std::env::current_exe() else { return };
    if let (Some(dir), Some(own)) = (exe.parent(), exe.file_name()) {
        clean(dir, &own.to_string_lossy(), cfg!(windows));
    }
}

fn clean(dir: &Path, own: &str, windows: bool) {
    let Ok(entries) = std::fs::read_dir(dir) else { return };
    for entry in entries.flatten() {
        let name = entry.file_name().to_string_lossy().into_owned();
        let Some(file) = left_by_an_update(&name, own, windows) else { continue };
        let age = || entry.metadata().and_then(|m| m.modified()).ok().and_then(|t| t.elapsed().ok());
        // What was moved aside has its successor in its place.
        let stale = if name.starts_with('.') { age().is_some_and(|a| a > Duration::from_secs(3600)) } else { dir.join(file).is_file() };
        if stale {
            let _ = std::fs::remove_file(entry.path());
        }
    }
}

/// `kat.exe.old`, `libusb-1.0.dll.old.2`, `.kat.update-4242`: names an update gives, and the file each is of. The DLLs only
/// where there are any.
fn left_by_an_update<'a>(name: &'a str, binary: &str, windows: bool) -> Option<&'a str> {
    let number = |n: &str| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit());
    let file = if let Some(rest) = name.strip_prefix('.') {
        let (file, pid) = rest.rsplit_once(".update-")?;
        (number(pid) && pid != std::process::id().to_string()).then_some(file)?
    } else {
        match name.rsplit_once(".old.") {
            Some((file, n)) if number(n) => file,
            _ => name.strip_suffix(".old")?,
        }
    };
    (file == binary || windows && file.to_ascii_lowercase().ends_with(".dll")).then_some(file)
}

/// `kat --update`: what `:update` does, on the terminal. The exit status: 0 when KAT is the newest
/// or was updated, 1 when the check or the update failed.
pub fn run_cli() -> i32 {
    let current = Version::current();
    if let Err(e) = updatable() {
        eprintln!("kat: {e:#}");
        return 1;
    }
    println!("KAT {current}: asking GitHub for the newest release…");
    let release = match latest(Duration::from_secs(30)) {
        Ok(release) => release,
        Err(e) => {
            eprintln!("kat: could not check for an update: {e:#}");
            return 1;
        }
    };
    if !release.is_newer() {
        println!("KAT {} is the newest release.", release.version);
        return 0;
    }
    println!("Downloading KAT {}…", release.version);
    let mut shown = 0;
    let result = install(&release, &mut |got, size| {
        if size > 0 && got * 10 / size > shown {
            shown = got * 10 / size;
            println!("  {}%", shown * 10);
        }
    });
    match result {
        Ok(installed) => {
            println!("KAT {} is installed in {}.", installed.version, installed.path.display());
            0
        }
        Err(e) => {
            eprintln!("kat: the update to KAT {} failed: {e:#}", release.version);
            1
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The website's answer in place of the API's: only the page of a release of KAT names a version.
    #[test]
    fn the_website_names_the_release() {
        assert_eq!(version_of_page("https://github.com/KaraZajac/KAT/releases/tag/v2.4.0"), Some(Version(2, 4, 0)));
        for other in [
            "",
            "https://github.com/KaraZajac/KAT/releases",
            "https://github.com/KaraZajac/KAT/releases/tag/2.4.0",
            "https://github.com/KaraZajac/KAT/releases/tag/v2.4.0/../../x",
            "https://github.com/KaraZajac/KAT/releases/tag/v2.4.0-rc1",
            "https://github.com/someone/KAT/releases/tag/v2.4.0",
            "http://github.com/KaraZajac/KAT/releases/tag/v2.4.0",
        ] {
            assert_eq!(version_of_page(other), None, "{other}");
        }
    }

    /// Asks GitHub both ways: `cargo test -- --ignored both_ways_name_the_same_release`.
    #[test]
    #[ignore = "asks GitHub"]
    fn both_ways_name_the_same_release() {
        let limit = Duration::from_secs(20);
        let (api, website) = (from_api(limit), from_website(limit).unwrap());
        assert!(website.notes.ends_with(&format!("/v{}", website.version)), "{}", website.notes);
        assert!(website.archive.is_some() || platform().is_none());
        // (The API may have had enough of this address.)
        if let Ok(api) = api {
            assert_eq!(api.version, website.version);
            assert_eq!(api.archive.map(|a| a.name), website.archive.map(|a| a.name));
        }
    }

    #[test]
    fn versions() {
        assert_eq!(Version::parse("1.43.0"), Some(Version(1, 43, 0)));
        assert_eq!(Version::parse("v1.43.0"), Some(Version(1, 43, 0)));
        assert_eq!(Version::parse("1.44.0-dev"), Some(Version(1, 44, 0)));
        for bad in ["", "v", "1.43", "1.43.0.1", "1.a.0", "1..0", "+1.2.3", "1.2.+3", " 1.2.3"] {
            assert_eq!(Version::parse(bad), None, "{bad:?}");
        }
        assert!(Version(1, 100, 0) > Version(1, 99, 9));
        assert!(Version(2, 0, 0) > Version(1, 99, 99));
        assert_eq!(Version(1, 43, 0).to_string(), "1.43.0");
        assert_eq!(Version::current().to_string(), env!("CARGO_PKG_VERSION"));
    }

    #[test]
    fn platforms_and_archive_names() {
        assert_eq!(platform_of("x86_64", "linux"), Some("x86_64-linux"));
        assert_eq!(platform_of("aarch64", "macos"), Some("aarch64-macos"));
        assert_eq!(platform_of("x86_64", "macos"), None);
        assert_eq!(archive_name(Version(1, 43, 0), "x86_64-linux"), "kat-v1.43.0-x86_64-linux.tar.gz");
        assert_eq!(archive_name(Version(1, 43, 0), "x86_64-windows"), "kat-v1.43.0-x86_64-windows.zip");
    }

    /// GitHub's answer for v1.43.0, cut down to what KAT reads.
    const RELEASE_JSON: &str = r#"{"tag_name":"v1.43.0","draft":false,"prerelease":false,"name":"KAT v1.43.0","assets":[
        {"name":"kat-v1.43.0-x86_64-linux.tar.gz","size":9876543,"digest":"sha256:0e6b4c2f0c1d1a8e8b8a4a1f27f4c3a5d2b6e1f0a9c8d7e6f5a4b3c2d1e0f9a8"},
        {"name":"kat-v1.43.0-x86_64-linux.tar.gz.sha256","size":98,"digest":null},
        {"name":"kat-v1.43.0-x86_64-windows.zip","size":12345678}]}"#;

    #[test]
    fn a_release_and_its_archive_for_this_platform() {
        let linux = parse_release(RELEASE_JSON, Some("x86_64-linux")).unwrap();
        assert_eq!(linux.version, Version(1, 43, 0));
        let archive = linux.archive.unwrap();
        assert_eq!(archive.name, "kat-v1.43.0-x86_64-linux.tar.gz");
        assert_eq!(archive.digest.unwrap()[..2], [0x0e, 0x6b]);
        assert!(archive.checksum_file);
        // No digest from GitHub and no .sha256 file: install refuses it (below).
        let windows = parse_release(RELEASE_JSON, Some("x86_64-windows")).unwrap().archive.unwrap();
        assert_eq!((windows.digest, windows.checksum_file), (None, false));
        // A platform the release has no build for, or no platform at all.
        assert_eq!(parse_release(RELEASE_JSON, Some("aarch64-macos")).unwrap().archive, None);
        assert_eq!(parse_release(RELEASE_JSON, None).unwrap().archive, None);
        // Tags that are not exactly vX.Y.Z, pre-releases, drafts, and other answers.
        for json in [
            RELEASE_JSON.replace("\"v1.43.0\"", "\"1.43.0\""),
            RELEASE_JSON.replace("\"v1.43.0\"", "\"v1.43.0/../x\""),
            RELEASE_JSON.replace("\"prerelease\":false", "\"prerelease\":true"),
            RELEASE_JSON.replace("\"draft\":false", "\"draft\":true"),
            r#"{"message":"API rate limit exceeded"}"#.to_string(),
        ] {
            assert!(parse_release(&json, Some("x86_64-linux")).is_err(), "{json}");
        }
    }

    #[test]
    fn release_notes_are_parsed_and_cleaned() {
        // CRLF is normalised and the trailing Claude Code attribution is dropped.
        let json = r#"{"tag_name":"v1.43.0","draft":false,"prerelease":false,"assets":[],"body":"A fix.\r\n\r\nAnother line.\r\n\r\n🤖 Generated with [Claude Code](https://x)\r\n\r\nhttps://x"}"#;
        let notes = parse_release(json, None).unwrap().notes;
        assert_eq!(notes, "A fix.\n\nAnother line.");
        // A release with no body gives empty notes.
        assert_eq!(parse_release(RELEASE_JSON, None).unwrap().notes, "");
    }

    #[test]
    fn checksum_files() {
        let hex = "0e6b4c2f0c1d1a8e8b8a4a1f27f4c3a5d2b6e1f0a9c8d7e6f5a4b3c2d1e0f9a8";
        let name = "kat-v1.43.0-x86_64-linux.tar.gz";
        assert!(checksum_in_file(&format!("{hex}  {name}\n"), name).is_some());
        assert!(checksum_in_file(&format!("{hex} *{name}\n"), name).is_some());
        assert!(checksum_in_file(&format!("{hex}\n"), name).is_some());
        assert!(checksum_in_file(&format!("{hex}  other.tar.gz\n"), name).is_none());
        assert!(checksum_in_file(&format!("{}  {name}\n", &hex[1..]), name).is_none());
        assert!(checksum_in_file(&format!("{}g  {name}\n", &hex[1..]), name).is_none());
        assert!(parse_sha256(&format!("+{}", &hex[1..])).is_none());
    }

    fn tar_gz(files: &[(&str, &[u8])]) -> Vec<u8> {
        let mut tar = tar::Builder::new(flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default()));
        for (path, bytes) in files {
            let mut header = tar::Header::new_gnu();
            header.set_size(bytes.len() as u64);
            header.set_mode(0o755);
            header.set_cksum();
            tar.append_data(&mut header, path, *bytes).unwrap();
        }
        tar.into_inner().unwrap().finish().unwrap()
    }

    fn zip(files: &[(&str, &[u8])]) -> Vec<u8> {
        let mut zip = zip::ZipWriter::new(std::io::Cursor::new(Vec::new()));
        let options = zip::write::SimpleFileOptions::default().compression_method(zip::CompressionMethod::Deflated);
        for (path, bytes) in files {
            zip.start_file(*path, options).unwrap();
            zip.write_all(bytes).unwrap();
        }
        zip.finish().unwrap().into_inner()
    }

    /// Release archives as the release workflow packs them: a folder with the binary, the
    /// documents and (Windows) the DLLs; only the binary and the DLLs are taken, by file name.
    #[test]
    fn unpacking_a_release() {
        let docs: [(&str, &[u8]); 2] = [("kat-v1.43.0-x86_64-linux/README.md", b"readme"), ("kat-v1.43.0-x86_64-linux/LICENSE", b"gpl")];
        let archive = tar_gz(&[docs[0], ("kat-v1.43.0-x86_64-linux/kat", b"\x7fELF new"), docs[1]]);
        let files = unpack(&archive, "kat-v1.43.0-x86_64-linux.tar.gz").unwrap();
        assert_eq!(files.len(), 1);
        assert_eq!((files[0].name.as_str(), files[0].bytes.as_slice()), ("kat", &b"\x7fELF new"[..]));

        let archive = zip(&[
            ("kat-v1.43.0-x86_64-windows/kat.exe", b"MZ new"),
            ("kat-v1.43.0-x86_64-windows/libusb-1.0.dll", b"MZ usb"),
            ("kat-v1.43.0-x86_64-windows/CHANGELOG.md", b"notes"),
        ]);
        let files = unpack(&archive, "kat-v1.43.0-x86_64-windows.zip").unwrap();
        let names: Vec<&str> = files.iter().map(|f| f.name.as_str()).collect();
        assert_eq!(names, ["kat.exe", "libusb-1.0.dll"]);
        assert_eq!(files[0].bytes, b"MZ new");

        // No binary, or two; and not an archive at all.
        assert!(unpack(&tar_gz(&[docs[0]]), "x.tar.gz").is_err());
        assert!(unpack(&tar_gz(&[("a/kat", b"1"), ("b/kat", b"2")]), "x.tar.gz").is_err());
        assert!(unpack(b"not an archive", "x.tar.gz").is_err());
        assert!(unpack(b"not an archive", "x.zip").is_err());
    }

    #[test]
    fn only_plain_names_are_written() {
        assert!(writes("kat", false) && !writes("kat.exe", false) && !writes("libusb-1.0.dll", false));
        assert!(writes("kat.exe", true) && writes("libusb-1.0.dll", true) && writes("LIBHACKRF.DLL", true));
        for name in ["", ".dll", "..dll", "a b.dll", "x:y.dll", "README.md", "kat"] {
            assert!(!writes(name, true), "{name:?}");
        }
    }

    #[test]
    fn a_build_from_source_is_not_replaced() {
        let dir = std::env::temp_dir().join(format!("kat_update_src_{}", std::process::id()));
        std::fs::create_dir_all(dir.join("target/release")).unwrap();
        std::fs::write(dir.join("Cargo.toml"), "[package]\n").unwrap();
        assert!(built_from_source(&dir.join("target/release/kat")));
        assert!(built_from_source(&dir.join("target/x86_64-pc-windows-gnu/release/kat.exe")));
        assert!(!built_from_source(&dir.join("bin/kat")));
        std::fs::remove_file(dir.join("Cargo.toml")).unwrap();
        assert!(!built_from_source(&dir.join("target/release/kat")), "a folder named target without Cargo.toml");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn leftovers_of_an_update() {
        for (name, file) in [("kat.exe.old", "kat.exe"), ("kat.exe.old.2", "kat.exe"), ("libusb-1.0.dll.old", "libusb-1.0.dll"), (".libhackrf.dll.update-17", "libhackrf.dll")] {
            assert_eq!(left_by_an_update(name, "kat.exe", true), Some(file));
        }
        assert_eq!(left_by_an_update(".kat.update-4242", "kat", false), Some("kat"));
        assert_eq!(left_by_an_update("libusb-1.0.dll.old", "kat", false), None, "no update has DLLs here: it is somebody's");
        let own = format!(".kat.update-{}", std::process::id());
        assert_eq!(left_by_an_update(&own, "kat", false), None, "this KAT's own update in progress");
        for name in ["kat", "kat.exe", "README.md.old", "notes.old", "kat.old.x", ".kat.update-", ".kat.update-12a", "other.update-1", ".config.update-3"] {
            assert_eq!(left_by_an_update(name, "kat", true), None, "{name:?}");
        }
    }

    /// Only what an update left is deleted: not what is being written, and nothing of anybody else's.
    #[test]
    fn what_is_deleted_at_the_start() {
        let dir = std::env::temp_dir().join(format!("kat_update_clean_{}", std::process::id()));
        let after = |windows: bool| {
            std::fs::create_dir_all(&dir).unwrap();
            for name in ["kat", "kat.old", "kat.old.1", ".kat.update-4242", "libusb-1.0.dll", "libusb-1.0.dll.old", "somebody.dll.old", "notes.old"] {
                std::fs::write(dir.join(name), "x").unwrap();
            }
            clean(&dir, "kat", windows);
            let mut left: Vec<String> = std::fs::read_dir(&dir).unwrap().map(|e| e.unwrap().file_name().to_string_lossy().into_owned()).collect();
            left.sort();
            std::fs::remove_dir_all(&dir).unwrap();
            left
        };
        assert_eq!(after(false), [".kat.update-4242", "kat", "libusb-1.0.dll", "libusb-1.0.dll.old", "notes.old", "somebody.dll.old"]);
        assert_eq!(after(true), [".kat.update-4242", "kat", "libusb-1.0.dll", "notes.old", "somebody.dll.old"]);
    }

    /// A stand-in binary: a shell script answering `--version` like KAT does.
    #[cfg(unix)]
    fn script(answer: &str) -> Vec<u8> {
        format!("#!/bin/sh\necho '{answer}'\n").into_bytes()
    }

    #[cfg(unix)]
    fn temp_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("kat_update_{tag}_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[cfg(unix)]
    #[test]
    fn the_new_binary_takes_the_old_ones_place() {
        use std::os::unix::fs::PermissionsExt;
        let dir = temp_dir("place");
        let exe = dir.join("kat");
        std::fs::write(&exe, script("kat 1.42.0")).unwrap();
        std::fs::set_permissions(&exe, std::fs::Permissions::from_mode(0o750)).unwrap();
        let new = [Unpacked { name: "kat".into(), bytes: script("kat 1.43.0") }];
        put_in_place(&exe, &new, Version(1, 43, 0)).unwrap();
        assert_eq!(std::fs::read(&exe).unwrap(), script("kat 1.43.0"));
        assert_eq!(std::fs::metadata(&exe).unwrap().permissions().mode() & 0o777, 0o750, "the old file's mode");
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 1, "nothing left beside it");

        // A binary that is not the version it should be, or does not start: the old one stays.
        let wrong = [Unpacked { name: "kat".into(), bytes: script("kat 1.44.1") }];
        let e = put_in_place(&exe, &wrong, Version(1, 44, 0)).unwrap_err();
        assert!(e.to_string().contains("not kat 1.44.0"), "{e}");
        let broken = [Unpacked { name: "kat".into(), bytes: b"#!/bin/sh\necho 'missing libssl' >&2\nexit 127\n".to_vec() }];
        let e = put_in_place(&exe, &broken, Version(1, 44, 0)).unwrap_err();
        assert!(e.to_string().contains("does not start here: missing libssl"), "{e}");
        assert_eq!(std::fs::read(&exe).unwrap(), script("kat 1.43.0"));
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 1);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Windows' way, which runs anywhere: the files in use move aside, the new ones take their
    /// names, and everything goes back when the new binary does not start.
    #[cfg(unix)]
    #[test]
    fn files_in_use_move_aside() {
        let dir = temp_dir("aside");
        let exe = dir.join("kat.exe");
        let dll = dir.join("libusb-1.0.dll");
        std::fs::write(&exe, script("kat 1.42.0")).unwrap();
        std::fs::write(&dll, b"old usb").unwrap();
        let stage = |name: &str, bytes: &[u8]| {
            let temp = dir.join(staging_name(name));
            write_new(&temp, bytes, Some(&exe)).unwrap();
            temp
        };

        let staged = [(stage("kat.exe", &script("kat 1.43.0")), exe.clone()), (stage("libusb-1.0.dll", b"new usb"), dll.clone()), (stage("libnew.dll", b"new"), dir.join("libnew.dll"))];
        swap_aside(&staged, &exe, Version(1, 43, 0)).unwrap();
        assert_eq!(std::fs::read(&exe).unwrap(), script("kat 1.43.0"));
        assert_eq!(std::fs::read(&dll).unwrap(), b"new usb");
        assert_eq!(std::fs::read(dir.join("kat.exe.old")).unwrap(), script("kat 1.42.0"));
        assert_eq!(std::fs::read(dir.join("libusb-1.0.dll.old")).unwrap(), b"old usb");

        // A new binary that does not start: the files it would replace come back.
        let staged = [(stage("kat.exe", b"#!/bin/sh\nexit 1\n"), exe.clone()), (stage("libusb-1.0.dll", b"newer usb"), dll.clone())];
        assert!(swap_aside(&staged, &exe, Version(1, 44, 0)).is_err());
        assert_eq!(std::fs::read(&exe).unwrap(), script("kat 1.43.0"), "put back");
        assert_eq!(std::fs::read(&dll).unwrap(), b"new usb", "put back");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The whole update against GitHub, into a folder of its own (not the running KAT): the
    /// newest release for this platform is downloaded, checked, unpacked and run. Needs the
    /// network: `cargo test --release update::tests::from_github -- --ignored`.
    #[cfg(unix)]
    #[test]
    #[ignore]
    fn from_github() {
        let release = latest(Duration::from_secs(30)).unwrap();
        let dir = temp_dir("github");
        let exe = dir.join("kat");
        std::fs::write(&exe, script("kat 0.0.1")).unwrap();
        let mut last = (0, 0);
        let installed = install_to(&release, &exe, &mut |got, size| last = (got, size)).unwrap();
        assert_eq!(installed.version, release.version);
        assert!(last.0 > 1_000_000 && last.0 == last.1, "{last:?}");
        let out = Command::new(&exe).arg("--version").output().unwrap();
        assert_eq!(String::from_utf8_lossy(&out.stdout).trim(), format!("kat {}", release.version));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
