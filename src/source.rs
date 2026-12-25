//! Where an image comes from: a release of ours, a file, or the user's LinkServer install.

use std::path::PathBuf;

use crate::board;
use crate::detect::{Firmware, Hardware, State, Unit};
use crate::image::{Image, ImageError};
use crate::progress::Progress;
use crate::release::{Download, GitHub, Http, Release, ReleaseError, Repo};
use crate::stock;
use crate::version::Relation;

/// Where an image comes from: [`load`] gets it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Source {
    /// A release of ours: the latest, or the one with this tag.
    Release(Option<String>),
    /// An ELF or S-record file.
    File(PathBuf),
    /// The newest stock image in LinkServer's usual places, or in this directory.
    Stock(Option<PathBuf>),
}

/// What an image is, as far as telling a unit that runs it already, and whether it is stock's
/// own, which goes on any board.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ImageVersion {
    /// A release of ours, by its tag.
    Ours(String),
    Stock(crate::version::StockVersion),
    /// A file of ours, by its board declaration: nothing says which build it is.
    Unknown,
    /// A file that is neither ours, by its declaration, nor stock's, by its name: another firmware
    /// for the probe, or a program meant for the user's own chip. Only [`load`]'s `force` lets it on.
    Foreign,
}

impl ImageVersion {
    #[must_use]
    pub fn is_stock(&self) -> bool {
        matches!(self, ImageVersion::Stock(_))
    }
}

/// An image ready to flash, and how to name it to the user.
#[derive(Clone, Debug)]
pub struct Loaded {
    pub image: Image,
    pub name: String,
    pub release: Option<Release>,
    pub version: ImageVersion,
}

impl Loaded {
    #[must_use]
    pub fn payload(&self) -> Payload<'_> {
        Payload::new(&self.image, &self.version)
    }
}

/// An image to install, and what it is: stock's own, which goes on any board, or ours, which
/// goes only on the boards it declares.
#[derive(Clone, Copy, Debug)]
pub struct Payload<'a> {
    pub image: &'a Image,
    pub version: &'a ImageVersion,
}

impl<'a> Payload<'a> {
    #[must_use]
    pub fn new(image: &'a Image, version: &'a ImageVersion) -> Payload<'a> {
        Payload { image, version }
    }
}

/// Why an image could not be loaded, or is refused for the unit.
#[derive(Debug, thiserror::Error)]
pub enum LoadError {
    #[error("{}", file_message(.path, .error))]
    File { path: String, error: ImageError },
    #[error(transparent)]
    Release(#[from] ReleaseError),
    #[error(
        "no MCU-LINK_CMSIS-DAP_V*.s19 ({searched}). Install NXP's LinkServer, or name its probe_firmware directory"
    )]
    NoStock { searched: String },
    #[error("the probe already runs {tag}")]
    AlreadyRuns { tag: String },
    #[error("the probe runs {build}, which is newer than release {tag}")]
    Newer { build: String, tag: String },
    #[error("the probe is {board}, which no Verge image supports. NXP's firmware can go on it")]
    OtherBoard { board: String },
    /// `image` follows "the image": what [`board::image_is_for`] says.
    #[error("the probe is {board}, and the image {image}. NXP's firmware can go on it")]
    NotForBoard { board: String, image: String },
    #[error(
        "{path} is NXP's firmware for the MCU-Link mini, and verge does not work with the mini"
    )]
    Mini { path: String },
    /// See [`ImageVersion::Foreign`].
    #[error(
        "{path} is neither Verge nor NXP's firmware, and it would replace the probe's own firmware. To load a program onto your own chip, use a debugger, such as probe-rs, through the probe"
    )]
    Foreign { path: String },
    #[error("{name}: {error}")]
    Image { name: String, error: ImageError },
}

/// A file's error, naming the file once: a read error names it already.
fn file_message(path: &str, error: &ImageError) -> String {
    match error {
        ImageError::Read { .. } => error.to_string(),
        ImageError::OutsideFlash { start, limit, .. } if start >= limit => format!(
            "{path} is a program for another chip: it starts at 0x{start:08x}, where a probe has no flash. Only the probe's own firmware goes here. To load a program onto your own chip, use a debugger, such as probe-rs, through the probe"
        ),
        error => format!("{path}: {error}"),
    }
}

fn from_file(path: &std::path::Path) -> Result<Image, LoadError> {
    Image::from_path(path).map_err(|error| LoadError::File {
        path: path.display().to_string(),
        error,
    })
}

/// Finds the release a [`Source::Release`] names, without downloading it.
pub fn release<H: Http>(github: &GitHub<H>, tag: Option<&str>) -> Result<Release, ReleaseError> {
    match tag {
        None | Some("latest") => github.latest(),
        Some(tag) => github.tagged(tag),
    }
}

/// Whether installing `release` on `unit` is an update. A unit not running ours always takes it.
pub fn check_release(unit: Option<&Unit>, release: &Release, force: bool) -> Result<(), LoadError> {
    let Some(build) = unit.and_then(Unit::build) else {
        return Ok(());
    };
    match build.compare(&release.tag) {
        Relation::UpToDate if !force => Err(LoadError::AlreadyRuns {
            tag: release.tag.clone(),
        }),
        Relation::Ahead if !force => Err(LoadError::Newer {
            build: build.raw,
            tag: release.tag.clone(),
        }),
        _ => Ok(()),
    }
}

/// Whether `source`'s image may go on `unit`, as far as can be told before it is loaded: stock's
/// own goes anywhere stock runs, and no image of ours goes on a board the tool cannot number.
pub fn check_unit(unit: Option<&Unit>, source: &Source) -> Result<(), LoadError> {
    match unit.map(Unit::hardware) {
        Some(Hardware::Other(board)) if !matches!(source, Source::Stock(_)) => {
            Err(LoadError::OtherBoard { board })
        }
        _ => Ok(()),
    }
}

/// Whether the file at `path` may go on a probe at all: ours and stock's may, and another only with
/// `force`, since it is most likely a program for the user's own chip.
pub fn check_file(
    path: &std::path::Path,
    version: &ImageVersion,
    force: bool,
) -> Result<(), LoadError> {
    if *version == ImageVersion::Foreign && !force {
        return Err(LoadError::Foreign {
            path: path.display().to_string(),
        });
    }
    Ok(())
}

/// Whether `image` may go on `unit`. Stock's own image, as `version` says it is, goes anywhere
/// stock runs. Ours, a release or a file, goes only on a board its declaration names, or the
/// standalone MCU-Link where a release declares none. Nothing says which boards a foreign image is
/// for: [`check_file`] is what holds it back.
///
/// A unit that does not say which board it is passes: one in ISP mode, under
/// [`crate::paths::ISP_IDENTITY_WARNING`], and a running one under [`board_unknown`], which the
/// front end puts to the user.
pub fn check_board(
    unit: Option<&Unit>,
    image: &Image,
    version: &ImageVersion,
) -> Result<(), LoadError> {
    let Some(unit) = unit.filter(|_| !version.is_stock()) else {
        return Ok(());
    };
    match unit.hardware() {
        Hardware::Unknown => Ok(()),
        Hardware::Other(board) => Err(LoadError::OtherBoard { board }),
        Hardware::Board(_) if *version == ImageVersion::Foreign => Ok(()),
        Hardware::Board(on) => {
            let image_error = |error| LoadError::Image {
                name: "the image".into(),
                error,
            };
            if image.boards().map_err(image_error)?.contains(&on) {
                Ok(())
            } else {
                Err(LoadError::NotForBoard {
                    board: on.a().to_owned(),
                    image: board::image_is_for(image).map_err(image_error)?,
                })
            }
        }
    }
}

/// What the question before a flash says of the image: the boards an image of ours is built for, or
/// that it is none of ours. `None` for stock's own, which goes on any board.
pub fn built_for(image: &Image, version: &ImageVersion) -> Result<Option<String>, ImageError> {
    Ok(match version {
        ImageVersion::Stock(_) => None,
        ImageVersion::Foreign => Some(
            "The image is neither Verge nor NXP's firmware, so nothing says that a probe runs it."
                .to_owned(),
        ),
        ImageVersion::Ours(_) | ImageVersion::Unknown => {
            Some(format!("The image {}.", board::image_is_for(image)?))
        }
    })
}

/// What the question before putting an image of ours on `unit` has to say when the unit runs a
/// firmware that does not say which board it is. `None` where the board is known, and for a unit
/// in ISP mode, whose question says [`crate::paths::ISP_IDENTITY_WARNING`] instead.
#[must_use]
pub fn board_unknown(unit: &Unit) -> Option<&'static str> {
    let running = matches!(
        unit.state,
        State::Probe { .. } | State::Unreadable { .. } | State::SwdJumper { .. }
    );
    (running && unit.hardware() == Hardware::Unknown).then_some(
        "This probe's firmware does not say which board it is, so nothing can check that the image is built for it.",
    )
}

/// What to say before an image of ours replaces NXP's firmware on `unit`: how to go back, for which
/// `back` names the way, and what changes with it. `None` for a unit that runs anything else.
#[must_use]
pub fn replaces_nxps(unit: &Unit, back: &str) -> Option<String> {
    let nxps = matches!(
        unit.state,
        State::Probe {
            firmware: Firmware::Stock { .. },
            ..
        }
    );
    nxps.then(|| {
        format!(
            "This replaces NXP's firmware on the probe. To go back, {back}. You need NXP's LinkServer installed for that. The probe's serial number changes too."
        )
    })
}

/// Loads the image `source` names. Refuses an image of ours for a unit it is not built for, and a
/// file that is neither ours nor stock's unless `force` ([`check_file`]). For a release, refuses one
/// `unit` already runs or is ahead of unless `force`, before anything is downloaded; then takes it
/// from the cache or downloads it, as `download` allows ([`GitHub::download`]).
pub fn load<H: Http>(
    source: &Source,
    github: &GitHub<H>,
    unit: Option<&Unit>,
    force: bool,
    download: Download,
    progress: &mut dyn Progress,
) -> Result<Loaded, LoadError> {
    let loaded = match source {
        Source::Release(tag) => {
            let release = find_release(github, tag.as_deref(), unit, force)?;
            return load_release(github, release, unit, download, progress);
        }
        Source::File(path) => {
            check_unit(unit, source)?;
            let loaded = load_file(path)?;
            check_file(path, &loaded.version, force)?;
            loaded
        }
        Source::Stock(dir) => load_stock(dir.as_ref())?,
    };
    check_board(unit, &loaded.image, &loaded.version)?;
    Ok(loaded)
}

/// [`load`], asking `agree` before a release is downloaded, with what downloading it fetches
/// ([`download_what`]). What is refused without a download, such as a build with no release key,
/// is refused before the question. A release whose copy in the cache checks out needs no
/// question. One the cache cannot give, because it holds none, cannot read it, or holds a copy
/// that fails its check (deleted where it can be), is downloaded afresh after the question.
/// `agree`'s error is the outer one: nothing is downloaded once it says no.
pub fn load_asking<H: Http, E>(
    source: &Source,
    github: &GitHub<H>,
    unit: Option<&Unit>,
    force: bool,
    agree: impl FnOnce(&str) -> Result<(), E>,
    progress: &mut dyn Progress,
) -> Result<Result<Loaded, LoadError>, E> {
    let Source::Release(tag) = source else {
        return Ok(load(
            source,
            github,
            unit,
            force,
            Download::CachedOnly,
            progress,
        ));
    };
    let release = match find_release(github, tag.as_deref(), unit, force) {
        Ok(release) => release,
        Err(error) => return Ok(Err(error)),
    };
    match load_release(
        github,
        release.clone(),
        unit,
        Download::CachedOnly,
        progress,
    ) {
        Err(LoadError::Release(
            error @ (ReleaseError::NotAgreed { .. } | ReleaseError::CachedCopyFailed { .. }),
        )) => {
            if let ReleaseError::CachedCopyFailed { .. } = error {
                tracing::warn!("{error}");
            }
            agree(&download_what(github.repo(), &release))?;
            Ok(load_release(
                github,
                release,
                unit,
                Download::Agreed,
                progress,
            ))
        }
        loaded => Ok(loaded),
    }
}

/// The release `tag` names, the latest without one, looked up and judged for `unit` before
/// anything is downloaded: refused for a board no image of ours can name, and for a unit that
/// runs it already or a newer build unless `force`.
fn find_release<H: Http>(
    github: &GitHub<H>,
    tag: Option<&str>,
    unit: Option<&Unit>,
    force: bool,
) -> Result<Release, LoadError> {
    check_unit(unit, &Source::Release(tag.map(str::to_owned)))?;
    let release = release(github, tag)?;
    check_release(unit, &release, force)?;
    Ok(release)
}

/// `release`'s image, from the cache or downloaded where `download` agrees to it, with its
/// signature and checksums checked, and refused for a unit whose board it does not declare.
fn load_release<H: Http>(
    github: &GitHub<H>,
    release: Release,
    unit: Option<&Unit>,
    download: Download,
    progress: &mut dyn Progress,
) -> Result<Loaded, LoadError> {
    let image = github.download(&release, download, progress)?;
    let loaded = Loaded {
        image,
        name: release_name(&release),
        version: ImageVersion::Ours(release.tag.clone()),
        release: Some(release),
    };
    check_board(unit, &loaded.image, &loaded.version)?;
    Ok(loaded)
}

/// A release's image as the questions and reports name it.
fn release_name(release: &Release) -> String {
    format!("release {} ({})", release.tag, release.image.name)
}

/// What downloading `release` of `repo` fetches, for the question that asks first: the
/// repository, the tag and how much.
#[must_use]
pub fn download_what(repo: &Repo, release: &Release) -> String {
    format!(
        "release {} of {repo} from GitHub ({:.1} KiB)",
        release.tag,
        release.download_size() as f64 / 1024.0
    )
}

/// The command that flashes this image onto a unit in ISP mode, for advice: the release by its
/// tag, the file by its path, or stock from where it was found.
#[must_use]
pub fn flash_command(source: &Source, version: &ImageVersion) -> String {
    match (source, version) {
        (Source::Release(_), ImageVersion::Ours(tag)) => format!("verge isp flash --release {tag}"),
        (Source::Release(Some(tag)), _) => format!("verge isp flash --release {tag}"),
        (Source::Release(None), _) => "verge isp flash --release".to_owned(),
        (Source::File(path), ImageVersion::Foreign) => {
            format!("verge isp flash --force --file {}", shell_word(path))
        }
        (Source::File(path), _) => format!("verge isp flash --file {}", shell_word(path)),
        (Source::Stock(Some(dir)), _) => format!("verge isp flash --stock {}", shell_word(dir)),
        (Source::Stock(None), _) => "verge isp flash --stock".to_owned(),
    }
}

/// [`flash_command`], naming `repo` where a release comes from a repository other than the
/// default, so that the command finds the same release and its kept copy.
#[must_use]
pub fn flash_command_in(source: &Source, version: &ImageVersion, repo: &Repo) -> String {
    let command = flash_command(source, version);
    match source {
        Source::Release(_) if *repo != Repo::default() => format!("{command} --repo {repo}"),
        _ => command,
    }
}

/// A path as one word for a shell, quoted where it has to be: in single quotes for a POSIX shell,
/// in double quotes on Windows, where a path cannot hold one.
fn shell_word(path: &std::path::Path) -> String {
    let text = path.display().to_string();
    let plain = |c: char| {
        c.is_ascii_alphanumeric() || "/._-+:=@,".contains(c) || (cfg!(windows) && c == '\\')
    };
    if !text.is_empty() && text.chars().all(plain) {
        text
    } else if cfg!(windows) {
        format!("\"{text}\"")
    } else {
        format!("'{}'", text.replace('\'', "'\\''"))
    }
}

/// An image file, and what it is. LinkServer's files are known by their names: NXP's firmware for
/// the MCU-Link and the Pro goes on any board, as with [`Source::Stock`], and the mini's is refused.
/// Ours are known by their board declarations. [`check_file`] judges the rest.
pub fn load_file(path: &std::path::Path) -> Result<Loaded, LoadError> {
    let file_name = path
        .file_name()
        .map(|name| name.to_string_lossy().into_owned())
        .unwrap_or_default();
    if file_name.starts_with("MCU-MINI_") {
        return Err(LoadError::Mini {
            path: path.display().to_string(),
        });
    }
    let image = from_file(path)?;
    let file_error = |error| LoadError::File {
        path: path.display().to_string(),
        error,
    };
    image.check_for_mculink().map_err(file_error)?;
    let declared = image.declaration().map_err(file_error)?.is_some();
    let (name, version) = match stock::version_of(&file_name) {
        Some(version) => (
            format!("NXP's firmware V{version} from {}", path.display()),
            ImageVersion::Stock(version),
        ),
        None => (
            format!("{} ({})", path.display(), image.format),
            if declared {
                ImageVersion::Unknown
            } else {
                ImageVersion::Foreign
            },
        ),
    };
    Ok(Loaded {
        image,
        name,
        release: None,
        version,
    })
}

fn load_stock(dir: Option<&PathBuf>) -> Result<Loaded, LoadError> {
    let dirs = match dir {
        Some(dir) => vec![dir.clone()],
        None => stock::search_dirs(),
    };
    let Some(found) = stock::newest_from(&dirs) else {
        let searched = if dirs.is_empty() {
            "found no LinkServer install".to_owned()
        } else {
            let names: Vec<String> = dirs.iter().map(|d| d.display().to_string()).collect();
            format!("looked in {}", names.join(", "))
        };
        return Err(LoadError::NoStock { searched });
    };
    let image = from_file(&found.path)?;
    Ok(Loaded {
        image,
        name: format!(
            "NXP's firmware V{} from {}",
            found.version,
            found.path.display()
        ),
        release: None,
        version: ImageVersion::Stock(found.version),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A release from a repository other than the default is named with it; anything else is not.
    #[test]
    fn a_flash_command_names_a_repository_other_than_the_default() {
        let release = Source::Release(Some("v0.3.0".into()));
        let version = ImageVersion::Ours("v0.3.0".into());
        let other: Repo = "someone/mculink-verge".parse().unwrap();
        assert_eq!(
            flash_command_in(&release, &version, &other),
            "verge isp flash --release v0.3.0 --repo someone/mculink-verge"
        );
        assert_eq!(
            flash_command_in(&release, &version, &Repo::default()),
            "verge isp flash --release v0.3.0"
        );
        assert_eq!(
            flash_command_in(
                &Source::File("a.s19".into()),
                &ImageVersion::Unknown,
                &other
            ),
            "verge isp flash --file a.s19"
        );
    }

    /// A path a shell would split or misread is quoted; a plain one is left as it is.
    #[test]
    fn a_flash_command_quotes_a_path_only_where_it_has_to() {
        let release = ImageVersion::Ours("v0.3.0".into());
        assert_eq!(
            flash_command(&Source::Release(None), &release),
            "verge isp flash --release v0.3.0"
        );
        let file = |path: &str| flash_command(&Source::File(path.into()), &ImageVersion::Unknown);
        if cfg!(windows) {
            assert_eq!(
                file(r"C:\NXP\mculink.s19"),
                r"verge isp flash --file C:\NXP\mculink.s19"
            );
            assert_eq!(
                file(r"C:\My images\mculink.s19"),
                r#"verge isp flash --file "C:\My images\mculink.s19""#
            );
        } else {
            assert_eq!(
                file("/tmp/build/mculink.s19"),
                "verge isp flash --file /tmp/build/mculink.s19"
            );
            assert_eq!(
                file("/tmp/my images/it's.s19"),
                r"verge isp flash --file '/tmp/my images/it'\''s.s19'"
            );
            assert_eq!(
                flash_command(
                    &Source::Stock(Some("/opt/Link Server/probe_firmware".into())),
                    &ImageVersion::Unknown
                ),
                "verge isp flash --stock '/opt/Link Server/probe_firmware'"
            );
        }
    }
}
