//! Frames of a scan: look at them one by one, leave some out, realign, split.

use std::path::{Path, PathBuf};
use std::sync::{mpsc::Sender, Arc, Mutex};

use eframe::egui;
use volpe_cli::reconstruct::{frames::{FrameInfo, FrameSet}, repair::{repair, Source}};
use volpe_geom::pose::Pose;
use volpe_io::Mesh;

use crate::state::{State, WorkerMsg};
use crate::theme::{self, Theme};
use crate::{shell::grouped, worker};

/// Frame list of the object being edited.
pub struct FrameEditor {
    layer: u64,
    path: PathBuf,
    set: Arc<Mutex<FrameSet>>,
    infos: Vec<FrameInfo>,
    ticked: Vec<bool>,
    shown: Option<usize>,
    keys_only: bool,
    pub busy: bool,
    pub status: String,
}

impl FrameEditor {
    /// Forgets which frame is shown over the model.
    pub fn hide(&mut self) {
        self.shown = None;
    }
}

/// Result of a background frame operation.
pub enum FrameResult {
    /// New surface for the edited object.
    Surface(Mesh, PathBuf, String),
    /// Frames copied to a new object.
    Part { mesh: Mesh, path: PathBuf, rest: Option<(Mesh, PathBuf)> },
    /// Frames added to another scan. `rest` is the source when it changed, and
    /// holds nothing when every frame left it.
    /// One object made of the frames of several, placed in the scene.
    Merged { mesh: Mesh, path: PathBuf, place: Pose, from: Vec<u64>, text: String },
    Joined { target: u64, mesh: Mesh, path: PathBuf, rest: Option<Option<(Mesh, PathBuf)>> },
}

/// Next free file name beside `path`, marked with `tag`.
fn free_path(path: &Path, tag: &str) -> PathBuf {
    let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("scan");
    let stem = stem.split("_edit").next().unwrap_or(stem);
    (1..).map(|n| path.with_file_name(format!("{}_{}{}.frames", &stem, &tag, &n))).find(|p| !p.exists()).unwrap()
}

/// Writes the frames to a new file. Existing files stay as they are, so undo,
/// duplicated objects and saved projects keep the frames they refer to.
fn save_beside(set: &FrameSet, frames: &[usize], path: &Path, tag: &str) -> Result<PathBuf, String> {
    let next = free_path(path, tag);
    set.save(frames, &next)?;
    Ok(next)
}

/// Adds frames of `set` to the frames in `target` and rebuilds both scans.
fn join(
    set: &FrameSet, path: &Path, chosen: &[usize], others: &[usize], target: (u64, &Path, Pose), keep: bool,
) -> Result<FrameResult, String> {
    let (id, target, motion) = target;
    let base = FrameSet::open(target)?;
    let mut all = FrameSet::new(*base.layout()).map_err(|e| e.to_string())?;
    all.append(&base, &(0..base.len()).collect::<Vec<_>>(), &Pose::identity())?;
    all.append(set, chosen, &motion)?;
    let everything: Vec<usize> = (0..all.len()).collect();
    let mesh = all.fuse(&everything)?;
    let rest = if keep {
        None
    } else if others.is_empty() {
        Some(None)
    } else {
        Some(Some((set.fuse(others)?, save_beside(set, others, path, "edit")?)))
    };
    let path = save_beside(&all, &everything, target, "edit")?;
    Ok(FrameResult::Joined { target: id, mesh, path, rest })
}

/// What a repair achieved, in one line.
fn summary(name: &str, done: &volpe_cli::reconstruct::repair::Repaired) -> String {
    let (used, all) = done.used.iter().fold((0, 0), |sum, n| (sum.0 + n.0, sum.1 + n.1));
    let share = |v: f64| format!("{:.1}%", v * 100.0);
    format!("{name}: {}", crate::lang::say("{} of {} frames used, recorded twice {} before and {} now", &[&used, &all, &share(done.before), &share(done.after)]))
}

/// Visible scans that can become one from their frames.
pub fn mergeable(s: &State) -> Vec<usize> {
    let shown: Vec<usize> = (0..s.layers.len()).filter(|&i| s.layer_visible(&s.layers[i])).collect();
    if shown.len() >= 2 && shown.iter().all(|&i| s.layers[i].frames.is_some()) { shown } else { Vec::new() }
}

/// Builds one scan from all frames of the visible ones, where they now stand.
pub fn merge(s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    let shown = mergeable(s);
    if shown.is_empty() || s.align.busy {
        return;
    }
    let sources: Vec<Source> = shown.iter().filter_map(|&i| {
        Some(Source { frames: s.layers[i].frames.clone()?, place: Some(s.layers[i].pose()) })
    }).collect();
    let from: Vec<u64> = shown.iter().map(|&i| s.layers[i].id()).collect();
    let name = s.t("Merge from frames", "Unione dai fotogrammi");
    s.align.busy = true;
    s.align.status = s.t("Merging the frames, this takes a few minutes...", "Unione dei fotogrammi in corso, richiede alcuni minuti...").into();
    worker::spawn(tx.clone(), ctx.clone(), move || {
        let run = || -> Result<FrameResult, String> {
            let done = repair(&sources, None, &|_| ())?;
            let all: Vec<usize> = (0..done.set.len()).collect();
            let path = save_beside(&done.set, &all, &sources[done.base].frames, "merged")?;
            let text = summary(name, &done);
            Ok(FrameResult::Merged { place: sources[done.base].place.unwrap_or_default(), mesh: done.mesh, path, from, text })
        };
        WorkerMsg::Frames(u64::MAX, run())
    });
}

/// Opens the list for the selected object when it changed.
fn follow_selection(s: &mut State) {
    let current = s.active_layer.and_then(|i| s.layers.get(i));
    let wanted = current.and_then(|l| l.frames.clone().map(|p| (l.id(), p)));
    let same = match (&s.frames, &wanted) {
        (Some(open), Some((id, path))) => open.layer == *id && open.path == *path,
        (None, None) => true,
        _ => false,
    };
    if same || s.frames.as_ref().is_some_and(|f| f.busy) {
        return;
    }
    s.frames = None;
    s.view.frame_cloud = None;
    s.view.dirty = true;
    let Some((layer, path)) = wanted else { return };
    match FrameSet::open(&path) {
        Ok(set) => {
            let infos: Vec<_> = (0..set.len()).filter_map(|i| set.info(i)).collect();
            s.frames = Some(FrameEditor {
                layer, path, ticked: vec![true; infos.len()], infos, set: Arc::new(Mutex::new(set)),
                shown: None, keys_only: false, busy: false, status: String::new(),
            });
        }
        Err(e) => {
            s.status = e;
            if let Some(l) = s.active_layer.and_then(|i| s.layers.get_mut(i)) {
                l.frames = None;
            }
        }
    }
}

pub fn ui(ui: &mut egui::Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    follow_selection(s);
    let t = Theme::of(ui);
    let texts = [
        s.t("Realign", "Riallinea"), s.t("Rebuild without the others", "Ricostruisci senza gli altri"),
        s.t("Copy to a new object", "Copia in un nuovo oggetto"), s.t("Move to a new object", "Sposta in un nuovo oggetto"),
        s.t("Main views only", "Solo viste principali"), s.t("main view", "vista principale"), s.t("Frame", "Fotogramma"),
    ];
    let to_scan = [s.t("Copy to scan", "Copia nella scansione"), s.t("Move to scan", "Sposta nella scansione")];
    let targets: Vec<(u64, String, PathBuf, Pose)> = s.layers.iter().enumerate().filter(|(i, _)| Some(*i) != s.active_layer)
        .filter_map(|(_, l)| Some((l.id(), l.name.clone(), l.frames.clone()?, l.pose()))).collect();
    let place = s.active_layer.and_then(|i| s.layers.get(i)).map_or(Pose::identity(), |l| l.pose());
    let pick = [s.t("All", "Tutti"), s.t("None", "Nessuno"), s.t("Invert", "Inverti"), s.t("Main views", "Viste principali")];
    let in_use = s.t("frames in use", "fotogrammi in uso");
    let s_repair = s.t("Repair scan", "Ripara scansione");
    let repair_note = s.t("For an object that was recorded twice: every frame is put in place again. Takes one or two minutes.",
        "Per un oggetto registrato due volte: ogni fotogramma viene rimesso al suo posto. Richiede uno o due minuti.");
    let repairing = s.t("Repairing, this takes one or two minutes...", "Riparazione in corso, richiede uno o due minuti...");
    let working = s.t("Rebuilding...", "Ricostruzione in corso...");
    let Some(f) = &mut s.frames else {
        theme::note(ui, s.t("Select a scan made with Volpe Studio. Its frames are kept in a file next to it.",
            "Seleziona una scansione fatta con Volpe Studio. I suoi fotogrammi sono in un file accanto ad essa."));
        return;
    };
    ui.horizontal(|ui| {
        if f.busy {
            ui.spinner();
        }
        ui.vertical(|ui| super::status(ui, &f.status));
    });
    let count = f.ticked.iter().filter(|t| **t).count();
    ui.label(egui::RichText::new(format!("{count} / {} {in_use}", f.infos.len())).font(theme::strong(15.0)));
    ui.horizontal(|ui| {
        for (i, label) in pick.into_iter().enumerate() {
            if ui.small_button(label).clicked() {
                for (tick, info) in f.ticked.iter_mut().zip(&f.infos) {
                    *tick = [true, false, !*tick, info.key][i];
                }
            }
        }
    });
    ui.checkbox(&mut f.keys_only, texts[4]);
    let mut show = None;
    let visible: Vec<usize> = (0..f.infos.len()).filter(|&i| !f.keys_only || f.infos[i].key).collect();
    egui::ScrollArea::vertical().id_salt("frame-list").max_height(210.0).auto_shrink([false, true])
        .show_rows(ui, 26.0, visible.len(), |ui, rows| {
            for &i in &visible[rows] {
                ui.horizontal(|ui| {
                    ui.checkbox(&mut f.ticked[i], "");
                    let info = &f.infos[i];
                    let key = if info.key { format!("   {}", texts[5]) } else { String::new() };
                    let text = format!("{} {}   {}{key}", texts[6], i + 1, grouped(info.samples));
                    let color = if f.ticked[i] { t.text } else { t.weak };
                    if ui.add(egui::Button::selectable(f.shown == Some(i), egui::RichText::new(text).color(color)).truncate()).clicked() {
                        show = Some(if f.shown == Some(i) { None } else { Some(i) });
                    }
                });
            }
        });
    if let Some(next) = show {
        f.shown = next;
        s.view.frame_cloud = next.and_then(|i| {
            let cloud = f.set.lock().unwrap_or_else(|e| e.into_inner()).cloud(i, 25_000).ok()?;
            Some(volpe_mesh::tools::transform(&Mesh { positions: cloud.points, ..Mesh::default() }, &place))
        });
        s.view.dirty = true;
    }
    ui.add_space(6.0);
    let chosen: Vec<usize> = (0..f.ticked.len()).filter(|&i| f.ticked[i]).collect();
    let others: Vec<usize> = (0..f.ticked.len()).filter(|&i| !f.ticked[i]).collect();
    let mut action = None;
    let mut joined = None;
    if theme::secondary(ui, s_repair, egui::vec2(ui.available_width(), 34.0), !f.busy && f.infos.len() >= 12).clicked() {
        action = Some(4);
    }
    theme::note(ui, repair_note);
    ui.add_enabled_ui(!f.busy && !chosen.is_empty(), |ui| {
        ui.horizontal_wrapped(|ui| {
            for (i, usable) in [chosen.len() >= 3, !others.is_empty(), true, !others.is_empty()].into_iter().enumerate() {
                if ui.add_enabled(usable, egui::Button::new(texts[i])).clicked() {
                    action = Some(i);
                }
            }
            for (label, keep) in to_scan.into_iter().zip([true, false]).filter(|_| !targets.is_empty()) {
                ui.menu_button(label, |ui| {
                    for (i, (_, name, ..)) in targets.iter().enumerate() {
                        if ui.button(name).clicked() {
                            joined = Some((i, keep));
                            ui.close();
                        }
                    }
                });
            }
        });
    });
    if let Some((index, keep)) = joined {
        f.busy = true;
        f.status = working.into();
        let (layer, set, path) = (f.layer, f.set.clone(), f.path.clone());
        let (id, _, target, pose) = targets[index].clone();
        // From the target scan to the world, then into this scan.
        let motion = place.inverse().compose(&pose);
        worker::spawn(tx.clone(), ctx.clone(), move || {
            let set = set.lock().unwrap_or_else(|e| e.into_inner());
            WorkerMsg::Frames(layer, join(&set, &path, &chosen, &others, (id, &target, motion), keep))
        });
        return;
    }
    let Some(action) = action else { return };
    f.busy = true;
    f.status = working.into();
    let (layer, set, path) = (f.layer, f.set.clone(), f.path.clone());
    if action == 4 {
        f.status = repairing.into();
        worker::spawn(tx.clone(), ctx.clone(), move || {
            let run = || -> Result<FrameResult, String> {
                let done = repair(&[Source { frames: path.clone(), place: None }], None, &|_| ())?;
                let all: Vec<usize> = (0..done.set.len()).collect();
                let next = save_beside(&done.set, &all, &path, "edit")?;
                let text = summary(s_repair, &done);
                Ok(FrameResult::Surface(done.mesh, next, text))
            };
            WorkerMsg::Frames(layer, run())
        });
        return;
    }
    let log = texts[action].to_owned();
    let result = move || -> Result<FrameResult, String> {
        let mut set = set.lock().unwrap_or_else(|e| e.into_inner());
        let everything: Vec<usize> = (0..set.len()).collect();
        match action {
            0 => {
                // With every frame at hand all views can move together.
                let all = if others.is_empty() { set.settle()? } else { None };
                let (moved, mean) = match all {
                    Some((_, after)) => (chosen.len(), after),
                    None => set.realign(&chosen, 2)?,
                };
                let mesh = set.fuse(&chosen)?;
                let next = save_beside(&set, &everything, &path, "edit")?;
                Ok(FrameResult::Surface(mesh, next, format!("{log}: {moved}, {mean:.3} mm")))
            }
            1 => {
                let mesh = set.fuse(&chosen)?;
                let next = save_beside(&set, &chosen, &path, "edit")?;
                Ok(FrameResult::Surface(mesh, next, log))
            }
            _ => {
                let mesh = set.fuse(&chosen)?;
                let rest = if action == 3 {
                    let mesh = set.fuse(&others)?;
                    Some((mesh, save_beside(&set, &others, &path, "edit")?))
                } else {
                    None
                };
                let part = save_beside(&set, &chosen, &path, "part")?;
                Ok(FrameResult::Part { mesh, path: part, rest })
            }
        }
    };
    worker::spawn(tx.clone(), ctx.clone(), move || WorkerMsg::Frames(layer, result()));
}

/// Applies a finished frame operation to the scene.
pub fn finished(s: &mut State, layer: u64, result: Result<FrameResult, String>) {
    let merging = layer == u64::MAX;
    if merging {
        s.align.busy = false;
    }
    let status = match result {
        Err(e) => crate::lang::any(&e).into_owned(),
        Ok(done) => {
            let index = s.layers.iter().position(|l| l.id() == layer);
            let name = index.map(|i| s.layers[i].name.clone()).unwrap_or_default();
            let text = match done {
                FrameResult::Surface(mesh, path, text) => {
                    s.replace_scans(vec![(layer, Some((mesh, path)))]);
                    text
                }
                FrameResult::Part { mesh, path, rest } => {
                    if rest.is_some() {
                        s.replace_scans(vec![(layer, rest)]);
                    }
                    let place = s.layers.iter().find(|l| l.id() == layer).map_or(Pose::identity(), |l| l.pose());
                    s.add_layer(format!("{name} {}", s.t("part", "parte")), mesh, None);
                    if let Some(l) = s.active_layer.and_then(|i| s.layers.get_mut(i)) {
                        l.frames = Some(path);
                    }
                    s.place_new_layer(place);
                    s.t("Split frames", "Separazione fotogrammi").to_owned()
                }
                FrameResult::Merged { mesh, path, place, from, text } => {
                    s.add_layer(s.t("Merged scan", "Scansione unita").to_owned(), mesh, None);
                    if let Some(l) = s.active_layer.and_then(|i| s.layers.get_mut(i)) {
                        l.frames = Some(path);
                    }
                    s.place_new_layer(place);
                    // The originals stay in the list, out of sight.
                    for i in 0..s.layers.len() {
                        if from.contains(&s.layers[i].id()) {
                            s.layers[i].visible = false;
                        }
                    }
                    s.view.dirty = true;
                    text
                }
                FrameResult::Joined { target, mesh, path, rest } => {
                    let mut scans = vec![(target, Some((mesh, path)))];
                    scans.extend(rest.map(|rest| (layer, rest)));
                    s.replace_scans(scans);
                    if s.active_layer.is_none() {
                        if let Some(i) = s.layers.iter().position(|l| l.id() == target) {
                            s.select_layer(i);
                        }
                    }
                    s.t("Joined frames", "Unione fotogrammi").to_owned()
                }
            };
            s.log(text.clone());
            text
        }
    };
    if merging {
        s.align.status = status;
        return;
    }
    s.frames = None;
    follow_selection(s);
    if let Some(f) = &mut s.frames {
        f.status = status;
    } else {
        s.status = status;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn edited_frames_never_reuse_an_existing_file() {
        let dir = std::env::temp_dir().join(format!("volpe-frames-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let first = free_path(&dir.join("a.frames"), "edit");
        assert_eq!(first, dir.join("a_edit1.frames"));
        std::fs::write(&first, b"x").unwrap();
        assert_eq!(free_path(&first, "edit"), dir.join("a_edit2.frames"));
        assert_eq!(free_path(&first, "part"), dir.join("a_part1.frames"));
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
