//! Scan to Model: a window beside the views that reads a placed scan for its storeys, its walls and its roofs (`scan_levels`,
//! `scan_walls`, `scan_roofs`, on a thread of their own with progress and Cancel), lists what they propose least sure first, and lets the
//! user keep or drop each (A, R, N; Shift+A keeps every sure one) while the plan shows them over the scan. What was kept is
//! built by `scan_accept`, one undo step, without reading the scan again ([scan to model](../../docs/areas/scan-to-model.md)).

use std::sync::Arc;
use std::sync::mpsc::{Receiver, TryRecvError, channel};
use std::time::{Duration, Instant};

use bimcraft_core::engine::Session;
use bimcraft_core::model::{Element, Id};
use bimcraft_core::progress::{CANCELLED, Progress};
use bimcraft_i18n::msg;
use egui::{Align2, Color32, Context, FontId, Key, Modifiers, Painter, ProgressBar, RichText, Stroke, vec2};
use serde_json::{Value, json};

use crate::lang::{t, tf};
use crate::style::pal;
use crate::{BimApp, Sheet};

/// How sure a proposal must be for Shift+A (Accept Sure) to keep it.
pub(crate) const SURE: f64 = 0.8;

/// The steps, as the window's tabs.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Step {
    Storeys,
    Walls,
    Roofs,
    Terrain,
    /// Doors and windows in the walls built: `scan_openings`.
    Openings,
    /// Floors the walls built close in: `scan_floors`.
    Floors,
    /// The rooms' ceilings: `scan_ceilings`.
    Ceilings,
    /// The stairs between the storeys, and their wells: `scan_stairs`.
    Stairs,
    /// How far what was built stands from the scan: `scan_deviation`.
    Check,
}

/// What the user said of a proposal.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Choice {
    Open,
    Accept,
    Reject,
    /// Built already.
    Made,
}

/// What the assistant made of a proposed wall (Check with the Assistant).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Verdict {
    Wall,
    Not,
    Unsure,
}

/// Check with the Assistant, asked: on which level's walls, and where in the chat's log its message begins, so the verdict is
/// read from the answer to it and not from an earlier one.
pub(crate) struct Review {
    level: Id,
    from: usize,
}

/// A storey `scan_levels` proposed.
#[derive(Clone, Debug)]
pub(crate) struct StoreyRow {
    pub(crate) elevation: f64,
    pub(crate) height: Option<f64>,
    pub(crate) area: f64,
    pub(crate) confidence: f64,
    pub(crate) reasons: Vec<String>,
    /// The level standing there already.
    pub(crate) level: Option<Id>,
    pub(crate) choice: Choice,
}

/// A wall `scan_walls` proposed.
#[derive(Clone, Debug)]
pub(crate) struct WallRow {
    pub(crate) key: u64,
    pub(crate) from: [f64; 2],
    pub(crate) to: [f64; 2],
    pub(crate) length: f64,
    pub(crate) thickness: f64,
    pub(crate) faces: u64,
    pub(crate) confidence: f64,
    pub(crate) reasons: Vec<String>,
    pub(crate) choice: Choice,
    /// A column standing free, not a wall: drawn from `from` to `to` (its width, along its angle) `thickness` deep, or round
    /// `length` across.
    pub(crate) column: Option<ColumnShape>,
    /// What the assistant said of it, when asked.
    pub(crate) ai: Option<Verdict>,
    /// A slanted wall's lean from upright, degrees (0 upright), its foot's and top's elevations, and where it bends from
    /// upright to slanted, if it does: an attic's knee wall and lining.
    pub(crate) slant: f64,
    pub(crate) rise: Option<(f64, f64)>,
    pub(crate) bend: Option<f64>,
}

/// A roof `scan_roofs` proposed.
#[derive(Clone, Debug)]
pub(crate) struct RoofRow {
    pub(crate) key: u64,
    pub(crate) kind: String,
    /// Its outline in plan, and each corner's height where it's raised to its planes (none for a roof by its slopes).
    pub(crate) boundary: Vec<[f64; 2]>,
    pub(crate) heights: Vec<f64>,
    /// The lines it folds along, each end's height with it.
    pub(crate) folds: Vec<[[f64; 3]; 2]>,
    pub(crate) eave: f64,
    pub(crate) area: f64,
    pub(crate) slope: f64,
    pub(crate) confidence: f64,
    pub(crate) reasons: Vec<String>,
    pub(crate) choice: Choice,
    /// The roof as `scan_roofs` replied it, which `scan_accept` builds.
    pub(crate) proposal: Value,
}

impl RoofRow {
    /// Its corners in 3D: at their heights, or a roof by its slopes at its eaves.
    pub(crate) fn corners(&self) -> Vec<[f64; 3]> {
        self.boundary.iter().enumerate().map(|(i, c)| [c[0], c[1], self.heights.get(i).copied().unwrap_or(self.eave)]).collect()
    }

    /// The middle of its outline's corners.
    fn middle(&self) -> [f64; 2] {
        let n = self.boundary.len().max(1) as f64;
        let (x, y) = self.boundary.iter().fold((0.0, 0.0), |a, c| (a.0 + c[0], a.1 + c[1]));
        [x / n, y / n]
    }
}

/// The ground `scan_terrain` found: one row, the toposolid it would build.
#[derive(Clone, Debug)]
pub(crate) struct TerrainRow {
    /// Its survey points and the outline round them.
    pub(crate) points: Vec<[f64; 3]>,
    pub(crate) boundary: Vec<[f64; 2]>,
    pub(crate) area: f64,
    /// The ground's lowest and highest.
    pub(crate) low: f64,
    pub(crate) high: f64,
    /// The cells left out: under roofs nothing is seen under, and standing over the ground.
    pub(crate) under_roofs: u64,
    pub(crate) above: u64,
    pub(crate) choice: Choice,
    /// The terrain as `scan_terrain` replied it, which `scan_accept` builds.
    pub(crate) proposal: Value,
}

/// A door or a window `scan_openings` proposed in a wall of the model.
#[derive(Clone, Debug)]
pub(crate) struct OpeningRow {
    pub(crate) key: u64,
    pub(crate) wall: Id,
    pub(crate) door: bool,
    pub(crate) at: [f64; 2],
    pub(crate) width: f64,
    pub(crate) height: f64,
    pub(crate) sill: f64,
    pub(crate) confidence: f64,
    pub(crate) reasons: Vec<String>,
    pub(crate) choice: Choice,
    /// The opening as `scan_openings` replied it, which `scan_accept` builds.
    pub(crate) proposal: Value,
}

/// `scan_openings`' reply as rows, least sure first (as it replies them).
pub(crate) fn opening_rows(r: &Value) -> Vec<OpeningRow> {
    r["openings"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|o| {
            Some(OpeningRow {
                key: o["key"].as_u64().unwrap_or(0),
                wall: o["wall"].as_u64()?,
                door: o["kind"] == json!("door"),
                at: xy(o, "at"),
                width: f(o, "width"),
                height: f(o, "height"),
                sill: f(o, "sill"),
                confidence: f(o, "confidence"),
                reasons: reasons(o),
                choice: Choice::Open,
                proposal: o.clone(),
            })
        })
        .collect()
}

/// A floor `scan_floors` proposed on a level.
#[derive(Clone, Debug)]
pub(crate) struct FloorRow {
    pub(crate) key: u64,
    pub(crate) level: Id,
    /// Its top's height over the level.
    pub(crate) offset: f64,
    pub(crate) boundary: Vec<[f64; 2]>,
    pub(crate) area: f64,
    pub(crate) seen: f64,
    pub(crate) confidence: f64,
    pub(crate) reasons: Vec<String>,
    pub(crate) choice: Choice,
    /// The floor as `scan_floors` replied it, which `scan_accept` builds.
    pub(crate) proposal: Value,
}

impl FloorRow {
    fn middle(&self) -> [f64; 2] {
        let n = self.boundary.len().max(1) as f64;
        let (x, y) = self.boundary.iter().fold((0.0, 0.0), |a, c| (a.0 + c[0], a.1 + c[1]));
        [x / n, y / n]
    }
}

/// `scan_floors`' reply as rows, least sure first (as it replies them).
pub(crate) fn floor_rows(r: &Value) -> Vec<FloorRow> {
    sheet_rows(r, "floors")
}

/// `scan_floors`' or `scan_ceilings`' reply (its list under `list`) as rows, least sure first.
fn sheet_rows(r: &Value, list: &str) -> Vec<FloorRow> {
    r[list]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|v| {
            let boundary: Vec<[f64; 2]> = v
                .get("boundary")
                .or_else(|| v.get("outline"))
                .and_then(Value::as_array)?
                .iter()
                .filter_map(|q| match q.as_array().map(Vec::as_slice) {
                    Some([x, y]) => Some([x.as_f64()?, y.as_f64()?]),
                    _ => None,
                })
                .collect();
            Some(FloorRow {
                key: v["key"].as_u64().unwrap_or(0),
                level: v["level"].as_u64()?,
                offset: f(v, "offset"),
                boundary,
                area: f(v, "area"),
                seen: f(v, "seen"),
                confidence: f(v, "confidence"),
                reasons: reasons(v),
                choice: Choice::Open,
                proposal: v.clone(),
            })
        })
        .collect()
}

/// What `scan_deviation` said of the model: its summary, the rows to look at, and points to draw coloured by distance.
#[derive(Clone, Debug, Default)]
pub(crate) struct CheckReport {
    pub(crate) points: u64,
    pub(crate) coverage: f64,
    pub(crate) median: f64,
    /// Each band (mm) and the share of the points near the model within it.
    pub(crate) bands: Vec<(f64, f64)>,
    pub(crate) rows: Vec<CheckRow>,
    /// Points, each with its distance, or none where the model has nothing near.
    pub(crate) sample: Vec<([f64; 3], Option<f64>)>,
}

/// An element standing off its scan, or a place the scan shows and the model lacks.
#[derive(Clone, Debug)]
pub(crate) struct CheckRow {
    /// The element; none for a place the model lacks.
    pub(crate) id: Option<Id>,
    /// Its category, or what the place seems to be (`ground`, `flat`, `other`).
    pub(crate) kind: String,
    pub(crate) points: u64,
    pub(crate) median: f64,
    pub(crate) mean: f64,
    /// The box of its points.
    pub(crate) min: [f64; 3],
    pub(crate) max: [f64; 3],
}

/// `scan_deviation`'s reply as a report: the elements off first, most off first, then the places the model lacks, largest
/// first (the ground last).
pub(crate) fn check_report(r: &Value) -> CheckReport {
    let p3 = |v: &Value| -> Option<[f64; 3]> {
        match v.as_array().map(Vec::as_slice) {
            Some([x, y, z]) => Some([x.as_f64()?, y.as_f64()?, z.as_f64()?]),
            _ => None,
        }
    };
    let mut off: Vec<CheckRow> = r["elements"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|e| e["off"] == json!(true))
        .map(|e| CheckRow {
            id: e["id"].as_u64(),
            kind: e["category"].as_str().unwrap_or_default().to_string(),
            points: e["points"].as_u64().unwrap_or(0),
            median: f(e, "median"),
            mean: f(e, "mean"),
            min: p3(&e["min"]).unwrap_or_default(),
            max: p3(&e["max"]).unwrap_or_default(),
        })
        .collect();
    off.sort_by(|a, b| b.median.total_cmp(&a.median));
    let mut missing: Vec<CheckRow> = r["missing"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|x| {
            Some(CheckRow {
                id: None,
                kind: x["kind"].as_str().unwrap_or("other").to_string(),
                points: x["points"].as_u64().unwrap_or(0),
                median: 0.0,
                mean: 0.0,
                min: p3(&x["min"])?,
                max: p3(&x["max"])?,
            })
        })
        .collect();
    missing.sort_by_key(|x| (x.kind == "ground", std::cmp::Reverse(x.points)));
    off.extend(missing);
    let sample = r["sample"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|q| {
            let a = q.as_array()?;
            Some(([a.first()?.as_f64()?, a.get(1)?.as_f64()?, a.get(2)?.as_f64()?], a.get(3).and_then(Value::as_f64)))
        })
        .collect();
    CheckReport {
        points: r["points"].as_u64().unwrap_or(0),
        coverage: f(r, "coverage"),
        median: f(r, "median"),
        bands: r["bands"].as_array().into_iter().flatten().map(|b| (f(b, "within"), f(b, "share"))).collect(),
        rows: off,
        sample,
    }
}

/// A point's colour by how far it stands from the model: green within 10 mm, yellow within 20, orange within 50, red
/// further, and magenta where the model has nothing near.
pub(crate) fn distance_ink(d: Option<f64>) -> Color32 {
    match d.map(f64::abs) {
        Some(d) if d <= 10.0 => Color32::from_rgb(40, 170, 80),
        Some(d) if d <= 20.0 => Color32::from_rgb(200, 200, 40),
        Some(d) if d <= 50.0 => Color32::from_rgb(240, 140, 20),
        Some(_) => Color32::from_rgb(220, 40, 40),
        None => Color32::from_rgb(200, 40, 200),
    }
}

/// A place's or an element's kind, in words to translate.
fn check_kind(kind: &str) -> &'static str {
    match kind {
        "ground" => msg!("Ground the model lacks"),
        "flat" => msg!("Floor or ceiling the model lacks"),
        "other" => msg!("Something the model lacks"),
        "wall" => msg!("Wall"),
        "roof" => msg!("Roof"),
        "column" => msg!("Column"),
        "floor" => msg!("Floor"),
        "toposolid" => msg!("Toposolid"),
        _ => msg!("Element"),
    }
}

/// What makes a proposed column, as `scan_accept` takes it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct ColumnShape {
    pub(crate) at: [f64; 2],
    pub(crate) angle: f64,
    pub(crate) round: bool,
}

/// A scan read on a thread of its own.
pub(crate) struct ScanJob {
    step: Step,
    pub(crate) progress: Arc<Progress>,
    answer: Receiver<Result<Value, String>>,
    since: Instant,
}

/// Model the Whole Building: the steps still to run, each found on a thread of its own and its sure proposals built before
/// the next; the walls level by level, once the storeys are.
pub(crate) struct Auto {
    pub(crate) queue: std::collections::VecDeque<(Step, Option<Id>)>,
    pub(crate) made: usize,
    pub(crate) since: Instant,
    /// A step's proposals came in: build the sure, go on.
    pub(crate) ready: bool,
    /// The step that came in failed: nothing of it to build.
    pub(crate) failed: bool,
    /// What the steps that failed said.
    pub(crate) errors: Vec<String>,
}

/// The Scan to Model window's state.
pub(crate) struct ScanToModel {
    pub(crate) cloud: Option<Id>,
    pub(crate) step: Step,
    pub(crate) storeys: Vec<StoreyRow>,
    /// The level the walls are found on, and were found on.
    pub(crate) level: Option<Id>,
    pub(crate) walls_level: Option<Id>,
    pub(crate) walls: Vec<WallRow>,
    pub(crate) roofs: Vec<RoofRow>,
    pub(crate) terrain: Vec<TerrainRow>,
    pub(crate) openings: Vec<OpeningRow>,
    pub(crate) floors: Vec<FloorRow>,
    pub(crate) ceilings: Vec<FloorRow>,
    /// The stairs, each as its outline (its proposal holds the rest).
    pub(crate) stairs: Vec<FloorRow>,
    pub(crate) check: Option<CheckReport>,
    /// How tall the walls are built: the storey's ceiling less its floor, as `scan_walls` said.
    pub(crate) height: f64,
    /// The row the keys act on.
    pub(crate) current: Option<usize>,
    /// The current row was picked in a view: the list scrolls to it.
    pub(crate) reveal: bool,
    pub(crate) job: Option<ScanJob>,
    pub(crate) message: Option<(String, bool)>,
    /// Create Levels deletes the project's other levels, but for those something stands on.
    pub(crate) replace_levels: bool,
    /// Create Roofs attaches the tops of the walls that reach up to them (on by default).
    pub(crate) attach_walls: bool,
    /// Model the Whole Building, while it runs.
    pub(crate) auto: Option<Auto>,
    /// The walls modelled already that the last Find Walls found standing off the scan.
    pub(crate) modelled_off: Vec<Id>,
    /// Check with the Assistant, while its answer is awaited.
    pub(crate) review: Option<Review>,
    /// The walls the assistant said no proposal lies on: each one's ends.
    pub(crate) missed: Vec<[[f64; 2]; 2]>,
}

impl ScanToModel {
    fn new(app: &BimApp) -> ScanToModel {
        let cloud = clouds(&app.session.model).first().map(|c| c.0);
        let level = app.plan_level().or_else(|| app.session.model.levels().first().map(|l| l.0));
        ScanToModel {
            cloud,
            step: Step::Storeys,
            storeys: Vec::new(),
            level,
            walls_level: None,
            walls: Vec::new(),
            roofs: Vec::new(),
            terrain: Vec::new(),
            openings: Vec::new(),
            floors: Vec::new(),
            ceilings: Vec::new(),
            stairs: Vec::new(),
            check: None,
            height: 2700.0,
            current: None,
            reveal: false,
            job: None,
            message: None,
            replace_levels: false,
            attach_walls: true,
            auto: None,
            modelled_off: Vec::new(),
            review: None,
            missed: Vec::new(),
        }
    }

    /// Makes row `i` the current one, as a click on its proposal in a view does, and scrolls the list to it.
    pub(crate) fn pick(&mut self, i: usize) {
        self.current = Some(i);
        self.reveal = true;
    }

    /// The rows of the step shown: how many, and each one's choice.
    fn choices(&self) -> Vec<Choice> {
        self.choices_of(self.step)
    }

    /// The floors or, in the Ceilings or the Stairs step, the ceilings or the stairs.
    pub(crate) fn slabs(&self) -> &[FloorRow] {
        match self.step {
            Step::Ceilings => &self.ceilings,
            Step::Stairs => &self.stairs,
            _ => &self.floors,
        }
    }

    /// The rows of `step`: each one's choice.
    pub(crate) fn choices_of(&self, step: Step) -> Vec<Choice> {
        match step {
            Step::Storeys => self.storeys.iter().map(|s| s.choice).collect(),
            Step::Walls => self.walls.iter().map(|w| w.choice).collect(),
            Step::Roofs => self.roofs.iter().map(|r| r.choice).collect(),
            Step::Terrain => self.terrain.iter().map(|r| r.choice).collect(),
            Step::Openings => self.openings.iter().map(|o| o.choice).collect(),
            Step::Floors => self.floors.iter().map(|o| o.choice).collect(),
            Step::Ceilings => self.ceilings.iter().map(|o| o.choice).collect(),
            Step::Stairs => self.stairs.iter().map(|o| o.choice).collect(),
            Step::Check => Vec::new(),
        }
    }

    fn set(&mut self, i: usize, c: Choice) {
        let row = match self.step {
            Step::Storeys => self.storeys.get_mut(i).map(|s| &mut s.choice),
            Step::Walls => self.walls.get_mut(i).map(|w| &mut w.choice),
            Step::Roofs => self.roofs.get_mut(i).map(|r| &mut r.choice),
            Step::Terrain => self.terrain.get_mut(i).map(|r| &mut r.choice),
            Step::Openings => self.openings.get_mut(i).map(|o| &mut o.choice),
            Step::Floors => self.floors.get_mut(i).map(|o| &mut o.choice),
            Step::Ceilings => self.ceilings.get_mut(i).map(|o| &mut o.choice),
            Step::Stairs => self.stairs.get_mut(i).map(|o| &mut o.choice),
            Step::Check => None,
        };
        if let Some(choice) = row.filter(|c| **c != Choice::Made) {
            *choice = c;
        }
    }

    /// The next row after `i` still open, or after it at all.
    fn next(&self, i: usize) -> Option<usize> {
        let choices = self.choices();
        let n = choices.len();
        (1..=n).map(|k| (i + k) % n).find(|&j| choices[j] == Choice::Open).or_else(|| (i + 1 < n).then_some(i + 1))
    }

    /// A, R or N on the current row: keep it, drop it, or leave it; the next open row is current after.
    pub(crate) fn decide(&mut self, c: Option<Choice>) {
        let Some(i) = self.current else {
            self.current = self.choices().iter().position(|c| *c == Choice::Open);
            return;
        };
        if let Some(c) = c {
            self.set(i, c);
        }
        self.current = self.next(i).or(Some(i));
    }

    /// Accept All: every open row kept; those dropped stay dropped.
    pub(crate) fn accept_all(&mut self) {
        let choices = self.choices();
        for (i, c) in choices.iter().enumerate() {
            if *c == Choice::Open {
                self.set(i, Choice::Accept);
            }
        }
    }

    /// Follow the Assistant: each open wall it called a wall kept, each it called none dropped; the unsure, and what the user
    /// decided, stay as they are.
    pub(crate) fn follow_assistant(&mut self) {
        for w in self.walls.iter_mut().filter(|w| w.choice == Choice::Open) {
            match w.ai {
                Some(Verdict::Wall) => w.choice = Choice::Accept,
                Some(Verdict::Not) => w.choice = Choice::Reject,
                _ => {}
            }
        }
    }

    /// Shift+A: every open row at least `SURE` kept.
    pub(crate) fn accept_sure(&mut self) {
        let sure: Vec<usize> = match self.step {
            Step::Storeys => self.storeys.iter().enumerate().filter(|(_, s)| s.confidence >= SURE).map(|(i, _)| i).collect(),
            Step::Walls => self.walls.iter().enumerate().filter(|(_, w)| w.confidence >= SURE).map(|(i, _)| i).collect(),
            Step::Roofs => self.roofs.iter().enumerate().filter(|(_, r)| r.confidence >= SURE).map(|(i, _)| i).collect(),
            Step::Terrain => (0..self.terrain.len()).collect(),
            Step::Openings => self.openings.iter().enumerate().filter(|(_, o)| o.confidence >= SURE).map(|(i, _)| i).collect(),
            Step::Floors | Step::Ceilings | Step::Stairs => {
                self.slabs().iter().enumerate().filter(|(_, o)| o.confidence >= SURE).map(|(i, _)| i).collect()
            }
            Step::Check => Vec::new(),
        };
        let choices = self.choices();
        for i in sure {
            if choices[i] == Choice::Open {
                self.set(i, Choice::Accept);
            }
        }
    }
}

/// The scans placed in the project: each one's id and name.
fn clouds(m: &bimcraft_core::model::Model) -> Vec<(Id, String)> {
    m.elements
        .iter()
        .filter_map(|(id, e)| match e {
            Element::PointCloud(pc) => Some((*id, pc.cloud.clone())),
            _ => None,
        })
        .collect()
}

fn f(v: &Value, k: &str) -> f64 {
    v.get(k).and_then(Value::as_f64).unwrap_or(0.0)
}

fn xy(v: &Value, k: &str) -> [f64; 2] {
    match v.get(k).and_then(Value::as_array).map(Vec::as_slice) {
        Some([x, y]) => [x.as_f64().unwrap_or(0.0), y.as_f64().unwrap_or(0.0)],
        _ => [0.0, 0.0],
    }
}

fn reasons(v: &Value) -> Vec<String> {
    v.get("reasons").and_then(Value::as_array).into_iter().flatten().filter_map(Value::as_str).map(str::to_string).collect()
}

/// `scan_levels`' reply as rows.
pub(crate) fn storey_rows(r: &Value) -> Vec<StoreyRow> {
    r["storeys"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|s| StoreyRow {
            elevation: f(s, "elevation"),
            height: s.get("height").and_then(Value::as_f64),
            area: f(s, "area"),
            confidence: f(s, "confidence"),
            reasons: reasons(s),
            level: s.get("level").and_then(Value::as_u64),
            // Where a level stands already it is kept, so Delete the other levels spares it; the user may drop it still.
            choice: if s.get("level").and_then(Value::as_u64).is_some() { Choice::Accept } else { Choice::Open },
        })
        .collect()
}

/// A wall kept, as `scan_accept` builds it: a slanted one with its lean, its foot, top and bend.
fn wall_kept(w: &WallRow) -> Value {
    let mut v = json!({"from": w.from, "to": w.to, "thickness": w.thickness});
    if let Some((bottom, top)) = w.rise.filter(|_| w.slant != 0.0) {
        v["slant"] = json!(w.slant);
        v["bottom"] = json!(bottom);
        v["top"] = json!(top);
        if let Some(bend) = w.bend {
            v["bend"] = json!(bend);
        }
    }
    v
}

/// `scan_walls`' reply as rows, least sure first.
pub(crate) fn wall_rows(r: &Value) -> Vec<WallRow> {
    let mut rows: Vec<WallRow> = r["walls"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|w| WallRow {
            key: w.get("key").and_then(Value::as_u64).unwrap_or(0),
            from: xy(w, "from"),
            to: xy(w, "to"),
            length: f(w, "length"),
            thickness: f(w, "thickness"),
            faces: w.get("faces").and_then(Value::as_u64).unwrap_or(0),
            confidence: f(w, "confidence"),
            reasons: reasons(w),
            choice: Choice::Open,
            column: None,
            ai: None,
            slant: w.get("slant").and_then(Value::as_f64).unwrap_or(0.0),
            rise: w.get("bottom").and_then(Value::as_f64).zip(w.get("top").and_then(Value::as_f64)),
            bend: w.get("bend").and_then(Value::as_f64),
        })
        .collect();
    // The columns, as walls their width long and their depth thick, along their angle.
    rows.extend(r["columns"].as_array().into_iter().flatten().map(|k| {
        let (at, width, angle) = (xy(k, "at"), f(k, "width"), f(k, "angle"));
        let (sin, cos) = angle.to_radians().sin_cos();
        let half = [cos * width / 2.0, sin * width / 2.0];
        WallRow {
            key: k.get("key").and_then(Value::as_u64).unwrap_or(0),
            from: [at[0] - half[0], at[1] - half[1]],
            to: [at[0] + half[0], at[1] + half[1]],
            length: width,
            thickness: f(k, "depth"),
            faces: 0,
            confidence: f(k, "confidence"),
            reasons: reasons(k),
            choice: Choice::Open,
            column: Some(ColumnShape { at, angle, round: k.get("round").and_then(Value::as_bool).unwrap_or(false) }),
            ai: None,
            slant: 0.0,
            rise: None,
            bend: None,
        }
    }));
    rows.sort_by(|a, b| a.confidence.total_cmp(&b.confidence).then(b.length.total_cmp(&a.length)));
    rows
}

/// `scan_roofs`' reply as rows, least sure first.
pub(crate) fn roof_rows(r: &Value) -> Vec<RoofRow> {
    let point = |v: &Value| -> Option<Vec<f64>> { v.as_array()?.iter().map(Value::as_f64).collect() };
    let mut rows: Vec<RoofRow> = r["roofs"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|x| RoofRow {
            key: x.get("key").and_then(Value::as_u64).unwrap_or(0),
            kind: x.get("kind").and_then(Value::as_str).unwrap_or_default().to_string(),
            boundary: x["boundary"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(|c| match point(c).as_deref() {
                    Some([x, y]) => Some([*x, *y]),
                    _ => None,
                })
                .collect(),
            heights: x["heights"].as_array().into_iter().flatten().filter_map(Value::as_f64).collect(),
            folds: x["folds"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(|f| match f.as_array().map(Vec::as_slice) {
                    Some([a, b]) => match (point(a).as_deref(), point(b).as_deref()) {
                        (Some(&[ax, ay, az]), Some(&[bx, by, bz])) => Some([[ax, ay, az], [bx, by, bz]]),
                        _ => None,
                    },
                    _ => None,
                })
                .collect(),
            eave: f(x, "eave"),
            area: f(x, "area"),
            slope: f(x, "slope"),
            confidence: f(x, "confidence"),
            reasons: reasons(x),
            choice: Choice::Open,
            proposal: x.clone(),
        })
        .collect();
    rows.sort_by(|a, b| a.confidence.total_cmp(&b.confidence).then(b.area.total_cmp(&a.area)));
    rows
}

/// `scan_terrain`'s reply as its one row.
pub(crate) fn terrain_rows(r: &Value) -> Vec<TerrainRow> {
    let t = &r["terrain"];
    let nums = |v: &Value| -> Option<Vec<f64>> { v.as_array()?.iter().map(Value::as_f64).collect() };
    let points: Vec<[f64; 3]> = t["points"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|q| match nums(q).as_deref() {
            Some(&[x, y, z]) => Some([x, y, z]),
            _ => None,
        })
        .collect();
    let boundary: Vec<[f64; 2]> = t["boundary"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|q| match nums(q).as_deref() {
            Some(&[x, y]) => Some([x, y]),
            _ => None,
        })
        .collect();
    if points.is_empty() {
        return Vec::new();
    }
    let ground = nums(&r["ground"]).unwrap_or_default();
    vec![TerrainRow {
        points,
        boundary,
        area: f(r, "area_m2"),
        low: ground.first().copied().unwrap_or(0.0),
        high: ground.get(1).copied().unwrap_or(0.0),
        under_roofs: r["under_roofs"].as_u64().unwrap_or(0),
        above: r["above"].as_u64().unwrap_or(0),
        choice: Choice::Open,
        proposal: t.clone(),
    }]
}

/// A proposal's colour on the plan: kept green, dropped grey, open by how sure it is.
pub(crate) fn ink(choice: Choice, confidence: f64) -> Color32 {
    match choice {
        Choice::Accept => Color32::from_rgb(40, 170, 80),
        Choice::Reject => Color32::from_rgba_unmultiplied(140, 140, 140, 90),
        Choice::Made => Color32::from_rgba_unmultiplied(40, 170, 80, 60),
        Choice::Open if confidence >= SURE => Color32::from_rgb(30, 120, 230),
        Choice::Open if confidence >= 0.5 => Color32::from_rgb(235, 160, 20),
        Choice::Open => Color32::from_rgb(220, 50, 50),
    }
}

/// A roof's kind, as `scan_roofs` names it, in words to translate.
fn roof_kind(kind: &str) -> &'static str {
    match kind {
        "flat" => msg!("Flat"),
        "shed" => msg!("Shed"),
        "gable" => msg!("Gable"),
        "hip" => msg!("Hip"),
        _ => msg!("Complex"),
    }
}

fn choice_word(c: Choice) -> &'static str {
    match c {
        Choice::Open => msg!("To review"),
        Choice::Accept => msg!("Keep"),
        Choice::Reject => msg!("Drop"),
        Choice::Made => msg!("Made"),
    }
}

/// A small filled circle of `colour`, as the plan's and the 3D view's dots are: the font has no ●.
fn dot(ui: &mut egui::Ui, colour: Color32) {
    let (rect, _) = ui.allocate_exact_size(vec2(10.0, 10.0), egui::Sense::hover());
    ui.painter().circle_filled(rect.center(), 4.5, colour);
}

/// How sure a finder is of a row, in words: "85% sure".
fn sure(confidence: f64) -> String {
    tf("{}% sure", &[&format!("{:.0}", confidence * 100.0)])
}

/// What a step's tab says of it besides its name: running, how many rows are left to review, or all decided (✓).
fn step_mark(d: &ScanToModel, step: Step) -> String {
    if d.job.as_ref().is_some_and(|j| j.step == step) {
        return " …".to_string();
    }
    if step == Step::Check {
        return if d.check.is_some() { " ✓".to_string() } else { String::new() };
    }
    let c = d.choices_of(step);
    let open = c.iter().filter(|c| **c == Choice::Open).count();
    match (c.is_empty(), open) {
        (true, _) => String::new(),
        (false, 0) => " ✓".to_string(),
        (false, n) => format!(" · {n}"),
    }
}

impl BimApp {
    /// Insert > Scan to Model, opened; one already open stays as it is.
    pub(crate) fn open_scan_to_model(&mut self) {
        if self.scan_to_model.is_none() {
            self.scan_to_model = Some(ScanToModel::new(self));
        }
    }

    /// Starts `scan_levels` or `scan_walls` on a thread of its own.
    pub(crate) fn scan_find(&mut self, d: &mut ScanToModel, step: Step) {
        let Some(cloud) = d.cloud else {
            d.message = Some((t("Place a scan first: Insert > Point Cloud.").to_string(), true));
            return;
        };
        let (id, params) = match step {
            Step::Storeys => ("scan_levels", json!({"cloud": cloud})),
            Step::Walls => match d.level {
                Some(level) => ("scan_walls", json!({"cloud": cloud, "level": level})),
                None => {
                    d.message = Some((t("Pick the level to find walls on.").to_string(), true));
                    return;
                }
            },
            Step::Roofs => ("scan_roofs", json!({"cloud": cloud})),
            Step::Terrain => ("scan_terrain", json!({"cloud": cloud})),
            Step::Openings => ("scan_openings", json!({"cloud": cloud})),
            Step::Floors => ("scan_floors", json!({"cloud": cloud})),
            Step::Ceilings => ("scan_ceilings", json!({"cloud": cloud})),
            Step::Stairs => ("scan_stairs", json!({"cloud": cloud})),
            Step::Check => ("scan_deviation", json!({"cloud": cloud})),
        };
        let progress = Arc::new(Progress::new());
        let (send, answer) = channel();
        let (model, path, dir, watched) =
            (Arc::clone(&self.session.model), self.session.path.clone(), self.session.index_dir.clone(), Arc::clone(&progress));
        let spawned = std::thread::Builder::new().name("scan to model".into()).spawn(move || {
            let _ = send.send(Session::propose_ahead(model, path, dir, id, &params, Some(watched)));
        });
        match spawned {
            Ok(_) => {
                d.job = Some(ScanJob { step, progress, answer, since: Instant::now() });
                d.message = None;
            }
            Err(e) => d.message = Some((e.to_string(), true)),
        }
    }

    /// Takes a finished read's proposals.
    fn scan_poll(&mut self, ctx: &Context, d: &mut ScanToModel) {
        let Some(job) = &d.job else { return };
        let answer = match job.answer.try_recv() {
            Ok(a) => a,
            Err(TryRecvError::Empty) => {
                ctx.request_repaint_after(Duration::from_millis(100));
                return;
            }
            Err(TryRecvError::Disconnected) => Err("the read stopped without an answer".to_string()),
        };
        let Some(job) = d.job.take() else { return };
        match answer {
            Ok(r) => match job.step {
                Step::Storeys => {
                    d.storeys = storey_rows(&r);
                    d.current = d.storeys.iter().position(|s| s.choice == Choice::Open);
                    let n = d.storeys.len();
                    d.message =
                        Some((tf("{} storeys found in {} s.", &[&n.to_string(), &job.since.elapsed().as_secs().to_string()]), false));
                }
                Step::Walls => {
                    d.walls = wall_rows(&r);
                    d.walls_level = d.level;
                    // What the assistant said was of the walls found before.
                    (d.review, d.missed) = (None, Vec::new());
                    d.height = (f(&r, "top") - f(&r, "base")).max(100.0);
                    d.current = (!d.walls.is_empty()).then_some(0);
                    let n = d.walls.len();
                    let modelled = r["modelled"].as_array().cloned().unwrap_or_default();
                    d.modelled_off = modelled.iter().filter(|m| m["snap"] == json!(true)).filter_map(|m| m["id"].as_u64()).collect();
                    let mut text = tf("{} walls found in {} s.", &[&n.to_string(), &job.since.elapsed().as_secs().to_string()]);
                    if !modelled.is_empty() {
                        text.push(' ');
                        text.push_str(&tf(
                            "{} modelled already left out ({} of them off the scan).",
                            &[&modelled.len().to_string(), &d.modelled_off.len().to_string()],
                        ));
                    }
                    d.message = Some((text, false));
                }
                Step::Roofs => {
                    d.roofs = roof_rows(&r);
                    d.current = (!d.roofs.is_empty()).then_some(0);
                    let n = d.roofs.len();
                    d.message = Some((tf("{} roofs found in {} s.", &[&n.to_string(), &job.since.elapsed().as_secs().to_string()]), false));
                }
                Step::Terrain if r["terrain"].is_null() => {
                    d.terrain = Vec::new();
                    d.current = None;
                    d.message = Some((t("The project has a toposolid already: none proposed.").to_string(), false));
                }
                Step::Terrain => {
                    d.terrain = terrain_rows(&r);
                    d.current = (!d.terrain.is_empty()).then_some(0);
                    let n = d.terrain.first().map_or(0, |t| t.points.len());
                    d.message =
                        Some((tf("{} ground points found in {} s.", &[&n.to_string(), &job.since.elapsed().as_secs().to_string()]), false));
                }
                Step::Openings => {
                    d.openings = opening_rows(&r);
                    d.current = (!d.openings.is_empty()).then_some(0);
                    let n = d.openings.len();
                    d.message = Some((
                        tf("{} doors and windows found in {} s.", &[&n.to_string(), &job.since.elapsed().as_secs().to_string()]),
                        false,
                    ));
                }
                Step::Floors => {
                    d.floors = floor_rows(&r);
                    d.current = (!d.floors.is_empty()).then_some(0);
                    let n = d.floors.len();
                    d.message =
                        Some((tf("{} floors found in {} s.", &[&n.to_string(), &job.since.elapsed().as_secs().to_string()]), false));
                }
                Step::Ceilings => {
                    d.ceilings = sheet_rows(&r, "ceilings");
                    d.current = (!d.ceilings.is_empty()).then_some(0);
                    let n = d.ceilings.len();
                    d.message =
                        Some((tf("{} ceilings found in {} s.", &[&n.to_string(), &job.since.elapsed().as_secs().to_string()]), false));
                }
                Step::Stairs => {
                    d.stairs = sheet_rows(&r, "stairs");
                    d.current = (!d.stairs.is_empty()).then_some(0);
                    let n = d.stairs.len();
                    d.message =
                        Some((tf("{} stairs found in {} s.", &[&n.to_string(), &job.since.elapsed().as_secs().to_string()]), false));
                }
                Step::Check => {
                    let report = check_report(&r);
                    d.current = None;
                    d.message = Some((
                        tf("{} points measured in {} s.", &[&report.points.to_string(), &job.since.elapsed().as_secs().to_string()]),
                        false,
                    ));
                    d.check = Some(report);
                }
            },
            Err(e) => {
                let cancelled = e.ends_with(CANCELLED);
                let e = if cancelled { t("Cancelled.").to_string() } else { e };
                d.message = Some((e.clone(), true));
                match &mut d.auto {
                    Some(_) if cancelled => d.auto = None,
                    Some(a) => {
                        a.errors.push(e);
                        a.failed = true;
                        a.ready = true;
                    }
                    None => {}
                }
                return;
            }
        }
        if let Some(a) = &mut d.auto {
            a.ready = true;
        }
    }

    /// Snap to Scan: walls (those selected, or those modelled that stand off) put on the faces the scan shows of them, in one
    /// undo step.
    pub(crate) fn scan_snap(&mut self, d: &mut ScanToModel, ids: Vec<Id>) {
        let Some(cloud) = d.cloud else { return };
        if ids.is_empty() {
            return;
        }
        d.message = Some(match self.exec("scan_snap", &json!({"cloud": cloud, "ids": ids})) {
            Ok(r) => {
                let moved = r["walls"].as_array().map_or(0, |w| w.iter().filter(|w| w["changed"] == json!(true)).count());
                let fit = r["walls"].as_array().map_or(0, Vec::len) - moved;
                let skipped = r["skipped"].as_array().map_or(0, Vec::len);
                (
                    tf(
                        "Snapped to the scan: {} moved, {} fit already, {} left as they were (no faces in the scan, or curved, slanted or pinned).",
                        &[&moved.to_string(), &fit.to_string(), &skipped.to_string()],
                    ),
                    false,
                )
            }
            Err(e) => (e, true),
        });
    }

    /// Model the Whole Building: starts with the storeys.
    pub(crate) fn scan_auto_start(&mut self, d: &mut ScanToModel) {
        let queue = [Step::Storeys, Step::Roofs, Step::Floors, Step::Ceilings, Step::Stairs, Step::Openings, Step::Terrain, Step::Check]
            .map(|s| (s, None))
            .into();
        d.auto = Some(Auto { queue, made: 0, since: Instant::now(), ready: false, failed: false, errors: Vec::new() });
        self.scan_auto_next(d);
    }

    /// Model the Whole Building: the step whose proposals came in has its sure built, and the next starts.
    fn scan_auto_step(&mut self, d: &mut ScanToModel) {
        let Some(a) = &mut d.auto else { return };
        a.ready = false;
        let failed = std::mem::take(&mut a.failed);
        if d.step != Step::Check && !failed {
            d.accept_sure();
            if d.choices().contains(&Choice::Accept) {
                let made = self.scan_create(d);
                if let Some(a) = &mut d.auto {
                    a.made += made;
                }
                if let (Some((e, true)), Some(a)) = (&d.message, &mut d.auto) {
                    a.errors.push(e.clone());
                }
            }
        }
        // Once the storeys stand, the walls of each level, lowest first, before the roofs.
        if d.step == Step::Storeys {
            let mut levels: Vec<(Id, f64)> = self.session.model.levels().into_iter().map(|(id, l)| (id, l.elevation)).collect();
            levels.sort_by(|a, b| b.1.total_cmp(&a.1));
            if let Some(a) = &mut d.auto {
                for (level, _) in levels {
                    a.queue.push_front((Step::Walls, Some(level)));
                }
            }
        }
        self.scan_auto_next(d);
    }

    /// Model the Whole Building: the next step found, or, all done, what was made said.
    fn scan_auto_next(&mut self, d: &mut ScanToModel) {
        let Some((step, level)) = d.auto.as_mut().and_then(|a| a.queue.pop_front()) else {
            if let Some(a) = d.auto.take() {
                let mut text = tf(
                    "Whole building: {} made in {} s. What it was less sure of is left to review in its step: the number on each tab.",
                    &[&a.made.to_string(), &a.since.elapsed().as_secs().to_string()],
                );
                for e in &a.errors {
                    text.push(' ');
                    text.push_str(e);
                }
                d.message = Some((text, false));
            }
            return;
        };
        d.step = step;
        d.current = None;
        if level.is_some() {
            d.level = level;
        }
        self.scan_find(d, step);
        if d.job.is_none() {
            d.auto = None;
        }
    }

    /// Builds what was kept of the step shown: one `scan_accept`, one undo step. How many it made.
    pub(crate) fn scan_create(&mut self, d: &mut ScanToModel) -> usize {
        let params = match d.step {
            Step::Storeys => {
                let levels: Vec<f64> = d.storeys.iter().filter(|s| s.choice == Choice::Accept).map(|s| s.elevation).collect();
                json!({"levels": levels, "replace_levels": d.replace_levels})
            }
            Step::Walls => {
                let kept = || d.walls.iter().filter(|w| w.choice == Choice::Accept);
                let walls: Vec<Value> = kept().filter(|w| w.column.is_none()).map(wall_kept).collect();
                let columns: Vec<Value> = kept()
                    .filter_map(|w| {
                        let k = w.column?;
                        Some(json!({"at": k.at, "width": w.length, "depth": w.thickness, "angle": k.angle, "round": k.round}))
                    })
                    .collect();
                json!({"walls": walls, "columns": columns, "level": d.walls_level, "height": d.height})
            }
            Step::Roofs => {
                let roofs: Vec<&Value> = d.roofs.iter().filter(|r| r.choice == Choice::Accept).map(|r| &r.proposal).collect();
                json!({"roofs": roofs, "attach": d.attach_walls})
            }
            Step::Terrain => match d.terrain.iter().find(|r| r.choice == Choice::Accept) {
                Some(r) => json!({"terrain": r.proposal}),
                None => return 0,
            },
            Step::Openings => {
                let kept: Vec<&Value> = d.openings.iter().filter(|o| o.choice == Choice::Accept).map(|o| &o.proposal).collect();
                json!({"openings": kept})
            }
            Step::Floors => {
                let kept: Vec<&Value> = d.floors.iter().filter(|o| o.choice == Choice::Accept).map(|o| &o.proposal).collect();
                json!({"floors": kept})
            }
            Step::Ceilings => {
                let kept: Vec<&Value> = d.ceilings.iter().filter(|o| o.choice == Choice::Accept).map(|o| &o.proposal).collect();
                json!({"ceilings": kept})
            }
            Step::Stairs => {
                let kept: Vec<&Value> = d.stairs.iter().filter(|o| o.choice == Choice::Accept).map(|o| &o.proposal).collect();
                json!({"stairs": kept})
            }
            Step::Check => return 0,
        };
        match self.exec("scan_accept", &params) {
            Ok(r) => {
                let made = r["made"].as_array().map_or(0, Vec::len);
                match d.step {
                    Step::Storeys => {
                        for s in d.storeys.iter_mut().filter(|s| s.choice == Choice::Accept) {
                            s.choice = Choice::Made;
                            s.level = bimcraft_core::scan_model::level_at(&self.session.model, s.elevation);
                        }
                        if d.level.is_none() {
                            d.level = d.storeys.iter().find_map(|s| s.level);
                        }
                    }
                    Step::Walls => d.walls.iter_mut().filter(|w| w.choice == Choice::Accept).for_each(|w| w.choice = Choice::Made),
                    Step::Roofs => d.roofs.iter_mut().filter(|r| r.choice == Choice::Accept).for_each(|r| r.choice = Choice::Made),
                    Step::Terrain => d.terrain.iter_mut().filter(|r| r.choice == Choice::Accept).for_each(|r| r.choice = Choice::Made),
                    Step::Openings => d.openings.iter_mut().filter(|o| o.choice == Choice::Accept).for_each(|o| o.choice = Choice::Made),
                    Step::Floors => d.floors.iter_mut().filter(|o| o.choice == Choice::Accept).for_each(|o| o.choice = Choice::Made),
                    Step::Ceilings => d.ceilings.iter_mut().filter(|o| o.choice == Choice::Accept).for_each(|o| o.choice = Choice::Made),
                    Step::Stairs => d.stairs.iter_mut().filter(|o| o.choice == Choice::Accept).for_each(|o| o.choice = Choice::Made),
                    Step::Check => {}
                }
                let mut text = tf("{} made, one undo step.", &[&made.to_string()]);
                if let Some(deleted) = r["deleted"].as_array().filter(|d| !d.is_empty()) {
                    text.push(' ');
                    text.push_str(&tf("{} levels deleted.", &[&deleted.len().to_string()]));
                }
                for k in r["kept"].as_array().into_iter().flatten() {
                    let (name, why) = (k["name"].as_str().unwrap_or_default(), k["why"].as_str().unwrap_or_default());
                    text.push(' ');
                    text.push_str(&tf("{} kept: {}.", &[name, why]));
                }
                if let Some(attached) = r["attached"].as_array().filter(|a| !a.is_empty()) {
                    text.push(' ');
                    text.push_str(&tf("{} walls attached to them.", &[&attached.len().to_string()]));
                }
                d.message = Some((text, false));
                made
            }
            Err(e) => {
                d.message = Some((e, true));
                0
            }
        }
    }

    /// Shows the current roof: the 3D view turning about it, at its eaves, or the plan shown centred on it.
    fn scan_show_roof(&mut self, d: &ScanToModel) {
        let Some(r) = d.current.and_then(|i| d.roofs.get(i)) else { return };
        let m = r.middle();
        if self.sheet == Sheet::View3D {
            if let Some(cam) = self.orbit.camera.as_mut() {
                cam.target = [m[0], m[1], r.eave];
            }
            return;
        }
        if let Some(key) = self.plan_key() {
            self.canvas.centre(key, bimcraft_core::geom::P2(m[0], m[1]));
        }
    }

    /// Shows the current floor: the plan of its level centred on it, or the 3D view turning about it.
    fn scan_show_floor(&mut self, d: &ScanToModel) {
        let Some(o) = d.current.and_then(|i| d.slabs().get(i)) else { return };
        let at = o.middle();
        if self.sheet == Sheet::View3D {
            let z = self.session.model.elevation(o.level) + o.offset;
            if let Some(cam) = self.orbit.camera.as_mut() {
                cam.target = [at[0], at[1], z];
            }
            return;
        }
        if self.plan_level() != Some(o.level) {
            self.open_sheet(Sheet::Plan(o.level));
        }
        let key = self.plan_key().unwrap_or(o.level);
        self.canvas.centre(key, bimcraft_core::geom::P2(at[0], at[1]));
    }

    /// Shows the current opening: the plan of its wall's level centred on it, or the 3D view turning about it.
    fn scan_show_opening(&mut self, d: &ScanToModel) {
        let Some(o) = d.current.and_then(|i| d.openings.get(i)) else { return };
        let m = Arc::clone(&self.session.model);
        let Some(Element::Wall(w)) = m.elements.get(o.wall) else { return };
        if self.sheet == Sheet::View3D {
            if let Some(cam) = self.orbit.camera.as_mut() {
                cam.target = [o.at[0], o.at[1], m.base_z(w) + o.sill + o.height / 2.0];
            }
            return;
        }
        let Some(level) = m.elements.id(w.level) else { return };
        if self.plan_level() != Some(level) {
            self.open_sheet(Sheet::Plan(level));
        }
        let key = self.plan_key().unwrap_or(level);
        self.canvas.centre(key, bimcraft_core::geom::P2(o.at[0], o.at[1]));
    }

    /// Shows the current row of the check: an element selected and shown in the plan it stands in, or the 3D view turning about
    /// it; a place the model lacks, centred on.
    fn scan_show_check(&mut self, d: &ScanToModel) {
        let Some(r) = d.current.and_then(|i| d.check.as_ref()?.rows.get(i)) else { return };
        let middle = |lo: [f64; 3], hi: [f64; 3]| -> [f64; 3] { std::array::from_fn(|k| (lo[k] + hi[k]) / 2.0) };
        let at = match r.id {
            Some(id) => {
                self.selection.clear();
                self.selection.push(id);
                let m = Arc::clone(&self.session.model);
                if self.sheet != Sheet::View3D
                    && let Some((level, [lo, hi])) = bimcraft_core::inquiry::shown(&m, &[id])
                {
                    self.open_sheet(Sheet::Plan(level));
                    self.canvas.show(level, lo, hi);
                    return;
                }
                middle(r.min, r.max)
            }
            None => middle(r.min, r.max),
        };
        if self.sheet == Sheet::View3D {
            if let Some(cam) = self.orbit.camera.as_mut() {
                cam.target = at;
            }
            return;
        }
        if let Some(key) = self.plan_key() {
            self.canvas.centre(key, bimcraft_core::geom::P2(at[0], at[1]));
        }
    }

    /// Shows the current wall: the plan of its level, centred on it.
    fn scan_show(&mut self, d: &ScanToModel) {
        let (Some(level), Some(w)) = (d.walls_level, d.current.and_then(|i| d.walls.get(i))) else { return };
        // In the 3D view, it stays there and turns about the proposal, half way up it.
        if self.sheet == Sheet::View3D {
            if let Some(cam) = self.orbit.camera.as_mut() {
                let z = self.session.model.elevation(level) + d.height / 2.0;
                cam.target = [(w.from[0] + w.to[0]) / 2.0, (w.from[1] + w.to[1]) / 2.0, z];
            }
            return;
        }
        if self.plan_level() != Some(level) {
            self.open_sheet(Sheet::Plan(level));
        }
        let key = self.plan_key().unwrap_or(level);
        self.canvas.centre(key, bimcraft_core::geom::P2((w.from[0] + w.to[0]) / 2.0, (w.from[1] + w.to[1]) / 2.0));
    }

    /// Check with the Assistant: the palette opens with the message that asks the model to sort the walls found, and sends it
    /// when the user agreed to send to this provider before (else the palette's Agree and send does, as for any message). The
    /// model's verdict is read when it has answered ([`BimApp::scan_review_poll`]).
    fn scan_review(&mut self, ctx: &Context, d: &mut ScanToModel) {
        let (Some(cloud), Some(level)) = (d.cloud, d.walls_level) else { return };
        if self.assistant.chat.is_none() {
            d.message = Some((t("The assistant has no network in this window.").to_string(), true));
            return;
        }
        let name = self.session.model.levels().into_iter().find(|l| l.0 == level).map(|l| l.1.name.clone()).unwrap_or_default();
        self.show_palette(crate::dock::Palette::Assistant, true);
        let from = self.assistant.log().len();
        self.assistant.input = bimcraft_assistant::review::walls_prompt(cloud, level, &name);
        d.review = Some(Review { level, from });
        let agreed = self.assistant.agreed.contains(self.assistant.provider.key());
        if agreed {
            self.send_assistant(ctx);
        }
        let mut text = if agreed {
            t("The assistant is looking at the walls: its answer is in the Assistant palette.").to_string()
        } else {
            t("Read what goes to the provider in the Assistant palette, then press Agree and send.").to_string()
        };
        if !self.assistant.pictures {
            text.push(' ');
            text.push_str(t("It can't see the scan until Pictures is on in Settings > Assistant: it judges from the numbers alone."));
        }
        d.message = Some((text, false));
    }

    /// Reads the assistant's verdict on the walls once it has answered the message Check with the Assistant sent: each row's,
    /// and the walls it says were missed.
    fn scan_review_poll(&mut self, d: &mut ScanToModel) {
        let Some(review) = &d.review else { return };
        if self.assistant.busy() {
            return;
        }
        let log = self.assistant.log();
        let tail = log.get(review.from..).unwrap_or_default();
        // Not sent yet: the user hasn't agreed (it waits for them), or it couldn't go (no key, no model: the palette says why).
        let Some(asked) = tail.iter().position(|l| matches!(l, bimcraft_assistant::Line::You(_))) else {
            if tail.iter().any(|l| matches!(l, bimcraft_assistant::Line::Note(_))) {
                d.review = None;
                d.message = Some((t("The message didn't go: the Assistant palette says why.").to_string(), true));
            }
            return;
        };
        let said: String = tail[asked..]
            .iter()
            .filter_map(|l| match l {
                bimcraft_assistant::Line::Says(s) => Some(s.as_str()),
                _ => None,
            })
            .collect::<Vec<_>>()
            .join("\n");
        let level = review.level;
        d.review = None;
        if d.walls_level != Some(level) {
            return;
        }
        let Some(v) = bimcraft_assistant::review::walls_verdict(&said) else {
            d.message = Some((t("The assistant gave no verdict: its answer is in the Assistant palette.").to_string(), true));
            return;
        };
        for w in &mut d.walls {
            w.ai = if v.real.contains(&w.key) {
                Some(Verdict::Wall)
            } else if v.not.contains(&w.key) {
                Some(Verdict::Not)
            } else if v.unsure.contains(&w.key) {
                Some(Verdict::Unsure)
            } else {
                None
            };
        }
        let count = |x: Verdict| d.walls.iter().filter(|w| w.ai == Some(x)).count().to_string();
        let counts = [count(Verdict::Wall), count(Verdict::Not), count(Verdict::Unsure)];
        d.missed = v.missed;
        let laid = self.scan_lay_missed(d, level);
        d.message = Some((
            tf(
                "The assistant: {} walls, {} not walls, {} unsure, {} walls no proposal lies on, {} of them laid on the scan.",
                &[&counts[0], &counts[1], &counts[2], &d.missed.len().to_string(), &laid.to_string()],
            ),
            false,
        ));
    }

    /// Each wall the assistant says no proposal lies on, laid on the scan's faces along its line (`scan_fit`) and offered as
    /// a row of its own, open: the assistant found it, the scan placed it, the user decides. How many were laid.
    fn scan_lay_missed(&mut self, d: &mut ScanToModel, level: Id) -> usize {
        let Some(cloud) = d.cloud else { return 0 };
        let top = self.session.model.elevation(self.session.model.guid(level)) + d.height;
        let mut key = d.walls.iter().map(|w| w.key).max().unwrap_or(0);
        let mut laid = 0;
        for [from, to] in d.missed.clone() {
            let Ok(r) = self.exec("scan_fit", &json!({"cloud": cloud, "level": level, "from": from, "to": to, "top": top})) else {
                continue;
            };
            if r["wall"].is_null() {
                continue;
            }
            key += 1;
            let mut w = r["wall"].clone();
            w["key"] = json!(key);
            let Some(mut row) = wall_rows(&json!({"walls": [w]})).pop() else { continue };
            row.ai = Some(Verdict::Wall);
            row.reasons.push(t("proposed by the assistant, where no proposal lay").to_string());
            d.walls.push(row);
            laid += 1;
        }
        laid
    }

    /// Insert > Scan to Model: a window beside the views.
    pub(crate) fn scan_to_model_window(&mut self, ctx: &Context) {
        let Some(mut d) = self.scan_to_model.take() else { return };
        self.scan_poll(ctx, &mut d);
        self.scan_review_poll(&mut d);
        if d.auto.as_ref().is_some_and(|a| a.ready) {
            self.scan_auto_step(&mut d);
        }
        let mut whole = false;
        let mut snap = false;
        let mut snap_off = false;
        let mut review = false;
        let mut open = true;
        let mut create = false;
        let mut find = None;
        let mut show = false;
        let shown = egui::Window::new(t("Scan to Model"))
            .id(egui::Id::new("scan-to-model"))
            .open(&mut open)
            .resizable(true)
            .default_width(560.0)
            // Under the ribbon, over the palettes on the left: the plan and the ribbon stay in sight.
            .default_pos(egui::pos2(ctx.content_rect().left() + 16.0, ctx.content_rect().top() + 190.0))
            .min_size(vec2(380.0, 120.0))
            .show(ctx, |ui| {
                let m = Arc::clone(&self.session.model);
                let scans = clouds(&m);
                ui.horizontal(|ui| {
                    ui.label(t("Scan:"));
                    let name = d.cloud.and_then(|c| scans.iter().find(|s| s.0 == c)).map_or_else(|| t("None").to_string(), |s| s.1.clone());
                    egui::ComboBox::from_id_salt("scan-cloud").selected_text(name).show_ui(ui, |ui| {
                        for (id, name) in &scans {
                            ui.selectable_value(&mut d.cloud, Some(*id), name);
                        }
                    });
                });
                let running = d.auto.is_some();
                ui.horizontal(|ui| {
                    let primary = egui::Button::new(RichText::new(t("Model the Whole Building")).strong().color(Color32::WHITE))
                        .fill(pal().accent);
                    if ui
                        .add_enabled(d.cloud.is_some() && d.job.is_none() && !running, primary)
                        .on_hover_text(t("Runs every step in turn, builds what each is sure of (80% or more) and leaves the rest for you to review in its step; then checks the model against the scan. What is modelled already stays: only what is missing is added."))
                        .on_disabled_hover_text(t("Pick a scan first."))
                        .clicked()
                    {
                        whole = true;
                    }
                    if running {
                        ui.label(RichText::new(t("Modelling the whole building…")).color(pal().muted));
                    }
                });
                let fresh = [Step::Storeys, Step::Walls, Step::Roofs, Step::Terrain, Step::Openings, Step::Floors, Step::Ceilings, Step::Stairs]
                    .iter()
                    .all(|s| d.choices_of(*s).is_empty())
                    && d.check.is_none()
                    && d.job.is_none();
                if fresh {
                    ui.label(
                        RichText::new(t("Or go step by step: Find, then review each proposal on the plan (A keeps, R drops, N goes on), then Create. A step's tab counts what is left to review."))
                            .small()
                            .color(pal().muted),
                    );
                }
                ui.horizontal(|ui| {
                    for (step, label) in [
                        (Step::Storeys, msg!("1 Storeys")),
                        (Step::Walls, msg!("2 Walls")),
                        (Step::Roofs, msg!("3 Roofs")),
                        (Step::Terrain, msg!("4 Terrain")),
                        (Step::Openings, msg!("5 Openings")),
                        (Step::Floors, msg!("6 Floors")),
                        (Step::Ceilings, msg!("7 Ceilings")),
                        (Step::Stairs, msg!("8 Stairs")),
                        (Step::Check, msg!("9 Check")),
                    ] {
                        if ui.selectable_label(d.step == step, format!("{}{}", t(label), step_mark(&d, step))).clicked() && d.step != step {
                            d.step = step;
                            d.current = None;
                        }
                    }
                });
                ui.separator();
                if d.step == Step::Walls {
                    ui.horizontal(|ui| {
                        ui.label(t("Level:"));
                        let levels = m.levels();
                        let name = d
                            .level
                            .and_then(|l| levels.iter().find(|x| x.0 == l))
                            .map_or_else(|| t("None").to_string(), |l| l.1.name.clone());
                        egui::ComboBox::from_id_salt("scan-level").selected_text(name).show_ui(ui, |ui| {
                            for (id, l) in &levels {
                                ui.selectable_value(&mut d.level, Some(*id), format!("{} ({})", l.name, m.units.with_unit(l.elevation)));
                            }
                        });
                    });
                    ui.horizontal(|ui| {
                        let walls = self.selection.iter().filter(|id| self.session.model.wall(**id).is_some()).count();
                        if ui
                            .add_enabled(d.cloud.is_some() && d.job.is_none() && !running && walls > 0, egui::Button::new(t("Snap Selected Walls to the Scan")))
                            .on_hover_text(t("Puts the walls selected on the faces the scan shows of them: moved across, turned a little and as thick as the scan shows, the walls joined to them following."))
                            .on_disabled_hover_text(t("Select the walls to snap in a view first."))
                            .clicked()
                        {
                            snap = true;
                        }
                        if !d.modelled_off.is_empty()
                            && ui
                                .add_enabled(d.job.is_none() && !running, egui::Button::new(tf("Snap {} Modelled Walls Off the Scan", &[&d.modelled_off.len().to_string()])))
                                .on_hover_text(t("Walls modelled already that stand more than 20 mm off the faces the scan shows."))
                                .clicked()
                        {
                            snap_off = true;
                        }
                    });
                }
                match &d.job {
                    Some(job) => {
                        let (stage, done) = job.progress.now();
                        let words = if stage.is_empty() { t(msg!("Reading the scan")) } else { t(stage) };
                        ui.label(RichText::new(format!("{words} · {} s", job.since.elapsed().as_secs())).color(pal().muted));
                        let bar = match done {
                            Some(f) => ProgressBar::new(f).show_percentage(),
                            None => ProgressBar::new(0.0).animate(true),
                        };
                        ui.horizontal(|ui| {
                            ui.add(bar.desired_width(300.0));
                            if ui.button(t("Cancel")).clicked() {
                                job.progress.cancel();
                            }
                        });
                    }
                    None => {
                        let label = match d.step {
                            Step::Storeys => msg!("Find Storeys"),
                            Step::Walls => msg!("Find Walls"),
                            Step::Roofs => msg!("Find Roofs"),
                            Step::Terrain => msg!("Find Terrain"),
                            Step::Openings => msg!("Find Doors and Windows"),
                            Step::Floors => msg!("Find Floors"),
                            Step::Ceilings => msg!("Find Ceilings"),
                            Step::Stairs => msg!("Find Stairs"),
                            Step::Check => msg!("Check Against the Scan"),
                        };
                        if ui.add_enabled(d.cloud.is_some(), egui::Button::new(t(label))).clicked() {
                            find = Some(d.step);
                        }
                    }
                }
                ui.separator();
                let (rows, open_n, kept) = {
                    let c = d.choices();
                    (c.len(), c.iter().filter(|c| **c == Choice::Open).count(), c.iter().filter(|c| **c == Choice::Accept).count())
                };
                if rows > 0 {
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(tf(
                                "{} proposed · {} to review · {} kept",
                                &[&rows.to_string(), &open_n.to_string(), &kept.to_string()],
                            ))
                            .color(pal().muted),
                        );
                    });
                    ui.horizontal(|ui| {
                        if ui.button(t("Keep (A)")).clicked() {
                            d.decide(Some(Choice::Accept));
                            show = true;
                        }
                        if ui.button(t("Drop (R)")).clicked() {
                            d.decide(Some(Choice::Reject));
                            show = true;
                        }
                        if ui.button(t("Next (N)")).clicked() {
                            d.decide(None);
                            show = true;
                        }
                        if ui.button(t("Keep the Sure (Shift+A)")).clicked() {
                            d.accept_sure();
                        }
                        if ui.button(t("Keep All")).clicked() {
                            d.accept_all();
                        }
                    });
                    if d.step == Step::Walls {
                        ui.horizontal(|ui| {
                            let free = d.job.is_none() && !running && !self.assistant.busy() && self.cowork.is_none();
                            if ui
                                .add_enabled(free && d.walls_level.is_some(), egui::Button::new(t("Check with the Assistant")))
                                .on_hover_text(t("The assistant looks at the scan with these walls drawn over it, part by part, and says of each whether it is a wall. Its answer is a suggestion: Follow the Assistant keeps and drops by it."))
                                .on_disabled_hover_text(t("Wait until the assistant and the scan are done; not in a Co-Work session."))
                                .clicked()
                            {
                                review = true;
                            }
                            if d.review.is_some() {
                                ui.label(RichText::new(t("Waiting for the assistant…")).color(pal().muted));
                            }
                            let said = d.walls.iter().any(|w| w.choice == Choice::Open && matches!(w.ai, Some(Verdict::Wall | Verdict::Not)));
                            if ui
                                .add_enabled(said, egui::Button::new(t("Follow the Assistant")))
                                .on_hover_text(t("Keeps each open wall the assistant called a wall and drops each it called none; the unsure, and what you decided, stay."))
                                .clicked()
                            {
                                d.follow_assistant();
                            }
                        });
                    }
                    if d.step == Step::Storeys {
                        ui.checkbox(&mut d.replace_levels, t("Delete the other levels (those nothing stands on)"))
                            .on_hover_text(t("Kept levels are numbered from the lowest up either way; a level you named keeps its name."));
                    }
                    if d.step == Step::Roofs {
                        ui.checkbox(&mut d.attach_walls, t("Attach the walls under them"))
                            .on_hover_text(t("A wall whose top reaches a roof (a gable's end) follows its underside, as Attach Top does."));
                    }
                    let columns = d.walls.iter().any(|w| w.column.is_some() && w.choice == Choice::Accept);
                    let words = match d.step {
                        Step::Storeys => msg!("Create {} Levels"),
                        Step::Walls if columns => msg!("Create {} Walls and Columns"),
                        Step::Walls => msg!("Create {} Walls"),
                        Step::Roofs => msg!("Create {} Roofs"),
                        Step::Openings => msg!("Create {} Doors and Windows"),
                        Step::Floors => msg!("Create {} Floors"),
                        Step::Ceilings => msg!("Create {} Ceilings"),
                        Step::Stairs => msg!("Create {} Stairs"),
                        Step::Terrain | Step::Check => msg!("Create Terrain"),
                    };
                    let words = if d.step == Step::Terrain { t(words).to_string() } else { tf(words, &[&kept.to_string()]) };
                    if ui.add_enabled(kept > 0 && d.job.is_none(), egui::Button::new(RichText::new(words).strong())).clicked() {
                        create = true;
                    }
                    ui.separator();
                }
                egui::ScrollArea::vertical().auto_shrink([false, true]).max_height(ctx.content_rect().height() * 0.5).show(
                    ui,
                    |ui| match d.step {
                        Step::Storeys => {
                            for (i, s) in d.storeys.iter().enumerate() {
                                let text = format!(
                                    "{}  ·  {} {}  ·  {} m²  ·  {}{}",
                                    m.units.with_unit(s.elevation),
                                    t("height"),
                                    s.height.map_or_else(|| "?".to_string(), |h| m.units.with_unit(h)),
                                    s.area.round(),
                                    sure(s.confidence),
                                    if s.level.is_some() { format!("  ·  {}", t("a level stands there")) } else { String::new() },
                                );
                                let row = ui.horizontal(|ui| {
                                    ui.label(RichText::new(t(choice_word(s.choice))).color(ink(s.choice, s.confidence)).strong());
                                    ui.selectable_label(d.current == Some(i), text)
                                });
                                if row.inner.clicked() {
                                    d.current = Some(i);
                                }
                                if !s.reasons.is_empty() {
                                    ui.label(RichText::new(s.reasons.join("; ")).small().color(pal().muted));
                                }
                            }
                        }
                        Step::Walls => {
                            for (i, w) in d.walls.iter().enumerate() {
                                let text = match w.column {
                                    Some(k) => format!(
                                        "#{}  {} {}  ·  {}",
                                        w.key,
                                        t("Column"),
                                        if k.round {
                                            format!("Ø{}", m.units.with_unit(w.length))
                                        } else {
                                            format!("{} × {}", m.units.with_unit(w.length), m.units.with_unit(w.thickness))
                                        },
                                        sure(w.confidence),
                                    ),
                                    None => format!(
                                        "#{}  {}  ·  {} {}  ·  {} {}  ·  {}{}",
                                        w.key,
                                        m.units.with_unit(w.length),
                                        t("thick"),
                                        m.units.with_unit(w.thickness),
                                        w.faces,
                                        t(if w.faces == 1 { msg!("face") } else { msg!("faces") }),
                                        sure(w.confidence),
                                        if w.slant == 0.0 {
                                            String::new()
                                        } else {
                                            let lean = tf("slanted {}°", &[&w.slant.abs().to_string()]);
                                            match w.bend {
                                                Some(b) => format!("  ·  {}, {}", tf("bends at {}", &[&m.units.with_unit(b)]), lean),
                                                None => format!("  ·  {lean}"),
                                            }
                                        },
                                    ),
                                };
                                let row = ui.horizontal(|ui| {
                                    ui.label(RichText::new(t(choice_word(w.choice))).color(ink(w.choice, w.confidence)).strong());
                                    let r = ui.selectable_label(d.current == Some(i), text);
                                    if let Some(v) = w.ai {
                                        let (word, colour) = match v {
                                            Verdict::Wall => (msg!("AI: wall"), Color32::from_rgb(40, 150, 70)),
                                            Verdict::Not => (msg!("AI: not a wall"), pal().error),
                                            Verdict::Unsure => (msg!("AI: unsure"), pal().muted),
                                        };
                                        ui.label(RichText::new(t(word)).small().color(colour));
                                    }
                                    r
                                });
                                if row.inner.clicked() {
                                    d.current = Some(i);
                                    show = true;
                                }
                                if d.reveal && d.current == Some(i) {
                                    row.inner.scroll_to_me(Some(egui::Align::Center));
                                    d.reveal = false;
                                }
                                if !w.reasons.is_empty() {
                                    ui.label(RichText::new(w.reasons.join("; ")).small().color(pal().muted));
                                }
                            }
                        }
                        Step::Roofs => {
                            for (i, r) in d.roofs.iter().enumerate() {
                                let mut text = format!(
                                    "#{}  {}  ·  {} m²  ·  {} {}",
                                    r.key,
                                    t(roof_kind(&r.kind)),
                                    r.area.round(),
                                    t("eaves"),
                                    m.units.with_unit(r.eave),
                                );
                                if r.slope > 0.0 {
                                    text.push_str(&format!("  ·  {:.0}°", r.slope));
                                }
                                if !r.folds.is_empty() {
                                    text.push_str(&format!("  ·  {} {}", r.folds.len(), t("folds")));
                                }
                                if let Some(thick) = r.proposal["thickness"].as_f64() {
                                    text.push_str(&format!("  ·  {}", tf("{} thick, its lining seen inside", &[&m.units.with_unit(thick)])));
                                }
                                text.push_str(&format!("  ·  {}", sure(r.confidence)));
                                let row = ui.horizontal(|ui| {
                                    ui.label(RichText::new(t(choice_word(r.choice))).color(ink(r.choice, r.confidence)).strong());
                                    ui.selectable_label(d.current == Some(i), text)
                                });
                                if row.inner.clicked() {
                                    d.current = Some(i);
                                    show = true;
                                }
                                if d.reveal && d.current == Some(i) {
                                    row.inner.scroll_to_me(Some(egui::Align::Center));
                                    d.reveal = false;
                                }
                                if !r.reasons.is_empty() {
                                    ui.label(RichText::new(r.reasons.join("; ")).small().color(pal().muted));
                                }
                            }
                        }
                        Step::Terrain => {
                            for (i, r) in d.terrain.iter().enumerate() {
                                let text = format!(
                                    "{} {}  ·  {} m²  ·  {} – {}",
                                    r.points.len(),
                                    t("ground points"),
                                    r.area.round(),
                                    m.units.with_unit(r.low),
                                    m.units.with_unit(r.high),
                                );
                                let row = ui.horizontal(|ui| {
                                    ui.label(RichText::new(t(choice_word(r.choice))).color(ink(r.choice, 1.0)).strong());
                                    ui.selectable_label(d.current == Some(i), text)
                                });
                                if row.inner.clicked() {
                                    d.current = Some(i);
                                }
                                ui.label(
                                    RichText::new(tf(
                                        "Left out: {} cells under roofs, {} standing over the ground (cars, trees, walls).",
                                        &[&r.under_roofs.to_string(), &r.above.to_string()],
                                    ))
                                    .small()
                                    .color(pal().muted),
                                );
                            }
                        }
                        Step::Openings => {
                            for (i, o) in d.openings.iter().enumerate() {
                                let mut text = format!(
                                    "#{}  {}  {} × {}",
                                    o.key,
                                    t(if o.door { msg!("Door") } else { msg!("Window") }),
                                    m.units.with_unit(o.width),
                                    m.units.with_unit(o.height),
                                );
                                if !o.door {
                                    text.push_str(&format!("  ·  {} {}", t("sill"), m.units.with_unit(o.sill)));
                                }
                                text.push_str(&format!("  ·  {} {}  ·  {}", t("wall"), o.wall, sure(o.confidence)));
                                let row = ui.horizontal(|ui| {
                                    ui.label(RichText::new(t(choice_word(o.choice))).color(ink(o.choice, o.confidence)).strong());
                                    ui.selectable_label(d.current == Some(i), text)
                                });
                                if row.inner.clicked() {
                                    d.current = Some(i);
                                    show = true;
                                }
                                if d.reveal && d.current == Some(i) {
                                    row.inner.scroll_to_me(Some(egui::Align::Center));
                                    d.reveal = false;
                                }
                                if !o.reasons.is_empty() {
                                    ui.label(RichText::new(o.reasons.join("; ")).small().color(pal().muted));
                                }
                            }
                        }
                        Step::Floors | Step::Ceilings | Step::Stairs => {
                            let levels = m.levels();
                            let rows = d.slabs().to_vec();
                            for (i, o) in rows.iter().enumerate() {
                                let level = levels.iter().find(|l| l.0 == o.level).map_or_else(String::new, |l| l.1.name.clone());
                                let text = if d.step == Step::Stairs {
                                    let v = &o.proposal;
                                    format!(
                                        "#{}  {}  ·  {}  ·  {} {}  ·  {}  ·  {}{}",
                                        o.key,
                                        level,
                                        tf("{} risers of {}", &[&v["risers"].as_u64().unwrap_or(0).to_string(), &m.units.with_unit(f(v, "riser"))]),
                                        m.units.with_unit(f(v, "width")),
                                        t("wide"),
                                        tf("{} landings", &[&v["landings"].as_array().map_or(0, Vec::len).to_string()]),
                                        sure(o.confidence),
                                        if v["well"].is_array() { format!("  ·  {}", t("well open over it")) } else { String::new() },
                                    )
                                } else {
                                    let v = &o.proposal;
                                    // A floor's height off its level, and its slope, where it has them.
                                    let mut how = String::new();
                                    if d.step == Step::Floors && o.offset.abs() >= 30.0 {
                                        how += &format!("  ·  {}", tf("{} over the level", &[&m.units.with_unit(o.offset)]));
                                    }
                                    if let Some(slope) = v["slope"].as_f64().filter(|_| d.step == Step::Floors) {
                                        how += &format!("  ·  {}", tf("sloped {}°", &[&format!("{slope:.1}")]));
                                    }
                                    format!(
                                        "#{}  {}  ·  {} m²{}  ·  {} {:.0}%  ·  {}",
                                        o.key,
                                        level,
                                        o.area.round(),
                                        how,
                                        t(if d.step == Step::Ceilings { msg!("ceiling seen over") } else { msg!("floor seen over") }),
                                        o.seen * 100.0,
                                        sure(o.confidence),
                                    )
                                };
                                let row = ui.horizontal(|ui| {
                                    ui.label(RichText::new(t(choice_word(o.choice))).color(ink(o.choice, o.confidence)).strong());
                                    ui.selectable_label(d.current == Some(i), text)
                                });
                                if row.inner.clicked() {
                                    d.current = Some(i);
                                    show = true;
                                }
                                if !o.reasons.is_empty() {
                                    ui.label(RichText::new(o.reasons.join("; ")).small().color(pal().muted));
                                }
                            }
                        }
                        Step::Check => {
                            if let Some(c) = &d.check {
                                let bands: Vec<String> = c.bands.iter().map(|(b, sh)| format!("≤ {} mm {:.0}%", b, sh * 100.0)).collect();
                                ui.label(
                                    RichText::new(tf(
                                        "{}% of the scan has the model near · in the middle {} off",
                                        &[&format!("{:.0}", c.coverage * 100.0), &m.units.with_unit(c.median)],
                                    ))
                                    .strong(),
                                );
                                ui.label(RichText::new(bands.join("  ·  ")).color(pal().muted));
                                // What the colours on the plan and in 3D say.
                                ui.horizontal_wrapped(|ui| {
                                    for (d, words) in [
                                        (Some(5.0), msg!("within 10 mm")),
                                        (Some(15.0), msg!("within 20 mm")),
                                        (Some(40.0), msg!("within 50 mm")),
                                        (Some(100.0), msg!("farther")),
                                        (None, msg!("the model lacks it")),
                                    ] {
                                        dot(ui, distance_ink(d));
                                        ui.label(RichText::new(t(words)).small());
                                    }
                                });
                                if c.rows.is_empty() {
                                    ui.label(t("Nothing off and nothing missing."));
                                }
                                for (i, r) in c.rows.iter().enumerate() {
                                    let text = match r.id {
                                        Some(id) => format!(
                                            "{} {}  ·  {} {}  ·  {} {}  ·  {} {}",
                                            t(check_kind(&r.kind)),
                                            id,
                                            t("off by"),
                                            m.units.with_unit(r.median),
                                            t(if r.mean >= 0.0 { msg!("behind the scan") } else { msg!("in front of the scan") }),
                                            m.units.with_unit(r.mean.abs()),
                                            r.points,
                                            t("points"),
                                        ),
                                        None => format!(
                                            "{}  ·  {} × {} m  ·  {} {}",
                                            t(check_kind(&r.kind)),
                                            ((r.max[0] - r.min[0]) / 100.0).round() / 10.0,
                                            ((r.max[1] - r.min[1]) / 100.0).round() / 10.0,
                                            r.points,
                                            t("points"),
                                        ),
                                    };
                                    let colour = if r.id.is_some() { distance_ink(Some(r.median)) } else { distance_ink(None) };
                                    let row = ui.horizontal(|ui| {
                                        dot(ui, colour);
                                        ui.selectable_label(d.current == Some(i), text)
                                    });
                                    if row.inner.clicked() {
                                        d.current = Some(i);
                                        show = true;
                                    }
                                }
                            }
                        }
                    },
                );
                if let Some((text, error)) = &d.message {
                    ui.label(if *error { RichText::new(text).color(pal().error) } else { RichText::new(text) });
                }
            });
        // The keys, while the pointer is over the window: A keeps, R drops, N leaves the current row; Shift+A keeps the sure.
        let over = shown.as_ref().is_some_and(|w| w.response.contains_pointer());
        if over && !ctx.egui_wants_keyboard_input() && d.choices().iter().any(|c| *c != Choice::Made) {
            ctx.input_mut(|i| {
                if i.consume_key(Modifiers::SHIFT, Key::A) {
                    d.accept_sure();
                } else if i.consume_key(Modifiers::NONE, Key::A) {
                    d.decide(Some(Choice::Accept));
                    show = true;
                } else if i.consume_key(Modifiers::NONE, Key::R) {
                    d.decide(Some(Choice::Reject));
                    show = true;
                } else if i.consume_key(Modifiers::NONE, Key::N) {
                    d.decide(None);
                    show = true;
                }
            });
        }
        if let Some(step) = find {
            self.scan_find(&mut d, step);
        }
        if whole {
            self.scan_auto_start(&mut d);
        }
        if snap {
            let ids: Vec<Id> = self.selection.iter().copied().filter(|id| self.session.model.wall(*id).is_some()).collect();
            self.scan_snap(&mut d, ids);
        }
        if snap_off {
            let ids = std::mem::take(&mut d.modelled_off);
            self.scan_snap(&mut d, ids);
        }
        if review {
            self.scan_review(ctx, &mut d);
        }
        if create {
            self.scan_create(&mut d);
        }
        if show && d.step == Step::Walls {
            self.scan_show(&d);
        }
        if show && d.step == Step::Roofs {
            self.scan_show_roof(&d);
        }
        if show && d.step == Step::Check {
            self.scan_show_check(&d);
        }
        if show && d.step == Step::Openings {
            self.scan_show_opening(&d);
        }
        if show && matches!(d.step, Step::Floors | Step::Ceilings | Step::Stairs) {
            self.scan_show_floor(&d);
        }
        if d.auto.is_some() && d.job.is_none() {
            ctx.request_repaint();
        }
        if open {
            self.scan_to_model = Some(d);
        } else if let Some(job) = d.job {
            job.progress.cancel();
        }
    }

    /// The walls proposed, in the 3D view through `screen`: each a box from its level to the height it would be built, as thick
    /// as proposed, coloured as on the plan, the current one outlined in the accent and numbered.
    pub(crate) fn paint_scan_proposals_3d(
        d: Option<&ScanToModel>,
        m: &bimcraft_core::model::Model,
        p: &Painter,
        screen: &dyn Fn([f64; 3]) -> egui::Pos2,
    ) {
        let Some(d) = d else { return };
        if d.step == Step::Roofs {
            paint_roofs(d, p, screen);
            return;
        }
        if d.step == Step::Terrain {
            paint_terrain(d, p, screen, true);
            return;
        }
        if d.step == Step::Check {
            paint_check(d, p, screen, None);
            return;
        }
        if d.step == Step::Openings {
            paint_openings(d, m, p, screen, None);
            return;
        }
        if matches!(d.step, Step::Floors | Step::Ceilings | Step::Stairs) {
            paint_floors(d, m, p, screen, None);
            return;
        }
        let Some(level) = d.walls_level.filter(|_| d.step == Step::Walls) else { return };
        let bottom = m.elevation(level);
        let top = bottom + d.height;
        for (i, w) in d.walls.iter().enumerate() {
            for (foot, head) in bodies(w, bottom, top) {
                let sides = foot.len();
                if sides < 3 {
                    continue;
                }
                let low: Vec<egui::Pos2> = foot.iter().map(|q| screen(*q)).collect();
                let high: Vec<egui::Pos2> = head.iter().map(|q| screen(*q)).collect();
                if low.iter().chain(&high).any(|q| !q.is_finite()) {
                    continue;
                }
                let current = d.current == Some(i);
                let colour = if current { pal().accent } else { ink(w.choice, w.confidence) };
                let fill = colour.gamma_multiply(if current { 0.35 } else { 0.2 });
                let mut mesh = egui::Mesh::default();
                let mut quad = |a: egui::Pos2, b: egui::Pos2, c: egui::Pos2, e: egui::Pos2| {
                    let k = mesh.vertices.len() as u32;
                    for q in [a, b, c, e] {
                        mesh.colored_vertex(q, fill);
                    }
                    mesh.add_triangle(k, k + 1, k + 2);
                    mesh.add_triangle(k, k + 2, k + 3);
                };
                for j in 1..sides - 1 {
                    quad(high[0], high[j], high[j + 1], high[j + 1]);
                }
                for j in 0..sides {
                    let k = (j + 1) % sides;
                    quad(low[j], low[k], high[k], high[j]);
                }
                p.add(egui::Shape::mesh(mesh));
                let edge = Stroke::new(if current { 2.0 } else { 1.0 }, colour);
                p.add(egui::Shape::closed_line(low.clone(), edge));
                p.add(egui::Shape::closed_line(high.clone(), edge));
                for (a, b) in low.iter().zip(&high) {
                    p.line_segment([*a, *b], edge);
                }
            }
            if d.current == Some(i) {
                let z = w.rise.filter(|_| w.slant != 0.0).map_or(top, |r| r.1);
                let at = screen([(w.from[0] + w.to[0]) / 2.0, (w.from[1] + w.to[1]) / 2.0, z]);
                p.text(at - vec2(0.0, 10.0), Align2::CENTER_BOTTOM, format!("#{}", w.key), FontId::proportional(13.0), pal().accent);
            }
        }
    }

    /// The proposal clicked at `q` on `level`'s plan: one whose outline holds it or passes within `reach`, the nearest, and of
    /// those holding it the thinnest, so a wall standing in a thicker one can still be picked.
    pub(crate) fn scan_proposal_at(&self, level: Id, q: [f64; 2], reach: f64) -> Option<usize> {
        let d = self.scan_to_model.as_ref()?;
        if d.step == Step::Roofs {
            return roof_at(d, egui::pos2(q[0] as f32, q[1] as f32), reach as f32, &|c: [f64; 3]| egui::pos2(c[0] as f32, c[1] as f32))
                .map(|(_, i)| i);
        }
        if d.step != Step::Walls || d.walls_level != Some(level) {
            return None;
        }
        let mut best: Option<(f64, f64, usize)> = None;
        for (i, w) in d.walls.iter().enumerate() {
            let plan = outline(w);
            if plan.len() < 3 {
                continue;
            }
            let pts: Vec<egui::Pos2> = plan.iter().map(|a| egui::pos2(a[0] as f32, a[1] as f32)).collect();
            let at = egui::pos2(q[0] as f32, q[1] as f32);
            let off = if inside(&pts, at) { 0.0 } else { f64::from(edge_distance(&pts, at)) };
            if off > reach {
                continue;
            }
            let key = (off, w.thickness, i);
            if best.is_none_or(|b| (key.0, key.1) < (b.0, b.1)) {
                best = Some(key);
            }
        }
        best.map(|b| b.2)
    }

    /// The proposal clicked at `at` in the 3D view, where `screen` puts a point and says how near the camera it is (larger is
    /// nearer, straight across a face's picture, as `Camera::project` gives it): the one whose box's top or side there is
    /// nearest.
    pub(crate) fn scan_proposal_at_3d(
        d: Option<&ScanToModel>,
        m: &bimcraft_core::model::Model,
        at: egui::Pos2,
        screen: &dyn Fn([f64; 3]) -> (egui::Pos2, f64),
    ) -> Option<usize> {
        let d = d?;
        if d.step == Step::Roofs {
            // The nearest roof whose outline on the screen holds the click, by how near the camera its corners are.
            let mut best: Option<(f64, usize)> = None;
            for (i, r) in d.roofs.iter().enumerate() {
                let corners: Vec<(egui::Pos2, f64)> = r.corners().into_iter().map(screen).collect();
                if corners.len() < 3 || corners.iter().any(|(q, z)| !q.is_finite() || !z.is_finite()) {
                    continue;
                }
                let pts: Vec<egui::Pos2> = corners.iter().map(|c| c.0).collect();
                if !inside(&pts, at) {
                    continue;
                }
                let z = corners.iter().map(|c| c.1).sum::<f64>() / corners.len() as f64;
                if best.is_none_or(|b| z > b.0) {
                    best = Some((z, i));
                }
            }
            return best.map(|b| b.1);
        }
        let level = d.walls_level.filter(|_| d.step == Step::Walls)?;
        let bottom = m.elevation(level);
        let top = bottom + d.height;
        let mut best: Option<(f64, usize)> = None;
        for (i, w) in d.walls.iter().enumerate() {
            for (foot, head) in bodies(w, bottom, top) {
                let sides = foot.len();
                if sides < 3 {
                    continue;
                }
                let low: Vec<(egui::Pos2, f64)> = foot.iter().map(|q| screen(*q)).collect();
                let high: Vec<(egui::Pos2, f64)> = head.iter().map(|q| screen(*q)).collect();
                if low.iter().chain(&high).any(|(q, z)| !q.is_finite() || !z.is_finite()) {
                    continue;
                }
                let mut triangles: Vec<[(egui::Pos2, f64); 3]> = (1..sides - 1).map(|j| [high[0], high[j], high[j + 1]]).collect();
                for j in 0..sides {
                    let k = (j + 1) % sides;
                    triangles.push([low[j], low[k], high[k]]);
                    triangles.push([low[j], high[k], high[j]]);
                }
                for z in triangles.iter().filter_map(|t| nearness(t, at)) {
                    if best.is_none_or(|b| z > b.0) {
                        best = Some((z, i));
                    }
                }
            }
        }
        best.map(|b| b.1)
    }

    /// Makes proposal `i` the current row, as a click on it in a view does, and scrolls the list to it.
    pub(crate) fn pick_scan_proposal(&mut self, i: usize) {
        if let Some(d) = &mut self.scan_to_model {
            d.pick(i);
        }
    }

    /// The walls proposed on `level`'s plan, over the scan: each as thick as proposed, coloured by what was said of it or how
    /// sure it is, the current one outlined and numbered.
    pub(crate) fn paint_scan_proposals(&self, p: &Painter, level: Id, screen: &dyn Fn([f64; 2]) -> egui::Pos2) {
        let Some(d) = &self.scan_to_model else { return };
        if d.step == Step::Roofs {
            paint_roofs(d, p, &|q: [f64; 3]| screen([q[0], q[1]]));
            return;
        }
        if d.step == Step::Terrain {
            paint_terrain(d, p, &|q: [f64; 3]| screen([q[0], q[1]]), false);
            return;
        }
        if d.step == Step::Check {
            // The points of the storey the plan shows: from its level up to the next.
            let m = &self.session.model;
            let low = m.elevation(level);
            let high = m.levels().iter().map(|l| l.1.elevation).filter(|z| *z > low + 1.0).fold(f64::INFINITY, f64::min);
            let high = if high.is_finite() { high } else { low + 4000.0 };
            paint_check(d, p, &|q: [f64; 3]| screen([q[0], q[1]]), Some((low, high)));
            return;
        }
        if d.step == Step::Openings {
            paint_openings(d, &self.session.model, p, &|q: [f64; 3]| screen([q[0], q[1]]), Some(level));
            return;
        }
        if matches!(d.step, Step::Floors | Step::Ceilings | Step::Stairs) {
            paint_floors(d, &self.session.model, p, &|q: [f64; 3]| screen([q[0], q[1]]), Some(level));
            return;
        }
        if d.step != Step::Walls || d.walls_level != Some(level) {
            return;
        }
        for (i, w) in d.walls.iter().enumerate() {
            let (a, b) = (screen(w.from), screen(w.to));
            let k = if w.length > 0.0 { a.distance(b) / w.length as f32 } else { 0.0 };
            let width = (w.thickness as f32 * k).max(2.0);
            let colour = ink(w.choice, w.confidence);
            if let Some(c) = w.column.filter(|c| c.round) {
                let (at, r) = (screen(c.at), a.distance(b) / 2.0);
                p.circle(at, r.max(2.0), colour.gamma_multiply(0.55), Stroke::new(1.0, colour));
                if d.current == Some(i) {
                    p.circle_stroke(at, r + 4.0, Stroke::new(2.0, pal().accent));
                    let label = at + vec2(0.0, -(r + 14.0));
                    p.text(label, Align2::CENTER_CENTER, format!("#{}", w.key), FontId::proportional(13.0), pal().accent);
                }
                continue;
            }
            p.line_segment([a, b], Stroke::new(width, colour.gamma_multiply(0.55)));
            p.line_segment([a, b], Stroke::new(1.0, colour));
            if d.current == Some(i) {
                let n = (b - a).normalized().rot90() * (width / 2.0 + 4.0);
                let ring = Stroke::new(2.0, pal().accent);
                p.line_segment([a + n, b + n], ring);
                p.line_segment([a - n, b - n], ring);
                p.text(a.lerp(b, 0.5) + n * 2.0, Align2::CENTER_CENTER, format!("#{}", w.key), FontId::proportional(13.0), pal().accent);
            }
        }
    }
}

/// The roofs proposed, through `screen` (a plan's, which leaves out the height, or the 3D view's): each its outline and its
/// folds, coloured as the walls are, the current one in the accent and numbered.
fn paint_roofs(d: &ScanToModel, p: &Painter, screen: &dyn Fn([f64; 3]) -> egui::Pos2) {
    for (i, r) in d.roofs.iter().enumerate() {
        let corners: Vec<egui::Pos2> = r.corners().into_iter().map(screen).collect();
        if corners.len() < 3 || corners.iter().any(|q| !q.is_finite()) {
            continue;
        }
        let current = d.current == Some(i);
        let colour = if current { pal().accent } else { ink(r.choice, r.confidence) };
        p.add(egui::Shape::closed_line(corners.clone(), Stroke::new(if current { 3.0 } else { 1.5 }, colour)));
        for f in &r.folds {
            let (a, b) = (screen(f[0]), screen(f[1]));
            if a.is_finite() && b.is_finite() {
                p.line_segment([a, b], Stroke::new(1.0, colour.gamma_multiply(0.7)));
            }
        }
        if current {
            let n = corners.len() as f32;
            let at = corners.iter().fold(egui::Pos2::ZERO, |a, q| a + q.to_vec2() / n);
            p.text(at, Align2::CENTER_CENTER, format!("#{}", r.key), FontId::proportional(13.0), pal().accent);
        }
    }
}

/// The ground proposed, through `screen`: its outline (in 3D at its lowest) and its survey points as dots, coloured as the
/// other proposals are.
fn paint_terrain(d: &ScanToModel, p: &Painter, screen: &dyn Fn([f64; 3]) -> egui::Pos2, low: bool) {
    for r in &d.terrain {
        let colour = ink(r.choice, 1.0);
        let z = if low { r.low } else { 0.0 };
        let outline: Vec<egui::Pos2> = r.boundary.iter().map(|q| screen([q[0], q[1], z])).collect();
        if outline.len() >= 3 && outline.iter().all(|q| q.is_finite()) {
            p.add(egui::Shape::closed_line(outline, Stroke::new(2.0, colour)));
        }
        for q in &r.points {
            let at = screen(*q);
            if at.is_finite() {
                p.circle_filled(at, 2.0, colour);
            }
        }
    }
}

/// The doors and windows proposed through `screen`: each the rectangle it would cut in its wall (on a plan, only its wall's
/// level's, as a bar across the wall as wide as it), coloured as the other proposals are, the current one in the accent and
/// numbered.
fn paint_openings(
    d: &ScanToModel,
    m: &bimcraft_core::model::Model,
    p: &Painter,
    screen: &dyn Fn([f64; 3]) -> egui::Pos2,
    plan: Option<Id>,
) {
    for (i, o) in d.openings.iter().enumerate() {
        let Some(Element::Wall(w)) = m.elements.get(o.wall) else { continue };
        if plan.is_some_and(|l| m.elements.id(w.level) != Some(l)) {
            continue;
        }
        let (dx, dy) = (w.end.0 - w.start.0, w.end.1 - w.start.1);
        let l = dx.hypot(dy);
        if l.is_nan() || l <= 0.0 {
            continue;
        }
        let (ux, uy) = (dx / l * o.width / 2.0, dy / l * o.width / 2.0);
        let current = d.current == Some(i);
        let colour = if current { pal().accent } else { ink(o.choice, o.confidence) };
        let stroke = Stroke::new(if current { 3.0 } else { 2.0 }, colour);
        let (a, b) = ([o.at[0] - ux, o.at[1] - uy], [o.at[0] + ux, o.at[1] + uy]);
        let label_at;
        if plan.is_some() {
            let t = m.thickness(w) / 2.0 + 60.0;
            let (nx, ny) = (-dy / l * t, dx / l * t);
            let ring: Vec<egui::Pos2> = [[a[0] + nx, a[1] + ny], [b[0] + nx, b[1] + ny], [b[0] - nx, b[1] - ny], [a[0] - nx, a[1] - ny]]
                .iter()
                .map(|q| screen([q[0], q[1], 0.0]))
                .collect();
            if !ring.iter().all(|q| q.is_finite()) {
                continue;
            }
            label_at = ring[0].lerp(ring[1], 0.5);
            p.add(egui::Shape::convex_polygon(ring, colour.gamma_multiply(0.35), stroke));
        } else {
            let (z0, z1) = (m.base_z(w) + o.sill, m.base_z(w) + o.sill + o.height);
            let ring: Vec<egui::Pos2> =
                [[a[0], a[1], z0], [b[0], b[1], z0], [b[0], b[1], z1], [a[0], a[1], z1]].into_iter().map(screen).collect();
            if !ring.iter().all(|q| q.is_finite()) {
                continue;
            }
            label_at = ring[2].lerp(ring[3], 0.5);
            p.add(egui::Shape::closed_line(ring, stroke));
        }
        if current {
            p.text(label_at + vec2(0.0, -12.0), Align2::CENTER_CENTER, format!("#{}", o.key), FontId::proportional(13.0), pal().accent);
        }
    }
}

/// The floors proposed through `screen`: each its outline at its height (on a plan, only its level's), filled faintly,
/// coloured as the other proposals are, the current one in the accent and numbered.
fn paint_floors(d: &ScanToModel, m: &bimcraft_core::model::Model, p: &Painter, screen: &dyn Fn([f64; 3]) -> egui::Pos2, plan: Option<Id>) {
    for (i, o) in d.slabs().iter().enumerate() {
        if plan.is_some_and(|l| l != o.level) {
            continue;
        }
        let z = m.elevation(o.level) + o.offset;
        let ring: Vec<egui::Pos2> = o.boundary.iter().map(|q| screen([q[0], q[1], z])).collect();
        if ring.len() < 3 || !ring.iter().all(|q| q.is_finite()) {
            continue;
        }
        let current = d.current == Some(i);
        let colour = if current { pal().accent } else { ink(o.choice, o.confidence) };
        p.add(egui::Shape::closed_line(ring.clone(), Stroke::new(if current { 3.0 } else { 2.0 }, colour)));
        // A stair's well, dashed, in the floor over it.
        if let Some(well) = o.proposal["well"].as_array() {
            let mut w: Vec<egui::Pos2> = well.iter().filter_map(|q| Some(screen([q[0].as_f64()?, q[1].as_f64()?, z]))).collect();
            if w.len() >= 3 && w.iter().all(|q| q.is_finite()) {
                w.push(w[0]);
                p.extend(egui::Shape::dashed_line(&w, Stroke::new(1.5, colour), 6.0, 4.0));
            }
        }
        // A sloped floor's arrow, up its slope.
        if let Some([tail, head]) = o.proposal["arrow"].as_array().and_then(|a| {
            let q = |i: usize| Some(screen([a.get(i)?[0].as_f64()?, a.get(i)?[1].as_f64()?, z]));
            Some([q(0)?, q(1)?])
        }) && tail.is_finite()
            && head.is_finite()
        {
            p.add(egui::Shape::line_segment([tail, head], Stroke::new(1.5, colour)));
            let along = (head - tail).normalized() * 10.0;
            let side = egui::vec2(-along.y, along.x) * 0.5;
            p.add(egui::Shape::convex_polygon(vec![head, head - along + side, head - along - side], colour, Stroke::NONE));
        }
        if current {
            let n = ring.len() as f32;
            let at = ring.iter().fold(egui::Pos2::ZERO, |a, q| a + q.to_vec2() / n);
            p.text(at, Align2::CENTER_CENTER, format!("#{}", o.key), FontId::proportional(13.0), pal().accent);
        }
    }
}

/// The check's points through `screen`, each coloured by how far it stands from the model (only those between `storey`'s
/// heights, on a plan), and the current row's box outlined.
fn paint_check(d: &ScanToModel, p: &Painter, screen: &dyn Fn([f64; 3]) -> egui::Pos2, storey: Option<(f64, f64)>) {
    let Some(c) = &d.check else { return };
    for (q, dist) in &c.sample {
        if storey.is_some_and(|(lo, hi)| q[2] < lo || q[2] >= hi) {
            continue;
        }
        let at = screen(*q);
        if at.is_finite() {
            p.rect_filled(egui::Rect::from_center_size(at, vec2(2.5, 2.5)), 0.0, distance_ink(*dist));
        }
    }
    let Some(r) = d.current.and_then(|i| c.rows.get(i)) else { return };
    let (lo, hi) = (r.min, r.max);
    let corners = [[lo[0], lo[1]], [hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]]];
    for z in [lo[2], hi[2]] {
        let ring: Vec<egui::Pos2> = corners.iter().map(|q| screen([q[0], q[1], z])).collect();
        if ring.iter().all(|q| q.is_finite()) {
            p.add(egui::Shape::closed_line(ring, Stroke::new(2.0, pal().accent)));
        }
    }
}

/// The roof proposed under `at`, `screen` putting its corners where `at` is measured: the smallest one holding it, else the
/// nearest whose outline passes within `reach`. How far off it is, and its row.
fn roof_at(d: &ScanToModel, at: egui::Pos2, reach: f32, screen: &dyn Fn([f64; 3]) -> egui::Pos2) -> Option<(f32, usize)> {
    let mut best: Option<(f32, f64, usize)> = None;
    for (i, r) in d.roofs.iter().enumerate() {
        let pts: Vec<egui::Pos2> = r.corners().into_iter().map(screen).collect();
        if pts.len() < 3 {
            continue;
        }
        let off = if inside(&pts, at) { 0.0 } else { edge_distance(&pts, at) };
        if off > reach {
            continue;
        }
        if best.is_none_or(|b| (off, r.area) < (b.0, b.1)) {
            best = Some((off, r.area, i));
        }
    }
    best.map(|b| (b.0, b.2))
}

/// A proposal's outline on the plan: a round column as sixteen sides round its middle, anything else as its rectangle.
/// A body of a proposal in 3D: its outline at its foot and at its head.
pub(crate) type Body = (Vec<[f64; 3]>, Vec<[f64; 3]>);

/// A wall proposal's bodies in 3D, each its outline at its foot and at its head: an upright one from `bottom` to `top`; a
/// slanted one behind its inner face's line, upright to its bend and leaning on into the room (to its right) up to its top.
pub(crate) fn bodies(w: &WallRow, bottom: f64, top: f64) -> Vec<Body> {
    let at = |ring: &[[f64; 2]], z: f64, shift: [f64; 2]| ring.iter().map(|q| [q[0] + shift[0], q[1] + shift[1], z]).collect::<Vec<_>>();
    let Some((foot, head)) = w.rise.filter(|_| w.slant != 0.0 && w.column.is_none()) else {
        let plan = outline(w);
        return vec![(at(&plan, bottom, [0.0; 2]), at(&plan, top, [0.0; 2]))];
    };
    let (dx, dy) = (w.to[0] - w.from[0], w.to[1] - w.from[1]);
    let l = dx.hypot(dy);
    if l.is_nan() || l <= 0.0 {
        return Vec::new();
    }
    let left = [-dy / l * w.thickness, dx / l * w.thickness];
    let plan = [w.from, w.to, [w.to[0] + left[0], w.to[1] + left[1]], [w.from[0] + left[0], w.from[1] + left[1]]];
    let bend = w.bend.unwrap_or(foot).clamp(foot, head);
    let mut out = Vec::new();
    if bend > foot {
        out.push((at(&plan, foot, [0.0; 2]), at(&plan, bend, [0.0; 2])));
    }
    // Leaning in: to its right, as far as it rises times the lean's tangent.
    let run = (head - bend) * w.slant.abs().to_radians().tan();
    let right = [dy / l * run, -dx / l * run];
    out.push((at(&plan, bend, [0.0; 2]), at(&plan, head, right)));
    out
}

fn outline(w: &WallRow) -> Vec<[f64; 2]> {
    let (dx, dy) = (w.to[0] - w.from[0], w.to[1] - w.from[1]);
    let l = dx.hypot(dy);
    if l.is_nan() || l <= 0.0 {
        return Vec::new();
    }
    match w.column.filter(|k| k.round) {
        Some(k) => (0..16)
            .map(|i| {
                let a = f64::from(i) * std::f64::consts::TAU / 16.0;
                [k.at[0] + w.length / 2.0 * a.cos(), k.at[1] + w.length / 2.0 * a.sin()]
            })
            .collect(),
        None => {
            let n = [-dy / l * w.thickness / 2.0, dx / l * w.thickness / 2.0];
            vec![
                [w.from[0] + n[0], w.from[1] + n[1]],
                [w.to[0] + n[0], w.to[1] + n[1]],
                [w.to[0] - n[0], w.to[1] - n[1]],
                [w.from[0] - n[0], w.from[1] - n[1]],
            ]
        }
    }
}

/// Whether `at` lies inside the polygon `pts` (even–odd).
fn inside(pts: &[egui::Pos2], at: egui::Pos2) -> bool {
    let mut held = false;
    let mut j = pts.len().wrapping_sub(1);
    for (i, a) in pts.iter().enumerate() {
        let Some(b) = pts.get(j) else { return false };
        if (a.y > at.y) != (b.y > at.y) && at.x < (b.x - a.x) * (at.y - a.y) / (b.y - a.y) + a.x {
            held = !held;
        }
        j = i;
    }
    held
}

/// How far `at` lies from the nearest edge of the polygon `pts`.
fn edge_distance(pts: &[egui::Pos2], at: egui::Pos2) -> f32 {
    let mut best = f32::INFINITY;
    for (i, a) in pts.iter().enumerate() {
        let Some(b) = pts.get((i + 1) % pts.len()) else { break };
        let ab = *b - *a;
        let t = if ab.length_sq() > 0.0 { ((at - *a).dot(ab) / ab.length_sq()).clamp(0.0, 1.0) } else { 0.0 };
        best = best.min((*a + ab * t).distance(at));
    }
    best
}

/// How near the camera the triangle `t` is where it covers `at`, its corners' nearness weighted by where `at` falls; none
/// where it doesn't cover `at`.
fn nearness(t: &[(egui::Pos2, f64); 3], at: egui::Pos2) -> Option<f64> {
    let [(a, za), (b, zb), (c, zc)] = *t;
    let area = (b - a).x * (c - a).y - (b - a).y * (c - a).x;
    if area.abs() < 1e-6 {
        return None;
    }
    let u = ((b - at).x * (c - at).y - (b - at).y * (c - at).x) / area;
    let v = ((c - at).x * (a - at).y - (c - at).y * (a - at).x) / area;
    let w = 1.0 - u - v;
    (u >= 0.0 && v >= 0.0 && w >= 0.0).then(|| f64::from(u) * za + f64::from(v) * zb + f64::from(w) * zc)
}
