//! A picture of a scan for a model (or a person) to look at (`scan_look`): a plan, the points of a band over a level seen
//! from above, the model's walls and proposals drawn over them with their keys; or a section, the points near a vertical
//! plane seen square to it, the levels drawn across. Each has a grid labelled in millimetres, so what is seen can be said
//! back in the model's coordinates.

use tiny_skia::{Color, FillRule, Paint, PathBuilder, Pixmap, Rect, Stroke, Transform};

use crate::model::{Model, PointCloud};
use crate::progress::Progress;

/// The longest side a picture may have, px, and the shortest.
pub const MOST_SIZE: u32 = 2000;
pub const LEAST_SIZE: u32 = 200;
/// The steps a grid may take, mm: the least that leaves lines this many px apart at least.
const GRID_STEPS: [f64; 8] = [100.0, 250.0, 500.0, 1000.0, 2000.0, 5000.0, 10_000.0, 20_000.0];
const GRID_APART: f64 = 70.0;
/// Its labels' height, px.
const LABEL: f32 = 11.0;
/// The slices of the depth a pixel's points are told by (the band's height in a plan, the distance from the plane in a
/// section), and the share of them a surface standing through it reaches.
const SLICES: u32 = 8;
const THROUGH: f64 = 0.6;
/// The points a pixel needs to be drawn at full strength.
const DENSE: u32 = 6;

/// A wall drawn over a plan: its axis, how thick, its key and how sure its finder is.
#[derive(Clone, Debug)]
pub struct Mark {
    pub from: [f64; 2],
    pub to: [f64; 2],
    pub thickness: f64,
    pub key: Option<u64>,
    pub confidence: Option<f64>,
}

/// What a picture looks at.
#[derive(Clone, Debug)]
pub enum View {
    /// The plan box (lowest and highest corner, mm) seen from above, the points between heights `band` (mm).
    Plan { lo: [f64; 2], hi: [f64; 2], band: (f64, f64) },
    /// The vertical plane through `from` and `to` seen square to it (`from` on the left), the points within `depth` mm of
    /// it, between heights `heights` (mm); `levels`, names and elevations, drawn across.
    Section { from: [f64; 2], to: [f64; 2], depth: f64, heights: (f64, f64), levels: Vec<(String, f64)> },
}

/// What the points' colours say.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Colour {
    /// In a plan, how much of the band's height a pixel's points stand through, and where; in a section, how far from the
    /// plane they lie.
    Height,
    /// How strongly the points came back: dark purple weak, through blue and green, to yellow strong.
    Intensity,
    /// How many points: grey, darker where more lie.
    Density,
}

impl Colour {
    pub fn named(name: &str) -> Option<Colour> {
        match name {
            "height" => Some(Colour::Height),
            "intensity" => Some(Colour::Intensity),
            "density" => Some(Colour::Density),
            _ => None,
        }
    }
}

/// What the picture's colours mean, for whoever looks at it.
pub fn legend(view: &View, colour: Colour) -> String {
    let section = matches!(view, View::Section { .. });
    let points = match (colour, section) {
        (Colour::Height, false) => {
            "A plan: the points of the band seen from above, coloured by the share of the band's height each pixel's points \
             stand through: black through most of it (a wall's face, a column, a door's frame); blue only the bottom \
             (furniture, a sill, a low wall); green only the middle (a shelf, a table top); orange only the top (a beam, a \
             lintel, a cupboard hung high). Blue, green and orange side by side in a broad strip is a sloping surface the band cuts \
             (a roof over an attic, a vault, a ramp), lowest where blue: not a wall. Paler where fewer points lie."
        }
        (Colour::Height, true) => {
            "A section: the points near the cut plane seen square to it, coloured by how far from the plane they lie: black \
             where they run through the whole depth (what the plane cuts: a floor, a ceiling, a vault, a wall across it); \
             dark blue near the plane only; pale blue near the depth's far side (a wall beyond, seen face on). Paler where \
             fewer points lie."
        }
        (Colour::Intensity, _) => {
            "The points coloured by how strongly they came back: dark purple weak, blue, green, yellow strong; paler where \
             fewer lie. A reflection (through glass, in a mirror, a beam bounced twice) is weak and sparse, has no \
             thickness and repeats a room's shape mirrored across a window or a glass line, often outside the building's \
             outline; a real surface is dense, straight and the same strength along its length."
        }
        (Colour::Density, _) => "The points grey, darker where more lie.",
    };
    let rest = if section {
        "Dark red lines: the project's levels, named with their elevations. Pale blue lines: a grid labelled in mm, the \
         distance along the cut from its start along the top, the height (elevation) down the left."
    } else {
        "Magenta: proposed walls, their axis and outline, labelled #key and how sure the finder is (fainter when less \
         sure). One on a black line is on a wall's face: seen from one side (faces 1) at the building's edge, it is the outer \
         wall, its thickness a guess; one short among blue and green clutter inside a room is furniture or shelves. Tan, filled: walls the model has. Pale blue lines: a grid labelled in mm, x along the top and y down the \
         left; north is up."
    };
    format!("{points} {rest}")
}

/// The picture made: its PNG, its size in px, mm a pixel, the grid's step, how many points it drew, and the range it
/// shows across (`u`: x in a plan, the distance along the cut in a section) and up (`v`: y, or the height).
#[derive(Clone, Debug)]
pub struct Picture {
    pub png: Vec<u8>,
    pub width: u32,
    pub height: u32,
    pub mm_per_px: f64,
    pub grid: f64,
    pub points: usize,
    pub u: (f64, f64),
    pub v: (f64, f64),
}

/// An intensity, 0 to 1, as a colour from dark purple through blue and green to yellow (as viridis runs).
fn ramp(t: f64) -> [u8; 3] {
    const STOPS: [[f64; 3]; 5] = [[68.0, 1.0, 84.0], [59.0, 82.0, 139.0], [33.0, 145.0, 140.0], [94.0, 201.0, 98.0], [253.0, 231.0, 37.0]];
    let t = if t.is_finite() { t.clamp(0.0, 1.0) } else { 0.5 } * (STOPS.len() - 1) as f64;
    let i = (t.floor() as usize).min(STOPS.len() - 2);
    let f = t - i as f64;
    std::array::from_fn(|c| (STOPS[i][c] + (STOPS[i + 1][c] - STOPS[i][c]) * f).round() as u8)
}

fn paint(r: u8, g: u8, b: u8, a: u8) -> Paint<'static> {
    let mut p = Paint::default();
    p.set_color_rgba8(r, g, b, a);
    p.anti_alias = true;
    p
}

fn path(pts: &[(f32, f32)]) -> Option<tiny_skia::Path> {
    let mut pb = PathBuilder::new();
    for (i, (x, y)) in pts.iter().enumerate() {
        if i == 0 { pb.move_to(*x, *y) } else { pb.line_to(*x, *y) }
    }
    pb.finish()
}

fn line(pm: &mut Pixmap, pts: &[(f32, f32)], colour: &Paint, width: f32) {
    if let Some(p) = path(pts) {
        pm.stroke_path(&p, colour, &Stroke { width, ..Stroke::default() }, Transform::identity(), None);
    }
}

/// `text` lettered from `(x, y)` on its baseline, px, on a pale ground so it reads over the points.
fn letter(pm: &mut Pixmap, text: &str, x: f32, y: f32, colour: &Paint) {
    let w = crate::font::width(text, LABEL);
    if let Some(r) = Rect::from_xywh(x - 2.0, y - LABEL - 2.0, w + 4.0, LABEL + 4.0) {
        pm.fill_rect(r, &paint(255, 255, 255, 200), Transform::identity(), None);
    }
    for stroke in crate::font::strokes(text, x, y, LABEL) {
        line(pm, &stroke, colour, 1.2);
    }
}

/// The scan `pc` places as `view` sees it, `size` px on its longer side, its points coloured as `colour` says; in a plan
/// `built` (the model's walls) and `marks` (proposals) drawn over it. A grid labelled in mm on either.
#[allow(clippy::too_many_arguments)]
pub fn picture(
    model: &Model,
    pc: &PointCloud,
    view: &View,
    colour: Colour,
    size: u32,
    built: &[Mark],
    marks: &[Mark],
    progress: Option<&Progress>,
) -> Result<Picture, String> {
    // What the picture spans across (u) and up (v), mm, and the box of the model read.
    let (u, v, lo, hi) = match view {
        View::Plan { lo, hi, band } => ((lo[0], hi[0]), (lo[1], hi[1]), [lo[0], lo[1], band.0], [hi[0], hi[1], band.1]),
        View::Section { from, to, depth, heights, .. } => {
            let length = (to[0] - from[0]).hypot(to[1] - from[1]);
            let (x0, x1) = (from[0].min(to[0]) - depth, from[0].max(to[0]) + depth);
            let (y0, y1) = (from[1].min(to[1]) - depth, from[1].max(to[1]) + depth);
            ((0.0, length), *heights, [x0, y0, heights.0], [x1, y1, heights.1])
        }
    };
    let (w_mm, h_mm) = (u.1 - u.0, v.1 - v.0);
    if !(w_mm.is_finite() && h_mm.is_finite() && w_mm > 0.0 && h_mm > 0.0) {
        return Err("the view to look at is empty".to_string());
    }
    // A point's place in the picture, with its depth, 0 to 1: up the band in a plan, away from the plane in a section.
    let project = |q: [f64; 3]| -> Option<(f64, f64, f64)> {
        match view {
            View::Plan { band, .. } => {
                (band.0..=band.1).contains(&q[2]).then(|| (q[0], q[1], (q[2] - band.0) / (band.1 - band.0).max(1.0)))
            }
            View::Section { from, to, depth, heights, .. } => {
                let (dx, dy) = (to[0] - from[0], to[1] - from[1]);
                let length = dx.hypot(dy);
                let (rx, ry) = (q[0] - from[0], q[1] - from[1]);
                let along = (rx * dx + ry * dy) / length;
                let off = (rx * dy - ry * dx).abs() / length;
                ((0.0..=length).contains(&along) && off <= *depth && (heights.0..=heights.1).contains(&q[2]))
                    .then(|| (along, q[2], off / depth.max(1.0)))
            }
        }
    };
    let size = size.clamp(LEAST_SIZE, MOST_SIZE);
    let k = w_mm.max(h_mm) / f64::from(size);
    let (width, height) = (((w_mm / k).round() as u32).max(1), ((h_mm / k).round() as u32).max(1));
    let cloud = model.clouds.get(&pc.cloud).ok_or_else(|| format!("the project holds no scan {}", pc.cloud))?;
    let (from, to) = super::local_box(model, pc, lo, hi);
    // About a point a pixel (a section reads its thin slab finer): finer than that only costs reading.
    let spacing = match view {
        View::Plan { .. } => (k / 2.0).max(5.0),
        View::Section { depth, .. } => (k / 2.0).min(depth / 4.0).max(5.0),
    };
    let (read, lit) = cloud.points_lit_in(from, to, spacing, super::READ_MOST, progress)?;
    let place = model.cloud_place(pc);
    // Each pixel's points: how many, which of `SLICES` of the depth they reach, their depth and intensity summed.
    let cells = (width as usize) * (height as usize);
    let (mut count, mut slices, mut deep, mut lights) = (vec![0u32; cells], vec![0u8; cells], vec![0f64; cells], vec![0u64; cells]);
    let mut points = 0;
    for (n, p) in read.into_iter().enumerate() {
        let q = place(p);
        if !q.iter().all(|v| v.is_finite()) {
            continue;
        }
        let Some((a, b, d)) = project(q) else { continue };
        let (i, j) = ((a - u.0) / k, (v.1 - b) / k);
        if !(i >= 0.0 && j >= 0.0 && i < f64::from(width) && j < f64::from(height)) {
            continue;
        }
        let at = j as usize * width as usize + i as usize;
        let (Some(c), Some(sl), Some(z), Some(l)) = (count.get_mut(at), slices.get_mut(at), deep.get_mut(at), lights.get_mut(at)) else {
            continue;
        };
        *c += 1;
        *sl |= 1 << ((d * f64::from(SLICES)) as u32).min(SLICES - 1);
        *z += d;
        *l += u64::from(lit.as_ref().and_then(|v| v.get(n)).copied().unwrap_or(128));
        points += 1;
    }
    let section = matches!(view, View::Section { .. });
    let mut pm = Pixmap::new(width, height).ok_or("the picture's size is out of range")?;
    pm.fill(Color::WHITE);
    let data = pm.data_mut();
    for at in 0..cells {
        let n = count[at];
        if n == 0 {
            continue;
        }
        let ink = match colour {
            Colour::Height => {
                let through = f64::from(slices[at].count_ones()) / f64::from(SLICES);
                let mean = deep[at] / f64::from(n);
                match (through >= THROUGH, section) {
                    (true, _) => [20, 20, 20],
                    (false, false) if mean < 1.0 / 3.0 => [20, 80, 230],
                    (false, false) if mean < 2.0 / 3.0 => [20, 160, 60],
                    (false, false) => [240, 130, 0],
                    (false, true) if mean < 0.5 => [30, 60, 160],
                    (false, true) => [110, 170, 230],
                }
            }
            Colour::Intensity => ramp(lights[at] as f64 / f64::from(n) / 255.0),
            Colour::Density => [40, 40, 40],
        };
        // Paler where fewer points lie: a stray point a fifth as strong as a face.
        let strong = 0.2 + 0.8 * (f64::from(n.min(DENSE)) / f64::from(DENSE));
        let pale = |c: u8| (255.0 - (255.0 - f64::from(c)) * strong).round() as u8;
        if let Some(px) = data.get_mut(at * 4..at * 4 + 3) {
            px.copy_from_slice(&[pale(ink[0]), pale(ink[1]), pale(ink[2])]);
        }
    }
    let to_px = |a: f64, b: f64| (((a - u.0) / k) as f32, ((v.1 - b) / k) as f32);
    // The grid, every `grid` mm, labelled along the top and the left (the labels drawn last, over everything).
    let grid = GRID_STEPS.iter().copied().find(|g| g / k >= GRID_APART).unwrap_or(GRID_STEPS[GRID_STEPS.len() - 1]);
    let (faint, ink) = (paint(120, 170, 220, 90), paint(40, 90, 160, 255));
    let mut labels = Vec::new();
    let mut a = (u.0 / grid).ceil() * grid;
    while a <= u.1 {
        let (x, _) = to_px(a, v.1);
        line(&mut pm, &[(x, 0.0), (x, height as f32)], &faint, 1.0);
        labels.push((format!("{a:.0}"), x + 2.0, LABEL + 2.0));
        a += grid;
    }
    let mut b = (v.0 / grid).ceil() * grid;
    while b <= v.1 {
        let (_, y) = to_px(u.0, b);
        line(&mut pm, &[(0.0, y), (width as f32, y)], &faint, 1.0);
        labels.push((format!("{b:.0}"), 2.0, y - 2.0));
        b += grid;
    }
    match view {
        View::Section { levels, .. } => {
            let red = paint(170, 20, 20, 220);
            for (name, z) in levels {
                if !(v.0..=v.1).contains(z) {
                    continue;
                }
                let (_, y) = to_px(u.0, *z);
                line(&mut pm, &[(0.0, y), (width as f32, y)], &red, 1.5);
                let text = format!("{name} {z:.0}");
                letter(&mut pm, &text, width as f32 - crate::font::width(&text, LABEL) - 6.0, y - 3.0, &red);
            }
        }
        View::Plan { .. } => {
            // A wall as its outline round its axis, its thickness wide.
            let outline = |m: &Mark| -> Option<Vec<(f32, f32)>> {
                let (dx, dy) = (m.to[0] - m.from[0], m.to[1] - m.from[1]);
                let l = dx.hypot(dy);
                if !(l.is_finite() && l > 0.0) {
                    return None;
                }
                let h = m.thickness.max(0.0) / 2.0;
                let (nx, ny) = (-dy / l * h, dx / l * h);
                let c = [
                    [m.from[0] + nx, m.from[1] + ny],
                    [m.to[0] + nx, m.to[1] + ny],
                    [m.to[0] - nx, m.to[1] - ny],
                    [m.from[0] - nx, m.from[1] - ny],
                    [m.from[0] + nx, m.from[1] + ny],
                ];
                Some(c.iter().map(|q| to_px(q[0], q[1])).collect())
            };
            for m in built {
                if let Some(o) = outline(m) {
                    if let Some(p) = path(&o) {
                        pm.fill_path(&p, &paint(200, 160, 90, 90), FillRule::Winding, Transform::identity(), None);
                    }
                    line(&mut pm, &o, &paint(140, 100, 40, 220), 1.0);
                }
            }
            for m in marks {
                let sure = m.confidence.unwrap_or(1.0).clamp(0.0, 1.0);
                let magenta = paint(210, 0, 160, (90.0 + 165.0 * sure).round() as u8);
                if let Some(o) = outline(m) {
                    line(&mut pm, &o, &magenta, 1.5);
                }
                line(&mut pm, &[to_px(m.from[0], m.from[1]), to_px(m.to[0], m.to[1])], &magenta, 2.5);
                if let Some(key) = m.key {
                    let (mx, my) = to_px((m.from[0] + m.to[0]) / 2.0, (m.from[1] + m.to[1]) / 2.0);
                    let text = match m.confidence {
                        Some(c) => format!("#{key} {:.0}%", c.clamp(0.0, 1.0) * 100.0),
                        None => format!("#{key}"),
                    };
                    letter(&mut pm, &text, mx + 5.0, my - 3.0, &magenta);
                }
            }
        }
    }
    for (text, x, y) in labels {
        letter(&mut pm, &text, x, y, &ink);
    }
    let png = pm.encode_png().map_err(|e| e.to_string())?;
    Ok(Picture { png, width, height, mm_per_px: k, grid, points, u, v })
}
