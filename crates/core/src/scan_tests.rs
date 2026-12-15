//! Scan to Model through the commands, on a synthetic flat scanned as a laser scanner would: two storeys, walls of three
//! thicknesses (one of them seen from inside only), a door, a window, a table and a cabinet, and a millimetre or two of noise.

use std::path::PathBuf;

use serde_json::{Value, json};

use crate::cloud::index::{TUNED, Tuning};
use crate::engine::Session;
use crate::progress::Progress;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    s.execute(id, &p).unwrap_or_else(|e| panic!("{id} {p}: {e}"))
}

/// A rectangle of surface: from `o`, along `u` and `v` (mm), with holes where nothing was scanned (from `o` along `u` and `v`,
/// mm: `[u0, u1, v0, v1]`).
pub(crate) struct Face {
    o: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
    holes: Vec<[f64; 4]>,
}

fn face(o: [f64; 3], u: [f64; 3], v: [f64; 3]) -> Face {
    Face { o, u, v, holes: Vec::new() }
}

/// A wall's face standing from `(x0, y0)` to `(x1, y1)`, `z0` to `z1` high.
fn wall(x0: f64, y0: f64, x1: f64, y1: f64, z0: f64, z1: f64) -> Face {
    face([x0, y0, z0], [x1 - x0, y1 - y0, 0.0], [0.0, 0.0, z1 - z0])
}

/// A level surface from `(x0, y0)` to `(x1, y1)` at `z`.
fn level(x0: f64, y0: f64, x1: f64, y1: f64, z: f64) -> Face {
    face([x0, y0, z], [x1 - x0, 0.0, 0.0], [0.0, y1 - y0, 0.0])
}

/// The flat's surfaces, mm. The ground floor's finished floor is at 0 and its ceiling at 2700, under a slab 300 thick; the
/// upper floor's is at 3000 and its ceiling at 5700. The outer walls are 300 thick, their inner faces on x 0 and 10000 and y
/// 0 and 8000; the north wall was scanned from inside only. On the ground floor a partition 150 thick runs north–south on
/// x 6000 with a door 900 wide and 2100 high from y 1000, and one 100 thick runs east–west on y 4000 from the west wall to it.
/// The south wall has a window from x 2000 to 3500, 900 to 2200 high. A table top 750 high, and a cabinet 1800 high against
/// the north wall. The ground lies 150 under the floor round it, and the roof is flat at 6000.
pub(crate) fn flat() -> Vec<Face> {
    let mut f = Vec::new();
    for (z0, z1) in [(0.0, 2700.0), (3000.0, 5700.0)] {
        f.push(level(0.0, 0.0, 10000.0, 8000.0, z0));
        f.push(level(0.0, 0.0, 10000.0, 8000.0, z1));
        let mut south = wall(0.0, 0.0, 10000.0, 0.0, z0, z1);
        if z0 == 0.0 {
            south.holes.push([2000.0, 3500.0, 900.0, 2200.0]);
        }
        f.push(south);
        f.push(wall(10000.0, 0.0, 10000.0, 8000.0, z0, z1));
        f.push(wall(0.0, 8000.0, 10000.0, 8000.0, z0, z1));
        f.push(wall(0.0, 0.0, 0.0, 8000.0, z0, z1));
    }
    // The outside, but for the north side.
    let mut south = wall(-300.0, -300.0, 10300.0, -300.0, 0.0, 5700.0);
    south.holes.push([2300.0, 3800.0, 900.0, 2200.0]);
    f.push(south);
    f.push(wall(-300.0, -300.0, -300.0, 8300.0, 0.0, 5700.0));
    f.push(wall(10300.0, -300.0, 10300.0, 8300.0, 0.0, 5700.0));
    // The partitions: the door's hole in both faces.
    for x in [5925.0, 6075.0] {
        let mut p = wall(x, 0.0, x, 8000.0, 0.0, 2700.0);
        p.holes.push([1000.0, 1900.0, 0.0, 2100.0]);
        f.push(p);
    }
    for y in [3950.0, 4050.0] {
        f.push(wall(0.0, y, 5925.0, y, 0.0, 2700.0));
    }
    // The ground round it, 150 under the floor, two metres wide; and its flat roof, scanned from above, over a 300 slab.
    f.push(level(-2300.0, -2300.0, 12300.0, -300.0, -150.0));
    f.push(level(-2300.0, 8300.0, 12300.0, 10300.0, -150.0));
    f.push(level(-2300.0, -300.0, -300.0, 8300.0, -150.0));
    f.push(level(10300.0, -300.0, 12300.0, 8300.0, -150.0));
    f.push(level(-300.0, -300.0, 10300.0, 8300.0, 6000.0));
    // The table and the cabinet.
    f.push(level(7000.0, 5000.0, 8200.0, 5800.0, 750.0));
    f.push(wall(8500.0, 7400.0, 9100.0, 7400.0, 0.0, 1800.0));
    f.push(wall(8500.0, 7400.0, 8500.0, 8000.0, 0.0, 1800.0));
    f.push(wall(9100.0, 7400.0, 9100.0, 8000.0, 0.0, 1800.0));
    f.push(level(8500.0, 7400.0, 9100.0, 8000.0, 1800.0));
    f
}

/// Up to `amp` mm of noise for the `i`th number, the same every time.
fn noise(i: u64, amp: f64) -> f64 {
    let h = i.wrapping_mul(0x9E37_79B9_7F4A_7C15).rotate_left(29).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    ((h >> 11) as f64 / (1_u64 << 53) as f64 - 0.5) * 2.0 * amp
}

/// The faces' points `step` mm apart, mm, each off its place by up to 1.5 mm.
pub(crate) fn points(faces: &[Face], step: f64) -> Vec<[f64; 3]> {
    let mut out = Vec::new();
    let mut n = 0_u64;
    for f in faces {
        let (lu, lv) = (f.u.iter().map(|v| v * v).sum::<f64>().sqrt(), f.v.iter().map(|v| v * v).sum::<f64>().sqrt());
        let (nu, nv) = ((lu / step).floor() as usize, (lv / step).floor() as usize);
        for i in 0..=nu {
            for j in 0..=nv {
                let (a, b) = (i as f64 * step, j as f64 * step);
                if f.holes.iter().any(|h| a > h[0] && a < h[1] && b > h[2] && b < h[3]) {
                    continue;
                }
                let p: [f64; 3] = std::array::from_fn(|k| f.o[k] + f.u[k] * a / lu + f.v[k] * b / lv);
                n += 3;
                out.push([p[0] + noise(n, 1.5), p[1] + noise(n + 1, 1.5), p[2] + noise(n + 2, 1.5)]);
            }
        }
    }
    out
}

/// A folder of this test's own; those of test runs that have ended cleared away (where the system lists its processes in
/// `/proc`; elsewhere those over an hour old), so scans written for tests don't pile up.
fn folder(test: &str) -> PathBuf {
    let procs = std::path::Path::new("/proc/self").exists();
    for e in std::fs::read_dir(std::env::temp_dir()).into_iter().flatten().flatten() {
        let name = e.file_name().to_string_lossy().into_owned();
        let Some(pid) = name.strip_prefix("bimcraft-scan-").and_then(|r| r.split('-').next()) else { continue };
        let ended = if procs {
            pid != std::process::id().to_string() && !std::path::Path::new("/proc").join(pid).exists()
        } else {
            e.metadata().and_then(|m| m.modified()).ok().and_then(|t| t.elapsed().ok()).is_some_and(|d| d.as_secs() > 3600)
        };
        if ended {
            let _ = std::fs::remove_dir_all(e.path());
        }
    }
    let dir = std::env::temp_dir().join(format!("bimcraft-scan-{}-{test}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

/// `points` (mm) written as an XYZ file in metres, `name` in the test's folder.
fn xyz(test: &str, name: &str, points: &[[f64; 3]]) -> String {
    use std::fmt::Write;
    let mut text = String::with_capacity(points.len() * 30);
    for p in points {
        let _ = writeln!(text, "{:.4} {:.4} {:.4}", p[0] / 1000.0, p[1] / 1000.0, p[2] / 1000.0);
    }
    let path = folder(test).join(name);
    std::fs::write(&path, text).unwrap();
    path.to_string_lossy().into_owned()
}

/// The flat scanned `step` mm apart, brought in where its file's coordinates put it, with an index or without: its element's
/// id, and every point of it, mm.
fn scanned(s: &mut Session, test: &str, step: f64, index: bool) -> (u64, Vec<[f64; 3]>) {
    let pts = points(&flat(), step);
    let path = xyz(test, "flat.xyz", &pts);
    // A small sample, so the index has levels below it as a real scan's has.
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let r = run(s, "point_cloud", json!({"path": path, "origin": "file", "index": index}));
    (r["id"].as_u64().unwrap(), pts)
}

/// The scan an element places.
fn cloud_of(s: &Session, id: u64) -> &crate::cloud::Cloud {
    let Some(crate::model::Element::PointCloud(pc)) = s.model.elements.get(id) else { panic!("{id} is no point cloud") };
    &s.model.clouds[&pc.cloud]
}

#[test]
fn a_scan_gives_its_points_in_a_box_as_finely_as_asked_from_its_index_too() {
    let mut s = Session::new();
    let (id, pts) = scanned(&mut s, "box", 50.0, true);
    let cloud = cloud_of(&s, id).clone();
    assert!(cloud.indexed().is_some() && cloud.len() < pts.len(), "the index holds most of it");
    let o = cloud.origin();
    let all = cloud.points_in([-1e7; 3], [1e7; 3], 0.0, usize::MAX, None).unwrap();
    assert_eq!(all.len(), pts.len(), "every point, the project's and the index's");
    // The partition on x 6000, ground floor: exactly the points in it, from the scan's middle.
    let (lo, hi) = ([5910.0, 2025.0, 25.0], [6090.0, 6025.0, 2675.0]);
    let want = pts.iter().filter(|p| (0..3).all(|k| (lo[k]..=hi[k]).contains(&p[k]))).count();
    let rel = |v: [f64; 3]| std::array::from_fn(|k| v[k] - o[k]);
    let got = cloud.points_in(rel(lo), rel(hi), 0.0, usize::MAX, None).unwrap();
    assert_eq!(got.len(), want);
    assert!(got.iter().all(|p| (0..3).all(|k| (rel(lo)[k]..=rel(hi)[k]).contains(&f64::from(p[k])))));
    // Coarser where asked: fewer, but still the wall; the same every time; no more than asked for.
    let coarse = cloud.points_in(rel(lo), rel(hi), 400.0, usize::MAX, None).unwrap();
    assert!(!coarse.is_empty() && coarse.len() < got.len() / 2, "{} of {}", coarse.len(), got.len());
    assert_eq!(cloud.points_in(rel(lo), rel(hi), 400.0, usize::MAX, None).unwrap(), coarse);
    assert!(cloud.points_in(rel(lo), rel(hi), 0.0, 1000, None).unwrap().len() <= 1000);
    // A box that isn't one, or a spacing that isn't.
    assert!(cloud.points_in([f64::NAN; 3], [0.0; 3], 0.0, 10, None).is_err());
    assert!(cloud.points_in([1.0; 3], [0.0; 3], 0.0, 10, None).is_err());
    assert!(cloud.points_in([0.0; 3], [1.0; 3], -1.0, 10, None).is_err());
    // Cancel stops it.
    let p = Progress::new();
    p.cancel();
    assert!(cloud.points_in([-1e7; 3], [1e7; 3], 0.0, usize::MAX, Some(&p)).is_err_and(|e| e.contains("cancel")));
    // Without an index, the points the project holds.
    let mut plain = Session::new();
    let (id, _) = scanned(&mut plain, "box-plain", 50.0, false);
    let got = cloud_of(&plain, id).points_in(rel(lo), rel(hi), 0.0, usize::MAX, None).unwrap();
    assert_eq!(got.len(), want);
}

/// What `scan_levels` says of each storey: its floor, ceiling, slab and confidence.
fn storeys(r: &Value) -> Vec<(f64, f64, f64)> {
    r["storeys"]
        .as_array()
        .unwrap_or_else(|| panic!("{r}"))
        .iter()
        .map(|s| (s["elevation"].as_f64().unwrap(), s["ceiling"].as_f64().unwrap_or(f64::NAN), s["confidence"].as_f64().unwrap()))
        .collect()
}

#[test]
fn scan_levels_finds_each_storey_by_its_floor_and_ceiling_and_leaves_the_furniture_out() {
    let mut s = Session::new();
    let (id, _) = scanned(&mut s, "levels", 50.0, true);
    let levels = s.model.levels().len();
    let before = run(&mut s, "inspect", json!({}))["history"].clone();
    let r = run(&mut s, "scan_levels", json!({"cloud": id}));
    let found = storeys(&r);
    assert_eq!(found.len(), 2, "{r}");
    for ((floor, ceiling, sure), (f, c)) in found.iter().zip([(0.0, 2700.0), (3000.0, 5700.0)]) {
        assert!((floor - f).abs() <= 10.0 && (ceiling - c).abs() <= 10.0 && *sure >= 0.8, "{r}");
    }
    // The slab between them, from the lower ceiling to the upper floor.
    assert!((r["storeys"][0]["slab"].as_f64().unwrap() - 300.0).abs() <= 20.0, "{r}");
    // The table's top and the cabinet's are too small to be floors; the roof and the ground are no storeys.
    let kinds: Vec<(f64, &str)> =
        r["surfaces"].as_array().unwrap().iter().map(|f| (f["z"].as_f64().unwrap(), f["kind"].as_str().unwrap())).collect();
    let want = [(-150.0, "ground"), (0.0, "floor"), (2700.0, "ceiling"), (3000.0, "floor"), (5700.0, "ceiling"), (6000.0, "roof")];
    assert_eq!(kinds.len(), want.len(), "{r}");
    for ((z, kind), (wz, wkind)) in kinds.iter().zip(want) {
        assert!((z - wz).abs() <= 10.0 && *kind == wkind, "{r}");
    }
    // A new project's levels stand where the floors are: they're named, and nothing changed.
    assert!(r["storeys"][0]["level"].is_u64() && r["storeys"][1]["level"].is_u64(), "{r}");
    assert_eq!((s.model.levels().len(), run(&mut s, "inspect", json!({}))["history"].clone()), (levels, before));
    // The scan raised a metre: applying makes a level at each floor, in one step.
    let Some(crate::model::Element::PointCloud(pc)) = s.model.elements.get(id) else { panic!() };
    let offset = pc.offset;
    run(&mut s, "modify", json!({"id": id, "offset": offset + 1000.0}));
    let r = run(&mut s, "scan_levels", json!({"cloud": id, "apply": true}));
    let made: Vec<f64> = r["made"].as_array().unwrap().iter().map(|l| s.model.elevation(l.as_u64().unwrap())).collect();
    assert_eq!(made.len(), 2, "{r}");
    assert!((made[0] - 1000.0).abs() <= 10.0 && (made[1] - 4000.0).abs() <= 10.0, "{made:?}");
    run(&mut s, "undo", json!({}));
    assert_eq!(s.model.levels().len(), levels);
    // What it can't take.
    for bad in [
        json!({}),
        json!({"cloud": s.model.levels()[0].0}),
        json!({"cloud": id, "spacing": -1}),
        json!({"cloud": id, "spacing": 1e9}),
        json!({"cloud": id, "min_area": -1}),
        json!({"cloud": id, "apply": "yes"}),
    ] {
        assert!(s.execute("scan_levels", &bad).is_err(), "{bad}");
    }
}

#[test]
fn scan_levels_finds_an_attic_under_a_sloping_roof_a_storey_with_no_ceiling_and_the_ground_open_to_the_sky_none() {
    // An attic 10 by 8 m, its floor at 0, knee walls 1 m high along its long sides, the roof's lining rising from them to a
    // ridge at 4000 along y 4000; the ground round it at -150, open to the sky.
    let k = 3000.0 / 4000.0;
    let mut f = vec![level(-4000.0, -4000.0, 14_000.0, -500.0, -150.0), level(-4000.0, 8500.0, 14_000.0, 12_000.0, -150.0)];
    f.push(level(0.0, 0.0, 10_000.0, 8000.0, 0.0));
    f.push(wall(0.0, 0.0, 10_000.0, 0.0, 0.0, 1000.0));
    f.push(wall(0.0, 8000.0, 10_000.0, 8000.0, 0.0, 1000.0));
    f.push(face([0.0, 0.0, 1000.0], [10_000.0, 0.0, 0.0], [0.0, 4000.0, 4000.0 * k]));
    f.push(face([0.0, 8000.0, 1000.0], [10_000.0, 0.0, 0.0], [0.0, -4000.0, 4000.0 * k]));
    let mut s = Session::new();
    let pts = points(&f, 50.0);
    let path = xyz("attic", "attic.xyz", &pts);
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let r = run(&mut s, "scan_levels", json!({"cloud": id}));
    let found = storeys(&r);
    assert_eq!(found.len(), 1, "{r}");
    assert!(found[0].0.abs() <= 10.0 && found[0].1.is_nan() && found[0].2 >= 0.8, "the attic's floor, no ceiling over it: {r}");
    let ground = r["surfaces"].as_array().unwrap().iter().find(|f| (f["z"].as_f64().unwrap() + 150.0).abs() <= 10.0);
    assert!(ground.is_some_and(|g| g["kind"] != "floor"), "the ground round it, open to the sky, no floor: {r}");
}

#[test]
fn scan_levels_takes_two_wings_side_by_side_with_floors_a_step_apart_for_one_storey_at_the_larger_s_floor() {
    // Under one sloping roof, a west wing 10 by 8 m with its floor at 0 and an east wing 6 by 8 m beside it at 300.
    let k = 3000.0 / 4000.0;
    let mut f = vec![level(0.0, 0.0, 10_000.0, 8000.0, 0.0), level(10_000.0, 0.0, 16_000.0, 8000.0, 300.0)];
    // Knee walls along the long sides, and the gable ends.
    for (x0, x1, z0) in [(0.0, 10_000.0, 0.0), (10_000.0, 16_000.0, 300.0)] {
        f.push(wall(x0, 0.0, x1, 0.0, z0, 1000.0));
        f.push(wall(x0, 8000.0, x1, 8000.0, z0, 1000.0));
    }
    f.push(wall(0.0, 0.0, 0.0, 8000.0, 0.0, 2000.0));
    f.push(wall(16_000.0, 0.0, 16_000.0, 8000.0, 300.0, 2000.0));
    f.push(face([0.0, 0.0, 1000.0], [16_000.0, 0.0, 0.0], [0.0, 4000.0, 4000.0 * k]));
    f.push(face([0.0, 8000.0, 1000.0], [16_000.0, 0.0, 0.0], [0.0, -4000.0, 4000.0 * k]));
    let mut s = Session::new();
    let pts = points(&f, 50.0);
    let path = xyz("wings", "wings.xyz", &pts);
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let r = run(&mut s, "scan_levels", json!({"cloud": id}));
    let found = storeys(&r);
    assert_eq!(found.len(), 1, "{r}");
    assert!(found[0].0.abs() <= 10.0, "at the west wing's floor, the larger: {r}");
    assert!(r["storeys"][0]["reasons"].to_string().contains("300"), "it says a part of it lies 300 higher: {r}");
}

/// A wall `scan_walls` proposes: its axis's ends, its thickness and how sure it is.
#[derive(Debug)]
struct Proposed {
    from: [f64; 2],
    to: [f64; 2],
    thickness: f64,
    confidence: f64,
    faces: u64,
}

fn proposed(r: &Value) -> Vec<Proposed> {
    let xy = |v: &Value| [v[0].as_f64().unwrap(), v[1].as_f64().unwrap()];
    r["walls"]
        .as_array()
        .unwrap_or_else(|| panic!("{r}"))
        .iter()
        .map(|w| Proposed {
            from: xy(&w["from"]),
            to: xy(&w["to"]),
            thickness: w["thickness"].as_f64().unwrap(),
            confidence: w["confidence"].as_f64().unwrap(),
            faces: w["faces"].as_u64().unwrap(),
        })
        .collect()
}

/// The proposed wall whose axis runs from near `a` to near `b` (either way round), within `tol` mm.
fn wall_along(walls: &[Proposed], a: [f64; 2], b: [f64; 2], tol: f64) -> Option<&Proposed> {
    let near = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]) <= tol;
    walls.iter().find(|w| (near(w.from, a) && near(w.to, b)) || (near(w.from, b) && near(w.to, a)))
}

#[test]
fn scan_walls_proposes_each_wall_of_a_storey_with_its_thickness_and_leaves_the_cabinet_out() {
    let mut s = Session::new();
    let (id, _) = scanned(&mut s, "walls", 20.0, true);
    let ground = s.model.levels()[0].0;
    let before = s.model.elements.len();
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground}));
    let walls = proposed(&r);
    // The outer walls, 300 thick, their axes 150 outside the rooms, meeting at the corners; the north one seen from inside
    // only, so less sure, but as thick as the others.
    for (a, b) in [([-150.0, -150.0], [10150.0, -150.0]), ([-150.0, -150.0], [-150.0, 8150.0]), ([10150.0, -150.0], [10150.0, 8150.0])] {
        let w = wall_along(&walls, a, b, 60.0).unwrap_or_else(|| panic!("no wall {a:?}–{b:?}: {walls:#?}"));
        assert!((w.thickness - 300.0).abs() <= 20.0 && w.faces == 2 && w.confidence >= 0.8, "{w:?}");
    }
    let north = wall_along(&walls, [-150.0, 8150.0], [10150.0, 8150.0], 60.0).unwrap_or_else(|| panic!("no north wall: {walls:#?}"));
    assert!((north.thickness - 300.0).abs() <= 20.0 && north.faces == 1 && north.confidence < 0.8, "{north:?}");
    // The partitions: through the door, 150 thick; and 100 thick, from the west wall to the other.
    let a = wall_along(&walls, [6000.0, 0.0], [6000.0, 8000.0], 200.0).unwrap_or_else(|| panic!("no partition on x 6000: {walls:#?}"));
    assert!((a.thickness - 150.0).abs() <= 20.0 && a.faces == 2, "{a:?}");
    let b = wall_along(&walls, [0.0, 4000.0], [6000.0, 4000.0], 200.0).unwrap_or_else(|| panic!("no partition on y 4000: {walls:#?}"));
    assert!((b.thickness - 100.0).abs() <= 20.0 && b.faces == 2, "{b:?}");
    // Nothing else: not the cabinet, which doesn't reach the ceiling.
    assert_eq!(walls.len(), 6, "{walls:#?}");
    // It proposes; it built nothing.
    assert_eq!(s.model.elements.len(), before);
    // Applied: a wall each, of a type as thick, in one step.
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground, "apply": true}));
    let made: Vec<u64> = r["made"].as_array().unwrap().iter().map(|v| v.as_u64().unwrap()).collect();
    assert_eq!(made.len(), 6, "{r}");
    let thick: Vec<f64> = made
        .iter()
        .map(|&w| match s.model.elements.get(w) {
            Some(crate::model::Element::Wall(wall)) => s.model.thickness(wall),
            other => panic!("{w} is {other:?}"),
        })
        .collect();
    assert_eq!(thick.iter().filter(|t| (**t - 300.0).abs() <= 20.0).count(), 4, "{thick:?}");
    run(&mut s, "undo", json!({}));
    assert_eq!(s.model.elements.len(), before);
    // Only those asked for, by their keys.
    let keys: Vec<u64> = r["walls"].as_array().unwrap().iter().take(2).map(|w| w["key"].as_u64().unwrap()).collect();
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground, "apply": keys}));
    assert_eq!(r["made"].as_array().unwrap().len(), 2, "{r}");
    // What it can't take.
    for bad in [
        json!({"cloud": id, "level": id}),
        json!({"cloud": ground, "level": ground}),
        json!({"cloud": id, "level": ground, "band": [2000, 1000]}),
        json!({"cloud": id, "level": ground, "band": [0, 1e9]}),
        json!({"cloud": id, "level": ground, "min_length": -5}),
        json!({"cloud": id, "level": ground, "apply": [999_999]}),
    ] {
        assert!(s.execute("scan_walls", &bad).is_err(), "{bad}");
    }
}

#[test]
fn scan_accept_builds_the_levels_and_walls_a_review_kept_without_reading_the_scan_again() {
    let mut s = Session::new();
    let before = s.model.elements.len();
    let levels = s.model.levels().len();
    let r = run(
        &mut s,
        "scan_accept",
        json!({"levels": [0.0, 7300.0], "walls": [{"from": [0, 0], "to": [5000, 0], "thickness": 302}, {"from": [0, 0], "to": [0, 4000], "thickness": 148}], "height": 2650}),
    );
    let made: Vec<u64> = r["made"].as_array().unwrap().iter().map(|v| v.as_u64().unwrap()).collect();
    // A level at 7300 only: one already stands at 0.
    assert_eq!(s.model.levels().len(), levels + 1);
    assert!(crate::scan_model::level_at(&s.model, 7300.0).is_some());
    let walls: Vec<_> = made
        .iter()
        .filter_map(|&id| match s.model.elements.get(id) {
            Some(crate::model::Element::Wall(w)) => Some((s.model.thickness(w), w.height)),
            _ => None,
        })
        .collect();
    assert_eq!(walls.len(), 2, "{r}");
    assert!(walls.iter().any(|(t, _)| *t == 300.0) && walls.iter().any(|(t, _)| *t == 150.0), "{walls:?}");
    assert!(walls.iter().all(|(_, h)| (*h - 2650.0).abs() < 1e-6), "{walls:?}");
    // One step.
    run(&mut s, "undo", json!({}));
    assert_eq!(s.model.elements.len(), before);
    for bad in [
        json!({"levels": "x"}),
        json!({"levels": [f64::MAX]}),
        json!({"walls": [{"from": [0, 0], "to": [1000, 0]}]}),
        json!({"walls": [{"from": [0, 0], "to": [1000, 0], "thickness": -1}]}),
        json!({"walls": [{"from": [0], "to": [1000, 0], "thickness": 200}]}),
        json!({"walls": [{"from": [0, 0], "to": [1000, 0], "thickness": 200}], "height": 0}),
    ] {
        assert!(s.execute("scan_accept", &bad).is_err(), "{bad}");
    }
    assert_eq!(s.model.elements.len(), before);
}

/// The flat with a porch along its east side instead of the ground there: a terrace level with its floor, under a ceiling
/// 2700 high, and four pillars 400 square on x 12800 to 13200 carrying a beam as wide from 2300 up, planters between them.
fn porch() -> Vec<Face> {
    let mut f: Vec<Face> = flat().into_iter().filter(|f| !(f.o == [10300.0, -300.0, -150.0])).collect();
    f.push(level(10300.0, -300.0, 13600.0, 8300.0, 0.0));
    f.push(level(10300.0, -300.0, 12800.0, 8300.0, 2700.0));
    for y in [0.0, 2600.0, 5200.0, 7600.0] {
        let (x0, x1, y1) = (12800.0, 13200.0, y + 400.0);
        f.push(wall(x0, y, x1, y, 0.0, 2300.0));
        f.push(wall(x0, y1, x1, y1, 0.0, 2300.0));
        f.push(wall(x0, y, x0, y1, 0.0, 2300.0));
        f.push(wall(x1, y, x1, y1, 0.0, 2300.0));
    }
    // Planters 600 high between the pillars, in their line.
    for (y0, y1) in [(400.0, 2600.0), (3000.0, 5200.0), (5600.0, 7600.0)] {
        let (a, b) = (y0 + 300.0, y1 - 300.0);
        f.push(wall(12850.0, a, 13150.0, a, 0.0, 600.0));
        f.push(wall(12850.0, b, 13150.0, b, 0.0, 600.0));
        f.push(wall(12850.0, a, 12850.0, b, 0.0, 600.0));
        f.push(wall(13150.0, a, 13150.0, b, 0.0, 600.0));
    }
    // The beam: its two sides and its underside.
    f.push(wall(12800.0, -300.0, 12800.0, 8300.0, 2300.0, 2700.0));
    f.push(wall(13200.0, -300.0, 13200.0, 8300.0, 2300.0, 2700.0));
    f.push(level(12800.0, -300.0, 13200.0, 8300.0, 2300.0));
    f
}

#[test]
fn scan_look_draws_the_scan_cut_through_a_storey_with_the_proposed_walls_and_a_grid_in_millimetres() {
    let mut s = Session::new();
    let (id, _) = scanned(&mut s, "look", 25.0, false);
    let level = s.model.levels()[0].0;
    let walls_reply = run(&mut s, "scan_walls", json!({"cloud": id, "level": level}));
    let walls = walls_reply["walls"].clone();
    let before = (s.model.elements.len(), run(&mut s, "inspect", json!({}))["history"].clone());
    let r = run(&mut s, "scan_look", json!({"cloud": id, "level": level, "walls": walls, "size": 800}));
    assert_eq!((s.model.elements.len(), run(&mut s, "inspect", json!({}))["history"].clone()), before, "it changes nothing");
    let png = crate::texture::unbase64(r["pngBase64"].as_str().unwrap()).unwrap();
    let pm = tiny_skia::Pixmap::decode_png(&png).unwrap();
    assert!(pm.width().max(pm.height()) == 800, "{} x {}", pm.width(), pm.height());
    // Where a model point lands: from the reply's corner and scale.
    let (x0, y1, k) = (r["box"][0][0].as_f64().unwrap(), r["box"][1][1].as_f64().unwrap(), r["mm_per_px"].as_f64().unwrap());
    let px = |x: f64, y: f64| -> [u8; 3] {
        let (i, j) = (((x - x0) / k) as u32, ((y1 - y) / k) as u32);
        let c = pm.pixel(i, j).unwrap();
        [c.red(), c.green(), c.blue()]
    };
    // The south wall's inner face scanned, dark; the room's middle, under the band, empty and pale.
    let dark = |c: [u8; 3]| c.iter().map(|v| u32::from(*v)).sum::<u32>() < 450;
    assert!((-2..=2).any(|d| dark(px(5000.0, f64::from(d) * k))), "the wall's face at y 0");
    assert!(!dark(px(3000.0, 2500.0)), "the room's middle");
    // A proposed wall drawn in colour along its axis: the partition on x 6000.
    let coloured = |c: [u8; 3]| c.iter().max().unwrap() - c.iter().min().unwrap() > 80;
    assert!((-3..=3).any(|d| coloured(px(6000.0 + f64::from(d) * k, 6000.0))), "the partition proposed");
    assert!(r["grid"].as_f64().unwrap() >= 500.0 && r["band"].is_array(), "{r}");
    // `walls: true` runs scan_walls itself and draws what it finds, the same picture.
    let found = run(&mut s, "scan_look", json!({"cloud": id, "level": level, "walls": true, "size": 800}));
    assert_eq!(found["proposed"], json!(walls.as_array().unwrap().len()), "{found}");
    assert_eq!(found["band"], walls_reply["band"], "the picture cuts the band the walls were found in");
    // With them, what the picture shows: each wall's key, ends, thickness, faces and how sure, so an agent reads them there.
    let keys = |v: &Value| -> Vec<u64> { v.as_array().unwrap().iter().map(|w| w["key"].as_u64().unwrap()).collect() };
    assert_eq!(keys(&found["walls"]), keys(&walls), "{found}");
    let one = &found["walls"][0];
    assert_eq!((&one["from"], &one["thickness"], &one["faces"]), (&walls[0]["from"], &walls[0]["thickness"], &walls[0]["faces"]));
    // A box shows those in it only: the partition on x 6000, not the walls far west of it.
    let zoom =
        run(&mut s, "scan_look", json!({"cloud": id, "level": level, "walls": true, "size": 400, "box": [[5500, 2000], [6500, 4000]]}));
    let near: Vec<u64> = walls
        .as_array()
        .unwrap()
        .iter()
        .filter(|w| {
            w["from"][0].as_f64().unwrap().min(w["to"][0].as_f64().unwrap()) <= 6500.0
                && w["from"][0].as_f64().unwrap().max(w["to"][0].as_f64().unwrap()) >= 5500.0
        })
        .filter(|w| {
            w["from"][1].as_f64().unwrap().min(w["to"][1].as_f64().unwrap()) <= 4000.0
                && w["from"][1].as_f64().unwrap().max(w["to"][1].as_f64().unwrap()) >= 2000.0
        })
        .map(|w| w["key"].as_u64().unwrap())
        .collect();
    assert!(!near.is_empty() && near.len() < walls.as_array().unwrap().len(), "{near:?}");
    assert_eq!(keys(&zoom["walls"]), near, "{zoom}");
    assert!(s.execute("scan_look", &json!({"cloud": id, "walls": true, "section": {"from": [0, 0], "to": [5000, 0]}})).is_err());
    // Both replies give the band as elevations: on a level that is not at 0 the picture still cuts where the walls were found.
    let raised = run(&mut s, "level", json!({"elevation": 300.0, "name": "Raised"}))["id"].as_u64().unwrap();
    let walls_up = run(&mut s, "scan_walls", json!({"cloud": id, "level": raised}));
    let up = run(&mut s, "scan_look", json!({"cloud": id, "level": raised, "walls": true, "size": 400}));
    assert_eq!(up["band"], walls_up["band"], "{up} {walls_up}");
    assert!(up["points"].as_u64().unwrap() > 0, "{up}");
    // The legend says how a sloping surface the band cuts looks, so it is not taken for walls.
    assert!(found["legend"].as_str().unwrap().contains("a sloping surface"), "{found}");
    // And how to read a proposal seen from one side: on a black line at the building's edge it is the outer wall (a model judging
    // from the picture threw these away until told).
    assert!(found["legend"].as_str().unwrap().contains("seen from one side"), "{found}");
    // A level given by its elevation is refused with the levels by id, so an agent can pick one.
    let e = s.execute("scan_look", &json!({"cloud": id, "level": 0})).unwrap_err();
    assert!(e.contains(&format!("{level} (")) && e.contains("at 0 mm"), "{e}");
    // A picture of nothing says so, and where to look instead.
    let empty = run(
        &mut s,
        "scan_look",
        json!({"cloud": id, "level": level, "section": {"from": [90000, 90000], "to": [95000, 90000]}, "size": 300}),
    );
    assert!(empty["points"] == json!(0) && empty["note"].as_str().is_some_and(|n| n.contains("no points")), "{empty}");
    // What it can't take.
    for bad in [
        json!({"cloud": id, "box": [[0, 0], [50, 50]]}),
        json!({"cloud": id, "level": level, "size": 1e9}),
        json!({"cloud": id, "level": level, "walls": "x"}),
        json!({"cloud": id, "section": {"from": [0, 0], "to": [0, 0]}}),
        json!({"cloud": id, "section": {"from": [0, 0], "to": [5000, 0], "depth": -1}}),
    ] {
        assert!(s.execute("scan_look", &bad).is_err(), "{bad}");
    }
}

#[test]
fn scan_look_cuts_a_section_through_the_scan_with_its_heights_and_the_levels_drawn() {
    let mut s = Session::new();
    let (id, _) = scanned(&mut s, "look-section", 25.0, false);
    // Across the house west to east at y 2500: the floor and the ceiling are lines, the walls at x 0, 6000 and 10000 stand.
    let r =
        run(&mut s, "scan_look", json!({"cloud": id, "section": {"from": [-1000, 2500], "to": [11000, 2500], "depth": 200}, "size": 900}));
    let pm = tiny_skia::Pixmap::decode_png(&crate::texture::unbase64(r["pngBase64"].as_str().unwrap()).unwrap()).unwrap();
    let (z1, k) = (r["heights"][1].as_f64().unwrap(), r["mm_per_px"].as_f64().unwrap());
    let px = |along: f64, z: f64| -> [u8; 3] {
        let c = pm.pixel((along / k) as u32, ((z1 - z) / k) as u32).unwrap();
        [c.red(), c.green(), c.blue()]
    };
    let dark = |c: [u8; 3]| c.iter().map(|v| u32::from(*v)).sum::<u32>() < 450;
    let near = |along: f64, z: f64, da: i32, dz: i32| {
        (-da..=da).any(|i| (-dz..=dz).any(|j| dark(px(along + f64::from(i) * k, z + f64::from(j) * k))))
    };
    assert!(near(4000.0, 0.0, 0, 2), "the floor at z 0");
    assert!(near(1000.0 + 6000.0, 1500.0, 8, 0), "the partition at x 6000 stands at 1500 (its faces 90 mm each side)");
    assert!(!dark(px(4000.0, 1500.0)), "the room is empty at 1500");
    // The levels as lines, labelled.
    assert_eq!(r["levels"].as_array().map(Vec::len), Some(s.model.levels().len()), "{r}");
    assert!(r["legend"].as_str().unwrap().contains("section"), "{r}");
}

#[test]
fn scan_walls_leaves_out_a_beam_on_pillars_which_stands_on_nothing_between_them() {
    let mut s = Session::new();
    let pts = points(&porch(), 20.0);
    let path = xyz("porch", "porch.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels()[0].0;
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground}));
    let walls = proposed(&r);
    // Nothing along the pillars' line.
    assert!(!walls.iter().any(|w| (w.from[0] - 13000.0).abs() < 400.0 && (w.to[0] - 13000.0).abs() < 400.0), "{walls:#?}");
    // The house's walls as before.
    let east = wall_along(&walls, [10150.0, -150.0], [10150.0, 8150.0], 60.0).unwrap_or_else(|| panic!("no east wall: {walls:#?}"));
    assert!((east.thickness - 300.0).abs() <= 20.0 && east.faces == 2, "{east:?}");
    assert_eq!(walls.len(), 6, "{walls:#?}");
    // Said why.
    let dropped = r["dropped"].as_array().unwrap();
    assert!(dropped.iter().any(|w| w["why"].as_str().is_some_and(|y| y.contains("pillars"))), "{dropped:#?}");
    // The pillars themselves are columns, 400 square, under the beam.
    let columns = columns_of(&r);
    assert_eq!(columns.len(), 4, "{columns:?}");
    for y in [0.0, 2600.0, 5200.0, 7600.0] {
        let c = columns.iter().find(|c| (c.0[0] - 13000.0).abs() <= 40.0 && (c.0[1] - y - 200.0).abs() <= 40.0);
        assert!(c.is_some_and(|c| !c.3 && (c.1 - 400.0).abs() <= 30.0 && (c.2 - 400.0).abs() <= 30.0), "{y}: {columns:?}");
    }
}

/// The flat with its north wall scanned from outside only on the ground floor: its outer face runs on down to the ground,
/// 150 under the floor, and nothing of its inside was scanned. A post 150 square stands outdoors 1300 north of it, in the
/// line of the partition on x 6000.
fn outside_only() -> Vec<Face> {
    let mut f: Vec<Face> = flat().into_iter().filter(|f| f.o != [0.0, 8000.0, 0.0]).collect();
    f.push(wall(-300.0, 8300.0, 10300.0, 8300.0, -150.0, 5700.0));
    let (y0, y1) = (9300.0, 9450.0);
    f.push(wall(5925.0, y0, 5925.0, y1, -150.0, 2700.0));
    f.push(wall(6075.0, y0, 6075.0, y1, -150.0, 2700.0));
    f.push(wall(5925.0, y0, 6075.0, y0, -150.0, 2700.0));
    f.push(wall(5925.0, y1, 6075.0, y1, -150.0, 2700.0));
    f
}

#[test]
fn scan_walls_puts_a_wall_seen_from_outside_only_behind_its_face_and_stops_a_wall_where_the_floor_does() {
    let mut s = Session::new();
    let pts = points(&outside_only(), 20.0);
    let path = xyz("outside", "outside.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels()[0].0;
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground}));
    let walls = proposed(&r);
    // The north wall's outer face runs on down past the floor: the room it was seen from is outdoors, and the wall lies
    // behind it, over the floor, not out on the ground.
    let north = walls
        .iter()
        .find(|w| (w.from[1] - w.to[1]).abs() < 50.0 && w.from[1] > 7500.0)
        .unwrap_or_else(|| panic!("no north wall: {walls:#?}"));
    let y = (north.from[1] + north.to[1]) / 2.0;
    assert!(north.faces == 1 && y < 8300.0 && y - north.thickness / 2.0 >= 7900.0, "{north:?}");
    // The partition stops at the north wall: its faces' line runs on to the post outdoors, which stands off the floor.
    let partition = walls
        .iter()
        .find(|w| (w.from[0] - 6000.0).abs() < 100.0 && (w.to[0] - 6000.0).abs() < 100.0)
        .unwrap_or_else(|| panic!("no partition: {walls:#?}"));
    assert!(partition.from[1].max(partition.to[1]) <= 8800.0, "{partition:?}");
}

/// The flat with two columns in its ground floor, floor to ceiling: a round one 300 across at (3000, 6000), as 24 flat
/// facets, and a square one 300 wide at (8000, 2000).
fn columned() -> Vec<Face> {
    let mut f = flat();
    let (c, r) = ([3000.0, 6000.0], 150.0);
    for i in 0..24 {
        let (a, b) = (f64::from(i) * 15.0_f64.to_radians(), f64::from(i + 1) * 15.0_f64.to_radians());
        f.push(wall(c[0] + r * a.cos(), c[1] + r * a.sin(), c[0] + r * b.cos(), c[1] + r * b.sin(), 0.0, 2700.0));
    }
    let (x0, y0, x1, y1) = (7850.0, 1850.0, 8150.0, 2150.0);
    f.push(wall(x0, y0, x1, y0, 0.0, 2700.0));
    f.push(wall(x1, y0, x1, y1, 0.0, 2700.0));
    f.push(wall(x1, y1, x0, y1, 0.0, 2700.0));
    f.push(wall(x0, y1, x0, y0, 0.0, 2700.0));
    f
}

/// The columns `scan_walls` proposed: where, how wide and deep, and whether round.
fn columns_of(r: &Value) -> Vec<([f64; 2], f64, f64, bool)> {
    r["columns"]
        .as_array()
        .unwrap_or_else(|| panic!("no columns: {r}"))
        .iter()
        .map(|c| {
            let at = [c["at"][0].as_f64().unwrap(), c["at"][1].as_f64().unwrap()];
            (at, c["width"].as_f64().unwrap(), c["depth"].as_f64().unwrap(), c["round"].as_bool().unwrap())
        })
        .collect()
}

#[test]
fn scan_walls_proposes_the_columns_standing_free_round_or_square_and_scan_accept_builds_them() {
    let mut s = Session::new();
    let pts = points(&columned(), 20.0);
    let path = xyz("columned", "columned.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels()[0].0;
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground}));
    let columns = columns_of(&r);
    // The two columns, and nothing else: not the cabinet, which stops short of the band over the doors, nor a wall's end.
    assert_eq!(columns.len(), 2, "{columns:?}");
    let near = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]) <= 40.0;
    let round = columns.iter().find(|c| near(c.0, [3000.0, 6000.0])).unwrap_or_else(|| panic!("{columns:?}"));
    assert!(round.3 && (round.1 - 300.0).abs() <= 30.0, "{round:?}");
    let square = columns.iter().find(|c| near(c.0, [8000.0, 2000.0])).unwrap_or_else(|| panic!("{columns:?}"));
    assert!(!square.3 && (square.1 - 300.0).abs() <= 30.0 && (square.2 - 300.0).abs() <= 30.0, "{square:?}");
    // Their keys follow the walls'.
    let keys: Vec<u64> =
        r["walls"].as_array().unwrap().iter().chain(r["columns"].as_array().unwrap()).map(|w| w["key"].as_u64().unwrap()).collect();
    assert_eq!(keys, (1..=keys.len() as u64).collect::<Vec<_>>());
    // Built from a review, without the scan: a column type as wide (round or not), reused when there is one.
    let before = s.model.elements.len();
    let list: Vec<Value> = r["columns"].as_array().unwrap().clone();
    let made = run(&mut s, "scan_accept", json!({"columns": list, "level": ground, "height": 2700}))["made"].as_array().unwrap().len();
    assert_eq!(made, 2);
    let built: Vec<(f64, bool)> = s
        .model
        .elements
        .iter()
        .filter_map(|(_, e)| match e {
            crate::model::Element::Column(c) => s.model.types.column.get(&c.type_name).map(|t| (t.width, t.round)),
            _ => None,
        })
        .collect();
    assert_eq!(built.len(), 2, "{built:?}");
    assert!(built.iter().any(|(w, r)| *r && (w - 300.0).abs() <= 30.0) && built.iter().any(|(_, r)| !*r), "{built:?}");
    run(&mut s, "undo", json!({}));
    assert_eq!(s.model.elements.len(), before);
    for bad in [
        json!({"columns": [{"at": [0, 0], "width": -5, "depth": 300}], "level": ground}),
        json!({"columns": [{"at": [0], "width": 300, "depth": 300}], "level": ground}),
        json!({"columns": "x", "level": ground}),
    ] {
        assert!(s.execute("scan_accept", &bad).is_err(), "{bad}");
    }
}

#[test]
fn scan_walls_does_not_pair_a_face_that_stands_with_a_ceiling_s_step_beside_it() {
    // In the flat's east room, a glazed front seen from one side, floor to ceiling on x 8000, and 300 mm east of it the
    // edge of a ceiling lowered by 300, which hangs: together they are no wall 300 thick.
    let mut f = flat();
    f.push(wall(8000.0, 1000.0, 8000.0, 4000.0, 0.0, 2700.0));
    f.push(wall(8300.0, 1000.0, 8300.0, 4000.0, 2400.0, 2700.0));
    let mut s = Session::new();
    let pts = points(&f, 20.0);
    let path = xyz("step", "step.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels()[0].0;
    let walls = proposed(&run(&mut s, "scan_walls", json!({"cloud": id, "level": ground})));
    let x = |w: &Proposed| (w.from[0] + w.to[0]) / 2.0;
    assert!(!walls.iter().any(|w| w.faces == 2 && (x(w) - 8150.0).abs() < 100.0), "{walls:#?}");
}

#[test]
fn scan_walls_keeps_an_outer_wall_beside_a_strip_whose_floor_is_lower_under_the_storey_s_ceiling() {
    // In the flat's east room, a partition 100 thick on x 8600, and east of it a strip as long as the room whose floor lies
    // 400 lower, under the same ceiling: the east wall stands beside no floor of the storey's, but under its ceiling.
    let mut f: Vec<Face> = flat()
        .into_iter()
        .filter(|f| !(f.o == [0.0, 0.0, 0.0] && f.v[2] == 0.0) && !((8500.0..=9100.0).contains(&f.o[0]) && f.o[1] == 7400.0))
        .collect();
    f.push(level(0.0, 0.0, 8550.0, 8000.0, 0.0));
    f.push(level(8650.0, 0.0, 10000.0, 8000.0, -400.0));
    f.push(wall(8550.0, 0.0, 8550.0, 8000.0, 0.0, 2700.0));
    f.push(wall(8650.0, 0.0, 8650.0, 8000.0, -400.0, 2700.0));
    f.push(wall(10000.0, 0.0, 10000.0, 8000.0, -400.0, 0.0));
    let mut s = Session::new();
    let pts = points(&f, 20.0);
    let path = xyz("strip", "strip.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels().into_iter().min_by(|a, b| a.1.elevation.total_cmp(&b.1.elevation)).map(|(id, _)| id).unwrap();
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground}));
    let walls = proposed(&r);
    let east = wall_along(&walls, [10150.0, -150.0], [10150.0, 8150.0], 60.0)
        .unwrap_or_else(|| panic!("no east wall: {walls:#?}\ndropped: {:#}", r["dropped"]));
    assert!((east.thickness - 300.0).abs() <= 20.0 && east.faces == 2, "{east:?}");
    let partition = wall_along(&walls, [8600.0, 0.0], [8600.0, 8000.0], 200.0).unwrap_or_else(|| panic!("no partition: {walls:#?}"));
    assert!((partition.thickness - 100.0).abs() <= 20.0, "{partition:?}");
}

#[test]
fn scan_walls_proposes_a_pillar_by_a_wall_s_end_in_line_with_its_face_and_stops_the_wall_at_it() {
    // In the flat's east room, a wall 150 thick on y 2000 from x 7000 to 8450, and 250 past its end a pillar 600 square,
    // its south face in line with the wall's: the wall's face runs on along the pillar, but the pillar is no wall's.
    let mut f = flat();
    f.push(wall(7000.0, 1925.0, 8450.0, 1925.0, 0.0, 2700.0));
    f.push(wall(7000.0, 2075.0, 8450.0, 2075.0, 0.0, 2700.0));
    f.push(wall(7000.0, 1925.0, 7000.0, 2075.0, 0.0, 2700.0));
    f.push(wall(8450.0, 1925.0, 8450.0, 2075.0, 0.0, 2700.0));
    f.push(wall(8700.0, 1925.0, 9300.0, 1925.0, 0.0, 2700.0));
    f.push(wall(8700.0, 2525.0, 9300.0, 2525.0, 0.0, 2700.0));
    f.push(wall(8700.0, 1925.0, 8700.0, 2525.0, 0.0, 2700.0));
    f.push(wall(9300.0, 1925.0, 9300.0, 2525.0, 0.0, 2700.0));
    let mut s = Session::new();
    let pts = points(&f, 20.0);
    let path = xyz("pier", "pier.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels()[0].0;
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground}));
    let columns = columns_of(&r);
    let c = columns.iter().find(|c| (c.0[0] - 9000.0).abs() <= 60.0 && (c.0[1] - 2225.0).abs() <= 60.0);
    assert!(c.is_some_and(|c| (c.1 - 600.0).abs() <= 40.0 && (c.2 - 600.0).abs() <= 40.0), "{columns:?}\n{:#}", r["walls"]);
    let walls = proposed(&r);
    let w = walls
        .iter()
        .find(|w| (w.from[1] - 2000.0).abs() < 60.0 && (w.to[1] - 2000.0).abs() < 60.0)
        .unwrap_or_else(|| panic!("no wall on y 2000: {walls:#?}"));
    assert!(w.from[0].max(w.to[0]) <= 8720.0 && w.from[0].min(w.to[0]) <= 7100.0, "{w:?}");
}

#[test]
fn scan_walls_leaves_out_a_face_seen_from_one_side_whose_points_are_faint_a_reflection() {
    // The flat as bright as a wall's paint, and in its east room a face floor to ceiling on x 8000 from y 1000 to 4000, seen
    // from one side, its points faint: what a pane of glass mirrors.
    let lit = |pts: Vec<[f64; 3]>, i: f64| pts.into_iter().map(move |p| (p, i));
    let mut pts: Vec<([f64; 3], f64)> = lit(points(&flat(), 20.0), 150.0).collect();
    pts.extend(lit(points(&[wall(8000.0, 1000.0, 8000.0, 4000.0, 0.0, 2700.0)], 20.0), 5.0));
    pts.push(([0.0, 0.0, 0.0], 0.0));
    pts.push(([0.0, 0.0, 0.0], 255.0));
    use std::fmt::Write;
    let mut text = String::new();
    for (p, i) in &pts {
        let _ = writeln!(text, "{:.4} {:.4} {:.4} {i}", p[0] / 1000.0, p[1] / 1000.0, p[2] / 1000.0);
    }
    let path = folder("faint").join("faint.xyz");
    std::fs::write(&path, text).unwrap();
    let mut s = Session::new();
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path.to_string_lossy(), "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels()[0].0;
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground}));
    let walls = proposed(&r);
    let x = |w: &Proposed| (w.from[0] + w.to[0]) / 2.0;
    assert!(!walls.iter().any(|w| (x(w) - 8000.0).abs() < 400.0 && (w.from[0] - w.to[0]).abs() < 50.0), "{walls:#?}");
    let dropped = r["dropped"].as_array().unwrap();
    assert!(dropped.iter().any(|w| w["why"].as_str().is_some_and(|y| y.contains("faint"))), "{dropped:#?}");
    // The flat's walls as before.
    let east = wall_along(&walls, [10150.0, -150.0], [10150.0, 8150.0], 60.0).unwrap_or_else(|| panic!("no east wall: {walls:#?}"));
    assert!((east.thickness - 300.0).abs() <= 20.0 && east.faces == 2, "{east:?}");
}

#[test]
fn scan_walls_reads_a_wall_whose_band_is_a_window_s_glass_under_the_window() {
    // The flat's east wall with a window 5 m wide from 1 m up to the ceiling: over its sill the band sees only its glass,
    // faint, in the middle of the wall; under it the parapet's two faces, 300 apart, the inner one behind two radiators.
    let lit = |pts: Vec<[f64; 3]>, i: f64| pts.into_iter().map(move |p| (p, i));
    let mut f: Vec<Face> = flat().into_iter().filter(|f| f.o != [10000.0, 0.0, 0.0] && f.o != [10300.0, -300.0, 0.0]).collect();
    let mut inner = wall(10000.0, 0.0, 10000.0, 8000.0, 0.0, 2700.0);
    inner.holes.push([1500.0, 6500.0, 1000.0, 2700.0]);
    // Two radiators under the window hide the parapet's inner face: it is seen in three pieces.
    for y in [2500.0, 4500.0] {
        inner.holes.push([y, y + 400.0, 100.0, 900.0]);
        f.push(wall(9850.0, y, 9850.0, y + 400.0, 200.0, 800.0));
    }
    let mut outer = wall(10300.0, -300.0, 10300.0, 8300.0, 0.0, 5700.0);
    outer.holes.push([1800.0, 6800.0, 1000.0, 2700.0]);
    f.push(inner);
    f.push(outer);
    let mut pts: Vec<([f64; 3], f64)> = lit(points(&f, 20.0), 150.0).collect();
    // The glass seen on past the window's jamb, 800 into the wall beside it.
    pts.extend(lit(points(&[wall(10150.0, 700.0, 10150.0, 6500.0, 1000.0, 2700.0)], 20.0), 5.0));
    pts.push(([0.0, 0.0, 0.0], 0.0));
    pts.push(([0.0, 0.0, 0.0], 255.0));
    use std::fmt::Write;
    let mut text = String::new();
    for (p, i) in &pts {
        let _ = writeln!(text, "{:.4} {:.4} {:.4} {i}", p[0] / 1000.0, p[1] / 1000.0, p[2] / 1000.0);
    }
    let path = folder("glazed").join("glazed.xyz");
    std::fs::write(&path, text).unwrap();
    let mut s = Session::new();
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path.to_string_lossy(), "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels()[0].0;
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground}));
    let walls = proposed(&r);
    // A wall 300 thick on x 10150 runs along the window.
    let along = |w: &Proposed| {
        (w.from[0] - 10150.0).abs() < 40.0
            && (w.to[0] - 10150.0).abs() < 40.0
            && w.from[1].min(w.to[1]) <= 2000.0
            && w.from[1].max(w.to[1]) >= 6000.0
    };
    let w = walls.iter().find(|w| along(w)).unwrap_or_else(|| panic!("no wall along the window: {walls:#?}\n{:#}", r["dropped"]));
    assert!((w.thickness - 300.0).abs() <= 20.0, "{w:?}");
    // The walls on its line don't overlap: the one read under the window stops where the one read in the band runs on.
    let mut on: Vec<(f64, f64)> = walls
        .iter()
        .filter(|w| (w.from[0] - 10150.0).abs() < 40.0 && (w.to[0] - 10150.0).abs() < 40.0)
        .map(|w| (w.from[1].min(w.to[1]), w.from[1].max(w.to[1])))
        .collect();
    on.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert!(on.windows(2).all(|p| p[1].0 >= p[0].1 - 100.0), "{on:?}");
    // And none of another thickness along it.
    assert!(
        !walls
            .iter()
            .any(|w| (w.from[0] - 10150.0).abs() < 300.0 && (w.to[0] - 10150.0).abs() < 300.0 && (w.thickness - 300.0).abs() > 20.0),
        "{walls:#?}"
    );
}

#[test]
fn scan_walls_closes_a_corner_whose_one_wall_was_seen_short_of_it() {
    // The flat's north wall, scanned from inside only, not seen for 900 mm by its west end (in shadow): it and the west wall
    // still meet at the corner.
    let mut f: Vec<Face> = flat().into_iter().filter(|f| f.o != [0.0, 8000.0, 0.0]).collect();
    let mut north = wall(0.0, 8000.0, 10000.0, 8000.0, 0.0, 2700.0);
    north.holes.push([-1.0, 900.0, -1.0, 2701.0]);
    f.push(north);
    let mut s = Session::new();
    let pts = points(&f, 20.0);
    let path = xyz("corner", "corner.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels()[0].0;
    let walls = proposed(&run(&mut s, "scan_walls", json!({"cloud": id, "level": ground})));
    let north = walls
        .iter()
        .find(|w| (w.from[1] - w.to[1]).abs() < 50.0 && w.from[1] > 7500.0)
        .unwrap_or_else(|| panic!("no north wall: {walls:#?}"));
    assert!(north.from[0].min(north.to[0]) <= -100.0, "{north:?}");
    let west = wall_along(&walls, [-150.0, -150.0], [-150.0, 8150.0], 60.0).unwrap_or_else(|| panic!("no west wall: {walls:#?}"));
    assert!((west.thickness - 300.0).abs() <= 20.0, "{west:?}");
}

#[test]
fn scan_walls_leaves_out_a_face_seen_from_one_side_that_a_wall_runs_on_through() {
    // Tall cupboards 2600 high along the north wall, 1000 deep on both sides of the partition on x 6000: their fronts, in line
    // on y 7000, are one face 4 m long that the partition runs on through to the north wall, which no wall's face does.
    // The north wall is seen from outside too, as the wall the cupboards stand against was.
    let mut f = flat();
    f.push(wall(-300.0, 8300.0, 10300.0, 8300.0, 0.0, 5700.0));
    f.push(wall(4000.0, 7000.0, 8000.0, 7000.0, 0.0, 2600.0));
    let mut s = Session::new();
    let pts = points(&f, 20.0);
    let path = xyz("through", "through.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels()[0].0;
    let walls = proposed(&run(&mut s, "scan_walls", json!({"cloud": id, "level": ground})));
    let front = walls.iter().find(|w| (w.from[1] - w.to[1]).abs() < 50.0 && (w.from[1] - 7000.0).abs() < 600.0);
    assert!(front.is_none(), "the cupboards' fronts aren't a wall: {front:?}");
    let partition = walls.iter().find(|w| (w.from[0] - 6000.0).abs() < 50.0 && (w.to[0] - 6000.0).abs() < 50.0);
    assert!(partition.is_some_and(|w| w.from[1].max(w.to[1]) >= 8000.0), "the partition stays: {walls:#?}");
}

#[test]
fn scan_walls_leaves_out_a_stair_s_riser_that_stands_only_a_step_high_in_the_band() {
    // A flight up to the floor above, of which one riser, 170 high and 1.5 m wide, stands in the band over the doors: a face
    // seen from one side, long enough, but no taller than a step. The flight's sloping underside runs under it, so it stands
    // on something as a wall does.
    let mut f = flat();
    f.push(wall(2000.0, 2000.0, 3500.0, 2000.0, 2300.0, 2470.0));
    f.push(level(2000.0, 2000.0, 3500.0, 2280.0, 2470.0));
    f.push(face([2000.0, 500.0, 650.0], [1500.0, 0.0, 0.0], [0.0, 1800.0, 1500.0]));
    let mut s = Session::new();
    let pts = points(&f, 20.0);
    let path = xyz("riser", "riser.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels()[0].0;
    let walls = proposed(&run(&mut s, "scan_walls", json!({"cloud": id, "level": ground})));
    let riser = walls.iter().find(|w| (w.from[1] - w.to[1]).abs() < 50.0 && (w.from[1] - 2000.0).abs() < 400.0);
    assert!(riser.is_none(), "a riser isn't a wall: {riser:?}");
}

#[test]
fn scan_walls_leaves_out_a_curtain_hanging_close_before_a_wall() {
    // A curtain 1.5 m wide hangs 450 in front of the south wall's window, from under the ceiling to 900 over the floor: a face
    // seen from one side, too near the wall to pass between them, and along it all its length. Its rail's pelmet, between
    // it and the wall, keeps it from being taken for the wall's other face.
    let mut f = flat();
    f.push(wall(2000.0, 450.0, 3500.0, 450.0, 900.0, 2650.0));
    f.push(wall(2000.0, 250.0, 3500.0, 250.0, 2450.0, 2650.0));
    let mut s = Session::new();
    let pts = points(&f, 20.0);
    let path = xyz("curtain", "curtain.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels()[0].0;
    let walls = proposed(&run(&mut s, "scan_walls", json!({"cloud": id, "level": ground})));
    let curtain = walls.iter().find(|w| (w.from[1] - w.to[1]).abs() < 50.0 && w.from[1] > 200.0 && w.from[1] < 800.0);
    assert!(curtain.is_none(), "a curtain isn't a wall: {curtain:?}");
    let south = walls.iter().find(|w| (w.from[1] - w.to[1]).abs() < 50.0 && (w.from[1] + 150.0).abs() < 60.0);
    assert!(south.is_some_and(|w| (w.thickness - 300.0).abs() <= 20.0), "the south wall stays: {walls:#?}");
}

#[test]
fn scan_roofs_finds_a_gable_roof_its_slopes_and_gables_and_builds_it_with_its_top_where_the_scan_s_is() {
    // A house 10 by 8 m, its walls to 3000, a gable roof over it at 35° with eaves 500 out at 3000, its ridge along x; the
    // ground round it.
    let k = 35_f64.to_radians().tan();
    let mut f = vec![level(-4000.0, -4000.0, 14_000.0, 12_000.0, 0.0)];
    for (x0, y0, x1, y1) in
        [(0.0, 0.0, 10_000.0, 0.0), (10_000.0, 0.0, 10_000.0, 8000.0), (0.0, 8000.0, 10_000.0, 8000.0), (0.0, 0.0, 0.0, 8000.0)]
    {
        f.push(wall(x0, y0, x1, y1, 0.0, 3000.0));
    }
    f.push(face([-500.0, -500.0, 3000.0], [11_000.0, 0.0, 0.0], [0.0, 4500.0, 4500.0 * k]));
    f.push(face([-500.0, 8500.0, 3000.0], [11_000.0, 0.0, 0.0], [0.0, -4500.0, 4500.0 * k]));
    let mut s = Session::new();
    let pts = points(&f, 40.0);
    let path = xyz("roof", "gable.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let r = run(&mut s, "scan_roofs", json!({"cloud": id, "apply": true}));
    let roofs = r["roofs"].as_array().unwrap();
    assert_eq!(roofs.len(), 1, "{r}");
    let roof = &roofs[0];
    assert_eq!(roof["kind"], "gable", "{roof}");
    assert!((roof["eave"].as_f64().unwrap() - 3000.0).abs() <= 60.0, "{roof}");
    assert!((roof["slope"].as_f64().unwrap() - 35.0).abs() <= 1.5, "{roof}");
    assert_eq!(roof["gables"].as_array().map(Vec::len), Some(2), "{roof}");
    let corners = roof["boundary"].as_array().unwrap();
    assert_eq!(corners.len(), 4, "{roof}");
    for c in corners {
        let (x, y) = (c[0].as_f64().unwrap(), c[1].as_f64().unwrap());
        assert!(
            ((x + 500.0).abs() < 150.0 || (x - 10_500.0).abs() < 150.0) && ((y + 500.0).abs() < 150.0 || (y - 8500.0).abs() < 150.0),
            "{roof}"
        );
    }
    let made = r["made"].as_array().unwrap();
    assert_eq!(made.len(), 1, "{r}");
    let Some(crate::model::Element::Roof(built)) = s.model.elements.get(made[0].as_u64().unwrap()) else { panic!("no roof made: {r}") };
    assert!((built.slope - 35.0).abs() <= 1.5 && built.gables.len() == 2, "{built:?}");
    // Its top at the eaves is where the scan's is: its underside there, and its type's thickness square to the slope.
    let t = s.model.types.roof.get(&built.type_name).map_or(0.0, |t| t.thickness);
    let top = s.model.elevation(built.level) + built.offset + t / built.slope.to_radians().cos();
    assert!((top - 3000.0).abs() <= 60.0, "{top} {built:?}");
}

#[test]
fn scan_roofs_reads_a_roof_s_thickness_from_its_lining_seen_in_the_attic_and_builds_it_of_a_type_as_thick() {
    // The gable house, its roof's lining 280 mm under its top, square to it, seen from the attic between y 1000 and 7000.
    let k = 35_f64.to_radians().tan();
    let deep = 280.0 / 35_f64.to_radians().cos();
    let mut f = vec![level(-4000.0, -4000.0, 14_000.0, 12_000.0, 0.0)];
    for (x0, y0, x1, y1) in
        [(0.0, 0.0, 10_000.0, 0.0), (10_000.0, 0.0, 10_000.0, 8000.0), (0.0, 8000.0, 10_000.0, 8000.0), (0.0, 0.0, 0.0, 8000.0)]
    {
        f.push(wall(x0, y0, x1, y1, 0.0, 3000.0));
    }
    f.push(face([-500.0, -500.0, 3000.0], [11_000.0, 0.0, 0.0], [0.0, 4500.0, 4500.0 * k]));
    f.push(face([-500.0, 8500.0, 3000.0], [11_000.0, 0.0, 0.0], [0.0, -4500.0, 4500.0 * k]));
    f.push(face([500.0, 1000.0, 3000.0 + 1500.0 * k - deep], [9000.0, 0.0, 0.0], [0.0, 3000.0, 3000.0 * k]));
    f.push(face([500.0, 7000.0, 3000.0 + 1500.0 * k - deep], [9000.0, 0.0, 0.0], [0.0, -3000.0, 3000.0 * k]));
    let mut s = Session::new();
    let pts = points(&f, 40.0);
    let path = xyz("roof-lined", "lined.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let r = run(&mut s, "scan_roofs", json!({"cloud": id, "apply": true}));
    let roof = &r["roofs"][0];
    assert!((roof["thickness"].as_f64().unwrap() - 280.0).abs() <= 15.0, "{roof}");
    let Some(crate::model::Element::Roof(built)) = s.model.elements.get(r["made"][0].as_u64().unwrap()) else { panic!("{r}") };
    let t = s.model.types.roof.get(&built.type_name).map_or(0.0, |t| t.thickness);
    assert!((t - 280.0).abs() <= 15.0, "{} {t}", built.type_name);
    // Its top at the eaves still where the scan's is.
    let top = s.model.elevation(built.level) + built.offset + t / built.slope.to_radians().cos();
    assert!((top - 3000.0).abs() <= 60.0, "{top} {built:?}");
}

#[test]
fn scan_roofs_builds_a_gable_whose_eaves_stand_at_different_heights_as_one_roof_folding_along_its_ridge() {
    // 10 by 8 m at 35°, the south eave at 3000, the north at 3600, each 500 out from the walls.
    let k = 35_f64.to_radians().tan();
    let ridge_y = (600.0 / k + 9000.0) / 2.0 - 500.0;
    let ridge_z = 3000.0 + (ridge_y + 500.0) * k;
    let mut f = vec![level(-4000.0, -4000.0, 14_000.0, 12_000.0, 0.0)];
    for (x0, y0, x1, y1) in
        [(0.0, 0.0, 10_000.0, 0.0), (10_000.0, 0.0, 10_000.0, 8000.0), (0.0, 8000.0, 10_000.0, 8000.0), (0.0, 0.0, 0.0, 8000.0)]
    {
        f.push(wall(x0, y0, x1, y1, 0.0, 3000.0));
    }
    f.push(face([-500.0, -500.0, 3000.0], [11_000.0, 0.0, 0.0], [0.0, ridge_y + 500.0, (ridge_y + 500.0) * k]));
    f.push(face([-500.0, 8500.0, 3600.0], [11_000.0, 0.0, 0.0], [0.0, ridge_y - 8500.0, (8500.0 - ridge_y) * k]));
    let mut s = Session::new();
    let pts = points(&f, 40.0);
    let path = xyz("roof-uneven", "uneven.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let r = run(&mut s, "scan_roofs", json!({"cloud": id, "apply": true}));
    let roofs = r["roofs"].as_array().unwrap();
    assert_eq!(roofs.len(), 1, "{r}");
    assert_eq!(roofs[0]["kind"], "gable", "{r}");
    let made = r["made"].as_array().unwrap();
    assert_eq!(made.len(), 1, "{r}");
    let Some(crate::model::Element::Roof(built)) = s.model.elements.get(made[0].as_u64().unwrap()) else { panic!("no roof made: {r}") };
    let t = s.model.types.roof.get(&built.type_name).map_or(0.0, |t| t.thickness);
    let base = s.model.elevation(built.level) + built.offset + t;
    // One roof, folding along its ridge, from its eaves (within a cell of the scan's: its points scatter a little past
    // them) up to the ridge.
    assert_eq!(built.shape.lines.len(), 1, "{built:?}");
    let line = &built.shape.lines[0];
    assert!((line.a.1 - ridge_y).abs() <= 80.0 && (line.b.1 - ridge_y).abs() <= 80.0, "{ridge_y} {built:?}");
    let at = |q: crate::geom::P2| base + built.shape.points.iter().find(|p| p.at.dist(q) < 1.0).map_or(0.0, |p| p.z);
    assert!((at(line.a) - ridge_z).abs() <= 60.0 && (at(line.b) - ridge_z).abs() <= 60.0, "{ridge_z} {built:?}");
    let mut eaves: Vec<f64> = built.boundary.iter().map(|c| at(*c)).collect();
    eaves.sort_by(f64::total_cmp);
    assert!((eaves[0] - 3000.0).abs() <= 80.0 && (eaves[3] - 3600.0).abs() <= 80.0, "{eaves:?} {r}");
}

#[test]
fn scan_accept_builds_the_roofs_a_review_kept_as_scan_roofs_would_without_reading_the_scan_again() {
    // The same uneven gable: proposed without apply, the review's roof handed to scan_accept.
    let k = 35_f64.to_radians().tan();
    let ridge_y = (600.0 / k + 9000.0) / 2.0 - 500.0;
    let mut f = vec![level(-4000.0, -4000.0, 14_000.0, 12_000.0, 0.0)];
    for (x0, y0, x1, y1) in
        [(0.0, 0.0, 10_000.0, 0.0), (10_000.0, 0.0, 10_000.0, 8000.0), (0.0, 8000.0, 10_000.0, 8000.0), (0.0, 0.0, 0.0, 8000.0)]
    {
        f.push(wall(x0, y0, x1, y1, 0.0, 3000.0));
    }
    f.push(face([-500.0, -500.0, 3000.0], [11_000.0, 0.0, 0.0], [0.0, ridge_y + 500.0, (ridge_y + 500.0) * k]));
    f.push(face([-500.0, 8500.0, 3600.0], [11_000.0, 0.0, 0.0], [0.0, ridge_y - 8500.0, (8500.0 - ridge_y) * k]));
    let mut s = Session::new();
    let pts = points(&f, 40.0);
    let path = xyz("roof-accept", "uneven.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let mut applied = Session::new();
    applied.model = s.model.clone();
    let r = run(&mut s, "scan_roofs", json!({"cloud": id}));
    let roofs = r["roofs"].as_array().unwrap().clone();
    assert!(r.get("made").is_none(), "{r}");
    let built_by = |s: &Session, id: u64| match s.model.elements.get(id) {
        Some(crate::model::Element::Roof(b)) => (b.boundary.clone(), b.offset, b.shape.points.len(), b.shape.lines.len()),
        _ => panic!("no roof {id}"),
    };
    // Its own cloud gone, so nothing could read the scan again.
    let before = s.model.elements.len();
    let a = run(&mut s, "scan_accept", json!({"roofs": roofs}));
    let made = a["made"].as_array().unwrap();
    assert_eq!(made.len(), 1, "{a}");
    assert!(s.model.elements.len() > before);
    let w = run(&mut applied, "scan_roofs", json!({"cloud": id, "apply": true}));
    let want = built_by(&applied, w["made"][0].as_u64().unwrap());
    assert_eq!(built_by(&s, made[0].as_u64().unwrap()), want);
    assert_eq!(want.3, 1, "folds along its ridge");
    // One undo step takes it away.
    run(&mut s, "undo", json!({}));
    assert_eq!(s.model.elements.len(), before);
    // A roof that's no roof is refused, saying what's wrong.
    let e = s.execute("scan_accept", &json!({"roofs": [{"boundary": [[0, 0], [1, 1]], "level": roofs[0]["level"]}]})).unwrap_err();
    assert!(e.contains("`boundary`"), "{e}");
    let e = s.execute("scan_accept", &json!({"roofs": [{"boundary": roofs[0]["boundary"], "level": roofs[0]["level"], "heights": [1.0]}]}));
    assert!(e.unwrap_err().contains("`heights`"));
}

#[test]
fn scan_building_models_the_flat_in_one_step_its_storeys_walls_roof_floors_window_and_door_and_one_undo_takes_it_back() {
    let mut s = Session::new();
    let (id, _) = scanned(&mut s, "building", 25.0, false);
    let before = s.model.elements.len();
    let r = run(&mut s, "scan_building", json!({"cloud": id, "sure": 0.0}));
    assert_eq!(r["errors"], json!([]), "{r}");
    let count = |f: &dyn Fn(&crate::model::Element) -> bool| s.model.elements.values().filter(|e| f(e)).count();
    use crate::model::Element as E;
    assert!(count(&|e| matches!(e, E::Level(_))) >= 2, "{r}");
    assert!(count(&|e| matches!(e, E::Wall(_))) >= 8, "the outer walls on both storeys, and the partitions: {r}");
    assert!(count(&|e| matches!(e, E::Roof(_))) >= 1, "{r}");
    assert!(count(&|e| matches!(e, E::Floor(_))) >= 1, "{r}");
    assert!(count(&|e| matches!(e, E::Window(_))) >= 1 && count(&|e| matches!(e, E::Door(_))) >= 1, "{r}");
    assert!(count(&|e| matches!(e, E::Toposolid(_))) == 1, "{r}");
    let coverage = r["deviation"]["coverage"].as_f64().unwrap();
    assert!(coverage > 0.8, "the model stands near most of the scan: {}", r["deviation"]);
    // One step.
    s.execute("undo", &json!({})).unwrap();
    assert_eq!(s.model.elements.len(), before);
    // Only the sure built, the rest left for a review.
    let r = run(&mut s, "scan_building", json!({"cloud": id, "sure": 1.0, "terrain": false}));
    let left = r["left"]["walls"].as_array().unwrap();
    assert!(left.iter().all(|w| w["confidence"].as_f64().unwrap() < 1.0 && w["level"].as_u64().is_some()), "{r}");
}

#[test]
fn scan_building_finds_no_walls_on_a_level_a_little_off_a_storey_the_scan_shows_but_on_the_storey_s_own() {
    let mut s = Session::new();
    let (id, _) = scanned(&mut s, "beside", 25.0, false);
    // A template's level 200 over the ground floor's.
    let beside = run(&mut s, "level", json!({"elevation": 200.0, "name": "Beside"}))["id"].as_u64().unwrap();
    let r = run(&mut s, "scan_building", json!({"cloud": id, "sure": 0.0, "terrain": false}));
    assert_eq!(r["errors"], json!([]), "{r}");
    let on = |level: u64| {
        let g = s.model.elements.guid(level);
        s.model.elements.values().filter(|e| matches!(e, crate::model::Element::Wall(w) if Some(w.level) == g)).count()
    };
    assert_eq!(on(beside), 0, "{r}");
    let ground = s.model.levels().into_iter().find(|(_, l)| l.elevation.abs() <= 10.0).map(|(id, _)| id).unwrap();
    assert!(on(ground) >= 4, "the ground floor's walls on its own level: {r}");
}

#[test]
fn scan_floors_proposes_the_floor_the_walls_close_in_where_the_scan_shows_one_and_none_where_a_floor_stands() {
    // A room 8 by 5 m inside 300 mm walls, its floor at 0 seen; the street outside seen too, at the same height.
    let f = vec![level(0.0, 0.0, 8000.0, 5000.0, 0.0), level(-6000.0, -6000.0, 14_000.0, -500.0, 0.0)];
    let mut s = Session::new();
    let pts = points(&f, 50.0);
    let path = xyz("floors", "room.xyz", &pts);
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let walls = json!([
        {"from": [-150, -150], "to": [8150, -150], "thickness": 300},
        {"from": [8150, -150], "to": [8150, 5150], "thickness": 300},
        {"from": [8150, 5150], "to": [-150, 5150], "thickness": 300},
        {"from": [-150, 5150], "to": [-150, -150], "thickness": 300},
    ]);
    run(&mut s, "scan_accept", json!({"walls": walls, "height": 2700}));
    let r = run(&mut s, "scan_floors", json!({"cloud": id}));
    let list = r["floors"].as_array().unwrap();
    assert_eq!(list.len(), 1, "{r}");
    let f = &list[0];
    let b: Vec<[f64; 2]> = serde_json::from_value(f["boundary"].clone()).unwrap();
    assert_eq!(b.len(), 4, "{f}");
    let (x0, x1) = (b.iter().map(|q| q[0]).fold(f64::INFINITY, f64::min), b.iter().map(|q| q[0]).fold(f64::NEG_INFINITY, f64::max));
    assert!((x0 + 300.0).abs() <= 100.0 && (x1 - 8300.0).abs() <= 100.0, "along the walls' outer faces: {b:?}");
    assert!(f["confidence"].as_f64().unwrap() >= 0.99, "{f}");
    // Built, then none proposed again.
    let made = run(&mut s, "scan_floors", json!({"cloud": id, "apply": true}));
    let floor = made["made"][0].as_u64().unwrap();
    assert!(matches!(s.model.elements.get(floor), Some(crate::model::Element::Floor(_))), "{made}");
    let again = run(&mut s, "scan_floors", json!({"cloud": id}));
    assert_eq!(again["floors"], json!([]), "{again}");
    // A review's, by scan_accept.
    s.execute("undo", &json!({})).unwrap();
    let r = run(&mut s, "scan_accept", json!({"floors": [f]}));
    assert!(matches!(s.model.elements.get(r["made"][0].as_u64().unwrap()), Some(crate::model::Element::Floor(_))), "{r}");
}

#[test]
fn scan_floors_builds_a_floor_rising_as_the_scan_shows_as_a_sloped_floor_its_arrow_up_the_rise() {
    // A room 8 by 5 m whose floor rises 3% northward from 0 at y 0.
    let mut pts = points(&[level(0.0, 0.0, 8000.0, 5000.0, 0.0)], 50.0);
    for q in &mut pts {
        q[2] = 0.03 * q[1];
    }
    let mut s = Session::new();
    let path = xyz("floors-ramp", "ramp.xyz", &pts);
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let walls = json!([
        {"from": [-150, -150], "to": [8150, -150], "thickness": 300},
        {"from": [8150, -150], "to": [8150, 5150], "thickness": 300},
        {"from": [8150, 5150], "to": [-150, 5150], "thickness": 300},
        {"from": [-150, 5150], "to": [-150, -150], "thickness": 300},
    ]);
    run(&mut s, "scan_accept", json!({"walls": walls, "height": 2700}));
    let r = run(&mut s, "scan_floors", json!({"cloud": id, "apply": true}));
    let f = &r["floors"][0];
    assert!((f["slope"].as_f64().unwrap() - 0.03f64.atan().to_degrees()).abs() < 0.1, "{r}");
    let floor = r["made"][0].as_u64().unwrap();
    let Some(crate::model::Element::Floor(made)) = s.model.elements.get(floor) else { panic!("{r}") };
    let [tail, head] = made.arrow.unwrap();
    assert!(head.1 - tail.1 > 4000.0 && (head.0 - tail.0).abs() < 50.0, "up the rise, northward: {tail:?} {head:?}");
    assert!((made.offset - 0.03 * tail.1).abs() < 10.0 && made.slope > 1.6, "{made:?}");
}

#[test]
fn scan_openings_finds_a_door_and_a_window_in_a_wall_builds_them_of_types_their_size_and_leaves_them_out_once_built() {
    // A 300 mm wall 6 m long, both faces scanned but where a door (1.0 to 1.9 m, to 2.1 m up) and a window (3.0 to 4.5 m,
    // 0.9 to 2.4 m up) are; their reveals across it.
    let holes = [((1000.0, 1900.0), (-50.0, 2100.0)), ((3000.0, 4500.0), (900.0, 2400.0))];
    let mut pts = Vec::new();
    for i in 0..=300 {
        for j in 0..=140 {
            let (u, v) = (f64::from(i) * 20.0, f64::from(j) * 20.0);
            if holes.iter().any(|((a, b), (c, d))| u > *a && u < *b && v > *c && v < *d) {
                continue;
            }
            pts.push([u / 1000.0, 0.15, v / 1000.0]);
            pts.push([u / 1000.0, -0.15, v / 1000.0]);
        }
    }
    for ((a, b), (c, d)) in holes {
        for k in 0..=15 {
            let y = (-150.0 + f64::from(k) * 20.0) / 1000.0;
            let mut v = c.max(0.0);
            while v <= d {
                pts.push([a / 1000.0, y, v / 1000.0]);
                pts.push([b / 1000.0, y, v / 1000.0]);
                v += 20.0;
            }
            let mut u = a;
            while u <= b {
                if c > 0.0 {
                    pts.push([u / 1000.0, y, c / 1000.0]);
                }
                pts.push([u / 1000.0, y, d / 1000.0]);
                u += 20.0;
            }
        }
    }
    let text: String = pts.iter().map(|q| format!("{:.3} {:.3} {:.3}\n", q[0], q[1], q[2])).collect();
    // Its own folder, as `folder` names them, so another test's sweep keeps it.
    let path = folder("openings").join("wall.xyz");
    std::fs::write(&path, text).unwrap();
    let mut s = Session::new();
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let r = run(&mut s, "scan_accept", json!({"walls": [{"from": [0, 0], "to": [6000, 0], "thickness": 300}], "height": 2800}));
    let wall = r["made"][0].as_u64().unwrap();
    let found = run(&mut s, "scan_openings", json!({"cloud": id, "spacing": 20}));
    assert_eq!(found["walls"], json!(1), "{found}");
    let list = found["openings"].as_array().unwrap();
    assert_eq!(list.len(), 2, "{found}");
    let door = list.iter().find(|o| o["kind"] == json!("door")).unwrap();
    let window = list.iter().find(|o| o["kind"] == json!("window")).unwrap();
    assert_eq!(door["wall"], json!(wall));
    assert!((door["width"].as_f64().unwrap() - 900.0).abs() <= 25.0 && (door["offset"].as_f64().unwrap() - 1450.0).abs() <= 15.0, "{door}");
    assert!((window["sill"].as_f64().unwrap() - 900.0).abs() <= 25.0, "{window}");
    assert!(
        s.model.elements.values().all(|e| !matches!(e, crate::model::Element::Door(_) | crate::model::Element::Window(_))),
        "nothing built yet"
    );
    // Built: a door and a window of types their size, in the wall, existing.
    let made = run(&mut s, "scan_openings", json!({"cloud": id, "spacing": 20, "apply": true}));
    let ids: Vec<u64> = made["made"].as_array().unwrap().iter().map(|v| v.as_u64().unwrap()).collect();
    assert_eq!(ids.len(), 2, "{made}");
    let (mut doors, mut windows) = (0, 0);
    for i in &ids {
        match s.model.elements.get(*i) {
            Some(crate::model::Element::Door(o)) => {
                doors += 1;
                let t = &s.model.types.door[&o.type_name];
                assert!((t.width - 900.0).abs() <= 25.0 && (t.height - 2100.0).abs() <= 25.0, "{} {t:?}", o.type_name);
            }
            Some(crate::model::Element::Window(o)) => {
                windows += 1;
                assert!((o.sill - 900.0).abs() <= 25.0, "{o:?}");
                assert!(o.type_name.starts_with("Window "), "{}", o.type_name);
            }
            e => panic!("{e:?}"),
        }
    }
    assert_eq!((doors, windows), (1, 1));
    // Once they stand there, nothing more is found.
    let again = run(&mut s, "scan_openings", json!({"cloud": id, "spacing": 20}));
    assert_eq!(again["openings"], json!([]), "{again}");
    // A review's, built by scan_accept: undo, then accept the door alone.
    s.execute("undo", &json!({})).unwrap();
    let r = run(&mut s, "scan_accept", json!({"openings": [door]}));
    assert_eq!(r["made"].as_array().unwrap().len(), 1, "{r}");
    assert!(matches!(s.model.elements.get(r["made"][0].as_u64().unwrap()), Some(crate::model::Element::Door(_))));
}

#[test]
fn scan_deviation_says_a_wall_built_40_mm_off_its_scan_is_off_and_where_the_model_lacks_what_the_scan_shows() {
    // A 300 mm wall's two faces, and a fence 10 m off that nothing models.
    let f = vec![
        wall(0.0, -150.0, 6000.0, -150.0, 0.0, 3000.0),
        wall(0.0, 150.0, 6000.0, 150.0, 0.0, 3000.0),
        wall(10_000.0, 5000.0, 12_000.0, 5000.0, 0.0, 2000.0),
    ];
    let mut s = Session::new();
    let pts = points(&f, 40.0);
    let path = xyz("deviation", "wall.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    // Built 40 mm north of where it stands.
    let r = run(&mut s, "scan_accept", json!({"walls": [{"from": [0, 40], "to": [6000, 40], "thickness": 300}], "height": 3000}));
    let wall_id = r["made"][0].as_u64().unwrap();
    let d = run(&mut s, "scan_deviation", json!({"cloud": id, "spacing": 50, "sample": 500}));
    let element = d["elements"].as_array().unwrap().iter().find(|e| e["id"] == json!(wall_id)).cloned().unwrap_or_else(|| panic!("{d}"));
    assert!((element["median"].as_f64().unwrap() - 40.0).abs() < 5.0, "{element}");
    assert_eq!(element["off"], json!(true), "{element}");
    assert_eq!(d["off"], json!([wall_id]), "{d}");
    assert_eq!(element["category"], json!("wall"), "{element}");
    // Within 50 mm, nearly all it measured; the fence listed as what the model lacks.
    let share =
        |b: f64| d["bands"].as_array().unwrap().iter().find(|x| x["within"] == json!(b)).map(|x| x["share"].as_f64().unwrap()).unwrap();
    assert!(share(50.0) > 0.95 && share(20.0) < 0.2, "{}", d["bands"]);
    let missing = d["missing"].as_array().unwrap();
    assert_eq!(missing.len(), 1, "{d}");
    assert!(missing[0]["min"][0].as_f64().unwrap() > 9000.0 && missing[0]["kind"] == json!("other"), "{}", missing[0]);
    assert!(d["sample"].as_array().unwrap().len() <= 500);
    // Nothing changed.
    assert!(s.model.elements.get(wall_id).is_some());
    let e = s.execute("scan_deviation", &json!({"cloud": id, "reach": -5})).unwrap_err();
    assert!(e.contains("`reach`"), "{e}");
}

#[test]
fn scan_terrain_finds_the_ground_round_a_building_and_builds_a_toposolid_on_it_also_from_a_review() {
    // A yard rising 1 in 20 to the north round a 10 m square building with a flat roof 3 m up, nothing seen inside.
    let rise = 0.05;
    let yard = |y: f64| -500.0 + (y + 10_000.0) * rise;
    // The yard in four strips round it, none under it.
    let mut f: Vec<Face> = [
        (-10_000.0, -10_000.0, 30_000.0, 10_000.0),
        (-10_000.0, 10_000.0, 30_000.0, 10_000.0),
        (-10_000.0, 0.0, 10_000.0, 10_000.0),
        (10_000.0, 0.0, 10_000.0, 10_000.0),
    ]
    .into_iter()
    .map(|(x, y, w, h)| face([x, y, yard(y)], [w, 0.0, 0.0], [0.0, h, h * rise]))
    .collect();
    // Its walls standing on the yard where it is highest under them (a real scan sees none of a wall under the ground).
    for (x0, y0, x1, y1) in
        [(0.0, 0.0, 10_000.0, 0.0), (10_000.0, 0.0, 10_000.0, 10_000.0), (0.0, 10_000.0, 10_000.0, 10_000.0), (0.0, 0.0, 0.0, 10_000.0)]
    {
        f.push(wall(x0, y0, x1, y1, yard(y0.max(y1)), 3500.0));
    }
    f.push(level(0.0, 0.0, 10_000.0, 10_000.0, 3500.0));
    let mut s = Session::new();
    let pts = points(&f, 40.0);
    let path = xyz("terrain", "yard.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let mut accepted = Session::new();
    accepted.model = s.model.clone();
    let r = run(&mut s, "scan_terrain", json!({"cloud": id, "spacing": 50}));
    assert!(r.get("made").is_none(), "{r}");
    let terrain = r["terrain"].clone();
    let survey = terrain["points"].as_array().unwrap();
    assert!(survey.len() > 100, "{r}");
    // Each point on the yard's slope, none on the roof.
    for q in survey {
        let (y, z) = (q[1].as_f64().unwrap(), q[2].as_f64().unwrap());
        assert!((z - yard(y)).abs() < 150.0, "{q} {r}");
    }
    assert!(r["under_roofs"].as_u64().unwrap() > 0, "{r}");
    // Applied, one toposolid whose top is the yard.
    let a = run(&mut s, "scan_terrain", json!({"cloud": id, "spacing": 50, "apply": true}));
    let made = a["made"].as_array().unwrap();
    assert_eq!(made.len(), 1, "{a}");
    let Some(crate::model::Element::Toposolid(t)) = s.model.elements.get(made[0].as_u64().unwrap()) else { panic!("no toposolid: {a}") };
    assert_eq!(t.shape.points.len(), survey.len());
    // From a review, without reading the scan again: the same.
    let b = run(&mut accepted, "scan_accept", json!({"terrain": terrain}));
    let Some(crate::model::Element::Toposolid(u)) = accepted.model.elements.get(b["made"][0].as_u64().unwrap()) else { panic!("{b}") };
    assert_eq!((&u.boundary, u.offset, u.shape.points.len()), (&t.boundary, t.offset, t.shape.points.len()));
    // Hostile: no points, or points with no boundary, are refused saying what's wrong.
    let e = accepted.execute("scan_accept", &json!({"terrain": {"points": []}})).unwrap_err();
    assert!(e.contains("`points`"), "{e}");
}

#[test]
fn a_pitched_shed_is_built_sloping_on_its_eave_or_where_the_model_cant_slope_it_so_by_its_corners() {
    let mut s = Session::new();
    let level = s.model.levels().into_iter().map(|(id, l)| (id, l.elevation)).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap().0;
    let k = 20_f64.to_radians().tan();
    // Falling to its south edge, the others gables; its corners' tops on the same plane.
    let shed = |boundary: Vec<[f64; 2]>| {
        let heights: Vec<f64> = boundary.iter().map(|q| 3000.0 + q[1] * k).collect();
        let n = boundary.len();
        let mut slopes = vec![0.0; n];
        slopes[0] = 20.0;
        json!({"level": level, "boundary": boundary, "offset": 2700, "slope": 20, "slopes": slopes,
               "gables": (1..n).collect::<Vec<_>>(), "heights": heights, "pitched": true})
    };
    let built = |s: &Session, id: u64| match s.model.elements.get(id) {
        Some(crate::model::Element::Roof(b)) => (b.slope, b.shape.points.len()),
        _ => panic!("no roof {id}"),
    };
    let r = run(&mut s, "scan_accept", json!({"roofs": [shed(vec![[0.0, 0.0], [6000.0, 0.0], [6000.0, 4000.0], [0.0, 4000.0]])]}));
    let (slope, points) = built(&s, r["made"][0].as_u64().unwrap());
    assert!(slope > 0.0 && points == 0, "pitched: {slope} {points}");
    // A notch in its eave the slope can't reach behind, past the notch's gables: flat by its corners, still one roof, and the
    // command goes through.
    let notched =
        vec![[0.0, 0.0], [2000.0, 0.0], [2000.0, 1500.0], [4000.0, 1500.0], [4000.0, 0.0], [6000.0, 0.0], [6000.0, 4000.0], [0.0, 4000.0]];
    let r = run(&mut s, "scan_accept", json!({"roofs": [shed(notched)]}));
    let made = r["made"].as_array().unwrap();
    assert_eq!(made.len(), 1, "{r}");
    let id = made[0].as_u64().unwrap();
    assert_eq!(built(&s, id), (0.0, 8), "{r}");
    let Some(crate::model::Element::Roof(b)) = s.model.elements.get(id) else { panic!("no roof") };
    assert!(s.model.roof_faces(b).is_ok(), "{r}");
}

#[test]
fn the_walls_a_roof_found_stands_over_reach_up_to_it_its_gable_ends_rising_into_the_gable() {
    let mut s = Session::new();
    let level = s.model.levels().into_iter().map(|(id, l)| (id, l.elevation)).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap().0;
    let ring = [[0.0, 0.0], [10_000.0, 0.0], [10_000.0, 8000.0], [0.0, 8000.0]];
    let walls: Vec<Value> = (0..4).map(|i| json!({"from": ring[i], "to": ring[(i + 1) % 4], "thickness": 300})).collect();
    // A partition along the ridge, well under the slope; and one across, from eave to eave, which meets it at both ends.
    let mut all = walls.clone();
    all.push(json!({"from": [300, 2000], "to": [9700, 2000], "thickness": 100}));
    all.push(json!({"from": [5000, 300], "to": [5000, 7700], "thickness": 100}));
    let r = run(&mut s, "scan_accept", json!({"walls": all, "level": level, "height": 3000}));
    let made: Vec<u64> = r["made"].as_array().unwrap().iter().filter_map(Value::as_u64).collect();
    assert_eq!(made.len(), 6, "{r}");
    let roof = json!({"level": level, "boundary": ring, "offset": 3000, "slope": 30, "gables": [1, 3]});
    let mut kept = Session::new();
    kept.model = s.model.clone();
    let r = run(&mut s, "scan_accept", json!({"roofs": [roof.clone()]}));
    let roof_id = r["made"][0].as_u64().unwrap();
    let mut attached: Vec<u64> = r["attached"].as_array().unwrap().iter().filter_map(Value::as_u64).collect();
    attached.sort();
    // The gable ends (edges 1 and 3) and the wall across rise into it; the eaves already meet it; the one along the ridge
    // stops short.
    assert_eq!(attached, vec![made[1], made[3], made[5]], "{r}");
    let guid = s.model.guid(roof_id);
    for id in &made {
        let Some(crate::model::Element::Wall(w)) = s.model.elements.get(*id) else { panic!("no wall {id}") };
        assert_eq!(w.attach_top == Some(guid), attached.contains(id), "{id}");
    }
    // Asked not to, it leaves them.
    let r = run(&mut kept, "scan_accept", json!({"roofs": [roof], "attach": false}));
    assert!(r.get("attached").is_none(), "{r}");
    assert!(kept.model.elements.values().all(|e| !matches!(e, crate::model::Element::Wall(w) if w.attach_top.is_some())));
}

#[test]
fn what_a_scan_shows_is_built_existing_even_while_new_construction_is_drawn() {
    // The desktop draws in its view's phase, New Construction; what the scan shows stood before it.
    let mut s = Session::new();
    let phases = s.model.phases.clone();
    assert!(phases.len() >= 2, "{phases:?}");
    run(&mut s, "phase", json!({"now": phases[phases.len() - 1]}));
    let r = run(
        &mut s,
        "scan_accept",
        json!({"walls": [{"from": [0, 0], "to": [5000, 0], "thickness": 300}], "columns": [{"at": [2000, 3000], "width": 400}]}),
    );
    let made: Vec<u64> = r["made"].as_array().unwrap().iter().filter_map(Value::as_u64).collect();
    assert_eq!(made.len(), 2, "{r}");
    let last = s.model.phases.len() - 1;
    for id in &made {
        let e = s.model.elements.get(*id).unwrap();
        assert_eq!(crate::phasing::status(&s.model, e, last), Some(crate::phasing::Status::Existing), "{id}: {r}");
    }
    // Asked not to, it builds them in the phase drawn.
    let r = run(&mut s, "scan_accept", json!({"walls": [{"from": [0, 6000], "to": [5000, 6000], "thickness": 300}], "existing": false}));
    let id = r["made"][0].as_u64().unwrap();
    let e = s.model.elements.get(id).unwrap();
    assert_eq!(crate::phasing::status(&s.model, e, last), Some(crate::phasing::Status::New));
}

/// The levels' names, lowest first.
fn level_names(s: &Session) -> Vec<(String, f64)> {
    let mut v: Vec<(String, f64)> = s.model.levels().into_iter().map(|(_, l)| (l.name.clone(), l.elevation)).collect();
    v.sort_by(|a, b| a.1.total_cmp(&b.1));
    v
}

#[test]
fn scan_accept_numbers_the_levels_lowest_first_or_replaces_those_nothing_stands_on() {
    // Kept: the levels at 0 and 3000 stay, and every level named by number is numbered again from the lowest up; one the
    // user named keeps its name.
    let mut s = Session::new();
    run(&mut s, "level", json!({"elevation": 9000.0, "name": "Roof"}));
    run(&mut s, "scan_accept", json!({"levels": [-1500.0, 6000.0]}));
    let names = level_names(&s);
    assert_eq!(
        names,
        [
            ("Level 1".into(), -1500.0),
            ("Level 2".into(), 0.0),
            ("Level 3".into(), 3000.0),
            ("Level 4".into(), 6000.0),
            ("Roof".into(), 9000.0)
        ],
        "{names:?}"
    );
    run(&mut s, "undo", json!({}));
    assert_eq!(level_names(&s).len(), 3);
    // Replaced: the old levels go, but for one a wall stands on, which is kept and said; a scan placed on one moves to the
    // new level nearest it and stays where it was.
    let mut s = Session::new();
    let old: Vec<u64> = s.model.levels().into_iter().map(|(id, _)| id).collect();
    run(&mut s, "wall", json!({"points": [[0, 0], [4000, 0]], "level": old[0], "height": 2500}));
    let path = xyz("accept", "dots.xyz", &[[0.0, 0.0, 0.0], [1000.0, 1000.0, 2000.0], [2000.0, 0.0, 500.0]]);
    let cloud = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "level": old[1]}))["id"].as_u64().unwrap();
    let before = s.model.cloud_box(cloud).unwrap();
    let r = run(&mut s, "scan_accept", json!({"levels": [150.0, 3300.0], "replace_levels": true}));
    let names = level_names(&s);
    assert_eq!(names, [("Level 1".into(), 0.0), ("Level 2".into(), 150.0), ("Level 3".into(), 3300.0)], "{names:?} {r}");
    assert_eq!(r["kept"].as_array().map(Vec::len), Some(1), "{r}");
    assert!(s.model.elements.get(old[1]).is_none(), "the level only the scan stood on went");
    let after = s.model.cloud_box(cloud).unwrap();
    assert!((before.0[2] - after.0[2]).abs() < 1e-6 && (before.1[2] - after.1[2]).abs() < 1e-6, "{before:?} {after:?}");
    run(&mut s, "undo", json!({}));
    assert_eq!(level_names(&s).len(), 2);
    assert!(s.execute("scan_accept", &json!({"levels": [0.0], "replace_levels": "yes"})).is_err());
}

#[test]
fn scan_snap_puts_a_wall_drawn_off_and_too_thin_on_the_faces_its_scan_shows_and_one_undo_takes_it_back() {
    // A 250 mm wall on y 0, 6 m long, 3 m high.
    let f = vec![wall(0.0, -125.0, 6000.0, -125.0, 0.0, 3000.0), wall(0.0, 125.0, 6000.0, 125.0, 0.0, 3000.0)];
    let mut s = Session::new();
    let path = xyz("snap", "wall.xyz", &points(&f, 20.0));
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    // Drawn by hand 60 mm north of it, 200 thick.
    let r = run(&mut s, "scan_accept", json!({"walls": [{"from": [0, 60], "to": [6000, 60], "thickness": 200}], "height": 3000}));
    let wall_id = r["made"][0].as_u64().unwrap();
    // A wall joined to its west end, which the scan shows nothing of.
    let side = run(&mut s, "scan_accept", json!({"walls": [{"from": [0, 60], "to": [0, 4000], "thickness": 200}], "height": 3000}))["made"]
        [0]
    .as_u64()
    .unwrap();
    let centre = |s: &Session| match s.model.elements.get(wall_id) {
        Some(crate::model::Element::Wall(w)) => (w.start, w.end, s.model.thickness(w)),
        _ => panic!("no wall"),
    };
    // Proposed, not moved.
    let r = run(&mut s, "scan_snap", json!({"cloud": id, "ids": [wall_id], "apply": false}));
    let w = &r["walls"][0];
    assert!((w["move"].as_f64().unwrap() + 60.0).abs() < 3.0, "{r}");
    assert_eq!(w["thickness"], json!(250.0), "{r}");
    assert_eq!(w["seen"], json!(["exterior", "interior"]), "{r}");
    assert!(w["end"][1].as_f64().unwrap().abs() < 3.0, "{r}");
    assert!((centre(&s).0.1 - 60.0).abs() < 1e-6);
    // Moved and as thick as the scan shows it.
    let undo_before = s.undo_len();
    let r = run(&mut s, "scan_snap", json!({"cloud": id, "ids": [wall_id]}));
    assert_eq!(r["applied"], json!(true), "{r}");
    let (a, b, t) = centre(&s);
    assert!(a.1.abs() < 3.0 && b.1.abs() < 3.0 && (a.0).abs() < 1e-6 && (b.0 - 6000.0).abs() < 1e-6, "{a:?} {b:?}");
    assert!((t - 250.0).abs() < 1e-6, "{t}");
    // The corner kept: the wall joined to it reaches it where it stands now.
    match s.model.elements.get(side) {
        Some(crate::model::Element::Wall(w)) => assert!(w.start.1.abs() < 3.0, "{:?}", w.start),
        _ => panic!("no side wall"),
    }
    // Where it stands now, it fits: nothing changes.
    let r = run(&mut s, "scan_snap", json!({"cloud": id, "ids": [wall_id]}));
    assert_eq!(r["walls"][0]["changed"], json!(false), "{r}");
    assert_eq!(s.undo_len(), undo_before + 1);
    run(&mut s, "undo", json!({}));
    assert!((centre(&s).0.1 - 60.0).abs() < 1e-6 && (centre(&s).2 - 200.0).abs() < 1e-6);
    // What is no wall, or stands where the scan shows nothing, is skipped.
    let r = run(&mut s, "scan_snap", json!({"cloud": id, "ids": [id]}));
    assert_eq!(r["skipped"][0]["why"], json!("no wall"), "{r}");
    let far =
        run(&mut s, "scan_accept", json!({"walls": [{"from": [0, 9000], "to": [6000, 9000], "thickness": 200}], "height": 3000}))["made"]
            [0]
        .as_u64()
        .unwrap();
    let r = run(&mut s, "scan_snap", json!({"cloud": id, "ids": [far]}));
    assert_eq!(r["skipped"][0]["why"], json!("the scan shows no face of it"), "{r}");
    let e = s.execute("scan_snap", &json!({"cloud": id, "ids": [wall_id], "reach": 5})).unwrap_err();
    assert!(e.contains("`reach`"), "{e}");
}

#[test]
fn scan_snap_meets_two_walls_snapped_at_their_corner_where_their_new_lines_cross() {
    // An L of 250 mm walls: along y 0 from x 0 east, and along x 0 from y 0 north, their outer faces at -125.
    let f = vec![
        wall(-125.0, -125.0, 6000.0, -125.0, 0.0, 3000.0),
        wall(125.0, 125.0, 6000.0, 125.0, 0.0, 3000.0),
        wall(-125.0, -125.0, -125.0, 6000.0, 0.0, 3000.0),
        wall(125.0, 125.0, 125.0, 6000.0, 0.0, 3000.0),
    ];
    let mut s = Session::new();
    let path = xyz("snap-corner", "corner.xyz", &points(&f, 20.0));
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    // Drawn 60 mm off each, meeting at (60, 60).
    let r = run(
        &mut s,
        "scan_accept",
        json!({"walls": [{"from": [60, 60], "to": [6000, 60], "thickness": 250}, {"from": [60, 60], "to": [60, 6000], "thickness": 250}], "height": 3000}),
    );
    let ids: Vec<u64> = r["made"].as_array().unwrap().iter().map(|v| v.as_u64().unwrap()).collect();
    run(&mut s, "scan_snap", json!({"cloud": id, "ids": ids}));
    let at = |id: u64| match s.model.elements.get(id) {
        Some(crate::model::Element::Wall(w)) => (w.start, w.end),
        _ => panic!("no wall"),
    };
    let ((a, b), (c, d)) = (at(ids[0]), at(ids[1]));
    assert!(a.0.abs() < 3.0 && a.1.abs() < 3.0, "{a:?}");
    assert!(c.0.abs() < 3.0 && c.1.abs() < 3.0, "{c:?}");
    assert!(b.1.abs() < 3.0 && d.0.abs() < 3.0, "{b:?} {d:?}");
}

#[test]
fn scan_walls_leaves_out_what_is_modelled_already_and_proposes_the_rest_of_a_wall_modelled_along_part_of_it() {
    let mut s = Session::new();
    let (id, _) = scanned(&mut s, "modelled", 20.0, true);
    let ground = s.model.levels()[0].0;
    // The south wall modelled whole, 40 mm off; the west wall along its southern half only.
    let r = run(
        &mut s,
        "scan_accept",
        json!({"walls": [{"from": [-150, -110], "to": [10150, -110], "thickness": 300}, {"from": [-150, -150], "to": [-150, 4000], "thickness": 300}], "height": 2800}),
    );
    let (south, west) = (r["made"][0].as_u64().unwrap(), r["made"][1].as_u64().unwrap());
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground}));
    let walls = proposed(&r);
    assert!(wall_along(&walls, [-150.0, -150.0], [10150.0, -150.0], 60.0).is_none(), "{walls:#?}");
    assert!(r["dropped"].as_array().unwrap().iter().any(|d| d["why"] == json!("modelled already")), "{}", r["dropped"]);
    // The west wall's northern part only.
    let rest =
        wall_along(&walls, [-150.0, 4000.0], [-150.0, 8150.0], 150.0).unwrap_or_else(|| panic!("no rest of the west wall: {walls:#?}"));
    assert!(rest.from[1].min(rest.to[1]) > 3500.0, "{rest:?}");
    assert_eq!(walls.len(), 5, "{walls:#?}");
    // The walls standing there said, the south one off enough to snap.
    let modelled = r["modelled"].as_array().unwrap();
    let off = |id: u64| modelled.iter().find(|m| m["id"] == json!(id)).cloned().unwrap_or_else(|| panic!("{id} not in {modelled:?}"));
    assert!((off(south)["off"].as_f64().unwrap().abs() - 40.0).abs() < 25.0 && off(south)["snap"] == json!(true), "{modelled:?}");
    assert_eq!(off(west)["snap"], json!(false), "{modelled:?}");
    // `again`: all six, as if nothing stood.
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground, "again": true}));
    assert_eq!(proposed(&r).len(), 6, "{r}");
}

#[test]
fn scan_building_completes_a_flat_modelled_in_part_leaving_its_walls_and_roof_and_snapping_the_one_off_when_asked() {
    let mut s = Session::new();
    let (id, _) = scanned(&mut s, "completes", 20.0, true);
    // The whole building once, then two of its walls taken away and one moved 40 mm off: modelled in part.
    let first = run(&mut s, "scan_building", json!({"cloud": id, "terrain": false}));
    let wall_ids: Vec<u64> =
        s.model.elements.iter().filter(|(_, e)| matches!(e, crate::model::Element::Wall(_))).map(|(id, _)| *id).collect();
    let roofs = s.model.elements.values().filter(|e| matches!(e, crate::model::Element::Roof(_))).count();
    let walls_before = wall_ids.len();
    assert!(walls_before >= 6, "{first}");
    run(&mut s, "delete", json!({"ids": [wall_ids[0], wall_ids[1]]}));
    let moved = wall_ids[2];
    let w = s.model.wall(moved).unwrap().clone();
    let d = w.end - w.start;
    let by = crate::geom::P2(-d.1, d.0) * (40.0 / d.length());
    run(&mut s, "move", json!({"ids": [moved], "by": [by.0, by.1]}));
    // Again: only the two taken away come back; the roof is not built twice; the moved wall said, then snapped.
    let r = run(&mut s, "scan_building", json!({"cloud": id, "terrain": false}));
    let walls_now = s.model.elements.values().filter(|e| matches!(e, crate::model::Element::Wall(_))).count();
    assert_eq!(walls_now, walls_before, "{r}");
    assert_eq!(s.model.elements.values().filter(|e| matches!(e, crate::model::Element::Roof(_))).count(), roofs, "{r}");
    assert!(r["off"].as_array().unwrap().contains(&json!(moved)), "{r}");
    assert!(r["walls"].as_array().unwrap().iter().any(|l| l["modelled"].as_u64().unwrap_or(0) > 0), "{r}");
    run(&mut s, "undo", json!({}));
    let r = run(&mut s, "scan_building", json!({"cloud": id, "terrain": false, "snap": true}));
    assert!(r["snapped"].as_u64().unwrap_or(0) >= 1, "{r}");
}

#[test]
fn scan_ceilings_proposes_each_room_s_ceiling_at_its_height_builds_them_and_leaves_them_out_once_built() {
    let mut s = Session::new();
    let (id, _) = scanned(&mut s, "ceilings", 20.0, true);
    let ground = s.model.levels()[0].0;
    run(&mut s, "scan_walls", json!({"cloud": id, "level": ground, "apply": true}));
    // The ground floor's three rooms, their ceilings at 2700, not the floor over them at 3000.
    let r = run(&mut s, "scan_ceilings", json!({"cloud": id, "level": ground}));
    let list = r["ceilings"].as_array().unwrap();
    assert_eq!(list.len(), 3, "{r}");
    for k in list {
        assert!((k["offset"].as_f64().unwrap() - 2700.0).abs() < 15.0, "{k}");
        assert!(k["confidence"].as_f64().unwrap() >= 0.8, "{k}");
    }
    let areas: f64 = list.iter().map(|k| k["area"].as_f64().unwrap()).sum();
    assert!((areas - 80.0).abs() < 12.0, "{r}");
    // Built: a ceiling each, over its room, its underside 2700 up; then none proposed again.
    let made = run(&mut s, "scan_ceilings", json!({"cloud": id, "level": ground, "apply": true}))["made"].as_array().unwrap().len();
    assert_eq!(made, 3);
    let ceilings: Vec<_> = s
        .model
        .elements
        .values()
        .filter_map(|e| match e {
            crate::model::Element::Ceiling(c) => Some(c.clone()),
            _ => None,
        })
        .collect();
    assert_eq!(ceilings.len(), 3);
    assert!(ceilings.iter().all(|c| (c.offset - 2700.0).abs() < 15.0), "{ceilings:?}");
    let r = run(&mut s, "scan_ceilings", json!({"cloud": id, "level": ground}));
    assert_eq!(r["ceilings"], json!([]), "{r}");
    // A review's, by scan_accept.
    let r = run(&mut s, "scan_ceilings", json!({"cloud": id, "level": ground, "again": true}));
    let one = r["ceilings"][0].clone();
    let made = run(&mut s, "scan_accept", json!({"ceilings": [one]}));
    assert_eq!(made["made"].as_array().unwrap().len(), 1, "{made}");
}

/// Two storeys 8 by 5 m inside, floors at 0 and 2800 (the slab 250 thick), and a straight stair between them climbing east
/// from x 1000 between y 500 and 1500: 16 risers of 175, treads 280, under a well open in the upper floor from x 2400 to
/// 5200. A table 750 high stands in the room.
fn with_stair() -> Vec<Face> {
    let mut f = Vec::new();
    f.push(level(0.0, 0.0, 8000.0, 5000.0, 0.0));
    let mut upper = level(0.0, 0.0, 8000.0, 5000.0, 2800.0);
    upper.holes.push([2400.0, 5200.0, 500.0, 1500.0]);
    f.push(upper);
    let mut under = level(0.0, 0.0, 8000.0, 5000.0, 2550.0);
    under.holes.push([2400.0, 5200.0, 500.0, 1500.0]);
    f.push(under);
    for k in 1..16 {
        let x0 = 1000.0 + f64::from(k - 1) * 280.0;
        f.push(face([x0, 500.0, f64::from(k - 1) * 175.0], [0.0, 1000.0, 0.0], [0.0, 0.0, 175.0]));
        f.push(level(x0, 500.0, x0 + 280.0, 1500.0, f64::from(k) * 175.0));
    }
    for (z0, z1) in [(0.0, 2550.0), (2800.0, 5300.0)] {
        f.push(wall(0.0, 0.0, 8000.0, 0.0, z0, z1));
        f.push(wall(8000.0, 0.0, 8000.0, 5000.0, z0, z1));
        f.push(wall(8000.0, 5000.0, 0.0, 5000.0, z0, z1));
        f.push(wall(0.0, 5000.0, 0.0, 0.0, z0, z1));
    }
    f.push(level(5500.0, 3000.0, 7000.0, 4000.0, 750.0));
    f
}

#[test]
fn scan_stairs_lays_out_a_stair_from_its_treads_builds_it_with_a_shaft_through_its_well_and_leaves_it_out_once_built() {
    let mut s = Session::new();
    let path = xyz("stairs", "stair.xyz", &points(&with_stair(), 20.0));
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": true}))["id"].as_u64().unwrap();
    run(&mut s, "scan_accept", json!({"levels": [0, 2800], "replace_levels": true}));
    let mut levels: Vec<(u64, f64)> = s.model.levels().into_iter().map(|(i, l)| (i, l.elevation)).collect();
    levels.sort_by(|a, b| a.1.total_cmp(&b.1));
    let walls = json!([
        {"from": [-100, -100], "to": [8100, -100], "thickness": 200},
        {"from": [8100, -100], "to": [8100, 5100], "thickness": 200},
        {"from": [8100, 5100], "to": [-100, 5100], "thickness": 200},
        {"from": [-100, 5100], "to": [-100, -100], "thickness": 200},
    ]);
    for (level, _) in &levels {
        run(&mut s, "scan_accept", json!({"walls": walls, "level": level, "height": 2550}));
    }
    run(&mut s, "floor", json!({"level": levels[1].0, "boundary": [[0, 0], [8000, 0], [8000, 5000], [0, 5000]]}));
    let r = run(&mut s, "scan_stairs", json!({"cloud": id}));
    let list = r["stairs"].as_array().unwrap();
    assert_eq!(list.len(), 1, "{r}");
    let st = &list[0];
    assert_eq!(st["risers"], 16, "{st}");
    assert_eq!(st["level"], levels[0].0, "{st}");
    assert!((st["start"][0].as_f64().unwrap() - 1000.0).abs() < 40.0 && (st["start"][1].as_f64().unwrap() - 1000.0).abs() < 40.0, "{st}");
    assert!(st["angle"].as_f64().unwrap().abs() < 2.0 && (st["width"].as_f64().unwrap() - 1000.0).abs() < 120.0, "{st}");
    assert!(st["well"].is_array() && st["confidence"].as_f64().unwrap() >= 0.8, "{st}");
    // Built: the stair, 16 risers to the upper level, and a shaft through the upper floor.
    let made = run(&mut s, "scan_stairs", json!({"cloud": id, "apply": true}));
    assert_eq!(made["made"].as_array().unwrap().len(), 2, "{made}");
    let stair = s.model.elements.values().find_map(|e| match e {
        crate::model::Element::Stair(st) => Some(st.clone()),
        _ => None,
    });
    let stair = stair.unwrap();
    let treads = crate::stairs::treads(&s.model, &stair);
    assert_eq!(treads.len(), 15, "{treads:?}");
    assert!(s.model.elements.values().any(|e| matches!(e, crate::model::Element::Shaft(_))));
    let again = run(&mut s, "scan_stairs", json!({"cloud": id}));
    assert_eq!(again["stairs"], json!([]), "{again}");
}

/// An old house's two rooms, mm, floors at 0 and ceilings at 2700: the west room from x 0 to 5000, the east from 6300 to
/// 11000, both from y 0 to 6000, with a masonry wall 1300 thick between them, a door through it from y 2000 to 3000 and 2100
/// high (its floor, reveals and head scanned). In the east room a corridor 1500 wide on y 2000 to 3500 from x 7000 east,
/// its sides seen from inside it only, its floor scanned `raised` over the storey's (an old house's floors step).
fn old_house(raised: f64) -> Vec<Face> {
    let mut f = vec![
        level(0.0, 0.0, 5000.0, 6000.0, 0.0),
        level(6300.0, 0.0, 11000.0, 2000.0, 0.0),
        level(6300.0, 3500.0, 11000.0, 6000.0, 0.0),
        level(6300.0, 2000.0, 7000.0, 3500.0, 0.0),
        level(7000.0, 2000.0, 11000.0, 3500.0, raised),
        level(0.0, 0.0, 5000.0, 6000.0, 2700.0),
        level(6300.0, 0.0, 11000.0, 6000.0, 2700.0),
        wall(0.0, 0.0, 0.0, 6000.0, 0.0, 2700.0),
        wall(0.0, 0.0, 5000.0, 0.0, 0.0, 2700.0),
        wall(0.0, 6000.0, 5000.0, 6000.0, 0.0, 2700.0),
        wall(6300.0, 0.0, 11000.0, 0.0, 0.0, 2700.0),
        wall(6300.0, 6000.0, 11000.0, 6000.0, 0.0, 2700.0),
        wall(11000.0, 0.0, 11000.0, 6000.0, 0.0, 2700.0),
        // The door's floor, reveals and head, in the wall's thickness.
        level(5000.0, 2000.0, 6300.0, 3000.0, 0.0),
        level(5000.0, 2000.0, 6300.0, 3000.0, 2100.0),
        wall(5000.0, 2000.0, 6300.0, 2000.0, 0.0, 2100.0),
        wall(5000.0, 3000.0, 6300.0, 3000.0, 0.0, 2100.0),
        // The corridor's sides.
        wall(7000.0, 2000.0, 11000.0, 2000.0, 0.0, 2700.0),
        wall(7000.0, 3500.0, 11000.0, 3500.0, 0.0, 2700.0),
    ];
    for x in [5000.0, 6300.0] {
        let mut w = wall(x, 0.0, x, 6000.0, 0.0, 2700.0);
        w.holes.push([2000.0, 3000.0, 0.0, 2100.0]);
        f.push(w);
    }
    f
}

#[test]
fn scan_walls_pairs_an_old_house_s_masonry_wall_thicker_than_a_metre_but_not_a_corridor_s_sides_with_its_floor_between() {
    for raised in [0.0, 500.0] {
        masonry_but_not_a_corridor(raised);
    }
}

fn masonry_but_not_a_corridor(raised: f64) {
    let mut s = Session::new();
    let pts = points(&old_house(raised), 20.0);
    let path = xyz("masonry", "masonry.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels().into_iter().min_by(|a, b| a.1.elevation.total_cmp(&b.1.elevation)).map(|(id, _)| id).unwrap();
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground}));
    let walls = proposed(&r);
    // Its axis between the faces, its ends at the outer walls' it meets.
    let x = |w: &Proposed| (w.from[0] + w.to[0]) / 2.0;
    let masonry = walls
        .iter()
        .find(|w| w.faces == 2 && (x(w) - 5650.0).abs() <= 60.0 && (w.to[1] - w.from[1]).abs() >= 5500.0)
        .unwrap_or_else(|| panic!("no masonry wall: {walls:#?}\ndropped: {:#}", r["dropped"]));
    assert!((masonry.thickness - 1300.0).abs() <= 40.0 && (masonry.from[0] - masonry.to[0]).abs() <= 60.0, "{masonry:?}");
    // The corridor's two sides are not one wall's faces.
    let y = |w: &Proposed| (w.from[1] + w.to[1]) / 2.0;
    assert!(
        !walls.iter().any(|w| w.faces == 2 && (y(w) - 2750.0).abs() < 300.0),
        "the corridor raised {raised} taken for a wall: {walls:#?}"
    );
}

/// Two wings of a house turned 13° to each other, as an old house's grew: each a room 6000 by 4000 with walls 300 thick seen
/// from both sides, floors at 0 and ceilings at 2700; the second one's middle 12 m east of the first's, turned about it.
fn two_wings() -> Vec<Face> {
    let room = |cx: f64, cy: f64, turn: f64| -> Vec<Face> {
        let (c, s) = (turn.to_radians().cos(), turn.to_radians().sin());
        let at = |x: f64, y: f64| [cx + x * c - y * s, cy + x * s + y * c];
        let side = |a: [f64; 2], b: [f64; 2]| wall(a[0], a[1], b[0], b[1], 0.0, 2700.0);
        let mut f = Vec::new();
        for (w, h) in [(3000.0, 2000.0), (3300.0, 2300.0)] {
            let (p, q, r, t) = (at(-w, -h), at(w, -h), at(w, h), at(-w, h));
            f.extend([side(p, q), side(q, r), side(r, t), side(t, p)]);
        }
        // Its floor and ceiling, as squares turned with it: filled by rows across it.
        for z in [0.0, 2700.0] {
            for k in 0..40 {
                let y = -2000.0 + 4000.0 * k as f64 / 40.0;
                let (a, b) = (at(-3000.0, y), at(3000.0, y));
                let (e, g) = (at(-3000.0, y + 100.0), at(3000.0, y + 100.0));
                f.push(face([a[0], a[1], z], [b[0] - a[0], b[1] - a[1], 0.0], [e[0] - a[0], e[1] - a[1], 0.0]));
                let _ = g;
            }
        }
        f
    };
    let mut f = room(0.0, 0.0, 0.0);
    f.extend(room(12000.0, 0.0, 13.0));
    f
}

#[test]
fn scan_walls_finds_the_walls_of_two_wings_turned_13_degrees_to_each_other() {
    let mut s = Session::new();
    let pts = points(&two_wings(), 20.0);
    let path = xyz("wings", "wings.xyz", &pts);
    TUNED.with(|t| t.set(Some((Tuning { bucket: 100_000, leaf: 2_000 }, 20_000))));
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels().into_iter().min_by(|a, b| a.1.elevation.total_cmp(&b.1.elevation)).map(|(id, _)| id).unwrap();
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground}));
    let walls = proposed(&r);
    // The turned wing's four walls, 300 thick, each along its own direction.
    let turned: Vec<&Proposed> = walls
        .iter()
        .filter(|w| (w.from[0] + w.to[0]) / 2.0 > 7000.0 && w.faces == 2 && (w.thickness - 300.0).abs() <= 30.0)
        .filter(|w| {
            let a = (w.to[1] - w.from[1]).atan2(w.to[0] - w.from[0]).to_degrees().rem_euclid(90.0);
            (a - 13.0).abs() <= 2.0
        })
        .collect();
    assert_eq!(turned.len(), 4, "the turned wing's walls: {walls:#?}\ndirections {}", r["directions"]);
    let straight = walls.iter().filter(|w| (w.from[0] + w.to[0]) / 2.0 < 5000.0 && w.faces == 2).count();
    assert_eq!(straight, 4, "{walls:#?}");
}

/// An attic room 10 m long (x) and 6 m deep (y), its floor at 0: knee walls 1200 high on y 0 and 6000, a lining rising from
/// each at 45° to a flat ceiling at 2600 between y 1400 and 4600, the gables upright on x 0 and 10000. Over the ceiling the
/// roof's underside, 300 behind each lining, runs on up to a ridge at 4800: the roof, never a wall.
fn attic_room() -> Vec<Face> {
    attic_room_at(0.0)
}

/// [`attic_room`] with its floor `dz` mm over the level's.
fn attic_room_at(dz: f64) -> Vec<Face> {
    vec![
        level(0.0, 0.0, 10_000.0, 6000.0, dz),
        wall(0.0, 0.0, 10_000.0, 0.0, dz, dz + 1200.0),
        wall(0.0, 6000.0, 10_000.0, 6000.0, dz, dz + 1200.0),
        face([0.0, 0.0, dz + 1200.0], [10_000.0, 0.0, 0.0], [0.0, 1400.0, 1400.0]),
        face([0.0, 6000.0, dz + 1200.0], [10_000.0, 0.0, 0.0], [0.0, -1400.0, 1400.0]),
        level(0.0, 1400.0, 10_000.0, 4600.0, dz + 2600.0),
        wall(0.0, 0.0, 0.0, 6000.0, dz, dz + 2600.0),
        wall(10_000.0, 0.0, 10_000.0, 6000.0, dz, dz + 2600.0),
        // The roof over the ceiling: from 2900 up to the ridge on y 3000.
        face([0.0, 1276.0, dz + 2900.0], [10_000.0, 0.0, 0.0], [0.0, 1724.0, 1724.0]),
        face([0.0, 4724.0, dz + 2900.0], [10_000.0, 0.0, 0.0], [0.0, -1724.0, 1724.0]),
    ]
}

#[test]
fn scan_walls_proposes_an_attic_s_slanted_lining_as_a_slanted_wall_but_not_the_roof_over_its_ceiling_and_scan_accept_builds_it() {
    let mut s = Session::new();
    let pts = points(&attic_room(), 25.0);
    let path = xyz("slanted", "attic.xyz", &pts);
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels().into_iter().min_by(|a, b| a.1.elevation.total_cmp(&b.1.elevation)).map(|(id, _)| id).unwrap();
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground}));
    let slanted: Vec<&Value> = r["walls"].as_array().unwrap().iter().filter(|w| w["slant"].as_f64().is_some_and(|a| a != 0.0)).collect();
    assert_eq!(slanted.len(), 2, "the two linings, not the roof: {:#}", r["walls"]);
    for w in &slanted {
        let (from, to) = (&w["from"], &w["to"]);
        let y = from[1].as_f64().unwrap();
        // Along the room, on the knee wall's face where the lining starts; leaning in, toward the room, 45°.
        assert!((y.abs() <= 60.0 || (y - 6000.0).abs() <= 60.0) && (to[1].as_f64().unwrap() - y).abs() <= 60.0, "{w}");
        assert!((to[0].as_f64().unwrap() - from[0].as_f64().unwrap()).abs() >= 9000.0, "{w}");
        assert!((w["slant"].as_f64().unwrap() + 45.0).abs() <= 3.0, "{w}");
        // Upright from the floor to the knee wall's top, where it bends, and slanted on up to the ceiling.
        let z = |k: &str| w[k].as_f64().unwrap_or(f64::NAN);
        assert!(z("bottom").abs() <= 80.0 && (z("bend") - 1200.0).abs() <= 80.0 && (z("top") - 2600.0).abs() <= 80.0, "{w}");
        // The room lies to its right, as an inner face's room does: its exterior, the left, is behind the lining.
        let (dx, dy) = (to[0].as_f64().unwrap() - from[0].as_f64().unwrap(), to[1].as_f64().unwrap() - y);
        let left = [-dy, dx];
        assert!(if y < 3000.0 { left[1] < 0.0 } else { left[1] > 0.0 }, "{w}");
    }
    // Built as they were found: each an upright knee wall to the bend and a slanted wall on it to the ceiling, their inner faces
    // on the line.
    let kept: Vec<Value> = slanted.iter().map(|w| (*w).clone()).collect();
    let made = run(&mut s, "scan_accept", json!({"walls": kept, "level": ground}));
    let ids: Vec<u64> = made["made"].as_array().unwrap().iter().filter_map(Value::as_u64).collect();
    assert_eq!(ids.len(), 4, "{made}");
    let (mut upright, mut leaning) = (0, 0);
    for id in ids {
        let w = s.model.wall(id).unwrap();
        let (base, top) = (s.model.base_z(w), s.model.top_z(w));
        if w.slant == 0.0 {
            assert!(base.abs() <= 80.0 && (top - 1200.0).abs() <= 80.0, "{base} {top}");
            upright += 1;
        } else {
            assert!((w.slant + 45.0).abs() <= 3.0 && (base - 1200.0).abs() <= 80.0 && (top - 2600.0).abs() <= 80.0, "{}", w.slant);
            leaning += 1;
        }
    }
    assert_eq!((upright, leaning), (2, 2));
}

#[test]
fn scan_fit_lays_a_line_drawn_roughly_along_a_wall_on_the_scan_s_faces_and_finds_none_where_none_stands() {
    let mut s = Session::new();
    let (id, _) = scanned(&mut s, "scan_fit", 20.0, false);
    let ground = s.model.levels().into_iter().min_by(|a, b| a.1.elevation.total_cmp(&b.1.elevation)).map(|(id, _)| id).unwrap();
    // The partition on x 6000, 150 thick, drawn 120 off it and short of its ends, a little askew.
    let r = run(&mut s, "scan_fit", json!({"cloud": id, "level": ground, "from": [6120, 600], "to": [6080, 7200]}));
    let w = &r["wall"];
    let x = |p: &Value| p[0].as_f64().unwrap();
    assert!((x(&w["from"]) - 6000.0).abs() <= 25.0 && (x(&w["to"]) - 6000.0).abs() <= 25.0, "{r}");
    assert!((w["thickness"].as_f64().unwrap() - 150.0).abs() <= 25.0 && w["faces"] == json!(2), "{r}");
    // Along the scan's faces from end to end, not where the line was drawn.
    let ys = [w["from"][1].as_f64().unwrap(), w["to"][1].as_f64().unwrap()];
    assert!(ys.iter().cloned().fold(f64::MAX, f64::min) <= 300.0 && ys.iter().cloned().fold(0.0, f64::max) >= 7700.0, "{r}");
    // In the middle of the room nothing stands.
    let r = run(&mut s, "scan_fit", json!({"cloud": id, "level": ground, "from": [7500, 2000], "to": [9500, 2000]}));
    assert!(r["wall"].is_null() && r["why"].as_str().is_some(), "{r}");
    assert!(s.execute("scan_fit", &json!({"cloud": id, "level": ground, "from": [0, 0], "to": [0, 0]})).is_err());
}

#[test]
fn scan_walls_lists_the_places_whose_faces_no_proposal_explains_for_a_closer_look() {
    let mut s = Session::new();
    // The flat, and a screen 900 long standing free on y 6000 from x 7000, seen from the south only: too short to propose.
    let mut f = flat();
    f.push(wall(7000.0, 6000.0, 7900.0, 6000.0, 0.0, 2600.0));
    let pts = points(&f, 20.0);
    let path = xyz("unexplained", "flat.xyz", &pts);
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels().into_iter().min_by(|a, b| a.1.elevation.total_cmp(&b.1.elevation)).map(|(id, _)| id).unwrap();
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground}));
    let places = r["unexplained"].as_array().unwrap_or_else(|| panic!("{r}"));
    let holds = |b: &Value, x: f64, y: f64| {
        let (lo, hi) = (&b["box"][0], &b["box"][1]);
        lo[0].as_f64().unwrap() <= x && x <= hi[0].as_f64().unwrap() && lo[1].as_f64().unwrap() <= y && y <= hi[1].as_f64().unwrap()
    };
    assert!(places.iter().any(|b| holds(b, 7450.0, 6000.0)), "the screen: {places:#?}");
    // The walls proposed explain their own faces: no place along the partition or the outer walls.
    assert!(!places.iter().any(|b| holds(b, 6000.0, 6500.0) || holds(b, 5000.0, 30.0)), "{places:#?}");
}

#[test]
fn a_slanted_lining_s_knee_wall_hidden_low_down_behind_a_cupboard_is_taken_down_to_the_floor() {
    let mut s = Session::new();
    let mut f = attic_room();
    // A cupboard 900 high and 500 deep along nearly all the south knee wall, which the scan sees above it only.
    if let Some(knee) = f.get_mut(1) {
        knee.holes.push([300.0, 9700.0, 0.0, 900.0]);
    }
    f.push(wall(300.0, 500.0, 9700.0, 500.0, 0.0, 900.0));
    f.push(level(300.0, 0.0, 9700.0, 500.0, 900.0));
    let pts = points(&f, 25.0);
    let path = xyz("knee_hidden", "attic.xyz", &pts);
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels().into_iter().min_by(|a, b| a.1.elevation.total_cmp(&b.1.elevation)).map(|(id, _)| id).unwrap();
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground}));
    let south: Vec<&Value> = r["walls"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|w| w["slant"].as_f64().is_some_and(|a| a != 0.0) && w["from"][1].as_f64().is_some_and(|y| y < 3000.0))
        .collect();
    assert_eq!(south.len(), 1, "{:#}", r["walls"]);
    let w = south[0];
    let z = |k: &str| w[k].as_f64().unwrap_or(f64::NAN);
    assert!(z("bottom").abs() <= 80.0 && (z("bend") - 1200.0).abs() <= 80.0, "{w}");
    assert!(w["reasons"].to_string().contains("hidden"), "{w}");
}

#[test]
fn a_knee_wall_stands_on_its_room_s_floor_where_that_lies_higher_than_the_storey_s() {
    let mut s = Session::new();
    // A wing's attic, its floor 300 over the level's: the knee wall stands on it, not under it.
    let pts = points(&attic_room_at(300.0), 25.0);
    let path = xyz("knee_raised", "attic.xyz", &pts);
    let id = run(&mut s, "point_cloud", json!({"path": path, "origin": "file", "index": false}))["id"].as_u64().unwrap();
    let ground = s.model.levels().into_iter().min_by(|a, b| a.1.elevation.total_cmp(&b.1.elevation)).map(|(id, _)| id).unwrap();
    let r = run(&mut s, "scan_walls", json!({"cloud": id, "level": ground}));
    let slanted: Vec<&Value> = r["walls"].as_array().unwrap().iter().filter(|w| w["slant"].as_f64().is_some_and(|a| a != 0.0)).collect();
    assert_eq!(slanted.len(), 2, "{:#}", r["walls"]);
    for w in slanted {
        let z = |k: &str| w[k].as_f64().unwrap_or(f64::NAN);
        assert!((z("bottom") - 300.0).abs() <= 60.0 && (z("bend") - 1500.0).abs() <= 80.0, "{w}");
    }
}
