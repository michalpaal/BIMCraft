//! Scan to Model in the window, driven as a user drives it: the scan read for its storeys and walls on a thread of its own,
//! the proposals kept or dropped, and the kept ones built in one undo step.

use super::*;
use crate::scan::Choice;

/// A room scanned inside and out, in metres: its floor at 0 and its ceiling at 2.7 over 6 by 4 m, and its four walls 200 mm
/// thick, each face seen.
fn room() -> std::path::PathBuf {
    room_of(false)
}

/// The room, with a column 300 square standing free in its middle when `column`, floor to ceiling.
fn room_of(column: bool) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("bimcraft-ui-scan-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join(if column { "column.xyz" } else { "room.xyz" });
    let step = 0.05;
    let mut text = String::new();
    let mut put = |x: f64, y: f64, z: f64| text.push_str(&format!("{x:.3} {y:.3} {z:.3}\n"));
    let n = |a: f64, b: f64| ((b - a) / step).round() as i32;
    for i in 0..=n(0.0, 6.0) {
        for k in 0..=n(0.0, 4.0) {
            let (x, y) = (f64::from(i) * step, f64::from(k) * step);
            put(x, y, 0.0);
            put(x, y, 2.7);
        }
    }
    for k in 0..=n(0.0, 2.7) {
        let z = f64::from(k) * step;
        for (lo, hi) in [(0.0, 6.0), (-0.2, 6.2)] {
            for i in 0..=n(lo, hi) {
                let x = lo + f64::from(i) * step;
                let (y0, y1) = if lo < 0.0 { (-0.2, 4.2) } else { (0.0, 4.0) };
                put(x, y0, z);
                put(x, y1, z);
            }
        }
        for (lo, hi) in [(0.0, 4.0), (-0.2, 4.2)] {
            for i in 0..=n(lo, hi) {
                let y = lo + f64::from(i) * step;
                let (x0, x1) = if lo < 0.0 { (-0.2, 6.2) } else { (0.0, 6.0) };
                put(x0, y, z);
                put(x1, y, z);
            }
        }
    }
    if column {
        for k in 0..=n(0.0, 2.7) {
            let z = f64::from(k) * step;
            for i in 0..=n(2.85, 3.15) {
                let a = 2.85 + f64::from(i) * step;
                put(a, 1.85, z);
                put(a, 2.15, z);
                put(2.85, a - 1.0, z);
                put(3.15, a - 1.0, z);
            }
        }
    }
    write_whole(&path, &text);
    path
}

/// Writes `text` to `path` whole: to a file of this thread's first, then moved there, so a test reading it while another
/// writes it never reads it half written.
fn write_whole(path: &std::path::Path, text: &str) {
    let part = path.with_extension(format!("{:?}.part", std::thread::current().id()).replace(['(', ')'], ""));
    std::fs::write(&part, text).unwrap();
    std::fs::rename(&part, path).unwrap();
}

/// Presses a button that starts a read on its own thread, then [`wait`]s for it: while it reads the window repaints for its
/// progress, so it is stepped, never run until still (which a fast build's read outlasts).
fn start(h: &mut Harness<BimApp>, label: &str) {
    h.get_by_label(label).click();
    h.step();
    wait(h);
}

/// Runs the window until the read on its own thread has answered.
fn wait(h: &mut Harness<BimApp>) {
    for _ in 0..600 {
        // A read still going asks for a repaint each frame: steps enough to take its answer, not a window at rest.
        let _ = h.try_run();
        if h.state().scan_to_model.as_ref().is_some_and(|d| d.job.is_none()) {
            return;
        }
        std::thread::sleep(std::time::Duration::from_millis(50));
    }
    panic!("the scan was never read");
}

fn walls(h: &Harness<BimApp>) -> usize {
    h.state().session.model.elements.iter().filter(|(_, e)| matches!(e, Element::Wall(_))).count()
}

#[test]
fn scan_to_model_proposes_storeys_and_walls_and_builds_the_kept_ones_in_one_step() {
    let mut h = app("");
    let r = h.state_mut().session.execute("point_cloud", &json!({"path": room(), "origin": "file"})).unwrap();
    assert!(r["id"].as_u64().is_some(), "{r}");
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    assert!(h.state().scan_to_model.is_some());
    // Storeys: the floor at 0, where a level stands already.
    start(&mut h, "Find Storeys");
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert_eq!(d.storeys.len(), 1, "{:?} {:?}", d.storeys, d.message);
    assert!(d.storeys[0].elevation.abs() < 20.0 && d.storeys[0].level.is_some(), "{:?}", d.storeys);
    // A short list leaves the window as tall as it needs, not the screen's height.
    let rect = h.ctx.memory(|m| m.area_rect(egui::Id::new("scan-to-model"))).expect("the window");
    let screen = h.ctx.content_rect();
    assert!(rect.height() < screen.height() * 0.6, "{rect:?} on {screen:?}");
    // Walls: the room's four, proposed; nothing built yet.
    press(&mut h, "2 Walls");
    let before = walls(&h);
    start(&mut h, "Find Walls");
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert_eq!(d.walls.len(), 4, "{:?} {:?}", d.walls, d.message);
    assert!(d.walls.iter().all(|w| (w.thickness - 200.0).abs() <= 20.0 && w.choice == Choice::Open), "{:?}", d.walls);
    assert_eq!(walls(&h), before);
    // One dropped, one left, the sure rest kept.
    press(&mut h, "Drop (R)");
    press(&mut h, "Next (N)");
    press(&mut h, "Keep the Sure (Shift+A)");
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert!(d.walls.iter().any(|w| w.choice == Choice::Accept), "{:?}", d.walls);
    // Accept All keeps every one still open; the one dropped stays dropped.
    press(&mut h, "Keep All");
    let d = h.state().scan_to_model.as_ref().unwrap();
    let kept = d.walls.iter().filter(|w| w.choice == Choice::Accept).count();
    assert_eq!(d.walls.iter().filter(|w| w.choice == Choice::Reject).count(), 1, "{:?}", d.walls);
    assert_eq!(kept, 3, "{:?}", d.walls);
    press(&mut h, &format!("Create {kept} Walls"));
    assert_eq!(walls(&h), before + kept, "{:?}", h.state().scan_to_model.as_ref().unwrap().message);
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert_eq!(d.walls.iter().filter(|w| w.choice == Choice::Made).count(), kept);
    // One undo step takes them all back.
    h.state_mut().run("undo", json!({}));
    assert_eq!(walls(&h), before);
}

/// Every line segment the last frame painted.
fn painted_lines(h: &Harness<BimApp>) -> Vec<(egui::Pos2, egui::Pos2)> {
    fn walk(s: &egui::Shape, out: &mut Vec<(egui::Pos2, egui::Pos2)>) {
        match s {
            egui::Shape::LineSegment { points, .. } => out.push((points[0], points[1])),
            egui::Shape::Path(p) => {
                out.extend(p.points.windows(2).map(|w| (w[0], w[1])));
                if p.closed
                    && let (Some(a), Some(b)) = (p.points.last(), p.points.first())
                {
                    out.push((*a, *b));
                }
            }
            egui::Shape::Vec(v) => v.iter().for_each(|s| walk(s, out)),
            _ => {}
        }
    }
    let mut out = Vec::new();
    h.output().shapes.iter().for_each(|c| walk(&c.shape, &mut out));
    out
}

#[test]
fn scan_to_model_shows_the_proposed_walls_in_the_3d_view_as_tall_as_they_would_be_built() {
    let mut h = app("");
    h.state_mut().session.execute("point_cloud", &json!({"path": room(), "origin": "file"})).unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    press(&mut h, "2 Walls");
    start(&mut h, "Find Walls");
    h.state_mut().open_sheet(Sheet::View3D);
    for _ in 0..20 {
        h.run();
    }
    assert_eq!(h.state().sheet, Sheet::View3D);
    // The wall the keys act on stands in the view as a box from the floor to the height it would be built: each of its
    // corners' upright edges is drawn where the camera puts it, and its key is written by it.
    let d = h.state().scan_to_model.as_ref().unwrap();
    let w = d.walls[d.current.unwrap()].clone();
    let height = d.height;
    let (dx, dy) = (w.to[0] - w.from[0], w.to[1] - w.from[1]);
    let l = dx.hypot(dy);
    let n = [-dy / l * w.thickness / 2.0, dx / l * w.thickness / 2.0];
    let lines = painted_lines(&h);
    for c in [w.from, w.to] {
        for s in [1.0, -1.0] {
            let (x, y) = (c[0] + s * n[0], c[1] + s * n[1]);
            let (a, b) = (h.state().screen3([x, y, 0.0]), h.state().screen3([x, y, height]));
            let near = |p: egui::Pos2, q: egui::Pos2| p.distance(q) <= 2.0;
            assert!(
                lines.iter().any(|(p, q)| (near(*p, a) && near(*q, b)) || (near(*p, b) && near(*q, a))),
                "no upright edge at ({x:.0}, {y:.0}): {a:?}–{b:?}"
            );
        }
    }
    assert!(painted_text(&h).contains(&format!("#{}", w.key)), "{:?}", painted_text(&h));
    // Going to the next one keeps the 3D view.
    press(&mut h, "Next (N)");
    assert_eq!(h.state().sheet, Sheet::View3D);
}

#[test]
fn scan_to_model_lists_a_column_among_the_walls_and_builds_it_with_them() {
    let mut h = app("");
    h.state_mut().session.execute("point_cloud", &json!({"path": room_of(true), "origin": "file"})).unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    press(&mut h, "2 Walls");
    start(&mut h, "Find Walls");
    // The four walls and the column, in one list.
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert_eq!(d.walls.len(), 5, "{:?} {:?}", d.walls, d.message);
    let column = d.walls.iter().find(|w| w.column.is_some()).unwrap_or_else(|| panic!("no column: {:?}", d.walls));
    assert!((column.length - 300.0).abs() <= 30.0 && (column.thickness - 300.0).abs() <= 30.0, "{column:?}");
    assert!(h.query_all_by_label_contains("Column").next().is_some(), "the row says what it is");
    let before = walls(&h);
    press(&mut h, "Keep All");
    press(&mut h, "Create 5 Walls and Columns");
    let columns = h.state().session.model.elements.iter().filter(|(_, e)| matches!(e, Element::Column(_))).count();
    assert_eq!(columns, 1, "{:?}", h.state().scan_to_model.as_ref().unwrap().message);
    assert_eq!(walls(&h), before + 4);
}

#[test]
fn scan_to_model_picks_the_row_of_a_wall_clicked_on_the_plan_or_in_the_3d_view() {
    let mut h = app("");
    h.state_mut().session.execute("point_cloud", &json!({"path": room(), "origin": "file"})).unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    press(&mut h, "2 Walls");
    start(&mut h, "Find Walls");
    for _ in 0..5 {
        h.run();
    }
    let window = h.ctx.memory(|m| m.area_rect(egui::Id::new("scan-to-model"))).expect("the window");
    let middle = |w: &crate::scan::WallRow| [(w.from[0] + w.to[0]) / 2.0, (w.from[1] + w.to[1]) / 2.0];
    // On the plan: a wall other than the current one, where the window doesn't cover it.
    let d = h.state().scan_to_model.as_ref().unwrap();
    let current = d.current;
    let i = (0..d.walls.len())
        .find(|&i| {
            let m = middle(&d.walls[i]);
            Some(i) != current && !window.contains(h.state().screen(P2(m[0], m[1])))
        })
        .expect("a wall the window leaves in sight");
    let m = middle(&d.walls[i]);
    click(&mut h, P2(m[0], m[1]));
    assert_eq!(h.state().scan_to_model.as_ref().unwrap().current, Some(i), "the row of the wall clicked");
    assert!(h.state().selection.is_empty(), "the scan under it isn't selected: {:?}", h.state().selection);
    // In the 3D view: another one, clicked on its top.
    h.state_mut().open_sheet(Sheet::View3D);
    for _ in 0..20 {
        h.run();
    }
    let d = h.state().scan_to_model.as_ref().unwrap();
    let height = d.height;
    let j = (0..d.walls.len())
        .find(|&j| {
            let m = middle(&d.walls[j]);
            j != i && !window.contains(h.state().screen3([m[0], m[1], height]))
        })
        .expect("a wall the window leaves in sight");
    let m = middle(&d.walls[j]);
    let at = h.state().screen3([m[0], m[1], height]);
    click_at(&mut h, at);
    assert_eq!(h.state().scan_to_model.as_ref().unwrap().current, Some(j), "the row of the wall clicked in 3D");
    assert!(h.state().selection.is_empty(), "{:?}", h.state().selection);
}

/// A house scanned from above, in metres: the ground round it at 0, and its gable roof over 6 by 5 m, its eaves at 3 m along
/// y = 0 and y = 5, its ridge along y = 2.5 at 30°.
fn gabled() -> std::path::PathBuf {
    gabled_of(false)
}

/// The gabled house; with its roof's lining, 250 mm under its top square to it, seen from the attic when `lined`.
fn gabled_of(lined: bool) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("bimcraft-ui-scan-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join(if lined { "lined.xyz" } else { "gabled.xyz" });
    let step = 0.05;
    let k = 30_f64.to_radians().tan();
    let mut text = String::new();
    let mut put = |x: f64, y: f64, z: f64| text.push_str(&format!("{x:.3} {y:.3} {z:.3}\n"));
    for i in 0..=((14.0 / step) as i32) {
        for j in 0..=((13.0 / step) as i32) {
            let (x, y) = (-4.0 + f64::from(i) * step, -4.0 + f64::from(j) * step);
            if (0.0..=6.0).contains(&x) && (0.0..=5.0).contains(&y) {
                put(x, y, 3.0 + (2.5 - (y - 2.5).abs()) * k);
                if lined && (0.5..=4.5).contains(&y) {
                    put(x, y, 3.0 + (2.5 - (y - 2.5).abs()) * k - 0.25 / 30_f64.to_radians().cos());
                }
            } else {
                put(x, y, 0.0);
            }
        }
    }
    write_whole(&path, &text);
    path
}

fn roofs(h: &Harness<BimApp>) -> usize {
    h.state().session.model.elements.iter().filter(|(_, e)| matches!(e, Element::Roof(_))).count()
}

#[test]
fn scan_to_model_proposes_the_roofs_shows_them_on_the_plan_and_builds_the_kept_ones_in_one_step() {
    let mut h = app("");
    h.state_mut().session.execute("point_cloud", &json!({"path": gabled_of(true), "origin": "file"})).unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    press(&mut h, "3 Roofs");
    let before = roofs(&h);
    start(&mut h, "Find Roofs");
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert_eq!(d.roofs.len(), 1, "{:?} {:?}", d.roofs, d.message);
    assert_eq!(d.roofs[0].kind, "gable", "{:?}", d.roofs);
    assert_eq!(roofs(&h), before, "nothing built yet");
    assert!(h.query_by_label_contains("thick, its lining seen inside").is_some(), "the row says how thick the lining shows it");
    // On the plan: its outline drawn round where it stands, and a click inside it picks its row.
    for _ in 0..5 {
        h.run();
    }
    let window = h.ctx.memory(|m| m.area_rect(egui::Id::new("scan-to-model"))).expect("the window");
    let corner = h.state().screen(P2(6000.0, 0.0));
    assert!(
        painted_lines(&h).iter().any(|(a, b)| a.distance(corner) < 3.0 || b.distance(corner) < 3.0),
        "the roof's outline round its corner at {corner:?}"
    );
    h.state_mut().scan_to_model.as_mut().unwrap().current = None;
    let inside = [P2(1000.0, 1000.0), P2(5000.0, 4000.0), P2(3000.0, 2500.0)]
        .into_iter()
        .find(|q| !window.contains(h.state().screen(*q)))
        .expect("a point of the roof the window leaves in sight");
    click(&mut h, inside);
    assert_eq!(h.state().scan_to_model.as_ref().unwrap().current, Some(0), "the row of the roof clicked");
    // `BIMCRAFT_SCAN_DUMP=<folder>` writes the window over the plan and over the 3D view, for a person to look at.
    if let Ok(folder) = std::env::var("BIMCRAFT_SCAN_DUMP") {
        std::fs::create_dir_all(&folder).expect("the dump folder");
        h.run();
        h.render().expect("a frame").save(std::path::Path::new(&folder).join("roofs-plan.png")).expect("the picture");
        h.state_mut().open_sheet(Sheet::View3D);
        for _ in 0..20 {
            h.run();
        }
        h.render().expect("a frame").save(std::path::Path::new(&folder).join("roofs-3d.png")).expect("the picture");
        let plan = h.state().session.model.levels()[0].0;
        h.state_mut().open_sheet(Sheet::Plan(plan));
        h.run();
    }
    // Kept and built, one undo step.
    press(&mut h, "Keep (A)");
    // The walls under them are attached unless that's ticked off.
    assert!(h.query_by_label("Attach the walls under them").is_some());
    assert!(h.state().scan_to_model.as_ref().unwrap().attach_walls);
    press(&mut h, "Create 1 Roofs");
    assert_eq!(roofs(&h), before + 1, "{:?}", h.state().scan_to_model.as_ref().unwrap().message);
    assert_eq!(h.state().scan_to_model.as_ref().unwrap().roofs[0].choice, Choice::Made);
    h.state_mut().run("undo", json!({}));
    assert_eq!(roofs(&h), before);
}

#[test]
fn scan_to_model_finds_the_ground_draws_its_outline_on_the_plan_and_builds_it_as_a_toposolid() {
    let mut h = app("");
    h.state_mut().session.execute("point_cloud", &json!({"path": gabled(), "origin": "file"})).unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    press(&mut h, "4 Terrain");
    start(&mut h, "Find Terrain");
    let toposolids =
        |h: &Harness<BimApp>| h.state().session.model.elements.iter().filter(|(_, e)| matches!(e, Element::Toposolid(_))).count();
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert_eq!(d.terrain.len(), 1, "{:?}", d.message);
    let row = &d.terrain[0];
    assert!(row.points.len() > 20 && row.boundary.len() >= 3, "{row:?}");
    assert!(row.under_roofs > 0, "the house's roof is no ground: {row:?}");
    assert_eq!(toposolids(&h), 0, "nothing built yet");
    // On the plan: its outline, round the yard.
    assert!(painted_lines(&h).len() >= row.boundary.len(), "the outline drawn");
    if let Ok(folder) = std::env::var("BIMCRAFT_SCAN_DUMP") {
        std::fs::create_dir_all(&folder).expect("the dump folder");
        h.run();
        h.render().expect("a frame").save(std::path::Path::new(&folder).join("terrain-plan.png")).expect("the picture");
        h.state_mut().open_sheet(Sheet::View3D);
        for _ in 0..20 {
            h.run();
        }
        h.render().expect("a frame").save(std::path::Path::new(&folder).join("terrain-3d.png")).expect("the picture");
        let plan = h.state().session.model.levels()[0].0;
        h.state_mut().open_sheet(Sheet::Plan(plan));
        h.run();
    }
    press(&mut h, "Keep (A)");
    press(&mut h, "Create Terrain");
    assert_eq!(toposolids(&h), 1, "{:?}", h.state().scan_to_model.as_ref().unwrap().message);
    assert_eq!(h.state().scan_to_model.as_ref().unwrap().terrain[0].choice, Choice::Made);
}

#[test]
fn scan_to_model_checks_the_model_against_the_scan_lists_a_wall_built_off_it_and_selects_it_when_picked() {
    let mut h = app("");
    let r = h.state_mut().session.execute("point_cloud", &json!({"path": room(), "origin": "file"})).unwrap();
    assert!(r["id"].as_u64().is_some(), "{r}");
    // Three of the room's walls, the south one built 60 mm into the room; the north one left out.
    let r = h
        .state_mut()
        .session
        .execute(
            "scan_accept",
            &json!({"walls": [
                {"from": [-200, -40], "to": [6200, -40], "thickness": 200},
                {"from": [6100, -200], "to": [6100, 4200], "thickness": 200},
                {"from": [-100, -200], "to": [-100, 4200], "thickness": 200},
            ], "height": 2700}),
        )
        .unwrap();
    let south = r["made"][0].as_u64().unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    press(&mut h, "9 Check");
    start(&mut h, "Check Against the Scan");
    let d = h.state().scan_to_model.as_ref().unwrap();
    let c = d.check.as_ref().unwrap_or_else(|| panic!("{:?}", d.message));
    assert!(!c.sample.is_empty() && c.coverage > 0.2 && c.coverage < 1.0, "{:?} {}", c.bands, c.coverage);
    let off = c.rows.iter().position(|r| r.id == Some(south)).unwrap_or_else(|| panic!("{:?}", c.rows));
    assert!((c.rows[off].median - 60.0).abs() < 10.0, "{:?}", c.rows[off]);
    // What the model lacks: the north wall, standing at y 4 to 4.2 m.
    assert!(c.rows.iter().any(|r| r.id.is_none() && r.min[1] > 3500.0 && r.kind == "other"), "{:?}", c.rows);
    assert!(c.rows.iter().any(|r| r.id.is_none() && r.kind == "flat"), "the floor and the ceiling: {:?}", c.rows);
    // Nothing to accept here: the keys and Create are not offered.
    assert!(h.query_by_label("Keep All").is_none());
    // A pick of its row selects it.
    h.get_by_label_contains(&format!("Wall {south}")).click();
    h.run();
    assert_eq!(h.state().selection, vec![south]);
}

#[test]
fn scan_to_model_finds_a_door_in_a_wall_built_draws_it_and_builds_it_when_kept() {
    let mut h = app("");
    // The room, a door 900 wide and 2.1 m tall through its south wall, both faces.
    let text = std::fs::read_to_string(room()).unwrap();
    let kept: String = text
        .lines()
        .filter(|l| {
            let v: Vec<f64> = l.split(' ').filter_map(|x| x.parse().ok()).collect();
            let south = |y: f64| y.abs() < 1e-6 || (y + 0.2).abs() < 1e-6;
            !matches!(v.as_slice(), [x, y, z] if *x > 2.0 && *x < 2.9 && *z < 2.1 && south(*y))
        })
        .map(|l| format!("{l}\n"))
        .collect();
    let path = room().with_file_name("door.xyz");
    write_whole(&path, &kept);
    let r = h.state_mut().session.execute("point_cloud", &json!({"path": path, "origin": "file"})).unwrap();
    assert!(r["id"].as_u64().is_some(), "{r}");
    h.state_mut()
        .session
        .execute("scan_accept", &json!({"walls": [{"from": [-200, -100], "to": [6200, -100], "thickness": 200}], "height": 2700}))
        .unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    press(&mut h, "5 Openings");
    start(&mut h, "Find Doors and Windows");
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert_eq!(d.openings.len(), 1, "{:?} {:?}", d.openings, d.message);
    let o = &d.openings[0];
    assert!(o.door && (o.width - 900.0).abs() <= 60.0 && (o.height - 2100.0).abs() <= 60.0, "{o:?}");
    press(&mut h, "Keep (A)");
    press(&mut h, "Create 1 Doors and Windows");
    let doors = h.state().session.model.elements.values().filter(|e| matches!(e, Element::Door(_))).count();
    assert_eq!(doors, 1, "{:?}", h.state().scan_to_model.as_ref().unwrap().message);
    assert_eq!(h.state().scan_to_model.as_ref().unwrap().openings[0].choice, Choice::Made);
}

#[test]
fn scan_to_model_finds_the_floor_the_walls_close_in_and_builds_it_when_kept() {
    let mut h = app("");
    let r = h.state_mut().session.execute("point_cloud", &json!({"path": room(), "origin": "file"})).unwrap();
    assert!(r["id"].as_u64().is_some(), "{r}");
    let walls = json!([
        {"from": [-100, -100], "to": [6100, -100], "thickness": 200},
        {"from": [6100, -100], "to": [6100, 4100], "thickness": 200},
        {"from": [6100, 4100], "to": [-100, 4100], "thickness": 200},
        {"from": [-100, 4100], "to": [-100, -100], "thickness": 200},
    ]);
    h.state_mut().session.execute("scan_accept", &json!({"walls": walls, "height": 2700})).unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    press(&mut h, "6 Floors");
    start(&mut h, "Find Floors");
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert_eq!(d.floors.len(), 1, "{:?} {:?}", d.floors, d.message);
    let f = &d.floors[0];
    assert!(f.boundary.len() == 4 && (f.area - 6.4 * 4.4).abs() < 1.5 && f.seen > 0.8, "{f:?}");
    press(&mut h, "Keep (A)");
    press(&mut h, "Create 1 Floors");
    let floors = h.state().session.model.elements.values().filter(|e| matches!(e, Element::Floor(_))).count();
    assert_eq!(floors, 1, "{:?}", h.state().scan_to_model.as_ref().unwrap().message);
}

/// The room, its floor rising 3% northward from 0 at y 0.
fn sloped_room() -> std::path::PathBuf {
    let text = std::fs::read_to_string(room()).unwrap();
    let mut out = String::new();
    for line in text.lines() {
        let v: Vec<f64> = line.split_whitespace().map(|t| t.parse().unwrap()).collect();
        let z = if v[2] == 0.0 { 0.03 * v[1] } else { v[2] };
        out.push_str(&format!("{:.3} {:.3} {z:.4}\n", v[0], v[1]));
    }
    let path = room().with_file_name("sloped.xyz");
    write_whole(&path, &out);
    path
}

#[test]
fn scan_to_model_finds_a_sloped_floor_says_how_it_slopes_and_builds_it_sloped_when_kept() {
    let mut h = app("");
    h.state_mut().session.execute("point_cloud", &json!({"path": sloped_room(), "origin": "file"})).unwrap();
    let walls = json!([
        {"from": [-100, -100], "to": [6100, -100], "thickness": 200},
        {"from": [6100, -100], "to": [6100, 4100], "thickness": 200},
        {"from": [6100, 4100], "to": [-100, 4100], "thickness": 200},
        {"from": [-100, 4100], "to": [-100, -100], "thickness": 200},
    ]);
    h.state_mut().session.execute("scan_accept", &json!({"walls": walls, "height": 2700})).unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    press(&mut h, "6 Floors");
    start(&mut h, "Find Floors");
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert_eq!(d.floors.len(), 1, "{:?} {:?}", d.floors, d.message);
    assert!(h.query_by_label_contains("sloped 1.7°").is_some(), "the row says how it slopes");
    press(&mut h, "Keep (A)");
    press(&mut h, "Create 1 Floors");
    let sloped =
        h.state().session.model.elements.values().filter(|e| matches!(e, Element::Floor(f) if f.slope > 1.6 && f.arrow.is_some())).count();
    assert_eq!(sloped, 1, "{:?}", h.state().scan_to_model.as_ref().unwrap().message);
}

#[test]
fn scan_to_model_finds_the_ceiling_at_the_height_the_scan_shows_and_builds_it_when_kept() {
    let mut h = app("");
    let r = h.state_mut().session.execute("point_cloud", &json!({"path": room(), "origin": "file"})).unwrap();
    assert!(r["id"].as_u64().is_some(), "{r}");
    let walls = json!([
        {"from": [-100, -100], "to": [6100, -100], "thickness": 200},
        {"from": [6100, -100], "to": [6100, 4100], "thickness": 200},
        {"from": [6100, 4100], "to": [-100, 4100], "thickness": 200},
        {"from": [-100, 4100], "to": [-100, -100], "thickness": 200},
    ]);
    h.state_mut().session.execute("scan_accept", &json!({"walls": walls, "height": 2700})).unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    press(&mut h, "7 Ceilings");
    start(&mut h, "Find Ceilings");
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert_eq!(d.ceilings.len(), 1, "{:?} {:?}", d.ceilings, d.message);
    let c = &d.ceilings[0];
    assert!((c.offset - 2700.0).abs() < 15.0 && (c.area - 6.0 * 4.0).abs() < 3.0, "{c:?}");
    press(&mut h, "Keep (A)");
    press(&mut h, "Create 1 Ceilings");
    let ceilings: Vec<f64> = h
        .state()
        .session
        .model
        .elements
        .values()
        .filter_map(|e| match e {
            Element::Ceiling(c) => Some(c.offset),
            _ => None,
        })
        .collect();
    assert_eq!(ceilings.len(), 1, "{:?}", h.state().scan_to_model.as_ref().unwrap().message);
    assert!((ceilings[0] - 2700.0).abs() < 15.0, "{ceilings:?}");
}

/// Two storeys 6 by 3 m inside, floors at 0 and 2800, and a straight stair climbing east from x 500 between y 500 and 1500:
/// 16 risers of 175, treads 280, under a well open in the upper floor from x 1900.
fn stair_house() -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("bimcraft-ui-scan-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("stair.xyz");
    let step = 0.025;
    let mut text = String::new();
    let mut put = |x: f64, y: f64, z: f64| text.push_str(&format!("{x:.3} {y:.3} {z:.3}\n"));
    let n = |a: f64, b: f64| ((b - a) / step).round() as i32;
    for i in 0..=n(0.0, 6.0) {
        for k in 0..=n(0.0, 3.0) {
            let (x, y) = (f64::from(i) * step, f64::from(k) * step);
            put(x, y, 0.0);
            if !(x > 1.9 && (0.5..=1.5).contains(&y)) {
                put(x, y, 2.8);
            }
        }
    }
    for r in 1..16 {
        let x0 = 0.5 + f64::from(r - 1) * 0.28;
        for i in 0..=n(0.0, 0.28) {
            for k in 0..=n(0.5, 1.5) {
                put(x0 + f64::from(i) * step, 0.5 + f64::from(k) * step, f64::from(r) * 0.175);
            }
        }
    }
    for k in 0..=n(0.0, 5.3) {
        let z = f64::from(k) * step;
        for i in 0..=n(0.0, 6.0) {
            put(f64::from(i) * step, 0.0, z);
            put(f64::from(i) * step, 3.0, z);
        }
        for i in 0..=n(0.0, 3.0) {
            put(0.0, f64::from(i) * step, z);
            put(6.0, f64::from(i) * step, z);
        }
    }
    write_whole(&path, &text);
    path
}

#[test]
fn scan_to_model_finds_a_stair_between_the_storeys_and_builds_it_with_its_well_when_kept() {
    let mut h = app("");
    let r = h.state_mut().session.execute("point_cloud", &json!({"path": stair_house(), "origin": "file"})).unwrap();
    assert!(r["id"].as_u64().is_some(), "{r}");
    h.state_mut().session.execute("scan_accept", &json!({"levels": [0, 2800], "replace_levels": true})).unwrap();
    let walls = json!([
        {"from": [-100, -100], "to": [6100, -100], "thickness": 200},
        {"from": [6100, -100], "to": [6100, 3100], "thickness": 200},
        {"from": [6100, 3100], "to": [-100, 3100], "thickness": 200},
        {"from": [-100, 3100], "to": [-100, -100], "thickness": 200},
    ]);
    h.state_mut().session.execute("scan_accept", &json!({"walls": walls, "height": 2550})).unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    press(&mut h, "8 Stairs");
    start(&mut h, "Find Stairs");
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert_eq!(d.stairs.len(), 1, "{:?} {:?}", d.stairs, d.message);
    assert_eq!(d.stairs[0].proposal["risers"], 16, "{:?}", d.stairs[0].proposal);
    assert!(d.stairs[0].boundary.len() == 4, "{:?}", d.stairs[0]);
    press(&mut h, "Keep (A)");
    press(&mut h, "Create 1 Stairs");
    let model = &h.state().session.model;
    let stairs = model.elements.values().filter(|e| matches!(e, Element::Stair(_))).count();
    let shafts = model.elements.values().filter(|e| matches!(e, Element::Shaft(_))).count();
    assert_eq!((stairs, shafts), (1, 1), "{:?}", h.state().scan_to_model.as_ref().unwrap().message);
}

#[test]
fn model_the_whole_building_runs_every_step_builds_the_sure_and_checks_the_model_at_the_end() {
    let mut h = app("");
    let r = h.state_mut().session.execute("point_cloud", &json!({"path": room(), "origin": "file"})).unwrap();
    assert!(r["id"].as_u64().is_some(), "{r}");
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    h.get_by_label("Model the Whole Building").click();
    // It repaints while it runs: frames one at a time.
    for _ in 0..1200 {
        h.step();
        if h.state().scan_to_model.as_ref().is_some_and(|d| d.auto.is_none() && d.job.is_none()) {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(50));
    }
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert!(d.auto.is_none(), "still running");
    let (text, _) = d.message.clone().unwrap();
    assert!(text.starts_with("Whole building:"), "{text}");
    assert_eq!(walls(&h), 4, "{text}");
    let floors = h.state().session.model.elements.values().filter(|e| matches!(e, Element::Floor(_))).count();
    assert_eq!(floors, 1, "{text}");
    let ceilings = h.state().session.model.elements.values().filter(|e| matches!(e, Element::Ceiling(_))).count();
    assert_eq!(ceilings, 1, "{text}");
    assert_eq!(d.step, crate::scan::Step::Check);
    assert!(d.check.as_ref().is_some_and(|c| c.coverage > 0.5), "{:?}", d.check.as_ref().map(|c| c.coverage));
}

#[test]
fn snap_selected_walls_to_the_scan_puts_a_wall_drawn_off_on_the_faces_the_scan_shows() {
    let mut h = app("");
    let r = h.state_mut().session.execute("point_cloud", &json!({"path": room(), "origin": "file"})).unwrap();
    assert!(r["id"].as_u64().is_some(), "{r}");
    // The south wall, 200 thick, its faces at y 0 and -200: drawn 60 mm north of where it stands.
    let r = h
        .state_mut()
        .session
        .execute("scan_accept", &json!({"walls": [{"from": [0, -40], "to": [6000, -40], "thickness": 200}], "height": 2700}))
        .unwrap();
    let id = r["made"][0].as_u64().unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    h.state_mut().selection = vec![id];
    h.run();
    press(&mut h, "2 Walls");
    press(&mut h, "Snap Selected Walls to the Scan");
    let w = h.state().session.model.wall(id).unwrap().clone();
    assert!((w.start.1 + 100.0).abs() < 5.0 && (w.end.1 + 100.0).abs() < 5.0, "{:?} {:?}", w.start, w.end);
    let (text, error) = h.state().scan_to_model.as_ref().unwrap().message.clone().unwrap();
    assert!(!error && text.starts_with("Snapped to the scan: 1 moved"), "{text}");
}

/// Scan to Model's window over the plan, its Walls step with the room's walls proposed and its Check step after the
/// whole building, in the three looks, to look at: run with `BIMCRAFT_SCAN_UI_DUMP` a folder.
#[test]
fn scan_to_model_in_three_looks() {
    let Ok(folder) = std::env::var("BIMCRAFT_SCAN_UI_DUMP") else { return };
    std::fs::create_dir_all(&folder).unwrap();
    for (name, dark, light_canvas) in [("light", false, false), ("dark", true, false), ("dark-ui-light-canvas", true, true)] {
        let mut h = app("");
        h.ctx.set_theme(if dark { egui::ThemePreference::Dark } else { egui::ThemePreference::Light });
        h.state_mut().light_canvas = light_canvas;
        h.set_size(vec2(1600., 1000.));
        h.state_mut().session.execute("point_cloud", &json!({"path": room(), "origin": "file"})).unwrap();
        h.run();
        press(&mut h, "Insert");
        press(&mut h, "Scan to Model");
        press(&mut h, "2 Walls");
        start(&mut h, "Find Walls");
        press(&mut h, "Next (N)");
        h.run();
        let save = |h: &mut Harness<BimApp>, what: &str| {
            h.render().unwrap().save(std::path::Path::new(&folder).join(format!("scan-{what}-{name}.png"))).unwrap();
        };
        save(&mut h, "walls");
        h.get_by_label("Model the Whole Building").click();
        for _ in 0..1200 {
            h.step();
            if h.state().scan_to_model.as_ref().is_some_and(|d| d.auto.is_none() && d.job.is_none()) {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(50));
        }
        h.run();
        save(&mut h, "check");
    }
}

#[test]
fn find_walls_in_a_room_modelled_in_part_leaves_its_walls_out_counts_what_is_left_on_the_tab_and_snaps_the_one_off() {
    let mut h = app("");
    h.state_mut().session.execute("point_cloud", &json!({"path": room(), "origin": "file"})).unwrap();
    // The south wall (faces at y 0 and -200) modelled 50 mm north of where it stands, the rest not.
    let r = h
        .state_mut()
        .session
        .execute("scan_accept", &json!({"walls": [{"from": [-100, -50], "to": [6100, -50], "thickness": 200}], "height": 2700}))
        .unwrap();
    let id = r["made"][0].as_u64().unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    press(&mut h, "2 Walls");
    start(&mut h, "Find Walls");
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert_eq!(d.walls.len(), 3, "{:?} {:?}", d.walls, d.message);
    let (text, _) = d.message.clone().unwrap();
    assert!(text.contains("1 modelled already left out (1 of them off the scan)"), "{text}");
    assert_eq!(d.modelled_off, vec![id]);
    // The tab counts the three left to review.
    assert!(h.query_by_label("2 Walls · 3").is_some(), "the tab's count");
    press(&mut h, "Snap 1 Modelled Walls Off the Scan");
    let w = h.state().session.model.wall(id).unwrap().clone();
    assert!((w.start.1 + 100.0).abs() < 5.0 && (w.end.1 + 100.0).abs() < 5.0, "{:?} {:?}", w.start, w.end);
    assert!(h.query_by_label("Snap 1 Modelled Walls Off the Scan").is_none());
}

/// The model's last answer, as Anthropic sends it: words, then the verdict.
fn answer(text: &str) -> String {
    json!({"type": "message", "role": "assistant", "content": [{"type": "text", "text": text}], "stop_reason": "end_turn"}).to_string()
}

#[test]
fn check_with_the_assistant_asks_it_of_the_walls_found_shows_its_verdict_by_each_and_follow_keeps_and_drops_the_open_ones() {
    let mut h = app("");
    h.state_mut().session.execute("point_cloud", &json!({"path": room(), "origin": "file"})).unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    press(&mut h, "2 Walls");
    start(&mut h, "Find Walls");
    let keys: Vec<u64> = {
        let d = h.state().scan_to_model.as_ref().unwrap();
        let mut k: Vec<u64> = d.walls.iter().map(|w| w.key).collect();
        k.sort_unstable();
        k
    };
    assert_eq!(keys.len(), 4);
    // One the user decided already stays as they said, whatever the model says of it.
    let first = h.state().scan_to_model.as_ref().unwrap().walls.iter().position(|w| w.key == keys[2]).unwrap();
    h.state_mut().scan_to_model.as_mut().unwrap().walls[first].choice = Choice::Accept;
    let verdict = format!(
        "I looked at the plan, its quarters and a section.\n{{\"real\": [{}, \"{}\"], \"not\": [{}], \"unsure\": [{}], \"missed\": [{{\"from\": [0, 5000], \"to\": [6000, 5000]}}]}}",
        keys[0], keys[1], keys[2], keys[3]
    );
    let net = std::sync::Arc::new(bimcraft_assistant::testing::Fake::default().reply(200, answer(&verdict)));
    h.state_mut().assistant.attach(net.clone());
    // With no key the message can't go: the window says so and waits no more.
    h.state_mut().assistant.env = |_| None;
    let provider = h.state().assistant.provider.key();
    h.state_mut().assistant.agreed.insert(provider);
    press(&mut h, "Check with the Assistant");
    h.run();
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert!(d.review.is_none() && d.message.as_ref().is_some_and(|m| m.1), "{:?}", d.message);
    assert!(net.seen().is_empty());
    h.state_mut().assistant.agreed.clear();
    h.state_mut().assistant.input.clear();
    h.state_mut().assistant.env = |_| Some("sk-test-0123456789abcdef".into());
    press(&mut h, "Check with the Assistant");
    // Nothing goes before the user agrees, in the palette, which opened with the message in its box.
    assert!(net.seen().is_empty());
    assert!(h.state().assistant.input.contains("walls: true"), "{}", h.state().assistant.input);
    h.get_by_label("Agree and send").scroll_to_me();
    h.run();
    press(&mut h, "Agree and send");
    for _ in 0..200 {
        let _ = h.try_run();
        if !h.state().assistant.busy() && h.state().scan_to_model.as_ref().unwrap().walls.iter().all(|w| w.ai.is_some()) {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    let sent = net.seen();
    assert_eq!(sent.len(), 1);
    assert!(sent[0].body.contains("the storey on level") && sent[0].body.contains("\\\"missed\\\""), "{}", sent[0].body);
    // Each row says what the model made of it, and how many walls it says were missed.
    let d = h.state().scan_to_model.as_ref().unwrap();
    let ai = |k: u64| d.walls.iter().find(|w| w.key == k).unwrap().ai;
    use crate::scan::Verdict;
    assert_eq!(
        [ai(keys[0]), ai(keys[1]), ai(keys[2]), ai(keys[3])],
        [Some(Verdict::Wall), Some(Verdict::Wall), Some(Verdict::Not), Some(Verdict::Unsure)]
    );
    assert_eq!(d.missed.len(), 1);
    assert!(h.query_by_label_contains("AI: not a wall").is_some());
    // Follow the Assistant: the open rows it called walls kept, those it called not dropped, the unsure left; the user's own stays.
    press(&mut h, "Follow the Assistant");
    let d = h.state().scan_to_model.as_ref().unwrap();
    let choice = |k: u64| d.walls.iter().find(|w| w.key == k).unwrap().choice;
    assert_eq!(
        [choice(keys[0]), choice(keys[1]), choice(keys[2]), choice(keys[3])],
        [Choice::Accept, Choice::Accept, Choice::Accept, Choice::Open]
    );
}

#[test]
fn a_storey_found_where_a_level_stands_is_kept_and_delete_the_other_levels_spares_it_unless_dropped() {
    let mut h = app("");
    h.state_mut().session.execute("point_cloud", &json!({"path": room(), "origin": "file"})).unwrap();
    h.state_mut().session.execute("level", &json!({"elevation": 3000})).unwrap();
    h.run();
    let levels = |h: &Harness<BimApp>| h.state().session.model.levels().into_iter().map(|(_, l)| l.elevation.round()).collect::<Vec<_>>();
    let floor = h.state().session.model.levels().into_iter().find(|(_, l)| l.elevation.abs() < 1.0).map(|(id, _)| id).unwrap();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    start(&mut h, "Find Storeys");
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert_eq!(d.storeys.len(), 1, "{:?}", d.storeys);
    // The level at the floor stands already: the row keeps it, and the user may still drop it.
    assert_eq!((d.storeys[0].level, d.storeys[0].choice), (Some(floor), Choice::Accept), "{:?}", d.storeys);
    h.get_by_label("Delete the other levels (those nothing stands on)").click();
    h.run();
    press(&mut h, "Create 1 Levels");
    // The level at 3000 nothing stands on went; the one the scan's floor found stayed, the same level.
    assert_eq!(levels(&h), vec![0.0], "{:?}", h.state().scan_to_model.as_ref().unwrap().message);
    assert!(h.state().session.model.elements.get(floor).is_some());
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert_eq!(d.storeys[0].choice, Choice::Made);
}

#[test]
fn a_slanted_wall_s_row_says_where_it_bends_and_how_it_leans_and_create_builds_its_knee_and_its_slant() {
    let mut h = app("");
    h.state_mut().session.execute("point_cloud", &json!({"path": room(), "origin": "file"})).unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    press(&mut h, "2 Walls");
    let level = h.state().session.model.levels().into_iter().find(|(_, l)| l.elevation.abs() < 1.0).map(|(id, _)| id).unwrap();
    let reply = json!({"walls": [{"key": 1, "from": [0, 0], "to": [6000, 0], "length": 6000, "thickness": 200, "faces": 1,
        "confidence": 0.6, "reasons": ["slanted"], "slant": -45.0, "bottom": 0, "bend": 1200, "top": 2600}]});
    {
        let d = h.state_mut().scan_to_model.as_mut().unwrap();
        d.walls = crate::scan::wall_rows(&reply);
        d.walls_level = Some(level);
        d.level = Some(level);
        d.walls[0].choice = Choice::Accept;
    }
    h.run();
    let w = &h.state().scan_to_model.as_ref().unwrap().walls[0];
    assert_eq!((w.slant, w.bend, w.rise), (-45.0, Some(1200.0), Some((0.0, 2600.0))));
    assert!(h.query_by_label_contains("bends at").is_some() && h.query_by_label_contains("45°").is_some());
    // In a view, upright to its bend and leaning on into the room, to the right of its line (south, here), as far as it rises.
    let bodies = crate::scan::bodies(w, 0.0, 2700.0);
    assert_eq!(bodies.len(), 2);
    assert!(bodies[0].0.iter().all(|q| q[2] == 0.0) && bodies[0].1.iter().all(|q| q[2] == 1200.0), "{bodies:?}");
    let shift = bodies[1].1[0][1] - bodies[1].0[0][1];
    assert!((shift + 1400.0).abs() < 1.0 && bodies[1].1[0][2] == 2600.0, "{bodies:?}");
    press(&mut h, "Create 1 Walls");
    let m = &h.state().session.model;
    let mut made: Vec<(f64, f64, f64)> =
        m.elements.keys().filter_map(|id| m.wall(*id)).map(|w| (w.slant, m.base_z(w).round(), m.top_z(w).round())).collect();
    made.sort_by(|a, b| a.1.total_cmp(&b.1));
    assert_eq!(made, vec![(0.0, 0.0, 1200.0), (-45.0, 1200.0, 2600.0)], "{:?}", h.state().scan_to_model.as_ref().unwrap().message);
}

#[test]
fn a_wall_the_assistant_says_was_missed_is_laid_on_the_scan_and_offered_as_a_row_of_its_own() {
    let mut h = app("");
    h.state_mut().session.execute("point_cloud", &json!({"path": room(), "origin": "file"})).unwrap();
    h.run();
    press(&mut h, "Insert");
    press(&mut h, "Scan to Model");
    press(&mut h, "2 Walls");
    start(&mut h, "Find Walls");
    // The south wall, its axis on y -100, as if the finder had missed it.
    let south = |w: &crate::scan::WallRow| (w.from[1] + w.to[1]) / 2.0 < 0.0 && (w.from[1] - w.to[1]).abs() < 100.0;
    h.state_mut().scan_to_model.as_mut().unwrap().walls.retain(|w| !south(w));
    let keys: Vec<u64> = h.state().scan_to_model.as_ref().unwrap().walls.iter().map(|w| w.key).collect();
    assert_eq!(keys.len(), 3);
    let verdict = format!(
        "{{\"real\": {keys:?}, \"not\": [], \"unsure\": [], \"missed\": [{{\"from\": [500, -40], \"to\": [5500, -60]}}, {{\"from\": [1000, 2000], \"to\": [5000, 2000]}}]}}"
    );
    let net = std::sync::Arc::new(bimcraft_assistant::testing::Fake::default().reply(200, answer(&verdict)));
    h.state_mut().assistant.attach(net.clone());
    h.state_mut().assistant.env = |_| Some("sk-test-0123456789abcdef".into());
    let provider = h.state().assistant.provider.key();
    h.state_mut().assistant.agreed.insert(provider);
    press(&mut h, "Check with the Assistant");
    for _ in 0..300 {
        let _ = h.try_run();
        if h.state().scan_to_model.as_ref().unwrap().walls.len() > 3 {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    let d = h.state().scan_to_model.as_ref().unwrap();
    // The wall it named, laid on the scan's faces: its axis between them, as thick, from corner to corner; the other line,
    // across the empty room, found nothing and made no row.
    assert_eq!(d.walls.len(), 4, "{:?} {:?}", d.walls, d.message);
    let w = d.walls.iter().find(|w| !keys.contains(&w.key)).unwrap();
    assert!(((w.from[1] + w.to[1]) / 2.0 + 100.0).abs() <= 25.0 && (w.thickness - 200.0).abs() <= 25.0, "{w:?}");
    assert!((w.to[0] - w.from[0]).abs() >= 5800.0, "{w:?}");
    assert_eq!((w.ai, w.choice), (Some(crate::scan::Verdict::Wall), Choice::Open));
    assert!(w.reasons.iter().any(|r| r.contains("assistant")), "{w:?}");
    assert!(d.message.as_ref().is_some_and(|m| m.0.contains("1 of them laid on the scan")), "{:?}", d.message);
}
