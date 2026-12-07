//! Scan to Model in the window, driven as a user drives it: the scan read for its storeys and walls on a thread of its own,
//! the proposals kept or dropped, and the kept ones built in one undo step.

use super::*;
use crate::scan::Choice;

/// A room scanned inside and out, in metres: its floor at 0 and its ceiling at 2.7 over 6 by 4 m, and its four walls 200 mm
/// thick, each face seen.
fn room() -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("bimcraft-ui-scan-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("room.xyz");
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
    std::fs::write(&path, text).unwrap();
    path
}

/// Runs the window until the read on its own thread has answered.
fn wait(h: &mut Harness<BimApp>) {
    for _ in 0..600 {
        h.run();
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
    press(&mut h, "Find Storeys");
    wait(&mut h);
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
    press(&mut h, "Find Walls");
    wait(&mut h);
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert_eq!(d.walls.len(), 4, "{:?} {:?}", d.walls, d.message);
    assert!(d.walls.iter().all(|w| (w.thickness - 200.0).abs() <= 20.0 && w.choice == Choice::Open), "{:?}", d.walls);
    assert_eq!(walls(&h), before);
    // One dropped, one left, the sure rest kept.
    press(&mut h, "Reject (R)");
    press(&mut h, "Next (N)");
    press(&mut h, "Accept Sure (Shift+A)");
    let d = h.state().scan_to_model.as_ref().unwrap();
    assert!(d.walls.iter().any(|w| w.choice == Choice::Accept), "{:?}", d.walls);
    // Accept All keeps every one still open; the one dropped stays dropped.
    press(&mut h, "Accept All");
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
