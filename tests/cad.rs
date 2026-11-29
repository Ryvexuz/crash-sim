//! Stage 8: a dimension-driven plate and a cylinder, exported, then crashed.

use crash_sim::cad::{
    bounds, box_solid, cylinder_solid, mesh_of, plate_crash_bsn, step_text, stl_bytes, Plate,
    STEEL_DENSITY,
};
use crash_sim::format::parse;
use crash_sim::world::{Action, Backend, World};
use crash_sim::Config;
use std::io::Cursor;
use truck_meshalgo::prelude::*;
use truck_polymesh::stl::{self, StlType};

fn extent(mesh: &PolygonMesh) -> (f64, f64, f64) {
    let (min, max) = bounds(mesh);
    (max.x - min.x, max.y - min.y, max.z - min.z)
}

#[test]
fn a_box_and_a_cylinder_match_their_dimensions() {
    let plate = Plate {
        length: 0.40,
        height: 0.12,
        thickness: 0.004,
    };
    let mesh = mesh_of(&plate.solid(), 1.0e-4);
    let (dx, dy, dz) = extent(&mesh);
    assert!((dx - 0.004).abs() < 1.0e-6, "thickness {dx}");
    assert!((dy - 0.12).abs() < 1.0e-6, "height {dy}");
    assert!((dz - 0.40).abs() < 1.0e-6, "length {dz}");
    let vol = mesh.volume();
    assert!(
        (vol - plate.volume()).abs() / plate.volume() < 1.0e-6,
        "mesh volume {vol}, solid {}",
        plate.volume()
    );

    let cyl = cylinder_solid(0.01, 0.05);
    let cmesh = mesh_of(&cyl, 1.0e-4);
    let (cx, cy, cz) = extent(&cmesh);
    assert!((cx - 0.02).abs() < 5.0e-4, "cylinder width {cx}");
    assert!((cy - 0.02).abs() < 5.0e-4, "cylinder depth {cy}");
    assert!((cz - 0.05).abs() < 1.0e-4, "cylinder height {cz}");
    let expected = std::f64::consts::PI * 0.01 * 0.01 * 0.05;
    let cvol = cmesh.volume();
    assert!(
        (cvol - expected).abs() / expected < 0.02,
        "cylinder volume {cvol}, expected {expected}"
    );
    let _ = box_solid(1.0, 1.0, 1.0);
}

#[test]
fn doubling_the_thickness_doubles_the_volume() {
    let thin = Plate {
        length: 0.40,
        height: 0.12,
        thickness: 0.004,
    };
    let thick = Plate {
        thickness: 0.008,
        ..thin
    };
    let thin_vol = mesh_of(&thin.solid(), 1.0e-4).volume();
    let thick_vol = mesh_of(&thick.solid(), 1.0e-4).volume();
    assert!(
        (thick_vol / thin_vol - 2.0).abs() < 1.0e-6,
        "{thin_vol} -> {thick_vol}"
    );
    assert!((thick.mass_kg() / thin.mass_kg() - 2.0).abs() < 1.0e-12);
    assert!((thin.mass_kg() - thin.volume() * STEEL_DENSITY).abs() < 1.0e-12);
}

#[test]
fn step_and_stl_round_trip_the_plate() {
    let plate = Plate {
        length: 0.40,
        height: 0.12,
        thickness: 0.004,
    };
    let step = step_text(&plate.solid(), "bracket.step");
    assert!(step.starts_with("ISO-10303-21;"));
    assert!(step.contains("MANIFOLD_SOLID_BREP"));
    assert!(step.contains("0.4"));
    assert!(step.contains("FILE_SCHEMA(('ISO-10303-042'));") || step.contains("ISO-10303-042"));
    ruststep::parser::parse(&step).expect("STEP text did not parse");

    let bytes = stl_bytes(&plate.solid(), 1.0e-4);
    let mesh = stl::read(Cursor::new(&bytes), StlType::Binary).expect("stl read");
    let (dx, dy, dz) = extent(&mesh);
    assert!((dx - 0.004).abs() < 1.0e-4, "stl thickness {dx}");
    assert!((dy - 0.12).abs() < 1.0e-4, "stl height {dy}");
    assert!((dz - 0.40).abs() < 1.0e-4, "stl length {dz}");
}

fn crush_of(plate: Plate) -> f64 {
    let text = plate_crash_bsn(plate, 5.0, 0.01);
    let body = parse(&text).expect("plate bsn");
    let cfg = Config {
        duration: 0.015,
        dt: 0.001,
        substeps: 10,
        gravity: 0.0,
        tilt: false,
        drop_height: 0.0,
        ..Config::default()
    };
    let mut world = World::load(cfg, &body, Backend::Legacy, 1).expect("plate loads");
    for _ in 0..15 {
        world.step(Action::coast()).expect("plate stays finite");
    }
    let mut min_x = f64::MAX;
    let mut max_x = f64::MIN;
    for p in &world.sim.pos {
        min_x = min_x.min(p.x);
        max_x = max_x.max(p.x);
    }
    let extent = max_x - min_x;
    plate.thickness - extent
}

#[test]
fn the_cad_plate_is_used_in_a_crash_and_thickness_changes_it() {
    let thin = Plate {
        length: 0.40,
        height: 0.12,
        thickness: 0.004,
    };
    let thick = Plate {
        thickness: 0.008,
        ..thin
    };
    let thin_crush = crush_of(thin);
    let thick_crush = crush_of(thick);
    assert!(thin_crush.is_finite() && thick_crush.is_finite());
    assert!(thin_crush > 0.0, "thin plate did not shorten: {thin_crush}");
    assert!(
        thick_crush > 0.0,
        "thick plate did not shorten: {thick_crush}"
    );
    assert!(
        thin_crush < thin.thickness && thick_crush < thick.thickness,
        "a plate crushed through itself: {thin_crush}, {thick_crush}"
    );
    let gap = (thin_crush - thick_crush).abs();
    assert!(
        gap > 1.0e-4,
        "doubling the thickness did not change the crush ({thin_crush} vs {thick_crush})"
    );
}
