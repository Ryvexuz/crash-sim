//! Stage 5 mesh editing: select, move and extrude a car body, with undo, and save it.

use crash_sim::format::parse;
use crash_sim::mesh::{car_body, parse_mesh, write_mesh, Editor, Mesh};
use crash_sim::vec3::Vec3;
use crash_sim::world::{Action, Backend, World};
use crash_sim::Config;
use std::fs;

fn box_corners() -> Vec<Vec3> {
    let mut pts = Vec::new();
    for z in [0.0, 1.0] {
        for y in [0.0, 1.0] {
            for x in [0.0, 1.0] {
                pts.push(Vec3::new(x, y, z));
            }
        }
    }
    pts
}

fn unit_box() -> Mesh {
    crash_sim::mesh::skin_from_lattice(&box_corners()).expect("unit box")
}

fn front_faces(mesh: &Mesh) -> Vec<usize> {
    let max_x = mesh
        .pos
        .iter()
        .map(|p| p.x)
        .fold(f64::NEG_INFINITY, f64::max);
    mesh.faces
        .iter()
        .enumerate()
        .filter(|(i, _)| {
            let c = mesh.face_centroid(*i).unwrap();
            let n = mesh.face_normal(*i).unwrap();
            (c.x - max_x).abs() < 1e-9 && n.x > 0.9
        })
        .map(|(i, _)| i)
        .collect()
}

#[test]
fn unit_box_is_a_closed_mesh_of_volume_one() {
    let mesh = unit_box();
    assert!(mesh.is_closed());
    assert_eq!(mesh.faces.len(), 6);
    let v = mesh.signed_volume().unwrap();
    assert!((v - 1.0).abs() < 1e-12, "volume {v}");
    let text = write_mesh(&mesh);
    assert_eq!(write_mesh(&parse_mesh(&text).unwrap()), text);
}

#[test]
fn extrude_grows_the_box_and_undo_restores_the_file_bytes() {
    let mut ed = Editor::new(unit_box());
    let before = write_mesh(ed.mesh());
    let front = front_faces(ed.mesh());
    assert_eq!(front.len(), 1);
    ed.select(&front).unwrap();
    ed.extrude_selected(0.5).unwrap();
    assert!(ed.mesh().is_closed(), "extruded box is not closed");
    let v = ed.mesh().signed_volume().unwrap();
    assert!((v - 1.5).abs() < 1e-9, "volume {v}");
    let max_x = ed
        .mesh()
        .pos
        .iter()
        .map(|p| p.x)
        .fold(f64::NEG_INFINITY, f64::max);
    assert!((max_x - 1.5).abs() < 1e-12, "max x {max_x}");
    assert!(ed.undo());
    assert_eq!(write_mesh(ed.mesh()), before);
    assert!(ed.redo());
    assert!((ed.mesh().signed_volume().unwrap() - 1.5).abs() < 1e-9);
    assert!(!ed.redo());
}

#[test]
fn move_then_a_full_undo_returns_to_the_start() {
    let mut ed = Editor::new(unit_box());
    let before = write_mesh(ed.mesh());
    let mut state = 0x1234_5678_u64;
    for i in 0..500 {
        state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
        let face = (state as usize) % ed.mesh().faces.len();
        ed.select(&[face]).unwrap();
        let dx = ((state >> 8) % 5) as f64 * 0.01;
        ed.move_selected(Vec3::new(dx + 0.001, 0.0, 0.0)).unwrap();
        if i % 40 == 0 {
            ed.extrude_selected(0.02).unwrap();
        }
    }
    let edits = ed.undo_depth();
    assert_eq!(edits, 513);
    while ed.undo() {}
    assert_eq!(write_mesh(ed.mesh()), before);
    assert!(!ed.undo());
}

#[test]
fn empty_selection_and_a_zero_move_are_refused() {
    let mut ed = Editor::new(unit_box());
    assert!(ed.move_selected(Vec3::new(1.0, 0.0, 0.0)).is_err());
    assert!(ed.extrude_selected(0.1).is_err());
    ed.select(&[0]).unwrap();
    assert!(ed.move_selected(Vec3::ZERO).is_err());
    assert!(ed.extrude_selected(0.0).is_err());
    assert_eq!(ed.undo_depth(), 0);
}

#[test]
fn bad_mesh_text_is_refused() {
    assert!(parse_mesh("bsm 1\n").is_err());
    assert!(parse_mesh("bsm 1\nvert 1 0 0 0\n").is_err());
    assert!(parse_mesh("bsm 1\nvert 0 0 0 0\nface 0 0 0 1\n").is_err());
    let ok = "bsm 1\nvert 0 0 0 0\nvert 1 1 0 0\nvert 2 0 1 0\nface 0 0 1 2\n";
    assert_eq!(write_mesh(&parse_mesh(ok).unwrap()), ok);
}

#[test]
fn edit_a_car_body_and_save_it() {
    for path in [
        "scenarios/car_basic.bsn",
        "scenarios/validation_wall.bsn",
        "scenarios/validation_wall_b.bsn",
    ] {
        edit_one_car(path);
    }
}

fn edit_one_car(path: &str) {
    let text = fs::read_to_string(path).unwrap();
    let body = parse(&text).unwrap();
    let skin = car_body(&body).unwrap_or_else(|e| panic!("{path}: {e}"));
    assert!(skin.is_closed());
    let volume_before = skin.signed_volume().unwrap();
    assert!(volume_before > 0.0, "volume {volume_before}");
    let saved_before = write_mesh(&skin);

    let mut ed = Editor::new(skin);
    let front = front_faces(ed.mesh());
    assert!(
        front.len() >= 1,
        "the nose has no front faces: {}",
        ed.mesh().faces.len()
    );
    let nose_before = ed
        .mesh()
        .pos
        .iter()
        .map(|p| p.x)
        .fold(f64::NEG_INFINITY, f64::max);
    ed.select(&front).unwrap();
    ed.extrude_selected(0.25).unwrap();
    assert!(ed.mesh().is_closed());
    let nose = ed
        .mesh()
        .pos
        .iter()
        .map(|p| p.x)
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(
        (nose - (nose_before + 0.25)).abs() < 1e-9,
        "nose {nose_before} -> {nose}"
    );
    let grown = ed.mesh().signed_volume().unwrap();
    assert!(grown > volume_before);

    let saved = write_mesh(ed.mesh());
    let loaded = parse_mesh(&saved).unwrap();
    assert_eq!(write_mesh(&loaded), saved);
    assert!(saved != saved_before);

    assert!(ed.undo());
    assert_eq!(write_mesh(ed.mesh()), saved_before);
}

/// The lattice vertices are the chassis nodes. An extruded nose keeps its offset from the
/// node it was pulled from, so after the car has hit the wall the nose has moved by the same
/// amount as that node.
#[test]
fn extruded_nose_follows_the_accent_into_the_wall() {
    let text = fs::read_to_string("scenarios/validation_wall.bsn").unwrap();
    let body = parse(&text).unwrap();
    let rest_nodes: Vec<Vec3> = body.nodes.iter().map(|n| n.pos).collect();
    let mut ed = Editor::new(car_body(&body).unwrap());
    ed.select(&front_faces(ed.mesh())).unwrap();
    ed.extrude_selected(0.25).unwrap();
    let at_rest = ed.pose(&rest_nodes).unwrap();
    assert_eq!(at_rest.pos, ed.mesh().pos);

    let cfg = Config {
        duration: 0.05,
        dt: 0.001,
        substeps: 10,
        gravity: 0.0,
        tilt: false,
        drop_height: 0.0,
        ..Config::default()
    };
    let mut world = World::load_car(cfg, &body, Backend::Legacy, 1).unwrap();
    for _ in 0..40 {
        world.step(Action::coast()).unwrap();
    }
    let posed = ed.pose(&world.sim.pos).unwrap();
    let mut moved = 0.0_f64;
    for i in 0..posed.pos.len() {
        let (node, offset) = ed.follow(i).unwrap();
        let expect = world.sim.pos[node as usize] + offset;
        let gap = (posed.pos[i] - expect).length();
        assert!(gap < 1e-12, "vertex {i} is {gap} m off its node");
        moved = moved.max((world.sim.pos[node as usize] - rest_nodes[node as usize]).length());
    }
    assert!(moved > 0.01, "the chassis barely moved: {moved} m");
    let extruded = (0..posed.pos.len())
        .find(|&i| ed.follow(i).unwrap().1.length() > 0.2)
        .expect("no extruded vertex");
    let (node, _) = ed.follow(extruded).unwrap();
    let node_delta = world.sim.pos[node as usize] - rest_nodes[node as usize];
    let vert_delta = posed.pos[extruded] - ed.mesh().pos[extruded];
    let err = (vert_delta - node_delta).length();
    assert!(err < 1e-9, "nose offset changed by {err} m");
}
