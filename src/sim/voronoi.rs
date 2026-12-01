//! Opt-in Voronoi debris on top of the fracture layer.
//!
//! A body with no `voronoi` line never enters this module. When one does, the first
//! strain break, force fracture, or cut of a beam inside that group builds a prismatic
//! Voronoi diagram of the group's box with spade (MIT OR Apache-2.0) and hands the
//! chunks to Rapier rigid bodies (Apache-2.0). The group's nodes are then held where
//! they were. See docs/physics/voronoi.md.

use super::Sim;
use crate::format::Body;
use crate::vec3::Vec3;
use rapier3d::prelude::*;
use spade::{DelaunayTriangulation, Point2, Triangulation};

/// One rigid chunk, read back from the debris world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DebrisChunk {
    pub position: Vec3,
    pub velocity: Vec3,
    pub mass: f64,
}

#[derive(Clone)]
pub(super) enum State {
    Waiting { nodes: Vec<usize>, seeds: u32 },
    Live(Debris),
    Failed(String),
}

pub(super) struct Debris {
    world: PhysicsWorld,
    handles: Vec<RigidBodyHandle>,
    masses: Vec<f64>,
    nodes: Vec<usize>,
    frozen: Vec<Vec3>,
    chunks: u32,
    mass: f64,
    t: f64,
}

impl Clone for Debris {
    fn clone(&self) -> Self {
        Self {
            world: clone_world(&self.world),
            handles: self.handles.clone(),
            masses: self.masses.clone(),
            nodes: self.nodes.clone(),
            frozen: self.frozen.clone(),
            chunks: self.chunks,
            mass: self.mass,
            t: self.t,
        }
    }
}

/// The pipelines are scratch rebuilt on every step. The sets they step are the
/// snapshot a refused substep has to put back.
fn clone_world(world: &PhysicsWorld) -> PhysicsWorld {
    PhysicsWorld {
        gravity: world.gravity,
        integration_parameters: world.integration_parameters,
        physics_pipeline: PhysicsPipeline::new(),
        collision_pipeline: CollisionPipeline::new(),
        islands: world.islands.clone(),
        broad_phase: world.broad_phase.clone(),
        narrow_phase: world.narrow_phase.clone(),
        bodies: world.bodies.clone(),
        colliders: world.colliders.clone(),
        // This world never inserts a joint. A fresh empty set is that state.
        impulse_joints: ImpulseJointSet::new(),
        multibody_joints: world.multibody_joints.clone(),
        soft_bodies: world.soft_bodies.clone(),
        ccd_solver: world.ccd_solver.clone(),
    }
}

pub(super) fn prepare(body: &Body) -> Result<Option<State>, String> {
    let Some(spec) = &body.voronoi else {
        return Ok(None);
    };
    if !(3..=crate::format::MAX_VORONOI_SEEDS).contains(&spec.seeds) {
        return Err(format!(
            "voronoi seeds {} must be from 3 to {}",
            spec.seeds,
            crate::format::MAX_VORONOI_SEEDS
        ));
    }
    let group = body
        .groups
        .iter()
        .find(|g| g.name == spec.group)
        .ok_or_else(|| format!("voronoi names unknown group `{}`", spec.group))?;
    let mut nodes = Vec::with_capacity(group.nodes.len());
    for id in &group.nodes {
        let Some(i) = body.node_index(*id) else {
            return Err(format!(
                "voronoi group `{}` names missing node {id}",
                spec.group
            ));
        };
        nodes.push(i);
    }
    Ok(Some(State::Waiting {
        nodes,
        seeds: spec.seeds,
    }))
}

pub(super) fn failure(sim: &Sim) -> Option<String> {
    match &sim.voronoi {
        Some(State::Failed(msg)) => Some(msg.clone()),
        _ => None,
    }
}

pub(super) fn after_passes(sim: &mut Sim, substep: u32, h: f64) {
    let phase = match &sim.voronoi {
        Some(State::Live(_)) => 1,
        Some(State::Waiting { .. }) => 2,
        _ => 0,
    };
    if phase == 0 {
        return;
    }
    if phase == 1 {
        hold_nodes(sim);
        step_live(sim, h);
        return;
    }
    let t = sim.step as f64 * sim.cfg.dt + substep as f64 * h;
    let (nodes, seeds) = match &sim.voronoi {
        Some(State::Waiting { nodes, seeds }) => (nodes.clone(), *seeds),
        _ => return,
    };
    if !beam_failed(sim, t, &nodes) {
        return;
    }
    match shatter(sim, &nodes, seeds, t, h) {
        Ok(debris) => {
            freeze(sim, &debris.nodes, &debris.frozen);
            sim.voronoi = Some(State::Live(debris));
        }
        Err(msg) => sim.voronoi = Some(State::Failed(msg)),
    }
}

impl Sim {
    /// Rigid chunks from an opt-in shatter. Empty until that shatter, and empty when the
    /// body has no `voronoi` line.
    pub fn debris_chunks(&self) -> Vec<DebrisChunk> {
        let Some(State::Live(debris)) = &self.voronoi else {
            return Vec::new();
        };
        debris
            .handles
            .iter()
            .zip(&debris.masses)
            .map(|(handle, &mass)| {
                let body = &debris.world.bodies[*handle];
                let p = body.translation();
                let v = body.linvel();
                DebrisChunk {
                    position: Vec3::new(p.x as f64, p.y as f64, p.z as f64),
                    velocity: Vec3::new(v.x as f64, v.y as f64, v.z as f64),
                    mass,
                }
            })
            .collect()
    }

    /// The shatter, if it has happened: time, chunk count, and the f64 mass handed over.
    pub fn shatter(&self) -> Option<(f64, u32, f64)> {
        match &self.voronoi {
            Some(State::Live(d)) => Some((d.t, d.chunks, d.mass)),
            _ => None,
        }
    }
}

fn beam_failed(sim: &Sim, t: f64, nodes: &[usize]) -> bool {
    let inside = |beam: usize| {
        sim.beams
            .get(beam)
            .is_some_and(|b| nodes.contains(&b.a) && nodes.contains(&b.b))
    };
    sim.breaks.iter().any(|b| b.t == t && inside(b.beam))
        || sim.fractures.iter().any(|f| {
            f.t == t
                && matches!(
                    f.kind,
                    super::FractureKind::Force | super::FractureKind::Cut
                )
                && inside(f.index)
        })
}

fn hold_nodes(sim: &mut Sim) {
    let pairs = match &sim.voronoi {
        Some(State::Live(debris)) => debris
            .nodes
            .iter()
            .copied()
            .zip(debris.frozen.iter().copied())
            .collect::<Vec<_>>(),
        _ => return,
    };
    for (i, p) in pairs {
        sim.pos[i] = p;
        sim.vel[i] = Vec3::ZERO;
    }
}

fn step_live(sim: &mut Sim, h: f64) {
    let bad = match sim.voronoi.as_mut() {
        Some(State::Live(debris)) => {
            debris.world.integration_parameters.dt = h as f32;
            debris.world.gravity = Vector::new(0.0, -(sim.cfg.gravity as f32), 0.0);
            debris.world.step();
            debris.handles.iter().any(|handle| {
                let p = debris.world.bodies[*handle].translation();
                !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
            })
        }
        _ => return,
    };
    if bad {
        sim.voronoi = Some(State::Failed(
            "a debris chunk position is not finite".into(),
        ));
    }
}

fn freeze(sim: &mut Sim, nodes: &[usize], frozen: &[Vec3]) {
    for (&i, p) in nodes.iter().zip(frozen) {
        sim.pos[i] = *p;
        sim.vel[i] = Vec3::ZERO;
    }
    for (i, beam) in sim.beams.iter().enumerate() {
        if nodes.contains(&beam.a) || nodes.contains(&beam.b) {
            sim.broken[i] = true;
        }
    }
    // A weld into the group would keep pulling after the nodes are pinned.
    for weld in &mut sim.welds {
        if nodes.contains(&weld.a) || nodes.contains(&weld.b) {
            weld.torn = true;
        }
    }
}

fn shatter(sim: &Sim, nodes: &[usize], seeds: u32, t: f64, h: f64) -> Result<Debris, String> {
    let points: Vec<Vec3> = nodes.iter().map(|&i| sim.pos[i]).collect();
    let (thin, u_axis, v_axis, bounds) = box_axes(&points)?;
    let (u0, u1, v0, v1, t0, t1) = bounds;
    let sites = seeds_in(seeds, u0, u1, v0, v1);
    let cells = voronoi_cells(&sites, u0, u1, v0, v1)?;
    let mut areas = Vec::with_capacity(cells.len());
    for cell in &cells {
        let a = polygon_area(cell);
        if !(a.is_finite() && a > 1.0e-12) {
            return Err("a Voronoi cell clipped to nothing".into());
        }
        areas.push(a);
    }
    let area_sum: f64 = areas.iter().sum();
    let group_mass: f64 = nodes.iter().map(|&i| sim.mass[i]).sum();
    let mut momentum = Vec3::ZERO;
    let mut mass_check = 0.0;
    for &i in nodes {
        momentum = momentum + sim.vel[i] * sim.mass[i];
        mass_check += sim.mass[i];
    }
    let _ = mass_check;
    let com_v = if group_mass > 0.0 {
        momentum * (1.0 / group_mass)
    } else {
        return Err("the Voronoi group has no mass".into());
    };

    let mut world = PhysicsWorld::new();
    world.integration_parameters.dt = h as f32;
    world.gravity = Vector::new(0.0, -(sim.cfg.gravity as f32), 0.0);
    for pl in &sim.planes {
        let n = Vector::new(pl.normal.x as f32, pl.normal.y as f32, pl.normal.z as f32);
        let Some(normal) = n.try_normalize() else {
            continue;
        };
        let collider = ColliderBuilder::new(SharedShape::halfspace(normal))
            .translation(Vector::new(
                pl.point.x as f32,
                pl.point.y as f32,
                pl.point.z as f32,
            ))
            .friction(0.5)
            .restitution(0.0);
        world.insert(RigidBodyBuilder::fixed(), collider);
    }

    let mut handles = Vec::with_capacity(cells.len());
    let mut masses = Vec::with_capacity(cells.len());
    for (cell, area) in cells.iter().zip(&areas) {
        let mass = group_mass * (area / area_sum);
        let (cu, cv) = polygon_centroid(cell);
        let center = compose(thin, 0.5 * (t0 + t1), u_axis, cu, v_axis, cv);
        let mut local = Vec::new();
        for &(u, v) in cell {
            for thin_v in [t0, t1] {
                let p = compose(thin, thin_v, u_axis, u, v_axis, v);
                local.push(Vector::new(
                    (p.x - center.x) as f32,
                    (p.y - center.y) as f32,
                    (p.z - center.z) as f32,
                ));
            }
        }
        let Some(hull) = ColliderBuilder::convex_hull(&local) else {
            return Err("a Voronoi prism has no convex hull".into());
        };
        let collider = hull.mass(mass as f32).friction(0.5).restitution(0.0);
        let body = RigidBodyBuilder::dynamic()
            .translation(Vector::new(
                center.x as f32,
                center.y as f32,
                center.z as f32,
            ))
            .linvel(Vector::new(com_v.x as f32, com_v.y as f32, com_v.z as f32))
            .can_sleep(false);
        let (handle, _) = world.insert(body, collider);
        handles.push(handle);
        masses.push(mass);
    }
    world.step();
    Ok(Debris {
        world,
        handles,
        masses,
        nodes: nodes.to_vec(),
        frozen: points,
        chunks: seeds,
        mass: group_mass,
        t,
    })
}

fn box_axes(
    points: &[Vec3],
) -> Result<(usize, usize, usize, (f64, f64, f64, f64, f64, f64)), String> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in points {
        let c = [p.x, p.y, p.z];
        for k in 0..3 {
            lo[k] = lo[k].min(c[k]);
            hi[k] = hi[k].max(c[k]);
        }
    }
    let ext = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
    if ext.iter().any(|e| !e.is_finite()) {
        return Err("the Voronoi group is not finite".into());
    }
    let thin = (0..3).min_by(|&a, &b| ext[a].total_cmp(&ext[b])).unwrap();
    let axes: Vec<usize> = (0..3).filter(|&k| k != thin).collect();
    let (u_axis, v_axis) = (axes[0], axes[1]);
    if ext[u_axis] < 1.0e-6 || ext[v_axis] < 1.0e-6 {
        return Err("the Voronoi group has no face area".into());
    }
    if ext[thin] < 1.0e-9 {
        return Err("the Voronoi group has no thickness".into());
    }
    Ok((
        thin,
        u_axis,
        v_axis,
        (
            lo[u_axis], hi[u_axis], lo[v_axis], hi[v_axis], lo[thin], hi[thin],
        ),
    ))
}

/// R2 sequence in the face rectangle, inset by 5% so every seed is inside the box.
fn seeds_in(n: u32, u0: f64, u1: f64, v0: f64, v1: f64) -> Vec<(f64, f64)> {
    const PLASTIC: f64 = 1.324717957244746;
    let a1 = 1.0 / PLASTIC;
    let a2 = 1.0 / (PLASTIC * PLASTIC);
    let du = u1 - u0;
    let dv = v1 - v0;
    (0..n)
        .map(|i| {
            let s = (0.5 + a1 * i as f64).rem_euclid(1.0);
            let t = (0.5 + a2 * i as f64).rem_euclid(1.0);
            let u = u0 + du * (0.05 + 0.9 * s);
            let v = v0 + dv * (0.05 + 0.9 * t);
            (u, v)
        })
        .collect()
}

fn voronoi_cells(
    sites: &[(f64, f64)],
    u0: f64,
    u1: f64,
    v0: f64,
    v1: f64,
) -> Result<Vec<Vec<(f64, f64)>>, String> {
    let pts: Vec<Point2<f64>> = sites.iter().map(|&(u, v)| Point2::new(u, v)).collect();
    let tri = DelaunayTriangulation::<Point2<f64>>::bulk_load(pts)
        .map_err(|e| format!("spade refused the Voronoi seeds: {e}"))?;
    let rect = vec![(u0, v0), (u1, v0), (u1, v1), (u0, v1)];
    let mut cells = Vec::new();
    for vertex in tri.vertices() {
        let p = vertex.position();
        let mut poly = rect.clone();
        for edge in vertex.out_edges() {
            let q = edge.to().position();
            poly = clip_half(&poly, p.x, p.y, q.x, q.y);
        }
        if poly.len() < 3 {
            return Err("a Voronoi cell clipped to nothing".into());
        }
        cells.push(poly);
    }
    if cells.len() != sites.len() {
        return Err(format!(
            "spade returned {} cells for {} seeds",
            cells.len(),
            sites.len()
        ));
    }
    Ok(cells)
}

fn clip_half(poly: &[(f64, f64)], ax: f64, ay: f64, bx: f64, by: f64) -> Vec<(f64, f64)> {
    if poly.is_empty() {
        return Vec::new();
    }
    let mx = 0.5 * (ax + bx);
    let my = 0.5 * (ay + by);
    let dx = bx - ax;
    let dy = by - ay;
    let side = |x: f64, y: f64| (x - mx) * dx + (y - my) * dy;
    let mut out = Vec::new();
    let n = poly.len();
    for i in 0..n {
        let (x1, y1) = poly[i];
        let (x2, y2) = poly[(i + 1) % n];
        let f1 = side(x1, y1);
        let f2 = side(x2, y2);
        let in1 = f1 <= 0.0;
        let in2 = f2 <= 0.0;
        if in1 && in2 {
            out.push((x2, y2));
        } else if in1 && !in2 {
            if let Some(p) = cross(x1, y1, x2, y2, f1, f2) {
                out.push(p);
            }
        } else if !in1 && in2 {
            if let Some(p) = cross(x1, y1, x2, y2, f1, f2) {
                out.push(p);
            }
            out.push((x2, y2));
        }
    }
    out
}

fn cross(x1: f64, y1: f64, x2: f64, y2: f64, f1: f64, f2: f64) -> Option<(f64, f64)> {
    let den = f1 - f2;
    if den == 0.0 {
        return None;
    }
    let t = f1 / den;
    Some((x1 + (x2 - x1) * t, y1 + (y2 - y1) * t))
}

fn polygon_area(poly: &[(f64, f64)]) -> f64 {
    let mut a = 0.0;
    let n = poly.len();
    for i in 0..n {
        let (x1, y1) = poly[i];
        let (x2, y2) = poly[(i + 1) % n];
        a += x1 * y2 - x2 * y1;
    }
    (a * 0.5).abs()
}

fn polygon_centroid(poly: &[(f64, f64)]) -> (f64, f64) {
    let mut a = 0.0;
    let mut cx = 0.0;
    let mut cy = 0.0;
    let n = poly.len();
    for i in 0..n {
        let (x1, y1) = poly[i];
        let (x2, y2) = poly[(i + 1) % n];
        let c = x1 * y2 - x2 * y1;
        a += c;
        cx += (x1 + x2) * c;
        cy += (y1 + y2) * c;
    }
    if a == 0.0 {
        let k = n as f64;
        let (sx, sy) = poly
            .iter()
            .fold((0.0, 0.0), |(sx, sy), &(x, y)| (sx + x, sy + y));
        (sx / k, sy / k)
    } else {
        (cx / (3.0 * a), cy / (3.0 * a))
    }
}

#[cfg(test)]
mod checkpoint_test {
    use super::*;
    use crate::format::parse;
    use crate::Config;

    fn wall() -> String {
        "bsn 4\n\
material m stiffness 100 damping 0 fail_force 20\n\
node 0 0 1 0 mass 1\n\
node 1 0.05 1 0 mass 1\n\
node 2 0 1.4 0 mass 1\n\
node 3 0.05 1.4 0 mass 1\n\
node 4 0 1 0.4 mass 1\n\
node 5 0.05 1 0.4 mass 1\n\
node 6 0 1.4 0.4 mass 1\n\
node 7 0.05 1.4 0.4 mass 1\n\
beam 0 1 m\n\
beam 0 2 m\n\
beam 0 4 m\n\
beam 1 3 m\n\
beam 1 5 m\n\
beam 2 3 m\n\
beam 2 6 m\n\
beam 3 7 m\n\
beam 4 5 m\n\
beam 4 6 m\n\
beam 5 7 m\n\
beam 6 7 m\n\
group wall 0 1 2 3 4 5 6 7\n\
voronoi wall seeds 4\n"
            .to_string()
    }

    fn stretched() -> Sim {
        let mut sim = Sim::from_body(
            Config {
                duration: 1.0,
                dt: 0.01,
                substeps: 1,
                gravity: 9.81,
                tilt: false,
                drop_height: 0.0,
                ..Config::default()
            },
            &parse(&wall()).unwrap(),
        )
        .unwrap();
        sim.pos[2].y = 1.8;
        sim
    }

    fn bits(v: Vec3) -> [u64; 3] {
        [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()]
    }

    fn same_chunks(a: &[DebrisChunk], b: &[DebrisChunk]) {
        assert_eq!(a.len(), b.len());
        for (c, d) in a.iter().zip(b) {
            assert_eq!(bits(c.position), bits(d.position));
            assert_eq!(bits(c.velocity), bits(d.velocity));
            assert_eq!(c.mass.to_bits(), d.mass.to_bits());
        }
    }

    #[test]
    fn a_restored_substep_matches_one_that_was_not_discarded() {
        let mut discarded = stretched();
        let mut once = stretched();
        let h = discarded.cfg.dt;
        let saved = discarded.dynamics_checkpoint();
        discarded.substep(1, h);
        assert_eq!(discarded.shatter(), Some((0.01, 4, 8.0)));
        assert_ne!(discarded.pos[2].y.to_bits(), 1.8f64.to_bits());
        discarded.restore_dynamics(&saved);
        assert!(discarded.shatter().is_none());
        assert_eq!(discarded.pos[2].y.to_bits(), 1.8f64.to_bits());
        assert_eq!(discarded.broken, once.broken);
        discarded.substep(1, h);
        once.substep(1, h);
        for i in 0..discarded.pos.len() {
            assert_eq!(bits(discarded.pos[i]), bits(once.pos[i]), "node {i}");
            assert_eq!(bits(discarded.vel[i]), bits(once.vel[i]), "node {i}");
        }
        assert_eq!(discarded.shatter(), once.shatter());
        assert_eq!(discarded.broken, once.broken);
        same_chunks(&discarded.debris_chunks(), &once.debris_chunks());

        let saved = discarded.dynamics_checkpoint();
        let before = discarded.debris_chunks();
        discarded.substep(1, h);
        discarded.restore_dynamics(&saved);
        same_chunks(&discarded.debris_chunks(), &before);
        discarded.substep(1, h);
        once.substep(1, h);
        same_chunks(&discarded.debris_chunks(), &once.debris_chunks());
        for i in 0..discarded.pos.len() {
            assert_eq!(bits(discarded.pos[i]), bits(once.pos[i]), "node {i}");
        }
    }
}

fn compose(thin: usize, thin_v: f64, u_axis: usize, u: f64, v_axis: usize, v: f64) -> Vec3 {
    let mut c = [0.0; 3];
    c[thin] = thin_v;
    c[u_axis] = u;
    c[v_axis] = v;
    Vec3::new(c[0], c[1], c[2])
}
