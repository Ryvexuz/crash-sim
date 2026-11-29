//! Deformable node-beam step on top of Rapier (Apache-2.0).
//!
//! Rapier owns the soft body: each node is a particle, each beam is a structural edge, and
//! contact with the ground and the walls is a Parry query with Coulomb friction. Plastic flow
//! of an edge's rest length is Rapier's (`SoftBodyMaterial::edge_plastic_yield`), not a second
//! copy of that rule. The legacy symplectic Euler solver remains the default, so the cube CSV
//! stays byte-identical.
//!
//! Rapier's edge yield is one number for the whole body. A beam whose own yield strain is
//! higher is given a higher natural frequency, by `sqrt(yield / yield_min)`, so the force at
//! which it starts to flow stays `k * yield * length` rather than `k * yield_min * length`.

use crate::solver::{Solver, State};
use crate::vec3::Vec3;
use crate::{Beam, Plane};
use rapier3d::prelude::*;

/// Coulomb coefficient for node contact with a rigid plane. Dry steel on concrete is about 0.5.
const FRICTION: f32 = 0.5;
/// Barrier contact does not bounce. The structure's elastic unloading is the rebound.
const RESTITUTION: f32 = 0.0;
/// Collision skin, metres. Zero keeps a node centre on the mathematical plane, which is
/// how the pulse report decides that the car has touched the wall.
const SKIN: f32 = 0.0;

#[derive(Clone, Copy)]
struct BeamMat {
    yield_strain: Option<f64>,
    damping: f64,
}

/// One Rapier world per body, stepped once per substep.
pub struct RapierSoftSolver {
    world: Option<PhysicsWorld>,
    body: Option<SoftBodyHandle>,
    planes: Vec<Plane>,
    mats: Vec<BeamMat>,
    rests: Vec<f64>,
    nodes: usize,
    beams: usize,
}

impl Default for RapierSoftSolver {
    fn default() -> Self {
        Self {
            world: None,
            body: None,
            planes: Vec::new(),
            mats: Vec::new(),
            rests: Vec::new(),
            nodes: usize::MAX,
            beams: usize::MAX,
        }
    }
}

impl RapierSoftSolver {
    fn build(&mut self, pos: &[Vec3], vel: &[Vec3], beams: &[Beam], mass: &[f64]) {
        let mut world = PhysicsWorld::new();
        world.integration_parameters.friction_model = FrictionModel::Coulomb;
        world.integration_parameters.num_solver_iterations = 8;
        for pl in &self.planes {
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
                .friction(FRICTION)
                .restitution(RESTITUTION);
            world.insert(RigidBodyBuilder::fixed(), collider);
        }

        let positions: Vec<Vector> = pos
            .iter()
            .map(|p| Vector::new(p.x as f32, p.y as f32, p.z as f32))
            .collect();
        let masses: Vec<f32> = mass.iter().map(|m| (*m as f32).max(1.0e-6)).collect();
        let edges: Vec<[u32; 2]> = beams.iter().map(|b| [b.a as u32, b.b as u32]).collect();
        let y_min = self
            .mats
            .iter()
            .filter_map(|m| m.yield_strain)
            .filter(|y| *y > 0.0)
            .fold(f64::MAX, f64::min);
        let y_min = if y_min.is_finite() { y_min } else { 0.0 };

        let mut softness = Vec::with_capacity(beams.len());
        for (i, bm) in beams.iter().enumerate() {
            let ma = mass.get(bm.a).copied().unwrap_or(1.0).max(1.0e-6);
            let mb = mass.get(bm.b).copied().unwrap_or(1.0).max(1.0e-6);
            let reduced = 1.0 / (1.0 / ma + 1.0 / mb);
            let k = bm.stiffness.max(1.0);
            let mut hz = (k / reduced).sqrt() / (2.0 * std::f64::consts::PI);
            if y_min > 0.0 {
                // Keep this beam's plateau force k * yield * L when every edge shares y_min.
                let want = self
                    .mats
                    .get(i)
                    .and_then(|m| m.yield_strain)
                    .unwrap_or(y_min);
                hz *= (want / y_min).sqrt();
            }
            if !hz.is_finite() || hz <= 0.0 {
                hz = 30.0;
            }
            let c = self
                .mats
                .get(i)
                .map(|m| m.damping)
                .unwrap_or(bm.damping)
                .max(0.0);
            let critical = 2.0 * (k * reduced).sqrt();
            let zeta = if critical > 0.0 {
                (c / critical).clamp(0.0, 1.5)
            } else {
                0.05
            };
            softness.push((i as u32, SpringCoefficients::new(hz as f32, zeta as f32)));
        }

        let mut builder = SoftBodyBuilder::new(positions)
            .masses(masses)
            .edges(edges.clone())
            .wire(edges)
            .particle_radius(SKIN)
            .surface_collider(
                ColliderBuilder::ball(SKIN)
                    .friction(FRICTION)
                    .restitution(RESTITUTION),
            )
            .can_sleep(false);
        builder.edge_softness = softness;
        builder.material.edge_plastic_yield = y_min as f32;
        // The whole excess over yield flows in one substep: (creep * dt).min(1) == 1.
        builder.material.edge_plastic_creep = f32::MAX;
        builder.material.edge_plastic_max = 0.95;
        builder.material.edge_plastic_flow = SoftEdgePlasticFlow::Both;

        let handle = world.insert_soft_body(builder);
        {
            let body = &mut world.soft_bodies[handle];
            for (i, v) in vel.iter().enumerate() {
                body.set_particle_velocity(i, Vector::new(v.x as f32, v.y as f32, v.z as f32));
            }
        }
        self.world = Some(world);
        self.body = Some(handle);
        self.nodes = pos.len();
        self.beams = beams.len();
    }

    fn push_state(body: &mut SoftBody, pos: &[Vec3], vel: &[Vec3]) {
        for i in 0..pos.len() {
            let p = Vector::new(pos[i].x as f32, pos[i].y as f32, pos[i].z as f32);
            let v = Vector::new(vel[i].x as f32, vel[i].y as f32, vel[i].z as f32);
            if body.particle_position(i) != p {
                body.set_particle_position(i, p);
            }
            if body.particle_velocity(i) != v {
                body.set_particle_velocity(i, v);
            }
        }
    }
}

impl Solver for RapierSoftSolver {
    /// The edge constraints are implicit in Rapier's solver, so a stiff beam does not
    /// force the explicit Gershgorin step limit.
    fn explicit_beams(&self) -> bool {
        false
    }

    fn handles_contact(&self) -> bool {
        true
    }

    fn handles_plasticity(&self) -> bool {
        true
    }

    /// Rapier keeps each edge rest length. `Sim::apply_unload` would change `Beam::rest` and
    /// the next step's copy from Rapier would put the old length back.
    fn handles_unload(&self) -> bool {
        false
    }

    fn bind_materials(
        &mut self,
        beams: &[Beam],
        yield_strain: &[Option<f64>],
        _break_strain: &[Option<f64>],
        _rest0: &[f64],
    ) {
        self.mats = (0..beams.len())
            .map(|i| BeamMat {
                yield_strain: yield_strain.get(i).copied().flatten(),
                damping: beams[i].damping,
            })
            .collect();
    }

    fn prepare(&mut self, planes: &[Plane]) {
        if self.planes.len() != planes.len() || self.planes.iter().zip(planes).any(|(a, b)| a != b)
        {
            self.planes.clear();
            self.planes.extend_from_slice(planes);
            // A new wall has to be built into the world. Drop it and rebuild on the next step.
            self.world = None;
            self.body = None;
            self.nodes = usize::MAX;
            self.beams = usize::MAX;
        }
    }

    fn rest_updates(&self) -> Option<&[f64]> {
        Some(&self.rests)
    }

    fn step(&mut self, state: State<'_>, h: f64) {
        let State {
            pos,
            vel,
            beams,
            mass,
            gravity,
        } = state;
        if pos
            .iter()
            .any(|p| !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()))
            || vel
                .iter()
                .any(|v| !(v.x.is_finite() && v.y.is_finite() && v.z.is_finite()))
        {
            return;
        }
        if self.world.is_none() || self.nodes != pos.len() || self.beams != beams.len() {
            self.build(pos, vel, beams, mass);
        }
        let world = self.world.as_mut().expect("soft body was just built");
        let handle = self.body.expect("soft body handle");
        world.gravity = Vector::new(0.0, -(gravity as f32), 0.0);
        world.integration_parameters.dt = h as f32;
        Self::push_state(&mut world.soft_bodies[handle], pos, vel);
        world.step();
        let body = &world.soft_bodies[handle];
        for i in 0..pos.len() {
            let p = body.particle_position(i);
            let v = body.particle_velocity(i);
            pos[i] = Vec3::new(p.x as f64, p.y as f64, p.z as f64);
            vel[i] = Vec3::new(v.x as f64, v.y as f64, v.z as f64);
        }
        self.rests.clear();
        // Structural edges were inserted in beam order, ahead of any bend edges.
        for e in body.edges().iter().take(beams.len()) {
            self.rests.push(e.rest_length as f64);
        }
    }
}
