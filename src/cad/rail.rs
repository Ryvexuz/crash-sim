//! A front crash rail: a rectangular tube extruded from a constrained sketch.
//!
//! The section is the 60 mm × 50 mm × 1.8 mm rectangle, 300 mm long, used as the front-rail
//! column in IRJET V5I6 (June 2018, `IRJET-V5I6561`) and IRJET V9I8 (August 2022,
//! `IRJET-V9I872`), "rectangular front load beam". Those models also put a 5 mm fillet on
//! the corners. This solid is the sharp rectangle, so the area is the sharp-corner area.
//!
//! The steel is ArcelorMittal DP590/600, galvanized or galvanneal, ASTM longitudinal typical
//! properties from the September 2016 datasheet: yield 365 MPa, tensile 620 MPa. 1.8 mm is in
//! that product's thickness range. The datasheet does not list a modulus. Young's modulus is
//! 210 GPa, the value EN 1993-1-1 gives for steel. Density is [`super::STEEL_DENSITY`].
//!
//! The crash body is four axial longerons, one on each outer corner, splitting the section
//! area equally. Each has stiffness `E A / (4 L)` and yield strain `sigma_y / E`, so together
//! they have axial stiffness `E A / L` and, after yield, a constant force `sigma_y A` (the
//! squash load). A thin-walled tube's folding load is lower. The fold module computes that
//! load and a sheet-metal fold of this section. `crash_bsn` stays the squash model. The 60 mm
//! side is across the car (z) and the 50 mm side is up (y). The paper writes
//! `60*50*1.8` without saying which side is up.

use super::sketch::{Point2, Sketch};
use super::STEEL_DENSITY;
use truck_modeling::builder;
use truck_modeling::{Point3, Solid, Vector3, Wire};

/// DP590/600 typical yield, galvanized/galvanneal, ASTM longitudinal, Pa.
pub const DP590_YIELD_PA: f64 = 365.0e6;

/// Young's modulus of the rail steel, Pa.
pub const STEEL_YOUNG_PA: f64 = 210.0e9;

/// Damping ratio of the rail's axial mode. A few percent of critical, so the step limit
/// stays the stiffness limit.
pub const AXIAL_DAMPING_RATIO: f64 = 0.02;

const LONGERONS: f64 = 4.0;

/// Solved outer and inner loops, each corner in loop order starting at the origin corner.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TubeProfile {
    pub outer: [Point2; 4],
    pub inner: [Point2; 4],
}

/// Rectangular-tube rail. `outer_width` is z, `outer_height` is y, `length` is x.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CrashRail {
    pub outer_width: f64,
    pub outer_height: f64,
    pub wall: f64,
    pub length: f64,
    /// Metres between the ground and the bottom of the section.
    pub ground_clearance: f64,
}

impl CrashRail {
    /// The published 60 × 50 × 1.8 mm section, 300 mm long, held 50 mm off the ground.
    pub fn front_rail() -> Self {
        Self {
            outer_width: 0.060,
            outer_height: 0.050,
            wall: 0.0018,
            length: 0.300,
            ground_clearance: 0.050,
        }
    }

    pub fn area(&self) -> f64 {
        let (bi, hi) = self.inner_size();
        self.outer_width * self.outer_height - bi * hi
    }

    /// Second moment about the centroidal axis parallel to the width, m⁴.
    /// Bending about that axis brings the height's extreme fibres to yield.
    pub fn second_moment_about_width(&self) -> f64 {
        let (bi, hi) = self.inner_size();
        (self.outer_width * self.outer_height.powi(3) - bi * hi.powi(3)) / 12.0
    }

    /// Second moment about the centroidal axis parallel to the height, m⁴.
    pub fn second_moment_about_height(&self) -> f64 {
        let (bi, hi) = self.inner_size();
        (self.outer_height * self.outer_width.powi(3) - hi * bi.powi(3)) / 12.0
    }

    /// `E A / L`, the elastic axial stiffness of the whole section, N/m.
    pub fn axial_stiffness(&self) -> f64 {
        STEEL_YOUNG_PA * self.area() / self.length
    }

    /// `sigma_y / E`. Axial stress is `E` times strain, so the strain at yield does not
    /// depend on the area. The area enters [`Self::squash_force`].
    pub fn yield_strain(&self) -> f64 {
        DP590_YIELD_PA / STEEL_YOUNG_PA
    }

    /// `sigma_y A`, the axial force at which the whole section reaches yield, N.
    pub fn squash_force(&self) -> f64 {
        DP590_YIELD_PA * self.area()
    }

    /// Moment at first yield for bending about the width axis, N·m: `sigma_y I / (H/2)`.
    pub fn yield_moment_about_width(&self) -> f64 {
        DP590_YIELD_PA * self.second_moment_about_width() / (self.outer_height / 2.0)
    }

    /// Moment at first yield for bending about the height axis, N·m.
    pub fn yield_moment_about_height(&self) -> f64 {
        DP590_YIELD_PA * self.second_moment_about_height() / (self.outer_width / 2.0)
    }

    pub fn mass_kg(&self) -> f64 {
        self.area() * self.length * STEEL_DENSITY
    }

    /// Stiffness of one corner longeron, N/m. Four of them sum to [`Self::axial_stiffness`].
    pub fn longeron_stiffness(&self) -> f64 {
        self.axial_stiffness() / LONGERONS
    }

    /// Damping of one longeron, N·s/m. Four of them are `AXIAL_DAMPING_RATIO` of critical
    /// for the axial mode of the whole rail (reduced mass `M/4`, so `c_crit = sqrt(K M)`).
    pub fn longeron_damping(&self) -> f64 {
        let k = self.axial_stiffness();
        let m = self.mass_kg();
        AXIAL_DAMPING_RATIO * (k * m).sqrt() / LONGERONS
    }

    /// The section, solved from fix, horizontal, vertical, distance and wall-offset constraints.
    /// The guesses are a millimetre off the dimensions.
    pub fn profile(&self) -> Result<TubeProfile, String> {
        self.check()?;
        let w = self.outer_width;
        let h = self.outer_height;
        let t = self.wall;
        let mut s = Sketch::new();
        let o0 = s.point(Point2::new(0.001, -0.001));
        let o1 = s.point(Point2::new(w - 0.002, 0.001));
        let o2 = s.point(Point2::new(w + 0.001, h - 0.002));
        let o3 = s.point(Point2::new(-0.001, h + 0.001));
        s.fix(o0, Point2::new(0.0, 0.0))?;
        s.horizontal(o0, o1)?;
        s.vertical(o1, o2)?;
        s.horizontal(o2, o3)?;
        s.vertical(o3, o0)?;
        s.horizontal_distance(o0, o1, w)?;
        s.vertical_distance(o0, o3, h)?;

        let i0 = s.point(Point2::new(t + 0.001, t - 0.0005));
        let i1 = s.point(Point2::new(w - t - 0.001, t + 0.0005));
        let i2 = s.point(Point2::new(w - t + 0.0005, h - t - 0.001));
        let i3 = s.point(Point2::new(t - 0.0005, h - t + 0.001));
        s.horizontal(i0, i1)?;
        s.vertical(i1, i2)?;
        s.horizontal(i2, i3)?;
        s.vertical(i3, i0)?;
        s.parallel_distance(o0, o1, i0, i1, t)?;
        s.parallel_distance(o1, o2, i1, i2, t)?;
        s.parallel_distance(o2, o3, i2, i3, t)?;
        s.parallel_distance(o3, o0, i3, i0, t)?;

        let pts = s.solve()?;
        Ok(TubeProfile {
            outer: [pts[o0], pts[o1], pts[o2], pts[o3]],
            inner: [pts[i0], pts[i1], pts[i2], pts[i3]],
        })
    }

    /// The tube, extruded along +x by `length`. The section's origin corner is at
    /// `(0, ground_clearance, 0)`.
    pub fn solid(&self) -> Result<Solid, String> {
        let profile = self.profile()?;
        let to3 = |p: Point2| Point3::new(0.0, p.y + self.ground_clearance, p.x);
        let outer: Vec<Point3> = profile.outer.iter().copied().map(to3).collect();
        let inner: Vec<Point3> = profile.inner.iter().copied().map(to3).collect();
        let mut face = builder::try_attach_plane(&[polygon_wire(&outer)?])
            .map_err(|e| format!("the rail's outer loop did not make a face: {e}"))?;
        let mut hole = polygon_wire(&inner)?;
        hole.invert();
        face.add_boundary(hole);
        // The sketch loop's plane normal points along -x. Turn the face over so the
        // sweep along +x encloses a positive volume.
        face.invert();
        Ok(builder::tsweep(&face, Vector3::new(self.length, 0.0, 0.0)))
    }

    /// A `.bsn` of the four longerons, moving at `speed` m/s toward a wall `gap` metres
    /// ahead of the front face. Node mass is the steel mass of the tube, split over the
    /// 8 corners.
    pub fn crash_bsn(&self, speed: f64, gap: f64) -> Result<String, String> {
        self.check()?;
        if !speed.is_finite() || !gap.is_finite() || gap <= 0.0 {
            return Err("speed must be finite and the wall gap must be finite and > 0".into());
        }
        let profile = self.profile()?;
        let m = self.mass_kg() / 8.0;
        let k = self.longeron_stiffness();
        let c = self.longeron_damping();
        let yield_strain = self.yield_strain();
        let mut s =
            format!("bsn 1\nmaterial rail stiffness {k} damping {c} yield_strain {yield_strain}\n");
        let mut id = 0u32;
        for end in 0..2 {
            let x = end as f64 * self.length;
            for p in profile.outer {
                let y = p.y + self.ground_clearance;
                let z = p.x;
                s.push_str(&format!("node {id} {x} {y} {z} mass {m}\n"));
                id += 1;
            }
        }
        for i in 0..4 {
            s.push_str(&format!("beam {i} {} rail\n", i + 4));
        }
        s.push_str("group body 0 1 2 3 4 5 6 7\n");
        s.push_str(&format!("velocity body {speed} 0 0\n"));
        let wall = self.length + gap;
        s.push_str(&format!("plane {wall} 0 0 -1 0 0\n"));
        Ok(s)
    }

    fn inner_size(&self) -> (f64, f64) {
        (
            self.outer_width - 2.0 * self.wall,
            self.outer_height - 2.0 * self.wall,
        )
    }

    fn check(&self) -> Result<(), String> {
        let dims = [
            self.outer_width,
            self.outer_height,
            self.wall,
            self.length,
            self.ground_clearance,
        ];
        if dims.iter().any(|v| !v.is_finite()) || self.ground_clearance < 0.0 {
            return Err("rail dimensions must be finite, and ground clearance >= 0".into());
        }
        if self.outer_width <= 0.0
            || self.outer_height <= 0.0
            || self.wall <= 0.0
            || self.length <= 0.0
        {
            return Err("rail width, height, wall and length must be > 0".into());
        }
        if self.wall * 2.0 >= self.outer_width || self.wall * 2.0 >= self.outer_height {
            return Err("the wall is too thick for this section: the hole would close".into());
        }
        Ok(())
    }
}

fn polygon_wire(pts: &[Point3]) -> Result<Wire, String> {
    if pts.len() < 3 {
        return Err("a profile loop needs at least 3 points".into());
    }
    let verts: Vec<_> = pts.iter().copied().map(builder::vertex).collect();
    let n = verts.len();
    let edges: Vec<_> = (0..n)
        .map(|i| builder::line(&verts[i], &verts[(i + 1) % n]))
        .collect();
    Ok(edges.into())
}
