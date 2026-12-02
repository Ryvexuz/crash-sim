//! Interior 3D Voronoi cells, clipped to the convex hull of a group's nodes.
//!
//! Seeds are the R3 sequence. Each cell is the hull cut by the perpendicular
//! bisectors of the other seeds. The clip is half-space intersection in this
//! file: no Voronoi crate is linked. `meshless_voronoi`'s `rug` and `malachite`
//! backends are LGPL, and `voronoid` is not used.

use crate::vec3::Vec3;
use std::collections::BTreeSet;

const MAX_SEEDS: u32 = 16;
/// Root of x^4 = x + 1, the R3 constant (Martin Roberts).
const R3: f64 = 1.2207440846057596;

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Cell {
    pub vertices: Vec<Vec3>,
    pub center: Vec3,
    pub volume: f64,
    /// Density 1, about `center`, world axes: Ixx, Iyy, Izz, Ixy, Ixz, Iyz.
    pub inertia: [f64; 6],
}

enum SolidError {
    NonFinite,
    Degenerate,
    EmptyCell,
}

struct Solid {
    verts: Vec<Vec3>,
    faces: Vec<[usize; 3]>,
    scale: f64,
    center: Vec3,
    volume: f64,
    inertia: [f64; 6],
}

pub(crate) fn partition(points: &[Vec3], seeds: u32) -> Result<Vec<Cell>, String> {
    if !(1..=MAX_SEEDS).contains(&seeds) {
        return Err(format!(
            "voronoi seeds {seeds} must be from 1 to {MAX_SEEDS}"
        ));
    }
    let hull = build_hull(points)?;
    let sites = place_seeds(&hull, seeds)?;
    cells_of(&hull, &sites)
}

#[cfg(test)]
pub(crate) fn partition_seeds(points: &[Vec3], seeds: &[Vec3]) -> Result<Vec<Cell>, String> {
    if seeds.is_empty() || seeds.len() > MAX_SEEDS as usize {
        return Err("a Voronoi cell clipped to nothing".into());
    }
    let hull = build_hull(points)?;
    if seeds.iter().any(|p| !finite(*p)) {
        return Err("the Voronoi group is not finite".into());
    }
    reject_duplicates(seeds, hull.scale)?;
    cells_of(&hull, seeds)
}

fn build_hull(points: &[Vec3]) -> Result<Solid, String> {
    match convex_hull(points, None) {
        Ok(solid) => Ok(solid),
        Err(SolidError::NonFinite) => Err("the Voronoi group is not finite".into()),
        Err(SolidError::Degenerate) => Err("the Voronoi group has no volume".into()),
        Err(SolidError::EmptyCell) => Err("a Voronoi cell clipped to nothing".into()),
    }
}

fn cells_of(hull: &Solid, seeds: &[Vec3]) -> Result<Vec<Cell>, String> {
    let mut cells = Vec::with_capacity(seeds.len());
    for (i, seed) in seeds.iter().enumerate() {
        let mut solid = hull.clone_geom();
        for (j, other) in seeds.iter().enumerate() {
            if i == j {
                continue;
            }
            let Some(n) = (*other - *seed).normalized() else {
                return Err("duplicate Voronoi seeds".into());
            };
            let offset = n.dot((*seed + *other) * 0.5);
            solid = match clip_halfspace(&solid, n, offset) {
                Ok(next) => next,
                Err(SolidError::EmptyCell) | Err(SolidError::Degenerate) => {
                    return Err("a Voronoi cell clipped to nothing".into());
                }
                Err(SolidError::NonFinite) => {
                    return Err("the Voronoi group is not finite".into());
                }
            };
        }
        if !(solid.volume.is_finite() && solid.volume > 1e-8 * hull.volume) {
            return Err("a Voronoi cell clipped to nothing".into());
        }
        cells.push(solid.into_cell());
    }
    if cells.len() != seeds.len() {
        return Err(format!(
            "Voronoi built {} cells for {} seeds",
            cells.len(),
            seeds.len()
        ));
    }
    Ok(cells)
}

fn place_seeds(hull: &Solid, n: u32) -> Result<Vec<Vec3>, String> {
    let a1 = 1.0 / R3;
    let a2 = 1.0 / (R3 * R3);
    let a3 = 1.0 / (R3 * R3 * R3);
    let (lo, hi) = aabb(&hull.verts);
    let mut seeds = Vec::with_capacity(n as usize);
    for i in 0..n {
        let s = (0.5 + a1 * f64::from(i)).rem_euclid(1.0);
        let t = (0.5 + a2 * f64::from(i)).rem_euclid(1.0);
        let u = (0.5 + a3 * f64::from(i)).rem_euclid(1.0);
        let p = Vec3::new(
            lo.x + (hi.x - lo.x) * (0.05 + 0.9 * s),
            lo.y + (hi.y - lo.y) * (0.05 + 0.9 * t),
            lo.z + (hi.z - lo.z) * (0.05 + 0.9 * u),
        );
        let p = if hull.contains(p) {
            p
        } else {
            pull_inside(hull, p)
        };
        if !finite(p) {
            return Err("the Voronoi group is not finite".into());
        }
        seeds.push(p);
    }
    reject_duplicates(&seeds, hull.scale)?;
    Ok(seeds)
}

fn reject_duplicates(seeds: &[Vec3], scale: f64) -> Result<(), String> {
    let tol = 1e-8 * scale;
    for i in 0..seeds.len() {
        for j in 0..i {
            if (seeds[i] - seeds[j]).length() <= tol {
                return Err("duplicate Voronoi seeds".into());
            }
        }
    }
    Ok(())
}

fn pull_inside(hull: &Solid, outside: Vec3) -> Vec3 {
    let mut lo = 0.0;
    let mut hi = 1.0;
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        let q = hull.center + (outside - hull.center) * mid;
        if hull.contains(q) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    hull.center + (outside - hull.center) * (lo * 0.95)
}

fn convex_hull(input: &[Vec3], scale_hint: Option<f64>) -> Result<Solid, SolidError> {
    if input.iter().any(|p| !finite(*p)) {
        return Err(SolidError::NonFinite);
    }
    let hinted = scale_hint.unwrap_or_else(|| extent(input));
    if !(hinted.is_finite() && hinted > 0.0) {
        return Err(SolidError::Degenerate);
    }
    let mut pts = input.to_vec();
    dedup(&mut pts, 1e-12 * hinted);
    if pts.len() < 4 {
        return Err(SolidError::Degenerate);
    }
    let scale = extent(&pts);
    if !(scale.is_finite() && scale > 0.0) {
        return Err(SolidError::Degenerate);
    }
    let tet = initial_tet(&pts, scale)?;
    let interior = (pts[tet[0]] + pts[tet[1]] + pts[tet[2]] + pts[tet[3]]) * 0.25;
    let mut faces = vec![
        orient(tet[0], tet[1], tet[2], interior, &pts, scale)?,
        orient(tet[0], tet[2], tet[3], interior, &pts, scale)?,
        orient(tet[0], tet[3], tet[1], interior, &pts, scale)?,
        orient(tet[1], tet[3], tet[2], interior, &pts, scale)?,
    ];
    let mut alive = vec![true; 4];
    for i in 0..pts.len() {
        if tet.contains(&i) {
            continue;
        }
        add_point(i, &pts, &mut faces, &mut alive, interior, scale)?;
    }
    let faces: Vec<[usize; 3]> = faces
        .into_iter()
        .zip(alive)
        .filter_map(|(f, live)| live.then_some(f))
        .collect();
    if !closed(&faces) {
        return Err(SolidError::Degenerate);
    }
    let mut solid = Solid {
        verts: pts,
        faces,
        scale,
        center: Vec3::ZERO,
        volume: 0.0,
        inertia: [0.0; 6],
    };
    solid.fill_properties()?;
    if solid.volume < 0.0 {
        for face in &mut solid.faces {
            face.swap(1, 2);
        }
        solid.fill_properties()?;
    }
    if !(solid.volume.is_finite() && solid.volume > 1e-12 * scale * scale * scale) {
        return Err(SolidError::Degenerate);
    }
    Ok(solid)
}

fn clip_halfspace(solid: &Solid, n: Vec3, offset: f64) -> Result<Solid, SolidError> {
    let eps = 1e-9 * solid.scale;
    let mut side = Vec::with_capacity(solid.verts.len());
    for v in &solid.verts {
        let d = n.dot(*v) - offset;
        if !d.is_finite() {
            return Err(SolidError::NonFinite);
        }
        side.push(d);
    }
    let mut kept = Vec::new();
    for (i, v) in solid.verts.iter().enumerate() {
        if side[i] <= eps {
            kept.push(*v);
        }
    }
    let mut edges = BTreeSet::new();
    for face in &solid.faces {
        for k in 0..3 {
            let a = face[k];
            let b = face[(k + 1) % 3];
            let key = if a < b { (a, b) } else { (b, a) };
            edges.insert(key);
        }
    }
    for (a, b) in edges {
        let (da, db) = (side[a], side[b]);
        let crosses = (da > eps && db < -eps) || (db > eps && da < -eps);
        if !crosses {
            continue;
        }
        let denom = da - db;
        if !denom.is_finite() || denom == 0.0 {
            return Err(SolidError::NonFinite);
        }
        let t = (da / denom).clamp(0.0, 1.0);
        let p = solid.verts[a] + (solid.verts[b] - solid.verts[a]) * t;
        if !finite(p) {
            return Err(SolidError::NonFinite);
        }
        kept.push(p);
    }
    if kept.len() < 4 {
        return Err(SolidError::EmptyCell);
    }
    convex_hull(&kept, Some(solid.scale)).map_err(|err| match err {
        SolidError::Degenerate => SolidError::EmptyCell,
        other => other,
    })
}

fn initial_tet(pts: &[Vec3], scale: f64) -> Result<[usize; 4], SolidError> {
    let mut i1 = 1usize;
    let mut best = 0.0;
    for i in 1..pts.len() {
        let d = (pts[i] - pts[0]).length();
        if d > best {
            best = d;
            i1 = i;
        }
    }
    if best <= 1e-12 * scale {
        return Err(SolidError::Degenerate);
    }
    let axis = pts[i1] - pts[0];
    let mut i2 = 0usize;
    let mut best_area = 0.0;
    for i in 0..pts.len() {
        if i == 0 || i == i1 {
            continue;
        }
        let area = axis.cross(pts[i] - pts[0]).length();
        if area > best_area {
            best_area = area;
            i2 = i;
        }
    }
    if best_area <= 1e-12 * scale * scale {
        return Err(SolidError::Degenerate);
    }
    let nrm = axis.cross(pts[i2] - pts[0]);
    let mut i3 = 0usize;
    let mut best_vol = 0.0;
    for i in 0..pts.len() {
        if i == 0 || i == i1 || i == i2 {
            continue;
        }
        let vol = nrm.dot(pts[i] - pts[0]).abs();
        if vol > best_vol {
            best_vol = vol;
            i3 = i;
        }
    }
    if best_vol <= 1e-12 * scale * scale * scale {
        return Err(SolidError::Degenerate);
    }
    Ok([0, i1, i2, i3])
}

fn orient(
    i: usize,
    j: usize,
    k: usize,
    interior: Vec3,
    pts: &[Vec3],
    scale: f64,
) -> Result<[usize; 3], SolidError> {
    let a = pts[i];
    let b = pts[j];
    let c = pts[k];
    let n = (b - a).cross(c - a);
    if n.length() <= 1e-18 * scale * scale {
        return Err(SolidError::Degenerate);
    }
    if n.dot(interior - a) > 0.0 {
        Ok([i, k, j])
    } else {
        Ok([i, j, k])
    }
}

fn add_point(
    index: usize,
    pts: &[Vec3],
    faces: &mut Vec<[usize; 3]>,
    alive: &mut Vec<bool>,
    interior: Vec3,
    scale: f64,
) -> Result<(), SolidError> {
    let p = pts[index];
    let eps = 1e-12 * scale * scale * scale;
    let mut visible = Vec::new();
    for (fi, face) in faces.iter().enumerate() {
        if !alive[fi] {
            continue;
        }
        let a = pts[face[0]];
        let b = pts[face[1]];
        let c = pts[face[2]];
        let vol = (b - a).cross(c - a).dot(p - a);
        if !vol.is_finite() {
            return Err(SolidError::NonFinite);
        }
        if vol > eps {
            visible.push(fi);
        }
    }
    if visible.is_empty() {
        return Ok(());
    }
    let mut directed = BTreeSet::new();
    for &fi in &visible {
        let f = faces[fi];
        directed.insert((f[0], f[1]));
        directed.insert((f[1], f[2]));
        directed.insert((f[2], f[0]));
    }
    let horizon: Vec<(usize, usize)> = directed
        .iter()
        .copied()
        .filter(|&(a, b)| !directed.contains(&(b, a)))
        .collect();
    if horizon.len() < 3 {
        return Err(SolidError::Degenerate);
    }
    for &fi in &visible {
        alive[fi] = false;
    }
    for (a, b) in horizon {
        let tri = orient(a, b, index, interior, pts, scale)?;
        faces.push(tri);
        alive.push(true);
    }
    Ok(())
}

fn closed(faces: &[[usize; 3]]) -> bool {
    let mut edges = BTreeSet::new();
    let mut count = 0u32;
    for face in faces {
        for k in 0..3 {
            let a = face[k];
            let b = face[(k + 1) % 3];
            let key = if a < b { (a, b) } else { (b, a) };
            if !edges.insert(key) {
                count += 1;
            }
        }
    }
    // Each undirected edge is inserted once and found again once.
    count == edges.len() as u32 && !faces.is_empty()
}

impl Solid {
    fn clone_geom(&self) -> Solid {
        Solid {
            verts: self.verts.clone(),
            faces: self.faces.clone(),
            scale: self.scale,
            center: self.center,
            volume: self.volume,
            inertia: self.inertia,
        }
    }

    fn contains(&self, p: Vec3) -> bool {
        let eps = 1e-9 * self.scale * self.scale * self.scale;
        for face in &self.faces {
            let a = self.verts[face[0]];
            let b = self.verts[face[1]];
            let c = self.verts[face[2]];
            let vol = (b - a).cross(c - a).dot(p - a);
            if !vol.is_finite() || vol > eps {
                return false;
            }
        }
        true
    }

    fn fill_properties(&mut self) -> Result<(), SolidError> {
        let mut vol6 = 0.0;
        let mut mx = 0.0;
        let mut my = 0.0;
        let mut mz = 0.0;
        let mut x2 = 0.0;
        let mut y2 = 0.0;
        let mut z2 = 0.0;
        let mut xy = 0.0;
        let mut xz = 0.0;
        let mut yz = 0.0;
        for face in &self.faces {
            let a = self.verts[face[0]];
            let b = self.verts[face[1]];
            let c = self.verts[face[2]];
            let det = a.dot(b.cross(c));
            if !det.is_finite() {
                return Err(SolidError::NonFinite);
            }
            vol6 += det;
            mx += det * (a.x + b.x + c.x);
            my += det * (a.y + b.y + c.y);
            mz += det * (a.z + b.z + c.z);
            x2 += det * quad(a.x, b.x, c.x);
            y2 += det * quad(a.y, b.y, c.y);
            z2 += det * quad(a.z, b.z, c.z);
            xy += det * pair(a.x, a.y, b.x, b.y, c.x, c.y);
            xz += det * pair(a.x, a.z, b.x, b.z, c.x, c.z);
            yz += det * pair(a.y, a.z, b.y, b.z, c.y, c.z);
        }
        if !vol6.is_finite() || vol6 == 0.0 {
            return Err(SolidError::Degenerate);
        }
        let volume = vol6 / 6.0;
        let center = Vec3::new(mx, my, mz) * (1.0 / (4.0 * vol6));
        if !finite(center) || !volume.is_finite() {
            return Err(SolidError::NonFinite);
        }
        let int_x2 = x2 / 60.0;
        let int_y2 = y2 / 60.0;
        let int_z2 = z2 / 60.0;
        let int_xy = xy / 120.0;
        let int_xz = xz / 120.0;
        let int_yz = yz / 120.0;
        let m = volume;
        let ixx = int_y2 + int_z2 - m * (center.y * center.y + center.z * center.z);
        let iyy = int_x2 + int_z2 - m * (center.x * center.x + center.z * center.z);
        let izz = int_x2 + int_y2 - m * (center.x * center.x + center.y * center.y);
        let ixy = -int_xy + m * center.x * center.y;
        let ixz = -int_xz + m * center.x * center.z;
        let iyz = -int_yz + m * center.y * center.z;
        let inertia = [ixx, iyy, izz, ixy, ixz, iyz];
        if inertia.iter().any(|v| !v.is_finite()) {
            return Err(SolidError::NonFinite);
        }
        self.center = center;
        self.volume = volume;
        self.inertia = inertia;
        Ok(())
    }

    fn into_cell(self) -> Cell {
        let mut index: Vec<usize> = self.faces.iter().flat_map(|f| f.iter().copied()).collect();
        index.sort_unstable();
        index.dedup();
        let mut vertices: Vec<Vec3> = index.into_iter().map(|i| self.verts[i]).collect();
        vertices.sort_by(|a, b| {
            a.x.total_cmp(&b.x)
                .then(a.y.total_cmp(&b.y))
                .then(a.z.total_cmp(&b.z))
        });
        Cell {
            vertices,
            center: self.center,
            volume: self.volume,
            inertia: self.inertia,
        }
    }
}

fn quad(a: f64, b: f64, c: f64) -> f64 {
    a * a + b * b + c * c + a * b + a * c + b * c
}

fn pair(ax: f64, ay: f64, bx: f64, by: f64, cx: f64, cy: f64) -> f64 {
    2.0 * ax * ay
        + 2.0 * bx * by
        + 2.0 * cx * cy
        + ax * by
        + ay * bx
        + ax * cy
        + ay * cx
        + bx * cy
        + by * cx
}

fn finite(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

fn extent(pts: &[Vec3]) -> f64 {
    if pts.is_empty() {
        return 0.0;
    }
    let mut lo = pts[0];
    let mut hi = pts[0];
    for p in pts {
        lo.x = lo.x.min(p.x);
        lo.y = lo.y.min(p.y);
        lo.z = lo.z.min(p.z);
        hi.x = hi.x.max(p.x);
        hi.y = hi.y.max(p.y);
        hi.z = hi.z.max(p.z);
    }
    let d = hi - lo;
    d.x.abs().max(d.y.abs()).max(d.z.abs())
}

fn aabb(pts: &[Vec3]) -> (Vec3, Vec3) {
    let mut lo = pts[0];
    let mut hi = pts[0];
    for p in pts.iter().skip(1) {
        lo.x = lo.x.min(p.x);
        lo.y = lo.y.min(p.y);
        lo.z = lo.z.min(p.z);
        hi.x = hi.x.max(p.x);
        hi.y = hi.y.max(p.y);
        hi.z = hi.z.max(p.z);
    }
    (lo, hi)
}

fn dedup(pts: &mut Vec<Vec3>, tol: f64) {
    pts.sort_by(|a, b| {
        a.x.total_cmp(&b.x)
            .then(a.y.total_cmp(&b.y))
            .then(a.z.total_cmp(&b.z))
    });
    let mut kept: Vec<Vec3> = Vec::with_capacity(pts.len());
    for p in pts.iter().copied() {
        if kept.iter().all(|q| (*q - p).length() > tol) {
            kept.push(p);
        }
    }
    *pts = kept;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn corners(lo: Vec3, hi: Vec3) -> Vec<Vec3> {
        let mut pts = Vec::new();
        for x in [lo.x, hi.x] {
            for y in [lo.y, hi.y] {
                for z in [lo.z, hi.z] {
                    pts.push(Vec3::new(x, y, z));
                }
            }
        }
        pts
    }

    fn rel(err: f64, scale: f64) -> f64 {
        err.abs() / scale.abs().max(1e-30)
    }

    #[test]
    fn a_box_has_the_analytic_volume_centre_and_inertia() {
        let lo = Vec3::new(-1.0, 2.0, -3.0);
        let hi = Vec3::new(1.0, 5.0, 1.0);
        let pts = corners(lo, hi);
        let cell = partition(&pts, 1).unwrap().remove(0);
        let sx = hi.x - lo.x;
        let sy = hi.y - lo.y;
        let sz = hi.z - lo.z;
        let volume = sx * sy * sz;
        assert!(
            rel(cell.volume - volume, volume) < 1e-12,
            "vol {}",
            cell.volume
        );
        let centre = (lo + hi) * 0.5;
        assert!(
            (cell.center - centre).length() < 1e-12,
            "com {:?}",
            cell.center
        );
        let mass = volume;
        let expect = [
            mass / 12.0 * (sy * sy + sz * sz),
            mass / 12.0 * (sx * sx + sz * sz),
            mass / 12.0 * (sx * sx + sy * sy),
        ];
        for k in 0..3 {
            assert!(
                rel(cell.inertia[k] - expect[k], expect[k]) < 1e-9,
                "I{k} {} vs {}",
                cell.inertia[k],
                expect[k]
            );
        }
        for k in 3..6 {
            assert!(
                cell.inertia[k].abs() < 1e-9,
                "product {k} {}",
                cell.inertia[k]
            );
        }
    }

    #[test]
    fn a_tetrahedron_matches_the_hand_integral() {
        let pts = vec![
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ];
        let cell = partition_seeds(&pts, &[Vec3::new(0.25, 0.25, 0.25)]).unwrap();
        assert_eq!(cell.len(), 1);
        let cell = &cell[0];
        assert!(
            rel(cell.volume - 1.0 / 6.0, 1.0 / 6.0) < 1e-12,
            "{}",
            cell.volume
        );
        assert!((cell.center - Vec3::new(0.25, 0.25, 0.25)).length() < 1e-12);
        assert!(
            rel(cell.inertia[0] - 1.0 / 80.0, 1.0 / 80.0) < 1e-9,
            "Ixx {}",
            cell.inertia[0]
        );
        assert!(
            rel(cell.inertia[1] - 1.0 / 80.0, 1.0 / 80.0) < 1e-9,
            "Iyy {}",
            cell.inertia[1]
        );
        assert!(
            rel(cell.inertia[2] - 1.0 / 80.0, 1.0 / 80.0) < 1e-9,
            "Izz {}",
            cell.inertia[2]
        );
        assert!(
            rel(cell.inertia[3] - 1.0 / 480.0, 1.0 / 480.0) < 1e-8,
            "Ixy {}",
            cell.inertia[3]
        );
        assert!(
            rel(cell.inertia[4] - 1.0 / 480.0, 1.0 / 480.0) < 1e-8,
            "Ixz {}",
            cell.inertia[4]
        );
        assert!(
            rel(cell.inertia[5] - 1.0 / 480.0, 1.0 / 480.0) < 1e-8,
            "Iyz {}",
            cell.inertia[5]
        );
    }

    fn shifted_sum(cells: &[Cell], origin: Vec3) -> [f64; 6] {
        let mut acc = [0.0; 6];
        for cell in cells {
            let d = cell.center - origin;
            let m = cell.volume;
            acc[0] += cell.inertia[0] + m * (d.y * d.y + d.z * d.z);
            acc[1] += cell.inertia[1] + m * (d.x * d.x + d.z * d.z);
            acc[2] += cell.inertia[2] + m * (d.x * d.x + d.y * d.y);
            acc[3] += cell.inertia[3] - m * d.x * d.y;
            acc[4] += cell.inertia[4] - m * d.x * d.z;
            acc[5] += cell.inertia[5] - m * d.y * d.z;
        }
        acc
    }

    #[test]
    fn cells_sum_to_the_box_volume_centre_and_inertia() {
        let pts = corners(Vec3::new(0.0, 0.0, 0.0), Vec3::new(2.0, 3.0, 4.0));
        let whole = partition(&pts, 1).unwrap().remove(0);
        for n in [3u32, 4, 8, 16] {
            let cells = partition(&pts, n).unwrap();
            assert_eq!(cells.len(), n as usize);
            let vol: f64 = cells.iter().map(|c| c.volume).sum();
            assert!(
                rel(vol - whole.volume, whole.volume) < 1e-6,
                "n={n} vol {vol} vs {}",
                whole.volume
            );
            let mut com = Vec3::ZERO;
            for cell in &cells {
                com += cell.center * cell.volume;
            }
            com = com * (1.0 / vol);
            assert!(
                (com - whole.center).length() < 1e-6,
                "n={n} com {:?} vs {:?}",
                com,
                whole.center
            );
            let sum = shifted_sum(&cells, whole.center);
            for k in 0..6 {
                let scale = whole.inertia[k].abs().max(whole.volume);
                assert!(
                    rel(sum[k] - whole.inertia[k], scale) < 1e-5,
                    "n={n} I{k} {} vs {}",
                    sum[k],
                    whole.inertia[k]
                );
            }
        }
    }

    #[test]
    fn the_stretched_wall_points_partition_without_losing_volume() {
        let pts = vec![
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.05, 1.0, 0.0),
            Vec3::new(0.0, 1.8, 0.0),
            Vec3::new(0.05, 1.4, 0.0),
            Vec3::new(0.0, 1.0, 0.4),
            Vec3::new(0.05, 1.0, 0.4),
            Vec3::new(0.0, 1.4, 0.4),
            Vec3::new(0.05, 1.4, 0.4),
        ];
        let whole = partition(&pts, 1).unwrap().remove(0);
        let cells = partition(&pts, 4).unwrap();
        let vol: f64 = cells.iter().map(|c| c.volume).sum();
        assert!(rel(vol - whole.volume, whole.volume) < 1e-6, "{vol}");
        let mut com = Vec3::ZERO;
        for cell in &cells {
            com += cell.center * cell.volume;
            assert!(cell.volume > 0.0);
            assert!(cell.inertia[0] > 0.0 && cell.inertia[1] > 0.0 && cell.inertia[2] > 0.0);
        }
        com = com * (1.0 / vol);
        assert!((com - whole.center).length() < 1e-6);
    }

    #[test]
    fn two_partitions_match_bit_for_bit() {
        let pts = corners(Vec3::ZERO, Vec3::new(0.05, 0.4, 0.4));
        let a = partition(&pts, 7).unwrap();
        let b = partition(&pts, 7).unwrap();
        assert_eq!(a.len(), b.len());
        for (c, d) in a.iter().zip(&b) {
            assert_eq!(c.volume.to_bits(), d.volume.to_bits());
            assert_eq!(c.center.x.to_bits(), d.center.x.to_bits());
            assert_eq!(c.center.y.to_bits(), d.center.y.to_bits());
            assert_eq!(c.center.z.to_bits(), d.center.z.to_bits());
            for k in 0..6 {
                assert_eq!(c.inertia[k].to_bits(), d.inertia[k].to_bits());
            }
        }
    }

    #[test]
    fn duplicate_seeds_nan_empty_and_flat_input_are_refused() {
        let cube = corners(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        assert!(partition(&[], 3).is_err());
        assert!(partition(&cube, 0).is_err());
        assert!(partition(&cube, 17).is_err());
        let nan = vec![
            Vec3::new(f64::NAN, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ];
        assert!(partition(&nan, 3).is_err());
        let flat = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
        ];
        assert!(partition(&flat, 3).is_err());
        let dup = vec![Vec3::new(0.5, 0.5, 0.5); 3];
        let err = partition_seeds(&cube, &dup).unwrap_err();
        assert!(err.contains("duplicate"), "{err}");
        let inf = vec![
            Vec3::new(f64::INFINITY, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ];
        assert!(partition(&inf, 3).is_err());
    }
}
