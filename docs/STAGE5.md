# Stage 5: mesh and 3D creation

The skin is the outer surface of a car, edited as a polygon mesh and saved as `bsm` text.
The solver does not read a mesh. `skin::compile` turns the mesh into the nodes, beams and
mass a `.bsn` body already has, and the existing solver steps that body.

## What is implemented

**Editing (m1).** `mesh::Editor` selects faces, moves them and extrudes them along their
outward normals. Undo and redo restore the mesh, the selection and the paint. A lattice
vertex follows a chassis node. `Editor::pose` parks every vertex on that node plus the
rest offset, which is how an extruded nose used to follow a crash without pushing back.

**Coupling.** `skin::compile` builds a `Body` from the current skin.

- A vertex that is a chassis node, in the same order the file listed the nodes, keeps
  that node's id, groups and (with `MassFrom::Inherit`) its mass. Its position becomes
  the mesh position, so a moved face moves the node the solver starts from. Beams the
  file already has keep their rest length, so the move is a deformation the beam pulls
  back.
- Any other vertex is appended. It copies the mass of the chassis node it follows, and
  it joins every group that contains that node. Each mesh edge that is not already a
  beam becomes one, at the mesh length, using the named beam material.
- `MassFrom::Panel` lumps `area * thickness * density` onto the face's vertices. On a
  chassis that lump is added to the file mass. On a free mesh it is the whole mass.
  A free mesh has no chassis mass to inherit.
- The solver's plane contact is unchanged. A skin vertex that starts through a wall is
  a node, so the contact rule moves it and the new beam pushes on the chassis. No solver
  file is modified for this.
- `Coupled::pose` copies solver node positions back onto the skin and keeps the faces
  and the paint. That posed skin is not `Editor::pose`: the nose node is not the chassis
  node plus the rest offset once the beam and the wall have moved it.

`pipeline::run` extrudes the nose and compiles it with `MassFrom::Inherit`. The same
function compiles a free panel that never came from a car file.

**Paint (m3).** A face has a material name and a linear RGB paint, each channel finite
and in 0..=1. One name has one paint. `write_mesh` uses the lowest version that holds
the mesh:

```
bsm 1
vert <i> <x> <y> <z>
face <i> <v> <v> <v> ...
```

`bsm 1` has no materials. Loading it sets every face to `default` at paint `0.75 0.75 0.75`.
A `bsm 2` file that only restates that paint is written back as `bsm 1`.

```
bsm 2
material <name> <r> <g> <b>
vert <i> <x> <y> <z>
face <i> <material> <v> <v> <v> ...
```

Names are letters, digits and `_`, starting with a letter or `_`. Material lines come
before verts, in first-use order when written. A material that no face uses is refused,
and so is a second line with the same name. An extrude copies the face's material onto
the new side faces and leaves it on the cap. Paint is not mass and not a beam material:
`tests/skin.rs` compiles the same panel before and after a repaint and gets the same
nodes and beams.

The line rules match `.bsn`: one record a line, one space between tokens, `\n` only, a
final newline, blank lines and `#` comments ignored. `parse_mesh` refuses a bad version
by naming `bsm 1` and `bsm 2`.

## Follow-up: sculpting

Not implemented. A sculpt stroke would be one undo step on the same editor, then the
same `compile` / `pose` pair.

- A radius brush moves vertices inside a sphere along the average outward normal, or
  along a stroke tangent. Falloff is a smooth curve of distance over radius, zero on
  the boundary, so the rest of the skin does not move.
- A smooth brush moves each vertex in the radius toward the average of its neighbours,
  once per stroke, and does not change face winding.
- A mirror about z = 0, the car's existing mirror plane, applies the same displacement
  to the reflected vertex. A vertex on the plane moves only in x and y.
- The stroke refuses a non-finite radius, a zero radius, or a displacement that would
  collapse an edge to zero length. `compile` already refuses a zero-length edge.
- Symmetry and the brush do not retessellate. Splitting a face, and a remesh when
  triangles get too long, are a later step so the beam count stays predictable.

## Follow-up: a procedural track

Not implemented. The lap authority stays the `.track` centreline (`docs/FORMAT.md`).
The mesh would be the surface a car can hit, generated from that centreline rather than
drawn by hand.

- Input: the centreline, the width (including a point's own width), a banking angle
  per point, and a curb and wall height. Banking and heights are new numbers; the
  existing `.track` grammar does not gain them until a version bump of its own.
- The generator builds a ribbon of quads along the centreline, wider than the driving
  line by the curb, and a wall strip on each side. Faces are tagged with `bsm 2`
  materials: `asphalt`, `curb`, `grass`, `barrier`. Those names are paint. A barrier
  face can also be compiled into a collider plane, or into nodes and beams, by the
  same `skin::compile` a car skin uses. The plane's point and normal come from the
  face; the solver contact rule is the one the cars already hit.
- The centreline, start index, checkpoints and grid distance are copied through
  unchanged, so a generated oval still times a lap the way `scenarios/tracks/oval.track`
  does. The mesh is not consulted by the lap timer.
- The generator refuses a self-intersecting ribbon, which the `.track` parser already
  refuses for the centreline, and a banking angle that puts the driving line through
  the wall.
- Nothing here changes the Stage 7 games. They keep loading `.track` files.
