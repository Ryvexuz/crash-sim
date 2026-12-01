# Voronoi debris

Opt-in, and only after the fracture layer. A file with no `voronoi` line never enters this pass. The cube, the cars, and both NHTSA wall files are in that set.

This is the piece of Broadsword node 3.4 that fits on the node-beam model: a wall shatters into rigid chunks. It is not a validated crash fracture. No coefficient was fitted to Accent 7504. Rio 7751 was not read. The frozen Stage 6 margins are unchanged.

## The line

Version 4, after `group` and before `velocity`:

```
voronoi <group> seeds <n>
```

`<group>` is a group already in the file, with at least 4 nodes. `<n>` is an integer from 3 to 16 (`MAX_VORONOI_SEEDS`), no decimal point and no leading zero. A body has one such line at most. `spade` 2.15.1 (MIT OR Apache-2.0) builds the diagram. Rapier 0.36 (Apache-2.0), already used for the soft-body solver, steps the chunks. `meshless_voronoi`'s `rug` and `malachite` backends are LGPL, so they were not used. `voronoid` 0.0.2 was not used.

## When it fires

After the strain-break, force-fracture, and cut passes of a substep. The first of those that severs a beam whose two nodes are both in the group shatters the group. A later substep does not shatter again. A weld tear does not. Nothing here runs on a substep that did not sever such a beam.

The group's axis-aligned box is cut by a Voronoi diagram of `n` seeds. The seeds are the R2 sequence (plastic constant 1.324717957244746) placed in the two longer axes, inset 5% from the face so each seed is inside the box. There is no random number. Cells are clipped to that face with the perpendicular bisectors of the Delaunay neighbours, then extruded through the short axis. Each prism is a Rapier convex hull. Its mass is the group's mass times its face area over the sum of the cell areas. Every chunk is given the group's mass-weighted velocity. Spin is not transferred.

The group's nodes stay at the positions they had when the shatter fired, and their velocities are set to zero. Every beam that touches the group is removed from the solver, the same way a strain break removes a beam. Every spot weld that touches the group is torn in the same pass, so it stops kicking. The weld kick of the shatter substep itself has already run, because that kick is before the freeze. Later substeps do not apply it. The elastic energy of the removed beams leaves the budget the same way a break does. The chunks carry the group's mass and linear momentum in the debris world. That world also has the body's collider planes, friction 0.5, restitution 0, and the sim's gravity. It steps with the same `h`.

A multi-car substep that is refused puts this state back with the chassis. The checkpoint holds the waiting group, or the Rapier world from before that substep, so the discarded shatter or debris step is not still there.

## What this is not

The cells are prisms. A seed set that fills a thick solid in 3D, with a cell for each interior point, is not this. The short axis is the extrusion direction, so a cube-shaped group is cut on its two longer faces and extruded through the shortest one. A group with no thickness, or no face area, is refused at the shatter and `Sim::check` reports it. The blade still does not push. The chunks do not write back onto the node-beam positions.

`Sim::shatter` is `(time, chunk count, group mass)` after it has fired, and `None` before. `Sim::debris_chunks` is the chunk centre, linear velocity, and mass. Two runs of one file match those centres bit for bit in one process. Rapier stores them as `f32`, so that match is not a promise across Windows and Linux, and it is not a crash-test residual.
