# CAD fold load

Opt-in sheet-metal fold of the Stage 8 crash rail, and the mean force of the folds that tube makes when it is crushed end-on. Code: `src/cad/fold.rs`. Tests: `tests/cad_fold.rs`. The rail itself, the constrained sketch and the sharp solid stay in `src/cad/rail.rs` and `src/cad/sketch.rs`.

Calling it is a function call. No scene file, car file or default scene uses it. `CrashRail::crash_bsn` is still the squash model (`σy A`). The folded file is an ordinary `bsn 1` body, so the format did not grow a version.

## What it does

`FoldedRail::from_rail` solves the rail's sketch and folds the mid-surface. The Stage 8 section is a sharp rectangle, so the four corners are creases: inner radius 0 and k-factor 0. A nonzero k-factor on a zero radius would add arc length the sketch does not have. The developed length is the mid-surface perimeter, which is the section area divided by the thickness.

An open sheet is the same fold operation with a caller-chosen flange, angle, inner radius and k-factor. The bend allowance is `|angle| * (inner radius + k-factor * thickness)`. The k-factor here is where the neutral axis sits in the thickness. It is not a measured K-factor for this steel.

`FoldedRail::crash_bsn` writes the eight outer corners and four axial longerons of the squash file. Stiffness is still `E A / L` split four ways, and the damping ratio is the rail's. The yield strain is `Pm / (E A)`, so the plateau of the four springs is `Pm`.

An open sheet's `crash_bsn` extrudes the folded neutral line and sets the plateau to `σy` times the blank's cross-section. It does not use `Pm`. The steel constants are the rail's DP590 numbers in both files.

## The folding load

```
M0 = σ0 t² / 4
Pm / M0 = 52.22 (C / t)^(1/3)
H = 0.99 C^(2/3) t^(1/3)
```

`C` is the mean of the two outer sides. `σ0` is the yield, 365 MPa for the rail. `H` is the half-length of one fold. The 52.22 already includes the effective crushing distance κ = 0.73, so the formula's usable shortening of a rail of length `L` is `κ L`. That stroke and the work `Pm κ L` are reported. The springs do not stop at that stroke.

The coefficient is taken from secondary accounts of Abramowicz and Jones, International Journal of Impact Engineering, 1984, "Dynamic axial crushing of square tubes". This task did not read that paper. The tests check three printed results that use this expression:

| Source | Section | σ0 | Printed Pm | What the test allows |
| --- | --- | --- | --- | --- |
| Tuljapure, Sarawade and Hupare, IOSR-JMCE, 2015 | 110 × 60 × 2.5 mm, C = 85 mm | 304 MPa | 80.356 kN | 1 N |
| Ronchietto, 50 mm square × 1.6 mm, as quoted by a 2026 crash-box note | 50 × 50 × 1.6 mm | 328 MPa | 34.53 kN | 10 N |
| The same note's rectangular example | 70 × 50 × 1.6 mm, C = 60 mm | 292.99 MPa | 32.78 kN | 10 N |

None of these is a crash-sim run, and none of them is Accent 7504 or Rio 7751. The front rail's own `Pm` is about 48.3 kN against a squash load of about 140 kN. That ratio is the formula. It was not moved to change a pulse.

## Limits

- The symmetric mode was written for `C/t` above about 40.8. Below about 7.5 the mode is extensional and `mean_fold_force` returns an error. The front rail is at about 30.6, in the band where Abramowicz and Jones expect asymmetric mixed mode B. A review writes that mode as `35.54 (C/t)^(1/3) + 1.65 (C/t)^(2/3) + 1` times `M0`, and it is not clear whether κ is already in those numbers. This code does not switch. `FoldedRail::in_symmetric_band` is false for the front rail.
- Wierzbicki and Abramowicz, Journal of Applied Mechanics, 1983, omit the effective crushing distance and come out about 27% lower in the secondary account. That reading is not the crash plateau.
- No strain-rate raise. Two published Cowper-Symonds pairs for mild steel disagree by enough that picking one would be a material choice this file does not make.
- No fillet. The rail papers put a 5 mm fillet on this section. The sketch is sharp, and the load uses the sharp outer sides.
- No lobes and no densification. The body is four springs. They hold `Pm` after yield until the sim's 50% strain abort. A packed fold would get stiffer, not stay flat, and then lock up. This model does not.
- The hoop walls are not meshed. The section shape is only the corner positions. An open sheet's radiused bend is sampled at the two tangents and one mid-arc point.
- The k-factor is not measured. Sharp rail corners use 0 so the developed length matches the sketch.
- OpenCascade is not linked. The fold is arithmetic. The sketch solver (`ezpz`, MIT) and the solid kernel (`truck`, Apache-2.0) are the ones the rail already uses. No new crate.

## What would need a decision

Using the asymmetric-mode expression for this rail, adding the 5 mm fillet to the sketch, or raising `σ0` for rate or for the average of yield and tensile strength, each changes `Pm`. Those are open. The frozen Stage 6 margins are not involved: this path does not run the calibration cars.
