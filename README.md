# rigzib

Rigging, animations and procedural 3D experiments.

**rigzib** is a code-only C++ engine/framework research project: bipedal humanoid
characters — skeleton, mesh, skin weights, rig, and animation — generated entirely
procedurally. Zero mesh assets, zero rigging tools, zero animation clips. Everything
is diffable, testable, and reproducible.

"Humanoid" here means the bipedal body plan (torso, two arms, two legs, head), not
realistic humans — stylized proportions are a feature, and procedural variation is a
goal, not a compromise.

## Milestones implemented

| Milestone | What | Where |
|---|---|---|
| M1 | Parametric skeleton system: bones derive from `Proportions` (height ratios, bulk, body-plan variables) | `src/skeleton.h` |
| M2 | Baseline mesh generation: lathe-built body parts, analytic skin weights computed during generation | `src/meshgen.h` |
| M3 | Rig layer: analytic two-bone IK with pole vectors, CCD, FABRIK, look-at, foot flattening, joint limits | `src/ik.h`, `src/rig.h` |
| M4 | Procedural locomotion: event-driven footstep state machine, layered motion (base gait + perturbation + IK correction + secondary motion) | `src/anim.h` |
| M5 | Mesh research: volumetric weight coherence at junctions + quantitative deformation benchmark | `src/junctions.h`, `demos/m5_bench.cpp` |
| M6 | Upper body and idles: breathing, weight shifts, look-at, reach, micro-sway noise layers | `src/idle.h` |

The renderer (`src/render.h`) is a dependency-free software rasterizer — deliberately
trivial; rendering is not the research.

## M5 research findings

**Volumetric weight coherence**: baseline meshing assigns skin weights per-ring, so in
junction zones the two interpenetrating body parts carry *disagreeing* weight fields —
under flexion the surfaces shear apart and gaps open. Weight coherence recomputes
weights in junction zones as an analytic function of rest **position** (identical for
all geometry in the zone, whichever body part owns the vertex), so the whole junction
volume deforms as one continuous material. This is only possible because generation
is code-only: the weight field is authored analytically at generation time, never
painted.

Benchmark (`demos/m5_bench`): vertex pairs across the two intersecting parts that are
<5cm apart at rest; measure separation divergence under flexion (DQS skinning):

| Joint | Angle | Baseline max divergence | Coherent max divergence |
|---|---|---|---|
| shoulder.L | 90° | 11.3 mm | 0.6 mm (**~18x better**) |
| shoulder.L | 120° | 13.6 mm | 0.8 mm |
| hip.L | 90° | 111.4 mm | 48.6 mm (**~2-6x better**; residual dominated by crease compression) |
| hip.L | 120° | 144.1 mm | 65.1 mm |

Hip numbers include the continuous-boundary blending fix: coherence zones lerp toward
original weights at zone edges so overlapping hip zones don't snap — continuity costs
some divergence magnitude in exchange for an artifact-free field.

**The hinge finding**: at hinge joints (elbow, knee) weight coherence *hurts* — and
it should. Ball joints (shoulder, hip) are embedded in muscle mass that redistributes
volumetrically, so coherent deformation is anatomically correct. Hinge joints instead
concentrate deformation at the skin crease — shear across the crease is correct
behavior there, not artifact. Consequently coherence applies only to ball joints;
hinges keep concentrated baseline blending. Open question: crease-aware hinge
topology (edge loops placed along flexion lines) is the next research step.

## Build and run

```sh
cmake -B build && cmake --build build
./build/m5_bench       # quantitative junction benchmark
./build/m6_showcase    # renders the full showcase frames to out/show/
ffmpeg -framerate 30 -i out/show/f%05d.ppm -c:v libx264 -pix_fmt yuv420p showcase.mp4
```

No dependencies beyond a C++17 compiler. ffmpeg only encodes the frames.

## Architecture

```
Proportions ──> Skeleton ──> Mesh generation ──> SkinnedMesh (analytic weights)
                  │                                    │
                  └──> Rig (IK, constraints) <─────────┘
                          │
                          v
                   Animation layers ──> Pose ──> DQS/LBS skinning ──> Renderer
```

Data flows strictly downward: parameters define the skeleton; the skeleton drives
both mesh generation and the rig; mesh and rig feed animation.

## Known limitations / next steps

- Junction geometry is interpenetrating tubes with coherent weights — continuous
  surface topology at junctions (shared junction rings) is the open M5 successor.
- Arm swing uses a simplified rotation decomposition; hands lack orientation control.
- Foot roll (heel-to-toe) not yet implemented; feet stay flat.
- The software rasterizer is single-threaded CPU. A T4 GPU is available in the dev
  environment for accelerating iteration (skinning, parameter search, benchmarks).
