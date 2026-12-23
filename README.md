# PartCAD plugin: NVIDIA PhysX 5, through SAPIEN

A [PartCAD](https://github.com/partcad/partcad) simulation plugin that runs a
PartCAD part, assembly or scene in [NVIDIA PhysX 5](https://github.com/NVIDIA-Omniverse/PhysX),
through [SAPIEN](https://sapien.ucsd.edu/)'s Python API: one MIT-licensed wheel
with PhysX inside it, on the CPU, with no GPU, Vulkan device or window.

`pc qual test --simulation` runs a `qual: sim:` entry that names it, and the run
reports in the vocabulary PartCAD's MuJoCo and Gazebo plugins report in, so a
`validation:` reads the same against each.

```yaml
dependencies:
  sim-physx:
    type: git
    url: https://github.com/partcad/partcad-sim-physx.git

parts:
  block:
    type: basic
    cuboid: [20, 20, 20]
    qual:
      sim:
        rests:
          path: sim-physx:physx
          offset: [[0, 0, 10], [0, 0, 1], 0]
          validation: |
            abs(after["bodies"]["subject"]["pos"][2] - before["bodies"]["subject"]["pos"][2]) < 0.5
```

## How a scene reaches PhysX

The scene goes in as **URDF**, written by PartCAD's own exporter
(`format: urdf`), so this package carries no exporter: a URDF describes a robot
rather than any one engine's world, and PartCAD writes the one every reader
gets. What a URDF cannot say, PartCAD writes beside it when the simulation asks
(`formatOptions: {names_file: true}`): PartCAD's name for every link and joint,
each joint's map back to PartCAD's units, the value every joint starts at, where
every body starts, and what it displaces. The scene's gravity and the fluid it
is filled with, which a URDF cannot state either, PartCAD hands the run in its
request (`world`). This needs a PartCAD with partcad/partcad#1066.

A URDF has one root, so PartCAD hangs every free body of a scene off a `world`
link by a `floating` joint; SAPIEN would load that `world` as a body of a
microgram that falls. So the run splits the scene into what it loads one at a
time -- the world with what is welded to it, and each free body with what hangs
off it -- and starts each where the sidecar says ('urdf_scene.py', the same file
in every PartCAD plugin whose engine reads URDF).

## What a run reports

| Key | Content |
| --- | --- |
| `time` | Simulated seconds |
| `bodies.<name>.pos`, `quat` | The body's frame in the world, **mm**, and `w x y z` |
| `joints.<name>` | Every PartCAD joint, read back through its map by PartCAD's `kinematics.reading()`: `type`, `pos`, `vel` (deg, deg/s for a turn; mm, mm/s for a move), `effort` (nought: nothing drives a joint yet) |
| `bodies.<name>.mass`, `com`, `acc`, `angvel`, `angacc` | kg; mm; m/s^2 (gravity in it); deg/s; deg/s^2 |
| `bodies.<name>.loads` | Everything acting on the body (below) |
| `samples` | The same readings at `samples` evenly spaced instants |
| `parts` | Which body each part is welded into, and where |
| `warnings`, `notes` | Sentences PartCAD logs as `WARNING` and `INFO` |

### Loads

One entry per thing acting on a body, in the world's frame, each force on *this*
body and each moment about its `at` -- which add up to the body's mass times its
acceleration:

| `kind` | From PhysX |
| --- | --- |
| `gravity` | `m g` at the centre of mass |
| `joint` | PhysX's incoming joint force (`linkIncomingJointForce`), which SAPIEN states in the joint's own frame about its anchor; the body above feels it reversed |
| `fixed` | the same, for a body welded to the world, stated at its frame |
| `contact` | PhysX's contact impulses over the step, added up per pair of bodies at the force-weighted centre of their points; `from` is `world` for the ground |
| `buoyancy` | the lift this plugin applies (below) |

The acceleration is the change of the body's velocity over the step that ended
at the reading, which is what PhysX's forces for that step add up to.

## What PhysX is told, and why

SAPIEN's URDF loader gives a model PhysX's defaults where the URDF states
nothing; each of these is set to what PartCAD's model says instead.

| | PhysX's or SAPIEN's own | This plugin |
| --- | --- | --- |
| a body's friction | 0.3 | its material's `mu` (URDF `<gazebo><mu1>`), static and dynamic alike; 1.0 where none is stated, MuJoCo's default |
| how two sides combine | **the mean** | PhysX's own. MuJoCo takes the larger and Gazebo's DART the smaller: two bodies of one material meet at that material's coefficient in all three, and a body on the ground (1.0) meets it at the mean of its own and 1.0 |
| restitution | 0.1 | nought: PartCAD states none, and a block set down does not bounce |
| link damping | 0.05 linear and angular | nought |
| joint friction | 0.05 | nought. PhysX's joint friction is a coefficient of the force the joint carries, not URDF's constant N·m, so a joint's stated friction is reported and not modelled |
| joint damping | -- | URDF's `<dynamics damping>`, as a drive with no stiffness in force mode: a viscous damper in SI |
| sleeping | after a while at rest | never: PhysX leaves a sleeping body out of its contact report |
| solver iterations | 4 position, 1 velocity | **16 and 4** (`position_iterations`, `velocity_iterations`). In 4, a block on a block on the ground is not solved to rest: its velocity flips between two values every step and its contact force between 5 % over its weight and 5 % under, right on average and wrong at any instant. At 16 the flip is under half a per cent |
| step | -- | 1 ms (`timestep`) |
| ground | -- | a plane at z = 0, friction 1.0 (`ground: false` leaves it out) |

A moving mesh collides as its **convex hull**, which is how PhysX collides a
dynamic mesh: a bore is filled, a gripper's fingers are a block. PartCAD's
collision geometry (section 5.4 of its simulation design record) is what will
let a part say otherwise.

## A fluid

PhysX models no fluid. A scene's `medium:` is Archimedes' lift on every body,
applied each step at the body's centre of buoyancy -- the centroid of what it
displaces, from PartCAD's measurement of the solid (`displacement` in the
sidecar) -- and the run warns that the fluid's **drag is not modelled**. So a
float rises faster than it would in water, and a ballasted float that the lift
turns upright overshoots and swings rather than settling; MuJoCo's plugin
models the drag. The fluid fills the world, as in every PartCAD plugin: a body
lighter than it rises for as long as the run lasts.

## What PhysX cannot run

Refused before anything is stepped, naming the joint and the ways on:

- URDF's `planar` joint: a PhysX articulation has no planar joint;
- a `mimic`, and a link with no `<inertial>`: only a URDF written for its
  kinematics (`composites: massless`) has either.

PartCAD's URDF export already refuses a cylindrical, screw, universal, ball or
composite joint, which URDF has no type for. MuJoCo runs every one of them.

## Precision

PhysX keeps its state in **single precision**. A joint started at 90 degrees
reads 90.0000025 before anything moves, and a body placed 400 mm up reads
6e-5 mm off it. A validation that compares a start to within 1e-6 holds in
MuJoCo and Gazebo and not here; 1e-4 holds in all three.

## The poses PartCAD draws the run from

A PartCAD that draws a run itself (0.10.129 on, reading `feed: poses` on this
package's declaration) asks for no picture and no video. It asks instead for
the run's *poses*: where every body is, at 25 frames a second of simulated
time, and each joint's position - written as PhysX steps, frame by frame
into the spool its request names, so that PartCAD takes each frame while the
run is still going, and draws the run from any viewpoint, at any size, over any
stretch of it, afterwards and without running it again (`urdf_scene.Feed`). A
frame is the first step at or past its instant, as a video's frame is; a body's
pose is the one the run's readings report, under PartCAD's name, in
millimetres; a joint's position is its reading's, in degrees or millimetres
from PartCAD's zero. Before the first frame, the feed's manifest names the
bodies, says what this plugin added to the scene PartCAD wrote - the ground, a
plane through the origin facing up - and the step, the gravity and the length
of the run, so that what PartCAD draws is what PhysX saw.

With it, `pc qual sim render` draws the run from any `--view`, writes it as an
animated glTF (`-t glb`), and `pc qual sim export -t csv` writes its
trajectory. A PartCAD from before asks for the pictures and the video, which
this package still draws (see "Pictures and video" below).

## What a run keeps

A run also keeps the scene PhysX was started with, for the next tool, in
PartCAD's record of the run - the directory the scene was exported into
(`urdf_scene.keep`):

| type | what it is |
| --- | --- |
| `urdf` | the URDF PartCAD wrote, the meshes it refers to (`<scene>_meshes/` unless a package's export put them elsewhere: read from the URDF, not assumed) and the sidecar of PartCAD's names (`<scene>.urdf.names.json`) |

```shell
pc qual sim export -t urdf :block       # block.<simulation>.urdf/: the scene, its meshes, its names
```

It is handed out as PartCAD wrote it, so the `urdf` directory opens in any
tool that reads URDF as it is - not the pieces PhysX is handed one free
body at a time (see "How a scene reaches PhysX"), which name their meshes
where they are on the machine that ran. A URDF has nowhere to say the step and
the gravity a run used; the record's states and `pc qual sim export -t yaml`
do. A file reached through a link is not kept, and the run says so in a
warning. `keeps:` on the `simulation:` declaration says the same, so any other
type is refused before anything runs. The record is cached with the run, so
exporting a run that has not changed runs nothing.

## Bounds

As the MuJoCo plugin bounds a run: refused before it starts when its
`duration`, `timestep`, `samples` or solver iterations are absurd; stopped a
little before the wall-clock budget PartCAD hands it (`timeout`), saying how
far it got; stopped at once, naming the body and the time, when PhysX's state
stops being a number.

## Pictures and video

The two snapshots and the video a PartCAD from before 0.10.129 asks every run
for (see "The poses PartCAD draws the run from") are drawn on the CPU
by `snapshot_raster.py` (the same file the MuJoCo and Gazebo plugins carry)
from the URDF's own meshes at PhysX's poses, and encoded by the FFmpeg the
`imageio-ffmpeg` wheel carries. A picture that cannot be made is a warning,
never a failure.

## Development

```shell
pip install pytest pyyaml "sapien>=3.0.3,<4" imageio-ffmpeg "partcad @ git+https://github.com/partcad/partcad@devel"
pytest -v
```

`test_urdf_scene.py` needs no engine; `test_sapien.py` runs PhysX on scenes
PartCAD exported (`tests/fixtures`), and `test_feed.py` the poses those runs
hand over and the scene they keep; `test_simulations.py` runs every claim the
package in `tests/data` declares through PartCAD, closed forms all, and one run
drawn from its poses with its scene in its record.

`urdf_scene.py`, `snapshot_raster.py`, `test_urdf_scene.py` and `conftest.py` are
copies of files shared with PartCAD's other URDF plugins: edit them there and
copy them over.
