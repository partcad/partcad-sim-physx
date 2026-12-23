#
# PartCAD, 2026
#
# Licensed under Apache License, Version 2.0.
#
"""The SAPIEN simulation plugin: a PartCAD scene run in NVIDIA PhysX 5 (see 'partcad.yaml' beside this file).

Runs a scene under gravity for a while and says where everything ended up,
what every joint read and what acted on every body -- the same reading the
MuJoCo and Gazebo plugins report, so that one ``validation:`` reads the same
against each.

The scene arrives as **URDF**, written by PartCAD's own exporter, with the
names sidecar beside it (``formatOptions: {names_file: true}``) that says what
a URDF cannot; the scene's gravity and the fluid it is filled with, which a URDF
cannot state either, arrive in the request as ``world``. Everything about the
URDF and the sidecar that is not PhysX is 'urdf_scene.py', the same file in
every PartCAD plugin whose engine reads URDF. What is here is PhysX's side of
it, through SAPIEN's Python API (``sapien``, MIT-licensed, a wheel with PhysX
in it), and only its physics: nothing here asks for a renderer, a Vulkan device
or a window.

**What PhysX is told, and why.** SAPIEN's URDF loader gives a model PhysX's
defaults where the URDF states nothing, and several of them are physics nobody
asked for; each is set to what PartCAD's model says instead:

* every link's linear and angular damping is nought, where SAPIEN gives 0.05;
* every joint's PhysX friction is nought, where SAPIEN gives 0.05. PhysX's
  joint friction is a coefficient of the force the joint carries, not URDF's
  constant N*m, so a URDF ``<dynamics friction>`` has no PhysX counterpart and
  is reported, not written;
* a joint's ``<dynamics damping>`` is a drive with no stiffness, in force mode:
  a viscous damper in N*m*s/rad or N*s/m, as URDF and PartCAD state it;
* every body's friction is the coefficient PartCAD wrote for it (URDF's
  ``<gazebo><mu1>``), static and dynamic alike since PartCAD states one, and
  1.0 where it states none -- MuJoCo's default, as the MuJoCo plugin
  documents. **PhysX averages the two sides of a contact**, where MuJoCo takes
  the larger and Gazebo's DART the smaller: two bodies of one material meet at
  that material's coefficient in all three, and a body on the ground (1.0)
  meets it at the mean of its own and the ground's;
* restitution is nought, where SAPIEN gives 0.1: PartCAD states none, and a
  block set down should not bounce;
* nothing sleeps: a body PhysX puts to sleep is left out of its contact report,
  and its loads would be read as missing.

Each mesh collides as its convex hull, which is what PhysX collides a moving
mesh as -- a bore is filled, a gripper's fingers are a block -- and what every
engine but a few does with a mesh; PartCAD's collision geometry (section 5.4 of
its simulation design record) is what will let a part say otherwise.

**What the run reads.** ``bodies`` (each body's frame, under PartCAD's name,
in millimetres and ``w x y z``), ``joints`` (each PartCAD joint read back
through its map by PartCAD's own 'kinematics.reading()') and, unless ``loads:
false``, what acts on each body: its weight, every contact with another body
or the ground (PhysX's contact impulses over the step), the force and moment
each joint passes it (PhysX's ``linkIncomingJointForce``, which SAPIEN states in
the joint's frame about its anchor), a weld to the world, and a fluid's lift.
Those add up to the body's mass times its acceleration, which is read as the
change of its velocity over the step that ended at the reading.

**A fluid** is lift and nothing else: PhysX models no fluid, so the plugin
applies Archimedes' lift at every body's centre of buoyancy each step, from
what PartCAD says the body displaces (the sidecar's ``displacement``), and
reports that the fluid's drag is not modelled. A body lighter than the fluid
rises for as long as the run lasts, as it does in every PartCAD plugin, and
nothing damps a body that the lift turns.

**What PhysX cannot run is refused before anything is stepped**: URDF's
``planar`` joint, which a PhysX articulation has no joint for, and a ``mimic``,
which only a URDF written for kinematics uses. PartCAD's own exporter already
refuses the joints a URDF has no type for (a cylindrical, screw, universal,
ball or composite joint), naming them and the ways on: MuJoCo runs all of them.

**A run is bounded** as the MuJoCo plugin bounds one: refused before it starts
when what it asks for is absurd, stopped a little before the wall-clock budget
PartCAD hands it (``timeout``) so that it can say how far it got, and stopped at
once, naming the body and the time, when PhysX's state stops being a number.
"""

import os
import sys
import time

# 'urdf_scene' and 'snapshot_raster' are this package's, beside this file.
# PartCAD runs this script by path, which puts nothing on sys.path for it.
sys.path.append(os.path.dirname(os.path.abspath(__file__)))

import urdf_scene  # noqa: E402

ENGINE = "SAPIEN (PhysX)"

# The step PhysX takes when the run states none, in seconds: a millisecond,
# half of MuJoCo's default, since PhysX's contacts are stiffer than MuJoCo's
# soft ones and a block resting on another settles cleanly at it.
DEFAULT_TIMESTEP = 0.001

# PhysX's solver iterations, where its own are 4 and 1. A body resting on a
# body that rests on the ground -- a stack -- is not solved to rest in 4: its
# velocity flips between two values every step, its contact force between 5 %
# over its weight and 5 % under, and a reading lands on one of the two. The
# motion is right on average and the loads at an instant are not; at 16 and 4
# the flip is under half a per cent. Both are parameters of the run.
DEFAULT_POSITION_ITERATIONS = 16
DEFAULT_VELOCITY_ITERATIONS = 4

# The URDF joint types a PhysX articulation has, and why the others are not.
# 'floating' is no joint here: its child is a free body of its own.
SUPPORTED = ("fixed", "revolute", "continuous", "prismatic")
UNSUPPORTED_WHY = {
    "planar": "a PhysX articulation has no planar joint",
}
WAYS_ON = (
    "Simulate it in MuJoCo (sim-mujoco), which runs every joint PartCAD has, or model the body the joint abstracts"
    " and join it by revolute and prismatic joints"
)


def _iterations(request, name, default):
    """A solver iteration count the run states, or the default; a ValueError naming it where it is no count."""
    value = request.get(name)
    if value is None:
        return default
    if isinstance(value, bool) or not isinstance(value, (int, float)) or value != int(value) or not 1 <= value <= 255:
        raise ValueError("'%s' is %r: PhysX takes a whole number of iterations from 1 to 255" % (name, value))
    return int(value)


# What this plugin says it can do, when PartCAD asks ('"api": "caps"', see
# 'wrappers/wrapper_simulate.py' in PartCAD): friction one coefficient a part,
# which is all a URDF states of it -- PhysX could take one a face, and a URDF
# collides each part as one shape with one material.
CAPS = {"friction": ["part"]}


def process(path, request):
    if request.get("api") == "caps":
        return {"success": True, "caps": CAPS}
    started = time.monotonic()
    import sapien

    return run(sapien, path, request, started)


def _physx_version(sapien):
    """The PhysX SAPIEN was built with ('5.3.1'), or None where it does not say."""
    version = getattr(sapien.physx, "version", None)
    try:
        text = str(version() if callable(version) else version)
    except Exception:  # pylint: disable=broad-except
        return None
    marker = "physx-"
    return text.split(marker, 1)[1].split(".patch")[0] if marker in text else text


def _pose(sapien_pose):
    q = sapien_pose.q
    p = sapien_pose.p
    return ((float(q[0]), float(q[1]), float(q[2]), float(q[3])), (float(p[0]), float(p[1]), float(p[2])))


def _sapien_pose(sapien, pose):
    return sapien.Pose(p=list(pose[1]), q=list(pose[0]))


class Model:
    """The scene as PhysX holds it: every link's component, every joint's articulation and index."""

    def __init__(self, sapien, scene, world, pieces, warnings, iterations=None):
        import numpy

        position_iterations, velocity_iterations = iterations or (
            DEFAULT_POSITION_ITERATIONS,
            DEFAULT_VELOCITY_ITERATIONS,
        )

        self.sapien = sapien
        self.scene = scene
        self.world = world
        # Link name -> its rigid body component (an articulation link, or a
        # free actor's rigid dynamic component).
        self.links = {}
        # URDF joint name -> (articulation, index among its active joints, the joint).
        self.joints = {}
        # URDF joint name -> PhysX joint, every joint, fixed ones included:
        # what a link's incoming force is stated in the frame of.
        self.incoming = {}
        self.articulations = []
        self.actors = []
        initial = world.initial_positions()
        for piece in pieces:
            loader = scene.create_urdf_loader()
            loader.fix_root_link = piece.fixed
            articulations, actors = loader.load_multiple(piece.path)
            for articulation in articulations:
                if not piece.fixed:
                    articulation.set_root_pose(_sapien_pose(sapien, piece.start))
                self.articulations.append(articulation)
                for link in articulation.get_links():
                    self.links[link.name] = link
                for joint in articulation.get_joints():
                    if joint.child_link is not None:
                        self.incoming[joint.child_link.name] = joint
                active = articulation.get_active_joints()
                positions = numpy.zeros(articulation.dof)
                for index, joint in enumerate(active):
                    self.joints[joint.name] = (articulation, index, joint)
                    stated = world.urdf.joints.get(joint.name)
                    damping = stated.damping if stated is not None else 0.0
                    friction = stated.friction if stated is not None else 0.0
                    joint.set_friction(0.0)
                    joint.set_drive_properties(0.0, float(damping or 0.0), mode="force")
                    if friction:
                        warnings.append(
                            "the joint '%s' states a friction of %g, and PhysX's joint friction is a coefficient of the"
                            " force the joint carries rather than a constant: not modelled"
                            % (world.mapped.get(joint.name, (joint.name, joint.name))[1], friction)
                        )
                    if joint.name in initial:
                        positions[index] = float(initial[joint.name])
                articulation.set_qpos(positions)
                articulation.set_qvel(numpy.zeros(articulation.dof))
                articulation.set_sleep_threshold(0.0)
                articulation.set_solver_position_iterations(position_iterations)
                articulation.set_solver_velocity_iterations(velocity_iterations)
            for actor in actors:
                component = actor.find_component_by_type(sapien.physx.PhysxRigidDynamicComponent)
                if component is None:
                    continue
                actor.set_pose(_sapien_pose(sapien, piece.start))
                component.set_sleep_threshold(0.0)
                component.set_solver_position_iterations(position_iterations)
                component.set_solver_velocity_iterations(velocity_iterations)
                self.links[actor.name] = component
                self.actors.append(actor)
        for name, component in self.links.items():
            component.set_linear_damping(0.0)
            component.set_angular_damping(0.0)
            link = world.urdf.links.get(name)
            friction = link.friction if link is not None and link.friction is not None else urdf_scene.DEFAULT_FRICTION
            material = sapien.physx.PhysxMaterial(float(friction), float(friction), 0.0)
            for shape in component.get_collision_shapes():
                shape.set_physical_material(material)
        # Velocities at the reading before, for the accelerations: link -> (v, w).
        self.previous = {}

    # Where everything is

    def link_poses(self):
        poses = {urdf_scene.WORLD: urdf_scene.IDENTITY}
        for name, component in self.links.items():
            poses[name] = _pose(component.get_entity_pose())
        return poses

    def com(self, component):
        return _pose(component.get_entity_pose() * component.get_cmass_local_pose())[1]

    def twist(self, component):
        """The velocity of the component's centre of mass and its angular velocity, m/s and rad/s, world axes."""
        v = component.get_linear_velocity()
        w = component.get_angular_velocity()
        return (tuple(float(x) for x in v), tuple(float(x) for x in w))

    def frame_twist(self, link, component):
        """The velocity of the body's frame origin -- not its centre of mass -- and its angular velocity.

        What a floating joint is read from, as 'kinematics.reading()' takes it.
        """
        v, w = self.twist(component)
        com = self.com(component)
        frame = self.world.body_pose(link, _pose(component.get_entity_pose()))[1]
        arm = (frame[0] - com[0], frame[1] - com[1], frame[2] - com[2])
        spin = urdf_scene.cross(w, arm)
        return ((v[0] + spin[0], v[1] + spin[1], v[2] + spin[2]), w)

    def joint_values(self):
        values = {}
        for name, (articulation, index, _joint) in self.joints.items():
            values[name] = (float(articulation.get_qpos()[index]), float(articulation.get_qvel()[index]))
        return values

    def finite(self):
        """The first body whose state is not a number, or None."""
        for name, component in self.links.items():
            pose = component.get_entity_pose()
            if not (urdf_scene.finite(pose.p) and urdf_scene.finite(pose.q)):
                return name
            v, w = self.twist(component)
            if not (urdf_scene.finite(v) and urdf_scene.finite(w)):
                return name
        return None


def snapshot(model, simulated, timestep, gravity, buoyancy, applied, loads):
    """One reading: 'time', 'bodies', 'joints', and with 'loads' what acts on every body (section 4.2.1)."""
    world = model.world
    poses = model.link_poses()
    body_poses = {}
    body_twists = {}
    for link, pose in poses.items():
        if link in world.body_of_link:
            body_poses[world.body(link)] = world.body_pose(link, pose)
            body_twists[world.body(link)] = model.frame_twist(link, model.links[link])
    reading = {
        "time": float(simulated),
        "bodies": world.bodies_reading(poses),
        "joints": world.joints_reading(model.joint_values(), body_poses, body_twists),
    }
    if loads:
        for body, said in body_loads(model, poses, timestep, gravity, buoyancy, applied).items():
            if body in reading["bodies"]:
                reading["bodies"][body].update(said)
    return reading


def body_loads(model, poses, timestep, gravity, buoyancy, applied):
    """PartCAD body -> its mass, centre of mass, accelerations and loads, from PhysX's state after the last step.

    'applied' is PartCAD body -> (force, point) of the lift the plugin applied
    for that step. The acceleration is the change of velocity over the step
    that ended now, which is what the forces PhysX reports for that step add
    up to.
    """
    import numpy

    world = model.world
    found = {}
    loads = {body: [] for body in world.bodies}

    # What each joint passes from the body above to the body below, in the
    # world's frame, about its anchor: SAPIEN states PhysX's incoming joint
    # force in the joint's own frame.
    for articulation in model.articulations:
        forces = articulation.get_link_incoming_joint_forces()
        for link in articulation.get_links():
            joint = model.incoming.get(link.name)
            stated = world.urdf.parent_joint.get(link.name)
            if joint is None or stated is None or link.name not in world.body_of_link:
                continue
            if stated.type == "floating":
                # A free body's root: a floating joint passes nothing.
                continue
            frame = _pose(joint.get_global_pose())
            row = forces[link.get_index()]
            force = urdf_scene.rotate(frame[0], [float(v) for v in row[0:3]])
            torque = urdf_scene.rotate(frame[0], [float(v) for v in row[3:6]])
            child = world.body(link.name)
            parent = world.body(stated.parent)
            if stated.type == "fixed":
                at = world.body_pose(link.name, poses[link.name])[1]
                torque = urdf_scene.moved(torque, force, frame[1], at)
                kind, extra = "fixed", {}
            else:
                at = frame[1]
                kind = "joint"
                extra = {"joint": world.mapped.get(stated.name, (stated.name, stated.name))[1]}
            loads[child].append(urdf_scene.load(kind, parent, at, force, torque, **extra))
            if parent in loads:
                reverse = tuple(-v for v in force), tuple(-v for v in torque)
                loads[parent].append(urdf_scene.load(kind, child, at, reverse[0], reverse[1], **extra))

    # Every contact, added up per pair of bodies. PhysX states each point's
    # impulse over the step on the contact's first body, from its second.
    pairs = {}
    for contact in model.scene.get_contacts():
        first, second = contact.bodies
        names = []
        for component in (first, second):
            link = component.entity.name if component.entity is not None else None
            names.append(world.body(link) if link in world.urdf.links else urdf_scene.WORLD)
        force = numpy.zeros(3)
        moment = numpy.zeros(3)
        weighted = numpy.zeros(3)
        weight = 0.0
        count = 0
        for point in contact.points:
            impulse = numpy.array(point.impulse, dtype=float)
            if not impulse.any():
                continue
            f = impulse / timestep
            p = numpy.array(point.position, dtype=float)
            force += f
            moment += numpy.cross(p, f)
            magnitude = float(numpy.linalg.norm(f))
            weighted += magnitude * p
            weight += magnitude
            count += 1
        if not count:
            continue
        for body, other, sign in ((names[0], names[1], 1.0), (names[1], names[0], -1.0)):
            if body not in loads:
                continue
            entry = pairs.setdefault((body, other), [numpy.zeros(3), numpy.zeros(3), numpy.zeros(3), 0.0, 0])
            entry[0] += sign * force
            entry[1] += sign * moment
            entry[2] += weighted
            entry[3] += weight
            entry[4] += count
    for (body, other), (force, moment, weighted, weight, count) in sorted(pairs.items()):
        at = weighted / weight
        torque = moment - numpy.cross(at, force)
        loads[body].append(urdf_scene.load("contact", other, at, force, torque, contacts=count))

    for body, entry in world.bodies.items():
        link = entry["link"]
        component = model.links.get(link)
        if component is None:
            continue
        mass = float(component.get_mass())
        com = model.com(component)
        weight = tuple(mass * g for g in gravity)
        loads[body].append(urdf_scene.load("gravity", body, com, weight, (0.0, 0.0, 0.0)))
        if body in applied:
            # The lift applied over the step, stated where the centre of
            # buoyancy is now, as every other load is.
            force, _where_it_was = applied[body]
            lifted = buoyancy.of(body, world.body_pose(link, poses[link]))
            point = lifted[1] if lifted is not None else _where_it_was
            loads[body].append(urdf_scene.load("buoyancy", body, point, force, (0.0, 0.0, 0.0)))
        v, w = model.twist(component)
        before = model.previous.get(link, (v, w))
        acc = tuple((a - b) / timestep for a, b in zip(v, before[0]))
        angacc = tuple((a - b) / timestep for a, b in zip(w, before[1]))
        if link in model.incoming and world.urdf.parent_joint.get(link) is not None:
            stated = world.urdf.parent_joint[link]
            if stated.parent == urdf_scene.WORLD and stated.type == "fixed":
                # Welded to the world: it does not move, whatever rounding says.
                acc = angacc = (0.0, 0.0, 0.0)
        found[body] = urdf_scene.body_reading(mass, com, acc, w, angacc, loads[body])
    return found


def remember_velocities(model):
    model.previous = {name: model.twist(component) for name, component in model.links.items()}


def run(sapien, path, request, started):
    scene_file = request["scene_file"]
    world = urdf_scene.Scene(scene_file)
    refused = world.refusals(SUPPORTED, ENGINE, UNSUPPORTED_WHY)
    for name, joint in world.urdf.joints.items():
        if joint.mimic is not None:
            refused.append("the joint '%s' mimics another, which a PhysX articulation does not run" % name)
    for name, link in world.urdf.links.items():
        if name != urdf_scene.WORLD and not link.mass and name in [j.child for j in world.urdf.joints.values()]:
            refused.append("the link '%s' has no <inertial>, which only a URDF written for its kinematics has" % name)
    if refused:
        raise urdf_scene.Refused("%s cannot run this scene: %s. %s" % (ENGINE, "; ".join(refused), WAYS_ON))

    duration, timestep, planned, samples = urdf_scene.run_parameters(request, DEFAULT_TIMESTEP)
    gravity, gravity_from = urdf_scene.gravity_of(request)
    medium = urdf_scene.medium_of(request)
    warnings = []
    notes = []

    import numpy

    config = sapien.physx.get_scene_config()
    config.gravity = numpy.array(gravity, dtype=float)
    sapien.physx.set_scene_config(config)
    scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
    scene.set_timestep(timestep)
    if request.get("ground", True) is not False:
        ground = sapien.physx.PhysxMaterial(urdf_scene.DEFAULT_FRICTION, urdf_scene.DEFAULT_FRICTION, 0.0)
        scene.add_ground(0.0, render=False, material=ground)

    pieces = world.write_pieces(path or os.path.dirname(scene_file), strip_visuals=True)
    iterations = (
        _iterations(request, "position_iterations", DEFAULT_POSITION_ITERATIONS),
        _iterations(request, "velocity_iterations", DEFAULT_VELOCITY_ITERATIONS),
    )
    model = Model(sapien, scene, world, pieces, warnings, iterations)

    buoyancy = urdf_scene.Buoyancy(world, medium, gravity)
    if medium:
        warnings.append(
            "PhysX models no fluid: the fluid's lift on each body is applied at its centre of buoyancy, and its drag"
            " is not modelled, so nothing damps a body moving in it"
        )
        if buoyancy.missing:
            warnings.append(
                "PartCAD could not say what %s displaces, so the fluid lifts none of it"
                % ", ".join(sorted(buoyancy.missing))
            )

    def lift():
        """Apply the fluid's lift for the next step, and say what was applied."""
        applied = {}
        if not buoyancy:
            return applied
        poses = model.link_poses()
        for body, entry in world.bodies.items():
            link = entry["link"]
            if link not in model.links:
                continue
            found = buoyancy.of(body, world.body_pose(link, poses[link]))
            if found is None:
                continue
            force, point = found
            model.links[link].add_force_at_point(numpy.array(force), numpy.array(point))
            applied[body] = found
        return applied

    loads = request.get("loads", True) is not False
    simulated = 0.0
    remember_velocities(model)
    applied = lift()
    # Where everything is before anything moves. What acts on it then is what
    # the first step finds -- PhysX works contacts and joint forces out only by
    # taking one -- and is added once that step is taken.
    before = snapshot(model, simulated, timestep, gravity, buoyancy, applied, False)
    before_loads = None
    pictures = request.get("snapshot")
    looks = {}
    look = None
    if pictures or request.get("video"):
        try:
            look = urdf_scene.Look(world)
        except Exception as e:  # pylint: disable=broad-except
            warnings.append("the scene could not be read for the pictures: %s: %s" % (type(e).__name__, e))
    if pictures:
        looks["before"] = urdf_scene.look(world, model.link_poses(), warnings, look)
    film = urdf_scene.Film(world, request["video"], duration, warnings) if request.get("video") else None
    if film is not None:
        film.watch(simulated, model.link_poses)
    # The poses a PartCAD that draws the run itself asks for instead of
    # pictures, frame by frame as PhysX steps ('urdf_scene.Feed').
    grounded = request.get("ground", True) is not False
    poses_feed = urdf_scene.Feed(world, request, timestep, gravity, duration, grounded)
    poses_feed.watch(simulated, model.link_poses, model.joint_values)

    trace = []
    interval = duration / (samples + 1) if samples > 0 else None
    next_sample = interval
    guard = urdf_scene.Guard(request, planned, ENGINE, started)
    steps = 0
    while steps < planned:
        if steps:
            applied = lift()
        remember_velocities(model)
        scene.step()
        steps += 1
        simulated = steps * timestep
        if loads and before_loads is None:
            before_loads = body_loads(model, model.link_poses(), timestep, gravity, buoyancy, applied)
        broken = model.finite()
        if broken is not None:
            raise urdf_scene.Diverged(
                "%s's simulation diverged at t = %g s: the state of '%s' is not a finite number. A smaller"
                " 'timestep' and a mass or an inertia that is not near zero are the usual remedies"
                % (ENGINE, simulated - timestep, world.body(broken))
            )
        guard.check(steps, simulated, duration)
        if film is not None:
            film.watch(simulated, model.link_poses)
        poses_feed.watch(simulated, model.link_poses, model.joint_values)
        if next_sample is not None and simulated >= next_sample - urdf_scene.FRAME_SLACK and len(trace) < samples:
            trace.append(snapshot(model, simulated, timestep, gravity, buoyancy, applied, loads))
            next_sample += interval

    if loads and before_loads:
        for body, said in before_loads.items():
            if body in before["bodies"]:
                before["bodies"][body].update(said)
    after = snapshot(model, simulated, timestep, gravity, buoyancy, applied, loads)
    if pictures:
        looks["after"] = urdf_scene.look(world, model.link_poses(), warnings, look)

    result = {
        "success": True,
        "before": before,
        "after": after,
        "simulator": "sapien",
        "engine": "physx",
        "version": getattr(sapien, "__version__", None),
        "physx": _physx_version(sapien),
        "duration": duration,
        "timestep": timestep,
        "steps": steps,
        "solver": {"position_iterations": iterations[0], "velocity_iterations": iterations[1]},
        "gravity": [float(v) for v in gravity],
        "units": "mm",
    }
    notes.append("gravity %s m/s^2, from %s" % ([round(v, 6) for v in gravity], gravity_from))
    if medium:
        result["medium"] = {key: medium.get(key) for key in ("material", "density", "viscosity") if key in medium}
    if trace:
        result["samples"] = trace
    if loads and world.parts:
        result["parts"] = world.parts
    drawn = urdf_scene.take_snapshots(path, pictures, looks, warnings)
    if drawn:
        result["snapshots"] = drawn
    if film is not None:
        recorded = film.record(path, guard.deadline, warnings)
        if recorded:
            result["video"] = recorded
    if poses_feed.problem:
        warnings.append(poses_feed.problem)
    # The scene PhysX was started with, kept for 'pc qual sim export -t urdf'.
    urdf_scene.keep(request, scene_file, warnings)
    if warnings:
        result["warnings"] = warnings
    if notes:
        result["notes"] = notes
    return result
