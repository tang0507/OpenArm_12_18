from pathlib import Path
import math
import sys, json, hashlib
from datetime import datetime

BASE = Path(__file__).resolve().parent
SOURCE = BASE / "model" / "openarm_right_bare.urdf"
BATCH = "--batch" in sys.argv
if BATCH:
    sys.argv.remove("--batch")
OUT = BASE / "runs" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
OUT.mkdir(parents=True, exist_ok=False)
print("OUTPUT", OUT, flush=True)
if not SOURCE.is_file():
    raise FileNotFoundError(SOURCE)

from isaacsim import SimulationApp

APP = SimulationApp({
    "headless": BATCH, "hide_ui": False, "width": 1280, "height": 800,
    "window_width": 1550, "window_height": 950, "multi_gpu": False,
    "extra_args": ["--/app/vulkan=false"],
})

import numpy as np
import omni.kit.commands
import omni.timeline
import omni.ui as ui
import omni.usd
from isaacsim.core.prims import Articulation
from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdLux, UsdPhysics

context = omni.usd.get_context()
context.new_stage()
stage = context.get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1)

ok, config = omni.kit.commands.execute("URDFCreateImportConfig")
assert ok
config.fix_base = True
config.merge_fixed_joints = True
config.import_inertia_tensor = True
config.self_collision = True
config.create_physics_scene = False
ok, root = omni.kit.commands.execute(
    "URDFParseAndImportFile", urdf_path=SOURCE.as_posix(),
    import_config=config, get_articulation_root=True,
)
assert ok and root, (ok, root)
print("IMPORTED", root, flush=True)
for prim in stage.Traverse():
    if prim.HasAPI(UsdPhysics.RigidBodyAPI):
        PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr(True)

# Exactly ten rigid bodies: the fixed mount and nine moving bodies including two J6 followers.
sys.path.insert(0,str(BASE))
from self_guard import Guard
from pxr import PhysicsSchemaTools
from omni.physx import get_physx_simulation_interface
guard=Guard(SOURCE)
art_prim=stage.GetPrimAtPath(root)
PhysxSchema.PhysxArticulationAPI.Apply(art_prim).CreateEnabledSelfCollisionsAttr(True)
actors={str(p.GetName()):p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
assert set(actors)==set(guard.bodies),list(actors)
for a,b in sorted(guard.skip):
    UsdPhysics.FilteredPairsAPI.Apply(actors[a]).CreateFilteredPairsRel().AddTarget(actors[b].GetPath())
for prim in actors.values():
    PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)
actor_paths={str(p.GetPath()):k for k,p in actors.items()}
events=[]
def on_contact(headers,data):
    for h in headers:
        a,b=(actor_paths.get(str(PhysicsSchemaTools.intToSdfPath(x))) for x in (h.actor0,h.actor1))
        if not a or not b or a==b:continue
        for i in range(h.contact_data_offset,h.contact_data_offset+h.num_contact_data):
            point=data[i]
            events.append((tuple(sorted((a,b))),float(np.linalg.norm(point.impulse)),float(point.separation)))
def read_self_contact():
    active=[e for e in events if e[1]>1e-9 or e[2]<-1e-6]
    return {"self_contact_pairs":sorted(set(e[0] for e in active)),
            "self_normal_load_n":float(sum(e[1] for e in events)/dt),
            "self_max_penetration_mm":1000*max([0.]+[-e[2] for e in events])}
contact_listener=get_physx_simulation_interface().subscribe_contact_report_events(on_contact)
print("SELF_FILTERS",sorted(guard.skip),flush=True)

scene = UsdPhysics.Scene.Define(stage, "/Physics")
scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)
physics = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
physics.CreateEnableGPUDynamicsAttr(False)
physics.CreateBroadphaseTypeAttr("MBP")
physics.CreateSolverTypeAttr("TGS")
physics.CreateEnableCCDAttr(True)
UsdLux.DomeLight.Define(stage, "/Fill").CreateIntensityAttr(750)
key = UsdLux.DistantLight.Define(stage, "/Key")
key.CreateIntensityAttr(1900)
key.AddRotateXYZOp().Set(Gf.Vec3f(320, -25, -45))
camera = UsdGeom.Camera.Define(stage, "/DemoCamera")
camera.CreateFocalLengthAttr(34)
camera.CreateClippingRangeAttr(Gf.Vec2f(0.02, 50))
camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
    Gf.Vec3d(1.7, -1.4, 0.95), Gf.Vec3d(0, 0, 0.35), Gf.Vec3d(0, 0, 1)
).GetInverse())

names = [f"right_joint_{axis}" for axis in range(1, 8)]
joints = {p.GetName(): p for p in stage.Traverse() if p.IsA(UsdPhysics.RevoluteJoint)}
bounds = {}
for name in names:
    prim = joints[name]
    joint = UsdPhysics.RevoluteJoint(prim)
    bounds[name] = (joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get())
    drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(22)
    drive.CreateDampingAttr(2)
    drive.CreateMaxForceAttr(12)
    drive.CreateTargetPositionAttr(0.0)

# The free and wall trials use identical joint commands and initial geometry.
# A no-contact replay supplies the nominal effort reference for this prototype.
from isaacsim.core.prims import RigidPrim
from pxr import UsdShade

dt = 1 / 60
physics.CreateTimeStepsPerSecondAttr(60)
probe_radius = .028
probe_height = .065
fixture = UsdGeom.Xform.Define(stage, "/ContactFixture")
capsule = UsdGeom.Capsule.Define(stage, "/ContactFixture/Forearm")
capsule.CreateRadiusAttr(probe_radius)
capsule.CreateHeightAttr(probe_height)
capsule.CreateAxisAttr("Z")
capsule.AddTranslateOp().Set(Gf.Vec3d(2, 0, 1))
capsule.CreateDisplayColorAttr([Gf.Vec3f(.93, .44, .23)])
UsdPhysics.RigidBodyAPI.Apply(capsule.GetPrim())
UsdPhysics.MassAPI.Apply(capsule.GetPrim()).CreateMassAttr(.44)
probe_api = PhysxSchema.PhysxRigidBodyAPI.Apply(capsule.GetPrim())
probe_api.CreateDisableGravityAttr(True)
probe_api.CreateLinearDampingAttr(3.0)
probe_api.CreateAngularDampingAttr(6.0)
probe_api.CreateEnableCCDAttr(True)

wall = UsdGeom.Cube.Define(stage, "/ContactFixture/Wall")
wall.CreateSizeAttr(1)
wall_position = wall.AddTranslateOp()
wall_position.Set(Gf.Vec3d(3, 0, 1))
wall_rotation = wall.AddRotateZOp()
wall_rotation.Set(0)
wall.AddScaleOp().Set(Gf.Vec3f(.025, .34, .30))
wall.CreateDisplayColorAttr([Gf.Vec3f(.21, .37, .48)])

for shape in (capsule, wall):
    UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
    settings = PhysxSchema.PhysxCollisionAPI.Apply(shape.GetPrim())
    settings.CreateContactOffsetAttr(.001)
    settings.CreateRestOffsetAttr(0)
pad_material = UsdShade.Material.Define(stage, "/ContactFixture/PadMaterial")
pad_physics = UsdPhysics.MaterialAPI.Apply(pad_material.GetPrim())
pad_physics.CreateStaticFrictionAttr(.55)
pad_physics.CreateDynamicFrictionAttr(.40)
pad_physics.CreateRestitutionAttr(0)
pad_compliance = PhysxSchema.PhysxMaterialAPI.Apply(pad_material.GetPrim())
pad_compliance.CreateCompliantContactStiffnessAttr(4500)
pad_compliance.CreateCompliantContactDampingAttr(28)
UsdShade.MaterialBindingAPI.Apply(capsule.GetPrim()).Bind(pad_material, materialPurpose="physics")
scene.CreateGravityMagnitudeAttr(0)
right_links = [
    prim for prim in stage.Traverse()
    if prim.HasAPI(UsdPhysics.RigidBodyAPI) and prim.GetName() in
    tuple(f"right_link{i}" for i in range(1,8)) + ("right_link6_bar", "right_link6_crank")
]
right_links.sort(key=lambda prim: str(prim.GetName()))
filters = [str(p.GetName()) for p in right_links]
assert all(f"right_link{i}" in filters for i in range(1,8)), filters
assert not any(any(word in str(p.GetPath()).lower() for word in ("finger","gripper","right_hand","left_joint","wrist_cam")) for p in stage.Traverse())
print("FILTERS", filters, flush=True)
probe = RigidPrim(
    str(capsule.GetPath()), reset_xform_properties=False,
    contact_filter_prim_paths_expr=[str(prim.GetPath()) for prim in right_links] + [str(wall.GetPath())],
)
physics.CreateEnableCCDAttr(True)
viewport = get_active_viewport()
viewport.camera_path = "/DemoCamera"
timeline = omni.timeline.get_timeline_interface()
import omni.physx
step_times = []
def on_physics_step(step):
    step_times.append(float(step))
step_listener = omni.physx.get_physx_interface().subscribe_physics_step_events(on_physics_step)
stage.Export(str(OUT / "Bare_Arm_Physics.usdc"))
timeline.play()
for _ in range(8):
    APP.update()
robot = Articulation(root)
robot.initialize()
probe.initialize()
assert int(robot.get_enabled_self_collisions()[0])==1
print("SELF_ENABLED",robot.get_enabled_self_collisions(),flush=True)
indices = np.array([robot.dof_names.index(name) for name in names])
right_indices = indices
print("DOFS", robot.dof_names, "controlled by name", names, flush=True)
home = np.deg2rad([0, 24, 0, 40, 0, 0, 0])
end = home.copy()
end[0] = -.55

def command(q):
    robot.set_joint_position_targets(q[None, :].astype(np.float32), joint_indices=indices)

def settle(q):
    batch = q[None, :].astype(np.float32)
    robot.set_joint_positions(batch, joint_indices=indices)
    robot.set_joint_velocities(np.zeros_like(batch), joint_indices=indices)
    command(q)
    for _ in range(18):
        APP.update()

def rotation(axis, angle):
    x, y, z = axis
    skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3) + math.sin(angle) * skew + (1 - math.cos(angle)) * (skew @ skew)

def rpy(angles):
    roll, pitch, yaw = angles
    x, y, z = np.eye(3)
    return rotation(z, yaw) @ rotation(y, pitch) @ rotation(x, roll)

from xml.etree import ElementTree

# Contact event generation and contact-force scoring are separate from estimation.
links_by_name = {str(prim.GetName()): prim for prim in right_links}
candidate_links = ("right_link3", "right_link4")
urdf_joints = {joint.find("child").get("link"): joint
               for joint in ElementTree.parse(SOURCE).findall("joint")}
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
fixture_bounds = {}
candidate_grids = {}
for name in candidate_links:
    box = cache.ComputeUntransformedBound(links_by_name[name]).ComputeAlignedRange()
    lo, hi = np.array(box.GetMin()), np.array(box.GetMax())
    fixture_bounds[name] = (lo, hi)
    grid = []
    for axis in range(3):
        other = [i for i in range(3) if i != axis]
        for face in (lo[axis], hi[axis]):
            for u in (.2, .5, .8):
                for v in (.2, .5, .8):
                    pt = (lo+hi)*.5
                    pt[axis] = face
                    pt[other] = lo[other] + np.array([u,v]) * (hi-lo)[other]
                    grid.append(pt)
    candidate_grids[name] = np.stack(grid)

estimator_chains = {}
for name in candidate_links:
    node, chain = name, []
    while node in urdf_joints:
        joint = urdf_joints[node]
        origin = joint.find("origin")
        xyz = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
        rpy_values = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
        axis = joint.find("axis")
        numbered = joint.get("name") in names
        chain.append((xyz, rpy(rpy_values),
                      np.fromstring(axis.get("xyz"), sep=" ") if numbered else None))
        node = joint.find("parent").get("link")
    estimator_chains[name] = list(reversed(chain))

def estimate_geometry(name, q):
    rotation_now, position = np.eye(3), np.zeros(3)
    pivots, axes = [], []
    for translation, orientation, axis in estimator_chains[name]:
        position = position + rotation_now @ translation
        rotation_now = rotation_now @ orientation
        if axis is not None:
            pivots.append(position.copy())
            axes.append(rotation_now @ axis)
            rotation_now = rotation_now @ rotation(axis, q[len(axes) - 1])
    points = candidate_grids[name] @ rotation_now.T + position
    jac = np.zeros((len(points), 3, 7))
    for i, (pivot, axis) in enumerate(zip(pivots, axes)):
        jac[:, :, i] = np.cross(axis, points - pivot)
    return jac

def fit_contact(q, residual):
    fits = []
    external_torque = -residual
    scale = max(np.linalg.norm(external_torque), 1e-6)
    for name in candidate_links:
        jac = estimate_geometry(name, q)
        a = jac.transpose(0, 2, 1)
        f = np.linalg.solve(jac @ a + .025**2 * np.eye(3), (jac @ external_torque)[..., None])[..., 0]
        error = np.linalg.norm(a @ f[..., None] - external_torque[None, :, None], axis=1)[:, 0] / scale
        score = error + .022 * np.linalg.norm(f, axis=1) / scale
        for i in range(len(jac)):
            fits.append((float(score[i]), name, f[i], jac[i], float(error[i])))
    fits.sort(key=lambda fit: fit[0])
    best = fits[0]
    band = [fit for fit in fits if fit[0] <= best[0] + .22]
    best_force = best[2]
    magnitude = np.linalg.norm(best_force)
    if magnitude < 1e-9:
        return best[1], False, False, np.zeros(3), np.zeros(7), best[4], 0., []
    unit = best_force / magnitude
    cosines = [float(fit[2] @ unit / max(np.linalg.norm(fit[2]), 1e-9)) for fit in band]
    segment_confident = all(fit[1] == best[1] for fit in band)
    direction_confident = best[4] < .35 and min(cosines) > .60
    # Move along the measured generalized load only if every plausible fit
    # predicts positive unloading work. The fixture normal is never read here.
    dq = external_torque / scale
    min_work = min(float(fit[2] @ (fit[3] @ dq)) for fit in band)
    can_unload = direction_confident and min_work > 0
    work_axes = [(fit[3].T @ fit[2]) / scale for fit in band]
    return best[1], segment_confident, can_unload, unit, dq, best[4], min(cosines), work_axes

def center_of(name):
    return np.array(UsdGeom.BBoxCache(Usd.TimeCode.Default(),
                    [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
                    .ComputeWorldBound(links_by_name[name]).ComputeAlignedRange().GetMidpoint())

def world_bounds(name):
    return UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]) \
        .ComputeWorldBound(links_by_name[name]).ComputeAlignedRange()

# Whole-arm geometry uses sampled link envelopes and the measured fixture pose.
lower = np.deg2rad([bounds[name][0] for name in names])
upper = np.deg2rad([bounds[name][1] for name in names])
gate_margin = .009
link_names = tuple(f"right_link{i}" for i in range(1, 8))
all_links = {str(p.GetName()): p for p in stage.Traverse() if str(p.GetName()) in link_names
             and p.HasAPI(UsdPhysics.RigidBodyAPI)}
spheres = {}
for name in link_names:
    b = cache.ComputeUntransformedBound(all_links[name]).ComputeAlignedRange()
    lo, hi = np.array(b.GetMin()), np.array(b.GetMax())
    width = hi-lo
    axis = int(np.argmax(width))
    other = np.delete(width, axis)
    radius = float(np.hypot(*other) * .53)
    offsets = np.tile((lo+hi)*.5,(4,1))
    offsets[:,axis] = np.linspace(lo[axis]+min(radius,.45*width[axis]),
                                 hi[axis]-min(radius,.45*width[axis]),4)
    spheres[name] = (offsets, radius)
for name in list(spheres):
    node, chain = name, []
    while node in urdf_joints:
        joint = urdf_joints[node]
        origin = joint.find("origin")
        xyz = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
        orientation = rpy(np.fromstring(origin.get("rpy", "0 0 0"), sep=" "))
        joint_name = joint.get("name")
        number = names.index(joint_name) if joint_name in names else None
        axis = np.fromstring(joint.find("axis").get("xyz"),sep=" ") if number is not None else None
        chain.append((xyz,orientation,number,axis))
        node = joint.find("parent").get("link")
    estimator_chains[name+"_envelope"] = list(reversed(chain))

def arm_frames(q):
    # One forward pass through the branched serial chain. Reuse common prefixes.
    result = []
    for name, (offsets,radius) in spheres.items():
        R,p,axes = np.eye(3),np.zeros(3),[]
        for translation, orientation, number, axis in estimator_chains[name+"_envelope"]:
            p = p + R @ translation
            R = R @ orientation
            if number is not None:
                axes.append((number,p,R@axis))
                R = R @ rotation(axis,q[number])
        points = offsets @ R.T + p
        J = np.zeros((len(points),3,7))
        for number,pivot,axis in axes:
            J[:,:,number] = np.cross(axis,points-pivot)
        result.append((name,points,J,radius))
    return result

def capsule_distance(points, center, direction, half_height, radius):
    delta = points-center
    nearest = np.clip(delta@direction,-half_height,half_height)
    d = delta-nearest[:,None]*direction
    norm = np.maximum(np.linalg.norm(d,axis=1),1e-6)
    return norm-radius,d/norm[:,None]

def wall_distance(points, center, normal):
    return (points-center)@normal-.0125,np.broadcast_to(normal,points.shape)

def collect_rows(q, probe_p, walls, contact, gap=.009):
    rows, min_gap = [], math.inf
    for name,p,j,r in arm_frames(q):
        if probe_p is not None and (not contact or name not in candidate_links):
            d,n = capsule_distance(p,probe_p,np.array([0.,0.,1.]),.5*probe_height,probe_radius)
            bounds_here = [(d-r,n,"person")]
        else:
            bounds_here = []
        for center, normal, only in walls:
            if only and name not in only:
                continue
            d,n = wall_distance(p,center,normal)
            bounds_here.append((d-r,n,"boundary"))
        for distances, normals, label in bounds_here:
            min_gap = min(min_gap,float(np.min(distances)))
            for dist, vector, J in zip(distances,normals,j):
                if dist < .13:
                    grad = vector@J
                    floor = -5 * max(dist-gap,0)
                    if np.linalg.norm(grad)>1e-7:
                        rows.append((grad,floor,label))
    return rows,(min_gap if math.isfinite(min_gap) else None)

def projection_qp(desired, rows, q, previous=None):
    # Solve min ||v - desired||^2/2, A v >= b using dual coordinate descent.
    # Feasibility is checked against every original constraint.
    upper_speed = np.minimum(.95,(upper-q)/dt)
    lower_speed = np.maximum(-.95,(lower-q)/dt)
    if previous is not None:
        upper_speed = np.minimum(upper_speed,previous+.18)
        lower_speed = np.maximum(lower_speed,previous-.18)
    A = np.vstack([*[item[0] for item in rows],np.eye(7),-np.eye(7)])
    b = np.r_[[item[1] for item in rows],lower_speed,-upper_speed]
    norms = np.einsum("ij,ij->i",A,A)
    v = desired.copy()
    dual = np.zeros(len(A))
    for _ in range(64):
        update_norm = 0.
        for k,row in enumerate(A):
            change = max(0.,dual[k]+(b[k]-row@v)/norms[k])-dual[k]
            if change:
                dual[k] += change
                v += change*row
                update_norm = max(update_norm, abs(change)*math.sqrt(norms[k]))
        error = float(np.max(b-A@v))
        if error < .0005 and update_norm < .001:
            break
    return v,error

# The simulator places the test fixture. The controller never receives its pose.
# Only avoid_qp uses a surveyed, stationary obstacle. Retreat reads fixed planes.
layout=json.loads((BASE/"simulation_layout.json").read_text(encoding="utf-8-sig"))
fixture_center=np.array(layout["test_surrogate_m"],dtype=float)
known_center=np.array(layout["surveyed_obstacle_m"],dtype=float)
front_center=np.array(layout["front_wall_m"],dtype=float)
direction=np.array(layout["toward_wall"],dtype=float)
direction/=np.linalg.norm(direction)
front_geometry=(front_center,-direction,None)
rear_point=np.array(layout["virtual_retreat_limit_m"],dtype=float)
settle(home)

rear = UsdGeom.Cube.Define(stage,"/ContactFixture/SterileBoundary")
rear.CreateSizeAttr(1)
rear_translate=rear.AddTranslateOp()
rear_translate.Set(Gf.Vec3d(3,0,1))
rear_rotation=rear.AddRotateZOp()
rear_rotation.Set(math.degrees(math.atan2(direction[1],direction[0])))
rear.AddScaleOp().Set(Gf.Vec3f(.025,.28,.22))
rear.CreateDisplayColorAttr([Gf.Vec3f(.67,.30,.72)])
rear.CreateDisplayOpacityAttr([.36])
camera.GetPrim().GetAttribute("xformOp:transform").Set(Gf.Matrix4d().SetLookAt(
    Gf.Vec3d(1.25,-1.48,1.02),Gf.Vec3d(*fixture_center),Gf.Vec3d(0,0,1)
).GetInverse())
camera.GetFocalLengthAttr().Set(41)

def capture(force_view, name):
    if force_view:
        capture_viewport_to_file(viewport,str(OUT/name))

def profile(frame):
    a=np.clip(frame/135,0,1)
    return a*a*(3-2*a)

def obstacle_clearance(q, obstacle):
    return collect_rows(q,obstacle,[],False)[1]

# Generate a small elbow waypoint for the reported narrow corridor.
# The two sweep endpoints are preserved when a clear route is found.
avoid_end = end.copy()
avoid_end[0]=-1.27
q0=home.copy()
route_end = avoid_end.copy()
def path_pose(a, middle):
    offset = middle - (q0+route_end)*.5
    first = q0 + offset
    last = route_end + offset
    if a < .28:
        return q0 + a/.28*(first-q0)
    if a < .73:
        return first + (a-.28)/.45*(last-first)
    return last + (a-.73)/.27*(route_end-last)

route_candidates=[]
for j2 in (-.90,-.65,-.40,-.20,.20,.40,.65,.90):
    for j4 in (-.65,-.38,0.,.38,.65):
        waypoint=(q0+avoid_end)*.5
        waypoint[1]+=j2
        waypoint[3]+=j4
        waypoint=np.clip(waypoint,lower,upper)
        clearances=[]
        for a in np.linspace(0,1,21):
            q = path_pose(a, waypoint)
            clearances.append(obstacle_clearance(q,known_center))
        route_candidates.append((min(clearances),waypoint.copy()))
route_score,waypoint=max(route_candidates,key=lambda v:v[0])
print("QP_ROUTE",route_score,waypoint.tolist(),flush=True)

window=ui.Window("OpenArm | 7-axis QP | Self collision ON",width=520,height=178)
with window.frame:
    with ui.VStack(spacing=7):
        title=ui.Label("Calibrating",height=26)
        status=ui.Label("",height=24)
        readings=ui.Label("",height=24)
        replay=[False]
        ui.Button("Repeat trials",height=30,clicked_fn=lambda:replay.__setitem__(0,True))

def reset(case):
    probe.set_world_poses(np.array([[2.,0.,1.]],dtype=np.float32),
                          np.array([[1.,0.,0.,0.]],dtype=np.float32))
    probe.set_velocities(np.zeros((1,6),dtype=np.float32))
    wall_position.Set(Gf.Vec3d(3,0,1))
    rear_translate.Set(Gf.Vec3d(3,0,1))
    settle(home)
    if case!="calibration" and not case.startswith("self_"):
        probe.set_world_poses(fixture_center[None,:].astype(np.float32))
    if case.startswith("wall"):
        wall_position.Set(Gf.Vec3d(*front_center))
        wall_rotation.Set(math.degrees(math.atan2(direction[1],direction[0])))
    for _ in range(8):
        APP.update()

def measured_effort():
    return robot.get_measured_joint_efforts(joint_indices=right_indices)[0].astype(float)

def run(case, reference=None):
    reset(case)
    title.text=case.replace("_"," ").title()
    trigger=None
    decision="Approach"
    efforts,trace=[],[]
    past=[]
    residual_filter=np.zeros(7)
    count=0
    command_q=q0.copy()
    previous=np.zeros(7)
    hold=None
    fit=None
    rear_planes=[]
    force_photo=False
    frames=285 if case.startswith("avoid") else 185
    guard.warm.clear()
    for frame in range(frames):
        if not APP.is_running():
            raise SystemExit
        q = robot.get_joint_positions(joint_indices=right_indices)[0].astype(float)
        if case.startswith("avoid"):
            a=profile(frame*.65)
            straight=q0+a*(route_end-q0)
            mid = path_pose(a, waypoint)
            goal=mid if case=="avoid_qp" else straight
        else:
            goal=q0+profile(frame)*(end-q0)
        # All environmental inputs for control are fixed in the simulation layout.
        gap=None
        infeasible=False
        unload_progress=None
        self_rows,(self_gap,self_pair)=guard.evaluate(q)
        if case=="avoid_qp":
            rows,gap=collect_rows(q,known_center,[],False)
            velocity,err=projection_qp(5*(goal-command_q),rows+self_rows,q,previous)
            infeasible=err>.002
            if infeasible: velocity=np.zeros(7)
            command_q=np.clip(command_q+dt*velocity,lower,upper)
            previous=velocity
            decision="Whole-arm avoidance QP"
        elif trigger is not None:
            goal=hold.copy()
            if fit[2] and decision!="Protective hold":
                desired=.43*fit[4]
                rows,gap=collect_rows(q,None,([front_geometry] if case.startswith("wall_") else [])+rear_planes,True)
                # Test a common minimum unloading velocity for the candidate set.
                rows += [(v,.17,"unload") for v in fit[7]]
                velocity,err=projection_qp(desired,rows+self_rows,q)
                infeasible=err>.002
                unload_progress=min((float(v@velocity) for v in fit[7]),default=0.)
                if infeasible or unload_progress<.16:
                    decision="Protective hold"
                    hold=q.copy()
                    goal=hold
                elif frame-trigger<28:
                    goal=np.clip(command_q+dt*velocity,lower,upper)
                    decision="Torque-guided QP unload"
                else:
                    hold=command_q.copy()
                    goal=hold
                    decision="Unload complete"
            command_q=goal
        else:
            # Deliberate occlusion injection for contact trials: the arm continues
            # its calibrated sweep until effort detects unmodelled contact.
            # Use the same self constraints in the no-contact baseline and every direct sweep.
            wanted=(goal-command_q)/dt
            if any(a@wanted<b-1e-7 for a,b,_ in self_rows):
                v,err=projection_qp(wanted,self_rows,q)
                infeasible=err>.002
                command_q=q.copy() if infeasible else np.clip(command_q+dt*v,lower,upper)
                decision="Self constraint"
            else:
                command_q=goal
        if self_gap<=1e-6:
            command_q=q.copy()
            decision="Self protective hold"
            infeasible=True
        target_sent=command_q.copy()
        command(target_sent)
        events.clear()
        n_before=len(step_times)
        APP.update()
        if len(step_times)-n_before != 1 or abs(step_times[-1]-dt)>1e-6:
            raise RuntimeError(f"Expected one 60 Hz physics step. Observed {len(step_times)-n_before}: {step_times[-3:]}")
        sensed=robot.get_joint_positions(joint_indices=right_indices)[0].astype(float)
        surrogate_p,surrogate_q=probe.get_world_poses()
        tau=measured_effort()
        efforts.append(tau)
        comparing=case in ("wall_escape","wall_blocked","unmapped") and trigger is None
        r=tau-reference[frame] if comparing else np.zeros(7)
        residual_filter=.60*r+.40*residual_filter
        past=(past+[r])[-2:]
        residual=float(np.linalg.norm(residual_filter))
        if comparing:
            count=count+1 if residual>.035 else 0
            if count>=2:
                trigger=frame
                hold=robot.get_joint_positions(joint_indices=right_indices)[0].astype(float)
                command_q=hold.copy()
                fit=fit_contact(hold,np.mean(past,axis=0))
                decision="Contact confirmed" if fit[2] else "Protective hold"
                if case=="wall_blocked":
                    # Forbidden region for elbow/upper arm at the back of the gap.
                    # A preconfigured virtual limit on recovery only. No force applied.
                    rear_planes=[(rear_point,direction,tuple(candidate_links))]
                    rear_translate.Set(Gf.Vec3d(*rear_point))
        force=probe.get_contact_force_matrix(dt=dt)[0]
        contact=float(np.max(np.linalg.norm(force[:-1],axis=1)))
        wall_force=float(np.linalg.norm(force[-1]))
        status.text=decision
        signal=f"{residual:.3f} Nm" if comparing else "off"
        readings.text=f"Residual {signal}   |   Fixture force {contact:.2f} N"
        trace.append({**read_self_contact(),"self_gap_bound_m":self_gap,"self_closest":self_pair,
                      "frame":frame,"arm_force_n":contact,"wall_force_n":wall_force,
                      "torque_residual_nm":residual if comparing else None,
                      "tau_nm":tau.tolist(), "target_rad":target_sent.tolist(),"q_before_rad":q.tolist(),
                      "time_s":(frame+1)*dt,"surrogate_xyz":surrogate_p[0].tolist(),
                      "surrogate_wxyz":surrogate_q[0].tolist(),"peak_link":filters[int(np.argmax(np.linalg.norm(force[:-1],axis=1)))] if contact>1e-6 else None,
                      "qp_min_distance_m":gap,"qp_infeasible":infeasible,
                      "candidate_unload_velocity":unload_progress,"q_rad":sensed.tolist(),"state":decision})
        if not force_photo and (trigger is not None and frame>=trigger+6 or case=="avoid_qp" and frame==116 or case=="avoid_straight" and contact>.5):
            capture(True,f"integrated_{case}.png")
            force_photo=True
    impact=[r["frame"] for r in trace if r["arm_force_n"]>.5]
    report={"self_contact_frames":sum(bool(r["self_contact_pairs"]) for r in trace),
            "min_self_bound_m":min(r["self_gap_bound_m"] for r in trace),"frame_count":len(trace),"steps_per_sample":1,
            "peak_link":max(trace,key=lambda x:x["arm_force_n"])["peak_link"],
            "peak_arm_force_n":max(r["arm_force_n"] for r in trace),
            "peak_wall_force_n":max(r["wall_force_n"] for r in trace),
            "frames_over_half_n":len(impact),"first_contact":min(impact,default=None),
            "trigger_frame":trigger,"final_mean_force_n":float(np.mean([r["arm_force_n"] for r in trace[-20:]])),
            "unload_commanded":any(r["state"]=="Torque-guided QP unload" for r in trace),
            "protective_hold":any(r["state"]=="Protective hold" for r in trace),
            "minimum_modeled_distance_m":min((r["qp_min_distance_m"] for r in trace if r["qp_min_distance_m"] is not None),default=None),
            "final_joint_error_to_avoid_goal_deg":float(np.linalg.norm(np.rad2deg(sensed-route_end))) if case.startswith("avoid") else None}
    if fit is not None:
        report.update(best_link=fit[0],unique_link=fit[1],candidate_consensus=fit[2],
                      best_relative_error=fit[5],min_cosine=fit[6],unload_direction_joint=fit[4].tolist())
    print("INTEGRATED_TRIAL",case,json.dumps(report),flush=True)
    return np.stack(efforts),trace,report

def self_trial(case):
    # Both comparison arms keep PhysX self collision enabled. Only the self-distance QP is bypassed in the positive control.
    reset(case)
    guard.warm.clear()
    title.text=case.replace("_"," ").title()
    column=case.startswith("self_column")
    guarded=case.endswith("_qp")
    dest=np.deg2rad([0,0,-64,40,0,0,0] if column else [0,24,0,139.90,0,0,0])
    camera.GetPrim().GetAttribute("xformOp:transform").Set(Gf.Matrix4d().SetLookAt(
        Gf.Vec3d(1.05,-1.25,.90) if column else Gf.Vec3d(1.0,-1.3,.90),
        Gf.Vec3d(0,-.12,.44) if column else Gf.Vec3d(.04,-.25,.57),
        Gf.Vec3d(0,0,1)).GetInverse())
    traj=[]
    cmd=q0.copy()
    previous=np.zeros(7)
    touched=False
    image_taken=False
    for frame in range(305):
        if not APP.is_running():raise SystemExit
        q=robot.get_joint_positions(joint_indices=right_indices)[0].astype(float)
        rows,(gap,pair)=guard.evaluate(q)
        goal=q0+profile(frame*135/215)*(dest-q0)
        desired=5*(goal-cmd)
        free,err0=projection_qp(desired,[],q,previous)
        v,err=projection_qp(desired,rows if guarded else [],q,previous)
        changed=bool(np.max(abs(v-free))>1e-6)
        if touched or err>.002 or (guarded and gap<1e-6):
            cmd=q.copy()
            v=np.zeros(7)
            status.text="Hold"
        else:
            cmd=np.clip(cmd+dt*v,lower,upper)
            status.text="Self-distance QP" if guarded else "PhysX only"
        previous=v
        command(cmd)
        events.clear()
        before=len(step_times)
        APP.update()
        assert len(step_times)==before+1 and abs(step_times[-1]-dt)<1e-6
        contact=read_self_contact()
        q1=robot.get_joint_positions(joint_indices=right_indices)[0].astype(float)
        traj.append(dict(frame=frame,q_before_rad=q.tolist(),target_rad=cmd.tolist(),q_rad=q1.tolist(),
                         self_gap_bound_m=gap,self_closest=pair,changed=changed,qp_violation=max(0.,err),
                         time_s=(frame+1)*dt,**contact))
        readings.text=f"Self gap bound {1000*gap:.2f} mm | Load {contact['self_normal_load_n']:.3f} N"
        if contact["self_contact_pairs"]:touched=True
        if not image_taken and (touched or frame==292):
            capture(True,case+".png")
            image_taken=True
        if touched:break
    _,(last,last_pair)=guard.evaluate(q1)
    info={"frames":len(traj),"self_qp":guarded,"physics_enabled":True,"desired_end_rad":dest.tolist(),
          "min_gap_bound_m":min(last,min(r["self_gap_bound_m"] for r in traj)),
          "last_gap_bound_m":last,"last_pair":last_pair,"first_contact_frame":frame if touched else None,
          "contact_pairs":traj[-1]["self_contact_pairs"],
          "peak_self_normal_load_n":max(x["self_normal_load_n"] for x in traj),
          "peak_self_penetration_mm":max(x["self_max_penetration_mm"] for x in traj),
          "steps_limited":sum(x["changed"] for x in traj),
          "qp_violation_peak":max(x["qp_violation"] for x in traj)}
    print("SELF_TRIAL",case,json.dumps(info),flush=True)
    # Immediately remove the drive target after the diagnostic's first contact.
    command(q1)
    for _ in range(3):APP.update()
    return info,traj

def experiment():
    camera.GetPrim().GetAttribute("xformOp:transform").Set(Gf.Matrix4d().SetLookAt(
        Gf.Vec3d(1.25,-1.48,1.02),Gf.Vec3d(*fixture_center),Gf.Vec3d(0,0,1)).GetInverse())
    ref,baseline,_=run("calibration")
    (OUT/"baseline.json").write_text(json.dumps(baseline,allow_nan=False),encoding="utf-8")
    output={"source_sha256":hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            "layout_sha256":hashlib.sha256((BASE/"simulation_layout.json").read_bytes()).hexdigest(),
            "model":"OpenArm v2 right arm only / no end effector","joints":names,
            "dt":dt,"force_links":filters,"waypoint_rad":waypoint.tolist(),
            "model_sha256":hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
            "fixture_center_m":fixture_center.tolist(),"front_wall_m":front_center.tolist(),
            "wall_normal":(-direction).tolist(),"modeled_arm":list(spheres),"avoid_route_preview_min_m":route_score,
            "scene":"Isaac Sim rigid-body surrogate with compliant contact. Gravity disabled.",
            "occlusion_injection":"No camera. Only avoid_qp reads a static obstacle map. No test capsule pose or contact force is used for feedback.",
            "blocked_case":"Fixed virtual restriction for recovery only (purple), no physical rear wall.",
            "cases":{}}
    history={}
    for case in ("avoid_straight","avoid_qp","unmapped","wall_escape","wall_blocked"):
        _,history[case],output["cases"][case]=run(case,ref)
        (OUT/"integrated_control_report.json").write_text(json.dumps(output,indent=2,allow_nan=False),encoding="utf-8")
        (OUT/"integrated_control_trace.json").write_text(json.dumps(history,indent=2,allow_nan=False),encoding="utf-8")
    stats={"guard_sha256":hashlib.sha256((BASE/"self_guard.py").read_bytes()).hexdigest(),
           "enabled":bool(robot.get_enabled_self_collisions()[0]),"actors":guard.bodies,
           "adjacent":sorted(guard.adjacent),"wrist_exceptions":sorted(guard.skip-guard.adjacent),
           "pairs":guard.pairs,"margin_m":guard.margin,"tracking_allowance_m":guard.tracking_allowance,"cutoff_m":guard.active,
           "baseline_contacts":sum(bool(x["self_contact_pairs"]) for x in baseline),"tests":{}}
    self_traces={}
    for name in ("self_column_raw","self_column_qp","self_fold_raw","self_fold_qp"):
        stats["tests"][name],self_traces[name]=self_trial(name)
        (OUT/"self_report.json").write_text(json.dumps(stats,indent=2,allow_nan=False),encoding="utf8")
        (OUT/"self_trace.json").write_text(json.dumps(self_traces,allow_nan=False),encoding="utf8")
    output["rear_boundary_m"]=rear_point.tolist()
    output["spheres"]={k:{"centers":p.tolist(),"radius":float(r)} for k,(p,r) in spheres.items()}
    (OUT/"integrated_control_report.json").write_text(json.dumps(output,indent=2,allow_nan=False),encoding="utf-8")
    title.text="Complete | PhysX self collision ON | 34 pairs"
    status.text="Repeat trials to replay"
    readings.text="Self collision ON   |   Orange: surrogate   |   Purple: recovery limit"
    print("INTEGRATED_COMPLETE",flush=True)

experiment()
while not BATCH and APP.is_running():
    if replay[0]:
        replay[0]=False
        experiment()
    APP.update()
contact_listener=None
step_listener=None
timeline.stop()
for _ in range(4):
    APP.update()
APP.close()





