"""Live, simulation-only OpenArm. Run with the bundled Isaac Sim Python."""
import json
import math
import signal
from pathlib import Path
import sys
import traceback

from isaacsim import SimulationApp

stop_requested = False
folder = Path(sys.argv[1]).resolve()
headless = '--headless' in sys.argv
dls = '--dls' in sys.argv
benchmark = '--benchmark' in sys.argv
sys.argv = sys.argv[:1]
app = SimulationApp(dict(
    headless=headless, enable_crashreporter=False, multi_gpu=False,
    width=960, height=720, window_width=1200, window_height=900,
    extra_args=['--/app/settings/persistent=0', '--/app/file/ignoreUnsavedStage=1',
                '--/app/runLoops/main/rateLimitEnabled=true',
                '--/app/runLoops/main/rateLimitFrequency=60']))


def scene(cfg, guard):
    import omni.usd
    import numpy as np
    from collision_guard import PLATFORM_CENTER, PLATFORM_SIZE, bounds, box
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
    from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics as P

    options = URDFImporterConfig(
        urdf_path=str(folder / 'OpenArm.urdf'), usd_path=str(folder),
        merge_fixed_joints=True, fix_base=True, run_asset_transformer=False,
        run_multi_physics_conversion=False, allow_self_collision=True,
        merge_mesh=False, collision_type="Convex Hull")
    usd = URDFImporter(options).import_urdf()
    ctx = omni.usd.get_context()
    stage = ctx.get_stage()
    if not stage.DefinePrim('/OpenArm', 'Xform').GetReferences().AddReference(usd):
        raise RuntimeError(f'Cannot reference imported OpenArm: {usd}')
    scene = P.Scene.Define(stage, '/Physics')
    scene.CreateGravityMagnitudeAttr(0.0)
    api = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    api.CreateTimeStepsPerSecondAttr(240)
    api.CreateEnableGPUDynamicsAttr(False)
    api.CreateBroadphaseTypeAttr('MBP')
    art = PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath('/OpenArm/Geometry'))
    art.CreateEnabledSelfCollisionsAttr(True)
    art.CreateSolverPositionIterationCountAttr(16)
    starts = {name: angle for side in cfg.values()
              for name, angle in zip(side['names'], side['initial'])}
    adjacent = set()
    # Check geometry after importer mirroring and fixed-link merging.
    remaining = {name: list(parts) for name, parts in guard.shapes.items()}
    transforms = UsdGeom.XformCache()
    for p in stage.Traverse():
        if p.HasAPI(P.CollisionAPI):
            body = p
            while body and not body.HasAPI(P.RigidBodyAPI):
                body = body.GetParent()
            if not body or not P.CollisionAPI(p).GetCollisionEnabledAttr().Get():
                raise RuntimeError(f'Invalid collider {p.GetPath()}')
            if p.IsA(UsdGeom.Mesh) and P.MeshCollisionAPI(p).GetApproximationAttr().Get() == 'convexHull':
                points = np.asarray(UsdGeom.Mesh(p).GetPointsAttr().Get())
            elif p.IsA(UsdGeom.Cube):
                points = box(UsdGeom.Cube(p).GetSizeAttr().Get())
            else:
                raise RuntimeError(f'Unexpected collision type {p.GetPath()}')
            matrix = np.asarray(transforms.ComputeRelativeTransform(p, body)[0])
            actual = bounds(points @ matrix[:3, :3] + matrix[3, :3])
            expected = remaining[body.GetName()]
            for i, part in enumerate(expected):
                if np.allclose(actual, part, atol=1e-5, rtol=0):
                    expected.pop(i)
                    break
            else:
                raise RuntimeError(f'Collider mismatch {p.GetPath()} {actual}')
            contact = PhysxSchema.PhysxCollisionAPI.Apply(p)
            contact.CreateContactOffsetAttr(.001)
            contact.CreateRestOffsetAttr(0.)

        if p.IsA(P.RevoluteJoint):
            joint = P.Joint(p)
            parent, = joint.GetBody0Rel().GetTargets()
            child, = joint.GetBody1Rel().GetTargets()
            adjacent.add((parent.name, child.name))
            # Only the two rigid bodies directly connected by this hinge.
            joint.CreateCollisionEnabledAttr(False)
            pairs = P.FilteredPairsAPI.Apply(stage.GetPrimAtPath(parent))
            pairs.CreateFilteredPairsRel().AddTarget(child)
            # USD angular attributes use degrees. Tensor APIs below use radians.
            angle = math.degrees(starts.get(p.GetName(), 0.))
            drive = P.DriveAPI.Apply(p, 'angular')
            drive.CreateTypeAttr('acceleration')
            drive.CreateStiffnessAttr(6400.)
            drive.CreateDampingAttr(160.)
            drive.CreateTargetPositionAttr(angle)
            PhysxSchema.JointStateAPI.Apply(p, 'angular').CreatePositionAttr(angle)

    UsdLux.DomeLight.Define(stage, '/Sky').CreateIntensityAttr(650.)
    sun = UsdLux.DistantLight.Define(stage, '/Key')
    sun.CreateIntensityAttr(1700.)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(25., -40., -35.))
    if not guard.lab:
        floor = UsdGeom.Cube.Define(stage, '/Platform')
        floor.CreateSizeAttr(1.)
        floor.AddTranslateOp().Set(Gf.Vec3d(*PLATFORM_CENTER))
        floor.AddScaleOp().Set(Gf.Vec3f(*PLATFORM_SIZE))
        platform = P.CollisionAPI.Apply(floor.GetPrim())
        platform.CreateCollisionEnabledAttr(True)
        floor.CreateDisplayColorAttr([Gf.Vec3f(.23, .29, .36)])
    if (any(remaining.values()) or adjacent != guard.adjacent or
            not art.GetEnabledSelfCollisionsAttr().Get() or (not guard.lab and not platform.GetCollisionEnabledAttr().Get())):
        raise RuntimeError('Incomplete PhysX collision model or incorrect hinge exclusions')
    count = sum(map(len, guard.shapes.values()))
    print(f'Collision audit: self=True floor=True adjacent={len(adjacent)} '
          f'matched shapes={count}', flush=True)
    print('Fixed environment:', 'lab table + plate' if guard.lab else 'platform', flush=True)
    if not headless:
        from omni.kit.viewport.utility import get_active_viewport
        camera = UsdGeom.Camera.Define(stage, '/OpenArmView')
        camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(1.48, -.82, .98), Gf.Vec3d(.08, -.06, .46),
            Gf.Vec3d(0, 0, 1)).GetInverse())
        camera.CreateClippingRangeAttr(Gf.Vec2f(.01, 20.))
        camera.CreateFocalLengthAttr(32.)
        get_active_viewport().camera_path = '/OpenArmView'
    for _ in range(5):
        app.update()


def run():
    import omni.kit.app
    import omni.timeline
    mgr = omni.kit.app.get_app().get_extension_manager()
    for ext in ('isaacsim.ros2.bridge', 'isaacsim.asset.importer.urdf', 'omni.physics.tensors'):
        mgr.set_extension_enabled_immediate(ext, True)
        if not mgr.is_extension_enabled(ext):
            raise RuntimeError(f'Cannot enable {ext}')
    import omni.physics.core
    import omni.physics.tensors as tensors
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    if dls:
        from dls_guard import DlsAdapter as Adapter
    else:
        from isaac_ros_adapter import Adapter

    cfg = json.loads((folder / 'arms.json').read_text())
    from collision_guard import CollisionGuard
    import numpy as np
    guard = CollisionGuard(folder, cfg)
    initial = {s: np.array(c['initial']) for s, c in cfg.items()}
    error = guard.check(initial, {})
    if error:
        raise RuntimeError(error)
    scene(cfg, guard)
    if benchmark:
        # Tensor feedback comes from PhysX directly. No headless USD repaint.
        import carb
        carb.settings.get_settings().set_bool('/physics/updateToUsd', False)
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    for _ in range(8):
        app.update()
    sim = tensors.create_simulation_view('numpy', stage_id=omni.usd.get_context().get_stage_id(), backend='physx')
    arm = sim.create_articulation_view('/OpenArm/Geometry/world')
    if arm.count != 1:
        raise RuntimeError('Expected one live OpenArm articulation')
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Adapter(arm, cfg, guard)
    physics = omni.physics.core.get_physics_simulation_interface()
    sub = physics.subscribe_physics_on_step_events(pre_step=False, order=0, on_update=node.step)
    try:
        if benchmark:
            if not (headless and dls):
                raise ValueError('Invalid benchmark configuration')
            import time
            import omni.physx
            simulation = omni.physx.get_physx_simulation_interface()
            while not stop_requested and rclpy.ok() and timeline.is_playing():
                start = time.monotonic()
                node.guard()
                previous = node.tick
                simulation.simulate(1./240., node.now)
                simulation.fetch_results()
                if node.failure:
                    raise node.failure
                if node.tick != previous + 1:
                    raise RuntimeError('Expected exactly one physics step')
                rclpy.spin_once(node, timeout_sec=0.)
                # Pace accelerated physics to leave time for the ROS round trip.
                # Keep the lab timing comparison at or below real time so one
                # host scheduling delay cannot consume several physics ticks.
                pace = 1./240. if guard.lab else .0015
                time.sleep(max(0., pace - (time.monotonic()-start)))
                if guard.lab:
                    # Process any trajectory that arrived while the headless
                    # loop was sleeping, before advancing the next physics tick.
                    rclpy.spin_once(node, timeout_sec=0.)
            return
        while not stop_requested and app.is_running() and rclpy.ok() and not timeline.is_stopped():
            app.update()
            if node.failure:
                raise node.failure
            if not timeline.is_playing():
                node.pause()
            if dls:
                node.watch()
            rclpy.spin_once(node, timeout_sec=0.0)
            node.guard()
    finally:
        sub = None
        node.destroy_node()
        rclpy.try_shutdown()
        timeline.stop()


if __name__ == '__main__':
    def exit_loop(*_):
        global stop_requested
        stop_requested = True
    signal.signal(signal.SIGINT, exit_loop)
    signal.signal(signal.SIGTERM, exit_loop)
    try:
        run()
    except KeyboardInterrupt:
        pass
    except Exception:
        traceback.print_exc()
        app.close(exit_code=1)
        raise
    app.close()
