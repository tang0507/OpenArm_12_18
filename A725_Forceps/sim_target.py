"""Run the supplied PhysX pick with a custom palm waypoint in world mm."""
import argparse
import math
import sys
import traceback

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("xyz", nargs="*", type=float, help="hold position X Y Z (mm)")
xyz = parser.parse_args().xyz or [352., -380., 522.8]
if len(xyz) != 3 or not all(map(math.isfinite, xyz)):
    parser.error("Specify three finite coordinates in mm")
x, y, z = xyz
if z <= 490.8:
    parser.error("The lift target must be above the grasp height of 490.8 mm")
sys.argv = sys.argv[:1]  # Do not pass coordinates to Kit.
import Run_Forceps as task

try:
    from Forceps_Metrics import analyze
    from Forceps_Replay import build
    import json

    print("Hold target (world mm)", xyz, flush=True)
    task.single(dict(tag="A725_Forceps", export=True, dx_mm=x-352.,
                     dy_mm=y+380., lift=z-490.8))
    results = [analyze(task.work, "A725_Forceps")]
    (task.work/"Forceps_results.json").write_text(json.dumps(results, indent=2))
    build(task.work)
    print("Finished", task.work, results[0]["minimum_visual_bottom_clearance_mm"], "mm", flush=True)
except Exception:
    traceback.print_exc()
    task.app.close(exit_code=1)
    raise
task.app.close()
