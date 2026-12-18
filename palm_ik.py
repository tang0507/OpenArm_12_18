"""Solve a single OpenArm right palm target without Isaac Sim or ROS."""
import argparse
import numpy as np
from OpenArm_Handoff.sim_reference.check_kinematics import (
    kinematics, rotation, rotation_error, solve,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("xyz", type=float, nargs="*", help="world X Y Z in mm")
    target = np.array(parser.parse_args().xyz or [352., -380., 522.8])
    if target.size != 3 or not np.isfinite(target).all():
        parser.error("Specify three finite coordinates in mm")
    orientation = rotation([0, 0, 1], -np.pi/2)
    seed = np.deg2rad([56., 47., -84., 31., -85., 28., -20.])
    joints = solve(0, target/1000, orientation, seed)
    if joints is None:
        parser.error("此初始角度下 IK 未收斂，請試試靠近原目標的位置。")
    position, actual, _ = kinematics(0, joints)
    print("掌心目標 (world, mm)", target)
    print("J1–J7 (deg)", np.round(np.rad2deg(joints), 5))
    print("正運動學回算 (mm)", np.round(position*1000, 5))
    print("位置誤差 (mm)", round(np.linalg.norm(position*1000-target).item(), 7))
    print("姿態誤差 (deg)", round(np.rad2deg(np.linalg.norm(rotation_error(actual, orientation))).item(), 7))


if __name__ == "__main__":
    main()
