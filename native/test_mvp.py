"""Run the native entry point used by Studio; verify outcomes, not just file creation."""
import json
import math
import pathlib
import subprocess
import sys
import tempfile

exe = sys.argv[1]
straight = [(0, 0), (25, 0)]
curve = [(0, 0), (7, 0), (14, 1), (20, 4), (25, 8)]

def run(root, name, points, obstacles=(), fault="none", valid=True):
    source = root / (name + ".map")
    output = root / (name + ".json")
    source.write_text("\n".join(["ROS2DriveScenarioV1", str(len(points)),
        *(" ".join(map(str, p)) for p in points), str(len(obstacles)),
        *(" ".join(map(str, o)) for o in obstacles)]))
    p = subprocess.run([exe, "--mvp", "--map", str(source), "--fault", fault,
                        "--steps", "1500", "--output", str(output)], capture_output=True, text=True)
    if not valid:
        assert p.returncode != 0, name
        return
    assert p.returncode == 0, p.stderr
    data = json.loads(output.read_text())
    frames = data["frames"]
    assert 0 < len(frames) <= 1500
    assert all(math.isfinite(f["tracking_error_m"]) and math.isfinite(f["speed"]) for f in frames)
    assert all(abs(f["steering"]) <= .55 + 1e-6 for f in frames)
    assert all(abs(b["steering"]-a["steering"]) <= .9*.05+1e-6 for a,b in zip(frames,frames[1:]))
    assert frames[-1]["speed"] < .05
    return frames

with tempfile.TemporaryDirectory() as temp:
    root = pathlib.Path(temp)
    for name, points, obstacles in [("straight",straight,()),("curve",curve,()),
                                     ("roadside",straight,[(15,5,1)])]:
        frames = run(root,name,points,obstacles)
        assert frames[-1]["mission_state"] == 3, name
        assert frames[-1]["goal_distance_m"] <= .6
        assert frames[-1]["safety_action"] == "REPORT_ONLY"
        assert max(f["tracking_error_m"] for f in frames) < 1
    frames = run(root,"obstacle",straight,[(15,0,1)])
    assert frames[-1]["safety_action"] == "STOP"
    assert frames[-1]["mission_state"] != 3
    assert frames[-1]["planning_reason"] == "mvp_obstacle_blocking_route"
    assert all(f["clearance_m"] > 0 for f in frames)
    assert any(f["code"] == "PLANNING_FAILED" and f["severity"] == "ERROR" for f in frames[-1]["faults"])
    for fault,code,action,severity in [("estop","EMERGENCY_STOP","EMERGENCY_STOP","FATAL"),
        ("localization","LOCALIZATION_LOST","STOP","ERROR"),
        ("obstacle-feed","PERCEPTION_TIMEOUT","STOP","ERROR")]:
        frames=run(root,fault,straight,fault=fault)
        assert frames[-1]["safety_action"] == action
        assert frames[-1]["mission_state"] != 3
        assert any(f["code"]==code and f["severity"]==severity for f in frames[-1]["faults"])
    run(root,"duplicate",[(0,0),(0,0)],valid=False)
    run(root,"closed",[(0,0),(10,0),(0,0)],valid=False)
    run(root,"short",[(0,0)],valid=False)
print("MVP: 10 native cases passed (3 arrivals, obstacle stop, 3 fault stops, 3 rejections)")
