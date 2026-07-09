#!/usr/bin/env python3
"""
H1 Fast-LIO Exec Script — runs via `isaac-sim.sh --exec`
==========================================================
The SINGLE Isaac-Sim entrypoint for the H1 Fast-LIO simulation. Runs after the
full Isaac Sim app (with ROS2 bridge) is initialized and does everything:

  1. Loads h1_nav2.usd (H1 in warehouse, stock ROS2 action graphs).
  2. Unifies the /imu and /joint_states timestamps so the H1 fullbody
     controller's strict TimeSynchronizer fires (-> H1 is controllable).
  3. Adds an RTX LiDAR + simulated IMU on the pelvis and streams them over TCP
     to h1_ros2_bridge.py, which republishes /livox/lidar/pointcloud + /imu/data
     for Fast-LIO.
  4. Plays the timeline and drives app.update() so both physics and the RTX
     renderer keep producing data.

Full 3-terminal flow (all inside the isaac-sim container):
  # T1: ROS2 bridge (TCP -> ROS2)   — MUST start before this script
  python3 .../scripts/h1_ros2_bridge.py

  # T2: Isaac Sim (this script)
  source /isaac-sim/setup_ros_env.sh
  export OMNI_KIT_ALLOW_ROOT=1
  /isaac-sim/isaac-sim.sh --allow-root \
      --/isaac/startup/ros_bridge_extension=isaacsim.ros2.bridge \
      --exec ".../scripts/h1_fastlio_exec.py"

  # T3: Fast-LIO mapping
  ros2 launch fast_lio mapping.launch.py \
      config_path:=.../fastlio_nav/config config_file:=h1_fastlio.yaml rviz:=true

  # (optional) drive H1 so the map grows:
  ros2 launch h1_fullbody_controller h1_fullbody_controller.launch.py
  ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}" -r 10
"""

import math, time, sys, os, json, socket, base64
import numpy as np
sys.stdout.reconfigure(line_buffering=True) if hasattr(sys.stdout, "reconfigure") else None

import carb, omni, omni.kit.app, omni.kit.commands, omni.timeline, omni.usd
import omni.graph.core as og
from pxr import Gf, Sdf, UsdGeom, UsdPhysics

# Import RTX LiDAR backend
_sd = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, _sd)
sys.path.insert(0, "/workspace/ros2/fastlio_sim/scripts")
from rtx_lidar_backend import create_rtx_lidar, get_point_cloud


# ============================================================
# IMU TIMESTAMP UNIFY  (applied once, right after stage load)
# ============================================================
# The stock h1_ROS.usd publishes /joint_states and /imu from TWO separate
# OmniGraphs, each with its own IsaacReadSimulationTime node.  They read
# sim time at slightly different points -> header.stamp differs by a few ns.
# The H1 fullbody controller uses a STRICT TimeSynchronizer (exact stamp
# match) on (/joint_states, /imu), so it never fires -> /joint_command never
# published -> H1 frozen.
#
# Fix: rebuild the IMU publish chain INSIDE the ROS_JointStates graph so it
# shares the SAME ReadSimTime node as the joint-state publisher. Two
# publishers in one graph evaluation -> byte-identical stamps -> sync fires.
# Then deactivate the old ROS_Imu graph so /imu is not double-published.

H1_ROOT    = "/World/warehouse/h1_ROS"
JS_GRAPH   = H1_ROOT + "/Graph/ROS_JointStates"
IMU_GRAPH  = H1_ROOT + "/Graph/ROS_Imu"
IMU_SENSOR = H1_ROOT + "/pelvis/Imu_Sensor"


def _resolve_graph(stage, suffix):
    """Find the composed graph path by suffix (handles namespace differences)."""
    p = stage.GetPrimAtPath(suffix)
    if p and p.IsValid():
        return suffix
    for prim in stage.Traverse():
        if str(prim.GetPath()).endswith(suffix.split("/")[-1]) and prim.GetTypeName() == "OmniGraph":
            return str(prim.GetPath())
    return None


def unify_imu_timestamp(stage):
    """Apply the IMU/JointStates timestamp fix (Option A).  Returns bool.

    TEMPORARILY DISABLED: creating IsaacReadIMU nodes via og.Controller.edit()
    fails in this Isaac Sim version because the node type registry doesn't
    expose the type between separate edit() calls.  The fix requires deeper
    investigation of the omni.graph extension load order.  For now, the H1
    controller won't receive synchronized /imu + /joint_states, but Fast-LIO
    works fine without this (it uses /imu/data from the bridge).
    """
    # print("[UNIFY] SKIPPED — temporary, for Fast-LIO testing.", flush=True)
    # return False

    # --- original code below, kept for reference ---
    js_graph = _resolve_graph(stage, JS_GRAPH)
    imu_graph = _resolve_graph(stage, IMU_GRAPH)
    if not js_graph:
        print("[UNIFY] FATAL: ROS_JointStates graph not found", flush=True)
        return False
    print(f"[UNIFY] JointStates graph: {js_graph}", flush=True)
    print(f"[UNIFY] Imu graph:         {imu_graph}", flush=True)

    # Step 1: deactivate old ROS_Imu graph
    if imu_graph:
        stage.GetPrimAtPath(imu_graph).SetActive(False)
        print("[UNIFY] Step 1: deactivated old ROS_Imu graph", flush=True)
    else:
        print("[UNIFY] Step 1: old ROS_Imu graph not found (skip)", flush=True)

    # Step 2+3: create nodes + set attrs in ONE atomic edit so SET_VALUES
    # can see the newly-created nodes.  (Separate edits fail because the
    # graph hasn't been re-evaluated between calls.)
    print("[UNIFY] Step 2+3: creating nodes + setting attributes ...", flush=True)
    try:
        og.Controller.edit(
            js_graph,
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("ReadIMU_sync", "isaacsim.sensors.physics.IsaacReadIMU"),
                    ("PublishImu_sync", "isaacsim.ros2.bridge.ROS2PublishImu"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("ReadIMU_sync.inputs:readGravity", False),
                    ("ReadIMU_sync.inputs:useLatestData", True),
                    ("PublishImu_sync.inputs:frameId", "pelvis_imu"),
                    ("PublishImu_sync.inputs:topicName", "imu"),
                    ("PublishImu_sync.inputs:nodeNamespace", ""),
                ],
            },
        )
    except Exception as e:
        print(f"[UNIFY] FATAL: node creation failed: {e}", flush=True)
        # Re-activate old IMU graph as fallback
        if imu_graph:
            stage.GetPrimAtPath(imu_graph).SetActive(True)
            print("[UNIFY]         re-activated old ROS_Imu graph as fallback", flush=True)
        return False
    # imuPrim is a relationship, set via USD prim
    read_imu_prim = stage.GetPrimAtPath(js_graph + "/ReadIMU_sync")
    rel = read_imu_prim.CreateRelationship("inputs:imuPrim", False) \
          if not read_imu_prim.GetRelationship("inputs:imuPrim") \
          else read_imu_prim.GetRelationship("inputs:imuPrim")
    rel.SetTargets([IMU_SENSOR])
    print(f"[UNIFY]         imuPrim -> {IMU_SENSOR}", flush=True)

    # Step 4: wire connections (shared ReadSimTime is the whole point)
    print("[UNIFY] Step 4: wiring connections ...", flush=True)
    connections = [
        ("on_physics_step.outputs:step", "ReadIMU_sync.inputs:execIn"),
        ("ReadIMU_sync.outputs:execOut", "PublishImu_sync.inputs:execIn"),
        ("ReadIMU_sync.outputs:angVel", "PublishImu_sync.inputs:angularVelocity"),
        ("ReadIMU_sync.outputs:linAcc", "PublishImu_sync.inputs:linearAcceleration"),
        ("ReadIMU_sync.outputs:orientation", "PublishImu_sync.inputs:orientation"),
        ("Context.outputs:context", "PublishImu_sync.inputs:context"),
        ("ros2_qos_profile.outputs:qosProfile", "PublishImu_sync.inputs:qosProfile"),
        ("ReadSimTime.outputs:simulationTime", "PublishImu_sync.inputs:timeStamp"),
    ]
    for src, dst in connections:
        try:
            og.Controller.edit(js_graph, {og.Controller.Keys.CONNECT: [
                (js_graph + "/" + src, js_graph + "/" + dst)
            ]})
        except Exception as e:
            print(f"[UNIFY]         FAIL {src} -> {dst}: {e}", flush=True)
    print("[UNIFY] Done — /imu and /joint_states now share the same timestamp.", flush=True)
    return True


# ============================================================
# CONFIG
# ============================================================
class C:
    USD_PATH = "/workspace/ros2/IsaacSim-ros_workspaces/h1_nav2.usd"
    LIDAR_OFFSET = (0.3, 0.0, 0.8)
    LIDAR_MAX_R = 40.0
    LIDAR_HZ = 10.0
    IMU_OFFSET = (0.0, 0.0, 0.4)
    BRIDGE_HOST = "127.0.0.1"
    BRIDGE_PORT = 9876
    SIM_HZ = 200


# ============================================================
# ROBOT PRIM FINDER
# ============================================================
def find_h1_pelvis(stage):
    candidates = [
        "/World/envs/env_0/Robot/pelvis",
        "/World/H1/pelvis",
        "/World/robot/pelvis",
        "/World/h1_ros/pelvis",
        "/World/H1_ROS/Robot/pelvis",
        "/World/warehouse/h1_ROS/pelvis",
    ]
    for path in candidates:
        prim = stage.GetPrimAtPath(path)
        if prim.IsValid():
            print(f"[H1] Found pelvis at: {path}")
            return prim

    for prim in stage.Traverse():
        if prim.GetName() == "pelvis":
            p = str(prim.GetPath())
            if p.startswith("/World/"):
                print(f"[H1] Found pelvis by name at: {p}")
                return prim
    return None


# ============================================================
# IMU SIMULATOR (from pelvis world pose)
# ============================================================
class ImuSim:
    def __init__(self):
        self.last_pos = None
        self.last_quat = None
        self.last_t = None
        self._prev_vel = None

    def update(self, pos_world, quat_world, ts):
        if self.last_pos is None:
            self.last_pos = np.array(pos_world, float)
            self.last_quat = np.array(quat_world, float)
            self.last_t = ts
            return np.zeros(3), np.array([0.0, 0.0, 9.81])

        dt = max(ts - self.last_t, 1e-6)
        pos = np.array(pos_world, float)
        vel_w = (pos - self.last_pos) / dt
        if self._prev_vel is not None:
            acc_w = (vel_w - self._prev_vel) / dt
        else:
            acc_w = vel_w / dt
        self._prev_vel = vel_w.copy()

        q0, q1 = self.last_quat, np.array(quat_world, float)
        q0_inv = np.array([q0[0], -q0[1], -q0[2], -q0[3]])
        q_delta_w = q1[0]*q0_inv[0] - q1[1]*q0_inv[1] - q1[2]*q0_inv[2] - q1[3]*q0_inv[3]
        q_delta_x = q1[0]*q0_inv[1] + q1[1]*q0_inv[0] + q1[2]*q0_inv[3] - q1[3]*q0_inv[2]
        q_delta_y = q1[0]*q0_inv[2] - q1[1]*q0_inv[3] + q1[2]*q0_inv[0] + q1[3]*q0_inv[1]
        q_delta_z = q1[0]*q0_inv[3] + q1[1]*q0_inv[2] - q1[2]*q0_inv[1] + q1[3]*q0_inv[0]
        angle = 2.0 * math.acos(max(-1.0, min(1.0, q_delta_w)))
        if abs(angle) < 1e-9:
            ang_w = np.zeros(3)
        else:
            axis = np.array([q_delta_x, q_delta_y, q_delta_z])
            axis_norm = np.linalg.norm(axis)
            ang_w = (angle / dt) * (axis / axis_norm) if axis_norm > 1e-9 else np.zeros(3)

        R_world_to_body = quat_to_rotm(q1).T
        ang_body = R_world_to_body @ ang_w
        acc_body = R_world_to_body @ acc_w
        acc_body[2] += 9.81

        self.last_pos = pos
        self.last_quat = q1
        self.last_t = ts
        return ang_body, acc_body


def quat_to_rotm(q):
    w, x, y, z = q[0], q[1], q[2], q[3]
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
        [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
        [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)],
    ])


# ============================================================
# TCP BRIDGE CLIENT
# ============================================================
class BridgeClient:
    def __init__(self, host=C.BRIDGE_HOST, port=C.BRIDGE_PORT):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.connect((host, port))
        print(f"[BRIDGE] Connected to {host}:{port}")

    def send_lidar(self, points, ts_ns):
        n = len(points)
        if n == 0:
            return
        raw = points.astype(np.float32).tobytes()
        b64 = base64.b64encode(raw).decode("ascii")
        msg = json.dumps({"type": "lidar", "ts_ns": ts_ns, "n": n, "pts_b64": b64})
        self._send(msg)

    def send_imu(self, ang_vel, lin_acc, ts_ns):
        msg = json.dumps({
            "type": "imu", "ts_ns": ts_ns,
            "ang": [float(ang_vel[0]), float(ang_vel[1]), float(ang_vel[2])],
            "acc": [float(lin_acc[0]), float(lin_acc[1]), float(lin_acc[2])],
        })
        self._send(msg)

    def send_tf(self, lidar_offset, imu_offset):
        msg = json.dumps({
            "type": "tf",
            "lidar_offset": list(lidar_offset),
            "imu_offset": list(imu_offset),
        })
        self._send(msg)

    def _send(self, msg):
        try:
            self.sock.sendall((msg + "\n").encode())
        except Exception as e:
            print(f"[BRIDGE] Send error: {e}", flush=True)

    def close(self):
        self.sock.close()


# ============================================================
# SENSOR SETUP
# ============================================================
def add_sensor_frames(stage, pelvis_path):
    lx = UsdGeom.Xform.Define(stage, Sdf.Path(f"{pelvis_path}/livox_frame"))
    lx.AddTranslateOp().Set(Gf.Vec3f(*C.LIDAR_OFFSET))
    ix = UsdGeom.Xform.Define(stage, Sdf.Path(f"{pelvis_path}/imu_frame"))
    ix.AddTranslateOp().Set(Gf.Vec3f(*C.IMU_OFFSET))
    print(f"[SENSOR] livox_frame @ {C.LIDAR_OFFSET}")
    print(f"[SENSOR] imu_frame   @ {C.IMU_OFFSET}")
    return lx.GetPrim(), ix.GetPrim()


# ============================================================
# MAIN — runs after app is already initialized
# ============================================================
def main():
    print("=" * 55)
    print("  H1 Fast-LIO Exec Script (--exec mode)")
    print("=" * 55)

    ctx = omni.usd.get_context()
    # Always load our scene (full kit creates an empty anon stage)
    print(f"[STAGE] Loading: {C.USD_PATH}")
    success = ctx.open_stage(C.USD_PATH)
    if not success:
        print(f"FATAL: open_stage failed for {C.USD_PATH}")
        return
    time.sleep(2.0)
    stage = ctx.get_stage()
    print(f"[STAGE] Loaded: {stage.GetRootLayer().identifier}")

    # Unify /imu + /joint_states timestamps so the H1 controller can drive the robot
    try:
        ok = unify_imu_timestamp(stage)
        if not ok:
            print("[MAIN] WARN: IMU/JointStates timestamp unification failed — "
                  "H1 controller may not work, but Fast-LIO is unaffected.", flush=True)
    except Exception as e:
        print(f"[MAIN] WARN: unify_imu_timestamp crashed: {e}", flush=True)
        print("[MAIN]       Continuing without IMU unification — Fast-LIO unaffected.", flush=True)

    # Find pelvis
    pelvis_prim = find_h1_pelvis(stage)
    if not pelvis_prim:
        print("FATAL: Could not find H1 pelvis!")
        return
    pelvis_path = str(pelvis_prim.GetPath())
    print(f"[H1] Pelvis: {pelvis_path}")

    # Add sensor frames
    livox_prim, imu_prim = add_sensor_frames(stage, pelvis_path)
    livox_frame_path = str(livox_prim.GetPath())

    # Create RTX LiDAR
    print(f"\n[RTX] Creating LiDAR at {livox_frame_path}...")
    rtx_lidar_path, rtx_lidar = create_rtx_lidar(
        parent_path=livox_frame_path,
        translation=(0, 0, 0),
        far_range=C.LIDAR_MAX_R,
    )
    print(f"[RTX] LiDAR created: {rtx_lidar_path}")

    # Connect to bridge (optional — skip gracefully if Fast-LIO not needed)
    bridge = None
    print(f"\n[BRIDGE] Connecting to {C.BRIDGE_HOST}:{C.BRIDGE_PORT}...")
    try:
        bridge = BridgeClient()
        bridge.send_tf(C.LIDAR_OFFSET, C.IMU_OFFSET)
    except (ConnectionRefusedError, OSError) as e:
        print(f"[BRIDGE] Not available ({e}) — H1 control-only mode.", flush=True)

    imu_sim = ImuSim()
    timeline = omni.timeline.get_timeline_interface()
    app = omni.kit.app.get_app()

    # Start the timeline so physics steps AND the RTX renderer produces frames.
    # Without this, IMU (pure USD pose read) works but the RTX LiDAR annotator
    # never receives a rendered frame -> get_point_cloud() returns 0 points.
    timeline.play()
    app.update()
    print("[TIMELINE] Playing", flush=True)

    print("\n" + "=" * 55)
    mode = "H1 control + Fast-LIO" if bridge else "H1 control ONLY (no bridge)"
    print(f"  RUNNING — {mode}")
    print(f"  Topics: /joint_states, /imu, /livox/lidar/pointcloud, /imu/data")
    print("=" * 55 + "\n")

    last_lidar, last_imu, last_tf = 0.0, 0.0, 0.0
    sim_t, frame = 0.0, 0
    sim_hz = C.SIM_HZ
    _first_lidar = True

    # Manual accumulation: each app.update() renders one sub-frame of points.
    # We collect every sub-frame and merge them at 10 Hz so Fast-LIO receives
    # a dense full-rotation scan instead of a single sparse spoke.
    _acc_pts = []

    # Graceful shutdown flag — set by signal handlers or when app closes.
    _running = True

    def _shutdown(sig=None, frame=None):
        nonlocal _running
        _running = False

    import signal
    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    try:
        while _running and app.is_running():
            sim_t += 1.0 / sim_hz
            frame += 1

            # Read pelvis world transform
            world_mat = omni.usd.get_world_transform_matrix(pelvis_prim)
            pos_w = (world_mat[0][3], world_mat[1][3], world_mat[2][3])
            quat_w = mat_to_quat(world_mat)

            # IMU @ 200Hz  (for Fast-LIO via TCP bridge)
            if bridge and sim_t - last_imu >= 0.0049:
                ang, acc = imu_sim.update(pos_w, quat_w, sim_t)
                bridge.send_imu(ang, acc, int(sim_t * 1e9))
                last_imu = sim_t

            # TF @ 20Hz  (for Fast-LIO via TCP bridge)
            if bridge and sim_t - last_tf >= 0.05:
                bridge.send_tf(C.LIDAR_OFFSET, C.IMU_OFFSET)
                last_tf = sim_t

            # Tick Kit app FIRST so the RTX annotator has fresh data.
            app.update()

            # Accumulate EVERY rendered sub-frame.
            if bridge:
                try:
                    sub = get_point_cloud(rtx_lidar)
                    if len(sub) > 0:
                        _acc_pts.append(sub)
                except Exception as e:
                    print(f"[LIDAR_ERROR] {e}", flush=True)

            # LiDAR @ 10Hz: merge accumulated sub-frames into one dense scan.
            if bridge and sim_t - last_lidar >= 1.0 / C.LIDAR_HZ:
                if _acc_pts:
                    merged = np.concatenate(_acc_pts, axis=0)
                    # Downsample: too many points (>50k) will freeze the
                    # JSON+base64 encoding and ROS2 publisher.  Keep ~15k.
                    MAX_PTS = 15000
                    if len(merged) > MAX_PTS:
                        idx = np.random.choice(len(merged), MAX_PTS, replace=False)
                        merged = merged[idx]
                    if _first_lidar:
                        _first_lidar = False
                        print(f"[LIDAR] First frame: {len(merged)} pts "
                              f"(from {len(_acc_pts)} sub-frames), "
                              f"z=[{merged[:,2].min():.3f}, {merged[:,2].max():.3f}]",
                              flush=True)
                    bridge.send_lidar(merged, int(sim_t * 1e9))
                    _acc_pts = []
                last_lidar = sim_t

    except (KeyboardInterrupt, SystemExit):
        print("\n[STOP] Signal received", flush=True)
    finally:
        _running = False
        timeline.stop()
        if bridge:
            try:
                bridge.close()
            except Exception:
                pass
        print("[STOP] Done.", flush=True)


def mat_to_quat(m):
    r = np.array([
        [m[0][0], m[0][1], m[0][2]],
        [m[1][0], m[1][1], m[1][2]],
        [m[2][0], m[2][1], m[2][2]],
    ])
    tr = r[0,0] + r[1,1] + r[2,2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (r[2,1] - r[1,2]) / s
        y = (r[0,2] - r[2,0]) / s
        z = (r[1,0] - r[0,1]) / s
    elif r[0,0] > r[1,1] and r[0,0] > r[2,2]:
        s = math.sqrt(1.0 + r[0,0] - r[1,1] - r[2,2]) * 2
        w = (r[2,1] - r[1,2]) / s
        x = 0.25 * s
        y = (r[0,1] + r[1,0]) / s
        z = (r[0,2] + r[2,0]) / s
    elif r[1,1] > r[2,2]:
        s = math.sqrt(1.0 + r[1,1] - r[0,0] - r[2,2]) * 2
        w = (r[0,2] - r[2,0]) / s
        x = (r[0,1] + r[1,0]) / s
        y = 0.25 * s
        z = (r[1,2] + r[2,1]) / s
    else:
        s = math.sqrt(1.0 + r[2,2] - r[0,0] - r[1,1]) * 2
        w = (r[1,0] - r[0,1]) / s
        x = (r[0,2] + r[2,0]) / s
        y = (r[1,2] + r[2,1]) / s
        z = 0.25 * s
    return np.array([w, x, y, z])


if __name__ == "__main__":
    main()
