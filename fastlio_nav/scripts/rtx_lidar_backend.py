"""
RTX LiDAR Backend — GPU ray-traced LiDAR via IsaacSensorCreateRtxLidar.
Mid-360-like configuration: 40 active emitters, -7deg to +50.5deg elevation, 20Hz rotary.
"""
import numpy as np
from isaacsim.sensors.rtx import LidarRtx

# Annotator name for point cloud extraction
ANNOTATOR = "IsaacExtractRTXSensorPointCloudNoAccumulator"

# Mid-360-like elevation angles (40 lines, -7deg to +50.5deg)
ELEVATION_DEG = [
    -7.0, -5.525, -4.050, -2.575, -1.1004, 0.374, 1.849, 3.324, 4.799, 6.274,
    7.7494, 9.2249, 10.699, 12.174, 13.645, 15.1243, 16.5999, 18.074, 19.5499, 21.024,
    22.493, 23.9749, 25.44, 26.924, 28.39, 29.8743, 31.3499, 32.824, 34.29, 35.774,
    37.2486, 38.724, 40.19, 41.674, 43.14, 44.624, 46.09, 47.574, 49.048, 50.524
]
N_ACTIVE = len(ELEVATION_DEG)
N_TOTAL = 128  # Hardware requires 128 slots


def build_sensor_attrs(far_range=40.0):
    """Build sensor_attributes dict for IsaacSensorCreateRtxLidar."""
    elevs = list(ELEVATION_DEG) + [0.0] * (N_TOTAL - N_ACTIVE)
    return {
        'omni:sensor:Core:scanType': "ROTARY",
        'omni:sensor:Core:farRangeM': far_range,
        'omni:sensor:Core:nearRangeM': 0.1,
        'omni:sensor:Core:numberOfEmitters': N_TOTAL,
        'omni:sensor:Core:numberOfChannels': N_TOTAL,
        'omni:sensor:Core:scanRateBaseHz': 20.0,
        'omni:sensor:Core:reportRateBaseHz': 7761,
        'omni:sensor:Core:emitterState:s001:azimuthDeg': [0] * N_TOTAL,
        'omni:sensor:Core:emitterState:s001:elevationDeg': elevs,
        'omni:sensor:Core:emitterState:s001:fireTimeNs': [i * 1000 for i in range(N_TOTAL)],
    }


def create_rtx_lidar(parent_path, translation=(0, 0, 0), far_range=40.0):
    """Create an RTX LiDAR via IsaacSensorCreateRtxLidar command.

    Args:
        parent_path: Parent prim path (e.g., "/World/robot/livox_frame")
        translation: Local translation from parent
        far_range: Maximum detection range in meters

    Returns:
        (lidar_path, lidar_wrapper) tuple
    """
    import omni.kit.commands
    from pxr import Gf

    attrs = build_sensor_attrs(far_range)
    path = parent_path.rstrip("/") + "/rtx_lidar"

    s_, prim = omni.kit.commands.execute(
        "IsaacSensorCreateRtxLidar",
        path=path, parent=None,
        config="Example_Rotary",
        translation=Gf.Vec3d(translation[0], translation[1], translation[2]),
        orientation=Gf.Quatd(1.0, 0, 0, 0.0),
        **attrs,
    )
    lidar_path = str(prim.GetPath())

    lidar = LidarRtx(prim_path=lidar_path, name="rtx_lidar")
    lidar.initialize()
    lidar.attach_annotator(ANNOTATOR)

    hz = 20.0
    print(f"[RTX LiDAR] {N_ACTIVE}/{N_TOTAL} emitters, {hz}Hz, range={far_range}m, "
          f"path={lidar_path}", flush=True)
    return lidar_path, lidar


def get_point_cloud(lidar):
    """Get point cloud from RTX LiDAR as (N, 3) numpy array in sensor-local frame.

    RTX annotator returns a dict with key 'data' containing (N, 3) float32 array.
    """
    frame = lidar.get_current_frame()
    if frame is None or ANNOTATOR not in frame:
        return np.zeros((0, 3), dtype=np.float32)

    pc = frame[ANNOTATOR]
    if pc is None:
        return np.zeros((0, 3), dtype=np.float32)

    # RTX returns a dict: {'data': ndarray(N,3), 'intensity': ndarray(0,), ...}
    if isinstance(pc, dict) and 'data' in pc:
        arr = pc['data']
        if hasattr(arr, 'shape') and arr.size > 0:
            return arr[:, :3].astype(np.float32)

    # Direct numpy array (fallback)
    if hasattr(pc, 'shape'):
        arr = pc.reshape(-1, pc.shape[-1]) if pc.ndim >= 2 else pc.reshape(-1, 3)
        return arr[:, :3].astype(np.float32)

    return np.zeros((0, 3), dtype=np.float32)
