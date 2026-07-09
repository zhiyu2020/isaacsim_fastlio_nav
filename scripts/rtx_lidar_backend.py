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
N_TOTAL = 32  # Hardware requires 128 slots


def build_sensor_attrs(far_range=40.0):
    """Build sensor_attributes dict for IsaacSensorCreateRtxLidar."""
    elevs = list(ELEVATION_DEG) + [0.0] * (N_TOTAL - N_ACTIVE)
    # Spread the 40 ACTIVE emitters evenly across 360° so each render pass
    # produces a full ring.  Inactive emitters (elevation=0) fill the remaining
    # slots at the end of the array; their azimuth doesn't matter.
    azimuths = [i * 360.0 / N_ACTIVE for i in range(N_ACTIVE)] + \
               [0.0] * (N_TOTAL - N_ACTIVE)
    return {
        'omni:sensor:Core:scanType': "ROTARY",
        'omni:sensor:Core:farRangeM': far_range,
        'omni:sensor:Core:nearRangeM': 0.1,
        'omni:sensor:Core:numberOfEmitters': N_TOTAL,
        'omni:sensor:Core:numberOfChannels': N_TOTAL,
        'omni:sensor:Core:scanRateBaseHz': 10.0,       # 1 rev / 100ms
        'omni:sensor:Core:reportRateBaseHz': 7761,     # 180 reports/rev × 128 emitters ≈ 23k rays/rev
        'omni:sensor:Core:emitterState:s001:azimuthDeg': azimuths,
        'omni:sensor:Core:emitterState:s001:elevationDeg': elevs,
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

    # RTX returns a dict: {'data': ndarray, 'info': {...}}
    if isinstance(pc, dict) and 'data' in pc:
        arr = pc['data']
        return _safe_extract_xyz(arr)

    # Direct numpy array (fallback)
    if hasattr(pc, 'shape'):
        return _safe_extract_xyz(pc)

    return np.zeros((0, 3), dtype=np.float32)


def _safe_extract_xyz(arr):
    """Convert any-point-shaped numpy array to (N, 3) float32, or return empty."""
    if not hasattr(arr, 'shape') or arr.size == 0:
        return np.zeros((0, 3), dtype=np.float32)
    # Flatten and reshape to (N, 3) if possible
    flat = arr.ravel()
    if flat.size % 3 != 0:
        # Not xyz data — try taking first 3 columns if 2D
        if arr.ndim >= 2 and arr.shape[-1] >= 3:
            return arr[..., :3].reshape(-1, 3).astype(np.float32)
        return np.zeros((0, 3), dtype=np.float32)
    return flat.reshape(-1, 3).astype(np.float32)
