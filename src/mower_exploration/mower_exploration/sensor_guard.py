"""ROS-agnostic freshness checks used before Nav2 navigation commands.

A watchdog helps avoid sending NEW goals while LiDAR or the SLAM grid is stale.
It is not an independent hardware emergency stop and does not replace DWB,
Collision Monitor, motor-controller limits, or a physical emergency stop.
"""


def stream_health(now, scan_at, map_at, *, startup_s=8.0,
                  max_scan_age_s=4.0, max_map_age_s=12.0,
                  initialized_at=None):
    """Return (healthy: bool, reason: str). Monotonic wall-clock values."""
    if initialized_at is None:
        initialized_at = now
    if scan_at is None:
        if now - initialized_at < startup_s:
            return False, 'WAIT /scan laser data'
        return False, 'NO /scan laser data'
    if map_at is None:
        if now - initialized_at < startup_s:
            return False, 'WAIT /map occupancy grid'
        return False, 'NO /map occupancy grid'
    if now - scan_at > max_scan_age_s:
        return False, 'STALE /scan laser data'
    if now - map_at > max_map_age_s:
        return False, 'STALE /map occupancy grid'
    return True, 'READY'
