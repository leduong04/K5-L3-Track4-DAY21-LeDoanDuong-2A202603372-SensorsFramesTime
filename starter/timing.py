"""CP5 · Thời gian (slide 41–50, 52)."""
from __future__ import annotations

import numpy as np

from lib.metrics import line_rms
from lib.poles import scan_centers

from . import camera, frames


class ExtrapolationError(ValueError):
    """Thời điểm truy vấn nằm ngoài khoảng có dữ liệu pose."""


def interp_pose(t_query, odom: dict):
    """Nội suy tuyến tính pose (x, y, yaw), không ngoại suy."""
    tq = np.asarray(t_query, dtype=float)
    shape = tq.shape
    flat = tq.reshape(-1)

    t = np.asarray(odom["t"], float)
    if np.any(flat < t[0]) or np.any(flat > t[-1]):
        raise ExtrapolationError(
            f"Thời điểm truy vấn ngoài [{t[0]}, {t[-1]}]"
        )

    yaw = np.unwrap(np.asarray(odom["yaw"], float))
    x = np.interp(flat, t, np.asarray(odom["x"], float))
    y = np.interp(flat, t, np.asarray(odom["y"], float))
    psi = np.interp(flat, t, yaw)

    return x.reshape(shape), y.reshape(shape), psi.reshape(shape)


def project_center_at_camera_time(c_L, t_point, t_cam, calib: dict, odom: dict) -> np.ndarray:
    """Đưa tâm LiDAR từ thời điểm đo về pose robot tại thời điểm camera chụp."""
    c_L = np.atleast_2d(np.asarray(c_L, float))
    t_point = np.asarray(t_point, float).reshape(-1)
    t_cam = np.asarray(t_cam, float).reshape(-1)

    n = len(c_L)
    if len(t_point) != n or len(t_cam) != n:
        raise ValueError("c_L, t_point và t_cam phải có cùng số phần tử")

    # L -> B
    p_B = frames.transform(calib["T_B_L"], c_L)

    # B tại t_point -> W
    x1, y1, yaw1 = interp_pose(t_point, odom)
    R1 = lib_rot_z_batch(yaw1)
    p_W = np.einsum("nij,nj->ni", R1, p_B)
    p_W += np.column_stack((x1, y1, np.zeros(n)))

    # W -> B tại t_cam
    x2, y2, yaw2 = interp_pose(t_cam, odom)
    R2 = lib_rot_z_batch(yaw2)
    p_B_cam = np.einsum(
        "nji,nj->ni", R2, p_W - np.column_stack((x2, y2, np.zeros(n)))
    )

    # B -> C -> pixel
    T_C_B = frames.inv_T(calib["T_B_C"])
    p_C = frames.transform(T_C_B, p_B_cam)
    uv, _ = camera.project(calib["K"], p_C)
    return uv


def estimate_tau(log, calib: dict, grid_ms=None, segments=("S1", "S2", "S3")) -> tuple[float, dict]:
    """Ước lượng tau bằng quét lưới thô và lưới mịn."""
    if grid_ms is None:
        grid_ms = np.arange(-50.0, 250.0 + 1e-9, 2.0)
    grid_ms = np.asarray(grid_ms, float)

    def evaluate(tau_s):
        total_sq = 0.0
        total_n = 0
        values = {}
        for seg in segments:
            rms, n = tau_cost(log, calib, tau_s, seg)
            values[seg] = rms
            if n > 0 and np.isfinite(rms):
                total_sq += rms * rms * n
                total_n += n
        total_rms = np.sqrt(total_sq / total_n) if total_n else np.inf
        return total_rms, values

    curves = {"grid_ms": grid_ms.tolist()}
    totals = []
    costs = []

    # Quét lưới thô.
    for ms in grid_ms:
        total, values = evaluate(ms / 1000.0)
        totals.append(total)
        costs.append(total * total)
        for seg in segments:
            curves.setdefault(seg, []).append(values[seg])

    curves["total"] = totals

    if not np.any(np.isfinite(costs)):
        raise ValueError("Không có cặp LiDAR-camera hợp lệ để ước lượng tau")

    best_ms = float(grid_ms[int(np.nanargmin(costs))])

    # Quét lưới mịn ±3 ms, bước 0,25 ms.
    fine_grid = np.arange(best_ms - 3.0, best_ms + 3.0 + 1e-9, 0.25)
    fine_costs = []
    for ms in fine_grid:
        total, _ = evaluate(ms / 1000.0)
        fine_costs.append(total * total)

    best_fine_ms = float(fine_grid[int(np.nanargmin(fine_costs))])
    return best_fine_ms / 1000.0, curves


def world_shift(log, calib: dict, tau: float) -> dict:
    """Tính độ dịch chuyển biểu kiến của các cọc trong hệ thế giới."""
    cen = scan_centers(log.lidar, calib["pole_radius"])
    L = log.lidar

    t_raw = L["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    t_point = t_raw - tau

    # L -> B
    p_B = frames.transform(calib["T_B_L"], cen["c_L"])

    # B -> W tại thời điểm từng điểm được đo.
    x, y, yaw = interp_pose(t_point, log.odom)
    R = lib_rot_z_batch(yaw)
    p_W = np.einsum("nij,nj->ni", R, p_B)
    p_W += np.column_stack((x, y, np.zeros(len(x))))

    # Trung bình vị trí thế giới theo pole_id trong từng segment.
    means = {}
    for seg in ("S0", "S1", "S2"):
        t0, t1 = log.segment(seg)
        mask = (t_point >= t0) & (t_point <= t1)
        ids = cen["pole_id"][mask]
        points = p_W[mask]

        means[seg] = {}
        for pid in np.unique(ids):
            means[seg][int(pid)] = points[ids == pid].mean(axis=0)

    def segment_speed(seg):
        t0, t1 = log.segment(seg)
        mask = (log.odom["t"] >= t0) & (log.odom["t"] <= t1)
        ts = log.odom["t"][mask]
        xs = log.odom["x"][mask]
        ys = log.odom["y"][mask]
        if len(ts) < 2:
            raise ValueError(f"Không đủ mẫu odometry trong {seg}")
        distance = np.hypot(xs[-1] - xs[0], ys[-1] - ys[0])
        return float(distance / (ts[-1] - ts[0]))

    def shift_from_s0(seg):
        common = sorted(set(means["S0"]) & set(means[seg]))
        if not common:
            raise ValueError(f"Không có cọc chung giữa S0 và {seg}")
        dx = [
            means[seg][pid][0] - means["S0"][pid][0]
            for pid in common
        ]
        return float(np.mean(dx))

    dx1 = shift_from_s0("S1")
    dx2 = shift_from_s0("S2")
    v1 = segment_speed("S1")
    v2 = segment_speed("S2")

    return {
        "dx_S1_m": dx1,
        "dx_S2_m": dx2,
        "v_S1": v1,
        "v_S2": v2,
        "ratio": dx1 / dx2 if abs(dx2) > 1e-12 else float("inf"),
        "tau_S1_ms": float((tau + dx1 / v1) * 1000.0),
        "tau_S2_ms": float((tau + dx2 / v2) * 1000.0),
    }


def deskew_scan(points_L, t_rel, t0: float, calib: dict, odom: dict) -> np.ndarray:
    """Deskew toàn bộ điểm LiDAR về hệ B tại thời điểm t0."""
    points_L = np.atleast_2d(np.asarray(points_L, float))
    t_rel = np.asarray(t_rel, float).reshape(-1)

    n = len(points_L)
    if len(t_rel) != n:
        raise ValueError("points_L và t_rel phải có cùng số phần tử")

    # L -> B tại thời điểm đo.
    points_B = frames.transform(calib["T_B_L"], points_L)

    # B(t0 + t_rel) -> W.
    t_point = t0 + t_rel
    x1, y1, yaw1 = interp_pose(t_point, odom)
    R1 = lib_rot_z_batch(yaw1)
    points_W = np.einsum("nij,nj->ni", R1, points_B)
    points_W += np.column_stack((x1, y1, np.zeros(n)))

    # W -> B(t0).
    x0, y0, yaw0 = interp_pose(np.asarray(t0), odom)
    R0 = frames.rot_z(float(yaw0))
    points_B0 = (points_W - np.array([float(x0), float(y0), 0.0])) @ R0

    return points_B0


# ---------------------------------------------------------------- cho sẵn
def camera_time(cam: dict) -> np.ndarray:
    """Timestamp đo camera: thời điểm giữa phơi sáng."""
    return cam["t_meas"]


def lib_rot_z_batch(yaw) -> np.ndarray:
    """(N, 3, 3) ma trận xoay quanh z cho từng góc."""
    yaw = np.atleast_1d(np.asarray(yaw, float))
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.zeros((yaw.size, 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = c, -s, s, c, 1.0
    return R


def pair_frames(log, calib: dict, segment: str) -> dict:
    """Ghép phát hiện camera với tâm cọc LiDAR gần thời điểm nhất."""
    key = ("pairs", segment, calib["pole_radius"], id(camera_time))
    if key in log.cache:
        return log.cache[key]

    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    cam = log.camera
    tc = camera_time(cam)
    m = (tc >= t0) & (tc <= t1)

    rows = {"c_L": [], "t_point_raw": [], "t_cam": [], "uv_cam": []}
    for k in np.flatnonzero(m):
        idx = np.flatnonzero(cen["pole_id"] == cam["pole_id"][k])
        if idx.size == 0:
            continue
        j = idx[np.argmin(np.abs(t_raw[idx] - tc[k]))]
        if abs(t_raw[j] - tc[k]) > 0.1:
            continue
        rows["c_L"].append(cen["c_L"][j])
        rows["t_point_raw"].append(t_raw[j])
        rows["t_cam"].append(tc[k])
        rows["uv_cam"].append([cam["u"][k], cam["v"][k]])

    out = {k: np.asarray(v, float) for k, v in rows.items()}
    log.cache[key] = out
    return out


def tau_cost(log, calib: dict, tau: float, segment: str) -> tuple[float, int]:
    """RMS pixel giữa LiDAR và camera với tau cho trước."""
    p = pair_frames(log, calib, segment)
    if len(p["t_cam"]) == 0:
        return float("nan"), 0

    uv = project_center_at_camera_time(
        p["c_L"], p["t_point_raw"] - tau, p["t_cam"], calib, log.odom
    )
    d = np.sum((uv - p["uv_cam"]) ** 2, axis=1)
    d = d[np.isfinite(d)]
    return float(np.sqrt(np.mean(d))), int(d.size)


def deskew_report(log, calib: dict, tau: float, segment: str = "S3") -> dict:
    """Độ thẳng của tường trước và sau deskew."""
    t0, t1 = log.segment(segment)
    L = log.lidar
    before, after = [], []

    for s in np.flatnonzero(
        (L["scan_stamp"] - tau >= t0)
        & (L["scan_stamp"] - tau + 0.1 <= t1)
    ):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue

        P = L["points"][m]
        naive = frames.transform(calib["T_B_L"], P[:, :3])
        fixed = deskew_scan(
            P[:, :3], P[:, 3], L["scan_stamp"][s] - tau, calib, log.odom
        )
        before.append(line_rms(naive[:, :2]))
        after.append(line_rms(fixed[:, :2]))

    return {
        "segment": segment,
        "n_scans": len(before),
        "wall_rms_before_m": float(np.median(before)) if before else float("nan"),
        "wall_rms_after_m": float(np.median(after)) if after else float("nan"),
    }
