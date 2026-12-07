"""CP4 · Chẩn đoán lệch khi đứng yên."""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers
from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    t0, t1 = log.segment(segment)

    # 1. Tâm cọc LiDAR thuộc segment.
    centers = scan_centers(log.lidar, calib["pole_radius"])
    scan_id = centers["scan_id"]
    scan_stamp = np.asarray(log.lidar["scan_stamp"], float)[scan_id]
    mask_l = (scan_stamp >= t0) & (scan_stamp <= t1)

    lidar_ids = centers["pole_id"][mask_l]
    lidar_points = centers["c_L"][mask_l]

    lidar_mean = {}
    for pid in np.unique(lidar_ids):
        lidar_mean[int(pid)] = lidar_points[lidar_ids == pid].mean(axis=0)

    # 2. Trung bình phát hiện camera theo pole_id.
    cam = log.camera
    mask_c = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    cam_ids = cam["pole_id"][mask_c].astype(int)
    cam_uv = np.column_stack((cam["u"][mask_c], cam["v"][mask_c]))

    camera_mean = {}
    for pid in np.unique(cam_ids):
        camera_mean[int(pid)] = cam_uv[cam_ids == pid].mean(axis=0)

    # 3. Chỉ giữ các cọc xuất hiện ở cả hai cảm biến.
    common = sorted(set(lidar_mean) & set(camera_mean))
    if not common:
        raise ValueError(f"Không có cọc chung trong segment {segment}")

    c_L = np.asarray([lidar_mean[p] for p in common], float)
    uv_cam = np.asarray([camera_mean[p] for p in common], float)

    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    c_C = frames.transform(T_C_L, c_L)

    # 4. Chiếu LiDAR lên ảnh và tính residual.
    uv_lidar, valid = camera.project(calib["K"], c_C)
    valid &= np.isfinite(uv_cam).all(axis=1)

    ids = np.asarray(common, int)[valid]
    c_L = c_L[valid]
    uv_cam = uv_cam[valid]
    uv_lidar = uv_lidar[valid]
    c_C = c_C[valid]

    if len(ids) == 0:
        raise ValueError(f"Không có phép chiếu hợp lệ trong segment {segment}")

    residual = uv_lidar - uv_cam
    return {
        "pole_id": ids,
        "Z": c_C[:, 2],
        "du": residual[:, 0],
        "dv": residual[:, 1],
        "c_L": c_L,
        "uv_cam": uv_cam,
    }


def classify_offset(Z, du, f: float) -> dict:
    Z = np.asarray(Z, float).reshape(-1)
    du = np.asarray(du, float).reshape(-1)

    if len(Z) != len(du):
        raise ValueError("Z và du phải có cùng số phần tử")
    if len(np.unique(Z)) < 2:
        raise ValueError("Cần ít nhất hai khoảng cách Z khác nhau")
    if len(Z) < 2:
        raise ValueError("Cần ít nhất hai điểm")
    if f <= 0:
        raise ValueError("Tiêu cự f phải dương")

    A = np.column_stack((np.ones(len(Z)), 1.0 / Z))
    a, b = np.linalg.lstsq(A, du, rcond=None)[0]

    theta_deg = float(np.degrees(np.arctan(a / f)))
    d_m = float(b / f)

    if abs(d_m) < 0.01:
        kind = "rotation"
    elif abs(a) < 1.0:
        kind = "translation"
    else:
        kind = "both"

    return {
        "a_px": float(a),
        "b_px_m": float(b),
        "theta_deg": theta_deg,
        "d_m": d_m,
        "kind": kind,
    }


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    if init is None:
        residual = pole_residuals(log, calib, "S0")
        init = classify_offset(residual["Z"], residual["du"], calib["K"][0, 0])

    theta0 = float(init["theta_deg"])
    d0 = float(init["d_m"])

    def evaluate(theta_deg, d_m):
        updated = dict(calib)
        T = np.asarray(calib["T_B_L"], float).copy()
        theta = np.radians(theta_deg)
        T[:3, :3] = frames.rot_z(theta) @ np.asarray(calib["T_B_L"], float)[:3, :3]
        T[:3, 3] = np.asarray(calib["T_B_L"], float)[:3, 3] + np.array([0.0, d_m, 0.0])
        updated["T_B_L"] = T

        r = pole_residuals(log, updated, "S0")
        rms = float(np.sqrt(np.mean(r["du"] ** 2 + r["dv"] ** 2)))
        return rms, updated

    before, _ = evaluate(0.0, 0.0)

    # Lưới thô 31 × 31.
    theta_step = 2.0 * span_deg / 30.0
    d_step = 2.0 * span_m / 30.0
    theta_grid = np.linspace(theta0 - span_deg, theta0 + span_deg, 31)
    d_grid = np.linspace(d0 - span_m, d0 + span_m, 31)

    best = (float("inf"), theta0, d0, None)
    for theta in theta_grid:
        for d in d_grid:
            rms, updated = evaluate(theta, d)
            if rms < best[0]:
                best = (rms, float(theta), float(d), updated)

    # Lưới mịn 31 × 31, bước bằng 1/10 bước lưới thô.
    _, theta_best, d_best, _ = best
    fine_theta = theta_best + np.arange(-15, 16) * (theta_step / 10.0)
    fine_d = d_best + np.arange(-15, 16) * (d_step / 10.0)

    for theta in fine_theta:
        for d in fine_d:
            rms, updated = evaluate(theta, d)
            if rms < best[0]:
                best = (rms, float(theta), float(d), updated)

    after, theta_best, d_best, corrected = best
    info = {
        "theta_deg": theta_best,
        "d_m": d_best,
        "rms_before_px": before,
        "rms_after_px": float(after),
    }
    return corrected, info
