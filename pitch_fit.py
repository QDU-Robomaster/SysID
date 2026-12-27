"""Offline pitch identification for PIT1 trajectory files."""
import argparse
import json
from pathlib import Path
import struct

import numpy as np
from scipy.signal import butter, sosfiltfilt


HEADER = struct.Struct("<4I")
MAGIC = 0x31544950
RECORD_SIZE = 24
ROLES = {3: "sweep", 4: "sine", 5: "friction"}


def read_pitch(path):
    raw = Path(path).read_bytes()
    if len(raw) < HEADER.size:
        raise ValueError(f"{path}: incomplete PIT1 header")
    magic, command, count, stride = HEADER.unpack_from(raw)
    if magic != MAGIC or stride != RECORD_SIZE:
        raise ValueError(f"{path}: invalid PIT1 magic or record_size")
    if not count or len(raw) != HEADER.size + count * stride:
        raise ValueError(f"{path}: empty or inconsistent record count")
    rows = np.frombuffer(raw, "<f4", offset=HEADER.size).reshape(count, 6).astype(float)
    if not np.isfinite(rows).all() or np.any(np.diff(rows[:, 0]) <= 0):
        raise ValueError(f"{path}: expected finite data and strictly increasing time_s")
    return command, rows


def _trajectory(rows, eps, cutoff):
    t, q, w, torque = rows[:, :4].T
    # Differentiate measured velocity on the local clock only. Apply the same
    # linear filter to both sides, including the nonlinear basis functions.
    alpha = np.gradient(w, t) if len(t) > 1 else np.zeros_like(w)
    data = np.column_stack((np.sin(q), np.cos(q), alpha, w, np.tanh(w / eps), torque))
    if cutoff and len(t) > 1:
        wn = min(2 * cutoff * np.median(np.diff(t)), 0.45)
        sos = butter(3, wn, output="sos")
        data = sosfiltfilt(sos, data, axis=0, padlen=min(12, len(t) - 1))
    return data


def _solve(x, y, names):
    # Scale columns so conditioning is independent of the choice of units.
    scale = np.linalg.norm(x, axis=0)
    scale[scale == 0] = 1
    u, s, vt = np.linalg.svd(x / scale, full_matrices=False)
    rank = int(np.sum(s > s[0] * max(x.shape) * np.finfo(float).eps))
    basis = vt[:rank]
    beta = (basis.T @ ((u[:, :rank].T @ y) / s[:rank])) / scale
    residual = y - x @ beta
    total = np.sum((y - y.mean()) ** 2)
    # A coefficient is unique iff its coordinate lies in the row space.
    unique = np.linalg.norm(np.eye(len(names)) - basis.T @ basis, axis=0) < 1e-8
    result = {key: float(b) if ok else None for key, b, ok in zip(names, beta, unique)}
    warnings = []
    condition = float(s[0] / s[-1]) if rank == len(names) else None
    if condition is None:
        missing = ", ".join(k for k in names if result[k] is None)
        warnings.append(f"秩不足，无法单独辨识 {missing}。请扩大扫角范围、增加正弦频率或双向速度档。")
    elif condition > 1000:
        warnings.append("归一化条件数较高，参数对噪声敏感。请增加角度、频率或速度覆盖。")
    for name in ("J", "B", "Fc"):
        if result.get(name) is not None and result[name] < 0:
            warnings.append(f"{name} 为负，请检查力矩方向、时间同步和模型。")
    result.update(samples=len(y), rank=rank, columns=len(names), condition=condition,
                  r2=float(1 - residual @ residual / total) if total else None,
                  residual_mean_Nm=float(residual.mean()),
                  residual_rmse_Nm=float(np.sqrt(np.mean(residual**2))),
                  residual_max_abs_Nm=float(np.max(np.abs(residual))), warnings=warnings)
    return result


def fit_pitch(files, fric_eps=0.15, cutoff_hz=30.0):
    if not np.isfinite(fric_eps) or fric_eps <= 0:
        raise ValueError("fric_eps must be positive and finite")
    if not np.isfinite(cutoff_hz) or cutoff_hz < 0:
        raise ValueError("cutoff_hz must be nonnegative and finite")
    report = dict(files=[], fric_eps=fric_eps, cutoff_hz=cutoff_hz, warnings=[])
    parts = {}
    for path in files:
        command, rows = read_pitch(path)
        if command not in ROLES:
            raise ValueError(f"{path}: unknown pitch command {command}")
        role = ROLES[command]
        if len(rows) == 1:
            report["warnings"].append(f"{path}: 单点无法求导，按零加速度处理。")
        report["files"].append(dict(path=str(path), role=role, command=command, count=len(rows)))
        parts.setdefault(role, []).append(_trajectory(rows, fric_eps, cutoff_hz))
    groups = {role: np.vstack(blocks) for role, blocks in parts.items()}
    if not groups:
        raise ValueError("provide at least one PIT1 file")

    # A slow sweep isolates gravity. Without one, jointly estimate gravity
    # and nuisance dynamics and expose any loss of identifiability.
    slow = groups.get("sweep")
    data = slow if slow is not None else np.vstack(list(groups.values()))
    cols = [0, 1, 3, 4]
    names = ["gravity_sin", "gravity_cos", "B", "Fc"]
    if slow is None and "sine" in groups:
        cols.append(2)
        names.append("J")
        report["warnings"].append("缺少慢扫，联合估计重力和惯量。单频正弦可能混淆两者。")
    gravity = _solve(data[:, cols], data[:, 5], names)
    report["gravity"] = gravity
    cs, cc = gravity["gravity_sin"], gravity["gravity_cos"]
    if cs is None or cc is None:
        report["warnings"].append("重力项不可辨识，无法扣除重力。请补采双向扫角。")
        return report
    lc = float(np.hypot(cs, cc))
    gravity.update(pit_lc=lc, pit_theta=float(np.arctan2(-cc, -cs)) if lc else None)
    if not lc:
        gravity["warnings"].append("重力幅值为零，相位未定义。")

    inertia = None
    if "sine" in groups:
        d = groups["sine"]
        y = d[:, 5] - d[:, :2] @ [cs, cc]
        report["sine"] = _solve(d[:, 2:5], y, ["J", "B", "Fc"])
        inertia = report["sine"]["J"]
    d = groups.get("friction", slow)
    if d is not None:
        y = d[:, 5] - d[:, :2] @ [cs, cc]
        if inertia is not None:
            y -= inertia * d[:, 2]
        fit = _solve(d[:, 3:5], y, ["B", "Fc"])
        report["friction"] = fit
        if inertia is None:
            fit["warnings"].append("无可用正弦惯量，忽略加速度项。换向和加减速可能影响摩擦估计。")
        if not (d[:, 3].min() < 0 < d[:, 3].max()):
            fit["warnings"].append("缺少双向速度覆盖。")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", nargs="+", metavar="BIN")
    parser.add_argument("--fric-eps", type=float, default=0.15)
    parser.add_argument("--cutoff-hz", type=float, default=30.0, help="0 disables filtering")
    args = parser.parse_args()
    try:
        report = fit_pitch(**vars(args))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
