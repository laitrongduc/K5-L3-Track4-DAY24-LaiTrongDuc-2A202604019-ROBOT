"""Lời giải hợp nhất cảm biến và dự đoán trong mô phỏng 2D.

Đơn vị: mét, giây, radian. Mỗi thân hàm trong khối TODO được thay bằng
``NotImplementedError`` khi tạo bản học viên; các hàm vẫn nhập được độc lập.
"""
from __future__ import annotations

import numpy as np

from .world import hungarian_numpy, odom_cov, wrap

__all__ = [
    "ekf_predict", "beacon_update", "nis_statistic", "nees_statistic", "fuse_gyro",
    "interpolate_pose", "estimate_time_offset", "gate_and_associate", "predict_cv",
    "estimate_turn_rate", "predict_ctrv", "predict_static", "prediction_metrics",
    "innovation_whiteness", "cusum", "diagnose", "ci_heading", "retrodict", "cusum_delay",
]


def ekf_predict(x, P, ds, dtheta, cov=None):
    """Dự đoán pose Euler: tịnh tiến theo hướng đầu bước, sau đó quay.

    ``cov`` là hiệp phương sai 2×2 của (Δs, Δθ); mặc định dùng mô hình
    phương sai tăng theo quãng đường và góc quay trong ``world.odom_cov``.
    Trả pose và hiệp phương sai mới, không thay đổi đầu vào.
    """
    # BEGIN TODO 1
    x = np.asarray(x, dtype=float)
    P = np.asarray(P, dtype=float)
    ds = float(ds)
    dtheta = float(dtheta)
    Q_u = odom_cov(ds, dtheta) if cov is None else np.asarray(cov, dtype=float)
    c, s = np.cos(x[2]), np.sin(x[2])
    xp = np.array([x[0] + ds * c, x[1] + ds * s, float(wrap(x[2] + dtheta))], dtype=float)
    F = np.array([[1.0, 0.0, -ds * s],
                  [0.0, 1.0, ds * c],
                  [0.0, 0.0, 1.0]], dtype=float)
    G = np.array([[c, 0.0],
                  [s, 0.0],
                  [0.0, 1.0]], dtype=float)
    Pp = F @ P @ F.T + G @ Q_u @ G.T
    Pp = 0.5 * (Pp + Pp.T)
    return xp, Pp
    # END TODO 1


def beacon_update(x, P, z, beacon, R):
    """Cập nhật range–bearing tới beacon, wrap innovation và dùng dạng Joseph.

    Trả ``(x_mới, P_mới, innovation, S)``; không thực hiện gating để NIS
    còn phản ánh cả các innovation lớn. Beacon trùng pose không có bearing.
    """
    # BEGIN TODO 2
    x = np.asarray(x, dtype=float)
    P = np.asarray(P, dtype=float)
    z = np.asarray(z, dtype=float)
    beacon = np.asarray(beacon, dtype=float)
    R = np.asarray(R, dtype=float)
    dx = beacon[0] - x[0]
    dy = beacon[1] - x[1]
    q = dx * dx + dy * dy
    if q <= 1e-18:
        raise ValueError("Beacon trùng pose không có bearing")
    r = np.sqrt(q)
    zhat = np.array([r, float(wrap(np.arctan2(dy, dx) - x[2]))], dtype=float)
    nu = np.array([z[0] - zhat[0], float(wrap(z[1] - zhat[1]))], dtype=float)
    H = np.array([[-dx / r, -dy / r, 0.0],
                  [dy / q, -dx / q, -1.0]], dtype=float)
    S = H @ P @ H.T + R
    S = 0.5 * (S + S.T)
    K = np.linalg.solve(S, H @ P).T
    x_new = x + K @ nu
    x_new[2] = float(wrap(x_new[2]))
    I_KH = np.eye(3) - K @ H
    P_new = I_KH @ P @ I_KH.T + K @ R @ K.T
    P_new = 0.5 * (P_new + P_new.T)
    return x_new, P_new, nu, S
    # END TODO 2


def nis_statistic(nu, S):
    """Tính νᵀS⁻¹ν; bearing của innovation đã được wrap ở bước cập nhật."""
    # BEGIN TODO 2
    nu = np.asarray(nu, dtype=float)
    S = np.asarray(S, dtype=float)
    return float(nu @ np.linalg.solve(S, nu))
    # END TODO 2


def nees_statistic(error, P):
    """Tính NEES pose ba chiều sau khi đưa sai số hướng về [−π, π)."""
    # BEGIN TODO 2
    e = np.array(error, dtype=float, copy=True)
    e[2] = float(wrap(e[2]))
    P = np.asarray(P, dtype=float)
    return float(e @ np.linalg.solve(P, e))
    # END TODO 2


def fuse_gyro(odom, gyro, use_gyro=True):
    """Giữ Δs bánh xe, tích phân gyro nội suy trên mỗi khoảng [t−dt, t].

    Tích phân hình thang dùng các mẫu ở trong khoảng và hai đầu nội suy.
    Phương sai được truyền qua trọng số của chính các mẫu gyro độc lập,
    kể cả khi hai đầu dùng chung một mẫu. ``use_gyro=False`` sao chép odometry.
    """
    # BEGIN TODO 3
    if not use_gyro:
        return [{**o, "cov": np.array(o["cov"], dtype=float, copy=True)} for o in odom]
    gt = np.asarray(gyro["t"], dtype=float)
    gr = np.asarray(gyro["rate"], dtype=float)
    var = float(gyro["variance"])
    n = len(gt)

    def interp_terms(tau):
        if tau <= gt[0]:
            return [(0, 1.0)]
        if tau >= gt[-1]:
            return [(n - 1, 1.0)]
        idx = int(np.searchsorted(gt, tau, side="right")) - 1
        idx = min(max(idx, 0), n - 2)
        span = gt[idx + 1] - gt[idx]
        if span <= 0.0:
            return [(idx, 1.0)]
        alpha = float((tau - gt[idx]) / span)
        return [(idx, 1.0 - alpha), (idx + 1, alpha)]

    out = []
    for o in odom:
        t1 = float(o["t"])
        dt = float(o["dt"])
        t0 = t1 - dt
        i0 = int(np.searchsorted(gt, t0, side="right"))
        i1 = int(np.searchsorted(gt, t1, side="left"))
        ts = [t0] + [float(gt[k]) for k in range(i0, i1)] + [t1]
        terms = [interp_terms(t0)] + [[(k, 1.0)] for k in range(i0, i1)] + [interp_terms(t1)]
        weights = {}
        m = len(ts)
        for j in range(m):
            if j == 0:
                c = 0.5 * (ts[1] - ts[0])
            elif j == m - 1:
                c = 0.5 * (ts[-1] - ts[-2])
            else:
                c = 0.5 * (ts[j + 1] - ts[j - 1])
            for idx, a in terms[j]:
                weights[idx] = weights.get(idx, 0.0) + c * a
        dtheta = sum(w * float(gr[idx]) for idx, w in weights.items())
        dtheta_var = var * sum(w * w for w in weights.values())
        cov = np.array(o["cov"], dtype=float, copy=True)
        cov[0, 1] = 0.0
        cov[1, 0] = 0.0
        cov[1, 1] = float(dtheta_var)
        out.append({**o, "dtheta": float(dtheta), "cov": cov})
    return out
    # END TODO 3


def interpolate_pose(times, poses, t, nearest=False):
    """Nội suy vị trí tuyến tính, hướng theo cung ngắn; kẹp ngoài miền.

    ``nearest=True`` chọn mẫu gần nhất; khi bằng nhau chọn mẫu trước.
    """
    # BEGIN TODO 4
    times = np.asarray(times, dtype=float)
    poses = np.asarray(poses, dtype=float)
    t = float(t)
    if t <= times[0]:
        return poses[0].copy()
    if t >= times[-1]:
        return poses[-1].copy()
    j = int(np.searchsorted(times, t, side="right")) - 1
    j = min(max(j, 0), len(times) - 2)
    if nearest:
        if t - times[j] <= times[j + 1] - t:
            return poses[j].copy()
        return poses[j + 1].copy()
    span = times[j + 1] - times[j]
    if span <= 0.0:
        return poses[j].copy()
    alpha = float((t - times[j]) / span)
    xy = (1.0 - alpha) * poses[j, :2] + alpha * poses[j + 1, :2]
    dtheta = float(wrap(poses[j + 1, 2] - poses[j, 2]))
    theta = float(wrap(poses[j, 2] + alpha * dtheta))
    return np.array([xy[0], xy[1], theta], dtype=float)
    # END TODO 4


def estimate_time_offset(data, taus=None):
    """Quét τ từ 0 đến 200 ms, trừ τ khỏi timestamp LiDAR và chấm NIS.

    Chỉ dùng odometry, beacon đã biết và số đo trước giây 18 của lượt 60 s,
    trước cửa sổ lỗi giữa lượt chạy và gồm lượt rẽ đầu để nhận dạng offset.
    Mỗi ứng viên chạy lại EKF tại thời điểm scan,
    chọn NIS trung bình nhỏ nhất (không gating). NIS/dof gần 1 dùng để
    kiểm nhất quán; chọn theo khoảng cách tới 1 có thể chọn sai offset khi
    nhiễu hữu hạn làm mọi ứng viên có NIS/dof dưới 1. Khác cách chọn
    «bản đồ sắc nét nhất» của ``time_offset.py`` đếm ô bị chiếm, cách này
    cần beacon và mô hình hiệp phương sai nhưng không cần dựng bản đồ.
    Không đọc ground truth, nhãn lỗi hoặc offset ẩn.
    """
    # BEGIN TODO 4
    if taus is None:
        taus = np.linspace(0.0, 0.2, 21)
    taus = [float(tau) for tau in taus]
    odom_raw = [o for o in data["odom"] if o["t"] <= 18.0 + 1e-9]
    if not odom_raw:
        return float(taus[0])
    odom = fuse_gyro(odom_raw, data["gyro"], use_gyro=True) if "gyro" in data else odom_raw
    t_max = float(odom[-1]["t"])
    max_tau = max(taus)
    raw_scans = [(idx, sc) for idx, sc in enumerate(data["scans"])
                 if float(sc["t"]) <= t_max + max_tau + 1e-9]
    beacons = data["beacons"]
    x0 = np.asarray(data["initial_pose"], dtype=float)
    P0 = np.asarray(data["initial_cov"], dtype=float)
    best_tau = taus[0]
    best_nis = float("inf")
    for tau in taus:
        scans = []
        for idx, sc in raw_scans:
            st = float(sc["t"]) - tau
            if 0.0 <= st <= t_max:
                scans.append((st, idx, sc))
        scans.sort(key=lambda s: (s[0], s[1]))
        x = x0.copy()
        P = P0.copy()
        nises = []
        j = 0
        for o in odom:
            cursor = o["t"] - o["dt"]
            while j < len(scans) and scans[j][0] <= o["t"] + 1e-10:
                st, _, sc = scans[j]
                if st + 1e-9 < cursor:
                    j += 1
                    continue
                frac = max(0.0, (st - cursor) / o["dt"])
                if frac:
                    x, P = ekf_predict(x, P, o["ds"] * frac, o["dtheta"] * frac, o["cov"] * frac)
                cursor = st
                for bid, z in zip(sc["beacon_ids"], sc["z"]):
                    x, P, nu, Scov = beacon_update(x, P, z, beacons[int(bid)], sc["R"])
                    nises.append(nis_statistic(nu, Scov))
                j += 1
            frac = max(0.0, (o["t"] - cursor) / o["dt"])
            if frac:
                x, P = ekf_predict(x, P, o["ds"] * frac, o["dtheta"] * frac, o["cov"] * frac)
        mean_nis = float(np.mean(nises)) if nises else float("inf")
        if mean_nis < best_nis:
            best_nis = mean_nis
            best_tau = tau
    return float(best_tau)
    # END TODO 4


def gate_and_associate(cost, gate=9.21):
    """Ghép track–detection bằng chi bình phương rồi Hungarian.

    ``cost`` là NIS; chỉ giá trị hữu hạn, không âm và ≤ ``gate`` được ghép.
    Dummy riêng cho mỗi hàng giúp tối đa số cặp hợp lệ trước khi giảm chi phí.
    Trả danh sách cặp chỉ số và hai danh sách chưa ghép, kể cả ma trận rỗng.
    """
    # BEGIN TODO 5
    c = np.asarray(cost, dtype=float)
    if c.ndim != 2:
        raise ValueError("Ma trận chi phí phải có 2 chiều")
    n, m = c.shape
    if n == 0 or m == 0:
        return [], list(range(n)), list(range(m))
    gate = float(gate)
    valid = np.isfinite(c) & (c >= 0.0) & (c <= gate)
    if not np.any(valid):
        return [], list(range(n)), list(range(m))
    dummy_cost = (n + 1) * max(gate, 1.0) + 1.0
    big = (n + 1) * dummy_cost + 1.0
    aug = np.full((n, m + n), big, dtype=float)
    aug[:, :m] = np.where(valid, c, big)
    for i in range(n):
        aug[i, m + i] = dummy_cost
    rows, cols = hungarian_numpy(aug)
    pairs = [(int(r), int(col)) for r, col in zip(rows, cols) if col < m and valid[r, col]]
    matched_r = {r for r, _ in pairs}
    matched_c = {col for _, col in pairs}
    unmatched_r = [i for i in range(n) if i not in matched_r]
    unmatched_c = [j for j in range(m) if j not in matched_c]
    return pairs, unmatched_r, unmatched_c
    # END TODO 5


def predict_cv(x4, times):
    """Dự đoán vị trí với trạng thái [x, y, vx, vy] và horizon tính bằng giây."""
    # BEGIN TODO 6
    x = np.asarray(x4, dtype=float)
    t = np.asarray(times, dtype=float)
    return x[:2] + t[:, None] * x[2:4]
    # END TODO 6


def estimate_turn_rate(history):
    """Ước lượng ω bằng hồi quy góc vận tốc đã unwrap của lịch sử track.

    Bỏ các mẫu đứng yên vì hướng của vận tốc gần không không xác định.
    """
    # BEGIN TODO 6
    if not history:
        return 0.0
    t_last = float(history[-1][0])
    ts, angles = [], []
    for t, state in history:
        t = float(t)
        if t < t_last - 1.5 - 1e-9:
            continue
        vx, vy = float(state[2]), float(state[3])
        if np.hypot(vx, vy) > 0.1:
            ts.append(t)
            angles.append(np.arctan2(vy, vx))
    if len(ts) < 2:
        return 0.0
    ts = np.asarray(ts, dtype=float)
    angles = np.unwrap(np.asarray(angles, dtype=float))
    dt = ts - ts.mean()
    denom = float(dt @ dt)
    if denom <= 1e-12:
        return 0.0
    return float((dt @ (angles - angles.mean())) / denom)
    # END TODO 6


def predict_ctrv(x4, times, omega=0.0):
    """Dự đoán quay đều; giới hạn ω→0 liên tục với mô hình CV."""
    # BEGIN TODO 6
    omega = float(omega)
    if abs(omega) < 1e-7:
        return predict_cv(x4, times)
    x = np.asarray(x4, dtype=float)
    t = np.asarray(times, dtype=float)
    a = omega * t
    sin_a = np.sin(a)
    one_minus_cos = 2.0 * np.sin(0.5 * a) ** 2
    px = x[0] + (x[2] * sin_a - x[3] * one_minus_cos) / omega
    py = x[1] + (x[2] * one_minus_cos + x[3] * sin_a) / omega
    return np.column_stack((px, py))
    # END TODO 6


def predict_static(x4, times):
    """Baseline giữ nguyên vị trí hiện tại ở mọi horizon."""
    # BEGIN TODO 6
    x = np.asarray(x4, dtype=float)
    t = np.asarray(times, dtype=float)
    return np.tile(x[:2], (len(t), 1))
    # END TODO 6


def prediction_metrics(pred, gt, miss_threshold=0.5):
    """Trả ADE, FDE và miss theo sai số cuối quỹ đạo vượt ngưỡng mét.

    Chấp nhận một quỹ đạo N×2 hoặc một lô B×N×2; kết quả lấy trung bình lô.
    """
    # BEGIN TODO 6
    pred = np.asarray(pred, dtype=float)
    gt = np.asarray(gt, dtype=float)
    if pred.ndim == 2:
        pred = pred[None, :, :]
        gt = gt[None, :, :]
    dist = np.linalg.norm(pred - gt, axis=-1)
    fde = dist[:, -1]
    return {
        "ade": float(np.mean(dist)),
        "fde": float(np.mean(fde)),
        "miss": float(np.mean(fde > miss_threshold)),
    }
    # END TODO 6


def innovation_whiteness(nu, max_lag=20):
    """Tự tương quan chuẩn hoá sau trừ trung bình, không gồm lag 0.

    Với vector innovation, mỗi kênh được chuẩn hoá riêng rồi lấy trung bình
    tương quan. Dải tham chiếu ±1,96/√N; FAIL khi ít nhất 4/20 lag vượt dải.
    Chuỗi hằng có tương quan bằng 0. Đây là kiểm tra mô phỏng, không là chứng
    minh độc lập thống kê cho dữ liệu đã qua gating.
    """
    # BEGIN TODO 7
    arr = np.asarray(nu, dtype=float)
    if arr.ndim == 1:
        arr = arr[:, None]
    n, d = arr.shape
    max_lag = int(max_lag)
    centered = arr - arr.mean(axis=0, keepdims=True)
    denom = np.sum(centered * centered, axis=0)
    acf = np.zeros(max_lag, dtype=float)
    for k in range(1, max_lag + 1):
        if k >= n:
            acf[k - 1] = 0.0
            continue
        num = np.sum(centered[:-k] * centered[k:], axis=0)
        r = np.where(denom > 1e-15, num / np.where(denom > 1e-15, denom, 1.0), 0.0)
        acf[k - 1] = float(np.mean(r))
    bound = float(1.96 / np.sqrt(max(1, n)))
    outside = int(np.sum(np.abs(acf) > bound))
    fraction_outside = float(outside / max(1, max_lag))
    fail = bool(fraction_outside >= 0.2 - 1e-12)
    return {
        "autocorrelation": acf,
        "bound": bound,
        "outside": outside,
        "fraction_outside": fraction_outside,
        "fail": fail,
    }
    # END TODO 7


def cusum(scores, nu=0.5, h=4.5):
    """CUSUM một phía g←max(0,g+s−ν); báo động tại mọi mẫu g>h."""
    # BEGIN TODO 7
    s = np.asarray(scores, dtype=float)
    nu = float(nu)
    h = float(h)
    g = np.zeros(len(s), dtype=float)
    acc = 0.0
    for i, val in enumerate(s):
        acc = max(0.0, acc + float(val) - nu)
        g[i] = acc
    return {"g": g, "alarms": g > h}
    # END TODO 7


def diagnose(diag, method="cusum", h=4.5, window=20, return_trace=False):
    """Phân loại lỗi từ residual quan sát, không đọc nhãn hoặc ground truth.

    Ước lượng mức nền bằng median/MAD trong 10 giây đầu (tối đa 1/3 lượt).
    NIS cửa sổ dùng NIS beacon hai bậc tự do để báo động, rồi dùng residual
    chuẩn hoá để định vị cảm biến. CUSUM tích luỹ từng kênh residual.
    Onset là thời điểm báo động, không phải thời điểm lỗi thật.
    ``return_trace=True`` thêm các lần chuyển từ không báo sang báo của
    từng kênh, phục vụ đếm sự kiện báo giả thay vì chỉ đếm báo đầu tiên.
    """
    # BEGIN TODO 7
    if method not in ("cusum", "window", "nis"):
        raise ValueError(f"Phương pháp chẩn đoán không hợp lệ: {method}")
    t = np.asarray(diag["t"], dtype=float)
    n = len(t)
    if n == 0:
        out = {"fault": "none", "onset": None}
        if return_trace:
            out["events"] = []
        return out
    base_end = min(int(np.searchsorted(t, t[0] + 10.0, side="right")), max(5, n // 3))
    base_end = max(min(n, 5), base_end)
    channels = [
        ("wheel_residual", "wheel_slip"),
        ("gyro_residual", "gyro_drift"),
        ("time_residual", "lidar_jump"),
    ]
    zs, lengths, mads, meds, scales = {}, {}, {}, {}, {}
    for ch, _ in channels:
        x = np.asarray(diag[ch], dtype=float)
        b = x[:base_end]
        nz = np.flatnonzero(b != 0.0)
        b_eff = b[nz[0]:] if len(nz) >= 5 else b
        med = float(np.median(b_eff))
        mad = float(np.median(np.abs(b_eff - med)))
        scale = max(1.4826 * mad, float(np.std(b_eff)), 1e-4)
        zs[ch] = (x - med) / scale
        c = b_eff - b_eff.mean()
        denom = float(c @ c)
        if len(b_eff) >= 4 and denom > 1e-15:
            r1 = float(np.clip((c[:-1] @ c[1:]) / denom, 0.0, 0.85))
            lengths[ch] = float((1.0 + r1) / (1.0 - r1))
        else:
            lengths[ch] = 1.0
        mads[ch], meds[ch], scales[ch] = mad, med, scale

    events = []
    if method == "cusum":
        for ch, fname in channels:
            h_eff = float(h) * lengths[ch]
            ap = cusum(zs[ch], nu=1.2, h=h_eff)["alarms"]
            an = cusum(-zs[ch], nu=1.2, h=h_eff)["alarms"]
            al = ap | an
            for idx in range(n):
                if al[idx] and (idx == 0 or not al[idx - 1]):
                    events.append({"fault": fname, "onset": float(t[idx])})
    else:
        w = max(1, int(window))
        nis = np.asarray(diag["nis"], dtype=float)
        nis_win = np.array([nis[max(0, k - w + 1):k + 1].mean() for k in range(n)], dtype=float)
        al = nis_win > float(h)
        t_cum = np.cumsum(np.asarray(diag["time_residual"], dtype=float) - meds["time_residual"]) / scales["time_residual"]
        for idx in range(n):
            if al[idx] and (idx == 0 or not al[idx - 1]):
                lo = max(0, idx - w + 1)
                scores = {}
                for ch, fname in channels:
                    if ch == "time_residual" and mads[ch] <= 1e-6:
                        scores[fname] = float(abs(t_cum[idx]))
                    else:
                        scores[fname] = float(np.mean(np.abs(zs[ch][lo:idx + 1])))
                events.append({"fault": max(scores, key=scores.get), "onset": float(t[idx])})

    events.sort(key=lambda e: e["onset"])
    out = {"fault": events[0]["fault"], "onset": events[0]["onset"]} if events else {"fault": "none", "onset": None}
    if return_trace:
        out["events"] = events
    return out
    # END TODO 7


def ci_heading(theta_a, var_a, theta_b, var_b):
    """Covariance intersection hai heading có tương quan chưa biết.

    Tối thiểu phương sai CI vô hướng chọn nguồn chính xác hơn; khi phương
    sai bằng nhau chọn trọng số 1/2. Nội suy góc theo cung ngắn qua ±π.
    """
    # BEGIN BONUS
    var_a = float(var_a)
    var_b = float(var_b)
    if not (np.isfinite(var_a) and np.isfinite(var_b) and var_a > 0.0 and var_b > 0.0):
        raise ValueError("Phương sai heading phải dương và hữu hạn")
    if np.isclose(var_a, var_b, rtol=1e-12, atol=1e-15):
        w = 0.5
    elif var_a < var_b:
        w = 1.0
    else:
        w = 0.0
    inv_var = w / var_a + (1.0 - w) / var_b
    variance = 1.0 / inv_var
    wa = (w / var_a) / inv_var
    diff = float(wrap(float(theta_b) - float(theta_a)))
    theta = float(wrap(float(theta_a) + (1.0 - wa) * diff))
    return theta, float(variance)
    # END BONUS


def retrodict(x, P, z, H, R, F, Q):
    """Cập nhật số đo trễ của mô hình tuyến tính x_hiện=F x_cũ+w.

    Khôi phục moment cũ từ F,Q; dùng hiệp phương sai chéo F P_cũ Hᵀ
    để cập nhật trực tiếp trạng thái hiện tại. Cần F khả nghịch và P−Q PSD.
    """
    # BEGIN BONUS
    x = np.asarray(x, dtype=float)
    P = np.asarray(P, dtype=float)
    z = np.asarray(z, dtype=float)
    H = np.asarray(H, dtype=float)
    R = np.asarray(R, dtype=float)
    F = np.asarray(F, dtype=float)
    Q = np.asarray(Q, dtype=float)
    if abs(float(np.linalg.det(F))) <= 1e-12:
        raise ValueError("F phải khả nghịch")
    P_diff = 0.5 * ((P - Q) + (P - Q).T)
    if float(np.linalg.eigvalsh(P_diff).min()) < -1e-10:
        raise ValueError("P - Q phải nửa xác định dương")
    F_inv = np.linalg.inv(F)
    x_old = F_inv @ x
    P_old = F_inv @ P_diff @ F_inv.T
    P_old = 0.5 * (P_old + P_old.T)
    nu = z - H @ x_old
    S = H @ P_old @ H.T + R
    S = 0.5 * (S + S.T)
    P_xz = F @ P_old @ H.T
    W = np.linalg.solve(S, P_xz.T).T
    x_new = x + W @ nu
    K = F_inv @ W
    A = np.eye(len(x)) - K @ H
    P_new = F @ (A @ P_old @ A.T + K @ R @ K.T) @ F.T + Q
    P_new = 0.5 * (P_new + P_new.T)
    return x_new, P_new
    # END BONUS


def cusum_delay(slopes, seed=0):
    """Đo độ trễ CUSUM trên mô phỏng residual chuẩn hoá trôi tuyến tính.

    Lỗi bắt đầu ở 10 s, lấy mẫu 10 Hz trong 120 s; dùng chung nhiễu cho
    các dốc để so sánh công bằng. Không phát hiện trả độ trễ vô cực.
    """
    # BEGIN BONUS
    slopes_arr = np.asarray(slopes, dtype=float)
    t = np.arange(1201, dtype=float) * 0.1
    onset = 10.0
    rng = np.random.default_rng(int(seed))
    noise = rng.normal(0.0, 1.0, len(t))
    delays = []
    for slope in slopes_arr:
        drift = float(slope) * np.maximum(0.0, t - onset)
        scores = noise + drift
        al = cusum(scores, nu=0.5, h=4.5)["alarms"] | cusum(-scores, nu=0.5, h=4.5)["alarms"]
        idx = np.flatnonzero(al & (t >= onset))
        delays.append(float(t[idx[0]] - onset) if len(idx) else float("inf"))
    return {"slopes": slopes_arr.copy(), "delay": np.asarray(delays, dtype=float)}
    # END BONUS
