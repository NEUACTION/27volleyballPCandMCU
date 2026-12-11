#!/usr/bin/env python3
# -*- coding: utf-8 -*-


import math
import os
import re
from collections import deque

import numpy as np

# ======================= 可调参数 =======================
THRESH_Z            = 2.0       # m, 进入预测的阈值高度
PLATE_Z             = 0.25205   # m, 击盘面高度
WINDOW_MS           = 160       # ms, 滑动窗口
MIN_PTS             = 8         # 最少样本数
JERK_ALPHA          = 0.01      # 二次项显著性 alpha
TTI_MIN_MS          = 10.0      # ms
TTI_MAX_MS          = 300.0     # ms
FIT_MAD_MAX         = 0.030     # m, 拟合残差上限
REMIND_MS           = 200.0     # ms, 提前提醒窗口
FREEZE_TOLERANCE_MS = 10.0      # ms

DATA_FILE           = ".gitkeep"                # 输入轨迹文件
LOG_FILE            = "/home/hafilsave/code/git/2027CV/fout2.txt" # 日志文件
VERBOSE             = True                      # True 时同时打印到终端
DATA_SCALE          = 0.001                     # 输入 x/y/z → m（mm→m 用 0.001；已是 m 用 1.0）

K_DEPTH_WEIGHT_POWER = 4.0
K_DEPTH_WEIGHT_FLOOR = 0.20
# ========================================================


def depth_confidence(z, nearest):
    return max(K_DEPTH_WEIGHT_FLOOR,
               (nearest / max(nearest, z)) ** K_DEPTH_WEIGHT_POWER)


def eval_poly_(p, t, t_mid, order):
    tau = t - t_mid
    y = 0.0
    for k in range(order, -1, -1):
        y = y * tau + p[k]
    return y


def find_root_(p, t_mid, order, target, t1, t2):
    if t2 <= t1:
        return -1.0
    N = 200
    f = lambda t: eval_poly_(p, t, t_mid, order) - target
    prev_t = t1
    prev_f = f(t1)
    for i in range(1, N + 1):
        t = t1 + (t2 - t1) * i / N
        ft = f(t)
        if math.isfinite(prev_f) and math.isfinite(ft) and prev_f >= 0.0 and ft <= 0.0:
            lo, hi = prev_t, t
            for _ in range(70):
                m = 0.5 * (lo + hi)
                fm = f(m)
                if fm <= 0.0:
                    hi = m
                else:
                    lo = m
            return 0.5 * (lo + hi)
        prev_t = t
        prev_f = ft
    return -1.0


def llround(x):
    return int(math.floor(x + 0.5)) if x >= 0.0 else -int(math.floor(-x + 0.5))


class CenterData:
    __slots__ = ("x", "y", "z", "timestamp")

    def __init__(self, x=-9999.0, y=-9999.0, z=-9999.0, timestamp=0):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)
        self.timestamp = int(timestamp)


class TimeToImpact:
    def __init__(self):
        self.window_ms_            = WINDOW_MS
        self.min_pts_              = MIN_PTS
        self.jerk_alpha_           = JERK_ALPHA
        self.tti_min_ms_           = TTI_MIN_MS
        self.tti_max_ms_           = TTI_MAX_MS
        self.fit_mad_max_          = FIT_MAD_MAX
        self.thresh_z_             = THRESH_Z
        self.plate_z_              = PLATE_Z
        self.remind_ms_            = REMIND_MS
        self.freeze_tolerance_ms_  = FREEZE_TOLERANCE_MS

        if not (math.isfinite(self.thresh_z_) and math.isfinite(self.plate_z_)
                and self.thresh_z_ > self.plate_z_):
            raise ValueError("TTI requires finite thresh_z > plate_z")
        if self.window_ms_ < 60:
            self.window_ms_ = 180
        if self.min_pts_ < 3:
            self.min_pts_ = 5
        if self.jerk_alpha_ <= 0.0:
            self.jerk_alpha_ = 5e-3
        if self.tti_min_ms_ <= 0.0:
            self.tti_min_ms_ = 3.0
        if self.tti_max_ms_ <= self.tti_min_ms_:
            self.tti_max_ms_ = max(500.0, self.tti_min_ms_ + 1.0)
        if self.fit_mad_max_ <= 0.0:
            self.fit_mad_max_ = 0.012
        if not math.isfinite(self.remind_ms_) or self.remind_ms_ < 0.0:
            self.remind_ms_ = 100.0
        if not math.isfinite(self.freeze_tolerance_ms_) or self.freeze_tolerance_ms_ < 0.0:
            self.freeze_tolerance_ms_ = 10.0

        # 历史
        self.ts_  = deque()
        self.xyz_ = deque()

        # 状态
        self.latched_            = False
        self.can_output_         = False
        self.threshold_seen_     = False
        self.threshold_first_us_ = 0
        self.last_input_us_      = 0

        # 输出
        self.tti_ms_    = -9999.0
        self.px_mm_     = -9999.0
        self.py_mm_     = -9999.0
        self.t_cross_us_ = 0
        self.t_plate_us_ = 0

        # 诊断
        self.last_F_          = 0.0
        self.last_F_crit_     = 0.0
        self.last_cubic_used_ = False
        self.last_rms_z_mm_   = 0.0

        # 验证
        self.val_armed_       = False
        self.v_fired_         = False
        self.v_lost_          = False
        self.v_cross_pred_us_ = 0
        self.v_plate_pred_us_ = 0
        self.v_tti_pred_ms_   = 0.0
        self.v_prev_z_        = 1e9
        self.v_prev_t_us_     = 0

        log_dir = os.path.dirname(LOG_FILE)
        if log_dir:
            os.makedirs(log_dir, exist_ok=True)
        self.fout_ = open(LOG_FILE, "a", encoding="utf-8")
        self._dump_config_header("init")

    # ---------- 日志 ----------
    def _log_file(self, msg):
        self.fout_.write(msg + "\n")
        self.fout_.flush()

    def _log(self, msg):
        self._log_file(msg)
        if VERBOSE:
            print(msg)

    def close(self):
        try:
            self.fout_.flush()
            self.fout_.close()
        except Exception:
            pass

    # ---------- 拟合 ----------
    def fit_axis_(self, U, Y, t_mid, order):
        n = len(U)
        if n < order + 2 or len(Y) != n:
            return None

        time_scale = max(0.001, 0.5 * (U[-1] - U[0]))
        if len(self.xyz_) != n:
            return None

        nearest = min(pt[2] for pt in self.xyz_)
        if not math.isfinite(nearest) or nearest <= 0.0:
            return None

        scaled = np.zeros(4)
        for pass_i in range(4):
            design   = np.zeros((n, order + 1))
            response = np.zeros(n)
            for i in range(n):
                sigma = (U[i] - t_mid) / time_scale
                row = np.zeros(4)
                power = 1.0
                for k in range(order + 1):
                    row[k] = power
                    power *= sigma

                weight = depth_confidence(self.xyz_[i][2], nearest)
                if pass_i > 0:
                    residual = Y[i] - float(row.dot(scaled))
                    scale = max(0.004, min(0.015, self.fit_mad_max_))
                    a = abs(residual) / scale
                    weight *= 1.0 if a <= 1.5 else 1.5 / a

                rw = math.sqrt(weight)
                design[i, :] = rw * row[:order + 1]
                response[i] = rw * Y[i]

            sol, _, rank, _ = np.linalg.lstsq(design, response, rcond=None)
            if rank < order + 1:
                return None
            if not np.all(np.isfinite(sol)):
                return None
            scaled = np.zeros(4)
            scaled[:order + 1] = sol

        p = np.zeros(4)
        scale_power = 1.0
        for k in range(order + 1):
            p[k] = scaled[k] / scale_power
            scale_power *= time_scale
        return p

    def ssr_axis_(self, U, Y, t_mid, order, p):
        nearest = min(pt[2] for pt in self.xyz_)
        s = 0.0
        for i in range(len(U)):
            r = Y[i] - eval_poly_(p, U[i], t_mid, order)
            s += depth_confidence(self.xyz_[i][2], nearest) * r * r
        return s

    # ---------- 主流程 ----------
    def predict(self, d):
        def reject(reason):
            if (self.latched_ and self.threshold_seen_ and d.timestamp >= self.threshold_first_us_
                    and (self.t_plate_us_ - d.timestamp) * 1e-3 <= self.remind_ms_
                    and (d.timestamp - self.v_plate_pred_us_) * 1e-3 >= self.freeze_tolerance_ms_):
                self.can_output_ = True
                self._log(f"[TTI freeze] ts_us={d.timestamp} reason=deadline_with_previous_valid_prediction")
                return True
            self._log(f"[TTI reject] ts_us={d.timestamp} z_m={d.z:.6f} n={len(self.ts_)} reason={reason}")
            return False

        valid_sample = (math.isfinite(d.x) and math.isfinite(d.y) and math.isfinite(d.z)
                        and abs(d.x) < 9000.0 and abs(d.y) < 9000.0
                        and 0.0 < d.z < 9000.0 and d.timestamp != 0)

        sample_ts = d.timestamp

        if valid_sample:
            restart = (self.last_input_us_ != 0 and
                       (sample_ts < self.last_input_us_ or
                        (sample_ts > self.last_input_us_ and
                         sample_ts - self.last_input_us_ > self.window_ms_ * 1000)))
            if restart:
                self.can_output_ = False
                self.threshold_seen_ = False
                self.threshold_first_us_ = 0
                self.ts_.clear()
                self.xyz_.clear()
                self.latched_ = self.val_armed_ = self.v_fired_ = self.v_lost_ = False
                self.tti_ms_ = self.px_mm_ = self.py_mm_ = -9999.0
                self.t_cross_us_ = self.t_plate_us_ = 0

            self.last_input_us_ = sample_ts
            if (not self.threshold_seen_) and d.z <= self.thresh_z_:
                self.threshold_seen_ = True
                self.threshold_first_us_ = sample_ts

        if self.can_output_:
            return True

        if valid_sample:
            back_step = (len(self.ts_) > 0 and sample_ts < self.ts_[-1])
            long_gap  = (len(self.ts_) > 0 and sample_ts > self.ts_[-1] and
                         sample_ts - self.ts_[-1] > self.window_ms_ * 1000)
            if back_step or long_gap:
                self.ts_.clear()
                self.xyz_.clear()
                self.latched_ = self.val_armed_ = self.v_fired_ = self.v_lost_ = False

            if len(self.ts_) > 0 and sample_ts == self.ts_[-1]:
                return reject("if (!ts_.empty() && sample_ts_us == ts_.back())")

            self.ts_.append(sample_ts)
            self.xyz_.append(np.array([d.x, d.y, d.z], dtype=float))
        elif self.latched_:
            if self.val_armed_ and not self.v_lost_:
                self.v_lost_ = True
                margin_ms = (sample_ts - self.v_plate_pred_us_) * 1e-3
                tag = "[OK  预测击盘在球消失之前]" if margin_ms > 0.0 else "[OUT 球消失早于预测击盘]"
                self._log(f"[VAL] loss: t_loss_us={sample_ts}  t_plate_pred_us={self.v_plate_pred_us_}  "
                          f"margin_ms={margin_ms}  {tag}")
            return reject("invalid_input_or_fit_or_release")

        # 裁剪滑动窗口
        span_us = self.window_ms_ * 1000
        while len(self.ts_) > 1 and self.ts_[-1] - self.ts_[0] > span_us:
            self.ts_.popleft()
            self.xyz_.popleft()

        n = len(self.ts_)
        if n < self.min_pts_ or not valid_sample:
            return reject("if (n < min_pts_ || !valid_sample)")

        history_us  = int(self.tti_max_ms_ * 1000.0)
        time_origin = self.ts_[0] - history_us if self.ts_[0] > history_us else 0
        t_mid = 0.5 * ((self.ts_[0] - time_origin) + (self.ts_[-1] - time_origin)) * 1e-6

        U = [(self.ts_[i] - time_origin) * 1e-6 for i in range(n)]
        X = [self.xyz_[i][0] for i in range(n)]
        Y = [self.xyz_[i][1] for i in range(n)]
        Z = [self.xyz_[i][2] for i in range(n)]

        if U[-1] - U[0] < 0.05:
            return reject("if (U.back() - U.front() < 0.05)")

        pz_linear = self.fit_axis_(U, Z, t_mid, 1)
        if pz_linear is None:
            return reject("if (!fit_axis_(U, Z, t_mid, 1, pz_linear))")

        pz = pz_linear.copy()
        order = 1
        self.last_F_ = 0.0
        self.last_F_crit_ = 0.0
        self.last_cubic_used_ = False

        if n >= max(self.min_pts_, 10) and U[-1] - U[0] >= 0.10:
            pz_quad = self.fit_axis_(U, Z, t_mid, 2)
            if pz_quad is not None:
                ssr1 = self.ssr_axis_(U, Z, t_mid, 1, pz_linear)
                ssr2 = self.ssr_axis_(U, Z, t_mid, 2, pz_quad)
                noise = max(0.004, min(self.fit_mad_max_, 0.015))
                self.last_F_ = max(0.0, ssr1 - ssr2) / max(ssr2 / (n - 3), noise * noise)
                self.last_F_crit_ = max(6.0, -2.0 * math.log(
                    max(1e-6, min(0.25, self.jerk_alpha_))))
                v_now_q = pz_quad[1] + 2.0 * pz_quad[2] * (U[-1] - t_mid)
                v_end_q = v_now_q + 2.0 * pz_quad[2] * self.tti_max_ms_ * 1e-3
                if (self.last_F_ > self.last_F_crit_ and ssr2 < 0.65 * ssr1
                        and abs(2.0 * pz_quad[2]) < 30.0
                        and v_now_q < -0.2 and v_end_q < -0.2):
                    pz = pz_quad.copy()
                    order = 2

        px = self.fit_axis_(U, X, t_mid, 2)
        py = self.fit_axis_(U, Y, t_mid, 2)
        if px is None or py is None:
            return reject("if (!fit_axis_(U, X, t_mid, 2, px) || !fit_axis_(U, Y, t_mid, 2, py))")

        ssrz = 0.0
        for i in range(n):
            residual = Z[i] - eval_poly_(pz, U[i], t_mid, order)
            ssrz += residual * residual
        self.last_rms_z_mm_ = math.sqrt(ssrz / n) * 1000.0

        weighted_squared = 0.0
        weight_sum = 0.0
        supported = 0
        nearest = min(Z)
        huber_delta = 1.5 * max(0.004, min(0.015, self.fit_mad_max_))
        for i in range(n):
            residual = abs(Z[i] - eval_poly_(pz, U[i], t_mid, order))
            weight = depth_confidence(Z[i], nearest) * (1.0 if residual <= huber_delta else huber_delta / residual)
            weighted_squared += weight * residual * residual
            weight_sum += weight
            if residual <= 2.0 * self.fit_mad_max_:
                supported += 1
        robust_rms = math.sqrt(weighted_squared / weight_sum)
        if robust_rms > 1.5 * self.fit_mad_max_ or supported * 5 < n * 3:
            return reject("fit_residual_or_insufficient_support")

        v_now = pz[1] + 2.0 * pz[2] * (U[-1] - t_mid)
        if v_now >= -0.2:
            return reject("if (v_now >= -0.2)")

        z_drop_mm = (Z[0] - Z[-1]) * 1000.0
        if z_drop_mm <= 30.0:
            return reject("if (z_drop_mm <= 30.0)")

        horizon = self.tti_max_ms_ * 1e-3
        t1 = max(0.0, U[0] - horizon)
        t2 = U[-1] + horizon
        t_cross = find_root_(pz, t_mid, order, self.thresh_z_, t1, t2)
        if t_cross < 0.0:
            return reject("if (t_cross < 0.0)")
        t_plate = find_root_(pz, t_mid, order, self.plate_z_, t_cross, t_cross + horizon)
        if t_plate < 0.0 or t_plate <= t_cross or t_plate < U[-1]:
            return reject("if (t_plate < 0.0 || t_plate <= t_cross || t_plate < U.back())")

        TTI_ms = (t_plate - t_cross) * 1000.0
        if not (self.tti_min_ms_ <= TTI_ms <= self.tti_max_ms_):
            return reject("if (!(TTI_ms >= tti_min_ms_ && TTI_ms <= tti_max_ms_))")

        px_mm = eval_poly_(px, t_plate, t_mid, 2) * 1000.0
        py_mm = eval_poly_(py, t_plate, t_mid, 2) * 1000.0
        if (not math.isfinite(px_mm) or not math.isfinite(py_mm)
                or abs(px_mm) > 2e4 or abs(py_mm) > 2e4):
            return reject("std::fabs(px_mm) > 2e4 || std::fabs(py_mm) > 2e4)")

        if self.latched_ and self.ts_[-1] > self.t_plate_us_ + 300000:
            if self.val_armed_ and not self.v_lost_:
                self.v_lost_ = True
                margin_ms = (self.ts_[-1] - self.v_plate_pred_us_) * 1e-3
                tag = ("[OK  球在预测击盘后 ~300ms 内离场]" if margin_ms <= 300.0
                       else "[OUT 球在预测击盘后仍在视野 >300ms]")
                self._log(f"[VAL] release: t_last_us={self.ts_[-1]}  "
                          f"t_plate_pred_us={self.v_plate_pred_us_}  margin_ms={margin_ms}  {tag}")
            self.latched_ = False
            self.val_armed_ = False
            self.ts_.clear()
            self.xyz_.clear()
            self.tti_ms_ = self.px_mm_ = self.py_mm_ = -9999.0
            self.t_cross_us_ = self.t_plate_us_ = 0
            return reject("invalid_input_or_fit_or_release")

        self.tti_ms_     = TTI_ms
        self.px_mm_      = px_mm
        self.py_mm_      = py_mm
        self.t_cross_us_ = time_origin + llround(t_cross * 1e6)
        self.t_plate_us_ = time_origin + llround(t_plate * 1e6)
        self.latched_    = True

        if self.threshold_seen_:
            self.t_cross_us_ = self.threshold_first_us_
            self.t_plate_us_ = self.threshold_first_us_ + llround(TTI_ms * 1000.0)
            remaining_ms = (self.t_plate_us_ - sample_ts) * 1e-3
            self.can_output_ = (remaining_ms <= self.remind_ms_
                                and remaining_ms >= self.freeze_tolerance_ms_)

        if not self.val_armed_:
            self.val_armed_ = True
            self.v_fired_   = False
            self.v_lost_    = False
            self.v_prev_z_    = self.xyz_[-2][2] if len(self.xyz_) > 1 else d.z
            self.v_prev_t_us_ = self.ts_[-2]    if len(self.ts_)  > 1 else sample_ts
            self.v_cross_pred_us_ = self.t_cross_us_
            self.v_plate_pred_us_ = self.t_plate_us_
            self.v_tti_pred_ms_   = TTI_ms

        if (not self.v_fired_) and self.v_prev_z_ > self.thresh_z_ and d.z <= self.thresh_z_:
            denom = (self.v_prev_z_ - d.z)
            frac = (self.v_prev_z_ - self.thresh_z_) / denom if denom != 0.0 else 1.0
            t_obs_us = self.v_prev_t_us_ + int(frac * (sample_ts - self.v_prev_t_us_))
            err_ms = (t_obs_us - self.v_cross_pred_us_) * 1e-3
            self.v_fired_ = True
            tag = "[OK]" if abs(err_ms) < 50.0 else "[OUT |err|>=50ms]"
            self._log(f"[VAL] crossing: t_obs_us={t_obs_us}  "
                      f"t_cross_pred_us={self.v_cross_pred_us_}  err_ms={err_ms}  {tag}")

        self.v_prev_z_    = d.z
        self.v_prev_t_us_ = sample_ts

        log_line = (f"ts_us={sample_ts}  can_output={self.can_output_}  TTI_ms={TTI_ms}  "
                    f"land_mm=({px_mm},{py_mm})  thresh={self.thresh_z_ * 1000.0}mm  "
                    f"plate={self.plate_z_ * 1000.0}mm  order={order}  "
                    f"F={self.last_F_} (crit={self.last_F_crit_})  "
                    f"rms_z_mm={self.last_rms_z_mm_}  n={n}")
        self._log_file(log_line)

        order_tag = "[linear-z]" if order == 1 else "[quadratic-z]"
        print(f"[TTI] ts={sample_ts}  TTI={TTI_ms} ms  land=({px_mm},{py_mm}) mm  "
              f"order={order} {order_tag}  rms_z={self.last_rms_z_mm_} mm  n={n}")
        return True

    def _dump_config_header(self, source):
        if self.fout_.closed:
            return

        def row(name, value, meaning):
            self.fout_.write(f"{name:<26}{value:<16}{meaning}\n")

        w = self.fout_.write
        w("=" * 80 + "\n")
        w(f"[TTI] config snapshot   source = {source}\n")
        w("-" * 80 + "\n")
        w(f"{'参数名':<26}{'当前值':<16}含义 / 调参方向\n")
        w("-" * 80 + "\n")

        row("tti_window_ms",            f"{self.window_ms_} ms",
            "滑动窗口长度。↑ 速度估计更稳但混入旧轨迹；↓ 旧点滑出快")
        row("tti_min_pts",              f"{self.min_pts_}",
            "最少样本数。↑ 等更稳再算(推迟首次输出)；↓ 更早拟合但抗噪差")
        row("tti_jerk_alpha",           f"{self.jerk_alpha_:.3g}",
            "二次项显著性 alpha。↑ 更易启用二次项；↓ 更难启用，落点更稳")
        row("tti_min_ms",               f"{self.tti_min_ms_:.2f} ms",
            "TTI 下界。↑ 拒绝过快球；↓ 允许更快球")
        row("tti_max_ms",               f"{self.tti_max_ms_:.2f} ms",
            "TTI 上界。↑ 允许更慢球；↓ 收紧慢球(常见: 球慢时改大)")
        row("tti_fit_mad_max",          f"{self.fit_mad_max_:.4f} m",
            "拟合残差上限。↑ 容忍大噪声；↓ 收紧剔跳变")
        row("tti_thresh_z",             f"{self.thresh_z_:.4f} m",
            "进入预测阈值高度。↑ 更早进窗口；↓ 更晚进(注意别让球降不到)")
        row("tti_plate_z",              f"{self.plate_z_:.4f} m",
            "击盘面高度。物理标定，勿为日志好看去改")
        row("tti_remind_ms",            f"{self.remind_ms_:.2f} ms",
            "提前提醒窗口。↑ can_output 更早/更宽；↓ 更晚/更窄")
        row("freeze_tolerance_ms",      f"{self.freeze_tolerance_ms_:.2f} ms",
            "冻结容差下界。↑ 容忍更多过期(慎)；↓ 收紧，避免过期输出")

        w("-" * 80 + "\n")
        w("[TTI] 调参速查 (日志现象 -> 首选参数 -> 方向)\n")
        w("-" * 80 + "\n")
        w("一直 n < min_pts                  -> tti_min_pts           ↓\n")
        w("一直 v_now >= -0.2                -> (硬编码)              改源码\n")
        w("一直 t_plate < U.back()           -> tti_max_ms ↑ / tti_window_ms ↑\n")
        w("fit_residual_or_insufficient      -> tti_fit_mad_max ↑ / tti_window_ms ↓\n")
        w("TTI_ms 超范围                     -> tti_max_ms ↑ (或 tti_min_ms ↓)\n")
        w("落点 land_mm 抖动大               -> tti_jerk_alpha ↑ / tti_window_ms ↓\n")
        w("永不启用二次项(order 恒为 1)      -> tti_jerk_alpha ↑ (匀速球则正常)\n")
        w("can_output 一直不来               -> tti_remind_ms ↑ / tti_thresh_z ↑\n")
        w("can_output 只维持 1 帧            -> tti_remind_ms ↑ (或数据在击盘前结束)\n")
        w("can_output 太早 / 输出过期        -> freeze_tolerance_ms ↓ (根因是 freeze 分支逻辑 bug)\n")
        w("[VAL] err_ms 大                   -> 查 thresh_z/plate_z 物理标定(不是调参能修的)\n")
        w("-" * 80 + "\n")
        w("硬编码(需改源码): v_now>=-0.2 | ssr2<0.65*ssr1 | |2*pz[2]|<30 | release=300000us\n")
        w("=" * 80 + "\n")
        self.fout_.flush()


# ======================= 数据读取 / 主程序 =======================

_LINE_RE = re.compile(
    r"timestamp:\s*(\d+).*?x:\s*([-+0-9.eE]+).*?y:\s*([-+0-9.eE]+).*?z:\s*([-+0-9.eE]+)"
)


def parse_line(line):
    m = _LINE_RE.search(line)
    if not m:
        return None
    return CenterData(
        x=float(m.group(2)) * DATA_SCALE,
        y=float(m.group(3)) * DATA_SCALE,
        z=float(m.group(4)) * DATA_SCALE,
        timestamp=int(m.group(1)),
    )


def load_samples(path):
    samples = []
    with open(path, "r", encoding="utf-8") as f:
        for lineno, line in enumerate(f, 1):
            s = parse_line(line)
            if s is not None:
                samples.append(s)
    return samples


def main():
    if not os.path.isfile(DATA_FILE):
        print(f"[main] 找不到输入文件: {DATA_FILE}")
        return 1

    samples = load_samples(DATA_FILE)
    print(f"[main] 从 {DATA_FILE} 读取 {len(samples)} 条轨迹")

    tti = TimeToImpact()
    try:
        for idx, d in enumerate(samples):
            ok = tti.predict(d)
    finally:
        tti.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())