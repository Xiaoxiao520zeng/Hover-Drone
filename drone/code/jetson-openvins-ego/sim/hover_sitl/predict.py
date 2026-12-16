"""仿真实验。只在跟随器位置反馈内使用，不修改传感器时间戳或里程计。"""
import math
import numpy as np

# 仅用于当前仿真。超过本次实测消息年龄范围时保留原位置，不继续向前推算。
MAX_AGE_S = 0.080

def feedback_position(sample, now, enabled):
    """sample 为一帧 [测量秒, global位置三轴, global速度三轴, ...]。"""
    pos = np.asarray(sample[1:4], dtype=float)
    dt = now - sample[0]
    if not enabled or not (0.0 < dt <= MAX_AGE_S + 1e-12):
        return pos, 0.0
    vel = np.asarray(sample[4:7], dtype=float)
    if not (np.isfinite(pos).all() and np.isfinite(vel).all() and math.isfinite(dt)):
        return pos, 0.0
    # 速度已经从飞控局部坐标旋转到 global。每次用最新原始样本重新计算，避免递推累计。
    dt = min(dt, MAX_AGE_S)
    return pos + vel * dt, dt

# 从 5 条连续的里程计估计全局速度的斜率。按实际采集时刻拟合，批量送达也能正常使用。
N_HISTORY = 5
MAX_ACC = 1.6  # 沿用本次质点仿真的加速度模长上限，单位 m/s²

def estimate_acceleration(history, now):
    if len(history) < N_HISTORY:
        return None
    frames = np.asarray(history[-N_HISTORY:], dtype=float)
    times = frames[:, 0]
    vel = frames[:, 4:7]
    if not np.all(np.isfinite(frames[:, :8])) or np.any(frames[:, 7] > now + 1e-7):
        return None
    gaps = np.diff(times)
    # 79 Hz 下 5 个点通常跨约 50 ms，时间倒退、过密或大间隔时放弃本次加速度。
    if np.any(gaps < .003) or gaps.max() > .030 or not .03 <= times[-1] - times[0] <= .080:
        return None
    x = times - times.mean()
    accel = (x @ (vel - vel.mean(axis=0))) / (x @ x)
    mag = np.linalg.norm(accel)
    if not np.isfinite(mag):
        return None
    return accel * min(1., MAX_ACC / max(mag, 1e-12))

def feedback_state(history, now, method):
    """返回用于跟随的全局位置、速度和诊断值；保留原消息，预测值不写回历史。"""
    latest = history[-1]
    if method not in ('off','cv','ca'):
        raise ValueError(method)
    pos, dt = feedback_position(latest, now, method != 'off')
    vel = np.array(latest[4:7], dtype=float)
    if method == 'ca' and dt > 0:
        acc = estimate_acceleration(history, now)
        if acc is not None:
            # 只在一次观测到控制时刻的短时间内近似匀加速。反馈速度也必须对齐当前时刻。
            return pos + .5 * acc * dt**2, vel + acc * dt, dt, acc, True
    return pos, vel, dt, np.zeros(3), False
