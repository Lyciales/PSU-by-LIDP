#!/usr/bin/env python3
import argparse
import sys
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from scipy.optimize import curve_fit
from scipy.ndimage import median_filter, uniform_filter1d

# Ép xuất UTF-8 cho terminal Windows / VS Code Code Runner
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")


def load_log_blocks(filepath, jump_threshold_s=1.0):
    """
    Đọc file CSV không header: [time_u32, disable_flag, current].
    Tự động tách thành các phiên đo (blocks) nếu timestamp nhảy ngược > jump_threshold_s.
    """
    df = pd.read_csv(filepath, header=None, names=['time_u32', 'disable', 'current'])
    split_indices = df.index[df['time_u32'].diff() > jump_threshold_s].tolist()
    bounds = [0] + split_indices + [len(df)]

    blocks = []
    for i in range(len(bounds) - 1):
        blk = df.iloc[bounds[i]:bounds[i + 1]].copy().reset_index(drop=True)
        blk['t'] = blk['time_u32'].iloc[0] - blk['time_u32']
        blk['dt_ms'] = blk['t'].diff() * 1000.0
        blocks.append(blk)
    return blocks


def find_crossing(t_arr, y_arr, level, rising=True):
    """Nội suy tuyến tính tìm thời điểm tín hiệu cắt mức `level`."""
    for i in range(len(y_arr) - 1):
        if rising and y_arr[i] <= level <= y_arr[i + 1]:
            if y_arr[i + 1] == y_arr[i]:
                return t_arr[i]
            return t_arr[i] + (level - y_arr[i]) / (y_arr[i + 1] - y_arr[i]) * (t_arr[i + 1] - t_arr[i])
        if not rising and y_arr[i] >= level >= y_arr[i + 1]:
            if y_arr[i + 1] == y_arr[i]:
                return t_arr[i]
            return t_arr[i] + (level - y_arr[i]) / (y_arr[i + 1] - y_arr[i]) * (t_arr[i + 1] - t_arr[i])
    return np.nan


def filter_step_for_settling(t_ms, y, t90):
    """Lọc nhiễu đo cho settling time: median 3 điểm (giữ cạnh step) + trung bình trượt 3 điểm sau t90."""
    y_ts = median_filter(y, size=3, mode='mirror') if len(y) >= 3 else y.copy()
    if not np.isnan(t90):
        post90_idx = np.where(t_ms >= t90)[0]
        if len(post90_idx) >= 3:
            y_ts[post90_idx] = uniform_filter1d(y_ts[post90_idx], size=3, mode='nearest')
    return y_ts


def detect_and_analyze_steps(df, min_jump=0.8, pre_ms=40, post_ms=180):
    """Phát hiện các bước nhảy dòng vòng kín đơn lẻ (Closed-Loop UP / DOWN)."""
    dy = df['current'].diff().abs()
    jump_idx = df.index[dy > min_jump].tolist()

    events = []
    for idx in jump_idx:
        if not events or (df.loc[idx, 't'] - df.loc[events[-1], 't']) > 0.15:
            events.append(idx)

    results = []
    step_windows = []

    for idx in events:
        t0_ev = df.loc[idx, 't']
        sub = df[(df['t'] >= t0_ev - pre_ms / 1000.0) &
                 (df['t'] <= t0_ev + post_ms / 1000.0)].copy().reset_index(drop=True)
        if len(sub) < 8:
            continue

        t_ms = (sub['t'].values - sub['t'].values[0]) * 1000.0
        y = sub['current'].values
        dis = sub['disable'].values

        pre_mask = sub['t'].values < t0_ev
        post_mask = sub['t'].values >= (t0_ev + 0.08)
        if np.sum(pre_mask) < 2 or np.sum(post_mask) < 3:
            continue

        # Bỏ qua cạnh tắt tự do (disable 0 -> 1) và các đoạn sóng tuần hoàn
        if (dis[pre_mask][-1] == 0) and (np.median(dis[post_mask]) == 1):
            continue
        if np.std(y[post_mask]) > 0.25 or np.std(y[pre_mask]) > 0.25:
            continue

        y0 = np.median(y[pre_mask])
        yf = np.median(y[post_mask])
        step_amp = yf - y0
        if abs(step_amp) < min_jump:
            continue

        rising = step_amp > 0
        t10 = find_crossing(t_ms, y, y0 + 0.10 * step_amp, rising)
        t90 = find_crossing(t_ms, y, y0 + 0.90 * step_amp, rising)
        tr_ms = t90 - t10

        valid_dt = np.diff(t_ms) > 0
        dydt = np.diff(y)[valid_dt] / (np.diff(t_ms)[valid_dt] / 1000.0)
        max_slew = np.max(dydt) if rising else np.min(dydt)

        peak = np.max(y) if rising else np.min(y)
        os_pct = max(0.0, (peak - yf) / step_amp * 100.0) if rising else max(0.0, (yf - peak) / abs(step_amp) * 100.0)

        t_step_start = t_ms[pre_mask][-1]
        band = max(0.05, 0.02 * abs(step_amp))
        y_ts = filter_step_for_settling(t_ms, y, t90)
        out_idx = np.where((t_ms >= t_step_start) & (np.abs(y_ts - yf) > band))[0]
        ts_ms = (t_ms[out_idx[-1] + 1] - t_step_start) if (len(out_idx) > 0 and out_idx[-1] + 1 < len(t_ms)) else np.nan
        bw_hz = 0.35 / (tr_ms / 1000.0) if (tr_ms and tr_ms > 0) else np.nan

        step_type = 'Closed-Loop UP' if rising else 'Closed-Loop DOWN'
        results.append({
            't_event_s': round(t0_ev, 3),
            'type': step_type,
            'y0_A': round(y0, 2),
            'yf_A': round(yf, 2),
            'delta_A': round(step_amp, 2),
            'tr_ms': round(tr_ms, 2),
            'max_dIdt_As': round(max_slew, 1),
            'overshoot_pct': round(os_pct, 2),
            'ts_2pct_ms': round(ts_ms, 1) if not np.isnan(ts_ms) else np.nan,
            'BW_est_Hz': round(bw_hz, 1) if not np.isnan(bw_hz) else np.nan
        })
        step_windows.append((step_type, t_ms - t_step_start, y, y0, yf, tr_ms))

    return pd.DataFrame(results), step_windows


def analyze_freewheel_decay(df, min_start_current=0.8, window_ms=220):
    """Bắt chính xác cạnh lên của cờ `disable` (0 -> 1) để khớp hàm mũ L/R."""
    dis_edges = df.index[df['disable'].diff() == 1].tolist()
    decay_results = []
    best_fit = None

    def exp_model(t, A, tau, C):
        return A * np.exp(-t / tau) + C

    for idx in dis_edges:
        t_dis = df.loc[idx, 't']
        sub = df[(df.index >= idx) & (df['t'] <= t_dis + window_ms / 1000.0)].copy()

        reenable = sub.index[sub['disable'] == 0]
        if len(reenable) > 0:
            sub = sub.loc[:reenable[0] - 1]
        if len(sub) < 6:
            continue

        t_ms = (sub['t'].values - sub['t'].values[0]) * 1000.0
        y = sub['current'].values
        y_abs = np.abs(y)

        if y_abs[0] < min_start_current or y_abs[-1] > 0.35 * y_abs[0]:
            continue

        try:
            popt, _ = curve_fit(
                exp_model, t_ms, y_abs,
                p0=[y_abs[0], 40.0, 0.0],
                bounds=([0.0, 1.0, -0.5], [30.0, 500.0, 0.5]),
                maxfev=5000
            )
            A, tau_ms, C = popt
            y_pred = exp_model(t_ms, *popt)
            ss_res = np.sum((y_abs - y_pred) ** 2)
            ss_tot = np.sum((y_abs - np.mean(y_abs)) ** 2)
            r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 0.0
            if r2 < 0.90:
                continue

            fp_hz = 1000.0 / (2 * np.pi * tau_ms)
            t90 = find_crossing(t_ms, y_abs, 0.9 * y_abs[0], rising=False)
            t10 = find_crossing(t_ms, y_abs, 0.1 * y_abs[0], rising=False)
            t_fall_ms = (t10 - t90) if (not np.isnan(t10) and not np.isnan(t90)) else 2.197 * tau_ms

            decay_results.append({
                't_disable_s': round(t_dis, 3),
                'I_start_A': round(y[0], 2),
                'tau_ms': round(tau_ms, 2),
                't_fall_90_10_ms': round(t_fall_ms, 1),
                'f_p_Hz': round(fp_hz, 2),
                'R2': round(r2, 4)
            })

            if best_fit is None or (y_abs[0] > best_fit['I0'] and r2 > 0.95):
                best_fit = {
                    'I0': y_abs[0], 'tau_ms': tau_ms, 'fp_hz': fp_hz,
                    't_ms': t_ms, 'y_abs': y_abs, 'popt': popt, 'r2': r2
                }
        except Exception:
            continue

    return pd.DataFrame(decay_results), best_fit


def classify_and_analyze_periodic(df, win_sec=0.8, min_std=0.35, min_dur_sec=0.8):
    """
    Tự động phát hiện sóng tuần hoàn khi `disable == 0`, phân loại SQUARE vs SINE,
    và tính đầy đủ thông số rising/falling time, duty cycle, overshoot/undershoot.
    """
    t_all = df['t'].values
    y_all = df['current'].values
    dis_all = df['disable'].values
    dt_med = df['dt_ms'].median() / 1000.0
    if dt_med <= 0:
        return pd.DataFrame(), pd.DataFrame(), []

    step_pts = max(10, int(round(win_sec / dt_med)))
    n = len(df)
    win_info = []

    for start in range(0, n - step_pts + 1, step_pts // 2):
        end = start + step_pts
        if np.any(dis_all[start:end] == 1):
            continue
        yw = y_all[start:end]
        tw = t_all[start:end]
        if np.std(yw) < min_std:
            continue

        if int(np.sum(np.diff(np.signbit(yw - np.mean(yw))))) < 4:
            continue

        t_uni = np.arange(tw[0], tw[-1], dt_med)
        if len(t_uni) < 12:
            continue
        y_uni = np.interp(t_uni, tw, yw)
        freqs = np.fft.rfftfreq(len(y_uni), d=dt_med)
        mag = np.abs(np.fft.rfft(y_uni - np.mean(y_uni)))
        if len(mag) < 3:
            continue
        f_dom = freqs[np.argmax(mag[1:]) + 1]
        if f_dom < 0.5:
            continue
        win_info.append((start, end, f_dom))

    # Gom các cửa sổ kề nhau cùng tần số (sai lệch < 20%)
    segments = []
    for s, e, f in win_info:
        if not segments:
            segments.append([s, e, [f]])
        else:
            prev_s, prev_e, prev_fs = segments[-1]
            f_ref = np.median(prev_fs)
            if s <= prev_e and abs(f - f_ref) / max(f_ref, 1e-6) < 0.20:
                segments[-1][1] = max(prev_e, e)
                segments[-1][2].append(f)
            else:
                segments.append([s, e, [f]])

    square_rows = []
    sine_rows = []
    periodic_plots = []

    for s, e, _ in segments:
        pad = max(2, int(0.05 * (e - s)))
        if e - s - 2 * pad < 15:
            continue
        sub = df.iloc[s + pad:e - pad].copy()
        t = sub['t'].values
        y = sub['current'].values
        if (t[-1] - t[0]) < min_dur_sec:
            continue
        if int(np.sum(np.diff(np.signbit(y - np.mean(y))))) < 6:
            continue

        dt_seg = np.median(np.diff(t))
        fs = 1.0 / dt_seg

        # FFT xác định tần số cơ bản
        t_uni = np.arange(t[0], t[-1], dt_seg)
        y_uni = np.interp(t_uni, t, y)
        freqs = np.fft.rfftfreq(len(y_uni), d=dt_seg)
        mag = np.abs(np.fft.rfft(y_uni - np.mean(y_uni)))
        f_meas = freqs[np.argmax(mag[1:]) + 1]
        pts_per_cyc = fs / f_meas

        # Ước lượng mức cao/thấp cho sóng vuông
        y_mid = 0.5 * (np.percentile(y, 98) + np.percentile(y, 2))
        y_high_vals = y[y > y_mid]
        y_low_vals = y[y <= y_mid]
        if len(y_high_vals) < 3 or len(y_low_vals) < 3:
            continue

        I_high = np.median(y_high_vals)
        I_low = np.median(y_low_vals)
        I_pp_sq = I_high - I_low

        # Phân loại SQUARE vs SINE bằng Crest Factor & độ phẳng đỉnh/đáy
        y_ac = y - np.mean(y)
        rms = np.sqrt(np.mean(y_ac ** 2))
        peak_ac = np.percentile(np.abs(y_ac), 98)
        crest_factor = peak_ac / rms if rms > 0 else 1.414
        near_rails = np.mean((np.abs(y - I_high) < 0.15 * I_pp_sq) |
                             (np.abs(y - I_low) < 0.15 * I_pp_sq))
        is_square = (crest_factor < 1.24) or (near_rails > 0.65)

        y_low_ref = I_low if is_square else np.percentile(y, 1)
        y_high_ref = I_high if is_square else np.percentile(y, 99)
        I_pp = y_high_ref - y_low_ref

        lvl10 = y_low_ref + 0.10 * I_pp
        lvl90 = y_low_ref + 0.90 * I_pp
        tr_list, tf_list = [], []
        t10_up, t90_dn = None, None
        max_T_ms = 1000.0 / f_meas

        for i in range(len(y) - 1):
            # Cạnh lên 10% -> 90%
            if y[i] <= lvl10 < y[i + 1]:
                t10_up = t[i] + (lvl10 - y[i]) / (y[i + 1] - y[i]) * (t[i + 1] - t[i])
            if t10_up is not None and y[i] <= lvl90 < y[i + 1]:
                t90_up = t[i] + (lvl90 - y[i]) / (y[i + 1] - y[i]) * (t[i + 1] - t[i])
                tr_ms = (t90_up - t10_up) * 1000.0
                if 0 < tr_ms < max_T_ms:
                    tr_list.append(tr_ms)
                t10_up = None
            elif y[i] > lvl10 >= y[i + 1]:
                t10_up = None

            # Cạnh xuống 90% -> 10%
            if y[i] >= lvl90 > y[i + 1]:
                t90_dn = t[i] + (lvl90 - y[i]) / (y[i + 1] - y[i]) * (t[i + 1] - t[i])
            if t90_dn is not None and y[i] >= lvl10 > y[i + 1]:
                t10_dn = t[i] + (lvl10 - y[i]) / (y[i + 1] - y[i]) * (t[i + 1] - t[i])
                tf_ms = (t10_dn - t90_dn) * 1000.0
                if 0 < tf_ms < max_T_ms:
                    tf_list.append(tf_ms)
                t90_dn = None
            elif y[i] < lvl90 <= y[i + 1]:
                t90_dn = None

        tr_meas = np.median(tr_list) if tr_list else np.nan
        tf_meas = np.median(tf_list) if tf_list else np.nan

        valid_dt = np.diff(t) > 0
        dydt = np.diff(y)[valid_dt] / np.diff(t)[valid_dt]
        pos_slew = dydt[dydt > 0]
        max_up_slew = np.percentile(pos_slew, 98) if len(pos_slew) > 0 else np.nan

        if is_square:
            duty_pct = np.mean(y > y_mid) * 100.0
            os_pct = max(0.0, (np.percentile(y, 99.5) - I_high) / I_pp * 100.0)
            us_pct = max(0.0, (I_low - np.percentile(y, 0.5)) / I_pp * 100.0)

            ts_meas = np.nan
            if pts_per_cyc >= 6:
                band = max(0.05, 0.02 * I_pp)
                cross = np.where((y[:-1] <= y_mid) != (y[1:] <= y_mid))[0]
                ts_list = []
                n_total = 0
                for k in range(len(cross) - 1):
                    c0, c1 = cross[k], cross[k + 1]
                    rising = y[c0 + 1] > y_mid
                    y_target = I_high if rising else I_low

                    s_i = c0
                    while s_i > 0 and ((rising and y[s_i] > lvl10) or (not rising and y[s_i] < lvl90)):
                        if c0 - s_i >= 3:
                            break
                        s_i -= 1

                    e_i = c1
                    while e_i > c0 + 1 and ((rising and y[e_i] < lvl90) or (not rising and y[e_i] > lvl10)):
                        if c1 - e_i >= 3:
                            break
                        e_i -= 1

                    n_total += 1
                    if e_i - s_i < 3:
                        continue

                    t_seg = (t[s_i:e_i + 1] - t[s_i]) * 1000.0
                    y_seg = y[s_i:e_i + 1]
                    t90_seg = find_crossing(t_seg, y_seg, lvl90 if rising else lvl10, rising)
                    y_ts = filter_step_for_settling(t_seg, y_seg, t90_seg)
                    out = np.where(np.abs(y_ts - y_target) > band)[0]
                    if len(out) > 0 and out[-1] + 1 < len(y_seg):
                        ts_val = t_seg[out[-1] + 1]
                        if 0 < ts_val < 500.0 / f_meas:
                            ts_list.append(ts_val)

                if n_total > 0 and (len(ts_list) / n_total) >= 0.5 and ts_list:
                    ts_meas = np.median(ts_list)

            square_rows.append({
                't_start_s': round(t[0], 2),
                't_end_s': round(t[-1], 2),
                'f_meas_Hz': round(f_meas, 2),
                'I_low_A': round(I_low, 2),
                'I_high_A': round(I_high, 2),
                'I_pp_A': round(I_pp, 2),
                'Duty_pct': round(duty_pct, 1),
                'tr_ms': round(tr_meas, 2) if not np.isnan(tr_meas) else np.nan,
                'tf_ms': round(tf_meas, 2) if not np.isnan(tf_meas) else np.nan,
                'ts_2pct_ms': round(ts_meas, 1) if not np.isnan(ts_meas) else np.nan,
                'OS_pct': round(os_pct, 1),
                'US_pct': round(us_pct, 1),
                'max_dIdt_up': round(max_up_slew, 1),
                'pts_per_cyc': round(pts_per_cyc, 1)
            })
            periodic_plots.append({
                'wave': 'SQUARE', 't': t - t[0], 'y': y, 'f_meas': f_meas,
                'I_pp': I_pp, 'tr_ms': tr_meas, 'tf_ms': tf_meas, 'ts_2pct_ms': ts_meas
            })
        else:
            tr_ideal = (2.0 * np.arcsin(0.8) / (2.0 * np.pi * f_meas)) * 1000.0
            ideal_slew = 2.0 * np.pi * f_meas * (I_pp / 2.0)
            sine_rows.append({
                't_start_s': round(t[0], 2),
                't_end_s': round(t[-1], 2),
                'f_meas_Hz': round(f_meas, 2),
                'I_pp_A': round(I_pp, 2),
                'tr_meas_ms': round(tr_meas, 2) if not np.isnan(tr_meas) else np.nan,
                'tr_ideal_ms': round(tr_ideal, 2),
                'max_dIdt_As': round(max_up_slew, 1),
                'ideal_dIdt_As': round(ideal_slew, 1),
                'pts_per_cyc': round(pts_per_cyc, 1)
            })
            periodic_plots.append({
                'wave': 'SINE', 't': t - t[0], 'y': y, 'f_meas': f_meas,
                'I_pp': I_pp, 'tr_ms': tr_meas, 'tr_ideal': tr_ideal
            })

    return pd.DataFrame(square_rows), pd.DataFrame(sine_rows), periodic_plots


def evaluate_sine_capability(tr_ms, I_pp=5.0, freqs=(5, 10, 20, 100)):
    """Dự đoán khả năng bám sóng sin I_pp dựa trên rising time vòng kín đo được."""
    I_peak = I_pp / 2.0
    fc = 0.35 / (tr_ms / 1000.0)
    rows = []
    for f in freqs:
        req_slew = 2 * np.pi * f * I_peak
        gain = 1.0 / np.sqrt(1 + (f / fc) ** 2)
        lag_deg = -np.degrees(np.arctan(f / fc))
        tr_req_5pct = (0.35 / (3.04 * f)) * 1000.0
        rows.append({
            'Freq_Hz': f,
            'Req_dIdt_As': round(req_slew, 1),
            'Est_Gain_pct': round(gain * 100, 1),
            'Est_Lag_deg': round(lag_deg, 1),
            'Req_tr_5pct_ms': round(tr_req_5pct, 2)
        })
    return pd.DataFrame(rows)


def analyze_pid_gains(Kp=0.205, Ki=13.0, Kd=0.0, K_ff=0.020833):
    fz = Ki / (2 * np.pi * Kp) if Kp > 0 else np.nan
    vbus_est = 1.0 / K_ff if K_ff > 0 else np.nan
    print("=== THÔNG SỐ BỘ ĐIỀU KHIỂN ===")
    print(f"Kp={Kp}, Ki={Ki}, Kd={Kd}, K_ff={K_ff} (tương ứng V_bus ≈ {vbus_est:.1f} V)")
    print(f"Tần số điểm không PI: f_z = Ki / (2*pi*Kp) = {fz:.2f} Hz\n")


def plot_summary(blk, step_windows, best_fw=None, periodic_plots=None, title="PID Analysis"):
    """Vẽ 4 biểu đồ: Tổng quan, Step vòng kín, Freewheel L/R, và Phóng to sóng vuông/sin."""
    fig, axes = plt.subplots(2, 2, figsize=(15, 9))

    # 1. Tổng quan
    ax = axes[0, 0]
    ax.plot(blk['t'], blk['current'], lw=0.9, label='Current (A)')
    ax.plot(blk['t'], blk['disable'] * 5, lw=0.8, alpha=0.5, label='Disable flag (x5)')
    ax.set_title(f"{title} - Overview (dt≈{blk['dt_ms'].median():.1f} ms)")
    ax.set_xlabel('Time (s)')
    ax.set_ylabel('Current (A)')
    ax.grid(True)
    ax.legend(fontsize=8)

    # 2. Step vòng kín
    ax = axes[0, 1]
    has_up = False
    for stype, t_rel, y, y0, yf, tr_ms in step_windows:
        if stype == 'Closed-Loop UP':
            has_up = True
            ax.plot(t_rel, y, '-o', markersize=3, lw=1.2,
                    label=f"{y0:.1f}->{yf:.1f}A (tr={tr_ms:.1f}ms)")
    ax.set_title('Closed-Loop Rising Steps')
    ax.set_xlabel('Time from step (ms)')
    ax.set_ylabel('Current (A)')
    ax.set_xlim(-20, 100)
    ax.grid(True)
    if has_up:
        ax.legend(fontsize=7)
    else:
        ax.text(0.5, 0.5, 'No Closed-Loop UP step', transform=ax.transAxes, ha='center')

    # 3. Freewheel Decay (L/R)
    ax = axes[1, 0]
    if best_fw is not None:
        t_ms = best_fw['t_ms']
        t_smooth = np.linspace(0, t_ms[-1], 200)
        popt = best_fw['popt']
        y_smooth = popt[0] * np.exp(-t_smooth / popt[1]) + popt[2]
        ax.plot(t_ms, best_fw['y_abs'], 'o', markersize=4, label='|Measured| (disable=1)')
        ax.plot(t_smooth, y_smooth, 'r-', lw=1.8,
                label=f"Fit: tau={best_fw['tau_ms']:.1f}ms (fp={best_fw['fp_hz']:.2f}Hz, R²={best_fw['r2']:.3f})")
        ax.set_title('Freewheeling Decay (L/R)')
        ax.set_xlabel('Time from disable (ms)')
        ax.set_ylabel('|Current| (A)')
        ax.grid(True)
        ax.legend(fontsize=8)
    else:
        ax.text(0.5, 0.5, 'No valid Freewheel OFF decay', transform=ax.transAxes, ha='center')
        ax.axis('off')

    # 4. Phóng to sóng vuông hoặc sóng sin (ưu tiên đoạn có nhiều mẫu/chu kỳ nhất)
    ax = axes[1, 1]
    if periodic_plots:
        sp = max(periodic_plots, key=lambda x: len(x['t']))
        m = sp['t'] <= min(0.8, 4.0 / max(sp['f_meas'], 1.0))
        ax.plot(sp['t'][m] * 1000.0, sp['y'][m], '-o', markersize=3.5, lw=1.2)
        if sp['wave'] == 'SQUARE':
            ts_str = f" | ts={sp['ts_2pct_ms']:.1f} ms" if not np.isnan(sp.get('ts_2pct_ms', np.nan)) else ""
            ax.set_title(
                f"[SQUARE] f={sp['f_meas']:.2f} Hz, Ipp={sp['I_pp']:.2f} A\n"
                f"tr={sp['tr_ms']:.1f} ms | tf={sp['tf_ms']:.1f} ms{ts_str}"
            )
        else:
            ax.set_title(
                f"[SINE] f={sp['f_meas']:.2f} Hz, Ipp={sp['I_pp']:.2f} A\n"
                f"tr_meas={sp['tr_ms']:.1f} ms vs tr_ideal={sp['tr_ideal']:.1f} ms"
            )
        ax.set_xlabel('Time (ms)')
        ax.set_ylabel('Current (A)')
        ax.grid(True)
    else:
        ax.text(0.5, 0.5, 'No Periodic Wave detected', transform=ax.transAxes, ha='center')
        ax.axis('off')

    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    DEFAULT_CSV_FILE = "data2.csv"          # Thay bằng file log của bạn
    DEFAULT_KP = 0.205
    DEFAULT_KI = 13.0
    DEFAULT_KD = 0.0
    DEFAULT_KFF = 0.020833

    parser = argparse.ArgumentParser(
        description="Phân tích log dòng điện và đáp ứng bộ điều khiển PID."
    )
    parser.add_argument(
        "--file", type=str, default=DEFAULT_CSV_FILE,
        help=f"Đường dẫn file CSV log (mặc định: {DEFAULT_CSV_FILE})"
    )
    parser.add_argument(
        "--kp", type=float, default=DEFAULT_KP,
        help=f"Hệ số Kp (mặc định: {DEFAULT_KP})"
    )
    parser.add_argument(
        "--ki", type=float, default=DEFAULT_KI,
        help=f"Hệ số Ki (mặc định: {DEFAULT_KI})"
    )
    parser.add_argument(
        "--kd", type=float, default=DEFAULT_KD,
        help=f"Hệ số Kd (mặc định: {DEFAULT_KD})"
    )
    parser.add_argument(
        "--kff", type=float, default=DEFAULT_KFF,
        help=f"Hệ số K_ff (mặc định: {DEFAULT_KFF})"
    )
    args = parser.parse_args()

    CSV_FILE = args.file
    I_PP_TARGET = 5.0               # Dòng sóng sin mục tiêu (App)
    TEST_FREQS = (5, 10, 20, 100)   # Các tần số cần đánh giá lý thuyết (Hz)

    analyze_pid_gains(Kp=args.kp, Ki=args.ki, Kd=args.kd, K_ff=args.kff)

    blocks = load_log_blocks(CSV_FILE)
    print(f"Tìm thấy {len(blocks)} phiên đo (blocks) trong '{CSV_FILE}'.\n")

    for i, blk in enumerate(blocks, 1):
        dt_med = blk['dt_ms'].median()
        fs_est = 1000.0 / dt_med if dt_med > 0 else np.nan
        print(f"================ BLOCK {i} (N={len(blk)}, dt_med={dt_med:.2f} ms, fs≈{fs_est:.1f} Hz) ================")

        df_steps, step_windows = detect_and_analyze_steps(blk)
        print("\n[1] BƯỚC NHẢY DÒNG VÒNG KÍN (CLOSED-LOOP STEPS):")
        print(df_steps.to_string(index=False) if not df_steps.empty else "  Không có bước nhảy DC rõ ràng.")

        df_fw, best_fw = analyze_freewheel_decay(blk)
        print("\n[2] CẠNH TẮT TỰ DO (FREEWHEELING DECAY - L/R):")
        print(df_fw.to_string(index=False) if not df_fw.empty else "  Không có cạnh tắt tự do hợp lệ.")

        df_sq, df_sn, periodic_plots = classify_and_analyze_periodic(blk)
        print("\n[3A] SÓNG XUNG VUÔNG (SQUARE WAVE - STM TỰ TẠO):")
        print(df_sq.to_string(index=False) if not df_sq.empty else "  Không phát hiện đoạn xung vuông.")

        print("\n[3B] SÓNG SIN (SINE WAVE):")
        print(df_sn.to_string(index=False) if not df_sn.empty else "  Không phát hiện đoạn sóng sin.")

        # Cảnh báo tốc độ lấy mẫu nếu pts_per_cyc < 6
        for name, df_w in [("xung vuông", df_sq), ("sóng sin", df_sn)]:
            if not df_w.empty and (df_w['pts_per_cyc'] < 6).any():
                print(f"  [!] Lưu ý: Có đoạn {name} chỉ đạt < 6 mẫu/chu kỳ (dt≈{dt_med:.1f} ms) -> tần số/tr có thể bị thiếu độ phân giải hoặc aliasing.")

        # Lấy tr tốt nhất từ bước nhảy DC hoặc từ xung vuông để dự đoán khả năng bám sin
        tr_candidates = []
        if not df_steps.empty:
            cl_up = df_steps[df_steps['type'] == 'Closed-Loop UP']
            if not cl_up.empty:
                tr_candidates.append(cl_up['tr_ms'].min())
        if not df_sq.empty and not df_sq['tr_ms'].dropna().empty:
            tr_candidates.append(df_sq['tr_ms'].min())

        if tr_candidates:
            tr_best = min(tr_candidates)
            print(f"\n[4] DỰ ĐOÁN BÁM SÓNG SIN {I_PP_TARGET} App (từ t_r tốt nhất = {tr_best:.2f} ms):")
            print(evaluate_sine_capability(tr_ms=tr_best, I_pp=I_PP_TARGET, freqs=TEST_FREQS).to_string(index=False))

        print()
        plot_summary(blk, step_windows, best_fw, periodic_plots, title=f"{CSV_FILE} - Block {i}")