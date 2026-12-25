"""3D RK4 quadratic-drag ballistic integrator and moving-armor hit judge in W_aim.

Constants match bevy_robomaster_simulator config.toml (Gravity = 9.81, Cd = 0.4714, d = 16.8 mm, m = 3.2 g -> k/m = 0.0200).
"""
import math

from geometry import (
    armor_plates_world,
    barrel_direction_world,
    v_add,
    v_dot,
    v_norm,
    v_scale,
    v_sub,
    v_unit,
    world_to_aim_point,
    world_to_aim_vec,
    wrap_rad,
    yaw_pitch_from_dir,
)

GRAVITY = 9.81
DRAG_K = 0.02
MAX_FLIGHT_TIME_S = 2.0
DEFAULT_DT_S = 0.001


def _accel(vx, vy, vz, drag_k):
    speed = math.sqrt(vx * vx + vy * vy + vz * vz)
    return (-drag_k * speed * vx, -drag_k * speed * vy, -GRAVITY - drag_k * speed * vz)


def rk4_step(state, dt, drag_k):
    px, py, pz, vx, vy, vz = state
    a1x, a1y, a1z = _accel(vx, vy, vz, drag_k)
    v2x, v2y, v2z = vx + 0.5 * dt * a1x, vy + 0.5 * dt * a1y, vz + 0.5 * dt * a1z
    a2x, a2y, a2z = _accel(v2x, v2y, v2z, drag_k)
    v3x, v3y, v3z = vx + 0.5 * dt * a2x, vy + 0.5 * dt * a2y, vz + 0.5 * dt * a2z
    a3x, a3y, a3z = _accel(v3x, v3y, v3z, drag_k)
    v4x, v4y, v4z = vx + dt * a3x, vy + dt * a3y, vz + dt * a3z
    a4x, a4y, a4z = _accel(v4x, v4y, v4z, drag_k)
    s6 = dt / 6.0
    return (
        px + s6 * (vx + 2.0 * v2x + 2.0 * v3x + v4x),
        py + s6 * (vy + 2.0 * v2y + 2.0 * v3y + v4y),
        pz + s6 * (vz + 2.0 * v2z + 2.0 * v3z + v4z),
        vx + s6 * (a1x + 2.0 * a2x + 2.0 * a3x + a4x),
        vy + s6 * (a1y + 2.0 * a2y + 2.0 * a3y + a4y),
        vz + s6 * (a1z + 2.0 * a2z + 2.0 * a3z + a4z),
    )


def solve_ideal_elevation(speed, horiz_dist, target_z, drag_k=DRAG_K, dt=0.002):
    """Find low-trajectory launch elevation (rad) in [-30, 45] deg for diagnostic L3 errors."""
    if speed <= 0.0 or horiz_dist <= 1e-3:
        return None

    def height_at(elev):
        state = (0.0, 0.0, 0.0, speed * math.cos(elev), 0.0, speed * math.sin(elev))
        t = 0.0
        while t < MAX_FLIGHT_TIME_S:
            nxt = rk4_step(state, dt, drag_k)
            if nxt[3] <= 0.0:
                return None
            if nxt[0] >= horiz_dist:
                frac = (horiz_dist - state[0]) / max(1e-9, nxt[0] - state[0])
                return state[2] + frac * (nxt[2] - state[2]), t + frac * dt
            state = nxt
            t += dt
        return None

    lo, hi = math.radians(-30.0), math.radians(45.0)
    r_lo = height_at(lo)
    r_hi = height_at(hi)
    if r_lo is None or r_hi is None:
        return None
    f_lo = r_lo[0] - target_z
    f_hi = r_hi[0] - target_z
    if f_lo * f_hi > 0.0:
        return None
    mid = 0.5 * (lo + hi)
    mid_t = 0.0
    for _ in range(28):
        mid = 0.5 * (lo + hi)
        res = height_at(mid)
        if res is None:
            return None
        f_mid = res[0] - target_z
        mid_t = res[1]
        if abs(f_mid) < 1e-5:
            break
        if f_lo * f_mid <= 0.0:
            hi = mid
        else:
            lo = mid
            f_lo = f_mid
    return mid, mid_t


def _plate_vel_world(sample, plate):
    r_rel = v_sub(plate["center"], sample.veh_pos)
    v_rot = (-sample.omega_z * r_rel[1], sample.omega_z * r_rel[0], 0.0)
    return v_add(sample.vel, v_rot)


def _facing_plate_miss(pos_w, vel_w, sample, meta, cam_pos):
    best = None
    for plate in armor_plates_world(sample, meta):
        to_cam = v_sub(cam_pos, plate["center"])
        if v_dot(plate["normal"], to_cam) <= 0.0:
            continue
        rel = v_sub(pos_w, plate["center"])
        dist = v_norm(rel)
        if best is None or dist < best["dist"]:
            u = v_dot(rel, plate["u_axis"])
            v = v_dot(rel, plate["v_axis"])
            d_n = v_dot(rel, plate["normal"])
            best = {
                "plate": plate["name"],
                "dist": dist,
                "u": u,
                "v": v,
                "d_n": d_n,
                "plate_center": plate["center"],
                "vel_w": vel_w,
            }
    return best


def judge_shot(
    trace,
    meta,
    fire_time_us,
    bullet_speed,
    drag_k=DRAG_K,
    dt=DEFAULT_DT_S,
    muzzle_pos=None,
    muzzle_dir=None,
):
    """Simulate one projectile from muzzle pose at fire_time_us against moving armor plates."""
    half_w = meta.strike_half_width_m
    half_h = meta.strike_half_height_m
    core_hw = meta.core_half_width_m
    core_hh = meta.core_half_height_m
    min_vn = meta.min_impact_normal_speed_mps
    launch = trace.at(fire_time_us)
    dir_w = (
        v_unit(tuple(muzzle_dir))
        if muzzle_dir is not None
        else barrel_direction_world(launch, is_flu=meta.is_flu)
    )
    p0 = tuple(muzzle_pos) if muzzle_pos is not None else launch.cam_pos
    v0 = v_scale(dir_w, bullet_speed)
    state = (p0[0], p0[1], p0[2], v0[0], v0[1], v0[2])

    prev_signed = {}
    t_s = 0.0
    prev_state = state
    closest_miss = None
    truncated = False

    while t_s < MAX_FLIGHT_TIME_S:
        cur_us = fire_time_us + int(round(t_s * 1e6))
        if cur_us > trace.max_us:
            truncated = True
            break
        sample = trace.at(cur_us)
        pos = state[:3]
        vel = state[3:]
        plates = armor_plates_world(sample, meta)

        best_contact = None
        for plate in plates:
            p_vel = _plate_vel_world(sample, plate)
            v_rel = v_sub(vel, p_vel)
            signed = v_dot(v_sub(pos, plate["center"]), plate["normal"])
            prev_s = prev_signed.get(plate["name"])
            if prev_s is not None and prev_s >= 0.0 and signed <= 0.0 and v_dot(v_rel, plate["normal"]) < 0.0:
                denom = prev_s - signed
                frac = prev_s / denom if denom > 1e-12 else 0.0
                hit_t_s = max(0.0, t_s - dt + frac * dt)
                hit_us = fire_time_us + int(round(hit_t_s * 1e6))
                hit_pos = tuple(prev_state[i] + frac * (pos[i] - prev_state[i]) for i in range(3))
                hit_vel = tuple(prev_state[3 + i] + frac * (vel[i] - prev_state[3 + i]) for i in range(3))
                hit_sample = trace.at(hit_us)
                hit_plate = next(p for p in armor_plates_world(hit_sample, meta) if p["name"] == plate["name"])
                rel = v_sub(hit_pos, hit_plate["center"])
                u = v_dot(rel, hit_plate["u_axis"])
                v = v_dot(rel, hit_plate["v_axis"])
                if abs(u) <= half_w and abs(v) <= half_h:
                    if best_contact is None or hit_t_s < best_contact["tof_s"]:
                        hit_plate_vel = _plate_vel_world(hit_sample, hit_plate)
                        v_n = -v_dot(v_sub(hit_vel, hit_plate_vel), hit_plate["normal"])
                        vn_ok = v_n > min_vn
                        best_contact = {
                            "hit": vn_ok,
                            "core_hit": vn_ok and abs(u) <= core_hw and abs(v) <= core_hh,
                            "reject_reason": None if vn_ok else "low_vn",
                            "impact_normal_speed_mps": v_n,
                            "panel_x_m": u + half_w,
                            "panel_y_m": v + half_h,
                            "truncated": False,
                            "plate": plate["name"],
                            "tof_s": hit_t_s,
                            "impact_us": hit_us,
                            "u_m": u,
                            "v_m": v,
                            "miss_dist_m": math.hypot(u, v),
                            "miss_lat_m": u,
                            "miss_vert_m": v,
                            "target_center_w": hit_plate["center"],
                        }
            prev_signed[plate["name"]] = signed

        if best_contact is not None:
            _attach_launch_error(best_contact, launch, dir_w, bullet_speed, drag_k, is_flu=meta.is_flu)
            return best_contact

        miss = _facing_plate_miss(pos, vel, sample, meta, launch.cam_pos)
        if miss is not None and (closest_miss is None or abs(miss["d_n"]) < abs(closest_miss["d_n"])):
            if miss["dist"] < 1.5:
                closest_miss = dict(miss)
                closest_miss["tof_s"] = t_s

        dist_from_cam = v_norm(v_sub(pos, launch.cam_pos))
        veh_dist = v_norm(v_sub(sample.veh_pos, launch.cam_pos))
        if dist_from_cam > veh_dist + 1.0:
            break

        prev_state = state
        state = rk4_step(state, dt, drag_k)
        t_s += dt

    if closest_miss is None:
        sample_end = trace.at(min(trace.max_us, fire_time_us))
        closest_miss = _facing_plate_miss(state[:3], state[3:], sample_end, meta, launch.cam_pos) or {
            "plate": "none",
            "dist": float("nan"),
            "u": float("nan"),
            "v": float("nan"),
            "tof_s": t_s,
            "plate_center": sample_end.veh_pos,
        }

    result = {
        "hit": False,
        "core_hit": False,
        "reject_reason": "miss",
        "impact_normal_speed_mps": None,
        "panel_x_m": None,
        "panel_y_m": None,
        "truncated": truncated,
        "plate": closest_miss["plate"],
        "tof_s": closest_miss.get("tof_s", t_s),
        "impact_us": fire_time_us + int(round(closest_miss.get("tof_s", t_s) * 1e6)),
        "u_m": closest_miss["u"],
        "v_m": closest_miss["v"],
        "miss_dist_m": math.hypot(closest_miss["u"], closest_miss["v"]),
        "miss_lat_m": closest_miss["u"],
        "miss_vert_m": closest_miss["v"],
        "target_center_w": closest_miss["plate_center"],
    }
    _attach_launch_error(result, launch, dir_w, bullet_speed, drag_k, is_flu=meta.is_flu)
    return result


def _attach_launch_error(result, launch, dir_w, bullet_speed, drag_k, is_flu=True):
    dir_aim = world_to_aim_vec(dir_w)
    act_yaw, act_elev = yaw_pitch_from_dir(dir_aim, is_flu=is_flu)
    tgt_aim = world_to_aim_point(result["target_center_w"], launch.cam_pos)
    horiz = math.hypot(tgt_aim[0], tgt_aim[1])
    ideal = solve_ideal_elevation(bullet_speed, horiz, tgt_aim[2], drag_k=drag_k)
    if ideal is None:
        result["muzzle_yaw_err_deg"] = None
        result["muzzle_pitch_err_deg"] = None
        return
    ideal_yaw = math.atan2(tgt_aim[1], tgt_aim[0]) if is_flu else math.atan2(-tgt_aim[0], tgt_aim[1])
    ideal_elev = ideal[0]
    result["muzzle_yaw_err_deg"] = math.degrees(wrap_rad(act_yaw - ideal_yaw))
    result["muzzle_pitch_err_deg"] = math.degrees(act_elev - ideal_elev)
