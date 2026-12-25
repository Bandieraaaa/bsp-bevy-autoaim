"""Canonical ROS FLU geometry, frame interpolation, and armor projection for Bevy exam runs.

Canonical frame (right-handed, Z-up): +X forward, +Y left, +Z up (matches talos-ipc shared memory).
Also supports legacy W_aim_right_forward_up (+X right, +Y forward, +Z up) metadata.
Pure Python standard library only.
"""
from bisect import bisect_right
import json
import math
from pathlib import Path


def v_add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def v_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def v_scale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def v_dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def v_cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def v_norm(a):
    return math.sqrt(v_dot(a, a))


def v_unit(a):
    n = v_norm(a)
    if n <= 1e-12:
        return (0.0, 0.0, 0.0)
    return (a[0] / n, a[1] / n, a[2] / n)


def m_mul_v(m, v):
    return (
        m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
        m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
        m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
    )


def m_t_mul_v(m, v):
    return (
        m[0] * v[0] + m[3] * v[1] + m[6] * v[2],
        m[1] * v[0] + m[4] * v[1] + m[7] * v[2],
        m[2] * v[0] + m[5] * v[1] + m[8] * v[2],
    )


def m_mul(a, b):
    return (
        a[0] * b[0] + a[1] * b[3] + a[2] * b[6],
        a[0] * b[1] + a[1] * b[4] + a[2] * b[7],
        a[0] * b[2] + a[1] * b[5] + a[2] * b[8],
        a[3] * b[0] + a[4] * b[3] + a[5] * b[6],
        a[3] * b[1] + a[4] * b[4] + a[5] * b[7],
        a[3] * b[2] + a[4] * b[5] + a[5] * b[8],
        a[6] * b[0] + a[7] * b[3] + a[8] * b[6],
        a[6] * b[1] + a[7] * b[4] + a[8] * b[7],
        a[6] * b[2] + a[7] * b[5] + a[8] * b[8],
    )


def rot_x(angle):
    c, s = math.cos(angle), math.sin(angle)
    return (1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c)


def rot_y(angle):
    c, s = math.cos(angle), math.sin(angle)
    return (c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c)


def rot_z(angle):
    c, s = math.cos(angle), math.sin(angle)
    return (c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0)


def mat_to_quat(m):
    """Convert row-major 3x3 rotation matrix to unit quaternion (w, x, y, z)."""
    trace = m[0] + m[4] + m[8]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        return (0.25 * s, (m[7] - m[5]) / s, (m[2] - m[6]) / s, (m[3] - m[1]) / s)
    if m[0] > m[4] and m[0] > m[8]:
        s = math.sqrt(1.0 + m[0] - m[4] - m[8]) * 2.0
        return ((m[7] - m[5]) / s, 0.25 * s, (m[1] + m[3]) / s, (m[2] + m[6]) / s)
    if m[4] > m[8]:
        s = math.sqrt(1.0 + m[4] - m[0] - m[8]) * 2.0
        return ((m[2] - m[6]) / s, (m[1] + m[3]) / s, 0.25 * s, (m[5] + m[7]) / s)
    s = math.sqrt(1.0 + m[8] - m[0] - m[4]) * 2.0
    return ((m[3] - m[1]) / s, (m[2] + m[6]) / s, (m[5] + m[7]) / s, 0.25 * s)


def quat_to_mat(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n <= 1e-12:
        return (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
    w, x, y, z = w / n, x / n, y / n, z / n
    return (
        1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y),
        2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x),
        2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y),
    )


def quat_slerp(q0, q1, alpha):
    dot = sum(a * b for a, b in zip(q0, q1))
    if dot < 0.0:
        q1 = tuple(-b for b in q1)
        dot = -dot
    if dot > 0.9995:
        q = tuple(q0[i] + alpha * (q1[i] - q0[i]) for i in range(4))
        n = math.sqrt(sum(c * c for c in q))
        return tuple(c / n for c in q)
    theta_0 = math.acos(max(-1.0, min(1.0, dot)))
    theta = theta_0 * alpha
    sin_theta = math.sin(theta)
    sin_theta_0 = math.sin(theta_0)
    s0 = math.cos(theta) - dot * sin_theta / sin_theta_0
    s1 = sin_theta / sin_theta_0
    return tuple(s0 * q0[i] + s1 * q1[i] for i in range(4))


def bevy_vec_to_flu(v):
    """Map Bevy world (X right, Y up, -Z forward) to ROS FLU (X forward, Y left, Z up)."""
    return (-v[2], -v[0], v[1])


def rfu_to_flu(v):
    """Map QDU RFU (X right, Y forward, Z up) to ROS FLU (X forward, Y left, Z up)."""
    return (v[1], -v[0], v[2])


def flu_to_rfu(v):
    """Map ROS FLU (X forward, Y left, Z up) to QDU RFU (X right, Y forward, Z up)."""
    return (-v[1], v[0], v[2])


def bevy_vec_to_aim(v):
    """Map Bevy world (X right, Y up, -Z forward) to legacy W_aim (X right, Y forward, Z up)."""
    return (v[0], -v[2], v[1])


class TruthMeta:
    def __init__(self, data):
        self.coordinate_frame = data.get("coordinate_frame", "ros_flu_forward_left_up")
        self.is_flu = not str(self.coordinate_frame).startswith("W_aim")
        self.camera = data["camera"]
        self.target_color = int(data.get("target_color", 1))
        self.target_number = int(data.get("target_number", 2))
        self.strike_half_width_m = float(data.get("strike_half_width_m", 0.0675))
        self.strike_half_height_m = float(data.get("strike_half_height_m", 0.0625))
        self.core_half_width_m = float(data.get("core_half_width_m", 0.0675))
        self.core_half_height_m = float(data.get("core_half_height_m", 0.028))
        self.min_impact_normal_speed_mps = float(data.get("min_impact_normal_speed_mps", 12.0))
        self.min_detection_interval_s = float(data.get("min_detection_interval_s", 0.050))
        self.plates_local = [
            (
                p["name"],
                tuple(float(x) for x in p["center"]),
                v_unit(tuple(float(x) for x in p["normal"])),
                v_unit(tuple(float(x) for x in p["u_axis"])),
                v_unit(tuple(float(x) for x in p["v_axis"])),
                tuple(tuple(float(x) for x in c) for c in p["corners"]),
            )
            for p in data["plates_local"]
        ]

    @classmethod
    def from_json(cls, path):
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls(data)


class TruthSample:
    __slots__ = ("sim_us", "cam_pos", "cam_rot", "cam_quat", "veh_pos", "veh_rot", "veh_quat", "vel", "omega_z")

    def __init__(self, sim_us, cam_pos, cam_rot, veh_pos, veh_rot, vel, omega_z):
        self.sim_us = sim_us
        self.cam_pos = cam_pos
        self.cam_rot = cam_rot
        self.cam_quat = mat_to_quat(cam_rot)
        self.veh_pos = veh_pos
        self.veh_rot = veh_rot
        self.veh_quat = mat_to_quat(veh_rot)
        self.vel = vel
        self.omega_z = omega_z


class TruthTrace:
    def __init__(self, samples):
        if not samples:
            raise ValueError("truth trace is empty")
        self.samples = samples
        self.times = [s.sim_us for s in samples]

    @classmethod
    def from_tsv(cls, path):
        samples = []
        with Path(path).open("r", encoding="utf-8") as f:
            header = f.readline()
            if not header:
                raise ValueError(f"Empty truth trace: {path}")
            for line in f:
                parts = line.strip().split("\t")
                if len(parts) != 29:
                    continue
                vals = [float(x) for x in parts]
                samples.append(
                    TruthSample(
                        sim_us=int(round(vals[0])),
                        cam_pos=(vals[1], vals[2], vals[3]),
                        cam_rot=tuple(vals[4:13]),
                        veh_pos=(vals[13], vals[14], vals[15]),
                        veh_rot=tuple(vals[16:25]),
                        vel=(vals[25], vals[26], vals[27]),
                        omega_z=vals[28],
                    )
                )
        return cls(samples)

    @property
    def min_us(self):
        return self.times[0]

    @property
    def max_us(self):
        return self.times[-1]

    def at(self, sim_us):
        if sim_us <= self.times[0]:
            return self.samples[0]
        if sim_us >= self.times[-1]:
            return self.samples[-1]
        idx = bisect_right(self.times, sim_us)
        s0 = self.samples[idx - 1]
        s1 = self.samples[idx]
        span = s1.sim_us - s0.sim_us
        if span <= 0:
            return s0
        alpha = (sim_us - s0.sim_us) / span
        cam_pos = tuple(s0.cam_pos[i] + alpha * (s1.cam_pos[i] - s0.cam_pos[i]) for i in range(3))
        veh_pos = tuple(s0.veh_pos[i] + alpha * (s1.veh_pos[i] - s0.veh_pos[i]) for i in range(3))
        vel = tuple(s0.vel[i] + alpha * (s1.vel[i] - s0.vel[i]) for i in range(3))
        omega_z = s0.omega_z + alpha * (s1.omega_z - s0.omega_z)
        cam_rot = quat_to_mat(quat_slerp(s0.cam_quat, s1.cam_quat, alpha))
        veh_rot = quat_to_mat(quat_slerp(s0.veh_quat, s1.veh_quat, alpha))
        return TruthSample(int(round(sim_us)), cam_pos, cam_rot, veh_pos, veh_rot, vel, omega_z)


def armor_plates_world(sample, meta):
    """Return list of dicts with W_aim world pose and tangent axes for all armor plates."""
    plates = []
    for name, c_loc, n_loc, u_loc, v_loc, corners_loc in meta.plates_local:
        center = v_add(sample.veh_pos, m_mul_v(sample.veh_rot, c_loc))
        normal = v_unit(m_mul_v(sample.veh_rot, n_loc))
        u_axis = v_unit(m_mul_v(sample.veh_rot, u_loc))
        v_axis = v_unit(m_mul_v(sample.veh_rot, v_loc))
        corners = [v_add(sample.veh_pos, m_mul_v(sample.veh_rot, c)) for c in corners_loc]
        plates.append(
            {
                "name": name,
                "center": center,
                "normal": normal,
                "u_axis": u_axis,
                "v_axis": v_axis,
                "corners": corners,
            }
        )
    return plates


def project_world_to_native(point_w, cam_pos, cam_rot, camera, is_flu=True):
    """Project a world point into native pixels.

    In ROS FLU camera body frame (+X forward, +Y left, +Z up):
    x_opt = -p_body.y, y_opt = -p_body.z, z_opt = p_body.x.
    In legacy W_aim camera body frame (+X right, +Y forward, +Z up):
    x_opt = p_body.x, y_opt = -p_body.z, z_opt = p_body.y.
    """
    p_body = m_t_mul_v(cam_rot, v_sub(point_w, cam_pos))
    if is_flu:
        z_opt = p_body[0]
        x_opt = -p_body[1]
    else:
        z_opt = p_body[1]
        x_opt = p_body[0]
    if z_opt <= 0.1:
        return None
    y_opt = -p_body[2]
    u = camera["fx"] * x_opt / z_opt + camera["cx"]
    v = camera["fy"] * y_opt / z_opt + camera["cy"]
    return (u, v)


def visible_armor_plates(sample, meta, max_view_deg=70.0):
    """Return visible ground-truth plates with projected 2D corners [TL, BL, BR, TR]."""
    cos_thresh = math.cos(math.radians(max_view_deg))
    cam = meta.camera
    width = cam["width"]
    height = cam["height"]
    out = []
    for plate in armor_plates_world(sample, meta):
        to_cam = v_unit(v_sub(sample.cam_pos, plate["center"]))
        cos_view = v_dot(plate["normal"], to_cam)
        if cos_view < cos_thresh:
            continue
        pts2d = []
        in_frame = True
        for corner in plate["corners"]:
            uv = project_world_to_native(corner, sample.cam_pos, sample.cam_rot, cam, is_flu=meta.is_flu)
            if uv is None or uv[0] < 0.0 or uv[0] >= width or uv[1] < 0.0 or uv[1] >= height:
                in_frame = False
                break
            pts2d.append(uv)
        if not in_frame:
            continue
        out.append(
            {
                "name": plate["name"],
                "center": plate["center"],
                "normal": plate["normal"],
                "view_angle_deg": math.degrees(math.acos(max(-1.0, min(1.0, cos_view)))),
                "corners_2d": pts2d,
            }
        )
    return out


def barrel_direction_world(sample, is_flu=True):
    """Barrel forward axis (+X in FLU = column 0, +Y in legacy W_aim = column 1)."""
    if is_flu:
        return v_unit((sample.cam_rot[0], sample.cam_rot[3], sample.cam_rot[6]))
    return v_unit((sample.cam_rot[1], sample.cam_rot[4], sample.cam_rot[7]))


def world_to_aim_point(point_w, origin_cam_pos):
    """World coordinates shifted to camera origin (rotation is identity)."""
    return v_sub(point_w, origin_cam_pos)


def world_to_aim_vec(vec_w):
    return vec_w


def yaw_pitch_from_dir(dir_w, is_flu=True):
    """Convert unit vector to (yaw_rad, elevation_rad) with left/CCW yaw and nose-up elevation positive."""
    if is_flu:
        yaw = math.atan2(dir_w[1], dir_w[0])
    else:
        yaw = math.atan2(-dir_w[0], dir_w[1])
    elev = math.atan2(dir_w[2], math.hypot(dir_w[0], dir_w[1]))
    return yaw, elev


def yaw_pitch_from_dir_aim(dir_aim):
    """Convert unit vector in legacy W_aim (x right, y forward, z up) to (yaw_rad, elevation_rad)."""
    return yaw_pitch_from_dir(dir_aim, is_flu=False)


def wrap_rad(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def plate_of_target_aim(target_msg, index, dt_s):
    """Mirror AutoAim::PlateOf after constant-velocity/constant-spin extrapolation by dt_s."""
    armors_num = max(1, int(target_msg["n"]))
    pos = target_msg["pos"]
    vel = target_msg["vel"]
    cx = pos[0] + vel[0] * dt_s
    cy = pos[1] + vel[1] * dt_s
    cz = pos[2] + vel[2] * dt_s
    if armors_num == 1:
        return (cx, cy, cz)
    yaw = target_msg["yaw"] + target_msg["vyaw"] * dt_s + index * 2.0 * math.pi / armors_num
    yaw = wrap_rad(yaw)
    four_odd = armors_num == 4 and (index % 2 == 1)
    r = target_msg["r2"] if four_odd else target_msg["r1"]
    dz = target_msg["dz"] if four_odd else 0.0
    ox = r * math.sin(yaw)
    oy = -r * math.cos(yaw)
    oz = dz
    axis = target_msg.get("axis") or [0.0, 0.0, 1.0]
    ax, ay, az = v_unit((axis[0], axis[1], axis[2]))
    if abs(ax) < 1e-9 and abs(ay) < 1e-9:
        return (cx + ox, cy + oy, cz + oz)
    vx, vy = -ay, ax
    s2 = vx * vx + vy * vy
    if s2 <= 1e-12:
        return (cx + ox, cy + oy, cz + oz)
    k = (0.0, 0.0, vy, 0.0, 0.0, -vx, -vy, vx, 0.0)
    ko = m_mul_v(k, (ox, oy, oz))
    kko = m_mul_v(k, ko)
    scale = (1.0 - az) / s2
    return (
        cx + ox + ko[0] + scale * kko[0],
        cy + oy + ko[1] + scale * kko[1],
        cz + oz + ko[2] + scale * kko[2],
    )
