"""Closed-loop test scene for the TAS pipeline (CPU only, no robot, no camera).

- kinematic FR3: integrates the commanded joint velocity at 500 Hz and publishes /NS_1/joint_states
- synthetic depth camera: renders a vertical cylinder (the obstacle) as seen by the calibrated camera
  (extrinsics and intrinsics from franka_experiments/config), 848x480 uint16 mm at 15 Hz
- recorder: ground-truth minimum distance between the obstacle and the FR3 collision meshes,
  the distance perceived by real_time_distance, nominal and commanded joint velocities

usage: tas_scene.py <mode: cbf|bypass> <out.json> <duration_s> <role: plant|camera>
"""
import json, math, sys, time
import numpy as np, rclpy, trimesh, yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, Image, CameraInfo
from std_msgs.msg import Float64MultiArray
from hrc_msgs.msg import MultiDistance
from ament_index_python.packages import get_package_share_directory
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time

MODE, OUT, DUR, ROLE = sys.argv[1], sys.argv[2], float(sys.argv[3]), sys.argv[4]
SHARE = get_package_share_directory('franka_experiments')
DESC = get_package_share_directory('franka_description')
ext = yaml.safe_load(open(f'{SHARE}/config/camera_extrinsics.yaml'))
intr = next(yaml.safe_load_all(open(f'{SHARE}/config/depth_intrinsics.yaml')))


def quat_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


R_cb = quat_R(*[ext['rotation'][k] for k in 'xyzw']); t_cb = np.array([ext['translation'][k] for k in 'xyz'])
W, H = intr['width'], intr['height']; K = np.array(intr['k']).reshape(3, 3)
uu, vv = np.meshgrid(np.arange(W), np.arange(H))
RAYS_C = np.stack([(uu - K[0, 2]) / K[0, 0], (vv - K[1, 2]) / K[1, 1], np.ones_like(uu, float)], -1).reshape(-1, 3)
RAYS_B = RAYS_C @ R_cb.T  # ray directions in the base frame for depth Z = 1
OBST_R, OBST_H = 0.08, 1.8


def obstacle_xy(t):
    """Far away, then steps in front of the pentagon at t = 15-25 s, stays, leaves after 45 s."""
    x = 0.62
    if t < 15: y = 1.2
    elif t < 25: y = 1.2 - 1.2 * (t - 15) / 10
    elif t < 45: y = 0.0
    elif t < 52: y = 0.0 + 1.2 * (t - 45) / 7
    else: y = 1.2
    return np.array([x, y])


def render_depth(c):
    o = t_cb[:2] - c; d = RAYS_B[:, :2]
    a = (d * d).sum(1); b = 2 * (d @ o); cc = o @ o - OBST_R ** 2
    disc = b * b - 4 * a * cc
    Z = np.zeros(len(a))
    ok = disc > 0
    z1 = (-b[ok] - np.sqrt(disc[ok])) / (2 * a[ok])
    zb = t_cb[2] + RAYS_B[ok, 2] * z1
    hit = (z1 > 0) & (zb >= 0) & (zb <= OBST_H)
    idx = np.flatnonzero(ok)[hit]; Z[idx] = z1[hit]
    # static background like the real lab: floor (z = -0.02) and a wall behind the robot (x = -1.0)
    with np.errstate(divide='ignore', invalid='ignore'):
        zf = (-0.02 - t_cb[2]) / RAYS_B[:, 2]
        zw = (-1.0 - t_cb[0]) / RAYS_B[:, 0]
    bg = np.where((zf > 0) & np.isfinite(zf), zf, np.inf)
    bg = np.minimum(bg, np.where((zw > 0) & np.isfinite(zw), zw, np.inf))
    bg[~np.isfinite(bg)] = 0
    Z = np.where(Z > 0, Z, bg)
    Z[Z > 4.0] = 0
    return (Z * 1000).astype(np.uint16).reshape(H, W)


class Scene(Node):
    def __init__(self):
        super().__init__('tas_scene')
        self.names = [f'fr3_joint{i}' for i in range(1, 8)]
        self.q = np.array([0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]); self.qd = np.zeros(7)
        self.cmd = np.zeros(7); self.nom = np.zeros(7); self.t0 = time.time(); self.tlast = time.time()
        self.js = self.create_publisher(JointState, '/NS_1/joint_states', 10) if ROLE == 'plant' else None
        self.dp = self.create_publisher(Image, '/camera/camera/depth/image_rect_raw', 2)
        self.ip = self.create_publisher(CameraInfo, '/camera/camera/depth/camera_info', 2)
        self.create_subscription(JointState, '/NS_1/joint_states', self.on_js, 10)
        self.create_subscription(Float64MultiArray, '/NS_1/qdot_cmd', lambda m: setattr(self, 'cmd', np.array(m.data)), 10)
        self.create_subscription(Float64MultiArray, '/NS_1/tracking_qdot', lambda m: setattr(self, 'nom', np.array(m.data)), 10)
        self.perc = None
        self.create_subscription(MultiDistance, '/human_robot/multi_distance', self.on_md, 10)
        self.tfb = Buffer(); self.tfl = TransformListener(self.tfb, self)
        self.meshes = {}
        for i, f in enumerate(['link0', 'link1', 'link2', 'link3', 'link4', 'link5', 'link6', 'link7']):
            self.meshes[f'fr3_{f}'] = trimesh.load(f'{DESC}/meshes/robot_arms/fr3/collision/{f}.stl', force='mesh').sample(400)
        self.meshes['fr3_hand'] = trimesh.load(f'{DESC}/meshes/robot_ee/franka_hand_white/collision/hand.stl', force='mesh').sample(400)
        self.log = []
        if ROLE == 'plant':
            self.create_timer(0.002, self.step)
        else:
            self.create_timer(1 / 15, self.camera)
            self.create_timer(0.1, self.record)

    def on_js(self, m):
        if ROLE != 'plant': self.q = np.array(m.position)

    def on_md(self, m):
        d = [x.distance for x in m.distances if x.valid]
        self.perc = (min(d), time.time() - self.t0) if d else None

    def step(self):
        u = self.cmd if MODE == 'cbf' else self.nom
        self.qd = u if len(u) == 7 else np.zeros(7)
        now = time.time(); dt = min(now - self.tlast, 0.01); self.tlast = now
        self.q = self.q + dt * self.qd
        m = JointState(); m.header.stamp = self.get_clock().now().to_msg(); m.name = self.names
        m.position = self.q.tolist(); m.velocity = self.qd.tolist(); self.js.publish(m)

    def camera(self):
        t = time.time() - self.t0; st = self.get_clock().now().to_msg()
        img = Image(); img.header.stamp = st; img.header.frame_id = 'camera_depth_optical_frame'
        img.height, img.width, img.encoding, img.step = H, W, '16UC1', W * 2
        img.data = render_depth(obstacle_xy(t)).tobytes(); self.dp.publish(img)
        ci = CameraInfo(); ci.header = img.header; ci.height, ci.width = H, W; ci.k = [float(x) for x in K.flatten()]
        ci.p = [float(x) for x in (K[0, 0], 0, K[0, 2], 0, 0, K[1, 1], K[1, 2], 0, 0, 0, 1, 0)]; ci.distortion_model = 'plumb_bob'; ci.d = [0.0] * 5
        self.ip.publish(ci)

    def truth(self, c):
        best = (9.0, None)
        for link, pts in self.meshes.items():
            try:
                tf = self.tfb.lookup_transform('fr3_link0', link, Time())
            except Exception:
                continue
            tr = tf.transform; Rm = quat_R(tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w)
            p = pts @ Rm.T + np.array([tr.translation.x, tr.translation.y, tr.translation.z])
            inside_h = (p[:, 2] >= 0) & (p[:, 2] <= OBST_H)
            dxy = np.linalg.norm(p[:, :2] - c, axis=1) - OBST_R
            dz = np.where(inside_h, 0.0, np.minimum(abs(p[:, 2]), abs(p[:, 2] - OBST_H)))
            d = np.sqrt(np.maximum(dxy, 0) ** 2 + dz ** 2).min()
            if d < best[0]: best = (float(d), link)
        return best

    def record(self):
        t = time.time() - self.t0
        c = obstacle_xy(t); d, link = self.truth(c)
        self.log.append({'t': t, 'obst': c.tolist(), 'truth': d, 'link': link,
                         'perceived': self.perc[0] if self.perc and t - self.perc[1] < 0.5 else None,
                         'nom': self.nom.tolist(), 'cmd': self.cmd.tolist(), 'q': self.q.tolist()})


rclpy.init(); n = Scene(); end = time.time() + DUR
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.001)
if ROLE != 'plant':
    json.dump(n.log, open(OUT, 'w'))
    print('samples', len(n.log))
