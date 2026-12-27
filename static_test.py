#!/usr/bin/env python3
"""Reproduces MIGHTY's static forest benchmark (paper Table IV) without Gazebo.

One node plays the whole world for MIT's own planner binary:
  - simulated clock (RATE=0.5 means 1 simulated second takes 2 real ones; it never jumps ahead)
  - drone that follows commands perfectly, as MIT's own fake_sim does
  - lidar: 2D ray casting against the pillars of hard_forest.world, 10 Hz, line of sight only,
    seen surfaces are kept in a 0.15 m voxel map like MIT's mapper does
usage: paper_sim.py RUN [goal_x=305] [timeout_s=200]
"""
import csv, json, math, os, signal, subprocess, sys, threading, time
import xml.etree.ElementTree as ET
import numpy as np, rclpy, yaml
from ament_index_python.packages import get_package_share_directory as share
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Empty
from dynus_interfaces.msg import Goal, State

HERE = os.path.dirname(os.path.abspath(__file__))
RUN = sys.argv[1]; GX = float(sys.argv[2]) if len(sys.argv) > 2 else 305.0
TIMEOUT = float(sys.argv[3]) if len(sys.argv) > 3 else 200.0
RATE = float(os.environ.get("RATE", 0.5)); RANGE = float(os.environ.get("RANGE", 20.0)); RES = 0.15
S, G = np.array([0, 0, 3.0]), np.array([GX, 0, 3.0]); R_DRONE = 0.1  # radius used by MIT's collision_checker.py
OUT = os.path.join(HERE, "results", RUN); os.makedirs(OUT, exist_ok=True)
SH = share("mighty")

def pillars(world):
    out = []
    for m in ET.parse(world).getroot().iter("model"):
        r = m.find(".//cylinder/radius")
        if r is None: continue
        v = lambda e: np.array([float(k) for k in e.text.split()[:2]]) if e is not None else np.zeros(2)
        out.append([*(v(m.find("pose")) + v(m.find("link/pose"))), float(r.text)])
    return np.array(out)

P = pillars(os.path.join(SH, "worlds", os.environ.get("WORLD", "hard_forest.world")))
LV = np.arange(math.ceil(1.0 / RES), math.floor(5.0 / RES)) * RES + RES / 2  # planner uses 1 m to 5 m
AZ = np.linspace(-np.pi, np.pi, 1440, endpoint=False); DIR = np.c_[np.cos(AZ), np.sin(AZ)]

class Lidar:
    def __init__(self): self.cells = np.zeros((0, 2), np.int32)
    def scan(self, p):
        d = P[:, :2] - p[:2]; near = np.hypot(*d.T) - P[:, 2] < RANGE; d, r = d[near], P[near, 2]
        if len(r):
            b = DIR @ d.T; c = (d ** 2).sum(1) - r ** 2; q = b ** 2 - c
            t = np.where((q >= 0) & (b > 0), b - np.sqrt(np.maximum(q, 0)), np.inf); t = np.where(t < 0, np.inf, t).min(1)
            ok = t < RANGE; hit = p[:2] + DIR[ok] * t[ok, None]
            self.cells = np.unique(np.r_[self.cells, np.floor(hit / RES).astype(np.int32)], axis=0)
        c = (self.cells + 0.5) * RES; c = c[np.abs(c - p[:2]).max(1) < RANGE] if len(c) else c
        if not len(c): c = np.array([[p[0], p[1] + 500.0]])
        return np.c_[np.repeat(c, len(LV), 0), np.tile(LV, len(c))].astype(np.float32)

def cloud(pts, stamp):
    m = PointCloud2(); m.header.frame_id = "map"; m.header.stamp = stamp; m.height, m.width, m.point_step = 1, len(pts), 12
    m.fields = [PointField(name=k, offset=4 * i, datatype=7, count=1) for i, k in enumerate("xyz")]
    m.row_step = 12 * len(pts); m.is_dense = True; m.data = pts.astype(np.float32).tobytes(); return m

class World(Node):
    def __init__(self):
        super().__init__("world"); self.t = 1000.0; self.cmd = None; self.log = []; self.ncmd = 0; self.reached = None
        self.st = State(); self.st.header.frame_id = "map"; self.st.pos.x, self.st.pos.y, self.st.pos.z = map(float, S); self.st.quat.w = 1.0
        self.pc = self.create_publisher(Clock, "/clock", 10); self.ps = self.create_publisher(State, "/NX01/state", 10)
        self.po = self.create_publisher(PointCloud2, "/NX01/occupancy_grid", qos_profile_sensor_data)
        self.pu = self.create_publisher(PointCloud2, "/NX01/unknown_grid", qos_profile_sensor_data)
        self.pg = self.create_publisher(PoseStamped, "/NX01/term_goal", 10)
        self.create_subscription(Goal, "/NX01/goal", self.on_goal, 50)
        self.create_subscription(Empty, "/NX01/goal_reached", self.on_reached, 10)
    def stamp(self):
        c = Clock().clock; c.sec = int(self.t); c.nanosec = int(round((self.t - int(self.t)) * 1e9)) % 10**9; return c
    def on_goal(self, g):
        self.st.pos, self.st.vel = g.p, g.v; self.ncmd += 1
        self.log.append((self.t, g.p.x, g.p.y, g.p.z, g.v.x, g.v.y, g.v.z, g.a.x, g.a.y, g.a.z, g.j.x, g.j.y, g.j.z))
    def on_reached(self, _): self.reached = self.reached or self.t
    def send_goal(self):
        g = PoseStamped(); g.header.frame_id = "map"; g.header.stamp = self.stamp()
        g.pose.position.x, g.pose.position.y, g.pose.position.z = map(float, G); g.pose.orientation.w = 1.0; self.pg.publish(g)

Y = yaml.safe_load(open(SH + "/config/mighty.yaml"))["mighty_node"]["ros__parameters"]
Y.update(use_sim_time=True, use_benchmark=True, file_path=OUT + "/timing.csv", visual_level=0)  # nothing else is changed
Y.update(yaml.safe_load(os.environ.get("SET", "{}")))
yaml.safe_dump({"/**": {"ros__parameters": {k: v for k, v in Y.items() if v != []}}}, open(OUT + "/params.yaml", "w"))
rclpy.init(); w = World(); ex = SingleThreadedExecutor(); ex.add_node(w); threading.Thread(target=ex.spin, daemon=True).start()
proc = subprocess.Popen(["ros2", "run", "mighty", "mighty", "--ros-args", "-r", "__ns:=/NX01", "-r", "__node:=mighty_node",
                         "--params-file", OUT + "/params.yaml"], stdout=open(OUT + "/planner.log", "w"), stderr=subprocess.STDOUT, preexec_fn=os.setsid)
time.sleep(4)
THREAD = RATE >= 1  # in real time the lidar runs beside the clock, so it cannot hold the clock up
lid = Lidar(); k = 0; sent = None; DT = 0.005; nxt = time.monotonic(); late = 0; missed = 0; scan = None; wall0 = time.monotonic()
while True:
    w.t = 1000.0 + k * DT; c = Clock(); c.clock = w.stamp(); w.pc.publish(c)
    p = np.array([w.st.pos.x, w.st.pos.y, w.st.pos.z])
    if k % 2 == 0: w.st.header.stamp = w.stamp(); w.ps.publish(w.st)
    if k % 20 == 0:
        s = w.stamp()
        def job(p=p, s=s): w.po.publish(cloud(lid.scan(p), s)); w.pu.publish(cloud(np.array([[p[0], p[1] + 500, 3.0]]), s))
        if not THREAD: job()
        elif scan is None or not scan.is_alive(): scan = threading.Thread(target=job, daemon=True); scan.start()
        else: missed += 1
    el = k * DT
    if el >= 3 and np.linalg.norm(p - S) < 0.3 and k % 200 == 0 and (sent is None or w.t - sent > 0.9): sent = w.t; w.send_goal()
    if w.reached or (sent and w.t - sent > TIMEOUT) or proc.poll() is not None: break
    k += 1; nxt += DT / RATE; lag = nxt - time.monotonic()
    if lag > 0: time.sleep(lag)
    else: late += 1; nxt = max(nxt, time.monotonic() - (0.0 if THREAD else 0.02))
end = w.reached or w.t; true_rate = k * DT / (time.monotonic() - wall0)
time.sleep(0.5)
try: os.killpg(os.getpgid(proc.pid), signal.SIGINT)
except ProcessLookupError: pass
L = np.array([x for x in w.log if x[0] >= sent]); T = L[:, 0] - sent; p = L[:, 1:4]; V, A, J = L[:, 4:7], L[:, 7:10], L[:, 10:13]
gap = (np.hypot(p[:, None, 0] - P[None, :, 0], p[:, None, 1] - P[None, :, 1]) - P[None, :, 2]).min(1)
jn = np.linalg.norm(J, axis=1); dt = 0.01; pct = lambda X, m: round(100 * float((np.abs(X) > m * 1.001).any(1).mean()), 2)
R = list(csv.reader(open(OUT + "/timing.csv"))) if os.path.exists(OUT + "/timing.csv") else [[]]
col = lambda name: next((i for i, h in enumerate(R[0]) if name in h), None); ok = [x for x in R[1:] if x[1] == "1"]
med = lambda name: round(float(np.mean([float(x[col(name)]) for x in ok])), 2) if ok and col(name) is not None else None
hit = bool((gap < R_DRONE).any())
r = dict(success=bool(w.reached) and not hit, reached=bool(w.reached), collision=hit, travel_time_s=round(end - sent, 2),
         path_length_m=round(float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()), 2), min_gap_m=round(float(gap.min()), 3),
         jerk_integral=round(float(jn.sum() * dt), 1), jerk_rms=round(float(np.sqrt((jn ** 2).mean())), 2),
         vel_viol_pct=pct(V, Y["v_max"]), acc_viol_pct=pct(A, Y["a_max"]), jerk_viol_pct=pct(J, Y["j_max"]),
         t_opt_ms=med("Local Traj"), commands_per_s=round(len(L) / max(T[-1], 1), 1), late_pct=round(100 * late / k, 1),
         replans=len(R) - 1, replans_ok=len(ok), v_mean=round(float(np.linalg.norm(V, axis=1).mean()), 2), end=[round(float(x), 1) for x in p[-1]], rate=RATE, true_rate=round(true_rate, 3), lidar_missed=missed, lidar_range=RANGE)
np.savetxt(OUT + "/track.csv", np.c_[T, p, V, A, J, gap], delimiter=",", header="t,x,y,z,vx,vy,vz,ax,ay,az,jx,jy,jz,gap", comments="", fmt="%.4f")
json.dump(r, open(OUT + "/summary.json", "w"), indent=1); print(json.dumps(r), flush=True); os._exit(0)
