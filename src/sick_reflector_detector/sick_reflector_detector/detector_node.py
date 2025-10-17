#!/usr/bin/env -S python3 -u
# -*- coding: utf-8 -*-

import math
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2 as pc2


# ---------------------- Geometry utils ----------------------
def line_params_from_two_points(p1: np.ndarray, p2: np.ndarray):
    v = p2 - p1
    n = np.linalg.norm(v)
    if n == 0:
        return None, None
    return p1, v / n

def refine_line_pca(points_xy: np.ndarray):
    c = points_xy.mean(axis=0)
    A = points_xy - c
    _, _, Vt = np.linalg.svd(A, full_matrices=False)
    v = Vt[0]
    v = v / (np.linalg.norm(v) + 1e-9)
    return c, v

def project_points_to_line(points_xy: np.ndarray, p0: np.ndarray, v: np.ndarray):
    w = points_xy - p0
    s = np.dot(w, v)
    proj = p0 + np.outer(s, v)
    return proj, s

def angle_between_deg(v1, v2):
    c = abs(float(np.dot(v1, v2)))
    c = max(min(c, 1.0), -1.0)
    return math.degrees(math.acos(c))

def normal_distance(p0a, va, p0b):
    n = np.array([-va[1], va[0]], dtype=float)
    return abs(float(np.dot((p0b - p0a), n)))

def merge_parallel_greedy_by_length(segs, theta_deg=2.0, dist_tol=0.03, gap_tol=0.07):
    if not segs:
        return segs
    aug = []
    for S in segs:
        p0, v, P = S['p0'], S['v'], S['pts']
        _, s = project_points_to_line(P, p0, v)
        L = float(np.max(s) - np.min(s)) if s.size > 0 else 0.0
        aug.append({'p0': p0, 'v': v / (np.linalg.norm(v) + 1e-9), 'pts': P, 'L': L})
    aug.sort(key=lambda x: x['L'], reverse=True)

    used = [False]*len(aug)
    out = []
    for i in range(len(aug)):
        if used[i]:
            continue
        Ai = aug[i]
        comp_pts = [Ai['pts']]
        p0A, vA = Ai['p0'], Ai['v']
        changed = True
        while changed:
            changed = False
            Aall = np.vstack(comp_pts)
            _, sA = project_points_to_line(Aall, p0A, vA)
            sA0, sA1 = float(np.min(sA)), float(np.max(sA))
            for j in range(i+1, len(aug)):
                if used[j]:
                    continue
                Bj = aug[j]
                ang = angle_between_deg(vA, Bj['v'])
                if ang > 90.0:
                    ang = 180.0 - ang
                if ang > theta_deg:
                    continue
                if normal_distance(p0A, vA, Bj['p0']) > dist_tol:
                    continue
                _, sB = project_points_to_line(Bj['pts'], p0A, vA)
                sB0, sB1 = float(np.min(sB)), float(np.max(sB))
                overlap = max(0.0, min(sA1, sB1) - max(sA0, sB0))
                gap = min(abs(sA0 - sB1), abs(sB0 - sA1))
                if (overlap > 0.0) or (gap < gap_tol):
                    comp_pts.append(Bj['pts'])
                    used[j] = True
                    P = np.vstack(comp_pts)
                    p0A, vA = refine_line_pca(P)
                    changed = True
        Pfinal = np.vstack(comp_pts)
        p0F, vF = refine_line_pca(Pfinal)
        out.append({'p0': p0F, 'v': vF, 'pts': Pfinal})
    return out


# ---------------------- Node ----------------------
class ReflectorFlattenNode(Node):
    def __init__(self):
        super().__init__('reflector_flatten_node')

        # 기본 파라미터
        self.declare_parameter('intensity_thresh', 55000.0)
        self.intensity_thresh = float(self.get_parameter('intensity_thresh').value)
        self.declare_parameter('dbscan_eps', 0.04)
        self.declare_parameter('min_cluster_size', 8)
        self.declare_parameter('ransac_tol', 0.025)
        self.declare_parameter('ransac_iters', 300)
        self.declare_parameter('interp_step', 0.02)
        self.declare_parameter('theta_tol_deg', 2.0)
        self.declare_parameter('merge_dist_tol', 0.03)
        self.declare_parameter('gap_tol', 0.07)

        # === 추가: 타깃 거리 기준 ===
        self.declare_parameter('target_range', 0.50)  # m
        self.declare_parameter('min_primary_len', 0.10)
        self.declare_parameter('max_primary_range', 3.0)
        self.target_range = float(self.get_parameter('target_range').value)
        self.min_primary_len = float(self.get_parameter('min_primary_len').value)
        self.max_primary_range = float(self.get_parameter('max_primary_range').value)

        self.eps = float(self.get_parameter('dbscan_eps').value)
        self.min_cluster_size = int(self.get_parameter('min_cluster_size').value)
        self.ransac_tol = float(self.get_parameter('ransac_tol').value)
        self.ransac_iters = int(self.get_parameter('ransac_iters').value)
        self.interp_step = float(self.get_parameter('interp_step').value)
        self.theta = float(self.get_parameter('theta_tol_deg').value)
        self.dtol = float(self.get_parameter('merge_dist_tol').value)
        self.gaptol = float(self.get_parameter('gap_tol').value)

        # 토픽
        self.declare_parameter('input_topic', '/lidar1/cloud_unstructured_fullframe')
        self.declare_parameter('flat_topic', '/filtered_high_intensity_cloud_flat')
        self.declare_parameter('lines_topic', '/interpolated_lines_cloud')
        self.declare_parameter('center_topic', '/line_center_cloud')
        input_topic = self.get_parameter('input_topic').get_parameter_value().string_value
        self.flat_topic = self.get_parameter('flat_topic').get_parameter_value().string_value
        self.lines_topic = self.get_parameter('lines_topic').get_parameter_value().string_value
        self.center_topic = self.get_parameter('center_topic').get_parameter_value().string_value

        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.pub_flat = self.create_publisher(PointCloud2, self.flat_topic, qos)
        self.pub_lines = self.create_publisher(PointCloud2, self.lines_topic, qos)
        self.pub_center = self.create_publisher(PointCloud2, self.center_topic, qos)
        self.sub_cloud = self.create_subscription(PointCloud2, input_topic, self.cb_cloud, qos)

        self.fields_xyzi = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='i', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        self.get_logger().info(
            f"Target range={self.target_range}m, eps={self.eps}, ransac_tol={self.ransac_tol}"
        )

    # --- PointCloud 읽기 ---
    def _read_points_xyzi(self, msg):
        for names in [('x','y','z','i'), ('x','y','z','intensity')]:
            try:
                pts = list(pc2.read_points(msg, field_names=names, skip_nans=True))
                return pts
            except Exception:
                pass
        raise RuntimeError('No (x,y,z,i) fields')

    # --- DBSCAN ---
    def dbscan(self, XY):
        n = XY.shape[0]
        visited = np.zeros(n, dtype=bool)
        clusters = []
        eps2 = self.eps * self.eps
        for i in range(n):
            if visited[i]:
                continue
            visited[i] = True
            d2 = np.sum((XY - XY[i])**2, axis=1)
            N = np.where(d2 <= eps2)[0].tolist()
            if len(N) < self.min_cluster_size:
                continue
            cluster = set(N)
            queue = list(N)
            while queue:
                j = queue.pop()
                if not visited[j]:
                    visited[j] = True
                    d2 = np.sum((XY - XY[j])**2, axis=1)
                    N2 = np.where(d2 <= eps2)[0].tolist()
                    if len(N2) >= self.min_cluster_size:
                        for k in N2:
                            if k not in cluster:
                                cluster.add(k); queue.append(k)
            clusters.append(sorted(list(cluster)))
        return clusters

    # --- multi RANSAC ---
    def multi_ransac_lines(self, XYc):
        n = XYc.shape[0]
        taken = np.zeros(n, dtype=bool)
        lines = []
        for _ in range(8):
            idx_cand = np.where(~taken)[0]
            if idx_cand.size < self.min_cluster_size:
                break
            best_inliers, best_model = None, None
            for _it in range(self.ransac_iters):
                a, b = np.random.choice(idx_cand, 2, replace=False)
                p0, v = line_params_from_two_points(XYc[a], XYc[b])
                if p0 is None:
                    continue
                w = XYc[idx_cand] - p0
                proj = (w @ v)[:, None] * v[None, :]
                d = np.linalg.norm(w - proj, axis=1)
                inl = idx_cand[d < self.ransac_tol]
                if best_inliers is None or inl.size > best_inliers.size:
                    best_inliers = inl; best_model = (p0, v)
            if best_inliers is None or best_inliers.size < self.min_cluster_size:
                break
            p0_ref, v_ref = refine_line_pca(XYc[best_inliers])
            lines.append((p0_ref, v_ref, best_inliers.copy()))
            taken[best_inliers] = True
        return lines

    # --- main callback ---
    def cb_cloud(self, msg):
        try:
            raw_points = self._read_points_xyzi(msg)
        except Exception as e:
            self.get_logger().warn(str(e)); return
        kept = [(float(x), float(y), 0.0, float(i))
                for (x, y, _, i) in raw_points if float(i) > self.intensity_thresh]
        if not kept:
            return
        XY = np.array([(x, y) for (x, y, _, _) in kept], np.float32)
        clusters = self.dbscan(XY)
        segs = []
        for cl in clusters:
            if len(cl) < self.min_cluster_size: continue
            XYc = XY[cl]; lines = self.multi_ransac_lines(XYc)
            for (p0,v,inl) in lines:
                segs.append({'p0':p0,'v':v,'pts':XYc[inl]})
        if not segs: return
        segs_merged = merge_parallel_greedy_by_length(segs, self.theta, self.dtol, self.gaptol)

        # === 후보 중 거리 0.5m에 가장 가까운 하나 선택 ===
        best = None
        best_diff = 1e9
        for S in segs_merged:
            p0, v, P = S['p0'], S['v'], S['pts']
            _, s = project_points_to_line(P, p0, v)
            if s.size == 0: continue
            smin, smax = float(np.min(s)), float(np.max(s))
            seg_len = smax - smin
            if seg_len < self.min_primary_len: continue
            E0, E1 = p0 + smin*v, p0 + smax*v
            C = 0.5*(E0+E1)
            rng = float(math.hypot(C[0], C[1]))
            diff = abs(rng - self.target_range)
            if diff < best_diff:
                best_diff = diff
                best = (E0,E1,C,seg_len,rng,v)

        if best is None: return
        E0,E1,C,seg_len,rng,v = best
        n = np.array([-v[1],v[0]],float)
        if np.dot(n,-C)<0: n=-n
        yaw = math.degrees(math.atan2(n[1],n[0]))
        bearing = math.degrees(math.atan2(C[1],C[0]))

        self.get_logger().info(
            f"[PRIMARY] len={seg_len:.3f}m, range={rng:.3f}m (Δ={best_diff:.3f}), "
            f"bearing={bearing:.1f}°, yaw={yaw:.1f}°"
        )

        # --- 퍼블리시 ---
        smin,smax = 0,seg_len
        npts = int(max(2,math.floor(seg_len/self.interp_step)+1))
        s_grid = np.linspace(0,seg_len,npts)
        XYi = E0 + np.outer(s_grid,v)
        avg_i = float(np.mean(np.array(kept)[:,3]))
        out_line = [(float(x),float(y),0.0,avg_i) for x,y in XYi]
        out_center = [(float(C[0]),float(C[1]),0.0,float(seg_len))]
        self.pub_lines.publish(pc2.create_cloud(msg.header,self.fields_xyzi,out_line))
        self.pub_center.publish(pc2.create_cloud(msg.header,self.fields_xyzi,out_center))


def main(args=None):
    rclpy.init(args=args)
    node = ReflectorFlattenNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
