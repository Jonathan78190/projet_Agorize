#!/usr/bin/env python3

# ==============================================================================
# --- IMPORT CRITIQUE : Open3D DOIT ÊTRE EN PREMIER (Fix ARM/Jetson/Docker) ---
# ==============================================================================
import open3d as o3d
# ==============================================================================

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, PointCloud2
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
import sensor_msgs_py.point_cloud2 as pc2

import numpy as np
import yaml
import os
import sys
import time
from dataclasses import dataclass
from scipy.spatial.transform import Rotation as Rot
import cv2
from datetime import datetime
import shutil
import tkinter as tk
from tkinter import messagebox
from collections import deque

# =====================================================================
# --- CONFIGURATION GLOBALE ---
# =====================================================================

TOPIC_IMAGE = "/hires_front_small_color"
TOPIC_TOF   = "/tof_pc"
TOPIC_POSE  = "/qvio_estair"
TOPIC_YOLO  = "/yolo/front/detections"

YAML_PATH = "/home/user/workspace/droneModalAI_parameters.yaml"
SLAM_PLY_FILE = "/home/user/workspace/map_slam_voliere_estaca.ply"

SYNC_TOLERANCE_SEC = 0.1
BUFFER_SIZE = 3000

CUBE_SIZE = 0.2
POINT_CLOUD_COLOR = [0.7, 0.7, 0.7]
CAMERA_NAME = "tracking_front"
YOLO_INPUT_WIDTH = 1280
YOLO_INPUT_HEIGHT = 800
MAX_PIXEL_DISTANCE_SQ = 40 * 40

LABEL_NAME_MAP = {1: "Humain", 2: "Arme", 3: "Mine"}
LABEL_COLOR_MAP = {
    1: [1.0, 0.0, 0.0],  # Rouge
    2: [0.0, 0.0, 1.0],  # Bleu
    3: [0.5, 0.0, 0.5]   # Violet
}
LABEL_COLOR_MAP_BGR = {
    1: (0, 0, 255),
    2: (255, 0, 0),
    3: (127, 0, 127)
}
DEFAULT_CUBE_COLOR = [1.0, 1.0, 1.0]
DEFAULT_TEXT_COLOR = (255, 255, 255)

WALL_HEIGHT = 0.05
WALL_THICKNESS = 0.1
DANGER_COLOR = [1.0, 0.0, 0.0]
CROSS_ARM_WIDTH = 0.02
CROSS_ARM_LENGTH = 0.4
R_TOF_BODY_MANUAL = np.array([[1, 0, 0], [0, 0, -1], [0, -1, 0]])

GLOBAL_LABELS_TO_KEEP = set()
GLOBAL_DANGER_ZONE_SIZE = 0.0
GLOBAL_MIN_MINES_FOR_DANGER_ZONE = 0

# =====================================================================
# --- CLASSES UTILITAIRES ---
# =====================================================================

def BFS_shortest_path(graph, start, goal):
    visited = []
    queue = [[start]]
    if start == goal: return None
    while queue:
        path = queue.pop(0)
        node = path[-1]
        if node not in visited:
            for neighbour in graph.get(node, []):
                new_path = list(path)
                new_path.append(neighbour)
                queue.append(new_path)
                if neighbour == goal: return new_path
            visited.append(node)
    return None

@dataclass(frozen=True)
class ExtNode:
    body = "body"; tof = "tof"; camera_node = CAMERA_NAME; world = "world"

class DroneModalAI_Param:
    def __init__(self, drone_param_file, world_to_body_tf=None):
        with open(drone_param_file, 'r') as f:
            data = yaml.safe_load(f).get("/**", {}).get("ros__parameters", {})
            self._extrinsics = data.get("extrinsics", [])
        self._world_to_body_tf = world_to_body_tf
        self._graph = {}
        for entry in self._extrinsics:
            self._add_edge(entry['parent'], entry['child'])
        if self._world_to_body_tf is not None:
            self._add_edge(ExtNode.world, ExtNode.body)
        if ExtNode.camera_node not in self._graph: self._graph[ExtNode.camera_node] = []

    def _add_edge(self, p, c):
        if p not in self._graph: self._graph[p] = []
        if c not in self._graph: self._graph[c] = []
        if c not in self._graph[p]: self._graph[p].append(c)
        if p not in self._graph[c]: self._graph[c].append(p)

    def _tf_child_to_parent(self, child, parent):
        if self._world_to_body_tf is not None:
            if child == ExtNode.body and parent == ExtNode.world: return np.linalg.inv(self._world_to_body_tf)
            elif child == ExtNode.world and parent == ExtNode.body: return self._world_to_body_tf
        t, R, to_inv = None, None, False
        for ex in self._extrinsics:
            if (ex['child'] == child and ex['parent'] == parent) or (ex['parent'] == child and ex['child'] == parent):
                t = ex['T_child_wrt_parent']
                try: R = Rot.from_euler('XYZ', ex['RPY_parent_to_child'], degrees=True).as_matrix()
                except: R = np.asarray(ex['R_parent_to_child'])
                to_inv = (ex['parent'] == child)
                break
        if t is None: return np.eye(4)
        tf = np.eye(4); tf[0:3,0:3]=R; tf[0:3,3]=t
        return np.linalg.inv(tf) if to_inv else tf

    def tf_A_to_B(self, node_A, node_B):
        path = BFS_shortest_path(self._graph, node_A, node_B)
        if path is None: return np.eye(4)
        tf = np.eye(4)
        for i in range(len(path)-1): tf = self._tf_child_to_parent(path[i], path[i+1]) @ tf
        return tf

def load_intrinsics(yaml_path, camera_name):
    with open(yaml_path, 'r') as f: d = yaml.safe_load(f).get("/**").get("ros__parameters")
    i = d.get("intrinsics", {}).get(camera_name, {})
    fx, fy, cx, cy = i.get("fx_fy_cx_cy")
    return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]]), np.array(i.get("distortion_coeffs")), i.get("resolution")

def project_tof_to_camera(pm, K, D, res, points):
    T_cam_tof = pm.tf_A_to_B(ExtNode.tof, ExtNode.camera_node)
    P_cam = (T_cam_tof @ np.hstack((points, np.ones((points.shape[0], 1)))).T)[0:3, :].T
    mask = P_cam[:, 2] > 1e-6
    if not np.any(mask): return None, None
    proj, _ = cv2.fisheye.projectPoints(P_cam[mask][:, np.newaxis], np.zeros((3,1)), np.zeros((3,1)), K, D)
    uv = proj.squeeze()
    w, h = res
    in_b = (uv[:,0]>=0) & (uv[:,0]<w) & (uv[:,1]>=0) & (uv[:,1]<h)
    return uv[in_b].astype(int), np.where(mask)[0][in_b]

def get_tof_coords_from_yolo_pixel(pm, K, D, res, tof, u, v):
    proj, idx = project_tof_to_camera(pm, K, D, res, tof)
    if proj is None: return None, None, None, None
    d2 = np.sum((proj - np.array([u, v]))**2, axis=1)
    best = np.argmin(d2)
    if d2[best] > MAX_PIXEL_DISTANCE_SQ: return None, proj, None, None
    pt = tof[idx[best]].copy()
    pt[0], pt[2] = pt[2], pt[0]
    return pt, proj, tuple(proj[best]), tuple(proj[best])

def quaternion_to_tf_matrix(pos, ori):
    R = Rot.from_quat(ori).as_matrix()
    T = np.eye(4); T[0:3, 0:3] = R
    p = pos.copy(); p[2] = -p[2]
    T[0:3, 3] = p
    return T

def get_point_wrt_world(pm, pt, T_body_world):
    T_tof_body = np.eye(4); T_tof_body[:3,:3] = R_TOF_BODY_MANUAL
    return (T_body_world @ T_tof_body @ np.append(pt, 1.0))[:3]

def compute_centers(bboxes, res):
    sx, sy = res[0]/YOLO_INPUT_WIDTH, res[1]/YOLO_INPUT_HEIGHT
    xc = (bboxes[:,0] + bboxes[:,2]/2) * sx
    yc = (bboxes[:,1] + bboxes[:,3]/2) * sy
    return np.vstack((xc, yc)).T.astype(int)

def setup_projection(yaml_path):
    if not os.path.exists(yaml_path):
        with open(yaml_path, 'w') as f: f.write("/\n  ros__parameters:\n    name: \"ModalAI\"\n    extrinsics:\n      - parent: \"body\"\n        child: \"tracking_front\"\n        T_child_wrt_parent: [0.0303, -0.0057, -0.0116]\n        RPY_parent_to_child: [0., 0., 90.]\n      - parent: \"body\"\n        child: \"tof\"\n        T_child_wrt_parent: [0.0695, 0.0096, -0.008]\n        RPY_parent_to_child: [0., 90., 180.]\n    intrinsics:\n      tracking_front:\n        fx_fy_cx_cy: [461.9, 461.7, 630.5, 405.7]\n        distortion_coeffs: [0.0606, 0.0344, -0.0495, 0.0235]\n        resolution: [1280, 800]\n")
    try:
        K, D, res = load_intrinsics(yaml_path, CAMERA_NAME)
        return DroneModalAI_Param(yaml_path), K, D, res
    except: return None, None, None, None

# =====================================================================
# --- VISUALISATION ---
# =====================================================================

def create_viz_output_dir():
    d = os.path.join("./visualisation_ros_fused", f'viz_{datetime.now().strftime("%Y%m%d_%H%M%S")}')
    os.makedirs(d, exist_ok=True)
    return d

def save_2d_visualization(img, fname, res, proj, centers, highlights):
    if img is None: return
    h, w = img.shape[:2]
    if proj is not None and len(proj)>0:
        img[np.clip(proj[:,1],0,h-1), np.clip(proj[:,0],0,w-1)] = [0,0,255]
    for x, y in highlights:
        cv2.line(img, (x-4, y), (x+4, y), (0, 255, 0), 2)
        cv2.line(img, (x, y-4), (x, y+4), (0, 255, 0), 2)
    for u, v, lbl in centers:
        cv2.rectangle(img, (u-3, v-3), (u+4, v+4), [255, 0, 0], -1)
        cv2.putText(img, LABEL_NAME_MAP.get(lbl, str(lbl)), (u+8, v+5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, LABEL_COLOR_MAP_BGR.get(lbl, DEFAULT_TEXT_COLOR), 1, cv2.LINE_AA)
    cv2.imwrite(fname, img)

def find_mine_clusters(results, size, min_m):
    mines = [p[:2] for p, l in results if l==3]
    centers = []
    processed = set()
    for i, (cx, cy) in enumerate(mines):
        if i in processed: continue
        cluster = [j for j, (x,y) in enumerate(mines) if cx-size/2<=x<=cx+size/2 and cy-size/2<=y<=cy+size/2]
        if len(cluster) >= min_m:
            fc = np.mean([mines[j] for j in cluster], axis=0)
            if not any(np.linalg.norm(fc-c)<size/4 for c in centers):
                centers.append(tuple(fc)); processed.update(cluster)
    return centers

def visualize_slam_data_final(results):
    if not results: return print("Rien à visualiser.")
    geoms = []; mesh = o3d.geometry.TriangleMesh()
    if os.path.exists(SLAM_PLY_FILE):
        try:
            sm = o3d.io.read_triangle_mesh(SLAM_PLY_FILE)
            if sm.has_triangles():
                sm.paint_uniform_color(POINT_CLOUD_COLOR); sm.compute_vertex_normals()
                mesh += sm; geoms.append(sm)
        except: pass
    
    centers = []
    if GLOBAL_DANGER_ZONE_SIZE > 0:
        centers = find_mine_clusters(results, GLOBAL_DANGER_ZONE_SIZE, GLOBAL_MIN_MINES_FOR_DANGER_ZONE)
        hs = GLOBAL_DANGER_ZONE_SIZE/2
        for cx, cy in centers:
            f = o3d.geometry.TriangleMesh.create_box(GLOBAL_DANGER_ZONE_SIZE, GLOBAL_DANGER_ZONE_SIZE, 0.001)
            f.paint_uniform_color(DANGER_COLOR); f.translate([cx-hs, cy-hs, -0.001])
            mesh += f; geoms.append(f)
            
    print(f"Génération de {len(results)} objets...")
    for pos, lbl in results:
        p = pos.copy(); p[2] = -p[2]
        m = None
        if lbl == 2 and any(abs(pos[0]-cx)<GLOBAL_DANGER_ZONE_SIZE/2 and abs(pos[1]-cy)<GLOBAL_DANGER_ZONE_SIZE/2 for cx, cy in centers):
            m1 = o3d.geometry.TriangleMesh.create_box(CROSS_ARM_LENGTH, CROSS_ARM_WIDTH, CROSS_ARM_WIDTH)
            m2 = o3d.geometry.TriangleMesh.create_box(CROSS_ARM_WIDTH, CROSS_ARM_LENGTH, CROSS_ARM_WIDTH)
            m1.translate(p - [CROSS_ARM_LENGTH/2, CROSS_ARM_WIDTH/2, CROSS_ARM_WIDTH/2])
            m2.translate(p - [CROSS_ARM_WIDTH/2, CROSS_ARM_LENGTH/2, CROSS_ARM_WIDTH/2])
            m = m1 + m2
        else:
            m = o3d.geometry.TriangleMesh.create_box(CUBE_SIZE, CUBE_SIZE, CUBE_SIZE)
            m.translate(p - CUBE_SIZE/2)
        m.paint_uniform_color(LABEL_COLOR_MAP.get(lbl, DEFAULT_CUBE_COLOR))
        mesh += m; geoms.append(m)

    os.makedirs("./annotations", exist_ok=True)
    o3d.io.write_triangle_mesh(f"./annotations/final_mesh_{datetime.now().strftime('%Y%m%d_%H%M%S')}.ply", mesh, write_ascii=True)
    o3d.visualization.draw_geometries(geoms, window_name="Resultat Final")

# =====================================================================
# --- NOEUD ROS 2 DE FUSION (NOUVELLE ARCHITECTURE ASYNCHRONE) ---
# =====================================================================

class EstairFusionNode(Node):
    def __init__(self, labels_to_keep):
        super().__init__('estair_fusion_node')
        self.labels_to_keep = labels_to_keep
        
        self.params_manager, self.K, self.D, self.res = setup_projection(YAML_PATH)
        if not self.params_manager: raise SystemExit("Erreur Paramètres")
            
        self.bridge = CvBridge()
        self.viz_dir = create_viz_output_dir()
        
        # Buffers de capteurs
        self.buf_image = deque(maxlen=BUFFER_SIZE)
        self.buf_tof = deque(maxlen=BUFFER_SIZE)
        self.buf_pose = deque(maxlen=BUFFER_SIZE)
        
        # --- LA FILE D'ATTENTE DES TICKETS YOLO ---
        self.yolo_queue = deque() 
        
        self.global_results = []
        self.img_count = 0
        self.last_log_time = time.time()
        
        # QoS BEST EFFORT (Crucial)
        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Abonnements classiques (ils ne bloquent plus jamais)
        self.create_subscription(Image, TOPIC_IMAGE, self.cb_image, qos_profile=qos_sensor)
        self.create_subscription(PointCloud2, TOPIC_TOF, self.cb_tof, qos_profile=qos_sensor)
        self.create_subscription(PoseStamped, TOPIC_POSE, self.cb_pose, qos_profile=qos_sensor)
        self.create_subscription(Float32MultiArray, TOPIC_YOLO, self.cb_yolo, 10)
        
        # --- LE MINUTEUR (Qui va traiter les tickets sans bloquer) ---
        # Tourne 20 fois par seconde (0.05s) pour vérifier la file d'attente
        self.create_timer(0.05, self.process_yolo_queue)
        
        self.get_logger().info(f"--- FUSION (Architecture Asynchrone par Tickets) ---")

    def get_timestamp(self, h):
        return h.stamp.sec + h.stamp.nanosec * 1e-9

    def cb_image(self, msg):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            ts = self.get_timestamp(msg.header)
            self.buf_image.append((ts, img))
            self.img_count += 1
            if self.img_count % 100 == 0: 
                print(f"[RECEPTION] Image {self.img_count} chargée. (TS={ts:.2f})")
        except Exception as e: self.get_logger().error(f"Img: {e}")

    def cb_tof(self, msg):
        try:
            pts = np.array(list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)), dtype=np.float32)
            ts = self.get_timestamp(msg.header)
            self.buf_tof.append((ts, pts))
        except Exception as e: self.get_logger().error(f"Tof: {e}")

    def cb_pose(self, msg):
        p = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        o = np.array([msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w])
        ts = self.get_timestamp(msg.header)
        self.buf_pose.append((ts, (p, o)))

    def cb_yolo(self, msg):
        """ Reçoit YOLO et prend un ticket (Ne bloque jamais !) """
        d = msg.data
        if len(d) < 3: return
        count = int(d[2])
        if count == 0: return
        
        # On ajoute les données pures dans la file d'attente
        self.yolo_queue.append(d)
        ts = int(d[0]) + int(d[1])*1e-9
        print(f"[YOLO] Ticket pris pour détection à TS={ts:.2f} (File d'attente: {len(self.yolo_queue)})")

    def process_yolo_queue(self):
        """ Le Minuteur qui traite les tickets quand les buffers sont prêts """
        # Tant qu'il y a des tickets à traiter
        while self.yolo_queue:
            d = self.yolo_queue[0] # On regarde le premier ticket (sans l'enlever)
            ts_target = int(d[0]) + int(d[1])*1e-9
            
            # 1. Vérifie si on a reçu au moins une donnée de chaque capteur
            if not self.buf_image or not self.buf_tof or not self.buf_pose:
                return # On arrête et on réessaiera au prochain tour de minuteur
                
            # 2. Vérifie si les buffers ont "rattrapé" le temps de YOLO
            latest_img = self.buf_image[-1][0]
            latest_tof = self.buf_tof[-1][0]
            latest_pose = self.buf_pose[-1][0]
            
            # Si le dernier élément des buffers est toujours plus vieux que la cible de YOLO, on attend
            if latest_img < ts_target or latest_tof < ts_target or latest_pose < ts_target:
                # On limite l'affichage pour ne pas spammer la console
                if time.time() - self.last_log_time > 1.0:
                    print(f"[ATTENTE EN FOND] Le programme charge les images... (YOLO demande {ts_target:.2f}, Image actuelle {latest_img:.2f})")
                    self.last_log_time = time.time()
                return # On arrête et on verra au prochain tick
                
            # 3. Les buffers ont dépassé le temps de YOLO ! C'est le moment de traiter.
            self.yolo_queue.popleft() # On retire le ticket de la file
            
            img = self.find_closest_in_buffer(self.buf_image, ts_target)
            tof = self.find_closest_in_buffer(self.buf_tof, ts_target)
            pose = self.find_closest_in_buffer(self.buf_pose, ts_target)
            
            if img is None or tof is None or pose is None:
                print(f"[ÉCHEC] Données perdues pour YOLO à {ts_target:.2f} (Tolérance dépassée).")
                continue # On passe au ticket YOLO suivant
                
            # --- LE TRAITEMENT DE FUSION ---
            print(f"[SUCCES] Synchronisation validée pour YOLO {ts_target:.2f}. Calcul 3D en cours...")
            count = int(d[2])
            pos_d, ori_d = pose
            self.params_manager._world_to_body_tf = quaternion_to_tf_matrix(pos_d, ori_d)
            
            centers = []; hls = []
            proj_all, _ = project_tof_to_camera(self.params_manager, self.K, self.D, self.res, tof)
            
            for i in range(count):
                base = 3 + i*6
                cid = int(d[base+1])
                if cid not in self.labels_to_keep: continue
                
                x, y, w, h = d[base+2:base+6]
                sx, sy = self.res[0]/YOLO_INPUT_WIDTH, self.res[1]/YOLO_INPUT_HEIGHT
                cx, cy = int((x+w/2)*sx), int((y+h/2)*sy)
                
                pt, _, _, hl = get_tof_coords_from_yolo_pixel(self.params_manager, self.K, self.D, self.res, tof, cx, cy)
                
                if pt is not None:
                    pw = get_point_wrt_world(self.params_manager, pt, quaternion_to_tf_matrix(pos_d, ori_d))
                    self.global_results.append([pw, cid])
                    hls.append(hl)
                    print(f"   -> {LABEL_NAME_MAP.get(cid)} validé à {pw}")
                else:
                    print(f"   -> Pas de profondeur 3D @ ({cx},{cy})")
                centers.append((cx, cy, cid))
                
            fn = os.path.join(self.viz_dir, f"{int(d[0])}_{int(d[1])}.png")
            save_2d_visualization(img, fn, self.res, proj_all, centers, hls)

    def find_closest_in_buffer(self, buf, target):
        best, min_d = None, SYNC_TOLERANCE_SEC
        for ts, data in reversed(buf):
            d = abs(ts - target)
            if d < min_d: min_d = d; best = data
            if (target - ts) > SYNC_TOLERANCE_SEC: break
        return best

# =====================================================================
# --- MAIN ---
# =====================================================================

class FilterWindow(tk.Tk):
    def __init__(self):
        super().__init__(); self.title("Config")
        tk.Label(self, text="Filtres Détection").pack()
        opts = {1:{1}, 2:{2}, 3:{3}, 4:{1,2}, 5:{1,3}, 6:{2,3}, 7:{1,2,3}}
        labs = ["Humain", "Arme", "Mine", "H+A", "H+M", "A+M", "TOUT"]
        for i, txt in enumerate(labs, 1):
            tk.Button(self, text=txt, command=lambda k=i: self.s(opts[k])).pack()
    def s(self, v):
        global GLOBAL_LABELS_TO_KEEP
        GLOBAL_LABELS_TO_KEEP = v; self.destroy()
        if 3 in v: MineStrategyWindow(tk.Tk())
        
class MineStrategyWindow(tk.Toplevel):
    def __init__(self, m):
        super().__init__(m); self.m = m; self.title("Mines")
        tk.Label(self, text="Stratégie ?").pack()
        s = {1:(3.0,3), 2:(7.0,5), 3:(4.0,8)}
        t = ["Petite", "Barrage", "Dense"]
        for i, txt in enumerate(t, 1):
            tk.Button(self, text=txt, command=lambda k=i: self.s(s[k])).pack()
    def s(self, v):
        global GLOBAL_DANGER_ZONE_SIZE, GLOBAL_MIN_MINES_FOR_DANGER_ZONE
        GLOBAL_DANGER_ZONE_SIZE, GLOBAL_MIN_MINES_FOR_DANGER_ZONE = v
        self.destroy(); self.m.destroy()

def main():
    app = FilterWindow(); app.mainloop()
    if not GLOBAL_LABELS_TO_KEEP: return
    
    rclpy.init()
    node = EstairFusionNode(GLOBAL_LABELS_TO_KEEP)
    
    print("\n--- ATTENTE DONNEES (Mode Asynchrone Stable) ---")
    try: 
        # Plus besoin d'executor complexe, l'architecture règle le problème !
        rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        print("\n--- GENERATION 3D ---")
        visualize_slam_data_final(node.global_results)
        node.destroy_node(); rclpy.shutdown()

if __name__ == "__main__":
    main()
