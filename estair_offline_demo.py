import numpy as np
import yaml
import os
import sys
import matplotlib.pyplot as plt
from dataclasses import dataclass
from scipy.spatial.transform import Rotation as Rot
import open3d as o3d
import socket
import struct
import math
import pandas as pd
import laspy
import glob
import cv2
from datetime import datetime
import shutil
import tkinter as tk
from tkinter import messagebox

# =====================================================================
# --- CONFIGURATION GLOBALE ET PARAMÈTRES ---
# =====================================================================

YAML_PATH = "/home/user/workspace/droneModalAI_parameters.yaml"
SLAM_PLY_FILE = "/home/user/workspace/demo/map_voliere_finale.ply"
CUBE_SIZE = 0.2
POINT_CLOUD_COLOR = [0.7, 0.7, 0.7] # Gris pour la carte SLAM

# --- CONFIGURATION CAMÉRA ---
CAMERA_NAME = "tracking_front"

# --- Configuration UDP ---
UDP_LISTEN_IP = "0.0.0.0"
SOURCE_IP = "192.168.0.30"
UDP_PORT = 5005
FLOAT_SIZE = 4
COLUMN_COUNT = 5 # 4 (BBox) + 1 (Label) = 5

# --- MACROCONSTANTES YOLO ---
YOLO_INPUT_WIDTH = 1280
YOLO_INPUT_HEIGHT = 800

# --- SEUIL DE COHÉRENCE ---
MAX_PIXEL_DISTANCE_SQ = 40 * 40

# --------------------------------------------------------------------
# --- MAPPAGES DE COULEURS SEMANTIQUES (Labels 1, 2, 3) ---
# --------------------------------------------------------------------
LABEL_COLOR_MAP = {
    1: [1.0, 0.0, 0.0],             # 1 (Humain) -> ROUGE (RGB normalisé 3D)
    2: [0.0, 0.0, 1.0],             # 2 (Arme) -> BLEU (RGB normalisé 3D)
    3: [1.0, 0.5, 0.0]              # 3 (Feu) -> ORANGE VIF (RGB normalisé 3D)
}
DEFAULT_CUBE_COLOR = [1.0, 1.0, 1.0] # Blanc/Gris par défaut si label inconnu

# --- MAPPING POUR L'AFFICHAGE TEXTE ---
LABEL_NAME_MAP = {
    1: "Humain",
    2: "Arme",
    3: "Feu"
}
# Définition des labels numériques pour la détection
HUMAN_LABEL_ID = 1
ARM_LABEL_ID = 2
FIRE_LABEL_ID = 3

# --- COULEURS BGR (OpenCV) pour le texte 2D ---
LABEL_COLOR_MAP_BGR = {
    1: (0, 0, 255),                  # Rouge BGR (R=255)
    2: (255, 0, 0),                  # Bleu BGR (B=255)
    3: (0, 165, 255)                 # Orange BGR (pour OpenCV)
}
DEFAULT_TEXT_COLOR = (255, 255, 255) # Blanc BGR par défaut pour le texte inconnu

# --- MATRICE DE TRANSFORMATION TOF -> BODY MANUELLE (Globale pour clarté) ---
R_TOF_BODY_MANUAL = np.array([
    [1, 0, 0],
    [0, 0, -1],
    [0, -1, 0]
])
# --------------------------------------------------------------------

# --- MACROCONSTANTES DE ZONE DE DANGER ---
WALL_HEIGHT = 0.05 # Hauteur très petite du mur (5 cm)
WALL_THICKNESS = 0.1 # Épaisseur du mur (10 cm)
DANGER_COLOR = [1.0, 0.0, 0.0] # Couleur rouge vif pour la zone de danger

# --- MACROCONSTANTES ARME (Croix) ---
CROSS_ARM_WIDTH = 0.02  # Épaisseur des bras de la croix (2 cm)
CROSS_ARM_LENGTH = 0.4 # Longueur des bras de la croix (40 cm, 2x la taille du cube)

# =====================================================================
# --- VARIABLES GLOBALES DE CONTEXTE IHM ---
# =====================================================================
# Ces variables stockeront les choix de l'utilisateur pour le pipeline
GLOBAL_LABELS_TO_KEEP = set()
GLOBAL_DANGER_ZONE_SIZE = 0.0
GLOBAL_MIN_FIRES_FOR_DANGER_ZONE = 0


# =====================================================================
# CLASSES ET FONCTIONS COMMUNES ET DE GESTION DU GRAPHE
# =====================================================================

def BFS_shortest_path(graph: dict, start: str, goal: str):
    visited = []
    queue = [[start]]
    if start == goal:
        return None
    while queue:
        path = queue.pop(0)
        node = path[-1]
        if node not in visited:
            neighbours = graph.get(node, [])
            for neighbour in neighbours:
                new_path = list(path)
                new_path.append(neighbour)
                queue.append(new_path)
                if neighbour == goal:
                    return new_path
            visited.append(node)
    return None

@dataclass(frozen=True)
class ExtNode:
    body = "body"
    ground = "ground"
    imu_apps = "imu_apps"
    imu_px4 = "imu_px4"
    tracking_front = "tracking_front"
    tracking_down = "tracking_down"
    tracking_rear = "tracking_rear"
    lepton0_raw = "lepton0_raw"
    tof = "tof"
    camera_node = CAMERA_NAME
    world = "world"

class DroneModalAI_Param:
    def __init__(self, drone_param_file, world_to_body_tf=None):
        with open(drone_param_file, 'r') as f:
            data = yaml.safe_load(f)
            data = data.get("/**", {}).get("ros__parameters", {})
            self._extrinsics = data.get("extrinsics", [])
            
        self._world_to_body_tf = world_to_body_tf
        
        self._graph = {}
        for entry in self._extrinsics:
            parent = entry['parent']
            child = entry['child']
            self._add_edge(parent, child)

        if self._world_to_body_tf is not None:
            self._add_edge(ExtNode.world, ExtNode.body)
            
        if ExtNode.camera_node not in self._graph:
            self._graph[ExtNode.camera_node] = []

    def _add_edge(self, parent, child):
        if parent not in self._graph:
            self._graph[parent] = []
        if child not in self._graph:
            self._graph[child] = []
        if child not in self._graph[parent]:
            self._graph[parent].append(child)
        if parent not in self._graph[child]:
            self._graph[child].append(parent)
            
    def _tf_child_to_parent(self, child, parent):
        if self._world_to_body_tf is not None:
            if child == ExtNode.body and parent == ExtNode.world:
                return np.linalg.inv(self._world_to_body_tf)
            elif child == ExtNode.world and parent == ExtNode.body:
                return self._world_to_body_tf

        t, R = None, None
        to_inv = False
        
        for extrinsic in self._extrinsics:
            child_to_parent = extrinsic['child'] == child and extrinsic['parent'] == parent
            parent_to_child = extrinsic['parent'] == child and extrinsic['child'] == parent
            
            if child_to_parent or parent_to_child:
                t = extrinsic['T_child_wrt_parent']
                try:
                    rpy = extrinsic['RPY_parent_to_child']
                    R = Rot.from_euler('XYZ', rpy, degrees=True).as_matrix()
                except:
                    R = np.asarray(extrinsic['R_parent_to_child'])
                to_inv = parent_to_child
                break
            
        if t is None: return np.eye(4)
        
        tf = np.eye(4)
        tf[0:3,0:3]=R
        tf[0:3,3]=t
        
        if to_inv:
            tf = np.linalg.inv(tf)
        return tf
        
    def tf_A_to_B(self, node_A, node_B):
        path = BFS_shortest_path(self._graph, node_A, node_B)
        if path is None:
            return np.eye(4)
            
        tf = np.eye(4)
        for i in range(len(path)-1):
            T_segment = self._tf_child_to_parent(path[i], path[i+1])
            tf = T_segment @ tf
        return tf

# =====================================================================
# LOGIQUE DE PROJECTION ET LOCALISATION
# =====================================================================

def load_intrinsics(yaml_path, camera_name):
    with open(yaml_path, 'r') as f:
        data = yaml.safe_load(f)
    data = data.get("/**").get("ros__parameters")
    
    intrinsics = data.get("intrinsics", {}).get(camera_name, {})
    
    fx, fy, cx, cy = intrinsics.get("fx_fy_cx_cy")
    K = np.array([
        [fx, 0, cx],
        [0, fy, cy],
        [0, 0, 1]
    ])
    
    # CHARGEMENT DES COEFFICIENTS DE DISTORSION (D)
    D = np.array(intrinsics.get("distortion_coeffs"))
    
    resolution = intrinsics.get("resolution")
    return K, D, resolution # Retourne K, D, et resolution

def load_tof_cloud(tof_path):
    try:
        with laspy.open(tof_path) as las_file:
            points = las_file.read()
            x = points.x.copy()
            y = points.y.copy()
            z = points.z.copy()
            return np.vstack((x, y, z)).transpose()
    except Exception as e:
        return None

def project_tof_to_camera(drone_param_obj, K_cam, D_cam, resolution_cam, tof_points_wrt_tof):
    
    # 1. TRANSFORMATION EXTRINSÈQUE (TOF -> CAMERA)
    T_camera_wrt_tof = drone_param_obj.tf_A_to_B(ExtNode.tof, ExtNode.camera_node)
    
    N = tof_points_wrt_tof.shape[0]
    P_tof_homo = np.hstack((tof_points_wrt_tof, np.ones((N, 1)))).T

    P_cam_homo = T_camera_wrt_tof @ P_tof_homo
    P_cam_3D = P_cam_homo[0:3, :].T # Forme (N, 3) pour cv2.projectPoints
    
    # 2. MASQUE Z : Filtrer les points derrière la caméra
    z_mask = P_cam_3D[:, 2] > 1e-6
    original_indices_after_Z_filter = np.where(z_mask)[0]
    P_cam_valide = P_cam_3D[z_mask]
    
    if P_cam_valide.shape[0] == 0:
        return None, None

    # 3. PROJECTION AVEC DISTORSION (MODÈLE ÉQUIDISTANT/FISHEYE)
    R_vec = np.zeros((3, 1))
    T_vec = np.zeros((3, 1))
    
    # Utilisation de cv2.fisheye.projectPoints pour le modèle équidistant (avec R et T nuls)
    projected_points_distorted, _ = cv2.fisheye.projectPoints(
        P_cam_valide[:, np.newaxis], 
        R_vec, 
        T_vec, 
        K_cam, 
        D_cam
    )
    
    # Reformatage en (N, 2)
    u_v_pixel = projected_points_distorted.squeeze()

    width, height = resolution_cam
    u = u_v_pixel[:, 0]
    v = u_v_pixel[:, 1]
    
    # 4. FILTRE DE CADRAGE
    in_bounds_mask = (u >= 0) & (u < width) & (v >= 0) & (v < height)
    
    final_pixels = u_v_pixel[in_bounds_mask, :].astype(int)
    final_indices = original_indices_after_Z_filter[in_bounds_mask]
    
    return final_pixels, final_indices

def get_tof_coords_from_yolo_pixel(params_manager, K_cam, D_cam, resolution_cam, tof_points, u_yolo, v_yolo):
    global MAX_PIXEL_DISTANCE_SQ
    
    tof_coords = None
    
    # MISE À JOUR : Appel avec les coefficients de distorsion D_cam
    projected_pixels, final_indices = project_tof_to_camera(
        params_manager, K_cam, D_cam, resolution_cam, tof_points
    )
    
    if projected_pixels is None:
        return None, None, None, None

    target_pixel = np.array([u_yolo, v_yolo])
        
    distances_sq = np.sum((projected_pixels - target_pixel)**2, axis=1)
    nearest_index_in_proj = np.argmin(distances_sq)
    min_distance_sq = distances_sq[nearest_index_in_proj]
    
    # VÉRIFICATION DE COHÉRENCE AVEC LE SEUIL MAX
    if min_distance_sq > MAX_PIXEL_DISTANCE_SQ:
        max_dist_px = np.sqrt(MAX_PIXEL_DISTANCE_SQ)
        current_dist_px = np.sqrt(min_distance_sq)
        return None, projected_pixels, None, None
        
    u_nearest, v_nearest = projected_pixels[nearest_index_in_proj]
    original_point_index = final_indices[nearest_index_in_proj]
    tof_coords = tof_points[original_point_index]
    
    # --- AJUSTEMENT PERSONNEL: Interversion des coordonnées X et Z ---
    tof_coords[0], tof_coords[2] = tof_coords[2], tof_coords[0]
    # -----------------------------------------------------------------

    return tof_coords, projected_pixels, (u_nearest, v_nearest), (u_nearest, v_nearest)


def setup_projection(yaml_path):
    if not os.path.exists(yaml_path):
        
        simulated_yaml_content = """
/
  ros__parameters:
    name: "ModalAI Drone"
    extrinsics:
      - parent: "body"
        child: "tracking_front"
        T_child_wrt_parent: [0.0303, -0.0057, -0.0116]
        RPY_parent_to_child: [0., 0., 90.]
      - parent: "body"
        child: "tof"
        T_child_wrt_parent: [0.0695, 0.0096, -0.008]
        RPY_parent_to_child: [0., 90., 180.]
    intrinsics:
      tracking_front:
        fx_fy_cx_cy: [461.9, 461.7, 630.5, 405.7]
        distortion_coeffs: [0.06061758451858641, 0.034423550404524335, -0.0495263982046213, 0.02352280274674452]
        resolution: [1280, 800]
"""
        try:
            with open(yaml_path, 'w') as f: f.write(simulated_yaml_content)
        except Exception as e:
            print(f"Erreur lors de la création du fichier YAML simulé: {e}")

    try:
        K_cam, D_cam, resolution_cam = load_intrinsics(yaml_path, CAMERA_NAME) # Appel mis à jour
        params_manager = DroneModalAI_Param(drone_param_file=yaml_path)
        return params_manager, K_cam, D_cam, resolution_cam # Retour mis à jour
    except Exception as e:
        print(f"Erreur lors du chargement des paramètres ou de l'initialisation: {e}", file=sys.stderr)
        return None, None, None, None


# =====================================================================
# LOGIQUE DE LOCALISATION GLOBALE
# =====================================================================

def quaternion_to_tf_matrix(position, orientation):
    """
    Convertit la position et l'orientation (quaternion) du corps du drone en une matrice
    de transformation 4x4 T_world_wrt_body.

    Applique la correction pour inverser l'axe Z de la position.
    """
    R_matrix = Rot.from_quat(orientation).as_matrix()
    T_world_wrt_body = np.eye(4)
    T_world_wrt_body[0:3, 0:3] = R_matrix
    
    # --- CORRECTION Z : Inverser la coordonnée Z de la position ---
    corrected_position = position.copy()
    corrected_position[2] = -position[2]
    # -----------------------------------------------------------------
    
    T_world_wrt_body[0:3, 3] = corrected_position
    return T_world_wrt_body

def get_point_wrt_world(drone_param_obj, P_tof_point, T_body_wrt_world_tf):
    global R_TOF_BODY_MANUAL
    
    # --- 1. Construction manuelle de T_Body <- ToF (T_tof_body) ---
    T_tof_body = np.eye(4)
    T_tof_body[:3, :3] = R_TOF_BODY_MANUAL
    T_tof_body[:3, 3] = np.array([0.0, 0.0, 0.0]) # Translation nulle
    
    # --- 2. Composition: T_World <- ToF = T_World <- Body @ T_Body <- ToF ---
    T_world_wrt_tof = T_body_wrt_world_tf @ T_tof_body

    # --- 3. Transformation du point ---
    P_tof_homo = np.append(P_tof_point, 1.0)
    P_world_homo = T_world_wrt_tof @ P_tof_homo
    
    return P_world_homo[:3]

# =====================================================================
# LOGIQUE UDP SÉQUENTIELLE ET VISUALISATION
# =====================================================================

def create_viz_output_dir():
    output_base_dir = "./visualisation"
    
    now = datetime.now()
    timestamp_lisible = now.strftime("%Y_%m_%d_%H_%M_%S")
    # Le dossier spécifique à la session sera dans ./visualisation/
    viz_dir = os.path.join(output_base_dir, f'viz_2d_output_{timestamp_lisible}')
    
    try:
        os.makedirs(viz_dir, exist_ok=True)
        print(f"Répertoire de visualisation 2D créé : {viz_dir}")
        return viz_dir
    except Exception as e:
        print(f"ERREUR: Impossible de créer le répertoire : {e}", file=sys.stderr)
        return None

def save_2d_visualization(img_path_in, img_filepath_out, resolution_cam, projected_points, center_pixels_with_labels, highlighted_pixels):
    global LABEL_NAME_MAP, LABEL_COLOR_MAP_BGR, DEFAULT_TEXT_COLOR
    width, height = resolution_cam
    
    # CHARGEMENT DE L'IMAGE DE LA CAMÉRA RÉELLE
    try:
        img_bgr = cv2.imread(img_path_in)
        if img_bgr is None:
            img_bgr = np.zeros((height, width, 3), dtype=np.uint8)
    except Exception as e:
        img_bgr = np.zeros((height, width, 3), dtype=np.uint8)
        
    # CORRECTION DE L'ERREUR D'INDEXATION : Assure que le tableau de points projetés est 2D vide s'il n'y a rien.
    if projected_points is None or projected_points.ndim == 1 and projected_points.size == 0:
        projected_points = np.empty((0, 2), dtype=np.int32)
    
    # 1. Afficher TOUS les points TOF projetés en ROUGE [0, 0, 255]
    if projected_points.size > 0:
        y_proj = np.clip(projected_points[:, 1], 0, height - 1)
        x_proj = np.clip(projected_points[:, 0], 0, width - 1)
        
        valid_coords = (x_proj >= 0) & (x_proj < width) & (y_proj >= 0) & (y_proj < height)
        x_proj_valid = x_proj[valid_coords].astype(int)
        y_proj_valid = y_proj[valid_coords].astype(int)
        
        if len(x_proj_valid) > 0:
              img_bgr[y_proj_valid, x_proj_valid] = [0, 0, 255]

    # 2. Afficher les points TOF les plus proches (Highlight) en VERT [0, 255, 0]
    if highlighted_pixels is not None and len(highlighted_pixels) > 0:
        for x, y in highlighted_pixels:
            # Utilisation d'une petite croix VERT pour plus de clarté
            cv2.line(img_bgr, (x - 4, y), (x + 4, y), (0, 255, 0), 2)
            cv2.line(img_bgr, (x, y - 4), (x, y + 4), (0, 255, 0), 2)


    # 3. Afficher TOUS les pixels cibles YOLO en BLEU [255, 0, 0] AVEC TEXTE
    if center_pixels_with_labels is not None:
        for u_yolo, v_yolo, label in center_pixels_with_labels:
            # Petit carré BLEU
            cv2.rectangle(img_bgr, (u_yolo - 3, v_yolo - 3), (u_yolo + 4, v_yolo + 4), [255, 0, 0], -1)

            # Ajout du texte du label 
            label_text = LABEL_NAME_MAP.get(label, f"Label {label}")
            display_text = f"{label_text} ({label})"  
            
            # --- Récupération de la couleur BGR sémantique ---
            text_color_bgr = LABEL_COLOR_MAP_BGR.get(label, DEFAULT_TEXT_COLOR)
            
            cv2.putText(img_bgr, display_text, (u_yolo + 8, v_yolo + 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, text_color_bgr, 1, cv2.LINE_AA)

    # 4. Sauvegarde
    try:
        cv2.imwrite(img_filepath_out, img_bgr)
        print(f"  [VIZ] Sauvegarde 2D : {os.path.basename(img_filepath_out)}")
        return True
    except Exception as e:
        print(f"ERREUR lors de la sauvegarde de la visualisation 2D: {e}", file=sys.stderr)
        return False

def receive_yolo_bbox_once(ip, port, source_ip, float_size, column_count, labels_to_keep: set):
    """
    Tente de recevoir un paquet UDP YOLO. L'appel est bloquant sans timeout.
    """
    print(f"  [UDP] Blocage en attente INDÉFINIMENT de la BBox pour la trame...")
    
    sock = None
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind((ip, port))
        
        data, addr = sock.recvfrom(65536) # Ceci est désormais strictement bloquant
        sock.close()
    
    except socket.error as e:
        print(f"ERREUR UDP : Impossible de lier ou de recevoir. Erreur: {e}", file=sys.stderr)
        if sock: sock.close()
        return None
    except KeyboardInterrupt:
        print("\nArrêt du pipeline par l'utilisateur.")
        if sock: sock.close()
        return None
    except Exception as e:
        print(f"ERREUR INCONNUE lors de la réception UDP : {e}", file=sys.stderr)
        if sock: sock.close()
        return None

    if addr[0] != source_ip:
        print(f"ATTENTION: Paquet ignoré de l'adresse source {addr[0]}. Attendu: {source_ip}")
        return np.array([])
    
    data_len = len(data)
    
    if data_len % float_size != 0 or (data_len // float_size) % column_count != 0:
          print(f"ERREUR: Taille reçue ({data_len} octets), format YOLO incorrect.")
          return np.array([])

    float_count = data_len // float_size
    DATA_FORMAT = f'<{float_count}f'
    unpacked_data = struct.unpack(DATA_FORMAT, data)
    
    bboxes_array = np.array(unpacked_data).reshape(-1, column_count)
    
    # 1. FILTRAGE DES LIGNES DE ZÉROS
    is_zero_row = np.all(np.isclose(bboxes_array[:, :4], 0.0, atol=1e-9), axis=1)
    valid_bboxes = bboxes_array[~is_zero_row]

    if valid_bboxes.size == 0:
        if len(bboxes_array) > 0:
            print("  [UDP] Paquet reçu, mais il ne contenait que des détections nulles (0, 0, 0, 0).")
        return np.array([])

    # 2. FILTRAGE SÉLECTIF SELON LE CHOIX DE L'UTILISATEUR
    current_labels = valid_bboxes[:, 4].astype(int)
    filter_mask = np.isin(current_labels, list(labels_to_keep))
    
    filtered_bboxes = valid_bboxes[filter_mask]

    if filtered_bboxes.size > 0 and filtered_bboxes.shape[0] < valid_bboxes.shape[0]:
        print(f"  [FILTRE] {valid_bboxes.shape[0] - filtered_bboxes.shape[0]} détections éliminées (Labels non désirés).")

    return filtered_bboxes

def compute_centers(bboxes: np.ndarray, resolution_cam):
    global YOLO_INPUT_WIDTH, YOLO_INPUT_HEIGHT
    
    # SEULEMENT LES 4 PREMIÈRES COLONNES SONT LES BBOX
    x_tl, y_tl, width, height = bboxes[:, 0], bboxes[:, 1], bboxes[:, 2], bboxes[:, 3]
    
    xc_yolo = x_tl + width / 2
    yc_yolo = y_tl + height / 2
    
    cam_width, cam_height = resolution_cam
    scale_x = cam_width / YOLO_INPUT_WIDTH
    scale_y = cam_height / YOLO_INPUT_HEIGHT
    
    xc_native = xc_yolo * scale_x
    yc_native = yc_yolo * scale_y
    
    # Nous retournons les coordonnées du centre
    return np.vstack((xc_native, yc_native)).T.astype(int)

# --- NOUVELLE FONCTION POUR L'AFFICHAGE DU RÉCAPITULATIF ---
def print_localization_summary(world_positions_with_labels):
    global LABEL_NAME_MAP
    
    if not world_positions_with_labels:
        print("\n[RÉCAPITULATIF] Aucune position n'a été localisée dans le repère World.")
        return

    # Regrouper les positions par label
    grouped_results = {}
    for position, label in world_positions_with_labels:
        name = LABEL_NAME_MAP.get(label, f"Label Inconnu ({label})")
        if name not in grouped_results:
            grouped_results[name] = []
            
        # Formatage des coordonnées (X, Y, Z)
        coord_str = f"({position[0]:.4f}, {position[1]:.4f}, {position[2]:.4f} m)"
        grouped_results[name].append(coord_str)
        
    print("\n=========================================================")
    print(" RECAPITULATIF DE LA LOCALISATION GLOBALE 3D")
    print("=========================================================")

    # Afficher le résumé pour chaque catégorie connue (dans l'ordre du mapping)
    known_labels = {k: LABEL_NAME_MAP.get(k, f"Label {k}") for k in sorted(LABEL_NAME_MAP.keys())}

    for label_id, label_name in known_labels.items():
        positions = grouped_results.pop(label_name, [])
        if positions:
            print(f"> {label_name} ({len(positions)} détecté{'s' if len(positions)>1 else ''}):")
            for pos_str in positions:
                print(f"    - {pos_str}")
        else:
            print(f"    [--] {label_name}: Aucune détection.")
            
    # Afficher les labels inconnus (s'il en reste dans grouped_results)
    if grouped_results:
        print("\nCategories Inconnues :")
        for name, positions in grouped_results.items():
            print(f"> {name} ({len(positions)} détectés):")
            for pos_str in positions:
                print(f"    - {pos_str}")
        
    print("=========================================================")


# =====================================================================
# --- LOGIQUE D'ANALYSE DE REGROUPEMENT DE DANGER ---
# =====================================================================

def find_fire_clusters(world_positions_with_labels, zone_size, min_fires):
    """
    Identifie les centres des zones carrées (zone_size x zone_size) contenant au moins min_fires
    du type FIRE_LABEL_ID.
    Retourne une liste de centres de zones [x_center, y_center].
    """
    fire_positions = [pos[:2] for pos, label in world_positions_with_labels if label == FIRE_LABEL_ID]
    if len(fire_positions) < min_fires:
        return []

    fire_coords = np.array(fire_positions) # (N, 2)
    danger_zone_centers = []
    processed_fire_indices = set()
    
    # Parcours des feux pour trouver les clusters
    for i in range(len(fire_coords)):
        if i in processed_fire_indices:
            continue
            
        # Centre de la zone basé sur le feu actuel (i)
        center_x = fire_coords[i, 0]
        center_y = fire_coords[i, 1]
        
        # Définir les limites de la zone (carré centré autour de (center_x, center_y))
        min_x = center_x - zone_size / 2
        max_x = center_x + zone_size / 2
        min_y = center_y - zone_size / 2
        max_y = center_y + zone_size / 2
        
        # Trouver tous les feux dans cette zone
        fires_in_cluster = []
        indices_in_cluster = []
        for j in range(len(fire_coords)):
            x, y = fire_coords[j]
            if min_x <= x <= max_x and min_y <= y <= max_y:
                fires_in_cluster.append((x, y))
                indices_in_cluster.append(j)

        if len(fires_in_cluster) >= min_fires:
            # Si un cluster est trouvé, utiliser le centre géométrique de tous les feux trouvés
            cluster_coords = np.array(fires_in_cluster)
            final_center_x = np.mean(cluster_coords[:, 0])
            final_center_y = np.mean(cluster_coords[:, 1])
            
            # Ajouter le nouveau centre (si non déjà ajouté, avec une tolérance pour les doublons)
            is_duplicate = False
            for dx, dy in danger_zone_centers:
                if np.linalg.norm(np.array([final_center_x, final_center_y]) - np.array([dx, dy])) < zone_size / 4:
                    is_duplicate = True
                    break
            
            if not is_duplicate:
                danger_zone_centers.append((final_center_x, final_center_y))
                # Marquer les feux inclus comme traités pour éviter de les re-centrer
                for idx in indices_in_cluster:
                    processed_fire_indices.add(idx)

    print(f"Analyse de cluster: {len(danger_zone_centers)} zone(s) de danger de feu identifiée(s).")
    return danger_zone_centers

def create_danger_zone_meshes(danger_zone_centers, zone_size, wall_height, wall_thickness, color):
    """
    Génère les maillages Open3D (murs et sol rouge) pour chaque zone de danger.
    """
    meshes = []
    half_size = zone_size / 2
    half_thickness = wall_thickness / 2
    floor_z_offset = -0.001 # Léger offset pour le sol

    for cx, cy in danger_zone_centers:
        # 1. Création de la zone au sol (boîte très plate)
        # Dimensions de la boîte: zone_size x zone_size x 0.001
        floor_mesh = o3d.geometry.TriangleMesh.create_box(
            width=zone_size, height=zone_size, depth=0.001
        )
        floor_mesh.paint_uniform_color(color)
        
        # Position de départ du coin (x_min, y_min, z=0)
        floor_start_position = np.array([cx - half_size, cy - half_size, floor_z_offset])
        floor_mesh.translate(floor_start_position)
        meshes.append(floor_mesh)
        
        # 2. Création des 4 murs (boîtes fines)
        
        # Dimensions des murs : Longueur (zone_size), Épaisseur (wall_thickness), Hauteur (wall_height)
        wall_dimensions = [
            (zone_size + wall_thickness, wall_thickness, wall_height), # Mur X1/X2 (Longueur sur X)
            (wall_thickness, zone_size + wall_thickness, wall_height) # Mur Y1/Y2 (Longueur sur Y)
        ]
        
        # Positions centrales des murs
        wall_centers = [
            # Murs Longueur X
            (cx, cy + half_size + half_thickness), # Mur Y-Max
            (cx, cy - half_size - half_thickness), # Mur Y-Min
            # Murs Longueur Y
            (cx + half_size + half_thickness, cy), # Mur X-Max
            (cx - half_size - half_thickness, cy)  # Mur X-Min
        ]

        # Indices de dimension
        dim_indices = [0, 0, 1, 1] 
        
        for i in range(4):
            dim_idx = dim_indices[i]
            x_dim, y_dim, z_dim = wall_dimensions[dim_idx]
            wall_cx, wall_cy = wall_centers[i]
            
            wall_mesh = o3d.geometry.TriangleMesh.create_box(width=x_dim, height=y_dim, depth=z_dim)
            wall_mesh.paint_uniform_color(color)
            
            # Calculer la position d'origine (coin inférieur 'avant-gauche') pour la translation
            wall_start_position = np.array([
                wall_cx - x_dim / 2, 
                wall_cy - y_dim / 2, 
                wall_height / 2 
            ])
            
            wall_mesh.translate(wall_start_position)
            meshes.append(wall_mesh)
            
    print(f"Généré {len(meshes)} maillages (sol + murs) pour les zones de danger.")
    return meshes

def create_cross_mesh(center_wrt_world, arm_length, arm_width, color):
    """
    Crée un maillage en forme de croix à partir de deux boîtes fines croisées,
    centré sur la position corrigée de l'arme.
    """
    final_center = center_wrt_world.copy()
    
    # 2. Bras A (longueur sur X)
    mesh_A = o3d.geometry.TriangleMesh.create_box(width=arm_length, height=arm_width, depth=arm_width)
    
    # 3. Bras B (longueur sur Y)
    mesh_B = o3d.geometry.TriangleMesh.create_box(width=arm_width, height=arm_length, depth=arm_width)
    
    translation_A = np.array([arm_length / 2, arm_width / 2, arm_width / 2])
    translation_B = np.array([arm_width / 2, arm_length / 2, arm_width / 2])
    
    mesh_A.translate(final_center - translation_A)
    mesh_B.translate(final_center - translation_B)
    
    # Combinaison et coloration
    cross_mesh = mesh_A + mesh_B
    cross_mesh.paint_uniform_color(color)
    
    return cross_mesh

def is_point_in_danger_zone(point_xy, danger_zone_centers, zone_size):
    """
    Vérifie si un point (x, y) est contenu dans l'une des zones de danger
    (carré de zone_size x zone_size centré sur cx, cy).
    """
    half_size = zone_size / 2
    x, y = point_xy
    
    for cx, cy in danger_zone_centers:
        min_x = cx - half_size
        max_x = cx + half_size
        min_y = cy - half_size
        max_y = cy + half_size
        
        if min_x <= x <= max_x and min_y <= y <= max_y:
            return True
    return False


# =====================================================================
# --- visualize_slam_data : FUSION DE MAILLAGES SOLIDES ---
# =====================================================================

def visualize_slam_data(ply_path, world_positions_with_labels, cube_size, map_mesh_color, danger_zone_size, min_fires_for_danger_zone, **kwargs):
    """
    Crée la visualisation 3D Open3D.
    """
    global WALL_HEIGHT, WALL_THICKNESS, DANGER_COLOR, ARM_LABEL_ID, CROSS_ARM_LENGTH, CROSS_ARM_WIDTH, FIRE_LABEL_ID
    
    if len(world_positions_with_labels) == 0:
        print("AUCUN point localisé en 3D à visualiser.")
        return
        
    geometries_to_draw = []
    combined_mesh_final = o3d.geometry.TriangleMesh() 
    
    # 1. Chargement de la carte SLAM originale
    map_mesh_exists = False
    if os.path.exists(ply_path):
        try:
            map_mesh = o3d.io.read_triangle_mesh(ply_path) 
            if map_mesh.has_triangles():
                map_mesh.paint_uniform_color(map_mesh_color)
                map_mesh.compute_vertex_normals()
                combined_mesh_final += map_mesh 
                geometries_to_draw.append(map_mesh)
                map_mesh_exists = True
                print(f"Chargé le maillage SLAM original : {len(map_mesh.triangles)} triangles et coloré en gris.")
            else:
                 print(f"ATTENTION : Fichier SLAM PLY ({ply_path}) n'est pas un maillage valide (pas de triangles).")
        except Exception as e:
            print(f"ERREUR lors de la lecture du fichier PLY SLAM en tant que maillage : {e}")
            
    if not map_mesh_exists:
        print("ATTENTION : La carte SLAM ne peut pas être chargée comme un maillage ou n'existe pas. Exportation seulement des objets/zones.")

    # 2. Détermination des zones de danger du feu (pour la logique d'arme)
    fire_detection_is_active = danger_zone_size > 0 and min_fires_for_danger_zone > 0
    fire_labels_present = any(label == FIRE_LABEL_ID for _, label in world_positions_with_labels)
    
    danger_zone_centers = []
    if fire_detection_is_active and fire_labels_present:
        danger_zone_centers = find_fire_clusters(world_positions_with_labels, danger_zone_size, min_fires_for_danger_zone)

    # 3. Ajout des objets de localisation (Cubes/Croix)
    for world_position, label in world_positions_with_labels:
        cube_color = LABEL_COLOR_MAP.get(label, DEFAULT_CUBE_COLOR)
        
        # CORRECTION Z (Z_SLAM = -Z_NED)
        corrected_world_position = world_position.copy()
        corrected_world_position[2] = -corrected_world_position[2]
        
        mesh_to_add = None

        if label == ARM_LABEL_ID:
            # LOGIQUE SPÉCIFIQUE À L'ARME (Label 2)
            is_dangerous = len(danger_zone_centers) > 0 and is_point_in_danger_zone(world_position[:2], danger_zone_centers, danger_zone_size)
            
            if is_dangerous:
                # Créer une CROIX pour une arme non récupérable (dans zone de feu)
                mesh_to_add = create_cross_mesh(corrected_world_position, CROSS_ARM_LENGTH, CROSS_ARM_WIDTH, cube_color)
                print(f"  -> Arme à {world_position[:2].round(2)} est **DANGEREUSE** (Croix dans zone de feu).")
            else:
                # Créer un CUBE pour une arme récupérable (hors zone de feu)
                cube = o3d.geometry.TriangleMesh.create_box(width=cube_size, height=cube_size, depth=cube_size)
                translation_offset = np.array([cube_size / 2, cube_size / 2, cube_size / 2])
                center_position = corrected_world_position - translation_offset
                cube.translate(center_position)
                cube.paint_uniform_color(cube_color)
                mesh_to_add = cube
                print(f"  -> Arme à {world_position[:2].round(2)} est **SÛRE** (Cube).")
            
        else:
            # Autres objets (Humain/Feu) -> Toujours un cube
            cube = o3d.geometry.TriangleMesh.create_box(width=cube_size, height=cube_size, depth=cube_size)
            translation_offset = np.array([cube_size / 2, cube_size / 2, cube_size / 2])
            center_position = corrected_world_position - translation_offset
            cube.translate(center_position)
            cube.paint_uniform_color(cube_color)
            mesh_to_add = cube
            
        if mesh_to_add:
            geometries_to_draw.append(mesh_to_add)
            combined_mesh_final += mesh_to_add

    print(f"Total de {len(world_positions_with_labels)} objets de localisation (cubes/croix) ajoutés au maillage combiné.")

    # 4. Ajout des zones de danger
    if danger_zone_centers:
        danger_meshes = create_danger_zone_meshes(
            danger_zone_centers, danger_zone_size, WALL_HEIGHT, WALL_THICKNESS, DANGER_COLOR
        )
        for mesh in danger_meshes:
            geometries_to_draw.append(mesh)
            combined_mesh_final += mesh # Ajouter au maillage composite
    elif fire_detection_is_active:
        print("Aucune zone de danger (feu) n'a été identifiée selon les critères choisis.")

    # --- AFFICHAGE DU RÉCAPITULATIF ---
    print_localization_summary(world_positions_with_labels)

    # 5. Exportation du maillage combiné
    output_base_dir = "./annotations" 
    
    os.makedirs(output_base_dir, exist_ok=True)
    
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    mesh_output_file = os.path.join(output_base_dir, f"localized_COMPOSITE_MESH_{timestamp}.ply")
    
    if combined_mesh_final.has_triangles() and o3d.io.write_triangle_mesh(mesh_output_file, combined_mesh_final, write_ascii=True):
        print(f"\nEXPORTATION MESH TERMINÉE : Carte SLAM + Objets (Cubes/Croix) + Zones de Danger enregistrés en UN SEUL maillage solide à {mesh_output_file}")
    else:
        print("\nATTENTION : Exportation MESH combinée échouée. Vérifiez si la carte SLAM d'entrée et/ou les objets/zones contiennent des faces.")

    # 6. Affichage final
    origin_sphere = o3d.geometry.TriangleMesh.create_sphere(radius=cube_size / 3)
    origin_sphere.translate(np.array([0, 0, 0]))
    origin_sphere.paint_uniform_color([0.0, 0.0, 1.0])
    geometries_to_draw.append(origin_sphere)
    
    o3d.visualization.draw_geometries(geometries_to_draw,
                                      window_name="Carte SLAM avec points de localisation (Cubes Sémantiques, Croix et Zones de Danger)")


# =====================================================================
# --- CLASSES IHM TKINTER ---
# =====================================================================

class FireIntensityWindow(tk.Toplevel):
    """
    Fenêtre interactive pour choisir l'intensité du feu.
    """
    def __init__(self, master):
        super().__init__(master)
        self.title("Étape 2/2 : Intensité du feu")
        self.geometry("500x300")
        self.protocol("WM_DELETE_WINDOW", self.on_closing_prevent) # Empêche la fermeture avant le choix
        self.config(padx=10, pady=10)

        self.STRATEGIES = {
            1: {"name": "Feu léger (Petits foyers dispersés)", "size": 3.0, "min_fires": 3},
            2: {"name": "Feu moyen (Zone de brasier étendue)", "size": 5.0, "min_fires": 5},
            3: {"name": "Feu intense (Mur de flammes dense)", "size": 7.0, "min_fires": 8}
        }
        
        tk.Label(self, text="Quelle est l'intensité du feu dans la zone ?", 
                 font=('Helvetica', 12, 'bold')).pack(pady=10)

        for key, val in self.STRATEGIES.items():
            desc = f"{val['name']} ({val['min_fires']} foyers / {val['size']}m²)"
            tk.Button(self, text=f"{key}. {desc}", 
                      command=lambda k=key: self.select_strategy(k),
                      width=45, height=2, bg='orange').pack(pady=5)
            
    def on_closing_prevent(self):
        messagebox.showwarning("Attention", "Vous devez choisir une intensité pour continuer ou quitter l'application.")

    def select_strategy(self, choice_key):
        global GLOBAL_DANGER_ZONE_SIZE, GLOBAL_MIN_FIRES_FOR_DANGER_ZONE
        
        strategy = self.STRATEGIES[choice_key]
        GLOBAL_DANGER_ZONE_SIZE = strategy['size']
        GLOBAL_MIN_FIRES_FOR_DANGER_ZONE = strategy['min_fires']
        
        print(f"\n[IHM] Intensité de feu choisie : {strategy['name']}. DANGER_ZONE_SIZE={GLOBAL_DANGER_ZONE_SIZE}, MIN_FIRES_FOR_DANGER_ZONE={GLOBAL_MIN_FIRES_FOR_DANGER_ZONE}")
        self.destroy()
        self.master.start_pipeline() # Lancer le pipeline après ce choix

class FilterWindow(tk.Tk):
    """
    Fenêtre interactive principale pour choisir le filtre de détection.
    """
    def __init__(self):
        super().__init__()
        self.title("Démarrage du Pipeline d'Analyse Drone")
        self.geometry("500x450")
        self.protocol("WM_DELETE_WINDOW", self.quit) # Permet de quitter normalement
        self.config(padx=10, pady=10)

        self.LABELS_MAP = {
            1: {HUMAN_LABEL_ID},
            2: {ARM_LABEL_ID},
            3: {FIRE_LABEL_ID},
            4: {HUMAN_LABEL_ID, ARM_LABEL_ID},
            5: {HUMAN_LABEL_ID, FIRE_LABEL_ID},
            6: {ARM_LABEL_ID, FIRE_LABEL_ID},
            7: {HUMAN_LABEL_ID, ARM_LABEL_ID, FIRE_LABEL_ID}
        }
        
        tk.Label(self, text="Étape 1/2 : Quel type de détection voulez-vous effectuer ?", 
                 font=('Helvetica', 14, 'bold')).pack(pady=10)

        self.options_display = {
            1: "Humain Seul (Label 1)",
            2: "Arme Seule (Label 2)",
            3: "Feu Seul (Label 3)",
            4: "Humain et Arme (1, 2)",
            5: "Humain et Feu (1, 3)",
            6: "Arme et Feu (2, 3)",
            7: "TOUT (1, 2, 3)"
        }

        for key, name in self.options_display.items():
            tk.Button(self, text=f"{key}. {name}", 
                      command=lambda k=key: self.select_filter(k),
                      width=40, height=2, bg='lightblue').pack(pady=3)

    def select_filter(self, choice_key):
        global GLOBAL_LABELS_TO_KEEP, FIRE_LABEL_ID
        
        labels_to_keep = self.LABELS_MAP[choice_key]
        GLOBAL_LABELS_TO_KEEP = labels_to_keep

        print(f"\n[IHM] Filtre de détection choisi: {self.options_display[choice_key]}. Labels conservés: {sorted(list(labels_to_keep))}")
        
        self.withdraw() # Cache la fenêtre de filtre

        if FIRE_LABEL_ID in labels_to_keep:
            # Passe à l'étape 2 : Choix de l'intensité du feu
            FireIntensityWindow(self)
        else:
            # Feu non inclus, désactiver l'analyse de danger et lancer directement le pipeline
            global GLOBAL_DANGER_ZONE_SIZE, GLOBAL_MIN_FIRES_FOR_DANGER_ZONE
            GLOBAL_DANGER_ZONE_SIZE = 0.0
            GLOBAL_MIN_FIRES_FOR_DANGER_ZONE = 0
            print("[IHM] Analyse de danger de feu désactivée (Feux non sélectionnés).")
            self.start_pipeline()
            
    def start_pipeline(self):
        """ Démarre la logique principale du script après toutes les sélections IHM. """
        self.quit() # Sort de la boucle principale Tkinter, permettant au code ci-dessous de s'exécuter


# =====================================================================
# --- BOUCLE PRINCIPALE EN MODE FLUX SYNCHRONISÉ (CORRIGÉ) ---
# =====================================================================

def run_synchronized_pipeline(sync_csv_path, labels_to_keep: set, danger_zone_size, min_fires_for_danger_zone):
    
    # 0. Initialisation générale
    params_manager, K_cam, D_cam, resolution_cam = setup_projection(YAML_PATH)
    if params_manager is None:
        return
        
    try:
        sync_df = pd.read_csv(sync_csv_path)
    except Exception as e:
        print(f"ERREUR: Impossible de charger le fichier de synchronisation {sync_csv_path}. {e}")
        return
        
    print(f"Chargé {len(sync_df)} trames synchronisées pour le traitement.")
    
    # all_world_positions_localized stocke maintenant [position, label]
    all_world_positions_localized = []
    
    # CRÉATION DU RÉPERTOIRE DE VISUALISATION 2D
    viz_2d_dir = create_viz_output_dir()
    if viz_2d_dir is None:
        return

    print("\n=========================================================")
    print(f" DEBUT DE LA BOUCLE DE LOCALISATION (ATTENTE UDP / {len(sync_df)} FRAMES CSV)")
    print("=========================================================")

    current_index = 0
    
    # 1. BOUCLE PRINCIPALE PILOTÉE PAR LA RÉCEPTION UDP
    while True:
        
        # --- VÉRIFICATION DE LA FIN DU FLUX CSV ---
        if current_index >= len(sync_df):
             print("\nFin du CSV de synchronisation. Arrêt.")
             break
        
        # 1.1. BLOQUER ET ATTENDRE LE PROCHAIN PAQUET YOLO (SANS TIMEOUT)
        bboxes_current_frame = receive_yolo_bbox_once(
            UDP_LISTEN_IP, UDP_PORT, SOURCE_IP, FLOAT_SIZE, COLUMN_COUNT, labels_to_keep
        )
        
        if bboxes_current_frame is None:
            break
            
        # 1.2. AVANCER D'UNE LIGNE CSV UNIQUEMENT APRES LA RECEPTION UDP
        row = sync_df.iloc[current_index]
        index = current_index
        
        ts_ns = row['timestamp_image_full_ns']
        ts_s = ts_ns / 1_000_000_000
        img_path_in = row['path_image']
        
        print(f"\n--- T={ts_s:.6f} (Image #{index+1}/{len(sync_df)}) ---")
        
        # 1.3. LIRE LES DONNÉES DU TRIPLET (7 DoF Pose + TOF Path)
        position = row[['pose_x', 'pose_y', 'pose_z']].values.astype(float)
        orientation = row[['pose_qx', 'pose_qy', 'pose_qz', 'pose_qw']].values.astype(float)
        tof_points = load_tof_cloud(row['path_tof'])
        
        current_index += 1
        
        if tof_points is None:
            print(f" -> ERREUR: Impossible de lire le point cloud TOF pour cette trame. Ignoré.")
            continue
            
        T_body_wrt_world_tf = quaternion_to_tf_matrix(position, orientation)
        params_manager._world_to_body_tf = T_body_wrt_world_tf
        
        all_projected_points_per_frame, _ = project_tof_to_camera(
            params_manager, K_cam, D_cam, resolution_cam, tof_points
        )
        
        # 1.4. VÉRIFICATION DES DÉTECTIONS REÇUES
        if bboxes_current_frame.size == 0:
            print(" -> Détection nulle après filtrage. Poursuite vers la trame suivante.")
            
            filename = os.path.join(viz_2d_dir, f"{ts_ns}.png")
            save_2d_visualization(
                img_path_in,
                filename,
                resolution_cam,
                all_projected_points_per_frame,
                [], # Center pixels (empty)
                []  # Highlighted pixels (empty)
            )
            continue
            
        print(f" -> Réçu {len(bboxes_current_frame)} BBox(es) YOLO valides (après filtre).")
        
        # 1.5. PRÉPARATION YOLO
        center_pixels_native = compute_centers(bboxes_current_frame[:, :4], resolution_cam)
        detection_labels = bboxes_current_frame[:, 4].astype(int)
        
        center_pixels_with_labels = []
        for (u, v), label in zip(center_pixels_native, detection_labels):
            center_pixels_with_labels.append((u, v, label))
        
        highlighted_pixels_current_frame = []
        
        # 1.6. BOUCLE DE PROJECTION/LOCALISATION PAR BBOX
        for bbox_idx, ((u_yolo, v_yolo), label) in enumerate(zip(center_pixels_native, detection_labels)):
            
            tof_coords, projected_pixels_dummy, nearest_pixel_tuple, nearest_proj_pixel_coords = get_tof_coords_from_yolo_pixel(
                params_manager, K_cam, D_cam, resolution_cam, tof_points, u_yolo, v_yolo
            )
            
            if tof_coords is None:
                continue
                
            highlighted_pixels_current_frame.append(nearest_proj_pixel_coords)
            
            P_world = get_point_wrt_world(params_manager, tof_coords, T_body_wrt_world_tf)
            
            if P_world is not None:
                all_world_positions_localized.append([P_world, label])
                
                print(f"  [RESULTAT {bbox_idx+1}, Label={label}] Localisé BBox à World Coords: ({P_world[0]:.4f}, {P_world[1]:.4f}, {P_world[2]:.4f}) m")
        
        # 1.7. SAUVEGARDE DE LA VISUALISATION 2D
        if viz_2d_dir and all_projected_points_per_frame is not None:
            filename = os.path.join(viz_2d_dir, f"{ts_ns}.png")
            save_2d_visualization(
                img_path_in,
                filename,
                resolution_cam,
                all_projected_points_per_frame,
                center_pixels_with_labels,
                highlighted_pixels_current_frame
            )

    # 2. VISUALISATION FINALE (Cumulée)
    if len(all_world_positions_localized) > 0:
        visualize_slam_data(
            SLAM_PLY_FILE,
            all_world_positions_localized,
            CUBE_SIZE, 
            POINT_CLOUD_COLOR, 
            danger_zone_size, 
            min_fires_for_danger_zone
        )
    else:
        print("\nAUCUN point n'a été localisé à travers toute la séquence synchronisée.")


# =====================================================================
# --- LOGIQUE DE NETTOYAGE INTERACTIF ---
# =====================================================================

def cleanup_item(path, is_dir=False):
    try:
        if is_dir:
            if os.path.isdir(path):
                shutil.rmtree(path)
                print(f"  [OK] Dossier supprimé : {path}")
            else:
                print(f"  [ERROR] Dossier non trouvé : {path}")
        else:
            if os.path.isfile(path):
                os.remove(path)
                print(f"  [OK] Fichier supprimé : {path}")
            else:
                print(f"  [ERROR] Fichier non trouvé : {path}")
        return True
    except Exception as e:
        print(f"  [ERROR] ERREUR lors de la suppression de {path}: {e}")
        return False

def cleanup_workspace_interactively(workspace_dir="."):
    print("\n=========================================================")
    print("              NETTOYAGE DU RÉPERTOIRE DE TRAVAIL")
    print("=========================================================")

    default_patterns = {
        "dirs": [
            "estair_odom_orientation*",
            "images_estair_*",
            "tof_pc_estair_*",
            "visualisation/viz_2d_output_*"  
        ],
        "files": [
            "annotations/localized_map_*.ply",       
            "annotations/localized_CUBES_MESH_*.ply",
            "annotations/localized_SLAM_CLOUD_*.ply",
            "annotations/localized_COMPOSITE_MESH_*.ply",
            "synchronization/synchronization_output_*.csv" 
        ]
    }

    response = input("Voulez-vous supprimer tous les fichiers/dossiers générés par défaut (Yes/No)? ").strip().lower()

    if response in ['y', 'yes', 'oui']:
        items_to_delete = []
        for pattern in default_patterns["dirs"]:
            items_to_delete.extend(glob.glob(os.path.join(workspace_dir, pattern)))
        for pattern in default_patterns["files"]:
            items_to_delete.extend(glob.glob(os.path.join(workspace_dir, pattern)))

        if not items_to_delete:
            print("Aucun fichier ou dossier correspondant aux motifs par défaut n'a été trouvé.")
        else:
            print(f"\nSuppression de {len(items_to_delete)} éléments...")
            for item in items_to_delete:
                is_dir = os.path.isdir(item)
                cleanup_item(item, is_dir)
            
    elif response in ['n', 'no', 'non']:
        print("\nEntrez le(s) nom(s) de fichier/répertoire que vous souhaitez supprimer.")
        print("Note: Spécifiez le chemin relatif (ex: annotations/mon_fichier.ply)")
        
        custom_input = input("Éléments à supprimer : ").strip()

        if custom_input:
            custom_items_patterns = custom_input.split()
            items_to_delete = []
            
            for pattern in custom_items_patterns:
                full_pattern = os.path.join(workspace_dir, pattern)
                items_to_delete.extend(glob.glob(full_pattern))
            
            items_to_delete = list(set(items_to_delete))

            if not items_to_delete:
                print("Aucun fichier ou dossier correspondant à votre saisie n'a été trouvé.")
            else:
                print(f"\nSuppression de {len(items_to_delete)} éléments personnalisés...")
                for item in items_to_delete:
                    is_dir = os.path.isdir(item)
                    cleanup_item(item, is_dir)
        else:
            print("Nettoyage personnalisé ignoré.")
            
    else:
        print("Réponse non reconnue. Nettoyage ignoré.")
        
    print("\nNettoyage terminé.")

# =====================================================================
# --- POINT D'ENTRÉE DU SCRIPIT ---
# =====================================================================

if __name__ == "__main__":
    
    WORKSPACE_PATH = "/home/user/workspace"
    SYNC_PATH = "/home/user/workspace/synchronization"
    sync_files = glob.glob(os.path.join(SYNC_PATH, "synchronization_output_*.csv"))
    if not sync_files:
        print("ERREUR: Aucun fichier 'synchronization_output_...' CSV trouvé dans /home/user/workspace.")
        sys.exit(1)
        
    latest_sync_csv = max(sync_files, key=os.path.getctime)
    print(f"Utilisation du fichier de synchronisation : {latest_sync_csv}")

    # --- ÉTAPE 1 & 2 : GESTION PAR IHM ---
    app = FilterWindow()
    app.mainloop()

    # Le code reprend ici après la fermeture de la fenêtre IHM (FilterWindow) via self.quit()
    
    # -------------------------------------------------------------

    try:
        if not GLOBAL_LABELS_TO_KEEP:
            print("\nPipeline annulé par l'utilisateur lors de la sélection du filtre.")
        else:
            run_synchronized_pipeline(latest_sync_csv, GLOBAL_LABELS_TO_KEEP, GLOBAL_DANGER_ZONE_SIZE, GLOBAL_MIN_FIRES_FOR_DANGER_ZONE)
    except KeyboardInterrupt:
        print("\nPipeline arrêté par l'utilisateur.")
        sys.exit(0)
    finally:
        # Appel de la fonction de nettoyage après l'exécution du pipeline
        cleanup_workspace_interactively(WORKSPACE_PATH)
