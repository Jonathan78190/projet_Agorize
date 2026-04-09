import os
import sys
import numpy as np
import pandas as pd
from datetime import datetime
import glob
import csv
import socket
import struct 

# =====================================================================
# --- CONFIGURATION GLOBALE ---
# =====================================================================

WORKSPACE_DIR = "/home/user/workspace/"
EXPORT_DIR = "/home/user/workspace/synchronization"
TIMESTAMP_TOLERANCE_MS = 20
TOLERANCE_NS = TIMESTAMP_TOLERANCE_MS * 1_000_000 # 20 ms en nanosecondes

# --- CONFIGURATION UDP SEND (Deux ports différents) ---
SIMULINK_IP = "10.147.125.82"
SIMULINK_PORT_SEC = 5006   # Port pour les secondes
SIMULINK_PORT_NSEC = 5007  # Port pour les nanosecondes

# =====================================================================
# --- LOGIQUE D'OUTIL ET DE SÉLECTION DE RÉPERTOIRES ---
# =====================================================================

def get_latest_directory(prefix):
    """
    Recherche et permet de sélectionner un répertoire correspondant à un préfixe.
    """
    full_pattern = os.path.join(WORKSPACE_DIR, f"{prefix}*")
    all_dirs = sorted(glob.glob(full_pattern), key=os.path.getctime, reverse=True)
    
    if not all_dirs:
        print(f"ERREUR: Aucun répertoire trouvé pour le préfixe '{prefix}' dans {WORKSPACE_DIR}")
        sys.exit(1)

    if len(all_dirs) == 1:
        print(f"Répertoire unique trouvé pour {prefix}: {os.path.basename(all_dirs[0])}")
        return all_dirs[0]
    else:
        # Renvoie le plus récent par défaut (simplification)
        print(f"\nPLUSIEURS RÉPERTOIRES trouvés pour le préfixe '{prefix}'. Choisissons le plus récent.")
        return all_dirs[0] 

# ---------------------------------------------------------------------
# --- FONCTIONS DE CHARGEMENT ---
# ---------------------------------------------------------------------

def load_pose_data(pose_dir):
    """Charge le fichier CSV de pose et extrait les secondes et les nanosecondes."""
    csv_path = os.path.join(pose_dir, 'pose_data.csv')
    if not os.path.exists(csv_path):
        print(f"ERREUR: Fichier CSV de pose non trouvé à {csv_path}")
        sys.exit(1)
    
    df = pd.read_csv(csv_path)
    pose_paths = [csv_path] * len(df)
    
    return df, df['timestamp_sec'].values.astype(np.int64), df['timestamp_nsec'].values.astype(np.int64), pose_paths

def load_file_data(directory, extension):
    """Charge les chemins des fichiers et extrait les timestamps (sec, nsec) à partir du nom de fichier (19 chiffres)."""
    file_paths = glob.glob(os.path.join(directory, f"*.{extension}"))
    if not file_paths:
        print(f"ATTENTION: Aucun fichier .{extension} trouvé dans {directory}")
        return [], [], []

    timestamps_sec = []
    timestamps_nsec = []
    valid_paths = []
    
    for path in file_paths:
        base_name = os.path.basename(path)
        try:
            timestamp_str = os.path.splitext(base_name)[0]
            if len(timestamp_str) == 19: 
                ts_ns = np.int64(timestamp_str)
                sec = ts_ns // 1_000_000_000
                nsec = ts_ns % 1_000_000_000
                timestamps_sec.append(sec)
                timestamps_nsec.append(nsec)
                valid_paths.append(path)
        except ValueError:
            pass
            
    return np.array(timestamps_sec, dtype=np.int64), np.array(timestamps_nsec, dtype=np.int64), np.array(valid_paths)

# --- LOGIQUE DE SYNCHRONISATION ---

def map_closest_unique(reference_ts, target_ts, target_paths, tolerance_ns):
    """
    Associe de manière unique les timestamps de référence (reference_ts) 
    au timestamp cible le plus proche (target_ts) dans la tolérance donnée.
    """
    if len(reference_ts) == 0 or len(target_ts) == 0:
        return np.full(len(reference_ts), -1), np.full(len(target_ts), False)

    num_ref = len(reference_ts)
    
    time_diff_matrix = np.abs(reference_ts[:, np.newaxis] - target_ts[np.newaxis, :])
    valid_diff_mask = time_diff_matrix <= tolerance_ns
    
    matched_target_indices = np.full(num_ref, -1, dtype=int)
    target_is_matched = np.zeros(len(target_ts), dtype=bool)
    
    valid_indices = np.argwhere(valid_diff_mask)
    if valid_indices.size == 0:
        return matched_target_indices, target_is_matched
        
    valid_differences = time_diff_matrix[valid_indices[:, 0], valid_indices[:, 1]]
    sorted_indices = np.argsort(valid_differences)
    
    for pair_idx in sorted_indices:
        ref_idx = valid_indices[pair_idx, 0]
        target_idx = valid_indices[pair_idx, 1]

        if matched_target_indices[ref_idx] == -1 and not target_is_matched[target_idx]:
            matched_target_indices[ref_idx] = target_idx
            target_is_matched[target_idx] = True

    return matched_target_indices, target_is_matched

# =====================================================================
# --- LOGIQUE UDP SENDER (MODIFIÉ POUR uint32) ---
# =====================================================================

def send_timestamp_list_udp(timestamps: np.ndarray, label: str, ip: str, port: int):
    """
    Envoie une seule liste de timestamps (sec ou nsec) via UDP à une adresse/port cible.
    Le format binaire est maintenant uint32.
    """
    if timestamps.size == 0:
        print(f"ATTENTION: Aucune donnée '{label}' synchronisée à envoyer par UDP sur {port}.")
        return

    N = timestamps.size
    # CHANGÉ : Passage de 'Q' (uint64) à 'I' (uint32)
    data_format = f'!{N}I' 
    
    try:
        # Assurez-vous que les données sont des entiers Python standard pour struct.pack
        data_to_send = struct.pack(data_format, *timestamps.tolist())
    except struct.error as e:
        print(f"ERREUR struct.pack pour {label}: Problème de format ou de taille des données ({e})")
        return

    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.sendto(data_to_send, (ip, port))
        sock.close()
        
        print(f"✅ Envoyé {N} timestamps de {label} ({len(data_to_send)} octets) à {ip}:{port}")
        print(f"   (Le premier TS de {label} envoyé est: {timestamps[0]})")
        
    except socket.error as e:
        print(f"ERREUR UDP pour {label}: Impossible d'envoyer les données à {ip}:{port}. Vérifiez la connexion. Erreur: {e}")


# =====================================================================
# --- FONCTION PRINCIPALE ---
# =====================================================================

def synchronize_data():
    """Fonction principale pour charger, synchroniser, exporter et envoyer les données."""
    
    # 1. SÉLECTION DES RÉPERTOIRES
    print("--- 1. Sélection des Répertoires ---")
    try:
        image_dir = get_latest_directory("images_estair")
        tof_dir = get_latest_directory("tof_pc_estair")
        pose_dir = get_latest_directory("estair_odom_orientation")
    except SystemExit:
        return

    # 2. CHARGEMENT DES DONNÉES
    print("\n--- 2. Chargement des Données ---")
    image_ts_sec, image_ts_nsec, image_paths = load_file_data(image_dir, "png")
    tof_ts_sec, tof_ts_nsec, tof_paths = load_file_data(tof_dir, "las")
    pose_df, pose_ts_sec, pose_ts_nsec, pose_paths = load_pose_data(pose_dir)
    
    if len(image_ts_sec) == 0 or len(tof_ts_sec) == 0 or len(pose_ts_sec) == 0:
        print("\nERREUR: Au moins un type de données est vide. Arrêt.")
        return
        
    # Recréer les timestamps complets (en ns) pour le tri et la synchronisation
    image_ts_full = image_ts_sec * 1_000_000_000 + image_ts_nsec
    tof_ts_full = tof_ts_sec * 1_000_000_000 + tof_ts_nsec
    pose_ts_full = pose_ts_sec * 1_000_000_000 + pose_ts_nsec
    
    # Tri des données
    image_sort_indices = np.argsort(image_ts_full)
    image_ts_full_sorted = image_ts_full[image_sort_indices]
    image_paths_sorted = image_paths[image_sort_indices]
    
    # Garder les secondes et nanosecondes triées (pour l'export et l'envoi UDP)
    image_ts_sec_sorted = image_ts_sec[image_sort_indices] 
    image_ts_nsec_sorted = image_ts_nsec[image_sort_indices]
    
    tof_sort_indices = np.argsort(tof_ts_full)
    tof_ts_full_sorted = tof_ts_full[tof_sort_indices]
    tof_paths_sorted = tof_paths[tof_sort_indices]
    
    pose_sort_indices = np.argsort(pose_ts_full)
    pose_ts_full_sorted = pose_ts_full[pose_sort_indices] 
    
    # 3. SYNCHRONISATION
    print(f"\n--- 3. Synchronisation (Tolérance: {TIMESTAMP_TOLERANCE_MS} ms) ---")
    
    matched_tof_indices, _ = map_closest_unique(image_ts_full_sorted, tof_ts_full_sorted, tof_paths_sorted, TOLERANCE_NS)
    matched_pose_indices, _ = map_closest_unique(image_ts_full_sorted, pose_ts_full_sorted, pose_paths, TOLERANCE_NS)
    
    
    # 4. CONSTRUCTION ET EXPORT DU TABLEAU SYNCHRONISÉ FINAL
    final_data = []
    
    for i in range(len(image_ts_full_sorted)):
        tof_idx = matched_tof_indices[i]
        pose_idx = matched_pose_indices[i]
        
        if tof_idx != -1 and pose_idx != -1:
            
            ts_image = image_ts_full_sorted[i]
            ts_tof = tof_ts_full_sorted[tof_idx]
            ts_pose = pose_ts_full_sorted[pose_idx]
            
            diff_tof_ms = abs(ts_image - ts_tof) / 1_000_000
            diff_pose_ms = abs(ts_image - ts_pose) / 1_000_000
            
            if diff_tof_ms <= TIMESTAMP_TOLERANCE_MS and diff_pose_ms <= TIMESTAMP_TOLERANCE_MS:
                
                pose_row_full = pose_df.iloc[pose_sort_indices[pose_idx]]

                # Utilisation des tableaux triés 
                ts_image_sec = image_ts_sec_sorted[i] 
                ts_image_nsec = image_ts_nsec_sorted[i]
                
                ts_tof_sec = ts_tof // 1_000_000_000
                ts_tof_nsec = ts_tof % 1_000_000_000

                # Construction du dictionnaire
                final_data.append({
                    'timestamp_image_full_ns': ts_image, 
                    'path_image': image_paths_sorted[i],
                    # TOF TS 
                    'timestamp_tof_sec': ts_tof_sec,
                    'timestamp_tof_nsec': ts_tof_nsec,
                    'path_tof': tof_paths_sorted[tof_idx],
                    # POSE TS 
                    'timestamp_pose_sec': pose_row_full['timestamp_sec'],
                    'timestamp_pose_nsec': pose_row_full['timestamp_nsec'],
                    # POSITION
                    'pose_x': pose_row_full['x'],
                    'pose_y': pose_row_full['y'],
                    'pose_z': pose_row_full['z'],
                    # ORIENTATION (QUATERNION)
                    'pose_qx': pose_row_full['qx'],
                    'pose_qy': pose_row_full['qy'],
                    'pose_qz': pose_row_full['qz'],
                    'pose_qw': pose_row_full['qw'],
                    # META
                    'diff_tof_ms': diff_tof_ms,
                    'diff_pose_ms': diff_pose_ms,
                    # --- LES DEUX DERNIÈRES COLONNES DU CSV ---
                    'timestamp_image_sec': ts_image_sec, 
                    'timestamp_image_nsec': ts_image_nsec,
                })
    
    print(f"\n--- 4. Résultat de la Synchronisation & Export ---")
    print(f"Triplets trouvés : {len(final_data)} / {len(image_ts_full)} images")
    
    if len(final_data) > 0:
        output_df = pd.DataFrame(final_data)
        output_file = os.path.join(EXPORT_DIR, f"synchronization_output_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
        output_df.to_csv(output_file, index=False)
        print(f"✅ Résultats sauvegardés : {output_file}")
        
        # 5. ENVOI UDP DES TIMESTAMPS (sur deux ports séparés)
        
        # CASTING EXPLICITE EN uint32 (selon la demande)
        timestamps_sec_to_send = output_df['timestamp_image_sec'].values.astype(np.uint32)
        timestamps_nsec_to_send = output_df['timestamp_image_nsec'].values.astype(np.uint32)
        
        print("\n--- 5. Envoi UDP des Timestamps Images ---")
        send_timestamp_list_udp(timestamps_sec_to_send, "SECONDES (uint32)", SIMULINK_IP, SIMULINK_PORT_SEC)
        send_timestamp_list_udp(timestamps_nsec_to_send, "NANOSECONDES (uint32)", SIMULINK_IP, SIMULINK_PORT_NSEC)
        
    else:
        print("Aucun triplet synchronisé trouvé au-delà de la tolérance.")

if __name__ == "__main__":
    synchronize_data()
