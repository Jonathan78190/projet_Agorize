#!/bin/bash

# ====================================================================
# SCRIPT D'AUTOMATISATION COMPLET DU PIPELINE ESTAIR
# Ce script exécute séquentiellement :
# 1. Le ROS Launch (Simulation + Sauvegarde)
# 2. Le script de Synchronisation (Création du CSV)
# 3. Le script de Projection/Localisation (Consommation du CSV + YOLO UDP)
# ====================================================================

# --- CONFIGURATION DES CHEMINS ---
# Assurez-vous que ces chemins sont corrects pour votre environnement Docker.
WORKSPACE_ROOT="/root/estair_ws"
SYNC_SCRIPT_PATH="/home/user/workspace/synchronization.py"
PROJ_SCRIPT_PATH="/home/user/workspace/estair_offline.py"
PACKAGE_NAME="mon_package_qvio"
LAUNCH_FILE="simulation_tof_camera.launch.py"

# --- ETAPE 1: Initialisation de l'environnement ROS 2 ---
echo "--- ÉTAPE 1 : Sourcing de l'environnement ROS 2 ---"
# Source le setup.bash pour rendre ROS 2 accessible
if [ -f "$WORKSPACE_ROOT/install/setup.bash" ]; then
    source "$WORKSPACE_ROOT/install/setup.bash"
    echo "Sourcing réussi : $WORKSPACE_ROOT/install/setup.bash"
else
    echo "ERREUR: Fichier de setup ROS 2 introuvable à $WORKSPACE_ROOT/install/setup.bash"
    exit 1
fi

# --- ETAPE 2: Lancement du pipeline de simulation et de sauvegarde ---
echo ""
echo "--- ÉTAPE 2 : Lancement du ROS Launch (Simulation & Sauvegarde) ---"
echo "Ceci va lancer : rosbag, tof_sim, pose_sim, image_stocker, tof_saver, pose_saver."

# La commande 'ros2 launch' est lancée en arrière-plan (&)
# Nous devons utiliser 'wait' pour bloquer le script jusqu'à ce que TOUS les nœuds
# du launch file s'arrêtent (ce qui est le cas des nœuds de sauvegarde/simulation).
ros2 launch "$PACKAGE_NAME" "$LAUNCH_FILE" &
LAUNCH_PID=$!
echo "Processus de lancement (PID $LAUNCH_PID) démarré en arrière-plan. Attente de la fin de la simulation (~30s)."

# Attendre que le processus de lancement se termine (quand les nœuds se font rclpy.shutdown())
wait $LAUNCH_PID

if [ $? -eq 0 ]; then
    echo "✅ ROS Launch terminé avec succès. Les répertoires de données sont créés."
else
    echo "ERREUR: Le ROS Launch a échoué (Code de sortie: $?). Arrêt du pipeline."
    exit 1
fi

# --- ETAPE 3: Synchronisation des données (création du CSV) ---
echo ""
echo "--- ÉTAPE 3 : Exécution du script de Synchronisation ---"
echo "Lancement de : python3 $SYNC_SCRIPT_PATH"

# Le script synchronization.py est exécuté et crée le synchronization_output_*.csv
python3 "$SYNC_SCRIPT_PATH"

if [ $? -ne 0 ]; then
    echo "ERREUR: La synchronisation a échoué. Arrêt."
    exit 1
fi
echo "✅ Synchronisation terminée. CSV de sortie créé et Timestamps envoyés (UDP)."


# --- ETAPE 4: Projection et Localisation ---
echo ""
echo "--- ÉTAPE 4 : Exécution du pipeline de Projection/Localisation ---"
echo "Lancement de : python3 $PROJ_SCRIPT_PATH"
echo "ATTENTION: Le script va maintenant bloquer en attente des paquets YOLO UDP sur le port 5005."

# Le script de localisation est exécuté
# Il bloque en attente de données UDP de Simulink jusqu'à épuisement du CSV.
python3 "$PROJ_SCRIPT_PATH"

if [ $? -eq 0 ]; then
    echo "✅ PIPELINE TERMINÉ AVEC SUCCÈS. Résultat de localisation affiché."
else
    echo "ERREUR: La localisation a échoué ou a été interrompue."
    exit 1
fi
