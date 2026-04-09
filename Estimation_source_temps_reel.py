import socket
import struct
import time
import numpy as np
from scipy.optimize import differential_evolution
import trimesh
import plotly.graph_objects as go
import plotly.io as pio
from scipy.spatial import cKDTree
from scipy.interpolate import interp1d
import os

pio.renderers.default = "browser"

# ============================================================
# 1️ Chargement du mesh
# ============================================================

mesh_path = "map_slam_voliere_estaca.ply"
alt_path = "C:/Users/renau/Documents/Arduino/map_slam_voliere_estaca.ply"

if not os.path.exists(mesh_path):
    if os.path.exists(alt_path):
        mesh_path = alt_path
        print(" map_slam_voliere_estaca.ply chargé depuis téléchargements.")
    else:
        raise FileNotFoundError(" Aucun fichier map_slam_voliere_estaca.ply trouvé.")

mesh = trimesh.load(mesh_path, process=False)
if not isinstance(mesh, trimesh.Trimesh):
    mesh = trimesh.Trimesh(vertices=np.array(mesh.vertices))

print(" Mesh original :", mesh.bounds)

mesh.apply_translation(-mesh.bounds[0])
XMIN, YMIN, ZMIN = mesh.bounds[0]
XMAX, YMAX, ZMAX = mesh.bounds[1]

verts = mesh.vertices
faces = mesh.faces

print(" Mesh normalisé :", mesh.bounds)

# ============================================================
# 2️ Modèle isotrope
# ============================================================

C_AMB = 415.0

def indoor_isotropic_model(params, positions):
    Q, x0, y0, h, D, L = params
    x, y, z = positions
    r = np.sqrt((x - x0)**2 + (y - y0)**2 + (z - h)**2)
    r[r < 0.10] = 0.10
    return C_AMB + (Q / (4 * np.pi * D * r)) * np.exp(-r / L)

# ============================================================
# 3️ Capture UDP temps réel (position + CO2)
# ============================================================

UDP_IP = "0.0.0.0"
UDP_PORT = 1000
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((UDP_IP, UDP_PORT))
sock.setblocking(False)

data_list = []
timeout = 60  # secondes d'attente max
start_time = time.time()

print("📡 Attente données drone en temps réel (4 doubles par trame)...")

while time.time() - start_time < timeout:
    try:
        data, _ = sock.recvfrom(1024)
        if len(data) != 32:
            continue
        x, y, z, co2 = struct.unpack('dddd', data)
        data_list.append([x, y, z, co2])
        print(f"✅ Trame reçue : x={x}, y={y}, z={z}, CO2={co2}")
    except BlockingIOError:
        pass

if len(data_list) == 0:
    raise RuntimeError("❌ Aucune donnée valide reçue pendant le timeout.")

data_array = np.array(data_list)
x_recept, y_recept, z_recept, C_measured = data_array.T
positions_measured = (x_recept, y_recept, z_recept)

print(f"{len(C_measured)} points drone reçus via UDP.")

# ============================================================
# 4️ Optimisation + enregistrement des trajectoires
# ============================================================

history_params = []

def de_callback(xk, convergence):
    history_params.append(xk.copy())
    return False

def objective(params):
    C_pred = indoor_isotropic_model(params, positions_measured)
    return np.mean((C_pred - C_measured)**2)

bounds_DE = [
    (50, 5000),
    (XMIN, XMAX),
    (YMIN, YMAX),
    (ZMIN, ZMAX),
    (0.01, 2.0),
    (0.2, 10.0)
]

print(" Optimisation en cours…")
result = differential_evolution(
    objective,
    bounds_DE,
    maxiter=2000,
    tol=1e-7,
    polish=True,
    callback=de_callback
)

Q_est, X0_est, Y0_est, H_est, D_est, L_est = result.x

print("\n Résultat optimisation")
print("---------------------------------")
print(f"Source estimée : X={X0_est:.4f}, Y={Y0_est:.4f}, Z={H_est:.4f}")
print(f"Q = {Q_est:.1f}, D = {D_est:.4f}, L = {L_est:.4f}")
print(f"MSE = {result.fun:.6f}")

# ============================================================
# Figure fusionnée avec animation de convergence (Mesh + mesures + source + trajectoire animée)
# ============================================================

X_hist = [p[1] for p in history_params]
Y_hist = [p[2] for p in history_params]
Z_hist = [p[3] for p in history_params]

frames_anim = []

for i in range(len(history_params)):
    frames_anim.append(go.Frame(
        data=[
            # Trajectoire cumulée jusqu'à l'étape i
            go.Scatter3d(
                x=X_hist[:i+1],
                y=Y_hist[:i+1],
                z=Z_hist[:i+1],
                mode="lines+markers",
                line=dict(color="green", width=6, dash="dot"),
                marker=dict(size=6, color="darkgreen"),
                name="Trajectoire"
            ),
            # Position courante en rouge
            go.Scatter3d(
                x=[X_hist[i]],
                y=[Y_hist[i]],
                z=[Z_hist[i]],
                mode="markers",
                marker=dict(size=12, color="red", symbol="x"),
                name="Position courante"
            )
        ]
    ))

fig_est_anim = go.Figure(
    data=[
        # Mesh (salle)
        go.Mesh3d(
            x=verts[:,0], y=verts[:,1], z=verts[:,2],
            i=faces[:,0], j=faces[:,1], k=faces[:,2],
            opacity=0.15, color="lightgray",
            name="Salle"
        ),
        # Mesures drone
        go.Scatter3d(
            x=x_recept, y=y_recept, z=z_recept,
            mode='markers',
            marker=dict(size=6, color=C_measured, colorscale='Jet'),
            name="Mesures drone"
        ),
        # Trajectoire initiale (premier point)
        go.Scatter3d(
            x=[X_hist[0]], y=[Y_hist[0]], z=[Z_hist[0]],
            mode="lines+markers",
            line=dict(color="green", width=6, dash="dot"),
            marker=dict(size=6, color="darkgreen"),
            name="Trajectoire"
        ),
        # Position courante initiale en rouge
        go.Scatter3d(
            x=[X_hist[0]], y=[Y_hist[0]], z=[Z_hist[0]],
            mode='markers',
            marker=dict(size=12, color="red", symbol="x"),
            name="Position courante"
        ),
        # Position finale estimée (en vert croix)
        go.Scatter3d(
            x=[X0_est], y=[Y0_est], z=[H_est],
            mode='markers',
            marker=dict(size=12, color='green', symbol='x'),
            name="Source estimée"
        )
    ],
    layout=go.Layout(
        title="Localisation de la source CO₂ avec trajectoire animée",
        scene=dict(aspectmode="data"),
        updatemenus=[{
            "type": "buttons",
            "buttons": [{
                "label": "Play",
                "method": "animate",
                "args": [
                    None,
                    {"frame": {"duration": 80, "redraw": True}, "fromcurrent": True}
                ]
            }]
        }]
    ),
    frames=frames_anim
)

fig_est_anim.show()

# ============================================================
# 6️ Grille 3D pour la propagation
# ============================================================

nx, ny, nz = 40, 40, 20
xg = np.linspace(XMIN, XMAX, nx)
yg = np.linspace(YMIN, YMAX, ny)
zg = np.linspace(ZMIN, ZMAX, nz)

XX, YY, ZZ = np.meshgrid(xg, yg, zg)
grid = np.vstack([XX.ravel(), YY.ravel(), ZZ.ravel()]).T

tree = cKDTree(verts)
dist, _ = tree.query(grid)
inside = dist < 0.25

grid = grid[inside]
Xg, Yg, Zg = grid.T

print("Points pour la propagation :", len(grid))

# ============================================================
# 7️ Carte 3D concentration prédite
# ============================================================

r_pred = np.sqrt((Xg - X0_est)**2 + (Yg - Y0_est)**2 + (Zg - H_est)**2)
r_pred[r_pred < 0.1] = 0.1

C_pred_grid = C_AMB + (Q_est / (4 * np.pi * D_est * r_pred)) * np.exp(-r_pred / L_est)

fig_pred = go.Figure()

fig_pred.add_trace(go.Scatter3d(
    x=Xg, y=Yg, z=Zg,
    mode="markers",
    text=C_pred_grid,
    hovertemplate=(
        " <b>Point</b><br>"
        "x = %{x:.2f}<br>"
        "y = %{y:.2f}<br>"
        "z = %{z:.2f}<br>"
        "<b>C = %{text:.2f} ppm</b><extra></extra>"
    ),
    marker=dict(
        size=3,
        color=C_pred_grid,
        colorscale="Jet",
        opacity=0.9
    ),
    name="Concentration prédite"
))

fig_pred.add_trace(go.Scatter3d(
    x=[X0_est], y=[Y0_est], z=[H_est],
    mode="markers",
    marker=dict(size=12, color="red", symbol="x"),
    name="Source"
))

fig_pred.update_layout(
    title=" Carte 3D de la concentration CO₂ prédite",
    scene=dict(aspectmode="data")
)

fig_pred.show()

# ============================================================
# 8 Animation Gaussienne (déjà existante)
# ============================================================

frames = []
n_frames = 100

sigma0 = 0.4
sigma_final = 3.5
C0 = 1000
Cmin_plot = C_AMB
Cmax_plot = C_AMB + C0

for k in range(n_frames):
    sigma = sigma0 + (sigma_final - sigma0) * (k / (n_frames - 1))
    r2 = (Xg - X0_est)**2 + (Yg - Y0_est)**2 + (Zg - H_est)**2
    C_gauss = C0 * np.exp(-r2 / (2 * sigma**2))
    C_tot = C_AMB + C_gauss

    frames.append(go.Frame(
        data=[go.Scatter3d(
            x=Xg, y=Yg, z=Zg,
            mode="markers",
            marker=dict(
                size=3,
                color=C_tot,
                colorscale="Jet",
                opacity=0.9
            ),
            customdata=C_tot.reshape(-1,1),
            hovertemplate=(
                "x: %{x:.3f}<br>"
                "y: %{y:.3f}<br>"
                "z: %{z:.3f}<br>"
                "C: %{customdata[0]:.2f} ppm<extra></extra>"
            ),
            name="CO₂"
        )]
    ))

fig_prop = go.Figure(
    data=frames[0].data,
    layout=go.Layout(
        title=" Propagation CO₂ (Gaussienne + fond ambiant 415 ppm)",
        scene=dict(aspectmode="data"),
        updatemenus=[{
            "type": "buttons",
            "buttons": [{
                "label": "Play",
                "method": "animate",
                "args": [None, {"frame": {"duration": 90}, "fromcurrent": True}]
            }]
        }]
    ),
    frames=frames
)

fig_prop.show()

print("✔ Simulation avec animation de convergence terminée.")
