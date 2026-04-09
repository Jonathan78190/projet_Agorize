#N'oubliez pas de télécharger les biblios nécessaires avec pip install ou python -m pip install

import numpy as np
from scipy.optimize import differential_evolution
import trimesh
import plotly.graph_objects as go
import plotly.io as pio
from scipy.spatial import cKDTree
import os

pio.renderers.default = "browser"

# 1️ Chargement du mesh

mesh_path = "map_slam_voliere_estaca.ply"
alt_path = "D:\Downloads\MODELE-PINN-PLUM\MODELE-PINN-PLUM\map_slam_voliere_estaca.ply"  # Mettez le chemin vers le fichier PLY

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

# normalisation → domaine positif
mesh.apply_translation(-mesh.bounds[0])
XMIN, YMIN, ZMIN = mesh.bounds[0]
XMAX, YMAX, ZMAX = mesh.bounds[1]

verts = mesh.vertices
faces = mesh.faces

print(" Mesh normalisé :", mesh.bounds)

# 2️ Modèle isotrope pour l’estimation

C_AMB = 415.0  # concentration ambiante min

def indoor_isotropic_model(params, positions):
    Q, x0, y0, h, D, L = params
    x, y, z = positions
    r = np.sqrt((x - x0)**2 + (y - y0)**2 + (z - h)**2)
    r[r < 0.10] = 0.10
    return C_AMB + (Q / (4 * np.pi * D * r)) * np.exp(-r / L)

# 3️ Données drone CO₂

data_points = np.array([
    [7.00,7.00,0.00,415.12],[7.00,7.00,1.00,420.78],[7.00,7.00,2.00,435.55],[8.00,7.00,2.00,439.02],
    [9.00,7.00,2.00,450.89],[10.00,7.00,2.00,490.41],[11.00,7.00,2.00,520.73],[12.00,7.00,2.00,550.73],
    [12.00,8.00,2.00,600.99],[12.00,9.00,2.00,650.57],[12.00,10.00,2.00,750.06],[12.00,11.00,2.00,800.50],
    [12.00,12.00,2.00,1020.00],[11.00,12.00,2.00,840.25],[10.00,12.00,2.00,820.04],[9.00,12.00,2.00,650.27],
    [8.00,12.00,2.00,580.82],[7.00,12.00,2.00,520.11],[7.00,11.00,2.00,460.15],[7.00,10.00,2.00,460.15],
    [7.00,9.00,2.00,425.99],[7.00,8.00,2.00,425.99],[7.00,7.00,2.00,420.70],[7.00,7.00,5.00,435.55],
    [8.00,7.00,5.00,539.02],[9.00,7.00,5.00,550.89],[10.00,7.00,5.00,590.41],[11.00,7.00,5.00,620.73],
    [12.00,7.00,5.00,650.73],[12.00,8.00,5.00,700.99],[12.00,9.00,5.00,750.57],[12.00,10.00,5.00,850.06],
    [12.00,11.00,5.00,980.50],[12.00,12.00,5.00,1080.00],[11.00,12.00,5.00,900.25],[10.00,12.00,5.00,780.04],
    [9.00,12.00,5.00,750.27],[8.00,12.00,5.00,680.82],[7.00,12.00,5.00,620.11],[7.00,11.00,5.00,560.15],
    [7.00,10.00,5.00,460.15],[7.00,9.00,5.00,425.99],[7.00,8.00,5.00,425.99],[7.00,7.00,5.00,420.70],
    [7.00,7.00,2.00,420.70],[7.00,7.00,0.00,415.70]
])

x_recept, y_recept, z_recept, C_measured = data_points.T
positions_measured = (x_recept, y_recept, z_recept)

print(f" {len(C_measured)} points drone importés.")

# 4️ Optimisation : estimation de la source

def objective(params):
    C_pred = indoor_isotropic_model(params, positions_measured)
    return np.mean((C_pred - C_measured)**2)

bounds_DE = [
    (100, 5000),
    (XMIN, XMAX),
    (YMIN, YMAX),
    (ZMIN, ZMAX),
    (0.1, 0.5),
    (3.0, 6.0)
]

print(" Optimisation en cours…")
result = differential_evolution(objective, bounds_DE, maxiter=2000, tol=1e-7, polish=True)

Q_est, X0_est, Y0_est, H_est, D_est, L_est = result.x

print("\n Résultat optimisation")
print("---------------------------------")
print(f"Source estimée : X={X0_est:.4f}, Y={Y0_est:.4f}, Z={H_est:.4f}")
print(f"Q = {Q_est:.1f}, D = {D_est:.4f}, L = {L_est:.4f}")
print(f"MSE = {result.fun:.6f}")

# 5️ Figure 1 : Mesh + mesures drone + source estimée

fig_est = go.Figure()

fig_est.add_trace(go.Mesh3d(
    x=verts[:,0], y=verts[:,1], z=verts[:,2],
    i=faces[:,0], j=faces[:,1], k=faces[:,2],
    opacity=0.15, color="lightgray", name="Salle"
))

fig_est.add_trace(go.Scatter3d(
    x=x_recept, y=y_recept, z=z_recept,
    mode='markers',
    marker=dict(size=6, color=C_measured, colorscale='Jet'),
    name="Mesures drone"
))

fig_est.add_trace(go.Scatter3d(
    x=[X0_est], y=[Y0_est], z=[H_est],
    mode='markers',
    marker=dict(size=12, color='green', symbol='x'),
    name="Source estimée"
))

fig_est.update_layout(
    title=" Localisation de la source CO₂",
    scene=dict(aspectmode="data")
)

fig_est.show()

# 6️ Grille 3D pour la propagation

nx, ny, nz = 60, 60, 35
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

# 7️ Carte 3D concentration prédite (modèle isotrope, C ≥ 415)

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
        cmin=np.min(C_pred_grid),
        cmax=np.max(C_pred_grid),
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
    title=" Carte 3D de la concentration CO₂ prédite (modèle isotrope)",
    scene=dict(aspectmode="data")
)

fig_pred.show()

# 8 Propagation GAUSSIENNE (animation) AVEC FOND C_AMB

frames = []
n_frames = 100

sigma0 = 0.4
sigma_final = 3.5
C0 = 800        # amplitude max de la gaussienne (excess par rapport à C_AMB)
Cmin_plot = C_AMB
Cmax_plot = C_AMB + C0

for k in range(n_frames):

    sigma = sigma0 + (sigma_final - sigma0) * (k / (n_frames - 1))

    r2 = (Xg - X0_est)**2 + (Yg - Y0_est)**2 + (Zg - H_est)**2

    # gaussienne d'excès
    C_gauss = C0 * np.exp(-r2 / (2 * sigma**2))

    # concentration TOTALE = fond ambiant + nuage
    C_tot = C_AMB + C_gauss

    frames.append(go.Frame(
        data=[go.Scatter3d(
            x=Xg, y=Yg, z=Zg,
            mode="markers",
            marker=dict(
                size=3,
                color=C_tot,
                colorscale="Jet",
                cmin=Cmin_plot,
                cmax=Cmax_plot,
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

print("✔ Simulation Option A terminée (C ≥ 415 ppm partout).")
