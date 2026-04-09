import socket
import struct
import numpy as np
import trimesh
import os
import threading
import plotly.graph_objects as go

from dash import Dash, dcc, html
from dash.dependencies import Input, Output

# ============================================================
# PARAMETRES
# ============================================================

C_AMB = 415.0
UDP_IP = "0.0.0.0"
UDP_PORT = 1000

# ============================================================
# 1️⃣ Chargement du mesh
# ============================================================

mesh_path = "map_slam_voliere_estaca.ply"
alt_path = r"C:\Users\XXX\map_slam_voliere_estaca.ply" # A REMPLACER PAR L'EMPLACEMENT DE VOTRE MAP

if os.path.exists(mesh_path):
    mesh = trimesh.load(mesh_path, process=False)
elif os.path.exists(alt_path):
    mesh = trimesh.load(alt_path, process=False)
else:
    print("⚠️ Fichier PLY non trouvé, création d'une boîte par défaut.")
    mesh = trimesh.creation.box(extents=[15, 15, 10])

if isinstance(mesh, trimesh.Scene):
    mesh = mesh.dump(concatenate=True) if len(mesh.geometry) > 0 else trimesh.creation.box(extents=[15, 15, 10])

# Extraction vertices / faces
verts = mesh.vertices
faces = mesh.faces

XMIN, YMIN, ZMIN = verts.min(axis=0)
XMAX, YMAX, ZMAX = verts.max(axis=0)

# ============================================================
# 2️⃣ MODELE PHYSIQUE CO2
# ============================================================

def h_model(x_state, pos):
    Q, x0, y0, h, D, L = x_state
    x, y, z = pos

    r = np.sqrt((x - x0)**2 + (y - y0)**2 + (z - h)**2)
    r = max(r, 0.1)

    return C_AMB + (Q / (4 * np.pi * D * r)) * np.exp(-r / L)

# ============================================================
# 3️⃣ INITIALISATION EKF
# ============================================================

state_dim = 6

x_est = np.array([
    1000.0,
    (XMAX + XMIN) / 2,
    (YMAX + YMIN) / 2,
    (ZMAX + ZMIN) / 2,
    0.5,
    2.0
], dtype=float)

P = np.eye(state_dim) * 100.0
Q_k = np.eye(state_dim) * 0.01
R_k = np.array([[10.0]])

# ============================================================
# 4️⃣ EKF
# ============================================================

def compute_jacobian(x_state, pos, eps=1e-3):
    H = np.zeros((1, state_dim))
    h0 = h_model(x_state, pos)

    for i in range(state_dim):
        x_eps = x_state.copy()
        x_eps[i] += eps
        H[0, i] = (h_model(x_eps, pos) - h0) / eps

    return H


def ekf_update(x_est_prev, P_prev, measurement, pos):

    x_pred = x_est_prev.copy()
    P_pred = P_prev + Q_k

    H = compute_jacobian(x_pred, pos)

    z_pred = h_model(x_pred, pos)
    y = np.array([[measurement - z_pred]])

    S = H @ P_pred @ H.T + R_k

    try:
        S_inv = np.linalg.inv(S)
    except np.linalg.LinAlgError:
        return x_est_prev, P_prev

    K = P_pred @ H.T @ S_inv

    x_new = x_pred + (K @ y).flatten()
    P_new = (np.eye(state_dim) - K @ H) @ P_pred

    # Contraintes physiques
    x_new[0] = max(x_new[0], 1.0)
    x_new[4] = max(x_new[4], 0.01)
    x_new[5] = max(x_new[5], 0.1)

    return x_new, P_new

# ============================================================
# 5️⃣ UDP LISTENER
# ============================================================

data_buffer = []
lock = threading.Lock()

def udp_listener():
    global x_est, P

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((UDP_IP, UDP_PORT))

    print(f"📡 Écoute UDP sur le port {UDP_PORT}...")

    while True:
        try:
            data, addr = sock.recvfrom(1024)

            if len(data) == 32:
                x, y, z, co2 = struct.unpack('<dddd', data)

                with lock:
                    data_buffer.append([x, y, z, co2])

                    try:
                        x_est, P = ekf_update(x_est, P, co2, (x, y, z))
                        print(f"✅ Reçu de {addr} | Source estimée: "
                              f"({x_est[1]:.2f}, {x_est[2]:.2f}, {x_est[3]:.2f})")
                    except Exception as e_ekf:
                        print(f"❌ Erreur EKF: {e_ekf}")

            else:
                print(f"⚠️ Paquet ignoré: taille {len(data)} au lieu de 32")

        except Exception as e:
            print(f"⚠️ Erreur UDP: {e}")

thread = threading.Thread(target=udp_listener, daemon=True)
thread.start()

# ============================================================
# 6️⃣ DASH
# ============================================================

app = Dash(__name__)

app.layout = html.Div([
    html.H2("Localisation CO2 Temps Réel (EKF)", style={'textAlign': 'center'}),
    dcc.Graph(id='live-graph', style={'height': '80vh'}),
    dcc.Interval(id='interval-component', interval=1000, n_intervals=0)
])

@app.callback(
    Output('live-graph', 'figure'),
    Input('interval-component', 'n_intervals')
)
def update_graph(n):

    fig = go.Figure()

    # Mesh
    if len(verts) > 0 and len(faces) > 0:
        fig.add_trace(go.Mesh3d(
            x=verts[:, 0],
            y=verts[:, 1],
            z=verts[:, 2],
            i=faces[:, 0],
            j=faces[:, 1],
            k=faces[:, 2],
            opacity=0.1,
            color="gray",
            name="Volière"
        ))

    # Mesures drone
    with lock:
        if len(data_buffer) > 0:
            arr = np.array(data_buffer)

            fig.add_trace(go.Scatter3d(
                x=arr[:, 0],
                y=arr[:, 1],
                z=arr[:, 2],
                mode='markers',
                marker=dict(
                    size=4,
                    color=arr[:, 3],
                    colorscale='Jet',
                    showscale=True,
                    colorbar=dict(title="CO2")
                ),
                name="Trajectoire Drone"
            ))

    # Source estimée
    fig.add_trace(go.Scatter3d(
        x=[x_est[1]],
        y=[x_est[2]],
        z=[x_est[3]],
        mode='markers',
        marker=dict(size=10, color='red', symbol='diamond'),
        name="Source Estimée"
    ))

    fig.update_layout(
        scene=dict(
            xaxis=dict(range=[XMIN - 2, XMAX + 2]),
            yaxis=dict(range=[YMIN - 2, YMAX + 2]),
            zaxis=dict(range=[ZMIN, ZMAX + 2]),
            aspectmode="data"
        ),
        margin=dict(l=0, r=0, b=0, t=40)
    )

    return fig

# ============================================================
# 7️⃣ LANCEMENT
# ============================================================

if __name__ == "__main__":
    app.run(debug=False, port=8050)