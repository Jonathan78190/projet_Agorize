from PyQt6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QLabel, QGridLayout, QGroupBox,
    QLineEdit, QTableWidget, QTableWidgetItem, QSizePolicy, QSpacerItem,
    QPushButton, QButtonGroup, QTabWidget, QMainWindow
)
from PyQt6.QtCore import Qt

from custom_widgets import LedWidget, CircularGauge, ThreePositionSwitch
from network_tab import NetworkTab
from network_manager import NetworkManager


class MainWindow2(QMainWindow):
    def __init__(self):
        super().__init__()

        self.setWindowTitle("Télécommande Drone — Prototype (Material Dark)")
        self.setMinimumSize(1200, 720)

        self.netman = NetworkManager()

        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)

        self.tabs = QTabWidget()
        main_layout.addWidget(self.tabs)


        # ---- ONGLETS : UI DRONE ----
        self.ui_drone = QWidget()
        self.tabs.addTab(self.ui_drone, "🎮 Commandes Drone")

        # ---- ONGLETS : RÉSEAU ----
        self.network_tab = NetworkTab()
        self.tabs.addTab(self.network_tab, "🔌 Réseau")

        # Charger données JSON → UI réseau
        self.network_tab.load_from_manager(self.netman)

        # Connecter boutons réseau
        self.network_tab.btn_save.clicked.connect(
            lambda: self.network_tab.save_to_manager(self.netman)
        )
        self.network_tab.btn_test.clicked.connect(
            lambda: self.network_tab.test_network(self.netman)
        )

        # Test réseau auto au démarrage
        self.network_tab.test_network(self.netman)

        # ---- Construire ton UI drone dans ui_drone ----
        self._apply_theme()
        self._build_ui(self.ui_drone)

    def _apply_theme(self):
        self.setStyleSheet("""
            QWidget {
                background-color: #2b2d30;
                color: #dfe6e9;
                font-family: "Segoe UI", Arial;
                font-size: 11px;
            }
            QGroupBox {
                background-color: #2f3134;
                border: 1px solid #3a3c3f;
                border-radius: 6px;
                margin-top: 6px;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 8px;
                padding: 2px 4px;
                color: #f5f5f5;
                font-weight: bold;
            }
            QLabel#bigTitle {
                font-weight: bold;
                color: #33CCFF;
                font-size: 14px;
            }
            QLineEdit {
                background-color: #1f1f1f;
                color: #f0f0f0;
                border: 1px solid #444;
                border-radius: 4px;
                padding: 6px;
            }
            QTableWidget {
                background-color: #242526;
                gridline-color: #333;
                color: #eee;
            }
        """)

    def _build_ui(self, parent_widget):
        root = QVBoxLayout(parent_widget)
        root.setContentsMargins(12,12,12,12)
        root.setSpacing(10)

        # ---------------- Top LED bar (ENTRÉES) ----------------
        top_bar = QHBoxLayout()
        top_bar.addSpacerItem(QSpacerItem(8,1, QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed))
        names = ["INITIALISATION","DECOLLAGE","ATTENTE","BALAYAGE","RECONNAISSANCE","ESTAIR","ATTERRISSAGE"]
        self.leds = []
        for n in names:
            col = QVBoxLayout()
            lab = QLabel(n)
            lab.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lab.setStyleSheet("font-weight:600; font-size:10px;")
            led = LedWidget(diameter=48)
            col.addWidget(led, alignment=Qt.AlignmentFlag.AlignCenter)
            col.addWidget(lab)
            top_bar.addLayout(col)
            top_bar.addSpacerItem(QSpacerItem(6,1, QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed))
            self.leds.append(led)
        top_bar.addSpacerItem(QSpacerItem(8,1, QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed))
        root.addLayout(top_bar)

        # ---------------- Middle: main grid ----------------
        grid = QGridLayout()
        grid.setSpacing(12)

        # ---------------- Left: outputs (RECO / ESTAIRE) ----------------
        box_out = QGroupBox("")
        out_layout = QVBoxLayout()

        # Ligne pour RECO et ESTAIRE
        line1 = QHBoxLayout()

        # --- RECO ---
        g_reco = QGroupBox("")
        v_reco = QVBoxLayout()
        v_reco.addWidget(QLabel("Cible RECONNAISSANCE", objectName="bigTitle"))
        self.reco_edits = []

        for i in range(3):
            h = QHBoxLayout()
            le = QLineEdit("0.0")
            le.setFixedHeight(30)
            self.reco_edits.append(le)

            # boutons flèches
            btn_up = QPushButton("▲")
            btn_down = QPushButton("▼")
            btn_up.setFixedSize(25, 30)
            btn_down.setFixedSize(25, 30)

            def make_handler(line_edit, delta):
                return lambda: line_edit.setText(str(round(float(line_edit.text()) + delta, 1)))

            btn_up.clicked.connect(make_handler(le, 1))
            btn_down.clicked.connect(make_handler(le, -1))

            h.addWidget(le)
            h.addWidget(btn_up)
            h.addWidget(btn_down)
            v_reco.addLayout(h)

        g_reco.setLayout(v_reco)
        line1.addWidget(g_reco)

        # --- ESTAIRE ---
        g_est = QGroupBox("")
        v_est = QVBoxLayout()
        v_est.addWidget(QLabel("Cible ESTAIRE", objectName="bigTitle"))
        self.est_edits = []

        for i in range(3):
            h = QHBoxLayout()
            le = QLineEdit("0.0")
            le.setFixedHeight(30)
            self.est_edits.append(le)

            btn_up = QPushButton("▲")
            btn_down = QPushButton("▼")
            btn_up.setFixedSize(25, 30)
            btn_down.setFixedSize(25, 30)

            btn_up.clicked.connect(make_handler(le, 1))
            btn_down.clicked.connect(make_handler(le, -1))

            h.addWidget(le)
            h.addWidget(btn_up)
            h.addWidget(btn_down)
            v_est.addLayout(h)

        g_est.setLayout(v_est)
        line1.addWidget(g_est)

        out_layout.addLayout(line1)

        # ---------------- Switches ----------------
        sw_box = QGroupBox("")
        sw_layout = QVBoxLayout()

        # Ligne 1 : Offboard
        line_sw1 = QHBoxLayout()
        col_offboard = QVBoxLayout()
        col_offboard.addWidget(QLabel("Mode", objectName="bigTitle"))
        self.sw_offboard = ThreePositionSwitch(labels=("Init","Deco","Attente","Balay","Reco","Estair","Sol"))
        col_offboard.addWidget(self.sw_offboard)
        line_sw1.addLayout(col_offboard)
        sw_layout.addLayout(line_sw1)

        # Ligne 2 : Yaw et Cam
        line_sw2 = QHBoxLayout()
        # Yaw
        col_yaw = QVBoxLayout()
        col_yaw.addWidget(QLabel("Yaw", objectName="bigTitle"))
        self.sw_yaw = ThreePositionSwitch(labels=("-90","-45","0","45","90"))
        col_yaw.addWidget(self.sw_yaw)
        line_sw2.addLayout(col_yaw)
        # Cam
        col_cam = QVBoxLayout()
        col_cam.addWidget(QLabel("Cam", objectName="bigTitle"))
        self.sw_cam = ThreePositionSwitch(labels=("Front","Down","Grey"))
        col_cam.addWidget(self.sw_cam)
        line_sw2.addLayout(col_cam)
        sw_layout.addLayout(line_sw2)

        sw_box.setLayout(sw_layout)
        out_layout.addWidget(sw_box)

        # ---------------- Pushbuttons ----------------
        btn_box = QGroupBox("")
        btn_layout = QVBoxLayout()
        labels = ["OffBoard", "Arming", "Deco", "Atte", "Reco", "Gaz"]
        self.push_buttons = []

        # Fonction pour changer texte et couleur
        def toggle_button(btn):
            if btn.isChecked():
                btn.setText("ON")
                btn.setStyleSheet("background-color: #33CCFF; color: white;")
            else:
                btn.setText("OFF")
                btn.setStyleSheet("background-color: #222; color: white;")


        # Création 2 lignes de 3 boutons
        for i in range(0, 6, 3):
            line = QHBoxLayout()
            for j in range(3):
                col = QVBoxLayout()
                label = QLabel(labels[i+j], objectName="bigTitle")
                label.setAlignment(Qt.AlignmentFlag.AlignCenter)
                col.addWidget(label)

                btn = QPushButton("OFF")
                btn.setCheckable(True)  # permet le toggle ON/OFF
                # capture correcte de btn pour le toggle
                btn.toggled.connect(lambda checked, b=btn: toggle_button(b))

                col.addWidget(btn)
                line.addLayout(col)
                self.push_buttons.append(btn)
            btn_layout.addLayout(line)

        btn_box.setLayout(btn_layout)
        out_layout.addWidget(btn_box)



        out_layout.addWidget(btn_box)
        box_out.setLayout(out_layout)
        grid.addWidget(box_out, 0, 0, 2, 1)



        # ---------------- Center: gauges (ENTRÉES) ----------------
        center_box = QGroupBox("Etat et Jauges (ENTRÉES - affichage)")
        center_layout = QVBoxLayout()
        g_row = QHBoxLayout()
        self.g_yaw = CircularGauge(diameter=160, minv=-1, maxv=1, title="Desired Yaw")
        self.g_track_front = CircularGauge(diameter=120, minv=0, maxv=1, title="Tracking Front")
        self.g_track_down = CircularGauge(diameter=120, minv=0, maxv=1, title="Tracking Down")
        g_row.addWidget(self.g_yaw)
        g_row.addWidget(self.g_track_front)
        g_row.addWidget(self.g_track_down)
        center_layout.addLayout(g_row)
        center_box.setLayout(center_layout)
        grid.addWidget(center_box, 0, 1)

        # ---------------- Right: ALT/MODE + tables ----------------
        right_box = QGroupBox("")
        right_layout = QVBoxLayout()

        # --- ALTITUDE / MODE courant ---
        self.alt_display = QLineEdit("0.0")
        self.alt_display.setReadOnly(True)
        self.alt_display.setFixedWidth(120)
        self.mode_display = QLineEdit("Initialisation")
        self.mode_display.setReadOnly(True)
        self.mode_display.setFixedWidth(160)

        line_status = QHBoxLayout()
        line_status.addWidget(QLabel("ALTITUDE", objectName="bigTitle"))
        line_status.addWidget(self.alt_display)
        line_status.addSpacerItem(QSpacerItem(12,1, QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed))
        line_status.addWidget(QLabel("MODE COURANT", objectName="bigTitle"))
        line_status.addWidget(self.mode_display)
        right_layout.addLayout(line_status)

        # --- Tables et LED GAZ ---
        tables_row = QHBoxLayout()
        self.tables = []
        for title in ("POSITION","CIBLE YOLO","CIBLE GAZ"):
            g = QGroupBox(title)
            v = QVBoxLayout()
            tbl = QTableWidget(3,1)
            tbl.setFixedWidth(140)
            tbl.setFixedHeight(120)
            tbl.setHorizontalHeaderLabels([title])
            for r in range(3):
                tbl.setItem(r,0, QTableWidgetItem("0.0"))
            v.addWidget(tbl)
            g.setLayout(v)
            tables_row.addWidget(g)
            self.tables.append(tbl)

        gas_box = QGroupBox("GAZ Detecté")
        gb = QVBoxLayout()
        self.gas_led = LedWidget(diameter=56)
        gb.addWidget(self.gas_led, alignment=Qt.AlignmentFlag.AlignCenter)
        gas_box.setLayout(gb)
        tables_row.addWidget(gas_box)

        right_layout.addLayout(tables_row)
        right_box.setLayout(right_layout)
        grid.addWidget(right_box, 0, 2, 2, 1)

        # ---------------- Add grid to root ----------------
        root.addLayout(grid)

        # ---------------- Bottom status bar ----------------
        status = QHBoxLayout()
        self.status_lbl = QLabel("Status: Ready")
        status.addWidget(self.status_lbl)
        status.addSpacerItem(QSpacerItem(6,1, QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed))
        self.net_led = LedWidget(diameter=18)
        status.addWidget(QLabel("Net:"))
        status.addWidget(self.net_led)
        root.addLayout(status)

        # ---------------- Initial LED states ----------------
        for i,led in enumerate(self.leds):
            led.set_state(0)
        self.gas_led.set_state(0)

    

    # ---------- Public API ----------
    def set_altitude(self, value:float):
        self.alt_display.setText(f"{value:.2f}")

    def set_mode(self, mode:str):
        self.mode_display.setText(mode)

    def set_table_value(self, table_index:int, row:int, value:float):
        if 0 <= table_index < len(self.tables):
            tbl = self.tables[table_index]
            if 0 <= row < tbl.rowCount():
                tbl.setItem(row, 0, QTableWidgetItem(f"{value:.3f}"))

    def set_led_input(self, idx:int, state:int):
        if 0 <= idx < len(self.leds):
            self.leds[idx].set_state(state)

    def set_gas_led(self, state:int):
        self.gas_led.set_state(state)

    def get_reco(self):
        return [self._safe_float(e.text()) for e in self.reco_edits]

    def get_est(self):
        return [self._safe_float(e.text()) for e in self.est_edits]

    def get_switches(self):
        return {
            "offboard": self.sw_offboard.index(),
            "yaw": self.sw_yaw.index(),
            "cam": self.sw_cam.index()
        }

    def _safe_float(self, s):
        try:
            return float(s)
        except:
            return 0.0
