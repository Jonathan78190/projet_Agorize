from PyQt6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QLabel, QLineEdit,
    QPushButton, QCheckBox, QGroupBox, QComboBox
)
from PyQt6.QtCore import Qt
import subprocess, platform, socket, struct


class NetworkTab(QWidget):
    def __init__(self):
        super().__init__()
        self.build_ui()

    # -----------------------------
    # BUILD UI
    # -----------------------------
    def build_ui(self):
        layout = QVBoxLayout()

        # --- WIFI ---
        wifi_box = QGroupBox("WiFi")
        v1 = QVBoxLayout()
        self.wifi_ssid = QLineEdit()
        self.wifi_password = QLineEdit()
        self.wifi_password.setEchoMode(QLineEdit.EchoMode.Password)
        v1.addWidget(QLabel("SSID :"))
        v1.addWidget(self.wifi_ssid)
        v1.addWidget(QLabel("Mot de passe :"))
        v1.addWidget(self.wifi_password)
        wifi_box.setLayout(v1)
        layout.addWidget(wifi_box)

        # --- IP BOX ---
        ip_box = QGroupBox("Adresse IP locale")
        v2 = QVBoxLayout()
        self.use_dhcp = QCheckBox("Utiliser DHCP")
        self.local_ip = QLineEdit()
        v2.addWidget(self.use_dhcp)
        v2.addWidget(QLabel("Adresse IP locale (si DHCP désactivé) :"))
        v2.addWidget(self.local_ip)
        ip_box.setLayout(v2)
        layout.addWidget(ip_box)

        # --- UDP BOX ---
        udp_box = QGroupBox("Transmission UDP")
        v3 = QVBoxLayout()
        self.udp_target_ip = QLineEdit()
        self.udp_port = QLineEdit("5005")
        v3.addWidget(QLabel("Adresse IP cible :"))
        v3.addWidget(self.udp_target_ip)
        v3.addWidget(QLabel("Port UDP :"))
        v3.addWidget(self.udp_port)

        # Combo pour sélectionner le type de donnée
        self.udp_data_type = QComboBox()
        self.udp_data_type.addItems([
            "double", "single",
            "int8", "int16", "int32",
            "uint8", "uint16", "uint32",
            "boolean"
        ])
        v3.addWidget(QLabel("Type de donnée à envoyer :"))
        v3.addWidget(self.udp_data_type)

        # Champ pour la valeur
        self.udp_data_value = QLineEdit("0")
        v3.addWidget(QLabel("Valeur à envoyer :"))
        v3.addWidget(self.udp_data_value)

        # Bouton d'envoi
        self.btn_udp_send = QPushButton("📤 Envoyer UDP")
        v3.addWidget(self.btn_udp_send)
        udp_box.setLayout(v3)
        layout.addWidget(udp_box)

        # --- CONTROLS ---
        btns = QHBoxLayout()
        self.btn_save = QPushButton("💾 Sauvegarder")
        self.btn_test = QPushButton("📡 Tester réseau")
        btns.addWidget(self.btn_save)
        btns.addWidget(self.btn_test)
        layout.addLayout(btns)

        # Status LED
        self.status_label = QLabel("● État réseau inconnu")
        self.status_label.setStyleSheet("color: gray; font-weight: bold;")
        layout.addWidget(self.status_label)

        layout.addStretch()
        self.setLayout(layout)

        # Connexion du bouton
        self.btn_udp_send.clicked.connect(self.send_udp)

    # -----------------------------
    # ENVOI UDP
    # -----------------------------


    def send_udp(self):
        ip = self.udp_target_ip.text()
        port = int(self.udp_port.text())
        dtype = self.udp_data_type.currentText()
        value = self.udp_data_value.text()

        try:
            if dtype == "double":
                data = struct.pack('<d', float(value))  # little-endian double
            elif dtype == "single":
                data = struct.pack('<f', float(value))  # little-endian float (single)
            elif dtype == "int8":
                data = int(value).to_bytes(1, byteorder='little', signed=True)
            elif dtype == "int16":
                data = int(value).to_bytes(2, byteorder='little', signed=True)
            elif dtype == "int32":
                data = int(value).to_bytes(4, byteorder='little', signed=True)
            elif dtype == "uint8":
                data = int(value).to_bytes(1, byteorder='little', signed=False)
            elif dtype == "uint16":
                data = int(value).to_bytes(2, byteorder='little', signed=False)
            elif dtype == "uint32":
                data = int(value).to_bytes(4, byteorder='little', signed=False)
            elif dtype == "boolean":
                val = 1 if value.lower() in ["1", "true", "on"] else 0
                data = val.to_bytes(1, byteorder='little')
            else:
                raise ValueError("Type inconnu")
        except Exception as e:
            self.status_label.setText(f"● Erreur conversion: {e}")
            self.status_label.setStyleSheet("color: red; font-weight: bold;")
            return

        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.sendto(data, (ip, port))
            sock.close()
            self.status_label.setText(f"● UDP envoyé à {ip}:{port} ({dtype})")
            self.status_label.setStyleSheet("color: blue; font-weight: bold;")
        except Exception as e:
            self.status_label.setText(f"● Erreur UDP: {e}")
            self.status_label.setStyleSheet("color: red; font-weight: bold;")


    # -----------------------------
    # PING HOST
    # -----------------------------
    def ping_host(self, ip):
        param = "-n" if platform.system().lower() == "windows" else "-c"
        try:
            subprocess.check_output(["ping", param, "1", ip], stderr=subprocess.STDOUT)
            return True
        except subprocess.CalledProcessError:
            return False

    # -----------------------------
    # TEST NETWORK
    # -----------------------------
    def test_network(self, netman):
        ip = netman.config["udp_target_ip"]
        if self.ping_host(ip):
            self.status_label.setText(f"● Ping OK ({ip})")
            self.status_label.setStyleSheet("color: green; font-weight: bold;")
        else:
            self.status_label.setText(f"● Ping échoué ({ip})")
            self.status_label.setStyleSheet("color: red; font-weight: bold;")

    # -----------------------------
    # LOAD / SAVE
    # -----------------------------
    def load_from_manager(self, netman):
        cfg = netman.config
        self.wifi_ssid.setText(cfg["wifi_ssid"])
        self.wifi_password.setText(cfg["wifi_password"])
        self.use_dhcp.setChecked(cfg["use_dhcp"])
        self.local_ip.setText(cfg["local_ip"])
        self.udp_target_ip.setText(cfg["udp_target_ip"])
        self.udp_port.setText(str(cfg["udp_port"]))

    def save_to_manager(self, netman):
        netman.config["wifi_ssid"] = self.wifi_ssid.text()
        netman.config["wifi_password"] = self.wifi_password.text()
        netman.config["use_dhcp"] = self.use_dhcp.isChecked()
        netman.config["local_ip"] = self.local_ip.text()
        netman.config["udp_target_ip"] = self.udp_target_ip.text()
        netman.config["udp_port"] = int(self.udp_port.text())
        netman.save_config()
        self.status_label.setText("● Configuration sauvegardée")
        self.status_label.setStyleSheet("color: orange; font-weight: bold;")
