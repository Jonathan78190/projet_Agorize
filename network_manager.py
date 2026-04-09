import json
import os
import subprocess
import socket
import time

class NetworkManager:
    def __init__(self, cfg_path="config_network.json"):
        self.cfg_path = cfg_path
        self.config = {
            "wifi_ssid": "",
            "wifi_password": "",
            "use_dhcp": True,
            "local_ip": "192.168.1.100",
            "udp_target_ip": "192.168.1.50",
            "udp_port": 5005
        }
        self.load_config()

    # ---------------------
    # JSON LOADING / SAVING
    # ---------------------
    def load_config(self):
        if os.path.exists(self.cfg_path):
            try:
                with open(self.cfg_path, "r") as f:
                    self.config.update(json.load(f))
            except:
                print("Erreur de chargement JSON → valeurs par défaut utilisées.")

        else:
            self.save_config()

    def save_config(self):
        with open(self.cfg_path, "w") as f:
            json.dump(self.config, f, indent=4)

    # ---------------------
    # NETWORK TESTS
    # ---------------------
    """"
    def ping_host(self, host):
        try:
            result = subprocess.run(
                ["ping", "-c", "1", "-W", "1", host],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE
            )
            return result.returncode == 0
        except:
            return False
    """



    def ping_host(ip):
        try:
            # Windows : -n 1 ; Linux/macOS : -c 1
            subprocess.check_output(["ping", "-n", "1", ip], shell=True)
            return True
        except subprocess.CalledProcessError:
            return False

    def udp_test(self, target_ip, port):
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.settimeout(1)
            sock.sendto(b"test", (target_ip, port))
            sock.close()
            return True
        except:
            return False
