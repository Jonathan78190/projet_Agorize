#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
import random

# --- CONFIGURATION ---
TOPIC_IMAGE_INPUT = "/hires_front_small_color"
TOPIC_YOLO_OUTPUT = "/yolo/front/detections"

# TEMPS D'ATTENTE ENTRE DEUX DÉTECTIONS (en secondes de simulation)
DETECTION_COOLDOWN = 1.0 

IMAGE_WIDTH = 1280
IMAGE_HEIGHT = 800

class YoloSimulatorNode(Node):
    def __init__(self):
        super().__init__('yolo_simulator_node')
        
        # On s'abonne à l'image EXACTEMENT comme la fusion
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=10)
        
        self.sub = self.create_subscription(
            Image, 
            TOPIC_IMAGE_INPUT, 
            self.image_callback, 
            qos_profile=qos
        )
        
        self.pub = self.create_publisher(Float32MultiArray, TOPIC_YOLO_OUTPUT, 10)
        
        self.last_detection_time = 0.0

        self.get_logger().info("SIMULATEUR YOLO STRICTEMENT SYNCHRONISÉ DÉMARRÉ.")

    def image_callback(self, msg):
        # 1. On prend le timestamp EXACT de l'image qui vient d'arriver
        ts_sec = float(msg.header.stamp.sec)
        ts_nsec = float(msg.header.stamp.nanosec)
        current_time = ts_sec + ts_nsec * 1e-9
        
        # Sécurité : Si le bag recommence au début
        if current_time < self.last_detection_time:
            self.last_detection_time = 0.0

        # On prépare le message
        data = [ts_sec, ts_nsec]
        
        # Est-ce que le délai est passé ?
        if current_time - self.last_detection_time >= DETECTION_COOLDOWN:
            self.last_detection_time = current_time
            
            # --- ON GÉNÈRE UNE DÉTECTION ---
            data.append(1.0) # 1 détection
            
            score = random.uniform(0.85, 0.99)
            cls_id = float(random.choice([1, 2, 3])) # 1=Humain, 2=Arme, 3=Mine
            
            w = random.uniform(80, 120)
            h = random.uniform(80, 120)
            cx = (IMAGE_WIDTH / 2) + random.uniform(-200, 200)
            cy = (IMAGE_HEIGHT / 2) + random.uniform(-100, 100)
            x1 = cx - (w / 2)
            y1 = cy - (h / 2)
            
            data.extend([score, cls_id, x1, y1, w, h])
            self.get_logger().info(f"--> Yolo publié pour l'image T={current_time:.2f}s")
            
        else:
            # --- PAS DE DÉTECTION, MAIS ON ENVOIE QUAND MÊME LE TIMESTAMP ---
            data.append(0.0)

        # Publication
        msg_out = Float32MultiArray()
        msg_out.data = data
        self.pub.publish(msg_out)

def main(args=None):
    rclpy.init(args=args)
    node = YoloSimulatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
