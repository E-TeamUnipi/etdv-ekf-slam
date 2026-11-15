#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Odometry
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import math

from std_msgs.msg import Float64

class TFToPoseNode(Node):
    def __init__(self):
        super().__init__('metrics_evaluator_node')
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # --- Publishers ---
        self.pub_true_pose = self.create_publisher(PoseStamped, '/pacsim/true_pose', 10)
        self.pub_error = self.create_publisher(Point, '/ekf/error', 10)
        self.pub_rmse = self.create_publisher(Point, '/ekf/rmse', 10)
        
        # Manteniamo le metriche di latenza solo per l'IMU (che ora fa sia predizione che update)
        self.pub_imu_lat_p50 = self.create_publisher(Float64, '/ekf/imu_latency_p50', 10)
        self.pub_imu_lat_p99 = self.create_publisher(Float64, '/ekf/imu_latency_p99', 10)

        # --- Subscribers ---
        self.sub_ekf = self.create_subscription(Odometry, '/ekf/odometry', self.ekf_callback, 10)
        self.sub_imu_latency = self.create_subscription(Float64, '/ekf/imu_latency_ms', self.imu_latency_callback, 10)

        # --- Buffer ---
        self.imu_latency_buffer = []
        
        # --- Variabili di stato (Posa) ---
        self.sample_count = 0
        self.sum_sq_pos = 0.0      # Errore Euclideo (X,Y)
        self.sum_sq_theta = 0.0    # Errore Heading (Yaw)
        
        self.get_logger().info("Nodo Metriche Odometria (ATE & Yaw) avviato con successo!")

    def ekf_callback(self, msg):

        # Iniziamo a calcolare l'errore solo quando il veicolo si muove
        if self.sample_count == 0 and abs(msg.twist.twist.linear.x) < 0.05:
            return
        
        try:
            # Ricerca istantanea del ground truth ('car') rispetto alla mappa
            t = self.tf_buffer.lookup_transform('map', 'car', rclpy.time.Time())
            
            # Calcolo degli errori lineari
            error_x = msg.pose.pose.position.x - t.transform.translation.x
            error_y = msg.pose.pose.position.y - t.transform.translation.y
            
            # Calcolo Absolute Trajectory Error (ATE)
            ate = math.hypot(error_x, error_y)
            
            # Calcolo errore Heading
            yaw_ekf = 2.0 * math.atan2(msg.pose.pose.orientation.z, msg.pose.pose.orientation.w)
            yaw_true = 2.0 * math.atan2(t.transform.rotation.z, t.transform.rotation.w)
            
            raw_diff = yaw_ekf - yaw_true
            error_theta_rad = math.atan2(math.sin(raw_diff), math.cos(raw_diff))
            error_theta_deg = math.degrees(error_theta_rad)
            
            # Impacchettiamo ATE su X e Theta su Z (lasciamo Y a 0)
            error_msg = Point(x=ate, y=0.0, z=error_theta_deg)
            self.pub_error.publish(error_msg)
            
            # Aggiornamento somme e calcolo RMSE Globale
            self.sample_count += 1
            self.sum_sq_pos += ate**2
            self.sum_sq_theta += error_theta_deg**2
            
            rmse_msg = Point(
                x=math.sqrt(self.sum_sq_pos / self.sample_count),
                y=0.0,
                z=math.sqrt(self.sum_sq_theta / self.sample_count)
            )
            self.pub_rmse.publish(rmse_msg)
            
            # Pubblichiamo la posa vera per visualizzazione su Foxglove
            true_pose = PoseStamped()
            true_pose.header.stamp = msg.header.stamp
            true_pose.header.frame_id = 'map'
            true_pose.pose.position.x = t.transform.translation.x
            true_pose.pose.position.y = t.transform.translation.y
            true_pose.pose.orientation = t.transform.rotation
            self.pub_true_pose.publish(true_pose)
            
        except TransformException as ex:
            # Stampiamo un warning senza intasare il terminale
            self.get_logger().warn(f"Attesa TF map->car... : {ex}", throttle_duration_sec=2.0)


    def imu_latency_callback(self, msg):
        self.imu_latency_buffer.append(msg.data)
        if len(self.imu_latency_buffer) > 1000:
            self.imu_latency_buffer.pop(0)
            
        if len(self.imu_latency_buffer) >= 100:
            sorted_lats = sorted(self.imu_latency_buffer)
            self.pub_imu_lat_p50.publish(Float64(data=float(sorted_lats[int(0.50 * len(sorted_lats))])))
            self.pub_imu_lat_p99.publish(Float64(data=float(sorted_lats[int(0.99 * len(sorted_lats))])))


def main():
    rclpy.init()
    node = TFToPoseNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()