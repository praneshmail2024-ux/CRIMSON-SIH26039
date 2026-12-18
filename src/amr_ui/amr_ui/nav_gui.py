import sys
import yaml
import cv2
import numpy as np
import math
from . import tools
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped, Twist, PoseArray, Pose # Added PoseArray and Pose
from nav_msgs.msg import Odometry, Path
from action_msgs.msg import GoalStatusArray
from PyQt6.QtWidgets import (QApplication, QWidget, QVBoxLayout, QHBoxLayout, 
                             QPushButton, QLabel, QFileDialog, QListWidget, QSlider, 
                             QGridLayout, QFrame, QSizePolicy)
from PyQt6.QtGui import QPixmap, QImage, QPainter, QPen, QColor, QPolygonF, QTransform
from PyQt6.QtCore import Qt, QTimer, QPointF

class RosBridge(Node):
    def __init__(self, ui_handle):
        super().__init__('nav_gui_node')
        self.ui = ui_handle
        self.init_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # New Publisher for Continuous Motion Engine
        self.mission_pub = self.create_publisher(PoseArray, '/team007/waypoint_mission', 10)
        
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.path_sub = self.create_subscription(Path, '/plan', self.path_cb, 10)
        self.status_sub = self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.status_cb, 10)

    def odom_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.ui.update_robot_state(p.x, p.y, yaw)

    def path_cb(self, msg):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.ui.update_planned_path(pts)

    def status_cb(self, msg):
        if msg.status_list and msg.status_list[-1].status == 4:
            self.ui.on_goal_reached()

class NavGui(QWidget):

    
    def __init__(self):
        super().__init__()
        # --- State ---
        self.robot_x, self.robot_y, self.robot_yaw = 0.0, 0.0, 0.0
        self.planned_path, self.history_path = [], []
        self.waypoints = []
        self.map_loaded, self.is_mission_active = False, False
        self.selection_mode, self.map_rotation = None, 0
        self.drag_start, self.drag_end = None, None
        self.zoom_factor, self.current_speed = 1.0, 0.2

        # --- Metadata ---
        self.origin, self.resolution = [0.0, 0.0, 0.0], 0.05
        self.raw_w, self.raw_h, self.display_scale = 0, 0, 1.0

        self.init_ui()
        self.ros_node = RosBridge(self)
        self.ros_timer = QTimer()
        self.ros_timer.timeout.connect(lambda: rclpy.spin_once(self.ros_node, timeout_sec=0))
        self.ros_timer.start(30)

        #-----tools--------

        self.gazebo_state = False
        self.ekf_state = False
        self.slam_state = False
        self.nav2_state = False
        self.rviz_state = False

    def toggle_gazebo(self):
        cmd = "source /opt/ros/humble/setup.bash && cd ~/team007 && source install/setup.bash && ros2 launch robot_description gazebo.launch.py"
        
        self.gazebo_state = tools.toggle_process(
            "gazebo", cmd, "gazebo.launch.py", self.gazebo_state
        )
        self.gazebo_btn.setStyleSheet("background: green;" if self.gazebo_state else "")

    def toggle_ekf(self):
        cmd = "source /opt/ros/humble/setup.bash && cd ~/team007 && source install/setup.bash && ros2 launch robot_description ekf.launch.py"
        
        self.ekf_state = tools.toggle_process(
            "ekf", cmd, "ekf.launch.py", self.ekf_state
        )
        self.ekf_btn.setStyleSheet("background: green;" if self.ekf_state else "")

    def toggle_slam(self):
        cmd = "source /opt/ros/humble/setup.bash && cd ~/team007 && source install/setup.bash && ros2 launch robot_description slam.launch.py"
        
        self.slam_state = tools.toggle_process(
            "slam", cmd, "slam.launch.py", self.slam_state
        )
        self.slam_btn.setStyleSheet("background: green;" if self.slam_state else "")

    def toggle_nav2(self):
        cmd = "source /opt/ros/humble/setup.bash && cd ~/team007 && source install/setup.bash && ros2 launch nav2_bringup bringup_launch.py map:=/home/vishwa/team007/src/robot_description/maps/map.yaml use_sim_time:=true"
        
        self.nav2_state = tools.toggle_process(
            "nav2", cmd, "bringup_launch.py", self.nav2_state
        )
        self.nav2_btn.setStyleSheet("background: green;" if self.nav2_state else "")

    def toggle_rviz(self):
        cmd = "source /opt/ros/humble/setup.bash && cd ~/team007 && source install/setup.bash && ros2 launch nav2_bringup rviz_launch.py"
        
        self.rviz_state = tools.toggle_process(
            "rviz", cmd, "rviz_launch.py", self.rviz_state
        )
        self.rviz_btn.setStyleSheet("background: green;" if self.rviz_state else "")

    def init_ui(self):
        self.setWindowTitle("ANS - Team 007 Ultimate GCS")
        self.setMinimumSize(1200, 900)
        self.setStyleSheet("""
            QWidget { background-color: #121212; color: #E0E0E0; font-family: 'Arial'; }
            QPushButton { background-color: #333; border: 1px solid #444; border-radius: 4px; padding: 10px; font-weight: bold; }
            QPushButton:hover { background-color: #444; }
            QFrame#MapBorder { border: 3px solid #ff0000; background-color: #000; }
        """)

        main_layout = QVBoxLayout(self)
        title = QLabel("Autonomous Navigation System")
        title.setStyleSheet("font-size: 32px; font-weight: bold; margin: 10px;")
        title.setAlignment(Qt.AlignmentFlag.AlignCenter)
        main_layout.addWidget(title)

        mid_layout = QHBoxLayout()
        
        # --- LEFT: MAP AREA ---
        map_col = QVBoxLayout()
        self.map_frame = QFrame()
        self.map_frame.setObjectName("MapBorder")
        self.map_frame.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        frame_l = QVBoxLayout(self.map_frame)
        frame_l.setContentsMargins(0, 0, 0, 0)
        
        self.map_label = QLabel("UPLOAD MAP TO START")
        self.map_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.map_label.mousePressEvent = self.on_press
        self.map_label.mouseMoveEvent = self.on_move
        self.map_label.mouseReleaseEvent = self.on_release
        frame_l.addWidget(self.map_label)
        map_col.addWidget(self.map_frame)

        # Map Rotation Slider
        rot_box = QHBoxLayout()
        rot_box.addWidget(QLabel("Map Rotation:"))
        self.rot_slider = QSlider(Qt.Orientation.Horizontal)
        self.rot_slider.setRange(0, 359)
        self.rot_slider.valueChanged.connect(self.update_rot)
        rot_box.addWidget(self.rot_slider)
        map_col.addLayout(rot_box)
        
        mid_layout.addLayout(map_col, stretch=8)

        # --- RIGHT: SIDEBAR ---
        sidebar = QVBoxLayout()
        g1 = QGridLayout()
        self.create_btn(g1, "Start", self.start_mission, 0, 0)
        self.wp_mode_btn = self.create_btn(g1, "Select WP", lambda: self.set_mode('waypoint'), 0, 1)
        self.create_btn(g1, "Upload Map", self.load_map, 1, 0)
        self.pose_btn = self.create_btn(g1, "Set Init Pose", lambda: self.set_mode('pose'), 1, 1)
        self.create_btn(g1, "Reset", self.clear_all, 1, 2)
        # ===== SYSTEM CONTROL BUTTONS =====

        self.gazebo_btn = self.create_btn(g1, "Gazebo", self.toggle_gazebo, 2, 0)
        self.ekf_btn = self.create_btn(g1, "EKF", self.toggle_ekf, 2, 1)
        self.slam_btn = self.create_btn(g1, "SLAM", self.toggle_slam, 2, 2)
        self.nav2_btn = self.create_btn(g1, "Nav2", self.toggle_nav2, 3, 0)
        self.rviz_btn = self.create_btn(g1, "RViz", self.toggle_rviz, 3, 1)
        
        # Continuous Motion Button (Added here)
        self.cont_btn = self.create_btn(g1, "Continuous Move", self.trigger_continuous_mission, 0, 2)
        self.cont_btn.setStyleSheet("background-color: #d35400; color: white;")
        
        sidebar.addLayout(g1)

        self.create_btn(sidebar, "Image Size +", lambda: self.adjust_zoom(0.1))
        self.create_btn(sidebar, "Image Size -", lambda: self.adjust_zoom(-0.1))

        sidebar.addWidget(QLabel("Waypoint List:"))
        self.wp_list = QListWidget()
        sidebar.addWidget(self.wp_list)

        # Manual Controls
        sidebar.addSpacing(20)
        t_grid = QGridLayout()
        self.create_btn(t_grid, "Forward", lambda: self.send_cmd(self.current_speed, 0.0), 0, 1)
        self.create_btn(t_grid, "Left", lambda: self.send_cmd(0.0, 0.6), 1, 0)
        stop_btn = self.create_btn(t_grid, "STOP", lambda: self.send_cmd(0.0, 0.0), 1, 1)
        stop_btn.setStyleSheet("background-color: #8b0000;")
        self.create_btn(t_grid, "Right", lambda: self.send_cmd(0.0, -0.6), 1, 2)
        self.create_btn(t_grid, "Reverse", lambda: self.send_cmd(-self.current_speed, 0.0), 2, 1)
        sidebar.addLayout(t_grid)

        sidebar.addStretch()
        mid_layout.addLayout(sidebar, stretch=2)
        main_layout.addLayout(mid_layout)



    def create_btn(self, layout, text, func, r=None, c=None):
        btn = QPushButton(text)
        btn.clicked.connect(func)
        if r is not None: layout.addWidget(btn, r, c)
        else: layout.addWidget(btn)
        return btn

    def set_mode(self, m):
        if self.selection_mode == m:
            self.selection_mode = None
        else:
            self.selection_mode = m
        self.pose_btn.setStyleSheet("background: red;" if self.selection_mode == 'pose' else "background: #333;")
        self.wp_mode_btn.setStyleSheet("background: blue;" if self.selection_mode == 'waypoint' else "background: #333;")

    def send_cmd(self, l, a):
        msg = Twist()
        msg.linear.x = float(l)
        msg.angular.z = float(a)
        self.ros_node.cmd_vel_pub.publish(msg)

    def update_rot(self, v): self.map_rotation = v; self.draw_everything()
    def adjust_zoom(self, d): self.zoom_factor = max(0.5, min(5.0, self.zoom_factor + d)); self.draw_everything()

    def load_map(self):
        path, _ = QFileDialog.getOpenFileName(self, "Open Map YAML", "", "YAML (*.yaml)")
        if path:
            with open(path, 'r') as f:
                conf = yaml.safe_load(f)
                self.resolution, self.origin = conf['resolution'], conf['origin']
                img_gray = cv2.imread(path.replace('.yaml', '.pgm'), cv2.IMREAD_GRAYSCALE)
                self.raw_h, self.raw_w = img_gray.shape
                img_color = cv2.cvtColor(img_gray, cv2.COLOR_GRAY2RGB)
                img_color[img_gray < 50] = [255, 0, 0]
                img_color[img_gray > 200] = [0, 0, 180]
                img_color[(img_gray >= 50) & (img_gray <= 200)] = [20, 20, 40]
                qi = QImage(img_color.data, self.raw_w, self.raw_h, self.raw_w * 3, QImage.Format.Format_RGB888)
                self.full_pixmap = QPixmap.fromImage(qi)
                self.map_loaded = True; self.update_scale(); self.draw_everything()

    def update_scale(self):
        cw, ch = self.map_label.width(), self.map_label.height()
        if self.raw_w > 0:
            self.display_scale = min(cw / self.raw_w, ch / self.raw_h)

    def resizeEvent(self, e): 
        if self.map_loaded: self.update_scale(); self.draw_everything()
        super().resizeEvent(e)

    def get_transform(self):
        cw, ch = self.map_label.width(), self.map_label.height()
        t = QTransform()
        t.translate(cw/2, ch/2)
        t.rotate(self.map_rotation)
        t.scale(self.zoom_factor, self.zoom_factor)
        t.translate(-cw/2, -ch/2)
        return t

    def screen_to_world(self, pos):
        cw, ch = self.map_label.width(), self.map_label.height()
        it, _ = self.get_transform().inverted()
        p = it.map(pos)
        ox = (cw - self.raw_w * self.display_scale) / 2
        oy = (ch - self.raw_h * self.display_scale) / 2
        wx = ((p.x() - ox) / self.display_scale * self.resolution) + self.origin[0]
        wy = (self.raw_h - (p.y() - oy) / self.display_scale) * self.resolution + self.origin[1]
        return wx, wy

    def draw_everything(self):
        if not self.map_loaded: return
        cw, ch = self.map_label.width(), self.map_label.height()
        pix = QPixmap(cw, ch); pix.fill(QColor("black"))
        painter = QPainter(pix); painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setTransform(self.get_transform())
        ox, oy = (cw - self.raw_w*self.display_scale)/2, (ch - self.raw_h*self.display_scale)/2
        painter.drawPixmap(int(ox), int(oy), self.full_pixmap.scaled(int(self.raw_w*self.display_scale), int(self.raw_h*self.display_scale), Qt.AspectRatioMode.KeepAspectRatio))
        def to_p(wx, wy):
            rx = (wx - self.origin[0]) / self.resolution * self.display_scale + ox
            ry = oy + (self.raw_h - (wy - self.origin[1]) / self.resolution) * self.display_scale
            return QPointF(rx, ry)
        if len(self.history_path) > 1:
            painter.setPen(QPen(QColor(255, 255, 0, 150), 2))
            for i in range(len(self.history_path)-1):
                painter.drawLine(to_p(*self.history_path[i]), to_p(*self.history_path[i+1]))
        if self.planned_path:
            painter.setPen(QPen(QColor(0, 255, 0), 3))
            for i in range(len(self.planned_path)-1):
                painter.drawLine(to_p(*self.planned_path[i]), to_p(*self.planned_path[i+1]))
        rp = to_p(self.robot_x, self.robot_y)
        painter.save(); painter.translate(rp.x(), rp.y()); painter.rotate(-math.degrees(self.robot_yaw))
        painter.setBrush(QColor("yellow")); painter.setPen(QPen(QColor("black"), 1))
        tri = QPolygonF([QPointF(15, 0), QPointF(-10, -8), QPointF(-10, 8)])
        painter.drawPolygon(tri); painter.restore()
        for wx, wy, yaw in self.waypoints:
            p = to_p(wx, wy); painter.save(); painter.translate(p.x(), p.y()); painter.rotate(-math.degrees(yaw))
            painter.setPen(QPen(QColor("cyan"), 2)); painter.drawEllipse(-5, -5, 10, 10); painter.drawLine(0, 0, 15, 0); painter.restore()
        if self.drag_start and self.drag_end:
            it, _ = self.get_transform().inverted(); ps, pe = it.map(self.drag_start), it.map(self.drag_end)
            painter.setPen(QPen(QColor(255, 255, 0), 2, Qt.PenStyle.DashLine)); painter.drawLine(ps, pe)
            ang = math.atan2(pe.y()-ps.y(), pe.x()-ps.x()); painter.save(); painter.translate(pe.x(), pe.y()); painter.rotate(math.degrees(ang))
            painter.setBrush(QColor("yellow")); painter.drawPolygon(QPolygonF([QPointF(0,0), QPointF(-10,-5), QPointF(-10,5)])); painter.restore()
        painter.end(); self.map_label.setPixmap(pix)

    def update_robot_state(self, x, y, yaw):
        self.robot_x, self.robot_y, self.robot_yaw = x, y, yaw
        if not self.history_path or math.dist([x,y], self.history_path[-1]) > 0.05:
            self.history_path.append((x, y))
        self.draw_everything()

    def update_planned_path(self, pts): self.planned_path = pts; self.draw_everything()
    def clear_all(self): self.history_path, self.waypoints, self.planned_path, self.is_mission_active = [], [], [], False; self.wp_list.clear(); self.draw_everything()
    def on_press(self, e): self.drag_start = e.position()
    def on_move(self, e): 
        if self.drag_start: self.drag_end = e.position(); self.draw_everything()
    def on_release(self, e):
        if not self.drag_start: return
        wx, wy = self.screen_to_world(self.drag_start); ex, ey = self.screen_to_world(e.position()); yaw = math.atan2(ey-wy, ex-wx)
        if self.selection_mode == 'pose':
            msg = PoseWithCovarianceStamped(); msg.header.frame_id, msg.header.stamp = "map", self.ros_node.get_clock().now().to_msg()
            msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = wx, wy, math.sin(yaw/2), math.cos(yaw/2); self.ros_node.init_pose_pub.publish(msg)
        elif self.selection_mode == 'waypoint':
            self.waypoints.append((wx, wy, yaw)); self.wp_list.addItem(f"WP {len(self.waypoints)}: {wx:.1f}, {wy:.1f}")
        self.drag_start = self.drag_end = None; self.draw_everything()

    def start_mission(self):
        self.selection_mode = None
        self.pose_btn.setStyleSheet("background: #333;")
        self.wp_mode_btn.setStyleSheet("background: #333;")
        if self.waypoints: self.is_mission_active = True; self.send_next_wp()

    # --- New Function for Continuous Mission ---
    def trigger_continuous_mission(self):
        if not self.waypoints:
            print("No waypoints selected for continuous motion!")
            return
        
        # Deselect modes
        self.selection_mode = None
        self.pose_btn.setStyleSheet("background: #333;")
        self.wp_mode_btn.setStyleSheet("background: #333;")

        mission_msg = PoseArray()
        mission_msg.header.frame_id = "map"
        mission_msg.header.stamp = self.ros_node.get_clock().now().to_msg()
        
        for wx, wy, yaw in self.waypoints:
            p = Pose()
            p.position.x, p.position.y = wx, wy
            p.orientation.z, p.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            mission_msg.poses.append(p)
        
        self.ros_node.mission_pub.publish(mission_msg)
        print(f"Continuous mission with {len(self.waypoints)} points sent to Engine.")
        
    def send_next_wp(self):
        if self.waypoints:
            w = self.waypoints[0]; m = PoseStamped(); m.header.frame_id, m.header.stamp = "map", self.ros_node.get_clock().now().to_msg()
            m.pose.position.x, m.pose.position.y, m.pose.orientation.z, m.pose.orientation.w = w[0], w[1], math.sin(w[2]/2), math.cos(w[2]/2); self.ros_node.goal_pub.publish(m)
            
    def on_goal_reached(self):
        if self.is_mission_active and self.waypoints:
            self.waypoints.pop(0); self.wp_list.takeItem(0)
            if self.waypoints: self.send_next_wp()
            else: self.is_mission_active = False



def main():
    rclpy.init(); app = QApplication(sys.argv); gui = NavGui(); gui.showMaximized(); sys.exit(app.exec())
if __name__ == '__main__': main()