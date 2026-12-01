#!/usr/bin/env python3
import math
import time
import threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import String
from irobot_create_msgs.action import DriveDistance, RotateAngle


class TridentNavigator(Node):
    def __init__(self):
        super().__init__('trident_navigator')

        # --- COURSE DIMENSIONS (in meters) ---
        self.stem_dist = 1.0          # Start to 4-way intersection
        self.straight_branch = 1.0    # Intersection straight to Red
        self.side_out_dist = 1.0      # Intersection left/right out to side lane
        self.side_up_dist = 1.0       # Side lane forward up to Blue/Yellow

        # --- EXPLICIT ROS 2 TURN ANGLES (Right-Hand Rule) ---
        self.LEFT_90 = math.pi / 2.0    # +1.5708 rad = Counter-Clockwise (LEFT)
        self.RIGHT_90 = -math.pi / 2.0  # -1.5708 rad = Clockwise (RIGHT)
        self.TURN_180 = math.pi         # +3.1416 rad = 180-degree turnaround

        # Speeds & Timers
        self.drive_speed = 0.20       # meters/sec
        self.turn_speed = 0.45        # radians/sec
        self.unload_wait_sec = 3.0    # Wait 3s AFTER turning around at drop-off
        self.read_wait_sec = 2.0      # Pause 2s at intersection to "read" block

        self.is_busy = False

        # Action clients
        self.drive_client = ActionClient(self, DriveDistance, '/drive_distance')
        self.rotate_client = ActionClient(self, RotateAngle, '/rotate_angle')

        # Subscribe to color topic & publish status
        self.color_sub = self.create_subscription(String, '/target_color', self.color_callback, 10)
        self.status_pub = self.create_publisher(String, '/nav_status', 10)

        self.get_logger().info('Waiting for Create 3 movement action servers...')
        self.drive_client.wait_for_server()
        self.rotate_client.wait_for_server()
        self.get_logger().info('Ready! Publish "all" (Red -> Blue -> Yellow -> Start) or "red"/"blue"/"yellow" to /target_color.')

    def color_callback(self, msg: String):
        cmd = msg.data.strip().lower()
        if self.is_busy:
            self.get_logger().warn(f'Currently running a path. Ignoring "{cmd}".')
            return

        if cmd in ['all', 'run all', 'test']:
            self.is_busy = True
            threading.Thread(target=self.run_full_course_thread, daemon=True).start()
            return

        if cmd in ['red', 'blue', 'yellow']:
            self.is_busy = True
            threading.Thread(target=self.run_single_from_start_thread, args=(cmd,), daemon=True).start()
            return

        self.get_logger().warn(f'Unknown command "{cmd}". Expected: all, red, blue, or yellow.')

    def drive(self, distance_m: float):
        """Drive straight forward (+) or backward (-) in meters."""
        goal = DriveDistance.Goal()
        goal.distance = float(distance_m)
        goal.max_translation_speed = self.drive_speed
        done_event = threading.Event()
        send_future = self.drive_client.send_goal_async(goal)

        def on_goal_response(fut):
            goal_handle = fut.result()
            if not goal_handle.accepted:
                self.get_logger().error('Drive goal rejected!')
                done_event.set()
                return
            goal_handle.get_result_async().add_done_callback(lambda _: done_event.set())

        send_future.add_done_callback(on_goal_response)
        done_event.wait()
        time.sleep(0.3)

    def rotate(self, angle_rad: float):
        """Rotate in place: (+) = LEFT (CCW), (-) = RIGHT (CW)."""
        goal = RotateAngle.Goal()
        goal.angle = float(angle_rad)
        goal.max_rotation_speed = self.turn_speed
        done_event = threading.Event()
        send_future = self.rotate_client.send_goal_async(goal)

        def on_goal_response(fut):
            goal_handle = fut.result()
            if not goal_handle.accepted:
                self.get_logger().error('Rotate goal rejected!')
                done_event.set()
                return
            goal_handle.get_result_async().add_done_callback(lambda _: done_event.set())

        send_future.add_done_callback(on_goal_response)
        done_event.wait()
        time.sleep(0.3)

    def publish_status(self, text: str):
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    # --- BRANCH ROUTINES (Start at Center Intersection Facing North, End at Center Intersection Facing North) ---

    def branch_red_from_intersection(self):
        self.get_logger().info('--- RED: Driving 1.0m forward to RED ---')
        self.drive(self.straight_branch)          # Arrive at Red facing North

        self.get_logger().info('At RED: Turning 180 first, THEN waiting 3s...')
        self.rotate(self.TURN_180)                # Turn 180 to face South
        self.publish_status('arrived_red')
        time.sleep(self.unload_wait_sec)          # Wait 3s while turned around

        self.get_logger().info('Returning to center intersection from RED...')
        self.drive(self.straight_branch)          # Drive 1.0m forward (South) to intersection
        self.rotate(self.TURN_180)                # Turn 180 to face North (original direction)
        self.publish_status('at_intersection')

    def branch_blue_from_intersection(self):
        self.get_logger().info('--- BLUE: Left (+90) -> 1.0m Out -> Right (-90) -> 1.0m Up ---')
        self.rotate(self.LEFT_90)                 # Face West (Left)
        self.drive(self.side_out_dist)            # Drive 1.0m West
        self.rotate(self.RIGHT_90)                # Face North (Forward)
        self.drive(self.side_up_dist)             # Drive 1.0m North to Blue

        self.get_logger().info('At BLUE: Turning 180 first, THEN waiting 3s...')
        self.rotate(self.TURN_180)                # Turn 180 to face South
        self.publish_status('arrived_blue')
        time.sleep(self.unload_wait_sec)          # Wait 3s while turned around

        self.get_logger().info('Returning to center intersection from BLUE...')
        self.drive(self.side_up_dist)             # Drive 1.0m forward (South) to cross-lane
        self.rotate(self.LEFT_90)                 # Facing South -> Left (+90) faces East (toward center)
        self.drive(self.side_out_dist)            # Drive 1.0m forward (East) to center intersection
        self.rotate(self.LEFT_90)                 # Facing East -> Left (+90) faces North (original direction)
        self.publish_status('at_intersection')

    def branch_yellow_from_intersection(self):
        self.get_logger().info('--- YELLOW: Right (-90) -> 1.0m Out -> Left (+90) -> 1.0m Up ---')
        self.rotate(self.RIGHT_90)                # Face East (Right)
        self.drive(self.side_out_dist)            # Drive 1.0m East
        self.rotate(self.LEFT_90)                 # Face North (Forward)
        self.drive(self.side_up_dist)             # Drive 1.0m North to Yellow

        self.get_logger().info('At YELLOW: Turning 180 first, THEN waiting 3s...')
        self.rotate(self.TURN_180)                # Turn 180 to face South
        self.publish_status('arrived_yellow')
        time.sleep(self.unload_wait_sec)          # Wait 3s while turned around

        self.get_logger().info('Returning to center intersection from YELLOW...')
        self.drive(self.side_up_dist)             # Drive 1.0m forward (South) to cross-lane
        self.rotate(self.RIGHT_90)                # Facing South -> Right (-90) faces West (toward center)
        self.drive(self.side_out_dist)            # Drive 1.0m forward (West) to center intersection
        self.rotate(self.RIGHT_90)                # Facing West -> Right (-90) faces North (original direction)
        self.publish_status('at_intersection')

    # --- FULL COURSE SEQUENCES ---

    def run_full_course_thread(self):
        try:
            self.get_logger().info('=== STARTING FULL COURSE: RED -> BLUE -> YELLOW -> START ===')

            # 1. Start -> Center Intersection
            self.get_logger().info('Driving 1.0m from Start to center intersection...')
            self.drive(self.stem_dist)
            self.get_logger().info('At intersection: Pausing 2s to read 1st block (RED)...')
            time.sleep(self.read_wait_sec)

            # 2. Red -> Center Intersection (facing North)
            self.branch_red_from_intersection()
            self.get_logger().info('At intersection: Pausing 2s to read 2nd block (BLUE)...')
            time.sleep(self.read_wait_sec)

            # 3. Blue -> Center Intersection (facing North)
            self.branch_blue_from_intersection()
            self.get_logger().info('At intersection: Pausing 2s to read 3rd block (YELLOW)...')
            time.sleep(self.read_wait_sec)

            # 4. Yellow -> Center Intersection (facing North)
            self.branch_yellow_from_intersection()

            # 5. Center Intersection -> Start (facing North)
            self.get_logger().info('All 3 blocks delivered! Returning to START...')
            self.rotate(self.TURN_180)            # Turn 180 to face South (toward Start)
            self.drive(self.stem_dist)            # Drive 1.0m forward onto Start
            self.rotate(self.TURN_180)            # Turn 180 to face North (original start heading)
            self.publish_status('at_start')
            self.get_logger().info('=== FULL COURSE COMPLETE! Back at START facing forward. ===')
        finally:
            self.is_busy = False

    def run_single_from_start_thread(self, color: str):
        try:
            self.get_logger().info(f'=== SINGLE TEST ({color.upper()}): Start -> Intersection -> {color.upper()} -> Start ===')
            self.drive(self.stem_dist)
            time.sleep(self.read_wait_sec)

            if color == 'red':
                self.branch_red_from_intersection()
            elif color == 'blue':
                self.branch_blue_from_intersection()
            elif color == 'yellow':
                self.branch_yellow_from_intersection()

            self.rotate(self.TURN_180)
            self.drive(self.stem_dist)
            self.rotate(self.TURN_180)
            self.publish_status('at_start')
            self.get_logger().info(f'=== {color.upper()} TEST COMPLETE! Back at START. ===')
        finally:
            self.is_busy = False


def main(args=None):
    rclpy.init(args=args)
    node = TridentNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


            if __name__ == '__main__':
    main()
