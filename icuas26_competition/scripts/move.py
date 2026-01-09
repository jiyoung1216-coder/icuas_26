import rclpy
from rclpy.node import Node
from crazyflie_interfaces.srv import GoTo, Takeoff, Land
from geometry_msgs.msg import Point
import time

class CrazyflieMission(Node):
    def __init__(self):
        super().__init__('cf1_mission_node')
        
        # Generation of service clinet
        self.client_takeoff = self.create_client(Takeoff, 'cf_1/takeoff')
        self.client_goto = self.create_client(GoTo, 'cf_1/go_to')
        self.client_land = self.create_client(Land, 'cf_1/land')

        self.wait_for_services()

    def wait_for_services(self):
        while not self.client_takeoff.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting Takeoff Service...')
        while not self.client_goto.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting Goto Service...')
        while not self.client_land.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting Land Service...')
        self.get_logger().info('Ready to Flight')

    # Functions
    def send_takeoff(self, height=1.0, duration=3.0):
        req = Takeoff.Request()
        req.height = float(height)
        req.duration.sec = int(duration)
        req.duration.nanosec = 0
        req.group_mask = 0
        
        self.future = self.client_takeoff.call_async(req)
        self.get_logger().info(f'Takeoff: {height}m, Time: {duration}sec')

    def send_goto(self, x, y, z, yaw, duration):
        req = GoTo.Request()
        req.goal = Point(x=float(x), y=float(y), z=float(z))
        req.yaw = float(yaw)
        req.duration.sec = int(duration)
        req.duration.nanosec = 0
        req.relative = False
        req.group_mask = 0
        
        self.future = self.client_goto.call_async(req)
        self.get_logger().info(f'Goto: ({x}, {y}, {z}), Time: {duration}sec')

    def send_land(self, height=0.0, duration=3.0):
        req = Land.Request()
        req.height = float(height)
        req.duration.sec = int(duration)
        req.duration.nanosec = 0
        req.group_mask = 0
        
        self.future = self.client_land.call_async(req)

def main():
    rclpy.init()
    node = CrazyflieMission()

    try:
        # Take off
        takeoff_duration = 3.0
        node.send_takeoff(height=1.0, duration=takeoff_duration)
        time.sleep(takeoff_duration + 1.0) # waiting for takeoff

        # Goto first waypoint
        flight_time_1 = 5.0  
        hover_time = 5.0     
        
        node.send_goto(x=-2.23, y=-2.18, z=0.96, yaw=0.0, duration=flight_time_1) # waypoint_1
        time.sleep(flight_time_1 + hover_time) # waiting 5sec

        # Goto Second waypoint
        flight_time_2 = 4.0
        
        node.send_goto(x=-2.31, y=-2.04, z=1.98, yaw=0.0, duration=flight_time_2)
        time.sleep(flight_time_2 + hover_time)

        # Goto Last waypoint
        flight_time_3 = 6.0 
        
        node.send_goto(x=-5.0, y=-5.0, z=1.0, yaw=0.0, duration=flight_time_3)
        time.sleep(flight_time_3)

        # Land
        land_duration = 3.0
        node.send_land(height=0.0, duration=land_duration)
        time.sleep(land_duration)
        
        node.get_logger().info('Mission Completed')

    except KeyboardInterrupt:
        node.send_land() 
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()