import math 
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

#joint names
joints = ['X_joint', 'Y_joint', 'Z_joint', 'A_joint', 'B_joint', 'C_joint']

#home
center = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

#joint needed for the figure 8
side_joint = 0
updown_joint = 2


#How far each joint swings from center
side_joint_limit = 0.4
updown_joint_limit = 0.4

#Controls the figure 8
num_points = 50
loop_time = 8.0
loops = 2
start_time = 10

#convert seconds to duration
def to_duration(seconds: float) -> Duration:
    d = Duration()
    d.sec = int(seconds)
    d.nanosec = int((seconds - d.sec) * 1e9)
    return d

#make point for arm to go to
def make_point (angles, seconds):
    p = JointTrajectoryPoint()
    p.positions = angles
    p.time_from_start = to_duration(seconds)
    return p

def build_trajectory():
    points = [make_point(list(center), start_time)] # adds the starting point (home)

    for loop in range(loops): # number of loops
        for i in range (1, num_points +1): # number of ponts
            t = 2 * math.pi * i / num_points # how far along the figure 8 the arm is
            angle = list(center)
            angle[side_joint] += side_joint_limit * math.sin(t) # Traces the 8 from  side
            angle[updown_joint] += updown_joint_limit * math.sin(2*t) # Traces the 8 from updown 
            seconds = start_time + loop * loop_time + (i * loop_time / num_points) # Time to get to the point
            points.append(make_point(angle, seconds)) # adds each figure 8 point
    return points

#Node
class Figure8(Node):
    def __init__(self):
        super().__init__('figure8')
        self.client = ActionClient(self, FollowJointTrajectory, 'arctos_controller/follow_joint_trajectory')
    def run(self):
        self.get_logger().info("waiting for arm")
        self.client.wait_for_server() #wait unting the simulation demo is running
        goal = FollowJointTrajectory.Goal() #
        goal.trajectory.joint_names = joints #tells controller what joinst the angles are for when move
        goal.trajectory.points = build_trajectory() #puts the 81 points in

        total = goal.trajectory.points[-1].time_from_start.sec #how long the path will take
        self.get_logger().info(f"Sending trajectory with {len(goal.trajectory.points)} points, total time: {total} seconds")  #how many points + time for the figure 8
        
    
        send_future = self.client.send_goal_async(goal)  # send the goal to the controller
        rclpy.spin_until_future_complete(self, send_future)  # wait for the controller to answer
        goal_handle = send_future.result()  # did the controller take the job?

        if not goal_handle.accepted:
            self.get_logger().error("Controller rejected the trajectory")
            return

        
        result_future = goal_handle.get_result_async()  # ask for the final result
        rclpy.spin_until_future_complete(self, result_future)  # wait until the arm is done
        result = result_future.result().result  # get the result from the controller
        

        if result.error_code == 0: #check if the controller was successful
            self.get_logger().info("Trajectory completed successfully")
        else:
            self.get_logger().error(f"Trajectory failed with error code: {result.error_code}")
    
def main():
    rclpy.init() # start ROS2
    node = Figure8() # make node
    node.run() # do the figure 8
    node.destroy_node() 
    rclpy.shutdown()

if __name__ == '__main__':
    main()


        




