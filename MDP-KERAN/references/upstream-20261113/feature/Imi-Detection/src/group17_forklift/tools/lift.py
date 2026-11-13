#!/usr/bin/env python3
"""Command the 0..0.40 m lift stroke; metres above lowest position."""
import argparse
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState


def main():
    ap=argparse.ArgumentParser();ap.add_argument('height',type=float,help='Lift displacement in metres above lowest position, 0..0.40.')
    args=ap.parse_args()
    if not 0<=args.height<=.4:ap.error('Lift displacement must be between 0 and 0.40 m; fork surface height = 0.091 + displacement.')
    rclpy.init();node=Node('forklift_lift_command',parameter_overrides=[Parameter('use_sim_time',Parameter.Type.BOOL,True)])
    state={}
    def callback(msg):state.update(zip(msg.name,msg.position))
    node.create_subscription(JointState,'/joint_states',callback,qos_profile_sensor_data)
    pub=node.create_publisher(JointTrajectory,'/lift_controller/joint_trajectory',10)
    deadline=time.monotonic()+15
    while rclpy.ok() and time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.05)
        if pub.get_subscription_count()>0 and 'fork_lift_joint' in state:break
    else:
        node.destroy_node();rclpy.shutdown();raise SystemExit('No lift controller or joint state. Start simulation first.')
    duration=max(2,abs(args.height-state['fork_lift_joint'])/.06)
    msg=JointTrajectory();msg.joint_names=['fork_lift_joint'];point=JointTrajectoryPoint();point.positions=[args.height];point.velocities=[0.0]
    point.time_from_start.sec=int(duration);point.time_from_start.nanosec=int((duration-int(duration))*1e9);msg.points=[point];pub.publish(msg)
    print(f'Lift target {args.height:.3f} m; current {state["fork_lift_joint"]:.3f} m; trajectory {duration:.1f} simulated seconds.',flush=True)
    # Slow virtual graphics can make simulated time advance much slower than wall time.
    end=time.monotonic()+max(60,duration*10+15);success=False
    while rclpy.ok() and time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.1)
        if abs(state.get('fork_lift_joint',-10)-args.height)<.005:success=True;break
    print('Lift reached target.' if success else f'Lift did not reach target; last feedback={state.get("fork_lift_joint",float("nan")):.6f} m. Inspect controller state and Gazebo joint drive.')
    node.destroy_node();rclpy.shutdown()
    if not success:raise SystemExit(1)


if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:
        print('\nStopped waiting; the controller retains its last target.')
        if rclpy.ok():rclpy.shutdown()
