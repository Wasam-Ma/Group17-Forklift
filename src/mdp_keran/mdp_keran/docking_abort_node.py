"""Request docking disable on task abort; never publish velocity or enable motion."""
import time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from std_msgs.msg import String
from std_srvs.srv import SetBool


class DockingAbortNode(Node):
    def __init__(self):
        super().__init__('mdp_docking_abort')
        self.client=self.create_client(SetBool,'/docking/set_enabled')
        self.pub=self.create_publisher(String,'/mdp/docking_abort_status',10)
        self.create_subscription(String,'/task/state',self.state_cb,10)
        self.requested=False;self.future=None;self.last_attempt=-float('inf')
        self.last_status=None;self.request_epoch=0;self.state=None
        self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def status(self,value):
        if value!=self.last_status:
            self.pub.publish(String(data=value));self.last_status=value
            self.get_logger().info(value)

    def state_cb(self,msg):
        if msg.data==self.state:return
        self.state=msg.data
        if msg.data in ('TIMEOUT','IDLE','DONE'):
            self.requested=True;self.request_epoch+=1
            self.status('docking_stop_requested: '+msg.data)
        # A later navigation state cannot cancel an unacknowledged stop.

    def tick(self):
        if not self.requested:return
        now=time.monotonic()
        if self.future is not None:
            if not self.future.done():
                if now-self.last_attempt>1.:self.status('docking_stop_unconfirmed: awaiting_service')
                return
            try:
                accepted=self.future.result().success
            except Exception:accepted=False
            self.future=None
            if accepted and self.sent_epoch==self.request_epoch:
                self.requested=False;self.status('docking_stop_acknowledged');return
            self.status('docking_stop_unconfirmed: retrying')
        if now-self.last_attempt<.5:return
        if not self.client.service_is_ready():
            self.status('docking_stop_unconfirmed: service_unavailable');return
        self.last_attempt=now;self.sent_epoch=self.request_epoch
        self.future=self.client.call_async(SetBool.Request(data=False))


def main(args=None):
    rclpy.init(args=args);node=DockingAbortNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
