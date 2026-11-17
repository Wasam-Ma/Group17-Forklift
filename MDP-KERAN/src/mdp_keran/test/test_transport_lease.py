"""The transport adapter cannot leave a moving follower alive after loss."""
import json
import pytest
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String
from std_srvs.srv import SetBool
from mdp_keran.follower_node import FollowerNode
from test_follower_handoff import Recorder,feed


@pytest.fixture
def follower(monkeypatch):
    wall=[100.];monkeypatch.setattr('mdp_keran.follower_node.time.monotonic',lambda:wall[0])
    rclpy.init();node=FollowerNode(parameter_overrides=[Parameter('footprint_profile',value='loaded'),
        Parameter('enabled',value=False),Parameter('control_lease_topic',value='/mdp/transport/lease')])
    node.pub=Recorder();node.task_state_cb(String(data='TRANSPORT_REQUESTED'))
    yield node,wall
    node.destroy_node();rclpy.shutdown()


def lease(node):
    msg=String(data=json.dumps(dict(stamp_ns=node.get_clock().now().nanoseconds,enabled=True)))
    node.lease_cb(msg);return msg


def test_fresh_lease_never_automatically_acquires_control(follower):
    node,wall=follower;lease(node);feed(node);node.tick()
    assert not node.owns_control and not node.pub.messages
    assert not node.set_control(SetBool.Request(data=True),SetBool.Response()).success


@pytest.mark.parametrize('fault',['missing','replay','disabled','malformed'])
def test_adapter_loss_or_replay_stops_once_and_releases(follower,fault):
    node,wall=follower
    feed(node);wall[0]+=.6;feed(node);msg=lease(node)
    assert node.set_control(SetBool.Request(data=True),SetBool.Response()).success
    feed(node,goal=(1.,0.,0.));node.tick();assert node.pub.messages[-1].twist.linear.x>0
    if fault=='missing':wall[0]+=1.
    elif fault=='replay':node.lease_cb(msg)
    elif fault=='disabled':node.lease_cb(String(data=json.dumps(dict(stamp_ns=node.get_clock().now().nanoseconds,enabled=False))))
    elif fault=='malformed':node.lease_cb(String(data='bad'))
    node.tick();assert not node.owns_control and node.last_status=='control_lease_expired'
    assert node.pub.messages[-1].twist.linear.x==node.pub.messages[-1].twist.angular.z==0.
    count=len(node.pub.messages);node.tick();node.stop_for_shutdown();assert len(node.pub.messages)==count


def test_requested_transport_also_requires_loaded_profile():
    rclpy.init();node=FollowerNode();node.pub=Recorder()
    try:
        node.task_state_cb(String(data='TRANSPORT_REQUESTED'))
        assert not node.owns_control and node.last_status=='loaded_profile_required'
    finally:node.destroy_node();rclpy.shutdown()
