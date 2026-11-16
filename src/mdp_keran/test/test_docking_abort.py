"""Unacknowledged docking aborts persist across task changes and service failures."""
from concurrent.futures import Future
from unittest.mock import Mock
import pytest
import rclpy
from std_msgs.msg import String
from std_srvs.srv import SetBool
from mdp_keran.docking_abort_node import DockingAbortNode


@pytest.fixture
def node():
    rclpy.init();value=DockingAbortNode()
    value.client=Mock();value.client.service_is_ready.return_value=False
    try:yield value
    finally:value.destroy_node();rclpy.shutdown()


def test_unavailable_service_is_unconfirmed_and_abort_survives_navigation(node):
    node.state_cb(String(data='TIMEOUT'));node.tick()
    assert node.requested and 'service_unavailable' in node.last_status
    node.state_cb(String(data='NAVIGATE'));node.tick()
    assert node.requested
    node.client.call_async.assert_not_called()


def test_only_disable_is_sent_and_acknowledgement_clears_request(node):
    future=Future();node.client.service_is_ready.return_value=True
    node.client.call_async.return_value=future
    node.state_cb(String(data='TIMEOUT'));node.tick()
    assert node.client.call_async.call_args.args[0].data is False
    future.set_result(SetBool.Response(success=True));node.tick()
    assert not node.requested and node.last_status=='docking_stop_acknowledged'


def test_rejected_disable_is_not_reported_as_stopped(node):
    future=Future();node.client.service_is_ready.return_value=True
    node.client.call_async.return_value=future
    node.state_cb(String(data='TIMEOUT'));node.tick()
    future.set_result(SetBool.Response(success=False));node.tick()
    assert node.requested and node.last_status=='docking_stop_unconfirmed: retrying'
