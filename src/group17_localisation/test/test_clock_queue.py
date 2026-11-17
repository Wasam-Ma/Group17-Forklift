import sys, unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from fusion_checks import ClockArrivalQueue
class QueueTests(unittest.TestCase):
 def test_wait_for_clock_preserves_original_packet(self):
  q=ClockArrivalQueue();msg=object()
  self.assertEqual(q.offer('imu',msg,1080000000,1000000000,0),'queued')
  self.assertEqual(q.drain(1050000000,.05),([],[]))
  self.assertEqual(q.drain(1080000000,.1),([('imu',msg)],[]))
 def test_timeout_rejects_even_when_clock_eventually_catches_up(self):
  q=ClockArrivalQueue();q.offer('imu',object(),1080000000,1000000000,0)
  self.assertEqual(q.drain(1100000000,.21)[1],[('imu',1080000000,'clock_catchup_timeout')])
 def test_large_future_not_queued(self):
  self.assertEqual(ClockArrivalQueue().offer('imu',object(),1200000000,1000000000,0),'future_stamp_exceeds_queue_bound')
 def test_queue_is_bounded(self):
  q=ClockArrivalQueue()
  for _ in range(64):q.offer('imu',object(),1080000000,1000000000,0)
  self.assertEqual(q.offer('imu',object(),1080000000,1000000000,0),'clock_arrival_queue_overflow')
if __name__=='__main__':unittest.main()
