import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
import sys
import numpy as np
if __name__ == '__main__' and __file__.endswith('/test_detour.py'):
    import detour as d
else:
    from limo_gesture_nav import limo_early_detour as d


class TestEarly(unittest.TestCase):
    def setUp(self):
        self.x = np.array([.42, .43])
        self.y = np.array([.01, -.01])
        self.g = d.Guard()
        self.n = NS(detour=self.g, state='MAPPING', stuck_recovery=False, blocked=0,
                    side_only=False, scan=(3., self.x, self.y), command=None,
                    get_clock=lambda: NS(now=lambda: NS(nanoseconds=3000000000)),
                    halt=Mock(), event=Mock(), get_logger=Mock(), pose=lambda: (0,0,0),
                    active=((.8, 0, 0), 0, 0, 0), odom=(3., 0., 0., .05, 0.))
        self.g.depth = 2700000000, 2.95, True

    def test_distinct_scans(self):
        a = (1., self.x, self.y)
        self.assertFalse(self.g.update(1., a))
        self.assertFalse(self.g.update(1.05, a))
        self.assertTrue(self.g.update(1.1, (1.1, self.x, self.y)))
        self.assertFalse(self.g.update(3., (3., self.x, self.y+1)))

    def test_floor(self):
        self.assertFalse(d.depth_front(np.tile([.5, 0, .01], (20,1))))
        self.assertTrue(d.depth_front(np.tile([.5, 0, .2], (20,1))))
        self.assertFalse(d.depth_front(np.tile([.5, .8, .2], (20,1))))

    def test_side(self):
        self.assertFalse(d.lateral((0,0,0), (1,0)))
        self.assertFalse(d.lateral((0,0,0), (-1,0)))
        self.assertTrue(d.lateral((0,0,0), (.1,-.6)))

    def test_path(self):
        p = [(0., i*.05) for i in range(10)]
        self.assertTrue(d.safe_prefix((0,0,0), p, self.x, self.y))
        self.assertFalse(d.safe_prefix((0,0,0), p, self.y, self.x))
        self.assertFalse(d.safe_prefix((0,0,0), [(y,x) for x,y in p], self.x, self.y))
        self.assertFalse(d.safe_prefix((0,0,0), [(0,1)], self.x, self.y))

    def test_stop_priority(self):
        for s in ('LOCKED','PAUSED','WAIT_REAR','BACKUP','TURN_BACK','WAIT_RETURN'):
            self.n.state = s
            self.assertFalse(d.assess(self.n,3.))
        self.n.state = 'MAPPING'
        self.n.stuck_recovery = True
        self.assertFalse(d.assess(self.n,3.))
        self.n.stuck_recovery = False
        self.n.blocked = 2
        self.assertFalse(d.assess(self.n,3.))
        self.n.event.publish.assert_not_called()

    def test_replan(self):
        with patch.dict(sys.modules, {'std_msgs.msg': NS(String=NS)}):
            self.assertTrue(d.assess(self.n,3.))
            self.assertTrue(d.assess(self.n,3.1))
        self.n.event.publish.assert_called_once_with(NS(data='REPLAN'))

    def test_stale(self):
        self.assertTrue(d.assess(self.n,4.))
        self.n.halt.assert_called_once()
        self.n.event.publish.assert_not_called()

    def test_limit(self):
        self.assertEqual([self.g.retry(t) for t in (1,2,3,4,32)], [True,True,True,False,True])

    def test_no_path(self):
        self.n.state = 'IDLE'
        self.n.pending = None
        self.n.candidates = []
        self.g.wait_since = -14.
        self.assertTrue(d.assess(self.n,3.))
        self.n.halt.assert_called_once()

if __name__ == '__main__':
    unittest.main()
