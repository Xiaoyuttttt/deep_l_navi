import unittest

from subgoal_manager_abc import SubgoalManager


def feed(manager, winner, score=1.):
    nodes = manager.candidates()
    assert winner in nodes, (winner, nodes)
    return manager.update({i: score if i == winner else score+10 for i in nodes})


class ManagerTests(unittest.TestCase):
    def test_a_forward_and_backward(self):
        m = SubgoalManager(20, 'nomad_original')
        self.assertEqual(feed(m, 0)['current_subgoal'], 1)
        self.assertEqual(feed(m, 5)['current_subgoal'], 5)
        self.assertEqual(feed(m, 1)['current_subgoal'], 2)

    def test_b_confirmation_and_single_backtrack(self):
        m = SubgoalManager(20, 'soft_monotonic')
        feed(m, 0)
        a = feed(m, 5)
        self.assertEqual((a['current_subgoal'], a['advance_count']), (1, 1))
        b = feed(m, 1, 6)
        self.assertEqual((b['current_subgoal'], b['advance_count']), (1, 0))
        feed(m, 5)
        feed(m, 4)
        c = feed(m, 5)
        self.assertEqual((c['current_subgoal'], c['advance_count']), (6, 0))
        self.assertEqual(feed(m, 1, 6)['current_subgoal'], 6)

    def test_c_trigger_expand_global_success_and_lost(self):
        m = SubgoalManager(20, 'soft_monotonic_recovery')
        feed(m, 0)
        for _ in range(2):
            self.assertEqual(feed(m, 0, 6)['navigation_state'], 'TRACKING')
        t = feed(m, 0, 6)
        self.assertEqual(t['navigation_state'], 'RELOCALIZATION')
        self.assertEqual(m.candidates()[-1], 9)
        feed(m, 0, 6)
        self.assertEqual(len(m.candidates()), 21)
        for _ in range(2):
            self.assertEqual(feed(m, 15)['navigation_state'], 'RELOCALIZATION')
        s = feed(m, 16)
        self.assertTrue(s['relocalization_success'])
        self.assertEqual((s['navigation_state'], s['current_subgoal']), ('TRACKING', 17))
        # A fresh task must not inherit the previous state.
        n = SubgoalManager(20, 'soft_monotonic_recovery')
        feed(n, 0)
        for _ in range(3):
            feed(n, 0, 6)
        for _ in range(10):
            result = feed(n, 0, 6)
        self.assertEqual(result['navigation_state'], 'LOST')
        self.assertEqual(n.current_subgoal, 1)

    def test_bounds_and_state_isolation(self):
        a = SubgoalManager(2, 'nomad_original')
        b = SubgoalManager(2, 'soft_monotonic')
        self.assertEqual(a.candidates(), [0, 1, 2])
        self.assertEqual(feed(a, 2)['current_subgoal'], 2)
        self.assertEqual(feed(b, 0)['current_subgoal'], 1)
        self.assertEqual(b.closest_node, 0)


if __name__ == '__main__':
    unittest.main()
