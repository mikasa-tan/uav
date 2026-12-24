"""Executor acknowledgement is required before a committed curve can seed handover."""
import types
import time
import unittest
from unittest.mock import patch

import test_static_free_space as static


class ExecutionAckTests(unittest.TestCase):
    def test_fast_solver_waits_for_real_activation(self):
        node,module,_=static.StaticNodeTests().setup_node()
        node._ensure_slot_state();node.execution_enabled=True
        node.slots.commit(10.2);node.issued=[(7,static.straight(10.2),10.3)]
        node.executor_state=dict(id=6,pending_id=7,until=10.2)
        def ack(_):node.executor_state=dict(id=7,pending_id=-1,until=10.3)
        with patch.object(module.time,'sleep',side_effect=ack):
            result=node.await_prior_activation(static.straight(10.3),time.perf_counter()+.1)
        self.assertTrue(result['confirmed'])

    def test_missing_ack_is_not_permission(self):
        node,_,_=static.StaticNodeTests().setup_node()
        node._ensure_slot_state();node.execution_enabled=True
        node.slots.commit(10.2);node.issued=[(7,static.straight(10.2),10.3)]
        node.executor_state=dict(id=6,pending_id=7,until=10.2)
        result=node.await_prior_activation(static.straight(10.3),time.perf_counter())
        self.assertFalse(result['confirmed'])
        self.assertLess(result['wait_ms'],10.)

    def test_queued_slot_can_seed_boundary_but_needs_later_activation(self):
        node,_,_=static.StaticNodeTests().setup_node()
        node._ensure_slot_state();node.execution_enabled=True;node.cycle_period=.1
        curve=static.straight(10.2)
        node.issued=[(7,curve,10.3)]
        node.executor_status(types.SimpleNamespace(data=(
            'event=queued;active_id=-1;pending_id=7;stamp=10.195000000;'
            'active_until=0.000000000;server_session=session_a;'
            'active_slot_start=-1.000000000;last_slot_start=10.200000000')))
        self.assertIs(node.active_curve(10.2),curve)
        self.assertIsNone(node.active_curve(10.26))
        node.executor_status(types.SimpleNamespace(data=(
            'event=activated;active_id=7;pending_id=-1;stamp=10.205000000;'
            'active_until=10.300000000;server_session=session_a;'
            'active_slot_start=10.200000000;last_slot_start=10.200000000')))
        self.assertIs(node.active_curve(10.21),curve)
        self.assertIs(node.active_curve(10.203),curve)  # /clock callback lagged ACK by 2 ms.
        self.assertIsNone(node.active_curve(10.18))   # 25 ms future ACK is not admissible.

    def test_newer_queued_slot_wins_over_outgoing_active_curve(self):
        node,_,_=static.StaticNodeTests().setup_node()
        node._ensure_slot_state();node.execution_enabled=True;node.cycle_period=.1
        outgoing=static.straight(10.1);incoming=static.straight(10.2)
        node.issued=[(6,outgoing,10.2),(7,incoming,10.3)]
        node.executor_status(types.SimpleNamespace(data=(
            'event=queued;active_id=6;pending_id=7;stamp=10.195000000;'
            'active_until=10.200000000;server_session=session_a;'
            'active_slot_start=10.100000000;last_slot_start=10.200000000')))
        self.assertIs(node.active_curve(10.2),incoming)

    def test_broken_chain_never_publishes_a_retimed_first_slot(self):
        node,module,ros=static.StaticNodeTests().setup_node()
        node._ensure_slot_state()
        node.execution_enabled=True
        node.slots.commit(10.1)
        node.chain_broken_reason='latest_moving_state_inconsistent'
        ros.Time.now.side_effect=lambda:types.SimpleNamespace(to_sec=lambda:10.15)
        with patch.object(module,'live_markers',return_value=object()):
            node.tick(None)
        self.assertFalse(node.trajectory_pub.publish.called)
        self.assertEqual(node.slots.last_committed,10.1)
        self.assertEqual(node.chain_broken_reason,'latest_moving_state_inconsistent')

    def test_issued_curve_is_not_treated_as_executor_active(self):
        node, _, _ = static.StaticNodeTests().setup_node()
        node._ensure_slot_state()
        node.execution_enabled = True
        node.cycle_period = .1
        curve = static.straight(10.2)
        node.issued = [(7, curve, 10.3)]
        self.assertIsNone(node.active_curve(10.25))
        node.executor_status(types.SimpleNamespace(data=(
            'event=activated;active_id=7;pending_id=-1;stamp=10.250000000;'
            'active_until=10.300000000;server_session=session_a;active_slot_start=10.200000000')))
        self.assertIs(node.active_curve(10.25), curve)
        self.assertIsNone(node.active_curve(10.36))

    def test_executor_restart_revokes_old_confirmation(self):
        node, _, _ = static.StaticNodeTests().setup_node()
        node._ensure_slot_state()
        node.execution_enabled = True
        node.cycle_period = .1
        curve = static.straight(10.2)
        node.issued = [(7, curve, 10.3)]
        node.executor_status(types.SimpleNamespace(data=(
            'event=activated;active_id=7;pending_id=-1;stamp=10.250000000;'
            'active_until=10.300000000;server_session=session_a;active_slot_start=10.200000000')))
        node.executor_status(types.SimpleNamespace(data=(
            'event=ready;active_id=-1;pending_id=-1;stamp=10.260000000;'
            'active_until=0.000000000;server_session=session_b;active_slot_start=-1.000000000')))
        self.assertIsNone(node.active_curve(10.26))
        self.assertFalse(node.issued)


if __name__ == '__main__':
    unittest.main()
