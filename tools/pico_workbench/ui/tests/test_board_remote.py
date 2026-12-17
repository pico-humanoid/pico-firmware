import sys
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from board_fsm_protocol import control_allowed, parse_state


class RemoteControlTests(unittest.TestCase):
    def test_legacy_and_arbitration(self):
        state = parse_state("# FSM_STATE,t_ms=23,source=SIMULATED,state=ZERO_TORQUE,"
                            "target=ZERO_TORQUE,pending=0,ack1=1,ack2=1,fault=NONE")
        self.assertFalse(control_allowed(state, "RCON"))
        self.assertTrue(control_allowed(state, "DAMP"))
        state["rc"] = "OFF"
        self.assertTrue(control_allowed(state, "RCON"))
        for state["rc"] in ("WAIT", "ACTIVE"):
            for cmd in ("RCON", "DAMP", "DEBUG", "VERIFY"):
                self.assertFalse(control_allowed(state, cmd))
            self.assertTrue(control_allowed(dict(state, pending="1"), "ZERO"))

    def test_locked(self):
        state = parse_state("# FSM_STATE,t_ms=423,source=SIMULATED,state=FAULT_LOCKED,"
                            "target=DAMPING,pending=0,ack1=0,ack2=0,fault=RC_LOST,rc=LOST")
        self.assertTrue(control_allowed(state, "RESET"))
        self.assertFalse(control_allowed(state, "ZERO"))
