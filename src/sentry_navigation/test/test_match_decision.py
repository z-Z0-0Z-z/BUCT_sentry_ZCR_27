"""比赛状态分支、补给迟滞和末段决策的回归检查。"""

import sys
import unittest
from pathlib import Path

from sentry_interfaces.msg import MatchState

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from sentry_patrol import MatchPolicy, Mode


class MatchDecisionTest(unittest.TestCase):
    def setUp(self):
        self.policy = MatchPolicy(35.0, 80.0, 15, 50, 12.0, 20.0)
        self.state = MatchState(phase=MatchState.ACTIVE, remaining_seconds=90.0,
                                health_percent=100.0, ammo_remaining=80,
                                own_control=100.0, opponent_control=100.0,
                                center_owner=MatchState.CENTER_NEUTRAL)

    def test_match_lifecycle(self):
        self.assertEqual(self.policy.select(None, 0), Mode.WAIT_STATE)
        self.state.phase = MatchState.PREPARATION
        self.assertEqual(self.policy.select(self.state, 1), Mode.WAIT_START)
        self.state.phase = MatchState.ACTIVE
        self.assertEqual(self.policy.select(self.state, 2), Mode.OPENING)
        self.state.phase = MatchState.FINISHED
        self.assertEqual(self.policy.select(self.state, 3), Mode.FINISHED)

    def test_opening_control_and_contest(self):
        self.assertEqual(self.policy.select(self.state, 0), Mode.OPENING)
        self.assertEqual(self.policy.select(self.state, 13), Mode.CAPTURE)
        self.state.center_owner = MatchState.CENTER_OWN
        self.assertEqual(self.policy.select(self.state, 14), Mode.GUARD)
        self.state.center_contested = True
        self.assertEqual(self.policy.select(self.state, 15), Mode.CONTEST)

    def test_supply_takes_priority_and_requires_recovered_health_and_ammo(self):
        self.state.center_contested = True
        self.state.health_percent = 30.0
        self.assertEqual(self.policy.select(self.state, 0), Mode.SUPPLY)
        self.state.health_percent = 75.0
        self.assertEqual(self.policy.select(self.state, 1), Mode.SUPPLY)
        self.state.health_percent = 100.0
        self.state.ammo_remaining = 40
        self.assertEqual(self.policy.select(self.state, 2), Mode.SUPPLY)
        self.state.ammo_remaining = 80
        self.assertEqual(self.policy.select(self.state, 3), Mode.CONTEST)

    def test_low_ammo_and_disabled(self):
        self.state.ammo_remaining = 15
        self.assertEqual(self.policy.select(self.state, 0), Mode.SUPPLY)
        self.state.health_percent = 0.0
        self.assertEqual(self.policy.select(self.state, 1), Mode.DISABLED)

    def test_endgame_decision(self):
        self.state.remaining_seconds = 15.0
        self.state.own_control = 40.0
        self.state.opponent_control = 30.0
        self.state.center_owner = MatchState.CENTER_OWN
        self.assertEqual(self.policy.select(self.state, 0), Mode.ENDGAME_HOLD)
        self.state.own_control = 20.0
        self.assertEqual(self.policy.select(self.state, 1), Mode.ENDGAME_PUSH)
        self.state.health_percent = 20.0
        self.assertEqual(self.policy.select(self.state, 2), Mode.SUPPLY)

    def test_zero_control_ends_navigation(self):
        self.state.opponent_control = 0.0
        self.assertEqual(self.policy.select(self.state, 0), Mode.FINISHED)


if __name__ == '__main__':
    unittest.main()
