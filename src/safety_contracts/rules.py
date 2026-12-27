"""Rules of the road, encoded as contracts and obstacle extensions.

Rule numbers refer to Table 1 of the paper. Rules 4 and 7 have no effect in the implemented
scenario (no solid lines, no oncoming traffic), and rules 5 and 6 are not implemented. See
docs/formulation.md, section 7.
"""

from dataclasses import dataclass

from safety_contracts.contract import Contract
from safety_contracts.parameters import Scenario


@dataclass(frozen=True)
class RuleSet:
    keep_right: bool = True  # rule 1
    gap_ahead: bool = True  # rule 2
    gap_behind: bool = True  # rule 3
    speed: bool = True  # rule 8
    safe_time_gap: float = 0.5  # s, between bumpers
    traffic_speed: float = 10.0  # m/s, average speed of the surrounding traffic
    speed_tolerance: float = 5.0  # m/s
    legal_speed: float = 15.0  # m/s

    def extensions(self, ego_speed: float) -> tuple[float, float]:
        """Lengths by which a traffic vehicle is extended to its rear and to its front."""
        gap = self.safe_time_gap * max(ego_speed, 0.0)
        return gap * self.gap_ahead, gap * self.gap_behind


STRICT = RuleSet()
RELAXED = RuleSet(keep_right=False, gap_behind=False)
NO_RULES = RuleSet(keep_right=False, gap_ahead=False, gap_behind=False, speed=False)


def initial_contract(scenario: Scenario, rules: RuleSet) -> Contract:
    """Contract from the rules that only involve the ego vehicle."""
    halfspaces = []
    if rules.keep_right:
        # The whole vehicle stays in the lane, as in Fig. 3. The other side is the road edge,
        # which is already a state limit.
        margin = scenario.vehicle.width / 2 + scenario.road_edge_margin
        halfspaces.append(([0, 1, 0, 0], -margin))
    if rules.speed:
        fastest = min(rules.traffic_speed + rules.speed_tolerance, rules.legal_speed)
        halfspaces.append(([0, 0, 0, 1], fastest))
        halfspaces.append(([0, 0, 0, -1], rules.speed_tolerance - rules.traffic_speed))
    contract = Contract.unrestricted(scenario.steps)
    for k in range(scenario.steps + 1):
        for normal, offset in halfspaces:
            contract = contract.with_halfspace(k, normal, offset)
    return contract
