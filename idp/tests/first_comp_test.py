"""Laptop-only tests for FirstCompMission's rack progression."""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from first_comp import (
    HOME_AT_S, FirstCompMission, is_depot_entry_target, lane_sensor_on_line,
    pickup_node, ramp_transition_plan, run, spine_junction, upper_turnaround_direction,
)
from state_machine import expected_sides, route
from upper_test import UpperMission


def arrive_at_branch_end(mission):
    while not mission.expecting_line_end():
        target = mission.remaining[0]
        mission.on_junction(expected_sides(target, mission.heading))
    return mission.remaining[0]


def finish_pickup(mission, box_found=False, polarity=None):
    mission.on_line_end()
    return mission.on_job_done(polarity, box_found)


def finish_depot(mission):
    arrive_at_branch_end(mission)
    mission.on_line_end()
    mission.on_job_done()


mission = FirstCompMission()
assert len(mission.pickups) == 24          # lower left, lower right, upper left, upper right
assert mission.pickups[0] == pickup_node("left", 1)
assert mission.pickups[6] == pickup_node("right", 1)
assert mission.pickups[12] == pickup_node("upper_left", 1)
assert mission.pickups[18] == pickup_node("upper_right", 1)
assert mission.pickups[-1] == pickup_node("upper_right", 6)
assert lane_sensor_on_line([1, 0, 0, 0], "upper_left")
assert not lane_sensor_on_line([1, 0, 0, 0], "upper_right")
assert lane_sensor_on_line([0, 0, 0, 1], "upper_right")
assert not lane_sensor_on_line([0, 0, 0, 1], "upper_left")
assert is_depot_entry_target("right_depot_2_end")
assert not is_depot_entry_target("right_depot_2")
assert not is_depot_entry_target("right_pickup_2_end")
for side in ("upper_left", "upper_right"):
    assert [upper_turnaround_direction(pickup_node(side, n), box_picked_up=True)
            for n in range(1, 7)] == [
                "right", "right", "right", "left", "left", "left"
            ]
assert upper_turnaround_direction(pickup_node("upper_left", 1)) == "right"
assert upper_turnaround_direction(pickup_node("upper_right", 1)) == "left"
assert ramp_transition_plan("upper_left_1_end", "upper_left_2_end") == (
    "upper_left", 1, "right"
)
assert ramp_transition_plan("upper_right_4_end", "upper_right_5_end") == (
    "upper_right", 4, "left"
)
assert ramp_transition_plan("upper_left_2_end", "upper_left_4_end") is None
assert ramp_transition_plan("upper_left_7_end", "upper_right_1_end") is None
# Lower racks: the same move between branches; each rack pivots towards its higher branches
assert ramp_transition_plan("left_pickup_1_end", "left_pickup_2_end") == ("left", 1, "left")
assert ramp_transition_plan("right_pickup_3_end", "right_pickup_4_end") == ("right", 3, "right")
assert ramp_transition_plan("left_pickup_6_end", "right_pickup_1_end") is None
assert ramp_transition_plan("right_pickup_2_end", "right_pickup_4_end") is None
assert lane_sensor_on_line([1, 0, 0, 0], "right")        # right rack: lanes on the left (W)
assert not lane_sensor_on_line([1, 0, 0, 0], "left")
assert lane_sensor_on_line([0, 0, 0, 1], "left")
assert spine_junction("left", 2) == "left_pickup_2"
assert spine_junction("upper_right", 2) == "upper_2"

# The mission agrees with the lower move: at an empty branch, the junction behind is the
# spine junction (pivot), then the next junction is turned into.
for side, pivot, turn_in in (("left", "left", "right"), ("right", "right", "left")):
    mission = FirstCompMission(clock=lambda: 0)
    if side == "right":
        mission.pickups = mission.pickups[6:]
        mission.remaining = route("start", mission.pickups[0])
    assert arrive_at_branch_end(mission) == pickup_node(side, 1)
    finish_pickup(mission)
    s, number, plan_pivot = ramp_transition_plan(mission.here, mission.pickups[0])
    assert mission.remaining[:2] == [spine_junction(s, number), spine_junction(s, number + 1)]
    assert mission.on_junction(expected_sides(mission.remaining[0], mission.heading)) == plan_pivot == pivot
    assert mission.on_junction(expected_sides(mission.remaining[0], mission.heading)) == turn_in
    assert mission.expecting_line_end() and mission.remaining[0] == pickup_node(side, 2)

# The rack scenarios below start upstairs: UpperMission is FirstCompMission without the
# lower racks (upper_test.py).
# Empty branches keep the scan in the current rack; the next rack follows branch 6.
mission = UpperMission()
for number in range(1, 7):
    assert arrive_at_branch_end(mission) == pickup_node("upper_left", number)
    finish_pickup(mission)
assert mission.pickups[0] == pickup_node("upper_right", 1)

# A successful delivery skips the rest of that rack and starts the next rack.
mission = UpperMission()
assert arrive_at_branch_end(mission) == pickup_node("upper_left", 1)
finish_pickup(mission, box_found=True, polarity="N")
assert mission.state == "TO_DEPOT"
assert mission.remaining[-1] == "left_depot_2_end"
finish_depot(mission)
assert mission.delivered == 1
assert "left_depot_2_end" in mission.occupied_depots
assert mission.pickups[0] == pickup_node("upper_right", 1)
assert mission.checked == [pickup_node("upper_left", 1)]

# Same-pole deliveries use the alternate depot across the two scanned racks.
mission = UpperMission()
for expected_depot in (
    "right_depot_2_end",
    "right_depot_1_end",
):
    arrive_at_branch_end(mission)
    finish_pickup(mission, box_found=True, polarity="S")
    assert mission.remaining[-1] == expected_depot
    finish_depot(mission)

# When both depots are occupied, the first is reused.
mission = UpperMission()
mission.occupied_depots.update(("right_depot_2_end", "right_depot_1_end"))
arrive_at_branch_end(mission)
finish_pickup(mission, box_found=True, polarity="S")
assert mission.remaining[-1] == "right_depot_2_end"

# An unread-pole box left by Grab Test is treated as not taken, so scan the same rack.
mission = UpperMission()
assert arrive_at_branch_end(mission) == pickup_node("upper_left", 1)
finish_pickup(mission, box_found=False)
assert mission.pickups[0] == pickup_node("upper_left", 2)

# Nothing taken on the last rack: go home instead of stopping upstairs.
mission = UpperMission(clock=lambda: 0)
mission.pickups = [pickup_node("upper_right", 6)]
mission.here = "upper_6"
mission.heading = "E"
mission._go_to(mission.pickups[0], "TO_PICKUP")
mission.remaining = [pickup_node("upper_right", 6)]
assert finish_pickup(mission) == "reverse"
assert mission.state == "TO_HOME"
assert mission.remaining[-1] == "start"

# Time up at an empty branch: go home.
now = [0]
mission = UpperMission(clock=lambda: now[0])
arrive_at_branch_end(mission)
now[0] = HOME_AT_S
finish_pickup(mission)
assert mission.state == "TO_HOME"
assert mission.pickups == []

# Time up while picking up a box: deliver it first, then go home.
now = [0]
mission = UpperMission(clock=lambda: now[0])
arrive_at_branch_end(mission)
now[0] = HOME_AT_S
finish_pickup(mission, box_found=True, polarity="N")
assert mission.state == "TO_DEPOT"
finish_depot(mission)
assert mission.delivered == 1
assert mission.state == "TO_HOME"

print("FirstCompMission checks passed")

# Carrying-box turns in either direction use the same pre-turn and blind-turn timings.
import grab_test

original_driver = grab_test.run
original_turn_at_junction = grab_test.turn_at_junction
original_back_out_and_lower = grab_test.back_out_and_lower
original_turn_around = grab_test.turn_around
turn_calls = []


def record_turn(*args, **kwargs):
    turn_calls.append((args, kwargs))


def run_turn_through_wrapper(agv, mission, **kwargs):
    grab_test.turn_at_junction(agv, "left")
    grab_test.turn_at_junction(agv, "right")


grab_test.run = run_turn_through_wrapper
grab_test.turn_at_junction = record_turn
try:
    carrying_mission = FirstCompMission()
    carrying_mission.state = "TO_DEPOT"
    carrying_mission.here = "left_pickup_1_end"
    carrying_mission.remaining = ["start"]
    run(None, carrying_mission)
finally:
    grab_test.run = original_driver
    grab_test.turn_at_junction = original_turn_at_junction
    grab_test.back_out_and_lower = original_back_out_and_lower
    grab_test.turn_around = original_turn_around

assert [call[0][1] for call in turn_calls] == ["left", "right"]
assert all(call[1]["pre_turn_ms"] == 300 for call in turn_calls)
assert all(call[1]["blind_time_ms"] == 400 for call in turn_calls)
print("Carrying turn checks passed")
