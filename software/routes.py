"""Level 1 starts on the centre junction of the Start box, facing the ramp.

A1L through B6L are junctions. A _PICKUP destination is the stopped
position at the end of that slot's spur. Depot names also refer to the
stopped position inside the spur.
"""

# Follow the continuous ground-floor line from the far end of A to the far end of B.
MAIN_LINE = (
    "A6L", "A5L", "A4L", "A3L", "A2L", "A1L",
    "RED_DEPOT", "AREA_2", "A_CORNER",
    "START_LEFT_EDGE", "START", "START_RIGHT_EDGE",
    "B_CORNER", "AREA_3", "GREEN_DEPOT",
    "B1L", "B2L", "B3L", "B4L", "B5L", "B6L",
)

DEPOT_FOR_POLE = {"NORTH": "RED_DEPOT", "SOUTH": "GREEN_DEPOT"}
RACK_AT_DEPOT = {"RED_DEPOT": "A", "GREEN_DEPOT": "B"}
SPUR_HEADING = {"A": "EAST", "B": "WEST"}
RIGHT_OF = {"NORTH": "EAST", "EAST": "SOUTH", "SOUTH": "WEST", "WEST": "NORTH"}
OPPOSITE = {"NORTH": "SOUTH", "SOUTH": "NORTH", "EAST": "WEST", "WEST": "EAST"}


class LevelOneTraversal:
    def __init__(self):
        self.next_row = {"A": 1, "B": 1}
        self.preferred_rack = "B"

    def next_destination(self):
        other_rack = "B" if self.preferred_rack == "A" else "A"
        for rack in (self.preferred_rack, other_rack):
            row = self.next_row[rack]
            if row <= 6:
                return rack + str(row) + "L_PICKUP"
        return "START"

    def finish_slot(self, pickup, depot=None):
        """Advance after a neutral Hall reading or after unloading this slot."""
        rack = pickup[0]
        self.next_row[rack] = int(pickup[1]) + 1
        self.preferred_rack = RACK_AT_DEPOT[depot] if depot else rack


def _lane_heading(index, step):
    # In MAIN_LINE order the robot goes down A, across the bottom, then up B.
    segment = min(index, index + step)
    if segment < MAIN_LINE.index("A_CORNER"):
        heading = "SOUTH"
    elif segment < MAIN_LINE.index("B_CORNER"):
        heading = "EAST"
    else:
        heading = "NORTH"
    return heading if step == 1 else OPPOSITE[heading]


def _turn_towards(heading, target_heading):
    if heading == target_heading:
        return "STRAIGHT"
    if RIGHT_OF[heading] == target_heading:
        return "RIGHT"
    return "LEFT"


def route_for(origin, destination):
    """One action per *visible* junction, followed by the destination stop."""
    start = MAIN_LINE.index(origin.split("_PICKUP")[0])
    end = MAIN_LINE.index(destination.split("_PICKUP")[0])
    step = 1 if end > start else -1

    heading = _lane_heading(start, step)
    next_junction = start + step
    if origin == "START":
        actions = [_turn_towards("NORTH", heading)]
    else:
        # The nose still points into the spur when the reversing IR bar
        # detects the origin junction. The reverser consumes action 0 there.
        rack = RACK_AT_DEPOT.get(origin, origin[0])
        quarter_turn = _turn_towards(SPUR_HEADING[rack], heading)
        if origin.endswith("_PICKUP") and MAIN_LINE[next_junction].endswith("L"):
            if next_junction == end:
                # Short gate: catch the adjacent branch directly, then drive
                # to its face. There is no second junction turn on this leg.
                return ("NEXT_BRANCH_" + quarter_turn, ("STOP", "0000"))
            # Long gate: rotate the other way through 270 degrees. The
            # adjacent rack junction passes under the sweep (B2 -> south
            # hides B1). The next visible junction is two positions away.
            sweep = "RIGHT" if quarter_turn == "LEFT" else "LEFT"
            actions = ["RACK_270_" + sweep]
            next_junction += step
        else:
            # A1L is adjacent to RED_DEPOT, so it does not enter the
            # long-gate case above. For a loaded A1L -> depot leg, use
            # the same left 270-degree manoeuvre as A2L-A6L rather than
            # TIGHT_RIGHT (which has a long minimum turning duration).
            # Do not skip the next depot junction on this boundary leg.
            if origin == "A1L_PICKUP" and destination in RACK_AT_DEPOT:
                actions = ["RACK_270_LEFT"]
            else:
                # At the rack boundary towards the depots, and on depot exits,
                # use the quarter turn. The next depot/row must remain actionable.
                actions = ["TIGHT_" + quarter_turn]

    for index in range(next_junction, end, step):
        travel_heading = _lane_heading(index, step)
        actions.append(_turn_towards(heading, travel_heading))
        heading = travel_heading

    if destination == "START":
        actions.append("STOP")
    elif destination in RACK_AT_DEPOT:
        turn = _turn_towards(heading, SPUR_HEADING[RACK_AT_DEPOT[destination]])
        actions.extend(("TIGHT_" + turn, ("STOP", "1111")))
    else:
        turn = _turn_towards(heading, SPUR_HEADING[destination[0]])
        actions.extend((turn, ("STOP", "0000")))
    return tuple(actions)
