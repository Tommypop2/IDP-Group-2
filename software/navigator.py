from collections import deque
from typing import Literal

type AbsoluteDirection = Literal[
    "north", "south", "east", "west", "north_rack", "south_rack"
]
type RelativeDirection = Literal[
    "forward", "backward", "left", "right", "left_rack", "right_rack"
]
type NodeType = Literal["rack", "depot", "corner", "terminal"]


def direction_to_angle(direction: AbsoluteDirection) -> int:
    if direction == "north":
        return 0
    elif direction == "east":
        return 90
    elif direction == "south":
        return 180
    elif direction == "west":
        return 270
    else:
        raise ValueError(f"Invalid absolute direction: {direction}")


def angle_to_direction(angle: int) -> AbsoluteDirection:
    angle = angle % 360
    if angle == 0:
        return "north"
    elif angle == 90:
        return "east"
    elif angle == 180:
        return "south"
    elif angle == 270:
        return "west"
    else:
        raise ValueError(f"Invalid angle: {angle}")


def absolute_to_relative(
    abs_direction: AbsoluteDirection, current_abs_direction: AbsoluteDirection
) -> RelativeDirection:
    abs_angle = direction_to_angle(abs_direction)
    current_angle = direction_to_angle(current_abs_direction)
    relative_angle = abs_angle - current_angle
    while relative_angle < 0:
        relative_angle += 360
    relative_angle %= 360
    if relative_angle == 0:
        return "forward"
    elif relative_angle == 90:
        return "right"
    elif relative_angle == 180:
        return "backward"
    elif relative_angle == 270:
        return "left"
    else:
        raise ValueError(f"Invalid relative angle: {relative_angle}")


class Edge:
    edge_type: Literal["line", "rack_move"]


class Node:
    name: str
    north = None
    south = None
    east = None
    west = None
    # Nodes connected to this node via rack_move edges (only applicable for rack nodes). Should possibly do a class that inherits from Node that has these attributes
    north_rack = None
    south_rack = None

    def __init__(
        self,
        name: str,
        north=None,
        south=None,
        east=None,
        west=None,
        north_rack=None,
        south_rack=None,
    ):
        self.name = name
        self.north = north
        self.south = south
        self.east = east
        self.west = west
        self.north_rack = north_rack
        self.south_rack = south_rack

    def __repr__(self):
        return f"Node({self.name})"

    def node_type(self) -> NodeType:
        if self in RACK_NODES:
            return "rack"
        elif self in [GREEN_DEPOT_1, GREEN_DEPOT_2, RED_DEPOT_1, RED_DEPOT_2]:
            return "depot"
        else:
            return "corner"

    def node_level(self) -> Literal["upper", "lower"]:
        if self in AIL_UPPER_NODES + BIL_UPPER_NODES + XIL_UPPER_CORNERS:
            return "upper"
        else:
            return "lower"


# Direction in which two nodes are connected. These nodes must be connected
type TurnType = Literal["standard", "tight", "rack", "inverted"]


def move_direction(nodeA: Node, nodeB: Node) -> tuple[AbsoluteDirection, TurnType]:
    turn_type: TurnType = "standard"
    # If nodeA is the corner into a depot, and nodeB is the depot, then the turn type is tight
    if nodeA in [
        RED_DEPOT_1_CORNER,
        RED_DEPOT_2_CORNER,
        GREEN_DEPOT_1_CORNER,
        GREEN_DEPOT_2_CORNER,
    ] and nodeB in [RED_DEPOT_1, RED_DEPOT_2, GREEN_DEPOT_1, GREEN_DEPOT_2]:
        turn_type = "tight"
    # Perform an inverted (270 deg) turn if we're at any lower corner node and not travelling to a rack node
    # Currently very vague definition that can be tightened if this gives inverted turns in places it shouldn't practically
    # There are cases where this is incorrect, but we shouldn't hit any of these in our case
    if (nodeA in AIL_LOWER_CORNERS and nodeB not in AIL_LOWER_NODES) or (nodeA in BIL_LOWER_CORNERS and nodeB not in BIL_LOWER_NODES):
        turn_type = "inverted"
    if nodeA.north == nodeB:
        return "north", turn_type
    elif nodeA.south == nodeB:
        return "south", turn_type
    elif nodeA.east == nodeB:
        return "east", turn_type
    elif nodeA.west == nodeB:
        return "west", turn_type
    elif nodeA.north_rack == nodeB:
        return "north", "rack"
    elif nodeA.south_rack == nodeB:
        return "south", "rack"
    else:
        raise ValueError(f"Nodes {nodeA} and {nodeB} are not connected.")


class Map:
    start: Node

    def __init__(self, start: Node):
        self.start = start

    def path(self, start: Node, end: Node) -> list[Node] | None:
        # BFS implementation (acyclic and unweighted graph so guaranteed to find shortest path)
        # If both nodes are rack nodes, then we can use rack_move edges to move between them
        rack_move_edges_valid = (
            start.node_type() == "rack" and end.node_type() == "rack"
        ) and (start.node_level() == end.node_level())
        queue = deque([(start, [start])])  # Queue of tuples (node, path)
        visited = set()

        while len(queue) > 0:
            node, path = queue.popleft()
            if node == end:
                return path
            # Add unvisited child nodes to the queue
            for child in (
                [node.north, node.south, node.east, node.west] + []
                if not rack_move_edges_valid
                else [node.north_rack, node.south_rack]
            ):
                if child is not None and child not in visited:
                    visited.add(child)
                    queue.append((child, path + [child]))

    def route(self, start: Node, end: Node):
        path = self.path(start, end)
        if path is None:
            return None
        directions: list[tuple[AbsoluteDirection, TurnType]] = []
        for i in range(len(path) - 1):
            directions.append(move_direction(path[i], path[i + 1]))
        return directions


# Start Node
START = Node("START")


class Navigator:
    position: Node
    orientation: AbsoluteDirection

    def __init__(
        self, position: Node = START, orientation: AbsoluteDirection = "north"
    ):
        self.map = Map(start=START)
        self.position = position
        # Assume the robot starts facing north
        self.orientation = orientation

    def set_position_orientation(self, position: Node, orientation: AbsoluteDirection):
        """Call this to update the Navigator's knowledge of its current position in the map"""
        self.position = position
        self.orientation = orientation

    def navigate(self, target: Node):
        return self.map.route(self.position, target)

    # def next_move(
    #     self, target: Node
    # ) -> tuple[tuple[AbsoluteDirection, TurnType], Node] | None:
    #     """Returns the next move to make to reach the target node, and the node that this move will take you to.
    #     Once the move is complete, set the Navigator's position to the returned node, and call this function again to get the next move."""
    #     route = self.map.path(self.position, target)
    #     if route is None:
    #         return None
    #     absolute_direction, turn_type = move_direction(route[0], route[1])
    #     # Store the new orientation of the robot after this move
    #     self.orientation = absolute_direction
    #     return (absolute_direction, turn_type), route[1]

    def next_move(
        self, target: Node
    ) -> (
        tuple[tuple[RelativeDirection, TurnType], tuple[Node, AbsoluteDirection]] | None
    ):
        """Returns the next move to make to reach the target node, and the node that this move will take you to.
        Once the move is complete, set the Navigator's position to the returned node, and call this function again to get the next move.
        The direction is relative to the Navigator's current position."""
        if self.position == target:
            return None
        route = self.map.path(self.position, target)
        if route is None:
            return None
        abs_direction, turn_type = move_direction(route[0], route[1])
        # Need robot direction at current position
        rel_direction = absolute_to_relative(abs_direction, self.orientation)
        # Adjust robot orientation for all moves apart from reversing
        new_orientation = (
            self.orientation
            if rel_direction == "backward" or turn_type == "rack"
            else abs_direction
        )
        return (rel_direction, turn_type), (route[1], new_orientation)


# Graph Definition (Linking all the nodes together)

# Start Edge Nodes

START_WEST_EDGE = Node("START_WEST_EDGE")
START_EAST_EDGE = Node("START_EAST_EDGE")
START_NORTH_EDGE = Node("START_NORTH_EDGE")
START_SOUTH_EDGE = Node("START_SOUTH_EDGE")

# Rack A Lower
A1L = Node("A1L")
A2L = Node("A2L")
A3L = Node("A3L")
A4L = Node("A4L")
A5L = Node("A5L")
A6L = Node("A6L")

# Rack B Lower
B1L = Node("B1L")
B2L = Node("B2L")
B3L = Node("B3L")
B4L = Node("B4L")
B5L = Node("B5L")
B6L = Node("B6L")

# Rack A Upper
A1U = Node("A1U")
A2U = Node("A2U")
A3U = Node("A3U")
A4U = Node("A4U")
A5U = Node("A5U")
A6U = Node("A6U")

# Rack B Upper
B1U = Node("B1U")
B2U = Node("B2U")
B3U = Node("B3U")
B4U = Node("B4U")
B5U = Node("B5U")
B6U = Node("B6U")

# Lower Corner Nodes

A1L_CORNER = Node("A1L_CORNER")
A2L_CORNER = Node("A2L_CORNER")
A3L_CORNER = Node("A3L_CORNER")
A4L_CORNER = Node("A4L_CORNER")
A5L_CORNER = Node("A5L_CORNER")
A6L_CORNER = Node("A6L_CORNER")

B1L_CORNER = Node("B1L_CORNER")
B2L_CORNER = Node("B2L_CORNER")
B3L_CORNER = Node("B3L_CORNER")
B4L_CORNER = Node("B4L_CORNER")
B5L_CORNER = Node("B5L_CORNER")
B6L_CORNER = Node("B6L_CORNER")

# Upper Corner Nodes (A1U and B2U are both connected to X1U_CORNER)

X1U_CORNER = Node("X1U_CORNER")
X2U_CORNER = Node("X2U_CORNER")
X3U_CORNER = Node("X3U_CORNER")
X4U_CORNER = Node("X4U_CORNER")
X5U_CORNER = Node("X5U_CORNER")
X6U_CORNER = Node("X6U_CORNER")

# Lower Corner Nodes

A_CORNER = Node("A_CORNER")
B_CORNER = Node("B_CORNER")

# Green Depot Corner Nodes

GREEN_DEPOT_1_CORNER = Node("GREEN_DEPOT_1_CORNER")
GREEN_DEPOT_2_CORNER = Node("GREEN_DEPOT_2_CORNER")

# Green Depot Nodes

GREEN_DEPOT_1 = Node("GREEN_DEPOT_1")
GREEN_DEPOT_2 = Node("GREEN_DEPOT_2")

# Red Depot Corner Nodes

RED_DEPOT_1_CORNER = Node("RED_DEPOT_1_CORNER")
RED_DEPOT_2_CORNER = Node("RED_DEPOT_2_CORNER")

# Red Depot Nodes

RED_DEPOT_1 = Node("RED_DEPOT_1")
RED_DEPOT_2 = Node("RED_DEPOT_2")


# Link two nodes together in a particular direction
def link(nodeA: Node, nodeB: Node, direction: AbsoluteDirection):
    if direction == "north":
        nodeA.north = nodeB
        nodeB.south = nodeA
    elif direction == "south":
        nodeA.south = nodeB
        nodeB.north = nodeA
    elif direction == "east":
        nodeA.east = nodeB
        nodeB.west = nodeA
    elif direction == "west":
        nodeA.west = nodeB
        nodeB.east = nodeA
    elif direction == "north_rack":
        nodeA.north_rack = nodeB
        nodeB.south_rack = nodeA
    elif direction == "south_rack":
        nodeA.south_rack = nodeB
        nodeB.north_rack = nodeA


# Lower Rack Corner and Node Lists

# B Rack Lower Corner and Node Lists
BIL_LOWER_CORNERS = [
    B1L_CORNER,
    B2L_CORNER,
    B3L_CORNER,
    B4L_CORNER,
    B5L_CORNER,
    B6L_CORNER,
]
BIL_LOWER_NODES = [
    B1L,
    B2L,
    B3L,
    B4L,
    B5L,
    B6L,
]

# A Rack Lower Corner and Node Lists
AIL_LOWER_CORNERS = [
    A1L_CORNER,
    A2L_CORNER,
    A3L_CORNER,
    A4L_CORNER,
    A5L_CORNER,
    A6L_CORNER,
]
AIL_LOWER_NODES = [
    A1L,
    A2L,
    A3L,
    A4L,
    A5L,
    A6L,
]

XIL_UPPER_CORNERS = [
    X1U_CORNER,
    X2U_CORNER,
    X3U_CORNER,
    X4U_CORNER,
    X5U_CORNER,
    X6U_CORNER,
]

AIL_UPPER_NODES = [
    A1U,
    A2U,
    A3U,
    A4U,
    A5U,
    A6U,
]
BIL_UPPER_NODES = [
    B1U,
    B2U,
    B3U,
    B4U,
    B5U,
    B6U,
]

RACK_NODES = AIL_LOWER_NODES + BIL_LOWER_NODES + AIL_UPPER_NODES + BIL_UPPER_NODES
# Link Start Node to Start Edge Nodes
link(START, START_WEST_EDGE, "west")
link(START, START_EAST_EDGE, "east")
link(START, START_NORTH_EDGE, "north")
link(START, START_SOUTH_EDGE, "south")

# Link A Rack Lower

link(START_WEST_EDGE, A_CORNER, "west")
link(A_CORNER, RED_DEPOT_1_CORNER, "north")
link(RED_DEPOT_1_CORNER, RED_DEPOT_2_CORNER, "north")
link(RED_DEPOT_2_CORNER, A1L_CORNER, "north")

# Link B Rack Lower AIL_CORNER nodes to each other
for i in range(len(AIL_LOWER_CORNERS) - 1):
    link(AIL_LOWER_CORNERS[i], AIL_LOWER_CORNERS[i + 1], "north")

# Link A Rack Lower AIL_CORNER nodes to their respective AIL nodes
for corner, node in zip(AIL_LOWER_CORNERS, AIL_LOWER_NODES):
    link(corner, node, "east")

# Link Rack Nodes to each other via rack_move edges
# Rack A Lower
for i in range(len(AIL_LOWER_NODES) - 1):
    link(AIL_LOWER_NODES[i], AIL_LOWER_NODES[i + 1], "north_rack")
# Rack B Lower
for i in range(len(BIL_LOWER_NODES) - 1):
    link(BIL_LOWER_NODES[i], BIL_LOWER_NODES[i + 1], "north_rack")
# Rack A Upper
for i in range(len(AIL_UPPER_NODES) - 1):
    link(AIL_UPPER_NODES[i], AIL_UPPER_NODES[i + 1], "north_rack")
# Rack B Upper
for i in range(len(BIL_UPPER_NODES) - 1):
    link(BIL_UPPER_NODES[i], BIL_UPPER_NODES[i + 1], "north_rack")

# Link Depot Nodes to their respective Depot Corner Nodes
link(RED_DEPOT_1_CORNER, RED_DEPOT_1, "east")
link(RED_DEPOT_2_CORNER, RED_DEPOT_2, "east")

# Link B Rack Lower

link(START, START_EAST_EDGE, "east")
link(START_EAST_EDGE, B_CORNER, "east")
link(B_CORNER, GREEN_DEPOT_2_CORNER, "north")
link(GREEN_DEPOT_2_CORNER, GREEN_DEPOT_1_CORNER, "north")
link(GREEN_DEPOT_1_CORNER, B1L_CORNER, "north")

# Link B Rack Lower BIL_CORNER nodes to each other

for i in range(len(BIL_LOWER_CORNERS) - 1):
    link(BIL_LOWER_CORNERS[i], BIL_LOWER_CORNERS[i + 1], "north")

# Link B Rack Lower BIL_CORNER nodes to their respective BIL nodes

for corner, node in zip(BIL_LOWER_CORNERS, BIL_LOWER_NODES):
    link(corner, node, "west")

# Link Depot Nodes to their respective Depot Corner Nodes

link(GREEN_DEPOT_1_CORNER, GREEN_DEPOT_1, "west")
link(GREEN_DEPOT_2_CORNER, GREEN_DEPOT_2, "west")

# Link Upper Rack

## Corners to Nodes

for a_node, x_corner, b_node in zip(
    AIL_UPPER_NODES, XIL_UPPER_CORNERS, BIL_UPPER_NODES
):
    link(x_corner, a_node, "west")
    link(x_corner, b_node, "east")

## Corners to Corners

link(START_NORTH_EDGE, X1U_CORNER, "north")
for i in range(len(XIL_UPPER_CORNERS) - 1):
    link(XIL_UPPER_CORNERS[i], XIL_UPPER_CORNERS[i + 1], "north")

# Possible moves north, south, east, west, rack_move_west, rack_move_east
