from collections import deque
from typing import Callable, Literal
import config as cfg
from navigation.graph import (
    AIL_LOWER_CORNERS,
    AIL_LOWER_NODES,
    AIL_UPPER_NODES,
    BIL_LOWER_CORNERS,
    BIL_LOWER_NODES,
    BIL_UPPER_NODES,
    GREEN_DEPOT_1,
    GREEN_DEPOT_1_CORNER,
    GREEN_DEPOT_2,
    GREEN_DEPOT_2_CORNER,
    RACK_NODES,
    RED_DEPOT_1,
    RED_DEPOT_1_CORNER,
    RED_DEPOT_2,
    RED_DEPOT_2_CORNER,
    START,
    AbsoluteDirection,
    Node,
    RelativeDirection,
)

LineSensorValues = list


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


# Direction in which two nodes are connected. These nodes must be connected
TurnType = Literal["standard", "tight", "rack", "inverted"]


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
    if (nodeA in AIL_LOWER_CORNERS and nodeB not in AIL_LOWER_NODES) or (
        nodeA in BIL_LOWER_CORNERS and nodeB not in BIL_LOWER_NODES
    ):
        turn_type = "inverted"
    # If we're at the top, every turn should be tight
    if nodeA.node_level() == "upper" and nodeB.node_level() == "upper":
        turn_type = "tight"
    # If we're at the top and going from a rack node to corner node, the turn should be inverted
    if (nodeA.node_level() == "upper" and nodeB.node_level() == "upper") and (
        nodeA.node_type() == "rack" and nodeB.node_type() == "corner"
    ):
        turn_type = "inverted"
    if nodeA == START:
        turn_type = "tight"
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
            (start.node_type() == "rack" and end.node_type() == "rack")
            and (start.node_level() == end.node_level())
            and (start.node_side() == end.node_side())
        )
        queue = deque([(start, [start])], 100)  # Queue of tuples (node, path)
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


class PathFinder:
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


class Navigator:
    path_finder: PathFinder
    visitation_order: list[Node]
    target: Node | None
    box: Literal["red", "green"] | None
    available_red_depots: list[Node] = [RED_DEPOT_1, RED_DEPOT_2]
    available_green_depots: list[Node] = [GREEN_DEPOT_1, GREEN_DEPOT_2]

    def is_carrying(self) -> bool:
        return self.box is not None

    def __init__(self, position: Node, orientation: AbsoluteDirection):
        self.path_finder = PathFinder(position, orientation)
        # Visit all lower nodes in order, then all upper nodes in order, then return to start
        self.visitation_order = (
            (
                AIL_LOWER_NODES
                + BIL_LOWER_NODES
                + AIL_UPPER_NODES
                + BIL_UPPER_NODES
                + [START]
            )
            if cfg.INITIAL_ROUTE_DIRECTION == "left"
            else (
                BIL_LOWER_NODES
                + AIL_LOWER_NODES
                + BIL_UPPER_NODES
                + AIL_UPPER_NODES
                + [START]
            )
        )
        # TEMP ORDER FOR TESTING
        self.visitation_order = AIL_LOWER_NODES + BIL_LOWER_NODES + [START]
        # self.visitation_order = [START]
        self.target = self.visitation_order[0]
        self.box = None

    def _get_node_reached_condition(
        self, node: Node
    ) -> Callable[[LineSensorValues], bool]:
        if node in [RED_DEPOT_1, RED_DEPOT_2, GREEN_DEPOT_1, GREEN_DEPOT_2]:
            return lambda sensor_values: (
                sensor_values == [1, 1, 1, 1]
            )  # Depot node reached when middle two sensors are on white
        if node in RACK_NODES:
            return lambda sensor_values: (
                sensor_values == [0, 0, 0, 0]
            )  # Rack node reached when all sensors are black (line ends)
        # Junction/corner reached when at least three sensors see white.
        return lambda sensor_values: sum(sensor_values) >= 3

    def next_move(
        self,
    ) -> (
        tuple[
            tuple[RelativeDirection, TurnType],
            tuple[Node, AbsoluteDirection],
            Callable[[LineSensorValues], bool],
        ]
        | None
    ):
        if self.target is None:
            return None
        next_move = self.path_finder.next_move(self.target)
        if next_move is None:
            return None
        return (
            next_move[0],
            next_move[1],
            self._get_node_reached_condition(next_move[1][0]),
        )

    def set_box_polarity(self, box_polarity: Literal["red", "green"] | None):
        # Do nothing if box polarity is the same as the current box polarity (don't count the same box twice)
        if self.box == box_polarity:
            return
        # Found a box in this rack so remove all nodes in this rack from the visitation order so we don't visit them again
        # Get the rack of the current node
        rack_side = self.path_finder.position.node_side()
        rack_level = self.path_finder.position.node_level()
        if rack_side is not None and rack_level is not None:
            if rack_side == "A":
                if rack_level == "upper":
                    rack_nodes = AIL_UPPER_NODES
                else:
                    rack_nodes = AIL_LOWER_NODES
            else:
                if rack_level == "upper":
                    rack_nodes = BIL_UPPER_NODES
                else:
                    rack_nodes = BIL_LOWER_NODES
            # Supeerrrrrr slow code (should still be fast enough though)
            self.visitation_order = [
                node for node in self.visitation_order if node not in rack_nodes
            ]
        self.box = box_polarity
        if self.box is not None:
            if self.box == "red":
                self.target = self.available_red_depots.pop(0)
                if len(self.available_red_depots) == 0:
                    self.available_red_depots = [RED_DEPOT_1, RED_DEPOT_2]
            elif self.box == "green":
                self.target = self.available_green_depots.pop(0)
                if len(self.available_green_depots) == 0:
                    self.available_green_depots = [GREEN_DEPOT_1, GREEN_DEPOT_2]

    def clear_box_polarity(self):
        self.box = None
        # If we don't have a box, update the target to the next node in the visitation order
        self.target = (
            self.visitation_order[0] if len(self.visitation_order) > 0 else None
        )

    def set_state(
        self,
        position: Node,
        orientation: AbsoluteDirection,
    ):
        # Now we've visited a node, remove from visitation order so we don't visit again
        if position == self.target:
            self.visitation_order.remove(position)
            # Update target to the next node in the visitation order, or None if we've visited all nodes
            self.target = (
                self.visitation_order[0] if len(self.visitation_order) > 0 else None
            )
        self.path_finder.set_position_orientation(position, orientation)

    # Set the target to start and reset the visitation order to only include start, so we don't visit any other nodes
    def return_to_start(self):
        self.visitation_order = [START]
        self.target = START
