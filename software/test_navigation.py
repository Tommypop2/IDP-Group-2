from navigation.graph import (
    A1L,
    A1L_CORNER,
    A2L,
    B1L_CORNER,
    B2L,
    B6L,
    GREEN_DEPOT_1,
    START,
    Node,
)
from navigation.navigator import (
    Map,
    Navigator,
    PathFinder,
    move_direction,
)

# Find path from START to A1L_CORNER
# map = Map(start=START)
# path = map.path(B2L, GREEN_DEPOT_1)
# print(path)
# if path == None:
#     print("No path found")
# else:
#     print(move_direction(path[0], path[1]))

# route = map.route(B2L, GREEN_DEPOT_1)

# path_finder = PathFinder(B1L_CORNER, "south")

# while True:
#     # Get the next action to take
#     next_move = path_finder.next_move(GREEN_DEPOT_1)
#     if next_move is None:
#         break
#     # Perform move here
#     print(next_move)
#     # Tell the navigator that we've made this move successfully (updates its internal view of our position and orientation)
#     path_finder.set_position_orientation(*next_move[1])

navigator = Navigator(B1L_CORNER, "south")

while True:
    next_move = navigator.next_move()
    if next_move is None:
        break
    print(next_move)
    navigator.set_state(*next_move[1], box_polarity=None)