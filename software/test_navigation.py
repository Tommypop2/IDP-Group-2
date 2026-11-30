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

navigator = Navigator(START, "north")
state = "NEXT_MOVE"
def format_move(move):
    return f"Move: {move[0]}, Next Node: {move[1][0].name}, Next Orientation: {move[1][1]}"
# Representative main loop
while True:
    # Call once we've reached a node to get the next move to make
    # This method is idempotent, provided that set_state isn't called in between calls to next_move, so it can be called multiple times if needed
    next_move = navigator.next_move()
    if next_move is None:
        break
    # Do next move (change state machine state to TURNING, STRAIGHT, GRAB, NEXT_MOVE)
    print(format_move(next_move))
    # if next_move[0][0] == "forward":
    #     state = "STRAIGHT"
    # if state == "STRAIGHT":
    #     res = LineFollower.update()
    #     if next_move[2](sensor values):
    #         # Stop line follower because we have reached the next node
    #         navigator.set_state(*next_move[1], box_polarity=None)
    #         next_move = navigator.next_move()
    # print(next_move)

    # next_move[0] is WHAT we do (right turn, left turn, etc..)
    # next_move[1] is WHERE we are going (the next node and the orientation we will be in after the move)
    #              this is passed back into the navigator in set_state() as below to tell it that we've done its move successfully
    # next_move[2] is a function that takes in sensor values and returns True if we have reached the next node, False otherwise
    # When the move is complete
    navigator.set_state(*next_move[1])
    navigator.set_box_polarity(None)  # If we have a box, set the polarity to "red" or "green" depending on the box color, otherwise set to None
