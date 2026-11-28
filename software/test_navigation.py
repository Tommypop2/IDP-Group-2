from navigator import A1L, A1L_CORNER, A2L, START, Map, Node, move_direction

# Find path from START to A1L_CORNER
map = Map(start=START)
path = map.path(A1L, A2L)
print(path)
# if path == None:
#     print("No path found")
# else:
#     print(move_direction(path[0], path[1]))

# route = map.route(START, A1L_CORNER)[0]
# print(route)
