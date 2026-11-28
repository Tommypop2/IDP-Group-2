from navigator import A1L, A1L_CORNER, A2L, B2L, GREEN_DEPOT_1, START, Map, Node, move_direction

# Find path from START to A1L_CORNER
map = Map(start=START)
path = map.path(B2L, GREEN_DEPOT_1)
print(path)
# if path == None:
#     print("No path found")
# else:
#     print(move_direction(path[0], path[1]))

route = map.route(B2L, GREEN_DEPOT_1)
print(route)
