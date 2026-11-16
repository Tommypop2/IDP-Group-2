class Turner:
    variables_from_old_while_loop
    def update():
        pass
turner = Turner()
# Basically what we have already
class LineFollower:
    pass
follower = LineFollower()
while True:
    # LED Stuff here
    # Check IR
    if state == "FOLLOWING":
        follower.update()
    if state == "TURNING":
        if turner.update() == "FINISHED":
            state = "FOLLOWING"
    if state == "ALIGNING":
        # Aligning logic 
