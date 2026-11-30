"""Sequence jaw and lift movements while the mission controls the wheels."""

import config


class Gripper:
    def __init__(self, jaw, lift):
        self.jaw = jaw
        self.lift = lift
        self.state = "IDLE"
        self.cargo_pole = None
        self.rack_level = None

    def prepare_pickup(self, rack_level):
        """Call while empty and clear of the rack; wait for READY before driving in."""
        if self.cargo_pole is not None:
            return "NOT_READY"
        if rack_level == "lower":
            pickup_angle = config.LIFT_UP_ANGLE
        elif rack_level == "upper":
            pickup_angle = config.LIFT_DOWN_ANGLE
        else:
            return "NOT_READY"
        if not self.lift.at_angle(pickup_angle):
            self.lift.move_to(pickup_angle)
        if not self.jaw.at_angle(config.JAW_OPEN_ANGLE):
            self.jaw.move_to(config.JAW_OPEN_ANGLE)
        self.rack_level = rack_level
        self.state = "PREPARING"
        return self.state

    def ready_for_pickup(self, rack_level):
        """Check the commanded posture without moving either servo."""
        if self.cargo_pole is not None:
            return False
        if not self.jaw.at_angle(config.JAW_OPEN_ANGLE):
            return False
        if rack_level == "lower":
            return self.lift.at_angle(config.LIFT_UP_ANGLE)
        if rack_level == "upper":
            return self.lift.at_angle(config.LIFT_DOWN_ANGLE)
        return False

    def begin_pickup(self, pole, rack_level):
        """Close at the prepared pickup height, then raise upper-rack cargo."""
        if not self.ready_for_pickup(rack_level):
            return "NOT_READY"
        self.jaw.move_to(config.JAW_CLOSE_ANGLE)
        self.rack_level = rack_level
        self.cargo_pole = pole
        self.state = "GRIPPING"
        return self.state

    def begin_open(self):
        """Start opening; update() finishes the command while the main loop runs."""
        self.jaw.move_to(config.JAW_OPEN_ANGLE)
        self.state = "RELEASING"
        return self.state

    def begin_drop(self):
        """Keep the jaw closed until the lift has finished lowering."""
        self.lift.move_to(config.LIFT_DOWN_ANGLE)
        self.state = "LOWERING_TO_DROP"
        return self.state

    def begin_depot_exit(self):
        """Raise the empty open jaw before the wheels start reversing."""
        self.lift.move_to(config.LIFT_UP_ANGLE)
        self.state = "RAISING_EMPTY"
        return self.state

    def update(self):
        """Return (state, pole). Only a completed pickup carries a pole."""
        jaw_done = self.jaw.update()
        lift_done = self.lift.update()
        if not jaw_done or not lift_done:
            return self.state, None

        if self.state == "PREPARING" and self.ready_for_pickup(self.rack_level):
            self.state = "READY"
        elif self.state == "GRIPPING" and self.jaw.at_angle(config.JAW_CLOSE_ANGLE):
            if self.rack_level == "upper":
                self.lift.move_to(config.LIFT_UP_ANGLE)
                self.state = "RAISING_CARGO"
            else:
                self.state = "COMPLETE"
        elif self.state == "LOWERING_TO_DROP" and self.lift.at_angle(config.LIFT_DOWN_ANGLE):
            self.begin_open()
        elif self.state == "RELEASING" and self.jaw.at_angle(config.JAW_OPEN_ANGLE):
            self.cargo_pole = None
            self.state = "COMPLETE"
        elif self.state in ("RAISING_CARGO", "RAISING_EMPTY"):
            if self.lift.at_angle(config.LIFT_UP_ANGLE):
                self.state = "COMPLETE"

        if self.state == "COMPLETE":
            return self.state, self.cargo_pole
        return self.state, None
