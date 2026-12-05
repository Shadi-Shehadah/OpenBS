
class Joint:

    def __init__(self, name, min_angle, max_angle):

        self.name = name
        self.min_angle = min_angle
        self.max_angle = max_angle

        self.angle = 0

    def set_angle(self, angle):

        # Restrict movement to the allowed range
        self.angle = max(
            self.min_angle,
            min(self.max_angle, angle)
        )

    def get_angle(self):

        return self.angle
