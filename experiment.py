
class Lamp:

    def __init__(self):
        # Initial position of the lamp
        self.yaw = 0
        self.pitch = 0

        print("Robotic Lamp Initialized!")

    def move(self, yaw, pitch):

        # Update the lamp position
        self.yaw = yaw
        self.pitch = pitch

        print(f"Yaw: {self.yaw} degrees")
        print(f"Pitch: {self.pitch} degrees")

    def reset(self):

        # Return to the neutral position
        self.move(0, 0)


# Create our lamp
my_lamp = Lamp()

# Test movements
my_lamp.move(30, 0)
my_lamp.move(-30, 20)
my_lamp.reset()

