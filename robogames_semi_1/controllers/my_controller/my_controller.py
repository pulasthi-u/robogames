"""my_controller controller."""

# You may need to import some classes of the controller module. Ex:
#  from controller import Robot, Motor, DistanceSensor
from controller import Robot

# create the Robot instance.
robot = Robot()

# get the time step of the current world.
timestep = int(robot.getBasicTimeStep())

# You should insert a getDevice-like function in order to get the
# instance of a device of the robot. Something like:
#  motor = robot.getDevice('motorname')
#  ds = robot.getDevice('dsname')
#  ds.enable(timestep)

motorNames = ["f", "r", "b", "l"]
motorDevices = []
for motorName in motorNames:
    motorDevices.append(robot.getDevice(motorName))
    motorDevices[-1].setPosition(float("Inf"))
    motorDevices[-1].setVelocity(1)

while robot.step(timestep) != -1:
     motorDevices[0].setVelocity(-1) # -1
     motorDevices[1].setVelocity(1)
     motorDevices[2].setVelocity(-1) # 1
     motorDevices[3].setVelocity(1) # ok
# Enter here exit cleanup code.
