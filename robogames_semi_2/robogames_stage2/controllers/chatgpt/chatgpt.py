from controller import Robot
import math

# Initialize Webots Robot
robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Motors
motor_l = robot.getDevice('motor_l')
motor_r = robot.getDevice('motor_r')
motor_l.setPosition(float('inf'))
motor_r.setPosition(float('inf'))
motor_l.setVelocity(0)
motor_r.setVelocity(0)

# Encoders
ps_l = robot.getDevice('ps_l')
ps_r = robot.getDevice('ps_r')
ps_l.enable(timestep)
ps_r.enable(timestep)

# IR Distance Sensors
ds_fl = robot.getDevice('ds_fl')  # Front Left
ds_fm = robot.getDevice('ds_fm')  # Front Middle
ds_fr = robot.getDevice('ds_fr')  # Front Right
ds_l = robot.getDevice('ds_l')    # Left
ds_r = robot.getDevice('ds_r')    # Right

for sensor in [ds_fl, ds_fm, ds_fr, ds_l, ds_r]:
    sensor.enable(timestep)

# Robot Parameters
wheel_radius = 0.2  # meters
dist_between_wheels = 0.055  # meters
cell_size = 0.25  # One step = 0.25m
encoder_unit = wheel_radius  # Each encoder step in meters

# Move forward by 0.25m
def move_forward():
    target_distance = cell_size
    motor_l.setVelocity(4)
    motor_r.setVelocity(4)

    start_l = ps_l.getValue()
    start_r = ps_r.getValue()

    while robot.step(timestep) != -1:
        left_dist = (ps_l.getValue() - start_l) * encoder_unit
        right_dist = (ps_r.getValue() - start_r) * encoder_unit
        avg_dist = (left_dist + right_dist) / 2

        if avg_dist >= target_distance:
            break

    motor_l.setVelocity(0)
    motor_r.setVelocity(0)

# Rotate 90° right
def turn_right():
    print("right")
    motor_l.setVelocity(2)
    motor_r.setVelocity(-2)

    start_l = ps_l.getValue()
    target_rotation = 11*(((math.pi / 2) * (dist_between_wheels / 2))/wheel_radius)

    while robot.step(timestep) != -1:
        left_angle = (ps_l.getValue() - start_l)
        if left_angle >= target_rotation:
            break

    motor_l.setVelocity(0)
    motor_r.setVelocity(0)

# Rotate 90° left
def turn_left():
    print("left")
    motor_l.setVelocity(-2)
    motor_r.setVelocity(2)

    start_l = ps_r.getValue()
    print(start_l)
    target_rotation = ((math.pi / 2) * (dist_between_wheels / 2))/wheel_radius

    while robot.step(timestep) != -1:
        left_angle = (ps_r.getValue() - start_l)
        print(left_angle)
        if left_angle >= target_rotation:
            break

    motor_l.setVelocity(0)
    motor_r.setVelocity(0)

# Scan for Walls
def detect_walls():
    front_distances = [ds_fl.getValue(), ds_fm.getValue(), ds_fr.getValue()]
    left_distance = ds_l.getValue()
    right_distance = ds_r.getValue()

    side_wall_threshold = 1400  # Adjust based on your sensors
    front_wall_threshold = 1500
    print(str(front_distances) + " " + str(left_distance) + " " + str(right_distance))


    front_wall = front_distances[1] > front_wall_threshold
    left_wall = left_distance > side_wall_threshold
    right_wall = right_distance > side_wall_threshold

    return front_wall, left_wall, right_wall

# Wall-Following Logic
def wall_following():
    while robot.step(timestep) != -1:
        front_wall, left_wall, right_wall = detect_walls()

        if not front_wall:  # If no wall on the right, turn right
            move_forward()
            pass
        elif not right_wall:  # If no wall ahead, move forward
            turn_right()
            pass
        else:  # If wall ahead, turn left
            turn_left()
            
            pass

# Run Maze Navigation
wall_following()
