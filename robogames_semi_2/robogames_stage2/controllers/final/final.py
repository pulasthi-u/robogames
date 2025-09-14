from controller import Robot
from controller import Camera
import math

robot = Robot()
timestep = int(robot.getBasicTimeStep())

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

# Camera
camera = Camera('camera')
camera.enable(timestep)

# Robot Parameters
wheel_radius = 0.02  # meters
axle_length = 0.07  # meters
cell_size = 0.25  # One step = 0.25m
encoder_unit = wheel_radius  # Each encoder step in meters

wall_threshold = 800
# Sonars read 1000 for 0.1 m. so 1 m = 10000, or 1 cm = 100.

N, E, S, W = 0, 1, 2, 3

fromCell = (0, 15)
destination = (3, 9)
fromOrientation = N

openMaze = []
mazeSize = 20

pose = [0, 0, 0] # x, y, angles

openMaze.append([1] + [1, 1] * mazeSize)
for i in range(mazeSize - 1):
    openMaze.append([1] + [0, 0] * (mazeSize - 1) + [0, 1])
    openMaze.append([1] + [0, 1] * mazeSize)
openMaze.append([1] + [0, 0] * (mazeSize - 1) + [0, 1])
openMaze.append([1] + [1, 1] * mazeSize)

def floodfill(destination):
    destinationX, destinationY = destination
    queue = [destination]
    manhattanDistanceMatrix = [[-1 for i in range(mazeSize)] for j in range(mazeSize)]
    manhattanDistanceMatrix[destinationY][destinationX] = 0
    
    while len(queue) > 0:
        currentX, currentY = queue.pop(0)
        currentManhattanDistance = manhattanDistanceMatrix[currentY][currentX]
        
        openMazeX, openMazeY = 2 * currentX + 1, 2 * currentY + 1
        
        if (currentX > 0) and (openMaze[openMazeY][openMazeX - 1] == 0) and (manhattanDistanceMatrix[currentY][currentX - 1] == -1):
            queue.append((currentX - 1, currentY))
            manhattanDistanceMatrix[currentY][currentX - 1] = currentManhattanDistance + 1
        if (currentX < mazeSize - 1) and (openMaze[openMazeY][openMazeX + 1] == 0) and (manhattanDistanceMatrix[currentY][currentX + 1] == -1):
            queue.append((currentX + 1, currentY))
            manhattanDistanceMatrix[currentY][currentX + 1] = currentManhattanDistance + 1
        if (currentY > 0) and (openMaze[openMazeY - 1][openMazeX] == 0) and (manhattanDistanceMatrix[currentY - 1][currentX] == -1):
            queue.append((currentX, currentY - 1))
            manhattanDistanceMatrix[currentY - 1][currentX] = currentManhattanDistance + 1
        if (currentY < mazeSize - 1) and (openMaze[openMazeY + 1][openMazeX] == 0) and (manhattanDistanceMatrix[currentY + 1][currentX] == -1):
            queue.append((currentX, currentY + 1))
            manhattanDistanceMatrix[currentY + 1][currentX] = currentManhattanDistance + 1
            
    return manhattanDistanceMatrix

def nextCell(currentCell, destination):
    currentX, currentY = currentCell
    openMazeX, openMazeY = 2 * currentX + 1, 2 * currentY + 1
    
    manhattanDistanceMatrix = floodfill(destination)
    currentManhattanDistance = manhattanDistanceMatrix[currentY][currentX]
    
    if (openMaze[openMazeY][openMazeX - 1] != 1) and (currentX > 0) and (manhattanDistanceMatrix[currentY][currentX - 1] == currentManhattanDistance - 1):
        return ((currentX - 1, currentY), W)
    if (openMaze[openMazeY][openMazeX + 1] != 1) and (currentX < mazeSize - 1) and (manhattanDistanceMatrix[currentY][currentX + 1] == currentManhattanDistance - 1):
        return ((currentX + 1, currentY), E)
    if (openMaze[openMazeY - 1][openMazeX] != 1) and (currentY > 0) and (manhattanDistanceMatrix[currentY - 1][currentX] == currentManhattanDistance - 1):
        return ((currentX, currentY - 1), N)
    if (openMaze[openMazeY + 1][openMazeX] != 1) and (currentY < mazeSize - 1)  and (manhattanDistanceMatrix[currentY + 1][currentX] == currentManhattanDistance - 1):
        return ((currentX, currentY + 1), S)

def stepAndUpdatePose():
    dt = timestep / 1000

    start_ps_r = ps_r.getValue()
    start_ps_l = ps_l.getValue()
    
    while math.isnan(start_ps_r):
        robot.step(timestep)
        start_ps_r = ps_r.getValue()
        start_ps_l = ps_l.getValue()
    
    return_value = robot.step(timestep)
    
    end_ps_r = ps_r.getValue()
    end_ps_l = ps_l.getValue()
    
    r_wheel_angle_turned = end_ps_r - start_ps_r
    l_wheel_angle_turned = end_ps_l - start_ps_l
    
    r_wheel_omega = r_wheel_angle_turned / dt
    l_wheel_omega = l_wheel_angle_turned / dt

    r_wheel_v = r_wheel_omega * wheel_radius
    l_wheel_v = l_wheel_omega * wheel_radius
    
    robot_omega = (l_wheel_v - r_wheel_v) / axle_length # CW is positive
    robot_angle = robot_omega * dt
    
    if robot_omega != 0:
        r_wheel_to_ICoR = r_wheel_v / robot_omega
        robot_dy = (r_wheel_to_ICoR + axle_length / 2) * (math.sin(pose[2] + robot_angle) - math.sin(pose[2]))
        robot_dx = (r_wheel_to_ICoR + axle_length / 2) * (math.cos(pose[2]) - math.cos(pose[2] + robot_angle))
    else:
        robot_dy = l_wheel_v * dt * math.cos(pose[2])
        robot_dx = l_wheel_v * dt * math.sin(pose[2])
 
    pose[0] += robot_dx
    pose[1] += robot_dy
    pose[2] += robot_angle
    
    return return_value

# Move forward by 0.25m
def move_forward():
    target_distance = pose[1] + cell_size

    while stepAndUpdatePose() != -1:        
        left_wall = ds_l.getValue()
        right_wall = ds_r.getValue()
        front_wall = ds_fm.getValue()

        if not ((left_wall < 900) and (right_wall < 900)):
            # it is not the case that there are walls on both the right and left.
            # i.e., we will set the error to zero in the following cases
            # - one side wall is present and the other is not
            # - no wall on either side

            error = 0
        else:
            error = (right_wall - left_wall) / 100

        front_error = front_wall - 422
        # if abs(front_error) 

        motor_l.setVelocity(2 + error)
        motor_r.setVelocity(2 - error)

        if (pose[1]) >= target_distance:
            break

    motor_l.setVelocity(0)
    motor_r.setVelocity(0)
    stepAndUpdatePose()

def turn_angle(angle):
    target_angle = pose[2] + angle

    while stepAndUpdatePose() != -1:
        if (angle > 0):
            motor_l.setVelocity(1)
            motor_r.setVelocity(-1)

            if (pose[2]) >= target_angle:
                break
        else:
            motor_l.setVelocity(-1)
            motor_r.setVelocity(1)

            if (pose[2]) <= target_angle:
                break

    motor_l.setVelocity(0)
    motor_r.setVelocity(0)
    stepAndUpdatePose()

def wait(seconds):
    start_time = robot.getTime()
    while robot.getTime() - start_time < seconds:
        motor_l.setVelocity(0)
        motor_r.setVelocity(0)
        robot.step(timestep)

def find_walls():
    front = ds_fm.getValue()
    left = ds_l.getValue()
    right = ds_r.getValue()

    while math.isnan(front):
        front = ds_fm.getValue()
        left = ds_l.getValue()
        right = ds_r.getValue()
        stepAndUpdatePose()

    print (front, left, right)

    return (front < wall_threshold, left < wall_threshold, right < wall_threshold)

def turn(fromDirection, toDirection):
    if fromDirection == toDirection:
        # NO TURN NEEDED
        return
    elif toDirection == (fromDirection + 1) % 4:
        # TURN RIGHT ONCE
        turn_angle(math.pi / 2 - 0.2) # -0.2 is a correction
    elif toDirection == (fromDirection - 1) % 4:
        # TURN LEFT ONCE
        turn_angle(-math.pi / 2 + 0.2)
    elif toDirection == (fromDirection + 2) % 4:
        # TURN RIGHT/LEFT TWICE
        turn_angle(-math.pi + 0.4) # check

def addWalls(currentCell, orientation, walls):
    currentX, currentY = currentCell
    openMazeX, openMazeY = 2 * currentX + 1, 2 * currentY + 1

    front, left, right = walls
    
    if ((orientation == N) and front) or ((orientation == E) and left) or ((orientation == W) and right):
        openMaze[openMazeY - 1][openMazeX] = 1
        print ("WALL ADDED AT", openMazeX, openMazeY - 1)
    elif ((orientation == N) and right) or ((orientation == E) and front) or ((orientation == S) and left):
        openMaze[openMazeY][openMazeX + 1] = 1
        print ("WALL ADDED AT", openMazeX + 1, openMazeY)
    elif ((orientation == S) and front) or ((orientation == E) and right) or ((orientation == W) and left):
        openMaze[openMazeY + 1][openMazeX] = 1
        print ("WALL ADDED AT", openMazeX, openMazeY + 1)
    elif ((orientation == N) and left) or ((orientation == W) and front) or ((orientation == S) and right):
        openMaze[openMazeY][openMazeX - 1] = 1
        print ("WALL ADDED AT", openMazeX - 1, openMazeY)

directions = {N : "North", S : "South", E : "East", W : "West"}

while True:
    walls = find_walls()
    addWalls(fromCell, fromOrientation, walls)

    currentX, currentY = fromCell

    

    print ("IN", fromCell, "FACING", directions[fromOrientation])

    toCell, toOrientation = nextCell(fromCell, destination)

    print ("GO TO", toCell, "TURN TO", directions[toOrientation])
    
    pose = [0, 0, 0]
    turn(fromOrientation, toOrientation)
    fromOrientation = toOrientation
    
    print ("NOW FACING", directions[fromOrientation], "WILL MOVE FORWARD")

    pose = [0, 0, 0]
    move_forward()
    fromCell = toCell

    print ("MOVED FWD")

    if fromCell == destination:
        break
