from controller import Robot, Keyboard
import math

robot = Robot()
keyboard = Keyboard()


timestep=int(robot.getBasicTimeStep())
keyboard.enable(timestep)


front_left_motor = robot.getDevice("frontMovementLeft")
front_right_motor = robot.getDevice("frontMovementRight")
center_left_motor = robot.getDevice("centerMovementLeft")
center_right_motor = robot.getDevice("centerMovementRight")
back_left_motor = robot.getDevice("backMovementLeft")
back_right_motor = robot.getDevice("backMovementRight")

front_turn_left = robot.getDevice("frontTurnLeft")
front_turn_right = robot.getDevice("frontTurnRight")
back_turn_left = robot.getDevice("backTurnLeft")
back_turn_right = robot.getDevice("backTurnRight")

position_sensor_front_left = robot.getDevice("PSfrontTurnLeft")
position_sensor_front_right = robot.getDevice("PSfrontTurnRight")
position_sensor_back_left = robot.getDevice("PSbackTurnLeft")
position_sensor_back_right = robot.getDevice("PSbackTurnRight")

gps = robot.getDevice("gps")
compass = robot.getDevice("compass")
status_led = robot.getDevice("statusLed")
receiver = robot.getDevice("receiver")
emitter = robot.getDevice("emitter")


# collision stuff
#distanceSensorLeft = robot.getDevice("distanceSensorLeft")
#distanceSensorRight = robot.getDevice("distanceSensorRight")
#distanceSensorFront = robot.getDevice("distanceSensorFront")
#if distanceSensorLeft is None or distanceSensorRight is None or distanceSensorFront is None:
#    pass
#else:
#    distanceSensorLeft.enable(timestep)
#    distanceSensorRight.enable(timestep)
#    distanceSensorFront.enable(timestep)


gps.enable(timestep)
compass.enable(timestep)
receiver.enable(timestep)
position_sensor_front_left.enable(timestep)
position_sensor_front_right.enable(timestep)
position_sensor_back_left.enable(timestep)
position_sensor_back_right.enable(timestep)

front_left_motor.setPosition(float("inf"))
front_right_motor.setPosition(float("inf"))
center_left_motor.setPosition(float("inf"))
center_right_motor.setPosition(float("inf"))
back_left_motor.setPosition(float("inf"))
back_right_motor.setPosition(float("inf"))

speed = 2
DistanceThreshold = 0.8
targets = []
wheelTurnAngle = 0.7
wheelTurnSpeed = 1

front_turn_left.setVelocity(wheelTurnSpeed)
front_turn_right.setVelocity(wheelTurnSpeed)
back_turn_left.setVelocity(wheelTurnSpeed)
back_turn_right.setVelocity(wheelTurnSpeed)

manualDriving = False
collisionStop = False
regularStop = False
avoidingObstacle = False
avoidingObstacleTime = 5
currentAvoidingTime = 0

leftSpeed = 0.0
rightSpeed = 0.0

emitter.send(f"register,{robot.getName()}".encode('utf-8'))
def setTurnLeft():
    front_turn_left.setPosition(-wheelTurnAngle)
    front_turn_right.setPosition(-wheelTurnAngle)
    back_turn_left.setPosition(wheelTurnAngle)
    back_turn_right.setPosition(wheelTurnAngle)
def setTurnRight():
    front_turn_left.setPosition(wheelTurnAngle)
    front_turn_right.setPosition(wheelTurnAngle)
    back_turn_left.setPosition(-wheelTurnAngle)
    back_turn_right.setPosition(-wheelTurnAngle)
def setTurnStraight():
    front_turn_left.setPosition(0)
    front_turn_right.setPosition(0)
    back_turn_left.setPosition(0)
    back_turn_right.setPosition(0)

def forward(speed):
    global leftSpeed, rightSpeed
    leftSpeed = speed
    rightSpeed = speed
    setTurnStraight()
def backward(speed):
    global leftSpeed, rightSpeed
    leftSpeed = -speed
    rightSpeed = -speed
    setTurnStraight()
def turnLeftFull(speed):
    global leftSpeed, rightSpeed
    leftSpeed = -speed
    rightSpeed = speed
    setTurnLeft()
def turnRightFull(speed):
    global leftSpeed, rightSpeed
    leftSpeed = speed
    rightSpeed = -speed
    setTurnRight()
def turnLeft(speed):
    global leftSpeed, rightSpeed
    leftSpeed = -speed
    rightSpeed = speed
def turnRight(speed):
    global leftSpeed, rightSpeed
    leftSpeed = speed
    rightSpeed = -speed
def stop():
    global leftSpeed, rightSpeed
    leftSpeed = 0.0
    rightSpeed = 0.0
    setTurnStraight()

def TurnWheelsInPosition():
    inPosition = True
    front_left_position = position_sensor_front_left.getValue()
    back_left_position = position_sensor_back_left.getValue()
    front_right_position = position_sensor_front_right.getValue()
    back_right_position = position_sensor_back_right.getValue()

    #print(f"Front left wheel position: {front_left_position}, Front right wheel position: {front_right_position}")
    
    if math.isclose(front_left_position, 0, abs_tol=0.01) or math.isclose(front_left_position, -wheelTurnAngle, abs_tol=0.01) or math.isclose(front_left_position, wheelTurnAngle, abs_tol=0.01):
        inPosition = True
    else:
        inPosition = False

    if math.isclose(front_right_position, 0, abs_tol=0.01) or math.isclose(front_right_position, -wheelTurnAngle, abs_tol=0.01) or math.isclose(front_right_position, wheelTurnAngle, abs_tol=0.01):
        inPosition = True and inPosition
    else:
        inPosition = False
    if math.isclose(back_left_position, 0, abs_tol=0.01) or math.isclose(back_left_position, -wheelTurnAngle, abs_tol=0.01) or math.isclose(back_left_position, wheelTurnAngle, abs_tol=0.01):
        inPosition = True and inPosition
    else:
        inPosition = False
    if math.isclose(back_right_position, 0, abs_tol=0.01) or math.isclose(back_right_position, -wheelTurnAngle, abs_tol=0.01) or math.isclose(back_right_position, wheelTurnAngle, abs_tol=0.01):
        inPosition = True and inPosition
    else:
        inPosition = False

    return inPosition;

def setMotorSpeeds():
    global leftSpeed, rightSpeed
    if (leftSpeed != 0 or rightSpeed != 0) and not TurnWheelsInPosition():
        leftSpeed = 0
        rightSpeed = 0
    front_left_motor.setVelocity(leftSpeed)
    center_left_motor.setVelocity(leftSpeed)
    back_left_motor.setVelocity(leftSpeed)
    front_right_motor.setVelocity(rightSpeed)
    center_right_motor.setVelocity(rightSpeed)
    back_right_motor.setVelocity(rightSpeed)

def HandleCollisionSafety():
    return True; #uncomment and fix later
    global collisionStop, avoidingObstacle, currentAvoidingTime
    if distanceSensorLeft is None or distanceSensorRight is None or distanceSensorFront is None: return
    left_distance = distanceSensorLeft.getValue()
    right_distance = distanceSensorRight.getValue()
    front_distance = distanceSensorFront.getValue()
    #print(f"Left distance: {left_distance}, Right distance: {right_distance}, Front distance: {front_distance}")
    if left_distance < 5 or right_distance < 5 or front_distance < 5:
        #print("Collision detected! Stopping the rover.")
        collisionStop = True
        stop()
        ReturnTargets()
    elif left_distance < right_distance or front_distance < 80:
        #print("Obstacle detected on the left")
        turnRight(speed/2)
        avoidingObstacle = True
        currentAvoidingTime = 0
    elif right_distance < left_distance:
        #print("Obstacle detected on the right")
        turnLeft(speed/2)
        avoidingObstacle = True
        currentAvoidingTime = 0

def ReturnTargets():
    global targets
    emitter.send(f"unavailable,{robot.getName()}".encode('utf-8'))
    for _ in range(targets.__len__()):
        emitter.send(f"targetReturn,{robot.getName()},{targets[0][0]},{targets[0][1]}".encode('utf-8'))
        targets.pop(0)

while robot.step(timestep) != -1:
    key = keyboard.get_key()
    if not collisionStop:
        status_led.set(0x00FF00)
    else:
        status_led.set(0xFFA500)
    while receiver.getQueueLength() > 0:
        message = receiver.getString()
        task, name = tuple(map(str, message.split(',')[0:2]))
        if name == robot.getName():
            if task == "target":
                x, y = tuple(map(float, message.split(',')[2:]))
                target = (float(x), float(y))
                targets.append(target)
                print("Rover " + robot.getName() + " Target received: " + str(targets))
            elif task == "stop":
                regularStop = True
                stop()
                print("Rover " + robot.getName() + " Stop command received!")
            elif task == "resume":
                regularStop = False
                print("Rover " + robot.getName() + " Resume command received!")
        receiver.nextPacket()
    #print(key)
    #print("Targets: " + str(targets))
    #print("position: "+ str(gps.getValues()) + "direction: " + str((compass.getValues())))
    emitter.send(f"positionUpdate,{robot.getName()},{gps.getValues()[0]},{gps.getValues()[1]}".encode('utf-8'))
    if key == "M":
        manualDriving = True
        collisionStop = False
        ReturnTargets()
    elif key == "T":
        manualDriving = False
        emitter.send(f"available,{robot.getName()}".encode('utf-8'))
    if manualDriving:
        status_led.set(0x0000FF)
        stop()
        if key == "W":
            forward(speed)
            #print("here")
        elif key == "S":
            backward(speed)
        elif key == "A":
            turnLeftFull(speed)
            #print("here")
        elif key == "D":
            turnRightFull(speed)
        elif key == "F":
            turnLeft(speed)
        elif key == "G":
            turnRight(speed)
    elif len(targets) > 0 and not collisionStop and not avoidingObstacle and not regularStop:
        status_led.set(0xFF0000)
        position = gps.getValues()
        dx = targets[0][0] - position[0]
        dy = targets[0][1] - position[1]
        targetAngle = math.atan2(dy, dx)
        #print("target Angle: " + str(math.degrees(targetAngle)))
        currentAngle = math.atan2(compass.getValues()[0], compass.getValues()[1])
        #print("current Angle: " + str(math.degrees(currentAngle)))
        angleDiff = targetAngle - currentAngle
        #print("angle Diff: " + str(math.degrees(angleDiff)))
        if angleDiff > 1:
            turnLeftFull(speed)
        elif angleDiff < -1:
            turnRightFull(speed)
        elif angleDiff > 0.1:
            turnLeft(speed)
            #print("turning right")
        elif angleDiff < -0.1:
            turnRight(speed)
        else:
            forward(speed)
        distance = math.sqrt(dx**2 + dy**2)
        #print("distance to target: " + str(distance))
        if distance < DistanceThreshold:
            target = targets[0]
            stop()
            setMotorSpeeds()

            wait_time = 3.0
            while robot.step(timestep) != -1:
                #print("Waiting for " + str(wait_time) + " seconds...")
                wait_time -= timestep / 1000.0
                if wait_time <= 0:
                    break
                status_led.set(0x00FFFF)
                robot.step(timestep)
            emitter.send(f"complete,{robot.getName()},{target[0]},{target[1]}".encode('utf-8'))
            targets.pop(0)
            print("Rover " + robot.getName() + " Target reached! Remaining targets: " + str(len(targets)))
            #if len(targets) == 0:
                #print("Rover " + robot.getName() + " Tasks completed!")
        HandleCollisionSafety()
    elif avoidingObstacle:
        #print("Avoiding obstacle...")
        status_led.set(0xFFFF00)
        forward(speed/2)
        HandleCollisionSafety()
        currentAvoidingTime += timestep / 1000.0
        if currentAvoidingTime >= avoidingObstacleTime:
            avoidingObstacle = False
            currentAvoidingTime = 0
    
    setMotorSpeeds()