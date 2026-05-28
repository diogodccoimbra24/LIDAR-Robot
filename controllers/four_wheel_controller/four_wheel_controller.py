

from controller import Robot, Keyboard

if __name__ == "__main__":

    #Create the Robot instance.
    robot = Robot()

    #Get the time step of the current world.
    timestep = int(robot.getBasicTimeStep())

    #Creates the Keyboard instance
    keyboard = Keyboard()
    keyboard.enable(timestep)

    #Creates LIDAR (Testing)
    lidar = robot.getDevice("lidar")
    lidar.enable(timestep)
    lidar.enablePointCloud()


    #Front left motor
    fl = robot.getDevice("fl_motor")
    #Front right motor
    fr = robot.getDevice("fr_motor")
    #Back left motor
    bl = robot.getDevice("bl_motor")
    #Back right motor
    br = robot.getDevice("br_motor")

    #Initial values of the motors
    fl.setPosition(float('inf'))
    fl.setVelocity(0.0)

    fr.setPosition(float('inf'))
    fr.setVelocity(0.0)

    bl.setPosition(float('inf'))
    bl.setVelocity(0.0)

    br.setPosition(float('inf'))
    br.setVelocity(0.0)

    #Makes the robot stop
    def stop_robot():
        fl.setVelocity(0)
        fr.setVelocity(0)
        bl.setVelocity(0)
        br.setVelocity(0)

    #Makes the robot move forward
    def move_forward():
        fl.setVelocity(5.0)
        fr.setVelocity(5.0)
        bl.setVelocity(5.0)
        br.setVelocity(5.0)

    #Makes the robot go to the left
    def move_left():
        fl.setVelocity(-5.0)
        fr.setVelocity(5.0)
        bl.setVelocity(-5.0)
        br.setVelocity(5.0)

    #Makes the robot go to the right
    def move_right():
        fl.setVelocity(5.0)
        fr.setVelocity(-5.0)
        bl.setVelocity(5.0)
        br.setVelocity(-5.0)

    #Makes the robot go back
    def backward_movement():
        fl.setVelocity(-5.0)
        fr.setVelocity(-5.0)
        bl.setVelocity(-5.0)
        br.setVelocity(-5.0)

    #Range that the radar can read
    def read_lidar():
        ranges = lidar.getRangeImage()

        front = min(ranges[165:196])
        #Add front_left and front_right to try to catch all objects, including corners or table legs
        front_left = min(ranges[120:166])
        front_right = min(ranges[195:241])
        left = min(ranges[75:106])
        right = min(ranges[255:286])
        #It crosses with index 0
        back = min(ranges[345:360] + ranges[0:16])

        return front, front_left, front_right, left, back, right


    #Distance before collision
    SAFE_DISTANCE = 0.35


    while robot.step(timestep) != -1:

        #Testing the LIDAR
        front, front_left, front_right, left, back, right = read_lidar()
        print(' Front:', front,' Front Left:', front_left, ' Front Right:', front_right, ' Left:', left, ' Back:', back, ' Right:', right)

        key = keyboard.getKey()

        #Stopped
        stop_robot()

        #Forward movement
        if key == ord('W'):
            #Makes the robot stop when the value is below the safe distance, avoiding collisions
            if front > SAFE_DISTANCE:
                move_forward()
            else:
                stop_robot()
        #Left movement
        elif key == ord('A'):
            if left > SAFE_DISTANCE:
                move_left()
            else:
                stop_robot()
        #Right movement
        elif key == ord('D'):
            if right > SAFE_DISTANCE:
                move_right()
            else:
                stop_robot()
        #Backward movement
        elif key == ord('S'):
            if back > SAFE_DISTANCE:
                backward_movement()
            else:
                stop_robot()



