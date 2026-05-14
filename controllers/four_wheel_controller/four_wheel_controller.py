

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

    #Creates Camera (Testing)
    camera = robot.getDevice("camera")
    camera.enable(timestep)

    #Front left motor
    fl = robot.getDevice("fl_motor")
    #Front right motor
    fr = robot.getDevice("fr_motor")
    #Back left motor
    bl = robot.getDevice("bl_motor")
    #Back right motor
    br = robot.getDevice("br_motor")


    fl.setPosition(float('inf'))
    fl.setVelocity(0.0)

    fr.setPosition(float('inf'))
    fr.setVelocity(0.0)

    bl.setPosition(float('inf'))
    bl.setVelocity(0.0)

    br.setPosition(float('inf'))
    br.setVelocity(0.0)


    while robot.step(timestep) != -1:


        key = keyboard.getKey()

        #Stopped
        fl.setVelocity(0)
        fr.setVelocity(0)
        bl.setVelocity(0)
        br.setVelocity(0)

        #Forward movement
        if key == ord('W'):
            fl.setVelocity(5.0)
            fr.setVelocity(5.0)
            bl.setVelocity(5.0)
            br.setVelocity(5.0)
        #Left movement
        elif key == ord('A'):
            fl.setVelocity(-5.0)
            fr.setVelocity(5.0)
            bl.setVelocity(-5.0)
            br.setVelocity(5.0)
        #Right movement
        elif key == ord('D'):
            fl.setVelocity(5.0)
            fr.setVelocity(-5.0)
            bl.setVelocity(5.0)
            br.setVelocity(-5.0)
        #Backward movement
        elif key == ord('S'):
            fl.setVelocity(-5.0)
            fr.setVelocity(-5.0)
            bl.setVelocity(-5.0)
            br.setVelocity(-5.0)

        #Testing the LIDAR and the Camera
        ranges = lidar.getRangeImage()

        front = ranges[0]
        left = ranges[90]
        back = ranges[180]
        right = ranges[270]

        print("Front:", front, " Left:", left, " Back:", back, " Right:", right)

        image = camera.getImage()
        print("Camera image:", image is not None)


