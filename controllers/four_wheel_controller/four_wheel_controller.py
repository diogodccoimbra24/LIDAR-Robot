

from controller import Robot, Keyboard
import numpy as np
import cv2

if __name__ == '__main__':

    #Create the Robot instance.
    robot = Robot()

    #Get the time step of the current world.
    timestep = int(robot.getBasicTimeStep())


    #Creates LIDAR (Testing)
    lidar = robot.getDevice('lidar')
    lidar.enable(timestep)
    lidar.enablePointCloud()


    #Creating camera device
    camera = robot.getDevice('camera')
    camera.enable(timestep)


    #Front left motor
    fl = robot.getDevice('fl_motor')
    #Front right motor
    fr = robot.getDevice('fr_motor')
    #Back left motor
    bl = robot.getDevice('bl_motor')
    #Back right motor
    br = robot.getDevice('br_motor')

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
        fl.setVelocity(10.0)
        fr.setVelocity(10.0)
        bl.setVelocity(10.0)
        br.setVelocity(10.0)

    #Makes the robot go to the left
    def move_left():
        fl.setVelocity(2.0)
        fr.setVelocity(10.0)
        bl.setVelocity(2.0)
        br.setVelocity(10.0)

    #Makes the robot go to the right
    def move_right():
        fl.setVelocity(10.0)
        fr.setVelocity(2.0)
        bl.setVelocity(10.0)
        br.setVelocity(2.0)

    #Makes the robot go back
    def backward_movement():
        fl.setVelocity(-10.0)
        fr.setVelocity(-10.0)
        bl.setVelocity(-10.0)
        br.setVelocity(-10.0)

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

    #Camera specs
    def read_camera():

        width = camera.getWidth()
        height = camera.getHeight()
        image = camera.getImage()

        return width, height, image

    #Turning the camera image to from BGRA to gray scale, and returning img to use in the drawings of the detection
    def process_camera_image(image, height, width):

        array_1d = np.frombuffer(image, dtype=np.uint8)
        img = array_1d.reshape((height, width, 4))
        gray = cv2.cvtColor(img, cv2.COLOR_BGRA2GRAY)

        return gray,img


    #Distance before collision
    SAFE_DISTANCE = 0.50

    #Returns true when the front, and the corners (front_left and front_right) are clear to avoid collisions
    def is_front_clear(front, front_left, front_right):

        if front > SAFE_DISTANCE and  front_left > SAFE_DISTANCE and front_right > SAFE_DISTANCE:
            return True
        else:
            return False


    #Keeps track of which way the robot is currently turning (short-term memory)
    actual_state = None

    #Counts how many consecutive steps the robot has spent turning in the same state without the front becoming clear again.
    stuck_counter = 0

    #How many steps the robot is allowed to keep turning in the same state before it's considered "stuck" and triggers a backward movement.
    STUCK_LIMIT = 70

    #Established treshold based on the distance of the robot against the markers, it only starts to detect, when it surpasses this value
    MARKER_MIN_AREA = 1000

    #Confirmed division where the robot is currently located
    current_room = None

    #Candidate room where we are counting the frames, to really confirm
    candidate_room = None

    #Counter that records the amount of frames recorded by the robot, in a specific marker
    frame_counter = 0

    #Number of frames needed to confirm the exacto division where the robot is located
    ROOM_CONFIRM_FRAMES = 5

    #Setting up the aruco detector
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    aruco_params = cv2.aruco.DetectorParameters()
    detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)

    while robot.step(timestep) != -1:

        #Unpacks the distances for each direction
        front, front_left, front_right, left, back, right = read_lidar()

        #Gets the raw camera frame and it's directions
        width, height, image = read_camera()

        #Converts bytes into two images
        gray, color_img = process_camera_image(image, height, width)

        #Converting BGRA TO BGR
        color_img = cv2.cvtColor(color_img, cv2.COLOR_BGRA2BGR)

        #To detect the aruco markers
        corners, ids, rejected = detector.detectMarkers(gray)

        #To avoid problems when the robot is seeing the same markers, that way it will count the onw with the biggest area to the counter
        best_id = None
        best_area = 0

        #Only starts to detect when the camera points to a marker
        if ids is not None:
            #Used to draw the detection around the markers
            draw = cv2.aruco.drawDetectedMarkers(color_img, corners, ids)

            #Goes through each detected marker paired with its corners
            for marker_id, corner in zip(ids, corners):
                pts = corner[0]
                area = cv2.contourArea(pts)

                #Only counts the marker if it's above the established treshold
                if area > MARKER_MIN_AREA and area > best_area:

                    #Converting the area to best area, that way will use that one as reference for the counter
                    best_area = area
                    best_id = int(marker_id[0])

            #Condition that only takes place when the robot detects the best aruco
            if best_id is not None:

                #If the best marker equals to the division that the robot is located, the counter will keep increasing
                if best_id == candidate_room:
                    frame_counter += 1

                #If not it will change the candidate room will be the one that's associated with the new best marker, and the counter returns to 1
                else:
                    candidate_room = best_id
                    frame_counter = 1

            #If the counter reaches the maximum of frames, meaning 5, the robot can confirm his exact division
            if frame_counter >= ROOM_CONFIRM_FRAMES:
                current_room = candidate_room
                print(f'Divisão atual confirmada: {current_room}')


        #Opens the camera in webots
        cv2.imshow('Camera', color_img)
        cv2.waitKey(1)


        #If it's clear it will go in front without adding any value to the stuck counter
        if is_front_clear(front, front_left, front_right):
            actual_state = None
            stuck_counter = 0
            move_forward()

        #If its blocked it will choose between left or right. if the chosen side is clear it will move on, if it's again blocked it will add a vlue to the counter
        else:
            if actual_state is None:
                actual_state = 'left' if left > right else 'right'
                stuck_counter = 0
            else:
                stuck_counter += 1

            #Been turning too long without success: back away to create space before trying again
            if stuck_counter > STUCK_LIMIT:
                backward_movement()
                if stuck_counter > STUCK_LIMIT + 30:
                    actual_state = None
                    stuck_counter = 0
            elif actual_state == 'left':
                move_left()
            else:
                move_right()


