
import cv2

#Loading the dictionary
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

#Generates 5 different arucos automatically
def aruco_generator(aruco_dict):

    for i in range(1, 6):
        img = cv2.aruco.generateImageMarker(aruco_dict, i, sidePixels=200)
        cv2.imwrite(f'marker_{i}.png', img)

aruco_generator(aruco_dict)