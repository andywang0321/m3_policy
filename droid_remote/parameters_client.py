"""DROID client parameters for the bridge setup.

Mount this over ``/app/droid/misc/parameters.py`` in the DROID client container.
The NUC server runs on bb8 at 10.42.0.1; the client and openpi run on chopper.
"""

from cv2 import aruco

nuc_ip = "10.42.0.1"
robot_ip = "172.16.0.2"
laptop_ip = "10.42.0.2"
sudo_password = ""
robot_type = "panda"
robot_serial_number = ""

# Bridge keys, not physical ZED serials; the replacement camera wrapper maps
# these names to the bridge payload.
hand_camera_id = "wrist"
varied_camera_1_id = "exterior"
varied_camera_2_id = ""

CHARUCOBOARD_ROWCOUNT = 9
CHARUCOBOARD_COLCOUNT = 14
CHARUCOBOARD_CHECKER_SIZE = 0.020
CHARUCOBOARD_MARKER_SIZE = 0.016
try:
    ARUCO_DICT = aruco.Dictionary_get(aruco.DICT_5X5_100)
except AttributeError:  # OpenCV >= 4.7
    ARUCO_DICT = aruco.getPredefinedDictionary(aruco.DICT_5X5_100)

ubuntu_pro_token = ""
droid_version = "1.3"
