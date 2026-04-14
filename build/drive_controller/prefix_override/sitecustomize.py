import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/rover2026/Desktop/Drive System/ros2_ws/install/drive_controller'
