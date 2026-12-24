import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/mnt/c/Users/dhanu/Desktop/porfolio/gazebo_warehouse_agv/ros2_ws/install/warehouse_agv_pkg'
