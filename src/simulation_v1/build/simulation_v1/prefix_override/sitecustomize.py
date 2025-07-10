import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/simon-lamontagne/ros2_ws/src/simulation_v1/install/simulation_v1'
