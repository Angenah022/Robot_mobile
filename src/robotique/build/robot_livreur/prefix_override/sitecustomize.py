import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/manou/robot_livreur_ws/src/robotique/install/robot_livreur'
