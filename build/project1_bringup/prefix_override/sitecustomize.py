import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/myname/shared/shared/cse4801-robot-autonomous/install/project1_bringup'
