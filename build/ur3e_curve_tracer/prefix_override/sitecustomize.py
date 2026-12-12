import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/rylandf/ENPM662/662_Project2/install/ur3e_curve_tracer'
