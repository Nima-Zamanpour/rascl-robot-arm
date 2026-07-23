import sys
import numpy as np
sys.path.insert(0, '/root/ws/src/rascl_wp3_ss26_group2/rascl_wp3_ss26_group2')
from kinematics import RobotKinematics
k = RobotKinematics('/root/ws/install/rascl_description/share/rascl_description/urdf/rasclOnlyBaseShoulder.urdf')
joints = [-0.186, 0.426, -0.082]
print(f"FK: {np.round(k.forward_position(joints), 4)}")
