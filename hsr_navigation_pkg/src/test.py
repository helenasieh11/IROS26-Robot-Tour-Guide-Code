import tf.transformations
from geometry_msgs.msg import Point, PoseStamped, Quaternion, Twist
import numpy as np
spot_home       = [0.0, 0.0, 0] # Unit: meter meter rad 
quat = tf.transformations.quaternion_from_euler(0, 0, spot_home[2])


print(quat,type(quat))




spot_welcome      = [1.4066819207021004, -0.4471261124353292, 0,    
                     0.0, 0.0, 0.6727210592352152, 0.739896193030786] # Unit: meter  


print(np.array(spot_welcome[2:7], dtype=np.float64).shape)
spot_welcome_quat = np.array(spot_welcome[2:7], dtype=np.float64)
print(np.array(spot_welcome[2:7], dtype=np.float64))

