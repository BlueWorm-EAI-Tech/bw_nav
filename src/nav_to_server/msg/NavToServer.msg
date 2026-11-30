# 平面位置（单位：米）。
float64 x
float64 y

# 姿态四元数（分量顺序：x、y、z、w）。
geometry_msgs/Quaternion orientation

# 导航状态字符串，约定仅使用以下四个英文值：
# navigating：导航中，正在前往导航目标。
# standby：待机中，当前处于待机状态。
# to_standby：前往待机中，正在前往待机位置。
# error：异常，导航或相关系统出现异常。
string status
