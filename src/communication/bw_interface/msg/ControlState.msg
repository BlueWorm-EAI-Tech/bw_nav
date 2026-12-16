# Router 发布的内部权威控制状态快照。
# 只描述顶层模式、资源归属与执行代际, 不含场景、租约、超时、确认或权限令牌。

std_msgs/Header header

# Router 启动时基, 与 mode_epoch 共同构成可区分 router 重启的执行代际标识。
# 消费方不得用消息到达顺序、时间戳或 frame_id 代替本字段。
uint64 epoch_boot_id

# 规范化顶层模式: none/action_studio/file/sdk/vr/force_handle/task。
string mode

# 顶层模式切换代际。同一模式重复请求保持幂等, 不推进本字段。
uint64 mode_epoch

# 当前底盘/上装资源所有者。常规模式下与 mode 相同, task 组合模式下两域同属 task。
string chassis_owner
string upper_owner

# 各资源执行代际。顶层模式切换同时推进两域; 同模式局部停止只推进本域。
uint64 chassis_generation
uint64 upper_generation
