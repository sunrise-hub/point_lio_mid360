# 己方传递区单帧观测，时间戳为点云帧尾，坐标系为 map。
std_msgs/Header header

uint8 UNKNOWN=0    # 未检出且台面观测不足
uint8 EMPTY=1      # 未检出且台面覆盖率达标
uint8 OCCUPIED=2   # 检出至少一个候选簇
uint8 state

# 仅 OCCUPIED 时有位置。紧贴、堆叠或观测碎片会影响簇数，数组长度不能用于计数。
BlockPosition[] positions
