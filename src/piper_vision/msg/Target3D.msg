# 3D目标位置与顶抓估计
Header header
string class_name                 # 类别名称
float64 confidence                # 检测置信度
geometry_msgs/Point position      # 3D位置
geometry_msgs/Quaternion orientation  # 抓取轴方向（默认为平面 yaw）
float64 major_length              # 物体主轴长度（米）
float64 minor_length              # 物体次轴长度（米）
float64 height                    # 物体高度（米）
float64 grasp_span                # 夹爪闭合方向需要跨过的尺寸（米）
