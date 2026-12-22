# =============================================================================
# PNCMap.msg —— PNC 地图消息
# =============================================================================
# 描述：PNC 地图，包含道路尺寸、左右边界与中心线的可视化 Marker，
# 供全局规划、参考线生成等模块使用。

std_msgs/Header header                   # 消息头：包含时间戳与坐标系
float64 road_length                      # 道路长度：道路总长度（单位：m）
float64 road_half_width                  # 车道半宽：车道宽度的一半（单位：m）
visualization_msgs/Marker left_boundary  # 左边界：道路左侧边界的可视化 Marker
visualization_msgs/Marker right_boundary # 右边界：道路右侧边界的可视化 Marker
visualization_msgs/Marker midline        # 中心线：道路中心线的可视化 Marker
