# =============================================================================
# LocalPathPoint.msg —— 局部路径点消息
# =============================================================================
# 描述：局部路径上的单个点，包含笛卡尔位姿与 Frenet 坐标系下的
# 各阶导数、航向角、曲率等信息，是路径规划的完整描述。

geometry_msgs/PoseStamped pose  # 位置和航向：该路径点在笛卡尔坐标系下的位姿
float64 s                       # s：Frenet 坐标系下沿参考线的纵向弧长
float64 l                       # l：Frenet 坐标系下相对参考线的横向偏移
float64 ds_dt                   # ds/dt：纵向弧长对时间的一阶导数
float64 dl_ds                   # l'：横向偏移对弧长的一阶导数
float64 dl_dt                   # dl_dt：横向偏移对时间的一阶导数
float64 dds_dt                  # dds/dt：纵向弧长对时间的二阶导数（加速度）
float64 ddl_ds                  # l''：横向偏移对弧长的二阶导数
float64 ddl_dt                  # ddl_dt：横向偏移对时间的二阶导数
float64 theta                   # 航向角：该点的航向角（单位：rad）
float64 kappa                   # 曲率：该点的曲率
float64 dkappa                  # 曲率变化率：曲率对弧长的一阶导数
float64 rs                      # rs：该点投影到参考线上的弧长
float64 rtheta                  # rtheta：投影点的航向角
float64 rkappa                  # rkappa：投影点的曲率
float64 rdkappa                 # rdkappa：投影点的曲率变化率
