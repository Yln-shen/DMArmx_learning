#CubeInfo.msg
# 单个方块的 2D 检测结果（像素 / 度）；3D 位姿由 vision_bridge 用固定平面 + 手眼矩阵换算

float32 cx        # 中心 x（像素）
float32 cy        # 中心 y（像素）
float32 width     # 外接矩形短边（像素）
float32 length    # 外接矩形长边（像素）
float32 angle     # 外接矩形角度（度）
