# 视觉检测到的目标结果
bool    found        # 是否检测到目标
float32 confidence   # 置信度 0..1
float32 center_x     # 目标框中心 x（像素）
float32 center_y     # 目标框中心 y（像素）
float32 offset_x     # 归一化左右偏移，-1(左)..+1(右)，0 居中
float32 width        # 框宽（像素）
float32 height       # 框高（像素）
float32 depth        # 目标中心实测深度（米，已标定）；未检测/无效时为 -1
