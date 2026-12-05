# E题

这个代码可以用在maixcam和maixcam2上, 注意models包含了maixcam和maixcam2的模型, 如果不需要可以自行删除

思路:
1. 使用yolo26检测小球
2. 固定maixcam到水管正上方, 固定水管, 计算小球在摄像头画面的像素位置, 反推出小球在水管上的位置

配置(可能没写全, 具体要自己看代码):

-  是否开启推流, 推荐同时只开启一个, 默认使用webrtc
USE_RTSP=False
USE_JPEG=False
USE_WEBRTC=True

- 输入打印. 关掉后提升帧率
DEBUG_LOG=False

- 畸变校准
LENS_CORR_ENABLE=False
LENS_CORR_STRENGTH=0.6

- UART4 坐标输出
USE_UART=True
格式: B3 B3 xH xL yH yL flag
识别成功: flag=1, x/y=滤波后的钢球像素中心
丢失目标: flag=0, x/y=上一次有效钢球像素中心
开机后从未识别成功: 不发送串口帧

- 屏幕显示
识别成功时显示 BALL 物理位置和 CX/CY/F:1
丢失目标时显示 BALL LOST 和上一次有效 CX/CY/F:0
