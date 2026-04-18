import cv2
import numpy as np
import math

# 相机参数
camera_matrix = np.array([
    [496.8, 0, 305.29],
    [0, 495.02, 274.31],
    [0, 0, 1]
], dtype=np.float32)

dist_coeffs = np.array([-0.480003616602357, 0.295570656773631, 
                       -0.000532223886668543, -0.000103897937464121, 
                       -0.107320244853150], dtype=np.float32)

cube_size = 0.03  # 米

# 立方体的3D坐标
object_points = np.array([
    [0, 0, 0],
    [cube_size, 0, 0],
    [cube_size, cube_size, 0],
    [0, cube_size, 0]
], dtype=np.float32)

# 红色HSV阈值范围
lower_red1 = np.array([0, 60, 50])
upper_red1 = np.array([12, 255, 255])
lower_red2 = np.array([168, 60, 50])
upper_red2 = np.array([180, 255, 255])

# 机器人参数
P = 11     # 厘米
a1 = 10    # 厘米           
a2 = 11    # 厘米
a3 = 10    # 厘米
a4 = 15    # 厘米

def calculate_joints(x_cam_m, y_cam_m):
    """
    根据相机坐标计算机器人关节角度
    x_cam_m, y_cam_m: 从相机获取的坐标（米）
    返回: j1, j2, j3, j4 (度)
    """
    # 将米转换为厘米
    x_cam_cm = x_cam_m * 100
    y_cam_cm = y_cam_m * 100
    
    # 按照要求重新赋值：X = x_cam + 9.4, Y = 5.7 - y_cam, Z = 0
    X = x_cam_cm + 9.4
    Y = 5.7 - y_cam_cm
    Z = 0  # 厘米

    # 计算j1
    if X == 0:
        j1 = 90
    else:
        j1 = math.atan((Y + P) / X) * (180 / math.pi)

    n = 0
    m = 0
    result_j2 = 0
    result_j3 = 0
    result_j4 = 0

    # 第一遍：计算有效解的数量
    for i in range(181):
        j_all = math.pi * i / 180
        
        length = math.sqrt((Y + P) * (Y + P) + X * X)
        height = Z
        
        L = length - a4 * math.sin(j_all)
        H = height - a4 * math.cos(j_all) - a1
        
        Cosj3 = ((L * L) + (H * H) - (a2 * a2) - (a3 * a3)) / (2 * a2 * a3)
        
        if -1 <= Cosj3 <= 1:
            Sinj3 = math.sqrt(1 - (Cosj3 * Cosj3))
            
            j3 = math.atan2(Sinj3, Cosj3) * (180 / math.pi)
            
            K2 = a3 * math.sin(j3 * math.pi / 180)
            K1 = a2 + a3 * math.cos(j3 * math.pi / 180)
            
            Cosj2 = (K2 * L + K1 * H) / (K1 * K1 + K2 * K2)
            
            if -1 <= Cosj2 <= 1:
                Sinj2 = math.sqrt(1 - (Cosj2 * Cosj2))
                
                j2 = math.atan2(Sinj2, Cosj2) * 180 / math.pi
                j4 = j_all * 180 / math.pi - j2 - j3
                
                if (j2 >= 0 and j2 <= 180 and 
                    j3 >= 0 and j3 <= 180 and 
                    j4 >= -90 and j4 <= 90):
                    n += 1

    # 第二遍：找到中间解
    for i in range(181):
        j_all = math.pi * i / 180
        
        length = math.sqrt((Y + P) * (Y + P) + X * X)
        height = Z
        
        L = length - a4 * math.sin(j_all)
        H = height - a4 * math.cos(j_all) - a1
        
        Cosj3 = ((L * L) + (H * H) - (a2 * a2) - (a3 * a3)) / (2 * a2 * a3)
        
        if -1 <= Cosj3 <= 1:
            Sinj3 = math.sqrt(1 - (Cosj3 * Cosj3))
            
            j3 = math.atan2(Sinj3, Cosj3) * (180 / math.pi)
            
            K2 = a3 * math.sin(j3 * math.pi / 180)
            K1 = a2 + a3 * math.cos(j3 * math.pi / 180)
            
            Cosj2 = (K2 * L + K1 * H) / (K1 * K1 + K2 * K2)
            
            if -1 <= Cosj2 <= 1:
                Sinj2 = math.sqrt(1 - (Cosj2 * Cosj2))
                
                j2 = math.atan2(Sinj2, Cosj2) * 180 / math.pi
                j4 = j_all * 180 / math.pi - j2 - j3
                
                if (j2 >= 0 and j2 <= 180 and 
                    j3 >= 0 and j3 <= 180 and 
                    j4 >= -90 and j4 <= 90):
                    
                    m += 1
                    if m == n // 2 or m == (n + 1) // 2:
                        result_j2 = j2
                        result_j3 = j3
                        result_j4 = j4
                        break

    return j1, result_j2, result_j3, result_j4

# 打开摄像头
cap = cv2.VideoCapture(0)


# 跟踪是否已经输出了角度
angle_printed = False

while True:
    ret, frame = cap.read()
    if not ret:
        print("无法读取摄像头")
        break

    # 转换为HSV颜色空间
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    # 创建红色掩码
    mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
    mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
    mask = mask1 | mask2

    # 形态学操作去除噪声
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

    # 查找轮廓
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    cube_detected = False
    
    if contours:
        cnt = max(contours, key=cv2.contourArea)
        if cv2.contourArea(cnt) > 1000:
            # 多边形逼近
            epsilon = 0.02 * cv2.arcLength(cnt, True)
            approx = cv2.approxPolyDP(cnt, epsilon, True)

            if len(approx) == 4:
                image_points = approx.reshape(4, 2).astype(np.float32)

                # 使用PnP求解3D位置
                success, rvec, tvec = cv2.solvePnP(
                    object_points,
                    image_points,
                    camera_matrix,
                    dist_coeffs,
                    flags=cv2.SOLVEPNP_ITERATIVE
                )

                if success:
                    cube_detected = True
                    x_cam_m, y_cam_m, _ = tvec.flatten()
                    
                    # 计算关节角度
                    j1, j2, j3, j4 = calculate_joints(x_cam_m, y_cam_m)
                    
                    # 在图像上显示关节角度
                    joints_text = f"J1={j1:.1f}° J2={j2:.1f}° J3={j3:.1f}° J4={j4:.1f}°"
                    cv2.putText(frame, joints_text, (20, 40),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 0), 2)
                    
                    # 绘制检测到的轮廓
                    cv2.drawContours(frame, [approx], -1, (0, 255, 0), 2)
                    
                    # 只在第一次检测到时输出角度
                    if not angle_printed:
                
                        print(f"j1={j1:.2f}°, j2={j2:.2f}°, j3={j3:.2f}°, j4={j4:.2f}°")
                    
                        angle_printed = True
    else:
        # 如果没有检测到立方体，重置标志
        if angle_printed:
            angle_printed = False
            print("\n立方体已移出视野，准备下一次检测...")

    # 显示检测状态
    status_text = "检测状态: " + ("已检测到立方体" if cube_detected else "未检测到立方体")
    cv2.putText(frame, status_text, (20, 70),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

    # 显示图像
    cv2.imshow("Red Cube Detection", frame)

    # 检查按键
    if cv2.waitKey(1) & 0xFF == 27:  # ESC键
        print("\n程序已停止")
        break

# 释放资源
cap.release()
cv2.destroyAllWindows()