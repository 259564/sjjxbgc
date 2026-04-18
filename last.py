import cv2
import numpy as np
import math
import serial
import time
import threading
import sys
import msvcrt  


camera_matrix = np.array([
    [496.8, 0, 305.29],
    [0, 495.02, 274.31],
    [0, 0, 1]
], dtype=np.float32)

dist_coeffs = np.array([-0.480003616602357, 0.295570656773631, 
                       -0.000532223886668543, -0.000103897937464121, 
                       -0.107320244853150], dtype=np.float32)

cube_size = 0.03  


object_points = np.array([
    [0, 0, 0],
    [cube_size, 0, 0],
    [cube_size, cube_size, 0],
    [0, cube_size, 0]
], dtype=np.float32)


lower_red1 = np.array([0, 60, 50])
upper_red1 = np.array([12, 255, 255])
lower_red2 = np.array([168, 60, 50])
upper_red2 = np.array([180, 255, 255])


P = 11     
a1 = 10             
a2 = 11    
a3 = 10    
a4 = 15    


SERIAL_PORT = 'COM9'  
BAUD_RATE = 115200    


ser = None
should_return = False
keyboard_thread = None
program_running = True

def init_serial():
    
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        print(f"串口 {SERIAL_PORT} 打开成功")
        time.sleep(2)  
        return ser
    except Exception as e:
        print(f"无法打开串口 {SERIAL_PORT}: {e}")
        print("请检查串口连接或修改 SERIAL_PORT 变量")
        return None

def send_angles_to_stm32(ser, A, B, C, D, E, F):
   
    if ser is None:
        return False
    
    try:
        
        data_str = f"A:{A:.2f},B:{B:.2f},C:{C:.2f},D:{D:.2f},E:{E:.2f},F:{F:.2f}\n"
        
        
        ser.write(data_str.encode())
        return True
    except Exception as e:
        print(f"串口发送失败: {e}")
        return False

def send_return_command(ser):
    
    if ser is None:
        return False
    
    try:
        
        return_cmd = "RETURN\n"
        ser.write(return_cmd.encode())
        print("已发送返回指令")
        return True
    except Exception as e:
        print(f"发送返回指令失败: {e}")
        return False

def calculate_joints(x_cam_m, y_cam_m):
    
    
    x_cam_cm = x_cam_m * 100
    y_cam_cm = y_cam_m * 100
    
    
    X = x_cam_cm + 3.4
    Y = 3.8 - y_cam_cm
    Z = 0 

    
    if X == 0:
        j1 = 90
    else:
        j1 = math.atan((Y + P) / X) * (180 / math.pi)

    n = 0
    m = 0
    result_j2 = 0
    result_j3 = 0
    result_j4 = 0

   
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

def keyboard_listener():
    
    global should_return, program_running
    
    while program_running:
        if msvcrt.kbhit():  
            key = msvcrt.getch().decode('utf-8', errors='ignore').lower()
            
            if key == 'y':
                should_return = True
                print("\n返回")
            elif key == 'n':
                should_return = False
                print("\n不返回")
            elif key == chr(27): 
                program_running = False
                print("\n正在退出")

def main():
   
    global ser, should_return, program_running, keyboard_thread
    
    
    ser = init_serial()
    
    
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("无法打开摄像头")
        if ser:
            ser.close()
        return

    
    keyboard_thread = threading.Thread(target=keyboard_listener, daemon=True)
    keyboard_thread.start()
    
    angles_sent = False
    object_grabbed = False  
    A = B = C = D = E = F = 0.0  

    while program_running:
        ret, frame = cap.read()
        if not ret:
            print("无法读取摄像头")
            break

        
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        
        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        mask = mask1 | mask2

        
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        cube_detected = False
        
        if contours:
            cnt = max(contours, key=cv2.contourArea)
            if cv2.contourArea(cnt) > 1000:
                
                epsilon = 0.02 * cv2.arcLength(cnt, True)
                approx = cv2.approxPolyDP(cnt, epsilon, True)

                if len(approx) == 4:
                    image_points = approx.reshape(4, 2).astype(np.float32)

                    
                    success, rvec, tvec = cv2.solvePnP(
                        object_points,
                        image_points,
                        camera_matrix,
                        dist_coeffs,
                        flags=cv2.SOLVEPNP_ITERATIVE
                    )

                    if success:
                        cube_detected = True
                        x_cam_m, y_cam_m, z_cam_m = tvec.flatten()
                        
                        
                        j1, j2, j3, j4 = calculate_joints(x_cam_m, y_cam_m)
                        
                        
                        A = j1
                        B = 180 - j2
                        C = 180 - j3
                        D = 90 + j4
                        E = 90
                        F = 68
                        
                        
                        xyz_text = f"X:{x_cam_m*100:.1f}cm Y:{y_cam_m*100:.1f}cm Z:{z_cam_m*100:.1f}cm"
                        cv2.putText(frame, xyz_text, (20, 40),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                        
                        
                        cv2.drawContours(frame, [approx], -1, (0, 255, 0), 2)
                        
                        
                        if not angles_sent:
                            
                            if ser is not None:
                                send_angles_to_stm32(ser, A, B, C, D, E, F)
                                object_grabbed = True
                                
                               
                                print("\n是否让机械臂返回初始位置?")
                                print("按 'y' 发送返回指令，按 'n' 不发送")
                            else:
                                print("串口未连接")
                            
                            angles_sent = True
        else:
            
            if angles_sent:
                angles_sent = False
                object_grabbed = False

        
        if object_grabbed and should_return:
            if ser is not None:
                send_return_command(ser)
            
            
            should_return = False
            object_grabbed = False
            angles_sent = False
            print("返回指令已发送")

        
        cv2.imshow("Red Cube Detection - XYZ Coordinates", frame)

       
        key = cv2.waitKey(1) & 0xFF
        if key == 27:  
            print("\n正在退出")
            program_running = False
            break

    
    program_running = False
    cap.release()
    cv2.destroyAllWindows()
    if ser:
        ser.close()

if __name__ == "__main__":
    main()