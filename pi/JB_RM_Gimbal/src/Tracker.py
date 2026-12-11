import cv2
import numpy as np
import struct
import time
import serial

SHOW = False                 # SSH 下 False；有屏幕时 True
ser = None                   # 在 main 里初始化
#================================
threshold = 100
exposure = 50
max_angle_error = 45
min_length_ratio = 0.7 #两装甲板的长度比
min_lightbar_ratio = 1  #单个装甲板的H/W
max_lightbar_ratio = 10  #H/W
min_area = 0
min_lightbar_length = 15
K = np.array([[360.72,   0,   298.94],
              [  0,   360.78, 189.71],
              [  0,      0,     1   ]])
dist = np.array([-0.0103, 0.0342, 0.0005, -0.0009, -0.0431])
#================================

def find_lights (binary): #找灯条，返回列表 加了漏斗
    lights = []
    contours,_ = cv2.findContours(binary,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    n0  = len(contours)
    n1 = 0
    n2 = 0
    n3 = 0
    for c in contours:
        if cv2.contourArea(c) < min_area:
            continue
        n1 += 1
        #找点
        rect = cv2.minAreaRect(c) # 旋转矩形 → ((cx,cy),(w,h),angle)
        box = cv2.boxPoints(rect) # 四个角点
        box = np.float32(cv2.boxPoints(rect))         # 先转 float（排序用）
        
        #计算
        box = np.array(sorted(box,key=lambda p:p[1]))
        if box[0][0] > box[1][0]:
            box[[0, 1]] = box[[1, 0]]
        if box[2][0] < box[3][0]:
            box[[2, 3]] = box[[3, 2]]
        box = np.intp(box)
        top = (box[0] +box[1])/2
        bottom = (box[2] + box[3])/2
        cx = (top[0] + bottom[0]) /2
        cy = (top[1] + bottom[1]) /2
        height = np.linalg.norm (top-bottom)
        width  = np.linalg.norm (box[0] - box[1])
        # 倾角（0 = 完全竖直），dx/dy
        tilt = np.degrees(np.arctan2(abs(top[0]-bottom[0]), abs(top[1]-bottom[1])))
        ratio = height/ width

        #筛选
        if ratio < min_lightbar_ratio or ratio > max_lightbar_ratio:
            continue
        n2 += 1
        if tilt > max_angle_error:
            continue
        n3 += 1
        if height< min_lightbar_length:
            continue
        lights.append({
            "cx":float(cx),"cy":float(cy),
            "L":float (height),"W":float (width),
            "ratio":float(ratio),"tilt":float(tilt),
            "box":np.intp(box),
            "top":top,"bottom":bottom,# 上下中点（float (x,y)
        })
    if debug:
        print(f"漏斗: 轮廓{n0} → area{n1} → ratio{n2} → tilt{n3}")

        
    return lights

def match_lights(lights):
    armors=[]
    #遍历配对
    for i in range (len(lights)):
        for j in range (i+1,len(lights)):
            L1 ,L2 = lights[i],lights[j]
            
            r = min(L1["L"],L2["L"])/max(L1["L"],L2["L"]) #两长度比
            if r < min_length_ratio:
                continue

            #中心距离/平均长度
            dist = abs(L1["cx"] - L2["cx"])
            avg_L = (L1["L"] + L2["L"])/2
            dist_ratio = dist/avg_L
            #判断大小装甲板
            if 0.8 <= dist_ratio <= 2.0:
                armor_type = "small"
            elif 2.0 < dist_ratio <= 5.0:
                armor_type = "large"
            else:
                continue

            #判断y的差值
            if abs(L1["cy"] - L2["cy"])> avg_L*0.3:
                continue
            
            #配成装甲板了
            cx = (L1["cx"] + L2["cx"]) / 2
            cy = (L1["cy"] + L2["cy"]) / 2
            armors.append({
                "cx":float(cx),
                "cy":float(cy),
                "w":float(dist),
                "h":float(avg_L),
                "box":np.array([L1["top"],L2["top"],L2["bottom"],L1["bottom"]],np.int32),
                "area":float(dist*avg_L),
                "ratio": dist_ratio,
                "type": armor_type,
                "left":lights[i],
                "right":lights[j],
            })
    return dedup_armors(armors)

def dedup_armors(armors):
    """按面积从大到小，两个灯条都没用过才保留"""
    result = []
    used = set()
    for a in sorted (armors,key=lambda x:x["w"]*x["h"],reverse=True):
        #用id（）判断是不是同一个灯条对象
        li,ri = id(a['left']),id(a['right'])
        if li in used or ri in used:
            continue
        used.add(li)
        used.add(ri)
        result.append (a)
    return result

def solve_armor_pose(armors,K,dist):
    poses = []
    for armor in armors:
        if armor["type"] == "large":
            W,H = 135.0,55.0
        elif armor["type"] == "small":
            W,H = 55.0,55.0
        obj_pts = np.array([
            [-W/2,H/2,0.0],
            [W/2,H/2,0.0],
            [W/2,-H/2,0.0],
            [-W/2,-H/2,0.0],
        ],dtype = np.float32)
        img_pts = np.array([
            armor["left"]["box"][0],
            armor["right"]["box"][1],
            armor["right"]["box"][2],
            armor["left"]["box"][3],
        ],dtype=np.float32)
        
        #解算
        _, rvec, tvec = cv2.solvePnP(
            obj_pts, img_pts, K, dist,
            flags=cv2.SOLVEPNP_IPPE)      # ★ 平面目标专用

        #换算
        distance_mm = np.linalg.norm (tvec)
        # tvec 是 (3,1)，取标量
        tx, ty, tz = float(tvec[0][0]), float(tvec[1][0]), float(tvec[2][0])
        yaw_deg   = np.degrees(np.arctan2(tx, tz))                  # 水平角
        pitch_deg = np.degrees(np.arctan2(ty, np.hypot(tx, tz)))    # 垂直角

        #输出
        poses.append({
            "distance_mm":float(distance_mm),
            "yaw_deg": float(yaw_deg),
            "pitch_deg": float(pitch_deg),
            "rvec":rvec, # (3,1)旋转向量
            "tvec":tvec, # (3,1)平移向量（mm）
            "armor":armor,
        })
    return poses

#===================================================

cap = cv2.VideoCapture(0,cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FRAME_WIDTH,640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT,360)
cap.set(cv2.CAP_PROP_AUTO_EXPOSURE,1)
cap.set(cv2.CAP_PROP_EXPOSURE,exposure)
if not cap.isOpened() :
    raise SystemExit("打不开摄像头")
ok,_probe =cap.read()
if not ok: 
    raise SystemExit("读不到帧")
H,W=_probe.shape[:2]
print(f"摄像头启动成功,分辨率{W}x{H}")
ser = serial.Serial('/dev/ttyS0',115200,timeout=0.005)

p = True          # ★ SSH 下默认开启打印
pnp = True        # ★ SSH 下默认开启发送
debug = False
stable = 0
STABLE_N = 3

# ═══ 真实帧率统计（2026-12-11 加）═══
_fps_t0 = time.perf_counter()
_fps_cnt = 0

while True:
    _fps_cnt += 1
    #初始化
    ok,frame = cap.read()
    if not ok:
        break

    #获取指定图格式并降噪得轮廓
    gray = cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
    _, binary = cv2.threshold(gray, threshold, 255, cv2.THRESH_BINARY)
    # 形态学去噪
    k = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, k)
    binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, k)

    #找灯条,配对灯条,PnP解算
    lights = find_lights(binary)
    armors = match_lights(lights)
    poses = solve_armor_pose(armors,K,dist)
    if armors:
        stable = min(stable + 1, STABLE_N)
    else:
        stable = max(stable - 1, 0)      # ★ 衰减慢，防抖
    is_stable = (stable >= STABLE_N)

    #展示
    #画图
    # cv2.rectangle(frame,(box[0]),(box[3]),(0,0,0),2)
    for light in lights:
        cv2.drawContours(frame,[light["box"]],-1,(0,255,0),2)
    for armor in armors:
        cv2.drawContours(frame,[armor["box"]],-1,(255,255,255),2)
    # cv2.line(frame, tuple(np.intp(top)), tuple(np.intp(bottom)), (255,255,255), 2)
    #打印lights列表
    # if p and len(lights)!= 0 :
    #     print(f"灯条数={len(lights)}  " +
    #   " | ".join(f"({l['cx']:.0f},{l['cy']:.0f}) L={l['L']:.0f} ratio={l['ratio']:.2f}" 
    #              for l in lights))
    # 打印数量
    # if p and len(lights) != 0:
    #     print(f"lights_num={len(lights)} armors_num={len(armors)} " +
    #         "|".join(f"armor_height={armor['h']}"
    #                   for armor in armors))
    ob = b''
    if pnp and len(poses) != 0:
        _p = poses[0]                       # 只取第一个目标
        _yaw   = float(_p['yaw_deg'])
        _pitch = float(_p['pitch_deg'])
        _dist  = float(_p['distance_mm']) / 1000.0    # mm -> m
        _fire, _status = 0, 1
    else:
        _yaw = _pitch = _dist = 0.0
        _fire, _status = 0, 0                      # ★ 无目标也要发
    _payload = struct.pack('<fffBB', _yaw, _pitch, _dist, _fire, _status)

    # ═══ 真实帧率统计：每 30 帧打印一次 ═══
    if _fps_cnt % 30 == 0:
        _elapsed = time.perf_counter() - _fps_t0
        _real_fps = 30.0 / _elapsed if _elapsed > 0 else 0
        print(f"[FPS] 真实帧率 {_real_fps:.1f} fps  每帧 {_elapsed/30*1000:.1f} ms")
        _fps_t0 = time.perf_counter()
    _ck = sum(_payload) & 0xFF
    ob = b'\xAA\x55' + _payload + bytes([_ck, 0x0D])

    # cv2.imshow("binary",binary)
    # # cv2.imshow("gray",gray)
    # cv2.imshow("frame",frame)

    # 和下位机的通讯
    ser.write(ob)

    key = (cv2.waitKey(1) & 0xFF) if SHOW else 0xFF
    if key==ord('q'):
        break
    elif key == ord ('z'):
        if p == True :
            p = False
        else :
            p =True
    elif key == ord ('p'):
        if pnp ==False:
            pnp = True
        else :
            pnp = False
    elif key == ord ('d'):
        if debug ==False:
            debug = True
        else:
            debug = False

cap.release()
cv2.destroyAllWindows()
