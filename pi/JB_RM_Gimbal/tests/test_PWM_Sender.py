import struct
import time
import serial
# print(struct.calcsize('<fffBB'))    # 输出必须是 14
ser = serial.Serial('/dev/ttyS0',115200,timeout=0.005)
print('串口已打开')

#===========================
yaw=12.34
pitch=-5.67
dist=0.35
fire = 1
status = 1

payload = struct.pack('<fffBB', yaw, pitch, dist, fire, status)   # 14 字节
checksum = sum(payload) & 0xFF
frame = b'\xAA\x55' + payload + bytes([checksum, 0x0D])            # 18 字节

# print (' '.join(f'{b:02x}'for b in frame))
#================================
last_send = 0
while True:
    if time.time() - last_send > 0.033:
        last_send = time.time()
        ser.write(frame)

    data = line = ser.readline()
    if data:
        print(f"[STM32] {data.decode('utf-8', errors='ignore').strip()}")
