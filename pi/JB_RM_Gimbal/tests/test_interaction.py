import serial
import time
ser = serial.Serial('/dev/ttyS0',115200,timeout=1)
print('串口已打开')

for c in b'ABC':
    ser.write(bytes([c]))
    ser.flush()              # ★ 确保数据真的发出去了
    time.sleep(0.1)
    resp = ser.read(1).decode()
    print(f"发{chr(c)} -> 收{resp}")

# c = 'ABC'
# ser.write(c.encode())
# ser.flush()
# resp = ser.read(3)
# print(f"发{c} -> 收{resp.decode()}")

ser.close()