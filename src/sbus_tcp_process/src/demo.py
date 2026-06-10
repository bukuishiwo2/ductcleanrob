import serial
import time

SBUS_FRAME_LEN = 25

def print_hex(data: bytes):
    print(" ".join(f"{b:02X}" for b in data))

def read_sbus_frames(port='/dev/ttyUSB0', baudrate=115200):
    try:
        ser = serial.Serial(port, baudrate=baudrate, timeout=0.1)
        print(f"打开串口 {port} 成功，波特率 {baudrate}")
    except serial.SerialException as e:
        print(f"无法打开串口：{e}")
        return

    try:
        while True:
            # 尝试读取一帧数据
            if ser.in_waiting >= SBUS_FRAME_LEN:
                frame = ser.read(SBUS_FRAME_LEN)
                if len(frame) == SBUS_FRAME_LEN:
                    print_hex(frame)
                else:
                    print(f"读取长度异常: {len(frame)}")
            else:
                time.sleep(0.005)
    except KeyboardInterrupt:
        print("\n中断，退出...")
    finally:
        ser.close()

if __name__ == "__main__":
    read_sbus_frames()
