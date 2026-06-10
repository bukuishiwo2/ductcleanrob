import time
import os
import can
import threading

run = 1
start = 0
receive_flag = 0
receive_OK = 0;
def can_stop():
password = '123'
command = 'sudo ip link set can0 down'
str = os.system('echo %s | sudo -S %s' % (password,command))
print(str)
def can_start():
password = '123'
command = 'sudo ip link set can0 up type can bitrate 1000000'
str = os.system('echo %s | sudo -S %s' % (password,command))
print(str)

def send_cmd(slave_id ,type , angle , velocity , current):
tx_data = [0 for i in range(8)]
with can.interface.Bus() as bus:
bus = can.interface.Bus(bustype='socketcan', channel='can0', bitrate=1000000)
if type == 3: #run cmd
s_p_int = angle;
s_v_int = velocity;
s_Kp_int = 1000;
s_Kd_int = 400;
s_c_int = current;
tx_data[0] = s_p_int>>8
tx_data[1] = s_p_int&0xFF
tx_data[2] = s_v_int>>4
tx_data[3] = ((s_v_int&0xF)<<4) + (s_Kp_int >>8)
tx_data[4] = s_Kp_int &0xFF
tx_data[5] = s_Kd_int>>4
tx_data[6] = ((s_Kd_int &0xF)<<4) + (s_c_int >>8)
tx_data[7] = s_c_int&0xFF
elif type == 0: #stop motor
tx_data[0] = 0xff
tx_data[1] = 0xff
tx_data[2] = 0xff
tx_data[3] = 0xff
tx_data[4] = 0xff
tx_data[5] = 0xff
tx_data[6] = 0xff
tx_data[7] = 0xfd
elif type == 1: #start motor
tx_data[0] = 0xff
tx_data[1] = 0xff
tx_data[2] = 0xff
tx_data[3] = 0xff
tx_data[4] = 0xff
tx_data[5] = 0xff
tx_data[6] = 0xff
tx_data[7] = 0xfc
#print("Message Send" , slave_id);
msg = can.Message(
arbitration_id=slave_id, data=tx_data, is_extended_id=False
)
try:
bus.send(msg)
# print(f"Message sent on {bus.channel_info}")
except can.CanError:
print("Message NOT sent")
def send_thread(test):
global start
while test >= 1:
for id in range(6):
if start == 0:
send_cmd(id+1 , 0, angle_array[0], velocity_array[0] , current_array[0])
else:
send_cmd(id+1 , 3, angle_array[0], velocity_array[0] , current_array[0]);
time.sleep(1);

motor_valid = [i for i in range(6)];
motor_status = [[[]for i in range(6)]for i in range(6)]
motor_pos_raw = [i for i in range(6)];
motor_angle = [i for i in range(6)];
motor_velocity = [i for i in range(6)];
motor_current = [i for i in range(6)];
def recv_thread(test):
filters = [
{"can_id": 0x64, "can_mask": 0x7FF, "extended": False},
]
bus = can.interface.Bus(channel="can0", bustype="socketcan", can_filters=filters)
msg = bus.recv(1000); ''' 接收信息 '''
# try:
global receive_flag
global motor_angle
global receive_OK
for i in range(6):
for j in range(6):
motor_status[i][j] = 0;
temp_slave_addr = 0;
kine.Init();
while test >= 1:
if (msg.data[0]>=1)and(msg.data[0] <=6):
temp_slave_addr = msg.data[0] - 1
for i in range(6):
motor_status[temp_slave_addr][i] = msg.data[i];

pos_temp = ((motor_status[temp_slave_addr][1])<<8) + motor_status[temp_slave_addr][2];
motor_pos_raw[temp_slave_addr] = pos_temp - 32768;
motor_angle[temp_slave_addr] = (motor_pos_raw[temp_slave_addr]*360.0*1.02)/32768.0;

velocity_temp = (((motor_status[temp_slave_addr][3]))<<4) + ((motor_status[temp_slave_addr][4]&0xF0)>>4);
motor_velocity[temp_slave_addr] = velocity_temp - 2048;

current_temp = (((motor_status[temp_slave_addr][4])&0x0F)<<8) + motor_status[temp_slave_addr][5];
motor_current[temp_slave_addr] = current_temp - 2048;

temp_slave_addr = temp_slave_addr + 1;
if temp_slave_addr > 5 :
temp_slave_addr = 0
receive_OK = 1;
time.sleep(1);

test = 100;
can_stop()
can_start();
print("start")
angle_array = [0x8000,0x8000,0x8000,0x8000,0x8000,0x8000]; #6D angle
velocity_array = [0x900,0x900,0x900,0x900,0x900,0x900];
current_array = [0x900,0x900,0x900,0x900,0x900,0x900];
receivethread = threading.Thread(target = recv_thread,args = (1 ,))
receivethread.start();
sendthread = threading.Thread(target = send_thread,args = (1,))
sendthread.start();
while 1:
choice = input("func:");
if choice == 'A':
start = 1;
print("motor start")
else:
start = 0;
print("motor stop")