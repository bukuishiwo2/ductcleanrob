#!/bin/bash
#提示用户输入波特率
# read -p "请输入要设置的 CAN0 口波特率 (例如: 500000/1000000): " bitrate




# #检查输入是否为有效的整数
# if ! [[ "$bitrate" =~ ^[0-9]+$ ]]; then
#     echo "输入无效，请输入一个有效的整数作为波特率。"
#     exit 1
# fi

# 电池can总线设为can0
#停止 can0口工作
ip link set down can0
#设置 can0口的波特率
ip link set can0 type can bitrate 500000
# sudo ifconfig can0 txqueuelen 409600
sudo ifconfig can0 txqueuelen 1000
#使能启动 can0口
ip link set up can0
#查看 can0口的配置信息
ip -details link show can0
#以下是单独发送 CAN指令 关节电机
# cansend can0 1200fd7f#0570000007018665 #START CAN_ID:127
# cansend can0 1200fd7f#0570000007007fff  #STOP  CAN_ID:127
# cansend can0 1200fd7e#0570000007018665  #START CAN_ID:126
# cansend can0 1200fd7e#0570000007007fff  #STOP  CAN_ID:126
# 轮毂电机 wheel motor CAN_ID:1
# cansend can0 105#0200000000000000 # 设置模式速度环
# cansend can0 032#000a000000000000 # 发送速度为10 START
# cansend can0 032#0000000000000000 # 发送速度为0 STOP
# cansend can0 108#0200000000000000 # 设置CAN_ID

# 轮毂电机 M0601C
# 01 64 00 1E 00 00 00 00 00 18    # start
# 01 64 00 00 00 00 00 00 00 50    # stop
# c8 64 00 00 00 00 00 00 00 de
# aa 55 53 02 00 00 00 00 00 00 

# 电池信息查询
# cansend can0 100#0000000000000000     #会同时返回电池总电压、电流和余量





# 机械臂电机总线设为can1
#停止 can1口工作
ip link set can1 down
# 设置can1口的波特率
ip link set can1 type can bitrate 1000000
# 默认是10，但会由于溢出，则改为100，测试无异
ip link set can1 txqueuelen 2000
#使能启动 can0口
ip link set can1 up 
#查看 can0口的配置信息
ip -details link show can1

# 电机失能
# cansend can1 003#fffffffffffffffd
# cansend can1 002#fffffffffffffffd
# cansend can1 001#A000822064014A00
# cansend can1 001#FFFFFFFFFFFFFFFC
# cansend can1 001#FFFFFFFFFFFFFFFD

#  can0  001   [8]  A0 00 82 20 64 01 4A 00
#  can0  001   [8]  FF FF FF FF FF FF FF FC

# cansend can1 00000001#020000000000000000
# cansend can1 00000001#000000000000000000
# cansend can1 001#fffffffffffffffd