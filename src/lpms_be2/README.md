# lpms_be2前置准备
```
编译安装lpmsig1opensourcelib库
git clone https://bitbucket.org/lpresearch/lpmsig1opensourcelib.git
cd lpmsig1opensourcelib
mkdir build
cd build
cmake ..
make
# 将源码目录下的项目打包成一个标准的安装包
make package
# 安装生成的deb包至全局系统目录下
sudo dpkg -i libLpmsIG1_OpenSource-0.3.3-Linux.deb
```