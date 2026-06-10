# DuctCleanRob

# opencv_depth 相机深度图-卷积滤波处理

```
'depth_image_topic'                 # 订阅图像话题
'depth_image_pub_topic'             # 发布给其他节点的图像
'depth_image_pub_topic4rviz2'       # 发布给rviz2的图像
'extra_scale'                       # 深度图缩放比例（部分机型需要）
'range_min_m'                       # 相机深度图的最小距离，单位米
'range_max_m'                       # 相机深度图的最大距离，单位米
'kernel_types'                      # 卷积核类型选择:Gaussian, Box, Laplacian, Median, UNKNOWN; 如['Gaussian', 'Box'] 处理核和处理顺序需要与filtered_time、kernel_size、sigma一一对应
'kernel_sizes'                      # 卷积核大小; 如[5, 3]
'sigma'                             # 高斯核的标准差\后续其他核的标准差, 目前只有高斯核有效; 如[1.3, 0]
'filtered_time'                     # 滤波次数
'pub_img_m'                         # 发布的图像是米制还是毫米制
'show_steps_img'                    # 显示中间步骤图像

```

## RUN

```
ros2 launch opencv_depth depth_process.launch.py

```
## TODO

```
加入三次处理会出现较大的hz影响
待与原话题同步
非线性滤波中目前只有一个“中值滤波”，效果不是很明显，且中值滤波卷积核kernal_size不能大于5，否则会报错


```