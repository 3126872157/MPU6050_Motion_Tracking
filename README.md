# MPU6050 Motion Tracking
## 项目简介
使用 stm32f103c8t6 作为主控 <br>
设备有 oled，mpu6050，serial (HC-06)

 [环境配置参考](https://blog.csdn.net/qq_39828850/article/details/130627833?fromshare=blogdetail&sharetype=blogdetail&sharerId=130627833&sharerefer=PC&sharesource=qq_42704413&sharefrom=from_link)稚辉君及其 linux 版本 <br>
设备驱动参考江协科技<br>

里程计算法参考

+ https://github.com/Edubgr/MPU6050-MotionTracking
+ https://github.com/xioTechnologies/Oscillatory-Motion-Tracking-With-x-IMU

Config 文件夹里面放的一个是烧录器配置文件，给 openocd 用的；另一个是调试的配置文件 <br>
文件结构参考 ST 官方标准库的文件结构；用户驱动放在了 BSP 里面

## 蓝牙串口连接 Linux 电脑方法
+ 下载 Vofa+
+ 打开系统蓝牙设置，找到 HC-06，查看其 Mac 地址并复制
+ 使用 `sudo rfcomm bind hci0 00:12:03:28:45:12` 来绑定端口，最后替换为上面得到的地址
+ 使用 sudo 打开 Vofa，选择 rfcomm0，设置相应的波特率，打开串口就可以连接了

## 接线
### OLED
SCL PB8 \
SDA PB9

### MPU6050
SCL PB10 \
SDA PB11

### 蓝牙串口 HC-06
注意蓝牙耗电大，单独接 5V 供电，要不然会跟单片机 3V3 抢，导致陀螺仪无法工作 \
HC-06 RX PA9 (c8t6 的 TX) \
HC-06 TX PA10

# 开发日志

## 记录

+ 9.1 立项
+ 9.2 偷懒，爽完博德之门 3
+ 9.10 使用江协库，直接驱动了诸多外设
+ 9.11 推导公式，姿态解算完成，一阶互补滤波融合加速度和角速度姿态
+ 9.12 yaw 轴漂移校准，非常简单的逻辑，效果一般；加速度偏置校准，简单但是有缺陷
+ 9.13 没管诸多缺陷，直接进行积分，飘飞了
+ 9.14 偷懒，爽玩丝之歌
+ 9.23 参考开源代码

## TODO

+ [ ] 加速度偏置校准：滑动平均
+ [ ] 更细致的 yaw 轴校准
+ [ ] 重构 Attitude 的代码结构