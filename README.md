# MPU6050 Motion Tracking
## 简介
使用 stm32f103c8t6作为主控 \
设备有 oled，mpu6050，serial (HC-06)

 [环境配置参考](https://blog.csdn.net/qq_39828850/article/details/130627833?fromshare=blogdetail&sharetype=blogdetail&sharerId=130627833&sharerefer=PC&sharesource=qq_42704413&sharefrom=from_link) \
设备驱动参考江协科技
<br>
<br>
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

## TODO
+ [ ] 加速度偏置校准：滑动平均
+ [ ] 更细致的 yaw 轴校准
+ [ ] 重构 Attitude 的代码结构