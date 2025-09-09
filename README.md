# MPU6050 Motion Tracking
使用 stm32f103c8t6作为主控 \
设备有 oled，mpu6050，serial (HC-06)

 [环境配置参考](https://blog.csdn.net/qq_39828850/article/details/130627833?fromshare=blogdetail&sharetype=blogdetail&sharerId=130627833&sharerefer=PC&sharesource=qq_42704413&sharefrom=from_link) \
设备驱动参考江协科技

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
