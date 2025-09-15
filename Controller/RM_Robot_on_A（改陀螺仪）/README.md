# 【RM2024-自定义控制器开源】厦门理工学院

### 开发环境及工具

软件环境：Windows11

硬件环境：STM32F427

依赖工具：keil5，STM32CubeMx

### 编译器及编译方式

Arm Compiler 5

C/C++编译

### 功能介绍

App/led_flow_task：控制灯效

App/Motor_cmd_task：数据发送

App/Movement_task：串口屏画面显示

App/Power_cmd_task：底座状态/运动控制

BSP/brd.c：键鼠映射相关函数(micro-usb接口连接电脑使用)

Referee：裁判系统数据相关



### 特别感谢

湖南大学跃鹿战队电控嵌入式框架开源

上海大学SRM战队自定义控制器图传链路通信开源
