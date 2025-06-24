#ifndef JC_BLDC_DRV_REG_H
#define JC_BLDC_DRV_REG_H

// 硬件版本寄存器地址，只读
#define REG_HARDWARE_VERSION 0x0002
// 固件版本寄存器地址，只读
#define REG_FIRMWARE_VERSION 0x0003
// 电源电压寄存器地址，只读，数值范围 0 - 100V，倍数 x10
#define REG_POWER_VOLTAGE 0x0004
// 母线电流寄存器地址，只读，数值范围正负 20A，倍数 x100
#define REG_BUS_CURRENT 0x0005
// 实时速度 H 寄存器地址
#define REG_REAL_TIME_SPEED_H 0x0006
// 实时速度 L 寄存器地址，只读，数值范围正负 10000rpm
#define REG_REAL_TIME_SPEED_L 0x0007
// 实时位置 H 寄存器地址，只读，数值范围 -11796120° - 11796480°，倍数 x100
#define REG_REAL_TIME_POSITION_H 0x0008
// 实时位置 L 寄存器地址，只读，数值范围 -11796120° - 11796480°，倍数 x100
#define REG_REAL_TIME_POSITION_L 0x0009
// 驱动器温度寄存器地址，只读，数值范围 0 - 150°C，倍数 x10
#define REG_DRIVER_TEMPERATURE 0x000A
// 电机温度寄存器地址，只读，数值范围 0 - 150°C，倍数 x10
#define REG_MOTOR_TEMPERATURE 0x000B
// 错误信息 H 寄存器地址，只读，32bit
#define REG_ERROR_INFO_H 0x000C
// 错误信息 L 寄存器地址，只读
#define REG_ERROR_INFO_L 0x000D
// 设定力矩寄存器地址，读写，数值范围正负 100Nm，倍数 x100
#define REG_SET_TORQUE 0x0020
// 设定速度 H 寄存器地址
#define REG_SET_SPEED_H 0x0021
// 设定速度 L 寄存器地址，读写，数值范围正负 10000rpm，倍数 x100
#define REG_SET_SPEED_L 0x0022
// 设定绝对位置 H 寄存器地址，数值范围 -11796120° - 11796480°，倍数 x100
#define REG_SET_ABSOLUTE_POSITION_H 0x0023
// 设定绝对位置 L 寄存器地址，读写，数值范围 -11796120° - 11796480°，倍数 x100
#define REG_SET_ABSOLUTE_POSITION_L 0x0024
// 设定相对位置 H 寄存器地址，读写，数值范围 -11796120° - 11796480°，倍数 x100
#define REG_SET_RELATIVE_POSITION_H 0x0025
// 设定相对位置 L 寄存器地址，读写，数值范围 -11796120° - 11796480°，倍数 x100
#define REG_SET_RELATIVE_POSITION_L 0x0026
// 设备地址寄存器地址，读写，数值范围 1 - 128
#define REG_DEVICE_ADDRESS 0x0040
// 串口波特率寄存器地址，读写，数值范围 0 - 6
#define REG_SERIAL_BAUD_RATE 0x0041
// CAN 波特率寄存器地址，读写，数值范围 0 - 83
#define REG_CAN_BAUD_RATE 0x0042
// 电机类型寄存器地址，读写，数值范围 0 - 14
#define REG_MOTOR_TYPE 0x0050
// 极对数寄存器地址，读写，数值范围 1 - 100
#define REG_POLE_PAIRS 0x0051
// 校准电流寄存器地址，读写，数值范围 1 - 20，倍数 x100
#define REG_CALIBRATION_CURRENT 0x0052
// 校准最大电压寄存器地址，读写，数值范围 1 - 20，倍数 x100
#define REG_CALIBRATION_MAX_VOLTAGE 0x0053
// 编码器类型寄存器地址，读写，数值范围 0 - 55
#define REG_ENCODER_TYPE 0x0054
// 编码器带宽寄存器地址，读写，数值范围 50 - 10000
#define REG_ENCODER_BANDWIDTH 0x0055
// 编码器 CPR_H 寄存器地址，读写，数值范围 6 - 2000000000
#define REG_ENCODER_CPR_H 0x0056
// 编码器 CPR_L 寄存器地址
#define REG_ENCODER_CPR_L 0x0057
// 电机方向寄存器地址，读写，0 = 正常，1 = 取反
#define REG_MOTOR_DIRECTION 0x0058
// 力矩常数寄存器地址，读写，数值范围 0 - 60，倍数 x1000
#define REG_TORQUE_CONSTANT 0x0059
// SPI 波特率寄存器地址，读写，0 = 低，1 = 中，2 = 高
#define REG_SPI_BAUD_RATE 0x005A
// 控制模式寄存器地址，读写，数值范围 0 - 46
#define REG_CONTROL_MODE 0x0060
// 最大电流寄存器地址，读写，数值范围 0.1 - 20A，倍数 x100
#define REG_MAX_CURRENT 0x0061
// 最大速度寄存器地址，读写，数值范围 1 - 10000
#define REG_MAX_SPEED 0x0062
// 力矩爬升率寄存器地址，读写，数值范围 0.01 - 100，倍数 x100
#define REG_TORQUE_RAMP_RATE 0x0063
// 速度爬升率寄存器地址，读写，数值范围 1 - 10000
#define REG_SPEED_RAMP_RATE 0x0064
// 速度 Kp 寄存器地址，读写，数值范围 0 - 60，倍数 x1000
#define REG_SPEED_KP 0x0065
// 速度 Ki 寄存器地址，读写，数值范围 0 - 60，倍数 x1000
#define REG_SPEED_KI 0x0066
// 位置 Kp 寄存器地址，读写，数值范围 1 - 500，倍数 x10
#define REG_POSITION_KP 0x0067
// 梯形轨迹速度限制寄存器地址，读写，数值范围 1 - 10000
#define REG_TRAPEZOIDAL_TRAJECTORY_SPEED_LIMIT 0x0068
// 梯形轨迹加速斜率寄存器地址，读写，数值范围 1 - 10000
#define REG_TRAPEZOIDAL_TRAJECTORY_ACCELERATION_SLOPE 0x0069
// 梯形轨迹减速斜率寄存器地址，读写，数值范围 1 - 10000
#define REG_TRAPEZOIDAL_TRAJECTORY_DECELERATION_SLOPE 0x006A
// 滤波带宽寄存器地址，读写，数值范围 0.1 - 1000，倍数 x10
#define REG_FILTER_BANDWIDTH 0x006B
// 驱动器保护温度寄存器地址，读写，数值范围 50 - 150℃
#define REG_DRIVER_PROTECT_TEMPERATURE 0x0080
// 驱动器温保使能寄存器地址，读写，数值范围 0.1.2
#define REG_DRIVER_TEMP_PROTECTION_ENABLE 0x0081
// 电机温保使能寄存器地址，读写，数值范围 0.1.2
#define REG_MOTOR_TEMP_PROTECTION_ENABLE 0x0082
// 电机保护温度寄存器地址，读写，数值范围 50 - 150℃
#define REG_MOTOR_PROTECT_TEMPERATURE 0x0083
// 低压保护寄存器地址，读写，数值范围 7 - 24V，倍数 x10
#define REG_LOW_VOLTAGE_PROTECTION 0x0084
// 低压保护使能寄存器地址，读写，数值范围 0.1 - 100
#define REG_LOW_VOLTAGE_PROTECTION_ENABLE 0x0086
// 过压保护使能寄存器地址，读写，数值范围 0.1 - 100
#define REG_OVER_VOLTAGE_PROTECTION_ENABLE 0x0088
// 过流保护寄存器地址，读写，数值范围 0.1 - 100A，倍数 x100
#define REG_OVER_CURRENT_PROTECTION 0x0087
// 过压保护寄存器地址，读写，数值范围 12 - 60V，倍数 x10
#define REG_OVER_VOLTAGE_PROTECTION 0x0085
// 过流保护使能寄存器地址，读写，数值范围 0.1 - 100
#define REG_OVER_CURRENT_PROTECTION_ENABLE 0x0089
// 空闲状态寄存器地址，只写，0 = 无效，1 = 执行
#define REG_IDLE_STATE 0x00A0
// 零点校准寄存器地址，只写，0 = 无效，1 = 执行
#define REG_ZERO_CALIBRATION 0x00A1
// 进入闭环寄存器地址，只写，0 = 无效，1 = 执行
#define REG_ENTER_CLOSED_LOOP 0x00A2
// 擦除寄存器地址，只写，0 = 无效，1 = 执行
#define REG_ERASE 0x00A3
// 保存寄存器地址，只写，0 = 无效，1 = 执行
#define REG_SAVE 0x00A4
// 重启寄存器地址，只写，0 = 无效，1 = 执行
#define REG_RESTART 0x00A5
// 上电是否不再校准寄存器地址，读写，0 = 不校准，1 = 校准
#define REG_POWER_UP_NO_CALIBRATION 0x00C0
// 上电是否进入闭环寄存器地址，读写，0 = 不闭环，1 = 闭环
#define REG_POWER_UP_ENTER_CLOSED_LOOP 0x00C1
// 校准结果寄存器地址，只读，数值范围 0.1.2.3
#define REG_CALIBRATION_RESULT 0x00C2

#endif
