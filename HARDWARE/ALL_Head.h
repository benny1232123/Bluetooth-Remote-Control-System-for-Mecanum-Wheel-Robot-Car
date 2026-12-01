#ifndef __ALL_HEAD_H
#define __ALL_HEAD_H	 
#include "sys.h"

#include "stm32f10x_tim.h"
#include "stm32f10x_usart.h"
#include "stm32f10x.h"                  // Device header
#include "stm32f10x_gpio.h"

#include "math.h"
#include "stdio.h"
#include "stdint.h"
#include "stdbool.h"
#include "stdlib.h"
#include "string.h"

#include "delay.h"
#include "led.h"
#include "lcd.h"
#include "gui.h"

#include "Encoder.h"
#include "usart.h"
#include "Motor_control.h"
#include "Servo_control.h"
#include "Timer.h"
#include "PID.h"
#include "Emm_V5.h"
#include "Button.h"
#include "fifo.h"

/* HAL-free logic layer, unit tested on the host (see tests/host). */
#include "../logic/mecanum.h"
#include "../logic/bt_cmd.h"
#include "../logic/servo_slew.h"
#include "../logic/link_monitor.h"
#include "../logic/wit_frame.h"
#include "../logic/qr_frame.h"
#include "../logic/pid.h"
#include "../logic/odometry.h"





#endif
