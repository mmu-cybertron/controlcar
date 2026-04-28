/*
 * controller.h
 *
 *  Created on: Aug 13, 2024
 *      Author: Manoj
 *
 *  Written for MMU Cybertron
 */

#ifndef INC_CONTROLLER_H_
#define INC_CONTROLLER_H_


//#include "MPU6050.h"
#include <stdbool.h>  // 必须加！解决 bool, true, false 报错
#include <math.h>     // 必须加！解决 atan2, sqrt, cos, sin, round 报错


extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim10;
extern TIM_HandleTypeDef htim11;

typedef
    union
    {
      struct
      {
        unsigned char joyStatus;          //byte0
        unsigned char joyLeftX;           //byte1
        unsigned char joyLeftY;           //byte2
        unsigned char joyRightX;          //byte3
        unsigned char joyRightY;          //byte4
        struct
        {
          unsigned char  dpad:4;          //byte5
          unsigned char  btnSquare:1;
          unsigned char  btnCross:1;
          unsigned char  btnCircle:1;
          unsigned char  btnTriangle:1;

          unsigned char  btnL1:1;         //byte6
          unsigned char  btnR1:1;
          unsigned char  btnL2:1;
          unsigned char  btnR2:1;
          unsigned char  btnShare:1;
          unsigned char  btnOptions:1;
          unsigned char  btnL3:1;
          unsigned char  btnR3:1;

          unsigned char  chk:3;           //byte7. First 4 bits not changing, will be used as verification code
          unsigned char  btnMode:1;       //Mode button
          unsigned char  btnTouchPad:1;
          unsigned char  :1;              //unused
          unsigned char  btnPs:1;
          unsigned char  :1;              //unused
        }btn;
      }state;
      unsigned char rawdata[8];
}Controller;

Controller gamepad;
uint8_t rx_data[8];
uint8_t rx_index = 0;
volatile uint8_t data_received_flag = 0;

float M1, M2, M3, M4 = 0.0;

int PC0 = 0;

#define pi 3.141592654
static float movement_speed=2.0;
#define rotation_speed 2.0

bool on = true;
bool x = false;

bool on1 = true;
bool x1 = false;

bool on2 = true;
bool x2 = false;

//bool on3 = true;
//bool x3 = false;

int16_t target[] = {400, 100, 700, 200};
int current_target_index = 0;
int BLDC_left_pid, BLDC_right_pid = 0;

int currentMode = 0;

//---------------MODE 0-----------------------
//int numberOfDestination = 9;
//int destinations[] = {0, 45, 90, 135, 180, 225, 270, 315, 360};	//Set your pre-define angle here
//int currentDestinationIndex = 0;
//int currentSetpoint = 0;
#define debugMode0 1	//0: DISABLE || 1: ENABLE DEBUG Mode0
//---------------MODE 0-----------------------

//-----MODE 1-----
//int setpoint = 0;
//float gyroData = 0;
//float output = 0;
#define debugMode1 0	//0: DISABLE || 1: ENABLE DEBUG Mode1
//-----MODE 1-----


//---------------STM32 Inter-Com----------------------
//	 PC0 		- send HIGH to neighbour STM32 for 100ms
//PC1	PC10
// 0     0		- MOTOR OFF
// 0     1      - MOTOR DRIBBLING
// 1     0		- MOTOR START
// 1     1		- [empty function : MOTOR OFF]
//-----------------------------------------------------


//---------------------------JOYSTICK CONTROLS------------------------------------
void process_gamepad(float dt)
{
	  //if((gamepad.state.joyStatus == 1) && (gamepad.state.btn.chk == 4))
	  //{
		  int ly = (gamepad.state.joyLeftX - 128);
		  int lx = -(gamepad.state.joyLeftY - 127);
	      int rx = (gamepad.state.joyRightX - 128)/rotation_speed;

		  double theta = atan2(lx,ly);
		  double mag = sqrt((lx*lx) + (ly*ly));

		  int rot = rx;

		  M1 = mag*2 * cos(theta + pi/4) - rot;
		  M2 = mag *2* -sin(theta + pi/4) + rot;
		  M3 = mag *2* -cos(theta + pi/4) - rot;
		  M4 = mag*2 * sin(theta + pi/4) + rot;

		  M1 = M1 * movement_speed;
		  //M1 = scurveM1(M1, dt);

		  M2 = M2 * movement_speed;
		  //M2 = scurveM2(M2, dt);

		  M3 = M3 * movement_speed;
		 // M3 = scurveM3(M3, dt);

		  M4 = M4 * movement_speed;
		 // M4 = scurveM4(M4, dt);
if(gamepad.state.btn.btnTriangle==1)
{
movement_speed+=0.01;

        if(movement_speed>=3)
			{
				movement_speed=3;
			}
}

if(gamepad.state.btn.btnCross==1)
{
movement_speed-=0.01;

	if(movement_speed<=0.5)
		{
		movement_speed=0.5;
		}
}
		  // +/- 7 is the calibration from the start
		//  M1 = limitValue(round(M1));
		//  M2 = limitValue(round(M2));
		  //M3 = limitValue(round(M3));
		 // M4 = limitValue(round(M4));
//		  printf("M1 : %.2f , M2 :  %.2f , M3 :  %.2f , M4 : %.2f \n\r", M1, M2, M3, M4);

//		  scurveM1(M1);
//		  MotorDriver(scurveM1(M1, dt), scurveM1(M2, dt), M3, M4);  // in Directives
		 // MotorDriver(M1, M2, M3, M4);  // in Directives
//		  printf("M1 target_speed : %.2f M1 current_speed : %.2f M1 current_accel : %.2f dt : %.5f\n\r", m1.target_speed, m1.current_speed, m1.current_accel, dt);
//		  printf("M2 target_speed : %.2f M2 current_speed : %.2f M2 current_accel : %.2f dt : %.5f\n\r", m2.target_speed, m2.current_speed, m2.current_accel, dt);
//		  printf("M1 : %.2f , M2 :  %.2f , M3 :  %.2f , M4 : %.2f \n\r", M1, M2, M3, M4); // @suppress("Float formatting support")


//
	//}

}

//---------------------------DEBUG GAMEPAD------------------------------------
void debug_gamepad(void)
{
  if((gamepad.state.joyStatus == 1) && (gamepad.state.btn.chk == 4))
  {
    printf("LX=%d\n\r", gamepad.state.joyLeftX);
    printf("LY=%d\n\r", gamepad.state.joyLeftY);
    printf("RX=%d\n\r", gamepad.state.joyRightX);
    printf("RY=%d\n\r", gamepad.state.joyRightY);
    printf("dpad=%d\n\r", gamepad.state.btn.dpad);

    if (gamepad.state.btn.btnSquare) printf("Square\n\r");
    if (gamepad.state.btn.btnTriangle) printf("Triangle\n\r");
    if (gamepad.state.btn.btnCross) printf("Cross\n\r");
    if (gamepad.state.btn.btnCircle) printf("Circle\n\r");
    if (gamepad.state.btn.btnL1) printf("L1\n\r");
    if (gamepad.state.btn.btnR1) printf("R1\n\r");
    if (gamepad.state.btn.btnL2) printf("L2\n\r");
    if (gamepad.state.btn.btnR2) printf("R2\n\r");
    if (gamepad.state.btn.btnShare) printf("Share\n\r");
    if (gamepad.state.btn.btnOptions) printf("Options\n\r");
    if (gamepad.state.btn.btnL3) printf("L3\n\r");
    if (gamepad.state.btn.btnR3) printf("R3\n\r");
    if (gamepad.state.btn.btnPs) printf("PS button\n\r");
    if (gamepad.state.btn.btnTouchPad) printf("TouchPad\n\r");
  }
}

#endif /* INC_CONTROLLER_H_ */
