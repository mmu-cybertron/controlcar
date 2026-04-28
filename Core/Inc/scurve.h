/*
 * Directives.h
 *
 *  Created on: Sep 7, 2024
 *      Author: User
 */

#ifndef INC_DIRECTIVES_H_
#define INC_DIRECTIVES_H_

#include "control.h"


extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim10;
extern TIM_HandleTypeDef htim11;



#define MAX_SPEED 1023

bool btnL1Check = false;
bool btnR1Check = false;
bool btnPsCheck = false;
bool btnCircleCheck = false;
bool btnCrossCheck = false;
bool btnSquareCheck = false;
bool btnTriangleCheck = false;
bool btnOptionsCheck = false;
bool btnShareCheck = false;
bool btndpadCheck = false;
bool btnTouchPadCheck = false;



float limitValue(float value);

//============TEST CODE==================

float mn = 0; /*  starting time in seconds */
float mx = 5; /*  ending time in seconds */
float a1 = 8;
float a2 = 8; /* accel and decel slope  */
float c1 = 0.8;
float c2 = 4.2; /* half point of slope  */
float out1;
float out2;
float y; /* output */
float temp;             /* delta t per loop */
float f[1000];         /* this is static allocation */
int n = 1000;            /*  number of points to plot */
int i;

float calculateSCurve(float currentTime)
{
	out1 = 1 / (1 + exp(-a1 * (currentTime - c1))); // Acceleration curve
	out2 = 1 / (1 + exp(-a2 * (currentTime - c2))); // Deceleration curve
    return (fabs(out1 - out2) * MAX_SPEED);                       // Scale for PWM range
}

float current_speed = 0.0;
float target_speed = 0.0;
float max_speed = 1023.0;         // Max joystick value
float max_acceleration = 2500;  // Units per second^2, think this as "how quickly can I speed up or slow down?"

//controls how sharply you enter and exit acceleration
float max_jerk = 50000;          // Units per second^3, think this as "how quickly can I change my acceleration?"

typedef struct
{
	float current_speed;
	float target_speed;
	float current_accel;

}scurve;
scurve m1, m2, m3, m4;  // capital "M" for value declaration
scurve m1 = {0.0f, 0.0f, 0.0f};
scurve m2 = {0.0f, 0.0f, 0.0f};
scurve m3 = {0.0f, 0.0f, 0.0f};
scurve m4 = {0.0f, 0.0f, 0.0f};

float scurveM1(float M1_raw, float dt){
	//s curve starts here
	    m1.target_speed = M1_raw;

	    if (m1.target_speed == 0)
	    {
	        // Clamp speed and acceleration to zero when target is zero
	        m1.current_speed = 0;
	        m1.current_accel = 0;
	    }

	    else
	    {
		    float speed_error = m1.target_speed - m1.current_speed;
		    float desired_accel = (speed_error > 0) ? max_acceleration : -max_acceleration;

		    //Jerk limit
		//    if (current_accel_M1 < desired_accel) current_accel_M1 += max_jerk * dt;
		//    else if (current_accel_M1 > desired_accel) current_accel_M1 -= max_jerk * dt;
		    float accel_change = max_jerk * dt;
		    if (desired_accel > m1.current_accel) m1.current_accel = fmin(m1.current_accel + accel_change, desired_accel);
		    else m1.current_accel = fmax(m1.current_accel - accel_change, desired_accel);

		    //Clamp accel
		    if (m1.current_accel > max_acceleration) m1.current_accel = max_acceleration;
		    if (m1.current_accel < -max_acceleration) m1.current_accel = -max_acceleration;

		    // Update current speed
		    m1.current_speed += m1.current_accel * dt;

		    //Clamp to target
		    if ((m1.target_speed - m1.current_speed) * speed_error <= 0)
		    {
		        m1.current_speed = m1.target_speed;  // Don't reset to zero, just set to the target speed
		        m1.current_accel = 0;  // No more acceleration needed
		    }


	    }


	    return round(m1.current_speed);
}

float scurveM2(float M2_raw, float dt){
	//s curve starts here
	    m2.target_speed = M2_raw;

	    if (m2.target_speed == 0)
	    {
	        // Clamp speed and acceleration to zero when target is zero
	        m2.current_speed = 0;
	        m2.current_accel = 0;
	    }

	    else
	    {
		    float speed_error = m2.target_speed - m2.current_speed;
		    float desired_accel = (speed_error > 0) ? max_acceleration : -max_acceleration;

		    //Jerk limit
		//    if (current_accel_M1 < desired_accel) current_accel_M1 += max_jerk * dt;
		//    else if (current_accel_M1 > desired_accel) current_accel_M1 -= max_jerk * dt;
		    float accel_change = max_jerk * dt;
		    if (desired_accel > m2.current_accel) m2.current_accel = fmin(m2.current_accel + accel_change, desired_accel);
		    else m2.current_accel = fmax(m2.current_accel - accel_change, desired_accel);

//		    if (desired_accel > m2.current_accel) m2.current_accel = fmax(m2.current_accel - accel_change, desired_accel);
//			else m1.current_accel = fmin(m2.current_accel + accel_change, desired_accel);

		    //Clamp accel
		    if (m2.current_accel > max_acceleration) m2.current_accel = max_acceleration;
		    if (m2.current_accel < -max_acceleration) m2.current_accel = -max_acceleration;

		    // Update current speed
		    m2.current_speed += m2.current_accel * dt;

		    // Clamp to target
		    if ((m2.target_speed - m2.current_speed) * speed_error <= 0)
		    {
		        m2.current_speed = m2.target_speed;  // Don't reset to zero, just set to the target speed
		        m2.current_accel = 0;  // No more acceleration needed
		    }
	    }


	    return round(m2.current_speed);
}

float scurveM3(float M3_raw, float dt){
	//s curve starts here
	    m3.target_speed = M3_raw;

	    if (m3.target_speed == 0)
	    {
	        // Clamp speed and acceleration to zero when target is zero
	        m3.current_speed = 0;
	        m3.current_accel = 0;
	    }

	    else
	    {
		    float speed_error = m3.target_speed - m3.current_speed;
		    float desired_accel = (speed_error > 0) ? max_acceleration : -max_acceleration;

		    //Jerk limit
		//    if (current_accel_M1 < desired_accel) current_accel_M1 += max_jerk * dt;
		//    else if (current_accel_M1 > desired_accel) current_accel_M1 -= max_jerk * dt;
		    float accel_change = max_jerk * dt;
		    if (desired_accel > m3.current_accel) m3.current_accel = fmin(m3.current_accel + accel_change, desired_accel);
		    else m3.current_accel = fmax(m3.current_accel - accel_change, desired_accel);

		    //Clamp accel
		    if (m3.current_accel > max_acceleration) m3.current_accel = max_acceleration;
		    if (m3.current_accel < -max_acceleration) m3.current_accel = -max_acceleration;

		    // Update current speed
		    m3.current_speed += m3.current_accel * dt;

		    //Clamp to target
		    if ((m3.target_speed - m3.current_speed) * speed_error <= 0)
		    {
		        m3.current_speed = m3.target_speed;  // Don't reset to zero, just set to the target speed
		        m3.current_accel = 0;  // No more acceleration needed
		    }

	    }

	    return round(m3.current_speed);
}

float scurveM4(float M4_raw, float dt){
	//s curve starts here
	    m4.target_speed = M4_raw;

	    if (m4.target_speed == 0)
	    {
	        // Clamp speed and acceleration to zero when target is zero
	        m4.current_speed = 0;
	        m4.current_accel = 0;
	    }

	    else
	    {
		    float speed_error = m4.target_speed - m4.current_speed;
		    float desired_accel = (speed_error > 0) ? max_acceleration : -max_acceleration;

		    //Jerk limit
		//    if (current_accel_M1 < desired_accel) current_accel_M1 += max_jerk * dt;
		//    else if (current_accel_M1 > desired_accel) current_accel_M1 -= max_jerk * dt;
		    float accel_change = max_jerk * dt;
		    if (desired_accel > m4.current_accel) m4.current_accel = fmin(m4.current_accel + accel_change, desired_accel);
		    else m4.current_accel = fmax(m4.current_accel - accel_change, desired_accel);

		    //Clamp accel
		    if (m4.current_accel > max_acceleration) m4.current_accel = max_acceleration;
		    if (m4.current_accel < -max_acceleration) m4.current_accel = -max_acceleration;

		    // Update current speed
		    m4.current_speed += m4.current_accel * dt;

		    //Clamp to target
		    if ((m4.target_speed - m4.current_speed) * speed_error <= 0)
		    {
		        m4.current_speed = m4.target_speed;  // Don't reset to zero, just set to the target speed
		        m4.current_accel = 0;  // No more acceleration needed
		    }


	    }

	    return round(m4.current_speed);
}


#endif /* INC_DIRECTIVES_H_ */
