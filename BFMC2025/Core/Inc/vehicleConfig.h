/*
 * vehicleConfig.h
 *
 *  Created on: Aug 20, 2024
 *      Author: Federico Brunella
 */

#ifndef INC_VEHICLECONFIG_H_
#define INC_VEHICLECONFIG_H_

#include <math.h>

//
// SERIAL COMUNICATION
#define UART_MAX_NUM_RECEIVING_VALUES 3

//
// VEHICLE PARAMETERS
#define WHEEL_RADIUS 0.033//m 0.037
#define MAX_CURVATURE_RADIUS_FOR_STRAIGHT 10
//#define RPM_2_M_S ((35.0/306.0)(2*M_PI*WHEEL_RADIUS)(1.0/60.0)); // 4.431767414e-4

#define DENTI_PIGNONE 28
#define DENTI_CORONA 60
#define TRASMITION_RATIO 0.466666666 //0.388888 //28/60
#define DIFFERENTIAL_RATIO 0.294 //10/34
//#define RPM_2_M_S (2*M_PI/60)*WHEEL_RADIUS/MOTOR_REVOLUTION_FOR_ONE_WHEEL_REVOLUTION

//
// ENCODER CONFIG
#define ENCODER_PPR 16
#define ENCODER_COUNTING_MODE 4
#define GEARBOX_RATIO 5.2 //3.7
#define ENCODER_SAMPLING_TIME 0.01

//
// DC MOTOR DEIVER PARAMETERS
#define MAX_DUTY 999
#define MIN_DUTY -999

//
// TRACTION PID
#define TRACTION_PID_SAMPLING_TIME 0.01 //[s]
#define MAX_U_TRACTION_PID MAX_DUTY
#define MIN_U_TRACTION_PID MIN_DUTY
#define KP_TRACTION_PID 1.0 //0.6//0.75//1.85 //7200 //4000
#define KI_TRACTION_PID 2.3 //0.35//0.40//0.05 //1700 //1000
#define KD_TRACTION_PID 0
#define KB_TRACTION_PID 0

//
// ACC CONFIG
#define ACC_safe_distance 0.75
#define ACC_EM_STOP_distance 0.125

//
// ACC PID
#define ACC_PID_SAMPLING_TIME 0.01 //[s]
#define MAX_U_ACC_PID 1.0
#define MIN_U_ACC_PID 0
#define KP_ACC_PID 0.75
#define KI_ACC_PID 0.0
#define KD_ACC_PID 0


//
// SERVO
#define DRITTO 100 //inizialmente 101
#define MAX_ANGOLO 43
#define MIN_ANGOLO -43

//
// STEERING PID
#define STEERING_PID_SAMPLING_TIME 0.01 //[s]
#define MAX_U_STEERING_PID 43
#define MIN_U_STEERING_PID -43
#define KP_STEERING_PID 60
#define KI_STEERING_PID 90 //250
#define KD_STEERING_PID 0
#define KB_STEERING_PID 150

#endif /* INC_VEHICLECONFIG_H_ */
