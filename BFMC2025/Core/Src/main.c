/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2024 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
#include <stdbool.h>
#include <stdio.h>
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bno055.h"
#include "bno_config.h"
#include "vehicleConfig.h"
#include "utils.h"
#include "PID.h"
#include "vl53l1_api.h"
#include "bh1750.h"
#define NUM_SENSORS 3
#define CALIB_STAT_REG   0x35

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct SerialDataRX {
	int enable;
	float linear_speed_ref_m_s;
	float curvature_radius_ref_m;
} serialDataRX;

typedef struct SerialDataTX {
	float current_speed_rpm;
	float current_speed_ref_rpm;

	float current_speed_m_s;
	float current_speed_ref_m_s;

	float current_yaw_rate_deg_sec;
	float current_yaw_rate_ref_deg_sec;

	float curvature_radius_m;
	float curvature_radius_ref_m;

	float current_servo_angle_deg;

	float accel_x;
	float accel_y;
	float accel_z;
	float angle_x;
	float angle_y;
	float angle_z;
	float quaternion_x;
	float quaternion_y;
	float quaternion_z;
	float quaternion_w;

} serialDataTX;

typedef struct VehicleData {
	//Trazione
	float motor_speed_RPM;
	float motor_speed_RPM_RAW;
	float motor_speed_ref_RPM;
	float linear_speed_m_s;
	uint8_t motor_direction_ref;

	//Sterzo
	double yaw_rate_deg_sec;
	double yaw_rate_rad_sec;
	double yaw_rate_ref_rad_sec;


	// VL53L1X sensor
	float VL53L1X_measured_distance[NUM_SENSORS];  // Array per più sensori
	int8_t VL53L1X_sensor_state[NUM_SENSORS];      // Array per stati dei sensori

	// BH1750 sensor
	float bh1750_lux;



} vehicleData;

// Define a structure to hold the Kalman filter results.
typedef struct {
	double x_est;  // Updated state estimate
	double P_est;  // Updated error covariance
} KalmanResult;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c3;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim10;
TIM_HandleTypeDef htim11;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;
DMA_HandleTypeDef hdma_usart6_rx;

/* USER CODE BEGIN PV */

//Serial input buffer
#define RxBuf_SIZE 18
#define msg_SIZE 18
uint8_t RxBuf[RxBuf_SIZE];
uint8_t msg[18] = { "\0" };
uint8_t char_in = '\0';
int msg_len = 0;
int MAX_VALUES = 3;
float last_read;
int cnt_DMA;

//
// EVENT CONTROL
int Flag_10ms = 0;
int HardwareEnable = 0;
int cnt_50ms = 0;
int cnt_led_500ms=0;

//
// SERIAL COM variables
serialDataRX dataRX;
serialDataTX dataTX;
vehicleData vehicleState;

//
// PID controllers variables
PID tractionPID;
PID steeringPID;

//
// ENCODER variables
float old_delta_angle = 0;
float old_dir = 0;

float RPM_2_M_S = (TRASMITION_RATIO * DIFFERENTIAL_RATIO * 2*M_PI*WHEEL_RADIUS)/(60) * 1.11111;

//
//Variabili IMU
bno055_t bno1;
bno055_t bno2;
error_bno err1;
error_bno err2;
int imu1 = 0;
int imu2 = 0;
int gyr_calib_flag = 0;
int magn_calib_flag=0;
int acc_calib_flag = 0;
//
//VARIABILI LIDAR
//indirizzi i2c specifici per ogni sensore LIDAR
uint16_t Devs[NUM_SENSORS] = {0x62, 0x64, 0x66};

/* Define GPIO Shutdown (XSHUT) Pins and Ports */
const GPIO_TypeDef* XSHUT_PORTS[NUM_SENSORS] = {VL53L1X_1_SHUT_GPIO_Port, VL53L1X_2_SHUT_GPIO_Port, VL53L1X_3_SHUT_GPIO_Port};
const uint16_t XSHUT_PINS[NUM_SENSORS] = {VL53L1X_1_SHUT_Pin, VL53L1X_2_SHUT_Pin, VL53L1X_3_SHUT_Pin};

/* Define GPIO Interrupt (INT) Pins and Ports */
const GPIO_TypeDef* INT_PORTS[NUM_SENSORS] = {VL53L1X_1_INT_GPIO_Port, VL53L1X_2_INT_GPIO_Port, VL53L1X_3_INT_GPIO_Port};
const uint16_t INT_PINS[NUM_SENSORS] = {VL53L1X_1_INT_Pin, VL53L1X_2_INT_Pin, VL53L1X_3_INT_Pin};

/* LiDAR device structs */
VL53L1_Dev_t Sensors[NUM_SENSORS];   //Struttura che contiene i dati del sensore
VL53L1_DEV Dev[NUM_SENSORS];  // Pointers alle strutture di ogni sensore
VL53L1_RangingMeasurementData_t RangingData[NUM_SENSORS];  // Struttura che contiene i dati del sensore
//int flag[NUM_SENSORS] = {0, 0, 0}; //flag per lettura sensore da interrupt
VL53L1_user_zone_t user_zone[NUM_SENSORS];
//int flag[NUM_SENSORS] = {0, 0, 0}; //flag per lettura sensore da interrupt
VL53L1_UserRoi_t user_ROI[NUM_SENSORS];

//
//DEBUG VARIABLES
bool useRPI = true;
bool useIMU1 = true;
bool useIMU2 = false;
bool useLIDAR = false;
bool useLUX = false;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C3_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM10_Init(void);
static void MX_TIM11_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

// ENCODER AND MOTORS CONTROL
void setMotorDutyAndDir(int duty);
float getEncoderSpeed();
void move_servo(float deg_angle);
float servoToSteering(float);

// COMUNICAZIONE SERIALE
void TransmitTelemetry(void);

// LIDAR SENSORS
void GetLidarDistanceAndLUX(void);
void initVL53L1X(void);
void readVL53L1X(void);

// CALIBRAZIONE IMU
void check_gyro_calibration(bno055_t imu);
void check_acc_calibration(bno055_t imu);
void check_magn_calibration(bno055_t imu);
void check_calibration_imu(bno055_t imu1,bno055_t imu2 );
uint8_t calib_imu1 = 0;
uint8_t calib_imu2 = 0;

//LUX Sensor
void readLUX(void);
//VARIE
void setHeadlightPWM(int pwm_perc);

// KALMAN FILTER ON ENCODER
KalmanResult kalmanFilter(double z);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_I2C3_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM10_Init();
  MX_TIM11_Init();
  MX_USART6_UART_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

	//DMA SERIAL COM
	HAL_UARTEx_ReceiveToIdle_DMA(&huart6, RxBuf, RxBuf_SIZE);
	__HAL_DMA_DISABLE_IT(&hdma_usart6_rx, DMA_IT_HT);
	//SYS TICK TIMER
	HAL_TIM_Base_Start_IT(&htim11);
	//PWM (DC motor) TIMER
	HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);
	//ENCODER TIMER
	HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
	//PWM (Servo) TIMER
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	// LED PWM TIMER
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

	setMotorDutyAndDir(0);
	//Servo Neutral Position
	move_servo(0);


	//----------------------------------INIZIALIZZAZIONE IMU 1----------------------------------//
	if(useIMU1){
		bno1.i2c = &hi2c1;
		bno1.addr = 0x29; //inizialmente 0x28 oppure 0x29
		HAL_Delay(1000);

		if ((err1 = bno055_init(&bno1)) == BNO_OK   ) { //&& gyr_calib_flag==1
			printf("[+] BNO0551 init success\r\n");
			imu1=1;
			HAL_Delay(100);
		} else {
			printf("[!] BNO0551 init failed\r\n");
			printf("%s\n", bno055_err_str(err1));
			Error_Handler();
		}

		HAL_Delay(100);
		err1 = bno055_set_unit(&bno1, BNO_TEMP_UNIT_C, BNO_GYR_UNIT_DPS, BNO_ACC_UNITSEL_M_S2, BNO_EUL_UNIT_DEG);
		if (err1 != BNO_OK) {
			printf("[BNO] Failed to set units. Err: %d\r\n", err1);
		} else {
			printf("[BNO1] Unit selection success\r\n");

		}

		HAL_Delay(1000);
		error_bno result1 = bno055_set_opmode(&bno1, BNO_MODE_NDOF);
		HAL_Delay(1000);


	}
	//------------------------------------------------------------------------------------------//

	//----------------------------------INIZIALIZZAZIONE IMU 2----------------------------------//
	if(useIMU2){
		bno2.i2c = &hi2c1; // inizialmente hi2c3
		bno2.addr = 0x28;
		HAL_Delay(1000);

		if ((err2 = bno055_init(&bno2)) == BNO_OK) {
			printf("[+] BNO0552 init success\r\n");
			imu2=1;
			HAL_Delay(100);
		} else {
			printf("[!] BNO0552 init failed\r\n");
			printf("%s\n", bno055_err_str(err2));
			Error_Handler();
		}

		HAL_Delay(100);
		err2 = bno055_set_unit(&bno2, BNO_TEMP_UNIT_C, BNO_GYR_UNIT_DPS,
				BNO_ACC_UNITSEL_M_S2, BNO_EUL_UNIT_DEG);
		if (err2 != BNO_OK) {
			printf("[BNO] Failed to set units. Err: %d\r\n", err2);
		} else {
			printf("[BNO2] Unit selection success\r\n");

		}
		HAL_Delay(1000);
		error_bno result2 = bno055_set_opmode(&bno2, BNO_MODE_NDOF);
	}
	//------------------------------------------------------------------------------------------//
	printf("---- Initialization IMU complete! ----\r\n");


	//----------------------------------INIZIALIZZAZIONE LIDAR----------------------------------//
	if(useLIDAR){
		initVL53L1X();
		printf("---- Initialization LIDAR complete! ----\r\n");
	}
	//------------------------------------------------------------------------------------------//

	//---------------------------------INIZIALIZZAZIONE BH1750----------------------------------//
	if (useLUX){
		BH1750_Init(&hi2c3);
		BH1750_SetMode(CONTINUOUS_HIGH_RES_MODE_2);
	}
	//------------------------------------------------------------------------------------------//


	//---------------------------------------TARATURA PID---------------------------------------//
	//TRACTION PID
	init_PID(&tractionPID, TRACTION_PID_SAMPLING_TIME, MAX_U_TRACTION_PID, MIN_U_TRACTION_PID);
	tune_PID(&tractionPID, KP_TRACTION_PID, KI_TRACTION_PID, KD_TRACTION_PID, KB_TRACTION_PID);

	//PID steering
	init_PID(&steeringPID, STEERING_PID_SAMPLING_TIME, MAX_U_STEERING_PID, MIN_U_STEERING_PID);
	tune_PID(&steeringPID, KP_STEERING_PID, KI_STEERING_PID, KD_STEERING_PID, KB_STEERING_PID);
	//------------------------------------------------------------------------------------------//

	HAL_Delay(1000);

	//headlight test
	if (useLUX) setHeadlightPWM(0);

	printf("---- Initialization complete! ----\r\n");


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1)
	{
		//
		// OFFLINE TEST
		//-------------------------------------------------------------
		//dataRX.ACC_enable = 0;
		if(!useRPI){
			dataRX.enable = 1;
			dataRX.linear_speed_ref_m_s = 0.20;
			dataRX.curvature_radius_ref_m = 10;
		}
		//-------------------------------------------------------------

		check_calibration_imu(bno1,bno2);
		if (HardwareEnable == 1 && dataRX.enable == 1 ) {
			if (Flag_10ms == 1) {
				Flag_10ms = 0;

				//
				// TRACTION CONTROL
				//-------------------------------------------------------------
				//vehicleState.motor_speed_ref_RPM = dataRX.linear_speed_ref_m_s / 4.431767414e-4;
				vehicleState.motor_speed_RPM_RAW = getEncoderSpeed();
				KalmanResult res = kalmanFilter(vehicleState.motor_speed_RPM_RAW);
				vehicleState.motor_speed_RPM = (float) res.x_est;

				//----------------------KALMAN CUTOFF--------------------------
				if(abs(vehicleState.motor_speed_RPM_RAW) <= 25.0){
					vehicleState.motor_speed_RPM = 0.0;
				}
				//-------------------------------------------------------------

				vehicleState.motor_speed_ref_RPM = dataRX.linear_speed_ref_m_s / RPM_2_M_S;
				vehicleState.linear_speed_m_s = vehicleState.motor_speed_RPM * RPM_2_M_S;
				//printf("%f\r\n", vehicleState.linear_speed_m_s);
				//-------------------------------------------------------------

				float u_traction = PID_controller(&tractionPID, vehicleState.motor_speed_RPM, vehicleState.motor_speed_ref_RPM);
				setMotorDutyAndDir((int)u_traction);


				//GET DATA FROM IMU
				//-------------------------------------------------------------
				bno055_vec4_t quat;
				bno055_vec3_t acc;
				bno055_vec3_t v;

				if (useIMU1 && imu1 == 1 && err1 == BNO_OK) {
					if (bno055_acc(&bno1, &acc) == BNO_OK && bno055_quaternion(&bno1,&quat) == BNO_OK && bno055_gyro(&bno1, &v)==BNO_OK ) {
						imu2=0;
					} else {
						printf("[!] IMU1 communication failed. Switching to IMU2.\r\n");

						imu1 = 0;
						imu2 = 1;
					}
				}

				// Read data from IMU2
				if (useIMU2 && imu2 == 1 && err2 == BNO_OK) {
					if (bno055_acc(&bno2, &acc) == BNO_OK && bno055_quaternion(&bno2,&quat) == BNO_OK && bno055_gyro(&bno2, &v)==BNO_OK) {
					} else {
						// If IMU2 communication fails, mark it inactive and switch to IMU1
						printf("[!] IMU2 communication failed. Switching to IMU1.\r\n");
						imu2 = 0;
						imu1 = 1;
					}
				}

				dataTX.accel_x = acc.x;
				dataTX.accel_y = acc.y;
				dataTX.accel_z = acc.z;
				dataTX.angle_x = v.x;
				dataTX.angle_y = v.y;
				dataTX.angle_z = v.z;
				dataTX.quaternion_x = quat.x;
				dataTX.quaternion_y = quat.y;
				dataTX.quaternion_z = quat.z;
				dataTX.quaternion_w = quat.w;
				//-------------------------------------------------------------


				// STEERING CONTROL
				//-------------------------------------------------------------
				vehicleState.yaw_rate_deg_sec = v.z;
				vehicleState.yaw_rate_rad_sec = (vehicleState.yaw_rate_deg_sec * M_PI) / 180;

				if (dataRX.curvature_radius_ref_m >= MAX_CURVATURE_RADIUS_FOR_STRAIGHT) {

					vehicleState.yaw_rate_ref_rad_sec = 0;

					float u_steer = PID_controller(&steeringPID, vehicleState.yaw_rate_rad_sec, vehicleState.yaw_rate_ref_rad_sec);

					move_servo(-u_steer); //Minus because yawrate and steering are opposite
					dataTX.current_servo_angle_deg = servoToSteering(u_steer);
					//printf("%.3f,%.3f, %.3f\r\n", vehicleState.yaw_rate_ref_rad_sec ,vehicleState.yaw_rate_rad_sec, u_steer);

				} else {

					if (dataRX.curvature_radius_ref_m == 0)
						vehicleState.yaw_rate_ref_rad_sec = 0;
					else
						vehicleState.yaw_rate_ref_rad_sec = vehicleState.linear_speed_m_s / dataRX.curvature_radius_ref_m;

					float yaw_rate_ref_rad_sec_abs = vehicleState.yaw_rate_ref_rad_sec;
					float yaw_rate_rad_sec_abs = vehicleState.yaw_rate_rad_sec;
					if (vehicleState.yaw_rate_ref_rad_sec < 0)
						yaw_rate_ref_rad_sec_abs = -vehicleState.yaw_rate_ref_rad_sec;
					if (vehicleState.yaw_rate_rad_sec < 0)
						yaw_rate_rad_sec_abs = -vehicleState.yaw_rate_rad_sec;

					float u_steer = PID_controller(&steeringPID, yaw_rate_rad_sec_abs, yaw_rate_ref_rad_sec_abs);

					//Minus because yawrate and steering are opposite
					if (dataRX.curvature_radius_ref_m >= 0 && u_steer > 0)
						u_steer *= -1.0;
					if (dataRX.curvature_radius_ref_m < 0 && u_steer < 0)
						u_steer *= -1.0;

					move_servo(u_steer);
					dataTX.current_servo_angle_deg = servoToSteering(u_steer);
					//printf("%.3f,%.3f, %.3f\r\n", vehicleState.yaw_rate_ref_rad_sec ,vehicleState.yaw_rate_rad_sec, u_steer);

				}
				//-------------------------------------------------------------

				GetLidarDistanceAndLUX();
				TransmitTelemetry();
			}

		} else{
			setMotorDutyAndDir(0);
			move_servo(0);
			resetPID(&tractionPID);
			resetPID(&steeringPID);

			vehicleState.linear_speed_m_s = 0;
			vehicleState.motor_speed_RPM = 0;

			if(useLIDAR){GetLidarDistanceAndLUX();}
			TransmitTelemetry();

			// Faccio lampeggiare il LED se l'IMU non è calibrato & la macchina non è abilitata
			if(calib_imu1==0 /*|| calib_imu2==0)*/ && HardwareEnable==0){
				if(cnt_led_500ms>=50){
					cnt_led_500ms = 0;
					HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);

				}else{ HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET); }
			}
		}
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	}
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.ClockSpeed = 100000;
  hi2c3.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 1680-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 1000-1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 333-1;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 1;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 1;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 84-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 100-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM10 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM10_Init(void)
{

  /* USER CODE BEGIN TIM10_Init 0 */

  /* USER CODE END TIM10_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM10_Init 1 */

  /* USER CODE END TIM10_Init 1 */
  htim10.Instance = TIM10;
  htim10.Init.Prescaler = 6-1;
  htim10.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim10.Init.Period = 1000-1;
  htim10.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim10.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim10) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim10) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim10, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM10_Init 2 */

  /* USER CODE END TIM10_Init 2 */
  HAL_TIM_MspPostInit(&htim10);

}

/**
  * @brief TIM11 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM11_Init(void)
{

  /* USER CODE BEGIN TIM11_Init 0 */

  /* USER CODE END TIM11_Init 0 */

  /* USER CODE BEGIN TIM11_Init 1 */

  /* USER CODE END TIM11_Init 1 */
  htim11.Instance = TIM11;
  htim11.Init.Prescaler = 120-1;
  htim11.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim11.Init.Period = 7000-1;
  htim11.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim11.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim11) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM11_Init 2 */

  /* USER CODE END TIM11_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 921600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 921600;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, MOTOR_DIR_Pin|STATUS_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LD2_Pin|GPIO_PIEZO_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, VL53L1X_2_SHUT_Pin|VL53L1X_3_SHUT_Pin|VL53L1X_1_SHUT_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(BNO055_RST_GPIO_Port, BNO055_RST_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : USER_BUTTON_Pin */
  GPIO_InitStruct.Pin = USER_BUTTON_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_BUTTON_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : MOTOR_DIR_Pin STATUS_LED_Pin BNO055_RST_Pin */
  GPIO_InitStruct.Pin = MOTOR_DIR_Pin|STATUS_LED_Pin|BNO055_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : LD2_Pin GPIO_PIEZO_Pin */
  GPIO_InitStruct.Pin = LD2_Pin|GPIO_PIEZO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA7 */
  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : VL53L1X_2_INT_Pin VL53L1X_1_INT_Pin VL53L1X_3_INT_Pin */
  GPIO_InitStruct.Pin = VL53L1X_2_INT_Pin|VL53L1X_1_INT_Pin|VL53L1X_3_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : VL53L1X_2_SHUT_Pin VL53L1X_3_SHUT_Pin VL53L1X_1_SHUT_Pin */
  GPIO_InitStruct.Pin = VL53L1X_2_SHUT_Pin|VL53L1X_3_SHUT_Pin|VL53L1X_1_SHUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  HAL_NVIC_SetPriority(EXTI4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
//---------------------------TIMER E CALLBACK---------------------------------------//
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	if (htim == &htim11) {
		Flag_10ms = 1;

		if(useLIDAR){cnt_50ms++;}
	}

	cnt_led_500ms++;

}


void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{

	//if(GPIO_Pin == GPIO_PIN_13 || GPIO_Pin == GPIO_PIN_7) {
	if(GPIO_Pin == GPIO_PIN_13) {

		if (HardwareEnable == 0) {
			HardwareEnable = 1;
			HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
			HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_SET); //GPIOC?
		} else {
			HardwareEnable = 0;
			HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_RESET); //GPIOC?
		}
	}
}

int __io_putchar(int ch) {
	HAL_UART_Transmit(&huart2, (uint8_t*) &ch, 1, 0xFFFF); //putty
	HAL_UART_Transmit(&huart6, (uint8_t*) &ch, 1, 0xFFFF); //rpi
	return ch;
}
//----------------------------------------------------------------------------------//


//------------------------------ENCODER AND MOTORS CONTROL--------------------------//
float getEncoderSpeed(){
	uint32_t counts = TIM2->CNT;
	float delta_angle = (double)counts * 360/(ENCODER_PPR * ENCODER_COUNTING_MODE * GEARBOX_RATIO);

	float diff_angle = delta_angle - old_delta_angle;
	int dir = (TIM2->CR1 & 0X0010)>>4; //0 = UP, 1 = DOWN

	if(dir == old_dir){
		if(dir == 0 && diff_angle < 0)
		{
			diff_angle = 360 + diff_angle;
		}else if(dir == 1 && diff_angle > 0){
			diff_angle = diff_angle - 360;
		}
	}

	float speed = diff_angle/0.01;
	float speedRPM = speed*(1.0/6.0)*1.0;

	old_delta_angle = delta_angle;
	old_dir = dir;

	return speedRPM;
}

void setMotorDutyAndDir(int duty)
{
	if(duty > 0 && duty <= MAX_DUTY){
		HAL_GPIO_WritePin(GPIOC, MOTOR_DIR_Pin, GPIO_PIN_SET);
		TIM10->CCR1 = duty;
	}
	else if (duty >= MIN_DUTY && duty < 0){
		HAL_GPIO_WritePin(GPIOC, MOTOR_DIR_Pin, GPIO_PIN_RESET);
		TIM10->CCR1 = abs(duty);
	}
	else{
		HAL_GPIO_WritePin(GPIOC, MOTOR_DIR_Pin, GPIO_PIN_SET);
		TIM10->CCR1 = 0;
	}

}

void move_servo(float deg_angle)
{
	float tic;
	tic = 0.02;
	float ccr;
	float conv_angolo;

	if(deg_angle < MIN_ANGOLO)
		deg_angle = MIN_ANGOLO;

	else if (deg_angle > MAX_ANGOLO)
		deg_angle = MAX_ANGOLO;

	conv_angolo = deg_angle + DRITTO;

	ccr=(((0.01111*conv_angolo)+0.5)/tic);
	TIM1->CCR2=ccr;
}

float servoToSteering(float servo){
	float max_sterzo = 23.43;
	return servo * (max_sterzo/MAX_ANGOLO);
}
//----------------------------------------------------------------------------------//


//-------------------------COMUNICAZIONE SERIALE------------------------------------//
// COMUNICAZIONE (RICEZIONE DATI)
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size){
	if (huart->Instance == USART6){
		memcpy(msg, RxBuf, Size);
		float floatArray[UART_MAX_NUM_RECEIVING_VALUES];
		parseCSV(msg, floatArray);

		if(useRPI && abs(floatArray[1]) <= 0.60 ){
			dataRX.enable = floatArray[0];
			dataRX.linear_speed_ref_m_s = floatArray[1];
			dataRX.curvature_radius_ref_m = floatArray[2];
		}
		HAL_UARTEx_ReceiveToIdle_DMA(&huart6, RxBuf, RxBuf_SIZE);
	}
}

void resetBNO055(){
	HAL_GPIO_WritePin(GPIOC, BNO055_RST_Pin, GPIO_PIN_RESET);
	HAL_Delay(800);
	HAL_GPIO_WritePin(GPIOC, BNO055_RST_Pin, GPIO_PIN_SET);
	HAL_Delay(800);
}

// COMUNICAZIONE (TRASMISSIONE DATI)
void TransmitTelemetry(void){
	dataTX.current_speed_rpm = vehicleState.motor_speed_RPM;
	dataTX.current_speed_ref_rpm = vehicleState.motor_speed_ref_RPM;
	dataTX.current_speed_m_s = vehicleState.linear_speed_m_s;
	dataTX.current_speed_ref_m_s = dataRX.linear_speed_ref_m_s;
	dataTX.current_yaw_rate_deg_sec = vehicleState.yaw_rate_deg_sec;
	//printf("GYR - x:%.4f, y:%.4f,z: %.4f\r\n",dataTX.angle_x, dataTX.angle_y, dataTX.angle_z);

	//printf("%.4f,%.4f, %.4f, %.4f\r\n",dataTX.quaternion_z, vehicleState.VL53L1X_measured_distance[0],vehicleState.VL53L1X_measured_distance[1],vehicleState.VL53L1X_measured_distance[2]);
	//printf("%.4f, %.4f, %.4f, %.4f, %.4f, %.4f, %.4f, %.4f, %.4f, %.4f, %.4f, %.4f\r\n",dataTX.angle_x, dataTX.angle_y, dataTX.angle_z, dataTX.quaternion_x, dataTX.quaternion_y, dataTX.quaternion_z, dataTX.quaternion_w, dataTX.current_speed_m_s, dataTX.current_servo_angle_deg, vehicleState.VL53L1X_measured_distance[0],vehicleState.VL53L1X_measured_distance[1],vehicleState.VL53L1X_measured_distance[2]);
	printf("%.4f, %.4f, %.4f, %.4f, %.4f, %.4f, %.4f\r\n",dataTX.angle_z, dataTX.current_speed_m_s, dataTX.current_servo_angle_deg, dataTX.quaternion_x, dataTX.quaternion_y, dataTX.quaternion_z, dataTX.quaternion_w);

}
//----------------------------------------------------------------------------------//

//----------------------------------LIDAR SENSORS-----------------------------------//
void GetLidarDistanceAndLUX(){
	if(!(cnt_50ms % 5)){
		cnt_50ms = 0;
		if (useLIDAR) readVL53L1X();
		if (useLUX) readLUX();
	}
}

void initVL53L1X(void){
	// Reset and initialize first sensor
	HAL_GPIO_WritePin((GPIO_TypeDef*)XSHUT_PORTS[0], XSHUT_PINS[0], GPIO_PIN_RESET);
	HAL_Delay(20);
	HAL_GPIO_WritePin((GPIO_TypeDef*)XSHUT_PORTS[0], XSHUT_PINS[0], GPIO_PIN_SET);
	HAL_Delay(20);

	Dev[0] = &Sensors[0];
	Dev[0]->I2cHandle = &hi2c3;
	Dev[0]->I2cDevAddr = 0x52;
	//HAL_NVIC_DisableIRQ(EXTI4_IRQn);
	VL53L1_WaitDeviceBooted(Dev[0]);
	VL53L1_DataInit(Dev[0]);
	VL53L1_StaticInit(Dev[0]);
	VL53L1_SetDeviceAddress(Dev[0], Devs[0]);
	Dev[0]->I2cDevAddr = Devs[0];
	VL53L1_SetDistanceMode(Dev[0], VL53L1_DISTANCEMODE_SHORT);
	user_ROI[0].TopLeftX = 6;
	user_ROI[0].TopLeftY = 6;
	user_ROI[0].BotRightX =9;
	user_ROI[0].BotRightY = 9;
	VL53L1_SetUserROI(Dev[0], &user_ROI[0]);
	VL53L1_SetMeasurementTimingBudgetMicroSeconds(Dev[0], 10000); //tempo per effettuare misurazione
	VL53L1_SetInterMeasurementPeriodMilliSeconds(Dev[0], 20);//tempo tra due misurazioni
	VL53L1_StartMeasurement(Dev[0]);
	//HAL_NVIC_EnableIRQ(EXTI4_IRQn);
	printf("Sensor 1 initialized successfully\r\n");

	// Reset and initialize second sensor
	HAL_GPIO_WritePin((GPIO_TypeDef*)XSHUT_PORTS[1], XSHUT_PINS[1], GPIO_PIN_RESET);
	HAL_Delay(20);
	HAL_GPIO_WritePin((GPIO_TypeDef*)XSHUT_PORTS[1], XSHUT_PINS[1], GPIO_PIN_SET);
	HAL_Delay(20);

	Dev[1] = &Sensors[1];
	Dev[1]->I2cHandle = &hi2c3;
	Dev[1]->I2cDevAddr = 0x52;
	//HAL_NVIC_DisableIRQ(EXTI1_IRQn);
	VL53L1_WaitDeviceBooted(Dev[1]);
	VL53L1_DataInit(Dev[1]);
	VL53L1_StaticInit(Dev[1]);
	VL53L1_SetDeviceAddress(Dev[1], Devs[1]);
	Dev[1]->I2cDevAddr = Devs[1];
	VL53L1_SetDistanceMode(Dev[1], VL53L1_DISTANCEMODE_SHORT);
	user_ROI[1].TopLeftX = 6;
	user_ROI[1].TopLeftY = 6;
	user_ROI[1].BotRightX =9;
	user_ROI[1].BotRightY = 9;
	VL53L1_SetUserROI(Dev[1], &user_ROI[1]);
	VL53L1_SetMeasurementTimingBudgetMicroSeconds(Dev[1], 10000); //tempo impiegato dal lidar per fare una misurazione
	VL53L1_SetInterMeasurementPeriodMilliSeconds(Dev[1], 20); //tempo tra due misurazioni
	VL53L1_StartMeasurement(Dev[1]);
	// HAL_NVIC_EnableIRQ(EXTI1_IRQn);
	printf("Sensor 2 initialized successfully\r\n");

	// Reset and initialize third sensor
	HAL_GPIO_WritePin((GPIO_TypeDef*)XSHUT_PORTS[2], XSHUT_PINS[2], GPIO_PIN_RESET);
	HAL_Delay(20);
	HAL_GPIO_WritePin((GPIO_TypeDef*)XSHUT_PORTS[2], XSHUT_PINS[2], GPIO_PIN_SET);
	HAL_Delay(20);

	Dev[2] = &Sensors[2];
	Dev[2]->I2cHandle = &hi2c3;
	Dev[2]->I2cDevAddr = 0x52;
	//HAL_NVIC_DisableIRQ(EXTI15_10_IRQn);
	VL53L1_WaitDeviceBooted(Dev[2]);
	VL53L1_DataInit(Dev[2]);
	VL53L1_StaticInit(Dev[2]);
	VL53L1_SetDeviceAddress(Dev[2], Devs[2]);
	Dev[2]->I2cDevAddr = Devs[2];
	VL53L1_SetDistanceMode(Dev[2], VL53L1_DISTANCEMODE_SHORT);
	user_ROI[2].TopLeftX = 6;
	user_ROI[2].TopLeftY = 6;
	user_ROI[2].BotRightX =9;
	user_ROI[2].BotRightY = 9;
	VL53L1_SetUserROI(Dev[2], &user_ROI[2]);
	VL53L1_SetMeasurementTimingBudgetMicroSeconds(Dev[2], 10000);
	VL53L1_SetInterMeasurementPeriodMilliSeconds(Dev[2], 20);
	VL53L1_StartMeasurement(Dev[2]);
	//HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
	printf("Sensor 3 initialized successfully\r\n");


	printf("All sensors initialized successfully\r\n");
	HAL_Delay(1000);


}

void  readVL53L1X(void){
	VL53L1_WaitMeasurementDataReady(Dev[0]);
	VL53L1_GetRangingMeasurementData(Dev[0], &RangingData[0]);
	//printf( "Sensor %d Distance: %d mm\r\n", 1, RangingData[0].RangeMilliMeter);
	vehicleState.VL53L1X_measured_distance[0]=RangingData[0].RangeMilliMeter;
	VL53L1_ClearInterruptAndStartMeasurement(Dev[0]);

	VL53L1_WaitMeasurementDataReady(Dev[1]);
	VL53L1_GetRangingMeasurementData(Dev[1], &RangingData[1]);
	//printf( "Sensor %d Distance: %d mm\r\n", 2, RangingData[1].RangeMilliMeter);
	vehicleState.VL53L1X_measured_distance[1]=RangingData[1].RangeMilliMeter;
	VL53L1_ClearInterruptAndStartMeasurement(Dev[1]);

	VL53L1_WaitMeasurementDataReady(Dev[2]);
	VL53L1_GetRangingMeasurementData(Dev[2], &RangingData[2]);
	//printf( "Sensor %d Distance: %d mm\r\n", 3, RangingData[2].RangeMilliMeter);
	vehicleState.VL53L1X_measured_distance[2]=RangingData[2].RangeMilliMeter;
	VL53L1_ClearInterruptAndStartMeasurement(Dev[2]);
}

void readLUX(void){
	float BH1750_lux;
	if(BH1750_OK == BH1750_ReadLight(&BH1750_lux)){
		vehicleState.bh1750_lux = BH1750_lux;
		//printf("LUX: %.4f",BH1750_lux);
		if(vehicleState.bh1750_lux<=80){
			setHeadlightPWM(50);
		}else{
			setHeadlightPWM(0);
		}
	}
}
//----------------------------------------------------------------------------------//


//----------------------------CALIBRAZIONE IMU--------------------------------------//
// Funzione per controllare calibrazione di una singola IMU
void check_calibration_single_imu(bno055_t imu, uint8_t* gyr_flag, uint8_t* acc_flag, uint8_t* magn_flag) {
	uint8_t calib_stat;
	if (bno055_read_regs(imu, CALIB_STAT_REG, &calib_stat, 1) != BNO_OK) {
		// Gestione errore
		return;
	}

	*gyr_flag = ((calib_stat >> 4) & 0x03) == 3 ? 1 : 0;
	*acc_flag = ((calib_stat >> 2) & 0x03) == 3 ? 1 : 0;
	*magn_flag = (calib_stat & 0x03) == 2 ? 1 : 0;
	bno055_read_regs(imu, CALIB_STAT_REG, &calib_stat, 1);
	/*printf("calib_stat2 = 0x%02X (SYS=%d GYR=%d ACC=%d MAG=%d\r\n",
			calib_stat,
			(calib_stat >> 6) & 0x03,
			(calib_stat >> 4) & 0x03,
			(calib_stat >> 2) & 0x03,
			calib_stat & 0x03);*/
	//if (*gyr_flag) printf("gyro calibrato\r\n");
	//if (*acc_flag) printf("acc calibrato\r\n");
	//if (*magn_flag) printf("magn calibrato\r\n");
}

// Funzione principale per verificare entrambe le IMU
void check_calibration_imu(bno055_t imu1, bno055_t imu2) {
	uint8_t gyr1, acc1, magn1;
	uint8_t gyr2, acc2, magn2;

	check_calibration_single_imu(imu1, &gyr1, &acc1, &magn1);
	check_calibration_single_imu(imu2, &gyr2, &acc2, &magn2);

	calib_imu1 = (gyr1  && magn1);
	calib_imu2 = (gyr2  && magn2);

	//if (calib_imu1) printf("IMU1 completamente calibrata\r\n");
	//if (calib_imu2) printf("IMU2 completamente calibrata\r\n");
}
//----------------------------------------------------------------------------------//


//-----------------------------KALMAN FILTER ON ENCODER-----------------------------//
// Kalman filter function: takes the current measurement and returns updated estimates.
KalmanResult kalmanFilter(double z) {
	// Define filter parameters
	const double Q = 0.1;  // Process noise variance
	const double R = 100.0;   // Measurement noise variance

	// Use static variables to simulate persistent variables in MATLAB.
	// These are initialized only once.
	static double x_prev = 0.0;  // Initial state estimate (e.g., starting at 0)
	static double P_prev = 1.0;  // Initial error covariance

	// === Prediction Step ===
	double x_pred = x_prev;          // Predicted state (identity model: x(k+1) = x(k))
	double P_pred = P_prev + Q;      // Predicted covariance

	// === Update Step ===
	double K = P_pred / (P_pred + R);          // Kalman Gain
	double x_est = x_pred + K * (z - x_pred);    // Updated state estimate
	double P_est = (1 - K) * P_pred;             // Updated error covariance

	// Store the updated values for the next iteration.
	x_prev = x_est;
	P_prev = P_est;

	// Prepare the result structure.
	KalmanResult result;
	result.x_est = x_est;
	result.P_est = P_est;
	return result;
}
//----------------------------------------------------------------------------------//

void setHeadlightPWM(int pwm_perc){
	if(pwm_perc >=0 && pwm_perc <= 100)
		TIM3->CCR1 = pwm_perc;
}




/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
	/* User can add his own implementation to report the HAL error return state */
	__disable_irq();
	while (1)
	{
	}
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
	/* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
