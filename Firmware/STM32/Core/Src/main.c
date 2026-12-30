/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "dshot.h"
#include <stdio.h>
#include "IMU.h"
#include "servo.h"
#include "UART_TX.h"
#include "esc_telemetry.h"
#include "voltage_divider.h"
#include "kill_switch.h"
#include "actuator_commands.h"
#include "UART_RX.h"
#include "command_handler.h"
#include "command_ack.h"
#include "estimator.h"
#include "controller.h"
#include "safety.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
DMA_HandleTypeDef hdma_tim1_up;

UART_HandleTypeDef huart4;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_uart4_rx;
DMA_HandleTypeDef hdma_usart3_rx;
DMA_HandleTypeDef hdma_usart3_tx;

/* USER CODE BEGIN PV */
volatile bool kill_switch_active = false;
TricopterMode tricopter_mode = TRICOPTER_MODE_STANDBY;
TricopterArmState tricopter_arm_state = TRICOPTER_DISARMED;
IMU_MotionData_t motion;
IMU_Vectors magnetic_field;
IMU_BaroData_t barometer;
bool motion_valid = false;
bool mag_valid = false;
bool baro_valid = false;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_UART4_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint16_t throttle_percent_to_dshot(float percent){
    if (percent <= 0.0f){
        return 0U;
    }

    if (percent >= 100.0f){
        return DSHOT_MAX_THROTTLE;
    }

    float value = (float)DSHOT_MIN_THROTTLE + (percent / 100.0f) * (float)(DSHOT_MAX_THROTTLE - DSHOT_MIN_THROTTLE);

    return (uint16_t)(value + 0.5f);
}

static float get_battery_voltage(float esc_voltage, float divider_voltage){
    const bool esc_valid = esc_voltage > 1.0f;
    const bool divider_valid = divider_voltage > 1.0f;

    if (esc_valid && divider_valid){
        return 0.5f * (esc_voltage + divider_voltage);
    }

    if (esc_valid){
        return esc_voltage;
    }

    if (divider_valid){
        return divider_voltage;
    }

    return -1.0f;
}

static float timer_dt_s(uint32_t now_us, uint32_t *last_us, float fallback_s){
    if (*last_us == 0U){
        *last_us = now_us;
        return fallback_s;
    }

    const uint32_t delta_us = now_us - *last_us;
    *last_us = now_us;

    const float dt = (float)delta_us * 1.0e-6f;

    if (dt <= 0.0f || dt > 0.5f){
        return fallback_s;
    }

    return dt;
}

static DShot_Rotor_t next_telemetry_rotor(DShot_Rotor_t rotor){
    switch (rotor){
        case DSHOT_ROTOR_1:
            return DSHOT_ROTOR_2;

        case DSHOT_ROTOR_2:
            return DSHOT_ROTOR_3;

        default:
            return DSHOT_ROTOR_1;
    }
}

static float rpm_to_rad_s(uint16_t rpm){
    return (float)rpm * 0.10471975512f;
}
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
  MX_TIM1_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_USART3_UART_Init();
  MX_UART4_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  __HAL_TIM_SET_COUNTER(&htim2, 0U);      // 1 MHz timestamp generator

  if (HAL_TIM_Base_Start(&htim2) != HAL_OK){
      Error_Handler();
  }

  KillSwitch_Init();
  Data_Init(&huart3);
  ActuatorCommands_Init();

  if (!UART_RX_Init(&huart3)){
      printf("UART RX initialization: FAILED\r\n");
      Error_Handler();
  }
  else{
      printf("UART RX initialization: OK\r\n");
  }

  HAL_Delay(1000);

  DShot_ReleaseBootloader();
  DShot_Init();
  ESCTelemetry_Init();
  CommandAck_Init();

  if (IMU_Init()){
      printf("IMU initialization: OK\r\n");
  }
  else{
      printf("IMU initialization: FAILED\r\n");
      Error_Handler();
  }

  Estimator_Init();
  Controller_Init();
  Safety_Init();

  Data_SetMask(DATA_ALL);

  uint16_t throttle[DSHOT_ROTOR_COUNT] = { 0U, 0U, 0U };

  float commanded_percent[DSHOT_ROTOR_COUNT] = { 0.0f, 0.0f, 0.0f };

  float servo_angle = 0.0f;

  uint32_t last_dshot = HAL_GetTick();
  uint32_t last_telemetry_request = HAL_GetTick();

  DShot_Rotor_t telemetry_request_next = DSHOT_ROTOR_1;

  uint32_t last_motion_us = 0U;
  uint32_t last_mag_us = 0U;
  uint32_t last_baro_us = 0U;

  ESCTelemetry_DataFormated_t esc[DSHOT_ROTOR_COUNT] = {0};

  Controller_RotorFeedback_t rotor_feedback[CONTROLLER_ROTOR_COUNT] = {0};

  DataSample data = {0};
  bool record_sample = false;
/* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1){
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    uint32_t now_us = __HAL_TIM_GET_COUNTER(&htim2);

    /* ============================================================
     * 1. PRELIMINIARY PROCESSING
     * ============================================================ */

    KillSwitch_Process();
    CommandAck_Process();

    const ActuatorCommand_t *actuator_cmd = ActuatorCommands_Get();

    /* ============================================================
     * 2. COMMUNICATION
     * ============================================================ */
    UART_RX_Frame_t rx_frame;

    for (uint8_t i = 0U; i < 8U; i++){
        if (!UART_RX_GetFrame(&rx_frame)){
            break;
        }

        const bool command_accepted = CommandHandler_HandleFrame(&rx_frame, &tricopter_mode, &tricopter_arm_state);

        CommandAck_Send(command_accepted ? COMMAND_ACK_ACCEPTED : COMMAND_ACK_REJECTED);
    }

    bool armed = (tricopter_arm_state == TRICOPTER_ARMED);

    bool controller_active = armed && (tricopter_mode == TRICOPTER_MODE_CLOSED_LOOP_1);

    Estimator_SetArmed(armed);
    Controller_SetArmed(controller_active);

    /* ============================================================
     * 3. SENSOR / ESTIMATOR / CONTROLLER PROCESSING
     * ============================================================ */
    ESCTelemetry_Process();

    if (Safety_CheckTimeout(now, armed, &tricopter_arm_state)){
        armed = false;
        controller_active = false;

        Estimator_SetArmed(false);
        Controller_SetArmed(false);
    }

    if (IMU_MagDataReady()){
        if (IMU_ReadMag(&magnetic_field)){
            mag_valid = true;

            const float dt_mag = timer_dt_s(now_us, &last_mag_us, 0.0125f);

            Estimator_UpdateMag(&magnetic_field, dt_mag);

            data.mag_x_meas = magnetic_field.x;
            data.mag_y_meas = magnetic_field.y;
            data.mag_z_meas = magnetic_field.z;
        }
    }

    if (IMU_BaroDataReady()){
        if (IMU_ReadBaro(&barometer)){
            baro_valid = true;

            const float dt_baro = timer_dt_s(now_us, &last_baro_us, 0.040f);

            Estimator_UpdateBaro(&barometer, dt_baro);

            data.baro_pressure_meas = barometer.pressure;
        }
    }

    if (IMU_MotionDataReady()){
        if (IMU_ReadMotion(&motion)){
            motion_valid = true;

            const float dt_motion = timer_dt_s(now_us, &last_motion_us, 0.0024f);

            Estimator_UpdateMotion(&motion, dt_motion);

            if (Safety_Update(Estimator_GetState(), armed, controller_active, dt_motion, now, &tricopter_arm_state)){
                // Safety changed the actual arm state,
                // so update the local state immediately.
                armed = false;
                controller_active = false;

                Estimator_SetArmed(false);
                Controller_SetArmed(false);
            }

            const DShot_Rotor_t rotor_id[DSHOT_ROTOR_COUNT] = { DSHOT_ROTOR_1, DSHOT_ROTOR_2, DSHOT_ROTOR_3 };

            for (uint8_t i = 0U; i < DSHOT_ROTOR_COUNT; i++){
                esc[i] = ESCTelemetry_GetDataFormated(rotor_id[i]);

                rotor_feedback[i].omega_rad_s = rpm_to_rad_s(esc[i].rpm);

                rotor_feedback[i].valid = esc[i].valid;

                rotor_feedback[i].timestamp_ms = esc[i].last_update_ms;
            }

            Controller_Update(Estimator_GetState(), rotor_feedback, controller_active, dt_motion);

            const Estimator_State_t *est = Estimator_GetState();

            data.acc_x_meas = motion.acceleration.x;
            data.acc_y_meas = motion.acceleration.y;
            data.acc_z_meas = motion.acceleration.z;

            data.gyro_x_meas = motion.angular_rate.x;
            data.gyro_y_meas = motion.angular_rate.y;
            data.gyro_z_meas = motion.angular_rate.z;

            data.rotor_1_speed_meas = esc[0].rpm;
            data.rotor_2_speed_meas = esc[1].rpm;
            data.rotor_3_speed_meas = esc[2].rpm;

            data.battery_voltage = get_battery_voltage(esc[0].valid ? esc[0].voltage_V : 0.0f, Battery_ReadVoltage());

            data.esc_current = esc[0].valid ? esc[0].current_A : 0.0f;

            data.pos_x_est = est->x;
            data.pos_y_est = est->y;
            data.pos_z_est = est->z;

            data.roll_est = est->roll;
            data.pitch_est = est->pitch;
            data.yaw_est = est->yaw;

            data.vel_x_est = est->vx;
            data.vel_y_est = est->vy;
            data.vel_z_est = est->vz;

            data.p_est = est->p;
            data.q_est = est->q;
            data.r_est = est->r;

            record_sample = true;
        }
    }

    /* ============================================================
     * 4. CONTROL MODE
     * ============================================================ */

    commanded_percent[0] = 0.0f;
    commanded_percent[1] = 0.0f;
    commanded_percent[2] = 0.0f;

    switch (tricopter_mode){

        case TRICOPTER_MODE_STANDBY:{
            throttle[0] = 0U;
            throttle[1] = 0U;
            throttle[2] = 0U;
            servo_angle = 0.0f;
            break;
        }

        case TRICOPTER_MODE_OPEN_LOOP:{
            if (armed){
                commanded_percent[0] = actuator_cmd->rotor_percent[0];
                commanded_percent[1] = actuator_cmd->rotor_percent[1];
                commanded_percent[2] = actuator_cmd->rotor_percent[2];

                throttle[0] = throttle_percent_to_dshot(commanded_percent[0]);

                throttle[1] = throttle_percent_to_dshot(commanded_percent[1]);

                throttle[2] = throttle_percent_to_dshot(commanded_percent[2]);

                servo_angle = actuator_cmd->servo_angle_rad;
            }
            else{
                throttle[0] = 0U;
                throttle[1] = 0U;
                throttle[2] = 0U;
                servo_angle = 0.0f;
            }

            break;
        }

        case TRICOPTER_MODE_CLOSED_LOOP_1:{
            const Controller_Output_t *ctrl = Controller_GetOutput();

            if (armed && ctrl->valid){
                for (uint8_t i = 0U; i < DSHOT_ROTOR_COUNT; i++){
                    commanded_percent[i] = ctrl->rotor_percent[i];

                    throttle[i] = throttle_percent_to_dshot(commanded_percent[i]);
                }

                servo_angle = ctrl->servo_angle_rad;
            }
            else{
                throttle[0] = 0U;
                throttle[1] = 0U;
                throttle[2] = 0U;
                servo_angle = 0.0f;
            }

            break;
        }

        case TRICOPTER_MODE_CLOSED_LOOP_2:{
            // Reserved for later controller.
            throttle[0] = 0U;
            throttle[1] = 0U;
            throttle[2] = 0U;
            servo_angle = 0.0f;
            break;
        }

        default:{
            tricopter_mode = TRICOPTER_MODE_STANDBY;

            tricopter_arm_state = TRICOPTER_DISARMED;

            Controller_SetArmed(false);
            Estimator_SetArmed(false);

            throttle[0] = 0U;
            throttle[1] = 0U;
            throttle[2] = 0U;
            servo_angle = 0.0f;
            break;
        }
    }

    /* ============================================================
     * 5. FINAL ARMING SAFETY GATE
     * ============================================================ */
    if (tricopter_arm_state != TRICOPTER_ARMED){
        throttle[0] = 0U;
        throttle[1] = 0U;
        throttle[2] = 0U;

        commanded_percent[0] = 0.0f;
        commanded_percent[1] = 0.0f;
        commanded_percent[2] = 0.0f;

        servo_angle = 0.0f;
    }

    // Record after controller/mode selection, so sensor/estimator values and
    // actuator commands belong to the same control cycle.
    if (record_sample){
        data.rotor_1_speed_cmd = commanded_percent[0];
        data.rotor_2_speed_cmd = commanded_percent[1];
        data.rotor_3_speed_cmd = commanded_percent[2];

        data.servo_angle_cmd = servo_angle;

        data.fc_mode = tricopter_mode;

        Data_RecordSample(&data);
        record_sample = false;
    }

    /* ============================================================
     * 6. ACTUATOR OUTPUT
     * ============================================================ */
    if ((now - last_dshot) >= 2U){
        last_dshot = now;

        DShot_Rotor_t telemetry_rotor = DSHOT_ROTOR_NONE;

        // KISS/AM32 serial telemetry can return one motor at a time
        // Rotate 1 -> 2 -> 3 so all three speed PI loops receive feedback
        if (((now - last_telemetry_request) >= 2U) && !ESCTelemetry_IsPending()){
            const DShot_Rotor_t requested = telemetry_request_next;

            if (ESCTelemetry_StartReceive(requested)){
                telemetry_rotor = requested;

                telemetry_request_next = next_telemetry_rotor(requested);

                last_telemetry_request = now;
            }
        }

        if (!DShot_Send(throttle, telemetry_rotor)){
            if (telemetry_rotor != DSHOT_ROTOR_NONE){
                ESCTelemetry_CancelReceive();
            }
        }
    }

    Servo_SetAngle(servo_angle);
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  hi2c1.Init.ClockSpeed = 400000;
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
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 299;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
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
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 89;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 89;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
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
  sConfigOC.Pulse = 1500;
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
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 115200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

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
  huart2.Init.BaudRate = 115200;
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
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 1000000;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
  /* DMA1_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
  /* DMA2_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream5_IRQn);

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
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CMD_ACK_GPIO_Port, CMD_ACK_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : KILL_SWITCH_Pin */
  GPIO_InitStruct.Pin = KILL_SWITCH_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(KILL_SWITCH_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : CMD_ACK_Pin */
  GPIO_InitStruct.Pin = CMD_ACK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(CMD_ACK_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

int __io_putchar(int ch){
    uint8_t c = (uint8_t)ch;

    HAL_UART_Transmit(&huart2, &c, 1, HAL_MAX_DELAY);

    return ch;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
    if(htim->Instance == TIM1){
        DShot_TransmissionComplete();
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart){
    Data_OnUartTxComplete(huart);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
    ESCTelemetry_UART_RxCpltCallback(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart){
    UART_RX_UART_ErrorCallback(huart);
    Data_OnUartError(huart);
    ESCTelemetry_UART_ErrorCallback(huart);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
    if (GPIO_Pin == KILL_SWITCH_Pin){
        KillSwitch_Trigger();
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  // User can add his own implementation to report the HAL error return state
  __disable_irq();
  while (1){
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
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
  // User can add his own implementation to report the file name and line number,
  // ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line)
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
