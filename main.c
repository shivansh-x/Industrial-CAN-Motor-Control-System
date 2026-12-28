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
#include<stdio.h>
#include<string.h>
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
CAN_HandleTypeDef hcan1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
// MOTOR
uint32_t encoder_count=0;
uint32_t last_encoder_print=0;
uint16_t pwm_value=0;
float motor_rpm=0.0f;
uint32_t encoder_now=0;
uint32_t encoder_previous=0;
int32_t encoder_difference=0;
uint32_t last_rpm_time=0;
float target_rpm=100.f;
float error=0.0f;
float previous_error=0.0f;
float integral=0.0f;
 float Kp=3.0f;
 float Ki=4.0f;
 float Kd=0.05f;
 float pid_output=0.0f;
 int64_t total_encoder_counts=0;
// CONTROL MODE
 uint8_t motor_direction=0;
 uint8_t control_mode = 2;
 float target_position_deg=360.0f;
 float current_position_deg=0.0f;
 // position PID Gains
 float Kp_pos=2.0f;
 float Ki_pos=0.05f;
 float Kd_pos=0.15f;
 float pos_integral=0.0f;
 float pos_prev_error=0.0f;
 //UART SERIAL COMMOND
 uint8_t uart_rx_byte=0;
 char cmd_buffer[16];
 uint8_t cmd_index=0;


// MOTOR END
CAN_TxHeaderTypeDef TxHeader;

uint8_t TxData[8];
uint32_t TxMailbox;

uint8_t tx_count = 0;
uint32_t last_tx_time = 0;
CAN_RxHeaderTypeDef RxHeader;
uint8_t RxData[8];
volatile uint32_t can_rx_count = 0;
volatile uint32_t can_rx_id = 0;
uint32_t last_printed_count=0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_CAN1_Init(void);
/* USER CODE BEGIN PFP */
// motor decleration
void Motor_Forward(void);
void Motor_Reverse(void);
void Motor_Stop(void);
void PID_Controller(void);
void Motor_Forward(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
void UART_Print(char*message);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_CAN1_Init(void);
void SystemClock_Config(void);
void UART_Print(char *message);
void Process_Serial_Command(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint8_t position_done = 1;

void Process_Serial_Command(void)
{
    if (HAL_UART_Receive(&huart2, &uart_rx_byte, 1, 0) == HAL_OK)
    {
        if (uart_rx_byte == 'F' || uart_rx_byte == 'f')
        {
            motor_direction = 1;
            control_mode = 1;
            target_rpm = 100.0f;
            integral = 0.0f;
            UART_Print("\r\n>> RUNNING FORWARD (100 RPM)\r\n");
        }
        else if (uart_rx_byte == 'R' || uart_rx_byte == 'r')
        {
            motor_direction = 2;
            control_mode = 1;
            target_rpm = 100.0f;
            integral = 0.0f;
            UART_Print("\r\n>> RUNNING REVERSE (100 RPM)\r\n");
        }
        else if (uart_rx_byte == 'S' || uart_rx_byte == 's')
        {
            motor_direction = 0;
            position_done = 1;
            Motor_Stop();
            pwm_value = 0;
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
            UART_Print("\r\n>> MOTOR STOPPED\r\n");
        }
        else if (uart_rx_byte == 'Z' || uart_rx_byte == 'z')
        {
            target_position_deg = 0.0f;
            pos_integral = 0.0f;
            pos_prev_error = 0.0f;
            control_mode = 2;
            position_done = 0;

            if (total_encoder_counts > 15)       motor_direction = 2;
            else if (total_encoder_counts < -15) motor_direction = 1;
            else                                 position_done = 1;

            UART_Print("\r\n>> RETURNING TO HOME (0 DEG)...\r\n");
        }
        else if (uart_rx_byte >= '0' && uart_rx_byte <= '9')
        {
            if (cmd_index < 14) cmd_buffer[cmd_index++] = uart_rx_byte;
        }
        else if (uart_rx_byte == '\r' || uart_rx_byte == '\n')
        {
            if (cmd_index > 0)
            {
                cmd_buffer[cmd_index] = '\0';
                int deg = 0;
                sscanf(cmd_buffer, "%d", &deg);


                if (motor_direction == 0) motor_direction = 1;

                total_encoder_counts = 0;
                current_position_deg = 0.0f;
                pos_integral = 0.0f;
                pos_prev_error = 0.0f;
                control_mode = 2;
                position_done = 0;

                if (motor_direction == 2) target_position_deg = -(float)deg;
                else                      target_position_deg = (float)deg;

                char msg[50];
                snprintf(msg, sizeof(msg), "\r\n>> MOVING TO: %d DEG\r\n", (int)target_position_deg);
                UART_Print(msg);
                cmd_index = 0;
            }
        }
    }
}

void PID_Controller(void)
{
    if (motor_direction == 0)
    {
        Motor_Stop();
        pwm_value = 0;
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
        return;
    }

    if (control_mode == 1)
    {
        if (motor_direction == 1)      Motor_Forward();
        else if (motor_direction == 2) Motor_Reverse();

        float actual_speed = (motor_rpm < 0.0f) ? -motor_rpm : motor_rpm;
        error = target_rpm - actual_speed;

        integral += error * 0.05f;
        if (integral > 250.0f) integral = 250.0f;
        if (integral < 0.0f)   integral = 0.0f;

        float derivative = (error - previous_error) / 0.05f;
        pid_output = (Kp * error) + (Ki * integral) + (Kd * derivative);
        previous_error = error;

        if (pid_output < 0.0f)   pid_output = 0.0f;
        if (pid_output > 999.0f) pid_output = 999.0f;

        pwm_value = (uint16_t)pid_output;
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm_value);
    }
    else if (control_mode == 2)
    {
        if (position_done == 1)
        {
            Motor_Stop();
            pwm_value = 0;
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
            return;
        }

        current_position_deg = ((float)total_encoder_counts * 360.0f) / 1392.0f;
        float remaining_deg = 0.0f;
        if (motor_direction == 1)      remaining_deg = target_position_deg - current_position_deg;
        else if (motor_direction == 2) remaining_deg = current_position_deg - target_position_deg;

        if (remaining_deg <= 2.0f)
        {
            position_done = 1;
            pos_integral = 0.0f;
            pid_output = 0.0f;
            Motor_Stop();
            pwm_value = 0;
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
            return;
        }

        if (motor_direction == 1)      Motor_Forward();
        else if (motor_direction == 2) Motor_Reverse();

        pos_integral += remaining_deg * 0.05f;
        if (pos_integral > 200.0f) pos_integral = 200.0f;
        if (pos_integral < 0.0f)   pos_integral = 0.0f;

        float pos_derivative = (remaining_deg - pos_prev_error) / 0.05f;
        pid_output = (Kp_pos * remaining_deg) + (Ki_pos * pos_integral) + (Kd_pos * pos_derivative);
        pos_prev_error = remaining_deg;

        if (pid_output < 260.0f) pid_output = 260.0f;
        if (pid_output > 999.0f) pid_output = 999.0f;

        pwm_value = (uint16_t)pid_output;
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm_value);
    }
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
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  MX_CAN1_Init();
  /* USER CODE BEGIN 2 */
  // motor section stsrt
  HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_1);
  HAL_TIM_Encoder_Start(&htim2,TIM_CHANNEL_ALL);
  Motor_Forward();
  // motor section end
    CAN_FilterTypeDef sFilterConfig = {0};
    sFilterConfig.FilterBank = 0;
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    sFilterConfig.FilterIdHigh = 0x0000;
    sFilterConfig.FilterIdLow = 0x0000;
    sFilterConfig.FilterMaskIdHigh = 0x0000;
    sFilterConfig.FilterMaskIdLow = 0x0000;
    sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
    sFilterConfig.FilterActivation = ENABLE;
    sFilterConfig.SlaveStartFilterBank = 14;

    HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    TxHeader.StdId = 0x123;
    TxHeader.IDE = CAN_ID_STD;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.DLC = 8;
    TxHeader.TransmitGlobalTime = DISABLE;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  /* USER CODE BEGIN WHILE */
	  /* USER CODE BEGIN 3 */
	  // motor start
	  Process_Serial_Command();
	  if (HAL_GetTick() - last_rpm_time >= 50)
	        {
	            last_rpm_time = HAL_GetTick();
	            encoder_now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);


	            encoder_difference = (int16_t)((uint16_t)encoder_now - (uint16_t)encoder_previous);

	            encoder_previous = encoder_now;
	            total_encoder_counts += encoder_difference;

	            motor_rpm = ((float)encoder_difference * 1200.0f) / 1392.0f;
	            PID_Controller();
	        }


	        if (HAL_GetTick() - last_encoder_print >= 500)
	        {
	            last_encoder_print = HAL_GetTick();
	            encoder_count = __HAL_TIM_GET_COUNTER(&htim2);

	            int rpm_integer = (int)motor_rpm;
	            int pid_integer = (int)pid_output;
	            int rpm_decimal = (int)((motor_rpm - rpm_integer) * 100.0f);
	            if (rpm_decimal < 0) rpm_decimal = -rpm_decimal;

	            char buf[100];
	            int len = snprintf(buf, sizeof(buf), "ENCODER COUNT:%lu | MOTOR RPM: %d.%02d | PWM: %d | TOTAL COUNTS: %lu\r\n",
	                               (unsigned long)encoder_count, rpm_integer, rpm_decimal, pid_integer,(long)total_encoder_counts);
	            HAL_UART_Transmit(&huart2, (uint8_t*)buf, len, 100);
	        }
	        // motor end
	        if (HAL_GetTick() - last_tx_time >= 500)
	              {
	                  last_tx_time = HAL_GetTick();

	                  int16_t rpm_send  = (int16_t)motor_rpm;
	                  int16_t deg_send  = (int16_t)current_position_deg;
	                  uint16_t pwm_send = pwm_value;
	                  uint16_t cnt_send = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);

	                  TxData[0] = (rpm_send >> 8) & 0xFF;
	                  TxData[1] = rpm_send & 0xFF;
	                  TxData[2] = (deg_send >> 8) & 0xFF;
	                  TxData[3] = deg_send & 0xFF;
	                  TxData[4] = (pwm_send >> 8) & 0xFF;
	                  TxData[5] = pwm_send & 0xFF;
	                  TxData[6] = (cnt_send >> 8) & 0xFF;
	                  TxData[7] = cnt_send & 0xFF;

	                  if (HAL_CAN_AddTxMessage(&hcan1, &TxHeader, TxData, &TxMailbox) == HAL_OK)
	                  {
	                      UART_Print("STM32 TX QUEUED\r\n");
	                  }
	                  else
	                  {
	                      UART_Print("STM32 TX ERROR\r\n");
	                  }
	              }
	      if (can_rx_count != last_printed_count)
	      {
	    	last_printed_count=can_rx_count;
	        char buf[64];
	        uint32_t cnt = can_rx_count;
	        uint32_t id = can_rx_id;
	        int len = snprintf(buf, sizeof(buf), "CAN RX OK! count=%lu, ID=0x%lX\r\n",
	                           (unsigned long)cnt, (unsigned long)id);
	        HAL_UART_Transmit(&huart2, (uint8_t*)buf, (uint16_t)len, 100);
	      }
/* USER CODE END WHILE */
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 2;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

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
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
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
  htim3.Init.Prescaler = 15;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, MOTOR_IN1_Pin|MOTOR_IN2_Pin|MOTOR_STBY_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : MOTOR_IN1_Pin MOTOR_IN2_Pin MOTOR_STBY_Pin */
  GPIO_InitStruct.Pin = MOTOR_IN1_Pin|MOTOR_IN2_Pin|MOTOR_STBY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
// motor movement start
void Motor_Forward(void)
{
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_1,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_2,GPIO_PIN_SET);
}
void Motor_Reverse(void)
{
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_1,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_2,GPIO_PIN_SET);
}
void Motor_Stop(void)
{
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0| GPIO_PIN_1,GPIO_PIN_RESET);

}
// motor movement end
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan->Instance == CAN1)
  {
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
    {
      can_rx_id = RxHeader.StdId;
      can_rx_count++;
      if (RxHeader.StdId == 0x200 && RxHeader.DLC >= 1)
          {
            uint8_t cmd = RxData[0];
            if (cmd == 'F')      { motor_direction = 1; control_mode = 1; target_rpm = 100.0f; integral = 0.0f; }
            else if (cmd == 'R') { motor_direction = 2; control_mode = 1; target_rpm = 100.0f; integral = 0.0f; }
            else if (cmd == 'S') { motor_direction = 0; position_done = 1; Motor_Stop(); pwm_value = 0; __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0); }
            else if (cmd == 'Z') {
              target_position_deg = 0.0f; pos_integral = 0.0f; pos_prev_error = 0.0f; control_mode = 2; position_done = 0;
              if (total_encoder_counts > 15) motor_direction = 2;
              else if (total_encoder_counts < -15) motor_direction = 1;
              else position_done = 1;
            }
            else if (cmd == 'P' && RxHeader.DLC >= 4) {
              uint8_t dir = RxData[1];
              uint16_t deg = ((uint16_t)RxData[2] << 8) | RxData[3];
              motor_direction = (dir == 2) ? 2 : 1;
              total_encoder_counts = 0; current_position_deg = 0.0f; pos_integral = 0.0f; pos_prev_error = 0.0f;
              control_mode = 2; position_done = 0;
              target_position_deg = (motor_direction == 2) ? -(float)deg : (float)deg;
            }
          }
        }
  }
}
void UART_Print(char *message)
{
    HAL_UART_Transmit(&huart2,
                      (uint8_t *)message,
                      strlen(message),
                      100);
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
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
