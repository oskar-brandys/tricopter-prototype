#include "dshot.h"

volatile uint32_t dshot_send_count = 0U;		// debug
volatile uint32_t dshot_complete_count = 0U;	// debug

extern TIM_HandleTypeDef htim1;

#define DSHOT_FRAME_SIZE			16U
#define DSHOT_BUFFER_SIZE			18U		//	16 frame bits and two 0 bits for frame separation

#define DSHOT_ARMING_TIME_MS       	2000U	// 1 second required by documentation
#define DSHOT_ARMING_PERIOD_MS      2U

// Values for DShot600 with 180MHz timer
#define DSHOT_T0H_TICKS		113U	//	0.625us per bit => 112.5 clock ticks ~ 113 clock ticks
#define DSHOT_T1H_TICKS		225U	//	1.25us per bit => 225 clock ticks

static uint16_t dshot_buffer[DSHOT_BUFFER_SIZE][DSHOT_ROTOR_COUNT];	// Table for PWM values for one frame on three channels
static volatile bool dshot_busy = false;

// Helper functions

static uint16_t DShot_LimitThrottle(uint16_t throttle){
    if(throttle == 0U){	// For arming purposes
        return 0U;
    }
    if(throttle < DSHOT_MIN_THROTTLE){
        return DSHOT_MIN_THROTTLE;
    }
    if(throttle > DSHOT_MAX_THROTTLE){
        return DSHOT_MAX_THROTTLE;
    }
    return throttle;
}

static uint16_t DShot_CreatePacket(uint16_t throttle, bool receive_telemetry){
	throttle = DShot_LimitThrottle(throttle);
	uint16_t payload = (throttle << 1) | (receive_telemetry ? 1U: 0U);
	uint16_t crc = (payload ^ (payload >> 4) ^ (payload >> 8)) & 0x0F;	// CRC defined by documentation of DShot
	return (payload << 4) | crc;
}

static void DShot_FillBuffer(uint16_t packet, uint8_t rotor){
	for(uint8_t i = 0;i<DSHOT_FRAME_SIZE;i++){
		if(packet & (1U << (15-i))){
			dshot_buffer[i][rotor] = DSHOT_T1H_TICKS;
		}
		else{
			dshot_buffer[i][rotor] = DSHOT_T0H_TICKS;
		}
	}
	dshot_buffer[16][rotor] = 0U;
	dshot_buffer[17][rotor] = 0U;
}

bool DShot_Send(uint16_t throttle[DSHOT_ROTOR_COUNT], DShot_Rotor_t telemetry_rotor){
	if(dshot_busy){
		return false;
	}

	for(uint8_t i=0;i<DSHOT_ROTOR_COUNT;i++){
		bool receive_telemetry = (i==telemetry_rotor);
		uint16_t packet = DShot_CreatePacket(throttle[i], receive_telemetry);
		DShot_FillBuffer(packet, i);
	}

	// Stopping counter before sending new DShot frame
	CLEAR_BIT(htim1.Instance->CR1, TIM_CR1_CEN);
	__HAL_TIM_SET_COUNTER(&htim1, 0U);

	// Keeping outputs low initially
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);

	dshot_busy = true;

	// Starting DMA
	if(HAL_TIM_DMABurst_MultiWriteStart(&htim1, TIM_DMABASE_CCR1, TIM_DMA_UPDATE, (uint32_t *)&dshot_buffer[0][0],
			TIM_DMABURSTLENGTH_3TRANSFERS, DSHOT_BUFFER_SIZE * DSHOT_ROTOR_COUNT) != HAL_OK){
	    dshot_busy = false;
	    return false;
	}

	dshot_send_count++;

	// Starting timer
	__HAL_TIM_ENABLE(&htim1);

	return true;

}

// Header functions

void DShot_Init(void){
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);

    CLEAR_BIT(htim1.Instance->CR1, TIM_CR1_CEN);
    __HAL_TIM_SET_COUNTER(&htim1, 0U);

    dshot_busy = false;

    // Arming sequence

    uint16_t zero_throttle[DSHOT_ROTOR_COUNT] = {0U, 0U, 0U};
    uint32_t arming_start = HAL_GetTick();

    while((HAL_GetTick() - arming_start) < DSHOT_ARMING_TIME_MS){
        DShot_Send(zero_throttle, DSHOT_ROTOR_NONE);
        HAL_Delay(DSHOT_ARMING_PERIOD_MS);
    }
}

void DShot_TransmissionComplete(void){
    CLEAR_BIT(htim1.Instance->CR1, TIM_CR1_CEN);
    HAL_TIM_DMABurst_WriteStop(&htim1, TIM_DMA_UPDATE);

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COUNTER(&htim1, 0U);

    dshot_busy = false;
    dshot_complete_count++;
}

void DShot_ReleaseBootloader(void){
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    HAL_GPIO_WritePin(GPIOA, ESC_DSHOT_M1_Pin | ESC_DSHOT_M2_Pin | ESC_DSHOT_M3_Pin, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin = ESC_DSHOT_M1_Pin | ESC_DSHOT_M2_Pin | ESC_DSHOT_M3_Pin;

    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;

    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    HAL_Delay(50);

    // Restore TIM1 alternate function
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;

    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}
