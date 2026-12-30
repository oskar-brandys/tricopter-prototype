#include "voltage_divider.h"

extern ADC_HandleTypeDef hadc1;

#define ACC_R_TOP      200000.0f
#define ACC_R_BOTTOM    22000.0f

#define ADC_REFERENCE_VOLTAGE  3.3f
#define ADC_MAX_VALUE          4095.0f

float Battery_ReadVoltage(void){
    HAL_ADC_Start(&hadc1);

    if(HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK){
        HAL_ADC_Stop(&hadc1);
        return 0.0f;
    }

    uint32_t raw = HAL_ADC_GetValue(&hadc1);

    HAL_ADC_Stop(&hadc1);

    float adc_voltage = ((float)raw / ADC_MAX_VALUE) * ADC_REFERENCE_VOLTAGE;

    float battery_voltage = adc_voltage * ((ACC_R_TOP + ACC_R_BOTTOM) / ACC_R_BOTTOM);

    return battery_voltage;
}
