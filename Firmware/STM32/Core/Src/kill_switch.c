#include "kill_switch.h"
#include "dshot.h"

extern TIM_HandleTypeDef htim3;

static volatile bool kill_active = false;


void KillSwitch_Init(void){
    if (HAL_GPIO_ReadPin(KILL_SWITCH_GPIO_Port, KILL_SWITCH_Pin) == GPIO_PIN_RESET){
        kill_active = true;
    }
}


void KillSwitch_Trigger(void){
    kill_active = true;
}


void KillSwitch_Process(void){
    if (!kill_active){
        return;
    }

    uint16_t kill_throttle[DSHOT_ROTOR_COUNT] = {0U, 0U, 0U};

    // Disable servo PWM
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);

    // Exit main loop, keep rotors disarmed
    while (1){
        static uint32_t last_dshot = 0U;
        uint32_t now = HAL_GetTick();

        if ((now - last_dshot) >= 2U){
            last_dshot = now;
            DShot_Send(kill_throttle, DSHOT_ROTOR_NONE);
        }
    }
}
