#ifndef UART_TX_H
#define UART_TX_H

#include "stm32f4xx_hal.h"

#include <stdint.h>
#include <stdbool.h>

/*
 * UART communication between STM and ESP. Half-buffering implemented with buffer size of
 * DATA_TX_BUFFER_SIZE (x2). Sample package is defined by a data mask, flagging data that
 * is intended for transfer. While transferred, it simultaneously aids in identifying
 * the data on receiver's end.
 */

#define DATA_TX_BUFFER_SIZE       2048U

// Number of samples per UART transmission from DMA

#define DATA_SAMPLES_PER_BLOCK 10U

/*
 * Data Mask structure:
 *
 * 0  - 14	-	Sensors
 * 15 - 15	- 	Reserved for potential sensorsb
 * 16 - 27	-	Estimator outputs
 * 28 - 31	-	Reserved for additional estimates
 * 32 - 39	-	System commands
 * 40 - 47	-	Controller parameters
 * 48 - 63	-	Reserved
 */

typedef uint64_t DataMask;

// SENSORS' MEASUREMENTS

// Accelerometer

#define DATA_ACC_X_MEAS             (1ULL << 0)
#define DATA_ACC_Y_MEAS             (1ULL << 1)
#define DATA_ACC_Z_MEAS             (1ULL << 2)

// Gyroscope

#define DATA_GYRO_X_MEAS            (1ULL << 3)
#define DATA_GYRO_Y_MEAS            (1ULL << 4)
#define DATA_GYRO_Z_MEAS            (1ULL << 5)

// Magnetometer

#define DATA_MAG_X_MEAS             (1ULL << 6)
#define DATA_MAG_Y_MEAS             (1ULL << 7)
#define DATA_MAG_Z_MEAS             (1ULL << 8)

// Barometer

#define DATA_BARO_PRESSURE_MEAS     (1ULL << 9)

// Rotors' eRPM

#define DATA_ROTOR_1_SPEED_MEAS     (1ULL << 10)
#define DATA_ROTOR_2_SPEED_MEAS     (1ULL << 11)
#define DATA_ROTOR_3_SPEED_MEAS     (1ULL << 12)

// Battery voltage (from voltage divider: V_supply -> 200kOhm -> MEAS -> 22kOhm -> GND)

#define DATA_BATTERY_VOLTAGE        (1ULL << 13)
#define DATA_ESC_CURRENT	        (1ULL << 14)


// ESTIMATOR OUTPUTS

// Position estimate

#define DATA_POS_X_EST              (1ULL << 16)
#define DATA_POS_Y_EST              (1ULL << 17)
#define DATA_POS_Z_EST              (1ULL << 18)

// Attitude estimate

#define DATA_ROLL_EST               (1ULL << 19)
#define DATA_PITCH_EST              (1ULL << 20)
#define DATA_YAW_EST                (1ULL << 21)

// Velocity estimate

#define DATA_VEL_X_EST              (1ULL << 22)
#define DATA_VEL_Y_EST              (1ULL << 23)
#define DATA_VEL_Z_EST              (1ULL << 24)

// Angular rates estimate

#define DATA_P_EST                  (1ULL << 25)
#define DATA_Q_EST                  (1ULL << 26)
#define DATA_R_EST                  (1ULL << 27)


// CONTROL VALUES

#define DATA_SERVO_ANGLE_CMD        (1ULL << 32)

#define DATA_ROTOR_1_SPEED_CMD      (1ULL << 33)
#define DATA_ROTOR_2_SPEED_CMD      (1ULL << 34)
#define DATA_ROTOR_3_SPEED_CMD      (1ULL << 35)


// CONTROLLER PARAMETERS

#define DATA_FC_MODE                (1ULL << 40)

#define DATA_FC_P_POS               (1ULL << 41)
#define DATA_FC_D_POS               (1ULL << 42)

#define DATA_FC_P_ATT               (1ULL << 43)
#define DATA_FC_D_ATT               (1ULL << 44)


// WHOLE STRUCTURE

#define DATA_ALL (                          \
      DATA_ACC_X_MEAS                       \
    | DATA_ACC_Y_MEAS                       \
    | DATA_ACC_Z_MEAS                       \
    | DATA_GYRO_X_MEAS                      \
    | DATA_GYRO_Y_MEAS                      \
    | DATA_GYRO_Z_MEAS                      \
    | DATA_MAG_X_MEAS                       \
    | DATA_MAG_Y_MEAS                       \
    | DATA_MAG_Z_MEAS                       \
    | DATA_BARO_PRESSURE_MEAS               \
    | DATA_ROTOR_1_SPEED_MEAS               \
    | DATA_ROTOR_2_SPEED_MEAS               \
    | DATA_ROTOR_3_SPEED_MEAS               \
    | DATA_BATTERY_VOLTAGE                  \
	| DATA_ESC_CURRENT						\
    | DATA_POS_X_EST                        \
    | DATA_POS_Y_EST                        \
    | DATA_POS_Z_EST                        \
    | DATA_ROLL_EST                         \
    | DATA_PITCH_EST                        \
    | DATA_YAW_EST                          \
    | DATA_VEL_X_EST                        \
    | DATA_VEL_Y_EST                        \
    | DATA_VEL_Z_EST                        \
    | DATA_P_EST                            \
    | DATA_Q_EST                            \
    | DATA_R_EST                            \
    | DATA_SERVO_ANGLE_CMD                  \
    | DATA_ROTOR_1_SPEED_CMD                \
    | DATA_ROTOR_2_SPEED_CMD                \
    | DATA_ROTOR_3_SPEED_CMD                \
    | DATA_FC_MODE                          \
    | DATA_FC_P_POS                         \
    | DATA_FC_D_POS                         \
    | DATA_FC_P_ATT                         \
    | DATA_FC_D_ATT                         \
)

#define DATA_DEFAULT_MASK DATA_ALL


typedef struct
{
    // Acc [m/s^2]

    float acc_x_meas;
    float acc_y_meas;
    float acc_z_meas;

    // Gyro [rad/s]

    float gyro_x_meas;
    float gyro_y_meas;
    float gyro_z_meas;

    // Mag [uT]

    float mag_x_meas;
    float mag_y_meas;
    float mag_z_meas;

    // Baro [Pa]

    float baro_pressure_meas;

    // eRPM

    uint16_t rotor_1_speed_meas;
    uint16_t rotor_2_speed_meas;
    uint16_t rotor_3_speed_meas;

    // Batt voltage [V]

    float battery_voltage;

    // ESC current [A]

    float esc_current;

    // Pos [m]S

    float pos_x_est;
    float pos_y_est;
    float pos_z_est;

    // Att [rad]

    float roll_est;
    float pitch_est;
    float yaw_est;

    // Vel [m/s]

    float vel_x_est;
    float vel_y_est;
    float vel_z_est;

    // Ang rates [rad/s]

    float p_est;
    float q_est;
    float r_est;

    // CMD

    float servo_angle_cmd;

    float rotor_1_speed_cmd;
    float rotor_2_speed_cmd;
    float rotor_3_speed_cmd;

    // Controller

    uint8_t fc_mode;

    float fc_P_pos;
    float fc_D_pos;

    float fc_P_att;
    float fc_D_att;

} DataSample;


typedef struct
{
    uint32_t samples_recorded;

    uint32_t samples_transmitted;

    uint32_t samples_dropped;

    uint32_t blocks_transmitted;

    uint32_t blocks_dropped;

    uint32_t tx_errors;

} DataStats;


void Data_Init(UART_HandleTypeDef *huart);

void Data_SetMask(DataMask mask);

DataMask Data_GetMask(void);

bool Data_RecordSample(const DataSample *data);

bool Data_Flush(void);

bool Data_IsTxBusy(void);

void Data_OnUartTxComplete(UART_HandleTypeDef *huart);

void Data_OnUartError(UART_HandleTypeDef *huart);

DataStats Data_GetStats(void);

void Data_ResetStats(void);

uint64_t Data_GetTimestampUs(void);	// Resolution of 1ms for now

#endif
