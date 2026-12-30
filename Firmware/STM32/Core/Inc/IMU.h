#ifndef IMU_H_
#define IMU_H_

/*
 * IMU contains 3 sensors:
 * - LSM6DSO (3D accelerometer and 3D gyroscope),
 * - LIS3MDL (3-axis magnetometer)
 * - LPS22DF (barometer)
 *
 * All sensors connected to I2C bus, have seperate addresses and can be requested for measurements
 * independently.
 */

#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx_hal.h"

extern I2C_HandleTypeDef hi2c1;

#define IMU_I2C_HANDLE			hi2c1
#define IMU_I2C_TIMEOUT_MS		100U

#define LSM6DSO_ADDR			(0x6B << 1)
#define LIS3MDL_ADDR			(0x1E << 1)
#define LPS22DF_ADDR			(0x5D << 1)


/*
 * LSM6DSO - ACCELEROMETER
 * Full-scale configuration register - CTRL1_XL[7:4]
 * Available values:
 *
 *  00 -> +/- 2 g	sensitivity = 0.061 mg/LSB
 *  10 -> +/- 4 g	sensitivity = 0.122 mg/LSB
 *  11 -> +/- 8 g	sensitivity = 0.244 mg/LSB
 *  01 -> +/-16 g	sensitivity = 0.488 mg/LSB
 *
 * Current selection: +/-8 g
 */

#define IMU_ACC_FS_2G			0x00U
#define IMU_ACC_FS_16G			0x01U
#define IMU_ACC_FS_4G			0x02U
#define IMU_ACC_FS_8G			0x03U

#define IMU_ACC_FS				IMU_ACC_FS_8G

#if IMU_ACC_FS == IMU_ACC_FS_2G
    #define IMU_ACC_SENSITIVITY_MG_LSB    0.061f
#elif IMU_ACC_FS == IMU_ACC_FS_4G
    #define IMU_ACC_SENSITIVITY_MG_LSB    0.122f
#elif IMU_ACC_FS == IMU_ACC_FS_8G
    #define IMU_ACC_SENSITIVITY_MG_LSB    0.244f
#elif IMU_ACC_FS == IMU_ACC_FS_16G
    #define IMU_ACC_SENSITIVITY_MG_LSB    0.488f
#else
    #error "Wrong full-scale config (acc)."
#endif


/*
 * ODR configuration register - CTRL1_XL[3:2]
 * Available values:
 *
 * 0000 -> power-down
 * 0001 -> 12.5 Hz
 * 0010 -> 26 Hz
 * 0011 -> 52 Hz
 * 0100 -> 104 Hz
 * 0101 -> 208 Hz
 * 0110 -> 416 Hz
 * 0111 -> 833 Hz
 * 1000 -> 1.66 kHz
 * 1001 -> 3.33 kHz
 * 1010 -> 6.66 kHz
 * 1011 -> 1.6 Hz in low-power mode
 *
 * Current selection: 416 Hz
 */

#define IMU_ACC_ODR_POWER_DOWN  0x00U
#define IMU_ACC_ODR_12_5HZ      0x01U
#define IMU_ACC_ODR_26HZ        0x02U
#define IMU_ACC_ODR_52HZ        0x03U
#define IMU_ACC_ODR_104HZ       0x04U
#define IMU_ACC_ODR_208HZ       0x05U
#define IMU_ACC_ODR_416HZ       0x06U
#define IMU_ACC_ODR_833HZ       0x07U
#define IMU_ACC_ODR_1660HZ      0x08U
#define IMU_ACC_ODR_3330HZ      0x09U
#define IMU_ACC_ODR_6660HZ      0x0AU

#define IMU_ACC_ODR             IMU_ACC_ODR_416HZ

/*
 * LSM6DSO - ACCELEROMETER
 * Full-scale configuration register - CTRL2_G[3:2]
 * Available values:
 *
 *  00 -> +/-250 dps
 *  01 -> +/-500 dps
 *  10 -> +/-1000 dps
 *  11 -> +/-2000 dps
 *
 * +/-125 dps is selected using the separate FS_125 bit.
 *
 * Current selection: +/-2000 dps
 */

#define IMU_GYRO_FS_250DPS      0x00U
#define IMU_GYRO_FS_500DPS      0x01U
#define IMU_GYRO_FS_1000DPS     0x02U
#define IMU_GYRO_FS_2000DPS     0x03U

#define IMU_GYRO_FS             IMU_GYRO_FS_2000DPS

#if IMU_GYRO_FS == IMU_GYRO_FS_250DPS
    #define IMU_GYRO_SENSITIVITY_MDPS_LSB    8.75f
#elif IMU_GYRO_FS == IMU_GYRO_FS_500DPS
    #define IMU_GYRO_SENSITIVITY_MDPS_LSB    17.50f
#elif IMU_GYRO_FS == IMU_GYRO_FS_1000DPS
    #define IMU_GYRO_SENSITIVITY_MDPS_LSB    35.0f
#elif IMU_GYRO_FS == IMU_GYRO_FS_2000DPS
    #define IMU_GYRO_SENSITIVITY_MDPS_LSB    70.0f
#else
    #error "Wrong full-scale config (gyro)."
#endif


/*
 * ODR configuration register - CTRL2_G[7:4]
 * Available values:
 *
 * 0000 -> power-down
 * 0001 -> 12.5 Hz
 * 0010 -> 26 Hz
 * 0011 -> 52 Hz
 * 0100 -> 104 Hz
 * 0101 -> 208 Hz
 * 0110 -> 416 Hz
 * 0111 -> 833 Hz
 * 1000 -> 1.66 kHz
 * 1001 -> 3.33 kHz
 * 1010 -> 6.66 kHz
 *
 * Current selection: 416 Hz
 */

#define IMU_GYRO_ODR_POWER_DOWN 0x00U
#define IMU_GYRO_ODR_12_5HZ     0x01U
#define IMU_GYRO_ODR_26HZ       0x02U
#define IMU_GYRO_ODR_52HZ       0x03U
#define IMU_GYRO_ODR_104HZ      0x04U
#define IMU_GYRO_ODR_208HZ      0x05U
#define IMU_GYRO_ODR_416HZ      0x06U
#define IMU_GYRO_ODR_833HZ      0x07U
#define IMU_GYRO_ODR_1660HZ     0x08U
#define IMU_GYRO_ODR_3330HZ     0x09U
#define IMU_GYRO_ODR_6660HZ     0x0AU

#define IMU_GYRO_ODR            IMU_GYRO_ODR_416HZ

/*
 * LIS3MDL - MAGNETOMETER
 * Full-scale configuration register - CTRL_REG2[6:5]
 * Available values:
 *
 * 00 -> +/-4 gauss   6842 LSB/gauss
 * 01 -> +/-8 gauss   3421 LSB/gauss
 * 10 -> +/-12 gauss  2281 LSB/gauss
 * 11 -> +/-16 gauss  1711 LSB/gauss
 *
 * Current selection: +/-4 gauss
 */

#define IMU_MAG_FS_4GAUSS       0x00U
#define IMU_MAG_FS_8GAUSS       0x01U
#define IMU_MAG_FS_12GAUSS      0x02U
#define IMU_MAG_FS_16GAUSS      0x03U

#define IMU_MAG_FS              IMU_MAG_FS_4GAUSS


#if IMU_MAG_FS == IMU_MAG_FS_4GAUSS
    #define IMU_MAG_SENSITIVITY_LSB_GAUSS   6842.0f
#elif IMU_MAG_FS == IMU_MAG_FS_8GAUSS
    #define IMU_MAG_SENSITIVITY_LSB_GAUSS   3421.0f
#elif IMU_MAG_FS == IMU_MAG_FS_12GAUSS
    #define IMU_MAG_SENSITIVITY_LSB_GAUSS   2281.0f
#elif IMU_MAG_FS == IMU_MAG_FS_16GAUSS
    #define IMU_MAG_SENSITIVITY_LSB_GAUSS   1711.0f
#else
    #error "Wrong full-scale config (mag)."
#endif


/*
 * Magnetometer X/Y operating mode configuration register - CTRL_REG1[6:5]:
 *
 * 00 -> low power
 * 01 -> medium performance
 * 10 -> high performance
 * 11 -> ultra-high performance
 *
 * Current selection: high performance
 */

#define IMU_MAG_MODE_LOW_POWER          0x00U
#define IMU_MAG_MODE_MEDIUM_PERFORMANCE 0x01U
#define IMU_MAG_MODE_HIGH_PERFORMANCE   0x02U
#define IMU_MAG_MODE_ULTRA_HIGH         0x03U

#define IMU_MAG_MODE                    IMU_MAG_MODE_HIGH_PERFORMANCE


/*
 *
 * ODR configuration register - CTRL_REG1[4:2]
 *
 * 000 -> 0.625 Hz
 * 001 -> 1.25 Hz
 * 010 -> 2.5 Hz
 * 011 -> 5 Hz
 * 100 -> 10 Hz
 * 101 -> 20 Hz
 * 110 -> 40 Hz
 * 111 -> 80 Hz
 *
 * Current selection: 80 Hz
 */

#define IMU_MAG_ODR_0_625HZ     0x00U
#define IMU_MAG_ODR_1_25HZ      0x01U
#define IMU_MAG_ODR_2_5HZ       0x02U
#define IMU_MAG_ODR_5HZ         0x03U
#define IMU_MAG_ODR_10HZ        0x04U
#define IMU_MAG_ODR_20HZ        0x05U
#define IMU_MAG_ODR_40HZ        0x06U
#define IMU_MAG_ODR_80HZ        0x07U

#define IMU_MAG_ODR             IMU_MAG_ODR_80HZ


/*
* LPS22DF - BAROMETER
*/

/*
 * ODR configuration register - CTRL_REG1[6:3]
 *
 * 0000 -> power-down / one-shot
 * 0001 -> 1 Hz
 * 0010 -> 4 Hz
 * 0011 -> 10 Hz
 * 0100 -> 25 Hz
 * 0101 -> 50 Hz
 * 0110 -> 75 Hz
 * 0111 -> 100 Hz
 * 1xxx -> 200 Hz
 *
 * Current selection: 25 Hz
 */

#define IMU_BARO_ODR_POWER_DOWN 0x00U
#define IMU_BARO_ODR_1HZ        0x01U
#define IMU_BARO_ODR_4HZ        0x02U
#define IMU_BARO_ODR_10HZ       0x03U
#define IMU_BARO_ODR_25HZ       0x04U
#define IMU_BARO_ODR_50HZ       0x05U
#define IMU_BARO_ODR_75HZ       0x06U
#define IMU_BARO_ODR_100HZ      0x07U
#define IMU_BARO_ODR_200HZ      0x08U

#define IMU_BARO_ODR            IMU_BARO_ODR_25HZ


/*
 * Averaging register - CTRL_REG1 AVG[2:0]
 *
 * 000 ->   4 samples
 * 001 ->   8 samples
 * 010 ->  16 samples
 * 011 ->  32 samples
 * 100 ->  64 samples
 * 101 -> 128 samples
 * 110 -> reserved
 * 111 -> 512 samples
 *
 * Current selection: 512
 *
 * 512-sample averaging limits maximum ODR to 25 Hz.
 */

#define IMU_BARO_AVG_4          0x00U
#define IMU_BARO_AVG_8          0x01U
#define IMU_BARO_AVG_16         0x02U
#define IMU_BARO_AVG_32         0x03U
#define IMU_BARO_AVG_64         0x04U
#define IMU_BARO_AVG_128        0x05U
#define IMU_BARO_AVG_512        0x07U

#define IMU_BARO_AVG            IMU_BARO_AVG_512


/*
 * Barometer sensitivity is fixed:
 *
 * 4096 LSB/hPa
 *
 * Temperature sensitivity:
 *
 * 100 LSB/degC
 */

#define IMU_BARO_PRESSURE_SENSITIVITY   4096.0f
#define IMU_BARO_TEMP_SENSITIVITY       100.0f

/*
 * DATA TYPES
 */

typedef struct
{
    float x;
    float y;
    float z;
} IMU_Vectors;


typedef struct
{
    IMU_Vectors acceleration;     		// [m/s^2]
    IMU_Vectors angular_rate;     		// [rad/s]
} IMU_MotionData_t;


typedef struct
{
    float pressure;				// [hPa]
    float temperature;			// [degC]
} IMU_BaroData_t;

/*
 * FUNCTIONS
 */

bool IMU_Init(void);

bool IMU_ReadAccel(IMU_Vectors *acceleration);
bool IMU_ReadGyro(IMU_Vectors *angular_rate);
bool IMU_ReadMotion(IMU_MotionData_t *motion);

bool IMU_ReadMag(IMU_Vectors *magnetic_field);

bool IMU_ReadBaro(IMU_BaroData_t *barometer);

bool IMU_MotionDataReady(void);
bool IMU_MagDataReady(void);
bool IMU_BaroDataReady(void);

#endif
