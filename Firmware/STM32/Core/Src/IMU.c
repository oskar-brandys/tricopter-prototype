#include "IMU.h"
#define STANDARD_GRAVITY            9.80665f
#define DEG_TO_RAD                  0.01745329251994329577f
#define IMU_I2C_SCL_PORT                GPIOB
#define IMU_I2C_SCL_PIN                 GPIO_PIN_8
#define IMU_I2C_SDA_PORT                GPIOB
#define IMU_I2C_SDA_PIN                 GPIO_PIN_9
#define IMU_INIT_ATTEMPTS               3U
#define IMU_SENSOR_RESET_TIMEOUT_MS     100U
#define IMU_I2C_RECOVERY_DELAY_MS       1U
#define LIS3MDL_SOFT_RST             (1U << 2)
/*
* LSM6DSO REGISTERS
*/
#define LSM6DSO_WHO_AM_I            0x0FU
#define LSM6DSO_CTRL1_XL            0x10U
#define LSM6DSO_CTRL2_G             0x11U
#define LSM6DSO_CTRL3_C             0x12U
#define LSM6DSO_STATUS_REG          0x1EU
#define LSM6DSO_OUTX_L_G            0x22U
#define LSM6DSO_OUTX_L_A            0x28U
#define LSM6DSO_WHO_AM_I_VALUE      0x6CU
/* CTRL3_C bits */
#define LSM6DSO_BDU                 (1U << 6)
#define LSM6DSO_IF_INC              (1U << 2)
#define LSM6DSO_SW_RESET            (1U << 0)
/* STATUS_REG bits */
#define LSM6DSO_GDA                 (1U << 1)
#define LSM6DSO_XLDA                (1U << 0)

/*
* LIS3MDL REGISTERS
*/
#define LIS3MDL_WHO_AM_I            0x0FU
#define LIS3MDL_CTRL_REG1           0x20U
#define LIS3MDL_CTRL_REG2           0x21U
#define LIS3MDL_CTRL_REG3           0x22U
#define LIS3MDL_CTRL_REG4           0x23U
#define LIS3MDL_CTRL_REG5           0x24U
#define LIS3MDL_STATUS_REG          0x27U
#define LIS3MDL_OUT_X_L             0x28U
#define LIS3MDL_WHO_AM_I_VALUE      0x3DU
#define LIS3MDL_ZYXDA               (1U << 3)

/*
* LPS22DF REGISTERS
*/
#define LPS22DF_WHO_AM_I            0x0FU
#define LPS22DF_CTRL_REG1           0x10U
#define LPS22DF_CTRL_REG2           0x11U
#define LPS22DF_CTRL_REG3           0x12U
#define LPS22DF_STATUS              0x27U
#define LPS22DF_PRESS_OUT_XL        0x28U
#define LPS22DF_WHO_AM_I_VALUE      0xB4U
/* CTRL_REG2 */
#define LPS22DF_EN_LPFP             (1U << 4)
#define LPS22DF_BDU                 (1U << 3)
#define LPS22DF_SWRESET             (1U << 2)
/* CTRL_REG3 */
#define LPS22DF_IF_ADD_INC          (1U << 0)
/* STATUS */
#define LPS22DF_T_DA                (1U << 1)
#define LPS22DF_P_DA                (1U << 0)

/*
* FUNCTIONS
*/
// I2C
static bool IMU_WriteRegister(uint16_t device_address, uint8_t register_address, uint8_t value){
    return HAL_I2C_Mem_Write(&IMU_I2C_HANDLE, device_address, register_address, I2C_MEMADD_SIZE_8BIT, &value, 1U, IMU_I2C_TIMEOUT_MS) == HAL_OK;
}

static bool IMU_ReadRegister(uint16_t device_address, uint8_t register_address, uint8_t *value){
    return HAL_I2C_Mem_Read(&IMU_I2C_HANDLE, device_address, register_address, I2C_MEMADD_SIZE_8BIT, value, 1U, IMU_I2C_TIMEOUT_MS) == HAL_OK;
}

static bool IMU_ReadRegisters(uint16_t device_address, uint8_t start_register, uint8_t *data, uint16_t length){
    return HAL_I2C_Mem_Read(&IMU_I2C_HANDLE, device_address, start_register, I2C_MEMADD_SIZE_8BIT, data, length, IMU_I2C_TIMEOUT_MS) == HAL_OK;
}
/*
 * I2C / SENSOR RECOVERY HELPERS
 */
static bool IMU_WaitRegisterBitClear(uint16_t device_address, uint8_t register_address, uint8_t bit_mask, uint32_t timeout_ms){
    uint8_t reg;
    uint32_t start_time = HAL_GetTick();
    while ((HAL_GetTick() - start_time) < timeout_ms){
        if (!IMU_ReadRegister(device_address, register_address, &reg)){
            return false;
        }
        if ((reg & bit_mask) == 0U){
            return true;
        }
        HAL_Delay(1);
    }
    return false;
}
static bool IMU_I2C_RecoverBus(void){
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    /*
     * Forget whatever state the STM32 I2C peripheral was in.
     *
     * The AltIMU may still be powered and one of its three sensors may
     * still think an old transaction is in progress.
     */
    if (HAL_I2C_DeInit(&IMU_I2C_HANDLE) != HAL_OK){
        /*
         * Continue anyway. We are about to manually take control
         * of the pins and reset the peripheral.
         */
    }
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /*
     * Temporarily turn SCL and SDA into ordinary open-drain GPIOs.
     *
     * SET does not actively drive the line high in open-drain mode;
     * it releases the line and lets the I2C pull-up resistor raise it.
     */
    GPIO_InitStruct.Pin = IMU_I2C_SCL_PIN | IMU_I2C_SDA_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    /*
     * Release both lines.
     */
    HAL_GPIO_WritePin(IMU_I2C_SCL_PORT, IMU_I2C_SCL_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(IMU_I2C_SDA_PORT, IMU_I2C_SDA_PIN, GPIO_PIN_SET);
    HAL_Delay(IMU_I2C_RECOVERY_DELAY_MS);
    /*
     * If a sensor was interrupted while transmitting a byte,
     * it may be holding SDA LOW and waiting for further SCL pulses.
     *
     * Provide up to 9 clocks. This is enough to complete one
     * unfinished I2C byte.
     *
     * It does not matter which AltIMU sensor caused the problem:
     * LSM6DSO, LIS3MDL and LPS22DF all see these clocks because they
     * are connected to the same bus.
     */
    for (uint32_t i = 0U; i < 9U; i++){
        /*
         * If SDA has already been released, the slave is no longer
         * holding the bus.
         */
        if (HAL_GPIO_ReadPin(IMU_I2C_SDA_PORT, IMU_I2C_SDA_PIN) == GPIO_PIN_SET){
            break;
        }
        HAL_GPIO_WritePin(IMU_I2C_SCL_PORT, IMU_I2C_SCL_PIN, GPIO_PIN_RESET);
        HAL_Delay(IMU_I2C_RECOVERY_DELAY_MS);
        HAL_GPIO_WritePin(IMU_I2C_SCL_PORT, IMU_I2C_SCL_PIN, GPIO_PIN_SET);
        HAL_Delay(IMU_I2C_RECOVERY_DELAY_MS);
    }
    /*
     * Generate a manual STOP condition:
     *
     *      SCL low
     *      SDA low
     *      SCL high
     *      SDA high
     *
     * SDA rising while SCL is high = I2C STOP.
     */
    HAL_GPIO_WritePin(IMU_I2C_SCL_PORT, IMU_I2C_SCL_PIN, GPIO_PIN_RESET);
    HAL_Delay(IMU_I2C_RECOVERY_DELAY_MS);
    HAL_GPIO_WritePin(IMU_I2C_SDA_PORT, IMU_I2C_SDA_PIN, GPIO_PIN_RESET);
    HAL_Delay(IMU_I2C_RECOVERY_DELAY_MS);
    HAL_GPIO_WritePin(IMU_I2C_SCL_PORT, IMU_I2C_SCL_PIN, GPIO_PIN_SET);
    HAL_Delay(IMU_I2C_RECOVERY_DELAY_MS);
    HAL_GPIO_WritePin(IMU_I2C_SDA_PORT, IMU_I2C_SDA_PIN, GPIO_PIN_SET);
    HAL_Delay(IMU_I2C_RECOVERY_DELAY_MS);
    /*
     * At this point an idle I2C bus should have BOTH lines high.
     */
    bool bus_released = (HAL_GPIO_ReadPin(IMU_I2C_SCL_PORT, IMU_I2C_SCL_PIN) == GPIO_PIN_SET) && (HAL_GPIO_ReadPin(IMU_I2C_SDA_PORT, IMU_I2C_SDA_PIN) == GPIO_PIN_SET);
    /*
     * Reset the STM32 I2C1 peripheral itself as well.
     */
    __HAL_RCC_I2C1_FORCE_RESET();
    HAL_Delay(1);
    __HAL_RCC_I2C1_RELEASE_RESET();
    /*
     * HAL_I2C_Init() calls HAL_I2C_MspInit(), which restores PB8/PB9
     * to their I2C alternate-function open-drain configuration.
     */
    if (HAL_I2C_Init(&IMU_I2C_HANDLE) != HAL_OK){
        return false;
    }
    HAL_Delay(2);
    return bus_released;
}

// INIT
static bool LSM6DSO_Init(void){
    uint8_t who_am_i;
    uint8_t reg;

    // Check WHO_AM_I reg
    if (!IMU_ReadRegister(LSM6DSO_ADDR, LSM6DSO_WHO_AM_I, &who_am_i)){
        return false;
    }
    if (who_am_i != LSM6DSO_WHO_AM_I_VALUE){
        return false;
    }
    // Reset
    if (!IMU_WriteRegister(LSM6DSO_ADDR, LSM6DSO_CTRL3_C, LSM6DSO_SW_RESET)){
        return false;
    }
    // Wait for completion
    if (!IMU_WaitRegisterBitClear(LSM6DSO_ADDR, LSM6DSO_CTRL3_C, LSM6DSO_SW_RESET, IMU_SENSOR_RESET_TIMEOUT_MS)){
        return false;
    }

    /*
     * CTRL3_C - ACC and GYRO CONFIG (burst read)
     *
     * BDU = 1		- output registers are not updated while being read
     * IF_INC = 1	- automatic register-address increment for burst reads
     */
    reg = LSM6DSO_BDU | LSM6DSO_IF_INC;
    if (!IMU_WriteRegister(LSM6DSO_ADDR, LSM6DSO_CTRL3_C, reg)){
        return false;
    }

    /*
     * CTRL1_XL - ACC CONFIG
     *
     * [7:4]	ODR_XL
     * [3:2]	FS_XL
     * [1]		LPF2_XL_EN = 0 (default filtering)
     * [0]		0
     */
    reg = (uint8_t) ((IMU_ACC_ODR << 4) | (IMU_ACC_FS  << 2));
    if (!IMU_WriteRegister(LSM6DSO_ADDR, LSM6DSO_CTRL1_XL, reg)){
        return false;
    }

    /*
     * CTRL2_G - GYRO CONFIG
     *
     * [7:4] ODR_G
     * [3:2] FS_G
     * [1]   FS_125 = 0
     * [0]   0
     *
     */
    reg = (uint8_t)((IMU_GYRO_ODR << 4) | (IMU_GYRO_FS  << 2));
    if (!IMU_WriteRegister(LSM6DSO_ADDR, LSM6DSO_CTRL2_G, reg)){
        return false;
    }
    return true;
}

static bool LIS3MDL_Init(void){
    uint8_t who_am_i;
    uint8_t reg;
    /*
     * Verify communication first.
     */
    if (!IMU_ReadRegister(LIS3MDL_ADDR, LIS3MDL_WHO_AM_I, &who_am_i)){
        return false;
    }
    if (who_am_i != LIS3MDL_WHO_AM_I_VALUE){
        return false;
    }
    /*
     * Reset configuration registers.
     *
     * CTRL_REG2 bit 2 = SOFT_RST.
     */
    if (!IMU_WriteRegister(LIS3MDL_ADDR, LIS3MDL_CTRL_REG2, LIS3MDL_SOFT_RST)){
        return false;
    }
    /*
     * ST recommends allowing roughly 20 ms margin for the reset.
     */
    HAL_Delay(20);

    /*
     * CTRL_REG1 - MAGNETOMETER CONFIG
     */
    reg = (uint8_t)((IMU_MAG_MODE << 5) | (IMU_MAG_ODR  << 2));
    if (!IMU_WriteRegister(LIS3MDL_ADDR, LIS3MDL_CTRL_REG1, reg)){
        return false;
    }

    /*
     * CTRL_REG2 - full scale.
     *
     * This also leaves SOFT_RST cleared.
     */
    reg = (uint8_t)(IMU_MAG_FS << 5);
    if (!IMU_WriteRegister(LIS3MDL_ADDR, LIS3MDL_CTRL_REG2, reg)){
        return false;
    }

    /*
     * CTRL_REG3 - continuous-conversion mode.
     */
    reg = 0x00U;
    if (!IMU_WriteRegister(LIS3MDL_ADDR, LIS3MDL_CTRL_REG3, reg)){
        return false;
    }

    /*
     * CTRL_REG4 - Z-axis performance mode.
     */
    reg = (uint8_t)(IMU_MAG_MODE << 2);
    if (!IMU_WriteRegister(LIS3MDL_ADDR, LIS3MDL_CTRL_REG4, reg)){
        return false;
    }

    /*
     * CTRL_REG5 - block data update.
     */
    reg = (1U << 6);
    if (!IMU_WriteRegister(LIS3MDL_ADDR, LIS3MDL_CTRL_REG5, reg)){
        return false;
    }
    return true;
}

static bool LPS22DF_Init(void){
    uint8_t who_am_i;
    uint8_t reg;

    if (!IMU_ReadRegister(LPS22DF_ADDR, LPS22DF_WHO_AM_I, &who_am_i)){
        return false;
    }
    if (who_am_i != LPS22DF_WHO_AM_I_VALUE){
        return false;
    }
    // Reset
    if (!IMU_WriteRegister(LPS22DF_ADDR, LPS22DF_CTRL_REG2, LPS22DF_SWRESET)){
        return false;
    }
    // Wait for completion
    if (!IMU_WaitRegisterBitClear(LPS22DF_ADDR, LPS22DF_CTRL_REG2, LPS22DF_SWRESET, IMU_SENSOR_RESET_TIMEOUT_MS)){
        return false;
    }
    /*
     * CTRL_REG3 - BAROMETER CONFIG (burst read)
     *
     * IF_ADD_INC - automatic register-address increment for burst reads
     */
    reg = LPS22DF_IF_ADD_INC;
    if (!IMU_WriteRegister(LPS22DF_ADDR, LPS22DF_CTRL_REG3, reg)){
        return false;
    }

    /*
     * CTRL_REG1 - BAROMETER CONFIG (ODR, averaging)
     *
     * [6:3] = ODR
     * [2:0] = averaging
     *
     */
    reg = (uint8_t)((IMU_BARO_ODR << 3) | IMU_BARO_AVG);
    if (!IMU_WriteRegister(LPS22DF_ADDR, LPS22DF_CTRL_REG1, reg)){
        return false;
    }

    /*
     * CTRL_REG2 - BAROMETER CONFIG (LPF)
     *
     * BDU		= 1 - output registers are not updated while being read
     * EN_LPFP	= 1 - low pass filter on
     * LPFP_CFG	= 0 -> low pass filter config - ODR / 4
     *
     */
    reg = LPS22DF_BDU | LPS22DF_EN_LPFP;
    if (!IMU_WriteRegister(LPS22DF_ADDR, LPS22DF_CTRL_REG2, reg)){
        return false;
    }
    return true;
}

static bool IMU_InitAllSensors(void){
    /*
     * All three devices share the same I2C bus.
     *
     * If any one fails, abort this attempt. IMU_Init() will recover
     * the entire bus and restart ALL sensor initialization.
     */
    if (!LSM6DSO_Init()){
        return false;
    }
    if (!LIS3MDL_Init()){
        return false;
    }
    if (!LPS22DF_Init()){
        return false;
    }
    return true;
}
bool IMU_Init(void){
    /*
     * Gives the AltIMU some margin after a real power-up.
     *
     * This is NOT the main recovery mechanism. The recovery below
     * handles the case where only the STM32 was reset.
     */
    HAL_Delay(10);

    for (uint32_t attempt = 0U; attempt < IMU_INIT_ATTEMPTS; attempt++){
        /*
         * First attempt:
         *     try normally.
         *
         * Further attempts:
         *     recover the shared I2C bus first.
         */
        if (attempt > 0U){
            if (!IMU_I2C_RecoverBus()){
                /*
                 * Recovery itself failed.
                 *
                 * Allow another attempt. If the bus remains physically
                 * stuck after all attempts, initialization will fail.
                 */
                continue;
            }
            HAL_Delay(5);
        }

        /*
         * ALWAYS initialize all three sensors from scratch.
         *
         * Example:
         *
         * LSM6DSO succeeds
         * LIS3MDL fails
         *
         * We do NOT continue from LIS3MDL.
         *
         * Instead:
         *
         * recover bus
         *      ↓
         * LSM6DSO reset + config
         *      ↓
         * LIS3MDL reset + config
         *      ↓
         * LPS22DF reset + config
         *
         * This guarantees a known state across the entire AltIMU.
         */
        if (IMU_InitAllSensors()){
            return true;
        }
    }

    /*
     * Normal failure handling only after:
     *
     *   normal initialization
     *   + bus recovery
     *   + complete sensor reinitialization
     *   + another recovery/retry
     *
     * have all failed.
     */
    return false;
}
// DATA ACQUISITION
/*
 * Due to IMU being mounted in a way that rotates its frame 90 degrees clockwise around the Z axis,
 * conversion of frame is required. New axes are as follows:
 *
 * X_body =  Y_IMU
 * Y_body = -X_IMU
 * Z_body =  Z_IMU
 *
 */
static void IMU_RotateToBodyFrame(IMU_Vectors *vector){
    float sensor_x;
    sensor_x = vector->x;
    vector->x =  vector->y;
    vector->y = -sensor_x;
}
// ACC

bool IMU_ReadAccel(IMU_Vectors *acceleration){
    uint8_t data[6];
    int16_t raw_x;
    int16_t raw_y;
    int16_t raw_z;
    float conversion;
    if (acceleration == NULL){
        return false;
    }
    if (!IMU_ReadRegisters(LSM6DSO_ADDR, LSM6DSO_OUTX_L_A, data, sizeof(data))){
        return false;
    }
    raw_x = (int16_t)(((uint16_t)data[1] << 8) | data[0]);
    raw_y = (int16_t)(((uint16_t)data[3] << 8) | data[2]);
    raw_z = (int16_t)(((uint16_t)data[5] << 8) | data[4]);

    //Conversion: mg/LSB -> g/LSB -> m/s^2/LSB
    conversion = IMU_ACC_SENSITIVITY_MG_LSB * 0.001f * STANDARD_GRAVITY;
    acceleration->x = raw_x * conversion;
    acceleration->y = raw_y * conversion;
    acceleration->z = raw_z * conversion;
    IMU_RotateToBodyFrame(acceleration);
    return true;
}

// GYRO
bool IMU_ReadGyro(IMU_Vectors *angular_rate){
    uint8_t data[6];
    int16_t raw_x;
    int16_t raw_y;
    int16_t raw_z;
    float conversion;

    if (angular_rate == NULL){
        return false;
    }

    if (!IMU_ReadRegisters(LSM6DSO_ADDR, LSM6DSO_OUTX_L_G, data, sizeof(data))){
        return false;
    }
    raw_x = (int16_t)(((uint16_t)data[1] << 8) | data[0]);
    raw_y = (int16_t)(((uint16_t)data[3] << 8) | data[2]);
    raw_z = (int16_t)(((uint16_t)data[5] << 8) | data[4]);
    // Conversion: mdps/LSB -> dps/LSB -> rad/s/LSB
    conversion = IMU_GYRO_SENSITIVITY_MDPS_LSB * 0.001f * DEG_TO_RAD;
    angular_rate->x = raw_x * conversion;
    angular_rate->y = raw_y * conversion;
    angular_rate->z = raw_z * conversion;
    IMU_RotateToBodyFrame(angular_rate);
    return true;
}
// ACC + GYRO
bool IMU_ReadMotion(IMU_MotionData_t *motion){
    uint8_t data[12];
    int16_t gyro_raw[3];
    int16_t acc_raw[3];
    float gyro_conversion;
    float acc_conversion;
    if (motion == NULL){
        return false;
    }
    // IF_INC is enabled, gyro and acc data can be collected in a single burst
    if (!IMU_ReadRegisters(LSM6DSO_ADDR, LSM6DSO_OUTX_L_G, data, sizeof(data))){
        return false;
    }
    gyro_raw[0] = (int16_t)(((uint16_t)data[1] << 8) | data[0]);
    gyro_raw[1] = (int16_t)(((uint16_t)data[3] << 8) | data[2]);
    gyro_raw[2] = (int16_t)(((uint16_t)data[5] << 8) | data[4]);
    acc_raw[0] = (int16_t)(((uint16_t)data[7]  << 8) | data[6]);
    acc_raw[1] = (int16_t)(((uint16_t)data[9]  << 8) | data[8]);
    acc_raw[2] = (int16_t)(((uint16_t)data[11] << 8) | data[10]);
    gyro_conversion = IMU_GYRO_SENSITIVITY_MDPS_LSB * 0.001f * DEG_TO_RAD;
    acc_conversion = IMU_ACC_SENSITIVITY_MG_LSB * 0.001f * STANDARD_GRAVITY;
    motion->angular_rate.x = gyro_raw[0] * gyro_conversion;
    motion->angular_rate.y = gyro_raw[1] * gyro_conversion;
    motion->angular_rate.z = gyro_raw[2] * gyro_conversion;
    motion->acceleration.x = acc_raw[0] * acc_conversion;
    motion->acceleration.y = acc_raw[1] * acc_conversion;
    motion->acceleration.z = acc_raw[2] * acc_conversion;
    IMU_RotateToBodyFrame(&motion->angular_rate);
    IMU_RotateToBodyFrame(&motion->acceleration);
    return true;
}
// MAGNETOMETER
bool IMU_ReadMag(IMU_Vectors *magnetic_field){
    uint8_t data[6];
    int16_t raw_x;
    int16_t raw_y;
    int16_t raw_z;
    float conversion;
    if (magnetic_field == NULL){
        return false;
    }
    if (!IMU_ReadRegisters(LIS3MDL_ADDR, LIS3MDL_OUT_X_L, data, sizeof(data))){
        return false;
    }
    raw_x = (int16_t)(((uint16_t)data[1] << 8) | data[0]);
    raw_y = (int16_t)(((uint16_t)data[3] << 8) | data[2]);
    raw_z = (int16_t)(((uint16_t)data[5] << 8) | data[4]);
    /*
     * Magnetometer sensitivity is given in LSB/gauss
     * 1 gauss = 100 uT
     * uT/LSB = 100 / sensitivity
     */
    conversion = 100.0f / IMU_MAG_SENSITIVITY_LSB_GAUSS;
    magnetic_field->x = raw_x * conversion;
    magnetic_field->y = raw_y * conversion;
    magnetic_field->z = raw_z * conversion;
    IMU_RotateToBodyFrame(magnetic_field);
    return true;
}
// BAROMETER
bool IMU_ReadBaro(IMU_BaroData_t *barometer){
    uint8_t data[5];
    int32_t raw_pressure;
    int16_t raw_temperature;
    if (barometer == NULL){
        return false;
    }
    /*
     * Read:
     *
     * 0x28 PRESS_OUT_XL
     * 0x29 PRESS_OUT_L
     * 0x2A PRESS_OUT_H
     * 0x2B TEMP_OUT_L
     * 0x2C TEMP_OUT_H
     */
    if (!IMU_ReadRegisters(LPS22DF_ADDR, LPS22DF_PRESS_OUT_XL, data, sizeof(data))){
        return false;
    }
    raw_pressure = ((int32_t)data[2] << 16) | ((int32_t)data[1] << 8) | ((int32_t)data[0]);
    // Sign-extend the 24-bit pressure value to 32 bits
    if (raw_pressure & 0x00800000L){
        raw_pressure |= 0xFF000000L;
    }
    raw_temperature = (int16_t)(((uint16_t)data[4] << 8) | data[3]);
    barometer->pressure = (float)raw_pressure / IMU_BARO_PRESSURE_SENSITIVITY;
    barometer->temperature = (float)raw_temperature / IMU_BARO_TEMP_SENSITIVITY;
    return true;
}
// DATA READY STATUS
bool IMU_MotionDataReady(void){
    uint8_t status;
    if (!IMU_ReadRegister(LSM6DSO_ADDR, LSM6DSO_STATUS_REG, &status)){
        return false;
    }
    return ((status & LSM6DSO_XLDA) && (status & LSM6DSO_GDA));
}

bool IMU_MagDataReady(void){
    uint8_t status;
    if (!IMU_ReadRegister(LIS3MDL_ADDR, LIS3MDL_STATUS_REG, &status)){
        return false;
    }
    return (status & LIS3MDL_ZYXDA) != 0U;
}

bool IMU_BaroDataReady(void){
    uint8_t status;
    if (!IMU_ReadRegister(LPS22DF_ADDR, LPS22DF_STATUS, &status)){
        return false;
    }
    return (status & LPS22DF_P_DA) != 0U;
}
