#include "driver_as5600.h"
#include "main.h"

extern I2C_HandleTypeDef hi2c2;

volatile uint8_t as5600_angle_valid = 0;
static uint8_t shaft_angle_initialized = 0;
static uint16_t previous_raw_angle = 0;
/* 使用整数累计计数，避免每次叠加浮点角度产生舍入误差。 */
static int64_t accumulated_counts = 0;
static uint8_t as5600ReadAngle(uint16_t *raw_angle);

/* 在观察窗口中查看初始化诊断值，后续角度读取不会覆盖这些记录。 */
volatile int32_t as5600_init_hal_status = -1;
volatile uint32_t as5600_init_i2c_error = 0;
volatile uint8_t as5600_init_scl_level = 0;
volatile uint8_t as5600_init_sda_level = 0;

uint8_t as5600Init(void)
{
    HAL_StatusTypeDef status;

    shaft_angle_initialized = 0;
    accumulated_counts = 0;
    as5600_angle_valid = 0;

    /* 发起通信前检查总线是否处于空闲高电平。 */
    as5600_init_scl_level = (uint8_t)HAL_GPIO_ReadPin(AS5600_SCL_GPIO_Port, AS5600_SCL_Pin);
    as5600_init_sda_level = (uint8_t)HAL_GPIO_ReadPin(AS5600_SDA_GPIO_Port, AS5600_SDA_Pin);
    status = HAL_I2C_IsDeviceReady(&hi2c2, AS5600_DEVICE_ADDRESS,
                                  2U, AS5600_TIMEOUT_MS);
    as5600_init_i2c_error = HAL_I2C_GetError(&hi2c2);
    as5600_init_hal_status = (int32_t)status;
    return status == HAL_OK ? 1U : 0U;
}

float as5600GetRawAngle(void)
{
    uint16_t raw_angle;
    if (!as5600ReadAngle(&raw_angle)) return -1.0f;
    return (float)raw_angle * AS5600_RADIANS_PER_COUNT;
}

float as5600GetShaftAngle(void)
{
    uint16_t raw_angle;
    /* 失败时内部累计计数不变，避免错误读数被当成真实转动。 */
    as5600ReadAngle(&raw_angle);
    return (float)accumulated_counts * AS5600_RADIANS_PER_COUNT;
}

static uint8_t as5600ReadAngle(uint16_t *raw_angle)
{
    uint8_t data[2];
    int32_t delta;

    /* 在同一次通信中连续读取角度的高、低字节。 */
    if (HAL_I2C_Mem_Read(&hi2c2, AS5600_DEVICE_ADDRESS, AS5600_RAW_ANGLE_HIGH,
                         I2C_MEMADD_SIZE_8BIT, data, sizeof(data),
                         AS5600_TIMEOUT_MS) != HAL_OK)
    {
        as5600_angle_valid = 0;
        return 0;
    }

    *raw_angle = (uint16_t)(((uint16_t)(data[0] & 0x0FU) << 8) | data[1]);
    if (!shaft_angle_initialized)
    {
        accumulated_counts = 0;
        shaft_angle_initialized = 1;
    }
    else
    {
        delta = (int32_t)*raw_angle - (int32_t)previous_raw_angle;
        if (delta > AS5600_HALF_TURN_COUNTS)
            delta -= AS5600_COUNTS_PER_TURN;
        else if (delta < -AS5600_HALF_TURN_COUNTS)
            delta += AS5600_COUNTS_PER_TURN;
        accumulated_counts += delta;
    }
    previous_raw_angle = *raw_angle;
    as5600_angle_valid = 1;
    return 1;
}
