//
// Created by unimage on 2026/9/10.
//

#include "icm45686.h"
#include "spi.h"
#include "motor_ctrl.h"

#define ICM45686_CS_PORT        GPIOA
#define ICM45686_CS_PIN         GPIO_PIN_4


#define ICM_REG_WHO_AM_I        0x72
#define ICM_WHOAMI_VALUE        0xE9
#define ICM_REG_MISC2           0x7F
#define ICM_RESET               0x02                          //???
#define ICM_REG_ACCEL_CONFIG    0x1B
#define ICM_REG_PWR_MGMT0       0x10
#define ICM_REG_GYRO_CONFIG0    0x1C
#define ICM_REG_ACCEL_X_UPPER   0x00
#define ICM_SREG_CTRL           0x67

#define GYRO_UI_FS_SEL_4000DPS  0x00
#define GYRO_UI_FS_SEL_2000DPS  0x01
#define GYRO_UI_FS_SEL_1000DPS  0x02
#define GYRO_UI_FS_SEL_500DPS   0x03
#define GYRO_UI_FS_SEL_250DPS   0x04
#define GYRO_UI_FS_SEL_125DPS   0x05
#define GYRO_ODR_6400Hz         0x03
#define GYRO_ODR_3200Hz         0x04
#define GYRO_ODR_1600Hz         0x05
#define GYRO_ODR_800Hz          0x06
#define GYRO_ODR_400Hz          0x07
#define GYRO_ODR_200Hz          0x08
#define GYRO_ODR_100Hz          0x09
#define GYRO_ODR_50Hz           0x0A
#define GYRO_ODR_25Hz           0x0B
#define GYRO_ODR_12_5Hz         0x0C
#define GYRO_ODR_6_25Hz         0x0D

#define ACCEL_UI_FS_SEL_32G     0x00
#define ACCEL_UI_FS_SEL_16G     0x01
#define ACCEL_UI_FS_SEL_8G      0x02
#define ACCEL_UI_FS_SEL_4G      0x03
#define ACCEL_UI_FS_SEL_2G      0x04
#define ACCEL_ODR_6400Hz        0x03
#define ACCEL_ODR_3200Hz        0x04
#define ACCEL_ODR_1600Hz        0x05
#define ACCEL_ODR_800Hz         0x06
#define ACCEL_ODR_400Hz         0x07
#define ACCEL_ODR_200Hz         0x08
#define ACCEL_ODR_100Hz         0x09
#define ACCEL_ODR_50Hz          0x0A
#define ACCEL_ODR_25Hz          0x0B
#define ACCEL_ODR_12_5Hz        0x0C

uint8_t spi6_tx_data_dma[13] __attribute__((section(".dma_buffer")))= {0};
uint8_t spi6_rx_data_dma[13] __attribute__((section(".dma_buffer")))= {0};

float accel_x = 0;
float accel_y = 0;
float accel_z = 0;
float gyro_x = 0;
float gyro_y = 0;
float gyro_z = 0;
float gyro_x_bias = (0.0023f);
float gyro_y_bias = 0.000f;
float gyro_z_bias = (0.003f);

uint8_t ICM45686_ReadReg(uint8_t addr, uint8_t *val)
{
    uint8_t tx_buf[2];
    uint8_t rx_buf[2];
    tx_buf[0] = addr | 0x80;
    tx_buf[1] = 0x00;
    HAL_GPIO_WritePin(ICM45686_CS_PORT,ICM45686_CS_PIN,GPIO_PIN_RESET);
    if (HAL_SPI_TransmitReceive(&hspi6, tx_buf, rx_buf, 2, HAL_MAX_DELAY) != HAL_OK)
    {
        HAL_GPIO_WritePin(ICM45686_CS_PORT,ICM45686_CS_PIN,GPIO_PIN_SET);
        return 1;
    }
    HAL_GPIO_WritePin(ICM45686_CS_PORT,ICM45686_CS_PIN,GPIO_PIN_SET);
    *val = rx_buf[1];
    return 0;
}



uint8_t ICM45686_WriteReg(uint8_t addr, uint8_t val)
{
    uint8_t tx_buf[2] = { addr & 0x7F, val };
    uint8_t rx_buf[2];

    HAL_GPIO_WritePin(ICM45686_CS_PORT,ICM45686_CS_PIN,GPIO_PIN_RESET);
    if(HAL_SPI_TransmitReceive(&hspi6, tx_buf, rx_buf, 2, HAL_MAX_DELAY) != HAL_OK)
    {
        HAL_GPIO_WritePin(ICM45686_CS_PORT,ICM45686_CS_PIN,GPIO_PIN_SET);
        return 1;
    }
    HAL_GPIO_WritePin(ICM45686_CS_PORT,ICM45686_CS_PIN,GPIO_PIN_SET);
    return 0;
}


uint8_t ICM45686_Init(void)
{
    uint8_t reg_val = 0;
    if (ICM45686_ReadReg(ICM_REG_WHO_AM_I, &reg_val) != 0 || reg_val != ICM_WHOAMI_VALUE)
        return 1;
    ICM45686_WriteReg(ICM_REG_MISC2, ICM_RESET);
    do {
        if (ICM45686_ReadReg(ICM_REG_MISC2, &reg_val) != 0)
            return 1;
    } while (reg_val & 0x02);
    // ICM45686_WriteReg(ICM_REG_PWR_MGMT_1, ICM_CLOCK_AUTO);                                        //???
    HAL_Delay(30);

    ICM45686_WriteReg(ICM_REG_PWR_MGMT0,0x0F);
    HAL_Delay(30);

    ICM45686_WriteReg(ICM_REG_ACCEL_CONFIG, (uint8_t)(ACCEL_UI_FS_SEL_8G << 4 | ACCEL_ODR_6400Hz));
    HAL_Delay(30);

    ICM45686_WriteReg(ICM_REG_GYRO_CONFIG0,(uint8_t)(GYRO_UI_FS_SEL_2000DPS << 4 | GYRO_ODR_6400Hz));

    return 0;
}



void ICM45686_read_data(void) {
    spi6_tx_data_dma[0] = ICM_REG_ACCEL_X_UPPER | 0x80;
    HAL_GPIO_WritePin(ICM45686_CS_PORT,ICM45686_CS_PIN,GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive_IT(&hspi6, spi6_tx_data_dma, spi6_rx_data_dma, 13);
}

void ICM45686_data_process(void) {
    HAL_GPIO_WritePin(ICM45686_CS_PORT,ICM45686_CS_PIN,GPIO_PIN_SET);
    accel_x = (int16_t)(spi6_rx_data_dma[2]<<8 | spi6_rx_data_dma[1])/4096.f;
    accel_y = (int16_t)(spi6_rx_data_dma[4]<<8 | spi6_rx_data_dma[3])/4096.f;
    accel_z = (int16_t)(spi6_rx_data_dma[6]<<8 | spi6_rx_data_dma[5])/4096.f;
    gyro_x = (int16_t)(spi6_rx_data_dma[8]<<8 | spi6_rx_data_dma[7])/32768.f*2000.f/180.f*M_PI;
    gyro_y = (int16_t)(spi6_rx_data_dma[10]<<8 | spi6_rx_data_dma[9])/32768.f*2000.f/180.f*M_PI;
    gyro_z = (int16_t)(spi6_rx_data_dma[12]<<8 | spi6_rx_data_dma[11])/32768.f*2000.f/180.f*M_PI;

    pitch_chanel.spd_fbk = (gyro_z - gyro_z_bias);
    roll_chanel.spd_fbk = -(gyro_y - gyro_y_bias);
    yaw_chanel.spd_fbk = (gyro_x - gyro_x_bias);
}