#include "QMI8658.h"
#include "main.h"
#include "stm32f4xx_hal_def.h"
#include <stdint.h>

#ifdef USE_FREERTOS
#define QMI8658_delay_ms(x) osDelay(x)  //延时函数
#else
#define QMI8658_delay_ms(x) HAL_Delay(x)  //延时函数
#endif

extern I2C_HandleTypeDef hi2c1;

static uint8_t QMI8658_WriteReg(uint8_t reg, uint8_t data)  //写寄存器
{
    HAL_StatusTypeDef ref;
    ref = HAL_I2C_Mem_Write(&hi2c1, QMI8658_ADDR << 1, reg, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    if (ref != HAL_OK)
    {
        return 1; //写入失败
    }
    return 0; //写入成功
}

static uint8_t QMI8658_ReadReg(uint8_t reg, uint8_t *data, uint16_t len)  //读寄存器
{
    HAL_StatusTypeDef ref;
    ref = HAL_I2C_Mem_Read(
        &hi2c1,
        QMI8658_ADDR << 1,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        len,
        100
    );
    if (ref != HAL_OK)
    {
        return 1; //读取失败
    }
    return 0; //读取成功
}

void AX_QMI8658_Init(void)    //IMU传感器初始化
{
    QMI8658_WriteReg(REG_RESET,0xB0); 
    QMI8658_delay_ms(150);
    
	//陀螺仪校准
    QMI8658_WriteReg(REG_CTRL7,QMI_ACCGYR_DISABLE);      //关闭陀螺仪、加速度计
	QMI8658_WriteReg(REG_CTRL9,CTRL9_CMD_ONDEMANDCALIVRATION);      //陀螺仪按需校准
	QMI8658_delay_ms(2000);  	//等待传感器稳定
	
	//配置驱动方式
    QMI8658_WriteReg(REG_CTRL1,0x60);      //配置I2C驱动
	QMI8658_WriteReg(REG_CTRL7,QMI_ACCGYR_DISABLE);      //关闭陀螺仪、加速度计
	
	//配置IMU参数
    QMI8658_WriteReg(REG_CTRL7,QMI_ACCGYR_DISABLE);      //关闭陀螺仪、加速度计
	QMI8658_delay_ms(2); 
	
	//配置加速度参数
	AX_QMI8658_ConfigAcc(ACCRANGE_16G,ACCODR_500HZ,LSPA_MODE_3);
	
	//配置陀螺仪参数
	AX_QMI8658_ConfigGyro(GYRRANGE_128DPS,GYRODR_500HZ,LSPG_MODE_3);
	
    //使能陀螺仪、加速度计
	QMI8658_WriteReg(REG_CTRL7,QMI_ACCGYR_ENABLE);      
    QMI8658_delay_ms(2); 

    uint8_t id;

    QMI8658_ReadReg(REG_WHOAMI,&id, 1);

}
void AX_QMI8658_ConfigAcc(enum QMI_AccRange range, enum QMI_AccOdr odr, enum QMI_LpfMode mode)  //设置加速度参数
{
 unsigned char ctl_dada;

    //设置量程和输出速率，默认自检                                              
    ctl_dada = (unsigned char)range | (unsigned char)odr | 0x80;
	
    QMI8658_WriteReg(REG_CTRL2, ctl_dada);
	
	//设置低通滤波模式
    QMI8658_ReadReg(REG_CTRL5, &ctl_dada, 1);
    ctl_dada &= 0xf0;
    ctl_dada |= mode;
    ctl_dada |= 0x01;

    QMI8658_WriteReg(REG_CTRL5, ctl_dada);

}
void AX_QMI8658_ConfigGyro(enum QMI_GyrRange range, enum Qmi_GyrOdr odr, enum QMI_LpfMode mode)  //设置陀螺仪参数
{
     unsigned char ctl_dada;
	
	//设置量程和输出速率，默认自检     
    ctl_dada = (unsigned char)range | (unsigned char)odr | 0x80;
    QMI8658_WriteReg(REG_CTRL3, ctl_dada);

    //设置低通滤波模式
    QMI8658_ReadReg(REG_CTRL5, &ctl_dada, 1);
    ctl_dada &= 0x0f;
    ctl_dada |= mode;
    ctl_dada |= 0x10;
    QMI8658_WriteReg(REG_CTRL5, ctl_dada);
}
void AX_QMI8658_GetAccData(int16_t *pbuf)    //获取加速度寄存器输出值
{
    uint8_t buf[6];
	
	//读取加速度数据
	QMI8658_ReadReg(REG_AX_L,buf,6);
	
    pbuf[0] = (buf[1] << 8) | buf[0];
    pbuf[1] = (buf[3] << 8) | buf[2];
    pbuf[2] = (buf[5] << 8) | buf[4];	
}
void AX_QMI8658_GetGyroData(int16_t *pbuf)   //获取陀螺仪寄存器输出值
{
    	uint8_t buf[6];
	
	//读取陀螺仪数据
	QMI8658_ReadReg(REG_GX_L,buf,6);
	
    pbuf[0] = (buf[1] << 8) | buf[0];
    pbuf[1] = (buf[3] << 8) | buf[2];
    pbuf[2] = (buf[5] << 8) | buf[4];	
}
void AX_QMI8658_GetTempData(int16_t *pbuf)   //获取温度寄存器输出值
{
    uint8_t buf[2];

	//读取温度数据
	QMI8658_ReadReg(REG_TEMPERATURE_L,buf,2);
	
    pbuf[0] = (buf[1] << 8) | buf[0];	
}

