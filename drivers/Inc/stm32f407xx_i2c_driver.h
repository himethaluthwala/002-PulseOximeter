/*
 * stm32f407xx_i2c_driver.h
 *
 *  Created on: Sep 20, 2025
 *      Author: himethaluthwala
 */

#ifndef INC_STM32F407XX_I2C_DRIVER_H_
#define INC_STM32F407XX_I2C_DRIVER_H_


#include "stm32f407xx.h"


/********************************************************************************/

/* I2C configuration structure */

/********************************************************************************/

typedef struct
{
	uint32_t 	I2C_SCLSpeed;					// possible valves from @I2C_SCLSpeed
	uint8_t 	I2C_DeviceAddress;				// value set by user
	uint8_t 	I2C_ACKControl;					// possible valves from @I2C_ACKControl
	uint16_t 	I2C_FMDutyCycle;				// possible valves from @I2C_FMDutyCycle
}I2C_Config_t;


/********************************************************************************/

/* Handle structure for I2C peripheral */

/********************************************************************************/

typedef struct
{
	I2C_RegDef_t 	*pI2Cx;					// pointer to hold the base address of I2C peripheral
	I2C_Config_t 	I2C_Config;				// structure that holds I2C configuration settings
	uint8_t 		*pTxbuffer;				// pointer that stores the transmission buffer address
	uint8_t 		*pRxbuffer;				// pointer that stores the reception buffer address
	uint32_t 		TxLen;					// length of transmission buffer
	uint32_t 		RxLen;					// length of reception buffer
	uint8_t 		TxRxState;				// I2C application state (I2C is half duplex)
	uint8_t 		DevAddr;				// slave/device address
	uint32_t 		RxSize;					// size of received data
	uint8_t 		Sr;						// repeated start (enable or disable)
}I2C_Handle_t;


/* @I2C_SCLSpeed */

#define I2C_SCL_SPEED_SM		100000
#define I2C_SCL_SPEED_FM2K		200000
#define I2C_SCL_SPEED_FM4K		400000


/* @I2C_ACKControl*/

#define I2C_ACK_ENABLE			1
#define I2C_ACK_DISABLE			0


/* @I2C_FMDutyCycle */

#define I2C_FM_DUTY_2			0
#define I2C_FM_DUTY_16_9		1


/* I2C FLAGS */

#define I2C_FLAG_SB						(1 << I2C_SR1_SB)
#define I2C_FLAG_ADDR					(1 << I2C_SR1_ADDR)
#define I2C_FLAG_BTF					(1 << I2C_SR1_BTF)
#define I2C_FLAG_STOPF					(1 << I2C_SR1_STOPF)
#define I2C_FLAG_RXNE					(1 << I2C_SR1_RXNE)
#define I2C_FLAG_TXE					(1 << I2C_SR1_TXE)
#define I2C_FLAG_BERR					(1 << I2C_SR1_BERR)
#define I2C_FLAG_ARLO					(1 << I2C_SR1_ARLO)
#define I2C_FLAG_AF						(1 << I2C_SR1_AF)
#define I2C_FLAG_OVR					(1 << I2C_SR1_OVR)
#define I2C_FLAG_TIMEOUT				(1 << I2C_SR1_TIMEOUT)

#define I2C_FLAG_BUSY					(1 << I2C_SR2_BUSY)

#define I2C_DISABLE_SR					0
#define I2C_ENABLE_SR					1

#define I2C_READY						0
#define I2C_BUSY_IN_RX					1
#define I2C_BUSY_IN_TX					2


/********************************************************************************/

/* I2C application event macros */

/********************************************************************************/

#define I2C_EV_TX_COMPLETE				0
#define I2C_EV_RX_COMPLETE				1
#define I2C_EV_STOP						2


#define I2C_ERROR_BERR					3
#define I2C_ERROR_ARLO					4
#define I2C_ERROR_AF					5
#define I2C_ERROR_OVR					6
#define I2C_ERROR_TIMEOUT				7

#define I2C_EV_DATA_REQ					8
#define I2C_EV_DATA_RCV					9


/********************************************************************************/

/* APIs supported by this driver */

/********************************************************************************/

/* Main */

void I2C_Init(I2C_Handle_t *pI2CHandle);
void I2C_DeInit(I2C_RegDef_t *pI2Cx);

void I2C_PeriClockControl(I2C_RegDef_t *pI2Cx, uint8_t EnorDi);

void I2C_IRQInterruptConfig(uint8_t IRQNumber, uint8_t EnorDi);
void I2C_IRQPriorityConfig(uint8_t IRQNumber, uint8_t IRQPriority);
void I2C_EV_IRQHandling(I2C_Handle_t *pI2CHandle);
void I2C_ER_IRQHandling(I2C_Handle_t *pI2CHandle);

void I2C_MasterSendData(I2C_Handle_t *pI2CHandle, uint8_t* pTxbuffer, uint32_t Len, uint8_t SlaveAddr, uint8_t Sr);
void I2C_MasterReceiveData(I2C_Handle_t *pI2CHandle, uint8_t* pRxbuffer, uint32_t Len, uint8_t SlaveAddr, uint8_t Sr);
uint8_t I2C_MasterSendDataIT(I2C_Handle_t *pI2CHandle, uint8_t* pTxbuffer, uint32_t Len, uint8_t SlaveAddr, uint8_t Sr);
uint8_t I2C_MasterReceiveDataIT(I2C_Handle_t *pI2CHandle, uint8_t* pRxbuffer, uint32_t Len, uint8_t SlaveAddr, uint8_t Sr);
void I2C_CloseReceiveData(I2C_Handle_t *pI2CHandle);
void I2C_CloseSendData(I2C_Handle_t *pI2CHandle);

void I2C_SlaveSendData(I2C_RegDef_t* pI2C, uint8_t data);
uint8_t I2C_SlaveReceiveData(I2C_RegDef_t* pI2C);


/* Other */

uint8_t I2C_GetSR1FlagStatus(I2C_RegDef_t *pI2Cx, uint32_t FlagName);
uint8_t I2C_GetSR2FlagStatus(I2C_RegDef_t *pI2Cx, uint32_t FlagName);
void I2C_PeripheralControl(I2C_RegDef_t *pI2Cx, uint8_t EnOrDi);
void I2C_ManageACK(I2C_RegDef_t *pI2Cx, uint8_t EnorDi);
void I2C_GenerateStopCondition(I2C_RegDef_t* pI2Cx);

uint8_t I2C_bus_scan(I2C_Handle_t* pI2CHandle);
void I2C_WakeupBus(I2C_Handle_t* pI2CHandle, uint8_t SlaveAddr);


/* Application Callback */

void I2C_ApplicationEventCallback(I2C_Handle_t *pI2CHandle, uint8_t AppEvent);


#endif /* INC_STM32F407XX_I2C_DRIVER_H_ */
