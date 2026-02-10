/*
 * max30102_driver.c
 *
 *  Created on: Oct 30, 2025
 *      Author: himethaluthwala
 */


#include "max30102_driver.h"


static void WriteRegister(MAX30102_Handle_t* pMAXHandle, uint8_t reg, uint8_t value, uint8_t Sr);
static uint8_t ReadRegister(MAX30102_Handle_t* pMAXHandle, uint8_t reg, uint8_t Sr);
static void ReadSample(MAX30102_Handle_t* pMAXHandle, uint32_t index);
static void MovingAverageFilter(uint32_t* buffer, uint8_t count);


static void WriteRegister(MAX30102_Handle_t* pMAXHandle, uint8_t reg, uint8_t value, uint8_t Sr) {

	uint8_t data[2] = {reg, value};

	I2C_MasterSendData(&pMAXHandle->I2CHandle, data, sizeof(data), MAX30102_SLAVEADDR, Sr);

}


static uint8_t ReadRegister(MAX30102_Handle_t* pMAXHandle, uint8_t reg, uint8_t Sr) {

	uint8_t value;

	I2C_MasterSendData(&pMAXHandle->I2CHandle, &reg, 1, MAX30102_SLAVEADDR, ENABLE);
	I2C_MasterReceiveData(&pMAXHandle->I2CHandle, &value, 1, MAX30102_SLAVEADDR, Sr);

	return value;

}


static void ReadSample(MAX30102_Handle_t* pMAXHandle, uint32_t index) {

	uint8_t samples[6];
	uint32_t temp = 0;
	uint8_t reg = FIFO_DR;

	I2C_MasterSendData(&pMAXHandle->I2CHandle, &reg, 1, MAX30102_SLAVEADDR, ENABLE);
	I2C_MasterReceiveData(&pMAXHandle->I2CHandle, samples, 6, MAX30102_SLAVEADDR, DISABLE);

	// build red sample
	temp |= (samples[0] << 16);
	temp |= (samples[1] << 8);
	temp |= samples[2];
	temp &= 0x3FFFF;		// masks to 18 bit ADC value

	pMAXHandle->SampleBuffer.red[index] = temp;
	temp = 0;

	// build IR sample
	temp |= (samples[3] << 16);
	temp |= (samples[4] << 8);
	temp |= samples[5];
	temp &= 0x3FFFF;		// masks to 18 bit ADC value

	pMAXHandle->SampleBuffer.ir[index] = temp;

}


static void MovingAverageFilter(uint32_t* buffer, uint8_t count) {

	// array to store previous elements
	uint32_t history[4];

	for (int i = 0; i < 4; i++) history[i] = buffer[0];

	for (uint32_t i = 0; i < count; i++) {
		// shift elements
		history[0] = history[1];
		history[1] = history[2];
		history[2] = history[3];
		history[3] = buffer[i];

		// calculate average
		uint32_t sum = history[0] + history[1] + history[2] + history[3];

		// write back filtered value
		buffer[i] = sum / 2;
	}

}


void MAX30102_Init(MAX30102_Handle_t* pMAXHandle) {

	// confirm part ID
	if (MAX30102_PARTID != ReadRegister(pMAXHandle, PART_ID, DISABLE)) {
		// error...
		__NOP();
	}

	uint8_t tempreg = 0;

	// reset sensor
	WriteRegister(pMAXHandle, MODE_CFGR, (1 << MAX30102_MODECFGR_RESET), ENABLE);

	// wait until RESET bit clears
	while (ReadRegister(pMAXHandle, MODE_CFGR, ENABLE) & (1 << MAX30102_MODECFGR_RESET));

	// reset FIFO pointers
	WriteRegister(pMAXHandle, FIFO_WP, 0x00, ENABLE);
	WriteRegister(pMAXHandle, FIFO_RP, 0x00, ENABLE);
	WriteRegister(pMAXHandle, FIFO_OVFC, 0x00, ENABLE);

	// configure FIFO
	tempreg |= (0x0F << MAX30102_FIFOCFGR_FIFO_AFULL);		// FIFO almost full = 15
	tempreg |= (2 << MAX30102_FIFOCFGR_SMP_AVG); 	  		// 4 samples averaged per FIFO sample
	tempreg |= (1 << MAX30102_FIFOCFGR_FIFO_ROE); 	  		// FIFO roll over enabled
	WriteRegister(pMAXHandle, FIFO_CFGR, tempreg, ENABLE);

	// configure SPO2 settings
	tempreg = 0;
	tempreg |= (pMAXHandle->MAX30102_Config.SpO2_SampleRate << MAX30102_SPO2CFGR_SR);
	tempreg |= (pMAXHandle->MAX30102_Config.LED_PulseWidth << MAX30102_SPO2CFGR_LED_PW);
	tempreg |= (MAX30102_ADCR_8192NA << MAX30102_SPO2CFGR_ADC_RGE);
	WriteRegister(pMAXHandle, SPO2_CFGR, tempreg, ENABLE);

	// configure LED current
	WriteRegister(pMAXHandle, LED1_PA, MAX30102_LEDCURR_12MA, ENABLE);
	WriteRegister(pMAXHandle, LED2_PA, MAX30102_LEDCURR_12MA, ENABLE);

	// configure sensor mode
	tempreg = 0;
	tempreg = ReadRegister(pMAXHandle, MODE_CFGR, ENABLE);
	tempreg &= 0xF8; 		// clears last 3 bits
	tempreg |= (pMAXHandle->MAX30102_Config.Sensor_Mode << MAX30102_MODECFGR_MODE);
	tempreg &= ~(1 << MAX30102_MODECFGR_RESET); 	// clear RESET bit
	WriteRegister(pMAXHandle, MODE_CFGR, tempreg, DISABLE);

}


void MAX30102_Reset(MAX30102_Handle_t* pMAXHandle) {

	// set the RESET bit in the mode configuration register
	WriteRegister(pMAXHandle, MODE_CFGR, (1 << MAX30102_MODECFGR_RESET), DISABLE);

}


uint8_t MAX30102_FIFORead(MAX30102_Handle_t* pMAXHandle) {

	uint8_t num_samples;

	uint8_t write_ptr = ReadRegister(pMAXHandle, FIFO_WP, ENABLE);
	uint8_t read_ptr = ReadRegister(pMAXHandle, FIFO_RP, ENABLE);

	if (write_ptr >= read_ptr) {
		num_samples = write_ptr - read_ptr;
	} else {
		num_samples = write_ptr + (SAMPLE_MAX - read_ptr);
	}

	if (num_samples == 0) return 0;

	pMAXHandle->SampleBuffer.count = ((num_samples > SAMPLE_MAX) ? SAMPLE_MAX : num_samples);

	for (uint8_t i = 0; i < pMAXHandle->SampleBuffer.count; i++) {
		if (i >= SAMPLE_MAX) break;
		ReadSample(pMAXHandle, i);
	}

	return pMAXHandle->SampleBuffer.count;

}


uint8_t MAX30102_CalculateSpO2(MAX30102_Handle_t* pMAXHandle) {

	// filter the buffer data
	MovingAverageFilter(pMAXHandle->SampleBuffer.ir, pMAXHandle->SampleBuffer.count);
	MovingAverageFilter(pMAXHandle->SampleBuffer.red, pMAXHandle->SampleBuffer.count);

	// set min/max to the first sample of each LED
	uint32_t ir_min = pMAXHandle->SampleBuffer.ir[0];
	uint32_t ir_max = pMAXHandle->SampleBuffer.ir[0];
	uint32_t red_min = pMAXHandle->SampleBuffer.red[0];
	uint32_t red_max = pMAXHandle->SampleBuffer.red[0];

	uint32_t ir_sum = 0;
	uint32_t red_sum = 0;

	// loop through the samples
	for (uint32_t i = 0; i < pMAXHandle->SampleBuffer.count; i++) {
		uint32_t ir_val = pMAXHandle->SampleBuffer.ir[i];
		uint32_t red_val = pMAXHandle->SampleBuffer.red[i];

		if (ir_val < ir_min) ir_min = ir_val;
		if (ir_val > ir_max) ir_max = ir_val;

		if (red_val < red_min) red_min = red_val;
		if (red_val > red_max) red_max = red_val;

		ir_sum += ir_val;
		red_sum += red_val;
	}

	// calculate AC (amplitude) and DC (average)
	uint32_t ir_ac = ir_max - ir_min;
	uint32_t red_ac = red_max - red_min;

	uint32_t ir_dc = ir_sum / pMAXHandle->SampleBuffer.count;
	uint32_t red_dc = red_sum / pMAXHandle->SampleBuffer.count;

	// check to avoid divide by zero
	if (ir_dc == 0 || red_dc == 0 || ir_ac == 0) return 0;

	// calculate ratio
	// scale by 10000 to keep precision due to integer division
	int32_t numerator  = (red_ac * 10000) / red_dc;
	int32_t denominator = (ir_ac * 10000) / ir_dc;

	// calculate the scaled ratio
	int32_t R_scaled = (numerator * 100) / denominator; // scale again for percentage

	// calculate SpO2 using linear approximation
	int32_t SpO2 = 110 - (25 * R_scaled) / 100;

	// limit result to valid range
	if (SpO2 > 100) SpO2 = 100;
	if (SpO2 < 0) SpO2 = 0;

	return (uint8_t)SpO2;

}
