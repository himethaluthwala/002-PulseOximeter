/*
 * max30102_driver.c
 *
 *  Created on: Oct 30, 2025
 *      Author: himethaluthwala
 */


#include "max30102_driver.h"

/*
 * Function name:			WriteRegister
 *
 * Description:				Write a value to the specified MAX30102 register
 *
 * Parameter 1:				Handler for the MAX30102 sensor
 * Parameter 2:				Address of the register
 * Parameter 3:				Value to be sent
 * Parameter 4: 			Repeated start (enable / disable)
 *
 * Return:					None
 *
 * Notes:					This is a blocking call
 *
 */

static void WriteRegister(MAX30102_Handle_t* pHandle, uint8_t reg, uint8_t value, const uint8_t Sr) {

	uint8_t data[2] = {reg, value};

	I2C_MasterSendData(&pHandle->I2CHandle, data, sizeof(data), MAX30102_SLAVEADDR, Sr);

}

/*
 * Function name:			ReadRegister
 *
 * Description:				Read a value from the specified MAX30102 register
 *
 * Parameter 1:				Handler for the MAX30102 sensor
 * Parameter 2:				Address of the register
 * Parameter 3:				Repeated start (enable / disable)
 *
 * Return:					Value from the register
 *
 * Notes:					This is a blocking call
 *
 */

static uint8_t ReadRegister(MAX30102_Handle_t* pHandle, uint8_t reg, const uint8_t Sr) {

	uint8_t value;

	I2C_MasterSendData(&pHandle->I2CHandle, &reg, 1, MAX30102_SLAVEADDR, ENABLE);
	I2C_MasterReceiveData(&pHandle->I2CHandle, &value, 1, MAX30102_SLAVEADDR, Sr);

	return value;

}

/*
 * Function name:			ReadSample
 *
 * Description:				Read raw red and IR samples from the MAX30102 FIFO Data Register
 *
 * Parameter 1:				Handler for the MAX30102 sensor
 * Parameter 2:				Current index of the red and IR buffers
 *
 * Return:					None
 *
 * Notes:					This is a blocking call
 *
 */

static void ReadSample(MAX30102_Handle_t* pHandle, const uint32_t index) {

	uint8_t samples[6];
	uint32_t temp = 0;
	uint8_t reg = FIFO_DR;

	I2C_MasterSendData(&pHandle->I2CHandle, &reg, 1, MAX30102_SLAVEADDR, ENABLE);
	I2C_MasterReceiveData(&pHandle->I2CHandle, samples, 6, MAX30102_SLAVEADDR, DISABLE);

	// build red sample
	temp |= (samples[0] << 16);
	temp |= (samples[1] << 8);
	temp |= samples[2];
	temp &= 0x3FFFF;		// masks to 18 bit ADC value

	pHandle->SampleBuffer.red[index] = temp;
	temp = 0;

	// build IR sample
	temp |= (samples[3] << 16);
	temp |= (samples[4] << 8);
	temp |= samples[5];
	temp &= 0x3FFFF;

	pHandle->SampleBuffer.ir[index] = temp;

}

/*
 * Function name:			MovingAverageFilter
 *
 * Description:				Rewrites raw sensor values as the average of the next 4 values
 *
 * Parameter 1:				Buffer that stores raw sensor data
 * Parameter 2:				Number of samples
 *
 * Return:					None
 *
 * Notes:					None
 *
 */

static void MovingAverageFilter(uint32_t* buffer, const uint8_t count) {

	// array to store previous elements
	uint32_t history[4];

	for (int i = 0; i < 4; ++i) history[i] = buffer[0];

	for (uint8_t i = 0; i < count; ++i) {
		// shift elements
		history[0] = history[1];
		history[1] = history[2];
		history[2] = history[3];
		history[3] = buffer[i];

		// calculate average and write back value
		buffer[i] = (history[0] + history[1] + history[2] + history[3]) / 4;
	}

}

/*
 * Function name:			MAX30102_Init
 *
 * Description:				Initialises the MAX30102 sensor
 *
 * Parameter 1:				Pointer to the sensor handle structure
 *
 * Return:					None
 *
 * Notes:					This is a blocking call
 *
 */

void MAX30102_Init(MAX30102_Handle_t* pHandle) {

	// confirm part ID
	if (MAX30102_PARTID != ReadRegister(pHandle, PART_ID, DISABLE)) {
		// error...
		__NOP();
	}

	uint8_t tempreg = 0;

	// reset sensor
	WriteRegister(pHandle, MODE_CFGR, (1 << MAX30102_MODECFGR_RESET), ENABLE);

	// wait until RESET bit clears
	while (ReadRegister(pHandle, MODE_CFGR, ENABLE) & (1 << MAX30102_MODECFGR_RESET));

	// reset FIFO pointers
	WriteRegister(pHandle, FIFO_WP, 0x00, ENABLE);
	WriteRegister(pHandle, FIFO_RP, 0x00, ENABLE);
	WriteRegister(pHandle, FIFO_OVFC, 0x00, ENABLE);

	// configure FIFO
	tempreg |= (0x0F << MAX30102_FIFOCFGR_FIFO_AFULL);		// FIFO almost full = 15
	tempreg |= (2 << MAX30102_FIFOCFGR_SMP_AVG); 	  		// 4 samples averaged per FIFO sample
	tempreg |= (1 << MAX30102_FIFOCFGR_FIFO_ROE); 	  		// FIFO roll over enabled
	WriteRegister(pHandle, FIFO_CFGR, tempreg, ENABLE);

	// configure SPO2 settings
	tempreg = 0;
	tempreg |= (pHandle->MAX30102_Config.SpO2_SampleRate << MAX30102_SPO2CFGR_SR);
	tempreg |= (pHandle->MAX30102_Config.LED_PulseWidth << MAX30102_SPO2CFGR_LED_PW);
	tempreg |= (MAX30102_ADCR_8192NA << MAX30102_SPO2CFGR_ADC_RGE);
	WriteRegister(pHandle, SPO2_CFGR, tempreg, ENABLE);

	// configure LED current
	WriteRegister(pHandle, LED1_PA, MAX30102_LEDCURR_12MA, ENABLE);
	WriteRegister(pHandle, LED2_PA, MAX30102_LEDCURR_12MA, ENABLE);

	// configure sensor mode
	tempreg = 0;
	tempreg = ReadRegister(pHandle, MODE_CFGR, ENABLE);
	tempreg &= 0xF8; 		// clears last 3 bits
	tempreg |= (pHandle->MAX30102_Config.Sensor_Mode << MAX30102_MODECFGR_MODE);
	tempreg &= ~(1 << MAX30102_MODECFGR_RESET); 	// clear RESET bit
	WriteRegister(pHandle, MODE_CFGR, tempreg, DISABLE);

}

/*
 * Function name:			MAX30102_Reset
 *
 * Description:				Resets the MAX30102 sensor
 *
 * Parameter 1:				Pointer to the sensor handle structure
 *
 * Return:					None
 *
 * Notes:					This is a blocking call
 *
 */

void MAX30102_Reset(MAX30102_Handle_t* pHandle) {

	// set the RESET bit in the mode configuration register
	WriteRegister(pHandle, MODE_CFGR, (1 << MAX30102_MODECFGR_RESET), DISABLE);

}

/*
 * Function name:			MAX30102_FIFORead
 *
 * Description:				Reads raw sensor data into the red and IR buffers
 *
 * Parameter 1:				Pointer to the sensor handle structure
 *
 * Return:					Number of samples read
 *
 * Notes:					This is a blocking call
 *
 */

uint8_t MAX30102_FIFORead(MAX30102_Handle_t* pHandle) {

	uint8_t num_samples;
	uint32_t* pIR_buffer = pHandle->SampleBuffer.ir;
	uint32_t* pRED_buffer = pHandle->SampleBuffer.red;

	uint8_t write_ptr = ReadRegister(pHandle, FIFO_WP, ENABLE) & 0x1F;
	uint8_t read_ptr = ReadRegister(pHandle, FIFO_RP, DISABLE) & 0x1F;

	if (write_ptr >= read_ptr) {
		num_samples = write_ptr - read_ptr;
	} else {
		num_samples = write_ptr + (FIFO_MAX - read_ptr);
	}

	if (num_samples == 0 || num_samples > FIFO_MAX) return 0;

	// shift existing data left
	for (uint8_t i = 0; i < SAMPLE_MAX - num_samples; i++) {
		pIR_buffer[i] = pIR_buffer[i + num_samples];
		pRED_buffer[i] = pRED_buffer[i + num_samples];
	}

	// read new samples and add to end of buffer
	for (uint8_t i = 0; i < num_samples; i++) {
		ReadSample(pHandle, i + SAMPLE_MAX - num_samples);
	}

	if (pHandle->SampleBuffer.count < SAMPLE_MAX) {
		pHandle->SampleBuffer.count += num_samples;
		if (pHandle->SampleBuffer.count > SAMPLE_MAX) {
			pHandle->SampleBuffer.count = SAMPLE_MAX;
		}
	}

	return num_samples;

}

/*
 * Function name:			MAX30102_CalculateSpO2
 *
 * Description:				Calculates the SpO2 from the current data in the red and IR buffers
 *
 * Parameter 1:				Pointer to the sensor handle structure
 *
 * Return:					Blood oxygen concentration (0 - 100%)
 *
 * Notes:					None
 *
 */

uint32_t MAX30102_CalculateSpO2(MAX30102_Handle_t* pHandle) {

	uint8_t num_samples = pHandle->SampleBuffer.count;
	uint32_t* pIR_buffer = pHandle->SampleBuffer.ir;
	uint32_t* pRED_buffer = pHandle->SampleBuffer.red;

	// filter the buffer data
	MovingAverageFilter(pIR_buffer, num_samples);
	MovingAverageFilter(pRED_buffer, num_samples);

	// set min/max to the first sample of each LED
	uint32_t ir_min = pIR_buffer[0];
	uint32_t ir_max = ir_min;
	uint32_t red_min = pRED_buffer[0];
	uint32_t red_max = red_min;

	uint32_t ir_sum = 0;
	uint32_t red_sum = 0;

	// loop through the samples
	for (uint32_t i = 0; i < num_samples; i++) {
		uint32_t ir_val = pIR_buffer[i];
		uint32_t red_val = pRED_buffer[i];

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

	uint32_t ir_dc = ir_sum / num_samples;
	uint32_t red_dc = red_sum / num_samples;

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

	return SpO2;

}
