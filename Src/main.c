/*
 * main.c
 *
 *  Created on: Oct 6, 2025
 *      Author: himethaluthwala
 */


#include <ssd1306_driver.h>
#include <max30102_driver.h>


SSD1306_Handle_t 	SSD1306Handle;
MAX30102_Handle_t	MAX30102Handle;


/*
 * SSD1306 / SPI2 Pins
 * SCLK			PB13
 * SDIN			PB15
 * Alternate function mode 5
 */

void SPI2_GPIO_Inits(void) {

	// clear memory values of structures
	memset(&SSD1306Handle.SCLK_Handle, 0, sizeof(SSD1306Handle.SCLK_Handle));
	memset(&SSD1306Handle.SDIN_Handle, 0, sizeof(SSD1306Handle.SDIN_Handle));

	// SCLK
	SSD1306Handle.SCLK_Handle.pGPIOx = GPIOB;
	SSD1306Handle.SCLK_Handle.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_13;
	SSD1306Handle.SCLK_Handle.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_ALTFN;
	SSD1306Handle.SCLK_Handle.GPIO_PinConfig.GPIO_PinAltFunMode = 5;
	SSD1306Handle.SCLK_Handle.GPIO_PinConfig.GPIO_PinOPType = GPIO_OP_TYPE_PP;
	SSD1306Handle.SCLK_Handle.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_NO_PUPD;
	SSD1306Handle.SCLK_Handle.GPIO_PinConfig.GPIO_PinSpeed = GPIO_SPEED_FAST;
	GPIO_Init(&SSD1306Handle.SCLK_Handle);

	// MOSI / SDIN
	SSD1306Handle.SDIN_Handle.pGPIOx = GPIOB;
	SSD1306Handle.SDIN_Handle.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_15;
	SSD1306Handle.SDIN_Handle.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_ALTFN;
	SSD1306Handle.SDIN_Handle.GPIO_PinConfig.GPIO_PinAltFunMode = 5;
	SSD1306Handle.SDIN_Handle.GPIO_PinConfig.GPIO_PinOPType = GPIO_OP_TYPE_PP;
	SSD1306Handle.SDIN_Handle.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_NO_PUPD;
	SSD1306Handle.SDIN_Handle.GPIO_PinConfig.GPIO_PinSpeed = GPIO_SPEED_FAST;
	GPIO_Init(&SSD1306Handle.SDIN_Handle);

}


void SPI2_Inits(void) {

	// clear memory values of structures
	memset(&SSD1306Handle.SPIHandle, 0, sizeof(SSD1306Handle.SPIHandle));

	SSD1306Handle.SPIHandle.pSPIx = SPI2;
	SSD1306Handle.SPIHandle.SPI_Config.SPI_DeviceMode = SPI_DEVICE_MODE_MASTER;
	SSD1306Handle.SPIHandle.SPI_Config.SPI_BusConfig = SPI_BUS_CONFIG_FD;		// full duplex mode
	SSD1306Handle.SPIHandle.SPI_Config.SPI_DFF = SPI_DFF_8BITS;
	SSD1306Handle.SPIHandle.SPI_Config.SPI_SclkSpeed = SPI_SCLK_SPEED_DIV4;		// 4 MHz
	SSD1306Handle.SPIHandle.SPI_Config.SPI_CPOL = SPI_CPOL_LOW;
	SSD1306Handle.SPIHandle.SPI_Config.SPI_CPHA = SPI_CPHA_LOW;
	SSD1306Handle.SPIHandle.SPI_Config.SPI_SSM = SPI_SSM_EN;		// software slave management enabled for NSS pin;

	SPI_Init(&SSD1306Handle.SPIHandle);

}


/*
 * RESET  	PC5
 * DC  		PC0
 * CS		PB12
 */

void SSD1306_GPIO_Inits(void) {

	// clear memory values of structures
	memset(&SSD1306Handle.RESET_Handle, 0, sizeof(SSD1306Handle.RESET_Handle));
	memset(&SSD1306Handle.DC_Handle, 0, sizeof(SSD1306Handle.DC_Handle));
	memset(&SSD1306Handle.CS_Handle, 0, sizeof(SSD1306Handle.CS_Handle));

	SSD1306Handle.RESET_Handle.pGPIOx = GPIOC;
	SSD1306Handle.RESET_Handle.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_5;
	SSD1306Handle.RESET_Handle.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_OUT;
	SSD1306Handle.RESET_Handle.GPIO_PinConfig.GPIO_PinOPType = GPIO_OP_TYPE_PP;
	SSD1306Handle.RESET_Handle.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_NO_PUPD;
	SSD1306Handle.RESET_Handle.GPIO_PinConfig.GPIO_PinSpeed = GPIO_SPEED_FAST;
	GPIO_Init(&SSD1306Handle.RESET_Handle);

	SSD1306Handle.DC_Handle.pGPIOx = GPIOC;
	SSD1306Handle.DC_Handle.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_0;
	SSD1306Handle.DC_Handle.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_OUT;
	SSD1306Handle.DC_Handle.GPIO_PinConfig.GPIO_PinOPType = GPIO_OP_TYPE_PP;
	SSD1306Handle.DC_Handle.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_NO_PUPD;
	SSD1306Handle.DC_Handle.GPIO_PinConfig.GPIO_PinSpeed = GPIO_SPEED_FAST;
	GPIO_Init(&SSD1306Handle.DC_Handle);

	SSD1306Handle.CS_Handle.pGPIOx = GPIOB;
	SSD1306Handle.CS_Handle.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_12;
	SSD1306Handle.CS_Handle.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_OUT;
	SSD1306Handle.CS_Handle.GPIO_PinConfig.GPIO_PinOPType = GPIO_OP_TYPE_PP;
	SSD1306Handle.CS_Handle.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_NO_PUPD;
	SSD1306Handle.CS_Handle.GPIO_PinConfig.GPIO_PinSpeed = GPIO_SPEED_FAST;
	GPIO_Init(&SSD1306Handle.CS_Handle);

}


void UserButton_GPIO_Inits(void) {

	GPIO_Handle_t GPIO_Btn;

	// clear memory values of structures
	memset(&GPIO_Btn, 0, sizeof(GPIO_Btn));

	// User button connected to PA0
	GPIO_Btn.pGPIOx = GPIOA;
	GPIO_Btn.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_0;
	GPIO_Btn.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_IT_RT;		// rising edge trigger
	GPIO_Btn.GPIO_PinConfig.GPIO_PinOPType = GPIO_OP_TYPE_PP;
	GPIO_Btn.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_NO_PUPD;
	GPIO_Btn.GPIO_PinConfig.GPIO_PinSpeed = GPIO_SPEED_FAST;
	GPIO_Init(&GPIO_Btn);

	// Button IRQ configurations
	GPIO_IRQPriorityConfig(IRQ_NO_EXTI0, NVIC_IRQ_PRI15);
	GPIO_IRQInterruptConfig(IRQ_NO_EXTI0, ENABLE);

}


/*
 * MAX30102 / I2C2 Pins
 * SCL --> PB10
 * SDA --> PB11
 */

void I2C2_GPIO_Inits(void) {

	GPIO_Handle_t I2CPins;

	memset(&I2CPins, 0, sizeof(I2CPins));

	I2CPins.pGPIOx = GPIOB;
	I2CPins.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_ALTFN;
	I2CPins.GPIO_PinConfig.GPIO_PinAltFunMode = 4;
	I2CPins.GPIO_PinConfig.GPIO_PinOPType = GPIO_OP_TYPE_OD;
	I2CPins.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_NO_PUPD;
	I2CPins.GPIO_PinConfig.GPIO_PinSpeed = GPIO_SPEED_FAST;

	// SCL
	I2CPins.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_10;
	GPIO_Init(&I2CPins);

	// SDA
	I2CPins.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_11;
	GPIO_Init(&I2CPins);

}


void I2C2_Inits(void) {

	memset(&MAX30102Handle.I2CHandle, 0, sizeof(MAX30102Handle.I2CHandle));

	MAX30102Handle.I2CHandle.pI2Cx = I2C2;
	MAX30102Handle.I2CHandle.I2C_Config.I2C_SCLSpeed = I2C_SCL_SPEED_SM;
	MAX30102Handle.I2CHandle.I2C_Config.I2C_ACKControl = I2C_ACK_ENABLE;
	MAX30102Handle.I2CHandle.I2C_Config.I2C_DeviceAddress = 0x61;
	MAX30102Handle.I2CHandle.I2C_Config.I2C_FMDutyCycle = I2C_FM_DUTY_2;

	I2C_Init(&MAX30102Handle.I2CHandle);

}


void Sensor_Init(void) {

	MAX30102Handle.MAX30102_Config.Sensor_Mode = MAX30102_MODE_SPO2;
	MAX30102Handle.MAX30102_Config.LED_PulseWidth = MAX30102_PW_411US;
	MAX30102Handle.MAX30102_Config.SpO2_SampleRate = MAX30102_SR_100HZ;
	MAX30102Handle.MAX30102_Config.SpO2_ADCRange = MAX30102_ADCR_4096NA;

	MAX30102_Init(&MAX30102Handle);

}


void Test_FIFORead(void) {

	MAX30102Handle.SampleBuffer.count = 0;

	while (MAX30102Handle.SampleBuffer.count < 50) {
		MAX30102_FIFORead(&MAX30102Handle);
		delay(10);
	}

	// breakpoint here

	__NOP();

}


int main(void) {

	uint8_t last_spo2;

	/*
	// initialise SPI2 peripheral
	SPI2_GPIO_Inits();
	SPI2_Inits();
	SPI_SSIConfig(SPI2, ENABLE); // SSI bit to 1 to avoid mode fault with he NSS during software slave management
	SPI_PeripheralControl(SPI2, ENABLE); // enable the SPI2 peripheral before data is sent

	// initialise the OLED screen
	SSD1306_GPIO_Inits();
	SSD1306_Init(&SSD1306Handle);

	// initialise the user button
	UserButton_GPIO_Inits();
	*/

	// initialise I2C1 peripheral
	I2C2_GPIO_Inits();
	I2C2_Inits();
	I2C_PeripheralControl(I2C2, ENABLE);
	I2C_ManageACK(I2C2, ENABLE);

	delay(50);

	// run dummy data transmission
	I2C_WakeupBus(&MAX30102Handle.I2CHandle, MAX30102_SLAVEADDR);

	// initialise the MAX30102 sensor
	Sensor_Init();

	// main loop
	while (1) {
		// read raw red and IR values
		MAX30102_FIFORead(&MAX30102Handle);

		// calculate and display current SpO2
		if (MAX30102Handle.SampleBuffer.count == SAMPLE_MAX) {
			uint8_t current_spo2 = MAX30102_CalculateSpO2(&MAX30102Handle);
			break;
			//if (current_spo2 != last_spo2)
			//	SSD1306_DisplayValue(&SSD1306Handle, spo2_value);
		}

	}

	delay(50);

	MAX30102_Reset(&MAX30102Handle);
	I2C_DeInit(MAX30102Handle.I2CHandle.pI2Cx);

	return 0;

}


void EXTI0_IRQHandler(void) {

	delay(100);		// 200ms delay to avoid button de-bouncing
	GPIO_IRQHandling(GPIO_PIN_NO_0);

	// power down display
	SSD1306_PowerDown(&SSD1306Handle);

}
