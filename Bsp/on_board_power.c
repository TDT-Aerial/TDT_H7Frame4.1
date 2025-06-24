#include "on_board_power.h"


uint16_t pw_adc[2];
float voltage_factor = 1;
void pw_supply_adc_init()
{
	HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
	HAL_ADC_Start_DMA(&hadc1, (uint32_t *)pw_adc,2);
}
float get_pw_supply_voltage()
{
	//HAL_ADC_Start_DMA(&hadc1, (uint32_t *)pw_adc,2);
//	if ((pw_adc[0]*3.3f/65535)*11.0f*1.4f < 5)
//	{
//		PW_5V_OFF;
//	}
//	else
//	{
//		PW_5V_ON;
//	}
	return (pw_adc[0]*3.3f/65535)*11.0f*voltage_factor;
	
	
}