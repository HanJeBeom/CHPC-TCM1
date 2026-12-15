/******************************************************************************
 * @file a_appl.c
 * @author jylee1 (jylee1@gst-in.com)
 * @brief 
 * @version 0.1
 * @date 2023-04-27
 * 
 * @copyright Copyright (c) 2023 Global Standard Technology Co., Ltd.
 * 
 * All rights reserved.
 * This file is part of closed source software.
 * Unauthorized reproduction and redistribution prohibited.
 *****************************************************************************/

/*****************************************************************************/
/** INCLUDES *****************************************************************/
/*****************************************************************************/
#include "UserApp.h"

/*****************************************************************************/
/** MACRO DEFINITIONS ********************************************************/
/*****************************************************************************/

/*****************************************************************************/
/** DATATYPES ****************************************************************/
/*****************************************************************************/

/*****************************************************************************/
/** FUNCTION DECLARATIONS ****************************************************/
/*****************************************************************************/

/*****************************************************************************/
/** GLOBAL VARIABLES *********************************************************/
/*****************************************************************************/

/*****************************************************************************/
/** LOCAL VARIABLES **********************************************************/
/*****************************************************************************/

static AppTimerData_ut can_start_delay_timer = { .All = 0 };
static AppTimerData_ut run_led_toggle_timer = { .All = 0 };
static bool run_led_status = true;

/*****************************************************************************/
/** FUNCTION DEFINITIONS *****************************************************/
/*****************************************************************************/

/******************************************************************************
 * @brief 
 * 
 *****************************************************************************/
void UserApplication_Init( void )
{
	__HAL_DBGMCU_FREEZE_IWDG();
	__HAL_DBGMCU_FREEZE_WWDG();

	DIO.GetBoardID();

	AppTimer_Init();

	I2cInit();
	EepromInit();
	TCN75AInit();
	AD7124Init();
	AD5422Init();

	ControllerTaskInit();
	CanInit();
	UartInit();
	UsbCdcInit();

	CalibrationInit();
	TempInit();

#if !defined( USE_LEGACY_TERMINAL )
	TestFuncInit();
#endif

	ADC_MCU.Start();

	if( Sys.GetResetCause() != RESET_CAUSE_POWER_ON_POWER_DOWN_RESET )
	{
		int reset_cnt = 0;
		EEPR.Read( 0x079C, &reset_cnt, 4 );
		reset_cnt++;
		EEPR.Write( 0x079C, &reset_cnt, 4 );
	}

	AppTimer.Scan_Time.Update( false );

	AppTimer.Start( &can_start_delay_timer, 5.0F );
}

/******************************************************************************
 * @brief
 *
 *****************************************************************************/
void UserApplication( void )
{
	if( AppTimer.IsExpired( &run_led_toggle_timer ) )
	{
		AppTimer.Start( &run_led_toggle_timer, CFG.system.Run ? 0.1f : 0.5f );

		DIO.Output( LED_RUN, run_led_status );

		run_led_status = !run_led_status;
	}

	if( AppTimer.IsExpired( &can_start_delay_timer ) )
	{
		AppTimer.Stop( &can_start_delay_timer );
		CAN.Start();
	}

	CanRxTask();
	AD7124Task();
	TemperatureTask();
	ControllerTask();
	OutputTask();

	CanTxTask();

	UartRxTask();
	UsbCdcTask();

	//TestSmpsTask();
	ModbusMasterTask();
	ModbusSlaveTask();

	FaultCheckTask();

#if defined( USE_LEGACY_TERMINAL )
	TerminalTask();
#else
	TestFuncTask();
#endif

	LogicTask();

	AppTimer.Scan_Time.Update( true );
}
