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

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "main.h"		// Error_Handler

/*****************************************************************************/
/** MACRO DEFINITIONS ********************************************************/
/*****************************************************************************/

/* 태스크 우선순위 (숫자가 클수록 먼저) */
#define WDG_TASK_PRIO			( tskIDLE_PRIORITY + 5 )
#define CTRL_TASK_PRIO			( tskIDLE_PRIORITY + 4 )
#define COMM_TASK_PRIO			( tskIDLE_PRIORITY + 3 )
#define PC_TASK_PRIO			( tskIDLE_PRIORITY + 2 )

/* 스택 크기 (word = 4바이트) */
#define WDG_TASK_STACK			256
#define CTRL_TASK_STACK			2048
#define COMM_TASK_STACK			1024
#define PC_TASK_STACK			2048

/* 각 태스크는 한 바퀴 돈 뒤 1틱(1 ms) 쉰다. */
#define TASK_LOOP_DELAY_TICKS	1

/* 워치독: 50 ms마다 확인. 세 태스크가 모두 300 ms 안에 한 바퀴 돌았을 때만 IWDG를 갱신한다.
 * IWDG 타임아웃은 약 512 ms (LSI 32 kHz, 분주 4, 리로드 4095). */
#define WDG_CHECK_PERIOD_MS		50
#define WDG_ALIVE_TIMEOUT_MS	300

/*****************************************************************************/
/** DATATYPES ****************************************************************/
/*****************************************************************************/

typedef enum
{
	APP_TASK_CTRL,
	APP_TASK_COMM,
	APP_TASK_PC,
	APP_TASK_CNT
} app_task_et;

/*****************************************************************************/
/** FUNCTION DECLARATIONS ****************************************************/
/*****************************************************************************/

static void ctrl_task( void *arg );
static void comm_task( void *arg );
static void pc_task( void *arg );
static void wdg_task( void *arg );

/*****************************************************************************/
/** GLOBAL VARIABLES *********************************************************/
/*****************************************************************************/

extern IWDG_HandleTypeDef hiwdg;

/*****************************************************************************/
/** LOCAL VARIABLES **********************************************************/
/*****************************************************************************/

static AppTimerData_ut can_start_delay_timer = { .All = 0 };
static AppTimerData_ut run_led_toggle_timer = { .All = 0 };
static bool run_led_status = true;

/* 모듈 함수 하나를 실행하는 동안 다른 태스크의 모듈 함수가 끼어들지 못하게 하는 잠금.
 * 기존 모듈은 슈퍼루프에서 하나씩 차례로 불린다고 보고 짜여 있어서(CFG, MBSDB, SMPSCMD 등 공유),
 * 함수 단위로는 기존처럼 한 번에 하나만 돈다. 태스크 전환은 모듈 함수 사이에서만 일어난다. */
static SemaphoreHandle_t app_lock = NULL;

static volatile TickType_t task_alive_tick[ APP_TASK_CNT ];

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
 * @brief 태스크를 만들고 스케줄러를 시작한다. 돌아오지 않는다.
 *****************************************************************************/
void UserApplication_Start( void )
{
	app_lock = xSemaphoreCreateMutex();
	if( NULL == app_lock )
	{
		Error_Handler();
	}

	if( ( pdPASS != xTaskCreate( wdg_task, "wdg", WDG_TASK_STACK, NULL, WDG_TASK_PRIO, NULL ) )
		|| ( pdPASS != xTaskCreate( ctrl_task, "ctrl", CTRL_TASK_STACK, NULL, CTRL_TASK_PRIO, NULL ) )
		|| ( pdPASS != xTaskCreate( comm_task, "comm", COMM_TASK_STACK, NULL, COMM_TASK_PRIO, NULL ) )
		|| ( pdPASS != xTaskCreate( pc_task, "pc", PC_TASK_STACK, NULL, PC_TASK_PRIO, NULL ) ) )
	{
		Error_Handler();
	}

	vTaskStartScheduler();

	/* 힙이 모자라 idle 태스크를 못 만들면 여기로 온다. */
	Error_Handler();
}

/******************************************************************************
 * @brief 잠금을 잡고 모듈 함수 하나를 실행한다.
 *****************************************************************************/
static void app_run( void ( *fn )( void ) )
{
	xSemaphoreTake( app_lock, portMAX_DELAY );
	fn();
	xSemaphoreGive( app_lock );
}

/******************************************************************************
 * @brief RUN LED 점멸 (운전 중 0.1초, 정지 중 0.5초)
 *****************************************************************************/
static void run_led_task( void )
{
	if( AppTimer.IsExpired( &run_led_toggle_timer ) )
	{
		AppTimer.Start( &run_led_toggle_timer, CFG.system.Run ? 0.1f : 0.5f );

		DIO.Output( LED_RUN, run_led_status );

		run_led_status = !run_led_status;
	}
}

/******************************************************************************
 * @brief 부팅 5초 뒤 CAN 시작
 *****************************************************************************/
static void can_start_task( void )
{
	if( AppTimer.IsExpired( &can_start_delay_timer ) )
	{
		AppTimer.Stop( &can_start_delay_timer );
		CAN.Start();
	}
}

/******************************************************************************
 * @brief 제어 태스크 한 바퀴 시간 갱신 (로그의 scan time)
 *****************************************************************************/
static void scan_time_task( void )
{
	AppTimer.Scan_Time.Update( true );
}

/******************************************************************************
 * @brief 제어 태스크: 온도 측정 → 제어 → 출력 → SMPS 통신 → 고장 확인
 *****************************************************************************/
static void ctrl_task( void *arg )
{
	( void )arg;

	for( ;; )
	{
		app_run( run_led_task );
		app_run( AD7124Task );
		app_run( TemperatureTask );
		app_run( ControllerTask );
		app_run( OutputTask );
		//app_run( TestSmpsTask );
		app_run( ModbusMasterTask );
		app_run( FaultCheckTask );
		app_run( LogicTask );
		app_run( scan_time_task );

		task_alive_tick[ APP_TASK_CTRL ] = xTaskGetTickCount();
		vTaskDelay( TASK_LOOP_DELAY_TICKS );
	}
}

/******************************************************************************
 * @brief PLC 통신 태스크: CAN, UART 수신, Modbus 슬레이브
 *****************************************************************************/
static void comm_task( void *arg )
{
	( void )arg;

	for( ;; )
	{
		app_run( can_start_task );
		app_run( CanRxTask );
		app_run( CanTxTask );
		app_run( UartRxTask );
		app_run( ModbusSlaveTask );

		task_alive_tick[ APP_TASK_COMM ] = xTaskGetTickCount();
		vTaskDelay( TASK_LOOP_DELAY_TICKS );
	}
}

/******************************************************************************
 * @brief PC 통신 태스크: USB CDC, 시험 명령(또는 터미널)
 *****************************************************************************/
static void pc_task( void *arg )
{
	( void )arg;

	for( ;; )
	{
		app_run( UsbCdcTask );
#if defined( USE_LEGACY_TERMINAL )
		app_run( TerminalTask );
#else
		app_run( TestFuncTask );
#endif

		task_alive_tick[ APP_TASK_PC ] = xTaskGetTickCount();
		vTaskDelay( TASK_LOOP_DELAY_TICKS );
	}
}

/******************************************************************************
 * @brief 워치독 태스크: 세 태스크가 모두 돌고 있을 때만 IWDG를 갱신한다.
 *        한 태스크라도 멈추면 갱신이 끊겨 약 0.5초 뒤 리셋된다.
 *****************************************************************************/
static void wdg_task( void *arg )
{
	( void )arg;
	TickType_t last_wake = xTaskGetTickCount();

	for( ;; )
	{
		const TickType_t now = xTaskGetTickCount();
		bool all_alive = true;

		for( int i = 0; i < APP_TASK_CNT; i++ )
		{
			if( ( TickType_t )( now - task_alive_tick[ i ] ) > pdMS_TO_TICKS( WDG_ALIVE_TIMEOUT_MS ) )
			{
				all_alive = false;
			}
		}

		if( all_alive )
		{
			HAL_IWDG_Refresh( &hiwdg );
		}

		vTaskDelayUntil( &last_wake, pdMS_TO_TICKS( WDG_CHECK_PERIOD_MS ) );
	}
}

/******************************************************************************
 * @brief FreeRTOS 틱 훅 (1 ms, SysTick 인터럽트 안)
 *****************************************************************************/
void vApplicationTickHook( void )
{
	AppTimer_Tick_Handler();
}

/******************************************************************************
 * @brief 스택 넘침: 멈추고 IWDG 리셋을 기다린다. 디버거로 task_name을 볼 수 있다.
 *****************************************************************************/
void vApplicationStackOverflowHook( TaskHandle_t task, char *task_name )
{
	( void )task;
	( void )task_name;
	__disable_irq();
	for( ;; );
}

/******************************************************************************
 * @brief 힙 부족: 멈추고 IWDG 리셋을 기다린다.
 *****************************************************************************/
void vApplicationMallocFailedHook( void )
{
	__disable_irq();
	for( ;; );
}
