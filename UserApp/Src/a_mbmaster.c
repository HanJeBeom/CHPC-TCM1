/******************************************************************************
 * @file a_mbmaster.c
 * @author Seo Yujeong (yjseo@gst-in.com)
 * @brief 
 * @version 0.1
 * @date 2024-04-03
 * 
 * @copyright Copyright (c) 2024 Global Standard Technology Co., Ltd.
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

#define SMPS_REPLY_GAP_SEC 0.010f   // 정상 응답 처리 후 다음 요청까지 대기
#define SMPS_GUARD_SEC     0.050f   // 브로드캐스트 또는 응답 검증 실패 시 기존 간격 유지
//#define RECEIVE_TIMEOUT 2.0f  // 장석주D 요청 (정성민B) 2025-09-09
#define RECEIVE_TIMEOUT 0.5f

/* 제어기 동기: SMPS 쓰기는 이 SMPS의 최신 읽기 응답으로 계산한 MV가 나올 때까지 기다린다.
 * 보통 1~2 ms 안에 준비된다. 이 시간이 지나면 그때 MV로 보낸다. */
#define SYNC_WRITE_WAIT_MAX 0.1f

#define COMM_FAIL_TIME_DEFAULT 10.0f
#define COMM_FAIL_TIME_MIN 10.0f
#define COMM_FAIL_TIME_MAX 1000.0f

/*****************************************************************************/
/** DATATYPES ****************************************************************/
/*****************************************************************************/

typedef enum { MBM_SUCCESS, MBM_NOT_COMPLETED, MBM_TIMEOUT } mbm_status_et;

/*****************************************************************************/
/** FUNCTION DECLARATIONS ****************************************************/
/*****************************************************************************/

static void modbus_master_read_holding_reg_parser( uint8_t protocol, Modbus_Rx_st *modbus_rx, const DataBlock_st *db );
static void modbus_master_resp_preset_multiple_reg( uint8_t protocol, Modbus_Rx_st *modbus_rx, const DataBlock_st *db );
static mbm_status_et modbus_master( smps_cmd_st* SmpsCmd );

/*****************************************************************************/
/** LOCAL VARIABLES **********************************************************/
/*****************************************************************************/

static const Modbus_Master_st MBM = {
	.RxFrameCheck = ModbusMasterResponseFrameParse,
	.Query = ModbusMasterQueryBuild,
	.RxFrameParser =
	{
		[ Modbus_FunCode_Read_Holding_Reg ] = modbus_master_read_holding_reg_parser,
		[ Modbus_FunCode_Preset_Multiple_Reg ] = modbus_master_resp_preset_multiple_reg,
	},
};

static uint8_t rcvd_frame[ 256 ];
static uint8_t query_frame[ 256 ];
static uint32_t smps_read_sequence[ MAX_SMPS_ID ];
static uint32_t smps_last_read_tick_ms[ MAX_SMPS_ID ];
static uint8_t smps_has_read[ MAX_SMPS_ID ];
static uint32_t smps_write_sequence[ MAX_SMPS_ID ];
static uint32_t smps_timeout_count[ MAX_SMPS_ID ];
static uint8_t smps_last_read_failed[ MAX_SMPS_ID ];	// 마지막 읽기가 응답 없음/오류였으면 1 (쓰기 동기 대기를 건너뜀)
static AppTimerData_ut timerSyncWrite = { .All = 0 };	// 쓰기 동기 대기. 한 번에 칸 하나만 처리하므로 하나면 된다

/*****************************************************************************/
/** GLOBAL VARIABLES *********************************************************/
/*****************************************************************************/

/*****************************************************************************/
/** FUNCTION DEFINITIONS *****************************************************/
/*****************************************************************************/

/******************************************************************************
 * @brief modbus_master_read_holding_reg_parser
 *****************************************************************************/
static void modbus_master_read_holding_reg_parser( uint8_t protocol, Modbus_Rx_st *modbus_rx, const DataBlock_st *db )
{
	uint16_t index = modbus_rx->starting_address_read - db->HoldingsStart;
	uint16_t count = modbus_rx->byte_count / 2;

	if( index + count > db->HoldingsCnt ) return;

	for( uint16_t i = 0; i < count; ++ i )
	{
		db->Holdings[ index + i ] = modbus_rx->data_write[ i ];
	}
}

/******************************************************************************
 * @brief modbus_master_resp_preset_multiple_reg
 *****************************************************************************/
static void modbus_master_resp_preset_multiple_reg( uint8_t protocol, Modbus_Rx_st *modbus_rx, const DataBlock_st *db )
{
	( void )protocol;
	( void )modbus_rx;
	( void )db;
}

/******************************************************************************
 * @brief Set smps comm timeout bit
 * 
 * @param SmpsCmd 
 *****************************************************************************/
static void set_smps_comm_fail( smps_cmd_st* SmpsCmd )
{
	switch( SmpsCmd->smps_type )
	{
		case OUT_SMPS_CHPP_5521:
			MBM_READ_DB[ SmpsCmd->smps_id ].Holdings[ MBM_HR_CHPP_5521_FAULT_STATUS_OF_SMPS ] |= MBM_HR_CHPP_5521_COMM_FAIL_BIT;
			break;
		case OUT_SMPS_CHPP_8021:
			MBM_READ_DB[ SmpsCmd->smps_id ].Holdings[ MBM_HR_CHPP_8021_FAULT_STATUS_OF_SMPS ] |= MBM_HR_CHPP_8021_COMM_FAIL_BIT;
			break;
		default:
			break;
	}
}

/******************************************************************************
 * @brief modbus_master
 *****************************************************************************/
static mbm_status_et modbus_master( smps_cmd_st* SmpsCmd )
{
	AppTimerData_ut timerModbusFrame = SmpsCmd->timerModbusFrame;
	AppTimerData_ut timerTxWait = SmpsCmd->timerTxWait;
	AppTimerData_ut timerRecvTimeout = SmpsCmd->timerRecvTimeout;
	AppTimerData_ut timerCommTransactionTimeout = SmpsCmd->timerCommTransactionTimeout;
	uint16_t rcvd_length = SmpsCmd->rcvd_length;
	uint16_t old_rcvd_length = SmpsCmd->old_rcvd_length;
	Modbus_Rx_st modbus_rx = SmpsCmd->modbus_rx;
	mbm_status_et mbm_status = MBM_NOT_COMPLETED;
	uint8_t read_ok = 0;
	float tx_wait_delay = SMPS_GUARD_SEC;
	enum { MBM_INIT, QUERY_TO_SLAVE, RX_WAIT, RX_PARSER, TX_WAIT } stage = SmpsCmd->mbm_stage;

	float comm_fail_timeout = 60.0f;

#if 0
	// TODO: read from holding register for comm transaction error time
	comm_fail_timeout = MBS.Holdings[ MBM_HR_COMM_TRANSACTION_FAIL_TIMER ];
#endif
	if( comm_fail_timeout < COMM_FAIL_TIME_MIN )
	{
		comm_fail_timeout = COMM_FAIL_TIME_MIN;
	}
	else if( comm_fail_timeout > COMM_FAIL_TIME_MAX )
	{
		comm_fail_timeout = COMM_FAIL_TIME_MAX;
	}

	if( AppTimer.IsRun( &timerCommTransactionTimeout ) && AppTimer.IsExpired( &timerCommTransactionTimeout ) )
	{
		AppTimer.Stop( &timerCommTransactionTimeout );
		set_smps_comm_fail( SmpsCmd );
	}

	switch( stage )
	{
		default:
		case MBM_INIT:
			AppTimer.Stop( &timerModbusFrame );
			AppTimer.Stop( &timerTxWait );
			AppTimer.Stop( &timerRecvTimeout );
			/* timerCommTransactionTimeout은 여기서 끄지 않는다. 정상 응답 때만 다시 시작해야
			 * 응답이 60초 이상 없을 때 통신 실패 비트가 선다. */
			stage = QUERY_TO_SLAVE;
			break;

		case QUERY_TO_SLAVE:
			/* 제어기 동기: 쓰기 직전에 최신 MV로 전력 값을 다시 채운다.
			 * 방금 받은 읽기 응답으로 아직 계산 전이면 계산될 때까지 기다린다(최대 SYNC_WRITE_WAIT_MAX).
			 * 마지막 읽기가 실패했으면 기다릴 응답이 없으므로 바로 보낸다. */
			if( ( SMPS_CMD_WRITE == SmpsCmd->smps_func )
				&& ( BRAODCAST_ID < SmpsCmd->smps_id ) && ( SmpsCmd->smps_id < MAX_SMPS_ID ) )
			{
				const uint8_t mv_ready = OutputSmpsPrepareWrite( SmpsCmd->smps_id );

				if( !mv_ready && !smps_last_read_failed[ SmpsCmd->smps_id ] )
				{
					if( !AppTimer.IsRun( &timerSyncWrite ) )
					{
						AppTimer.Start( &timerSyncWrite, SYNC_WRITE_WAIT_MAX );
					}
					if( !AppTimer.IsExpired( &timerSyncWrite ) )
					{
						break;
					}
				}
				AppTimer.Stop( &timerSyncWrite );
			}

			/* 앞 회차의 늦은 응답이 남아 있으면 이번 응답으로 잘못 읽히므로 보내기 전에 비운다. */
			for( int i = 0; i < 8; i++ )
			{
				if( UART.Read( UART_SMPS, rcvd_frame, sizeof( rcvd_frame ) ) <= 0 ) break;
			}

			rcvd_length = 0;
			old_rcvd_length = 0;
			rcvd_length = MBM.Query( 'R', SmpsCmd->smps_id, SmpsCmd->mbm_fcode, SmpsCmd->mbm_addr, SmpsCmd->mbm_qty, 0, 0, SmpsCmd->DBlock, query_frame );
			UART.Write( UART_SMPS, query_frame, rcvd_length );
			if( !AppTimer.IsRun( &timerCommTransactionTimeout ) )
			{
				AppTimer.Start( &timerCommTransactionTimeout, comm_fail_timeout );
			}

			rcvd_length = 0;

			if( SmpsCmd->smps_id == 0 )
			{
				AppTimer.Start( &timerTxWait, SMPS_GUARD_SEC );
				stage = TX_WAIT;
			}
			else
			{
				AppTimer.Start( &timerRecvTimeout, RECEIVE_TIMEOUT );
				stage = RX_WAIT;
			}
			break;

		case RX_WAIT:
			rcvd_length += UART.Read( UART_SMPS, &rcvd_frame[ rcvd_length ], sizeof( rcvd_frame ) - rcvd_length );

			if( rcvd_length && ( old_rcvd_length != rcvd_length ) )
			{
				float rtu_frame_time = RTU_FRAME_IDLE_MIN;

				AppTimer.Stop( &timerRecvTimeout );
				if( UART.PORT[ UART_SMPS ]->handle->Init.BaudRate <= 19200 )
				{
					rtu_frame_time = MAX_BITS_PER_CHAR / UART.PORT[ UART_SMPS ]->handle->Init.BaudRate * RTU_FRAME_IDLE_CHAR * SAFETY_FACTOR;
				}
				AppTimer.Start( &timerModbusFrame, rtu_frame_time );
				old_rcvd_length = rcvd_length;
			}

			if( AppTimer.IsRun( &timerModbusFrame ) && AppTimer.IsExpired( &timerModbusFrame ) )
			{
				AppTimer.Stop( &timerModbusFrame );
				stage = RX_PARSER;
			}

			if( AppTimer.IsRun( &timerRecvTimeout ) && AppTimer.IsExpired( &timerRecvTimeout ) )
			{
				AppTimer.Stop( &timerRecvTimeout );

				if( ( SMPS_CMD_READ == SmpsCmd->smps_func ) && ( SmpsCmd->smps_id < MAX_SMPS_ID ) )
				{
					smps_last_read_failed[ SmpsCmd->smps_id ] = 1;
				}

				mbm_status = MBM_TIMEOUT;
				stage = MBM_INIT;
			}
			break;

		case RX_PARSER:
			memset( &modbus_rx, 0, sizeof( modbus_rx ) );
			if( Modbus_ExCode_Normal != MBM.RxFrameCheck( 'R', rcvd_frame, rcvd_length, &modbus_rx ) )
			{
				/* CRC 오류: 지금처럼 버린다. */
			}
			else if( ( modbus_rx.MBAP_Header.Unit_ID != SmpsCmd->smps_id )
					 || ( modbus_rx.function_code != SmpsCmd->mbm_fcode ) )
			{
				/* 다른 SMPS의 응답이거나 다른 명령의 늦은 응답이면 버린다.
				 * 받아들이면 다른 SMPS 칸에 값이 저장된다. 응답 없음으로 센다. */
				if( SmpsCmd->smps_id < MAX_SMPS_ID )
				{
					smps_timeout_count[ SmpsCmd->smps_id ]++;
				}
			}
			else
			{
				tx_wait_delay = SMPS_REPLY_GAP_SEC;
				// Restart Comm. Warning timer when normal response frame received
				AppTimer.Start( &timerCommTransactionTimeout, comm_fail_timeout );
				modbus_rx.starting_address_read = SmpsCmd->mbm_addr;
				if( MBM.RxFrameParser[ modbus_rx.function_code ] )
				{
					MBM.RxFrameParser[ modbus_rx.function_code ]( 'R', &modbus_rx, SmpsCmd->DBlock );
				}
				if( ( Modbus_FunCode_Read_Holding_Reg == modbus_rx.function_code )
					&& ( SmpsCmd->smps_id < MAX_SMPS_ID ) )
				{
					smps_read_sequence[ SmpsCmd->smps_id ]++;
					smps_last_read_tick_ms[ SmpsCmd->smps_id ] = HAL_GetTick();
					smps_has_read[ SmpsCmd->smps_id ] = 1;
					read_ok = 1;
				}
				if( ( Modbus_FunCode_Preset_Multiple_Reg == modbus_rx.function_code )
					&& ( SmpsCmd->smps_id < MAX_SMPS_ID ) )
				{
					smps_write_sequence[ SmpsCmd->smps_id ]++;
				}
			}

			if( ( SMPS_CMD_READ == SmpsCmd->smps_func ) && ( SmpsCmd->smps_id < MAX_SMPS_ID ) )
			{
				smps_last_read_failed[ SmpsCmd->smps_id ] = read_ok ? 0 : 1;
			}

			AppTimer.Start( &timerTxWait, tx_wait_delay );
			stage = TX_WAIT;
			break;

		case TX_WAIT:
			if( AppTimer.IsExpired( &timerTxWait ) )
			{
				AppTimer.Stop( &timerTxWait );
				memset( rcvd_frame, 0, sizeof( rcvd_frame ) );
				memset( query_frame, 0, sizeof( query_frame ) );
				stage = MBM_INIT;
				mbm_status = SUCCESS;
			}
			break;
	}

	SmpsCmd->timerModbusFrame = timerModbusFrame;
	SmpsCmd->timerTxWait = timerTxWait;
	SmpsCmd->timerRecvTimeout = timerRecvTimeout;
	SmpsCmd->timerCommTransactionTimeout = timerCommTransactionTimeout;
	SmpsCmd->rcvd_length = rcvd_length;
	SmpsCmd->old_rcvd_length = old_rcvd_length;
	SmpsCmd->modbus_rx = modbus_rx;

	SmpsCmd->mbm_stage = stage;

	return mbm_status;
}

/******************************************************************************
 * @brief Return the number of valid Read Holding Register responses.
 *****************************************************************************/
uint32_t ModbusMasterGetReadSequence( uint8_t smps_id )
{
	if( smps_id >= MAX_SMPS_ID ) return 0;
	return smps_read_sequence[ smps_id ];
}

/******************************************************************************
 * @brief Return the number of valid write responses.
 *****************************************************************************/
uint32_t ModbusMasterGetWriteSequence( uint8_t smps_id )
{
	if( smps_id >= MAX_SMPS_ID ) return 0;
	return smps_write_sequence[ smps_id ];
}

/******************************************************************************
 * @brief Return the number of transactions that ended without a response.
 *****************************************************************************/
uint32_t ModbusMasterGetTimeoutCount( uint8_t smps_id )
{
	if( smps_id >= MAX_SMPS_ID ) return 0;
	return smps_timeout_count[ smps_id ];
}

/******************************************************************************
 * @brief Return milliseconds since the last valid SMPS read response.
 *****************************************************************************/
uint32_t ModbusMasterGetDataAgeMs( uint8_t smps_id )
{
	if( ( smps_id >= MAX_SMPS_ID ) || !smps_has_read[ smps_id ] )
	{
		return UINT32_MAX;
	}
	return HAL_GetTick() - smps_last_read_tick_ms[ smps_id ];
}

/******************************************************************************
 * @brief ModbusMasterTask
 *****************************************************************************/
void ModbusMasterTask( void )
{
	static uint8_t cmd_idx = 0;

	/* 빈 칸은 한 번에 건너뛴다. 이 함수는 제어 태스크에서 1 ms마다 불리므로
	 * 빈 칸마다 한 번씩 넘기면 32칸을 한 바퀴 도는 데만 약 30 ms가 더 걸린다. */
	for( int i = 0; ( i < MAX_SMPS_CMD ) && ( SMPSCMD[ cmd_idx ].smps_func == SMPS_CMD_NONE ); i++ )
	{
		TICK_UP( cmd_idx, MAX_SMPS_CMD );
	}

	if( SMPSCMD[ cmd_idx ].smps_func != SMPS_CMD_NONE )
	{
		mbm_status_et status = MBM_NOT_COMPLETED;
		status = modbus_master( &SMPSCMD[ cmd_idx ] );
		switch (status)
		{
		case SUCCESS:
			SMPSCMD[ cmd_idx ].smps_func = SMPS_CMD_NONE;
			TICK_UP( cmd_idx, MAX_SMPS_CMD );
			break;
		case MBM_TIMEOUT:
			if( SMPSCMD[ cmd_idx ].smps_id < MAX_SMPS_ID )
			{
				smps_timeout_count[ SMPSCMD[ cmd_idx ].smps_id ]++;
			}
			SMPSCMD[ cmd_idx ].smps_func = SMPS_CMD_NONE;
			break;
		case MBM_NOT_COMPLETED:
			break;
		default:
			break;
		}
	}
}
