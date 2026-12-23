#ifndef A_PHASE_LAG_H
#define A_PHASE_LAG_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* ControlType 15. Seconds, degrees C, per-unit PI output. */
#define LAG_MIN_PERIOD_S      5.0f
#define LAG_MAX_PERIOD_S     60.0f
#define LAG_REVERSAL_C        0.05f
#define LAG_MIN_SWING_C       0.20f
#define LAG_MAX_ERROR_C       3.0f
#define LAG_MAX_CORRECTION    0.12f
#define LAG_HIGH_FREQ_GAIN    0.125f

enum { LAG_OBSERVE, LAG_ARMED, LAG_ACTIVE, LAG_REJECTED };

typedef struct
{
	float Sv, Extreme, Peak, Valley, Age;
	float LastPeriod, LastSwing, Period, Baseline;
	float LowPass, PoleSeconds;
	uint16_t State;
	bool Started, Falling, HavePeak;
} phase_lag_st;

/* One observation per confirmed PV peak. Use adjacent peaks to reduce
 * sensitivity to drift in the mean temperature. */
static inline void lag_cycle( phase_lag_st *s, float dt )
{
	const float swing = 0.5f * ( s->Peak + s->Extreme ) - s->Valley;
	const bool valid = s->Age >= LAG_MIN_PERIOD_S - dt && s->Age <= LAG_MAX_PERIOD_S + dt;
	const float period = fminf( LAG_MAX_PERIOD_S, fmaxf( s->Age, LAG_MIN_PERIOD_S ) );
	const bool consistent = valid && s->LastPeriod > 0.0f
		&& fabsf( period - s->LastPeriod ) <= 0.20f * s->LastPeriod
		&& swing >= LAG_MIN_SWING_C && s->LastSwing >= LAG_MIN_SWING_C
		&& fabsf( swing - s->LastSwing ) <= 0.25f * s->LastSwing;

	if( s->State == LAG_ACTIVE )
	{
		if( swing > 1.15f * s->Baseline )
		{
			s->State = LAG_REJECTED;
			s->PoleSeconds = 0.0f;
		}
		else if( consistent )
		{
			/* Reacquire a large shift after two matching cycles. Changing
			 * the pole leaves the existing low-pass state continuous. */
			const float pair = 0.5f * ( period + s->LastPeriod );
			if( fabsf( pair - s->Period ) > 0.25f * s->Period )
				s->Period = pair;
			else
				s->Period += 0.25f * ( period - s->Period );
		}
	}
	else if( consistent )
	{
		s->Baseline = 0.5f * ( swing + s->LastSwing );
		s->Period = 0.5f * ( period + s->LastPeriod );
		s->State = LAG_ARMED;
	}
	s->LastPeriod = valid ? period : 0.0f;
	s->LastSwing = swing;
}

static inline float phase_lag_step( phase_lag_st *s, float raw, float sv, float pv, float dt )
{
	if( s->Sv != sv ) *s = (phase_lag_st){ .Sv = sv };
	if( s->State == LAG_REJECTED ) return raw;
	if( !(dt > 0.0f && dt < 1.0f) || fabsf( sv - pv ) > LAG_MAX_ERROR_C )
	{
		*s = (phase_lag_st){ .Sv = sv };
		return raw;
	}

	s->Age += dt;
	if( !s->Started || s->Age > LAG_MAX_PERIOD_S + dt )
	{
		/* A quiet PV must not repeatedly release and re-enable the lag.
		 * Forget stale extrema but retain the active filter and period. */
		s->Started = true;
		s->Extreme = pv;
		s->Falling = s->HavePeak = false;
		s->LastPeriod = s->Age = 0.0f;
		if( s->State == LAG_ARMED )
		{
			s->State = LAG_OBSERVE;
			s->Period = 0.0f;
		}
	}
	if( s->Falling )
	{
		if( pv < s->Extreme ) s->Extreme = pv;
		if( pv - s->Extreme >= LAG_REVERSAL_C )
		{
			s->Valley = s->Extreme;
			s->Extreme = pv;
			s->Falling = false;
		}
	}
	else
	{
		if( pv > s->Extreme ) s->Extreme = pv;
		if( s->Extreme - pv >= LAG_REVERSAL_C )
		{
			if( s->HavePeak ) lag_cycle( s, dt );
			s->Peak = s->Extreme;
			s->HavePeak = true;
			s->Falling = true;
			s->Extreme = pv;
			s->Age = 0.0f;
		}
	}

	if( s->State == LAG_ARMED )
	{
		/* Start near the cycle midpoint, not with the command at a peak. */
		if( !s->Falling || s->Age > 0.75f * s->Period )
		{
			s->State = LAG_OBSERVE;
			s->Period = 0.0f;
		}
		else if( pv <= s->Peak - 0.5f * s->Baseline )
		{
			s->LowPass = raw;
			s->State = LAG_ACTIVE;
		}
	}
	if( s->State != LAG_ACTIVE ) return raw;

	/* H(s) = (1 + r*tau*s)/(1 + tau*s). Unity DC gain. Backward Euler
	 * uses the measured SMPS interval. Cap deviation from the original PI. */
	/* Reduce the slope beyond 20 s to keep adapting up to 60 s while
	 * bounding the pole time constant at 480 s. */
	s->PoleSeconds = fminf( 16.0f * s->Period, 240.0f + 4.0f * s->Period );
	s->LowPass += dt / ( s->PoleSeconds + dt ) * ( raw - s->LowPass );
	const float correction = ( 1.0f - LAG_HIGH_FREQ_GAIN ) * ( s->LowPass - raw );
	return raw + fmaxf( -LAG_MAX_CORRECTION, fminf( correction, LAG_MAX_CORRECTION ) );
}

#endif
