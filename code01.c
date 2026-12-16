// test_2 number 79
// ATmega 센서 및 LED 기본 코드
#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdint.h>

#define BASE_PWM 240
#define REVERSE_BASE_PWM 180
#define REVERSE_PWM_STEP 30
#define MAX_PWM 255
#define KP 65
#define STEERING_WEIGHT_X10 11  // 바깥쪽 센서 조향 배율 1.1배
#define CENTER_WEIGHT_X10 1     // 중앙 센서 조향 가중치 0.1
#define KI 1  // 적분 계수는 KI / KI_DIVISOR
#define KI_DIVISOR 64
#define KD 2
#define PID_INTEGRAL_LIMIT (30 * KI_DIVISOR)

// 한 번의 제어 주기에서 변경할 PWM 크기
#define PWM_STEP 20
#define PIVOT_REVERSE_PWM 250
#define PIVOT_FORWARD_PWM 250
#define SEARCH_DELAY_MS 300UL
#define ALIGN_ONE_WHEEL_MS 300UL
#define START_STRAIGHT_MS 300UL  // 출발선 이탈 패턴을 못 찾을 때 최대 직진 시간

#define BLACK_THRESHOLD 563
#define CENTER_BLACK_THRESHOLD (BLACK_THRESHOLD + 50U)
// 0: ADC0이 왼쪽 끝, 1: ADC7이 왼쪽 끝
#define REVERSE_SENSOR_ORDER 0
#define LEFT_EDGE 0x01U
#define RIGHT_EDGE 0x80U
#define CENTER_SENSORS 0x18U

// Timer3는 16 MHz / 1024로 동작하며 한 틱은 64 us.
#define EDGE_SENSORS (LEFT_EDGE | RIGHT_EDGE)
#define LEFT_HALF 0x0FU
#define RIGHT_HALF 0xF0U
#define EDGE_WINDOW_TICKS 7812U
#define MISSION_LED_TICKS 15625U
#define MISSION_STOP_TICKS (3U * MISSION_LED_TICKS)
#define MARKER_RELEASE_SCANS 3U
#define MISSION_STOP_CTR 4U
#define CIRCLE_CTR 6U
#define FINISH_CTR 7U

#define SENSOR_COUNT 8U
// 센서 0~7 순서로 00011000, 00010000, 00001000
static const uint8_t start_patterns[] = {0x18U, 0x10U, 0x08U};

#define REVERSE_CTR 2U
#define ORDER_CHECK_CTR 3U
#define SECTION_CLOCK_START_MS 1000UL
#define CROSSLINE_SWITCH_MS 6000UL
#define CROSSLINE_EARLY_SPAN_MS 300U
#define CROSSLINE_LATE_SPAN_MS 500U
#define CROSS_FIRST 0U
#define CROSS_LAST (SENSOR_COUNT - 1U)

enum Direction { LEFT = -1, NONE = 0, RIGHT = 1 };
#define BRANCH_STEPS 8U

// branch[count]는 실제 선택 방향. NONE이면 필터 해제, 탐색은 선 기억 사용.
// 마지막 인덱스에 도달하면 해당 방향을 유지한다. PWM 0은 BASE_PWM 사용.
typedef struct
{
	int8_t initial_direction;
	int8_t branch[BRANCH_STEPS]; // 무시 카운트 0~7
	uint8_t last_branch_index;
	uint8_t initial_count;
	uint8_t inverted;
	uint8_t timed_crossline;
	uint8_t base_pwm;
	uint16_t pause_ticks;
} SectionParams;

static const SectionParams section_params[FINISH_CTR + 1U] = {
	[0] = {.branch = {LEFT}, .timed_crossline = 1},
	[1] = {.branch = {LEFT}, .last_branch_index = 0, .timed_crossline = 1},
	[REVERSE_CTR] = {
		.inverted = 1,
		.base_pwm = REVERSE_BASE_PWM,
		.timed_crossline = 1
	},
	[ORDER_CHECK_CTR] = {
		.branch = {LEFT, NONE},
		.last_branch_index = 1,
		.timed_crossline = 1
	},
	// CTR 4 출발부터 CTR 5 분기와 원을 지나 CTR 6까지 같은 주행 모드 유지.
	[MISSION_STOP_CTR] = {
		.pause_ticks = MISSION_STOP_TICKS,
		.timed_crossline = 1,
		.initial_direction = -1,
		.branch = {LEFT, RIGHT},
		.last_branch_index = 1,
		.initial_count = 0
	},
	[CIRCLE_CTR] = {
		.initial_direction = 0,
		.branch = {NONE},
		.timed_crossline = 1
	},
	[FINISH_CTR] = {0}
};

static volatile uint8_t line_detection[SENSOR_COUNT];
static volatile uint8_t ctr;
static volatile uint8_t count_enabled;


// Milliseconds since section entry, offset by 1000. Zero means no edge recorded.
static volatile uint32_t section_time_ms = SECTION_CLOCK_START_MS;
static volatile uint32_t sensor_rise_ms[SENSOR_COUNT];
static volatile uint8_t timed_marker_pending;
ISR(TIMER0_COMP_vect)
{
	++section_time_ms;
}

// 왼쪽에서 오른쪽 순서
static const
int8_t weight[8] = {
	-4, -3, -2, -1,
	1,  2,  3,  4
};

// 모터에 실제 적용 중인 PWM 명령
static int16_t applied_left = 0;
static int16_t applied_right = 0;

// 마지막 방향
// 오른쪽: HIGH = 전진
// 왼쪽:   LOW  = 전진
static int8_t dir_left = 1;
static int8_t dir_right = 1;

// =====================================
// PWM 범위 제한 (-255 ~ +255)
// =====================================
int16_t Limit_PWM(int16_t pwm)
{
	if (pwm > MAX_PWM) return MAX_PWM;
	if (pwm < -MAX_PWM) return -MAX_PWM;
	return pwm;
}

// =====================================
// PWM 변화량 제한
// 방향 반전 시 반드시 0을 거치게 함
// =====================================
int16_t Ramp_PWM(int16_t current, int16_t target)
{
	if ((current > 0 && target < 0) ||
	(current < 0 && target > 0))
	{
		target = 0;
	}

	if (target > current + PWM_STEP)
	return current + PWM_STEP;

	if (target < current - PWM_STEP)
	return current - PWM_STEP;

	return target;
}

// =====================================
// 오른쪽 모터 PWM 정지
// =====================================
void Stop_Right(void)
{
	TCCR1A &= (uint8_t)~
	((1 << COM1A1) | (1 << COM1A0));

	PORTB &= (uint8_t)~(1 << PB5);
	OCR1A = 0;
}

// =====================================
// 왼쪽 모터 PWM 정지
// =====================================
void Stop_Left(void)
{
	TCCR1A &= (uint8_t)~
	((1 << COM1B1) | (1 << COM1B0));

	PORTB &= (uint8_t)~(1 << PB6);
	OCR1B = 0;
}

// =====================================
// 모터 즉시 PWM 차단
// =====================================
void Motor_Stop(void)
{
	Stop_Right();
	Stop_Left();

	applied_left = 0;
	applied_right = 0;
}

// =====================================
// 모터 초기화
// =====================================
void Motor_Init(void)
{
	// PWM 핀 초기화
	PORTB &= (uint8_t)~
	((1 << PB5) | (1 << PB6));

	DDRB |= (1 << PB5) | (1 << PB6);

	// 방향 제어 핀
	DDRE |= (1 << PE2) | (1 << PE3);

	// 기존 테스트에서 확인한 전진 방향
	PORTE |= (1 << PE2);
	PORTE &= (uint8_t)~(1 << PE3);

	// Timer1 설정
	TCCR1A = 0;
	TCCR1B = 0;
	TCNT1 = 0;

	OCR1A = 0;
	OCR1B = 0;

	// Fast PWM 8-bit
	TCCR1A = (1 << WGM10);
	TCCR1B = (1 << WGM12) | (1 << CS11);

	Motor_Stop();
}

// =====================================
// 오른쪽 모터 Signed PWM
// 양수: 전진, 음수: 후진
// =====================================
void Set_Right(int16_t pwm)
{
	if (pwm == 0)
	{
		Stop_Right();
		return;
	}

	int8_t direction = (pwm > 0) ? 1 : -1;

	if (direction != dir_right)
	{
		Stop_Right();

		// 스위칭 전환 여유 시간
		_delay_us(100);

		if (direction > 0)
		PORTE |= (1 << PE2);
		else
		PORTE &= (uint8_t)~(1 << PE2);

		dir_right = direction;
	}

	uint8_t duty = (pwm > 0) ?
	(uint8_t)pwm : (uint8_t)(-pwm);

	OCR1A = duty;

	TCCR1A &= (uint8_t)~(1 << COM1A0);
	TCCR1A |= (1 << COM1A1);
}

// =====================================
// 왼쪽 모터 Signed PWM
// 양수: 전진, 음수: 후진
// =====================================
void Set_Left(int16_t pwm)
{
	if (pwm == 0)
	{
		Stop_Left();
		return;
	}

	int8_t direction = (pwm > 0) ? 1 : -1;

	if (direction != dir_left)
	{
		Stop_Left();

		_delay_us(100);

		// 왼쪽은 방향 논리가 반대
		if (direction > 0)
		PORTE &= (uint8_t)~(1 << PE3);
		else
		PORTE |= (1 << PE3);

		dir_left = direction;
	}

	uint8_t duty = (pwm > 0) ?
	(uint8_t)pwm : (uint8_t)(-pwm);

	OCR1B = duty;

	TCCR1A &= (uint8_t)~(1 << COM1B0);
	TCCR1A |= (1 << COM1B1);
}

// =====================================
// 좌우 모터 목표 PWM 적용
// =====================================
void Motor_Set(int16_t left, int16_t right)
{
	left = Limit_PWM(left);
	right = Limit_PWM(right);

	applied_left = Ramp_PWM(applied_left, left);
	applied_right = Ramp_PWM(applied_right, right);

	Set_Left(applied_left);
	Set_Right(applied_right);
}

// =====================================
// ADC 초기화
// =====================================
void ADC_Init(void)
{
	uint8_t saved = SREG;
	cli();

	// JTAG 비활성화
	uint8_t value = MCUCSR | (1 << JTD);

	__asm__ __volatile__(
	"out %0, %1\n\t"
	"out %0, %1"
	:
	: "I" (_SFR_IO_ADDR(MCUCSR)), "r" (value)
	: "memory"
	);

	SREG = saved;

	DDRF = 0x00;
	PORTF = 0x00;

	ADMUX = (1 << REFS0);

	ADCSRA = (1 << ADEN) | (1 << ADIE) |
	(1 << ADPS2) |
	(1 << ADPS1) |
	(1 << ADPS0);
}

// =====================================
// ADC 채널 읽기
// =====================================
static inline uint8_t Uses_Timed_CrossLine(uint8_t section)
{
	return section_params[section].timed_crossline;
}

// 구간 추적 시작 후 6초부터 8개 센서의 감지 허용 시간을 300ms에서 500ms로 늘린다.
// 새 감지 직후 호출하므로 now가 가장 늦은 시각이다.
static uint8_t Check_Timed_CrossLine(const volatile uint32_t t[SENSOR_COUNT], uint32_t now)
{
	uint16_t span_ms = (now - SECTION_CLOCK_START_MS >= CROSSLINE_SWITCH_MS)
	                   ? CROSSLINE_LATE_SPAN_MS : CROSSLINE_EARLY_SPAN_MS;
	for (uint8_t i = 0; i < SENSOR_COUNT; i++)
	{
		uint32_t stamp = t[i];
		if (!stamp || (uint32_t)(now - stamp) > span_ms)
			return 0;
	}
	return 1;
}

ISR(ADC_vect)
{
	static uint8_t channel;
	static uint8_t take_sample;
	static uint8_t scan[SENSOR_COUNT];
	uint16_t adc = ADC;

	if (take_sample)
	{
		uint8_t index = REVERSE_SENSOR_ORDER ? SENSOR_COUNT - 1U - channel : channel;
		// 일반 구간에서 중앙 두 센서 사이에 걸친 검은 선도 감지한다.
		uint8_t center = index == 3U || index == 4U;
		uint8_t inverted = section_params[ctr].inverted;
		uint16_t threshold = center && !inverted
		                   ? CENTER_BLACK_THRESHOLD : BLACK_THRESHOLD;
		uint8_t detected = adc <= threshold;
		// 중앙은 선을 보는 동안 매번 갱신하고, 나머지는 새로 감지할 때만 기록한다.
		uint8_t on_line = detected != inverted;
		uint8_t new_line = on_line && detected != scan[index];
		if ((count_enabled || ctr == 0) && on_line && (center || new_line))
		{
			sensor_rise_ms[index] = section_time_ms;
			if (new_line && count_enabled && Uses_Timed_CrossLine(ctr) &&
			    Check_Timed_CrossLine(sensor_rise_ms, section_time_ms))
				timed_marker_pending = 1;
		}
		scan[index] = detected;

		if (++channel == SENSOR_COUNT)
		{
			for (uint8_t i = 0; i < SENSOR_COUNT; i++)
			line_detection[i] = scan[i];
			channel = 0;
		}
		ADMUX = (1 << REFS0) | channel;
	}

	take_sample = !take_sample;
	ADCSRA |= (1 << ADSC);
}

typedef struct
{
	int16_t integral;
	int16_t previous_error;
	int16_t derivative_x4;
	uint8_t active;
} LinePid;

typedef struct
{
	const SectionParams *params;
	LinePid pid;
	uint8_t previous_raw[SENSOR_COUNT];
	uint8_t previous_valid;
	uint8_t branch_index;
	uint8_t branch_edge_seen;
	int8_t last_line_direction;
	uint8_t last_line_centered;
	uint8_t paused;
	uint16_t pause_start;
	uint8_t starting_straight;
	uint8_t straight_timer_running;
	uint32_t straight_start_ms;
	uint32_t straight_elapsed_ms;
	uint8_t search_waiting;
	uint32_t search_start_ms;
	int8_t align_direction;
	uint32_t align_start_ms;
} SectionState;

static SectionState state;

// 갈림길 필터나 카운트에 영향을 주지 않고 반전 설정만 적용한다.
static uint8_t Start_Line_Clear(const uint8_t raw[SENSOR_COUNT], uint8_t inverted)
{
	uint8_t bits = 0;
	for (uint8_t i = 0; i < SENSOR_COUNT; ++i)
		bits = (uint8_t)((bits << 1) | (raw[i] ^ inverted));
	for (uint8_t i = 0; i < sizeof(start_patterns) / sizeof(start_patterns[0]); ++i)
		if (bits == start_patterns[i])
			return 1;
	return 0;
}

// 직진 명령을 내린 시간만 누적한다. 미션 정지와 수동 정지는 제외한다.
static uint8_t Straight_Complete(uint32_t now_ms, uint8_t running)
{
	if (state.straight_timer_running)
		state.straight_elapsed_ms += now_ms - state.straight_start_ms;
	state.straight_start_ms = now_ms;
	state.straight_timer_running = running;
	return running && state.straight_elapsed_ms >= START_STRAIGHT_MS;
}

// ADC 인터럽트를 차단한 상태에서 호출한다.
static void Clear_CrossLine_History(void)
{
	timed_marker_pending = 0;
	for (uint8_t i = 0; i < SENSOR_COUNT; i++)
		sensor_rise_ms[i] = 0;
}

static void Begin_Tracking(uint8_t section)
{
	const SectionParams *params = &section_params[section];
	state.starting_straight = 0;
	state.last_line_direction = params->initial_direction;
	state.branch_index = params->initial_count < BRANCH_STEPS ? params->initial_count : 0;

	uint8_t saved = SREG;
	cli();
	section_time_ms = SECTION_CLOCK_START_MS;
	Clear_CrossLine_History();
	count_enabled = section != 0;
	SREG = saved;
}

static void Init_Section(uint8_t section, uint16_t now)
{
	count_enabled = 0;
	ctr = section;
	state = (SectionState){0};
	state.params = &section_params[section];
	state.paused = state.params->pause_ticks != 0;
	state.pause_start = now;
	state.starting_straight = section != 0 && section < FINISH_CTR;
	if (section == 0)
		Begin_Tracking(section);
	if (state.paused || section == FINISH_CTR)
		Motor_Stop();
}

static int8_t Filter_Line(const uint8_t detected[SENSOR_COUNT],
uint8_t filtered[SENSOR_COUNT],
                 uint8_t compare_previous)
{
	const int8_t *sequence = state.params->branch;
	int8_t selection = sequence[state.branch_index];
	if (!compare_previous)
		state.branch_edge_seen = 0;
	if (state.branch_index < state.params->last_branch_index && compare_previous && selection != NONE &&
	    state.branch_index + 1U < BRANCH_STEPS)
	{
		// 끝 센서가 먼저 꺼져도 안쪽 두 센서에 선이 남아 있으면 기다린다.
		uint8_t first = selection == LEFT ? SENSOR_COUNT - 3U : 0U;
		if (state.branch_edge_seen && !detected[first] &&
		    !detected[first + 1U] && !detected[first + 2U])
		{
			selection = sequence[++state.branch_index];
			state.branch_edge_seen = 0;
		}
		uint8_t edge = selection == LEFT ? SENSOR_COUNT - 1U : 0;
		if (selection != NONE && !state.previous_raw[edge] && detected[edge])
			state.branch_edge_seen = 1;
	}
	for (uint8_t i = 0; i < SENSOR_COUNT; i++)
	{
		state.previous_raw[i] = detected[i];
		filtered[i] = state.params->inverted ? !detected[i] : detected[i];
	}
	return selection;
}

// 선택 방향에서 처음 만난 연속된 1만 최대 두 개 남긴다.
static void Filter_Branch(uint8_t filtered[SENSOR_COUNT], int8_t selection)
{
	if (!selection)
		return;
	uint8_t kept = 0;
	for (uint8_t step = 0; step < SENSOR_COUNT; step++)
	{
		uint8_t index = selection < 0 ? step : SENSOR_COUNT - 1U - step;
		if (kept == 2)
			filtered[index] = 0;
		else if (filtered[index])
			kept++;
		else if (kept)
			kept = 2; // 첫 선이 한 칸이면 다음 선도 제외
	}
}

static void Reset_Line_Pid(LinePid *pid)
{
	*pid = (LinePid){0, 0, 0, 0};
}

static
void Follow_Line(const uint8_t filtered[SENSOR_COUNT], int16_t base_pwm,
LinePid *pid)
{
	int16_t sum = 0;
	uint8_t count = 0;
	for (uint8_t i = 0; i < SENSOR_COUNT; i++)
	{
		if (filtered[i])
		{
			sum += weight[i] * ((i == 3U || i == 4U) ? CENTER_WEIGHT_X10 : STEERING_WEIGHT_X10);
			count++;
		}
	}

	if (!count)
	{
		Reset_Line_Pid(pid);
		Motor_Stop();
		return;
	}

	// Error is the weighted line position in tenths of a sensor weight.
	// I and D gains are tuned per iteration of the nominal 5 ms control loop.
	int16_t error = (int16_t)(sum / count);
	int16_t correction = (KP * error) / 10;
#if KD != 0
	if (pid->active)
	{
		int16_t change = error - pid->previous_error;
		pid->derivative_x4 = (3 * pid->derivative_x4 + 4 * change) / 4;
	}
	pid->previous_error = error;
	pid->active = 1;

	correction += (KD * pid->derivative_x4) / 4;
#endif
#if KI != 0
	int16_t integral = pid->integral + error;
	if (integral > PID_INTEGRAL_LIMIT)
	integral = PID_INTEGRAL_LIMIT;
	else if (integral < -PID_INTEGRAL_LIMIT)
	integral = -PID_INTEGRAL_LIMIT;

	int16_t candidate = correction + (int32_t)KI * integral / KI_DIVISOR;
	int16_t headroom = MAX_PWM - base_pwm;
	// Do not wind up further into saturation on either wheel.
	if (!((candidate > headroom && error > 0) ||
	(candidate < -headroom && error < 0)))
	pid->integral = integral;

	correction += (int32_t)KI * pid->integral / KI_DIVISOR;
#endif
	Motor_Set(base_pwm + correction, base_pwm - correction);
}


static
void Apply_Line_Commands(const uint8_t filtered[SENSOR_COUNT])
{
	uint8_t led = 0xFF;
	for (uint8_t i = 0; i < SENSOR_COUNT; i++)
	{
		uint8_t index = REVERSE_SENSOR_ORDER ? SENSOR_COUNT - 1U - i : i;
		if (filtered[index])
		led &= (uint8_t)~(1U << i);
	}
	PORTA = led;
}


// 갈림길 필터 적용 후 맨 끝 한 칸만 감지될 때 탐색2에 진입한다.
static int8_t Edge_Alignment(const uint8_t line[SENSOR_COUNT])
{
	if (line[1] || line[2] || line[3] || line[4] || line[5] || line[6])
		return 0;
	if (line[0] && !line[7])
		return -1;
	if (line[7] && !line[0])
		return 1;
	return 0;
}

static void Pivot_In_Place(int8_t direction)
{
	Reset_Line_Pid(&state.pid);
	// 전진 주행에서 회전으로 바뀌거나 회전 방향이 뒤집힐 때만 출력을 먼저 끊는다.
	if (!direction || direction * applied_left < 0 || direction * applied_right > 0)
	{
		Motor_Stop();
		return;
	}

	if (direction < 0)
		Motor_Set(-PIVOT_REVERSE_PWM, PIVOT_FORWARD_PWM);
	else
		Motor_Set(PIVOT_FORWARD_PWM, -PIVOT_REVERSE_PWM);
}

// 탐색 2: 매 주기 한 단계만 실행해 가로선 판정과 정지 입력을 계속 처리한다.
static uint8_t Align_Line(const uint8_t line[SENSOR_COUNT], uint32_t now_ms)
{
	// 진입할 때만 방향을 결정한다. 전부 0이어도 중앙 정렬까지 방향을 유지한다.
	if (state.align_direction == NONE)
	{
		state.align_direction = Edge_Alignment(line);
		if (!state.align_direction)
			return 0;
		state.align_start_ms = now_ms;
		state.search_waiting = 0;
		Reset_Line_Pid(&state.pid);
		// 안쪽 바퀴는 감속 램프 없이 즉시 PWM을 끈다.
		if (state.align_direction < 0)
			applied_left = 0;
		else
			applied_right = 0;
	}
	// 처음 0.3초는 한쪽 바퀴만 돌리고 이후에는 중앙 정렬까지 제자리 회전한다.
	if ((uint32_t)(now_ms - state.align_start_ms) < ALIGN_ONE_WHEEL_MS)
	{
		if (state.align_direction < 0)
			Motor_Set(0, MAX_PWM);
		else
			Motor_Set(MAX_PWM, 0);
		return 1;
	}
	if ((line[3] || line[4]) && !(line[0] || line[1] || line[2] ||
	                              line[5] || line[6] || line[7]))
	{
		// 회전 중 기록이 정렬 직후 가로선 판정에 섞이지 않게 한다.
		uint8_t saved = SREG;
		cli();
		Clear_CrossLine_History();
		SREG = saved;
		state.align_direction = 0;
		return 0;
	}
	Pivot_In_Place(state.align_direction);
	return 1;
}

// 첫 미감지 시각만 기록하고 대기 중에는 직전 모터 출력을 유지한다.
static void Search_Line(uint32_t now_ms, int8_t selection)
{
	if (!state.search_waiting)
	{
		state.search_waiting = 1;
		state.search_start_ms = now_ms;
		return;
	}
	if ((uint32_t)(now_ms - state.search_start_ms) >= SEARCH_DELAY_MS)
		Pivot_In_Place(selection != NONE ? selection : state.last_line_direction);
}

static int16_t Drive_Base_PWM(uint32_t elapsed_ms)
{
	int16_t pwm = state.params->base_pwm ? state.params->base_pwm : BASE_PWM;
	if (!state.params->inverted)
		return pwm;
	// 반전 구간 진입 직진 시간도 포함해 매초 30씩 올린다.
	uint32_t target = pwm + (elapsed_ms / 1000UL) * REVERSE_PWM_STEP;
	return target >= BASE_PWM ? BASE_PWM : (int16_t)target;
}

static void Drive_Start_Straight(void)
{
	int16_t pwm = Drive_Base_PWM(state.straight_elapsed_ms);
	Motor_Set(pwm, pwm);
}

static uint8_t Next_Section(uint8_t section)
{
	// CTR 5는 트랙상의 분기점이며 별도 모드가 아니다.
	return section == MISSION_STOP_CTR ? CIRCLE_CTR : section + 1U;
}

static uint8_t Check_CrossLine(uint8_t section, const uint8_t filtered[SENSOR_COUNT],
                               uint8_t last_line_centered, uint8_t edge_times_valid,
                               uint8_t timed_marker)
{
	// 오른쪽 고정 이후에는 갈림길 선택을 해제하지 않고도 CTR 6을 인식한다.
	if (section == MISSION_STOP_CTR && state.branch_index < state.params->last_branch_index)
		return 0;
	// ADC 인터럽트에서 새 감지 시점마다 검사한 결과를 사용한다.
	if (Uses_Timed_CrossLine(section))
	{
		if (timed_marker)
			return 1;
		// 출발선과 반전 출구에서는 센서 8개가 모두 검정인 경우도 검사한다.
		if (section != 0 && !section_params[section].inverted)
			return 0;
	}

	uint8_t inverted = section_params[section].inverted;
	for (uint8_t i = CROSS_FIRST; i <= CROSS_LAST; i++)
	{
		if (filtered[i] != !inverted)
			return 0;
	}

	// 반전 구간은 직전 중앙 정렬 여부, 일반 구간은 0, 7번 감지 기록을 확인.
	return inverted ? last_line_centered : edge_times_valid;
}

// =====================================
// 메인
// =====================================
int main(void)
{
	PORTA = 0xFF;
	DDRA = 0xFF;
	DDRD &= (uint8_t)~((1U << PD0) | (1U << PD1));
	PORTD |= (1U << PD0) | (1U << PD1);

	Motor_Init();
	ADC_Init();
	TCCR3A = 0;
	TCCR3B = 0;
	TCNT3 = 0;
	TCCR3B = (1U << CS32) | (1U << CS30);
	ADCSRA |= (1U << ADSC);
	// ATmega128 Timer0 CTC: 16 MHz / 64 / 250 = 1 kHz.
	TCNT0 = 0;
	OCR0 = 249;
	TCCR0 = (1U << WGM01) | (1U << CS02);
	TIMSK |= (1U << OCIE0);
	sei();

	Init_Section(0, TCNT3);
	uint8_t control_scan[SENSOR_COUNT];
	uint8_t filtered[SENSOR_COUNT];
	uint8_t running = 0;
	uint8_t prev_start = 0;
	// 가로선 잠금은 구간을 넘어 유지해야 같은 선이 두 번 집계되지 않는다.
	uint8_t marker_held = 0, release_scans = 0;

	for (;;)
	{
		uint8_t buttons = PIND;
		uint8_t start = !(buttons & (1U << PD0));
		if (!(buttons & (1U << PD1)))
		{
			running = 0;
			state.align_direction = 0;
			count_enabled = 0;
			Motor_Stop();
		}
		else if (start && !prev_start && ctr < FINISH_CTR)
		{
			running = 1;
			count_enabled = !state.starting_straight;
		}
		prev_start = start;

		uint8_t saved = SREG;
		cli();
		for (uint8_t i = 0; i < SENSOR_COUNT; i++)
		control_scan[i] = line_detection[i];
		uint8_t section = ctr;
		uint32_t now_ms = section_time_ms;
		uint8_t timed_marker = timed_marker_pending;
		timed_marker_pending = 0;
		uint8_t edge_times_valid = sensor_rise_ms[CROSS_FIRST] >= SECTION_CLOCK_START_MS &&
		                           sensor_rise_ms[CROSS_LAST] >= SECTION_CLOCK_START_MS;
		SREG = saved;
		uint16_t now = TCNT3;
		if (state.paused)
		{
			uint16_t elapsed = (uint16_t)(now - state.pause_start);
			if (section == MISSION_STOP_CTR)
			{
				static const uint8_t masks[4] = {0xE7, 0xC3, 0x81, 0x00};
				uint8_t stage = elapsed / MISSION_LED_TICKS;
				PORTA = masks[stage > 3U ? 3U : stage];
			}
			if (elapsed >= state.params->pause_ticks)
				state.paused = 0;
			_delay_ms(5);
			continue;
		}
		if (state.starting_straight)
		{
			uint8_t timeout = Straight_Complete(now_ms, running);
			if (!running || (!timeout && !Start_Line_Clear(control_scan, state.params->inverted)))
			{
				if (running)
					Drive_Start_Straight();
				_delay_ms(5);
				continue;
			}
			Begin_Tracking(section);
			marker_held = release_scans = 0;
			timed_marker = edge_times_valid = 0;
			now_ms = SECTION_CLOCK_START_MS;
		}
		int8_t selection = Filter_Line(control_scan, filtered, state.previous_valid && running);
		state.previous_valid = 1;
		// 가로선 판정은 갈림길 필터보다 먼저 처리한다.
		// 탐색2 시작 후 300ms부터 중앙 정렬 완료까지 모든 가로선 판정을 막는다.
		uint8_t block_marker = state.align_direction != NONE &&
			(uint32_t)(now_ms - state.align_start_ms) >= ALIGN_ONE_WHEEL_MS;
		uint8_t marker = !block_marker &&
			Check_CrossLine(section, filtered, state.last_line_centered,
			                edge_times_valid, timed_marker);
		Filter_Branch(filtered, selection);

		// Remember the last valid line position, not a crossline.
		if (running && !state.paused && !marker)
		{
			int16_t position = 0;
			int16_t direction_sum = 0;
			uint8_t active_count = 0;
			for (uint8_t i = 0; i < SENSOR_COUNT; i++)
			{
				if (!filtered[i])
					continue;
				position += weight[i];
				active_count++;
				// 방향 기억만 중앙 두 센서를 제외한다.
				if (i != 3U && i != 4U)
					direction_sum += weight[i];
			}
			if (active_count)
			{
				state.last_line_centered = (filtered[3] || filtered[4]) &&
				!filtered[0] && !filtered[7] &&
				position >= -(int16_t)active_count &&
				position <= (int16_t)active_count;
				if (direction_sum < 0) state.last_line_direction = -1;
				else if (direction_sum > 0) state.last_line_direction = 1;
			}
		}
		if (!marker)
		{
			if (release_scans < MARKER_RELEASE_SCANS)
			release_scans++;
			if (release_scans == MARKER_RELEASE_SCANS)
			marker_held = 0;
		}
		else
		{
			release_scans = 0;
			if (!marker_held && count_enabled && section < FINISH_CTR)
			{
				marker_held = 1;
				if (state.align_direction)
					Motor_Stop();
				Init_Section(Next_Section(section), now);
				if (state.starting_straight && !state.paused)
				{
					Straight_Complete(now_ms, running);
					Drive_Start_Straight();
				}
				_delay_ms(5);
				continue;
			}
		}

		Apply_Line_Commands(filtered);
		if (!running || section >= FINISH_CTR)
		{
			state.search_waiting = 0;
			Reset_Line_Pid(&state.pid);
			_delay_ms(5);
			continue;
		}

		// Begin_Tracking에서 구간 시계가 1000ms로 재설정된다.
		int16_t base_pwm = Drive_Base_PWM(state.straight_elapsed_ms + (now_ms - SECTION_CLOCK_START_MS));
		// 구간 전환이 없으면 진행 중인 탐색2를 탐색1과 일반 주행보다 우선한다.
		if ((state.align_direction != NONE || !marker) && Align_Line(filtered, now_ms))
		{
			_delay_ms(5);
			continue;
		}
		// 반전과 마스킹을 적용한 뒤 남은 선이 있는지 확인한다.
		uint8_t line_present = 0;
		for (uint8_t i = 0; i < SENSOR_COUNT; i++)
			line_present |= filtered[i];
		if (!marker && !line_present)
			Search_Line(now_ms, selection);
		else
		{
			state.search_waiting = 0;
			Follow_Line(filtered, base_pwm, &state.pid);
		}

		_delay_ms(5);
	}
}
