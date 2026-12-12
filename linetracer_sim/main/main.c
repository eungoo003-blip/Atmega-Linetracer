// test_2 number 3
// ATmega 센서 및 LED 기본 코드
#define F_CPU 16000000UL

#ifndef LINE_SIM
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#endif
#include <stdint.h>

#define BASE_PWM 200
#define REVERSE_BASE_PWM 250
#define MAX_PWM 255
#define KP 65
#define KI_DIVISOR 64
#define KD 2
#define PID_INTEGRAL_LIMIT (30 * KI_DIVISOR)

// 한 번의 제어 주기에서 변경할 PWM 크기
#define PWM_STEP 20
#define SEARCH_PWM 130

#define BLACK_THRESHOLD 563
#define WHITE_THRESHOLD 819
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

#define REVERSE_CTR 2U
static const uint8_t crossline_pattern[SENSOR_COUNT] = {1, 1, 1, 1, 1, 1, 1, 1};

#ifdef LINE_SIM
struct Controller {
   uint8_t line_detection[SENSOR_COUNT]{}, white_sensors{}, ctr{}, count_enabled{}, count_paused{};
   uint8_t PORTA{0xFF}, PIND{}, SREG{};
   uint16_t TCNT3{};
   enum { PD0=0, PD1=1 };
   void cli() {}
   void _delay_ms(int) {}
   int16_t applied_left{}, applied_right{};
   void Motor_Stop(){ applied_left=applied_right=0; }
#else
static volatile uint8_t line_detection[SENSOR_COUNT];
static volatile uint8_t white_sensors;
static volatile uint8_t ctr;
static volatile uint8_t count_enabled;
static volatile uint8_t count_paused;

#endif
// Milliseconds since section entry, offset by 1000. Zero means no edge recorded.
#ifdef LINE_SIM
   uint16_t section_time_ms = 1000;
   uint16_t sensor_rise_ms[SENSOR_COUNT]{};
   void millisecond_tick() { ++section_time_ms; }
#else
static volatile uint16_t section_time_ms = 1000;
static volatile uint16_t sensor_rise_ms[SENSOR_COUNT];
ISR(TIMER0_COMP_vect)
{
   ++section_time_ms;
}
#endif

// 왼쪽에서 오른쪽 순서
#ifdef LINE_SIM
constexpr static
#else
static const
#endif
int8_t weight[8] = {
   -4, -3, -2, -1,
   1,  2,  3,  4
};

// 모터에 실제 적용 중인 PWM 명령
#ifndef LINE_SIM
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
#endif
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
#ifndef LINE_SIM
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
#endif
void Motor_Set(int16_t left, int16_t right)
{
   left = Limit_PWM(left);
   right = Limit_PWM(right);

   applied_left = Ramp_PWM(applied_left, left);
   applied_right = Ramp_PWM(applied_right, right);

#ifndef LINE_SIM
   Set_Left(applied_left);
   Set_Right(applied_right);
#endif
}

// =====================================
// ADC 초기화
// =====================================
#ifndef LINE_SIM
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
#else
   uint8_t channel{}, take_sample{}, scan[SENSOR_COUNT]{}, scan_white{};
#endif
#ifdef LINE_SIM
void conversion(uint16_t adc)
{
#else
ISR(ADC_vect)
{
   static uint8_t channel;
   static uint8_t take_sample;
   static uint8_t scan[SENSOR_COUNT];
   static uint8_t scan_white;
   uint16_t adc = ADC;
#endif

   if (take_sample)
   {
      uint8_t index = REVERSE_SENSOR_ORDER ? SENSOR_COUNT - 1U - channel : channel;
      uint8_t detected = adc <= BLACK_THRESHOLD;
      if (detected && !scan[index])
         sensor_rise_ms[index] = section_time_ms;
      scan[index] = detected;
      if (adc >= WHITE_THRESHOLD)
         scan_white |= (uint8_t)(1U << index);

      if (++channel == SENSOR_COUNT)
      {
         for (uint8_t i = 0; i < SENSOR_COUNT; i++)
            line_detection[i] = scan[i];
         white_sensors = scan_white;

         scan_white = 0;
         channel = 0;
      }
#ifndef LINE_SIM
      ADMUX = (1 << REFS0) | channel;
#endif
   }

   take_sample = !take_sample;
#ifndef LINE_SIM
   ADCSRA |= (1 << ADSC);
#endif
}

enum MaskSide { MASK_NONE, MASK_LEFT, MASK_RIGHT };
#ifndef LINE_SIM
static
#endif
enum MaskSide masked_side = MASK_NONE;
#ifndef LINE_SIM
static
#endif
uint16_t masked_edge_count = 0;

#ifndef LINE_SIM
static
#endif
void Select_Section_Filter(uint8_t section)
{
   uint8_t saved = SREG;
   cli();
   section_time_ms = 1000;
   for (uint8_t i = 0; i < SENSOR_COUNT; i++)
      sensor_rise_ms[i] = 0;
   SREG = saved;
   masked_side = section == 5 ? MASK_RIGHT : MASK_NONE;
   if (masked_side != MASK_NONE)
      masked_edge_count = 0;
}

#ifndef LINE_SIM
static
#endif
void Filter_Line(const uint8_t detected[SENSOR_COUNT],
                        uint8_t filtered[SENSOR_COUNT],
                        uint8_t inverted, int8_t branch_direction,
                        uint8_t previous_raw[SENSOR_COUNT], uint8_t compare_previous)
{
   if (masked_side != MASK_NONE && compare_previous)
   {
      uint8_t edge = masked_side == MASK_LEFT ? 0 : SENSOR_COUNT - 1U;
      if (previous_raw[edge] && !detected[edge])
      {
         masked_edge_count++;
         if (masked_edge_count == 3)
            masked_side = MASK_NONE;
      }
   }
   for (uint8_t i = 0; i < SENSOR_COUNT; i++)
   {
      previous_raw[i] = detected[i];
      uint8_t masked = (masked_side == MASK_LEFT && i < 3U) ||
                       (masked_side == MASK_RIGHT && i >= SENSOR_COUNT - 3U);
      filtered[i] = masked ? 0 : (inverted ? !detected[i] : detected[i]);
   }

   uint8_t passed_line = 0;
   uint8_t gap = 0;
   for (uint8_t step = 0; step < SENSOR_COUNT; step++)
   {
      uint8_t index = branch_direction < 0 ? step : SENSOR_COUNT - 1U - step;
      if (!filtered[index])
         gap |= passed_line;
      else if (gap)
         filtered[index] = 0;
      else
         passed_line = 1;
   }
}

typedef struct
{
   int16_t integral;
   int16_t previous_error;
   int16_t derivative_x4;
   uint8_t active;
} LinePid;

static void Reset_Line_Pid(LinePid *pid)
{
   *pid = (LinePid){0, 0, 0, 0};
}

#ifndef LINE_SIM
static
#endif
void Follow_Line(const uint8_t filtered[SENSOR_COUNT], int16_t base_pwm,
                        LinePid *pid)
{
   int16_t sum = 0;
   uint8_t count = 0;
   for (uint8_t i = 0; i < SENSOR_COUNT; i++)
   {
      if (filtered[i])
      {
         sum += weight[i];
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
   int16_t error = (int16_t)((sum * 10) / count);
   if (pid->active)
   {
      int16_t change = error - pid->previous_error;
      pid->derivative_x4 = (3 * pid->derivative_x4 + 4 * change) / 4;
   }
   pid->previous_error = error;
   pid->active = 1;

   int16_t p_and_d = (KP * error) / 10 + (KD * pid->derivative_x4) / 4;
   int16_t integral = pid->integral + error;
   if (integral > PID_INTEGRAL_LIMIT)
      integral = PID_INTEGRAL_LIMIT;
   else if (integral < -PID_INTEGRAL_LIMIT)
      integral = -PID_INTEGRAL_LIMIT;

   int16_t candidate = p_and_d + integral / KI_DIVISOR;
   int16_t headroom = MAX_PWM - base_pwm;
   // Do not wind up further into saturation on either wheel.
   if (!((candidate > headroom && error > 0) ||
         (candidate < -headroom && error < 0)))
      pid->integral = integral;

   int16_t correction = p_and_d + pid->integral / KI_DIVISOR;
   Motor_Set(base_pwm + correction, base_pwm - correction);
}


#ifndef LINE_SIM
static
#endif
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


// =====================================
// 메인
// =====================================
#ifndef LINE_SIM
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
#endif

   uint8_t previous_raw[SENSOR_COUNT] = {0};
   uint8_t previous_valid = 0;
   uint8_t control_scan[SENSOR_COUNT];
   uint8_t filtered[SENSOR_COUNT];
   uint8_t running = 0;
   uint8_t prev_start = 0;
   uint8_t shown_ctr = 0;
   uint8_t marker_held = 0, release_scans = 0;
   uint8_t paused = 0;
   uint16_t pause_start = 0;
   uint8_t starting_straight = 0;
   int8_t branch_direction = -1;
   LinePid pid = {0, 0, 0, 0};
   int8_t last_line_direction = 0;
   uint8_t last_line_centered = 0;

#ifdef LINE_SIM
   // Qt requests a section change; controller owns all control state.
   void notify_section_position(uint8_t next, uint16_t now)
   {
      if (next > FINISH_CTR) return;
      *this = Controller{};
      ctr = shown_ctr = next;
      last_line_direction = (next == 5U) ? -1 : 0;
      running = next != FINISH_CTR;
      Select_Section_Filter(next);
      count_enabled = running;
      marker_held = 1;
      paused = count_paused = running && next == MISSION_STOP_CTR;
      starting_straight = running && !paused;
      pause_start = now;
   }
   void tick(uint16_t ticks, bool startButton){
      TCNT3=ticks;
      PIND=startButton ? 2 : 3;
      do
#else
   for (;;)
#endif
   {
      uint8_t buttons = PIND;
      uint8_t start = !(buttons & (1U << PD0));
      if (!(buttons & (1U << PD1)))
      {
         starting_straight = 0;
         running = 0;
         count_enabled = 0;
         Motor_Stop();
      }
      else if (start && !prev_start && shown_ctr < FINISH_CTR)
      {
         running = 1;
         count_enabled = 1;
      }
      prev_start = start;

      uint8_t saved = SREG;
      cli();
      for (uint8_t i = 0; i < SENSOR_COUNT; i++)
         control_scan[i] = line_detection[i];
      uint8_t section = ctr;
      uint8_t edge_times_valid = sensor_rise_ms[0] >= 1000U &&
                                 sensor_rise_ms[SENSOR_COUNT - 1U] >= 1000U;
      SREG = saved;
      uint16_t now = TCNT3;
      uint8_t inverted = section == REVERSE_CTR;

      Filter_Line(control_scan, filtered, inverted, branch_direction, previous_raw,
                  previous_valid && running && !paused);
      previous_valid = 1;
      uint8_t marker = 1;
      for (uint8_t i = 0; i < SENSOR_COUNT; i++)
      {
         uint8_t expected = inverted ? !crossline_pattern[i] : crossline_pattern[i];
         if (filtered[i] != expected)
         {
            marker = 0;
            break;
         }
      }
      // 반전 구간에서는 양쪽 끝 센서의 감지 시간 조건을 적용하지 않음.
      marker = marker && (inverted ? last_line_centered : edge_times_valid);

      // Remember the last valid line position, not a crossline.
      if (running && !paused && !marker)
      {
         int16_t position = 0;
         uint8_t active_count = 0;
         for (uint8_t i = 0; i < SENSOR_COUNT; i++)
            if (filtered[i])
            {
               position += weight[i];
               active_count++;
            }
         if (active_count)
         {
            last_line_centered = (filtered[3] || filtered[4]) &&
                                 !filtered[0] && !filtered[7] &&
                                 position >= -(int16_t)active_count &&
                                 position <= (int16_t)active_count;
            if (position < 0) last_line_direction = -1;
            else if (position > 0) last_line_direction = 1;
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
         if (count_paused)
            marker_held = 1;
         else if (!marker_held && count_enabled && section < FINISH_CTR)
         {
            ctr = ++section;
            marker_held = count_paused = 1;
         }
      }

      if (section != shown_ctr)
      {
         Select_Section_Filter(section);
         inverted = section == REVERSE_CTR;
         Filter_Line(control_scan, filtered, inverted, branch_direction, previous_raw, 0);
         previous_valid = 0;
         shown_ctr = section;
         paused = section == MISSION_STOP_CTR;
         count_paused = paused;
         starting_straight = running && !paused && section < FINISH_CTR;
         pause_start = now;
         Reset_Line_Pid(&pid);
         last_line_direction = (section == 5U) ? -1 : 0;
         last_line_centered = 0;
         if (paused || section >= FINISH_CTR)
            Motor_Stop();
      }

      uint16_t pause_elapsed = (uint16_t)(now - pause_start);
      uint8_t mission_animation = paused && section == MISSION_STOP_CTR;
      if (paused && pause_elapsed >= MISSION_STOP_TICKS)
      {
         starting_straight = running && section < FINISH_CTR;
         paused = 0;
         count_paused = 0;
      }

      if (mission_animation)
      {
         // Active-low LEDs: center 2, 4, 6, then all 8 at release.
         uint8_t stage = pause_elapsed / MISSION_LED_TICKS;
         if (stage > 3U) stage = 3U;
         static const uint8_t masks[4] = {0xE7, 0xC3, 0x81, 0x00};
         PORTA = masks[stage];
      }
      else
         Apply_Line_Commands(filtered);

      if (!running || paused || section >= FINISH_CTR)
      {
         Reset_Line_Pid(&pid);
         _delay_ms(5);
         continue;
      }

      int16_t base_pwm = inverted ? REVERSE_BASE_PWM : BASE_PWM;
      if (starting_straight)
      {
         for (uint8_t i = 0; i < SENSOR_COUNT; i++)
            if (filtered[i])
            {
               starting_straight = 0;
               break;
            }
      }
      if (starting_straight)
         Motor_Set(base_pwm, base_pwm);
      else
      {
         uint8_t line_present = 0;
         for (uint8_t i = 0; i < SENSOR_COUNT; i++)
            line_present |= filtered[i];
         if (!line_present && !marker && last_line_direction)
         {
            Reset_Line_Pid(&pid);
            Motor_Set(last_line_direction * SEARCH_PWM,
                      -last_line_direction * SEARCH_PWM);
         }
         else
            Follow_Line(filtered, base_pwm, &pid);
      }

      _delay_ms(5);
   }
#ifdef LINE_SIM
      while(false);
   }
};
#else
}
#endif