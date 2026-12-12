// Test Number: 124
// ATmega 가로선 카운트 및 코스별 라인 추종
#define F_CPU 16000000UL

#ifndef LINE_SIM
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#endif
#include <stdint.h>

#define BASE_PWM 200
#define REVERSE_BASE_PWM 250
#define TURN_PWM 130
#define MAX_PWM 255
#define KP 65

// 한 번의 제어 주기에서 변경할 PWM 크기
#define PWM_STEP 20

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
#define CIRCLE_CTR 6U
#define FINISH_CTR 7U

#ifdef LINE_SIM
struct Controller {
   uint8_t track_black = 0, track_white = 0;
   uint8_t PORTA = 255, PIND = 255, SREG = 0;
   uint16_t TCNT3 = 0;
   enum { PD0 = 0, PD1 = 1 };
   void cli() {}
   void _delay_ms(int) {}
#else
static volatile uint8_t track_black;
static volatile uint8_t track_white;
#endif


// 왼쪽에서 오른쪽 순서
#ifdef LINE_SIM
static constexpr int8_t weight[8] = {
#else
static const int8_t weight[8] = {
#endif
   -4, -3, -2, -1,
   1,  2,  3,  4
};

// 모터에 실제 적용 중인 PWM 명령
#ifdef LINE_SIM
   int16_t applied_left = 0, applied_right = 0;
   void Motor_Stop() { applied_left = applied_right = 0; }
#else
static int16_t applied_left = 0;
static int16_t applied_right = 0;

// 마지막 방향
// 오른쪽: HIGH = 전진
// 왼쪽:   LOW  = 전진
static int8_t dir_left = 1;
static int8_t dir_right = 1;
#endif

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
ISR(ADC_vect)
{
   static uint8_t channel;
   static uint8_t take_sample;
   static uint8_t scan_black;
   static uint8_t scan_white;
   uint16_t adc = ADC;
   // Discard the first conversion after each channel change.
   if (take_sample)
   {
      uint8_t index = REVERSE_SENSOR_ORDER ? 7 - channel : channel;
      uint8_t bit = (uint8_t)(1U << index);
      if (adc <= BLACK_THRESHOLD)
         scan_black |= bit;
      if (adc >= WHITE_THRESHOLD)
         scan_white |= bit;

      channel = (channel + 1U) & 0x07U;
      if (channel == 0)
      {
         track_black = scan_black;
         track_white = scan_white;

         scan_black = 0;
         scan_white = 0;
      }
      ADMUX = (1 << REFS0) | channel;
   }

   take_sample = !take_sample;
   ADCSRA |= (1 << ADSC);
}


#endif
static int16_t Track_Position(uint8_t mask)
{
   int16_t sum = 0;
   uint8_t count = 0;
   for (uint8_t i = 0; i < 8; i++)
   {
      if (mask & (1U << i))
      {
         sum += weight[i];
         count++;
      }
   }
   return count ? (sum * 10) / count : 0;
}


typedef struct
{
   int8_t position; // ADC index in quarter-sensor units.
} LineTarget;

typedef struct
{
   uint8_t first;
   uint8_t opposite_seen;
   uint8_t center_held;
   uint8_t expired;
   uint16_t started;
} EdgeEvent;

static uint8_t Select_Target(LineTarget *target, uint8_t mask)
{
   uint8_t selected = 0;
   int8_t best_distance = 5;
   int8_t next_position = target->position;
   uint8_t i = 0;
   while (i < 8)
   {
      if (!(mask & (1U << i)))
      {
         i++;
         continue;
      }

      uint8_t first = i;
      while (i < 8 && (mask & (1U << i)))
         i++;
      uint8_t last = i - 1U;
      int8_t position = 2 * (first + last);
      // At merged lines, keep only the sensors near the existing target.
      if (last - first >= 2)
      {
         while (first < last && 4 * first < target->position - 4)
            first++;
         while (last > first && 4 * last > target->position + 4)
            last--;
         position = 2 * (first + last);
      }

      int8_t distance = position - target->position;
      if (distance < 0)
         distance = -distance;
      if (distance < best_distance)
      {
         best_distance = distance;
         next_position = position;
         selected = (uint8_t)(((1U << (last - first + 1U)) - 1U) << first);
      }
   }
   target->position = next_position;
   return selected;
}

#ifndef LINE_SIM
static
#endif
void Follow_Target(uint8_t selected, int16_t base_pwm)
{
   int16_t correction = Track_Position(selected) * KP / 10;
   Motor_Set(base_pwm + correction, base_pwm - correction);
}

static uint8_t Update_Edge_Event(EdgeEvent *event, uint8_t ends,
                                 uint8_t centered, uint16_t now)
{
   if (!event->first)
   {
      if (!ends)
         return 0;
      event->first = ends & LEFT_EDGE ? LEFT_EDGE : RIGHT_EDGE;
      event->opposite_seen = 0;
      event->center_held = centered;
      event->expired = 0;
      event->started = now;
   }

   event->center_held &= centered;
   if (!event->expired)
   {
      if ((uint16_t)(now - event->started) > EDGE_WINDOW_TICKS)
         event->expired = 1;
      else if (ends & (EDGE_SENSORS ^ event->first))
         event->opposite_seen = 1;
   }
   if (event->opposite_seen && event->center_held)
      return 1;
   return 0;
}

#ifndef LINE_SIM
static
#endif
void Show_Sensors(uint8_t mask)
{
   uint8_t led = 0xFF;
   for (uint8_t i = 0; i < 8; i++)
   {
      uint8_t index = REVERSE_SENSOR_ORDER ? 7 - i : i;
      if (mask & (1U << index))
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
   sei();
#endif

   uint8_t ctr = 0;
   uint8_t running = 0;
   uint8_t prev_sw1 = 0;
   uint8_t marker_armed = 0;
   uint8_t clear_scans = 0;
   uint8_t mission_paused = 0;
   uint16_t mission_start = 0;
   uint8_t circle_locked = 0;
   uint8_t circle_white_seen = 0;
   uint8_t reverse_centered = 0;
   int8_t pivot = 0;
   uint8_t center_cleared = 0;
   uint8_t incoming_seen = 0;
   LineTarget target = { 14 };
   EdgeEvent event = { 0, 0, 0, 0, 0 };

#ifdef LINE_SIM
   // Run one iteration with virtual inputs. The host schedules the 5 ms delay.
   void tick(uint8_t blackMask, uint8_t whiteMask, uint16_t ticks, bool startButton) {
      track_black = blackMask;
      track_white = whiteMask;
      TCNT3 = ticks;
      PIND = startButton ? 2 : 3;
      do
#else
   for (;;)
#endif
   {
      uint8_t buttons = PIND;
      uint8_t start = !(buttons & (1U << PD0));
      if (start && !prev_sw1 && ctr == 0)
      {
         _delay_ms(20);
         buttons = PIND;
         start = !(buttons & (1U << PD0));
      }
      uint8_t start_pressed = start && !prev_sw1;
      prev_sw1 = start;

      uint8_t saved = SREG;
      cli();
      uint8_t black = track_black;
      uint8_t white = track_white;
      SREG = saved;
      uint16_t now = TCNT3;

      uint8_t follow_white = ctr == 2 || ctr == CIRCLE_CTR;
      uint8_t mask = follow_white ? white : black;
      int16_t base_pwm = ctr == 2 ? REVERSE_BASE_PWM : BASE_PWM;
      Show_Sensors(mask);

      if (!(buttons & (1U << PD1)))
         running = 0;
      if (ctr == FINISH_CTR)
      {
         Show_Sensors((uint8_t)((1U << FINISH_CTR) - 1U));
         Motor_Stop();
         _delay_ms(5);
         continue;
      }

      uint8_t marker = !running && ctr == 0 && start_pressed &&
                       (buttons & (1U << PD1)) && black == 0xFFU;
      if (ctr != 0 && !running)
      {
         Motor_Stop();
         _delay_ms(5);
         continue;
      }

      if (mission_paused)
      {
         uint16_t elapsed = (uint16_t)(now - mission_start);
         if (elapsed < MISSION_STOP_TICKS)
         {
            Show_Sensors(elapsed >= 2U * MISSION_LED_TICKS ? 0x7EU :
                         elapsed >= MISSION_LED_TICKS ? 0x3CU : CENTER_SENSORS);
            _delay_ms(5);
            continue;
         }
         mission_paused = 0;
      }

      uint8_t selected = Select_Target(&target, mask);
      uint8_t centered = (selected & CENTER_SENSORS) != 0;
      uint8_t ends = mask & EDGE_SENSORS;

      if (running && pivot)
      {
         uint8_t incoming_side = pivot < 0 ? LEFT_HALF : RIGHT_HALF;
         if (!(mask & CENTER_SENSORS))
            center_cleared = 1;
         if (center_cleared && (mask & incoming_side & (uint8_t)~CENTER_SENSORS))
            incoming_seen = 1;

         if (center_cleared && incoming_seen &&
             (mask & incoming_side & CENTER_SENSORS))
         {
            pivot = 0;
            target.position = 14;
            event.first = 0;
            clear_scans = 0;
            if (circle_locked && circle_white_seen)
               circle_locked = 0;
            selected = Select_Target(&target, mask);
            Follow_Target(selected, base_pwm);
         }
         else
            Motor_Set(pivot * TURN_PWM, -pivot * TURN_PWM);

         _delay_ms(5);
         continue;
      }

      if (running && circle_locked && centered)
         circle_white_seen = 1;

      if (running && !marker_armed)
      {
         // A sustained tracking line, clear of both outer sensors, rearms counting.
         if (centered && !ends)
         {
            if (++clear_scans >= MARKER_RELEASE_SCANS)
               marker_armed = 1;
         }
         else
            clear_scans = 0;
      }

      if (running && marker_armed)
      {
         // Black crossbars replace the white center line in inverted segments.
         if (follow_white && !circle_locked && reverse_centered && black == 0xFFU)
            marker = 1;
         else if (Update_Edge_Event(&event, ends, centered, now) && !circle_locked)
            marker = 1;

         if (!marker && event.first && !(ends & event.first) &&
             event.expired)
            pivot = event.first == LEFT_EDGE ? -1 : 1;
      }

      if (running && circle_locked && !mask && circle_white_seen && !pivot && !event.first)
         pivot = target.position > 14 ? 1 : -1;
      if (pivot)
      {
         center_cleared = !(mask & CENTER_SENSORS);
         incoming_seen = 0;
         marker_armed = 0;
         event.first = 0;
         Motor_Stop();
         Motor_Set(pivot * TURN_PWM, -pivot * TURN_PWM);
         _delay_ms(5);
         continue;
      }

      if (marker)
      {
         ctr++;
         running = ctr != FINISH_CTR;
         marker_armed = 0;
         clear_scans = 0;
         event.first = 0;
         target.position = 14;
         reverse_centered = 0;
         circle_locked = ctr == CIRCLE_CTR;
         circle_white_seen = 0;
         mission_paused = ctr == 4;
         mission_start = now;
         if (!running || mission_paused)
            Motor_Stop();
         else
            Follow_Target(0, ctr == 2 ? REVERSE_BASE_PWM : BASE_PWM);
      }
      else if (running)
      {
         if (centered && follow_white)
            reverse_centered = 1;
         if (selected || event.first || ctr <= 2 || !marker_armed)
            Follow_Target(selected, base_pwm);
         else
            Motor_Stop();
      }

      _delay_ms(5);
   }
#ifdef LINE_SIM
      while (false);
   }
};
#else
}
#endif
