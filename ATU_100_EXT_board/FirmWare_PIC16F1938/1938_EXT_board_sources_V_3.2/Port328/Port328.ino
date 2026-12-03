#ifndef F_CPU
#define F_CPU 1000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include <stdint.h>
#include <stdbool.h>

/* Настройки аппаратной конфигурации */

/* Каналы измерения: 0 = ADC0/PC0, 1 = ADC1/PC1 и т.д. */
#define ADC_FWD_CHANNEL        0
#define ADC_REV_CHANNEL        1

/* Измерительный тракт */
#define ADC_VCC_MV             5000UL

/* Релейные выходы */
#define RELAY_ACTIVE_LOW       0
#define L_INVERT               0
#define RELAY_DELAY_MS         10U
#define RELAY_SLEEP_TIMEOUT_SEC 0UL  /* 0 — отключить сон реле */

/* Двухцветный LED */
#define LED_ACTIVE_LOW         1

/* Конфигурация 6x6 */
#define L_Q                    6
#define C_Q                    6
#define L_LINEAR               0
#define C_LINEAR               0

/* Начальные параметры, требуют проверки на реальном тракте */
#define D_CORRECTION           1
#define K_MULT                 32
#define MIN_POWER_FOR_START    10
#define MAX_POWER_FOR_START    0
#define MAX_SWR_FOR_TUNE       0
#define AUTO_DELTA             150
#define AUTO_MODE              0  /* 0 — выкл., 1 — вкл. */

/* Времена интерфейса одной кнопки */
#define BUTTON_DEBOUNCE_MS     25U
#define BUTTON_LONG_MS         700U

/* GPIO */
#define L_RELAY_MASK           0x3F
#define C_RELAY_MASK           0x3F
#define SW_BIT                 _BV(PB6)
#define LED_GREEN_BIT          _BV(PB7)
#define LED_RED_BIT            _BV(PD6)
#define BUTTON_BIT             _BV(PD7)
#define TX_N_BIT               _BV(PC2)
#define TX_P_BIT               _BV(PC3)

/* Состояние, перенесённое из PIC-версии */
static uint8_t ind = 0;
static uint8_t cap = 0;
static uint8_t SW = 0;
static uint8_t step_cap = 0;
static uint8_t step_ind = 0;
static uint8_t L_mult = 2;
static uint8_t C_mult = 2;
static uint8_t Soft_tune = 0;

#if RELAY_SLEEP_TIMEOUT_SEC > 0UL
/* Timer1 даёт точный шаг 1 мс для таймаута отключения реле. */
static volatile uint32_t relay_clock_ms = 0;
static uint32_t relay_idle_since_ms = 0;
static uint8_t relays_sleeping = 0;

ISR(TIMER1_COMPA_vect)
{
    relay_clock_ms++;
}

static uint32_t relay_millis(void)
{
    uint8_t saved_sreg = SREG;
    uint32_t value;

    cli();
    value = relay_clock_ms;
    SREG = saved_sreg;

    return value;
}
#endif

static int16_t SWR = 0;
static int16_t PWR = 0;
static int16_t P_max = 0;
static int16_t Power = 0;
static int16_t SWR_fixed_old = 0;
static uint8_t p_cnt = 0;

static const int16_t Rel_Del = RELAY_DELAY_MS;
static const int16_t min_for_start = MIN_POWER_FOR_START;
static const int16_t max_for_start = MAX_POWER_FOR_START;
static const int16_t max_swr = MAX_SWR_FOR_TUNE;
static const int16_t Auto_delta = AUTO_DELTA;

static void delay_ms(uint16_t ms)
{
    while (ms--) {
        _delay_ms(1.0);
        wdt_reset();
    }
}

static uint8_t button_is_pressed(void)
{
    return (PIND & BUTTON_BIT) == 0;
}

static void led_set(uint8_t green, uint8_t red)
{
#if LED_ACTIVE_LOW
    if (green) PORTB &= (uint8_t)~LED_GREEN_BIT;
    else       PORTB |= LED_GREEN_BIT;
    if (red)   PORTD &= (uint8_t)~LED_RED_BIT;
    else       PORTD |= LED_RED_BIT;
#else
    if (green) PORTB |= LED_GREEN_BIT;
    else       PORTB &= (uint8_t)~LED_GREEN_BIT;
    if (red)   PORTD |= LED_RED_BIT;
    else       PORTD &= (uint8_t)~LED_RED_BIT;
#endif
}

static void lcd_swr(int16_t swr)
{
    if (swr == 0) led_set(0, 0);
    else if (swr <= 150) led_set(1, 0);
    else if (swr <= 250) led_set(1, 1);
    else led_set(0, 1);
}

/* Короткий сигнал подтверждения уже распознанного нажатия кнопки. */
static void button_feedback(uint8_t long_press)
{
    uint8_t green_before;
    uint8_t red_before;

#if LED_ACTIVE_LOW
    green_before = (PORTB & LED_GREEN_BIT) == 0;
    red_before = (PORTD & LED_RED_BIT) == 0;
#else
    green_before = (PORTB & LED_GREEN_BIT) != 0;
    red_before = (PORTD & LED_RED_BIT) != 0;
#endif

    /* Короткая пауза делает вспышку заметной даже при таком же цвете КСВ. */
    led_set(0, 0);
    delay_ms(50);

    if (long_press) led_set(0, 1);
    else led_set(1, 0);

    delay_ms(250);
    led_set(green_before, red_before);
}

static void tx_request(uint8_t active)
{
    if (active) {
        PORTC &= (uint8_t)~TX_N_BIT;
        PORTC |= TX_P_BIT;
    } else {
        PORTC |= TX_N_BIT;
        PORTC &= (uint8_t)~TX_P_BIT;
    }
}

static void board_init(void)
{
    /* Сначала безопасные уровни, затем направление выводов. */
#if RELAY_ACTIVE_LOW
    PORTB = LED_GREEN_BIT | L_RELAY_MASK | SW_BIT;
    PORTD = LED_RED_BIT | BUTTON_BIT | C_RELAY_MASK;
#else
    PORTB = LED_GREEN_BIT;
    PORTD = LED_RED_BIT | BUTTON_BIT;
#endif
    PORTC = TX_N_BIT;

    DDRB = 0xFF;
    DDRD = 0x7F;
    DDRC = TX_N_BIT | TX_P_BIT;

    PORTD |= BUTTON_BIT; /* Внутренняя подтяжка PD7 */
    PORTC &= (uint8_t)~(_BV(PC0) | _BV(PC1) | _BV(PC4) | _BV(PC5));

    ADMUX = _BV(REFS0); /* AVCC как опора, ADC0 */
    ADCSRA = _BV(ADEN) | _BV(ADPS1) | _BV(ADPS0); /* 1 МГц / 8 = 125 кГц */
    DIDR0 = _BV(ADC0D) | _BV(ADC1D);

    wdt_enable(WDTO_1S);

#if RELAY_SLEEP_TIMEOUT_SEC > 0UL
    /* Timer1: CTC, 1 мс при F_CPU=1 МГц и предделителе 8. */
    TCCR1A = 0;
    TCCR1B = 0;
    TCNT1 = 0;
    OCR1A = (uint16_t)((F_CPU / 8UL / 1000UL) - 1UL);
    TIFR1 = _BV(OCF1A);
    TIMSK1 = _BV(OCIE1A);
    TCCR1B = _BV(WGM12) | _BV(CS11);
    sei();
#endif
}

static uint16_t adc_read_raw(uint8_t channel)
{
    ADMUX = _BV(REFS0) | (channel & 0x07);
    _delay_us(10);
    ADCSRA |= _BV(ADSC);
    while (ADCSRA & _BV(ADSC)) wdt_reset();
    return ADC;
}

static uint16_t adc_read_pic_scale(uint8_t channel)
{
    uint16_t raw = adc_read_raw(channel);
    uint32_t scaled = ((uint32_t)raw * ADC_VCC_MV + 512UL) / 1024UL;
    if (scaled > 65535UL) scaled = 65535UL;
    return (uint16_t)scaled;
}

static uint16_t get_reverse(void)
{
    return adc_read_pic_scale(ADC_REV_CHANNEL);
}

static uint16_t get_forward(void)
{
    uint16_t raw = adc_read_raw(ADC_FWD_CHANNEL);
    uint32_t scaled = ((uint32_t)raw * ADC_VCC_MV + 512UL) / 1024UL;

    if (scaled > 65535UL) scaled = 65535UL;
    return (uint16_t)scaled;
}

static uint16_t correction(uint16_t input)
{
    if (input <= 80) return 0;
    if (input <= 171) input += 244;
    else if (input <= 328) input += 254;
    else if (input <= 582) input += 280;
    else if (input <= 820) input += 297;
    else if (input <= 1100) input += 310;
    else if (input <= 2181) input += 430;
    else if (input <= 3322) input += 484;
    else if (input <= 4623) input += 530;
    else if (input <= 5862) input += 648;
    else if (input <= 7146) input += 743;
    else if (input <= 8502) input += 800;
    else if (input <= 10500) input += 840;
    else input += 860;
    return input;
}

static void get_pwr(void)
{
    uint32_t forward = get_forward();
    uint32_t reverse = get_reverse();
    float p;

    if (D_CORRECTION) p = (float)correction((uint16_t)(forward * 3UL));
    else p = (float)(forward * 3UL);

    if (reverse >= forward) forward = 999;
    else {
        forward = ((forward + reverse) * 100UL) / (forward - reverse);
        if (forward > 999UL) forward = 999UL;
    }

    p = p * K_MULT / 1000.0f;
    p = p / 1.414f;
    p = p * p / 5.0f;
    p += 0.5f;

    if (p > 32767.0f) PWR = 32767;
    else PWR = (int16_t)p;

    if (forward < 100UL) SWR = 999;
    else SWR = (int16_t)forward;
}

static void show_pwr(int16_t power, int16_t swr)
{
    Power = power;
    lcd_swr(swr);
}

static void get_swr(void)
{
    get_pwr();
    if (p_cnt != 100) {
        p_cnt++;
        if (PWR > P_max) P_max = PWR;
    } else {
        p_cnt = 0;
        show_pwr(P_max, SWR);
        P_max = 0;
    }

    while ((PWR < min_for_start) ||
           ((PWR > max_for_start) && (max_for_start > 0))) {
        wdt_reset();

        get_pwr();
        if (p_cnt != 100) {
            p_cnt++;
            if (PWR > P_max) P_max = PWR;
        } else {
            p_cnt = 0;
            show_pwr(P_max, SWR);
            P_max = 0;
        }
        delay_ms(1);
    }
}

static void set_ind(uint8_t value)
{
    uint8_t physical = (uint8_t)(value & L_RELAY_MASK);
#if L_INVERT
    physical ^= L_RELAY_MASK;
#endif
#if RELAY_ACTIVE_LOW
    physical ^= L_RELAY_MASK;
#endif
    PORTB = (PORTB & (uint8_t)~L_RELAY_MASK) | physical;
    delay_ms((uint16_t)Rel_Del);
}

static void set_cap(uint8_t value)
{
    uint8_t physical = (uint8_t)(value & C_RELAY_MASK);
#if RELAY_ACTIVE_LOW
    physical ^= C_RELAY_MASK;
#endif
    PORTD = (PORTD & (uint8_t)~C_RELAY_MASK) | physical;
    delay_ms((uint16_t)Rel_Del);
}

static void set_sw(uint8_t value)
{
    uint8_t on = value ? 1 : 0;
#if RELAY_ACTIVE_LOW
    on = (uint8_t)!on;
#endif
    if (on) PORTB |= SW_BIT;
    else PORTB &= (uint8_t)~SW_BIT;
    delay_ms((uint16_t)Rel_Del);
}

#if RELAY_SLEEP_TIMEOUT_SEC > 0UL
static void relay_sleep_wake(void)
{
    if (relays_sleeping) {
        set_ind(ind);
        set_cap(cap);
        set_sw(SW);
        relays_sleeping = 0;
    }

    relay_idle_since_ms = relay_millis();
}

static void relay_sleep_check(void)
{
    uint32_t now;

    if (relays_sleeping) return;

    now = relay_millis();
    if ((uint32_t)(now - relay_idle_since_ms) >=
        (uint32_t)(RELAY_SLEEP_TIMEOUT_SEC * 1000UL)) {
        /* Физически отключаем реле, не меняя сохранённые значения ind/cap/SW. */
        set_ind(0);
        set_cap(0);
        set_sw(0);
        relays_sleeping = 1;
    }
}
#endif

static void atu_reset(void)
{
    ind = 0;
    cap = 0;
    set_ind(ind);
    set_cap(cap);
    delay_ms((uint16_t)Rel_Del);
}

/* Алгоритм подбора L/C перенесён из main.h; диапазон аппаратуры — 6 бит. */
static void coarse_cap(void)
{
    uint8_t step = 3;
    uint8_t count;
    int16_t min_swr;

    cap = 0;
    set_cap(cap);
    step_cap = step;
    get_swr();
    if (SWR == 0) return;

    min_swr = SWR + SWR / 20;
    for (count = step; count <= 31;) {
        set_cap((uint8_t)(count * C_mult));
        get_swr();
        if (SWR == 0) return;

        if (SWR < min_swr) {
            min_swr = SWR + SWR / 20;
            cap = (uint8_t)(count * C_mult);
            step_cap = step;
            if (SWR < 120) break;

            count = (uint8_t)(count + step);
            if ((C_LINEAR == 0) && (count == 9)) count = 8;
            else if ((C_LINEAR == 0) && (count == 17)) {
                count = 16;
                step = 4;
            }
        } else break;
    }
    set_cap(cap);
}

static void coarse_tune(void)
{
    uint8_t step = 3;
    uint8_t count;
    uint8_t mem_cap = 0;
    uint8_t mem_step_cap = 3;
    int16_t min_swr;

    step_ind = step;
    min_swr = SWR + SWR / 20;

    for (count = 0; count <= 31;) {
        set_ind((uint8_t)(count * L_mult));
        coarse_cap();
        if (SWR == 0) return;

        get_swr();
        if (SWR == 0) return;

        if (SWR < min_swr) {
            min_swr = SWR + SWR / 20;
            ind = (uint8_t)(count * L_mult);
            mem_cap = cap;
            step_ind = step;
            mem_step_cap = step_cap;
            if (SWR < 120) break;

            count = (uint8_t)(count + step);
            if ((L_LINEAR == 0) && (count == 9)) count = 8;
            else if ((L_LINEAR == 0) && (count == 17)) {
                count = 16;
                step = 4;
            }
        } else break;
    }

    cap = mem_cap;
    set_ind(ind);
    set_cap(cap);
    step_cap = mem_step_cap;
    delay_ms(10);
}

static void sharp_cap(void)
{
    uint8_t range, count, max_range, min_range;
    int16_t min_swr;

    range = (uint8_t)(step_cap * C_mult);
    max_range = (uint8_t)(cap + range);
    if (max_range > (uint8_t)(32 * C_mult - 1))
        max_range = (uint8_t)(32 * C_mult - 1);
    min_range = (cap > range) ? (uint8_t)(cap - range) : 0;

    cap = min_range;
    set_cap(cap);
    get_swr();
    if (SWR == 0) return;
    min_swr = SWR;

    for (count = (uint8_t)(min_range + C_mult);
         count <= max_range;
         count = (uint8_t)(count + C_mult)) {
        set_cap(count);
        get_swr();
        if (SWR == 0) return;

        if (SWR >= min_swr) { delay_ms(10); get_swr(); }
        if (SWR >= min_swr) { delay_ms(10); get_swr(); }

        if (SWR < min_swr) {
            min_swr = SWR;
            cap = count;
            if (SWR < 120) break;
        } else break;
    }
    set_cap(cap);
}

static void sharp_ind(void)
{
    uint8_t range, count, max_range, min_range;
    int16_t min_swr;

    range = (uint8_t)(step_ind * L_mult);
    max_range = (uint8_t)(ind + range);
    if (max_range > (uint8_t)(32 * L_mult - 1))
        max_range = (uint8_t)(32 * L_mult - 1);
    min_range = (ind > range) ? (uint8_t)(ind - range) : 0;

    ind = min_range;
    set_ind(ind);
    get_swr();
    if (SWR == 0) return;
    min_swr = SWR;

    for (count = (uint8_t)(min_range + L_mult);
         count <= max_range;
         count = (uint8_t)(count + L_mult)) {
        set_ind(count);
        get_swr();
        if (SWR == 0) return;

        if (SWR >= min_swr) { delay_ms(10); get_swr(); }
        if (SWR >= min_swr) { delay_ms(10); get_swr(); }

        if (SWR < min_swr) {
            min_swr = SWR;
            ind = count;
            if (SWR < 120) break;
        } else break;
    }
    set_ind(ind);
}

static void sub_tune(void)
{
    int16_t swr_mem;
    uint8_t ind_mem_local;
    uint8_t cap_mem_local;

    swr_mem = SWR;

    coarse_tune();
    if (SWR == 0) { atu_reset(); return; }
    get_swr();
    if (SWR < 120) return;

    sharp_ind();
    if (SWR == 0) { atu_reset(); return; }
    get_swr();
    if (SWR < 120) return;

    sharp_cap();
    if (SWR == 0) { atu_reset(); return; }
    get_swr();
    if (SWR < 120) return;

    if ((SWR < 200) && (SWR < swr_mem) && ((swr_mem - SWR) > 100)) return;

    swr_mem = SWR;
    ind_mem_local = ind;
    cap_mem_local = cap;

    SW = SW ? 0 : 1;
    atu_reset();
    set_sw(SW);
    delay_ms(50);
    get_swr();
    if (SWR < 120) return;

    coarse_tune();
    if (SWR == 0) { atu_reset(); return; }
    get_swr();
    if (SWR < 120) return;

    sharp_ind();
    if (SWR == 0) { atu_reset(); return; }
    get_swr();
    if (SWR < 120) return;

    sharp_cap();
    if (SWR == 0) { atu_reset(); return; }
    get_swr();
    if (SWR < 120) return;

    if (SWR > swr_mem) {
        SW = SW ? 0 : 1;
        set_sw(SW);
        ind = ind_mem_local;
        cap = cap_mem_local;
        set_ind(ind);
        set_cap(cap);
        SWR = swr_mem;
    }
}

static void tune(void)
{
    p_cnt = 0;
    P_max = 0;

    get_swr();
    if (SWR < 110) return;

    atu_reset();
    delay_ms(50);
    get_swr();

    if (SWR < 110) return;
    if ((max_swr > 110) && (SWR > max_swr)) return;

    sub_tune();
    if (SWR == 0) { atu_reset(); return; }
    if (SWR < 120) return;
    if ((C_Q == 5) && (L_Q == 5)) return;

    if (L_Q > 5) {
        step_ind = L_mult;
        L_mult = 1;
        sharp_ind();
    }
    if (SWR < 120) return;

    if (C_Q > 5) {
        step_cap = C_mult;
        C_mult = 1;
        sharp_cap();
    }

    L_mult = (L_Q == 5) ? 1 : ((L_Q == 6) ? 2 : 4);
    C_mult = (C_Q == 5) ? 1 : ((C_Q == 6) ? 2 : 4);
}

static uint16_t read_button_press_ms(void)
{
    uint16_t elapsed = 0;

    delay_ms(BUTTON_DEBOUNCE_MS);
    if (!button_is_pressed()) return 0;

    while (button_is_pressed()) {
        delay_ms(10);
        if (elapsed < 5000) elapsed += 10;
    }
    delay_ms(BUTTON_DEBOUNCE_MS);
    return elapsed;
}

static void tune_command(void)
{
#if RELAY_SLEEP_TIMEOUT_SEC > 0UL
    /* Перед включением передатчика возвращаем рабочее положение реле. */
    relay_sleep_wake();
#endif
    tx_request(1);
    delay_ms(250);
    tune();
    tx_request(0);

    SWR_fixed_old = SWR;
#if RELAY_SLEEP_TIMEOUT_SEC > 0UL
    /* После настройки начинаем отсчёт таймаута заново. */
    relay_sleep_wake();
#endif
}

static void button_task(void)
{
    uint16_t press_ms;

    if (!button_is_pressed()) return;

    press_ms = read_button_press_ms();
    if (press_ms == 0) return;

    if (press_ms >= BUTTON_LONG_MS) {
        button_feedback(1);
        tune_command();
    } else {
        button_feedback(0);
        atu_reset();
    }
}

static void power_measure_cycle(void)
{
    uint8_t peak_count;
    int16_t peak_power = 0;
    int16_t swr_fixed = 0;
    int16_t delta = Auto_delta - 100;

    for (peak_count = 0; peak_count < 120; peak_count++) {
        get_pwr();

#if RELAY_SLEEP_TIMEOUT_SEC > 0UL
        if (PWR >= min_for_start) relay_sleep_wake();
        else relay_sleep_check();
#endif

        if (PWR > peak_power) {
            peak_power = PWR;
            swr_fixed = SWR;
        }
        delay_ms(3);

        if (button_is_pressed()) {
            button_task();
            return;
        }
    }

    if (peak_power >= 100)
        peak_power = (int16_t)(((peak_power + 5) / 10) * 10);

    Power = peak_power;
    if (Power < 10) swr_fixed = 0;
    lcd_swr(swr_fixed);

    if (AUTO_MODE &&
        (swr_fixed >= Auto_delta) &&
        (((swr_fixed > SWR_fixed_old) && ((swr_fixed - SWR_fixed_old) > delta)) ||
         ((swr_fixed < SWR_fixed_old) && ((SWR_fixed_old - swr_fixed) > delta)) ||
         (SWR_fixed_old == 999))) {
        Soft_tune = 1;
    }
}

int main(void)
{
    board_init();

    set_ind(ind);
    set_cap(cap);
    set_sw(SW);
    lcd_swr(0);

    for (;;) {
        wdt_reset();
        power_measure_cycle();

        if (Soft_tune) {
            Soft_tune = 0;
            tune_command();
        }
    }
}
