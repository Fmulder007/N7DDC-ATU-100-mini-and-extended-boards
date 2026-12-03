#ifndef F_CPU
#define F_CPU 1000000UL
#endif

#include <avr/io.h>
#include <avr/eeprom.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include <stdint.h>
#include <stdbool.h>

#include "board.h"

/* Состояние, перенесённое из PIC-версии */
static uint8_t ind = 0;
static uint8_t cap = 0;
static uint8_t SW = 0;
static uint8_t step_cap = 0;
static uint8_t step_ind = 0;
static uint8_t L_mult = 2;
static uint8_t C_mult = 2;
static uint8_t Auto = 0;
static uint8_t Soft_tune = 0;
static uint8_t Bypas = 0;
static uint8_t Auto_mem = 0;
static uint8_t cap_mem = 0;
static uint8_t ind_mem = 0;
static uint8_t SW_mem = 0;

static int16_t SWR = 0;
static int16_t PWR = 0;
static int16_t P_max = 0;
static int16_t swr_a = 0;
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

static void wait_button_release(void)
{
    while (button_is_pressed()) delay_ms(10);
    delay_ms(BUTTON_DEBOUNCE_MS);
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
    if (POWER_HIGH) p = p * p / 50.0f;
    else p = p * p / 5.0f;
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

        /* Нажатие во время ожидания RF отменяет текущую настройку. */
        if (button_is_pressed()) {
            wait_button_release();
            SWR = 0;
            return;
        }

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
    swr_a = SWR;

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

static void save_match(void)
{
    eeprom_update_byte((uint8_t *)(uintptr_t)255, cap);
    eeprom_update_byte((uint8_t *)(uintptr_t)254, ind);
    eeprom_update_byte((uint8_t *)(uintptr_t)253, SW);
    eeprom_update_byte((uint8_t *)(uintptr_t)252, (uint8_t)(swr_a >> 8));
    eeprom_update_byte((uint8_t *)(uintptr_t)251, (uint8_t)swr_a);
}

static void load_match(void)
{
    uint8_t value;
    uint16_t saved_swr;

    value = eeprom_read_byte((const uint8_t *)(uintptr_t)255);
    cap = (value <= 63) ? value : 0;

    value = eeprom_read_byte((const uint8_t *)(uintptr_t)254);
    ind = (value <= 63) ? value : 0;

    value = eeprom_read_byte((const uint8_t *)(uintptr_t)253);
    SW = (value <= 1) ? value : 0;

    value = eeprom_read_byte((const uint8_t *)(uintptr_t)2);
    Auto = (value == 1) ? 1 : 0;

    saved_swr = ((uint16_t)eeprom_read_byte((const uint8_t *)(uintptr_t)252) << 8) |
                (uint16_t)eeprom_read_byte((const uint8_t *)(uintptr_t)251);
    swr_a = (int16_t)saved_swr;
}

static void bypass_toggle(void)
{
    if (!Bypas) {
        cap_mem = cap;
        ind_mem = ind;
        SW_mem = SW;
        Auto_mem = Auto;

        cap = 0;
        ind = L_INVERT ? L_RELAY_MASK : 0;
        SW = 1;
        set_ind(ind);
        set_cap(cap);
        set_sw(SW);
        Auto = 0;
        Bypas = 1;
    } else {
        Bypas = 0;
        cap = cap_mem;
        ind = ind_mem;
        SW = SW_mem;
        set_cap(cap);
        set_ind(ind);
        set_sw(SW);
        Auto = Auto_mem;
    }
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
    if (Bypas) bypass_toggle();

    tx_request(1);
    delay_ms(250);
    tune();
    tx_request(0);

    SWR_fixed_old = SWR;
    save_match();
}

static void button_task(void)
{
    uint16_t first;
    uint16_t second;

    if (!button_is_pressed()) return;

    first = read_button_press_ms();
    if (first == 0) return;

    if (first >= BUTTON_LONG_MS) {
        tune_command();
        return;
    }

    delay_ms(BUTTON_DOUBLE_MS);
    if (button_is_pressed()) {
        second = read_button_press_ms();
        if (second >= BUTTON_LONG_MS) {
            tune_command();
        } else if (second != 0) {
            Auto = Auto ? 0 : 1;
            eeprom_update_byte((uint8_t *)(uintptr_t)2, Auto);
        }
    } else {
        bypass_toggle();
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
        if (PWR > peak_power) {
            peak_power = PWR;
            swr_fixed = SWR;
        }
        delay_ms(3);
    }

    if (peak_power >= 100)
        peak_power = (int16_t)(((peak_power + 5) / 10) * 10);

    Power = peak_power;
    if (Power < 10) swr_fixed = 0;
    lcd_swr(swr_fixed);

    if (Auto &&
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
    load_match();

    set_ind(ind);
    set_cap(cap);
    set_sw(SW);
    lcd_swr(0);

    for (;;) {
        wdt_reset();
        button_task();
        power_measure_cycle();

        if (Soft_tune && !Bypas) {
            Soft_tune = 0;
            tune_command();
        }
    }
}
