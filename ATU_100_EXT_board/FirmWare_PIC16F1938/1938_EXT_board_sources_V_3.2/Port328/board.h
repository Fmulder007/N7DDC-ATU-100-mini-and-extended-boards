#ifndef PORT328_BOARD_H
#define PORT328_BOARD_H

#ifndef F_CPU
#define F_CPU 1000000UL
#endif

#include <avr/io.h>

/* Измерительный тракт */
#define ADC_VCC_MV             5000UL
#define ADC_OVERLOAD_MV        4000UL

/* Релейные выходы */
#define RELAY_ACTIVE_LOW       0
#define L_INVERT               0
#define RELAY_DELAY_MS         10U

/* Двухцветный LED */
#define LED_ACTIVE_LOW         1

/* Конфигурация 6x6 */
#define L_Q                    6
#define C_Q                    6
#define L_LINEAR               0
#define C_LINEAR               0

/* Начальные параметры, требуют проверки на реальном тракте */
#define POWER_HIGH             0
#define D_CORRECTION           1
#define K_MULT                 32
#define MIN_POWER_FOR_START    10
#define MAX_POWER_FOR_START    0
#define MAX_SWR_FOR_TUNE       0
#define AUTO_DELTA             150

/* Времена интерфейса одной кнопки */
#define BUTTON_DEBOUNCE_MS     25U
#define BUTTON_DOUBLE_MS       280U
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
#define ADC_FWD_CHANNEL        0
#define ADC_REV_CHANNEL        1

#endif
