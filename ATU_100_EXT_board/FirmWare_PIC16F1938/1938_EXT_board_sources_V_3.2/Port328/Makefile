MCU       = atmega328p
F_CPU     = 1000000UL
TARGET    = atu100_port328
CC        = avr-gcc
OBJCOPY   = avr-objcopy
SIZE      = avr-size

CFLAGS    = -mmcu=$(MCU) -DF_CPU=$(F_CPU) -std=gnu11 -Os -Wall -Wextra \
            -ffunction-sections -fdata-sections
LDFLAGS   = -mmcu=$(MCU) -Wl,--gc-sections
LDLIBS    = -lm

all: $(TARGET).hex

$(TARGET).elf: main.c board.h
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ main.c $(LDLIBS)
	$(SIZE) -C --mcu=$(MCU) $@

$(TARGET).hex: $(TARGET).elf
	$(OBJCOPY) -O ihex -R .eeprom $< $@

clean:
	rm -f $(TARGET).elf $(TARGET).hex

.PHONY: all clean
