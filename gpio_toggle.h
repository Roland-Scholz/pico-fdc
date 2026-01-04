/*
 * gpio_toggle.h
 * 
 * Header für Assembler GPIO-Funktionen
 */

#ifndef GPIO_TOGGLE_H
#define GPIO_TOGGLE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Toggled einen GPIO Pin (XOR Operation)
 * @param gpio GPIO Nummer (0-29)
 */
void gpio_toggle_asm(uint gpio);

/**
 * Toggled einen GPIO Pin (schnellste Variante)
 * @param gpio GPIO Nummer (0-29)
 */
void gpio_toggle_fast(uint gpio);

/**
 * Setzt einen GPIO Pin auf HIGH (1)
 * @param gpio GPIO Nummer (0-29)
 */
void gpio_set_asm(uint gpio);

/**
 * Setzt einen GPIO Pin auf LOW (0)
 * @param gpio GPIO Nummer (0-29)
 */
void gpio_clear_asm(uint gpio);

/**
 * Liest den Zustand eines GPIO Pins
 * @param gpio GPIO Nummer (0-29)
 * @return 0 für LOW, 1 für HIGH
 */
uint32_t gpio_read_asm(uint gpio);

/**
 * Toggled mehrere GPIO Pins gleichzeitig
 * @param mask Bitmaske der zu togglenden Pins
 */
void gpio_toggle_multiple(uint32_t mask);

/**
 * Schreibt Werte zu mehreren GPIOs
 * @param mask Maske der zu ändernden Pins
 * @param values Werte (1=HIGH, 0=LOW)
 */
void gpio_write_mask(uint32_t mask, uint32_t values);

#ifdef __cplusplus
}
#endif

#endif // GPIO_TOGGLE_H