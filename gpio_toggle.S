/*
 * gpio_toggle.S
 * 
 * Assembler-Funktionen für GPIO Toggle auf Raspberry Pi Pico (RP2040)
 * 
 * Funktionen:
 *   - gpio_toggle_asm(uint gpio)     - Toggle via XOR
 *   - gpio_toggle_fast(uint gpio)    - Schnellste Variante
 *   - gpio_set_asm(uint gpio)        - GPIO auf 1 setzen
 *   - gpio_clear_asm(uint gpio)      - GPIO auf 0 setzen
 */

.syntax unified
.cpu cortex-m0plus
.thumb

/* SIO Register Adressen (RP2040) */
.equ SIO_BASE,          0xd0000000
.equ GPIO_IN_OFFSET,    0x004
.equ GPIO_OUT_OFFSET,   0x010
.equ GPIO_OUT_SET,      0x014
.equ GPIO_OUT_CLR,      0x018
.equ GPIO_OUT_XOR,      0x01c

/* ============================================================
 * gpio_toggle_asm
 * 
 *Toggled ein GPIO Pin via XOR Register
 * 
 * Parameter:
 *   r0 = GPIO Nummer (0-29)
 * 
 * Returns: nichts
 * ============================================================ */
.global gpio_toggle_asm
.type gpio_toggle_asm, %function
.thumb_func
gpio_toggle_asm:
    movs    r1, #1              // r1 = 1
    lsls    r1, r1, r0          // r1 = 1 << gpio (Maske erstellen)
    ldr     r2, =SIO_BASE       // r2 = SIO_BASE
 gpio_toggle_asm_loop:     
    str     r1, [r2, #GPIO_OUT_XOR]  // Toggle via XOR
 //   b       gpio_toggle_asm_loop
    bx      lr                  // Return

/* ============================================================
 * gpio_toggle_fast
 * 
 * Schnellste Toggle-Variante (inline-optimiert)
 * 
 * Parameter:
 *   r0 = GPIO Nummer (0-29)
 * 
 * Returns: nichts
 * ============================================================ */
.global gpio_toggle_fast
.type gpio_toggle_fast, %function
.thumb_func
gpio_toggle_fast:
    movs    r1, #1
    lsls    r1, r1, r0
    ldr     r2, =(SIO_BASE + GPIO_OUT_XOR)
    str     r1, [r2]
    bx      lr

/* ============================================================
 * gpio_set_asm
 * 
 * Setzt ein GPIO Pin auf HIGH (1)
 * 
 * Parameter:
 *   r0 = GPIO Nummer (0-29)
 * 
 * Returns: nichts
 * ============================================================ */
.global gpio_set_asm
.type gpio_set_asm, %function
.thumb_func
gpio_set_asm:
    movs    r1, #1
    lsls    r1, r1, r0
    ldr     r2, =SIO_BASE
    str     r1, [r2, #GPIO_OUT_SET]
    bx      lr

/* ============================================================
 * gpio_clear_asm
 * 
 * Setzt ein GPIO Pin auf LOW (0)
 * 
 * Parameter:
 *   r0 = GPIO Nummer (0-29)
 * 
 * Returns: nichts
 * ============================================================ */
.global gpio_clear_asm
.type gpio_clear_asm, %function
.thumb_func
gpio_clear_asm:
    movs    r1, #1
    lsls    r1, r1, r0
    ldr     r2, =SIO_BASE
    str     r1, [r2, #GPIO_OUT_CLR]
    bx      lr

/* ============================================================
 * gpio_read_asm
 * 
 * Liest den Zustand eines GPIO Pins
 * 
 * Parameter:
 *   r0 = GPIO Nummer (0-29)
 * 
 * Returns:
 *   r0 = 0 (LOW) oder 1 (HIGH)
 * ============================================================ */
.global gpio_read_asm
.type gpio_read_asm, %function
.thumb_func
gpio_read_asm:
    movs    r1, #1
    lsls    r1, r1, r0          // r1 = Maske
    ldr     r2, =SIO_BASE
    ldr     r3, [r2, #GPIO_IN_OFFSET]  // Lese GPIO_IN
    ands    r3, r3, r1          // Maskiere gewünschtes Bit
    movs    r0, #0              // Default return = 0
    cmp     r3, #0
    beq     gpio_read_done
    movs    r0, #1              // Bit war gesetzt
gpio_read_done:
    bx      lr

/* ============================================================
 * gpio_toggle_multiple
 * 
 * Toggled mehrere GPIO Pins gleichzeitig
 * 
 * Parameter:
 *   r0 = Bitmaske (z.B. 0x03 für GPIO 0 und 1)
 * 
 * Returns: nichts
 * ============================================================ */
.global gpio_toggle_multiple
.type gpio_toggle_multiple, %function
.thumb_func
gpio_toggle_multiple:
    ldr     r1, =SIO_BASE
    str     r0, [r1, #GPIO_OUT_XOR]
    bx      lr

/* ============================================================
 * gpio_write_mask
 * 
 * Schreibt Werte zu mehreren GPIOs gleichzeitig
 * 
 * Parameter:
 *   r0 = Maske (welche GPIOs ändern)
 *   r1 = Werte (1 = HIGH, 0 = LOW)
 * 
 * Returns: nichts
 * ============================================================ */
.global gpio_write_mask
.type gpio_write_mask, %function
.thumb_func
gpio_write_mask:
    push    {r4, r5, lr}
    ldr     r2, =SIO_BASE
    
    // Berechne welche Bits auf 1 gesetzt werden sollen
    movs    r4, r0              // r4 = mask
    ands    r4, r1              // r4 = mask & values (bits to set)
    str     r4, [r2, #GPIO_OUT_SET]
    
    // Berechne welche Bits auf 0 gesetzt werden sollen
    movs    r5, r0              // r5 = mask
    bics    r5, r1              // r5 = mask & ~values (bits to clear)
    str     r5, [r2, #GPIO_OUT_CLR]
    
    pop     {r4, r5, pc}

.end