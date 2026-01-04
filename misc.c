#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "hardware/irq.h"

void dump(char *ptr, int len, int xor)
{
	int i;
	int k;
	char c;

	for (k = 0; k < len; k += 16)
	{
		printf("%04X:", k);
		for (i = 0; i < 16; i++)
		{
			if (k + i < len)
				printf("%02X ", (unsigned char)(ptr[k + i]) ^ xor);
			else
				printf("   ");
			if (i == 7)
				printf(" ");
		}
		printf("\t|");
		for (i = 0; i < 16; i++)
		{
			if (k + i < len)
				c = (ptr[k + i] ^ xor) & 0x7f;
			else
				c = ' ';
			if (c < 32 || c == 0x7f)
				c = '.';
			printf("%c", c);
		}
		printf("|\n");
	}
}

// Interrupt-Namen für bessere Lesbarkeit
const char *irq_names[] = {
	"TIMER_IRQ_0", "TIMER_IRQ_1", "TIMER_IRQ_2", "TIMER_IRQ_3",
	"PWM_IRQ_WRAP", "USBCTRL_IRQ", "XIP_IRQ", "PIO0_IRQ_0",
	"PIO0_IRQ_1", "PIO1_IRQ_0", "PIO1_IRQ_1", "DMA_IRQ_0",
	"DMA_IRQ_1", "IO_IRQ_BANK0", "IO_IRQ_QSPI", "SIO_IRQ_PROC0",
	"SIO_IRQ_PROC1", "CLOCKS_IRQ", "SPI0_IRQ", "SPI1_IRQ",
	"UART0_IRQ", "UART1_IRQ", "ADC_IRQ_FIFO", "I2C0_IRQ",
	"I2C1_IRQ", "RTC_IRQ"};

void print_enabled_interrupts()
{
	printf("\n=== ENABLED INTERRUPTS ===\n");
	bool found = false;

	// Durchlaufe alle möglichen IRQ-Nummern
	for (uint irq = 0; irq < 32; irq++)
	{
		// Prüfe ob Interrupt aktiviert ist
		if (nvic_hw->iser & (1u << irq))
		{
			found = true;
			const char *name = (irq < 26) ? irq_names[irq] : "UNKNOWN";
			printf("  IRQ %2d: %s\n", irq, name);

			// Zeige Priorität an
			uint32_t priority = (nvic_hw->ipr[irq / 4] >> ((irq % 4) * 8)) & 0xFF;
			printf("         Priority: %d\n", priority >> 6);
		}
	}

	if (!found)
	{
		printf("  Keine Interrupts aktiviert\n");
	}
}