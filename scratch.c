static int read_pulses()
{
	int i;

	memset(buffer, 32, MAXPULSE);

	enableWatchdog();

	for (i = 0; i < MAXPULSE && !abortFunc; i++)
	{
		buffer[i] = pulse();
	}

	if (!abortFunc)
	{
		disableWatchdog();
		return true;
	}

	return false;
}

void read_raw()
{
	int sec;
	memset(buffer, 0, 1024);
	if (!spinup())
		return;

	while (true)
	{
		read_mark_mfm(1024);
		if (*buffer == 0xfe)
			break;
	}
	deselect_drive();
}

void show_interleave()
{
	int i, j;

	if (!analyse__density())
		return;

show_interleave_loop:
	memset(interleave, 0, sizeof(interleave));

	for (i = 0; i < MAX_INTERLEAVE && !abortFunc;)
	{
		if (read_id(0))
		{
			if (buffer[0] == IDAM)
			{
				if (!mycrc)
				{
					interleave[i] = buffer[3];
					i++;
				}
				else
					goto show_interleave_loop;
			}
		}
	}

	deselect_drive();

	for (i = 0; i < MAX_INTERLEAVE; i++)
	{

		for (j = 0; j < i; j++)
		{
			if (interleave[j] == interleave[i])
			{
				i = MAX_INTERLEAVE;
				break;
			}
		}
		if (i < MAX_INTERLEAVE)
			printf("%02X ", interleave[i]);
	}
	printf("\n");
}

int analyse__density()
{
	int longpulse;
	int mediumpulse;
	int i;
	int retry;

	retry = 5;

	if (!spinup())
		return false;

	set_density(true);

	if (!read_pulses())
		return false;

	for (i = longpulse = 0; i < MAXPULSE; i++)
	{
		if (buffer[i] == 'L')
			longpulse++;
	}

	highdensity = (longpulse < (MAXPULSE * 0.9));
	set_density(highdensity);

	mfm = false;
	for (retry = 0; retry < 5; retry++)
	{
		if (!read_pulses())
			return false;

		for (i = mediumpulse = 0; i < MAXPULSE; i++)
		{
			if (buffer[i] == 'M')
				mediumpulse++;
		}
		// printf("mediumpulses: %d\n", mediumpulse);
		if (mediumpulse > 10)
		{
			mfm = true;
			break;
		}
		sleep_ms(5);
	}
	//    printf("Medium pulses: %d/%d, required: %d \n", mediumpulse, MAXPULSE, (int)(MAXPULSE * 0.01));
	//    mfm = (mediumpulse > MAXPULSE * 0.01);

	printf("HD:%d, MFM:%d \n", highdensity, mfm);
	return true;
}

void getPeriod()
{
	uint32_t time;
	uint32_t time1;

	select_drive();
	sleep_ms(500);
	enableWatchdog();

	while (!gpio_get(INDEX))
		;
	time = time_us_32();
	while (gpio_get(INDEX) && !abortFunc)
		;
	time = time_us_32();
	while (!gpio_get(INDEX))
		;
	while (gpio_get(INDEX) && !abortFunc)
		;

	if (!abortFunc)
	{
		disableWatchdog();
		time = (time_us_32() - time) / 1000;
	}
	else
		time = 0;

	deselect_drive();
	printf("period: %d\n", time);
}

offset_0 = pio_add_program(pio_0, &fdc_write_program);
// Initialise the first PIO (video sync)
//
divisor = (clock_get_hz(clk_sys) / 2000000.0);	 // 500nS
pio_sm_set_enabled(pio_0, sm_pio0_write, false); // Disable the PIO state machine
pio_sm_clear_fifos(pio_0, sm_pio0_write);		 // Clear the PIO FIFO buffers
fdc_write_initialise_pio(						 // Initialise the PIO (function in cvideo.pio)
	pio_0,										 // The PIO to attach this state machine to
	sm_pio0_write,								 // The state machine number
	offset_0,									 // And offset
	WRITE,										 // Start pin in the GPIO
	1,											 // Number of pins
	divisor										 // State machine clock frequency
);

pio_0_write_dma = dma_claim_unused_channel(true);
fdc_write_configure_pio_dma(pio_0, sm_pio0_write, pio_0_write_dma, buffer, 256, NULL);
pio_sm_set_enabled(pio_0, sm_pio0_write, true);

case 'a':
read_raw();
dump(buffer, 1024, 0x00);
break;
case 'h':
analyse__density();
break;
case 'i':
show_interleave();
break;
case 'm':
memset(buffer, 0x00, 1024);
memset(buffer, 0, 256);
buffer[1] = 0b01010101;
buffer[2] = 0b10101010;
dma_channel_set_read_addr(pio_0_write_dma, buffer, false);
dma_channel_set_trans_count(pio_0_write_dma, 4, true);
break;
case 'n':
spinup();
printf("spin: %d, elapsed: %d\n", spinnedup, elapsed_us);
break;
case 'p':
getPeriod();
break;
case 'u':
if (!spinup())
	break;
read_pulses();
for (int i = 0; i < MAXPULSE; i++)
{
	printf("%c", buffer[i]);
}
printf("\n");
deselect_drive();
break;



void print_dma_status()
{
	printf("\n=== DMA CHANNEL STATUS ===\n");
	bool found = false;

	for (uint ch = 0; ch < NUM_DMA_CHANNELS; ch++)
	{
		dma_channel_hw_t *hw = &dma_hw->ch[ch];

		// Prüfe ob Kanal konfiguriert/aktiv ist
		uint32_t ctrl = hw->ctrl_trig;
		bool enabled = ctrl & DMA_CH0_CTRL_TRIG_EN_BITS;
		bool busy = ctrl & DMA_CH0_CTRL_TRIG_BUSY_BITS;

		if (enabled || busy)
		{
			found = true;
			printf("\n  DMA Channel %d:\n", ch);
			printf("    Enabled: %s\n", enabled ? "YES" : "NO");
			printf("    Busy: %s\n", busy ? "YES" : "NO");
			printf("    Read addr: 0x%08x\n", hw->read_addr);
			printf("    Write addr: 0x%08x\n", hw->write_addr);
			printf("    Transfer count: %d\n", hw->transfer_count);

			// Data size
			uint32_t size = (ctrl & DMA_CH0_CTRL_TRIG_DATA_SIZE_BITS) >> DMA_CH0_CTRL_TRIG_DATA_SIZE_LSB;
			const char *size_str[] = {"BYTE", "HALFWORD", "WORD"};
			printf("    Data size: %s\n", size_str[size]);

			// IRQ Quiet
			bool irq_quiet = ctrl & DMA_CH0_CTRL_TRIG_IRQ_QUIET_BITS;
			printf("    IRQ Quiet: %s\n", irq_quiet ? "YES" : "NO");

			// Chain to
			uint32_t chain_to = (ctrl & DMA_CH0_CTRL_TRIG_CHAIN_TO_BITS) >> DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB;
			printf("    Chain to: %d\n", chain_to);
		}
	}

	if (!found)
	{
		printf("  Keine DMA-Kanäle aktiv\n");
	}

	// Zeige DMA IRQ Status
	printf("\n  DMA IRQ0 Status: 0x%08x\n", dma_hw->ints0);
	printf("  DMA IRQ1 Status: 0x%08x\n", dma_hw->ints1);
}

void disable_all_interrupts()
{
	printf("\n=== DISABLING ALL INTERRUPTS ===\n");

	// Methode 2: Jeden einzelnen IRQ im NVIC deaktivieren
	for (uint irq = 0; irq < 32; irq++)
	{
		irq_set_enabled(irq, false);
	}
	printf("  Alle 32 IRQ-Nummern einzeln deaktiviert\n");

	// Optional: Alle pending Interrupts löschen
	nvic_hw->icpr = 0xFFFFFFFF;
	printf("  Alle pending Interrupts gelöscht\n");

	printf("  FERTIG!\n");
}

void enable_timer_irq_3()
{
	printf("\n=== ENABLING TIMER_IRQ_3 ===\n");

	// TIMER_IRQ_3 ist IRQ Nummer 3
	uint irq_num = TIMER_IRQ_3;

	// Interrupt aktivieren
	irq_set_enabled(irq_num, true);
	printf("  IRQ %d (TIMER_IRQ_3) aktiviert\n", irq_num);

	// Optional: Priorität setzen (0 = höchste, 3 = niedrigste auf Pico)
	irq_set_priority(irq_num, 0);
	printf("  Priorität auf 0 gesetzt\n");

	// Optional: Pending Flag löschen falls gesetzt
	irq_clear(irq_num);
	printf("  Pending Flag gelöscht\n");

	printf("  FERTIG!\n");
}

void fdc_write_configure_pio_dma(PIO pio, uint sm, uint dma_channel, void *buffer, size_t buffer_size, irq_handler_t handler)
{
	dma_channel_config c = dma_channel_get_default_config(dma_channel);
	channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
	channel_config_set_read_increment(&c, true);
	channel_config_set_dreq(&c, pio_get_dreq(pio, sm, true));
	dma_channel_configure(dma_channel, &c,
						  &pio->txf[sm], // Destination pointer
						  buffer,		 // Source pointer
						  buffer_size,	 // Size of buffer
						  false			 // Start flag (true = start immediately)
	);
	if (handler != NULL)
	{
		dma_channel_set_irq1_enabled(dma_channel, true);
		irq_set_exclusive_handler(DMA_IRQ_1, handler);
		irq_set_enabled(DMA_IRQ_1, true);
	}
}

void generate_pulse(char p)
{
}
/*
void generate_sector_header()
{
	int i;

	bitcnt = 6;
	bufindex = 0;

	for (i = 0; i < 96; i++)
	{
		generate_pulse('S');
	}
}
*/