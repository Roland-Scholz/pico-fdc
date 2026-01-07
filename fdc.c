#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "hardware/structs/systick.h"
#include "hardware/sync.h"
#include "hardware/vreg.h"
#include "crc.h"
#include "fdc.h"
#include "misc.h"

#define CLOCK_PULSE 0
#define DATA_PULSE 1

#define PULSETICKS 172			   // 344*2ns @ 250Mhz
#define SHORTPULSETICKS (500 - 5)  // 2uS
#define MEDIUMPULSETICKS (750 - 8) // 3uS
#define LONGPULSETICKS (1000 - 10) // 4uS
#define SYSTICKSIZE 0xffffff

#define BUFFERSIZE 16
#define SHORT_TICKS 625 // ticks short pulse HD
#define MEDIUM_TICKS 875
#define GAP_TICKS (22 * 8 * 4 * 125) // GAP 3 after IDAM in uS (HD)
#define STEPIN 0
#define STEPOUT 1

enum encoding
{
	FM,
	MFM
};

typedef union
{
	uint8_t fdc_status;
	struct
	{
		uint8_t busy : 1;
		uint8_t index_pulse : 1;
		uint8_t trk00 : 1;
		uint8_t crc_error : 1;
		uint8_t seek_error : 1;
		uint8_t spinned_up : 1;
		uint8_t write_protect : 1;
		uint8_t motor_on : 1;
	} fdc_status1;
	struct
	{
		uint8_t busy : 1;
		uint8_t data_request : 1;
		uint8_t lost_data : 1;
		uint8_t crc_error : 1;
		uint8_t record_not_found : 1;
		uint8_t record_type : 1;
		uint8_t write_protect : 1;
		uint8_t motor_on : 1;
	} fdc_status2;
} status_t;

/* fdc registers and flags*/
static uint8_t sector_reg;
static uint8_t data_reg;
static uint8_t track_reg;
static status_t status_reg;
static uint8_t command_reg;
static uint8_t side_reg;
static uint8_t current_track_reg;
static uint8_t current_direction;
static uint8_t fdc_highdensity;
static uint8_t fdc_mark;
static uint16_t fdc_seclen;
static uint8_t data_available;
static uint8_t fdc_spinned_up;

static enum encoding fdc_encoding;
static crc fdc_crc;
static fdc_callback fdc_read_cb;
static fdc_callback fdc_write_cb;

static uint8_t buffer[BUFFERSIZE];

/* time constants */
static int shortpulse;
static int mediumpulse;
static int gap3_ticks;
static int shortpulse_ticks;
static int mediumpulse_ticks;
static int longpulse_ticks;

static volatile uint8_t abortFunc;
static alarm_id_t watchdog;
static uint32_t bufindex;
static uint8_t byte;
static uint8_t bitcnt;
static uint8_t bitmask;
static uint16_t bytecnt;
static uint32_t divisor;
static uint32_t elapsed_us;
static uint32_t write_data_state;
static uint8_t fdc_sync;
static uint8_t fdc_crc_1st_byte;
static uint8_t previous_pulse;

static volatile uint32_t time_ticks;
static volatile uint32_t time;
static uint32_t bytes_read;

static PIO pio_0 = pio0;
static uint offset_0; // PIO 0 SM 0 Program offsets
static int pio_0_write_dma;

/*
	local functions not accessible from other modules
*/
static void systick_init(void)
{
	systick_hw->csr = 0x5;		  // Enable + CPU-Clock als Quelle
	systick_hw->rvr = 0x00FFFFFF; // Maximaler Reload-Wert (24-Bit)
}

static void motor_on()
{
	gpio_put(MOTOR, 0);
	status_reg.fdc_status1.motor_on = true;
}

static void motor_off()
{
	gpio_put(MOTOR, 1);
	status_reg.fdc_status1.motor_on = false;
	fdc_spinned_up = false;
}

static int64_t alarm_callback(alarm_id_t id, void *user_data)
{
	// printf("Watchdog fired!\n");
	abortFunc = true;
	motor_off();

	return 0;
}

static void disableWatchdog()
{
	cancel_alarm(watchdog);
	watchdog = 0;
}

static void enableWatchdog()
{
	abortFunc = false;
	if (watchdog)
		disableWatchdog();
	watchdog = add_alarm_in_ms(2000, alarm_callback, NULL, false);
	return;
}

static void set_density(int dens)
{
	fdc_highdensity = dens;

	shortpulse = SHORT_TICKS;
	mediumpulse = MEDIUM_TICKS;

	gap3_ticks = GAP_TICKS;
	shortpulse_ticks = SHORTPULSETICKS;
	mediumpulse_ticks = MEDIUMPULSETICKS;
	longpulse_ticks = LONGPULSETICKS;

	if (!fdc_highdensity)
	{

		shortpulse <<= 1;
		mediumpulse <<= 1;

		gap3_ticks <<= 1;
		shortpulse_ticks <<= 1;
		mediumpulse_ticks <<= 1;
		longpulse_ticks <<= 1;
	}
}
int spinup()
{
	motor_on();

	enableWatchdog();

	if (fdc_spinned_up)
		return true;

	elapsed_us = 0;

	while (!gpio_get(INDEX)) // wait for Index high
		;
	time = time_us_32();

	while (gpio_get(INDEX) && !abortFunc) // wait if Index goes high
		;

	if (abortFunc)
		return false;

spinup_loop:
	time = time_us_32();
	// Disk is spinning and Index high
	while (!gpio_get(INDEX)) // wait for Index high
		;
	while (true)
	{
		elapsed_us = time_us_32() - time;

		if (!gpio_get(INDEX) && !abortFunc) // index high again
		{
			if (elapsed_us < 210000)
			{
				// disableWatchdog();
				fdc_spinned_up = true;
				return true;
			}
			goto spinup_loop;
		}

		if (abortFunc)
			return false;
	}
}

/*****************************************
	fdc step function
*****************************************/
static int step_track(int direction)
{
	uint32_t time;

	current_direction = direction;

	// printf("step track %d\n", direction);
	if (!spinup())
		return false;

	sleep_ms(4);
	gpio_put(STEPDIR, direction);
	sleep_ms(1);
	gpio_put(STEP, 0);
	time = time_us_32();
	while ((time_us_32() - time) < 20)
		;
	gpio_put(STEP, 1);
	// printf("step track %d - OK\n", direction);

	if (direction == STEPOUT)
	{
		current_track_reg--;
	}
	else
	{
		current_track_reg++;
	}
	return true;
}

static int seek_track()
{
	int dir = STEPOUT;

	// printf("track_reg:%d\n", track_reg);
	// printf("current_track_reg:%d\n", current_track_reg);

	if (track_reg > current_track_reg)
		dir = STEPIN;

	while (true)
	{
		if (track_reg == current_track_reg)
			break;
		if (!step_track(dir))
			return false;
	}

	return true;
	// motor_off();
}

static int seek_track_zero()
{
	int i;

	// printf("seek track zero \n");

	for (i = 0; gpio_get(TRACK00) && i < 200; i++)
	{
		if (!step_track(STEPOUT))
			return false;
		;
	}

	current_track_reg = track_reg = 0;
	// motor_off();

	if (i >= 200)
	{
		// printf("seek track zero - NOK!!! \n");
		return false;
	}

	return true;
}

/*****************************************
	fdc read / write sector functions
*****************************************/
static inline uint8_t __not_in_flash_func(pulse)()
{
	time = time_ticks;

	while (!gpio_get(READ))
		; // wait for READ going high
	while (gpio_get(READ) && !abortFunc)
		; // wait for READ going high again

	time_ticks = systick_hw->cvr;
	time = (time - time_ticks) & SYSTICKSIZE;

	if (time < shortpulse)
		return 'S';
	else if (time < mediumpulse)
		return 'M';
	else
		return 'L';
}

static int __not_in_flash_func(read_pulses)()
{
	int i;

	memset(buffer, '.', BUFFERSIZE);

	enableWatchdog();

	for (i = 0; i < BUFFERSIZE && !abortFunc; i++)
	{
		buffer[i] = pulse();
	}

	if (!abortFunc)
	{
		disableWatchdog();
		for (i = 0; i < BUFFERSIZE; i++)
		{
			printf("%c", buffer[i]);
		}
		return true;
	}

	return false;
}

static int __not_in_flash_func(readS)()
{
	if (pulse() == 'S')
		return true;
	return false;
}

static int __not_in_flash_func(readLMLM)()
{

	// read L
	if (pulse() != 'L')
		return false;
	// read M
	if (pulse() != 'M')
		return false;
	// read L
	if (pulse() != 'L')
		return false;
	// read M
	if (pulse() != 'M')
		return false;

	return true;
}

// reads 3 sync bytes
static int __not_in_flash_func(readMFMSyncs)()
{
	if (!readLMLM())
		return false;
	// read S
	if (!readS())
		return false;
	// 2nd sync mark
	if (!readLMLM())
		return false;
	// read S
	if (!readS())
		return false;
	// 3rd sync mark
	if (!readLMLM())
		return false;

	return true;
}

static inline void __not_in_flash_func(call_read_cb)()
{
	if (status_reg.fdc_status2.data_request)
		status_reg.fdc_status2.lost_data = true;
	data_reg = byte;
	status_reg.fdc_status2.data_request = true;

	fdc_read_cb(1);
}

static inline void __not_in_flash_func(shiftandstore)(uint8_t bit)
{
	byte = (byte << 1) | bit;
	bitcnt++;
	if (bitcnt > 7)
	{
		if (fdc_mark == IDAM || bufindex == 0)
		{
			buffer[bufindex] = byte;
		}
		else
		{
			if (bufindex <= fdc_seclen)
			{
				call_read_cb();
			}
		}

		bitcnt = 0;
		bufindex++;
		updateCRC(&fdc_crc, byte);
	}

	return;
}

static int __not_in_flash_func(read_mark_fm)(int bytes)
{
	int lp;
	uint8_t pulse1;
	uint8_t pulse2;

	bufindex = 0;
	bitcnt = 0;

	// printf("read_mark_fm: bytes: %d\n", bytes);

	fdc_crc = INITIAL_REMAINDER;

	pulse1 = 'S';
	pulse2 = 'L';
	if (fdc_mark == DAM)
	{
		pulse1 = 'L';
		pulse2 = 'S';
	}

	enableWatchdog();

read_mark_fm_start:
	// read 40 L pulses (actually 6x 00 byte) and alhigh for further 'L's
	for (lp = 0; lp < 40 && !abortFunc;)
	{
		if (pulse() == 'L')
			lp++;
		else
			lp = 0;
	}

// SSSLLLSSSSSL
// LLLLLLLL LLLLLLLL LLLLSSLLSS LLLLLLLL LSSLLLLSSLLSSSSSSLLLSSSSSSSSSSSSSSSSSS
// 0        0        00001 001  0

// SSSLLLSSSSSL  FE     IDAM    ID   Address Mark
// SSSLLLSLSSSS  FB     DAM     Data Address Mark
read_mark_fm_loop:
	if (abortFunc)
		return false;
	if (pulse() == 'L')
		goto read_mark_fm_loop;
	if (pulse() != 'S')
		goto read_mark_fm_start;
	if (pulse() != 'S')
		goto read_mark_fm_start;
	if (pulse() != 'L')
		goto read_mark_fm_start;
	if (pulse() != 'L')
		goto read_mark_fm_start;
	if (pulse() != 'L')
		goto read_mark_fm_start;
	if (pulse() != 'S')
		goto read_mark_fm_start;

	if (pulse() != pulse1)
		goto read_mark_fm_start;
	if (pulse() != 'S')
		goto read_mark_fm_start;
	if (pulse() != 'S')
		goto read_mark_fm_start;
	if (pulse() != 'S')
		goto read_mark_fm_start;
	if (pulse() != pulse2)
		goto read_mark_fm_start;

	updateCRC(&fdc_crc, fdc_mark);
	buffer[bufindex] = fdc_mark;
	bufindex++;

	while (bufindex < bytes && !abortFunc)
	{
		if (pulse() == 'L')
			shiftandstore(0);
		else
		{
			pulse();
			shiftandstore(1);
		}
	}

	return !abortFunc;
}

static int __not_in_flash_func(read_mark_mfm)(int numbytes)
{
	uint32_t shorts;
	uint8_t p;

	bufindex = 0;
	bitcnt = 0;

	enableWatchdog();

read_mark_start:

	for (shorts = 0; shorts < 80 && !abortFunc;)
	{
		if (readS())
			shorts++;
		else
			shorts = 0;
	}

read_mark_m:

	p = pulse();
	if (abortFunc)
		return false;

	if (p == 'S')
	{
		goto read_mark_m;
	}
	if (p == 'L')
		goto read_mark_start;

	// arrive here if pulse = M
	// read 3 sync marks
	if (!readMFMSyncs())
		goto read_mark_start;

	fdc_crc = 0xCDB4;

read_mark_state_data:
	p = pulse();
	if (abortFunc)
		return false;

	if (p == 'S')
	{
		shiftandstore(1);
		if (bufindex >= numbytes)
			goto read_mark_state_ex;
		goto read_mark_state_data;
	}

	// long pulse, add bits "01"
	if (p == 'L')
	{
		shiftandstore(0);
		if (bufindex >= numbytes)
			goto read_mark_state_ex;
		shiftandstore(1);
		if (bufindex >= numbytes)
			goto read_mark_state_ex;
		goto read_mark_state_data;
	}

	// medium pulse, shift phase to "clock" and add bits "00"
	// fall through "clock" state
	shiftandstore(0);
	if (bufindex >= numbytes)
		goto read_mark_state_ex;
	shiftandstore(0);
	if (bufindex >= numbytes)
		goto read_mark_state_ex;

read_mark_state_clock:
	p = pulse();
	if (abortFunc)
		return false;

	if (p == 'S')
	{
		shiftandstore(0);
		if (bufindex >= numbytes)
			goto read_mark_state_ex;
		goto read_mark_state_clock;
	}

	if (p == 'M')
	{
		shiftandstore(1);
		if (bufindex >= numbytes)
			goto read_mark_state_ex;
		goto read_mark_state_data;
	}

	// printf("oops, should not occur\n");
	//  read_mark_state_false:
	goto read_mark_state_clock;

read_mark_state_ex:
	// if (!abortFunc)
	// disableWatchdog();
	return true;
}

static void __not_in_flash_func(read_id)()
{
	int ok;
	int retry = 72;
	int i;

read_id_retry:

	status_reg.fdc_status2.record_not_found = false;
	status_reg.fdc_status2.crc_error = false;
	status_reg.fdc_status2.data_request = false;
	status_reg.fdc_status2.lost_data = false;

	fdc_mark = IDAM;
	switch (fdc_encoding)
	{
	case FM:
		ok = read_mark_fm(7);
		break;
	case MFM:
		ok = read_mark_mfm(7);
		break;
	}

	if (!ok)
	{
		status_reg.fdc_status2.record_not_found = true;
		return;
	}

	// printf("read_id: mark:%02X, crc: %04X\n", buffer[0], fdc_crc);
	if (fdc_crc)
		status_reg.fdc_status2.crc_error = true;

	if (buffer[0] == IDAM)
	{
		if (command_reg == FDC_READADDRESS)
		{

			fdc_read_cb(0);

			sector_reg = buffer[1];
			for (i = 1; i < 7; i++)
			{
				byte = buffer[i];
				call_read_cb();
			}
			return;
		}
		if (buffer[1] == track_reg && buffer[3] == sector_reg)
			return;
	}

	retry--;
	if (retry)
		goto read_id_retry;

	status_reg.fdc_status2.record_not_found = true;

	return;
}

static void __not_in_flash_func(read_sector)()
{
	int ok;

	if (!spinup())
	{
		status_reg.fdc_status2.record_not_found = true;
		return;
	}

	// read_sector_retry:

	fdc_read_cb(0);

	read_id();

	if (status_reg.fdc_status2.record_not_found)
		return;

	fdc_seclen = (128 << buffer[4]);

	// printf("read sector len: %d\n", fdc_seclen);

	fdc_mark = DAM;
	switch (fdc_encoding)
	{
	case FM:
		ok = read_mark_fm(fdc_seclen + 3);
		break;
	case MFM:
		ok = read_mark_mfm(fdc_seclen + 3);
		break;
	}

	if (fdc_crc)
		status_reg.fdc_status2.crc_error = true;

	/*
	ok = fdc_seclen;
	if (buffer[0] == DAM)
	{
		status_reg.fdc_status2.crc_error = fdc_crc;
		goto read_sector_ex;
	}

	secretry--;
	if (secretry)
	{
		printf("crc error or data mark not found, mark: %02X, crc: %04X\n", buffer[0], fdc_crc);
		goto read_sector_retry;
	}
	printf("sector data wrong\n");
	*/

read_sector_ex:
	// printf("sector size: %d\n", size);
	return;
}

static inline void __not_in_flash_func(generate_pulse)(uint32_t ticks)
{
	do
	{
		time_ticks = systick_hw->cvr;
	} while (((time - time_ticks) & SYSTICKSIZE) < ticks);

	time = time_ticks;

	gpio_put(WRITE, 0);
	while (((time - systick_hw->cvr) & SYSTICKSIZE) < PULSETICKS)
		;
	gpio_put(WRITE, 1);
}

static inline void __not_in_flash_func(encode_byte_fm)(uint8_t b)
{
	int mask;

	for (mask = 128; mask; mask >>= 1)
	{
		if (b & mask)
		{
			generate_pulse(shortpulse_ticks);
			generate_pulse(shortpulse_ticks);
		}
		else
			generate_pulse(longpulse_ticks);
	}
}

static inline void __not_in_flash_func(encode_id_fm)(int id)
{
	//
	// ... 0x00 				0xfe/c7	IDAM			0xfb/0xc7 DAM
	//     cdcdcdcd cdcdcdcd	cdcdcdcd cdcdcdcd  c	cdcdcdcd cdcdcdcd	c
	//     10101010 10101010	11110101 01111110  1	11110101 01101111	1
	//		 L L L  L L L L		LSSS L L  LSSSSS   L	LSSS L L  LS LSSS   S
	// values for IDAM
	int tick1 = shortpulse_ticks;
	int tick2 = longpulse_ticks;

	if (id == DAM)
	{
		tick1 = longpulse_ticks;
		tick2 = shortpulse_ticks;
	}

	generate_pulse(shortpulse_ticks);
	generate_pulse(shortpulse_ticks);
	generate_pulse(shortpulse_ticks);
	generate_pulse(longpulse_ticks);
	generate_pulse(longpulse_ticks);
	generate_pulse(longpulse_ticks);
	generate_pulse(shortpulse_ticks);
	generate_pulse(tick1);
	generate_pulse(shortpulse_ticks);
	generate_pulse(shortpulse_ticks);
	generate_pulse(shortpulse_ticks);
	generate_pulse(tick2);
}

static void __not_in_flash_func(wait_ticks)(int ticks)
{
	while (true)
	{
		time_ticks = systick_hw->cvr;
		if (((time - time_ticks) & SYSTICKSIZE) >= ticks)
			break;
	}
	time = time_ticks;
}

static void __not_in_flash_func(write_sector_fm)()
{
	int i;
	uint8_t b;

	for (i = 0; i < 6; i++)
		encode_byte_fm(0);

	encode_id_fm(DAM);
	updateCRC(&fdc_crc, DAM);

	for (i = 0; i < fdc_seclen; i++)
	{
		b = data_reg;
		if (i < fdc_seclen - 1)
			fdc_write_cb(1);
		encode_byte_fm(b);
		updateCRC(&fdc_crc, b);
	}

	encode_byte_fm(fdc_crc >> 8);
	encode_byte_fm(fdc_crc);
	encode_byte_fm(0xff);

	// printf("crc: %04X crc_hi: %02X crc_lo: %02X\n", fdc_crc, fdc_crc >> 8, fdc_crc & 0xff);
}

static void __not_in_flash_func(write_callback_dummy)(uint8_t i)
{
	static uint8_t b;

	if (i == 0)
		b = 0;
	else
	{
		fdc_set_data(b);
		b++;
	}
}

static void __not_in_flash_func(read_callback_dummy)(uint8_t i)
{
	fdc_get_data();
}

static inline void __not_in_flash_func(get_write_data_fm)()
{
	switch (write_data_state)
	{
	case 20:
		byte = fdc_get_data();
		fdc_write_cb(1);

		if (byte == GENCRC)
		{
			encode_byte_fm(fdc_crc >> 8);
			write_data_state++;
		}
		else
		{
			if (byte == IDAM || byte == DAM)
			{
				fdc_crc = INITIAL_REMAINDER;
				encode_id_fm(byte);
			}
			else
				encode_byte_fm(byte);

			updateCRC(&fdc_crc, byte);
			// printf("%02X ", byte);
		}
		break;
	case 21:
		encode_byte_fm(fdc_crc);
		// printf("%02X \n", fdc_crc & 0xff);
		write_data_state = 20;
		break;
	default:
		break;
	}
}

static inline void __not_in_flash_func(get_write_data_mfm)()
{
	switch (write_data_state)
	{
	case 0 ... 11:
		byte = 0x00;
		write_data_state++;
		break;
	case 12 ... 14:
		byte = MFMSYNC;
		fdc_sync = true;
		write_data_state++;
		break;
	case 15:
		fdc_sync = false;
		byte = DAM;
		write_data_state++;
		bytecnt = 0;
		updateCRC(&fdc_crc, byte);
		break;
	case 16:
		byte = fdc_get_data();
		bytecnt++;
		if (bytecnt < fdc_seclen)
			fdc_write_cb(1);
		if (bytecnt <= fdc_seclen)
			updateCRC(&fdc_crc, byte);
		else
		{
			byte = fdc_crc >> 8;
			write_data_state++;
		}
		break;
	case 17:
		byte = fdc_crc;
		write_data_state++;
		break;
	case 18:
		byte = 0xff;
		write_data_state++;
		break;
	case 20:
		fdc_sync = true;
		byte = fdc_get_data();
		fdc_write_cb(1);
		if (byte == GENMFMSYNC)
		{
			byte = MFMSYNC;
		}
		else if (byte == GENCRC)
		{
			byte = fdc_crc >> 8;
			fdc_sync = false;
			write_data_state++;
		}
		else
			updateCRC(&fdc_crc, byte);
		break;
	case 21:
		byte = fdc_crc;
		write_data_state = 20;
		break;
	default:
		break;
	}
}

static inline uint8_t __not_in_flash_func(get_next_bit)()
{
	uint8_t bit;

	if (!bitmask)
	{
		bitmask = 128;
		get_write_data_mfm();
		bytes_read++;
	}

	bit = byte & bitmask;
	bitmask >>= 1;
	return bit;
}

static void __not_in_flash_func(encode_mfm)()
{
	// printf("bytecnt: %d\n", bytecnt);
	uint32_t ticks;
	uint8_t bit;

	bit = get_next_bit();
	// clock state
	if (previous_pulse == CLOCK_PULSE)
	{
		if (bit)
		{
			ticks = mediumpulse_ticks;
			previous_pulse = DATA_PULSE;
		}
		else
		{
			if (fdc_sync && byte == MFMSYNC && bitmask == 2)
			{
				bitmask >>= 1;
				ticks = longpulse_ticks;
				fdc_crc = 0xCDB4;
			}
			else
				ticks = shortpulse_ticks;
		}
	}
	else
	{
		if (!bit)
		{
			bit = get_next_bit();
			if (bit)
			{
				ticks = longpulse_ticks;
			}
			else
			{
				ticks = mediumpulse_ticks;
				previous_pulse = CLOCK_PULSE;
			}
		}
		else
		{
			ticks = shortpulse_ticks;
		}
	}
	generate_pulse(ticks);
}

static void __not_in_flash_func(write_sector_mfm)()
{
	int i;

	previous_pulse = DATA_PULSE;
	write_data_state = 0;
	bitmask = 0;
	time = systick_hw->cvr;

	while (write_data_state < 19)
	{
		encode_mfm();
	}
}

static void __not_in_flash_func(write_sector)()
{
	if (!gpio_get(WRITEPPROTECT))
	{
		status_reg.fdc_status2.write_protect = true;
		return;
	}

	if (!spinup())
		return;

	fdc_write_cb(0); // init callback
	fdc_write_cb(1); // get first sector data byte

	read_id();

	if (!status_reg.fdc_status2.record_not_found)
	{

		fdc_seclen = 128 << buffer[4];

		time = systick_hw->cvr;
		fdc_crc = INITIAL_REMAINDER;
		wait_ticks(gap3_ticks);

		gpio_put(WRITEGATE, 0);
		wait_ticks(shortpulse_ticks);

		if (fdc_encoding == MFM)
			write_sector_mfm();
		else
			write_sector_fm();

		wait_ticks(shortpulse_ticks);
		gpio_put(WRITEGATE, 1);
	}
}

void read_address()
{
	if (!spinup())
	{
		status_reg.fdc_status2.record_not_found = true;
		return;
	}
	read_id();
}

void __not_in_flash_func(write_track)()
{
	int bytes_per_track;

	if (!gpio_get(WRITEPPROTECT))
	{
		status_reg.fdc_status2.write_protect = true;
		return;
	}

	if (!spinup())
		return;

	bytes_per_track = 12500; // high-density mfm
	if (!fdc_highdensity)
	{
		bytes_per_track >>= 1;
	}
	if (fdc_encoding == FM)
	{
		bytes_per_track >>= 1;
	}

	// printf("formatting %d bytes, enc: %d, density: %d\n", bytes_per_track, fdc_encoding, fdc_highdensity);

	fdc_write_cb(0); // init callback
	fdc_write_cb(1); // get first sector data byte

	bytes_read = 0;
	previous_pulse = DATA_PULSE;
	write_data_state = 20;
	bitmask = 0;

	while (gpio_get(INDEX))
		;
	while (!gpio_get(INDEX))
		;

	gpio_put(WRITEGATE, 0);

	while (bytes_read < bytes_per_track)
	{
		if (fdc_encoding == MFM)
			encode_mfm();
		else
		{
			get_write_data_fm();
			bytes_read++;
		}
	}

	gpio_put(WRITEGATE, 1);
	sleep_ms(1);
}
/*****************************************
	fdc functions
*****************************************/
void fdc_init()
{
	vreg_set_voltage(VREG_VOLTAGE_1_20);
	sleep_ms(100);

	set_sys_clock_khz(250000, true);

	systick_init();

	/* configure output pins */
	// activate WRITEGATE later
	gpio_init(WRITEGATE);
	gpio_set_dir(WRITEGATE, GPIO_IN);
	gpio_put(WRITEGATE, 1);

	gpio_init(WRITE);
	gpio_set_dir(WRITE, GPIO_OUT);
	gpio_put(WRITE, 1);

	gpio_init(STEPDIR);
	gpio_set_dir(STEPDIR, GPIO_OUT);
	gpio_put(STEPDIR, 1);

	gpio_init(MOTOR);
	gpio_set_dir(MOTOR, GPIO_OUT);
	motor_off();

	gpio_init(STEP);
	gpio_set_dir(STEP, GPIO_OUT);
	gpio_put(STEP, 1);

	gpio_init(SIDE);
	gpio_set_dir(SIDE, GPIO_OUT);
	gpio_put(SIDE, 1);

	/* configure input pins */
	gpio_init(INDEX);
	gpio_set_dir(INDEX, GPIO_IN);
	gpio_pull_up(INDEX);

	gpio_init(TRACK00);
	gpio_set_dir(TRACK00, GPIO_IN);
	gpio_pull_up(TRACK00);

	gpio_init(READ);
	gpio_set_dir(READ, GPIO_IN);
	gpio_pull_up(READ);

	gpio_init(WRITEPPROTECT);
	gpio_set_dir(WRITEPPROTECT, GPIO_IN);
	gpio_pull_up(WRITEPPROTECT);

	crcInit();

	fdc_encoding = FM;
	set_density(false);

	sector_reg = 0;
	track_reg = 0;
	status_reg.fdc_status = 0;
	fdc_spinned_up = false;

	fdc_read_cb = read_callback_dummy;
	fdc_write_cb = write_callback_dummy;

	// dummy call
	fdc_seclen = 128;
	write_sector_fm();
	// write_sector_mfm();
	//  fdc_set_command(FDC_READADDRESS);

	gpio_set_dir(WRITEGATE, GPIO_OUT);
}

uint8_t fdc_get_track()
{
	return track_reg;
};

void fdc_set_track(uint8_t track)
{
	track_reg = track;
};

uint8_t fdc_get_sector()
{
	return sector_reg;
};

void fdc_set_sector(uint8_t sector)
{
	sector_reg = sector;
};

uint8_t __not_in_flash_func(fdc_get_data)()
{
	status_reg.fdc_status2.data_request = false;
	return data_reg;
};

void __not_in_flash_func(fdc_set_data)(uint8_t data)
{
	data_reg = data;
	data_available = true;
};

uint8_t fdc_get_side()
{
	return side_reg;
};

void fdc_set_side(uint8_t side)
{
	side_reg = side;
};

uint8_t fdc_get_command()
{
	return command_reg;
};

void fdc_set_command(uint8_t command)
{
	status_reg.fdc_status1.busy = true;

	command_reg = command & 0xf0;

	irq_set_enabled(USBCTRL_IRQ, false);

	switch (command_reg)
	{
	case FDC_RESTORE:
		seek_track_zero();
		break;
	case FDC_SEEK:
		seek_track();
		break;
	case FDC_STEP_NOUPDATE:
	case FDC_STEP_UPDATE:
		step_track(current_direction);
		break;
	case FDC_STEPIN_NOUPDATE:
	case FDC_STEPIN_UPDATE:
		step_track(STEPIN);
		break;
	case FDC_STEPOUT_NOUPDATE:
	case FDC_STEPOUT_UPDATE:
		step_track(STEPOUT);
		break;
	case FDC_READSECTOR_SINGLE:
		read_sector();
		break;
	case FDC_WRITESECTOR_SINGLE:
		write_sector();
		break;
	case FDC_READADDRESS:
		read_address();
	case FDC_FORCEINTR:
		break;
	case FDC_WRITETRACK:
		write_track();
		break;
	default:
	}

	irq_set_enabled(USBCTRL_IRQ, true);

	status_reg.fdc_status1.busy = false;
};

uint8_t fdc_get_density()
{
	return fdc_highdensity;
};

void fdc_set_density(uint8_t speed)
{
	set_density(speed);
};

uint8_t fdc_get_encoding()
{
	return fdc_encoding;
}

void fdc_set_encoding(uint8_t mfm)
{
	fdc_encoding = mfm;
};

uint8_t __not_in_flash_func(fdc_get_status)()
{
	uint8_t cmd;

	// printf("status: %02X\n", status_reg.fdc_status);

	status_reg.fdc_status1.write_protect = !gpio_get(WRITEPPROTECT);

	if (command_reg <= 0x7f || command_reg == FDC_FORCEINTR)
	{
		status_reg.fdc_status1.spinned_up = fdc_spinned_up;
		status_reg.fdc_status1.trk00 = !gpio_get(TRACK00);
		status_reg.fdc_status1.index_pulse = !gpio_get(INDEX);
	}
	else if (command_reg == FDC_READSECTOR_SINGLE || command_reg == FDC_WRITESECTOR_SINGLE)
	{
		status_reg.fdc_status2.record_type = 0;
	}

	// printf("status: %02X\n", status_reg.fdc_status);

	return status_reg.fdc_status;
};

void fdc_set_read_callback(fdc_callback cb)
{
	fdc_read_cb = cb;
};

void fdc_set_write_callback(fdc_callback cb)
{
	fdc_write_cb = cb;
}

void __not_in_flash_func(fdc_test)()
{
	uint8_t buf[50000];
	int bytes_per_track;

	printf("shortpulse: %d\n", shortpulse);
	printf("longpulse:  %d\n", mediumpulse);
	printf("shortpulse_ticks:  %d\n", shortpulse_ticks);
	printf("longpulse_ticks:  %d\n", longpulse_ticks);

	if (!spinup())
		return;

	irq_set_enabled(USBCTRL_IRQ, false);
	/*
	sleep_ms(500);

	gpio_put(WRITEGATE, 0);
	sleep_ms(800);
	for (int i = 0; i < 10000; i++)
	{
		generate_pulse(mediumpulse_ticks);
	}
	gpio_put(WRITEGATE, 1);
	*/

	for (int i = 0; i < sizeof(buf); i++)
	{
		buf[i] = pulse();
	}

	irq_set_enabled(USBCTRL_IRQ, true);

	for (int i = 0; i < sizeof(buf); i++)
	{
		printf("%c", buf[i]);
	}
}