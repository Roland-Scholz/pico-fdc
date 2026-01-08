/*
    Pin assigments
*/
#define WRITEPPROTECT 14
#define SIDE 15
#define MOTOR 18
#define INDEX 19
#define STEP 20
#define STEPDIR 21
#define TRACK00 22
#define READ 26
#define WRITE 27
#define WRITEGATE 28

#define SPLICE_MFM (0x4e)
#define SPLICE_FM 0xff
#define MFMSYNC 0xa1
#define GENMFMSYNC 0xf5
#define GENCRC 0xf7
#define DAM 0xfb
#define IDAM 0xfe

#define MAXTRACK 12500

#define FDC_RESTORE (0 << 4)
#define FDC_SEEK (1 << 4)
#define FDC_STEP_NOUPDATE (2 << 4)
#define FDC_STEP_UPDATE (3 << 4)
#define FDC_STEPIN_NOUPDATE (4 << 4)
#define FDC_STEPIN_UPDATE (5 << 4)
#define FDC_STEPOUT_NOUPDATE (6 << 4)
#define FDC_STEPOUT_UPDATE (7 << 4)
#define FDC_READSECTOR_SINGLE (8 << 4)
#define FDC_READSECTOR_MULTIPLE (9 << 4)
#define FDC_WRITESECTOR_SINGLE (10 << 4)
#define FDC_WRITESECTOR_MULTIPLE (11 << 4)
#define FDC_READADDRESS (12 << 4)
#define FDC_READTRACK (13 << 4)
#define FDC_WRITETRACK (15 << 4)
#define FDC_FORCEINTR (14 << 4)

typedef void (*fdc_callback)(uint8_t func);

enum encoding
{
	FM,
	MFM
};

enum speed
{
	KHZ250,
	KHZ500
};

void fdc_init();

uint8_t fdc_get_track();
void fdc_set_track(uint8_t track);

uint8_t fdc_get_sector();
void fdc_set_sector(uint8_t sector);

uint8_t fdc_get_data();
void fdc_set_data(uint8_t data);

uint8_t fdc_get_side();
void fdc_set_side(uint8_t side);

uint8_t fdc_get_command();
void fdc_set_command(uint8_t command);

uint8_t fdc_get_speed();
void fdc_set_speed(uint8_t density);

uint8_t fdc_get_encoding();
void fdc_set_encoding(uint8_t mfm);

uint8_t fdc_get_status();

void fdc_set_read_callback(fdc_callback cb);
void fdc_set_write_callback(fdc_callback cb);

void fdc_test();
