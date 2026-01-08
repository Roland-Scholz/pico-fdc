#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"

#include "fdc.h"
#include "misc.h"

// #define TESTPULSES
#define UART_TX_PIN 16
#define UART_RX_PIN 17
#define UART_ID uart0
#define BAUD_RATE 115200

#define TRACKINDEX 3

typedef struct
{
    uint8_t num;
    uint8_t value;
} fitem_t;

typedef struct
{
    uint8_t num;
    fitem_t item[16];
} fblock_t;

typedef struct
{
    char *name;
    uint8_t speed;
    uint8_t encoding;
    uint8_t sides;
    uint8_t tracks;
    uint8_t sectors;
    uint16_t seclen;
    uint8_t splice;
    fblock_t gap1;
    fblock_t sector;
    fblock_t gap3;
    uint8_t *skew;
} format_t;

static fblock_t fmgap1 = {1, {{40, SPLICE_FM}}};
static fblock_t fmsec = {11, {{3, 0x00}, {3, 0x00}, {1, IDAM}, {1, 0x00}, {1, 0x00}, {1, 0x00}, {1, 0x00}, {1, GENCRC}, {11, 0xff}, {6, 0x00}, {1, DAM}}};
static fblock_t fmgap3 = {2, {{1, GENCRC}, {10, 0xff}}};

// 32 bytes
//  18 *
// 		12 + 3 + 1 + 4 + 2 + 22 + 12 + 3 + 1 = 60 bytes
// 		256 bytes user data
// 		26 bytes
// 32 + (60+256+26) * 18 = 6188 bytes = 49.504 bits
static fblock_t mfmgap1 = {1, {{60, SPLICE_MFM}}};
static fblock_t mfmsec = {12, {{12, 0x00}, {3, GENMFMSYNC}, {1, IDAM}, {1, 0x00}, {1, 0x00}, {1, 0x00}, {1, 0x00}, {1, GENCRC}, {22, SPLICE_MFM}, {12, 0x00}, {3, GENMFMSYNC}, {1, DAM}}};
static fblock_t mfmgap3 = {2, {{1, GENCRC}, {24, SPLICE_MFM}}};

static uint8_t skewdd[] = {1, 7, 13, 6, 12, 18, 5, 11, 17, 4, 10, 16, 3, 9, 15, 2, 8, 14};
static uint8_t skewsd[] = {18, 16, 14, 12, 10, 8, 6, 4, 2, 17, 15, 13, 11, 9, 7, 5, 3, 1};
static uint8_t skewneutral[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36};

static uint32_t trkidx;
static uint32_t bufidx;
static uint32_t tread;
static uint8_t track_data[MAXTRACK];
static format_t fmt_fm_1_40_18_128;
static format_t fmt_mfm_1_80_18_256;
static format_t fmt_mfm_2_80_18_256;
static format_t fmt_mfm_2_80_18_512;

#define MAXFORMATS 4
static format_t formats[MAXFORMATS];

static void __not_in_flash_func(read_callback)(uint8_t func)
{
    switch (func)
    {
    case 0:
        bufidx = 0;
        break;
    case 1:
        track_data[bufidx] = fdc_get_data();
        bufidx++;
        break;
    default:
    }
}

static void __not_in_flash_func(write_callback)(uint8_t func)
{
    switch (func)
    {
    case 0:
        tread = 0;
        break;
    case 1:
        fdc_set_data(track_data[tread]);
        tread++;
        if (tread >= MAXTRACK)
            tread = 0;
        break;
    default:
    }
}

/*
SD FM 50.000 bitcells = 3125 bytes
    40 SPLICE_MFM (0xff)

*/

/*
DD MFM: 50.000 bitcells = 6250 bytes
     32 SPLICE_MFM Gap1

     86 sync+SPLICE_MFM
    256 data
    --------
    342 * 18 secs = 6156 bytes, 94 bytes spare

*/

static void expand_item(fitem_t *item)
{
    int i;
    for (i = 0; i < item->num; i++)
    {
        track_data[trkidx] = item->value;
        trkidx++;
    }
}

static void expand_block(fblock_t *block)
{
    int i;
    for (i = 0; i < block->num; i++)
    {
        expand_item(&block->item[i]);
    }
}

static void prepare_track(format_t *format, uint8_t side, uint8_t track)
{
    int i;
    int sec;

    // fill track datat wih splice bytes
    memset(track_data, format->splice, MAXTRACK);

    // generate GAP1
    trkidx = 0;
    expand_block(&format->gap1);

    // generate sectors
    // IDAM + DAM
    // user data
    // CRC + gap3
    for (sec = 0; sec < format->sectors; sec++)
    {
        // set track, side sector, length
        format->sector.item[TRACKINDEX + 0].value = track;
        format->sector.item[TRACKINDEX + 1].value = side;
        format->sector.item[TRACKINDEX + 2].value = format->skew[sec];
        format->sector.item[TRACKINDEX + 3].value = format->seclen >> 8;

        expand_block(&format->sector);

        for (i = 0; i < format->seclen; i++, trkidx++)
        {
            track_data[trkidx] = 0xff;
        }

        expand_block(&format->gap3);
    }

    printf("track: %d, tracklen: %d \n", track, trkidx);
}

static void format_disk(format_t *format)
{
    uint8_t side;
    uint8_t track;

    fdc_set_command(FDC_RESTORE);

    printf("formatting: %s\n", format->name);

    fdc_set_speed(format->speed);
    fdc_set_encoding(format->encoding);

    for (side = 0; side < format->sides; side++)
    {
        for (track = 0; track < format->tracks; track++)
        {
            fdc_set_track(track);
            fdc_set_command(FDC_SEEK);
            sleep_ms(30);
            prepare_track(format, side, track);
            fdc_set_command(FDC_WRITETRACK);
            printf("fdc_status: %02X\n", fdc_get_status());
            sleep_ms(1);
        }
    }
}

static void prepare_formats()
{
    fmt_fm_1_40_18_128.name = "fmt_fm_1_40_18_128";
    fmt_fm_1_40_18_128.speed = KHZ250;
    fmt_fm_1_40_18_128.encoding = FM;
    fmt_fm_1_40_18_128.sides = 1;
    fmt_fm_1_40_18_128.tracks = 40;
    fmt_fm_1_40_18_128.sectors = 18;
    fmt_fm_1_40_18_128.seclen = 128;
    fmt_fm_1_40_18_128.splice = SPLICE_FM;
    fmt_fm_1_40_18_128.gap1 = fmgap1;
    fmt_fm_1_40_18_128.sector = fmsec;
    fmt_fm_1_40_18_128.gap3 = fmgap3;
    fmt_fm_1_40_18_128.skew = skewsd;

    fmt_mfm_1_80_18_256.name = "fmt_mfm_1_80_18_256";
    fmt_mfm_1_80_18_256.speed = KHZ250;
    fmt_mfm_1_80_18_256.encoding = MFM;
    fmt_mfm_1_80_18_256.sides = 1;
    fmt_mfm_1_80_18_256.tracks = 80;
    fmt_mfm_1_80_18_256.sectors = 18;
    fmt_mfm_1_80_18_256.seclen = 256;
    fmt_mfm_1_80_18_256.splice = SPLICE_MFM;
    fmt_mfm_1_80_18_256.gap1 = mfmgap1;
    fmt_mfm_1_80_18_256.sector = mfmsec;
    fmt_mfm_1_80_18_256.gap3 = mfmgap3;
    fmt_mfm_1_80_18_256.skew = skewdd;

    fmt_mfm_2_80_18_256.name = "fmt_mfm_2_80_18_256";
    fmt_mfm_2_80_18_256 = fmt_mfm_1_80_18_256;
    fmt_mfm_2_80_18_256.sides = 2;

    fmt_mfm_2_80_18_512.name = "fmt_mfm_2_80_18_512";
    fmt_mfm_2_80_18_512 = fmt_mfm_2_80_18_256;
    fmt_mfm_2_80_18_512.speed = KHZ500;
    fmt_mfm_2_80_18_512.seclen = 512;
    fmt_mfm_2_80_18_512.skew = skewneutral;

    formats[0] = fmt_fm_1_40_18_128;
    formats[1] = fmt_mfm_1_80_18_256;
    formats[2] = fmt_mfm_2_80_18_256;
    formats[3] = fmt_mfm_2_80_18_512;
}

static void do_format()
{

    int i;
    uint8_t c;

    printf("available formats:\n");

    for (i = 0; i < MAXFORMATS; i++)
    {
        printf("%02d: %s\n", i, formats[i]);
    }

    while (true)
    {
        c = getchar();
        c -= '0';
        if (c < MAXFORMATS)
        {
            format_disk(&formats[c]);
            break;
        }
    }
}

int main()
{
    int c;

    stdio_init_all();

    fdc_init();
    fdc_set_read_callback(read_callback);
    fdc_set_write_callback(write_callback);

    prepare_formats();

    while (true)
    {
        printf("\n\n");
        printf("=====================================\n");
        printf("  Pico FDC Tool\n");
        printf("  ---------------------------------\n");
        printf("  High-Density: %d \n", fdc_get_speed());
        printf("  MFM:          %d\n", fdc_get_encoding());
        printf("  Track:        %d\n", fdc_get_track());
        printf("  main           at %08X\n", main);
        printf("  read_callback  at %08X\n", read_callback);
        printf("  write_callback at %08X\n", write_callback);
        printf("  Pico clock:   %d\n", clock_get_hz(clk_sys));
        printf("=====================================\n");
        printf("a - call fdc_test()\n");
        printf("d - toggle Decode (FM / MFM) \n");
        printf("f - Format track \n");
        printf("i - read address \n");
        printf("r - read Sector \n");
        printf("s - toggle Speed (250kHz / 500kHz) \n");
        printf("t - step to Track \n");
        printf("w - write Sector \n");
        printf("z - seek track Zero \n");

        c = getchar();
        switch (c)
        {
        case 'a':
            prepare_track(&fmt_fm_1_40_18_128, 0, 0);
            fdc_test();
            break;
        case 'd':
            fdc_set_encoding(fdc_get_encoding() ^ 0x01);
            break;
        case 'f':
            do_format();
            break;
        case 'i':
            memset(track_data, 0, 512);
            fdc_set_command(FDC_READADDRESS);
            printf("fdc_status: %02X\n", fdc_get_status());
            dump(track_data, bufidx, 0x00);
            break;
        case 'r':
            printf("read - please enter sector:");
            scanf("%s", track_data);
            printf("%s\n", track_data);
            c = atoi(track_data);

            memset(track_data, 0, 512);

            fdc_set_sector(c);
            fdc_set_command(FDC_READSECTOR_SINGLE);
            printf("fdc_status: %02X\n", fdc_get_status());

            dump(track_data, bufidx, 0x00);
            break;
        case 's':
            fdc_set_speed(fdc_get_speed() ^ 0x01);
            break;
        case 't':
            printf("Please enter Track:");
            scanf("%s", track_data);
            printf("%s\n", track_data);
            c = atoi(track_data);

            fdc_set_track(c);
            fdc_set_command(FDC_SEEK);
            break;
        case 'w':
            printf("write - please enter sector:");
            scanf("%s", track_data);
            printf("%s\n", track_data);
            c = atoi(track_data);

            fdc_set_sector(c);
            fdc_set_command(FDC_WRITESECTOR_SINGLE);

            printf("fdc_status: %02X\n", fdc_get_status());
            break;
        case 'z':
            fdc_set_command(FDC_RESTORE);
            break;
        default:
            break;
        }
    }

    return 0;
}