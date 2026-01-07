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
    fblock_t gap1;
    fblock_t sector;
    fblock_t gap3;
} format_t;

fblock_t fmgap1 = {1, {{40, 0xff}}};
fblock_t fmsec128 = {11, {{3, 0x00}, {3, 0x00}, {1, IDAM}, {1, 0x00}, {1, 0x00}, {1, 0x00}, {1, 0x00}, {1, GENCRC}, {11, 0xff}, {6, 0x00}, {1, DAM}}};
fblock_t fmgap3 = {2, {{1, GENCRC}, {10, 0xff}}};
format_t fm128;

// 32 bytes
//  18 *
// 		12 + 3 + 1 + 4 + 2 + 22 + 12 + 3 + 1 = 60 bytes
// 		256 bytes user data
// 		26 bytes
// 32 + (60+256+26) * 18 = 6188 bytes = 49.504 bits
fblock_t mfmgap1 = {1, {{60, SPLICE}}};
fblock_t mfmsec256 = {12, {{12, 0x00}, {3, GENMFMSYNC}, {1, IDAM}, {1, 0x00}, {1, 0x00}, {1, 0x00}, {1, 0x00}, {1, GENCRC}, {22, SPLICE}, {12, 0x00}, {3, GENMFMSYNC}, {1, DAM}}};
fblock_t mfmgap3 = {2, {{1, GENCRC}, {24, SPLICE}}};
format_t mfm256;

uint8_t skewdd[] = {1, 7, 13, 6, 12, 18, 5, 11, 17, 4, 10, 16, 3, 9, 15, 2, 8, 14};
uint8_t skewsd[] = {18, 16, 14, 12, 10, 8, 6, 4, 2, 17, 15, 13, 11, 9, 7, 5, 3, 1};
uint8_t skewneutral[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36};

static uint32_t trkidx;
static uint32_t bufidx;
static uint32_t tread;

uint8_t buffer[1024];
/*
SD FM 50.000 bitcells = 3125 bytes
    40 splice (0xff)

*/

/*
DD MFM: 50.000 bitcells = 6250 bytes
     32 splice Gap1

     86 sync+splice
    256 data
    --------
    342 * 18 secs = 6156 bytes, 94 bytes spare

*/

uint8_t track_data[16 * 1024];

void expand_item(fitem_t *item)
{
    int i;
    for (i = 0; i < item->num; i++)
    {
        track_data[trkidx] = item->value;
        trkidx++;
    }
}

void expand_block(fblock_t *block)
{
    int i;
    for (i = 0; i < block->num; i++)
    {
        expand_item(&block->item[i]);
    }
}

void prepare_track(format_t *format, uint32_t numsecs, uint32_t trackno, uint32_t side, uint32_t seclen, char *skew)
{
    int i;
    int sec;
    trkidx = 0;

    // generate GAP1
    expand_block(&format->gap1);

    // generate sectors
    // IDAM + DAM
    // user data
    // CRC + gap3
    for (sec = 0; sec < numsecs; sec++)
    {
        // set track, side sector, length
        format->sector.item[TRACKINDEX + 0].value = trackno;
        format->sector.item[TRACKINDEX + 1].value = side;
        format->sector.item[TRACKINDEX + 2].value = skew[sec];
        format->sector.item[TRACKINDEX + 3].value = seclen >> 8;

        expand_block(&format->sector);

        for (i = 0; i < seclen; i++, trkidx++)
        {
            track_data[trkidx] = 0xff;
        }

        expand_block(&format->gap3);
    }

    printf("track: %d, tracklen: %d \n", trackno, trkidx);
}

uint8_t track_data[16 * 1024];

void __not_in_flash_func(read_callback)(uint8_t func)
{
    switch (func)
    {
    case 0:
        bufidx = 0;
        break;
    case 1:
        buffer[bufidx] = fdc_get_data();
        bufidx++;
        break;
    default:
    }
}

void __not_in_flash_func(write_callback)(uint8_t func)
{
    switch (func)
    {
    case 0:
        tread = 0;
        break;
    case 1:
        // printf("%d ", i);
        fdc_set_data(track_data[tread]);
        tread++;
        break;
    default:
    }
}

void format_disk(format_t *fmt, uint8_t *skew, uint8_t tracks, uint8_t secs, uint32_t size)
{
    uint32_t i;

    // fdc_set_command(FDC_RESTORE))

    for (i = 0; i < tracks; i++)
    {
        fdc_set_track(i);
        fdc_set_command(FDC_SEEK);
        sleep_ms(30);
        prepare_track(fmt, secs, i, 0, size, skew);
        fdc_set_command(FDC_WRITETRACK);
        sleep_ms(30);
    }
}

int main()
{
    int c;

    // uart_init(UART_ID, BAUD_RATE);

    // GPIO Pins für UART konfigurieren
    // gpio_set_function(UART_TX_PIN, GPIO_FUNC_UART);
    // gpio_set_function(UART_RX_PIN, GPIO_FUNC_UART);

    // Optional: UART Format setzen (8N1 ist Standard)
    // uart_set_format(UART_ID, 8, 1, UART_PARITY_NONE);

    // Optional: FIFO aktivieren
    // uart_set_fifo_enabled(UART_ID, true);

    // JETZT stdio auf diesem UART initialisieren
    // stdio_uart_init_full(UART_ID, BAUD_RATE, UART_TX_PIN, UART_RX_PIN);

    stdio_init_all();

    fdc_init();
    fdc_set_read_callback(read_callback);
    fdc_set_write_callback(write_callback);

    // fdc_set_command(FDC_RESTORE);

    fm128.gap1 = fmgap1;
    fm128.sector = fmsec128;
    fm128.gap3 = fmgap3;

    mfm256.gap1 = mfmgap1;
    mfm256.sector = mfmsec256;
    mfm256.gap3 = mfmgap3;

    // prepare_track(&fm128, 18, 0, 0, 128, skewsd);

    while (true)
    {
        /*
        for (int i = 0; i < sizeof(track_data); i++)
        {
            printf("%02X ", track_data[i]);
        }*/

        printf("\n\n");
        printf("=====================================\n");
        printf("  Pico FDC Tool\n");
        printf("  ---------------------------------\n");
        printf("  High-Density: %d \n", fdc_get_density());
        printf("  MFM:   %d\n", fdc_get_encoding());
        printf("  Track: %d\n", fdc_get_track());
        printf("  main           at %08X\n", main);
        printf("  read_callback  at %08X\n", read_callback);
        printf("  write_callback at %08X\n", write_callback);
        printf("  Pico clock: %d\n", clock_get_hz(clk_sys));
        // print_enabled_interrupts();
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

        // c = uart_getc(UART_ID);
        c = getchar();
        switch (c)
        {
        case 'a':
            prepare_track(&fm128, 18, 0, 0, 128, skewsd);
            fdc_test();
            break;
        case 'd':
            fdc_set_encoding(fdc_get_encoding() ^ 0x01);
            break;
        case 'f':
            memset(track_data, 0xff, sizeof(track_data));
            format_disk(&fm128, skewsd, 40, 18, 128);
            // format_disk(&mfm256, skewneutral, 01, 18, 256);
            printf("fdc_status: %02X\n", fdc_get_status());
            break;
        case 'i':
            memset(buffer, 0, 512);
            fdc_set_command(FDC_READADDRESS);
            printf("fdc_status: %02X\n", fdc_get_status());
            dump(buffer, bufidx, 0x00);
            break;
        case 'r':
            printf("read - please enter sector:");
            scanf("%s", buffer);
            printf("%s\n", buffer);
            c = atoi(buffer);

            memset(buffer, 0, 512);

            fdc_set_sector(c);
            fdc_set_command(FDC_READSECTOR_SINGLE);

            printf("fdc_status: %02X\n", fdc_get_status());

            // dump(buffer, bufidx, 0xff);
            dump(buffer, bufidx, 0x00);

            // deselect_drive();
            break;
        case 's':
            fdc_set_density(fdc_get_density() ^ 0x01);
            break;
        case 't':
            printf("Please enter Track:");
            scanf("%s", buffer);
            printf("%s\n", buffer);
            c = atoi(buffer);

            fdc_set_track(c);
            fdc_set_command(FDC_SEEK);
            break;
        case 'w':
            printf("write - please enter sector:");
            scanf("%s", buffer);
            printf("%s\n", buffer);
            c = atoi(buffer);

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