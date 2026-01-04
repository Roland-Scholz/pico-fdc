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

char buffer[1024];
int bufidx;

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
    static int i = 0;

    switch (func)
    {
    case 0:
        i = 0;
        break;
    case 1:
        // printf("%d ", i);
        fdc_set_data(i);
        i++;
        break;
    default:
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

    fdc_set_command(FDC_RESTORE);

    while (true)
    {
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
            fdc_test();
            break;
        case 'd':
            fdc_set_encoding(fdc_get_encoding() ^ 0x01);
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