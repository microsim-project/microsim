// The host of a USB serial port on the STM32U5A5's OTG_HS, with TinyUSB. It
// sends 600 letters, compares what comes back with their upper case, and prints
// what it finds on USART1 (PA9) at 1 MBd, as the bus is busy meanwhile.
#include "../../u545/u545.h"
#include "tusb.h"

#define BAUD 1000000u
#define TOTAL 600u

static volatile uint32_t milliseconds;

void SysTick_Handler(void) {
    milliseconds++;
}

uint32_t tusb_time_millis_api(void) {
    return milliseconds;
}

// TinyUSB's, asleep.
void tusb_time_delay_ms_api(uint32_t ms) {
    for (uint32_t since = milliseconds; milliseconds - since <= ms;) __asm__ volatile("wfi");
}

void USB_IRQHandler(void) {
    tuh_int_handler(0);
}

static void print(char byte) {
    while (!(USART1_ISR & USART_ISR_TXE)) {
    }
    USART1_TDR = byte;
}

static void print_text(const char *text) {
    while (*text) print(*text++);
}

static char letter(uint32_t i) {
    return 'a' + i % 23;
}

void tuh_cdc_mount_cb(uint8_t index) {
    tuh_itf_info_t info;
    tuh_cdc_itf_get_info(index, &info);
    print_text(tuh_speed_get(info.daddr) == TUSB_SPEED_HIGH ? "high\n" : "slow\n");
}

void tuh_cdc_umount_cb(uint8_t index) {
    (void)index;
    print_text("gone\n");
}

// Send and compare as much as there is.
static void exchange(void) {
    static uint32_t sent, received;
    char buffer[64];
    while (sent < TOTAL && tuh_cdc_write_available(0) >= sizeof buffer) {
        uint32_t count = 0;
        while (count < sizeof buffer && sent < TOTAL) buffer[count++] = letter(sent++);
        tuh_cdc_write(0, buffer, count);
    }
    tuh_cdc_write_flush(0);
    uint32_t count;
    while ((count = tuh_cdc_read(0, buffer, sizeof buffer)) > 0) {
        for (uint32_t i = 0; i < count; i++) {
            if (buffer[i] != letter(received++) - 'a' + 'A') print_text("wrong\n");
        }
        if (received == TOTAL) print_text("echoed\n");
    }
}

int main(void) {
    clocks();
    SYST_RVR = HCLK / 1000 - 1;
    SYST_CVR = 0;
    SYST_CSR = SYST_CSR_CLKSOURCE | SYST_CSR_TICKINT | SYST_CSR_ENABLE;

    // PA9: AF7, USART1_TX.
    RCC_AHB2ENR1 |= RCC_AHB2ENR1_GPIOAEN;
    RCC_APB2ENR |= RCC_APB2ENR_USART1EN;
    GPIOA_AFRH = (GPIOA_AFRH & ~0xF0u) | 0x70u;
    GPIOA_MODER = (GPIOA_MODER & ~(0x3u << 18)) | 0x2u << 18;
    USART1_BRR = (PCLK2 + BAUD / 2) / BAUD;
    USART1_CR1 = USART_CR1_UE | USART_CR1_TE;

    usb_start();
    tusb_init();
    for (;;) {
        tuh_task();
        if (tuh_cdc_mounted(0)) exchange();
        __asm__ volatile("cpsid i");
        if (!tuh_task_event_ready()) __asm__ volatile("wfi");
        __asm__ volatile("cpsie i");
    }
}
