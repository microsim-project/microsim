// A USB serial port with CherryUSB, which sends back what it receives. While
// the bus is suspended the chip is in Stop mode, as in Puya's example
// USBD_LpmRemoteWakeup: an edge on D- ends it, as the host resumes the bus, and
// so does a falling edge on PA0, after which the program wakes the host.
#include "bench.h"

#include "usbd_core.h"
#include "usbd_cdc.h"

#define IN 0x81
#define OUT 0x02
#define NOTIFICATIONS 0x83

static const uint8_t descriptors[] = {
    USB_DEVICE_DESCRIPTOR_INIT(USB_2_0, 0xEF, 2, 1, 0x1209, 1, 0x0100, 1),
    USB_CONFIG_DESCRIPTOR_INIT(9 + CDC_ACM_DESCRIPTOR_LEN, 2, 1, USB_CONFIG_BUS_POWERED, 100),
    CDC_ACM_DESCRIPTOR_INIT(0, NOTIFICATIONS, OUT, IN, 0),
    USB_LANGID_INIT(0x0409),
    18, USB_DESCRIPTOR_TYPE_STRING,
    'M', 0, 'i', 0, 'c', 0, 'r', 0, 'o', 0, 's', 0, 'i', 0, 'm', 0,
    10, USB_DESCRIPTOR_TYPE_STRING, 'E', 0, 'c', 0, 'h', 0, 'o', 0,
    4, USB_DESCRIPTOR_TYPE_STRING, '1', 0,
    0,
};

static uint8_t packet[64];
static volatile uint32_t is_suspended, is_pressed;

static void received(uint8_t endpoint, uint32_t count) {
    (void)endpoint;
    usbd_ep_start_write(IN, packet, count);
}

static void sent(uint8_t endpoint, uint32_t count) {
    (void)endpoint, (void)count;
    usbd_ep_start_read(OUT, packet, sizeof packet);
}

void usbd_configure_done_callback(void) {
    usbd_ep_start_read(OUT, packet, sizeof packet);
}

static void notified(uint8_t event, void *argument) {
    (void)argument;
    if (event == USBD_EVENT_SUSPEND)
        is_suspended = 1;
}

void USB_IRQHandler(void) {
    void USBD_IRQHandler(void); // No header has it.
    USBD_IRQHandler();
}

void EXTI0_1_IRQHandler(void) {
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);
    is_pressed = 1;
}

void EXTI4_15_IRQHandler(void) {
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_11);
    HAL_NVIC_DisableIRQ(EXTI4_15_IRQn);
}

static void clock_from(uint32_t source, uint32_t latency) {
    RCC_ClkInitTypeDef clock = {.ClockType = RCC_CLOCKTYPE_SYSCLK, .SYSCLKSource = source};
    TRY(HAL_RCC_ClockConfig(&clock, latency));
}

static void stop(void) {
    setup(GPIOA, GPIO_PIN_11, GPIO_MODE_IT_RISING, GPIO_NOPULL, 0);
    HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);
    clock_from(RCC_SYSCLKSOURCE_HSISYS, FLASH_LATENCY_0);
    __HAL_RCC_USB_CLK_DISABLE();
    HAL_SuspendTick();
    HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);
    HAL_ResumeTick();
    __HAL_RCC_USB_CLK_ENABLE();
    RCC_OscInitTypeDef pll = {
        .PLL = {
            .PLLState = RCC_PLL_ON,
            .PLLSource = RCC_PLLSOURCE_HSI,
            .PLLMUL = RCC_PLL_MUL2,
        },
    };
    TRY(HAL_RCC_OscConfig(&pll));
    clock_from(RCC_SYSCLKSOURCE_PLLCLK, FLASH_LATENCY_1);
    setup(GPIOA, GPIO_PIN_11, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
}

int main(void) {
    static struct usbd_interface interfaces[2];
    static struct usbd_endpoint in = {IN, sent}, out = {OUT, received};

    start();
    setup(GPIOA, GPIO_PIN_0, GPIO_MODE_IT_FALLING, GPIO_PULLUP, 0);
    HAL_NVIC_EnableIRQ(EXTI0_1_IRQn);
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_RCC_USB_CLK_ENABLE();
    usbd_desc_register(descriptors);
    for (int i = 0; i < 2; i++)
        usbd_add_interface(usbd_cdc_acm_init_intf(&interfaces[i]));
    interfaces[0].notify_handler = notified;
    usbd_add_endpoint(&out);
    usbd_add_endpoint(&in);
    EXPECT(usbd_initialize() == 0);
    HAL_NVIC_EnableIRQ(USB_IRQn);
    say("attached\n");

    for (;;) {
        while (!is_suspended)
            ;
        say("suspended\n");
        is_pressed = 0;
        stop();
        if (is_pressed) {
            usbd_activateremotewakeup();
            HAL_Delay(10);
            usbd_deactivateremotewakeup();
        }
        is_suspended = 0;
        say(is_pressed ? "woke the host\n" : "woken\n");
    }
}
