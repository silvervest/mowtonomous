/* Dual USB-CDC <-> UART bridge for the LattePanda IOTA's onboard RP2040.
 *
 * The host sees two serial ports; each is a transparent pipe to one wheel board:
 *   CDC 0 "Wheel L" <-> uart0: GP0 TX, GP1 RX
 *   CDC 1 "Wheel R" <-> uart1: GP4 TX, GP5 RX
 * Wheel boards run their UART0 at 115200 8N1 on the 4-pin link connector
 * (TX P1.0, RX P0.15). Cross TX/RX, share ground, ~100 ohm series resistors.
 *
 * Opening CDC 0 at 1200 baud reboots into the USB bootloader (for reflashing).
 *
 * Not safety-critical: if this bridge stalls, the wheel boards' command timeouts
 * stop the motors. */
#include "hardware/irq.h"
#include "hardware/uart.h"
#include "pico/bootrom.h"
#include "pico/stdlib.h"
#include "tusb.h"

#define WHEEL_BAUD 115200u
#define RX_RING_SIZE 512u /* power of two */

typedef struct {
    uart_inst_t *uart;
    uint tx_pin;
    uint rx_pin;
    uint8_t cdc;
    volatile uint32_t head; /* written by IRQ */
    volatile uint32_t tail; /* written by main loop */
    volatile uint32_t overruns;
    uint8_t ring[RX_RING_SIZE];
} port_t;

static port_t ports[2] = {
    {.uart = uart0, .tx_pin = 0, .rx_pin = 1, .cdc = 0},
    {.uart = uart1, .tx_pin = 4, .rx_pin = 5, .cdc = 1},
};

static void uart_rx_drain(port_t *p)
{
    while (uart_is_readable(p->uart)) {
        uint8_t c = (uint8_t)uart_get_hw(p->uart)->dr;
        uint32_t next = (p->head + 1u) & (RX_RING_SIZE - 1u);
        if (next == p->tail) {
            p->overruns++;
            continue;
        }
        p->ring[p->head] = c;
        p->head = next;
    }
}

static void uart0_irq(void) { uart_rx_drain(&ports[0]); }
static void uart1_irq(void) { uart_rx_drain(&ports[1]); }

static void port_init(port_t *p, irq_handler_t handler, uint irq)
{
    uart_init(p->uart, WHEEL_BAUD);
    uart_set_format(p->uart, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(p->uart, true);
    gpio_set_function(p->tx_pin, GPIO_FUNC_UART);
    gpio_set_function(p->rx_pin, GPIO_FUNC_UART);
    gpio_pull_up(p->rx_pin); /* idle-high if the wheel board is unpowered/unplugged */
    irq_set_exclusive_handler(irq, handler);
    irq_set_enabled(irq, true);
    uart_set_irq_enables(p->uart, true, false);
}

/* UART -> USB */
static void pump_uart_to_usb(port_t *p)
{
    if (!tud_cdc_n_connected(p->cdc)) {
        p->tail = p->head; /* nobody listening: drop */
        return;
    }
    while (p->tail != p->head) {
        uint32_t avail = tud_cdc_n_write_available(p->cdc);
        if (avail == 0) {
            break;
        }
        uint32_t head = p->head;
        uint32_t n = (head >= p->tail) ? head - p->tail : RX_RING_SIZE - p->tail;
        if (n > avail) {
            n = avail;
        }
        tud_cdc_n_write(p->cdc, &p->ring[p->tail], n);
        p->tail = (p->tail + n) & (RX_RING_SIZE - 1u);
    }
    tud_cdc_n_write_flush(p->cdc);
}

/* USB -> UART: only take from USB what the UART FIFO can accept now. */
static void pump_usb_to_uart(port_t *p)
{
    while (tud_cdc_n_available(p->cdc) && uart_is_writable(p->uart)) {
        uint8_t c;
        if (tud_cdc_n_read(p->cdc, &c, 1) != 1) {
            break;
        }
        uart_get_hw(p->uart)->dr = c;
    }
}

void tud_cdc_line_coding_cb(uint8_t itf, cdc_line_coding_t const *coding)
{
    if (itf == 0 && coding->bit_rate == 1200) {
        reset_usb_boot(0, 0);
    }
}

#define LED_PIN 25u /* the IOTA's blue RP2040 LED */

int main(void)
{
    /* LED on as soon as main() runs; it blinks once the main loop is running. */
    gpio_init(LED_PIN);
    gpio_set_dir(LED_PIN, GPIO_OUT);
    gpio_put(LED_PIN, 1);

    port_init(&ports[0], uart0_irq, UART0_IRQ);
    port_init(&ports[1], uart1_irq, UART1_IRQ);

    tusb_init();

    absolute_time_t next_blink = make_timeout_time_ms(500);
    for (;;) {
        if (time_reached(next_blink)) {
            gpio_xor_mask(1u << LED_PIN);
            next_blink = make_timeout_time_ms(500);
        }
        tud_task();
        for (int i = 0; i < 2; i++) {
            pump_usb_to_uart(&ports[i]);
            pump_uart_to_usb(&ports[i]);
        }
    }
}
