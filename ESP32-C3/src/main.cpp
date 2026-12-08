/*/*
 * NMEA bridge skeleton - ESP32-C3 / ESP-IDF / FreeRTOS
 *
 *   RXD0 --(line sync + process)--> TXD1
 *   RXD1 --(line sync + process)--> TXD0
 *
 * - Interrupt driven: the IDF UART driver ISR fills the RX ring buffer and
 *   posts events to a queue; one task per direction blocks on that queue.
 * - Line sync: bytes are dropped until '$' or '!', then collected until '\n'.
 *   A new '$'/'!' in the middle of a line restarts the line (resync).
 * - Date fix (once per boot): the first line on TRIGGER_RX_PORT that starts
 *   with TRIGGER_PREFIX is replaced by the $XXZDA sentence from
 *   build_replacement(). After that, all lines pass both ways unmodified.
 *   The flag lives in normal RAM, so any reset (power-up, WDT, panic,
 *   esp_restart, brownout) clears it and the replacement runs again.
 * - Watchdog: each task is registered with the Task WDT and feeds it at least
 *   every WDT_FEED_PERIOD_MS. A hung task -> WDT panic -> reboot.
 * - Bad baud: frame/parity/break errors, FIFO overflows and non-printable
 *   bytes are counted; ERR_LIMIT errors within ERR_WINDOW_MS -> esp_restart().
 */
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include <sys/param.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_task_wdt.h"
#include "esp_system.h"
#include "esp_log.h"

/* ---------------- configuration ---------------- */
#define UART0_BAUD          9600        /* 8N1 */
#define UART1_BAUD          9600        /* 8N1 */

#define UART0_TX_PIN        21          /* C3 default U0TXD */
#define UART0_RX_PIN        20          /* C3 default U0RXD */
#define UART1_TX_PIN        7           /* any free GPIO, avoid strap pins 2/8/9 */
#define UART1_RX_PIN        6

#define LINE_MAX_LEN        82          /* max chars per line, without CR/LF (buffer = 85).
                                           NMEA 0183: max 82 incl. CR/LF -> 82 leaves margin */
#define RX_RING_SIZE        1024        /* must be > 128 (HW FIFO) */
#define TX_RING_SIZE        1024
#define EVT_QUEUE_LEN       20

/* --- date fix (one replacement per boot) --- */
#define TRIGGER_RX_PORT     UART_NUM_1  /* UART whose RX carries the trigger line */
#define TRIGGER_PREFIX      "$PFEC,GPint,ZDA00"   /* TODO: confirm trigger */
#define REPL_ADD_CHECKSUM   0           /* 1 = append "*hh" to the replacement */
/* debug pulse for the logic analyzer on every trigger match */
#define DBG_PULSE_PIN       GPIO_NUM_5  /* free on C3: 0,1,3,4,5,10 (not 2/8/9 strap,
                                           12-17 flash, 18/19 USB) */
#define DBG_PULSE_US        100         /* pulse width */

/* fictive date sent in $XXZDA; time is taken from the GPS data (GGA/ZDA/RMC) */
#define FIX_DAY             1           /* your patch day to overcome 1024 week bug */
#define FIX_MONTH           12          /* */
#define FIX_YEAR            2024        /* instead of currect year I used a few years back in time*/
#define FIX_ZONE_HOUR       "-01"       /* -13 .. +13, add your offset to UTC time */
#define FIX_ZONE_MIN        "00"

#define TASK_STACK          4096
#define TASK_PRIO           10

#define WDT_FEED_PERIOD_MS  1000        /* < CONFIG_ESP_TASK_WDT_TIMEOUT_S */
#define ERR_WINDOW_MS       10000
#define ERR_LIMIT           25

static const char *TAG = "nmea";

/* ---------------- types ---------------- */
typedef struct {
    const char   *name;
    uart_port_t   rx_port;
    uart_port_t   tx_port;
    QueueHandle_t evt_q;

    /* line assembler state */
    char     line[LINE_MAX_LEN + 3];    /* + "\r\n" + '\0' */
    size_t   len;
    bool     in_sentence;

    /* error supervision */
    uint32_t   err_count;
    TickType_t err_window_start;

    /* stats */
    uint32_t lines_ok;
    uint32_t lines_dropped;
} bridge_t;

static bridge_t s_bridge0 = {};   /* zeroed; name/ports set in app_main() */
static bridge_t s_bridge1 = {};

/* ---------------- date fix ---------------- */
/* false after every reset; set once the replacement has been sent */
static volatile bool s_date_fix_done = false;

/* last UTC time seen in the GPS data (other direction than the trigger) */
static portMUX_TYPE s_time_mux   = portMUX_INITIALIZER_UNLOCKED;
static bool         s_time_valid = false;
static uint32_t     s_time_sod   = 0;      /* seconds of day */
static TickType_t   s_time_tick  = 0;      /* tick count when it was seen */

/* XOR of all chars between '$' and '*' (or end of line) */
static __attribute__((unused)) uint8_t nmea_checksum(const char *line)
{
    uint8_t cs = 0;
    for (const char *p = line + 1; *p && *p != '*'; p++)
        cs ^= (uint8_t)*p;
    return cs;
}

static int two_digits(const char *p)
{
    if (p[0] < '0' || p[0] > '9' || p[1] < '0' || p[1] > '9') return -1;
    return (p[0] - '0') * 10 + (p[1] - '0');
}

/* Take hhmmss from field 1 of $--GGA / $--ZDA / $--RMC and remember it. */
static void capture_gps_time(const char *line, size_t len)
{
    if (len < 13 || line[6] != ',') return;
    const char *type = line + 3;
    if (strncmp(type, "GGA", 3) && strncmp(type, "ZDA", 3) && strncmp(type, "RMC", 3))
        return;

    int hh = two_digits(line + 7), mm = two_digits(line + 9), ss = two_digits(line + 11);
    /* If you want to provide your UTC time yourself, uncomment line below */
    //hh = 9, mm = 15, ss = 0;  /* For testing purposes, set a fixed time */
    if (hh < 0 || hh > 23 || mm < 0 || mm > 59 || ss < 0 || ss > 59) return;

    portENTER_CRITICAL(&s_time_mux);
    s_time_sod   = (uint32_t)(hh * 3600 + mm * 60 + ss);
    s_time_tick  = xTaskGetTickCount();
    s_time_valid = true;
    portEXIT_CRITICAL(&s_time_mux);
}

/* Current UTC seconds of day: last GPS time + time since it was seen. */
static uint32_t current_sod(bool *valid)
{
    portENTER_CRITICAL(&s_time_mux);
    bool       v   = s_time_valid;
    uint32_t   sod = s_time_sod;
    TickType_t t   = s_time_tick;
    portEXIT_CRITICAL(&s_time_mux);

    *valid = v;
    if (!v) return 0;
    uint32_t elapsed = (uint32_t)((xTaskGetTickCount() - t) / configTICK_RATE_HZ);
    return (sod + elapsed) % 86400;
}

/*
 * Build "$XXZDA,hhmmss,DD,MM,YYYY,zh,zm" into out (max cap chars, no CR/LF).
 * Return its length, or 0 on error.
 */
static size_t build_replacement(char *out, size_t cap)
{
    bool valid;
    uint32_t sod = current_sod(&valid);
    if (!valid)
        ESP_LOGW(TAG, "no GPS time seen yet, sending 00:00:00");

    int n = snprintf(out, cap + 1, "$XXZDA,%02lu%02lu%02lu,%02d,%02d,%04d,%s,%s",
                     (unsigned long)(sod / 3600), (unsigned long)(sod / 60 % 60),
                     (unsigned long)(sod % 60),
                     FIX_DAY, FIX_MONTH, FIX_YEAR, FIX_ZONE_HOUR, FIX_ZONE_MIN);
    if (n <= 0 || (size_t)n > cap) return 0;

#if REPL_ADD_CHECKSUM
    if ((size_t)n + 3 > cap) return 0;
    n += snprintf(out + n, cap + 1 - n, "*%02X", nmea_checksum(out));
#endif
    return (size_t)n;
}

/* ---------------- debug pulse ---------------- */
static void dbg_pulse_init(void)
{
    gpio_reset_pin(DBG_PULSE_PIN);
    gpio_set_direction(DBG_PULSE_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(DBG_PULSE_PIN, 0);
}

static void dbg_pulse(void)
{
    gpio_set_level(DBG_PULSE_PIN, 1);
    esp_rom_delay_us(DBG_PULSE_US);
    gpio_set_level(DBG_PULSE_PIN, 0);
}

/* ---------------- processing hook ---------------- */
/*
 * Edit line[] in place (no CR/LF, NUL terminated, max 'cap' chars).
 * Return new length, or 0 to drop the line.
 */
static size_t process_line(const bridge_t *b, char *line, size_t len, size_t cap)
{
    bool is_trigger = (b->rx_port == TRIGGER_RX_PORT) &&
                      strncmp(line, TRIGGER_PREFIX, sizeof(TRIGGER_PREFIX) - 1) == 0;
    if (is_trigger)
        dbg_pulse();                                   /* every match, also after the fix */

    if (s_date_fix_done)
        return len;                                    /* plain pass-through */

    if (b->rx_port != TRIGGER_RX_PORT) {               /* GPS side: note the time */
        capture_gps_time(line, len);
        return len;
    }

    if (!is_trigger)
        return len;

    char repl[LINE_MAX_LEN + 1];
    size_t n = build_replacement(repl, cap);
    if (n == 0) {
        ESP_LOGW(TAG, "%s: trigger seen, replacement build failed -> passed on", b->name);
        return len;
    }
    memcpy(line, repl, n + 1);
    s_date_fix_done = true;
    ESP_LOGI(TAG, "%s: trigger '%s' replaced by '%s'", b->name, TRIGGER_PREFIX, line);
    return n;
}

/* ---------------- helpers ---------------- */
static void uart_setup(uart_port_t port, int baud, int tx_pin, int rx_pin, QueueHandle_t *q)
{
    uart_config_t cfg = {};            /* zero all fields, then set 8N1 */
    cfg.baud_rate  = baud;
    cfg.data_bits  = UART_DATA_8_BITS;
    cfg.parity     = UART_PARITY_DISABLE;
    cfg.stop_bits  = UART_STOP_BITS_1;
    cfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_driver_install(port, RX_RING_SIZE, TX_RING_SIZE, EVT_QUEUE_LEN, q, 0));
    ESP_ERROR_CHECK(uart_param_config(port, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(port, tx_pin, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

static void count_error(bridge_t *b, const char *why)
{
    b->err_count++;
    ESP_LOGW(TAG, "%s: %s (%lu in window)", b->name, why, (unsigned long)b->err_count);
}

static void check_error_limit(bridge_t *b)
{
    TickType_t now = xTaskGetTickCount();
    if (now - b->err_window_start >= pdMS_TO_TICKS(ERR_WINDOW_MS)) {
        b->err_count = 0;
        b->err_window_start = now;
    }
    if (b->err_count >= ERR_LIMIT) {
        ESP_LOGE(TAG, "%s: %d errors in %d ms -> wrong baud / bad line, restarting",
                 b->name, ERR_LIMIT, ERR_WINDOW_MS);
        vTaskDelay(pdMS_TO_TICKS(100));   /* let the log flush */
        esp_restart();
    }
}

static void emit_line(bridge_t *b)
{
    b->line[b->len] = '\0';
    size_t n = process_line(b, b->line, b->len, LINE_MAX_LEN);
    if (n == 0 || n > LINE_MAX_LEN) {
        b->lines_dropped++;
        return;
    }
    b->line[n]     = '\r';
    b->line[n + 1] = '\n';
    uart_write_bytes(b->tx_port, b->line, n + 2);
    b->lines_ok++;
}

static void feed_byte(bridge_t *b, char c)
{
    if (c == '$' || c == '!') {             /* start of sentence -> (re)sync */
        b->in_sentence = true;
        b->len = 0;
        b->line[b->len++] = c;
        return;
    }
    if (!b->in_sentence) return;            /* waiting for sync */

    if (c == '\r') return;                  /* re-added on output */
    if (c == '\n') {                        /* end of sentence */
        emit_line(b);
        b->in_sentence = false;
        return;
    }
    if (c < 0x20 || c > 0x7E) {             /* garbage: typical for wrong baud */
        b->in_sentence = false;
        b->lines_dropped++;
        count_error(b, "non-printable byte");
        return;
    }
    if (b->len >= LINE_MAX_LEN) {           /* too long: drop and wait for next '$' */
        b->in_sentence = false;
        b->lines_dropped++;
        count_error(b, "line too long");
        return;
    }
    b->line[b->len++] = c;
}

static void resync_rx(bridge_t *b)
{
    uart_flush_input(b->rx_port);
    xQueueReset(b->evt_q);
    b->in_sentence = false;
    b->len = 0;
}

/* ---------------- task ---------------- */
static void bridge_task(void *arg)
{
    bridge_t *b = (bridge_t *)arg;
    uart_event_t ev;
    uint8_t chunk[64];

    b->err_window_start = xTaskGetTickCount();
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    ESP_LOGI(TAG, "%s running", b->name);

    for (;;) {
        esp_task_wdt_reset();
        check_error_limit(b);

        /* timeout so the WDT is fed even when the line is silent */
        if (xQueueReceive(b->evt_q, &ev, pdMS_TO_TICKS(WDT_FEED_PERIOD_MS)) != pdTRUE)
            continue;

        switch (ev.type) {
        case UART_DATA: {
            size_t left = ev.size;
            while (left > 0) {
                int n = uart_read_bytes(b->rx_port, chunk, MIN(left, sizeof(chunk)), 0);
                if (n <= 0) break;
                left -= (size_t)n;
                for (int i = 0; i < n; i++)
                    feed_byte(b, (char)chunk[i]);
            }
            break;
        }
        case UART_FIFO_OVF:
            count_error(b, "HW FIFO overflow");
            resync_rx(b);
            break;
        case UART_BUFFER_FULL:
            count_error(b, "ring buffer full");
            resync_rx(b);
            break;
        case UART_FRAME_ERR:
            count_error(b, "frame error");
            break;
        case UART_PARITY_ERR:
            count_error(b, "parity error");
            break;
        case UART_BREAK:
            count_error(b, "break");
            break;
        default:
            break;
        }
    }
}

/* ---------------- main ---------------- */
extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "NMEA bridge start");
    dbg_pulse_init();

    s_bridge0.name = "U0->U1"; s_bridge0.rx_port = UART_NUM_0; s_bridge0.tx_port = UART_NUM_1;
    s_bridge1.name = "U1->U0"; s_bridge1.rx_port = UART_NUM_1; s_bridge1.tx_port = UART_NUM_0;

    uart_setup(UART_NUM_0, UART0_BAUD, UART0_TX_PIN, UART0_RX_PIN, &s_bridge0.evt_q);
    uart_setup(UART_NUM_1, UART1_BAUD, UART1_TX_PIN, UART1_RX_PIN, &s_bridge1.evt_q);

    xTaskCreate(bridge_task, "u0_to_u1", TASK_STACK, &s_bridge0, TASK_PRIO, NULL);
    xTaskCreate(bridge_task, "u1_to_u0", TASK_STACK, &s_bridge1, TASK_PRIO, NULL);
}
