#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/sync.h"
#include "pico/cyw43_arch.h"
#include "lwip/ip4_addr.h"
#include "lwip/netif.h"
#include "lwip/tcp.h"

#define WIFI_SSID "TOM_HIDE"
#define WIFI_PASSWORD "49632705"

// DS18B20 data pin (change if wired to a different GPIO)
#define DS18B20_PIN 15

// OLED SSD1306 I2C settings (change if wired to different pins)
#define OLED_I2C_PORT i2c0
#define OLED_I2C_SDA 4
#define OLED_I2C_SCL 5
#define OLED_I2C_ADDR 0x3D
#define OLED_WIDTH 128
#define OLED_HEIGHT 32
#define OLED_PAGES (OLED_HEIGHT / 8)
// Use 2 if the display is an SH1106 (132-column controller) instead of SSD1306
#define OLED_COL_OFFSET 0

#define TEMP_INVALID INT32_MIN

static volatile bool led_on = false;
static volatile int32_t temp_centi = TEMP_INVALID;
static char current_ip[16] = "0.0.0.0";

// ---------------------------------------------------------------------------
// DS18B20 1-Wire bit-bang driver
// ---------------------------------------------------------------------------

static inline void ow_low(void)
{
    gpio_put(DS18B20_PIN, 0);
    gpio_set_dir(DS18B20_PIN, GPIO_OUT);
}

static inline void ow_release(void)
{
    gpio_set_dir(DS18B20_PIN, GPIO_IN);
}

static bool ds18b20_reset(void)
{
    uint32_t ints = save_and_disable_interrupts();
    ow_low();
    busy_wait_us(480);
    ow_release();
    busy_wait_us(70);
    bool present = !gpio_get(DS18B20_PIN);
    busy_wait_us(410);
    restore_interrupts(ints);
    return present;
}

static void ow_write_bit(bool bit)
{
    uint32_t ints = save_and_disable_interrupts();
    ow_low();
    if (bit) {
        busy_wait_us(6);
        ow_release();
        busy_wait_us(64);
    } else {
        busy_wait_us(60);
        ow_release();
        busy_wait_us(10);
    }
    restore_interrupts(ints);
}

static bool ow_read_bit(void)
{
    uint32_t ints = save_and_disable_interrupts();
    ow_low();
    busy_wait_us(3);
    ow_release();
    busy_wait_us(10);
    bool bit = gpio_get(DS18B20_PIN);
    busy_wait_us(55);
    restore_interrupts(ints);
    return bit;
}

static void ow_write_byte(uint8_t byte)
{
    for (int i = 0; i < 8; i++) {
        ow_write_bit(byte & 0x01);
        byte >>= 1;
    }
}

static uint8_t ow_read_byte(void)
{
    uint8_t byte = 0;
    for (int i = 0; i < 8; i++) {
        byte >>= 1;
        if (ow_read_bit()) {
            byte |= 0x80;
        }
    }
    return byte;
}

static uint8_t ds18b20_crc8(const uint8_t *data, int len)
{
    uint8_t crc = 0;
    for (int i = 0; i < len; i++) {
        uint8_t byte = data[i];
        for (int j = 0; j < 8; j++) {
            uint8_t mix = (crc ^ byte) & 0x01;
            crc >>= 1;
            if (mix) {
                crc ^= 0x8C;
            }
            byte >>= 1;
        }
    }
    return crc;
}

// Start a temperature conversion (returns false if no sensor responds)
static bool ds18b20_start_conversion(void)
{
    if (!ds18b20_reset()) {
        return false;
    }
    ow_write_byte(0xCC); // Skip ROM
    ow_write_byte(0x44); // Convert T
    return true;
}

// Read scratchpad and convert raw value to hundredths of a degree Celsius
static bool ds18b20_read_temperature(int32_t *centi_out)
{
    if (!ds18b20_reset()) {
        return false;
    }
    ow_write_byte(0xCC); // Skip ROM
    ow_write_byte(0xBE); // Read Scratchpad

    uint8_t sp[9];
    for (int i = 0; i < 9; i++) {
        sp[i] = ow_read_byte();
    }

    if (ds18b20_crc8(sp, 8) != sp[8]) {
        return false;
    }

    int16_t raw = (int16_t)((sp[1] << 8) | sp[0]);
    // raw is in 1/16 degree Celsius units
    int32_t tc = raw * 100 / 16;
    *centi_out = tc;
    return true;
}

static void ds18b20_init(void)
{
    gpio_init(DS18B20_PIN);
    gpio_set_dir(DS18B20_PIN, GPIO_IN);
    gpio_pull_up(DS18B20_PIN);
}

static void format_temp(char *buf, size_t len)
{
    int32_t tc = temp_centi;
    if (tc == TEMP_INVALID) {
        snprintf(buf, len, "--");
        return;
    }
    const char *sign = tc < 0 ? "-" : "";
    uint32_t a = tc < 0 ? (uint32_t)(-tc) : (uint32_t)tc;
    snprintf(buf, len, "%s%lu.%02lu", sign,
             (unsigned long)(a / 100), (unsigned long)(a % 100));
}

// ---------------------------------------------------------------------------
// SSD1306 128x32 OLED (I2C)
// ---------------------------------------------------------------------------

// 5x7 font for ASCII 0x20..0x7E, one byte per column, bit 0 = top row
static const uint8_t font5x7[][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, // space
    {0x00, 0x00, 0x5F, 0x00, 0x00}, // !
    {0x00, 0x07, 0x00, 0x07, 0x00}, // "
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, // #
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, // $
    {0x23, 0x13, 0x08, 0x64, 0x62}, // %
    {0x36, 0x49, 0x55, 0x22, 0x50}, // &
    {0x00, 0x05, 0x03, 0x00, 0x00}, // '
    {0x00, 0x1C, 0x22, 0x41, 0x00}, // (
    {0x00, 0x41, 0x22, 0x1C, 0x00}, // )
    {0x14, 0x08, 0x3E, 0x08, 0x14}, // *
    {0x08, 0x08, 0x3E, 0x08, 0x08}, // +
    {0x00, 0x50, 0x30, 0x00, 0x00}, // ,
    {0x08, 0x08, 0x08, 0x08, 0x08}, // -
    {0x00, 0x60, 0x60, 0x00, 0x00}, // .
    {0x20, 0x10, 0x08, 0x04, 0x02}, // /
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // 0
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // 1
    {0x42, 0x61, 0x51, 0x49, 0x46}, // 2
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // 3
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // 4
    {0x27, 0x45, 0x45, 0x45, 0x39}, // 5
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // 6
    {0x01, 0x71, 0x09, 0x05, 0x03}, // 7
    {0x36, 0x49, 0x49, 0x49, 0x36}, // 8
    {0x06, 0x49, 0x49, 0x29, 0x1E}, // 9
    {0x00, 0x36, 0x36, 0x00, 0x00}, // :
    {0x00, 0x56, 0x36, 0x00, 0x00}, // ;
    {0x00, 0x08, 0x14, 0x22, 0x41}, // <
    {0x14, 0x14, 0x14, 0x14, 0x14}, // =
    {0x41, 0x22, 0x14, 0x08, 0x00}, // >
    {0x02, 0x01, 0x51, 0x09, 0x06}, // ?
    {0x32, 0x49, 0x79, 0x41, 0x3E}, // @
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // A
    {0x7F, 0x49, 0x49, 0x49, 0x36}, // B
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // C
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, // D
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // E
    {0x7F, 0x09, 0x09, 0x09, 0x01}, // F
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, // G
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // H
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // I
    {0x20, 0x40, 0x41, 0x3F, 0x01}, // J
    {0x7F, 0x08, 0x14, 0x22, 0x41}, // K
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // L
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, // M
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // N
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // O
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // P
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, // Q
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // R
    {0x46, 0x49, 0x49, 0x49, 0x31}, // S
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // T
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, // U
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // V
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, // W
    {0x63, 0x14, 0x08, 0x14, 0x63}, // X
    {0x07, 0x08, 0x70, 0x08, 0x07}, // Y
    {0x61, 0x51, 0x49, 0x45, 0x43}, // Z
    {0x00, 0x7F, 0x41, 0x41, 0x00}, // [
    {0x02, 0x04, 0x08, 0x10, 0x20}, // backslash
    {0x00, 0x41, 0x41, 0x7F, 0x00}, // ]
    {0x04, 0x02, 0x01, 0x02, 0x04}, // ^
    {0x40, 0x40, 0x40, 0x40, 0x40}, // _
    {0x00, 0x01, 0x02, 0x04, 0x00}, // `
    {0x20, 0x54, 0x54, 0x54, 0x78}, // a
    {0x7F, 0x48, 0x44, 0x44, 0x38}, // b
    {0x38, 0x44, 0x44, 0x44, 0x20}, // c
    {0x38, 0x44, 0x44, 0x48, 0x7F}, // d
    {0x38, 0x54, 0x54, 0x54, 0x18}, // e
    {0x08, 0x7E, 0x09, 0x01, 0x02}, // f
    {0x0C, 0x52, 0x52, 0x52, 0x3E}, // g
    {0x7F, 0x08, 0x04, 0x04, 0x78}, // h
    {0x00, 0x44, 0x7D, 0x40, 0x00}, // i
    {0x20, 0x40, 0x44, 0x3D, 0x00}, // j
    {0x7F, 0x10, 0x28, 0x44, 0x00}, // k
    {0x00, 0x41, 0x7F, 0x40, 0x00}, // l
    {0x7C, 0x04, 0x18, 0x04, 0x78}, // m
    {0x7C, 0x08, 0x04, 0x04, 0x78}, // n
    {0x38, 0x44, 0x44, 0x44, 0x38}, // o
    {0x7C, 0x14, 0x14, 0x14, 0x08}, // p
    {0x08, 0x14, 0x14, 0x18, 0x7C}, // q
    {0x7C, 0x08, 0x04, 0x04, 0x08}, // r
    {0x48, 0x54, 0x54, 0x54, 0x20}, // s
    {0x04, 0x3F, 0x44, 0x40, 0x20}, // t
    {0x3C, 0x40, 0x40, 0x20, 0x7C}, // u
    {0x1C, 0x20, 0x40, 0x20, 0x1C}, // v
    {0x3C, 0x40, 0x30, 0x40, 0x3C}, // w
    {0x44, 0x28, 0x10, 0x28, 0x44}, // x
    {0x0C, 0x50, 0x50, 0x50, 0x3C}, // y
    {0x44, 0x64, 0x54, 0x4C, 0x44}, // z
    {0x00, 0x08, 0x36, 0x41, 0x00}, // {
    {0x00, 0x00, 0x7F, 0x00, 0x00}, // |
    {0x00, 0x41, 0x36, 0x08, 0x00}, // }
    {0x08, 0x08, 0x2A, 0x1C, 0x08}, // ~
};

// Degree symbol glyph (used with character 0x7F)
static const uint8_t degree_glyph[5] = {0x00, 0x06, 0x09, 0x09, 0x06};

static uint8_t oled_fb[OLED_PAGES][OLED_WIDTH];
static bool oled_present = false;
static uint8_t oled_addr = OLED_I2C_ADDR;

static void oled_bus_init(void)
{
    // 100 kHz is more tolerant of wiring/pull-ups than 400 kHz
    i2c_init(OLED_I2C_PORT, 100 * 1000);
    gpio_set_function(OLED_I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(OLED_I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(OLED_I2C_SDA);
    gpio_pull_up(OLED_I2C_SCL);
}

static bool oled_probe(uint8_t addr)
{
    // Sending a command to turn the display off; ACK tells us it's there
    uint8_t cmd[2] = {0x00, 0xAE};
    return i2c_write_timeout_us(OLED_I2C_PORT, addr, cmd, sizeof(cmd),
                                false, 10000) == (int)sizeof(cmd);
}

static bool oled_write(const uint8_t *data, size_t len)
{
    if (!oled_present) {
        return false;
    }
    int ret = i2c_write_timeout_us(OLED_I2C_PORT, oled_addr, data, len,
                                   false, 50000);
    if (ret != (int)len) {
        oled_present = false;
        return false;
    }
    return true;
}

static void oled_flush(void)
{
    if (!oled_present) {
        return;
    }

    static uint8_t buf[1 + OLED_WIDTH];
    buf[0] = 0x40; // data stream

    for (int page = 0; page < OLED_PAGES; page++) {
        uint8_t cmds[4] = {
            0x00,
            (uint8_t)(0xB0 | page),                        // page start address
            (uint8_t)((OLED_COL_OFFSET & 0x0F) | 0x00),    // lower column start
            (uint8_t)((OLED_COL_OFFSET >> 4) | 0x10)       // higher column start
        };
        if (!oled_write(cmds, sizeof(cmds))) {
            return;
        }
        memcpy(&buf[1], oled_fb[page], OLED_WIDTH);
        if (!oled_write(buf, sizeof(buf))) {
            return;
        }
    }
}

// Detect the OLED address (0x3C or 0x3D) and initialise it.
// Returns true if the display was found and configured.
static bool oled_init(void)
{
    static const uint8_t candidates[] = {OLED_I2C_ADDR, 0x3C, 0x3D};

    oled_present = false;
    for (size_t i = 0; i < sizeof(candidates); i++) {
        uint8_t addr = candidates[i];
        bool duplicate = false;
        for (size_t j = 0; j < i; j++) {
            if (candidates[j] == addr) {
                duplicate = true;
                break;
            }
        }
        if (duplicate) {
            continue;
        }
        if (oled_probe(addr)) {
            oled_addr = addr;
            oled_present = true;
            break;
        }
    }

    if (!oled_present) {
        return false;
    }

    sleep_ms(100);

    static const uint8_t init_cmds[] = {
        0xAE,       // Display off
        0xD5, 0x80, // Clock divide ratio
        0xA8, 0x1F, // Multiplex ratio: 32 rows
        0xD3, 0x00, // Display offset
        0x40,       // Start line 0
        0x8D, 0x14, // Charge pump enable
        0x20, 0x02, // Page addressing mode
        0xA1,       // Segment remap
        0xC8,       // COM scan direction remapped
        0xDA, 0x02, // COM pins for 128x32
        0x81, 0x8F, // Contrast
        0xD9, 0xF1, // Pre-charge period
        0xDB, 0x40, // VCOMH deselect level
        0xA4,       // Resume from RAM
        0xA6,       // Normal display
        0x2E,       // Deactivate scroll
        0xAF        // Display on
    };

    uint8_t buf[1 + sizeof(init_cmds)];
    buf[0] = 0x00; // command stream
    memcpy(&buf[1], init_cmds, sizeof(init_cmds));
    if (!oled_write(buf, sizeof(buf))) {
        return false;
    }

    memset(oled_fb, 0, sizeof(oled_fb));
    oled_flush();
    return oled_present;
}

static void oled_draw_char(int x, int page, char c)
{
    if (page < 0 || page >= OLED_PAGES) {
        return;
    }
    if (x < 0 || x > OLED_WIDTH - 5) {
        return;
    }

    const uint8_t *glyph;
    if (c == 0x7F) {
        glyph = degree_glyph;
    } else {
        uint8_t idx = (uint8_t)c;
        if (idx < 0x20 || idx > 0x7E) {
            idx = '?';
        }
        glyph = font5x7[idx - 0x20];
    }

    for (int i = 0; i < 5; i++) {
        oled_fb[page][x + i] = glyph[i];
    }
}

static void oled_draw_text(int x, int page, const char *s)
{
    while (*s && x <= OLED_WIDTH - 5) {
        oled_draw_char(x, page, *s++);
        x += 6;
    }
}

// ---------------------------------------------------------------------------
// HTTP server
// ---------------------------------------------------------------------------

static const char HTTP_HEADER_HTML[] =
    "HTTP/1.1 200 OK\r\n"
    "Content-Type: text/html; charset=utf-8\r\n"
    "Connection: close\r\n"
    "\r\n";

static const char HTTP_HEADER_TEXT[] =
    "HTTP/1.1 200 OK\r\n"
    "Content-Type: text/plain; charset=utf-8\r\n"
    "Connection: close\r\n"
    "\r\n";

static const char HTTP_HEADER_404[] =
    "HTTP/1.1 404 Not Found\r\n"
    "Connection: close\r\n"
    "\r\n";

static const char INDEX_HTML[] =
    "<!DOCTYPE html>\n"
    "<html>\n"
    "<head>\n"
    "<meta charset=\"utf-8\">\n"
    "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n"
    "<title>Pico W Light</title>\n"
    "</head>\n"
    "<body style=\"font-family: sans-serif; text-align: center; padding-top: 2em;\">\n"
    "<h1>Pico W Light</h1>\n"
    "<p>Temperature: <span id=\"temp\">--</span> &deg;C</p>\n"
    "<form action=\"/on\" method=\"get\">"
    "<button style=\"font-size:1.5em; padding:0.5em 1.5em; margin:0.5em;\">ON</button>"
    "</form>\n"
    "<form action=\"/off\" method=\"get\">"
    "<button style=\"font-size:1.5em; padding:0.5em 1.5em; margin:0.5em;\">OFF</button>"
    "</form>\n"
    "<script>\n"
    "setInterval(function(){\n"
    "  fetch('/temp').then(function(r){return r.text();})"
    ".then(function(t){document.getElementById('temp').textContent=t;});\n"
    "}, 2000);\n"
    "</script>\n"
    "</body>\n"
    "</html>\n";

static void http_err(void *arg, err_t err)
{
    (void)arg;
    (void)err;
}

static void send_response(struct tcp_pcb *pcb, const char *header, const char *body)
{
    tcp_write(pcb, header, strlen(header), TCP_WRITE_FLAG_COPY);
    if (body) {
        tcp_write(pcb, body, strlen(body), TCP_WRITE_FLAG_COPY);
    }
    tcp_output(pcb);
    tcp_close(pcb);
}

static err_t http_recv(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err)
{
    (void)arg;
    (void)err;

    if (!p) {
        // Connection closed by client
        tcp_close(tpcb);
        return ERR_OK;
    }

    tcp_recved(tpcb, p->tot_len);

    char req[128];
    u16_t len = p->tot_len < sizeof(req) - 1 ? p->tot_len : sizeof(req) - 1;
    pbuf_copy_partial(p, req, len, 0);
    req[len] = '\0';
    pbuf_free(p);

    if (strncmp(req, "GET /on", 7) == 0) {
        led_on = true;
    } else if (strncmp(req, "GET /off", 8) == 0) {
        led_on = false;
    } else if (strncmp(req, "GET /temp", 9) == 0) {
        char temp_buf[16];
        format_temp(temp_buf, sizeof(temp_buf));
        send_response(tpcb, HTTP_HEADER_TEXT, temp_buf);
        return ERR_OK;
    } else if (strncmp(req, "GET /favicon.ico", 16) == 0) {
        send_response(tpcb, HTTP_HEADER_404, NULL);
        return ERR_OK;
    }

    send_response(tpcb, HTTP_HEADER_HTML, INDEX_HTML);
    return ERR_OK;
}

static err_t http_accept(void *arg, struct tcp_pcb *newpcb, err_t err)
{
    (void)arg;

    if (err != ERR_OK || !newpcb) {
        return ERR_VAL;
    }

    tcp_recv(newpcb, http_recv);
    tcp_err(newpcb, http_err);
    return ERR_OK;
}

static void http_server_init(void)
{
    cyw43_arch_lwip_begin();

    struct tcp_pcb *pcb = tcp_new();
    if (!pcb) {
        printf("Failed to create HTTP server\n");
        cyw43_arch_lwip_end();
        return;
    }

    err_t err = tcp_bind(pcb, IP_ADDR_ANY, 80);
    if (err != ERR_OK) {
        printf("Failed to bind HTTP server\n");
        tcp_close(pcb);
        cyw43_arch_lwip_end();
        return;
    }

    pcb = tcp_listen_with_backlog(pcb, 1);
    if (!pcb) {
        printf("Failed to listen on HTTP port\n");
        cyw43_arch_lwip_end();
        return;
    }

    tcp_accept(pcb, http_accept);
    cyw43_arch_lwip_end();
}

static void get_ip_str(char *buf, size_t len)
{
    cyw43_arch_lwip_begin();
    const ip4_addr_t *ip = netif_ip4_addr(&cyw43_state.netif[CYW43_ITF_STA]);
    snprintf(buf, len, "%s", ip4addr_ntoa(ip));
    cyw43_arch_lwip_end();
}

int main()
{
    stdio_init_all();

    // Initialise sensor and OLED early so the display works even if Wi-Fi is slow
    ds18b20_init();
    oled_bus_init();
    bool oled_ok = oled_init();
    if (!oled_ok) {
        printf("OLED not found on I2C (SDA=%d SCL=%d)\n",
               OLED_I2C_SDA, OLED_I2C_SCL);
    } else {
        memset(oled_fb, 0, sizeof(oled_fb));
        oled_draw_text(0, 1, "Connecting...");
        oled_flush();
    }

    if (cyw43_arch_init()) {
        printf("Wi-Fi init failed\n");
        return -1;
    }

    cyw43_arch_enable_sta_mode();

    if (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD,
                                           CYW43_AUTH_WPA2_AES_PSK, 30000)) {
        printf("Failed to connect to Wi-Fi\n");
        return -1;
    }

    // Wait for DHCP to assign an IPv4 address
    struct netif *netif = &cyw43_state.netif[CYW43_ITF_STA];
    char ip_str[16];
    while (true) {
        bool has_ip;
        cyw43_arch_lwip_begin();
        const ip4_addr_t *ip = netif_ip4_addr(netif);
        has_ip = ip->addr != 0;
        if (has_ip) {
            snprintf(ip_str, sizeof(ip_str), "%s", ip4addr_ntoa(ip));
        }
        cyw43_arch_lwip_end();

        if (has_ip) {
            snprintf(current_ip, sizeof(current_ip), "%s", ip_str);
            break;
        }
        sleep_ms(100);
    }

    // Start the HTTP server
    http_server_init();

    // LED starts off
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
    bool last_led_on = false;

    absolute_time_t next_print = make_timeout_time_ms(0);
    absolute_time_t next_convert = make_timeout_time_ms(0);
    absolute_time_t next_display = make_timeout_time_ms(1000);
    absolute_time_t next_oled_retry = make_timeout_time_ms(5000);
    absolute_time_t conversion_done = 0;
    bool conversion_pending = false;

    while (true) {
        // Retry OLED detection every 5 seconds until it is found
        if (!oled_present && time_reached(next_oled_retry)) {
            next_oled_retry = make_timeout_time_ms(5000);
            if (oled_init()) {
                printf("OLED detected at 0x%02X\n", oled_addr);
            }
        }

        // Apply requested LED state
        if (led_on != last_led_on) {
            last_led_on = led_on;
            cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, last_led_on);
        }

        // Print IP address every 2 seconds
        if (time_reached(next_print)) {
            next_print = make_timeout_time_ms(2000);
            get_ip_str(current_ip, sizeof(current_ip));
            printf("IP address: %s\n", current_ip);
        }

        // Refresh OLED display (IP + temperature) every second
        if (time_reached(next_display)) {
            next_display = make_timeout_time_ms(1000);
            char temp_buf[16];
            char line[24];
            format_temp(temp_buf, sizeof(temp_buf));
            memset(oled_fb, 0, sizeof(oled_fb));

            snprintf(line, sizeof(line), "IP: %s", current_ip);
            oled_draw_text(0, 1, line);

            if (temp_centi == TEMP_INVALID) {
                snprintf(line, sizeof(line), "Temp: --");
            } else {
                snprintf(line, sizeof(line), "Temp: %s\x7F" "C", temp_buf);
            }
            oled_draw_text(0, 2, line);
            oled_flush();
        }

        // DS18B20: start conversion every second, read 750 ms later
        if (!conversion_pending && time_reached(next_convert)) {
            if (ds18b20_start_conversion()) {
                conversion_pending = true;
                conversion_done = make_timeout_time_ms(750);
            } else {
                temp_centi = TEMP_INVALID;
                next_convert = make_timeout_time_ms(1000);
            }
        }
        if (conversion_pending && time_reached(conversion_done)) {
            conversion_pending = false;
            int32_t tc;
            if (ds18b20_read_temperature(&tc)) {
                temp_centi = tc;
            } else {
                temp_centi = TEMP_INVALID;
            }
            next_convert = make_timeout_time_ms(1000);
        }

        sleep_ms(50);
    }
}
