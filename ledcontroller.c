/*
 * ledcontroller.c
 * HTTP-gestuurde WS2812B LED-ring + SSD1306 OLED op Raspberry Pi 3B+
 * SSD1306-driver geport van werkende Pico-implementatie (Sem Romein)
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <signal.h>
#include <unistd.h>
#include <fcntl.h>
#include <ctype.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <linux/spi/spidev.h>
#include <microhttpd.h>
#include <ws2811.h>
#include <gpiod.h>

/* ------------------------------------------------------------------ */
/*  Configuratie                                                        */
/* ------------------------------------------------------------------ */
#define LED_COUNT       7
#define LED_GPIO        18
#define LED_FREQ        800000
#define LED_DMA         5
#define LED_STRIP_TYPE  WS2811_STRIP_GRB
#define LED_BRIGHTNESS  64

#define OLED_SPI_DEV    "/dev/spidev0.0"
#define OLED_SPI_SPEED  500000
#define OLED_DC_GPIO    24
#define OLED_RST_GPIO   25
#define OLED_WIDTH      128
#define OLED_HEIGHT     32

#define HTTP_PORT       8080

/* Tekstschaal: 2 = 10x14px per karakter, past ~10 letters op 128px  */
#define TEKST_SCHAAL    2
/* Breedte per karakter op schaal 2: (5+1)*2 = 12px                  */
#define CHAR_BREEDTE    ((5 + 1) * TEKST_SCHAAL)
/* Hoogte per karakter op schaal 2: 7*2 = 14px                       */
#define CHAR_HOOGTE     (7 * TEKST_SCHAAL)
/* Verticaal midden: (32 - 14) / 2 = 9                               */
#define TEKST_Y         ((OLED_HEIGHT - CHAR_HOOGTE) / 2)

/* ------------------------------------------------------------------ */
/*  Kleurdefinities                                                     */
/* ------------------------------------------------------------------ */
typedef struct { const char *naam; uint32_t kleur; } kleur_t;
static const kleur_t kleuren[] = {
    { "rood",  0x00FF0000 },
    { "groen", 0x0000FF00 },
    { "blauw", 0x000000FF },
    { "wit",   0x00FFFFFF },
    { "uit",   0x00000000 },
};
#define AANTAL_KLEUREN (sizeof(kleuren) / sizeof(kleuren[0]))

/* ------------------------------------------------------------------ */
/*  LED-ring globals                                                    */
/* ------------------------------------------------------------------ */
static ws2811_t ledstring = {
    .freq = LED_FREQ, .dmanum = LED_DMA,
    .channel = {
        [0] = { .gpionum = LED_GPIO, .invert = 0, .count = LED_COUNT,
                .strip_type = LED_STRIP_TYPE, .brightness = LED_BRIGHTNESS },
        [1] = { .gpionum = 0, .invert = 0, .count = 0, .brightness = 0 },
    },
};

/* ------------------------------------------------------------------ */
/*  OLED globals                                                        */
/* ------------------------------------------------------------------ */
#define OLED_BUF_SIZE  (OLED_WIDTH * (OLED_HEIGHT / 8))
static uint8_t oled_buf[OLED_BUF_SIZE];
static int     oled_ok      = 0;
static int     oled_spi_fd  = -1;
static struct gpiod_chip *oled_chip = NULL;
static struct gpiod_line *oled_dc   = NULL;
static struct gpiod_line *oled_rst  = NULL;

/* ------------------------------------------------------------------ */
/*  5x7 font (uit Pico-implementatie)                                  */
/* ------------------------------------------------------------------ */
static const uint8_t font5x7[96][5] = {
    {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},
    {0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},
    {0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},
    {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},
    {0x08,0x2A,0x1C,0x2A,0x08},{0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},
    {0x00,0x60,0x60,0x00,0x00},{0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},
    {0x00,0x36,0x36,0x00,0x00},{0x00,0x56,0x36,0x00,0x00},
    {0x00,0x08,0x14,0x22,0x41},{0x14,0x14,0x14,0x14,0x14},
    {0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},
    {0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},
    {0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},
    {0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},
    {0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x0C,0x02,0x7F},
    {0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},
    {0x7F,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63},{0x03,0x04,0x78,0x04,0x03},
    {0x61,0x51,0x49,0x45,0x43},{0x00,0x00,0x7F,0x41,0x41},
    {0x02,0x04,0x08,0x10,0x20},{0x41,0x41,0x7F,0x00,0x00},
    {0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40},
    {0x00,0x01,0x02,0x04,0x00},{0x20,0x54,0x54,0x54,0x78},
    {0x7F,0x48,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x20},
    {0x38,0x44,0x44,0x48,0x7F},{0x38,0x54,0x54,0x54,0x18},
    {0x08,0x7E,0x09,0x01,0x02},{0x0C,0x52,0x52,0x52,0x3E},
    {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},
    {0x20,0x40,0x44,0x3D,0x00},{0x7F,0x10,0x28,0x44,0x00},
    {0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x18,0x04,0x78},
    {0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},
    {0x7C,0x14,0x14,0x14,0x08},{0x08,0x14,0x14,0x18,0x7C},
    {0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x20},
    {0x04,0x3F,0x44,0x40,0x20},{0x3C,0x40,0x40,0x20,0x7C},
    {0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},
    {0x44,0x28,0x10,0x28,0x44},{0x0C,0x50,0x50,0x50,0x3C},
    {0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},
    {0x00,0x00,0x7F,0x00,0x00},{0x00,0x41,0x36,0x08,0x00},
    {0x08,0x08,0x2A,0x1C,0x08},{0x08,0x1C,0x2A,0x08,0x08},
};

/* ------------------------------------------------------------------ */
/*  OLED — low-level SPI                                               */
/* ------------------------------------------------------------------ */
static void oled_spi_send(const uint8_t *data, size_t len)
{
    struct spi_ioc_transfer tr = {
        .tx_buf = (unsigned long)data, .rx_buf = 0,
        .len = (uint32_t)len, .speed_hz = OLED_SPI_SPEED,
        .bits_per_word = 8, .delay_usecs = 0,
    };
    ioctl(oled_spi_fd, SPI_IOC_MESSAGE(1), &tr);
}

static void oled_send_cmds(const uint8_t *cmds, size_t n)
{
    gpiod_line_set_value(oled_dc, 0);
    usleep(100);
    oled_spi_send(cmds, n);
}

static void oled_send_data(const uint8_t *data, size_t n)
{
    gpiod_line_set_value(oled_dc, 1);
    usleep(100);
    oled_spi_send(data, n);
}

/* ------------------------------------------------------------------ */
/*  OLED — init                                                        */
/* ------------------------------------------------------------------ */
static int oled_init(void)
{
    oled_spi_fd = open(OLED_SPI_DEV, O_RDWR);
    if (oled_spi_fd < 0) { perror("oled: spi open"); return -1; }
    uint8_t mode = SPI_MODE_0, bits = 8;
    uint32_t speed = OLED_SPI_SPEED;
    ioctl(oled_spi_fd, SPI_IOC_WR_MODE,          &mode);
    ioctl(oled_spi_fd, SPI_IOC_WR_BITS_PER_WORD, &bits);
    ioctl(oled_spi_fd, SPI_IOC_WR_MAX_SPEED_HZ,  &speed);

    oled_chip = gpiod_chip_open("/dev/gpiochip0");
    if (!oled_chip) { perror("oled: gpiochip"); return -1; }
    oled_dc  = gpiod_chip_get_line(oled_chip, OLED_DC_GPIO);
    oled_rst = gpiod_chip_get_line(oled_chip, OLED_RST_GPIO);
    if (!oled_dc || !oled_rst) {
        fprintf(stderr, "oled: get_line errno=%d: %s\n",
                errno, strerror(errno));
        return -1;
    }
    if (gpiod_line_request_output(oled_dc,  "oled-dc",  1) < 0 ||
        gpiod_line_request_output(oled_rst, "oled-rst", 1) < 0) {
        perror("oled: gpio request"); return -1;
    }

    /* Hardware reset */
    gpiod_line_set_value(oled_rst, 1); usleep(1000);
    gpiod_line_set_value(oled_rst, 0); usleep(10000);
    gpiod_line_set_value(oled_rst, 1); usleep(1000);

    /* Init-sequentie als één blok — CS blijft laag gedurende hele init */
    static const uint8_t init[] = {
        0xAE,               /* display off                            */
        0xD5, 0x80,         /* clock div                              */
        0xA8, 0x1F,         /* multiplex = 31 (32 lijnen)             */
        0xD3, 0x00,         /* display offset = 0                     */
        0x40,               /* start line = 0                         */
        0x8D, 0x14,         /* charge pump aan                        */
        0x20, 0x00,         /* memory mode: horizontal                */
        0xA1,               /* segment remap                          */
        0xC8,               /* COM scan dec                           */
        0xDA, 0x02,         /* COM pins sequential voor 128x32        */
        0x81, 0xFF,         /* contrast maximaal                      */
        0xD9, 0xF1,         /* precharge                              */
        0xDB, 0x40,         /* vcomdetect hoog voor extra helderheid  */
        0xA4,               /* display resume                         */
        0xA6,               /* normal display                         */
        0x2E,               /* deactivate scroll                      */
        0xAF,               /* display ON                             */
    };
    oled_send_cmds(init, sizeof(init));
    usleep(10000);

    memset(oled_buf, 0, sizeof(oled_buf));
    oled_ok = 1;
    return 0;
}

/* ------------------------------------------------------------------ */
/*  OLED — buffer naar scherm                                          */
/* ------------------------------------------------------------------ */
static void oled_flush(void)
{
    static const uint8_t addr[] = {
        0x22, 0x00, 0x03,   /* pagina 0..3  */
        0x21, 0x00, 0x7F,   /* kolom 0..127 */
    };
    oled_send_cmds(addr, sizeof(addr));
    oled_send_data(oled_buf, sizeof(oled_buf));
}

/* ------------------------------------------------------------------ */
/*  OLED — pixel, karakter (geschaald), string                        */
/* ------------------------------------------------------------------ */
static void oled_pixel(int x, int y, int aan)
{
    if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) return;
    if (aan) oled_buf[x + (y/8)*OLED_WIDTH] |=  (1 << (y&7));
    else     oled_buf[x + (y/8)*OLED_WIDTH] &= ~(1 << (y&7));
}

/* Teken één karakter geschaald — elke fontpixel wordt schaal×schaal blok */
static void oled_char_geschaald(int x, int y, char c, int schaal)
{
    if (c < 32 || c > 127) return;
    const uint8_t *bm = font5x7[(uint8_t)(c - 32)];
    for (int i = 0; i < 5; i++) {
        uint8_t col = bm[i];
        for (int j = 0; j < 7; j++) {
            if (col & (1 << j)) {
                for (int dx = 0; dx < schaal; dx++)
                    for (int dy = 0; dy < schaal; dy++)
                        oled_pixel(x + i*schaal + dx,
                                   y + j*schaal + dy, 1);
            }
        }
    }
}

/* Teken een string geschaald, horizontaal gecentreerd op het scherm */
static void oled_string_gecentreerd(const char *str, int y, int schaal)
{
    int len      = (int)strlen(str);
    int totaal_w = len * (5 + 1) * schaal - schaal; /* -schaal: geen spatie na laatste */
    int x        = (OLED_WIDTH - totaal_w) / 2;
    if (x < 0) x = 0;
    while (*str) {
        oled_char_geschaald(x, y, *str++, schaal);
        x += (5 + 1) * schaal;
        if (x >= OLED_WIDTH) break;
    }
}

/* ------------------------------------------------------------------ */
/*  OLED — toon kleurnaam gecentreerd                                  */
/* ------------------------------------------------------------------ */
static void oled_toon_kleur(const char *naam)
{
    if (!oled_ok) return;
    char buf[32];
    strncpy(buf, naam, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    for (int i = 0; buf[i]; i++)
        buf[i] = (char)toupper((unsigned char)buf[i]);

    memset(oled_buf, 0, sizeof(oled_buf));
    oled_string_gecentreerd(buf, TEKST_Y, TEKST_SCHAAL);
    oled_flush();
}

/* ------------------------------------------------------------------ */
/*  OLED — cleanup                                                      */
/* ------------------------------------------------------------------ */
static void oled_cleanup(void)
{
    if (!oled_ok) return;
    memset(oled_buf, 0, sizeof(oled_buf));
    oled_flush();
    if (oled_dc)   { gpiod_line_release(oled_dc);  oled_dc   = NULL; }
    if (oled_rst)  { gpiod_line_release(oled_rst); oled_rst  = NULL; }
    if (oled_chip) { gpiod_chip_close(oled_chip);  oled_chip = NULL; }
    if (oled_spi_fd >= 0) { close(oled_spi_fd); oled_spi_fd = -1; }
    oled_ok = 0;
}

/* ------------------------------------------------------------------ */
/*  LED-ring                                                            */
/* ------------------------------------------------------------------ */
static int leds_init(void)
{
    ws2811_return_t ret = ws2811_init(&ledstring);
    if (ret != WS2811_SUCCESS) {
        fprintf(stderr, "ws2811_init mislukt: %s\n",
                ws2811_get_return_t_str(ret));
        return -1;
    }
    return 0;
}

static void leds_set_kleur(uint32_t kleur)
{
    for (int i = 0; i < LED_COUNT; i++)
        ledstring.channel[0].leds[i] = kleur;
    ws2811_render(&ledstring);
}

static void leds_cleanup(void)
{
    leds_set_kleur(0x00000000);
    ws2811_fini(&ledstring);
}

/* ------------------------------------------------------------------ */
/*  HTML                                                                */
/* ------------------------------------------------------------------ */
static char *maak_html_pagina(const char *actieve_kleur)
{
    static const char html_top[] =
        "<!DOCTYPE html><html lang='nl'><head>"
        "<meta charset='UTF-8'>"
        "<meta name='viewport' content='width=device-width, initial-scale=1'>"
        "<title>LED Controller</title>"
        "<style>"
        "  body{font-family:monospace;background:#111;color:#eee;"
        "       display:flex;flex-direction:column;align-items:center;"
        "       justify-content:center;height:100vh;margin:0}"
        "  h1{letter-spacing:4px;font-size:1.4rem;margin-bottom:2rem}"
        "  .knoppen{display:flex;gap:1rem;flex-wrap:wrap;"
        "           justify-content:center}"
        "  a{display:inline-block;padding:.8rem 1.6rem;border-radius:6px;"
        "    text-decoration:none;font-weight:bold;font-size:1rem;"
        "    letter-spacing:2px;transition:opacity .15s}"
        "  a:hover{opacity:.75}"
        "  .actief{outline:3px solid #fff;outline-offset:3px}"
        "  .rood{background:#c0392b;color:#fff}"
        "  .groen{background:#27ae60;color:#fff}"
        "  .blauw{background:#2980b9;color:#fff}"
        "  .wit{background:#ecf0f1;color:#111}"
        "  .uit{background:#333;color:#aaa;border:1px solid #555}"
        "  .status{margin-top:2rem;font-size:.85rem;color:#888}"
        "</style></head><body>"
        "<h1>&#9679; LED CONTROLLER</h1>"
        "<div class='knoppen'>";
    static const char html_bot[] =
        "</div><p class='status'>Raspberry Pi 3B+ &mdash; poort 8080</p>"
        "</body></html>";

    char knoppen[2048] = {0};
    for (size_t i = 0; i < AANTAL_KLEUREN; i++) {
        const char *n = kleuren[i].naam;
        char knop[256];
        int actief = (actieve_kleur && strcmp(actieve_kleur, n) == 0);
        snprintf(knop, sizeof(knop),
                 "<a href='/%s' class='%s%s'>%s</a>",
                 n, n, actief ? " actief" : "", n);
        strncat(knoppen, knop, sizeof(knoppen) - strlen(knoppen) - 1);
    }
    size_t len = strlen(html_top) + strlen(knoppen) + strlen(html_bot) + 1;
    char *pagina = malloc(len);
    if (!pagina) return NULL;
    snprintf(pagina, len, "%s%s%s", html_top, knoppen, html_bot);
    return pagina;
}

/* ------------------------------------------------------------------ */
/*  HTTP                                                                */
/* ------------------------------------------------------------------ */
static struct MHD_Daemon *daemon_handle = NULL;
static volatile int       draai        = 1;
static char               huidige_kleur[32] = "uit";

static enum MHD_Result verwerk_request(
    void *cls, struct MHD_Connection *verbinding,
    const char *url, const char *methode,
    const char *versie, const char *upload_data,
    size_t *upload_data_size, void **con_cls)
{
    (void)cls; (void)versie; (void)upload_data;
    (void)upload_data_size; (void)con_cls;

    if (strcmp(methode, "GET") != 0) {
        struct MHD_Response *r = MHD_create_response_from_buffer(
            0, "", MHD_RESPMEM_PERSISTENT);
        enum MHD_Result ret = MHD_queue_response(verbinding,
            MHD_HTTP_METHOD_NOT_ALLOWED, r);
        MHD_destroy_response(r);
        return ret;
    }

    const char *pad = url;
    if (pad[0] == '/') pad++;
    if (strlen(pad) > 0) {
        for (size_t i = 0; i < AANTAL_KLEUREN; i++) {
            if (strcmp(pad, kleuren[i].naam) == 0) {
                leds_set_kleur(kleuren[i].kleur);
                oled_toon_kleur(kleuren[i].naam);
                strncpy(huidige_kleur, kleuren[i].naam,
                        sizeof(huidige_kleur) - 1);
                printf("[HTTP] %s (0x%08X)\n",
                       kleuren[i].naam, kleuren[i].kleur);
                break;
            }
        }
    }

    char *html = maak_html_pagina(huidige_kleur);
    if (!html) return MHD_NO;
    struct MHD_Response *resp = MHD_create_response_from_buffer(
        strlen(html), html, MHD_RESPMEM_MUST_FREE);
    MHD_add_response_header(resp, "Content-Type", "text/html; charset=UTF-8");
    enum MHD_Result ret = MHD_queue_response(verbinding, MHD_HTTP_OK, resp);
    MHD_destroy_response(resp);
    return ret;
}

static void stop_handler(int sig) { (void)sig; draai = 0; }

/* ------------------------------------------------------------------ */
/*  main                                                                */
/* ------------------------------------------------------------------ */
int main(void)
{
    printf("LED Controller opstarten...\n");
    signal(SIGINT, stop_handler);
    signal(SIGTERM, stop_handler);

    if (leds_init() != 0) {
        fprintf(stderr, "FOUT: LED-ring init mislukt\n");
        return 1;
    }
    printf("LED-ring OK (%d LEDs op GPIO%d)\n", LED_COUNT, LED_GPIO);
    leds_set_kleur(0x00000000);

    if (oled_init() != 0) {
        fprintf(stderr, "OLED: init mislukt — doorgaan zonder OLED\n");
    } else {
        /* Opstartboodschap gecentreerd */
        oled_string_gecentreerd("LED", 2, TEKST_SCHAAL);
        oled_string_gecentreerd("CTRL", 17, TEKST_SCHAAL);
        oled_flush();
        printf("OLED OK (D/C=GPIO%d, RST=GPIO%d)\n",
               OLED_DC_GPIO, OLED_RST_GPIO);
    }

    daemon_handle = MHD_start_daemon(
        MHD_USE_INTERNAL_POLLING_THREAD, HTTP_PORT,
        NULL, NULL, &verwerk_request, NULL, MHD_OPTION_END);
    if (!daemon_handle) {
        fprintf(stderr, "FOUT: HTTP server mislukt op poort %d\n", HTTP_PORT);
        oled_cleanup(); leds_cleanup(); return 1;
    }
    printf("HTTP server draait op poort %d\n", HTTP_PORT);
    printf("Open in browser: http://<pi-ip>:%d\n", HTTP_PORT);
    printf("Stop met Ctrl+C\n");

    while (draai) sleep(1);

    printf("\nAfsluiten...\n");
    MHD_stop_daemon(daemon_handle);
    oled_cleanup();
    leds_cleanup();
    printf("Klaar.\n");
    return 0;
}
