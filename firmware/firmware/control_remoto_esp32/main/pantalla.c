/*
 * Pantalla redonda GC9A01 (240x240, SPI) y touch CST816 (I2C) de la
 * ESP32-2424S012C, conectados a LVGL con esp_lvgl_port.
 *
 * Pines de la placa (no se cambian, están soldados):
 *   LCD:   SCLK 6, MOSI 7, CS 10, DC 2, luz de fondo 3
 *   Touch: SDA 4, SCL 5, INT 0, RST 1
 */
#include "pantalla.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_lcd_gc9a01.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_touch_cst816s.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "sdkconfig.h"

static const char *TAG = "pantalla";

#define LCD_HOST        SPI2_HOST
#define LCD_ANCHO       240
#define LCD_ALTO        240
#define LCD_PCLK_HZ     (40 * 1000 * 1000)
#define PIN_SCLK        6
#define PIN_MOSI        7
#define PIN_CS          10
#define PIN_DC          2
#define PIN_LUZ         3
#define PIN_TP_SDA      4
#define PIN_TP_SCL      5
#define PIN_TP_INT      0
#define PIN_TP_RST      1
#define LINEAS_BUFFER   24          /* LVGL dibuja de a 24 líneas (poca RAM en el C3) */

#ifndef CONFIG_CR_PANTALLA_ESPEJO_X
#define CONFIG_CR_PANTALLA_ESPEJO_X 0
#endif
#ifndef CONFIG_CR_PANTALLA_ESPEJO_Y
#define CONFIG_CR_PANTALLA_ESPEJO_Y 0
#endif
#ifndef CONFIG_CR_PANTALLA_INTERCAMBIAR_XY
#define CONFIG_CR_PANTALLA_INTERCAMBIAR_XY 0
#endif
#ifndef CONFIG_CR_TOUCH_ESPEJO_X
#define CONFIG_CR_TOUCH_ESPEJO_X 0
#endif
#ifndef CONFIG_CR_TOUCH_ESPEJO_Y
#define CONFIG_CR_TOUCH_ESPEJO_Y 0
#endif
#ifndef CONFIG_CR_TOUCH_INTERCAMBIAR_XY
#define CONFIG_CR_TOUCH_INTERCAMBIAR_XY 0
#endif

static esp_lcd_touch_handle_t s_touch;
static volatile bool s_toque_irq;          /* el CST816 avisa por INT cuando hay toque */

/* ------------------------------------------------------------------ touch */
static void al_interrumpir_touch(esp_lcd_touch_handle_t tp)
{
    (void)tp;
    s_toque_irq = true;                   /* solo marca: se lee en la tarea de LVGL */
}

/* El CST816 solo responde por I2C justo después de un toque, por eso se lee
 * únicamente cuando avisó por INT o mientras el dedo sigue apoyado. */
static void leer_touch(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;
    static bool presionado = false;
    static int16_t ultimo_x, ultimo_y;
    if (s_toque_irq || presionado) {
        s_toque_irq = false;
        esp_lcd_touch_point_data_t punto[1];
        uint8_t n = 0;
        if (esp_lcd_touch_read_data(s_touch) == ESP_OK &&
            esp_lcd_touch_get_data(s_touch, punto, &n, 1) == ESP_OK && n > 0) {
            presionado = true;
            ultimo_x = punto[0].x;
            ultimo_y = punto[0].y;
#if CONFIG_CR_TOUCH_LOG
            ESP_LOGI(TAG, "toque x=%d y=%d", ultimo_x, ultimo_y);
#endif
        } else {
            presionado = false;
        }
    }
    data->point.x = ultimo_x;
    data->point.y = ultimo_y;
    data->state = presionado ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
}

static void iniciar_touch(lv_display_t *disp)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_TP_SDA,
        .scl_io_num = PIN_TP_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));

    esp_lcd_panel_io_handle_t io;
    esp_lcd_panel_io_i2c_config_t io_cfg = ESP_LCD_TOUCH_IO_I2C_CST816S_CONFIG();
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(bus, &io_cfg, &io));

    esp_lcd_touch_config_t tp_cfg = {
        .x_max = LCD_ANCHO,
        .y_max = LCD_ALTO,
        .rst_gpio_num = PIN_TP_RST,
        .int_gpio_num = PIN_TP_INT,
        .levels = {.reset = 0, .interrupt = 0},
        .flags = {
            .swap_xy = CONFIG_CR_TOUCH_INTERCAMBIAR_XY,
            .mirror_x = CONFIG_CR_TOUCH_ESPEJO_X,
            .mirror_y = CONFIG_CR_TOUCH_ESPEJO_Y,
        },
        .interrupt_callback = al_interrumpir_touch,
    };
    esp_err_t err = esp_lcd_touch_new_i2c_cst816s(io, &tp_cfg, &s_touch);
    if (err != ESP_OK) {
        /* algunos CST816D no responden a la lectura de ID: ver README */
        ESP_LOGE(TAG, "No se pudo iniciar el touch (%s). Prueba activando "
                 "CONFIG_ESP_LCD_TOUCH_CST816S_DISABLE_READ_ID en menuconfig.", esp_err_to_name(err));
        return;
    }

    lv_indev_t *indev = lv_indev_create();
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(indev, leer_touch);
    lv_indev_set_display(indev, disp);
}

/* ---------------------------------------------------------------- pantalla */
lv_display_t *pantalla_iniciar(void)
{
    gpio_config_t luz = {.pin_bit_mask = 1ULL << PIN_LUZ, .mode = GPIO_MODE_OUTPUT};
    ESP_ERROR_CHECK(gpio_config(&luz));
    gpio_set_level(PIN_LUZ, 0);

    spi_bus_config_t bus = GC9A01_PANEL_BUS_SPI_CONFIG(PIN_SCLK, PIN_MOSI,
                                                       LCD_ANCHO * LINEAS_BUFFER * sizeof(uint16_t));
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io;
    esp_lcd_panel_io_spi_config_t io_cfg = GC9A01_PANEL_IO_SPI_CONFIG(PIN_CS, PIN_DC, NULL, NULL);
    io_cfg.pclk_hz = LCD_PCLK_HZ;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_cfg, &io));

    esp_lcd_panel_handle_t panel;
    esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = -1,
#if CONFIG_CR_PANTALLA_BGR
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR,
#else
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
#endif
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(io, &panel_cfg, &panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
#if CONFIG_CR_PANTALLA_INVERTIR
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel, true));
#endif
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel, CONFIG_CR_PANTALLA_ESPEJO_X, CONFIG_CR_PANTALLA_ESPEJO_Y));
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(panel, CONFIG_CR_PANTALLA_INTERCAMBIAR_XY));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel, true));

    lvgl_port_cfg_t lvgl_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    lvgl_cfg.task_stack = 6144;
    ESP_ERROR_CHECK(lvgl_port_init(&lvgl_cfg));

    lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = io,
        .panel_handle = panel,
        .buffer_size = LCD_ANCHO * LINEAS_BUFFER,
        .double_buffer = true,
        .hres = LCD_ANCHO,
        .vres = LCD_ALTO,
        .monochrome = false,
        .rotation = {
            .swap_xy = CONFIG_CR_PANTALLA_INTERCAMBIAR_XY,
            .mirror_x = CONFIG_CR_PANTALLA_ESPEJO_X,
            .mirror_y = CONFIG_CR_PANTALLA_ESPEJO_Y,
        },
        .color_format = LV_COLOR_FORMAT_RGB565,
        .flags = {.buff_dma = true, .swap_bytes = true},
    };
    lv_display_t *disp = lvgl_port_add_disp(&disp_cfg);

    lvgl_port_lock(0);
    iniciar_touch(disp);
    lvgl_port_unlock();

    gpio_set_level(PIN_LUZ, 1);
    ESP_LOGI(TAG, "Pantalla 240x240 y touch listos");
    return disp;
}
