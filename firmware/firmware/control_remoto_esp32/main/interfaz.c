/*
 * Interfaz táctil (LVGL 9) para la pantalla redonda de 240x240.
 *
 *            [ AUTO | MANUAL ]        <- botón de modo
 *                 104°                <- ángulo REAL del actuador (lo informa la Pi)
 *     arco   [< 60] [120 >]   arco    <- actuar hacia un lado u otro (otra vez = reposo 90°)
 *  (60-120°)    SIGUIENDO             <- estado del seguimiento de rostros
 *               Pi: MANUAL            <- modo que está aplicando la Raspberry
 *
 * El arco se dibuja desde el reposo (90°, arriba) hacia el ángulo actual.
 * En MANUAL el arco y los botones mandan el ángulo; en AUTO quedan
 * bloqueados (el actuador lo mueve el seguimiento) y el arco muestra el
 * ángulo real. Los textos van sin tildes: la fuente incluida no las trae.
 */
#include "interfaz.h"

#include <stdio.h>
#include <string.h>
#include "config_red.h"
#include "estado.h"
#include "sdkconfig.h"

#define COLOR_FONDO     lv_color_hex(0x101418)
#define COLOR_AUTO      lv_color_hex(0x2F80ED)
#define COLOR_MANUAL    lv_color_hex(0xF2994A)
#define COLOR_OK        lv_color_hex(0x27AE60)
#define COLOR_ERROR     lv_color_hex(0xEB5757)
#define COLOR_GRIS      lv_color_hex(0x5A6270)
#define COLOR_TEXTO     lv_color_hex(0xE8ECF1)
#define COLOR_GRIS_BTN  lv_color_hex(0x3A4250)

static lv_obj_t *s_arco, *s_btn_modo, *s_lbl_modo, *s_lbl_angulo;
static lv_obj_t *s_btn_min, *s_lbl_min, *s_btn_max, *s_lbl_max, *s_lbl_estado, *s_lbl_pi;

static bool cerca(float a, float b)
{
    return a - b < 0.5f && b - a < 0.5f;
}

/* ------------------------------------------------------------- eventos */
static void al_tocar_modo(lv_event_t *e)
{
    (void)e;
    estado_t est = estado_leer();
    estado_pedir_manual(!est.manual);
}

static void al_mover_arco(lv_event_t *e)
{
    (void)e;
    estado_t est = estado_leer();
    if (est.manual) {
        estado_pedir_angulo((float)lv_arc_get_value(s_arco));
    }
}

/* Botón de un extremo: lleva el actuador a ese extremo; si ya está ahí, vuelve al reposo. */
static void ir_a_extremo(float extremo)
{
    estado_t est = estado_leer();
    if (!est.manual) {
        return;
    }
    float nuevo = cerca(est.angulo_pedido, extremo) ? CONFIG_CR_ANG_REPOSO : extremo;
    estado_pedir_angulo(nuevo);
    lv_arc_set_value(s_arco, (int32_t)nuevo);
}

static void al_tocar_min(lv_event_t *e)
{
    (void)e;
    ir_a_extremo(CONFIG_CR_ANG_MIN);
}

static void al_tocar_max(lv_event_t *e)
{
    (void)e;
    ir_a_extremo(CONFIG_CR_ANG_MAX);
}

/* ------------------------------------------- refresco (cada 200 ms) */
static void habilitar(lv_obj_t *obj, bool si)
{
    if (si) {
        lv_obj_remove_state(obj, LV_STATE_DISABLED);
        lv_obj_add_flag(obj, LV_OBJ_FLAG_CLICKABLE);
    } else {
        lv_obj_add_state(obj, LV_STATE_DISABLED);
        lv_obj_remove_flag(obj, LV_OBJ_FLAG_CLICKABLE);
    }
}

static void refrescar(lv_timer_t *t)
{
    (void)t;
    estado_t est = estado_leer();
    char txt[32];

    /* modo pedido */
    lv_label_set_text(s_lbl_modo, est.manual ? "MANUAL" : "AUTO");
    lv_obj_set_style_bg_color(s_btn_modo, est.manual ? COLOR_MANUAL : COLOR_AUTO, 0);

    /* arco y botón central */
    habilitar(s_arco, est.manual);
    habilitar(s_btn_min, est.manual);
    habilitar(s_btn_max, est.manual);
    lv_obj_set_style_arc_color(s_arco, est.manual ? COLOR_MANUAL : COLOR_AUTO, LV_PART_INDICATOR);
    lv_obj_set_style_opa(s_arco, est.manual ? LV_OPA_COVER : LV_OPA_TRANSP, LV_PART_KNOB);  /* perilla solo en MANUAL */
    float actual = est.manual ? est.angulo_pedido : est.angulo_real;
    lv_obj_set_style_bg_color(s_btn_min, cerca(actual, CONFIG_CR_ANG_MIN) ? COLOR_MANUAL : COLOR_GRIS_BTN, 0);
    lv_obj_set_style_bg_color(s_btn_max, cerca(actual, CONFIG_CR_ANG_MAX) ? COLOR_MANUAL : COLOR_GRIS_BTN, 0);
    if (est.manual) {
        if (!lv_obj_has_state(s_arco, LV_STATE_PRESSED)) {
            lv_arc_set_value(s_arco, (int32_t)(est.angulo_pedido + 0.5f));
        }
    } else {
        lv_arc_set_value(s_arco, (int32_t)(est.angulo_real + 0.5f));
    }

    /* ángulo real y estado de la Raspberry */
    if (est.agente) {
        snprintf(txt, sizeof(txt), "%d°", (int)(est.angulo_real + 0.5f));
        lv_label_set_text(s_lbl_angulo, txt);
        lv_label_set_text(s_lbl_estado, est.seguimiento);
        lv_color_t c = COLOR_TEXTO;
        if (strcmp(est.seguimiento, "SIGUIENDO") == 0) c = COLOR_OK;
        else if (strcmp(est.seguimiento, "PERDIDO") == 0) c = COLOR_MANUAL;
        lv_obj_set_style_text_color(s_lbl_estado, c, 0);
        snprintf(txt, sizeof(txt), "Pi: %s", est.modo_pi);
        lv_label_set_text(s_lbl_pi, txt);
        lv_obj_set_style_text_color(s_lbl_pi, COLOR_GRIS, 0);
    } else {
        lv_label_set_text(s_lbl_angulo, "--");
        lv_label_set_text(s_lbl_estado, est.wifi ? "SIN AGENTE ROS" : "SIN WIFI");
        lv_obj_set_style_text_color(s_lbl_estado, COLOR_ERROR, 0);
        config_red_t red = config_red();               /* qué red / IP está usando */
        snprintf(txt, sizeof(txt), "%.20s", est.wifi ? red.agente_ip : red.ssid);
        lv_label_set_text(s_lbl_pi, txt);
    }
}

/* ------------------------------------------------------------ creación */
static lv_obj_t *etiqueta(lv_obj_t *padre, const lv_font_t *fuente, int32_t y)
{
    lv_obj_t *l = lv_label_create(padre);
    lv_obj_set_style_text_font(l, fuente, 0);
    lv_obj_set_style_text_color(l, COLOR_TEXTO, 0);
    lv_obj_align(l, LV_ALIGN_CENTER, 0, y);
    lv_label_set_text(l, "");
    return l;
}

static lv_obj_t *boton(lv_obj_t *padre, int32_t ancho, int32_t alto, int32_t y,
                       lv_event_cb_t cb, lv_obj_t **etiqueta_out, const lv_font_t *fuente)
{
    lv_obj_t *b = lv_button_create(padre);
    lv_obj_set_size(b, ancho, alto);
    lv_obj_align(b, LV_ALIGN_CENTER, 0, y);
    lv_obj_set_style_radius(b, alto / 2, 0);
    lv_obj_set_style_shadow_width(b, 0, 0);
    lv_obj_set_style_bg_color(b, COLOR_GRIS, LV_STATE_DISABLED);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *l = lv_label_create(b);
    lv_obj_set_style_text_font(l, fuente, 0);
    lv_obj_center(l);
    *etiqueta_out = l;
    return b;
}

void interfaz_crear(lv_display_t *disp)
{
    lv_obj_t *pant = lv_display_get_screen_active(disp);
    lv_obj_set_style_bg_color(pant, COLOR_FONDO, 0);
    lv_obj_remove_flag(pant, LV_OBJ_FLAG_SCROLLABLE);

    /* arco 90°-120° alrededor del borde */
    s_arco = lv_arc_create(pant);
    lv_obj_set_size(s_arco, 228, 228);
    lv_obj_center(s_arco);
    lv_arc_set_rotation(s_arco, 135);
    lv_arc_set_bg_angles(s_arco, 0, 270);
    lv_arc_set_range(s_arco, CONFIG_CR_ANG_MIN, CONFIG_CR_ANG_MAX);
    lv_arc_set_mode(s_arco, LV_ARC_MODE_SYMMETRICAL);      /* se dibuja desde el reposo */
    lv_arc_set_value(s_arco, CONFIG_CR_ANG_REPOSO);
    lv_obj_set_style_arc_width(s_arco, 14, LV_PART_MAIN);
    lv_obj_set_style_arc_width(s_arco, 14, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(s_arco, lv_color_hex(0x2A313B), LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_arco, 4, LV_PART_KNOB);
    lv_obj_set_style_bg_color(s_arco, COLOR_TEXTO, LV_PART_KNOB);
    lv_obj_add_event_cb(s_arco, al_mover_arco, LV_EVENT_VALUE_CHANGED, NULL);

    s_btn_modo = boton(pant, 104, 34, -74, al_tocar_modo, &s_lbl_modo, &lv_font_montserrat_14);
    s_lbl_angulo = etiqueta(pant, &lv_font_montserrat_28, -30);
    char txt[16];
    s_btn_min = boton(pant, 80, 44, 16, al_tocar_min, &s_lbl_min, &lv_font_montserrat_20);
    lv_obj_align(s_btn_min, LV_ALIGN_CENTER, -44, 16);
    snprintf(txt, sizeof(txt), LV_SYMBOL_LEFT " %d", CONFIG_CR_ANG_MIN);
    lv_label_set_text(s_lbl_min, txt);
    s_btn_max = boton(pant, 80, 44, 16, al_tocar_max, &s_lbl_max, &lv_font_montserrat_20);
    lv_obj_align(s_btn_max, LV_ALIGN_CENTER, 44, 16);
    snprintf(txt, sizeof(txt), "%d " LV_SYMBOL_RIGHT, CONFIG_CR_ANG_MAX);
    lv_label_set_text(s_lbl_max, txt);
    s_lbl_estado = etiqueta(pant, &lv_font_montserrat_14, 54);
    s_lbl_pi = etiqueta(pant, &lv_font_montserrat_14, 73);

    refrescar(NULL);
    lv_timer_create(refrescar, 200, NULL);
}
