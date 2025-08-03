#ifndef WS2812_C_H
#define WS2812_C_H

#include "pico/types.h"
#include "hardware/pio.h"
#include <stdlib.h>

typedef enum {
    WS2812_NONE = 0,
    WS2812_RED = 1,
    WS2812_GREEN = 2,
    WS2812_BLUE = 3,
    WS2812_WHITE = 4
} ws2812_data_byte_t;

typedef enum {
    WS2812_FORMAT_RGB = 0,
    WS2812_FORMAT_GRB = 1,
    WS2812_FORMAT_WRGB = 2
} ws2812_data_format_t;

typedef struct {
    uint pin;
    uint length;
    PIO pio;
    uint sm;
    ws2812_data_byte_t bytes[4];
    uint32_t *data;
} ws2812_t;

// Constructor-like functions
ws2812_t* ws2812_create(uint pin, uint length, PIO pio, uint sm);
ws2812_t* ws2812_create_format(uint pin, uint length, PIO pio, uint sm, ws2812_data_format_t format);
ws2812_t* ws2812_create_custom3(uint pin, uint length, PIO pio, uint sm, ws2812_data_byte_t b1, ws2812_data_byte_t b2, ws2812_data_byte_t b3);
ws2812_t* ws2812_create_custom4(uint pin, uint length, PIO pio, uint sm, ws2812_data_byte_t b1, ws2812_data_byte_t b2, ws2812_data_byte_t b3, ws2812_data_byte_t b4);

// Destructor-like function
void ws2812_destroy(ws2812_t* ws);

// Utility functions for color creation
static inline uint32_t ws2812_rgb(uint8_t red, uint8_t green, uint8_t blue) {
    return (uint32_t)(blue) << 16 | (uint32_t)(green) << 8 | (uint32_t)(red);
}

static inline uint32_t ws2812_rgbw(uint8_t red, uint8_t green, uint8_t blue, uint8_t white) {
    return (uint32_t)(white) << 24 | (uint32_t)(blue) << 16 | (uint32_t)(green) << 8 | (uint32_t)(red);
}

// Main functions
void ws2812_set_pixel_color(ws2812_t* ws, uint index, uint32_t color);
void ws2812_set_pixel_color_rgb(ws2812_t* ws, uint index, uint8_t red, uint8_t green, uint8_t blue);
void ws2812_set_pixel_color_rgbw(ws2812_t* ws, uint index, uint8_t red, uint8_t green, uint8_t blue, uint8_t white);
void ws2812_fill(ws2812_t* ws, uint32_t color);
void ws2812_fill_range(ws2812_t* ws, uint32_t color, uint first);
void ws2812_fill_count(ws2812_t* ws, uint32_t color, uint first, uint count);
void ws2812_show(ws2812_t* ws);

#endif
