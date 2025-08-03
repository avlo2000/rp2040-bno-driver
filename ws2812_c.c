#include "ws2812_c.h"
#include "WS2812.pio.h"

//#define DEBUG

#ifdef DEBUG
#include <stdio.h>
#endif

// Private function declarations
static void ws2812_initialize(ws2812_t* ws, uint pin, uint length, PIO pio, uint sm, 
                             ws2812_data_byte_t b1, ws2812_data_byte_t b2, 
                             ws2812_data_byte_t b3, ws2812_data_byte_t b4);
static uint32_t ws2812_convert_data(ws2812_t* ws, uint32_t rgbw);

// Constructor-like functions
ws2812_t* ws2812_create(uint pin, uint length, PIO pio, uint sm) {
    ws2812_t* ws = malloc(sizeof(ws2812_t));
    if (ws == NULL) return NULL;
    
    ws2812_initialize(ws, pin, length, pio, sm, WS2812_NONE, WS2812_GREEN, WS2812_RED, WS2812_BLUE);
    return ws;
}

ws2812_t* ws2812_create_format(uint pin, uint length, PIO pio, uint sm, ws2812_data_format_t format) {
    ws2812_t* ws = malloc(sizeof(ws2812_t));
    if (ws == NULL) return NULL;
    
    switch (format) {
        case WS2812_FORMAT_RGB:
            ws2812_initialize(ws, pin, length, pio, sm, WS2812_NONE, WS2812_RED, WS2812_GREEN, WS2812_BLUE);
            break;
        case WS2812_FORMAT_GRB:
            ws2812_initialize(ws, pin, length, pio, sm, WS2812_NONE, WS2812_GREEN, WS2812_RED, WS2812_BLUE);
            break;
        case WS2812_FORMAT_WRGB:
            ws2812_initialize(ws, pin, length, pio, sm, WS2812_WHITE, WS2812_RED, WS2812_GREEN, WS2812_BLUE);
            break;
    }
    return ws;
}

ws2812_t* ws2812_create_custom3(uint pin, uint length, PIO pio, uint sm, 
                               ws2812_data_byte_t b1, ws2812_data_byte_t b2, ws2812_data_byte_t b3) {
    ws2812_t* ws = malloc(sizeof(ws2812_t));
    if (ws == NULL) return NULL;
    
    ws2812_initialize(ws, pin, length, pio, sm, WS2812_NONE, b1, b2, b3);
    return ws;
}

ws2812_t* ws2812_create_custom4(uint pin, uint length, PIO pio, uint sm, 
                               ws2812_data_byte_t b1, ws2812_data_byte_t b2, 
                               ws2812_data_byte_t b3, ws2812_data_byte_t b4) {
    ws2812_t* ws = malloc(sizeof(ws2812_t));
    if (ws == NULL) return NULL;
    
    ws2812_initialize(ws, pin, length, pio, sm, b1, b2, b3, b4);
    return ws;
}

// Destructor-like function
void ws2812_destroy(ws2812_t* ws) {
    if (ws != NULL) {
        if (ws->data != NULL) {
            free(ws->data);
        }
        free(ws);
    }
}

// Private initialization function
static void ws2812_initialize(ws2812_t* ws, uint pin, uint length, PIO pio, uint sm, 
                             ws2812_data_byte_t b1, ws2812_data_byte_t b2, 
                             ws2812_data_byte_t b3, ws2812_data_byte_t b4) {
    ws->pin = pin;
    ws->length = length;
    ws->pio = pio;
    ws->sm = sm;
    ws->data = malloc(length * sizeof(uint32_t));
    ws->bytes[0] = b1;
    ws->bytes[1] = b2;
    ws->bytes[2] = b3;
    ws->bytes[3] = b4;
    
    uint offset = pio_add_program(pio, &ws2812_program);
    uint bits = (b1 == WS2812_NONE ? 24 : 32);
    
    #ifdef DEBUG
    printf("WS2812 / Initializing SM %u with offset %X at pin %u and %u data bits...\n", sm, offset, pin, bits);
    #endif
    
    ws2812_program_init(pio, sm, offset, pin, 800000, bits);
}

// Private data conversion function
static uint32_t ws2812_convert_data(ws2812_t* ws, uint32_t rgbw) {
    uint32_t result = 0;
    for (uint b = 0; b < 4; b++) {
        switch (ws->bytes[b]) {
            case WS2812_RED:
                result |= (rgbw & 0xFF);
                break;
            case WS2812_GREEN:
                result |= (rgbw & 0xFF00) >> 8;
                break;
            case WS2812_BLUE:
                result |= (rgbw & 0xFF0000) >> 16;
                break;
            case WS2812_WHITE:
                result |= (rgbw & 0xFF000000) >> 24;
                break;
            case WS2812_NONE:
                // Do nothing for NONE
                break;
        }
        result <<= 8;
    }
    return result;
}

// Public functions
void ws2812_set_pixel_color(ws2812_t* ws, uint index, uint32_t color) {
    if (ws != NULL && index < ws->length) {
        ws->data[index] = ws2812_convert_data(ws, color);
    }
}

void ws2812_set_pixel_color_rgb(ws2812_t* ws, uint index, uint8_t red, uint8_t green, uint8_t blue) {
    ws2812_set_pixel_color(ws, index, ws2812_rgb(red, green, blue));
}

void ws2812_set_pixel_color_rgbw(ws2812_t* ws, uint index, uint8_t red, uint8_t green, uint8_t blue, uint8_t white) {
    ws2812_set_pixel_color(ws, index, ws2812_rgbw(red, green, blue, white));
}

void ws2812_fill(ws2812_t* ws, uint32_t color) {
    ws2812_fill_count(ws, color, 0, ws->length);
}

void ws2812_fill_range(ws2812_t* ws, uint32_t color, uint first) {
    ws2812_fill_count(ws, color, first, ws->length - first);
}

void ws2812_fill_count(ws2812_t* ws, uint32_t color, uint first, uint count) {
    if (ws == NULL) return;
    
    uint last = (first + count);
    if (last > ws->length) {
        last = ws->length;
    }
    
    color = ws2812_convert_data(ws, color);
    for (uint i = first; i < last; i++) {
        ws->data[i] = color;
    }
}

void ws2812_show(ws2812_t* ws) {
    if (ws == NULL) return;
    
    #ifdef DEBUG
    for (uint i = 0; i < ws->length; i++) {
        printf("WS2812 / Put data: %08X\n", ws->data[i]);
    }
    #endif
    
    for (uint i = 0; i < ws->length; i++) {
        pio_sm_put_blocking(ws->pio, ws->sm, ws->data[i]);
    }
}
