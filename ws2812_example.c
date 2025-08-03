/*
 * Example usage of the WS2812 C library
 */

#include "ws2812_c.h"
#include "pico/stdlib.h"
#include "hardware/pio.h"

void ws2812_example() {
    // Initialize a WS2812 strip with 10 LEDs on pin 2 using PIO0 and state machine 0
    ws2812_t* strip = ws2812_create(2, 10, pio0, 0);
    
    if (strip == NULL) {
        // Handle allocation failure
        return;
    }
    
    // Set first LED to red
    ws2812_set_pixel_color_rgb(strip, 0, 255, 0, 0);
    
    // Set second LED to green  
    ws2812_set_pixel_color_rgb(strip, 1, 0, 255, 0);
    
    // Set third LED to blue
    ws2812_set_pixel_color_rgb(strip, 2, 0, 0, 255);
    
    // Set fourth LED using 32-bit color value
    ws2812_set_pixel_color(strip, 3, ws2812_rgb(255, 255, 0)); // Yellow
    
    // Fill remaining LEDs with purple
    ws2812_fill_count(strip, ws2812_rgb(128, 0, 128), 4, 6);
    
    // Update the strip
    ws2812_show(strip);
    
    // Clean up
    ws2812_destroy(strip);
}

// Example with different formats
void ws2812_format_example() {
    // Create strip with GRB format (common for WS2812B)
    ws2812_t* strip_grb = ws2812_create_format(2, 10, pio0, 0, WS2812_FORMAT_GRB);
    
    // Create strip with RGBW format (for SK6812)
    ws2812_t* strip_rgbw = ws2812_create_format(3, 10, pio0, 1, WS2812_FORMAT_WRGB);
    
    if (strip_grb && strip_rgbw) {
        // Set colors and show
        ws2812_set_pixel_color_rgb(strip_grb, 0, 255, 0, 0);
        ws2812_set_pixel_color_rgbw(strip_rgbw, 0, 255, 0, 0, 50); // Red with white
        
        ws2812_show(strip_grb);
        ws2812_show(strip_rgbw);
    }
    
    // Clean up
    ws2812_destroy(strip_grb);
    ws2812_destroy(strip_rgbw);
}

// Example with custom byte order
void ws2812_custom_example() {
    // Create strip with custom byte order: White, Blue, Green, Red
    ws2812_t* strip = ws2812_create_custom4(4, 8, pio0, 2, 
                                           WS2812_WHITE, WS2812_BLUE, WS2812_GREEN, WS2812_RED);
    
    if (strip) {
        ws2812_fill(strip, ws2812_rgbw(100, 100, 100, 50));
        ws2812_show(strip);
        ws2812_destroy(strip);
    }
}
