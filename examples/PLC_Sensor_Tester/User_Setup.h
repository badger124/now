// ============================================================
// TFT_eSPI — User_Setup.h for LILYGO T-Display-S3 (1.9")
// ============================================================
//
// USAGE
//   Copy this file to:
//     <Arduino libraries folder>/TFT_eSPI/User_Setup.h
//   (overwrite / replace the existing file)
//
//   Then open TFT_eSPI/User_Setup_Select.h and make sure ALL
//   #include lines are commented out (no other setup selected).
//
// ============================================================

#pragma once

// Driver
#define ST7789_DRIVER
#define TFT_RGB_ORDER TFT_BGR   // ST7789 on T-Display-S3 uses BGR order

// Resolution (portrait)
#define TFT_WIDTH   170
#define TFT_HEIGHT  320

// SPI pins (T-Display-S3)
#define TFT_MOSI  17
#define TFT_SCLK  18
#define TFT_CS    39
#define TFT_DC    38
#define TFT_RST   -1   // RST tied to ESP32 EN via capacitor on this board

// Backlight (controlled in sketch via digitalWrite)
// #define TFT_BL    15
// #define TFT_BACKLIGHT_ON HIGH

// SPI speed
#define SPI_FREQUENCY       40000000
#define SPI_READ_FREQUENCY   6000000

// Fonts to load (comment out any you don't need to save flash)
#define LOAD_GLCD   // Font 1 — built-in 8×8
#define LOAD_FONT2  // Font 2 — small
#define LOAD_FONT4  // Font 4 — medium
#define LOAD_FONT6  // Font 6 — large numerals
#define LOAD_FONT7  // Font 7 — 7-segment style
#define LOAD_FONT8  // Font 8 — large numerals
#define LOAD_GFXFF  // FreeFonts (GFX compatible)
#define SMOOTH_FONT // Anti-aliased / VLW fonts
