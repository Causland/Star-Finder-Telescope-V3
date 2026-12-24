/// @file
/// OV2640 register addresses and the register tables the ArduCAM driver writes.
///
/// @details
/// Register addresses and bit meanings are from the OV2640 datasheet (OmniVision, version 1.6,
/// 2006-02-28). The datasheet does not document every register a working configuration needs,
/// so the tables' values follow Espressif's esp32-camera driver:
///   https://github.com/espressif/esp32-camera, file sensors/private_include/ov2640_settings.h
///   (`ov2640_settings_cif`, `ov2640_settings_to_svga`, `ov2640_settings_to_uxga`,
///   `ov2640_settings_jpeg3`) and the window and clock values its sensors/ov2640.c
///   (`set_window`) computes for 640 × 480 and 1600 × 1200 JPEG.
/// That file is Copyright 2015-2016 Espressif Systems (Shanghai) PTE LTD, licensed under the
/// Apache License, Version 2.0 (http://www.apache.org/licenses/LICENSE-2.0); its register
/// names come from OpenMV's ov2640_regs.h (Copyright 2013/2014 Ibrahim Abdelkader, MIT
/// licence). Changes from the source: the tables are restated as C++ arrays with the macro
/// values expanded; the JPEG table drops IMAGE_MODE's "HREF = VSYNC" bit (the ArduCAM's FIFO
/// takes data qualified by HREF); the window registers are folded into the mode tables; the
/// clock registers are set by the driver. Nothing here comes from the ArduCAM Arduino library.

#pragma once

#include <array>
#include <cstdint>

namespace esp32::ov2640
{

/// A register address and the value to write.
using RegisterValue = std::array<uint8_t, 2>;

/// Bank select register, in both banks: 0 selects the DSP bank, 1 the sensor bank.
inline constexpr uint8_t BANK_SEL{0xFF};
inline constexpr uint8_t BANK_DSP{0x00};    ///< DSP registers.
inline constexpr uint8_t BANK_SENSOR{0x01}; ///< Sensor registers.

// Sensor bank (0xFF = 1).
inline constexpr uint8_t GAIN{0x00};  ///< AGC gain: (b7+1)(b6+1)(b5+1)(b4+1)(1+b[3:0]/16).
inline constexpr uint8_t REG04{0x04}; ///< Bit[1:0]: AEC[1:0]; upper bits flip and HREF/VREF.
inline constexpr uint8_t PID{0x0A};   ///< Product ID MSB: 0x26.
inline constexpr uint8_t VER{0x0B};   ///< Product ID LSB: 0x41 or 0x42.
inline constexpr uint8_t AEC{0x10};   ///< AEC[9:2].
inline constexpr uint8_t CLKRC{0x11}; ///< Bit[7]: clock doubler; bit[5:0]: XVCLK divider - 1.
inline constexpr uint8_t COM7{0x12};  ///< Bit[7]: system reset; bit[6:4]: sensor mode.
inline constexpr uint8_t COM8{0x13};  ///< Bit[5]: banding filter; bit[2]: AGC; bit[0]: AEC.
inline constexpr uint8_t REG45{0x45}; ///< Bit[5:0]: AEC[15:10].

/// REG04 as the init table leaves it: HREF and VREF settings, no flip.
inline constexpr uint8_t REG04_BASE{0x28};
/// COM8 with AEC and AGC off (manual) and the banding filter off.
inline constexpr uint8_t COM8_MANUAL{0xC0};
/// COM8 with AEC, AGC and the banding filter on, as the init table leaves it.
inline constexpr uint8_t COM8_AUTO{0xE5};
/// COM7 value that resets every register to its default.
inline constexpr uint8_t COM7_RESET{0x80};
/// The OV2640's product ID MSB.
inline constexpr uint8_t PID_OV2640{0x26};
/// CLKRC in both modes: no doubler, XVCLK undivided (as esp32-camera's JPEG modes).
inline constexpr uint8_t CLKRC_JPEG{0x00};

// DSP bank (0xFF = 0).
inline constexpr uint8_t R_BYPASS{0x05}; ///< Bit[0]: 1 bypasses the DSP.
inline constexpr uint8_t QS{0x44};       ///< JPEG quantization scale: higher is smaller.
inline constexpr uint8_t R_DVP_SP{0xD3}; ///< Bit[7]: auto; bit[6:0]: DVP PCLK divider.

inline constexpr uint8_t R_BYPASS_DSP{0x00};  ///< DSP in use.
inline constexpr uint8_t R_BYPASS_SKIP{0x01}; ///< DSP bypassed, while a mode is written.

/// Sensor-mode line period in sensor clocks, from the datasheet's frame timing: tLINE is
/// 1922 tP in UXGA and 1190 tP in SVGA.
inline constexpr uint32_t UXGA_LINE_CLOCKS{1922};
inline constexpr uint32_t SVGA_LINE_CLOCKS{1190}; ///< See `UXGA_LINE_CLOCKS`.

/// Sensor-mode frame in lines (1248 in UXGA, 672 in SVGA); exposure is at most one frame, so
/// the longest manual exposure is one line less.
inline constexpr uint32_t UXGA_FRAME_LINES{1248};
inline constexpr uint32_t SVGA_FRAME_LINES{672}; ///< See `UXGA_FRAME_LINES`.

/// DVP pixel clock divider per mode (manual), from esp32-camera's JPEG settings.
inline constexpr uint8_t SVGA_DVP_DIVIDER{8};
inline constexpr uint8_t UXGA_DVP_DIVIDER{12}; ///< See `SVGA_DVP_DIVIDER`.

/// JPEG quality per mode: the datasheet's default scale. A 1600 × 1200 frame of the night sky
/// at this scale is expected to fit the 384 KB FIFO; measured on the bench.
inline constexpr uint8_t VGA_QUALITY{0x0C};
inline constexpr uint8_t UXGA_QUALITY{0x0C}; ///< See `VGA_QUALITY`.

/// Written once after the reset: the sensor's analog and timing setup, AEC/AGC targets, and
/// the DSP's lens, gamma and colour settings. From esp32-camera's `ov2640_settings_cif`; the
/// mode table written next replaces its CIF window.
inline constexpr std::array<RegisterValue, 157> INIT{{
    {BANK_SEL, BANK_DSP},
    {0x2c, 0xff},
    {0x2e, 0xdf},
    {BANK_SEL, BANK_SENSOR},
    {0x3c, 0x32},
    {CLKRC, 0x01},
    {0x09, 0x02}, // COM2: output drive 3x
    {REG04, REG04_BASE},
    {COM8, COM8_AUTO},
    {0x14, 0x48}, // COM9: AGC gain ceiling 8x
    {0x2c, 0x0c},
    {0x33, 0x78},
    {0x3a, 0x33},
    {0x3b, 0xfb},
    {0x3e, 0x00},
    {0x43, 0x11},
    {0x16, 0x10},
    {0x39, 0x92},
    {0x35, 0xda},
    {0x22, 0x1a},
    {0x37, 0xc3},
    {0x23, 0x00},
    {0x34, 0xc0}, // ARCOM2
    {0x06, 0x88},
    {0x07, 0xc0},
    {0x0d, 0x87}, // COM4
    {0x0e, 0x41},
    {0x4c, 0x00},
    {0x4a, 0x81},
    {0x21, 0x99},
    {0x24, 0x40}, // AEW: AEC/AGC upper limit
    {0x25, 0x38}, // AEB: AEC/AGC lower limit
    {0x26, 0x82}, // VV: fast mode thresholds
    {0x5c, 0x00},
    {0x63, 0x00},
    {0x61, 0x70}, // HISTO_LOW
    {0x62, 0x80}, // HISTO_HIGH
    {0x7c, 0x05},
    {0x20, 0x80},
    {0x28, 0x30},
    {0x6c, 0x00},
    {0x6d, 0x80},
    {0x6e, 0x00},
    {0x70, 0x02},
    {0x71, 0x94},
    {0x73, 0xc1},
    {0x3d, 0x34},
    {0x5a, 0x57},
    {0x4f, 0xbb}, // BD50
    {0x50, 0x9c}, // BD60
    {COM7, 0x20}, // CIF
    {0x17, 0x11}, // HSTART
    {0x18, 0x43}, // HSTOP
    {0x19, 0x00}, // VSTART
    {0x1a, 0x25}, // VSTOP
    {0x32, 0x89}, // REG32
    {0x37, 0xc0},
    {0x4f, 0xca}, // BD50
    {0x50, 0xa8}, // BD60
    {0x6d, 0x00},
    {0x3d, 0x38},
    {BANK_SEL, BANK_DSP},
    {0xe5, 0x7f},
    {0xf9, 0xc0}, // MC_BIST: reset, boot ROM select
    {0x41, 0x24},
    {0xe0, 0x14}, // RESET: JPEG and DVP
    {0x76, 0xff},
    {0x33, 0xa0},
    {0x42, 0x20},
    {0x43, 0x18},
    {0x4c, 0x00},
    {0x87, 0x50}, // CTRL3: white pixel correction
    {0x88, 0x3f},
    {0xd7, 0x03},
    {0xd9, 0x10},
    {R_DVP_SP, 0x82},
    {0xc8, 0x08},
    {0xc9, 0x80},
    {0x7c, 0x00}, // BPADDR / BPDATA: SDE indirect registers
    {0x7d, 0x00},
    {0x7c, 0x03},
    {0x7d, 0x48},
    {0x7d, 0x48},
    {0x7c, 0x08},
    {0x7d, 0x20},
    {0x7d, 0x10},
    {0x7d, 0x0e},
    {0x90, 0x00}, // gamma
    {0x91, 0x0e},
    {0x91, 0x1a},
    {0x91, 0x31},
    {0x91, 0x5a},
    {0x91, 0x69},
    {0x91, 0x75},
    {0x91, 0x7e},
    {0x91, 0x88},
    {0x91, 0x8f},
    {0x91, 0x96},
    {0x91, 0xa3},
    {0x91, 0xaf},
    {0x91, 0xc4},
    {0x91, 0xd7},
    {0x91, 0xe8},
    {0x91, 0x20},
    {0x92, 0x00},
    {0x93, 0x06},
    {0x93, 0xe3},
    {0x93, 0x05},
    {0x93, 0x05},
    {0x93, 0x00},
    {0x93, 0x04},
    {0x93, 0x00},
    {0x93, 0x00},
    {0x93, 0x00},
    {0x93, 0x00},
    {0x93, 0x00},
    {0x93, 0x00},
    {0x93, 0x00},
    {0x96, 0x00},
    {0x97, 0x08},
    {0x97, 0x19},
    {0x97, 0x02},
    {0x97, 0x0c},
    {0x97, 0x24},
    {0x97, 0x30},
    {0x97, 0x28},
    {0x97, 0x26},
    {0x97, 0x02},
    {0x97, 0x98},
    {0x97, 0x80},
    {0x97, 0x00},
    {0x97, 0x00},
    {0xa4, 0x00},
    {0xa8, 0x00},
    {0xc5, 0x11},
    {0xc6, 0x51},
    {0xbf, 0x80},
    {0xc7, 0x10},
    {0xb6, 0x66},
    {0xb8, 0xa5},
    {0xb7, 0x64},
    {0xb9, 0x7c},
    {0xb3, 0xaf},
    {0xb4, 0x97},
    {0xb5, 0xff},
    {0xb0, 0xc5},
    {0xb1, 0x94},
    {0xb2, 0x0f},
    {0xc4, 0x5c},
    {0xc3, 0xfd}, // CTRL1
    {0x7f, 0x00},
    {0xe5, 0x1f},
    {0xe1, 0x67},
    {0xdd, 0x7f},
    {0xda, 0x00}, // IMAGE_MODE: YUV until the JPEG table
    {0xe0, 0x00}, // RESET: release
    {R_BYPASS, R_BYPASS_DSP},
}};

/// SVGA sensor timing (800 × 600), scaled by the DSP to 640 × 480. From esp32-camera's
/// `ov2640_settings_to_svga` plus the zoom output size `set_window` writes for VGA.
inline constexpr std::array<RegisterValue, 42> MODE_VGA{{
    {BANK_SEL, BANK_SENSOR},
    {COM7, 0x40}, // SVGA
    {0x03, 0x0a}, // COM1
    {0x32, 0x09}, // REG32
    {0x17, 0x11}, // HSTART
    {0x18, 0x43}, // HSTOP
    {0x19, 0x00}, // VSTART
    {0x1a, 0x4b}, // VSTOP
    {0x37, 0xc0},
    {0x4f, 0xca}, // BD50
    {0x50, 0xa8}, // BD60
    {0x5a, 0x23},
    {0x6d, 0x00},
    {0x3d, 0x38},
    {0x39, 0x92},
    {0x35, 0xda},
    {0x22, 0x1a},
    {0x37, 0xc3},
    {0x23, 0x00},
    {0x34, 0xc0}, // ARCOM2
    {0x06, 0x88},
    {0x07, 0xc0},
    {0x0d, 0x87}, // COM4
    {0x0e, 0x41},
    {0x42, 0x03},
    {0x4c, 0x00},
    {BANK_SEL, BANK_DSP},
    {0xe0, 0x04}, // RESET: DVP
    {0xc0, 0x64}, // HSIZE8: 800 / 8
    {0xc1, 0x4b}, // VSIZE8: 600 / 8
    {0x8c, 0x00}, // SIZEL
    {0x51, 0xc8}, // HSIZE: 800 / 4
    {0x52, 0x96}, // VSIZE: 600 / 4
    {0x53, 0x00}, // XOFFL
    {0x54, 0x00}, // YOFFL
    {0x55, 0x00}, // VHYX
    {0x57, 0x00}, // TEST
    {0x86, 0x3d}, // CTRL2: DCW and the default blocks
    {0x50, 0x80}, // CTRLI: LP_DP
    {0x5a, 0xa0}, // ZMOW: 640 / 4
    {0x5b, 0x78}, // ZMOH: 480 / 4
    {0x5c, 0x00}, // ZMHH
}};

/// UXGA sensor timing (1600 × 1200), output unscaled. From esp32-camera's
/// `ov2640_settings_to_uxga` plus the zoom output size `set_window` writes for UXGA.
inline constexpr std::array<RegisterValue, 41> MODE_UXGA{{
    {BANK_SEL, BANK_SENSOR},
    {COM7, 0x00}, // UXGA
    {0x03, 0x0f}, // COM1
    {0x32, 0x36}, // REG32
    {0x17, 0x11}, // HSTART
    {0x18, 0x75}, // HSTOP
    {0x19, 0x01}, // VSTART
    {0x1a, 0x97}, // VSTOP
    {0x3d, 0x34},
    {0x4f, 0xbb}, // BD50
    {0x50, 0x9c}, // BD60
    {0x5a, 0x57},
    {0x6d, 0x80},
    {0x39, 0x82},
    {0x23, 0x00},
    {0x07, 0xc0},
    {0x4c, 0x00},
    {0x35, 0x88},
    {0x22, 0x0a},
    {0x37, 0x40},
    {0x34, 0xa0}, // ARCOM2
    {0x06, 0x02},
    {0x0d, 0xb7}, // COM4
    {0x0e, 0x01},
    {0x42, 0x83},
    {BANK_SEL, BANK_DSP},
    {0xe0, 0x04}, // RESET: DVP
    {0xc0, 0xc8}, // HSIZE8: 1600 / 8
    {0xc1, 0x96}, // VSIZE8: 1200 / 8
    {0x8c, 0x00}, // SIZEL
    {0x51, 0x90}, // HSIZE: (1600 / 4) & 0xFF
    {0x52, 0x2c}, // VSIZE: (1200 / 4) & 0xFF
    {0x53, 0x00}, // XOFFL
    {0x54, 0x00}, // YOFFL
    {0x55, 0x88}, // VHYX: HSIZE and VSIZE bit 8
    {0x57, 0x00}, // TEST
    {0x86, 0x3d}, // CTRL2: DCW and the default blocks
    {0x50, 0x00}, // CTRLI
    {0x5a, 0x90}, // ZMOW: (1600 / 4) & 0xFF
    {0x5b, 0x2c}, // ZMOH: (1200 / 4) & 0xFF
    {0x5c, 0x05}, // ZMHH: ZMOW bit 8, ZMOH bit 8
}};

/// JPEG output, written after every mode change. From esp32-camera's `ov2640_settings_jpeg3`,
/// with IMAGE_MODE's HREF timing left as the sensor's.
inline constexpr std::array<RegisterValue, 13> JPEG{{
    {BANK_SEL, BANK_DSP},
    {0xe0, 0x14}, // RESET: JPEG and DVP
    {0xda, 0x10}, // IMAGE_MODE: JPEG
    {0xd7, 0x03},
    {0xe1, 0x77},
    {0xe5, 0x1f},
    {0xd9, 0x10},
    {0xdf, 0x80},
    {0x33, 0x80},
    {0x3c, 0x10},
    {0xeb, 0x30},
    {0xdd, 0x7f},
    {0xe0, 0x00}, // RESET: release
}};

} // namespace esp32::ov2640
