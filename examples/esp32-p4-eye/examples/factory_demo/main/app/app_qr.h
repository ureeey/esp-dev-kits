/*
 * app_qr.h - QR code capture & decode (WiFi config, stage 1 spike)
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Arm a one-shot QR decode on the next camera frame
 */
void app_qr_trigger_once(void);

/**
 * @brief Whether a QR decode is armed
 */
bool app_qr_is_pending(void);

/**
 * @brief Decode the QR code(s) in one camera frame (YUV420 O_UYY_E_VYY)
 *
 * PPA converts the frame to a 768x432 RGB565 PSRAM buffer; the green channel
 * feeds quirc. Results are printed to the serial console. Called from the
 * camera stream task on the next frame after app_qr_trigger_once().
 */
void app_qr_process_frame(uint8_t *yuv_buf, uint32_t w, uint32_t h);

#ifdef __cplusplus
}
#endif
