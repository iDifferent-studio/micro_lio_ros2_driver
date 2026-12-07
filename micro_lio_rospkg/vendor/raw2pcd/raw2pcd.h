#ifndef RAW2PCD_H
#define RAW2PCD_H

#include <stddef.h>
#include <stdint.h>

#define RAW2PCD_WIDTH 54U
#define RAW2PCD_HEIGHT 42U
#define RAW2PCD_POINTS (RAW2PCD_WIDTH * RAW2PCD_HEIGHT)
#define RAW2PCD_POINT_SIZE 8U
#define RAW2PCD_OUTPUT_SIZE (RAW2PCD_POINTS * RAW2PCD_POINT_SIZE)
#define RAW2PCD_CALIB_SIZE 2332U
#define RAW2PCD_FRAME_SIZE ((RAW2PCD_POINTS * 6U) + (RAW2PCD_POINTS / 2U) + 100U)

typedef enum
{
  RAW2PCD_OK = 0,
  RAW2PCD_INVALID_ARGUMENT,
  RAW2PCD_NOT_INITIALIZED,
  RAW2PCD_UNSUPPORTED_FRAME,
  RAW2PCD_ALGORITHM_ERROR
} raw2pcd_status_t;

/* Calibration must be 2-byte aligned and read from the same sensor before ranging. */
raw2pcd_status_t raw2pcd_init(uint8_t *calibration, size_t size);

/* Output is row-major little-endian int16 x, int16 y, uint16 z in mm,
 * followed by uint16 raw amplitude. z == 0 marks a zero or out-of-range point.
 * No confidence, temporal denoising, or ST validity filters are applied.
 * Positive z does not guarantee a reliable measurement.
 * The raw frame and output must not overlap. This function is not reentrant.
 */
raw2pcd_status_t raw2pcd_convert(const uint8_t *frame, size_t frame_size, uint8_t *output, size_t output_size);

#endif
