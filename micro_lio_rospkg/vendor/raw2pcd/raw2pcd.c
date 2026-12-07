#include "raw2pcd.h"

#include "misc.h"
#include "vl53l9_calib_utils.h"
#include "algo/distance_calibration.h"
#include "algo/radial_to_perp.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

_Static_assert(sizeof(vl53l9_metadata_t) == 100U, "Unexpected VL53L9 metadata layout");
_Static_assert(sizeof(float) == 4U, "raw2pcd requires 32-bit float");
_Static_assert(sizeof(float_t) == sizeof(float), "VL53L9 algorithms require float_t to match float");

static vl53l9_calib_data_t calibration_data;
static distance_calibration_params_t distance_params;
static radial_to_perp_params_t geometry;
static float depth[RAW2PCD_POINTS];
static float center_x[RAW2PCD_POINTS];
static float distortion[RAW2PCD_POINTS];
static float focal;
static float y_center;
static bool initialized;

raw2pcd_status_t raw2pcd_init(uint8_t *calibration, size_t size)
{
  initialized = false;
  if((calibration == NULL) || (size != RAW2PCD_CALIB_SIZE) || (((uintptr_t)calibration % 2U) != 0U))
    return RAW2PCD_INVALID_ARGUMENT;

  vl53l9_calib_utils_parse_data(calibration, &calibration_data);
  vl53l9_algo_distance_calibration_init_default_params(&distance_params);
  distance_params.nlc_mode = 1U;
  vl53l9_algo_radial_to_perp_init_default_params(&geometry);
  geometry.residual_offset_x = calibration_data.residual_offset_x;
  geometry.residual_offset_y = calibration_data.residual_offset_y;
  focal = geometry.efl / (geometry.spad_size_um * 4.0f);
  y_center = ((float)RAW2PCD_HEIGHT * 2.0f + geometry.residual_offset_y) / 4.0f - 0.5f;
  initialized = true;
  return RAW2PCD_OK;
}

raw2pcd_status_t raw2pcd_convert(const uint8_t *frame, size_t frame_size, uint8_t *output, size_t output_size)
{
  if((frame == NULL) || (output == NULL) || (frame_size != RAW2PCD_FRAME_SIZE) || (output_size < RAW2PCD_OUTPUT_SIZE))
    return RAW2PCD_INVALID_ARGUMENT;
  if(!initialized)
    return RAW2PCD_NOT_INITIALIZED;
  
  uintptr_t frame_address = (uintptr_t)frame;
  uintptr_t output_address = (uintptr_t)output;
  if((frame_address <= output_address && output_address - frame_address < frame_size) ||
      (output_address < frame_address && frame_address - output_address < RAW2PCD_OUTPUT_SIZE))
    return RAW2PCD_INVALID_ARGUMENT;

  vl53l9_metadata_t metadata;
  memcpy(&metadata, frame + frame_size - sizeof(metadata), sizeof(metadata));
  if((metadata.frame_width != RAW2PCD_WIDTH) || (metadata.frame_height != RAW2PCD_HEIGHT) ||
      (metadata.binning != 2U) || (metadata.crop_enable != 0U) || ((metadata.nb_step != 6U) && (metadata.nb_step != 7U)))
    return RAW2PCD_UNSUPPORTED_FRAME;

  for(size_t i = 0U; i < RAW2PCD_POINTS; i++)
  {
    uint16_t raw_distance = get_u16(frame + 2U * i) & 0x7FFFU;
    float input = (float)raw_distance;
    size_t x = i % RAW2PCD_WIDTH;
    size_t y = i / RAW2PCD_WIDTH;
    float offset = (float)calibration_data.global_offset + (float)calibration_data.distance_offset[x * RAW2PCD_HEIGHT + y];
    uint8_t dss = (frame[RAW2PCD_POINTS * 6U + i / 2U] >> ((i % 2U) * 4U)) & 7U;
    if(raw_distance == 0U)
      depth[i] = 0.0f;
    else if(vl53l9_algo_distance_calibration(&input, &offset, &dss, &depth[i], &distance_params, 1U, metadata.nb_step) != 0)
      return RAW2PCD_ALGORITHM_ERROR;
  }

  if(vl53l9_algo_radial_to_perp(depth, depth, center_x, distortion, NULL, &geometry, RAW2PCD_WIDTH, RAW2PCD_HEIGHT, 2U) != 0)
    return RAW2PCD_ALGORITHM_ERROR;

  for(size_t i = 0U; i < RAW2PCD_POINTS; i++)
  {
    uint8_t *point = output + RAW2PCD_POINT_SIZE * i;
    uint16_t amplitude = get_u16(frame + RAW2PCD_POINTS * 2U + 2U * i);
    float z = depth[i];
    float scale = z / (distortion[i] * focal);
    float x = ((float)(i % RAW2PCD_WIDTH) - center_x[i]) * scale;
    float y = ((float)(i / RAW2PCD_WIDTH) - y_center) * scale;
    put_u16(point + 6U, amplitude);
    if(!isfinite(x) || !isfinite(y) || !isfinite(z) ||
        (z < 0.5f) || (z > 65535.0f) ||
        (x < -32767.0f) || (x > 32767.0f) ||
        (y < -32767.0f) || (y > 32767.0f))
    {
      put_u16(point, 0U);
      put_u16(point + 2U, 0U);
      put_u16(point + 4U, 0U);
      continue;
    }
    put_u16(point, (uint16_t)(int16_t)lroundf(x));
    put_u16(point + 2U, (uint16_t)(int16_t)lroundf(y));
    put_u16(point + 4U, (uint16_t)lroundf(z));
  }
  return RAW2PCD_OK;
}
