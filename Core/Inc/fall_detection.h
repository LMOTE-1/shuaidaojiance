#ifndef __FALL_DETECTION_H
#define __FALL_DETECTION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef struct {
  float fall_angle_threshold;
  uint8_t fall_confirm_count;
  float impact_high_threshold;
  float impact_low_threshold;
  uint8_t impact_latch_count;
  float still_threshold;
  uint8_t still_confirm_count;
  float recover_angle_threshold;
  uint8_t recover_confirm_count;
} FallDetectionConfig;

typedef struct {
  float pitch;
  float roll;
  float total_g;
  uint8_t impact_detected;
  uint8_t still_flag;
  uint8_t fall_detected;
  uint8_t fall_state;
  uint8_t confirm_count;
  uint8_t recover_flag;
} FallDetectionOutput;

typedef struct {
  FallDetectionConfig cfg;

  uint8_t fall_detected;
  uint8_t fall_state;
  uint8_t confirm_count;
  uint8_t fall_latched;

  uint8_t recover_count;
  uint8_t recover_flag;

  uint8_t impact_latch;
  uint8_t impact_count;
  uint8_t impact_detected;

  float last_total_g;
  uint8_t still_count;
  uint8_t still_flag;
} FallDetectionContext;

FallDetectionConfig FallDetection_DefaultConfig(void);
void FallDetection_Init(FallDetectionContext *ctx, const FallDetectionConfig *cfg);
void FallDetection_Update(FallDetectionContext *ctx, float ax_g, float ay_g, float az_g, FallDetectionOutput *out);

#ifdef __cplusplus
}
#endif

#endif
