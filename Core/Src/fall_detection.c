#include "fall_detection.h"

#include <math.h>
#include <string.h>

FallDetectionConfig FallDetection_DefaultConfig(void)
{
  FallDetectionConfig cfg;

  cfg.fall_angle_threshold = 45.0f;
  cfg.fall_confirm_count = 5;
  cfg.impact_high_threshold = 2.0f;
  cfg.impact_low_threshold = 0.5f;
  cfg.impact_latch_count = 5;
  cfg.still_threshold = 0.08f;
  cfg.still_confirm_count = 8;
  cfg.recover_angle_threshold = 20.0f;
  cfg.recover_confirm_count = 8;

  return cfg;
}

void FallDetection_Init(FallDetectionContext *ctx, const FallDetectionConfig *cfg)
{
  if (ctx == NULL) {
    return;
  }

  memset(ctx, 0, sizeof(*ctx));
  ctx->cfg = (cfg != NULL) ? *cfg : FallDetection_DefaultConfig();
}

void FallDetection_Update(FallDetectionContext *ctx, float ax_g, float ay_g, float az_g, FallDetectionOutput *out)
{
  float diff_g;
  float pitch;
  float roll;
  float total_g;

  if (ctx == NULL) {
    return;
  }

  total_g = sqrtf(ax_g * ax_g + ay_g * ay_g + az_g * az_g);
  pitch = atan2f(ax_g, sqrtf(ay_g * ay_g + az_g * az_g)) * 57.3f;
  roll = atan2f(ay_g, sqrtf(ax_g * ax_g + az_g * az_g)) * 57.3f;

  diff_g = fabsf(total_g - ctx->last_total_g);
  ctx->last_total_g = total_g;

  if (diff_g < ctx->cfg.still_threshold) {
    if (ctx->still_count < ctx->cfg.still_confirm_count) {
      ctx->still_count++;
    }
  } else if (ctx->still_count > 0) {
    ctx->still_count--;
  }

  ctx->still_flag = (ctx->still_count >= ctx->cfg.still_confirm_count) ? 1U : 0U;

  if (total_g > ctx->cfg.impact_high_threshold || total_g < ctx->cfg.impact_low_threshold) {
    ctx->impact_latch = 1U;
    ctx->impact_count = ctx->cfg.impact_latch_count;
  }

  if (ctx->impact_latch) {
    ctx->impact_detected = 1U;

    if (ctx->impact_count > 0) {
      ctx->impact_count--;
    } else {
      ctx->impact_latch = 0U;
    }
  } else {
    ctx->impact_detected = 0U;
  }

  if (fabsf(pitch) < ctx->cfg.recover_angle_threshold &&
      fabsf(roll) < ctx->cfg.recover_angle_threshold &&
      ctx->still_flag) {
    if (ctx->recover_count < ctx->cfg.recover_confirm_count) {
      ctx->recover_count++;
    }
  } else {
    ctx->recover_count = 0U;
  }

  ctx->recover_flag = (ctx->recover_count >= ctx->cfg.recover_confirm_count) ? 1U : 0U;

  if (ctx->fall_state == 0U) {
    if (ctx->impact_detected) {
      ctx->fall_state = 1U;
      ctx->confirm_count = 0U;
    }
  } else if (ctx->fall_state == 1U) {
    if (fabsf(pitch) > ctx->cfg.fall_angle_threshold || fabsf(roll) > ctx->cfg.fall_angle_threshold) {
      if (ctx->confirm_count < ctx->cfg.fall_confirm_count) {
        ctx->confirm_count++;
      }

      if (ctx->confirm_count >= ctx->cfg.fall_confirm_count) {
        ctx->fall_state = 2U;
      }
    } else {
      if (ctx->confirm_count > 0) {
        ctx->confirm_count--;
      }

      if (ctx->confirm_count == 0U && !ctx->impact_detected) {
        ctx->fall_state = 0U;
        ctx->fall_detected = 0U;
      }
    }
  } else if (ctx->fall_state == 2U) {
    if (!(fabsf(pitch) > ctx->cfg.fall_angle_threshold || fabsf(roll) > ctx->cfg.fall_angle_threshold)) {
      if (ctx->confirm_count > 0) {
        ctx->confirm_count--;
      }

      if (ctx->confirm_count == 0U) {
        ctx->fall_state = 0U;

        if (!ctx->fall_latched) {
          ctx->fall_detected = 0U;
        }
      }
    }
  }

  if (ctx->fall_state == 2U && ctx->still_flag) {
    ctx->fall_detected = 1U;
    ctx->fall_latched = 1U;
  }

  if (ctx->fall_latched) {
    ctx->fall_detected = 1U;

    if (ctx->recover_flag) {
      ctx->fall_latched = 0U;
      ctx->fall_detected = 0U;
      ctx->fall_state = 0U;
      ctx->confirm_count = 0U;
    }
  }

  if (out != NULL) {
    out->pitch = pitch;
    out->roll = roll;
    out->total_g = total_g;
    out->impact_detected = ctx->impact_detected;
    out->still_flag = ctx->still_flag;
    out->fall_detected = ctx->fall_detected;
    out->fall_state = ctx->fall_state;
    out->confirm_count = ctx->confirm_count;
    out->recover_flag = ctx->recover_flag;
  }
}
