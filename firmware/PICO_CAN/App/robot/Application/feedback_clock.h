#ifndef ROBOT_FEEDBACK_CLOCK_H
#define ROBOT_FEEDBACK_CLOCK_H
#include "System/robot_config.h"
#include <stdbool.h>

/* Phase accumulator driven by the millisecond tick. At 300 Hz we publish
   three snapshots every ten ticks. A late tick sends only the newest one. */
typedef struct {
  uint32_t last_ms, phase;
} FeedbackClock;

static inline bool FeedbackClock_Due(FeedbackClock *clock, uint32_t now) {
  uint32_t elapsed = now - clock->last_ms;
  clock->last_ms = now;
  uint32_t phase = clock->phase + (elapsed % 1000U) * ROBOT_HOST_FEEDBACK_HZ;
  clock->phase = phase % 1000U;
  return elapsed >= 1000U || phase >= 1000U;
}
#endif
