#ifndef CAN_ACTIVITY_H
#define CAN_ACTIVITY_H
#include <stdint.h>

/* CAN2 only. Counters wrap at 2^32. An incomplete peak is UINT16_MAX. */
typedef struct {
  uint32_t idle, rx, tx, invalid, gaps, errors;
  uint16_t peak_permille;
  uint8_t tec, rec, last_lec, flags;
} CanActivityReport;

enum { ACTIVITY_DMA_FAULT = 1, ACTIVITY_CEL_SATURATED = 2 };
void CanActivity_Start(void);
void CanActivity_Service(CanActivityReport *out);
#endif
