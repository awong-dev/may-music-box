#ifndef WAKE_H_
#define WAKE_H_

#include "esp_sleep.h"
#include "esp_intr_alloc.h"

void init_ulp();
void start_ulp();
void enter_sleep();

uint32_t get_wake_button_state();

// Renews the stay-awake lease. Returns false, without renewing, if the
// sleep task has already committed to entering deep sleep; callers should
// then drop whatever they were about to do. Any button still held is
// picked up again by the ULP once the chip is asleep.
bool IRAM_ATTR wake_incr();

// True once the sleep task has committed to entering deep sleep.
bool wake_sleep_committed();

esp_err_t register_button_wake_isr(intr_handler_t fn, void*arg);

#endif  // WAKE_H_
