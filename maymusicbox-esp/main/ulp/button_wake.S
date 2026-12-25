#include "soc/soc_ulp.h"
#include "soc/rtc_io_reg.h"
#include "soc/rtc_cntl_reg.h"

// Bit 27 of RTC_CNTL_LOW_POWER_ST_REG: main CPU is running (RTC FSM idle).
#define RTC_CNTL_MAIN_STATE_IN_IDLE_BIT 27

// rtc gpio 0 3 4 5 8 9
// 0011 0011 1001
#define BUTTON_RTC_GPIO_MASK 0x0339

#define DEBOUNCE_MASK 0xF00F
#define DEBOUNCE_UP ((0xFFFF >> 2) & DEBOUNCE_MASK)
#define DEBOUNCE_DOWN ((0xFFFF << 14) & DEBOUNCE_MASK)

#define SAMPLE_FULL 16
#define INCREMENTAL_SAMPLE (SAMPLE_FULL/2)

        .global samples_filled
        .bss
samples_filled:
        .long 0

        .global all_off
all_off:
        .long 0

        .global last_button_state
last_button_state:
        .long 0

        .global tmp_button_state
tmp_button_state:
        .long 0

        .global debug_r0
debug_r0:
        .long 0

        .global debug_r1
debug_r1:
        .long 0

        .global debug_r2
debug_r2:
        .long 0
        .data

// Definte a 16-bit button history. High-bytes are empty.
// Each entry is 3 words: RTC pin number, sample history, and the debounced
// on/off state last computed for the button (used for hysteresis).
// sw6 - rtc_gpio0
// sw5 - rtc_gpio3
// sw4 - rtc_gpio4
// sw3 - rtc_gpio5
// sw2 - rtc_gpio9
// sw1 - rtc_gpio8
#define BUTTON_HISTORY_PIN_OFFSET 0
#define BUTTON_HISTORY_HISTORY_OFFSET 4
#define BUTTON_HISTORY_STATE_OFFSET 8
#define BUTTON_HISTORY_ENTRY_WORDS 3
#define BUTTON_HISTORY_ARRAY_WORDS (6 * BUTTON_HISTORY_ENTRY_WORDS)
        .global button_history
button_history:
        .global button_history0
button_history0:
        .long 0
        .long 0x0000FFFF
        .long 0
        .global button_history1
button_history1:
        .long 0
        .long 0x0000FFFF
        .long 0
        .global button_history2
button_history2:
        .long 0
        .long 0x0000FFFF
        .long 0
        .global button_history3
button_history3:
        .long 0
        .long 0x0000FFFF
        .long 0
        .global button_history4
button_history4:
        .long 0
        .long 0x0000FFFF
        .long 0
        .global button_history5
button_history5:
        .long 0
        .long 0x0000FFFF
        .long 0

// Program code here.
        .text
        .global entry
entry:
        JUMPS slow_poll, 1, LT
        JUMPS sample_buttons, 2, LT
        // On unknown stage, reset to 0 and halt.
        JUMP start_slow_poll

// Slow polling mode. This is used in deep sleep look for any gpio
// activity. On activity, makes the ULP wake faster and moves to
// sample buttons.
start_slow_poll:
        SLEEP 0
        STAGE_RST
        HALT

slow_poll:
        // Sample all the GPIOs now and start_sampling if any
        // of them are on.
        READ_RTC_REG(RTC_GPIO_IN_REG, RTC_GPIO_IN_NEXT_S, 16)
        MOVE R3, R0  // Save slow-poll GPIO snapshot to R3
        AND R1, R0, BUTTON_RTC_GPIO_MASK
        SUB R0, R1, BUTTON_RTC_GPIO_MASK  // Ensure none are set.

        JUMPR start_sampling, 0, GT
        HALT

start_sampling:
        // Signal not everything is off.
        MOVE R0, all_off
        MOVE R1, 0
        ST R1, R0, 0

        // Reset samples_filled
        MOVE R0, 0
        MOVE R1, samples_filled
        ST R0, R1, 0

        MOVE R0, tmp_button_state
        MOVE R1, 0
        ST R1, R0, 0

        MOVE R0, last_button_state
        MOVE R1, 0
        ST R1, R0, 0

        MOVE R0, debug_r0
        ST R3, R0, 0

        // Reset history to "all released" and the debounced state to off.
        MOVE R0, 0
reset_history:
        ADD R2, R0, button_history
        MOVE R1, 0xFFFF
        ST R1, R2, BUTTON_HISTORY_HISTORY_OFFSET
        MOVE R1, 0
        ST R1, R2, BUTTON_HISTORY_STATE_OFFSET
        ADD R0, R0, BUTTON_HISTORY_ENTRY_WORDS
        JUMPR reset_history, BUTTON_HISTORY_ARRAY_WORDS, LT

        // Move to stage 2. Load GPIO back to R0 tne start sampling
        SLEEP 1
        STAGE_INC 1
        MOVE R0, R3  // Restore the GPIO snapshot saved from slow_poll.
        JUMP sample_buttons_no_read_gpio

// Sample Buttons mode produces a continuous 16-bit history of all the
// buttons, polling with a period of 5ms/16 for a 5ms debounce. If any
// button looks on after debounce, a wake signal is sent and then this
// data is read asynchronously by the main program. When no button
// activity is detected anywhere, the ULP is moved back to slow_poll mode.
sample_buttons:
        // Update history for all gpios.
        READ_RTC_REG(RTC_GPIO_IN_REG, RTC_GPIO_IN_NEXT_S, 16)

        // Use this label if GPIO data already in R0 from slow-poll.
sample_buttons_no_read_gpio:

        // Set R1 = current gpio sample.
        // Set R0 = entry offset from button_history
        AND R1, R0, BUTTON_RTC_GPIO_MASK
        MOVE R0, 0

push_history:
        // Set R2 = pin number for entry
        ADD R0, R0, button_history
        LD R2, R0, BUTTON_HISTORY_PIN_OFFSET

        // Set R3 = 1 if pin number is on in R1
        RSH R3, R1, R2
        AND R3, R3, 1
        
        // Load R2 with the history and then OR R3 into it.
        LD R2, R0, BUTTON_HISTORY_HISTORY_OFFSET
        LSH R2, R2, 1
        OR R2, R2, R3
        ST R2, R0, BUTTON_HISTORY_HISTORY_OFFSET

        // Move R0 forward to next entry
        ADD R0, R0, BUTTON_HISTORY_ENTRY_WORDS
        SUB R0, R0, button_history
        JUMPR push_history, BUTTON_HISTORY_ARRAY_WORDS, LT

        // All histories updated.
        // Increment samples filled counter and calculate button state.
        // Folding button state calculation into previous loop takes
        // too many registers.
        MOVE R1, samples_filled
        LD R0, R1, 0
        ADD R0, R0, 1
        ST R0, R1, 0

        // Only attempt to debounce when enough samples
        // have been collected.
        JUMPR start_debounce, SAMPLE_FULL, GE
        HALT

start_debounce:
        MOVE R0, 0
debounce:
        // set R1 = current history
        // set R3 = entry pointer
        // set R2 = calculated on-off state used by debounce_next
        // R0 is scratch plus conditional.
        ADD R3, R0, button_history
        LD R1, R3, BUTTON_HISTORY_HISTORY_OFFSET

        // Buttons are active low: a 0 sample means pressed.
        //
        // Test for a clean released->pressed edge.
        AND R0, R1, DEBOUNCE_MASK
        SUB R0, R0, DEBOUNCE_DOWN
        JUMPR debounce_not_down, 0, GT

        // Button looks like it was just pressed. Set history to all
        // pressed but keep the previous state for now: the middle samples
        // are not checked by the mask, so "on" is only reported once the
        // next batch of samples keeps the history at all 0s.
        MOVE R2, 0
        ST R2, R3, BUTTON_HISTORY_HISTORY_OFFSET
        LD R2, R3, BUTTON_HISTORY_STATE_OFFSET
        JUMP debounce_next

debounce_not_down:
        // Test for a clean pressed->released edge.
        AND R0, R1, DEBOUNCE_MASK
        SUB R0, R0, DEBOUNCE_UP
        JUMPR debounce_unknown, 0, GT

        // Button was just released. Set history to all released and
        // R2 to the off state.
        MOVE R2, 0xFFFF
        ST R2, R3, BUTTON_HISTORY_HISTORY_OFFSET
        MOVE R2, 0
        JUMP debounce_next

debounce_unknown:
        // No clean edge. A history of all 0s is solidly on and all 1s is
        // solidly off. Anything in between is bounce or noise, so keep the
        // previous state rather than reporting a release: a single stray
        // sample during a hold used to publish off-then-on, which restarted
        // the song. Note this does NOT clean the history.

        // All samples pressed: on.
        MOVE R2, 1
        MOVE R0, R1
        JUMPR debounce_next, 1, LT

        // All samples released (0xFFFF + 1 wraps to 0): off.
        MOVE R2, 0
        ADD R0, R1, 1
        JUMPR debounce_next, 1, LT

        // Mixed samples: keep the previous debounced state.
        LD R2, R3, BUTTON_HISTORY_STATE_OFFSET

debounce_next:
        // Remember the debounced state for next time.
        ST R2, R3, BUTTON_HISTORY_STATE_OFFSET

        // Update the button state bitvector base on
        // ON/OFF state in R2.
        MOVE R0, tmp_button_state
        LD R1, R0, 0
        LSH R1, R1, 1
        OR R1, R1, R2
        ST R1, R0, 0

        // Restore and increment R0 by one entry
        ADD R0, R3, BUTTON_HISTORY_ENTRY_WORDS
        SUB R0, R0, button_history
        JUMPR debounce, BUTTON_HISTORY_ARRAY_WORDS, LT

        // Reset sample count to 8 so it fills 1/2 the history
        // bits before publishing again.
        MOVE R0, samples_filled
        MOVE R1, INCREMENTAL_SAMPLE
        ST R1, R0, 0

        // Mask out the tmp_button_state for publication.
        MOVE R0, tmp_button_state
        LD R0, R0, 0
        AND R0, R0, 0x3F

        // Publish the button state
        MOVE R1, last_button_state
        ST R0, R1, 0

        // WAKE is silently dropped unless the RTC controller is either
        // running the main CPU (MAIN_STATE_IN_IDLE) or in deep sleep and
        // ready to wake (RDY_FOR_WAKEUP). While the chip is transitioning
        // into sleep neither bit is set, so spin until one is.
wait_wake_ready:
        READ_RTC_REG(RTC_CNTL_LOW_POWER_ST_REG, RTC_CNTL_MAIN_STATE_IN_IDLE_BIT, 1)
        MOVE R1, R0
        READ_RTC_FIELD(RTC_CNTL_LOW_POWER_ST_REG, RTC_CNTL_RDY_FOR_WAKEUP)
        OR R0, R0, R1
        JUMP wait_wake_ready, EQ
        WAKE

        // Reload the published state (R0 was clobbered by the check above).
        // If all buttons are off, move back to slow polling.
        MOVE R1, last_button_state
        LD R0, R1, 0
        JUMPR start_slow_poll, 1, LT
        HALT

