#pragma once

#include "board/drivers/drivers.h"
#include "opendbc/safety/ignition.h"

uint32_t safety_tx_blocked = 0;
uint32_t safety_rx_invalid = 0;
uint32_t tx_buffer_overflow = 0;
uint32_t rx_buffer_overflow = 0;

can_health_t can_health[PANDA_CAN_CNT] = {{0}, {0}, {0}};

bool can_silent = true;
bool can_loopback = false;

// ********************* instantiate queues *********************
#define can_buffer(x, size) \
  static CANPacket_t elems_##x[size]; \
  extern can_ring can_##x; \
  can_ring can_##x = { .w_ptr = 0, .r_ptr = 0, .fifo_size = (size), .elems = (CANPacket_t *)&(elems_##x) };

#define CAN_RX_BUFFER_SIZE 4096U
#define CAN_TX_BUFFER_SIZE 416U

#ifdef STM32H7
// ITCM RAM and DTCM RAM are the fastest for Cortex-M7 core access
__attribute__((section(".axisram"))) can_buffer(rx_q, CAN_RX_BUFFER_SIZE)
__attribute__((section(".itcmram"))) can_buffer(tx1_q, CAN_TX_BUFFER_SIZE)
__attribute__((section(".itcmram"))) can_buffer(tx2_q, CAN_TX_BUFFER_SIZE)
#else  // kept for PC
can_buffer(rx_q, CAN_RX_BUFFER_SIZE)
can_buffer(tx1_q, CAN_TX_BUFFER_SIZE)
can_buffer(tx2_q, CAN_TX_BUFFER_SIZE)
#endif
can_buffer(tx3_q, CAN_TX_BUFFER_SIZE)

// FIXME:
// cppcheck-suppress misra-c2012-9.3
can_ring *can_queues[PANDA_CAN_CNT] = {&can_tx1_q, &can_tx2_q, &can_tx3_q};

// ********************* interrupt safe queue *********************
bool can_pop(can_ring *q, CANPacket_t *elem) {
  bool ret = false;

  ENTER_CRITICAL();
  if (q->w_ptr != q->r_ptr) {
    *elem = q->elems[q->r_ptr];
    if ((q->r_ptr + 1U) == q->fifo_size) {
      q->r_ptr = 0;
    } else {
      q->r_ptr += 1U;
    }
    ret = true;
  }
  EXIT_CRITICAL();

  return ret;
}

bool can_push(can_ring *q, const CANPacket_t *elem) {
  bool ret = false;
  uint32_t next_w_ptr;

  ENTER_CRITICAL();
  if ((q->w_ptr + 1U) == q->fifo_size) {
    next_w_ptr = 0;
  } else {
    next_w_ptr = q->w_ptr + 1U;
  }
  if (next_w_ptr != q->r_ptr) {
    q->elems[q->w_ptr] = *elem;
    q->w_ptr = next_w_ptr;
    ret = true;
  }
  EXIT_CRITICAL();
  if (!ret) {
    print("can_push failed!\n");
  }
  return ret;
}

uint32_t can_slots_empty(const can_ring *q) {
  uint32_t ret = 0;

  ENTER_CRITICAL();
  if (q->w_ptr >= q->r_ptr) {
    ret = q->fifo_size - 1U - q->w_ptr + q->r_ptr;
  } else {
    ret = q->r_ptr - q->w_ptr - 1U;
  }
  EXIT_CRITICAL();

  return ret;
}

void can_clear(can_ring *q) {
  ENTER_CRITICAL();
  q->w_ptr = 0;
  q->r_ptr = 0;
  EXIT_CRITICAL();
  // handle TX buffer full with zero ECUs awake on the bus
  refresh_can_tx_slots_available();
}

// assign CAN numbering
// bus num: CAN Bus numbers in panda, sent to/from USB
//    Min: 0; Max: 127; Bit 7 marks message as receipt (bus 129 is receipt for but 1)
// cans: Look up MCU can interface from bus number
// can number: numeric lookup for MCU CAN interfaces (0 = CAN1, 1 = CAN2, etc);
// bus_lookup: Translates from 'can number' to 'bus number'.
// can_num_lookup: Translates from 'bus number' to 'can number'.
// forwarding bus: If >= 0, forward all messages from this bus to the specified bus.

// Helpers
// Panda:       Bus 0=CAN1   Bus 1=CAN2   Bus 2=CAN3
bus_config_t bus_config[PANDA_CAN_CNT] = {
  { .bus_lookup = 0U, .can_num_lookup = 0U, .can_speed = 5000U, .can_data_speed = 20000U, .canfd_auto = false, .canfd_enabled = false, .brs_enabled = false, .canfd_non_iso = false },
  { .bus_lookup = 1U, .can_num_lookup = 1U, .can_speed = 5000U, .can_data_speed = 20000U, .canfd_auto = false, .canfd_enabled = false, .brs_enabled = false, .canfd_non_iso = false },
  { .bus_lookup = 2U, .can_num_lookup = 2U, .can_speed = 5000U, .can_data_speed = 20000U, .canfd_auto = false, .canfd_enabled = false, .brs_enabled = false, .canfd_non_iso = false },
};

void can_init_all(void) {
  for (uint8_t i=0U; i < PANDA_CAN_CNT; i++) {
    bus_config[i].canfd_enabled = false;
    can_clear(can_queues[i]);
    (void)can_init(i);
  }
}

void can_set_orientation(bool flipped) {
  bus_config[0].bus_lookup = flipped ? 2U : 0U;
  bus_config[0].can_num_lookup = flipped ? 2U : 0U;
  bus_config[2].bus_lookup = flipped ? 0U : 2U;
  bus_config[2].can_num_lookup = flipped ? 0U : 2U;
}

bool can_tx_check_min_slots_free(uint32_t min) {
  return
    (can_slots_empty(&can_tx1_q) >= min) &&
    (can_slots_empty(&can_tx2_q) >= min) &&
    (can_slots_empty(&can_tx3_q) >= min);
}

static uint8_t calculate_checksum(const uint8_t *dat, uint32_t len) {
  uint8_t checksum = 0U;
  for (uint32_t i = 0U; i < len; i++) {
    checksum ^= dat[i];
  }
  return checksum;
}

void can_set_checksum(CANPacket_t *packet) {
  packet->checksum = 0U;
  packet->checksum = calculate_checksum((uint8_t *) packet, CANPACKET_HEAD_SIZE + GET_LEN(packet));
}

bool can_check_checksum(CANPacket_t *packet) {
  return (calculate_checksum((uint8_t *) packet, CANPACKET_HEAD_SIZE + GET_LEN(packet)) == 0U);
}

#define HONDA_PT_STEER_BYPASS_PARAM 256U
// Predictive mode: instead of firing a fixed delay after the radar's frame, estimate the radar's
// 100 Hz phase and fire HONDA_PT_STEER_LEAD_US *before* the next slot. The radar controller then
// finds the bus busy, defers, and its copy carries the same counter we already sent, so the EPS
// acts on ours and ignores the radar's repeat.
#define HONDA_PT_STEER_PREDICTIVE_PARAM 512U
#define HONDA_PT_STEER_BYPASS_TIMEOUT_US 25000U
#define HONDA_PT_STEER_BYPASS_DELAY_US 1000U  // legacy post-RX delay (non-predictive)
#define HONDA_PT_STEER_PERIOD_NOM_US 10000U
#define HONDA_PT_STEER_PERIOD_MIN_US 8000U
#define HONDA_PT_STEER_PERIOD_MAX_US 12000U
#define HONDA_PT_STEER_LEAD_NOM_US 400U       // must exceed one 0xE4 frame time (~230 us @ 500 kbit/s)
#define HONDA_PT_STEER_LEAD_MIN_US 300U
#define HONDA_PT_STEER_LEAD_MAX_US 2500U
#define HONDA_PT_STEER_LEAD_STEP_UP_US 50U
#define HONDA_PT_STEER_LEAD_STEP_DOWN_US 5U
#define HONDA_PT_STEER_RETRY_WINDOW_US 1500U

static CANPacket_t honda_pt_steer_buf;
static uint32_t honda_pt_steer_ts = 0U;
static bool honda_pt_steer_pending = false;
static uint32_t honda_pt_steer_fire_ts = 0U;
static uint8_t honda_pt_steer_radar_cnt = 0U;
static bool honda_pt_steer_armed = false;

// Predictive scheduler state (only used when HONDA_PT_STEER_PREDICTIVE_PARAM is set)
static uint32_t honda_pt_steer_period_us = HONDA_PT_STEER_PERIOD_NOM_US;
static uint32_t honda_pt_steer_lead_us = HONDA_PT_STEER_LEAD_NOM_US;
static uint32_t honda_pt_steer_last_rx_ts = 0U;
static uint32_t honda_pt_steer_last_fire_ts = 0U;
static uint8_t honda_pt_steer_obs_cnt = 0U;
static bool honda_pt_steer_obs_valid = false;
static bool honda_pt_steer_fired = false;
static bool honda_pt_steer_eps_active = false;

static bool honda_pt_steer_bypass_enabled(void) {
  return (current_safety_mode == SAFETY_HONDA_BOSCH) &&
         ((current_safety_param & (HONDA_PT_STEER_BYPASS_PARAM | HONDA_PT_STEER_PREDICTIVE_PARAM)) != 0U);
}

static bool honda_pt_steer_predictive(void) {
  return (current_safety_param & HONDA_PT_STEER_PREDICTIVE_PARAM) != 0U;
}

static void honda_pt_steer_tx(uint32_t now) {
  uint32_t age_us = now - honda_pt_steer_ts;
  if (honda_pt_steer_pending && (controls_allowed || controls_allowed_lateral) &&
      (age_us < HONDA_PT_STEER_BYPASS_TIMEOUT_US)) {
    CANPacket_t out = honda_pt_steer_buf;
    if (honda_pt_steer_predictive()) {
      uint8_t next_cnt = (honda_pt_steer_radar_cnt + 1U) & 0x3U;
      // Preserve bits 6-7 (STEER_DOWN_TO_ZERO / HAPTIC_WARNING); only replace the counter (4-5).
      out.data[4] = (uint8_t)((out.data[4] & 0xC0U) | (next_cnt << 4U));
      // Recompute 4-bit Honda checksum for 0xE4 (len 5)
      uint8_t sum = 0xEU + 0x4U;
      for (uint32_t j = 0U; j < 5U; j++) {
        uint8_t b = out.data[j];
        sum += (uint8_t)(b & 0xFU) + (uint8_t)(b >> 4U);
      }
      out.data[4] |= (uint8_t)((8U - sum) & 0xFU);
    }
    // Non-predictive: the host's RadarSteerBypass already packed the counter (and its Honda
    // checksum) from the radar phase + EPS feedback. Keep it. Forcing radar+1 here produced a
    // 50% odd/even acceptance split (the EPS accepts one parity and ignores the other).
    can_set_checksum(&out);
    tx_buffer_overflow += can_push(can_queues[1], &out) ? 0U : 1U;
    process_can(CAN_NUM_FROM_BUS_NUM(1));
    honda_pt_steer_last_fire_ts = now;
    honda_pt_steer_fired = true;
  } else {
    honda_pt_steer_pending = false;
  }
}

static void honda_pt_steer_bypass_rx(const CANPacket_t *to_push) {
  if (!honda_pt_steer_bypass_enabled()) {
    return;
  }
  uint32_t now = microsecond_timer_get();
  const bool is_radar_steer = (to_push->bus == 1U) && (to_push->addr == 0xE4U) && (GET_LEN(to_push) == 5U);
  uint8_t radar_cnt = is_radar_steer ? (uint8_t)((to_push->data[4] >> 4U) & 0x3U) : 0U;
  // A repeated counter is the radar's arbitration retry, not a new slot.
  const bool radar_new = is_radar_steer && (!honda_pt_steer_obs_valid || (radar_cnt != honda_pt_steer_obs_cnt));

  // EPS latch, used for the lead feedback loop: STEER_STATUS.STEER_CONTROL_ACTIVE = data[4] bit 3
  if ((to_push->bus == 1U) && (to_push->addr == 0x18FU) && (GET_LEN(to_push) >= 5U)) {
    honda_pt_steer_eps_active = (to_push->data[4] & 0x08U) != 0U;
  }

  if (honda_pt_steer_predictive()) {
    // Fire only in the gap before the radar's *next* frame. If this callback is the radar's new
    // frame itself, we are already too late: skip this slot rather than collide on the same ID.
    if (honda_pt_steer_pending && honda_pt_steer_obs_valid && !honda_pt_steer_fired && !radar_new &&
        ((int32_t)(now - honda_pt_steer_fire_ts) >= 0)) {
      honda_pt_steer_tx(now);
    }

    if (radar_new) {
      // When the radar's copy is just our arbitration retry, anchor the phase model to the nominal
      // slot instead, so the retry does not push the next fire late.
      uint32_t ref = now;
      if (honda_pt_steer_fired && ((now - honda_pt_steer_last_fire_ts) < HONDA_PT_STEER_RETRY_WINDOW_US)) {
        ref = honda_pt_steer_last_fire_ts + honda_pt_steer_lead_us;
      }
      if (honda_pt_steer_last_rx_ts != 0U) {
        uint32_t dt = ref - honda_pt_steer_last_rx_ts;
        if ((dt >= HONDA_PT_STEER_PERIOD_MIN_US) && (dt <= HONDA_PT_STEER_PERIOD_MAX_US)) {
          int32_t err = (int32_t)dt - (int32_t)honda_pt_steer_period_us;
          honda_pt_steer_period_us = (uint32_t)((int32_t)honda_pt_steer_period_us + err / 8);
        }
      }
      honda_pt_steer_fired = false;
      honda_pt_steer_obs_cnt = radar_cnt;
      honda_pt_steer_obs_valid = true;
      honda_pt_steer_last_rx_ts = ref;
      honda_pt_steer_radar_cnt = radar_cnt;
      honda_pt_steer_fire_ts = ref + honda_pt_steer_period_us - honda_pt_steer_lead_us;
    }
  } else {
    // Legacy post-RX path: arm after the radar frame, fire a fixed delay later.
    if (is_radar_steer) {
      if (honda_pt_steer_pending) {
        honda_pt_steer_radar_cnt = radar_cnt;
        honda_pt_steer_fire_ts = now + HONDA_PT_STEER_BYPASS_DELAY_US;
        honda_pt_steer_armed = true;
      } else {
        honda_pt_steer_armed = false;
      }
    }
    if (honda_pt_steer_armed && ((int32_t)(now - honda_pt_steer_fire_ts) >= 0)) {
      honda_pt_steer_armed = false;
      honda_pt_steer_tx(now);
    }
  }

  // Lead feedback: while requesting torque, an inactive EPS means the radar's copy won. Fire
  // earlier (larger lead); back off slowly when winning. Evaluated once per radar frame.
  if (radar_new && honda_pt_steer_predictive() && honda_pt_steer_pending &&
      ((honda_pt_steer_buf.data[2] & 0x80U) != 0U)) {
    if (!honda_pt_steer_eps_active) {
      uint32_t next = honda_pt_steer_lead_us + HONDA_PT_STEER_LEAD_STEP_UP_US;
      honda_pt_steer_lead_us = (next > HONDA_PT_STEER_LEAD_MAX_US) ? HONDA_PT_STEER_LEAD_MAX_US : next;
    } else {
      honda_pt_steer_lead_us = (honda_pt_steer_lead_us > (HONDA_PT_STEER_LEAD_MIN_US + HONDA_PT_STEER_LEAD_STEP_DOWN_US))
                               ? (honda_pt_steer_lead_us - HONDA_PT_STEER_LEAD_STEP_DOWN_US)
                               : HONDA_PT_STEER_LEAD_MIN_US;
    }
  }
}

void can_send(CANPacket_t *to_push, uint8_t bus_number, bool skip_tx_hook) {
  if (skip_tx_hook || safety_tx_hook(to_push) != 0) {
    if (!skip_tx_hook && honda_pt_steer_bypass_enabled() &&
        (bus_number == 1U) && (to_push->addr == 0xE4U) && (GET_LEN(to_push) == 5U)) {
      ENTER_CRITICAL();
      if ((to_push->data[2] & 0x80U) != 0U) {
        honda_pt_steer_buf = *to_push;
        honda_pt_steer_ts = microsecond_timer_get();
        honda_pt_steer_pending = true;
      } else {
        honda_pt_steer_pending = false;
        honda_pt_steer_armed = false;
      }
      EXIT_CRITICAL();
      return;
    }
    if (bus_number < PANDA_CAN_CNT) {
      // add CAN packet to send queue
      tx_buffer_overflow += can_push(can_queues[bus_number], to_push) ? 0U : 1U;
      process_can(CAN_NUM_FROM_BUS_NUM(bus_number));
    }
  } else {
    safety_tx_blocked += 1U;
    to_push->returned = 0U;
    to_push->rejected = 1U;

    // data changed
    can_set_checksum(to_push);
    rx_buffer_overflow += can_push(&can_rx_q, to_push) ? 0U : 1U;
  }
}

bool is_speed_valid(uint32_t speed, const uint32_t *all_speeds, uint8_t len) {
  bool ret = false;
  for (uint8_t i = 0U; i < len; i++) {
    if (all_speeds[i] == speed) {
      ret = true;
    }
  }
  return ret;
}
