#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <esp_err.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  EMOTION_EVENT_SHTXX_READING = 1,
  EMOTION_EVENT_RADAR_STATE = 2,
  EMOTION_EVENT_IR_TX = 3,
  EMOTION_EVENT_BUTTON = 4,
  EMOTION_EVENT_LED = 5,
  EMOTION_EVENT_HVAC_STATE = 6,
  EMOTION_EVENT_IR_LEARNING = 7,
  EMOTION_EVENT_OPT3004_READING = 8,
  EMOTION_EVENT_HVAC_SUBDEVICE_STATE = 9,
} emotion_event_type_t;

typedef struct emotion_event_listener *emotion_event_listener_handle_t;

typedef enum {
  EMOTION_BUTTON_INITIAL_PRESS = 0,
  EMOTION_BUTTON_SHORT_RELEASE,
  EMOTION_BUTTON_LONG_PRESS,
  EMOTION_BUTTON_LONG_RELEASE,
} emotion_button_action_t;

typedef enum {
  EMOTION_IR_LEARNING_STARTED = 0,
  EMOTION_IR_LEARNING_SUCCEEDED,
  EMOTION_IR_LEARNING_TIMEOUT,
  EMOTION_IR_LEARNING_CANCELLED,
  EMOTION_IR_LEARNING_RECEIVE_ERROR,
  EMOTION_IR_LEARNING_ENCODE_ERROR,
  EMOTION_IR_LEARNING_BIND_ERROR,
} emotion_ir_learning_status_t;

#define EMOTION_EVENT_RADAR_MAX_TARGETS 8

typedef struct {
  emotion_event_type_t type;
  int64_t timestamp_us;
  union {
    struct {
      int32_t temperature_centi_c;
      int32_t humidity_centi_percent;
      bool reachable;
    } shtxx;
    struct {
      bool occupied;
      uint8_t target_count;
      bool area_occupied[4];
      uint8_t area_target_count[4];
      float target_x[EMOTION_EVENT_RADAR_MAX_TARGETS];
      float target_y[EMOTION_EVENT_RADAR_MAX_TARGETS];
      float target_z[EMOTION_EVENT_RADAR_MAX_TARGETS];
    } radar;
    struct {
      bool success;
    } ir;
    struct {
      uint8_t id;
      emotion_button_action_t action;
    } button;
    struct {
      uint8_t id;
      uint8_t state;
    } led;
    struct {
      uint8_t power;
      uint8_t fan_mode;
      uint8_t mode;
      uint8_t temperature_c;
      bool command_succeeded;
    } hvac;
    struct {
      uint8_t did[16];
      uint8_t power;
      uint8_t fan_mode;
      uint8_t mode;
      uint8_t temperature_c;
      bool command_succeeded;
    } hvac_subdevice;
    struct {
      emotion_ir_learning_status_t status;
      uint8_t did[16];
      uint8_t power;
      uint8_t fan_mode;
      uint8_t mode;
      uint8_t temperature_c;
      uint16_t duration_count;
      int32_t error;
    } ir_learning;
    struct {
      int32_t lux;
      bool reachable;
    } opt3004;
  } data;
} emotion_product_event_t;

esp_err_t emotion_event_bus_init(void);
/* Button events retain order. All other event types are coalesced per type;
 * consumers receive the newest value after a task notification. */
esp_err_t emotion_event_publish(const emotion_product_event_t *event);
esp_err_t emotion_event_receive(emotion_product_event_t *event,
                                uint32_t timeout_ms);
/* Attach the sole Matter event consumer task. Non-button state publications
 * use notification index 1 to wake it without copying the full state into a
 * queue. */
esp_err_t emotion_event_consumer_attach_task(TaskHandle_t task);
esp_err_t emotion_event_listener_register(
    size_t queue_length, emotion_event_listener_handle_t *listener);
/* Attach a listener's Cloud/HA consumer task to notification index 1. */
esp_err_t emotion_event_listener_set_task(
    emotion_event_listener_handle_t listener, TaskHandle_t task);
esp_err_t emotion_event_listener_receive(emotion_event_listener_handle_t listener,
                                         emotion_product_event_t *event,
                                         uint32_t timeout_ms);
esp_err_t emotion_event_listener_unregister(
    emotion_event_listener_handle_t listener);

#ifdef __cplusplus
}
#endif
