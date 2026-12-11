#include "ir_general_entities.h"

#include <algorithm>
#include <map>
#include <string>
#include <vector>

#include "board_kv.h"
#include "entity_helpers.h"
#include "esphome.h"
#include "esphome/components/api/api_server.h"
#include "esphome/components/button/button.h"
#include "esphome/components/select/select.h"
#include "esphome/components/text/text.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"
#include "ir_ac.h"
#include "irda.h"

using namespace esphome;

static const char *TAG = "ir_gen_ent";
static const char *const GENERAL_IR_PREFIX = "genir_";

namespace {

static Device *s_ir_device = nullptr;
static text::Text *s_ir_learn_text = nullptr;
static text_sensor::TextSensor *s_ir_status_sensor = nullptr;

static TimerHandle_t s_ir_learn_timer = nullptr;
static uint32_t s_ir_learn_remain_s = 0;
static std::string s_ir_learn_key_name;

static void on_ir_learn_timer_tick(TimerHandle_t xTimer) {
  (void) xTimer;
  if (s_ir_learn_remain_s > 1) {
    s_ir_learn_remain_s--;
    if (s_ir_status_sensor != nullptr) {
      char msg[64];
      snprintf(msg, sizeof(msg), "Learning: %s (%" PRIu32 "s remaining)",
               s_ir_learn_key_name.c_str(), s_ir_learn_remain_s);
      s_ir_status_sensor->publish_state(msg);
    }
  } else {
    s_ir_learn_remain_s = 0;
    if (s_ir_learn_timer != nullptr) {
      xTimerStop(s_ir_learn_timer, 0);
    }
    irda_learn_set(false);
    if (s_ir_status_sensor != nullptr) {
      s_ir_status_sensor->publish_state("Learning timed out (no valid signal received)");
    }
    ESP_LOGW(TAG, "IR learning timed out");
  }
}

static std::map<std::string, button::Button *> s_ir_buttons;

class IrGeneralCustomButton : public button::Button {
 private:
  std::string hash_key_;

 public:
  explicit IrGeneralCustomButton(std::string hash_key) : hash_key_(std::move(hash_key)) {}

  void press_action() override {
    size_t size = 0;
    if (board_kv_get(BOARD_KV_IR_RAW_DATA_NAMESPACE, hash_key_.c_str(), nullptr, &size) &&
        size == sizeof(ir_raw_esphome_t)) {
      auto *raw = static_cast<ir_raw_esphome_t *>(
          heap_caps_malloc(sizeof(ir_raw_esphome_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
      if (raw == nullptr) {
        raw = static_cast<ir_raw_esphome_t *>(malloc(sizeof(ir_raw_esphome_t)));
      }
      if (raw == nullptr) return;

      if (board_kv_get(BOARD_KV_IR_RAW_DATA_NAMESPACE, hash_key_.c_str(), raw, &size) &&
          raw->length > 0 && raw->length <= RAW_MAX_LEN) {
        ESP_LOGI(TAG, "Transmitting general IR key '%s' (%u timings, %" PRIu32 " Hz)",
                 raw->name, (unsigned) raw->length, raw->carrier_frequency);
        if (!irda_send_raw(raw->raw_timings, raw->length, raw->carrier_frequency)) {
          ESP_LOGW(TAG, "Failed to send general IR key: %s", hash_key_.c_str());
        }
      }
      free(raw);
    } else {
      ESP_LOGW(TAG, "General IR key data not found: %s", hash_key_.c_str());
    }
  }
};

class IrGeneralDeleteSelect;
static IrGeneralDeleteSelect *s_ir_delete_select = nullptr;

class IrGeneralDeleteSelect : public select::Select {
 private:
  std::vector<std::string> options_storage_;
  std::map<std::string, std::string> name_to_hash_key_;

 public:
  IrGeneralDeleteSelect() = default;

  void reload_options() {
    options_storage_.clear();
    name_to_hash_key_.clear();

    options_storage_.emplace_back("--- Select to Delete ---");

    board_kv_ir_raw_data_iterate(
        [](const char *hash_key_str, void *user_ctx) {
          auto *self = static_cast<IrGeneralDeleteSelect *>(user_ctx);
          size_t size = 0;
          if (board_kv_get(BOARD_KV_IR_RAW_DATA_NAMESPACE, hash_key_str, nullptr, &size) && size > 0) {
            auto *raw = static_cast<ir_raw_esphome_t *>(
                heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            if (raw == nullptr) {
              raw = static_cast<ir_raw_esphome_t *>(malloc(size));
            }
            if (raw != nullptr) {
              if (board_kv_get(BOARD_KV_IR_RAW_DATA_NAMESPACE, hash_key_str, raw, &size)) {
                std::string full_name = raw->name;
                const std::string prefix = GENERAL_IR_PREFIX;
                if (full_name.rfind(prefix, 0) == 0) {
                  std::string short_name = full_name.substr(prefix.length());
                  self->options_storage_.push_back(short_name);
                  self->name_to_hash_key_[short_name] = hash_key_str;
                }
              }
              free(raw);
            }
          }
        },
        this);

    FixedVector<const char *> fixed_opts;
    fixed_opts.init(options_storage_.size());
    for (const auto &opt : options_storage_) {
      fixed_opts.push_back(opt.c_str());
    }
    this->traits.set_options(fixed_opts);
    this->publish_state("--- Select to Delete ---");
  }

 protected:
  void control(const std::string &value) override {
    if (value.empty() || value == "--- Select to Delete ---") {
      this->publish_state("--- Select to Delete ---");
      return;
    }

    auto it = name_to_hash_key_.find(value);
    if (it != name_to_hash_key_.end()) {
      const std::string hash_key = it->second;
      ESP_LOGI(TAG, "Deleting general IR key '%s' (hash: %s)", value.c_str(), hash_key.c_str());

      board_kv_delete(BOARD_KV_IR_RAW_DATA_NAMESPACE, hash_key.c_str());

      auto btn_it = s_ir_buttons.find(hash_key);
      if (btn_it != s_ir_buttons.end()) {
        AppHelper::unregister_button(btn_it->second);
        s_ir_buttons.erase(btn_it);
      }

      this->reload_options();

      App.scheduler.set_timeout(nullptr, "ir_del_ha_sync", 300, []() {
        if (api::global_api_server != nullptr && api::global_api_server->is_connected()) {
          ApiHelper::force_client_reconnect(api::global_api_server);
        }
      });
    }
  }
};

static void create_and_register_general_ir_button(const std::string &short_name, const std::string &hash_key_str) {
  if (s_ir_buttons.find(hash_key_str) != s_ir_buttons.end()) {
    return;
  }

  auto *custom_btn = new IrGeneralCustomButton(hash_key_str);
  char *perm_name = strdup(short_name.c_str());
  std::string uid = "btn_ir_gen_" + hash_key_str;
  char *perm_uid = strdup(uid.c_str());

  EntityHelper::configure(custom_btn, perm_name, perm_uid);
  EntityHelper::set_icon(custom_btn, "mdi:remote-tv");
  if (s_ir_device != nullptr) {
    EntityHelper::set_device(custom_btn, s_ir_device);
  }

  App.register_button(custom_btn);
  EntityHelper::setup_callbacks(custom_btn);

  s_ir_buttons[hash_key_str] = custom_btn;
  ESP_LOGI(TAG, "Registered general IR button: %s (%s)", perm_name, perm_uid);
}

class IrGeneralLearnText : public text::Text {
 public:
  IrGeneralLearnText() {
    this->traits.set_min_length(0);
    this->traits.set_max_length(60);
  }

 protected:
  void control(const std::string &value) override {
    if (value.empty()) {
      this->publish_state("");
      return;
    }

    ESP_LOGI(TAG, "IR general learn text triggered: '%s'", value.c_str());

    // Cancel any active AC IR learning
    ir_ac_notify_cancel();

    s_ir_learn_key_name = value;
    s_ir_learn_remain_s = 30;

    std::string full_name = std::string(GENERAL_IR_PREFIX) + value;
    irda_learn_name_set(full_name.c_str());
    irda_learn_set(true);

    if (s_ir_status_sensor != nullptr) {
      char msg[64];
      snprintf(msg, sizeof(msg), "Learning: %s (30s remaining)", value.c_str());
      s_ir_status_sensor->publish_state(msg);
    }

    if (s_ir_learn_timer != nullptr) {
      xTimerStop(s_ir_learn_timer, 0);
      xTimerStart(s_ir_learn_timer, 0);
    }

    // Clear input box so next key name can be entered directly
    this->publish_state("");
  }
};

static void load_stored_general_ir_buttons() {
  board_kv_ir_raw_data_iterate(
      [](const char *hash_key_str, void *user_ctx) {
        (void) user_ctx;
        size_t size = 0;
        if (board_kv_get(BOARD_KV_IR_RAW_DATA_NAMESPACE, hash_key_str, nullptr, &size) && size > 0) {
          auto *raw = static_cast<ir_raw_esphome_t *>(
              heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
          if (raw == nullptr) {
            raw = static_cast<ir_raw_esphome_t *>(malloc(size));
          }
          if (raw != nullptr) {
            if (board_kv_get(BOARD_KV_IR_RAW_DATA_NAMESPACE, hash_key_str, raw, &size)) {
              std::string full_name = raw->name;
              const std::string prefix = GENERAL_IR_PREFIX;
              if (full_name.rfind(prefix, 0) == 0) {
                std::string short_name = full_name.substr(prefix.length());
                create_and_register_general_ir_button(short_name, hash_key_str);
              }
            }
            free(raw);
          }
        }
      },
      nullptr);
}

}  // namespace

extern "C" void ir_general_notify_learned(const char *learned_name, uint32_t frequency_hz, size_t count) {
  if (learned_name == nullptr) {
    return;
  }

  if (s_ir_learn_timer != nullptr) {
    xTimerStop(s_ir_learn_timer, 0);
  }
  s_ir_learn_remain_s = 0;

  std::string full_name(learned_name);
  const std::string prefix = GENERAL_IR_PREFIX;
  if (full_name.rfind(prefix, 0) != 0) {
    return;  // Handled by AC or other subsystem
  }

  std::string short_name = full_name.substr(prefix.length());
  const uint32_t hash = esphome::fnv1_hash(full_name);
  char hash_key_str[16];
  snprintf(hash_key_str, sizeof(hash_key_str), "%lu", (unsigned long) hash);

  ESP_LOGI(TAG, "IR general key learned: '%s' (hash: %s, %u edges, %" PRIu32 " Hz)",
           short_name.c_str(), hash_key_str, (unsigned) count, frequency_hz);

  create_and_register_general_ir_button(short_name, hash_key_str);

  if (s_ir_status_sensor != nullptr) {
    char msg[128];
    float freq_khz = (frequency_hz > 0 ? frequency_hz : 38000U) / 1000.0f;
    snprintf(msg, sizeof(msg), "Learned: %s (%u pulses, %.1f kHz)",
             short_name.c_str(), (unsigned) count, freq_khz);
    s_ir_status_sensor->publish_state(msg);
  }

  if (s_ir_delete_select != nullptr) {
    s_ir_delete_select->reload_options();
  }

  App.scheduler.set_timeout(nullptr, "ir_new_btn_ha_sync", 300, []() {
    if (api::global_api_server != nullptr && api::global_api_server->is_connected()) {
      ApiHelper::force_client_reconnect(api::global_api_server);
    }
  });
}

extern "C" void ir_general_notify_timeout(void) {
  if (s_ir_learn_timer != nullptr) {
    xTimerStop(s_ir_learn_timer, 0);
  }
  if (s_ir_learn_remain_s > 0) {
    s_ir_learn_remain_s = 0;
    if (s_ir_status_sensor != nullptr) {
      s_ir_status_sensor->publish_state("Learning timed out (no valid signal received)");
    }
  }
}

extern "C" void ir_general_notify_cancel(void) {
  if (s_ir_learn_timer != nullptr) {
    xTimerStop(s_ir_learn_timer, 0);
  }
  if (s_ir_learn_remain_s > 0) {
    s_ir_learn_remain_s = 0;
    if (s_ir_status_sensor != nullptr) {
      s_ir_status_sensor->publish_state("Idle");
    }
  }
}

extern "C" void ir_general_entities_register(void) {
  static bool s_registered = false;
  if (s_registered) {
    return;
  }
  s_registered = true;

  s_ir_learn_timer = xTimerCreate("ir_lrn_tmr", pdMS_TO_TICKS(1000), pdTRUE, nullptr, on_ir_learn_timer_tick);

  // 1. Dedicated Device Panel for General IR in Home Assistant
  s_ir_device = new Device();
  s_ir_device->set_device_id(fnv1_hash(std::string("ir_general_remote_panel")));
  s_ir_device->set_name("General IR Remote");
  s_ir_device->set_area_id(0);
  App.register_device(s_ir_device);

  // 2. Text Input for Key Name (Mode 1: Text directly triggers learning)
  s_ir_learn_text = new IrGeneralLearnText();
  EntityHelper::configure(s_ir_learn_text, "Add Custom Key (Enter Key Name to Learn)", "ir_learn_key_name");
  EntityHelper::set_icon(s_ir_learn_text, "mdi:keyboard-outline");
  EntityHelper::set_entity_category(s_ir_learn_text, ENTITY_CATEGORY_CONFIG);
  EntityHelper::set_device(s_ir_learn_text, s_ir_device);
  App.register_text(s_ir_learn_text);
  EntityHelper::setup_callbacks(s_ir_learn_text);
  s_ir_learn_text->publish_state("");

  // 3. Status Text Sensor
  s_ir_status_sensor = new text_sensor::TextSensor();
  EntityHelper::configure(s_ir_status_sensor, "IR Status", "ir_status");
  EntityHelper::set_icon(s_ir_status_sensor, "mdi:information-outline");
  EntityHelper::set_device(s_ir_status_sensor, s_ir_device);
  App.register_text_sensor(s_ir_status_sensor);
  EntityHelper::setup_callbacks(s_ir_status_sensor);
  s_ir_status_sensor->publish_state("Idle");

  // 5. Delete Learned Key Select
  s_ir_delete_select = new IrGeneralDeleteSelect();
  EntityHelper::configure(s_ir_delete_select, "IR Delete Key", "ir_delete_key");
  EntityHelper::set_icon(s_ir_delete_select, "mdi:delete-outline");
  EntityHelper::set_entity_category(s_ir_delete_select, ENTITY_CATEGORY_CONFIG);
  EntityHelper::set_device(s_ir_delete_select, s_ir_device);
  App.register_select(s_ir_delete_select);
  EntityHelper::setup_callbacks(s_ir_delete_select);

  // 6. Restore previously learned buttons from NVS
  load_stored_general_ir_buttons();
  s_ir_delete_select->reload_options();

  ESP_LOGI(TAG, "General IR entities registered with Home Assistant device panel");
}

