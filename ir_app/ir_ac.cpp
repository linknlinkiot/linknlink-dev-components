#include "irda.h"
#include "app_util.h"
#include "board_kv.h"
#include "esp_heap_caps.h"

#include "ir_ac_list.h"

#include "esphome.h"
#include "esphome/core/helpers.h"
#include "esphome/core/application.h"
#include "esphome/core/log.h"
#include "esphome/components/remote_base/remote_base.h"
#include "entity_helpers.h"
#include "ir_ac.h"
#include "ir_general_entities.h"
#include "esphome/components/text/text.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/select/select.h"
#include "esphome/components/button/button.h"
#include "esphome/components/api/api_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"
#include <inttypes.h>
#include <cmath>
#include <cstring>
#include <vector>
#include <map>
#include <unordered_map>


static const char *TAG = "ir_ac";


using namespace esphome;

esphome::remote_base::RemoteReceiverBase *remote_receiver_id;

static std::map<std::string, esphome::text_sensor::TextSensor *> s_ac_status_sensors;
static TimerHandle_t s_ac_learn_timer = nullptr;
static uint32_t s_ac_learn_remain_s = 0;
static std::string s_ac_active_id;
static std::string s_ac_learn_key_name;

static void on_ac_learn_timer_tick(TimerHandle_t xTimer) {
    (void) xTimer;
    if (s_ac_learn_remain_s > 1) {
        s_ac_learn_remain_s--;
        auto it = s_ac_status_sensors.find(s_ac_active_id);
        if (it != s_ac_status_sensors.end() && it->second != nullptr) {
            char msg[64];
            snprintf(msg, sizeof(msg), "Learning: %s (%" PRIu32 "s remaining)",
                     s_ac_learn_key_name.c_str(), s_ac_learn_remain_s);
            it->second->publish_state(msg);
        }
    } else {
        s_ac_learn_remain_s = 0;
        if (s_ac_learn_timer != nullptr) {
            xTimerStop(s_ac_learn_timer, 0);
        }
        irda_learn_set(false);
        auto it = s_ac_status_sensors.find(s_ac_active_id);
        if (it != s_ac_status_sensors.end() && it->second != nullptr) {
            it->second->publish_state("Learning timed out (no valid signal received)");
        }
        ESP_LOGW(TAG, "AC %s IR learning timed out", s_ac_active_id.c_str());
    }
}

static void ir_ac_entity_unregister(const char *ir_ac_id)
{
    /* Learned IR buttons store a display name, not the internal uid, in
     * object_id. Identify every extra entity by the AC's Device instead. */
    esphome::Device *device = nullptr;
    const uint32_t climate_hash =
        esphome::fnv1_hash_object_id(ir_ac_id, strlen(ir_ac_id));
    for (auto *climate : esphome::App.get_climates()) {
        if (climate != nullptr && climate->get_object_id_hash() == climate_hash) {
            device = climate->get_device();
            break;
        }
    }

    auto on_device = [device](esphome::EntityBase *obj) -> bool {
        return device != nullptr && obj != nullptr && obj->get_device() == device;
    };

    std::vector<esphome::text::Text *> texts;
    for (auto *obj : esphome::App.get_texts()) {
        if (on_device(obj)) {
            texts.push_back(obj);
        }
    }
    for (auto *obj : texts) {
        esphome::AppHelper::unregister_text(obj);
        ESP_LOGI(TAG, "Unregistered learn text for AC: %s", ir_ac_id);
    }

    std::vector<esphome::select::Select *> selects;
    for (auto *obj : esphome::App.get_selects()) {
        if (on_device(obj)) {
            selects.push_back(obj);
        }
    }
    for (auto *obj : selects) {
        esphome::AppHelper::unregister_select(obj);
        ESP_LOGI(TAG, "Unregistered learn delete select for AC: %s", ir_ac_id);
    }

    std::vector<esphome::text_sensor::TextSensor *> text_sensors;
    for (auto *obj : esphome::App.get_text_sensors()) {
        if (on_device(obj)) {
            text_sensors.push_back(obj);
        }
    }
    for (auto *obj : text_sensors) {
        esphome::AppHelper::unregister_text_sensor(obj);
        ESP_LOGI(TAG, "Unregistered text sensor for AC: %s", ir_ac_id);
    }

    auto it_status = s_ac_status_sensors.find(ir_ac_id);
    if (it_status != s_ac_status_sensors.end()) {
        s_ac_status_sensors.erase(it_status);
    }
    if (s_ac_active_id == ir_ac_id) {
        if (s_ac_learn_timer != nullptr) {
            xTimerStop(s_ac_learn_timer, 0);
        }
        s_ac_learn_remain_s = 0;
        s_ac_active_id.clear();
        s_ac_learn_key_name.clear();
    }

    std::vector<esphome::button::Button *> buttons;
    for (auto *obj : esphome::App.get_buttons()) {
        if (on_device(obj)) {
            buttons.push_back(obj);
        }
    }
    for (auto *obj : buttons) {
        esphome::AppHelper::unregister_button(obj);
    }

    // Walk g_ir_ac_handlers by ir_ac_id (objectId) and call the matching unregisterHandler.
    for (const auto& pair : g_ir_ac_handlers) {
        if (strcmp(pair.second.objectId, ir_ac_id) == 0) {
            // Find the matching AC type and call unregisterHandler.
            pair.second.unregisterHandler();
            ESP_LOGI(TAG, "Unregistered AC: %s", ir_ac_id);
            break;
        }
    }
    
    std::string timeout_id = std::string(ir_ac_id) + "_unreg";
    esphome::App.scheduler.set_timeout(nullptr, timeout_id.c_str(), 500, []() 
    {
        if (esphome::api::global_api_server != nullptr && esphome::api::global_api_server->is_connected())
        {
            esphome::ApiHelper::force_client_reconnect(esphome::api::global_api_server);
        }
    });

    // Delete the AC data stored in KV Flash after one second.
    std::string del_timeout_id = std::string(ir_ac_id) + "_del";
    std::string ac_id_str = std::string(ir_ac_id);
    esphome::App.scheduler.set_timeout(nullptr, del_timeout_id.c_str(), 1000, [ac_id_str]() 
    {
        // Compute the KV key.
        uint32_t kv_key = fnv1_hash(ac_id_str.c_str());
        char key_str[16];
        snprintf(key_str, sizeof(key_str), "%lu", kv_key);
        
        // Delete the AC state data from KV Flash.
        const char *ns_name = BOARD_KV_IR_AC_INFO_NAMESPACE;
        if (board_kv_delete(ns_name, key_str)) {
            ESP_LOGI(TAG, "Deleted AC info from KV Flash: %s", ac_id_str.c_str());
        } else {
            ESP_LOGW(TAG, "Failed to delete AC info from KV Flash: %s", ac_id_str.c_str());
        }
    });
}

void IrAcDeleteButton::press_action() {
  ESP_LOGI(TAG, "Button delete pressed for ir ac: %s", ir_ac_id_.c_str());
  ir_ac_entity_unregister(ir_ac_id_.c_str());
}

struct AcStatePersist {
    uint8_t mode;               // ClimateMode: OFF=0, HEAT_COOL=1, COOL=2, HEAT=3, DRY=4, FAN_ONLY=5, AUTO=6
    uint8_t fan_mode;           // ClimateFanMode: AUTO=0, ON=1, OFF=2, HIGH=3, MEDIUM=4, LOW=5, MIDDLE=6
    uint8_t swing_mode;         // ClimateSwingMode: OFF=0, VERTICAL=1, HORIZONTAL=2, BOTH=3
    float target_temperature;   // Target temperature
    uint32_t ac_object_id_hash; // Hash of AC object ID
} __attribute__((packed));

static std::unordered_map<uint32_t, AcStatePersist> s_last_saved_ac_states;

static bool ac_state_equal(const AcStatePersist &a, const AcStatePersist &b)
{
    if (a.mode != b.mode || a.fan_mode != b.fan_mode || a.swing_mode != b.swing_mode) {
        return false;
    }
    if (std::isnan(a.target_temperature) && std::isnan(b.target_temperature)) {
        return true;
    }
    if (std::isnan(a.target_temperature) || std::isnan(b.target_temperature)) {
        return false;
    }
    return fabsf(a.target_temperature - b.target_temperature) < 0.05f;
}

void IrAcRestoreAcStateFromFlash(climate::Climate *climate_id, const char *ac_object_id)
{
    if (climate_id == nullptr || ac_object_id == nullptr) {
        return;
    }

    // Calculate KV key from object ID
    uint32_t kv_key = fnv1_hash(ac_object_id);
    char key_str[16];
    snprintf(key_str, sizeof(key_str), "%lu", kv_key);

    // Try to retrieve the saved state
    struct AcStatePersist state;
    size_t size = sizeof(state);
    
    // Note: use local variable to avoid namespace keyword issue
    const char * ns_name = BOARD_KV_IR_AC_INFO_NAMESPACE;
    
    if (board_kv_get(ns_name, key_str, &state, &size)) {
        if (size == sizeof(state)) {
            s_last_saved_ac_states[kv_key] = state;

            // Directly set internal state without triggering IR transmit
            climate_id->mode = (climate::ClimateMode)state.mode;
            
            // Restore temperature
            if (!std::isnan(state.target_temperature)) {
                climate_id->target_temperature = state.target_temperature;
            }
            
            // Restore fan mode
            if (state.fan_mode != 0xFF) {
                climate_id->fan_mode = (climate::ClimateFanMode)state.fan_mode;
            }
            
            // Restore swing mode
            climate_id->swing_mode = (climate::ClimateSwingMode)state.swing_mode;
            
            // Publish the restored state to update UI/API, but don't trigger IR send
            climate_id->publish_state();
            
            ESP_LOGI(TAG, "AC state restored: object_id=%s, mode=%u, temp=%.1f, fan=%u, swing=%u",
                     ac_object_id, state.mode, state.target_temperature, state.fan_mode, state.swing_mode);
        }
    } else {
        ESP_LOGD(TAG, "No saved state found for AC: %s", ac_object_id);
    }
}

void IrAcSaveAcStateToFlash(climate::Climate *climate_id, const char *ir_ac_id)
{
    if (climate_id == nullptr || ir_ac_id == nullptr || strlen(ir_ac_id) == 0) {
        return;
    }

    struct AcStatePersist state;
    state.mode = (uint8_t)climate_id->mode;
    state.fan_mode = climate_id->fan_mode.has_value() ? (uint8_t)*climate_id->fan_mode : 0xFF;
    state.swing_mode = (uint8_t)climate_id->swing_mode;
    state.target_temperature = climate_id->target_temperature;
    state.ac_object_id_hash = fnv1_hash(ir_ac_id);

    uint32_t kv_key = fnv1_hash(ir_ac_id);
    char key_str[16];
    snprintf(key_str, sizeof(key_str), "%lu", kv_key);
    
    const char *ns_name = BOARD_KV_IR_AC_INFO_NAMESPACE;

    // Check in-memory cache first to avoid redundant Flash writes
    auto it = s_last_saved_ac_states.find(kv_key);
    if (it != s_last_saved_ac_states.end()) {
        if (ac_state_equal(it->second, state)) {
            return;
        }
    } else {
        // Fallback: check what is currently stored in Flash
        struct AcStatePersist existing;
        size_t size = sizeof(existing);
        if (board_kv_get(ns_name, key_str, &existing, &size) && size == sizeof(existing)) {
            if (ac_state_equal(existing, state)) {
                s_last_saved_ac_states[kv_key] = existing;
                return;
            }
        }
    }

    if (board_kv_set(ns_name, key_str, &state, sizeof(state))) {
        s_last_saved_ac_states[kv_key] = state;
        ESP_LOGI(TAG, "AC state saved: object_id=%s, mode=%u, temp=%.1f, fan=%u, swing=%u",
                 ir_ac_id, state.mode, 
                 state.target_temperature, state.fan_mode, state.swing_mode);
    } else {
        ESP_LOGE(TAG, "Failed to save AC state to KV Flash: %s", ir_ac_id);
    }
}

void IrAcRegisterIrAcDeleteButton(const char *ir_ac_id, esphome::Device *device, IrAcDeleteButton * delete_button, const char *ir_ac_delete_btn_id)
{
    EntityHelper::configure(delete_button, "Delete This Air Conditioner", ir_ac_delete_btn_id);
    esphome::EntityHelper::set_disabled_by_default(delete_button, false);
    esphome::EntityHelper::set_icon(delete_button, "mdi:delete");
    esphome::EntityHelper::set_entity_category(delete_button, ::ENTITY_CATEGORY_CONFIG);
    esphome::EntityHelper::set_internal(delete_button, false);
    esphome::EntityHelper::set_device(delete_button, device);
    esphome::App.register_button(delete_button);
    EntityHelper::setup_callbacks(delete_button);
    ESP_LOGI(TAG, "Registered IR AC delete button entity(id): %s", ir_ac_delete_btn_id);
}

static const char *const SELECT_PLACEHOLDER = "--- Select to Add ---";

class IrAcSelect : public select::Select, public Component {
 public:
    float get_setup_priority() const override { return setup_priority::HARDWARE; }

    void setup() override {
        this->publish_state(SELECT_PLACEHOLDER);
    }

 protected:
    void control(const std::string &value) override {
        if (value == SELECT_PLACEHOLDER || value == "None" || value.empty()) {
            this->publish_state(SELECT_PLACEHOLDER);
            return;
        }

        // Execute the corresponding handler from global map
        auto handler = g_ir_ac_handlers.find(value);
        if (handler != g_ir_ac_handlers.end()) {
            handler->second.registerHandler(handler->second.displayName, handler->second.objectId, handler->second.deleteBtnId);
            ESP_LOGI(TAG, "Selected AC to add: %s (objectId: %s)", value.c_str(), handler->second.objectId);
        } else {
            ESP_LOGW(TAG, "Unknown IR AC type: %s", value.c_str());
        }

        // Reset dropdown back to placeholder so it's ready to add another AC and doesn't get stuck
        this->publish_state(SELECT_PLACEHOLDER);
    }
};

IrAcSelect *IrAcSelector;

extern "C" void ir_ac_entities_register(void)
{
    if (s_ac_learn_timer == nullptr) {
        s_ac_learn_timer = xTimerCreate("ac_ir_lrn_tmr", pdMS_TO_TICKS(1000), pdTRUE, nullptr, on_ac_learn_timer_tick);
    }

    remote_receiver_id = new remote_base::RemoteReceiverBase(nullptr);
    remote_receiver_id->set_tolerance(25, remote_base::TOLERANCE_MODE_PERCENTAGE);

    // Instantiate and register the AC selector entity
    IrAcSelector = new IrAcSelect();
    EntityHelper::configure(IrAcSelector, "Add New Air Conditioner", "ir_ac_selector");
    EntityHelper::set_icon(IrAcSelector, "mdi:air-conditioner");
    EntityHelper::set_entity_category(IrAcSelector, ::ENTITY_CATEGORY_CONFIG);

    FixedVector<const char *> options;
    options.init(g_ir_ac_handlers.size() + 1);
    options.push_back(SELECT_PLACEHOLDER);
    for (const auto &handler : g_ir_ac_handlers) {
        options.push_back(handler.first.c_str());
    }
    IrAcSelector->traits.set_options(options);

    // Register with ESPHome framework
    esphome::App.register_select(IrAcSelector);
    esphome::AppHelper::register_component(IrAcSelector);
    EntityHelper::setup_callbacks(IrAcSelector);

    // Publish initial placeholder state immediately so HA never sees missing/unknown state
    IrAcSelector->publish_state(SELECT_PLACEHOLDER);

    // Restore previously saved AC devices from flash
    for (const auto &handler : g_ir_ac_handlers) {
        uint32_t kv_key = fnv1_hash(handler.second.objectId);
        char key_str[16];
        snprintf(key_str, sizeof(key_str), "%lu", kv_key);
        
        struct AcStatePersist state;
        size_t size = sizeof(state);
        const char *ns_name = BOARD_KV_IR_AC_INFO_NAMESPACE;
        
        if (board_kv_get(ns_name, key_str, &state, &size)) {
            // AC device was previously saved, register it
            handler.second.registerHandler(handler.second.displayName, handler.second.objectId, handler.second.deleteBtnId);
            ESP_LOGI(TAG, "Restored AC from flash: %s", handler.second.displayName);
        }
    }
}

// Define a derived class to expose protected members.
class MyRemoteReceiver : public remote_base::RemoteReceiverBase {
 public:
    void parse_custom_data(const int *irSrc, int size) {
        this->temp_.clear();
        this->temp_.reserve(size + 1);
        for (int i = 0; i < size; i++) {
            if (i % 2 == 0) this->temp_.push_back(irSrc[i]);
            else this->temp_.push_back(-irSrc[i]);
        }
        this->call_listeners_dumpers_();
    }
};

extern "C" void ir_proto_parse(const int *irSrc, int size) {
    if (remote_receiver_id == nullptr) return;
    
    // Cast to the derived class and call the parser.
    static_cast<MyRemoteReceiver*>(remote_receiver_id)->parse_custom_data(irSrc, size);
    
    ESP_LOGW(TAG, "IrProtocolParse finish");
}

class IrAcLearnText : public esphome::text::Text {
private:
    std::string ir_ac_id_;
public:
    explicit IrAcLearnText(const std::string &ir_ac_id) : ir_ac_id_(ir_ac_id) {
        this->traits.set_min_length(0);
        this->traits.set_max_length(80);
    }

protected:
    void control(const std::string &value) override {
        if (value.empty()) {
            this->publish_state("");
            return;
        }
        
        ESP_LOGI(TAG, "AC %s received learn text: %s", ir_ac_id_.c_str(), value.c_str());

        // Cancel general IR learning if active
        ir_general_notify_cancel();

        // If another AC was in-progress, reset its status to idle
        if (s_ac_learn_timer != nullptr) {
            xTimerStop(s_ac_learn_timer, 0);
        }
        if (!s_ac_active_id.empty() && s_ac_active_id != ir_ac_id_) {
            auto it = s_ac_status_sensors.find(s_ac_active_id);
            if (it != s_ac_status_sensors.end() && it->second != nullptr) {
                it->second->publish_state("Idle");
            }
        }

        s_ac_active_id = ir_ac_id_;
        s_ac_learn_key_name = value;
        s_ac_learn_remain_s = 30;

        std::string combined = ir_ac_id_ + "_" + value;
        irda_learn_name_set(combined.c_str());
        irda_learn_set(true);

        auto it = s_ac_status_sensors.find(ir_ac_id_);
        if (it != s_ac_status_sensors.end() && it->second != nullptr) {
            char msg[64];
            snprintf(msg, sizeof(msg), "Learning: %s (30s remaining)", value.c_str());
            it->second->publish_state(msg);
        }

        if (s_ac_learn_timer != nullptr) {
            xTimerStart(s_ac_learn_timer, 0);
        }
        
        this->publish_state("");
    }
};

class IrAcCustomButton : public esphome::button::Button {
private:
    std::string hash_key_;
public:
    explicit IrAcCustomButton(const std::string& hash_key) : hash_key_(hash_key) {}
    
    void press_action() override {
        size_t size = 0;
        if (board_kv_get(BOARD_KV_IR_RAW_DATA_NAMESPACE, hash_key_.c_str(),
                         NULL, &size) && size == sizeof(ir_raw_esphome_t)) {
            ir_raw_esphome_t *raw_data =
                static_cast<ir_raw_esphome_t *>(heap_caps_malloc(sizeof(*raw_data), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            if (raw_data == nullptr) {
                raw_data = static_cast<ir_raw_esphome_t *>(malloc(sizeof(*raw_data)));
            }
            if (raw_data == nullptr) return;
            if (board_kv_get(BOARD_KV_IR_RAW_DATA_NAMESPACE, hash_key_.c_str(),
                             raw_data, &size) &&
                raw_data->length > 0 && raw_data->length <= RAW_MAX_LEN) {
                ESP_LOGI(TAG, "Playing learned IR code: %s (%u timings at %" PRIu32 " Hz)",
                         hash_key_.c_str(), static_cast<unsigned>(raw_data->length),
                         raw_data->carrier_frequency);
                if (!irda_send_raw(raw_data->raw_timings, raw_data->length,
                                 raw_data->carrier_frequency)) {
                    ESP_LOGW(TAG, "Failed to play learned IR code: %s", hash_key_.c_str());
                }
            } else {
                ESP_LOGW(TAG, "Invalid learned IR data: %s", hash_key_.c_str());
            }
            free(raw_data);
        } else {
            ESP_LOGW(TAG, "Learned IR data not found or has invalid size: %s",
                     hash_key_.c_str());
        }
    }
};

void create_and_register_ir_button(const std::string& ir_ac_id, const std::string& short_name, const std::string& hash_key_str, esphome::Device *device) {
    std::string btn_uid = "btn_ir_custom_" + ir_ac_id + "_" + hash_key_str;
    uint32_t btn_hash = esphome::fnv1_hash_object_id(btn_uid.c_str(), btn_uid.length());
    for (auto *b : esphome::App.get_buttons()) {
        if (b != nullptr && b->get_object_id_hash() == btn_hash) {
            return;
        }
    }
    IrAcCustomButton *custom_btn = new IrAcCustomButton(hash_key_str);
    
    // Allocate permanent memory for strings because ESPHome Entity framework expects pointer lifetimes to exceed setup
    char* perm_name = strdup(short_name.c_str());
    char* perm_uid = strdup(btn_uid.c_str());
    
    esphome::EntityHelper::configure(custom_btn, perm_name, perm_uid);
    esphome::EntityHelper::set_icon(custom_btn, "mdi:remote-tv");
    if (device) esphome::EntityHelper::set_device(custom_btn, device);
    
    esphome::App.register_button(custom_btn);
    esphome::EntityHelper::setup_callbacks(custom_btn);
}

// Helper function to iterate learned IR raw codes matching a specific AC prefix
template<typename Callback>
static void iterate_learned_ir_codes(const std::string &ir_ac_id, Callback &&cb) {
    std::string prefix = ir_ac_id + "_";
    struct IterCtx {
        std::string pref;
        Callback *callback;
    } ctx = {prefix, &cb};

    board_kv_ir_raw_data_iterate([](const char *hash_key_str, void *user_data) {
        auto *args = static_cast<IterCtx*>(user_data);
        size_t size = 0;
        if (board_kv_get(BOARD_KV_IR_RAW_DATA_NAMESPACE, hash_key_str, NULL, &size) && size > 0) {
            ir_raw_esphome_t *rawData = static_cast<ir_raw_esphome_t*>(
                heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            if (rawData == nullptr) {
                rawData = static_cast<ir_raw_esphome_t*>(malloc(size));
            }
            if (rawData) {
                if (board_kv_get(BOARD_KV_IR_RAW_DATA_NAMESPACE, hash_key_str, rawData, &size)) {
                    std::string real_name = rawData->name;
                    if (real_name.rfind(args->pref, 0) == 0) {
                        std::string short_name = real_name.substr(args->pref.length());
                        (*args->callback)(short_name, hash_key_str);
                    }
                }
                free(rawData);
            }
        }
    }, &ctx);
}

class IrAcDeleteSelect;
static std::vector<IrAcDeleteSelect*> s_ir_delete_selects;

class IrAcDeleteSelect : public esphome::select::Select {
private:
    std::string ir_ac_id_;
    esphome::Device *device_;
    std::vector<std::string> options_storage_;
    std::map<std::string, std::string> name_to_hash_key_;

public:
    explicit IrAcDeleteSelect(const std::string &ir_ac_id, esphome::Device *device)
        : ir_ac_id_(ir_ac_id), device_(device) {
        s_ir_delete_selects.push_back(this);
    }

    ~IrAcDeleteSelect() {
        auto it = std::find(s_ir_delete_selects.begin(), s_ir_delete_selects.end(), this);
        if (it != s_ir_delete_selects.end()) {
            s_ir_delete_selects.erase(it);
        }
    }

    void check_and_reload(const std::string& full_name) {
        std::string prefix = ir_ac_id_ + "_";
        if (full_name.rfind(prefix, 0) == 0) {
            std::string short_name = full_name.substr(prefix.length());
            
            uint32_t kv_key = esphome::fnv1_hash(full_name);
            char key_str[16];
            snprintf(key_str, sizeof(key_str), "%lu", kv_key);

            // Spawn the custom button dynamically
            create_and_register_ir_button(ir_ac_id_, short_name, key_str, device_);

            this->load_options();
            this->publish_state("--- Select to Delete ---");

            std::string timeout_id = "ir_del_reload_" + ir_ac_id_;
            esphome::App.scheduler.set_timeout(nullptr, timeout_id.c_str(), 500, []() 
            {
                if (esphome::api::global_api_server != nullptr && esphome::api::global_api_server->is_connected())
                {
                    esphome::ApiHelper::force_client_reconnect(esphome::api::global_api_server);
                }
            });
        }
    }

    void load_options() {
        options_storage_.clear();
        name_to_hash_key_.clear();
        
        options_storage_.push_back("--- Select to Delete ---");

        iterate_learned_ir_codes(ir_ac_id_, [this](const std::string &short_name, const char *hash_key_str) {
            options_storage_.push_back(short_name);
            name_to_hash_key_[short_name] = hash_key_str;
        });

        esphome::FixedVector<const char*> fixed_opts;
        fixed_opts.init(options_storage_.size());
        for (const auto& opt : options_storage_) {
            fixed_opts.push_back(opt.c_str());
        }
        this->traits.set_options(fixed_opts);
    }

protected:
    void control(const std::string &value) override {
        if (value.empty() || value == "--- Select to Delete ---") {
            this->publish_state("--- Select to Delete ---");
            return;
        }
        
        auto it = name_to_hash_key_.find(value);
        if (it != name_to_hash_key_.end()) {
            std::string hash_key_str = it->second;
            ESP_LOGI(TAG, "AC %s deleting learned IR code: %s (Key: %s)", ir_ac_id_.c_str(), value.c_str(), hash_key_str.c_str());
            
            // delete from NVS using the HASH KEY
            (void) board_kv_delete(BOARD_KV_IR_RAW_DATA_NAMESPACE,
                                   hash_key_str.c_str());
            
            // Unregister custom button from ESPHome
            std::string btn_uid = "btn_ir_custom_" + ir_ac_id_ + "_" + hash_key_str;
            uint32_t btn_hash = esphome::fnv1_hash_object_id(btn_uid.c_str(), btn_uid.length());
            for (auto *b : esphome::App.get_buttons()) {
                if (b != nullptr && b->get_object_id_hash() == btn_hash) {
                    esphome::AppHelper::unregister_button(b);
                    break;
                }
            }
            
            // Reload options and reset UI state
            this->load_options();
            this->publish_state("--- Select to Delete ---");

            // Force HA reconnect to wipe UI cache
            std::string timeout_id = "ir_del_reload_" + ir_ac_id_;
            esphome::App.scheduler.set_timeout(nullptr, timeout_id.c_str(), 500, []() 
            {
                if (esphome::api::global_api_server != nullptr && esphome::api::global_api_server->is_connected())
                {
                    esphome::ApiHelper::force_client_reconnect(esphome::api::global_api_server);
                }
            });
            return;
        }
        this->publish_state("--- Select to Delete ---");
    }
};

void IrAcLearnEntitiesRegister(const char *ir_ac_id, esphome::Device *device)
{
    std::string str_ac_id(ir_ac_id);
    std::string txt_uid = "txt_lrn_" + str_ac_id;
    
    IrAcLearnText* learn_txt = new IrAcLearnText(str_ac_id);
    esphome::EntityHelper::configure(learn_txt, "Add Custom Key (Enter Key Name to Learn)", txt_uid.c_str());
    esphome::EntityHelper::set_icon(learn_txt, "mdi:keyboard-outline");
    esphome::EntityHelper::set_entity_category(learn_txt, ::ENTITY_CATEGORY_CONFIG);
    if (device) esphome::EntityHelper::set_device(learn_txt, device);
    
    esphome::App.register_text(learn_txt);
    esphome::EntityHelper::setup_callbacks(learn_txt);
    
    learn_txt->publish_state("");
    
    ESP_LOGI(TAG, "Registered learn text entity: %s", txt_uid.c_str());
    
    // Status Text Sensor
    std::string status_uid = "ir_status_" + str_ac_id;
    auto *status_sensor = new esphome::text_sensor::TextSensor();
    esphome::EntityHelper::configure(status_sensor, "IR Status", status_uid.c_str());
    esphome::EntityHelper::set_icon(status_sensor, "mdi:information-outline");
    if (device) esphome::EntityHelper::set_device(status_sensor, device);
    esphome::App.register_text_sensor(status_sensor);
    esphome::EntityHelper::setup_callbacks(status_sensor);
    status_sensor->publish_state("Idle");
    s_ac_status_sensors[str_ac_id] = status_sensor;
    ESP_LOGI(TAG, "Registered IR status sensor entity: %s", status_uid.c_str());

    // Register the Delete Select
    std::string sel_uid = "sel_del_" + str_ac_id;
    IrAcDeleteSelect* del_sel = new IrAcDeleteSelect(str_ac_id, device);
    del_sel->load_options();
    
    // Read existing learned codes from KV Flash and spawn persistent buttons
    iterate_learned_ir_codes(str_ac_id, [&str_ac_id, device](const std::string &short_name, const char *hash_key_str) {
        create_and_register_ir_button(str_ac_id, short_name, hash_key_str, device);
    });
    
    esphome::EntityHelper::configure(del_sel, "Delete Learned IR Code", sel_uid.c_str());
    esphome::EntityHelper::set_icon(del_sel, "mdi:delete-sweep");
    esphome::EntityHelper::set_entity_category(del_sel, ::ENTITY_CATEGORY_CONFIG);
    if (device) esphome::EntityHelper::set_device(del_sel, device);
    
    esphome::App.register_select(del_sel);
    esphome::EntityHelper::setup_callbacks(del_sel);
    del_sel->publish_state("--- Select to Delete ---");
    ESP_LOGI(TAG, "Registered delete select entity: %s", sel_uid.c_str());
}

extern "C" void ir_ac_notify_learned(const char* full_name, uint32_t frequency_hz, size_t count) {
    if (!full_name) return;

    if (s_ac_learn_timer != nullptr) {
        xTimerStop(s_ac_learn_timer, 0);
    }
    s_ac_learn_remain_s = 0;

    std::string name(full_name);
    for (auto* sel : s_ir_delete_selects) {
        sel->check_and_reload(name);
    }

    for (const auto &pair : s_ac_status_sensors) {
        const std::string &ac_id = pair.first;
        std::string prefix = ac_id + "_";
        if (name.rfind(prefix, 0) == 0) {
            std::string short_name = name.substr(prefix.length());
            float freq_khz = (frequency_hz > 0 ? frequency_hz : 38000U) / 1000.0f;
            char msg[128];
            snprintf(msg, sizeof(msg), "Learned: %s (%u pulses, %.1f kHz)",
                     short_name.c_str(), (unsigned) count, freq_khz);
            if (pair.second != nullptr) {
                pair.second->publish_state(msg);
            }
            ESP_LOGI(TAG, "AC %s learned key: '%s' (%u pulses, %.1f kHz)",
                     ac_id.c_str(), short_name.c_str(), (unsigned) count, freq_khz);
            break;
        }
    }
}

extern "C" void ir_ac_notify_timeout(void) {
    if (s_ac_learn_timer != nullptr) {
        xTimerStop(s_ac_learn_timer, 0);
    }
    if (s_ac_learn_remain_s > 0) {
        s_ac_learn_remain_s = 0;
        auto it = s_ac_status_sensors.find(s_ac_active_id);
        if (it != s_ac_status_sensors.end() && it->second != nullptr) {
            it->second->publish_state("Learning timed out (no valid signal received)");
        }
    }
}

extern "C" void ir_ac_notify_cancel(void) {
    if (s_ac_learn_timer != nullptr) {
        xTimerStop(s_ac_learn_timer, 0);
    }
    if (s_ac_learn_remain_s > 0) {
        s_ac_learn_remain_s = 0;
        auto it = s_ac_status_sensors.find(s_ac_active_id);
        if (it != s_ac_status_sensors.end() && it->second != nullptr) {
            it->second->publish_state("Idle");
        }
    }
}
