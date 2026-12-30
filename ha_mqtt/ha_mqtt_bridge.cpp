#include "ha_mqtt_bridge.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <map>

#include "cJSON.h"
#include "esp_log.h"

#include "app_init.h"
#include "entity_helpers.h"
#include "esphome/core/application.h"
#include "esphome/core/entity_base.h"
#include "ha_mqtt_process.h"

#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#ifdef USE_TEXT
#include "esphome/components/text/text.h"
#endif
#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif
#ifdef USE_SELECT
#include "esphome/components/select/select.h"
#endif
#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#endif
#ifdef USE_BUTTON
#include "esphome/components/button/button.h"
#endif
#ifdef USE_EVENT
#include "esphome/components/event/event.h"
#endif
#ifdef USE_CLIMATE
#include "esphome/components/climate/climate.h"
#endif
#ifdef USE_LIGHT
#include "esphome/components/light/light_state.h"
#endif
#ifdef USE_COVER
#include "esphome/components/cover/cover.h"
#endif
#ifdef USE_UPDATE
#include "esphome/components/update/update_entity.h"
#endif

static const char *TAG = "ha_mqtt_bridge";

using namespace esphome;

namespace {

static uint32_t s_cmd_seq;
static std::map<uint32_t, bool> s_device_availabilities;

template<typename Vec>
EntityBase *find_in(const Vec &vec, uint32_t oid_hash)
{
    for (auto *entity : vec) {
        if (entity != nullptr && entity->get_object_id_hash() == oid_hash) {
            return entity;
        }
    }
    return nullptr;
}

EntityBase *find_entity(ha_mqtt_comp_t comp, uint32_t oid_hash)
{
    switch (comp) {
#ifdef USE_SENSOR
    case HA_MQTT_COMP_SENSOR:
        return find_in(App.get_sensors(), oid_hash);
#endif
#ifdef USE_BINARY_SENSOR
    case HA_MQTT_COMP_BINARY_SENSOR:
        return find_in(App.get_binary_sensors(), oid_hash);
#endif
#ifdef USE_TEXT_SENSOR
    case HA_MQTT_COMP_TEXT_SENSOR:
        return find_in(App.get_text_sensors(), oid_hash);
#endif
#ifdef USE_TEXT
    case HA_MQTT_COMP_TEXT:
        return find_in(App.get_texts(), oid_hash);
#endif
#ifdef USE_SWITCH
    case HA_MQTT_COMP_SWITCH:
        return find_in(App.get_switches(), oid_hash);
#endif
#ifdef USE_SELECT
    case HA_MQTT_COMP_SELECT:
        return find_in(App.get_selects(), oid_hash);
#endif
#ifdef USE_NUMBER
    case HA_MQTT_COMP_NUMBER:
        return find_in(App.get_numbers(), oid_hash);
#endif
#ifdef USE_BUTTON
    case HA_MQTT_COMP_BUTTON:
        return find_in(App.get_buttons(), oid_hash);
#endif
#ifdef USE_EVENT
    case HA_MQTT_COMP_EVENT:
        return find_in(App.get_events(), oid_hash);
#endif
#ifdef USE_CLIMATE
    case HA_MQTT_COMP_CLIMATE:
        return find_in(App.get_climates(), oid_hash);
#endif
#ifdef USE_LIGHT
    case HA_MQTT_COMP_LIGHT:
        return find_in(App.get_lights(), oid_hash);
#endif
#ifdef USE_COVER
    case HA_MQTT_COMP_COVER:
        return find_in(App.get_covers(), oid_hash);
#endif
#ifdef USE_UPDATE
    case HA_MQTT_COMP_UPDATE:
        return find_in(App.get_updates(), oid_hash);
#endif
    default:
        return nullptr;
    }
}

bool has_command_topic(ha_mqtt_comp_t comp)
{
    switch (comp) {
    case HA_MQTT_COMP_TEXT:
    case HA_MQTT_COMP_SWITCH:
    case HA_MQTT_COMP_SELECT:
    case HA_MQTT_COMP_NUMBER:
    case HA_MQTT_COMP_BUTTON:
    case HA_MQTT_COMP_CLIMATE:
    case HA_MQTT_COMP_LIGHT:
    case HA_MQTT_COMP_COVER:
    case HA_MQTT_COMP_UPDATE:
        return true;
    default:
        return false;
    }
}

bool has_state_topic(ha_mqtt_comp_t comp)
{
    return comp != HA_MQTT_COMP_BUTTON;
}

void add_json_string(cJSON *root, const char *key, const char *value)
{
    if (root == nullptr || key == nullptr || value == nullptr || value[0] == '\0') {
        return;
    }
    cJSON_AddStringToObject(root, key, value);
}

void add_topic(cJSON *root, const char *key, bool (*builder)(char *, size_t, ha_mqtt_comp_t, uint32_t),
               ha_mqtt_comp_t comp, uint32_t oid_hash)
{
    char buf[HA_MQTT_TOPIC_MAX];
    if (builder(buf, sizeof(buf), comp, oid_hash)) {
        cJSON_AddStringToObject(root, key, buf);
    }
}

void add_command_topic(cJSON *root, const char *key, ha_mqtt_comp_t comp, uint32_t oid_hash,
                       const char *attr)
{
    char buf[HA_MQTT_TOPIC_MAX];
    if (ha_mqtt_topic_command(buf, sizeof(buf), comp, oid_hash, attr)) {
        cJSON_AddStringToObject(root, key, buf);
    }
}

void add_device_block(cJSON *root, EntityBase *entity)
{
    cJSON *device = cJSON_AddObjectToObject(root, "device");
    if (device == nullptr) {
        return;
    }

    uint32_t device_id = 0U;
#ifdef USE_DEVICES
    if (entity->get_device() != nullptr) {
        device_id = entity->get_device()->get_device_id();
    }
#endif

    char identifier[HA_MQTT_UNIQUE_ID_MAX];
    if (ha_mqtt_device_identifier(identifier, sizeof(identifier), device_id)) {
        cJSON *ids = cJSON_AddArrayToObject(device, "identifiers");
        if (ids != nullptr) {
            cJSON_AddItemToArray(ids, cJSON_CreateString(identifier));
        }
    }

#ifdef USE_DEVICES
    if (device_id != 0U && entity->get_device() != nullptr) {
        add_json_string(device, "name", entity->get_device()->get_name());
        const char *mfr = esphome::device_get_manufacturer(entity->get_device());
        add_json_string(device, "manufacturer", (mfr != nullptr && mfr[0] != '\0') ? mfr : "LinknLink");
        add_json_string(device, "model", esphome::device_get_model(entity->get_device()));
        add_json_string(device, "sw_version", esphome::device_get_sw_version(entity->get_device()));
        char via[HA_MQTT_UNIQUE_ID_MAX];
        if (ha_mqtt_device_identifier(via, sizeof(via), 0U)) {
            cJSON_AddStringToObject(device, "via_device", via);
        }
        return;
    }
#endif

    add_json_string(device, "name", App.get_friendly_name().c_str());
    add_json_string(device, "model", ESPHOME_BOARD);
    add_json_string(device, "manufacturer", "LinknLink");
    add_json_string(device, "sw_version", GW_VERSION);
}

#ifdef USE_CLIMATE
const char *ha_climate_mode(climate::ClimateMode mode)
{
    switch (mode) {
    case climate::CLIMATE_MODE_OFF:
        return "off";
    case climate::CLIMATE_MODE_HEAT_COOL:
        return "heat_cool";
    case climate::CLIMATE_MODE_COOL:
        return "cool";
    case climate::CLIMATE_MODE_HEAT:
        return "heat";
    case climate::CLIMATE_MODE_FAN_ONLY:
        return "fan_only";
    case climate::CLIMATE_MODE_DRY:
        return "dry";
    case climate::CLIMATE_MODE_AUTO:
        return "auto";
    default:
        return nullptr;
    }
}

const char *ha_climate_fan(climate::ClimateFanMode mode)
{
    switch (mode) {
    case climate::CLIMATE_FAN_ON:
        return "on";
    case climate::CLIMATE_FAN_OFF:
        return "off";
    case climate::CLIMATE_FAN_AUTO:
        return "auto";
    case climate::CLIMATE_FAN_LOW:
        return "low";
    case climate::CLIMATE_FAN_MEDIUM:
        return "medium";
    case climate::CLIMATE_FAN_HIGH:
        return "high";
    case climate::CLIMATE_FAN_MIDDLE:
        return "middle";
    case climate::CLIMATE_FAN_FOCUS:
        return "focus";
    case climate::CLIMATE_FAN_DIFFUSE:
        return "diffuse";
    case climate::CLIMATE_FAN_QUIET:
        return "quiet";
    default:
        return nullptr;
    }
}

const char *ha_climate_swing(climate::ClimateSwingMode mode)
{
    switch (mode) {
    case climate::CLIMATE_SWING_OFF:
        return "off";
    case climate::CLIMATE_SWING_BOTH:
        return "both";
    case climate::CLIMATE_SWING_VERTICAL:
        return "vertical";
    case climate::CLIMATE_SWING_HORIZONTAL:
        return "horizontal";
    default:
        return nullptr;
    }
}

const char *ha_climate_action(climate::ClimateAction action)
{
    switch (action) {
    case climate::CLIMATE_ACTION_OFF:
        return "off";
    case climate::CLIMATE_ACTION_COOLING:
        return "cooling";
    case climate::CLIMATE_ACTION_HEATING:
        return "heating";
    case climate::CLIMATE_ACTION_IDLE:
        return "idle";
    case climate::CLIMATE_ACTION_DRYING:
        return "drying";
    case climate::CLIMATE_ACTION_FAN:
        return "fan";
    default:
        return nullptr;
    }
}

void add_string_array(cJSON *root, const char *key, const std::vector<const char *> &values)
{
    if (values.empty()) {
        return;
    }
    cJSON *arr = cJSON_AddArrayToObject(root, key);
    if (arr == nullptr) {
        return;
    }
    for (const char *value : values) {
        if (value != nullptr) {
            cJSON_AddItemToArray(arr, cJSON_CreateString(value));
        }
    }
}
#endif

void add_component_fields(cJSON *root, ha_mqtt_comp_t comp, EntityBase *entity)
{
    switch (comp) {
#ifdef USE_SENSOR
    case HA_MQTT_COMP_SENSOR: {
        auto *s = static_cast<sensor::Sensor *>(entity);
        const auto unit = s->get_unit_of_measurement_ref();
        if (!unit.empty()) {
            cJSON_AddStringToObject(root, "unit_of_measurement", unit.c_str());
        }
        if (s->has_accuracy_decimals()) {
            cJSON_AddNumberToObject(root, "suggested_display_precision",
                                    s->get_accuracy_decimals());
        }
        switch (s->get_state_class()) {
        case sensor::STATE_CLASS_MEASUREMENT:
            cJSON_AddStringToObject(root, "state_class", "measurement");
            break;
        case sensor::STATE_CLASS_TOTAL_INCREASING:
            cJSON_AddStringToObject(root, "state_class", "total_increasing");
            break;
        case sensor::STATE_CLASS_TOTAL:
            cJSON_AddStringToObject(root, "state_class", "total");
            break;
        case sensor::STATE_CLASS_MEASUREMENT_ANGLE:
            cJSON_AddStringToObject(root, "state_class", "measurement_angle");
            break;
        default:
            break;
        }
        break;
    }
#endif
#ifdef USE_BINARY_SENSOR
    case HA_MQTT_COMP_BINARY_SENSOR:
        cJSON_AddStringToObject(root, "payload_on", "ON");
        cJSON_AddStringToObject(root, "payload_off", "OFF");
        break;
#endif
#ifdef USE_SWITCH
    case HA_MQTT_COMP_SWITCH:
        cJSON_AddStringToObject(root, "payload_on", "ON");
        cJSON_AddStringToObject(root, "payload_off", "OFF");
        cJSON_AddStringToObject(root, "state_on", "ON");
        cJSON_AddStringToObject(root, "state_off", "OFF");
        break;
#endif
#ifdef USE_NUMBER
    case HA_MQTT_COMP_NUMBER: {
        auto *n = static_cast<number::Number *>(entity);
        if (!std::isnan(n->traits.get_min_value())) {
            cJSON_AddNumberToObject(root, "min", n->traits.get_min_value());
        }
        if (!std::isnan(n->traits.get_max_value())) {
            cJSON_AddNumberToObject(root, "max", n->traits.get_max_value());
        }
        if (!std::isnan(n->traits.get_step())) {
            cJSON_AddNumberToObject(root, "step", n->traits.get_step());
        }
        if (n->traits.get_mode() == number::NUMBER_MODE_BOX) {
            cJSON_AddStringToObject(root, "mode", "box");
        } else if (n->traits.get_mode() == number::NUMBER_MODE_SLIDER) {
            cJSON_AddStringToObject(root, "mode", "slider");
        }
        break;
    }
#endif
#ifdef USE_SELECT
    case HA_MQTT_COMP_SELECT: {
        auto *s = static_cast<select::Select *>(entity);
        cJSON *options = cJSON_AddArrayToObject(root, "options");
        if (options != nullptr) {
            for (const char *option : s->traits.get_options()) {
                if (option != nullptr) {
                    cJSON_AddItemToArray(options, cJSON_CreateString(option));
                }
            }
        }
        break;
    }
#endif
#ifdef USE_TEXT
    case HA_MQTT_COMP_TEXT: {
        auto *t = static_cast<text::Text *>(entity);
        cJSON_AddNumberToObject(root, "min", t->traits.get_min_length());
        cJSON_AddNumberToObject(root, "max", t->traits.get_max_length());
        if (t->traits.get_mode() == text::TEXT_MODE_PASSWORD) {
            cJSON_AddStringToObject(root, "mode", "password");
        }
        const char *pattern = t->traits.get_pattern_c_str();
        if (pattern != nullptr && pattern[0] != '\0') {
            cJSON_AddStringToObject(root, "pattern", pattern);
        }
        break;
    }
#endif
#ifdef USE_BUTTON
    case HA_MQTT_COMP_BUTTON:
        cJSON_AddStringToObject(root, "payload_press", "PRESS");
        break;
#endif
#ifdef USE_EVENT
    case HA_MQTT_COMP_EVENT: {
        auto *e = static_cast<event::Event *>(entity);
        cJSON *types = cJSON_AddArrayToObject(root, "event_types");
        if (types != nullptr) {
            for (const char *type : e->get_event_types()) {
                if (type != nullptr) {
                    cJSON_AddItemToArray(types, cJSON_CreateString(type));
                }
            }
        }
        break;
    }
#endif
#ifdef USE_CLIMATE
    case HA_MQTT_COMP_CLIMATE: {
        auto *c = static_cast<climate::Climate *>(entity);
        const auto traits = c->get_traits();
        const uint32_t oid = c->get_object_id_hash();

        add_topic(root, "mode_state_topic", ha_mqtt_topic_state, HA_MQTT_COMP_CLIMATE, oid);
        add_command_topic(root, "mode_command_topic", HA_MQTT_COMP_CLIMATE, oid, "mode");
        cJSON_AddStringToObject(root, "mode_state_template", "{{ value_json.mode }}");

        add_topic(root, "temperature_state_topic", ha_mqtt_topic_state, HA_MQTT_COMP_CLIMATE, oid);
        add_command_topic(root, "temperature_command_topic", HA_MQTT_COMP_CLIMATE, oid,
                          "temperature");
        cJSON_AddStringToObject(root, "temperature_state_template",
                                "{{ value_json.temperature }}");

        if (traits.has_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE)) {
            add_topic(root, "current_temperature_topic", ha_mqtt_topic_state,
                      HA_MQTT_COMP_CLIMATE, oid);
            cJSON_AddStringToObject(root, "current_temperature_template",
                                    "{{ value_json.current_temperature }}");
        }
        if (traits.has_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_HUMIDITY)) {
            add_topic(root, "current_humidity_topic", ha_mqtt_topic_state,
                      HA_MQTT_COMP_CLIMATE, oid);
            cJSON_AddStringToObject(root, "current_humidity_template",
                                    "{{ value_json.current_humidity }}");
        }
        if (traits.has_feature_flags(climate::CLIMATE_SUPPORTS_ACTION)) {
            add_topic(root, "action_topic", ha_mqtt_topic_state, HA_MQTT_COMP_CLIMATE, oid);
            cJSON_AddStringToObject(root, "action_template", "{{ value_json.action }}");
        }

        std::vector<const char *> modes;
        for (auto mode : traits.get_supported_modes()) {
            if (const char *name = ha_climate_mode(mode)) {
                modes.push_back(name);
            }
        }
        add_string_array(root, "modes", modes);

        if (traits.get_supports_fan_modes()) {
            add_topic(root, "fan_mode_state_topic", ha_mqtt_topic_state, HA_MQTT_COMP_CLIMATE, oid);
            add_command_topic(root, "fan_mode_command_topic", HA_MQTT_COMP_CLIMATE, oid,
                              "fan_mode");
            cJSON_AddStringToObject(root, "fan_mode_state_template",
                                    "{{ value_json.fan_mode }}");
            std::vector<const char *> fans;
            for (auto mode : traits.get_supported_fan_modes()) {
                if (const char *name = ha_climate_fan(mode)) {
                    fans.push_back(name);
                }
            }
            for (const char *custom : traits.get_supported_custom_fan_modes()) {
                if (custom != nullptr) {
                    fans.push_back(custom);
                }
            }
            add_string_array(root, "fan_modes", fans);
        }

        if (!traits.get_supported_swing_modes().empty()) {
            add_topic(root, "swing_mode_state_topic", ha_mqtt_topic_state, HA_MQTT_COMP_CLIMATE,
                      oid);
            add_command_topic(root, "swing_mode_command_topic", HA_MQTT_COMP_CLIMATE, oid,
                              "swing_mode");
            cJSON_AddStringToObject(root, "swing_mode_state_template",
                                    "{{ value_json.swing_mode }}");
            std::vector<const char *> swings;
            for (auto mode : traits.get_supported_swing_modes()) {
                if (const char *name = ha_climate_swing(mode)) {
                    swings.push_back(name);
                }
            }
            add_string_array(root, "swing_modes", swings);
        }

        cJSON_AddNumberToObject(root, "min_temp", traits.get_visual_min_temperature());
        cJSON_AddNumberToObject(root, "max_temp", traits.get_visual_max_temperature());
        cJSON_AddNumberToObject(root, "temp_step", traits.get_visual_target_temperature_step());
        cJSON_AddStringToObject(root, "temperature_unit", "C");
        break;
    }
#endif
#ifdef USE_LIGHT
    case HA_MQTT_COMP_LIGHT: {
        auto *l = static_cast<light::LightState *>(entity);
        const auto traits = l->get_traits();
        cJSON_AddStringToObject(root, "schema", "json");

        const auto modes = traits.get_supported_color_modes();
        bool has_brightness = traits.supports_color_capability(light::ColorCapability::BRIGHTNESS);
        if (has_brightness) {
            cJSON_AddBoolToObject(root, "brightness", true);
        }

        std::vector<const char *> mode_names;
        bool has_color_temp = false;
        bool has_color = false;

        for (auto mode : modes) {
            if (mode == light::ColorMode::COLOR_TEMPERATURE || mode == light::ColorMode::COLD_WARM_WHITE) {
                mode_names.push_back("color_temp");
                has_color_temp = true;
                has_color = true;
            } else if (mode == light::ColorMode::RGB) {
                mode_names.push_back("rgb");
                has_color = true;
            } else if (mode == light::ColorMode::RGB_WHITE) {
                mode_names.push_back("rgbw");
                has_color = true;
            } else if (mode == light::ColorMode::RGB_COLOR_TEMPERATURE || mode == light::ColorMode::RGB_COLD_WARM_WHITE) {
                mode_names.push_back("rgbww");
                has_color = true;
            } else if (mode == light::ColorMode::WHITE) {
                mode_names.push_back("white");
                has_color = true;
            }
        }

        if (!has_color) {
            if (has_brightness) {
                mode_names.push_back("brightness");
            } else {
                mode_names.push_back("on_off");
            }
        }

        cJSON_AddBoolToObject(root, "color_mode", true);
        add_string_array(root, "supported_color_modes", mode_names);

        if (has_color_temp) {
            int min_m = (int) roundf(traits.get_min_mireds());
            int max_m = (int) roundf(traits.get_max_mireds());
            if (min_m <= 0) min_m = 153;
            if (max_m <= 0) max_m = 500;
            cJSON_AddNumberToObject(root, "min_mireds", min_m);
            cJSON_AddNumberToObject(root, "max_mireds", max_m);
        }
        break;
    }
#endif
#ifdef USE_COVER
    case HA_MQTT_COMP_COVER: {
        auto *c = static_cast<cover::Cover *>(entity);
        const auto traits = c->get_traits();
        const uint32_t oid_hash = entity->get_object_id_hash();
        cJSON_AddStringToObject(root, "payload_open", "OPEN");
        cJSON_AddStringToObject(root, "payload_close", "CLOSE");
        if (traits.get_supports_stop()) {
            cJSON_AddStringToObject(root, "payload_stop", "STOP");
        } else {
            cJSON_AddNullToObject(root, "payload_stop");
        }
        cJSON_AddStringToObject(root, "state_open", "open");
        cJSON_AddStringToObject(root, "state_closed", "closed");
        cJSON_AddStringToObject(root, "state_opening", "opening");
        cJSON_AddStringToObject(root, "state_closing", "closing");
        cJSON_AddStringToObject(root, "value_template",
                                "{% if value_json.state is defined %}{{ value_json.state }}{% endif %}");
        if (traits.get_supports_position()) {
            add_topic(root, "position_topic", ha_mqtt_topic_state, HA_MQTT_COMP_COVER, oid_hash);
            cJSON_AddStringToObject(root, "position_template",
                                    "{% if value_json.position is defined %}{{ value_json.position }}{% endif %}");
            add_command_topic(root, "set_position_topic", HA_MQTT_COMP_COVER, oid_hash, "position");
            cJSON_AddNumberToObject(root, "position_open", 100);
            cJSON_AddNumberToObject(root, "position_closed", 0);
        }
        break;
    }
#endif
#ifdef USE_UPDATE
    case HA_MQTT_COMP_UPDATE: {
        cJSON_AddStringToObject(root, "payload_install", "INSTALL");
        if (cJSON_GetObjectItem(root, "device_class") == nullptr) {
            cJSON_AddStringToObject(root, "device_class", "firmware");
        }
        break;
    }
#endif
    default:
        break;
    }
}

char *build_discovery(ha_mqtt_comp_t comp, EntityBase *entity)
{
#if defined(USE_TEXT_SENSOR) && defined(USE_DEVICES)
    if (comp == HA_MQTT_COMP_TEXT_SENSOR && entity->get_device() != nullptr) {
        char oid[OBJECT_ID_MAX_LEN];
        StringRef oid_str = entity->get_object_id_to(oid);
        size_t len = oid_str.size();
        if ((len >= 9 && strcmp(oid_str.c_str() + len - 9, "_firmware") == 0) ||
            (len >= 8 && strcmp(oid_str.c_str() + len - 8, "_version") == 0)) {
            return nullptr;
        }
    }
#endif

    cJSON *root = cJSON_CreateObject();
    if (root == nullptr) {
        return nullptr;
    }

    const uint32_t oid_hash = entity->get_object_id_hash();
    char buf[HA_MQTT_TOPIC_MAX];

    add_json_string(root, "name", entity->get_name().c_str());
    if (ha_mqtt_unique_id(buf, sizeof(buf), comp, oid_hash)) {
        cJSON_AddStringToObject(root, "unique_id", buf);
    }
    uint32_t device_id = 0U;
#ifdef USE_DEVICES
    if (entity->get_device() != nullptr) {
        device_id = entity->get_device()->get_device_id();
    }
#endif

    bool use_sub_avail = (device_id != 0U && s_device_availabilities.find(device_id) != s_device_availabilities.end());
    // Management buttons (such as "Remove Device") are executed locally on the gateway.
    // They must NOT become unavailable when the sub-device is offline, otherwise the user cannot remove dead/unpowered devices in HA.
    if (use_sub_avail && (comp == HA_MQTT_COMP_BUTTON || entity->get_entity_category() == ENTITY_CATEGORY_CONFIG)) {
        use_sub_avail = false;
    }

    if (use_sub_avail) {
        char dev_avail[HA_MQTT_TOPIC_MAX];
        char gw_avail[HA_MQTT_TOPIC_MAX];
        if (ha_mqtt_topic_available(gw_avail, sizeof(gw_avail)) &&
            ha_mqtt_topic_device_available(dev_avail, sizeof(dev_avail), device_id)) {
            cJSON *avail_arr = cJSON_AddArrayToObject(root, "availability");
            if (avail_arr != nullptr) {
                cJSON *gw_obj = cJSON_CreateObject();
                cJSON_AddStringToObject(gw_obj, "topic", gw_avail);
                cJSON_AddItemToArray(avail_arr, gw_obj);

                cJSON *dev_obj = cJSON_CreateObject();
                cJSON_AddStringToObject(dev_obj, "topic", dev_avail);
                cJSON_AddItemToArray(avail_arr, dev_obj);
            }
            cJSON_AddStringToObject(root, "availability_mode", "all");
        }
    } else {
        if (ha_mqtt_topic_available(buf, sizeof(buf))) {
            cJSON_AddStringToObject(root, "availability_topic", buf);
            cJSON_AddStringToObject(root, "payload_available", "online");
            cJSON_AddStringToObject(root, "payload_not_available", "offline");
        }
    }

    if (has_state_topic(comp) && comp != HA_MQTT_COMP_CLIMATE) {
        add_topic(root, "state_topic", ha_mqtt_topic_state, comp, oid_hash);
    }
    if (has_command_topic(comp) && comp != HA_MQTT_COMP_CLIMATE) {
        add_command_topic(root, "command_topic", comp, oid_hash, nullptr);
    }

    char icon[MAX_ICON_LENGTH];
    add_json_string(root, "icon", entity->get_icon_to(icon));

    char device_class[MAX_DEVICE_CLASS_LENGTH];
    add_json_string(root, "device_class", entity->get_device_class_to(device_class));

    const auto category = entity->get_entity_category();
    if (category == ENTITY_CATEGORY_CONFIG) {
        cJSON_AddStringToObject(root, "entity_category", "config");
    } else if (category == ENTITY_CATEGORY_DIAGNOSTIC) {
        cJSON_AddStringToObject(root, "entity_category", "diagnostic");
    }

    if (entity->is_disabled_by_default()) {
        cJSON_AddBoolToObject(root, "enabled_by_default", false);
    }

    add_component_fields(root, comp, entity);
    add_device_block(root, entity);

    char *payload = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return payload;
}

bool publish_state(ha_mqtt_comp_t comp, EntityBase *entity)
{
    char topic[HA_MQTT_TOPIC_MAX];
    const uint32_t oid_hash = entity->get_object_id_hash();
    if (!ha_mqtt_topic_state(topic, sizeof(topic), comp, oid_hash)) {
        return false;
    }

    char stack[160];
    char *heap = nullptr;
    const char *payload = nullptr;

    switch (comp) {
#ifdef USE_SENSOR
    case HA_MQTT_COMP_SENSOR: {
        auto *s = static_cast<sensor::Sensor *>(entity);
        if (!s->has_state()) {
            return true;
        }
        if (std::isnan(s->state)) {
            payload = "None";
        } else {
            snprintf(stack, sizeof(stack), "%.*f",
                     s->has_accuracy_decimals() ? s->get_accuracy_decimals() : 1, s->state);
            payload = stack;
        }
        break;
    }
#endif
#ifdef USE_BINARY_SENSOR
    case HA_MQTT_COMP_BINARY_SENSOR: {
        auto *s = static_cast<binary_sensor::BinarySensor *>(entity);
        payload = s->state ? "ON" : "OFF";
        break;
    }
#endif
#ifdef USE_TEXT_SENSOR
    case HA_MQTT_COMP_TEXT_SENSOR: {
#ifdef USE_DEVICES
        if (entity->get_device() != nullptr) {
            char oid[OBJECT_ID_MAX_LEN];
            StringRef oid_str = entity->get_object_id_to(oid);
            size_t len = oid_str.size();
            if ((len >= 9 && strcmp(oid_str.c_str() + len - 9, "_firmware") == 0) ||
                (len >= 8 && strcmp(oid_str.c_str() + len - 8, "_version") == 0)) {
                return true;
            }
        }
#endif
        auto *s = static_cast<text_sensor::TextSensor *>(entity);
        if (!s->has_state()) {
            return true;
        }
        payload = s->get_state().c_str();
        break;
    }
#endif
#ifdef USE_TEXT
    case HA_MQTT_COMP_TEXT: {
        auto *t = static_cast<text::Text *>(entity);
        if (!t->has_state()) {
            return true;
        }
        payload = t->state.c_str();
        break;
    }
#endif
#ifdef USE_SWITCH
    case HA_MQTT_COMP_SWITCH: {
        auto *s = static_cast<switch_::Switch *>(entity);
        payload = s->state ? "ON" : "OFF";
        break;
    }
#endif
#ifdef USE_SELECT
    case HA_MQTT_COMP_SELECT: {
        auto *s = static_cast<select::Select *>(entity);
        if (!s->has_state()) {
            return true;
        }
        payload = s->current_option().c_str();
        break;
    }
#endif
#ifdef USE_NUMBER
    case HA_MQTT_COMP_NUMBER: {
        auto *n = static_cast<number::Number *>(entity);
        if (!n->has_state() || std::isnan(n->state)) {
            return true;
        }
        snprintf(stack, sizeof(stack), "%g", n->state);
        payload = stack;
        break;
    }
#endif
#ifdef USE_EVENT
    case HA_MQTT_COMP_EVENT: {
        auto *e = static_cast<event::Event *>(entity);
        if (!e->has_event()) {
            return true;
        }
        cJSON *root = cJSON_CreateObject();
        if (root == nullptr) {
            return false;
        }
        add_json_string(root, "event_type", e->get_last_event_type().c_str());
        heap = cJSON_PrintUnformatted(root);
        cJSON_Delete(root);
        payload = heap;
        break;
    }
#endif
#ifdef USE_CLIMATE
    case HA_MQTT_COMP_CLIMATE: {
        auto *c = static_cast<climate::Climate *>(entity);
        cJSON *root = cJSON_CreateObject();
        if (root == nullptr) {
            return false;
        }
        if (const char *mode = ha_climate_mode(c->mode)) {
            cJSON_AddStringToObject(root, "mode", mode);
        }
        if (!std::isnan(c->target_temperature)) {
            cJSON_AddNumberToObject(root, "temperature", c->target_temperature);
        }
        if (!std::isnan(c->current_temperature)) {
            cJSON_AddNumberToObject(root, "current_temperature", c->current_temperature);
        }
        if (!std::isnan(c->current_humidity)) {
            cJSON_AddNumberToObject(root, "current_humidity", c->current_humidity);
        }
        if (c->has_custom_fan_mode()) {
            add_json_string(root, "fan_mode", c->get_custom_fan_mode().c_str());
        } else if (c->fan_mode.has_value()) {
            if (const char *fan = ha_climate_fan(*c->fan_mode)) {
                cJSON_AddStringToObject(root, "fan_mode", fan);
            }
        }
        if (const char *swing = ha_climate_swing(c->swing_mode)) {
            cJSON_AddStringToObject(root, "swing_mode", swing);
        }
        if (const char *action = ha_climate_action(c->action)) {
            cJSON_AddStringToObject(root, "action", action);
        }
        heap = cJSON_PrintUnformatted(root);
        cJSON_Delete(root);
        payload = heap;
        break;
    }
#endif
#ifdef USE_LIGHT
    case HA_MQTT_COMP_LIGHT: {
        auto *l = static_cast<light::LightState *>(entity);
        cJSON *root = cJSON_CreateObject();
        if (root == nullptr) {
            return false;
        }
        bool is_on = l->remote_values.is_on();
        cJSON_AddStringToObject(root, "state", is_on ? "ON" : "OFF");
        if (is_on) {
            const auto traits = l->get_traits();
            if (traits.supports_color_capability(light::ColorCapability::BRIGHTNESS)) {
                int bri = (int) roundf(l->remote_values.get_brightness() * 255.0f);
                if (bri < 1) bri = 1;
                if (bri > 255) bri = 255;
                cJSON_AddNumberToObject(root, "brightness", bri);
            }
            light::ColorMode mode = l->remote_values.get_color_mode();
            if (mode == light::ColorMode::COLOR_TEMPERATURE || mode == light::ColorMode::COLD_WARM_WHITE) {
                cJSON_AddStringToObject(root, "color_mode", "color_temp");
                cJSON_AddNumberToObject(root, "color_temp", (int) roundf(l->remote_values.get_color_temperature()));
            } else if (mode == light::ColorMode::RGB) {
                cJSON_AddStringToObject(root, "color_mode", "rgb");
                cJSON *color = cJSON_AddObjectToObject(root, "color");
                if (color != nullptr) {
                    cJSON_AddNumberToObject(color, "r", (int) roundf(l->remote_values.get_red() * 255.0f));
                    cJSON_AddNumberToObject(color, "g", (int) roundf(l->remote_values.get_green() * 255.0f));
                    cJSON_AddNumberToObject(color, "b", (int) roundf(l->remote_values.get_blue() * 255.0f));
                }
            } else if (mode == light::ColorMode::RGB_WHITE) {
                cJSON_AddStringToObject(root, "color_mode", "rgbw");
                cJSON *color = cJSON_AddObjectToObject(root, "color");
                if (color != nullptr) {
                    cJSON_AddNumberToObject(color, "r", (int) roundf(l->remote_values.get_red() * 255.0f));
                    cJSON_AddNumberToObject(color, "g", (int) roundf(l->remote_values.get_green() * 255.0f));
                    cJSON_AddNumberToObject(color, "b", (int) roundf(l->remote_values.get_blue() * 255.0f));
                    cJSON_AddNumberToObject(color, "w", (int) roundf(l->remote_values.get_white() * 255.0f));
                }
            } else if (mode == light::ColorMode::BRIGHTNESS) {
                cJSON_AddStringToObject(root, "color_mode", "brightness");
            } else if (mode == light::ColorMode::ON_OFF) {
                cJSON_AddStringToObject(root, "color_mode", "on_off");
            }
        }
        heap = cJSON_PrintUnformatted(root);
        cJSON_Delete(root);
        payload = heap;
        break;
    }
#endif
#ifdef USE_COVER
    case HA_MQTT_COMP_COVER: {
        auto *c = static_cast<cover::Cover *>(entity);
        const char *state_str = nullptr;
        if (c->current_operation == cover::COVER_OPERATION_OPENING) {
            state_str = "opening";
        } else if (c->current_operation == cover::COVER_OPERATION_CLOSING) {
            state_str = "closing";
        } else if (!std::isnan(c->position)) {
            state_str = (c->position > 0.0f) ? "open" : "closed";
        }
        bool has_pos = c->get_traits().get_supports_position() && !std::isnan(c->position);
        if (state_str == nullptr && !has_pos) {
            return true;
        }
        cJSON *root = cJSON_CreateObject();
        if (root == nullptr) {
            return false;
        }
        if (state_str != nullptr) {
            cJSON_AddStringToObject(root, "state", state_str);
        }
        if (has_pos) {
            float clamped = c->position;
            if (clamped < 0.0f) clamped = 0.0f;
            if (clamped > 1.0f) clamped = 1.0f;
            cJSON_AddNumberToObject(root, "position", (int) roundf(clamped * 100.0f));
        }
        heap = cJSON_PrintUnformatted(root);
        cJSON_Delete(root);
        payload = heap;
        break;
    }
#endif
#ifdef USE_UPDATE
    case HA_MQTT_COMP_UPDATE: {
        auto *u = static_cast<update::UpdateEntity *>(entity);
        if (!u->has_state()) {
            return true;
        }
        const auto &info = u->update_info;
        if (info.current_version.empty()) {
            return true;
        }
        cJSON *root = cJSON_CreateObject();
        if (root == nullptr) {
            return false;
        }
        cJSON_AddStringToObject(root, "installed_version", info.current_version.c_str());
        add_json_string(root, "latest_version", info.latest_version.c_str());
        add_json_string(root, "title", info.title.c_str());
        add_json_string(root, "release_summary", info.summary.c_str());
        add_json_string(root, "release_url", info.release_url.c_str());

        const bool installing = (u->state == update::UPDATE_STATE_INSTALLING);
        cJSON_AddBoolToObject(root, "in_progress", installing);
        if (installing && info.has_progress) {
            float pct = info.progress;
            if (pct < 0.0f) pct = 0.0f;
            if (pct > 100.0f) pct = 100.0f;
            cJSON_AddNumberToObject(root, "update_percentage", (int) roundf(pct));
        } else {
            cJSON_AddNullToObject(root, "update_percentage");
        }

        heap = cJSON_PrintUnformatted(root);
        cJSON_Delete(root);
        payload = heap;
        break;
    }
#endif
    case HA_MQTT_COMP_BUTTON:
        return true;
    default:
        return false;
    }

    if (payload == nullptr) {
        if (heap != nullptr) {
            cJSON_free(heap);
        }
        return true;
    }
    ha_mqtt_publish_ex(topic, payload, QOS0, false);
    if (heap != nullptr) {
        cJSON_free(heap);
    }
    return true;
}

bool publish_discovery(ha_mqtt_comp_t comp, EntityBase *entity)
{
    char topic[HA_MQTT_TOPIC_MAX];
    if (!ha_mqtt_topic_discovery(topic, sizeof(topic), comp, entity->get_object_id_hash())) {
        return false;
    }
    char *payload = build_discovery(comp, entity);
    if (payload == nullptr) {
        return false;
    }
    ha_mqtt_publish_ex(topic, payload, QOS0, true);
    cJSON_free(payload);
    return true;
}

bool publish_unconfig(ha_mqtt_comp_t comp, uint32_t oid_hash)
{
    char topic[HA_MQTT_TOPIC_MAX];
    if (!ha_mqtt_topic_discovery(topic, sizeof(topic), comp, oid_hash)) {
        return false;
    }
    ha_mqtt_publish_ex(topic, "", QOS0, true);
    return true;
}

template<typename Vec>
void enqueue_filtered(const Vec &vec, ha_mqtt_comp_t comp, ha_mqtt_msg_type_t type, bool parent_only)
{
    for (auto *entity : vec) {
        if (entity == nullptr || entity->is_internal()) {
            continue;
        }
#ifdef USE_DEVICES
        const bool is_parent = (entity->get_device() == nullptr);
#else
        const bool is_parent = true;
#endif
        if (parent_only != is_parent) {
            continue;
        }
        (void) ha_mqtt_queue_in(comp, entity->get_object_id_hash(), type, false);
    }
}

static void enqueue_components(ha_mqtt_msg_type_t type, bool parent_only)
{
#ifdef USE_SENSOR
    enqueue_filtered(App.get_sensors(), HA_MQTT_COMP_SENSOR, type, parent_only);
#endif
#ifdef USE_BINARY_SENSOR
    enqueue_filtered(App.get_binary_sensors(), HA_MQTT_COMP_BINARY_SENSOR, type, parent_only);
#endif
#ifdef USE_TEXT_SENSOR
    enqueue_filtered(App.get_text_sensors(), HA_MQTT_COMP_TEXT_SENSOR, type, parent_only);
#endif
#ifdef USE_TEXT
    enqueue_filtered(App.get_texts(), HA_MQTT_COMP_TEXT, type, parent_only);
#endif
#ifdef USE_SWITCH
    enqueue_filtered(App.get_switches(), HA_MQTT_COMP_SWITCH, type, parent_only);
#endif
#ifdef USE_SELECT
    enqueue_filtered(App.get_selects(), HA_MQTT_COMP_SELECT, type, parent_only);
#endif
#ifdef USE_NUMBER
    enqueue_filtered(App.get_numbers(), HA_MQTT_COMP_NUMBER, type, parent_only);
#endif
#ifdef USE_BUTTON
    enqueue_filtered(App.get_buttons(), HA_MQTT_COMP_BUTTON, type, parent_only);
#endif
#ifdef USE_EVENT
    enqueue_filtered(App.get_events(), HA_MQTT_COMP_EVENT, type, parent_only);
#endif
#ifdef USE_CLIMATE
    enqueue_filtered(App.get_climates(), HA_MQTT_COMP_CLIMATE, type, parent_only);
#endif
#ifdef USE_LIGHT
    enqueue_filtered(App.get_lights(), HA_MQTT_COMP_LIGHT, type, parent_only);
#endif
#ifdef USE_COVER
    enqueue_filtered(App.get_covers(), HA_MQTT_COMP_COVER, type, parent_only);
#endif
#ifdef USE_UPDATE
    enqueue_filtered(App.get_updates(), HA_MQTT_COMP_UPDATE, type, parent_only);
#endif
}

void apply_command(ha_mqtt_comp_t comp, uint32_t oid_hash, const char *attr, const char *payload)
{
    EntityBase *entity = find_entity(comp, oid_hash);
    if (entity == nullptr || payload == nullptr) {
        return;
    }

    switch (comp) {
#ifdef USE_SWITCH
    case HA_MQTT_COMP_SWITCH: {
        auto *s = static_cast<switch_::Switch *>(entity);
        if (strcmp(payload, "ON") == 0 || strcmp(payload, "on") == 0) {
            s->turn_on();
        } else if (strcmp(payload, "OFF") == 0 || strcmp(payload, "off") == 0) {
            s->turn_off();
        }
        break;
    }
#endif
#ifdef USE_NUMBER
    case HA_MQTT_COMP_NUMBER: {
        auto *n = static_cast<number::Number *>(entity);
        n->make_call().set_value(strtof(payload, nullptr)).perform();
        break;
    }
#endif
#ifdef USE_SELECT
    case HA_MQTT_COMP_SELECT: {
        auto *s = static_cast<select::Select *>(entity);
        s->make_call().set_option(payload).perform();
        break;
    }
#endif
#ifdef USE_TEXT
    case HA_MQTT_COMP_TEXT: {
        auto *t = static_cast<text::Text *>(entity);
        t->make_call().set_value(payload).perform();
        break;
    }
#endif
#ifdef USE_BUTTON
    case HA_MQTT_COMP_BUTTON: {
        auto *b = static_cast<button::Button *>(entity);
        if (payload[0] == '\0' || strcmp(payload, "PRESS") == 0) {
            b->press();
        }
        break;
    }
#endif
#ifdef USE_CLIMATE
    case HA_MQTT_COMP_CLIMATE: {
        auto *c = static_cast<climate::Climate *>(entity);
        auto call = c->make_call();
        if (attr == nullptr || attr[0] == '\0' || strcmp(attr, "mode") == 0) {
            call.set_mode(payload);
        } else if (strcmp(attr, "temperature") == 0) {
            call.set_target_temperature(strtof(payload, nullptr));
        } else if (strcmp(attr, "fan_mode") == 0) {
            call.set_fan_mode(payload);
        } else if (strcmp(attr, "swing_mode") == 0) {
            call.set_swing_mode(payload);
        } else {
            ESP_LOGW(TAG, "unknown climate attr %s", attr);
            return;
        }
        call.perform();
        break;
    }
#endif
#ifdef USE_LIGHT
    case HA_MQTT_COMP_LIGHT: {
        auto *l = static_cast<light::LightState *>(entity);
        cJSON *root = cJSON_Parse(payload);
        if (root != nullptr && cJSON_IsObject(root)) {
            auto call = l->make_call();
            cJSON *st = cJSON_GetObjectItem(root, "state");
            if (st != nullptr && cJSON_IsString(st)) {
                if (strcasecmp(st->valuestring, "ON") == 0) {
                    call.set_state(true);
                } else if (strcasecmp(st->valuestring, "OFF") == 0) {
                    call.set_state(false);
                }
            }
            cJSON *bri = cJSON_GetObjectItem(root, "brightness");
            if (bri != nullptr && cJSON_IsNumber(bri)) {
                float b = (float) bri->valuedouble / 255.0f;
                if (b < 0.0f) b = 0.0f;
                if (b > 1.0f) b = 1.0f;
                call.set_brightness(b);
            }
            cJSON *ct = cJSON_GetObjectItem(root, "color_temp");
            if (ct != nullptr && cJSON_IsNumber(ct)) {
                call.set_color_mode(light::ColorMode::COLOR_TEMPERATURE);
                call.set_color_temperature((float) ct->valuedouble);
            }
            cJSON *color = cJSON_GetObjectItem(root, "color");
            if (color != nullptr && cJSON_IsObject(color)) {
                cJSON *r = cJSON_GetObjectItem(color, "r");
                cJSON *g = cJSON_GetObjectItem(color, "g");
                cJSON *b = cJSON_GetObjectItem(color, "b");
                if (r != nullptr && g != nullptr && b != nullptr &&
                    cJSON_IsNumber(r) && cJSON_IsNumber(g) && cJSON_IsNumber(b)) {
                    call.set_color_mode(light::ColorMode::RGB);
                    call.set_red((float) r->valuedouble / 255.0f);
                    call.set_green((float) g->valuedouble / 255.0f);
                    call.set_blue((float) b->valuedouble / 255.0f);
                }
            }
            call.perform();
            cJSON_Delete(root);
        } else {
            if (root != nullptr) {
                cJSON_Delete(root);
            }
            if (strcasecmp(payload, "ON") == 0) {
                l->make_call().set_state(true).perform();
            } else if (strcasecmp(payload, "OFF") == 0) {
                l->make_call().set_state(false).perform();
            }
        }
        break;
    }
#endif
#ifdef USE_COVER
    case HA_MQTT_COMP_COVER: {
        auto *c = static_cast<cover::Cover *>(entity);
        if (attr != nullptr && strcmp(attr, "position") == 0) {
            char *end = nullptr;
            float pct = strtof(payload, &end);
            if (end != payload && std::isfinite(pct)) {
                if (pct < 0.0f) pct = 0.0f;
                if (pct > 100.0f) pct = 100.0f;
                c->make_call().set_position(pct / 100.0f).perform();
            }
        } else if (strcasecmp(payload, "OPEN") == 0) {
            c->make_call().set_command_open().perform();
        } else if (strcasecmp(payload, "CLOSE") == 0) {
            c->make_call().set_command_close().perform();
        } else if (strcasecmp(payload, "STOP") == 0) {
            c->make_call().set_command_stop().perform();
        } else if (strcasecmp(payload, "TOGGLE") == 0) {
            c->make_call().set_command_toggle().perform();
        }
        break;
    }
#endif
#ifdef USE_UPDATE
    case HA_MQTT_COMP_UPDATE: {
        auto *u = static_cast<update::UpdateEntity *>(entity);
        if (strcasecmp(payload, "INSTALL") == 0) {
            u->perform(false);
        } else if (strcasecmp(payload, "CHECK") == 0) {
            u->check();
        }
        break;
    }
#endif
    default:
        break;
    }
}

}  // namespace

extern "C" bool ha_mqtt_dispatch(ha_mqtt_comp_t comp, uint32_t oid_hash, ha_mqtt_msg_type_t type)
{
    if (type == HA_MQTT_MSG_AVAILABLE) {
        char topic[HA_MQTT_TOPIC_MAX];
        if (!ha_mqtt_topic_available(topic, sizeof(topic))) {
            return false;
        }
        ha_mqtt_publish_ex(topic, "online", QOS0, true);
        return true;
    }
    if (type == HA_MQTT_MSG_UNCONFIG) {
        return publish_unconfig(comp, oid_hash);
    }

    EntityBase *entity = find_entity(comp, oid_hash);
    if (entity == nullptr) {
        return false;
    }
    if (type == HA_MQTT_MSG_CONFIG) {
        return publish_discovery(comp, entity);
    }
    if (type == HA_MQTT_MSG_STATE) {
        return publish_state(comp, entity);
    }
    return false;
}

extern "C" void ha_mqtt_bridge_publish_all(void)
{
    // Phase 1: Publish all parent/gateway entities first (device_id == 0, get_device() == nullptr).
    // This guarantees the parent lnl_Bridge device is created first in Home Assistant's device
    // registry BEFORE any child device discovery payloads with "via_device" arrive.
    enqueue_components(HA_MQTT_MSG_CONFIG, true);

    // Phase 2: Publish all sub-device entities (get_device() != nullptr).
    enqueue_components(HA_MQTT_MSG_CONFIG, false);
}

extern "C" void ha_mqtt_bridge_unpublish_all(void)
{
    // Retract child entities first, then parent entities.
    enqueue_components(HA_MQTT_MSG_UNCONFIG, false);
    enqueue_components(HA_MQTT_MSG_UNCONFIG, true);
}

extern "C" void ha_mqtt_bridge_publish_available(void)
{
    (void) ha_mqtt_queue_in(HA_MQTT_COMP_SENSOR, 0U, HA_MQTT_MSG_AVAILABLE, false);
    for (const auto &kv : s_device_availabilities) {
        char topic[HA_MQTT_TOPIC_MAX];
        if (ha_mqtt_topic_device_available(topic, sizeof(topic), kv.first)) {
            ha_mqtt_publish_ex(topic, kv.second ? "online" : "offline", QOS0, true);
        }
    }
}

extern "C" void ha_mqtt_bridge_device_set_available(uint32_t device_id, bool available)
{
    if (device_id == 0U) {
        return;
    }
    s_device_availabilities[device_id] = available;
    if (!g_ha_mqtt_online) {
        return;
    }
    char topic[HA_MQTT_TOPIC_MAX];
    if (ha_mqtt_topic_device_available(topic, sizeof(topic), device_id)) {
        ha_mqtt_publish_ex(topic, available ? "online" : "offline", QOS0, true);
        ESP_LOGI(TAG, "Sub-device %08lx availability -> %s", (unsigned long) device_id,
                 available ? "online" : "offline");
    }
}

extern "C" void ha_mqtt_bridge_device_remove(uint32_t device_id)
{
    if (device_id == 0U) {
        return;
    }
    s_device_availabilities.erase(device_id);
    if (!g_ha_mqtt_online) {
        return;
    }
    char topic[HA_MQTT_TOPIC_MAX];
    if (ha_mqtt_topic_device_available(topic, sizeof(topic), device_id)) {
        ha_mqtt_publish_ex(topic, "", QOS0, true);
    }
}

extern "C" void ha_mqtt_bridge_notify_config(ha_mqtt_comp_t comp, uint32_t oid_hash)
{
    if (!g_ha_mqtt_online) {
        return;
    }
    (void) ha_mqtt_queue_in(comp, oid_hash, HA_MQTT_MSG_CONFIG, false);
}

extern "C" void ha_mqtt_bridge_notify_state(ha_mqtt_comp_t comp, uint32_t oid_hash)
{
    if (!g_ha_mqtt_online) {
        return;
    }
    (void) ha_mqtt_queue_in(comp, oid_hash, HA_MQTT_MSG_STATE, false);
}

extern "C" void ha_mqtt_bridge_notify_unconfig(ha_mqtt_comp_t comp, uint32_t oid_hash)
{
    (void) ha_mqtt_queue_in(comp, oid_hash, HA_MQTT_MSG_UNCONFIG, false);
}

extern "C" bool ha_mqtt_bridge_handle_command(const char *topic, const char *payload)
{
    ha_mqtt_comp_t comp = HA_MQTT_COMP_MAX;
    uint32_t oid_hash = 0U;
    char attr[HA_MQTT_ATTR_MAX];
    if (!ha_mqtt_topic_parse_command(topic, &comp, &oid_hash, attr, sizeof(attr))) {
        return false;
    }
    if (payload == nullptr) {
        return false;
    }

    char *payload_copy = strdup(payload);
    char *attr_copy = strdup(attr);
    if (payload_copy == nullptr || attr_copy == nullptr) {
        free(payload_copy);
        free(attr_copy);
        return false;
    }

    const uint32_t id = 0xA5000000U | (++s_cmd_seq & 0x00FFFFFFU);
    App.scheduler.set_timeout(nullptr, id, 0, [comp, oid_hash, payload_copy, attr_copy]() {
        apply_command(comp, oid_hash, attr_copy, payload_copy);
        free(payload_copy);
        free(attr_copy);
    });
    return true;
}
