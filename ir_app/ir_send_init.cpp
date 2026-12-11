#include "esphome/core/application.h"
#include "esphome/core/automation.h"
#include "esphome/components/esp32/gpio.h"
#include "esphome/components/remote_transmitter/remote_transmitter.h"
#include "esphome/core/hal.h"
#include "entity_helpers.h"
#include "ir_send_init.h"
#include "irda.h"
#include "board_ir.h"
#include "board_led.h"
#include "board_pins.h"
#include "u_ota.h"

using namespace esphome;

// Define the global variable used by other modules.
remote_transmitter::RemoteTransmitterComponent *remote_transmitter_id;

static esp32::ESP32InternalGPIOPin *s_ir_tx_pin;

namespace {
class IrTxLedAction : public esphome::Action<> {
 protected:
  void play() override {
    (void) LED_set(LED2_GREEN, LED_OFF, 0, 0, 0, false);
    (void) LED_set(LED2_BLUE, LED_OFF, 0, 0, 0, false);
    (void) LED_set(LED2_RED, LED_BLINK, 100, 100, 2, true);
  }
};
}  // namespace

void ir_send_init(void)
{
    if (remote_transmitter_id != nullptr) return;

    s_ir_tx_pin = new esp32::ESP32InternalGPIOPin();
    s_ir_tx_pin->set_pin(BOARD_PIN_IR_SEND);
    s_ir_tx_pin->set_inverted(false);
    s_ir_tx_pin->set_drive_strength(::GPIO_DRIVE_CAP_2);
    s_ir_tx_pin->set_flags(gpio::Flags::FLAG_OUTPUT);
    s_ir_tx_pin->setup();
    remote_transmitter_id = new remote_transmitter::RemoteTransmitterComponent(s_ir_tx_pin);
    remote_transmitter_id->set_rmt_symbols(64);
    remote_transmitter_id->set_eot_level(false);
    remote_transmitter_id->set_carrier_duty_percent(50);
    AppHelper::register_component(remote_transmitter_id);
    remote_transmitter_id->setup();

    auto *automation = new esphome::Automation<>(remote_transmitter_id->get_transmit_trigger());
    automation->add_action(new IrTxLedAction());

    ESP_LOGI("ir_send_init", "init done, gpio pin: %d failed=%d", s_ir_tx_pin->get_pin(),
             (int) remote_transmitter_id->is_failed());
}

extern "C" bool irda_send_raw(const int32_t *durations, size_t duration_count,
                            uint32_t carrier_frequency_hz)
{
    if (OtaInProgress() || remote_transmitter_id == nullptr ||
        remote_transmitter_id->is_failed() || durations == nullptr ||
        duration_count == 0 || duration_count > BOARD_IR_MAX_DURATIONS) {
        return false;
    }

    auto call = remote_transmitter_id->transmit();
    auto *data = call.get_data();
    data->reserve(duration_count);
    data->set_carrier_frequency(carrier_frequency_hz == 0 ? 38000U
                                                          : carrier_frequency_hz);
    for (size_t i = 0; i < duration_count; ++i) {
        if (durations[i] <= 0) return false;
        if ((i & 1U) == 0U) {
            data->mark(static_cast<uint32_t>(durations[i]));
        } else {
            data->space(static_cast<uint32_t>(durations[i]));
        }
    }

    (void) LED_set(LED2_GREEN, LED_OFF, 0, 0, 0, false);
    (void) LED_set(LED2_BLUE, LED_OFF, 0, 0, 0, false);
    (void) LED_set(LED2_RED, LED_BLINK, 100, 100, 2, true);
    (void) board_ir_receive_enable(false);
    call.perform();
    (void) board_ir_receive_enable(true);
    return !remote_transmitter_id->is_failed() &&
           !remote_transmitter_id->status_has_warning();
}
