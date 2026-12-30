#pragma once

/* Central product persistence map. Values remain compatible with the
 * original firmware so upgrades keep reading existing NVS records. */

#define EMOTION_NVS_PRODUCT_PARTITION "u_kv"
#define EMOTION_NVS_SYSTEM_PARTITION "u_kv_sys"

#define EMOTION_NVS_NS_SYSTEM "space_sys"
#define EMOTION_NVS_NS_CLOUD "dev_sys"
#define EMOTION_NVS_NS_REBOOT_ACTION "rebootAct"
#define EMOTION_NVS_NS_PERIPHERAL_DEVICE "perirhDev"
#define EMOTION_NVS_NS_RADAR "radar"
#define EMOTION_NVS_NS_HVAC "emotion_hvac"
#define EMOTION_NVS_KEY_HVAC_AC_MODEL "ac_model_id"
#define EMOTION_NVS_NS_IR_USER "ir_user"
#define EMOTION_NVS_KEY_IR_USER_MODEL "model0"
#define EMOTION_NVS_NS_RC "emotion_rc"
#define EMOTION_NVS_NS_PROVISION "emotion_prov"
#define EMOTION_NVS_NS_IR_HA_SUBDEVICE "irHaSubdev"
#define EMOTION_NVS_NS_BLE_SUBDEVICE "bleSubdev"
#define EMOTION_NVS_NS_BLE_HID "blehid"
#define EMOTION_NVS_NS_BLE_PANEL "blePannel"
#define EMOTION_NVS_NS_BLE_HID_DEVICE "bleHidDev"

/* u_kv_sys factory identity. User factory reset must not erase these. */
#define EMOTION_NVS_KEY_LICENSE "license"
#define EMOTION_NVS_KEY_MAC_SET "mac_set"

/* V307 stores test_frag in the writable u_kv partition, namespace space_sys.
 * u_kv_sys is marked readonly in partitions_kv.csv, so the flag cannot live
 * next to MAC/License. Values match PRODUCT_UART0_FLAG / PRODUCT_WIFI_FLAG. */
#define EMOTION_NVS_NS_PRODUCT_FRAGMENT "space_sys"
#define EMOTION_NVS_KEY_PRODUCT_FRAGMENT "test_frag"
#define EMOTION_PRODUCT_UART0_FLAG 0x11111111u
#define EMOTION_PRODUCT_WIFI_FLAG 0x22222222u
#define EMOTION_NVS_LICENSE_SIZE 512
#define EMOTION_NVS_MAC_SIZE 6

/* LinknLink Cloud records in dev_sys. */
#define EMOTION_NVS_KEY_CLOUD_SERVER "hbserv"
#define EMOTION_NVS_KEY_CLOUD_GATEWAY_SERVER "gwserv"
#define EMOTION_NVS_KEY_CLOUD_DEVICE_INFO "devExtInfo"
#define EMOTION_NVS_KEY_CLOUD_VISIBLE_DEVICES "cloudSubdev"
#define EMOTION_NVS_KEY_CLOUD_DETECTED_DEVICES "subdevFound"
#define EMOTION_NVS_CLOUD_SERVER_SIZE 128
#define EMOTION_NVS_CLOUD_DEVICE_INFO_SIZE 80

/* Legacy Home Assistant MQTT record in rebootAct. */
#define EMOTION_NVS_KEY_MQTT_PARAMETERS "mqttParas"

/* Legacy rebootAct keys retained for compatibility migrations. */
#define EMOTION_NVS_KEY_LOG_OUTPUT "log_out"
#define EMOTION_NVS_KEY_STATIC_IP "static_ip"
#define EMOTION_NVS_KEY_LOCAL_UDP_UPLOAD "localUdpUp"
#define EMOTION_NVS_KEY_UPLOAD_INTERVAL_MINUTES "upIntervalM"
#define EMOTION_NVS_KEY_NO_PERSON_DELAY_SECONDS "noPeDelaySec"
#define EMOTION_NVS_KEY_SHTXX_TEMP_TRIGGER_DIFF "shtUpTempDiff"
#define EMOTION_NVS_KEY_SHTXX_HUMIDITY_TRIGGER_DIFF "shtUpHumDiff"
#define EMOTION_NVS_KEY_OPT3004_LUX_TRIGGER_DIFF "optUpLuxDiff"
#define EMOTION_NVS_KEY_SHTXX_UPLOAD_INTERVAL "shtUpIntSec"
#define EMOTION_NVS_KEY_OPT3004_UPLOAD_INTERVAL "optUpIntvalSec"
#define EMOTION_NVS_KEY_RADAR_UPLOAD_INTERVAL "radarUpIntSec"
#define EMOTION_NVS_KEY_RADAR_REVERSE_X "radarReverseX"
#define EMOTION_NVS_KEY_DISTANCE_UNIT "distanceUint"
#define EMOTION_NVS_KEY_TEMPERATURE_UNIT "tempUint"
#define EMOTION_NVS_KEY_IR_DECODE "irDecode"
#define EMOTION_NVS_KEY_RADAR_FULL_DETECTION "radarFullDetc"
#define EMOTION_NVS_KEY_RADAR_X_MIN "radarX_Min"
#define EMOTION_NVS_KEY_RADAR_X_MAX "radarX_Max"
#define EMOTION_NVS_KEY_RADAR_Y_MIN "radarY_Min"
#define EMOTION_NVS_KEY_RADAR_Y_MAX "radarY_Max"
#define EMOTION_NVS_KEY_RADAR_Z_MIN "radarZ_Min"
#define EMOTION_NVS_KEY_RADAR_Z_MAX "radarZ_Max"
#define EMOTION_NVS_KEY_RADAR_TARGET_UPLOAD "radarTargetUp"

/* Current first-party component records. */
#define EMOTION_NVS_KEY_RADAR_CONFIG "config_v1"
#define EMOTION_NVS_KEY_RADAR_VERSION "last_version"
#define EMOTION_NVS_KEY_RADAR_UPGRADE "fw_upgrade"
#define EMOTION_NVS_KEY_RADAR_COUNTER_VAL "cnt_val_v1"
#define EMOTION_NVS_KEY_RADAR_COUNTER_CFG "cnt_cfg_v1"
#define EMOTION_NVS_KEY_RADAR_COUNTER_ROI "cnt_roi_v1"
#define EMOTION_NVS_KEY_HVAC_STATE "state"
#define EMOTION_NVS_KEY_HVAC_AC_MODEL "ac_model_id"
#define EMOTION_NVS_KEY_RC_IRCODEID "ircodeid"
#define EMOTION_NVS_KEY_RC_CUSTOM "rc_custom"
#define EMOTION_NVS_KEY_PROVISION_MODE "mode"
#define EMOTION_NVS_KEY_IR_HA_SUBDEVICE_LIST "list"
#define EMOTION_NVS_KEY_PERIPHERAL_RADAR_60G "radar60g"
#define EMOTION_NVS_KEY_PERIPHERAL_OPT3004 "opt3004"
#define EMOTION_NVS_KEY_PERIPHERAL_SHTXX "shtxx"
