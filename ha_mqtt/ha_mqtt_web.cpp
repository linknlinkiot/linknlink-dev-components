#include "ha_mqtt_web.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "board_settings.h"
#include "esp_log.h"
#include "esphome/core/defines.h"
#include "esphome/components/web_server_base/web_server_base.h"
#include "esphome/components/web_server_idf/web_server_idf.h"
#include "ha_mqtt_entities.h"
#include "ha_mqtt_process.h"
#include "ha_mqtt_transport.h"

using namespace esphome;
using namespace esphome::web_server_idf;

static const char *TAG = "ha_mqtt_web";

namespace {

static std::string html_escape(const char *str)
{
    if (str == nullptr) {
        return "";
    }
    std::string out;
    for (const char *p = str; *p != '\0'; ++p) {
        switch (*p) {
        case '&': out += "&amp;"; break;
        case '<': out += "&lt;"; break;
        case '>': out += "&gt;"; break;
        case '"': out += "&quot;"; break;
        case '\'': out += "&#39;"; break;
        default: out += *p; break;
        }
    }
    return out;
}

static bool is_mqtt_connected()
{
    return g_ha_mqtt_online && ha_mqtt_transport_is_connected();
}

static std::string render_mqtt_page()
{
    board_settings_mqtt_t s{};
    (void) board_settings_get_mqtt(&s);

    size_t ca_len = 0U;
    bool has_ca = board_settings_has_mqtt_ca_cert(&ca_len);
    bool online = is_mqtt_connected();
    bool has_pass = (s.password[0] != '\0');

    std::string h;
    h.reserve(7168);

    h += "<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"UTF-8\">";
    h += "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">";
    h += "<title>MQTT &amp; TLS Configuration</title>";
    h += "<style>";
    h += ":root{--p:#0284c7;--p-h:#0369a1;--bg:#f1f5f9;--card:#ffffff;--text:#1e293b;--muted:#64748b;--border:#cbd5e1;}";
    h += "body{font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,sans-serif;background:var(--bg);color:var(--text);margin:0;padding:16px;display:flex;justify-content:center;}";
    h += ".card{background:var(--card);border-radius:12px;box-shadow:0 4px 6px -1px rgba(0,0,0,0.1);max-width:560px;width:100%;padding:24px;box-sizing:border-box;}";
    h += "h2{margin-top:0;margin-bottom:8px;color:#0f172a;font-size:22px;display:flex;align-items:center;gap:8px;}";
    h += ".sub{color:var(--muted);font-size:13px;margin-bottom:16px;line-height:1.4;}";
    h += ".top-bar{display:flex;justify-content:space-between;align-items:center;background:#f8fafc;border:1px solid var(--border);border-radius:8px;padding:10px 14px;margin-bottom:16px;}";
    h += ".status-wrap{display:flex;align-items:center;gap:8px;font-size:13px;font-weight:600;}";
    h += ".dot{width:10px;height:10px;border-radius:50%;display:inline-block;transition:all .2s;}";
    h += ".dot-ok{background:#16a34a;box-shadow:0 0 0 3px rgba(22,163,74,0.25);}";
    h += ".dot-err{background:#dc2626;box-shadow:0 0 0 3px rgba(220,38,38,0.25);}";
    h += ".section-title{font-size:14px;font-weight:700;color:var(--p);text-transform:uppercase;letter-spacing:0.5px;margin:20px 0 10px 0;border-bottom:1px solid var(--border);padding-bottom:4px;}";
    h += ".field{margin-bottom:14px;}";
    h += "label{display:block;font-size:13px;font-weight:600;margin-bottom:4px;}";
    h += "input[type=text],input[type=number],input[type=password],textarea{width:100%;padding:9px 12px;border:1px solid var(--border);border-radius:6px;font-size:14px;box-sizing:border-box;transition:border-color .15s;}";
    h += "input[type=text]:focus,input[type=number]:focus,input[type=password]:focus,textarea:focus{outline:none;border-color:var(--p);box-shadow:0 0 0 3px rgba(2,132,199,0.15);}";
    h += "textarea{font-family:monospace;font-size:12px;resize:vertical;}";
    h += ".checkbox-row{display:flex;align-items:center;gap:8px;margin-bottom:8px;cursor:pointer;font-size:14px;}";
    h += ".checkbox-row input{cursor:pointer;width:16px;height:16px;}";
    h += ".radio-group{background:#f8fafc;border:1px solid var(--border);border-radius:6px;padding:10px 12px;margin-bottom:12px;}";
    h += ".radio-group label{font-weight:normal;cursor:pointer;display:flex;align-items:center;gap:8px;margin-bottom:6px;}";
    h += ".radio-group label:last-child{margin-bottom:0;}";
    h += ".badge{display:inline-block;padding:2px 8px;border-radius:12px;font-size:12px;font-weight:600;transition:all .2s;}";
    h += ".badge-ok{background:#dcfce7;color:#15803d;}";
    h += ".badge-err{background:#fee2e2;color:#b91c1c;}";
    h += ".badge-none{background:#f1f5f9;color:#64748b;}";
    h += ".btn{display:inline-block;padding:10px 20px;border-radius:6px;font-size:14px;font-weight:600;cursor:pointer;border:none;text-align:center;text-decoration:none;transition:background-color .15s;}";
    h += ".btn-p{background:var(--p);color:#fff;width:100%;margin-top:10px;}";
    h += ".btn-p:hover{background:var(--p-h);}";
    h += ".btn-sec{background:#e2e8f0;color:#334155;margin-top:8px;width:100%;box-sizing:border-box;}";
    h += ".btn-sec:hover{background:#cbd5e1;}";
    h += ".hint{font-size:12px;color:var(--muted);margin-top:3px;}";
    h += "</style></head><body>";
    h += "<div class=\"card\">";

    /* Status Bar */
    h += "<div class=\"top-bar\">";
    h += "<div class=\"status-wrap\">";
    h += "<span id=\"dot\" class=\"dot " + std::string(online ? "dot-ok" : "dot-err") + "\"></span>";
    h += "<span id=\"status_label\">MQTT Status:</span>";
    h += "<span id=\"status_badge\" class=\"badge " + std::string(online ? "badge-ok" : "badge-err") + "\">" + (online ? "Connected" : "Disconnected") + "</span>";
    h += "</div>";
    h += "</div>";

    /* Header */
    h += "<h2><svg width=\"24\" height=\"24\" viewBox=\"0 0 24 24\" fill=\"none\" stroke=\"currentColor\" stroke-width=\"2\" stroke-linecap=\"round\" stroke-linejoin=\"round\"><path d=\"M12 22s8-4 8-10V5l-8-3-8 3v7c0 6 8 10 8 10z\"/></svg> <span id=\"title_text\">MQTT &amp; TLS Configuration</span></h2>";
    h += "<div id=\"sub_title\" class=\"sub\">Configure network connection and security certificates for Home Assistant / MQTT Broker</div>";

    /* Form */
    h += "<form method=\"POST\" action=\"/mqtt\">";
    h += "<div id=\"sec1_title\" class=\"section-title\">1. Connection Settings</div>";
    h += "<div class=\"field\"><label id=\"broker_label\">Broker Hostname or IP</label>";
    h += "<input type=\"text\" id=\"broker_input\" name=\"broker\" required value=\"" + html_escape(s.broker_url) + "\" placeholder=\"e.g. 192.168.1.100 or broker.emqx.io\"></div>";
    h += "<div class=\"field\"><label id=\"port_label\">Port</label>";
    h += "<input type=\"number\" id=\"port\" name=\"port\" min=\"1\" max=\"65535\" value=\"" + std::to_string(s.port > 0 ? s.port : (s.use_tls ? 8883 : 1883)) + "\"></div>";
    h += "<div class=\"field\"><label id=\"user_label\">Username (Optional)</label>";
    h += "<input type=\"text\" name=\"username\" value=\"" + html_escape(s.account) + "\"></div>";
    h += "<div class=\"field\"><label id=\"pass_label\">Password (Optional)</label>";
    h += "<input type=\"password\" id=\"pass_input\" name=\"password\" value=\"\" placeholder=\"" + std::string(has_pass ? "••••••••" : "") + "\">";
    if (has_pass) {
        h += "<div id=\"pass_hint\" class=\"hint\">Current password is saved. Leave blank to keep unchanged.</div>";
        h += "<label class=\"checkbox-row\" style=\"margin-top:6px;color:#ef4444;\"><input type=\"checkbox\" name=\"clear_password\" value=\"1\"> <span id=\"clear_pass_text\">Clear stored password</span></label>";
    } else {
        h += "<div id=\"pass_hint\" class=\"hint\">No password configured.</div>";
    }
    h += "</div>";

    /* TLS Section */
    h += "<div id=\"sec2_title\" class=\"section-title\">2. TLS / SSL Encryption &amp; Certificates</div>";
    h += "<label class=\"checkbox-row\"><input type=\"checkbox\" id=\"use_tls\" name=\"use_tls\" value=\"1\"" + std::string(s.use_tls ? " checked" : "") + " onchange=\"onTlsToggle(this)\"> <span id=\"use_tls_text\">Enable TLS Encryption (MQTTS)</span></label>";
    h += "<div id=\"tls_section\" style=\"" + std::string(s.use_tls ? "" : "display:none;") + "\">";
    h += "<label id=\"policy_title\">Server Certificate Verification Policy:</label>";
    h += "<div class=\"radio-group\">";
    h += "<label><input type=\"radio\" name=\"verify_mode\" value=\"0\"" + std::string(s.tls_verify_mode == BOARD_SETTINGS_MQTT_TLS_VERIFY_NONE ? " checked" : "") + "> <strong id=\"mode0_title\">Skip Certificate Verification (Insecure)</strong><span id=\"mode0_hint\" class=\"hint\">&nbsp;- Recommended for local self-signed Broker / IP connection</span></label>";
    h += "<label><input type=\"radio\" name=\"verify_mode\" value=\"1\"" + std::string(s.tls_verify_mode == BOARD_SETTINGS_MQTT_TLS_VERIFY_CA_BUNDLE ? " checked" : "") + "> <strong id=\"mode1_title\">System Built-in Public Root CA Bundle</strong><span id=\"mode1_hint\" class=\"hint\">&nbsp;- Recommended for cloud platforms (EMQX/AWS/Let's Encrypt)</span></label>";
    h += "<label><input type=\"radio\" id=\"mode_custom\" name=\"verify_mode\" value=\"2\"" + std::string(s.tls_verify_mode == BOARD_SETTINGS_MQTT_TLS_VERIFY_CUSTOM_CA ? " checked" : "") + "> <strong id=\"mode2_title\">Use Custom CA Certificate</strong><span id=\"mode2_hint\" class=\"hint\">&nbsp;- Private or enterprise self-signed CA</span></label>";
    h += "</div>";

    /* Custom CA */
    h += "<div class=\"field\" style=\"margin-top:14px;\">";
    h += "<label><span id=\"ca_status_label\">Custom CA Status: </span>";
    if (has_ca) {
        h += "<span id=\"ca_badge\" class=\"badge badge-ok\">Installed (" + std::to_string(ca_len) + " bytes)</span>";
    } else {
        h += "<span id=\"ca_badge\" class=\"badge badge-none\">Not Installed</span>";
    }
    h += "</label>";
    h += "<div style=\"margin:8px 0 4px 0;\"><input type=\"file\" id=\"ca_file\" accept=\".crt,.pem,.cer\" onchange=\"onCertFile(this)\"><div id=\"ca_file_hint\" class=\"hint\">Click to select a .crt / .pem certificate file from your device to auto-fill below</div></div>";
    h += "<textarea id=\"ca_cert\" name=\"ca_cert\" rows=\"6\" placeholder=\"-----BEGIN CERTIFICATE-----&#10;...&#10;-----END CERTIFICATE-----\"></textarea>";
    if (has_ca) {
        h += "<label class=\"checkbox-row\" style=\"margin-top:6px;color:#ef4444;\"><input type=\"checkbox\" name=\"clear_ca\" value=\"1\"> <span id=\"clear_ca_text\">Clear stored custom certificate</span></label>";
    }
    h += "</div></div>";

    /* Actions */
    h += "<button type=\"submit\" id=\"submit_btn\" class=\"btn btn-p\">Save Settings &amp; Reconnect MQTT</button>";
    h += "<a href=\"/\" id=\"back_btn\" class=\"btn btn-sec\">Back to Dashboard</a>";
    h += "</form></div>";

    /* JavaScript */
    h += "<script>";
    h += "var currentOnline=" + std::string(online ? "1" : "0") + ";";
    h += "var hasCaCert=" + std::string(has_ca ? "1" : "0") + ";";
    h += "var caCertLen=" + std::to_string(ca_len) + ";";
    h += "var hasPassword=" + std::string(has_pass ? "1" : "0") + ";";
    h += "var I18N={"
         "en:{"
         "page_title:'MQTT & TLS Configuration',"
         "card_title:'MQTT & TLS Configuration',"
         "sub_title:'Configure network connection and security certificates for Home Assistant / MQTT Broker',"
         "status_label:'MQTT Status:',"
         "connected:'Connected',"
         "disconnected:'Disconnected',"
         "sec1:'1. Connection Settings',"
         "broker_label:'Broker Hostname or IP',"
         "broker_ph:'e.g. 192.168.1.100 or broker.emqx.io',"
         "port_label:'Port',"
         "user_label:'Username (Optional)',"
         "pass_label:'Password (Optional)',"
         "pass_hint_saved:'Current password is saved. Leave blank to keep unchanged.',"
         "pass_hint_none:'No password configured.',"
         "pass_ph_saved:'•••••••• (Keep Current)',"
         "pass_ph_none:'Enter password',"
         "clear_pass:'Clear stored password',"
         "sec2:'2. TLS / SSL Encryption & Certificates',"
         "use_tls_label:'Enable TLS Encryption (MQTTS)',"
         "policy_title:'Server Certificate Verification Policy:',"
         "mode0_t:'Skip Certificate Verification (Insecure)',"
         "mode0_h:' - Recommended for local self-signed Broker / IP connection',"
         "mode1_t:'System Built-in Public Root CA Bundle',"
         "mode1_h:' - Recommended for cloud platforms (EMQX/AWS/Let\\'s Encrypt)',"
         "mode2_t:'Use Custom CA Certificate',"
         "mode2_h:' - Private or enterprise self-signed CA',"
         "ca_status_label:'Custom CA Status: ',"
         "ca_installed:'Installed',"
         "ca_not_installed:'Not Installed',"
         "bytes:'bytes',"
         "file_hint:'Click to select a .crt / .pem certificate file from your device to auto-fill below',"
         "clear_ca:'Clear stored custom certificate',"
         "btn_submit:'Save Settings & Reconnect MQTT',"
         "btn_back:'Back to Dashboard'"
         "}};";

    h += "function updateStatusDisplay(){"
         "var t=I18N.en;"
         "var b=document.getElementById('status_badge');"
         "var d=document.getElementById('dot');"
         "if(currentOnline){"
         "if(b){b.textContent=t.connected;b.className='badge badge-ok';}"
         "if(d){d.className='dot dot-ok';}"
         "}else{"
         "if(b){b.textContent=t.disconnected;b.className='badge badge-err';}"
         "if(d){d.className='dot dot-err';}"
         "}"
         "}";

    h += "function applyEnglish(){"
         "var t=I18N.en;"
         "document.title=t.page_title;"
         "var st=function(id,val){var el=document.getElementById(id);if(el)el.textContent=val;};"
         "st('title_text',t.card_title);"
         "st('sub_title',t.sub_title);"
         "st('status_label',t.status_label);"
         "st('sec1_title',t.sec1);"
         "st('broker_label',t.broker_label);"
         "var bi=document.getElementById('broker_input');if(bi)bi.placeholder=t.broker_ph;"
         "st('port_label',t.port_label);"
         "st('user_label',t.user_label);"
         "st('pass_label',t.pass_label);"
         "var ph=document.getElementById('pass_hint');if(ph)ph.textContent=hasPassword?t.pass_hint_saved:t.pass_hint_none;"
         "var pi=document.getElementById('pass_input');if(pi)pi.placeholder=hasPassword?t.pass_ph_saved:t.pass_ph_none;"
         "var cpt=document.getElementById('clear_pass_text');if(cpt)cpt.textContent=t.clear_pass;"
         "st('sec2_title',t.sec2);"
         "st('use_tls_text',t.use_tls_label);"
         "st('policy_title',t.policy_title);"
         "st('mode0_title',t.mode0_t);"
         "st('mode0_hint',t.mode0_h);"
         "st('mode1_title',t.mode1_t);"
         "st('mode1_hint',t.mode1_h);"
         "st('mode2_title',t.mode2_t);"
         "st('mode2_hint',t.mode2_h);"
         "st('ca_status_label',t.ca_status_label);"
         "st('ca_file_hint',t.file_hint);"
         "st('clear_ca_text',t.clear_ca);"
         "st('submit_btn',t.btn_submit);"
         "st('back_btn',t.btn_back);"
         "var cb=document.getElementById('ca_badge');"
         "if(cb){"
         "if(hasCaCert){cb.textContent=t.ca_installed+' ('+caCertLen+' '+t.bytes+')';}"
         "else{cb.textContent=t.ca_not_installed;}"
         "}"
         "updateStatusDisplay();"
         "}";

    h += "function pollStatus(){"
         "fetch('/mqtt/status').then(function(r){return r.json();}).then(function(d){"
         "if(d&&typeof d.online==='boolean'){"
         "currentOnline=d.online?1:0;"
         "updateStatusDisplay();"
         "}"
         "}).catch(function(){});"
         "}";

    h += "function onCertFile(i){if(i.files&&i.files[0]){var r=new FileReader();r.onload=function(e){document.getElementById('ca_cert').value=e.target.result;var m=document.getElementById('mode_custom');if(m)m.checked=true;};r.readAsText(i.files[0]);}}";
    h += "function onTlsToggle(cb){var p=document.getElementById('port');var sec=document.getElementById('tls_section');if(cb.checked){if(p.value==='1883')p.value='8883';sec.style.display='block';}else{if(p.value==='8883')p.value='1883';sec.style.display='none';}}";

    h += "applyEnglish();"
         "setInterval(pollStatus,3000);";

    h += "</script></body></html>";

    return h;
}

static std::string render_saved_page()
{
    return "<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"UTF-8\">"
           "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
           "<meta http-equiv=\"refresh\" content=\"2;url=/mqtt\">"
           "<title>Settings Saved</title>"
           "<style>"
           "body{font-family:-apple-system,sans-serif;background:#f1f5f9;display:flex;justify-content:center;align-items:center;height:100vh;margin:0;}"
           ".card{background:#fff;border-radius:12px;padding:32px;box-shadow:0 4px 6px rgba(0,0,0,0.1);text-align:center;max-width:440px;width:90%;}"
           "h3{color:#15803d;margin-top:0;font-size:20px;}"
           "p{color:#475569;font-size:14px;line-height:1.6;}"
           "a{display:inline-block;margin-top:16px;color:#0284c7;text-decoration:none;font-weight:600;}"
           "</style></head><body>"
           "<div class=\"card\">"
           "<h3>&#10004; Settings Saved</h3>"
           "<p>MQTT client disconnected and is reconnecting with the new configuration...<br>"
           "<span style=\"font-size:12px;color:#94a3b8;\">Returning automatically in 2 seconds</span></p>"
           "<a href=\"/mqtt\">Return Now</a>"
           "</div></body></html>";
}

class HaMqttWebHandler : public AsyncWebHandler {
public:
    bool canHandle(AsyncWebServerRequest *request) const override
    {
        char url_buf[AsyncWebServerRequest::URL_BUF_SIZE];
        StringRef url = request->url_to(url_buf);
        return (url == "/mqtt" || url == "/mqtt/status");
    }

    void handleRequest(AsyncWebServerRequest *request) override
    {
        char url_buf[AsyncWebServerRequest::URL_BUF_SIZE];
        StringRef url = request->url_to(url_buf);

        if (url == "/mqtt/status") {
            char json[64];
            snprintf(json, sizeof(json), "{\"online\":%s}", is_mqtt_connected() ? "true" : "false");
            request->send(200, "application/json", json);
            return;
        }

        if (request->method() == HTTP_GET) {
            std::string page = render_mqtt_page();
            request->send(200, "text/html", page.c_str());
            return;
        }

        if (request->method() == HTTP_POST) {
            board_settings_mqtt_t s{};
            (void) board_settings_get_mqtt(&s);

            if (request->hasArg("broker")) {
                std::string broker = request->arg("broker");
                strlcpy(s.broker_url, broker.c_str(), sizeof(s.broker_url));
            }
            if (request->hasArg("port")) {
                int port = std::atoi(request->arg("port").c_str());
                if (port > 0 && port <= 65535) {
                    s.port = static_cast<uint16_t>(port);
                }
            }
            if (request->hasArg("username")) {
                std::string user = request->arg("username");
                strlcpy(s.account, user.c_str(), sizeof(s.account));
            }
            /* Password update / clear logic */
            if (request->hasArg("clear_password")) {
                s.password[0] = '\0';
                ESP_LOGI(TAG, "MQTT password cleared");
            } else if (request->hasArg("password")) {
                std::string pass = request->arg("password");
                if (!pass.empty()) {
                    strlcpy(s.password, pass.c_str(), sizeof(s.password));
                    ESP_LOGI(TAG, "MQTT password updated");
                }
            }

            s.use_tls = request->hasArg("use_tls") ? 1U : 0U;

            if (request->hasArg("verify_mode")) {
                int mode = std::atoi(request->arg("verify_mode").c_str());
                s.tls_verify_mode = static_cast<uint8_t>(mode);
            }

            (void) board_settings_set_mqtt(&s);

            /* Handle CA certificate save or clear */
            if (request->hasArg("clear_ca")) {
                (void) board_settings_clear_mqtt_ca_cert();
                ESP_LOGI(TAG, "Custom MQTT CA certificate cleared");
            } else if (request->hasArg("ca_cert")) {
                std::string ca = request->arg("ca_cert");
                if (ca.find("BEGIN CERTIFICATE") != std::string::npos) {
                    (void) board_settings_set_mqtt_ca_cert(ca.c_str());
                    ESP_LOGI(TAG, "Custom MQTT CA certificate saved (len=%zu)", ca.size());
                }
            }

            /* Reconnect MQTT */
            ha_mqtt_disconnect();
            ha_mqtt_entities_params_update();

            std::string saved_page = render_saved_page();
            request->send(200, "text/html", saved_page.c_str());
            return;
        }

        request->send(405, "text/plain", "Method Not Allowed");
    }
};

} // namespace

extern "C" void ha_mqtt_web_init(void)
{
    if (esphome::web_server_base::global_web_server_base != nullptr) {
        esphome::web_server_base::global_web_server_base->add_handler(new HaMqttWebHandler());
        ESP_LOGI(TAG, "Registered /mqtt web configuration endpoint");
    } else {
        ESP_LOGW(TAG, "global_web_server_base is null, /mqtt endpoint not registered");
    }
}
