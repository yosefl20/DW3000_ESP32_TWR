#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_system.h"
#include "esp_mac.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_http_server.h"

#include "nvs.h"
#include "nvs_flash.h"

#include "web_interface.h"   // uwb_cfg_t, extern g_cfg, live_* , web_if_start()
#include "kinematics.h"      // kin_copy_recent()

#define NVS_NS   "uwb_cfg"
#define NVS_KEY  "cfg"

static const char* TAG = "web_if";

/* ========= externs from main ========= */
extern uwb_cfg_t g_cfg;
extern volatile float live_t, live_pos, live_spd, live_acc;

/* ========= Tiny HTML app (safe JS + no-cache) ========= */
static const char* index_html =
"<!doctype html><html><head><meta charset=utf-8>"
"<meta name=viewport content='width=device-width,initial-scale=1'>"
"<title>DW3000 Control</title>"
"<style>"
"body{font:14px system-ui;margin:16px}"
"label{display:block;margin:6px 0}"
"#row{display:flex;gap:24px;align-items:flex-end;flex-wrap:wrap}"
"#plot{border:1px solid #ccc}"
"</style>"
"</head><body>"
"<h2>DW3000 Web</h2>"
"<h3 id='hdr'>Device</h3>"
"<button onclick='fetch(\"/api/reboot\").then(()=>location.reload())'>Reboot</button>"
"<div id='row'>"
" <div>"
"  <label>PANID: <input id='pan'  type='number' min='0' max='65535'></label>"
"  <label>MAC16: <input id='mac'  type='number' min='0' max='65535'></label>"
"  <label>REMOTE_ID: <input id='rid' type='number' min='0' max='65535'></label>"
"  <label>TWR_PROCESSING_DELAY (us): <input id='tpd' type='number' min='200' max='5000'></label>"
"  <label>ANTENNA_DELAY (dev units): <input id='ant' type='number' min='0' max='65535'></label>"
"  <label>TWR_MODE: <select id='twrmode'><option value='1'>Double-Sided</option><option value='0'>Single-Sided</option></select></label>"
"  <label>ROLE: <select id='role'><option value='1'>TAG</option><option value='0'>ANCHOR</option></select></label>"
"  <label>k_pos: <input id='kpos' type='number' min='0' max='8'></label>"
"  <label>k_spd: <input id='kspd' type='number' min='0' max='8'></label>"
"  <label>k_acc: <input id='kacc' type='number' min='0' max='8'></label>"
"  <button onclick='save()'>Save</button>"
" </div>"
" <div>"
"  <label>Plot metric:"
"   <select id='metric'>"
"     <option value='pos'>Position (cm)</option>"
"     <option value='spd'>Speed (cm/s)</option>"
"     <option value='acc'>Acceleration (cm/s²)</option>"
"   </select>"
"  </label>"
"  <label>Time window (s): <input id='span' type='number' min='1' max='120' value='10'></label>"
"  <canvas id='plot' width='600' height='240'></canvas>"
" </div>"
"</div>"
"<hr>"
"<div id='live'>t=0.00s pos=0 cm spd=0 cm/s acc=0 cm/s²</div>"
"<script>"
"const $=id=>document.getElementById(id);"
"function load(){fetch('/api/cfg',{cache:'no-store'}).then(r=>r.json()).then(c=>{"
"  $('pan').value  = c.panid;"
"  $('mac').value  = c.mac16;"
"  $('rid').value  = c.remote_id;"
"  $('tpd').value  = c.tpd;"
"  $('ant').value  = c.ant;"
"  $('twrmode').value = String(c.mode);"
"  $('role').value = String(c.role);"
"  $('kpos').value = c.k_pos;"
"  $('kspd').value = c.k_spd;"
"  $('kacc').value = c.k_acc;"
"}).catch(()=>{});} load();"
"fetch('/api/id',{cache:'no-store'}).then(r=>r.json()).then(j=>{"
"  const hex=j.mac16.toString(16).padStart(4,'0').toUpperCase();"
"  $('hdr').textContent='Device MAC16=0x'+hex+' (ROLE='+(j.role?'TAG':'ANCHOR')+')';"
"}).catch(()=>{});"
"function save(){const q=new URLSearchParams({"
"  pan:$('pan').value,mac:$('mac').value,rid:$('rid').value,tpd:$('tpd').value," 
"  ant:$('ant').value,mode:$('twrmode').value,role:$('role').value,kpos:$('kpos').value,kspd:$('kspd').value,kacc:$('kacc').value});"
"  fetch('/api/set?'+q,{cache:'no-store'}).then(()=>load());}"
"function draw(t, v, label){"
"  const ctx=$('plot').getContext('2d');"
"  const W=ctx.canvas.width, H=ctx.canvas.height;"
"  ctx.clearRect(0,0,W,H);"
"  ctx.fillStyle='#fff'; ctx.fillRect(0,0,W,H);"
"  ctx.strokeStyle='#ddd'; ctx.lineWidth=1;"
"  for(let i=0;i<=5;i++){let y=i*H/5; ctx.beginPath(); ctx.moveTo(0,y); ctx.lineTo(W,y); ctx.stroke();}"
"  if(t.length<2) return;"
"  const t0=t[0], t1=t[t.length-1];"
"  let vmin=+Infinity, vmax=-Infinity;"
"  for(let x of v){ if(x<vmin)vmin=x; if(x>vmax)vmax=x; }"
"  if(vmax===vmin){ vmin-=1; vmax+=1; }"
"  ctx.strokeStyle='#888'; ctx.lineWidth=1.5;"
"  ctx.beginPath(); ctx.moveTo(40,10); ctx.lineTo(40,H-20); ctx.lineTo(W-10,H-20); ctx.stroke();"
"  ctx.strokeStyle='#06c'; ctx.lineWidth=2;"
"  ctx.beginPath();"
"  for(let i=0;i<t.length;i++){"
"     const x=40 + (t[i]-t0)/(t1-t0)*(W-50);"
"     const y=(H-20) - (v[i]-vmin)/(vmax-vmin)*(H-30);"
"     if(i===0) ctx.moveTo(x,y); else ctx.lineTo(x,y);"
"  }"
"  ctx.stroke();"
"  ctx.fillStyle='#000'; ctx.fillText(label, 48, 18);"
"}"
"function refresh(){"
"  fetch('/api/data',{cache:'no-store'}).then(r=>r.json()).then(d=>{"
"    $('live').textContent='t='+d.t.toFixed(2)+'s   pos='+d.pos.toFixed(1)+' cm   spd='"
"       +d.spd.toFixed(2)+' cm/s   acc='+d.acc.toFixed(2)+' cm/s²';"
"  }).catch(()=>{});"
"  const kind=$('metric').value; const sec=parseFloat($('span').value||'10');"
"  fetch('/api/series?kind='+encodeURIComponent(kind)+'&sec='+encodeURIComponent(sec),{cache:'no-store'})"
"   .then(r=>r.json()).then(s=>{"
"      const label = kind==='pos' ? 'Position (cm)' : (kind==='spd' ? 'Speed (cm/s)' : 'Acceleration (cm/s²)');"
"      if(s.t && s.v && s.t.length===s.v.length && s.t.length>0) draw(s.t, s.v, label);"
"   }).catch(()=>{});"
"}"
"setInterval(refresh, 250);"
"</script></body></html>";

/* ========= NVS helpers ========= */
static esp_err_t cfg_save_to_nvs(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_blob(h, NVS_KEY, &g_cfg, sizeof(g_cfg));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    ESP_LOGI(TAG, "Config saved to NVS (%d bytes)", (int)sizeof(g_cfg));
    return err;
}

static void cfg_load_from_nvs(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READONLY, &h);
    if (err != ESP_OK) {
        ESP_LOGI(TAG, "No NVS namespace yet (using defaults)");
        return;
    }
    size_t need = 0;
    err = nvs_get_blob(h, NVS_KEY, NULL, &need);
    if (err == ESP_OK && need == sizeof(g_cfg)) {
        err = nvs_get_blob(h, NVS_KEY, &g_cfg, &need);
        if (err == ESP_OK) ESP_LOGI(TAG, "Loaded config from NVS");
    } else {
        ESP_LOGI(TAG, "No saved config or size mismatch (keeping defaults)");
    }
    nvs_close(h);
}

/* ========= small query parsers ========= */
static void parse_u16(const char* qs, const char* key, uint16_t* tgt)
{
    char v[16];
    if (httpd_query_key_value(qs, key, v, sizeof(v)) == ESP_OK) {
        int x = atoi(v);
        if (x < 0) x = 0;
        else if (x > 65535) x = 65535;
        *tgt = (uint16_t)x;
    }
}

static void parse_u8(const char* qs, const char* key, uint8_t* tgt, uint8_t max)
{
    char v[8];
    if (httpd_query_key_value(qs, key, v, sizeof(v)) == ESP_OK) {
        int x = atoi(v);
        if (x < 0) x = 0;
        else if (x > max) x = max;
        *tgt = (uint8_t)x;
    }
}

static float parse_f32_default(const char* qs, const char* key, float defv)
{
    char v[16];
    if (httpd_query_key_value(qs, key, v, sizeof(v)) == ESP_OK) {
        return (float)atof(v);
    }
    return defv;
}

/* ========= HTTP handlers (fwd decl) ========= */
static esp_err_t index_get  (httpd_req_t* r);
static esp_err_t cfg_get    (httpd_req_t* r);
static esp_err_t set_get    (httpd_req_t* r);
static esp_err_t data_get   (httpd_req_t* r);
static esp_err_t series_get (httpd_req_t* r);
static esp_err_t id_get     (httpd_req_t* r);
static esp_err_t reboot_get (httpd_req_t* r);

/* ========= HTTP handlers ========= */
static esp_err_t index_get(httpd_req_t* r)
{
    httpd_resp_set_type(r, "text/html");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_send(r, index_html, strlen(index_html));
}

static esp_err_t cfg_get(httpd_req_t* r)
{
    char buf[192];
    int n = snprintf(buf, sizeof(buf),
        "{\"panid\":%u,\"mac16\":%u,\"remote_id\":%u,"
        "\"tpd\":%u,\"mode\":%u,\"role\":%u,\"k_pos\":%u,\"k_spd\":%u,\"k_acc\":%u,"
        "\"ant\":%u}",
        g_cfg.panid,
        g_cfg.mac16,
        g_cfg.remote_id,
        g_cfg.twr_processing_delay_us,
        g_cfg.twr_mode,
        g_cfg.role,
        g_cfg.k_pos,
        g_cfg.k_spd,
        g_cfg.k_acc,
        g_cfg.ant_delay
    );
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_send(r, buf, n);
}

static esp_err_t set_get(httpd_req_t* r)
{
    char qs[256];
    if (httpd_req_get_url_query_str(r, qs, sizeof(qs)) == ESP_OK) {
        parse_u16(qs, "pan",  &g_cfg.panid);
        parse_u16(qs, "mac",  &g_cfg.mac16);
        parse_u16(qs, "rid",  &g_cfg.remote_id);
        parse_u16(qs, "tpd",  &g_cfg.twr_processing_delay_us);
        parse_u16(qs, "ant",  &g_cfg.ant_delay);
        parse_u8 (qs, "mode", &g_cfg.twr_mode, 1);
        parse_u8 (qs, "role", &g_cfg.role, 1);
        parse_u8 (qs, "kpos", &g_cfg.k_pos, 8);
        parse_u8 (qs, "kspd", &g_cfg.k_spd, 8);
        parse_u8 (qs, "kacc", &g_cfg.k_acc, 8);
        cfg_save_to_nvs();
    }
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_sendstr(r, "OK");
}

static esp_err_t data_get(httpd_req_t* r)
{
    char buf[160];
    int n = snprintf(buf, sizeof(buf),
        "{\"t\":%.3f,\"pos\":%.3f,\"spd\":%.3f,\"acc\":%.3f}",
        live_t, live_pos, live_spd, live_acc
    );
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_send(r, buf, n);
}

/* === NEW: time-series endpoint for plotting ===
   GET /api/series?kind=pos|spd|acc&sec=10  -> { "t":[...], "v":[...] } */
static esp_err_t series_get(httpd_req_t* r)
{
    // Parse kind/sec
    char qs[64], kind[8] = "pos";
    float sec = 10.f;
    if (httpd_req_get_url_query_str(r, qs, sizeof(qs)) == ESP_OK) {
        httpd_query_key_value(qs, "kind", kind, sizeof(kind));
        sec = parse_f32_default(qs, "sec", 10.f);
        if (sec < 1.f) sec = 1.f;
        if (sec > 120.f) sec = 120.f;
    }

    // Fetch samples
    const size_t MAX = 512;
    kin_sample_t *tmp = (kin_sample_t*)malloc(MAX * sizeof(kin_sample_t));
    if (!tmp) return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "oom");
    size_t n = kin_copy_recent(tmp, MAX, sec);

    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    httpd_resp_sendstr_chunk(r, "{\"t\":[");
    for (size_t i = 0; i < n; ++i) {
        char num[32];
        int m = snprintf(num, sizeof(num), (i ? ",%.3f" : "%.3f"), tmp[i].t);
        httpd_resp_send_chunk(r, num, m);
    }
    httpd_resp_sendstr_chunk(r, "],\"v\":[");
    for (size_t i = 0; i < n; ++i) {
        float v = (!strcmp(kind,"spd")) ? tmp[i].spd :
                  (!strcmp(kind,"acc")) ? tmp[i].acc : tmp[i].pos;
        char num[32];
        int m = snprintf(num, sizeof(num), (i ? ",%.3f" : "%.3f"), v);
        httpd_resp_send_chunk(r, num, m);
    }
    httpd_resp_sendstr_chunk(r, "]}");
    httpd_resp_send_chunk(r, NULL, 0);
    free(tmp);
    return ESP_OK;
}

static esp_err_t id_get(httpd_req_t* r)
{
    char buf[96];
    int n = snprintf(buf, sizeof(buf),
        "{\"mac16\":%u,\"panid\":%u,\"role\":%u}",
        g_cfg.mac16, g_cfg.panid, g_cfg.role
    );
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_send(r, buf, n);
}

static esp_err_t reboot_get(httpd_req_t* r)
{
    httpd_resp_sendstr(r, "OK");
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_restart();
    return ESP_OK;
}

/* ========= HTTP server + SoftAP ========= */
static httpd_handle_t start_http(void)
{
    httpd_handle_t srv = NULL;
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = 80;

    if (httpd_start(&srv, &cfg) != ESP_OK) return NULL;

    httpd_uri_t u_idx     = { .uri="/",            .method=HTTP_GET, .handler=index_get   };
    httpd_uri_t u_cfg     = { .uri="/api/cfg",     .method=HTTP_GET, .handler=cfg_get     };
    httpd_uri_t u_set     = { .uri="/api/set",     .method=HTTP_GET, .handler=set_get     };
    httpd_uri_t u_data    = { .uri="/api/data",    .method=HTTP_GET, .handler=data_get    };
    httpd_uri_t u_series  = { .uri="/api/series",  .method=HTTP_GET, .handler=series_get  };
    httpd_uri_t u_id      = { .uri="/api/id",      .method=HTTP_GET, .handler=id_get      };
    httpd_uri_t u_reboot  = { .uri="/api/reboot",  .method=HTTP_GET, .handler=reboot_get  };

    httpd_register_uri_handler(srv, &u_idx);
    httpd_register_uri_handler(srv, &u_cfg);
    httpd_register_uri_handler(srv, &u_set);
    httpd_register_uri_handler(srv, &u_data);
    httpd_register_uri_handler(srv, &u_series);
    httpd_register_uri_handler(srv, &u_id);
    httpd_register_uri_handler(srv, &u_reboot);
    return srv;
}

static void wifi_softap_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    /* SSID from saved MAC16; if zero, seed from chip MAC */
    uint16_t id = g_cfg.mac16;
    if (id == 0) {
        uint8_t mac[6];
        esp_read_mac(mac, ESP_MAC_WIFI_STA);
        id = ((uint16_t)mac[4] << 8) | mac[5];
    }

    char ssid[20];
    snprintf(ssid, sizeof(ssid), "DW3000_%04X", id);

    wifi_config_t ap = { 0 };
    memcpy(ap.ap.ssid, ssid, strlen(ssid));
    ap.ap.ssid_len       = strlen(ssid);
    strcpy((char*)ap.ap.password, "tracking");   // ≥8 chars for WPA/WPA2
    ap.ap.authmode       = WIFI_AUTH_WPA_WPA2_PSK;
    ap.ap.max_connection = 4;
    ap.ap.channel        = 1;

    if (strlen((char*)ap.ap.password) == 0) ap.ap.authmode = WIFI_AUTH_OPEN;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "SoftAP SSID=%s pass=%s (http://192.168.4.1)", ssid, ap.ap.password);
}

/* ========= Public entry ========= */
esp_err_t web_if_start(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    cfg_load_from_nvs();       // load persisted g_cfg before building SSID
    wifi_softap_start();
    return start_http() ? ESP_OK : ESP_FAIL;
}
