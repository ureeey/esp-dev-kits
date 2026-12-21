/*
 * app_web.c - read-only web file server (esp_http_server)
 *
 * Started by app_wifi_init() once the WiFi stack (and hence lwIP) is up.
 * A browser on the LAN can list and download the SD-card files:
 *   GET /                     embedded HTML page (list + multi-select)
 *   GET /api/list             JSON list of SD-card files
 *   GET /api/download?name=x  single-file streamed download
 *   GET /api/zip?names=a,b,c  STORE-mode zip stream of several files
 *
 * The zip is built on the fly (STORE = no compression: MP4 is already
 * compressed, sensor CSV/JSON files are tiny); no zip files are stored on
 * the SD card. Responses are sent raw with an exact Content-Length so the
 * browser can show total size / progress / remaining time (esp_http_server's
 * httpd_resp_send_chunk() would force chunked encoding, hiding the length).
 *
 * Per-request memory (dir scan array, zip entry table, 4 KB chunk buffer) is
 * small and transient — allocated while serving one request and freed
 * afterwards.
 *
 * v1 is strictly read-only: no delete, no upload.
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <inttypes.h>
#include <dirent.h>
#include <sys/stat.h>
#include <time.h>

#include "esp_log.h"
#include "esp_http_server.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"

#include "bsp/esp-bsp.h"

#include "app_web.h"

static const char *TAG = "app_web";

/* All recordings land here (app_video_record.c) */
#define WEB_FILE_DIR   BSP_SD_MOUNT_POINT "/esp32_p4_mp4_save"
/* dirent d_name can be up to 255 bytes (web_name_ok caps it at 63) */
#define WEB_PATH_MAX   (sizeof(WEB_FILE_DIR) + 1 + 255 + 1)
#define WEB_MAX_FILES  200
#define WEB_CHUNK_SZ   4096
#define WEB_ZIP_MAX_FILES  64

static bool s_started = false;

typedef struct {
    char name[64];
    long size;    /* stat st_size */
    int  num;     /* recording number (recipe_N.mp4), -1 = not a recording */
} web_file_t;

typedef struct {
    char name[64];
    uint32_t size;
    uint32_t crc;
    uint32_t offset;      /* local header offset in the zip stream */
    uint16_t dos_time;
    uint16_t dos_date;
} web_zip_entry_t;

/* ------------------------------------------------------------------ */
/* Embedded web page (RODATA, served from flash/PSRAM XIP)             */
/* ------------------------------------------------------------------ */

static const char WEB_INDEX_HTML[] =
    "<!doctype html><html lang=\"zh\"><head>"
    "<meta charset=\"utf-8\">"
    "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
    "<title>做菜过程记录仪 · SD 文件</title>"
    "<style>"
    "body{font-family:system-ui,sans-serif;margin:0;background:#f5f5f5;color:#222}"
    "header{background:#333;color:#fff;padding:14px 20px}"
    "header h1{margin:0;font-size:18px}"
    "header p{margin:4px 0 0;font-size:12px;opacity:.7}"
    "main{max-width:760px;margin:20px auto;padding:0 16px}"
    ".bar{display:flex;justify-content:space-between;align-items:center;margin-bottom:12px;gap:10px;position:sticky;top:0;z-index:10;background:#f5f5f5;padding:8px 0}"
    ".tabs{display:flex;gap:6px}"
    "button{padding:8px 16px;border:0;border-radius:6px;background:#333;color:#fff;cursor:pointer}"
    "button:disabled{background:#aaa;cursor:default}"
    "button.tab{background:#ddd;color:#333;padding:6px 12px}"
    "button.tab.active{background:#333;color:#fff}"
    "table{width:100%;border-collapse:collapse;background:#fff;border-radius:8px;overflow:hidden}"
    "th,td{text-align:left;padding:10px 14px;border-bottom:1px solid #eee;font-size:14px}"
    "th{background:#fafafa}"
    "th.chk,td.chk{width:36px}"
    "td.num{color:#999;width:48px}"
    "td.size{width:90px;color:#666}"
    "td.files{font-size:12px;color:#555;line-height:1.6}"
    "td.act{width:96px}"
    "a{color:#06c;text-decoration:none}"
    "a:hover{text-decoration:underline}"
    ".hint{background:#fff;padding:24px;border-radius:8px;text-align:center;color:#888}"
    "</style></head><body>"
    "<header><h1>做菜过程记录仪 · SD 卡文件</h1><p id=\"addr\"></p></header>"
    "<main>"
    "<div class=\"bar\">"
    "<div class=\"tabs\">"
    "<button id=\"tab-files\" class=\"tab\" onclick=\"setView('files')\">原始文件</button>"
    "<button id=\"tab-sessions\" class=\"tab active\" onclick=\"setView('sessions')\">会话</button>"
    "</div>"
    "<span id=\"summary\"></span>"
    "<button id=\"dlbtn\" onclick=\"downloadSelected()\" style=\"display:none\" disabled>下载所选</button>"
    "</div>"
    "<div id=\"content\"><div class=\"hint\">加载中…</div></div>"
    "</main>"
    "<script>"
    "document.getElementById('addr').textContent='board: '+location.host;"
    "var view='sessions',data=null;"
    "function fmt(n){"
    "if(n>=1e9)return(n/1e9).toFixed(1)+' GB';"
    "if(n>=1e6)return(n/1e6).toFixed(1)+' MB';"
    "if(n>=1e3)return(n/1e3).toFixed(1)+' KB';"
    "return n+' B';}"
    "function getSelected(){return Array.prototype.slice.call(document.querySelectorAll('.sel:checked')).map(function(c){return c.value;});}"
    "function updateSel(){var n=getSelected().length;var b=document.getElementById('dlbtn');b.disabled=(n===0);b.textContent='下载所选 ('+n+')';}"
    "function toggleAll(on){document.querySelectorAll('.sel').forEach(function(c){c.checked=on;});updateSel();}"
    "function downloadSelected(){var names=getSelected();if(!names.length)return;if(names.length===1){window.location.href='/api/download?name='+encodeURIComponent(names[0]);return;}window.location.href='/api/zip?names='+names.join(',');}"
    "function downloadSession(id){"
    "var fs=data.files.filter(function(f){return f.num===id;}).map(function(f){return f.name;});"
    "if(!fs.length)return;"
    "window.location.href='/api/zip?names='+fs.join(',')+'&file=recipe_'+id+'.zip';}"
    "function setView(v){view=v;render();}"
    "function render(){"
    "document.getElementById('tab-files').className='tab'+(view==='files'?' active':'');"
    "document.getElementById('tab-sessions').className='tab'+(view==='sessions'?' active':'');"
    "document.getElementById('dlbtn').style.display=(view==='files')?'':'none';"
    "var c=document.getElementById('content');"
    "if(data===null)return;"
    "var d=data;"
    "if(!d.sd){c.innerHTML='<div class=\"hint\">SD 卡未就绪(未插入或正在初始化),请刷新重试</div>';return;}"
    "if(d.files.length===0){c.innerHTML='<div class=\"hint\">没有文件</div>';return;}"
    "if(view==='files'){"
    "var total=0,rows='';"
    "d.files.forEach(function(f){"
    "total+=f.size;"
    "rows+='<tr><td class=\"chk\"><input type=\"checkbox\" class=\"sel\" value=\"'+f.name+'\" onchange=\"updateSel()\"></td>"
    "<td class=\"num\">'+(f.num>=0?f.num:'')+'</td>"
    "<td><a href=\"/api/download?name='+encodeURIComponent(f.name)+'\" download>'+f.name+'</a></td>"
    "<td class=\"size\">'+fmt(f.size)+'</td></tr>';});"
    "c.innerHTML='<table><tr><th class=\"chk\"><input type=\"checkbox\" onchange=\"toggleAll(this.checked)\"></th>"
    "<th>#</th><th>文件名</th><th>大小</th></tr>'+rows+'</table>';"
    "document.getElementById('summary').textContent=d.count+' 个文件 · 共 '+fmt(total);"
    "updateSel();"
    "}else{"
    "var map={};"
    "d.files.forEach(function(f){if(f.num>=0){(map[f.num]=map[f.num]||[]).push(f);}});"
    "var ids=Object.keys(map).map(Number).sort(function(a,b){return b-a;});"
    "if(ids.length===0){c.innerHTML='<div class=\"hint\">没有会话(尚无 recipe_N 系列文件)</div>';document.getElementById('summary').textContent='';return;}"
    "var total=0,rows='';"
    "ids.forEach(function(id){"
    "var sz=0,names=[];"
    "map[id].forEach(function(f){sz+=f.size;names.push(f.name);});"
    "total+=sz;"
    "rows+='<tr><td class=\"num\">'+id+'</td><td class=\"files\">'+names.join('<br>')+'</td>'"
    "+'<td class=\"size\">'+fmt(sz)+'</td>'"
    "+'<td class=\"act\"><button onclick=\"downloadSession('+id+')\">下载 zip</button></td></tr>';});"
    "c.innerHTML='<table><tr><th>#</th><th>包含文件</th><th>大小</th><th></th></tr>'+rows+'</table>';"
    "document.getElementById('summary').textContent=ids.length+' 个会话 · 共 '+fmt(total);"
    "}}"
    "function load(){"
    "fetch('/api/list').then(function(r){return r.json()}).then(function(d){data=d;render();})"
    ".catch(function(){data={sd:false,files:[],count:0};document.getElementById('content').innerHTML='<div class=\"hint\">请求失败,请刷新</div>';});}"
    "load();"
    "</script></body></html>";

/* ------------------------------------------------------------------ */
/* Helpers                                                             */
/* ------------------------------------------------------------------ */

/* Only plain-ASCII file names are served: safe for JSON without escaping,
 * for URL encoding and for path building. */
static bool web_name_ok(const char *name)
{
    size_t len = strlen(name);
    if (len == 0 || len >= 64) {
        return false;
    }
    for (size_t i = 0; i < len; i++) {
        char c = name[i];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-')) {
            return false;
        }
    }
    return true;
}

/* Session number from "recipe_N.<anything>" (video, temp.csv, weight.csv,
 * meta.json ...), -1 if the file is not a session file */
static int web_parse_num(const char *name)
{
    int n = 0;
    if (sscanf(name, "recipe_%d.", &n) == 1) {
        return n;
    }
    return -1;
}

/* Newest recording first; non-recording files after, sorted by name */
static int web_file_cmp(const void *a, const void *b)
{
    const web_file_t *fa = a;
    const web_file_t *fb = b;
    if (fa->num >= 0 && fb->num >= 0) {
        return fb->num - fa->num;
    }
    if (fa->num >= 0) {
        return -1;
    }
    if (fb->num >= 0) {
        return 1;
    }
    return strcmp(fa->name, fb->name);
}

/* Send all bytes through the raw httpd_send() (handles partial sends).
 * Returns 0 on success, -1 on error / peer gone. */
static int web_send_all(httpd_req_t *req, const char *buf, size_t len)
{
    while (len > 0) {
        int ret = httpd_send(req, buf, len);
        if (ret <= 0) {
            return -1;
        }
        buf += ret;
        len -= (size_t)ret;
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* Zip (STORE) helpers                                                 */
/* ------------------------------------------------------------------ */

static void web_put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void web_put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

/* MS-DOS date/time for the zip headers (clamped to 1980-01-01 if unset) */
static void web_dos_time(time_t t, uint16_t *dos_time, uint16_t *dos_date)
{
    struct tm tm;
    if (t > 0 && localtime_r(&t, &tm) != NULL && tm.tm_year + 1900 >= 1980) {
        int year = tm.tm_year + 1900;
        if (year > 2107) {
            year = 2107;
        }
        *dos_date = (uint16_t)(((year - 1980) << 9) |
                               ((tm.tm_mon + 1) << 5) | tm.tm_mday);
        *dos_time = (uint16_t)((tm.tm_hour << 11) | (tm.tm_min << 5) |
                               (tm.tm_sec / 2));
        return;
    }
    *dos_date = (uint16_t)((0 << 9) | (1 << 5) | 1);   /* 1980-01-01 */
    *dos_time = 0;
}

/* Standard zip CRC-32 over a whole file. esp_rom_crc32_le(0, ...) yields
 * the standard value ("123456789" -> 0xCBF43926) and can be chained across
 * chunks by feeding the returned crc back in. */
static bool web_crc32_file(const char *path, uint32_t expect_size,
                           char *buf, size_t buf_len, uint32_t *crc_out)
{
    FILE *fp = fopen(path, "rb");
    if (fp == NULL) {
        return false;
    }
    uint32_t crc = 0;
    uint32_t total = 0;
    size_t n;
    while ((n = fread(buf, 1, buf_len, fp)) > 0) {
        crc = esp_rom_crc32_le(crc, (const uint8_t *)buf, (uint32_t)n);
        total += (uint32_t)n;
    }
    fclose(fp);
    if (total != expect_size) {
        return false;
    }
    *crc_out = crc;
    return true;
}

/* ------------------------------------------------------------------ */
/* HTTP handlers                                                       */
/* ------------------------------------------------------------------ */

/* GET / : the embedded page */
static esp_err_t web_index_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, WEB_INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

/* GET /api/list : JSON inventory of the SD recording dir */
static esp_err_t web_list_handler(httpd_req_t *req)
{
    DIR *dir = opendir(WEB_FILE_DIR);
    if (dir == NULL) {
        /* SD missing or not mounted */
        static const char msg[] = "{\"sd\":false,\"count\":0,\"files\":[]}";
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, msg, HTTPD_RESP_USE_STRLEN);
    }

    web_file_t *files = calloc(WEB_MAX_FILES, sizeof(web_file_t));
    if (files == NULL) {
        closedir(dir);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no memory");
        return ESP_FAIL;
    }

    int count = 0;
    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL && count < WEB_MAX_FILES) {
        if (!web_name_ok(ent->d_name)) {
            continue;
        }
        char path[WEB_PATH_MAX];
        snprintf(path, sizeof(path), "%s/%s", WEB_FILE_DIR, ent->d_name);
        struct stat st;
        if (stat(path, &st) != 0) {
            continue;
        }
        web_file_t *f = &files[count];
        strncpy(f->name, ent->d_name, sizeof(f->name) - 1);
        f->size = (long)st.st_size;
        f->num = web_parse_num(ent->d_name);
        count++;
    }
    closedir(dir);
    qsort(files, count, sizeof(web_file_t), web_file_cmp);

    /* Names are web_name_ok-validated: JSON needs no escaping */
    size_t cap = (size_t)count * 96 + 96;
    char *json = malloc(cap);
    if (json == NULL) {
        free(files);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no memory");
        return ESP_FAIL;
    }

    int off = snprintf(json, cap, "{\"sd\":true,\"count\":%d,\"files\":[", count);
    for (int i = 0; i < count; i++) {
        off += snprintf(json + off, cap - off,
                        "%s{\"name\":\"%s\",\"size\":%ld,\"num\":%d}",
                        (i == 0) ? "" : ",", files[i].name,
                        files[i].size, files[i].num);
        if (off >= (int)cap - 1) {
            free(json);
            free(files);
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "list too long");
            return ESP_FAIL;
        }
    }
    off += snprintf(json + off, cap - off, "]}");

    free(files);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t ret = httpd_resp_send(req, json, off);
    free(json);

    ESP_LOGI(TAG, "list: %d files", count);
    return ret;
}

/* GET /api/download?name=xx : stream one file */
static esp_err_t web_download_handler(httpd_req_t *req)
{
    int64_t t0 = esp_timer_get_time();

    char name[64] = {0};
    size_t qlen = httpd_req_get_url_query_len(req) + 1;
    if (qlen <= 1) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid file name");
        return ESP_FAIL;
    }
    char *query = malloc(qlen);
    if (query == NULL) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no memory");
        return ESP_FAIL;
    }
    bool ok = httpd_req_get_url_query_str(req, query, qlen) == ESP_OK &&
              httpd_query_key_value(query, "name", name, sizeof(name)) == ESP_OK &&
              web_name_ok(name);
    free(query);
    if (!ok) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid file name");
        return ESP_FAIL;
    }

    char path[WEB_PATH_MAX];
    snprintf(path, sizeof(path), "%s/%s", WEB_FILE_DIR, name);

    struct stat st;
    if (stat(path, &st) != 0) {
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "file not found");
        return ESP_FAIL;
    }

    FILE *fp = fopen(path, "rb");
    if (fp == NULL) {
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "open failed");
        return ESP_FAIL;
    }

    /* Raw response via httpd_send(): lets the browser see the exact file
     * length (httpd_resp_send_chunk() would force chunked encoding). */
    char hdr[192];
    int hdr_len = snprintf(hdr, sizeof(hdr),
                           "HTTP/1.1 200 OK\r\n"
                           "Content-Type: application/octet-stream\r\n"
                           "Content-Disposition: attachment; filename=\"%s\"\r\n"
                           "Content-Length: %ld\r\n"
                           "Connection: close\r\n"
                           "\r\n",
                           name, (long)st.st_size);
    if (hdr_len <= 0 || hdr_len >= (int)sizeof(hdr)) {
        fclose(fp);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "header too long");
        return ESP_FAIL;
    }

    char *chunk = malloc(WEB_CHUNK_SZ);
    if (chunk == NULL) {
        fclose(fp);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no memory");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "download: %s (%ld bytes)", name, (long)st.st_size);

    esp_err_t ret = ESP_OK;
    if (web_send_all(req, hdr, hdr_len) != 0) {
        ESP_LOGW(TAG, "download %s: header send failed", name);
        ret = ESP_FAIL;
    } else {
        size_t n;
        while ((n = fread(chunk, 1, WEB_CHUNK_SZ, fp)) > 0) {
            if (web_send_all(req, chunk, n) != 0) {
                ESP_LOGW(TAG, "download %s aborted", name);
                ret = ESP_FAIL;
                break;
            }
        }
    }
    free(chunk);
    fclose(fp);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "download %s done in %d ms", name,
                 (int)((esp_timer_get_time() - t0) / 1000));
    }
    return ret;
}

/* GET /api/zip?names=a,b,c : STORE-mode zip stream of the listed files */
static esp_err_t web_zip_handler(httpd_req_t *req)
{
    int64_t t0 = esp_timer_get_time();
    esp_err_t ret = ESP_OK;
    char *query = NULL;
    char *names = NULL;
    web_zip_entry_t *ents = NULL;
    char *chunk = NULL;
    char zipname[80] = "recipe_files.zip";
    httpd_err_code_t err_code = HTTPD_500_INTERNAL_SERVER_ERROR;
    const char *err_msg = NULL;

    /* --- query string: "names=file1,file2,...[&file=out.zip]" --- */
    size_t qlen = httpd_req_get_url_query_len(req) + 1;
    if (qlen <= 1) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing names");
        return ESP_FAIL;
    }
    query = malloc(qlen);
    names = malloc(qlen);
    if (query == NULL || names == NULL) {
        err_msg = "no memory";
        goto fail;
    }
    if (httpd_req_get_url_query_str(req, query, qlen) != ESP_OK) {
        err_code = HTTPD_400_BAD_REQUEST;
        err_msg = "missing names";
        goto fail;
    }
    if (httpd_query_key_value(query, "file", zipname, sizeof(zipname)) == ESP_OK &&
        !web_name_ok(zipname)) {
        strlcpy(zipname, "recipe_files.zip", sizeof(zipname));
    }
    if (httpd_query_key_value(query, "names", names, qlen) != ESP_OK) {
        err_code = HTTPD_400_BAD_REQUEST;
        err_msg = "missing names";
        goto fail;
    }
    free(query);
    query = NULL;

    ents = calloc(WEB_ZIP_MAX_FILES, sizeof(web_zip_entry_t));
    chunk = malloc(WEB_CHUNK_SZ);
    if (ents == NULL || chunk == NULL) {
        err_msg = "no memory";
        goto fail;
    }

    /* --- pass 1: validate names, stat, compute CRC32 per file --- */
    int count = 0;
    char *p = names;
    while (p != NULL && *p != '\0') {
        char *comma = strchr(p, ',');
        if (comma != NULL) {
            *comma = '\0';
        }
        const char *name = p;
        p = (comma != NULL) ? comma + 1 : NULL;

        if (!web_name_ok(name)) {
            err_code = HTTPD_400_BAD_REQUEST;
            err_msg = "invalid file name";
            goto fail;
        }
        if (count >= WEB_ZIP_MAX_FILES) {
            err_code = HTTPD_400_BAD_REQUEST;
            err_msg = "too many files";
            goto fail;
        }
        char path[WEB_PATH_MAX];
        snprintf(path, sizeof(path), "%s/%s", WEB_FILE_DIR, name);
        struct stat st;
        if (stat(path, &st) != 0 || !S_ISREG(st.st_mode)) {
            err_code = HTTPD_404_NOT_FOUND;
            err_msg = "file not found";
            goto fail;
        }
        if ((uint64_t)st.st_size > UINT32_MAX) {
            err_code = HTTPD_413_CONTENT_TOO_LARGE;
            err_msg = "file too large for zip32";
            goto fail;
        }
        web_zip_entry_t *e = &ents[count];
        strlcpy(e->name, name, sizeof(e->name));
        e->size = (uint32_t)st.st_size;
        web_dos_time(st.st_mtime, &e->dos_time, &e->dos_date);
        if (!web_crc32_file(path, e->size, chunk, WEB_CHUNK_SZ, &e->crc)) {
            err_msg = "crc read failed";
            goto fail;
        }
        count++;
    }
    if (count == 0) {
        err_code = HTTPD_400_BAD_REQUEST;
        err_msg = "no files";
        goto fail;
    }

    /* --- layout: local header + data per file, then central directory --- */
    uint64_t total = 0;
    for (int i = 0; i < count; i++) {
        uint64_t local = 30 + strlen(ents[i].name) + (uint64_t)ents[i].size;
        if (total + local > UINT32_MAX) {
            err_code = HTTPD_413_CONTENT_TOO_LARGE;
            err_msg = "zip too large (4GB zip32 limit)";
            goto fail;
        }
        ents[i].offset = (uint32_t)total;
        total += local;
    }
    uint32_t cd_offset = (uint32_t)total;
    uint64_t cd_size64 = 0;
    for (int i = 0; i < count; i++) {
        cd_size64 += 46 + strlen(ents[i].name);
    }
    if ((uint64_t)cd_offset + cd_size64 + 22 > UINT32_MAX) {
        err_code = HTTPD_413_CONTENT_TOO_LARGE;
        err_msg = "zip too large (4GB zip32 limit)";
        goto fail;
    }
    uint32_t cd_size = (uint32_t)cd_size64;
    total = (uint64_t)cd_offset + cd_size + 22;

    /* --- response header (exact Content-Length; raw, no chunked) --- */
    char hdr[256];
    int hdr_len = snprintf(hdr, sizeof(hdr),
                           "HTTP/1.1 200 OK\r\n"
                           "Content-Type: application/zip\r\n"
                           "Content-Disposition: attachment; filename=\"%s\"\r\n"
                           "Content-Length: %" PRIu64 "\r\n"
                           "Connection: close\r\n"
                           "\r\n",
                           zipname, total);
    if (hdr_len <= 0 || hdr_len >= (int)sizeof(hdr)) {
        err_msg = "header too long";
        goto fail;
    }

    ESP_LOGI(TAG, "zip: %d files, %" PRIu64 " bytes", count, total);

    if (web_send_all(req, hdr, (size_t)hdr_len) != 0) {
        ESP_LOGW(TAG, "zip aborted (header send failed)");
        ret = ESP_FAIL;
        goto cleanup;
    }

    /* --- stream local headers + file data --- */
    for (int i = 0; i < count; i++) {
        web_zip_entry_t *e = &ents[i];
        size_t nlen = strlen(e->name);
        uint8_t lh[30];
        web_put32(lh + 0, 0x04034b50);
        web_put16(lh + 4, 20);          /* version needed */
        web_put16(lh + 6, 0x0800);      /* flags: UTF-8 names */
        web_put16(lh + 8, 0);           /* method: store */
        web_put16(lh + 10, e->dos_time);
        web_put16(lh + 12, e->dos_date);
        web_put32(lh + 14, e->crc);
        web_put32(lh + 18, e->size);    /* compressed size */
        web_put32(lh + 22, e->size);    /* uncompressed size */
        web_put16(lh + 26, (uint16_t)nlen);
        web_put16(lh + 28, 0);          /* extra field length */

        char path[WEB_PATH_MAX];
        snprintf(path, sizeof(path), "%s/%s", WEB_FILE_DIR, e->name);
        FILE *fp = fopen(path, "rb");
        bool ok = fp != NULL &&
                  web_send_all(req, (const char *)lh, sizeof(lh)) == 0 &&
                  web_send_all(req, e->name, nlen) == 0;
        if (ok) {
            size_t n;
            uint32_t sent = 0;
            while ((n = fread(chunk, 1, WEB_CHUNK_SZ, fp)) > 0) {
                if (web_send_all(req, chunk, n) != 0) {
                    ok = false;
                    break;
                }
                sent += (uint32_t)n;
            }
            if (ok && sent != e->size) {
                ok = false;   /* file changed while streaming */
            }
        }
        if (fp != NULL) {
            fclose(fp);
        }
        if (!ok) {
            ESP_LOGW(TAG, "zip aborted at %s", e->name);
            ret = ESP_FAIL;
            goto cleanup;
        }
    }

    /* --- central directory --- */
    for (int i = 0; i < count; i++) {
        web_zip_entry_t *e = &ents[i];
        size_t nlen = strlen(e->name);
        uint8_t cd[46];
        web_put32(cd + 0, 0x02014b50);
        web_put16(cd + 4, 20);          /* version made by */
        web_put16(cd + 6, 20);          /* version needed */
        web_put16(cd + 8, 0x0800);      /* flags */
        web_put16(cd + 10, 0);          /* method: store */
        web_put16(cd + 12, e->dos_time);
        web_put16(cd + 14, e->dos_date);
        web_put32(cd + 16, e->crc);
        web_put32(cd + 20, e->size);
        web_put32(cd + 24, e->size);
        web_put16(cd + 28, (uint16_t)nlen);
        web_put16(cd + 30, 0);          /* extra field length */
        web_put16(cd + 32, 0);          /* comment length */
        web_put16(cd + 34, 0);          /* disk number start */
        web_put16(cd + 36, 0);          /* internal attrs */
        web_put32(cd + 38, 0);          /* external attrs */
        web_put32(cd + 42, e->offset);
        if (web_send_all(req, (const char *)cd, sizeof(cd)) != 0 ||
            web_send_all(req, e->name, nlen) != 0) {
            ESP_LOGW(TAG, "zip aborted (central dir)");
            ret = ESP_FAIL;
            goto cleanup;
        }
    }

    /* --- end of central directory --- */
    uint8_t eocd[22];
    web_put32(eocd + 0, 0x06054b50);
    web_put16(eocd + 4, 0);             /* this disk */
    web_put16(eocd + 6, 0);             /* central dir start disk */
    web_put16(eocd + 8, (uint16_t)count);
    web_put16(eocd + 10, (uint16_t)count);
    web_put32(eocd + 12, cd_size);
    web_put32(eocd + 16, cd_offset);
    web_put16(eocd + 20, 0);            /* comment length */
    if (web_send_all(req, (const char *)eocd, sizeof(eocd)) != 0) {
        ESP_LOGW(TAG, "zip aborted (eocd)");
        ret = ESP_FAIL;
        goto cleanup;
    }

    ESP_LOGI(TAG, "zip: %d files, %" PRIu64 " bytes, done in %d ms",
             count, total, (int)((esp_timer_get_time() - t0) / 1000));
    goto cleanup;

fail:
    if (err_msg != NULL) {
        httpd_resp_send_err(req, err_code, err_msg);
    }
    ret = ESP_FAIL;

cleanup:
    free(ents);
    free(chunk);
    free(names);
    free(query);
    return ret;
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */

esp_err_t app_web_start(void)
{
    if (s_started) {
        return ESP_OK;
    }

    httpd_handle_t server = NULL;
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_open_sockets = 3;
    cfg.lru_purge_enable = true;

    esp_err_t ret = httpd_start(&server, &cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed: %s", esp_err_to_name(ret));
        return ret;
    }

    static const httpd_uri_t uris[] = {
        { .uri = "/",             .method = HTTP_GET, .handler = web_index_handler },
        { .uri = "/api/list",     .method = HTTP_GET, .handler = web_list_handler },
        { .uri = "/api/download", .method = HTTP_GET, .handler = web_download_handler },
        { .uri = "/api/zip",      .method = HTTP_GET, .handler = web_zip_handler },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        if (httpd_register_uri_handler(server, &uris[i]) != ESP_OK) {
            ESP_LOGE(TAG, "register %s failed", uris[i].uri);
        }
    }

    s_started = true;
    ESP_LOGI(TAG, "web file server on port 80 (http://<board-ip>/)");
    return ESP_OK;
}
