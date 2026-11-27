#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "esp_camera.h"
#include "img_converters.h"

// =====================================================
// ESP32-CAM RHYX M21-45 / GC2145
// JPEG capture and multipart MJPEG streaming
// =====================================================

// CAMERA PINS
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5

#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

#define FLASH_LED_GPIO     4

// WIFI (master board access point)
const char* WIFI_SSID = "robot-master";
const char* WIFI_PASSWORD = "12345678";

// Fixed IP on the master AP so the master relay always finds the camera
IPAddress CAM_IP(192, 168, 4, 2);
IPAddress CAM_GATEWAY(192, 168, 4, 1);
IPAddress CAM_SUBNET(255, 255, 255, 0);

// SERVER
WebServer server(80);

bool cameraReady = false;

#define FRAME_SIZE_WITH_PSRAM     FRAMESIZE_QVGA
#define FRAME_SIZE_WITHOUT_PSRAM  FRAMESIZE_QVGA

// GC2145 has no hardware JPEG: capture RGB565 and convert each frame in software
#define JPEG_QUALITY 60

// =====================================================
// CAMERA INITIALIZATION
// =====================================================

bool initCamera() {

    Serial.println("\n[CAMERA] Initializing GC2145...");

    camera_config_t config = {};

    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;

    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;

    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;

    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;

    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;

    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_RGB565;
    config.jpeg_quality = 12;
    config.fb_count = psramFound() ? 2 : 1;
    config.grab_mode = CAMERA_GRAB_LATEST;

    // Pick resolution and buffer location based on PSRAM
    if (psramFound()) {
        config.frame_size = FRAME_SIZE_WITH_PSRAM;
        config.fb_location = CAMERA_FB_IN_PSRAM;
        Serial.println("[CAMERA] PSRAM found -> high resolution");
    } else {
        config.frame_size = FRAME_SIZE_WITHOUT_PSRAM;
        config.fb_location = CAMERA_FB_IN_DRAM;
        Serial.println("[CAMERA] No PSRAM -> low resolution");
    }

    Serial.printf("[MEMORY] PSRAM: %s\n",
                  psramFound() ? "YES" : "NO");

    Serial.printf("[MEMORY] Free heap: %lu\n",
                  (unsigned long)ESP.getFreeHeap());

    esp_err_t error = esp_camera_init(&config);

    if (error != ESP_OK) {

        Serial.printf(
            "[CAMERA] Initialization failed: 0x%x\n",
            error
        );

        return false;
    }

    sensor_t* sensor = esp_camera_sensor_get();

    if (sensor == nullptr) {

        Serial.println("[CAMERA] Sensor unavailable!");

        esp_camera_deinit();

        return false;
    }

    Serial.printf(
        "[CAMERA] Sensor PID: 0x%04X\n",
        sensor->id.PID
    );

    if (sensor->id.PID != 0x2145) {
        Serial.println("[WARNING] Unexpected sensor PID");
    }

    sensor->set_whitebal(sensor, 1);
    sensor->set_awb_gain(sensor, 1);
    sensor->set_exposure_ctrl(sensor, 1);
    sensor->set_gain_ctrl(sensor, 1);
    sensor->set_aec2(sensor, 1);
    sensor->set_ae_level(sensor, 1);
    sensor->set_brightness(sensor, 1);
    sensor->set_contrast(sensor, 1);
    sensor->set_saturation(sensor, 0);
    sensor->set_sharpness(sensor, 2);
    sensor->set_denoise(sensor, 1);
    sensor->set_lenc(sensor, 1);
    sensor->set_wpc(sensor, 1);
    sensor->set_bpc(sensor, 0);
    sensor->set_gainceiling(sensor, GAINCEILING_16X);

    Serial.println("[CAMERA] Initialized successfully!");

    return true;
}

// =====================================================
// JPEG CAPTURE AND MJPEG STREAM
// =====================================================

void handleCapture() {
    if (!cameraReady) {
        server.send(503, "text/plain", "Camera unavailable");
        return;
    }

    camera_fb_t* fb = esp_camera_fb_get();
    if (fb == nullptr) {
        server.send(500, "text/plain", "Capture failed");
        return;
    }

    uint8_t* jpgBuf = nullptr;
    size_t jpgLen = 0;
    bool converted = frame2jpg(fb, JPEG_QUALITY, &jpgBuf, &jpgLen);
    esp_camera_fb_return(fb);

    if (!converted) {
        server.send(500, "text/plain", "JPEG conversion failed");
        return;
    }

    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.sendHeader("Pragma", "no-cache");
    server.sendHeader("Content-Disposition", "inline");
    server.setContentLength(jpgLen);
    server.send(200, "image/jpeg", "");
    server.sendContent((const char*)jpgBuf, jpgLen);
    free(jpgBuf);
}

void handleStream() {
    if (!cameraReady) {
        server.send(503, "text/plain", "Camera unavailable");
        return;
    }

    WiFiClient client = server.client();
    client.println("HTTP/1.1 200 OK");
    client.println("Content-Type: multipart/x-mixed-replace; boundary=frame");
    client.println("Cache-Control: no-cache, no-store, must-revalidate");
    client.println("Pragma: no-cache");
    client.println("Connection: close");
    client.println();

    while (client.connected()) {
        camera_fb_t* fb = esp_camera_fb_get();
        if (fb == nullptr) {
            delay(10);
            continue;
        }

        uint8_t* jpgBuf = nullptr;
        size_t jpgLen = 0;
        bool converted = frame2jpg(fb, JPEG_QUALITY, &jpgBuf, &jpgLen);
        esp_camera_fb_return(fb);

        if (converted) {
            client.print("--frame\r\n");
            client.print("Content-Type: image/jpeg\r\n");
            client.printf("Content-Length: %u\r\n\r\n", (unsigned int)jpgLen);
            client.write(jpgBuf, jpgLen);
            client.print("\r\n");
            free(jpgBuf);
        }
        client.flush();
        yield();
    }
}

// =====================================================
// WEB DASHBOARD
// =====================================================

void handleRoot() {

    static const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
html,body{margin:0;background:#111;overflow:hidden}
#camera{display:block;width:100vw;height:100vh;object-fit:contain;background:#111}
</style>
</head>
<body>
<img id="camera" src="/stream" alt="Live camera">
</body>
</html>
)rawliteral";

    server.send(200, "text/html", webpage);
}

// =====================================================
// STATUS API
// =====================================================

void handleStatus() {

    String json = "{";

    json += "\"camera\":";
    json += cameraReady ? "true" : "false";

    json += ",\"psram\":";
    json += psramFound() ? "true" : "false";

    json += ",\"freeHeap\":";
    json += String(ESP.getFreeHeap());

    json += ",\"maxAllocHeap\":";
    json += String(ESP.getMaxAllocHeap());

    json += ",\"ip\":\"";
    json += WiFi.localIP().toString();
    json += "\"";

    json += "}";

    server.send(200, "application/json", json);
}

// =====================================================
// WIFI
// =====================================================

bool connectWiFi() {

    Serial.println("\n[WIFI] Connecting...");

    WiFi.mode(WIFI_STA);

    WiFi.setSleep(false);

    WiFi.config(CAM_IP, CAM_GATEWAY, CAM_SUBNET);

    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    int attempts = 0;

    while (
        WiFi.status() != WL_CONNECTED &&
        attempts < 30
    ) {

        delay(500);

        Serial.print(".");

        attempts++;
    }

    Serial.println();

    if (WiFi.status() != WL_CONNECTED) {

        Serial.println("[WIFI] Connection failed!");

        return false;
    }

    Serial.println("[WIFI] Connected!");

    Serial.print("[WIFI] IP: ");

    Serial.println(WiFi.localIP());

    return true;
}

// =====================================================
// SETUP
// =====================================================

void setup() {

    Serial.begin(115200);

    delay(2000);

    Serial.println();

    Serial.println("==============================");

    Serial.println("ESP32-CAM WEB SERVER");

    Serial.println("GC2145 CAMERA");

    Serial.println("==============================");

    Serial.printf(
        "[MEMORY] Free heap: %lu\n",
        (unsigned long)ESP.getFreeHeap()
    );

    Serial.printf(
        "[MEMORY] PSRAM: %s\n",
        psramFound() ? "YES" : "NO"
    );

    // Initialize camera
    cameraReady = initCamera();

    if (!cameraReady) {

        Serial.println("[FATAL] Camera unavailable!");

        return;
    }

    // Connect WiFi
    if (!connectWiFi()) {

        Serial.println("[FATAL] WiFi unavailable!");

        return;
    }

    // Register routes
    server.on("/", HTTP_GET, handleRoot);

    server.on("/capture", HTTP_GET, handleCapture);

    server.on("/stream", HTTP_GET, handleStream);

    server.on("/status", HTTP_GET, handleStatus);

    server.onNotFound([]() {

        server.send(404, "text/plain", "Not Found");

    });

    // Start HTTP server
    server.begin();

    Serial.println("\n==============================");

    Serial.println("[SERVER] HTTP server started!");

    Serial.println("[SYSTEM] ESP32-CAM READY!");

    Serial.print("[DASHBOARD] http://");

    Serial.println(WiFi.localIP());

    Serial.println("==============================");
}

// =====================================================
// LOOP
// =====================================================

void loop() {

    server.handleClient();

    static unsigned long lastStatusMs = 0;
    const unsigned long now = millis();
    if (now - lastStatusMs >= 5000) {
        lastStatusMs = now;
        Serial.printf(
            "[STATUS] Camera: %s | Wi-Fi: %s | Free heap: %lu\n",
            cameraReady ? "ready" : "unavailable",
            WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "disconnected",
            (unsigned long)ESP.getFreeHeap()
        );
    }

    delay(2);

}
