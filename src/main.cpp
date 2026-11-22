#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "esp_camera.h"

// =====================================================
// ESP32-CAM RHYX M21-45 / GC2145
// Image format: RGB565 -> BMP (row-by-row)
// No PSRAM required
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

// WIFI
const char* WIFI_SSID = "Han";
const char* WIFI_PASSWORD = "12345678";

// SERVER
WebServer server(80);

bool cameraReady = false;

// CAMERA SETTINGS
// RGB565 = 2 bytes per pixel, the whole frame must fit in one RAM block.
//
// With PSRAM (4 MB):
//   FRAMESIZE_QVGA   320x240   ~150 KB
//   FRAMESIZE_VGA    640x480   ~600 KB
//   FRAMESIZE_SVGA   800x600   ~940 KB
//   FRAMESIZE_XGA   1024x768   ~1.5 MB  (very slow over Wi-Fi as BMP)
//
// Without PSRAM (internal RAM only, ~100 KB max block):
//   FRAMESIZE_QQVGA  160x120   ~38 KB
//   FRAMESIZE_HQVGA  240x176   ~83 KB   <- the largest that usually fits
#define FRAME_SIZE_WITH_PSRAM     FRAMESIZE_VGA
#define FRAME_SIZE_WITHOUT_PSRAM  FRAMESIZE_HQVGA

// =====================================================
// BMP HELPERS
// =====================================================

void writeLE16(uint8_t* buffer, uint16_t value) {
    buffer[0] = value & 0xFF;
    buffer[1] = (value >> 8) & 0xFF;
}

void writeLE32(uint8_t* buffer, uint32_t value) {
    buffer[0] = value & 0xFF;
    buffer[1] = (value >> 8) & 0xFF;
    buffer[2] = (value >> 16) & 0xFF;
    buffer[3] = (value >> 24) & 0xFF;
}

// Convert one RGB565 pixel into BMP BGR888
void rgb565ToBGR(uint16_t pixel, uint8_t* output) {

    uint8_t red   = (pixel >> 11) & 0x1F;
    uint8_t green = (pixel >> 5) & 0x3F;
    uint8_t blue  = pixel & 0x1F;

    red   = (red << 3) | (red >> 2);
    green = (green << 2) | (green >> 4);
    blue  = (blue << 3) | (blue >> 2);

    output[0] = blue;
    output[1] = green;
    output[2] = red;
}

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

    config.xclk_freq_hz = 10000000;

    // Capture RGB565 directly
    config.pixel_format = PIXFORMAT_RGB565;

    config.jpeg_quality = 12;

    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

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

    Serial.printf("[MEMORY] Free heap: %u\n",
                  ESP.getFreeHeap());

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

    Serial.println("[CAMERA] Initialized successfully!");

    return true;
}

// =====================================================
// CAPTURE AND STREAM BMP
// =====================================================

void handleCapture() {

    if (!cameraReady) {
        server.send(503, "text/plain", "Camera unavailable");
        return;
    }

    Serial.println("\n[IMAGE] Capturing...");

    camera_fb_t* fb = esp_camera_fb_get();

    if (fb == nullptr) {

        Serial.println("[ERROR] Camera capture failed!");

        server.send(500, "text/plain", "Capture failed");

        return;
    }

    Serial.printf(
        "[IMAGE] Captured %dx%d, %u bytes\n",
        fb->width,
        fb->height,
        (unsigned int)fb->len
    );

    // Validate image format
    if (fb->format != PIXFORMAT_RGB565) {

        Serial.println("[ERROR] Unexpected pixel format!");

        esp_camera_fb_return(fb);

        server.send(500, "text/plain", "Invalid pixel format");

        return;
    }

    const uint32_t width = fb->width;
    const uint32_t height = fb->height;

    const uint32_t rowSize = ((width * 3 + 3) / 4) * 4;
    const uint32_t imageSize = rowSize * height;
    const uint32_t fileSize = 54 + imageSize;

    // BMP header
    uint8_t header[54] = {0};

    header[0] = 'B';
    header[1] = 'M';

    writeLE32(&header[2], fileSize);
    writeLE32(&header[10], 54);

    writeLE32(&header[14], 40);

    writeLE32(&header[18], width);
    writeLE32(&header[22], height);

    writeLE16(&header[26], 1);
    writeLE16(&header[28], 24);

    writeLE32(&header[34], imageSize);

    writeLE32(&header[38], 2835);
    writeLE32(&header[42], 2835);

    Serial.printf(
        "[IMAGE] BMP size: %u bytes\n",
        (unsigned int)fileSize
    );

    // Only one row buffer is required (sized for the actual frame width).
    uint8_t* rowBuffer = (uint8_t*)malloc(rowSize);

    if (rowBuffer == nullptr) {

        Serial.println("[ERROR] Row buffer allocation failed!");

        esp_camera_fb_return(fb);

        server.send(500, "text/plain", "Out of memory");

        return;
    }

    memset(rowBuffer, 0, rowSize);

    // Set HTTP headers
    server.sendHeader("Cache-Control", "no-store");
    server.sendHeader("Pragma", "no-cache");

    server.setContentLength(fileSize);

    server.send(200, "image/bmp", "");

    // Send BMP header
    server.sendContent(
        (const char*)header,
        sizeof(header)
    );

    // BMP stores rows bottom-up
    for (int y = height - 1; y >= 0; y--) {

        const uint8_t* source =
            fb->buf + (y * width * 2);

        for (uint32_t x = 0; x < width; x++) {

            uint16_t pixel =
                source[x * 2] |
                ((uint16_t)source[x * 2 + 1] << 8);

            rgb565ToBGR(
                pixel,
                &rowBuffer[x * 3]
            );
        }

        // Send one row at a time
        server.sendContent(
            (const char*)rowBuffer,
            rowSize
        );

        // Yield to the ESP32 scheduler
        yield();
    }

    free(rowBuffer);

    // Return frame buffer
    esp_camera_fb_return(fb);

    Serial.println("[HTTP] BMP image delivered!");

    Serial.printf(
        "[MEMORY] Free heap: %u\n",
        ESP.getFreeHeap()
    );
}

// =====================================================
// WEB DASHBOARD
// =====================================================

void handleRoot() {

    static const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<body>
<img id="camera">
<script>
const camera = document.getElementById("camera");
let busy = false;

async function capture() {
    if (busy) return;
    busy = true;
    try {
        const response = await fetch("/capture?t=" + Date.now(), { cache: "no-store" });
        if (response.ok) {
            const blob = await response.blob();
            const old = camera.src;
            camera.src = URL.createObjectURL(blob);
            if (old) URL.revokeObjectURL(old);
        }
    } catch (e) {}
    busy = false;
}

capture();
setInterval(capture, 1500);
</script>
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
        "[MEMORY] Free heap: %u\n",
        ESP.getFreeHeap()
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

    delay(2);

}
