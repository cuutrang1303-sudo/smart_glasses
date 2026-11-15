
#define BLYNK_TEMPLATE_ID "TMPL6p2hQgNZk"
#define BLYNK_TEMPLATE_NAME "CAM"

#define BLYNK_AUTH_TOKEN "FCF6qvBbMWIhrBtyKDGJYaF2cijMLTX1"

#include <Arduino.h>
#include <math.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <WebServer.h>
#include "esp_camera.h"
#include <BlynkSimpleEsp32.h>

static const char *WIFI_SSID =
    "Choang";
static const char *WIFI_PASSWORD =
    "choang1313:)";

static const char *CLOUDINARY_HOST =
    "api.cloudinary.com";
static const char *CLOUD_NAME =
    "cjq2w1u3";
static const char *UPLOAD_PRESET =
    "smart_glasses";

String emergencyPhotoURL = "";

#define RX_PIN 47

volatile float global_g_force = 1.0f;
volatile float global_temperature = 25.0f;
volatile float global_humidity = 50.0f;
volatile float global_pressure = 1013.25f;
volatile int global_fall_status = 0;
volatile unsigned long global_steps = 0;
volatile int global_gps_fixed = 0;

bool system_emergency_active = false;

bool emergencyUrlPending = false;

String emergencyMapsURL = "";       // Position latched for the current accident event
String lastValidGpsMapsURL = "";     // Most recent valid GPS position, retained during GPS loss
String lastGpsV8Payload = "";        // Avoid sending identical V8 values repeatedly
bool emergencyMapPending = false;
bool emergencyEventPending = false;
bool emergencyEventSent = false;
// Coordinates and GPS fix status are supplied by STM32 over UART.

bool camera_initialized = false;
unsigned long lastWifiReconnect = 0;
// Convert coordinates appended by STM32: ,LAT:21.028511,LON:105.804817
// Missing/invalid fields must never create a 0,0 Google Maps link.
static bool parseAccidentCoordinates(const String &line, double &lat, double &lon)
{
    int latPos = line.indexOf(",LAT:");
    int lonPos = line.indexOf(",LON:");
    if (latPos < 0 || lonPos < 0 || lonPos <= latPos) return false;
    String latText = line.substring(latPos + 5, lonPos);
    String lonText = line.substring(lonPos + 5);
    latText.trim();
    lonText.trim();
    if (latText.isEmpty() || lonText.isEmpty()) return false;
    char *endLat = nullptr;
    char *endLon = nullptr;
    lat = strtod(latText.c_str(), &endLat);
    lon = strtod(lonText.c_str(), &endLon);
    if (endLat == latText.c_str() || endLon == lonText.c_str() ||
        *endLat != '\0' || *endLon != '\0' ||
        !isfinite(lat) || !isfinite(lon) ||
        lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0 ||
        (lat == 0.0 && lon == 0.0)) return false;
    return true;
}

// V8 always reports GPS state. When GPS is lost, keep the last known
// coordinates visible and explicitly mark the fix as interrupted.
static void publishGpsStatusToV8()
{
    if (!Blynk.connected()) return;

    String payload;
    if (global_gps_fixed == 1 && lastValidGpsMapsURL.length() > 0)
    {
        payload = "GPS OK | " + lastValidGpsMapsURL;
    }
    else if (lastValidGpsMapsURL.length() > 0)
    {
        payload = "Vị trí: " + lastValidGpsMapsURL;
    }
    else
    {
        payload = "GPS GIÁN ĐOẠN | Chưa nhận được tọa độ hợp lệ";
    }

    if (payload != lastGpsV8Payload)
    {
        Blynk.virtualWrite(V8, payload);
        lastGpsV8Payload = payload;
        Serial.println("[BLYNK] V8 GPS: " + payload);
    }
}

BLYNK_CONNECTED()
{
    lastGpsV8Payload = "";
    Serial.println("[BLYNK] Reconnected - V8 GPS status will be synchronized");
}

static void flushPendingEmergencyMapAndEvent()
{
    if (!Blynk.connected()) return;
    if (emergencyMapPending && emergencyMapsURL.length() > 0)
    {
        Blynk.virtualWrite(V8, emergencyMapsURL);
        emergencyMapPending = false;
        Serial.println("[BLYNK] Sent accident Google Maps link to V8");
    }
    if (emergencyEventPending && !emergencyEventSent)
    {
        String msg = "Phat hien tai nan!";
        if (emergencyMapsURL.length() > 0)
            msg += " Vi tri: " + emergencyMapsURL;
        else
            msg += " GPS khong co toa do hop le.";
        Blynk.logEvent("fall_detected", msg);
        emergencyEventSent = true;
        emergencyEventPending = false;
        Serial.println("[BLYNK] Sent fall_detected event");
    }
}

BlynkTimer timer;

static constexpr gpio_num_t PIN_Y2 =
    GPIO_NUM_11;
static constexpr gpio_num_t PIN_Y3 =
    GPIO_NUM_9;
static constexpr gpio_num_t PIN_Y4 =
    GPIO_NUM_8;
static constexpr gpio_num_t PIN_Y5 =
    GPIO_NUM_10;
static constexpr gpio_num_t PIN_Y6 =
    GPIO_NUM_12;
static constexpr gpio_num_t PIN_Y7 =
    GPIO_NUM_18;
static constexpr gpio_num_t PIN_Y8 =
    GPIO_NUM_17;
static constexpr gpio_num_t PIN_Y9 =
    GPIO_NUM_16;
static constexpr gpio_num_t PIN_VSYNC =
    GPIO_NUM_6;
static constexpr gpio_num_t PIN_HREF =
    GPIO_NUM_7;
static constexpr gpio_num_t PIN_PCLK =
    GPIO_NUM_13;
static constexpr gpio_num_t PIN_XCLK =
    GPIO_NUM_15;
static constexpr gpio_num_t PIN_SIOD =
    GPIO_NUM_4;
static constexpr gpio_num_t PIN_SIOC =
    GPIO_NUM_5;

WebServer server(80);

void sendSensorDataToBlynk()
{
    if (!Blynk.connected())
    {
        return;
    }
    Blynk.virtualWrite(
        V0,
        global_g_force
    );
    Blynk.virtualWrite(
        V1,
        global_temperature
    );
    Blynk.virtualWrite(
        V2,
        global_humidity
    );
    Blynk.virtualWrite(
        V3,
        global_pressure
    );
    Blynk.virtualWrite(
        V4,
        global_steps
    );
    Blynk.virtualWrite(
        V5,
        global_gps_fixed
    );
    Blynk.virtualWrite(
        V6,
        global_fall_status
    );
    publishGpsStatusToV8();
}
static bool initCameraOnEmergency()
{
    camera_config_t cfg = {};
    cfg.ledc_channel =
        LEDC_CHANNEL_0;
    cfg.ledc_timer =
        LEDC_TIMER_0;
    cfg.pin_d0 = PIN_Y2;
    cfg.pin_d1 = PIN_Y3;
    cfg.pin_d2 = PIN_Y4;
    cfg.pin_d3 = PIN_Y5;
    cfg.pin_d4 = PIN_Y6;
    cfg.pin_d5 = PIN_Y7;
    cfg.pin_d6 = PIN_Y8;
    cfg.pin_d7 = PIN_Y9;
    cfg.pin_vsync =
        PIN_VSYNC;
    cfg.pin_href =
        PIN_HREF;
    cfg.pin_pclk =
        PIN_PCLK;
    cfg.pin_xclk =
        PIN_XCLK;
    cfg.pin_sccb_sda =
        PIN_SIOD;
    cfg.pin_sccb_scl =
        PIN_SIOC;
    cfg.pin_pwdn = -1;
    cfg.pin_reset = -1;
    cfg.xclk_freq_hz =
        20000000;
    cfg.pixel_format =
        PIXFORMAT_JPEG;
    // 640 x 480
    cfg.frame_size =
        FRAMESIZE_VGA;
    cfg.jpeg_quality = 12;
    cfg.fb_count = 1;
    cfg.fb_location =
        CAMERA_FB_IN_PSRAM;
    cfg.grab_mode =
        CAMERA_GRAB_LATEST;
    Serial.println();
    Serial.println(
        "[CAM] Dang khoi dong Camera..."
    );
    esp_err_t err =
        esp_camera_init(&cfg);
    if (err != ESP_OK)
    {
        Serial.printf(
            "[CAM] Khoi dong that bai: 0x%x\n",
            err
        );
        return false;
    }
    Serial.println(
        "[CAM] Camera khoi dong thanh cong!"
    );
    camera_initialized = true;
    return true;
}

static String getJsonStringValue(
    const String &json,
    const String &key
)
{
    String searchKey =
        "\"" + key + "\":\"";
    int start =
        json.indexOf(searchKey);
    if (start < 0)
    {
        return "";
    }
    start +=
        searchKey.length();
    int end =
        json.indexOf(
            "\"",
            start
        );
    if (end < 0)
    {
        return "";
    }
    return json.substring(
        start,
        end
    );
}

static String uploadPhotoToCloudinary(
    uint8_t *imageData,
    size_t imageLength
)
{
    Serial.println();
    Serial.println(
        "=============================================="
    );
    Serial.println(
        "[CLOUDINARY] Bat dau upload..."
    );
    Serial.printf(
        "[CLOUDINARY] JPEG size: %u bytes\n",
        (unsigned int)imageLength
    );

    if (WiFi.status() != WL_CONNECTED)
    {
        Serial.println(
            "[CLOUDINARY] LOI: WiFi mat ket noi!"
        );
        return "";
    }

    WiFiClientSecure client;
    client.setInsecure();
    client.setTimeout(20000);
    Serial.println(
        "[CLOUDINARY] Dang ket noi server..."
    );
    if (
        !client.connect(
            CLOUDINARY_HOST,
            443
        )
    )
    {
        Serial.println(
            "[CLOUDINARY] LOI: Khong ket noi duoc!"
        );
        return "";
    }
    Serial.println(
        "[CLOUDINARY] HTTPS connected."
    );

    String boundary =
        "----ESP32SmartGlassesBoundary";

    String bodyStart;
    bodyStart += "--";
    bodyStart += boundary;
    bodyStart += "\r\n";
    bodyStart +=
        "Content-Disposition: form-data; "
        "name=\"upload_preset\"\r\n\r\n";
    bodyStart +=
        UPLOAD_PRESET;
    bodyStart +=
        "\r\n";

    bodyStart += "--";
    bodyStart += boundary;
    bodyStart += "\r\n";
    bodyStart +=
        "Content-Disposition: form-data; "
        "name=\"file\"; "
        "filename=\"accident.jpg\"\r\n";
    bodyStart +=
        "Content-Type: image/jpeg\r\n\r\n";

    String bodyEnd;
    bodyEnd +=
        "\r\n--";
    bodyEnd +=
        boundary;
    bodyEnd +=
        "--\r\n";

    size_t contentLength =
        bodyStart.length()
        +
        imageLength
        +
        bodyEnd.length();

    String apiPath =
        "/v1_1/";
    apiPath +=
        CLOUD_NAME;
    apiPath +=
        "/image/upload";

    client.print(
        "POST " +
        apiPath +
        " HTTP/1.1\r\n"
    );
    client.print(
        "Host: " +
        String(CLOUDINARY_HOST) +
        "\r\n"
    );
    client.print(
        "User-Agent: ESP32-S3-SmartGlasses\r\n"
    );
    client.print(
        "Content-Type: multipart/form-data; boundary=" +
        boundary +
        "\r\n"
    );
    client.print(
        "Content-Length: " +
        String(contentLength) +
        "\r\n"
    );
    client.print(
        "Connection: close\r\n\r\n"
    );
    client.print(
        bodyStart
    );

    Serial.println(
        "[CLOUDINARY] Dang gui JPEG..."
    );
    size_t sent = 0;
    const size_t CHUNK_SIZE =
        4096;
    while (sent < imageLength)
    {
        size_t remaining =
            imageLength - sent;
        size_t chunk =
            remaining > CHUNK_SIZE
            ?
            CHUNK_SIZE
            :
            remaining;
        size_t written =
            client.write(
                imageData + sent,
                chunk
            );
        if (written == 0)
        {
            Serial.println(
                "[CLOUDINARY] LOI khi gui JPEG!"
            );
            client.stop();
            return "";
        }
        sent +=
            written;
        delay(1);
    }

    client.print(
        bodyEnd
    );
    Serial.printf(
        "[CLOUDINARY] Da gui %u/%u bytes JPEG\n",
        (unsigned int)sent,
        (unsigned int)imageLength
    );
    Serial.println(
        "[CLOUDINARY] Dang cho phan hoi..."
    );

    unsigned long timeout =
        millis();
    while (
        client.connected()
        &&
        !client.available()
    )
    {
        if (
            millis() - timeout
            >
            20000
        )
        {
            Serial.println(
                "[CLOUDINARY] LOI: Response timeout!"
            );
            client.stop();
            return "";
        }
        delay(10);
    }

    String statusLine =
        client.readStringUntil('\n');
    statusLine.trim();
    Serial.print(
        "[CLOUDINARY] HTTP: "
    );
    Serial.println(
        statusLine
    );

    while (client.connected())
    {
        String line =
            client.readStringUntil('\n');
        if (
            line == "\r"
            ||
            line.length() == 0
        )
        {
            break;
        }
    }

    String response = "";
    unsigned long responseStart = millis();

    while ((client.connected() || client.available()) && millis() - responseStart < 20000UL)
    {
        while (
            client.available()
        )
        {
            response +=
                (char)client.read();
        }
        delay(1);
    }
    client.stop();

    if (
        statusLine.indexOf("200")
        <
        0
    )
    {
        Serial.println(
            "[CLOUDINARY] UPLOAD THAT BAI!"
        );
        Serial.println(
            response
        );
        return "";
    }

    String secureURL =
        getJsonStringValue(
            response,
            "secure_url"
        );
    if (
        secureURL.length() == 0
    )
    {
        Serial.println(
            "[CLOUDINARY] Khong tim thay secure_url!"
        );
        Serial.println(
            response
        );
        return "";
    }
    Serial.println();
    Serial.println(
        "=============================================="
    );
    Serial.println(
        "[CLOUDINARY] UPLOAD THANH CONG!"
    );
    Serial.println(
        "[CLOUDINARY] LINK ANH:"
    );
    Serial.println(
        secureURL
    );
    Serial.println(
        "=============================================="
    );
    return secureURL;
}
// ============================================================
// CHUP + UPLOAD ANH
// ============================================================
static bool captureAndUploadEmergencyPhoto()
{
    Serial.println();
    Serial.println(
        "[PHOTO] Dang chup anh tai nan..."
    );
    delay(500);
    // ========================================================
    // BO FRAME DAU
    // ========================================================
    camera_fb_t *fb =
        esp_camera_fb_get();
    if (fb != nullptr)
    {
        esp_camera_fb_return(
            fb
        );
        fb = nullptr;
    }
    delay(100);
    // ========================================================
    // FRAME CHINH
    // ========================================================
    fb =
        esp_camera_fb_get();
    if (fb == nullptr)
    {
        Serial.println(
            "[PHOTO] LOI: Khong chup duoc anh!"
        );
        return false;
    }
    Serial.println(
        "=============================================="
    );
    Serial.println(
        "[PHOTO] CHUP ANH THANH CONG!"
    );
    Serial.printf(
        "[PHOTO] Kich thuoc: %u bytes\n",
        (unsigned int)fb->len
    );
    Serial.printf(
        "[PHOTO] Do phan giai: %u x %u\n",
        (unsigned int)fb->width,
        (unsigned int)fb->height
    );
    Serial.println(
        "=============================================="
    );
    // ========================================================
    // CLOUDINARY
    // ========================================================
    String url =
        uploadPhotoToCloudinary(
            fb->buf,
            fb->len
        );
    // ========================================================
    // CHI RETURN SAU KHI UPLOAD
    // ========================================================
    esp_camera_fb_return(
        fb
    );
    fb = nullptr;
    if (
        url.length() == 0
    )
    {
        Serial.println(
            "[PHOTO] Upload Cloudinary that bai!"
        );
        return false;
    }
    // ========================================================
    // LUU URL
    // ========================================================
    emergencyPhotoURL =
        url;
    emergencyUrlPending = true;
    Serial.println();
    Serial.println(
        "[EMERGENCY] ANH DA DUOC LUU ONLINE"
    );
    Serial.print(
        "[EMERGENCY] URL: "
    );
    Serial.println(
        emergencyPhotoURL
    );
    return true;
}

static void flushPendingEmergencyURL()
{
    if (!emergencyUrlPending || emergencyPhotoURL.length() == 0 || !Blynk.connected()) return;
    Blynk.virtualWrite(V7, emergencyPhotoURL);
    Blynk.run();
    emergencyUrlPending = false;
    Serial.println("[BLYNK] Da gui link anh dang cho len V7");
}

static void sendEmergencyToBlynk()
{
    Serial.println();
    Serial.println(
        "[BLYNK] Dang gui canh bao tai nan..."
    );
    // ========================================================
    // KIEM TRA BLYNK
    // ========================================================
    if (!Blynk.connected())
    {
        Serial.println(
            "[BLYNK] Chua ket noi. Dang thu ket noi..."
        );
        Blynk.connect(5000);
    }
    if (!Blynk.connected())
    {
        Serial.println(
            "[BLYNK] LOI: Khong ket noi duoc Blynk!"
        );
        return;
    }
    // ========================================================
    // GUI DU LIEU TAI THOI DIEM TAI NAN
    // ========================================================
    Blynk.virtualWrite(
        V0,
        global_g_force
    );
    Blynk.virtualWrite(
        V1,
        global_temperature
    );
    Blynk.virtualWrite(
        V2,
        global_humidity
    );
    Blynk.virtualWrite(
        V3,
        global_pressure
    );
    Blynk.virtualWrite(
        V4,
        global_steps
    );
    Blynk.virtualWrite(
        V5,
        global_gps_fixed
    );
    // FALL = 1
    Blynk.virtualWrite(
        V6,
        1
    );
    // ========================================================
    // QUAN TRONG:
    // CHI TAI NAN MOI GUI V7
    // ========================================================
    Blynk.virtualWrite(
        V7,
        emergencyPhotoURL
    );
    emergencyUrlPending = false;
    // Cho Blynk xu ly packet
    Blynk.run();
    delay(100);
    // Event is handled once per fall independently of Cloudinary result.
    flushPendingEmergencyMapAndEvent();
    Serial.println(
        "[BLYNK] Da gui V7 = Photo URL"
    );
    Serial.println(
        "[BLYNK] Da gui event: fall_detected"
    );
    Serial.println(
        "[BLYNK] CANH BAO HOAN TAT!"
    );
}
// ============================================================
// WEB LOCAL
// ============================================================
static void handleRoot()
{
    String html;
    html =
        "<!doctype html>"
        "<html>"
        "<head>"
        "<meta charset='utf-8'>"
        "<meta name='viewport' "
        "content='width=device-width,initial-scale=1'>"
        "<title>Smart Glasses Emergency</title>"
        "</head>";
    html +=
        "<body style='"
        "font-family:sans-serif;"
        "margin:16px;"
        "background:#ffe6e6;'>";
    html +=
        "<h2 style='color:red;'>"
        "CANH BAO KHAN CAP: PHAT HIEN TE NGA!"
        "</h2>";
    html +=
        "<div style='background:white;"
        "padding:16px;"
        "border-radius:8px;"
        "border:2px solid red;'>";
    html +=
        "<p><b>G-Force:</b> "
        +
        String(
            global_g_force,
            2
        )
        +
        " g</p>";
    html +=
        "<p><b>Nhiet do:</b> "
        +
        String(
            global_temperature,
            1
        )
        +
        " C</p>";
    html +=
        "<p><b>Do am:</b> "
        +
        String(
            global_humidity,
            1
        )
        +
        " %</p>";
    html +=
        "<p><b>Ap suat:</b> "
        +
        String(
            global_pressure,
            1
        )
        +
        " hPa</p>";
    html +=
        "<p><b>So buoc:</b> "
        +
        String(
            global_steps
        )
        +
        "</p>";
    html +=
        "<p><b>GPS:</b> "
        +
        String(
            global_gps_fixed
            ?
            "Fixed"
            :
            "No Fix"
        )
        +
        "</p>";
    if (
        emergencyPhotoURL.length()
        >
        0
    )
    {
        html +=
            "<p><a href='"
            +
            emergencyPhotoURL
            +
            "' target='_blank'>"
            "XEM ANH TAI NAN"
            "</a></p>";
    }
    if (emergencyMapsURL.length() > 0)
    {
        html += "<p><a href='" + emergencyMapsURL +
                "' target='_blank'>XEM VI TRI TAI NAN TREN GOOGLE MAPS</a></p>";
    }
    html +=
        "</div>"
        "</body>"
        "</html>";
    server.send(
        200,
        "text/html",
        html
    );
}
// ============================================================
// SETUP
// ============================================================
void setup()
{
    Serial.begin(
        115200
    );
    delay(1000);
    Serial.println();
    Serial.println(
        "=============================================="
    );
    Serial.println(
        "SMART GLASSES - ESP32-S3"
    );
    Serial.println(
        "STM32 + CAMERA + CLOUDINARY + BLYNK"
    );
    Serial.println(
        "=============================================="
    );
    // ========================================================
    // UART STM32
    // ========================================================
    Serial1.setRxBufferSize(4096);
    Serial1.begin(
        115200,
        SERIAL_8N1,
        RX_PIN,
        -1
    );
    Serial.println(
        "[UART] RX GPIO47 ready."
    );
    // ========================================================
    // PSRAM
    // ========================================================
    if (psramFound())
    {
        Serial.printf(
            "[PSRAM] Found: %u bytes free\n",
            (unsigned int)ESP.getFreePsram()
        );
    }
    else
    {
        Serial.println(
            "[PSRAM] WARNING: Khong tim thay PSRAM!"
        );
    }
    // ========================================================
    // WIFI
    // ========================================================
    WiFi.mode(
        WIFI_STA
    );
    WiFi.setSleep(
        false
    );
    WiFi.begin(
        WIFI_SSID,
        WIFI_PASSWORD
    );
    Serial.print(
        "[WIFI] Dang ket noi"
    );
    unsigned long wifiStart = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 15000UL)
    {
        delay(400);
        Serial.print(".");
    }

    Serial.println();
    Serial.print(
        "[WIFI] Connected. IP: "
    );
    Serial.println(
        WiFi.localIP()
    );
    // ========================================================
    // BLYNK
    //
    // WiFi da ket noi san nen dung Blynk.config()
    // ========================================================
    Serial.println(
        "[BLYNK] Dang cau hinh..."
    );
    Blynk.config(
        BLYNK_AUTH_TOKEN
    );
    Serial.println(
        "[BLYNK] Dang ket noi Cloud..."
    );
    if (
        Blynk.connect(10000)
    )
    {
        Serial.println(
            "[BLYNK] CONNECTED!"
        );
    }
    else
    {
        Serial.println(
            "[BLYNK] Chua ket noi duoc."
        );
        Serial.println(
            "[BLYNK] He thong van tiep tuc chay."
        );
    }
    // ========================================================
    // CAP NHAT SENSOR MOI 2 GIAY
    // ========================================================
    timer.setInterval(
        2000L,
        sendSensorDataToBlynk
    );

    server.on("/", HTTP_GET, handleRoot);
    server.begin();
    WiFi.setAutoReconnect(true);
    Serial.println();
    Serial.println(
        "[SYSTEM] Camera OFF"
    );
    Serial.println(
        "[SYSTEM] Cloudinary: KHONG UPLOAD"
    );
    Serial.println(
        "[SYSTEM] V7: KHONG GUI"
    );
    Serial.println(
        "[SYSTEM] Dang cho FALL:1..."
    );
}
// ============================================================
// LOOP
// ============================================================
void loop()
{
    if (WiFi.status() != WL_CONNECTED && millis() - lastWifiReconnect >= 10000UL)
    {
        lastWifiReconnect = millis();
        Serial.println("[WIFI] Mat ket noi, dang thu ket noi lai...");
        WiFi.reconnect();
    }

    // ========================================================
    // BLYNK
    // ========================================================
    if (WiFi.status() == WL_CONNECTED)
    {
        if (!Blynk.connected())
        {
            static unsigned long lastReconnect =
                0;
            if (
                millis() - lastReconnect
                >
                10000
            )
            {
                lastReconnect =
                    millis();
                Serial.println(
                    "[BLYNK] Reconnecting..."
                );
                Blynk.connect(
                    3000
                );
            }
        }
        if (Blynk.connected())
        {
            Blynk.run();
            flushPendingEmergencyURL();
            flushPendingEmergencyMapAndEvent();
        }
    }
    timer.run();
    // ========================================================
    // UART BUFFER
    // ========================================================
    static String uartBuffer = "";
    // ========================================================
    // NHAN UART STM32
    // ========================================================
    while (
        Serial1.available()
    )
    {
        char c =
            (char)Serial1.read();
        // ====================================================
        // HET MOT GOI
        // ====================================================
        if (c == '\n')
        {
            uartBuffer.trim();
            if (
                uartBuffer.startsWith(
                    "G:"
                )
            )
            {
                int g_raw = 0;
                int t_raw = 0;
                int h_raw = 0;
                int p_raw = 0;
                int fall_status = 0;
                int gps_status = 0;
                unsigned long steps_val =
                    0;
                // ============================================
                // PARSE STM32
                // ============================================
                int matched =
                    sscanf(
                        uartBuffer.c_str(),
                        "G:%d,T:%d,H:%d,P:%d,"
                        "FALL:%d,STEP:%lu,GPS:%d",
                        &g_raw,
                        &t_raw,
                        &h_raw,
                        &p_raw,
                        &fall_status,
                        &steps_val,
                        &gps_status
                    );
                if (matched >= 5)
                {
                    global_g_force =
                        (float)g_raw
                        /
                        100.0f;
                    global_temperature =
                        (float)t_raw
                        /
                        10.0f;
                    global_humidity =
                        (float)h_raw
                        /
                        10.0f;
                    global_pressure =
                        (float)p_raw
                        /
                        10.0f;
                    if (matched >= 6)
                    {
                        global_steps =
                            steps_val;
                    }
                    if (matched >= 7)
                    {
                        global_gps_fixed =
                            gps_status;
                    }

                    // Cap nhat vi tri GPS moi nhat tren moi ban tin UART.
                    // Khi mat GPS, khong xoa vi tri cu; V8 se hien thi trang thai gian doan.
                    double liveLat = 0.0;
                    double liveLon = 0.0;
                    if (global_gps_fixed == 1 &&
                        parseAccidentCoordinates(uartBuffer, liveLat, liveLon))
                    {
                        lastValidGpsMapsURL = "https://www.google.com/maps?q=" +
                            String(liveLat, 6) + "," + String(liveLon, 6);
                    }

                    // ========================================
                    // FALL STATUS
                    // ========================================
                    if (fall_status == 0)
                    {
                        global_fall_status = 0;
                        if (system_emergency_active)
                        {
                            system_emergency_active = false;
                            Serial.println("[EMERGENCY] FALL:0 - Da san sang cho tai nan moi");
                        }
                    }

                    // ========================================
                    // TAI NAN
                    // ========================================
                    if (fall_status == 1)
                    {
                        global_fall_status =
                            1;
                        /*
                         * Chi FALL:1 dau tien moi vao.
                         *
                         * Sau dong:
                         *
                         * system_emergency_active = true
                         *
                         * FALL:1 tiep theo se KHONG:
                         *
                         * - chup lai
                         * - upload lai
                         * - gui V7 lai
                         * - logEvent lai
                         */
                        if (
                            !system_emergency_active
                        )
                        {
                            // =================================
                            // CHOT SU CO
                            // =================================
                            system_emergency_active =
                                true;
                            Serial.println();
                            Serial.println(
                                "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!"
                            );
                            Serial.println(
                                "[EMERGENCY] PHAT HIEN TAI NAN!"
                            );
                            Serial.println(
                                "[EMERGENCY] FALL:1"
                            );
                            Serial.println(
                                "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!"
                            );
                            // =================================
                            // BLYNK BAO FALL = 1
                            // =================================
                            if (
                                Blynk.connected()
                            )
                            {
                                Blynk.virtualWrite(
                                    V6,
                                    1
                                );
                                Blynk.run();
                            }
                            // Latch Google Maps location on FIRST FALL:1.
                            // STM32 appends LAT/LON only when its accident fix is valid.
                            emergencyMapsURL = "";
                            emergencyMapPending = false;
                            emergencyEventPending = true;
                            emergencyEventSent = false;
                            double accidentLat = 0.0;
                            double accidentLon = 0.0;
                            if (parseAccidentCoordinates(uartBuffer, accidentLat, accidentLon))
                            {
                                emergencyMapsURL = "https://www.google.com/maps?q=" +
                                    String(accidentLat, 6) + "," + String(accidentLon, 6);
                            }
                            else if (lastValidGpsMapsURL.length() > 0)
                            {
                                // GPS vua mat: dung toa do hop le gan nhat de gui canh bao.
                                emergencyMapsURL = lastValidGpsMapsURL;
                            }

                            if (emergencyMapsURL.length() > 0)
                            {
                                emergencyMapPending = true;
                                Serial.println("[GPS] Accident location: " + emergencyMapsURL);
                            }
                            else
                            {
                                Serial.println("[GPS] FALL:1 - chua co toa do GPS hop le");
                            }
                            // Send event/map BEFORE blocking Cloudinary upload.
                            flushPendingEmergencyMapAndEvent();

                            // =================================
                            // CAMERA ON
                            // =================================
                            if (
                                initCameraOnEmergency()
                            )
                            {
                                // =============================
                                // CHUP + CLOUDINARY
                                // =============================
                                if (
                                    captureAndUploadEmergencyPhoto()
                                )
                                {
                                    Serial.println();
                                    Serial.println(
                                        "**************************************"
                                    );
                                    Serial.println(
                                        "TAI NAN -> UPLOAD ANH THANH CONG"
                                    );
                                    Serial.println(
                                        "LINK CLOUDINARY:"
                                    );
                                    Serial.println(
                                        emergencyPhotoURL
                                    );
                                    Serial.println(
                                        "**************************************"
                                    );
                                    // =========================
                                    // BLYNK
                                    //
                                    // CHI DEN DAY MOI GUI:
                                    // V7 + EVENT
                                    // =========================
                                    sendEmergencyToBlynk();
                                }
                                else
                                {
                                    Serial.println(
                                        "[EMERGENCY] Upload anh THAT BAI!"
                                    );
                                    /*
                                     * Khong co URL
                                     * -> KHONG gui V7
                                     *
                                     * Theo yeu cau hien tai,
                                     * event cung chi gui sau khi
                                     * co anh Cloudinary thanh cong.
                                     */
                                }
                                // Giai phong camera de tai nan sau co the khoi tao lai
                                esp_camera_deinit();
                                camera_initialized = false;

                                // =============================
                                // LOCAL WEB
                                // =============================
                                // Web server da duoc khoi dong trong setup().

                                Serial.println();
                                Serial.print(
                                    "[LAN] http\://"
                                );
                                Serial.print(
                                    WiFi.localIP()
                                );
                                Serial.println("/");
                            }
                            else
                            {
                                Serial.println(
                                    "[EMERGENCY] Camera loi!"
                                );
                            }
                        }
                    }
                    // ========================================
                    // DEBUG UART
                    // ========================================
                    Serial.printf(
                        "[UART] "
                        "G:%.2f | "
                        "T:%.1fC | "
                        "H:%.1f%% | "
                        "P:%.1fhPa | "
                        "Steps:%lu | "
                        "GPS:%d | "
                        "Fall:%d\n",
                        global_g_force,
                        global_temperature,
                        global_humidity,
                        global_pressure,
                        global_steps,
                        global_gps_fixed,
                        fall_status
                    );
                    if (fall_status == 1 && emergencyMapsURL.length() > 0)
                        Serial.println("[GPS] " + emergencyMapsURL);
                }
            }
            uartBuffer = "";
        }
        // ====================================================
        // NHAN KY TU
        // ====================================================
        else if (
            c != '\r'
        )
        {
            if (
                uartBuffer.length()
                <
                240
            )
            {
                uartBuffer +=
                    c;
            }
            else
            {
                uartBuffer =+
                    "";
            }
        }
    }
    // ========================================================
    // LOCAL WEB
    // ========================================================
    server.handleClient();
}