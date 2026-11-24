#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266HTTPClient.h>
#include <ESP8266WebServer.h>
#include <WiFiClient.h>
#include <LittleFS.h>

// ================== CẤU HÌNH MẠNG & SERVER MẶC ĐỊNH ==================
const char* WIFI_SSID       = "BKCON";
const char* WIFI_PASS       = "1211@1311";
const char* DEFAULT_FW_URL  = "http://192.168.1.147:8000/app_v2.bin";
// =====================================================================

// Serial sau swap(): D8 (GPIO15 - TX) -> PA12 STM32 | D7 (GPIO13 - RX) -> PA11 STM32
// Serial1         : D4 (GPIO2  - TX) -> RX USB-TTL (115200 bps)
#define LOG(...)          Serial1.printf(__VA_ARGS__)

#define CMD_REQUEST_OTA   0xA0
#define CMD_DATA_PACKET   0x01
#define CMD_END_PACKET    0x02
#define RESP_ACK          0x06

ESP8266WebServer server(80);

// Trạng thái khóa Flash Mode & tiến độ
bool isFlashingLocked = false;
int flashProgress = 0;
String otaState = "IDLE"; // IDLE, DOWNLOADING, HANDSHAKE, FLASHING, DONE, ERROR

bool manualDownloadRequested = false;
String targetDownloadUrl = "";

// Dữ liệu đo từ STM32 (chỉ hỏi khi PC yêu cầu /api/status)
String uartLineBuf = "";
String valV = "--.-";
String valI = "-.---";
String valP = "--.-";
String valPF = "-.--";
String relayState = "OFF";
bool stmOnline = false;
unsigned long lastTelemetryRxMs = 0;

uint16_t calcCRC16(const uint8_t *data, uint16_t len) {
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t j = 0; j < 8; j++) {
      crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
    }
  }
  return crc;
}

bool sendPacket(uint8_t cmd, const uint8_t *data, uint16_t len) {
  uint8_t frame[520];
  frame[0] = 0xAA;
  frame[1] = 0x55;
  frame[2] = cmd;
  frame[3] = len & 0xFF;
  frame[4] = (len >> 8) & 0xFF;

  if (len > 0 && data != nullptr) {
    memcpy(&frame[5], data, len);
  }

  uint16_t crc = calcCRC16(&frame[2], len + 3);
  frame[5 + len] = crc & 0xFF;
  frame[6 + len] = (crc >> 8) & 0xFF;

  for (int retry = 1; retry <= 3; retry++) {
    while (Serial.available()) Serial.read();
    Serial.write(frame, len + 7);
    Serial.flush();

    unsigned long start = millis();
    while (millis() - start < 2500) {
      if (Serial.available()) {
        uint8_t resp = Serial.read();
        if (resp == RESP_ACK) return true;
        LOG("\r\n[WARN] Phan hoi sai: 0x%02X (thu lai %d/3)\r\n", resp, retry);
        break;
      }
      yield();
    }
  }
  return false;
}

bool downloadFirmwareFromUrl(const String &url) {
  otaState = "DOWNLOADING";
  flashProgress = 0;
  LOG("[HTTP] Bat dau tai firmware theo lenh PC: %s\r\n", url.c_str());

  WiFiClient client;
  HTTPClient http;
  if (!http.begin(client, url)) {
    LOG("[ERR] URL khong hop le!\r\n");
    return false;
  }

  int httpCode = http.GET();
  if (httpCode != HTTP_CODE_OK) {
    LOG("[ERR] Loi HTTP GET code: %d\r\n", httpCode);
    http.end();
    return false;
  }

  int contentLen = http.getSize();
  if (contentLen <= 0) {
    LOG("[ERR] File rong hoac khong xac dinh kich thuoc!\r\n");
    http.end();
    return false;
  }

  File fw = LittleFS.open("/firmware.bin", "w");
  if (!fw) {
    LOG("[ERR] Khong mo duoc /firmware.bin trong LittleFS!\r\n");
    http.end();
    return false;
  }

  int written = http.writeToStream(&fw);
  fw.close();
  http.end();

  if (written != contentLen) {
    LOG("[ERR] Tai thieu du lieu (%d / %d bytes)!\r\n", written, contentLen);
    return false;
  }

  LOG("[HTTP] Tai xong %d bytes vao LittleFS!\r\n", written);
  return true;
}

bool pushFirmwareToSTM32(const char *path, bool alreadyGotRequest) {
  File fw = LittleFS.open(path, "r");
  if (!fw) {
    LOG("[ERR] Khong co file /firmware.bin trong LittleFS!\r\n");
    otaState = "ERROR";
    return false;
  }
  size_t totalSize = fw.size();

  if (!alreadyGotRequest) {
    otaState = "HANDSHAKE";
    LOG("[FOTA] Gui OTA_READY va khoa cho STM32 phan hoi 0xA0...\r\n");
    unsigned long waitStart = millis();
    unsigned long lastPing = 0;
    bool stmReady = false;

    while (millis() - waitStart < 10000) {
      server.handleClient(); // Cập nhật tiến độ cho PC GUI
      if (millis() - lastPing >= 500) {
        lastPing = millis();
        Serial.print("\r\nOTA_READY\n");
        Serial.flush();
      }
      if (Serial.available()) {
        uint8_t b = Serial.read();
        if (b == CMD_REQUEST_OTA) {
          LOG("\r\n[FOTA] Da nhan 0xA0 tu STM32!\r\n");
          stmReady = true;
          break;
        }
      }
      yield();
    }
    if (!stmReady) {
      LOG("\r\n[ERR] Timeout! Khong thay STM32 gui 0xA0.\r\n");
      fw.close();
      otaState = "ERROR";
      return false;
    }
  }

  otaState = "FLASHING";
  LOG("[FOTA] Bat dau day %u bytes xuong STM32...\r\n", (unsigned int)totalSize);
  uint8_t buf[512];
  size_t sentBytes = 0;

  while (fw.available()) {
    server.handleClient(); // Cho phép PC đọc % tiến độ nhưng khóa mọi lệnh khác
    size_t bytesRead = fw.read(buf, sizeof(buf));
    if (!sendPacket(CMD_DATA_PACKET, buf, bytesRead)) {
      LOG("\r\n[ERR] That bai tai offset %u / %u bytes!\r\n", (unsigned int)sentBytes, (unsigned int)totalSize);
      fw.close();
      otaState = "ERROR";
      return false;
    }
    sentBytes += bytesRead;
    flashProgress = (int)((sentBytes * 100) / totalSize);
    LOG("\r[FOTA] Tien do: %u / %u bytes (%d%%)",
        (unsigned int)sentBytes, (unsigned int)totalSize, flashProgress);
  }
  fw.close();
  LOG("\r\n");

  if (sendPacket(CMD_END_PACKET, nullptr, 0)) {
    flashProgress = 100;
    otaState = "DONE";
    LOG("[FOTA] HOAN TAT! STM32 da khoi dong sang Firmware moi.\r\n");
    return true;
  }

  LOG("[ERR] Loi goi ket thuc CMD_END_PACKET!\r\n");
  otaState = "ERROR";
  return false;
}

void parseTelemetryLine(const String &line) {
  // Định dạng từ STM32: V=220.15V I=0.452A P=95.30W S=99.50VA PF=0.96 RELAY=OFF
  int idxV  = line.indexOf("V=");
  int idxI  = line.indexOf(" I=");
  int idxP  = line.indexOf(" P=");
  int idxS  = line.indexOf(" S=");
  int idxPF = line.indexOf(" PF=");
  int idxR  = line.indexOf(" RELAY=");

  if (idxV >= 0 && idxI > idxV && idxP > idxI && idxS > idxP && idxPF > idxS) {
    valV = line.substring(idxV + 2, idxI - 1);
    valI = line.substring(idxI + 3, idxP - 1);
    valP = line.substring(idxP + 3, idxS - 1);
    if (idxR > idxPF) {
      valPF = line.substring(idxPF + 4, idxR);
      String r = line.substring(idxR + 7);
      r.trim();
      if (r == "ON" || r == "OFF") relayState = r;
    } else {
      valPF = line.substring(idxPF + 4);
      valPF.trim();
    }
    stmOnline = true;
    lastTelemetryRxMs = millis();
  }
}

void pollSTM32SerialNormal() {
  while (Serial.available()) {
    uint8_t b = Serial.read();
    if (b == CMD_REQUEST_OTA) {
      // STM32 nhấn giữ PA0 thủ công -> Khóa ngay Flash Mode
      LOG("\r\n[FOTA] Nhan lenh nap thu cong 0xA0 tu STM32 -> KHOA FLASH MODE!\r\n");
      isFlashingLocked = true;
      flashProgress = 0;
      if (LittleFS.exists("/firmware.bin")) {
        pushFirmwareToSTM32("/firmware.bin", true);
      } else {
        LOG("[WARN] Chua co file /firmware.bin trong LittleFS!\r\n");
        otaState = "ERROR";
      }
      isFlashingLocked = false;
      return;
    } else if (b == '\n') {
      parseTelemetryLine(uartLineBuf);
      uartLineBuf = "";
    } else if (b >= 32 && b <= 126) {
      if (uartLineBuf.length() < 220) {
        uartLineBuf += (char)b;
      } else {
        uartLineBuf = "";
      }
    }
  }
}

void setupWebApi() {
  server.on("/api/status", HTTP_GET, []() {
    if (isFlashingLocked) {
      String json = "{\"flashing\":true,\"ota_state\":\"" + otaState +
                    "\",\"progress\":" + String(flashProgress) + "}";
      server.send(200, "application/json", json);
      return;
    }

    // Gửi yêu cầu GET_DATA xuống STM32 khi PC hỏi dữ liệu
    Serial.print("\r\nGET_DATA\n");
    Serial.flush();

    unsigned long waitStart = millis();
    while (millis() - waitStart < 100) {
      pollSTM32SerialNormal();
      if (isFlashingLocked) break;
      if (millis() - lastTelemetryRxMs < 110) break;
      delay(2);
    }

    bool online = (millis() - lastTelemetryRxMs < 3000) && stmOnline;
    String json = "{\"flashing\":false,\"ota_state\":\"" + otaState +
                  "\",\"progress\":" + String(flashProgress) +
                  ",\"stm_online\":" + String(online ? "true" : "false") +
                  ",\"v\":\"" + valV + "\",\"i\":\"" + valI +
                  "\",\"p\":\"" + valP + "\",\"pf\":\"" + valPF +
                  "\",\"relay\":\"" + relayState + "\"}";
    server.send(200, "application/json", json);
  });

  server.on("/api/relay", HTTP_GET, []() {
    if (isFlashingLocked) {
      server.send(409, "text/plain", "LOCKED: Flash mode in progress");
      return;
    }
    String cmd = server.arg("cmd");
    if (cmd == "on") {
      Serial.print("\r\nRELAY_ON\n");
      relayState = "ON";
    } else if (cmd == "off") {
      Serial.print("\r\nRELAY_OFF\n");
      relayState = "OFF";
    } else if (cmd == "toggle") {
      Serial.print("\r\nRELAY_TOGGLE\n");
      relayState = (relayState == "ON") ? "OFF" : "ON";
    } else {
      server.send(400, "text/plain", "Invalid cmd");
      return;
    }
    Serial.flush();
    LOG("[API] Dieu khien tai -> %s\r\n", relayState.c_str());
    server.send(200, "text/plain", "OK:" + relayState);
  });

  server.on("/api/ota", HTTP_GET, []() {
    if (isFlashingLocked) {
      server.send(409, "text/plain", "LOCKED: Flash mode in progress");
      return;
    }
    String url = server.arg("url");
    if (url.length() == 0) {
      url = DEFAULT_FW_URL;
    }
    targetDownloadUrl = url;
    manualDownloadRequested = true;
    isFlashingLocked = true;
    flashProgress = 0;
    otaState = "DOWNLOADING";
    LOG("[API] Nhan lenh Download & Flash thu cong tu PC!\r\n");
    server.send(200, "text/plain", "LOCKED_AND_STARTED");
  });

  server.begin();
  LOG("[HTTP] Web API san sang tai http://%s/\r\n", WiFi.localIP().toString().c_str());
}

void setup() {
  Serial.begin(115200);
  Serial.swap(); // TX = D8 (GPIO15), RX = D7 (GPIO13)
  Serial1.begin(115200);
  delay(200);

  LOG("\r\n=== ESP8266 MANUAL FOTA + ON-DEMAND TELEMETRY ===\r\n");
  if (!LittleFS.begin()) {
    LOG("[ERR] LittleFS.begin() that bai!\r\n");
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  LOG("[WIFI] Dang ket noi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    LOG(".");
  }
  LOG("\r\n[WIFI] Ket noi thanh cong! IP: %s\r\n", WiFi.localIP().toString().c_str());

  setupWebApi();
}

void loop() {
  server.handleClient();

  if (!isFlashingLocked) {
    pollSTM32SerialNormal();
  }

  // Chỉ download và nạp khi user bấm nút "Download & Nạp Firmware" trên Python GUI
  if (manualDownloadRequested) {
    manualDownloadRequested = false;
    isFlashingLocked = true;

    if (downloadFirmwareFromUrl(targetDownloadUrl)) {
      while (Serial.available()) Serial.read();
      pushFirmwareToSTM32("/firmware.bin", false);
    } else {
      otaState = "ERROR";
    }

    isFlashingLocked = false;
  }
}