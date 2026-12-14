#include <Arduino.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ArduinoJson.h>
#include <driver/i2s_std.h>
#include <TFT_eSPI.h>
#include <Audio.h>
#include "mbedtls/base64.h"
#include <vector>
#include <cstring>

static constexpr int PIN_BTN = 14;

static constexpr gpio_num_t I2S_MIC_WS  = GPIO_NUM_4;
static constexpr gpio_num_t I2S_MIC_SCK = GPIO_NUM_5;
static constexpr gpio_num_t I2S_MIC_SD  = GPIO_NUM_6;

static constexpr int I2S_SPK_DIN  = 7;
static constexpr int I2S_SPK_BCLK = 15;
static constexpr int I2S_SPK_LRC  = 16;

static constexpr int PIN_TFT_BLK      = 42;
static constexpr uint32_t PWM_FREQ    = 5000;
static constexpr uint8_t PWM_RES_BITS = 8;

static constexpr uint32_t SAMPLE_RATE      = 16000;
static constexpr uint16_t BITS_PER_SAMPLE = 16;
static constexpr uint16_t NUM_CHANNELS     = 1;
static constexpr size_t WAV_HEADER_SIZE    = 44;
static constexpr size_t MAX_PCM_BYTES      = SAMPLE_RATE * (BITS_PER_SAMPLE / 8) * 15;
static constexpr size_t MAX_WAV_BYTES      = WAV_HEADER_SIZE + MAX_PCM_BYTES;

static constexpr const char* GEMINI_MODEL = "gemini-3.5-flash-lite";
static constexpr const char* AP_SSID      = "GeminiAI-Setup";
static constexpr const char* TTS_LANG     = "ru";

static constexpr int SCREEN_W       = 240;
static constexpr int SCREEN_H       = 240;
static constexpr int MARGIN_X       = 8;
static constexpr int HEADER_Y       = 8;
static constexpr int LINE_H_Y       = 32;
static constexpr int BODY_TOP_Y     = 42;
static constexpr int CHAR_W_S2      = 12;
static constexpr int LINE_H_S2      = 18;
static constexpr int MAX_CHARS_ROW  = (SCREEN_W - MARGIN_X * 2) / CHAR_W_S2;
static constexpr int LINES_PER_PAGE = (SCREEN_H - BODY_TOP_Y - 10) / LINE_H_S2;

TFT_eSPI tft = TFT_eSPI();
Audio audio(I2S_NUM_1);
Preferences prefs;
WiFiManager wm;
WiFiManagerParameter custom_api_key("gemini_key", "Gemini API Key", "", 128);

i2s_chan_handle_t micRxHandle = nullptr;
uint8_t* wavBuffer = nullptr;
size_t currentWavSize = 0;
String geminiApiKey = "";

int currentVolume     = 16;
int currentBrightness = 216;
bool lightTheme     = false;

std::vector<String> pagedLines;
String pagedTitle = "";
int pagedColorMode = 0;
int currentPage = 0;
int totalPages = 0;
bool viewingPages = false;

uint16_t colBg() { return lightTheme ? TFT_WHITE : TFT_BLACK; }
uint16_t colFg() { return lightTheme ? TFT_BLACK : TFT_WHITE; }
uint16_t colAccent() { return lightTheme ? TFT_BLUE : TFT_CYAN; }
uint16_t colLine() { return lightTheme ? TFT_LIGHTGREY : TFT_DARKGREY; }
uint16_t resolveTextColor(int mode) { return (mode == 1) ? colAccent() : colFg(); }

void applyBrightness(int pct) {
  if (pct < 5) pct = 5;
  if (pct > 100) pct = 100;
  currentBrightness = (pct * 255) / 100;
  ledcWrite(PIN_TFT_BLK, currentBrightness);
}

void applyVolume(int vol) {
  if (vol < 0) vol = 0;
  if (vol > 21) vol = 21;
  currentVolume = vol;
  audio.setVolume(currentVolume);
}

void loadDeviceSettings() {
  prefs.begin("voice_ai", true);
  int savedVol = prefs.getInt("vol", 16);
  int savedBriPct = prefs.getInt("bri_pct", 85);
  bool savedLight = prefs.getBool("light_theme", false);
  prefs.end();

  lightTheme = savedLight;
  applyVolume(savedVol);
  applyBrightness(savedBriPct);
}

void saveDeviceSettings() {
  int briPct = (currentBrightness * 100 + 127) / 255;
  prefs.begin("voice_ai", false);
  prefs.putInt("vol", currentVolume);
  prefs.putInt("bri_pct", briPct);
  prefs.putBool("light_theme", lightTheme);
  prefs.end();
}

static constexpr int QR_SIZE = 21;

struct SimpleQR {
  bool modules[QR_SIZE][QR_SIZE];
  bool isFunction[QR_SIZE][QR_SIZE];
};

static uint16_t qrBchEncode(uint16_t data) {
  uint16_t d = static_cast<uint16_t>(data << 10);
  for (int i = 4; i >= 0; i--) {
    if (d & (1U << (i + 10))) d ^= static_cast<uint16_t>(0x537U << i);
  }
  return static_cast<uint16_t>(((data << 10) | d) ^ 0x5412U);
}

static void qrSetFunc(SimpleQR& qr, int r, int c, bool dark) {
  if (r < 0 || r >= QR_SIZE || c < 0 || c >= QR_SIZE) return;
  qr.modules[r][c] = dark;
  qr.isFunction[r][c] = true;
}

static void qrPlaceFinder(SimpleQR& qr, int topR, int leftC) {
  for (int r = -1; r <= 7; r++) {
    for (int c = -1; c <= 7; c++) {
      int rr = topR + r;
      int cc = leftC + c;
      if (rr < 0 || rr >= QR_SIZE || cc < 0 || cc >= QR_SIZE) continue;
      bool onBorder = (r == -1 || r == 7 || c == -1 || c == 7);
      bool outerRing = (r == 0 || r == 6 || c == 0 || c == 6);
      bool innerBox = (r >= 2 && r <= 4 && c >= 2 && c <= 4);
      qrSetFunc(qr, rr, cc, !onBorder && (outerRing || innerBox));
    }
  }
}

static void qrPlaceFormatBits(SimpleQR& qr, uint16_t maskIdx) {
  uint16_t bits = qrBchEncode(static_cast<uint16_t>((1U << 3) | (maskIdx & 7U)));
  for (int i = 0; i <= 5; i++) qrSetFunc(qr, 8, i, ((bits >> i) & 1U) != 0);
  qrSetFunc(qr, 8, 7, ((bits >> 6) & 1U) != 0);
  qrSetFunc(qr, 8, 8, ((bits >> 7) & 1U) != 0);
  qrSetFunc(qr, 7, 8, ((bits >> 8) & 1U) != 0);
  for (int i = 9; i < 15; i++) qrSetFunc(qr, 14 - i, 8, ((bits >> i) & 1U) != 0);
  for (int i = 0; i <= 7; i++) qrSetFunc(qr, QR_SIZE - 1 - i, 8, ((bits >> i) & 1U) != 0);
  for (int i = 8; i < 15; i++) qrSetFunc(qr, 8, QR_SIZE - 15 + i, ((bits >> i) & 1U) != 0);
  qrSetFunc(qr, QR_SIZE - 8, 8, true);
}

static uint8_t qrGfMul(uint8_t a, uint8_t b) {
  uint8_t p = 0;
  for (int i = 0; i < 8; i++) {
    if (b & 1U) p ^= a;
    bool hi = (a & 0x80U) != 0;
    a = static_cast<uint8_t>(a << 1);
    if (hi) a ^= 0x1DU;
    b >>= 1;
  }
  return p;
}

static void qrCalcEcc(const uint8_t* cw, int dataLen, uint8_t* ecc, int eccLen) {
  static const uint8_t gen[7] = {127, 122, 154, 164, 11, 68, 117};
  memset(ecc, 0, eccLen);
  for (int i = 0; i < dataLen; i++) {
    uint8_t factor = static_cast<uint8_t>(cw[i] ^ ecc[0]);
    memmove(ecc, ecc + 1, eccLen - 1);
    ecc[eccLen - 1] = 0;
    for (int j = 0; j < eccLen; j++) ecc[j] ^= qrGfMul(factor, gen[j]);
  }
}

static bool qrMaskBit(int mask, int r, int c) {
  switch (mask) {
    case 0: return ((r + c) % 2) == 0;
    case 1: return (r % 2) == 0;
    case 2: return (c % 3) == 0;
    case 3: return ((r + c) % 3) == 0;
    case 4: return (((r / 2) + (c / 3)) % 2) == 0;
    case 5: return (((r * c) % 2) + ((r * c) % 3)) == 0;
    case 6: return ((((r * c) % 2) + ((r * c) % 3)) % 2) == 0;
    default: return ((((r + c) % 2) + ((r * c) % 3)) % 2) == 0;
  }
}

static bool buildWiFiQR(SimpleQR& qr, const char* text) {
  size_t len = strlen(text);
  if (len > 15) return false;

  memset(&qr, 0, sizeof(qr));
  qrPlaceFinder(qr, 0, 0);
  qrPlaceFinder(qr, 0, QR_SIZE - 7);
  qrPlaceFinder(qr, QR_SIZE - 7, 0);

  for (int i = 8; i < QR_SIZE - 8; i++) {
    bool dark = (i % 2) == 0;
    qrSetFunc(qr, 6, i, dark);
    qrSetFunc(qr, i, 6, dark);
  }

  uint8_t bits[200];
  int bitPos = 0;
  auto pushBits = [&](uint32_t val, int count) {
    for (int i = count - 1; i >= 0; i--) {
      bits[bitPos++] = static_cast<uint8_t>((val >> i) & 1U);
    }
  };

  pushBits(0x4U, 4);
  pushBits(static_cast<uint32_t>(len), 8);
  for (size_t i = 0; i < len; i++) pushBits(static_cast<uint8_t>(text[i]), 8);
  int term = min(4, 19 * 8 - bitPos);
  if (term > 0) pushBits(0, term);
  while ((bitPos % 8) != 0) bits[bitPos++] = 0;

  uint8_t cw[26];
  memset(cw, 0, sizeof(cw));
  for (int i = 0; i < bitPos; i++) cw[i / 8] |= static_cast<uint8_t>(bits[i] << (7 - (i % 8)));

  int bytePos = bitPos / 8;
  bool toggle = true;
  while (bytePos < 19) {
    cw[bytePos++] = toggle ? 0xECU : 0x11U;
    toggle = !toggle;
  }

  qrCalcEcc(cw, 19, cw + 19, 7);
  static const uint16_t maskIdx = 0;
  qrPlaceFormatBits(qr, maskIdx);

  int idx = 0;
  bool upward = true;
  for (int col = QR_SIZE - 1; col >= 1; col -= 2) {
    if (col == 6) col = 5;
    for (int step = 0; step < QR_SIZE; step++) {
      int r = upward ? (QR_SIZE - 1 - step) : step;
      for (int cOffset = 0; cOffset < 2; cOffset++) {
        int c = col - cOffset;
        if (qr.isFunction[r][c]) continue;
        bool dark = false;
        if (idx < 26 * 8) {
          dark = ((cw[idx / 8] >> (7 - (idx % 8))) & 1U) != 0;
          idx++;
        }
        if (qrMaskBit(maskIdx, r, c)) dark = !dark;
        qr.modules[r][c] = dark;
      }
    }
    upward = !upward;
  }
  return true;
}

void showWiFiPortalWithQR(const char* ssid) {
  viewingPages = false;
  tft.fillScreen(colBg());
  tft.setTextWrap(false, false);

  tft.setTextColor(colAccent(), colBg());
  tft.setTextSize(2);
  tft.setCursor(MARGIN_X, 6);
  tft.print("Wi-Fi Setup QR");

  String qrPayload = String("WIFI:T:nopass;S:") + ssid + ";;";
  SimpleQR qr;
  if (buildWiFiQR(qr, qrPayload.c_str())) {
    static constexpr int TOTAL_MODS = QR_SIZE + 2;
    static constexpr int SCALE = 7;
    static constexpr int BOX_PX = TOTAL_MODS * SCALE;
    int boxX = (SCREEN_W - BOX_PX) / 2;
    int boxY = 30;

    tft.fillRect(boxX, boxY, BOX_PX, BOX_PX, TFT_WHITE);
    for (int r = 0; r < QR_SIZE; r++) {
      for (int c = 0; c < QR_SIZE; c++) {
        if (qr.modules[r][c]) {
          tft.fillRect(boxX + (c + 1) * SCALE, boxY + (r + 1) * SCALE, SCALE, SCALE, TFT_BLACK);
        }
      }
    }
  }

  tft.setTextColor(colFg(), colBg());
  tft.setTextSize(1);
  tft.setCursor(MARGIN_X, 198);
  tft.print("AP: ");
  tft.print(ssid);
  tft.setCursor(MARGIN_X, 210);
  tft.print("Open http://192.168.4.1 in browser");
  tft.setCursor(MARGIN_X, 222);
  tft.print("Pick Wi-Fi, password & Gemini key");
}

std::vector<String> wrapTextToLines(const String& text, int maxChars) {
  std::vector<String> lines;
  if (maxChars <= 0) return lines;

  String clean = text;
  clean.replace("\r\n", "\n");
  clean.replace('\r', '\n');

  int start = 0;
  while (start < static_cast<int>(clean.length())) {
    int nlPos = clean.indexOf('\n', start);
    String paragraph = (nlPos == -1) ? clean.substring(start) : clean.substring(start, nlPos);
    start = (nlPos == -1) ? static_cast<int>(clean.length()) : nlPos + 1;

    if (paragraph.length() == 0) {
      lines.push_back("");
      continue;
    }

    int idx = 0;
    int pLen = static_cast<int>(paragraph.length());
    while (idx < pLen) {
      while (idx < pLen && paragraph[idx] == ' ') idx++;
      if (idx >= pLen) break;

      int rem = pLen - idx;
      if (rem <= maxChars) {
        lines.push_back(paragraph.substring(idx));
        break;
      }

      int cut = idx + maxChars;
      int spacePos = -1;
      for (int k = cut; k > idx; k--) {
        if (paragraph[k] == ' ') {
          spacePos = k;
          break;
        }
      }

      if (spacePos > idx) {
        lines.push_back(paragraph.substring(idx, spacePos));
        idx = spacePos + 1;
      } else {
        lines.push_back(paragraph.substring(idx, cut));
        idx = cut;
      }
    }
  }

  if (lines.empty()) lines.push_back("");
  return lines;
}

void renderPage(int pageIdx) {
  if (pagedLines.empty()) return;

  totalPages = (static_cast<int>(pagedLines.size()) + LINES_PER_PAGE - 1) / LINES_PER_PAGE;
  if (totalPages < 1) totalPages = 1;
  if (pageIdx < 0) pageIdx = 0;
  if (pageIdx >= totalPages) pageIdx = totalPages - 1;
  currentPage = pageIdx;

  uint16_t bg = colBg();
  tft.fillScreen(bg);
  tft.setTextWrap(false, false);
  tft.setTextSize(2);

  tft.setTextColor(colAccent(), bg);
  tft.setCursor(MARGIN_X, HEADER_Y);
  String header = pagedTitle;
  if (totalPages > 1) header += " " + String(currentPage + 1) + "/" + String(totalPages);
  tft.print(header);

  tft.drawFastHLine(MARGIN_X, LINE_H_Y, SCREEN_W - MARGIN_X * 2, colLine());

  tft.setTextColor(resolveTextColor(pagedColorMode), bg);
  int startLine = currentPage * LINES_PER_PAGE;
  int endLine = min(startLine + LINES_PER_PAGE, static_cast<int>(pagedLines.size()));

  for (int i = startLine; i < endLine; i++) {
    int row = i - startLine;
    tft.setCursor(MARGIN_X, BODY_TOP_Y + row * LINE_H_S2);
    tft.print(pagedLines[i]);
  }
}

void showPagedMessage(const String& title, const String& body, int colorMode = 0, bool enablePaging = false) {
  pagedTitle = title;
  pagedColorMode = colorMode;
  pagedLines = wrapTextToLines(body, MAX_CHARS_ROW);
  viewingPages = enablePaging && (static_cast<int>(pagedLines.size()) > LINES_PER_PAGE);
  renderPage(0);
}

void showStatus(const String& title, const String& body, int colorMode = 0) {
  viewingPages = false;
  showPagedMessage(title, body, colorMode, false);
}
void writeWavHeader(uint8_t* header, uint32_t pcmDataBytes) {
  const uint32_t byteRate = SAMPLE_RATE * NUM_CHANNELS * (BITS_PER_SAMPLE / 8);
  const uint16_t blockAlign = NUM_CHANNELS * (BITS_PER_SAMPLE / 8);
  const uint32_t chunkSize = 36 + pcmDataBytes;

  memcpy(header + 0, "RIFF", 4);
  memcpy(header + 4, &chunkSize, 4);
  memcpy(header + 8, "WAVE", 4);
  memcpy(header + 12, "fmt ", 4);
  const uint32_t subchunk1Size = 16;
  const uint16_t audioFormat = 1;
  memcpy(header + 16, &subchunk1Size, 4);
  memcpy(header + 20, &audioFormat, 2);
  memcpy(header + 22, &NUM_CHANNELS, 2);
  memcpy(header + 24, &SAMPLE_RATE, 4);
  memcpy(header + 28, &byteRate, 4);
  memcpy(header + 32, &blockAlign, 2);
  memcpy(header + 34, &BITS_PER_SAMPLE, 2);
  memcpy(header + 36, "data", 4);
  memcpy(header + 40, &pcmDataBytes, 4);
}

void initMicI2S() {
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num = 8;
  chanCfg.dma_frame_num = 256;
  if (i2s_new_channel(&chanCfg, nullptr, &micRxHandle) != ESP_OK) {
    return;
  }

  i2s_std_config_t stdCfg = {};
  stdCfg.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE);
  stdCfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO);
  stdCfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
  stdCfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  stdCfg.gpio_cfg.bclk = I2S_MIC_SCK;
  stdCfg.gpio_cfg.ws = I2S_MIC_WS;
  stdCfg.gpio_cfg.dout = I2S_GPIO_UNUSED;
  stdCfg.gpio_cfg.din = I2S_MIC_SD;
  stdCfg.gpio_cfg.invert_flags.mclk_inv = false;
  stdCfg.gpio_cfg.invert_flags.bclk_inv = false;
  stdCfg.gpio_cfg.invert_flags.ws_inv = false;

  if (i2s_channel_init_std_mode(micRxHandle, &stdCfg) == ESP_OK) {
    i2s_channel_enable(micRxHandle);
  }
}

void initSpeakerI2S() {
  audio.setPinout(I2S_SPK_BCLK, I2S_SPK_LRC, I2S_SPK_DIN);
  audio.setVolume(currentVolume);
}

void saveConfigCallback() {
  String enteredKey = String(custom_api_key.getValue());
  enteredKey.trim();
  if (enteredKey.length() > 0) {
    geminiApiKey = enteredKey;
    prefs.begin("voice_ai", false);
    prefs.putString("api_key", geminiApiKey);
    prefs.end();
  }
}

void onApModeCallback(WiFiManager* mgr) {
  const char* ssid = mgr ? mgr->getConfigPortalSSID().c_str() : AP_SSID;
  showWiFiPortalWithQR(ssid);
}

void setupWiFiAndConfig(bool forcePortal) {
  viewingPages = false;
  prefs.begin("voice_ai", true);
  geminiApiKey = prefs.getString("api_key", "");
  prefs.end();

  custom_api_key.setValue(geminiApiKey.c_str(), 128);
  wm.addParameter(&custom_api_key);
  wm.setSaveParamsCallback(saveConfigCallback);
  wm.setAPCallback(onApModeCallback);
  wm.setConfigPortalTimeout(240);

  showStatus("Wi-Fi", forcePortal ? "Starting AP..." : "Connecting...", 1);

  bool connected = false;
  if (forcePortal || geminiApiKey.length() == 0) {
    showWiFiPortalWithQR(AP_SSID);
    connected = wm.startConfigPortal(AP_SSID);
  } else {
    connected = wm.autoConnect(AP_SSID);
  }

  String latestKey = String(custom_api_key.getValue());
  latestKey.trim();
  if (latestKey.length() > 0 && latestKey != geminiApiKey) {
    geminiApiKey = latestKey;
    prefs.begin("voice_ai", false);
    prefs.putString("api_key", geminiApiKey);
    prefs.end();
  }

  if (!connected) {
    showStatus("Wi-Fi Err", "Timeout.\nRebooting...", 1);
    delay(2000);
    ESP.restart();
  }

  showStatus("Ready", "IP:\n" + WiFi.localIP().toString() + "\nHold BTN to talk", 0);
}

void recordAudioToPSRAM() {
  if (!wavBuffer || !micRxHandle) return;

  viewingPages = false;
  showStatus("Rec...", "Speak now.\nRelease BTN", 1);

  int32_t rawBuf[256];
  size_t pcmOffset = 0;

  while (digitalRead(PIN_BTN) == LOW && pcmOffset + 512 <= MAX_PCM_BYTES) {
    size_t bytesRead = 0;
    esp_err_t err = i2s_channel_read(micRxHandle, rawBuf, sizeof(rawBuf), &bytesRead, portMAX_DELAY);
    if (err == ESP_OK && bytesRead > 0) {
      size_t samples = bytesRead / sizeof(int32_t);
      int16_t* dst = reinterpret_cast<int16_t*>(wavBuffer + WAV_HEADER_SIZE + pcmOffset);
      for (size_t i = 0; i < samples; i++) {
        int32_t sample16 = rawBuf[i] >> 15;
        if (sample16 > 32767) sample16 = 32767;
        if (sample16 < -32768) sample16 = -32768;
        dst[i] = static_cast<int16_t>(sample16);
      }
      pcmOffset += samples * sizeof(int16_t);
    }
    yield();
  }

  writeWavHeader(wavBuffer, static_cast<uint32_t>(pcmOffset));
  currentWavSize = WAV_HEADER_SIZE + pcmOffset;
}

String encodeBase64PSRAM(const uint8_t* data, size_t len) {
  if (!data || len == 0) return "";
  size_t outLen = 0;
  mbedtls_base64_encode(nullptr, 0, &outLen, data, len);

  unsigned char* b64Buf = static_cast<unsigned char*>(ps_malloc(outLen + 1));
  if (!b64Buf) return "";

  if (mbedtls_base64_encode(b64Buf, outLen + 1, &outLen, data, len) != 0) {
    free(b64Buf);
    return "";
  }
  b64Buf[outLen] = '\0';

  String result = String(reinterpret_cast<char*>(b64Buf));
  free(b64Buf);
  return result;
}

String applyDeviceCommands(const String& rawText) {
  int startIdx = rawText.indexOf("[CMD:");
  if (startIdx == -1) return rawText;

  int endIdx = rawText.indexOf("]", startIdx);
  if (endIdx == -1) return rawText;

  String cmdBlock = rawText.substring(startIdx + 5, endIdx);
  String cleaned = rawText.substring(0, startIdx) + rawText.substring(endIdx + 1);
  cleaned.trim();

  bool changed = false;
  int pos = 0;
  while (pos <= static_cast<int>(cmdBlock.length())) {
    int comma = cmdBlock.indexOf(',', pos);
    String token = (comma == -1) ? cmdBlock.substring(pos) : cmdBlock.substring(pos, comma);
    token.trim();

    int eq = token.indexOf('=');
    if (eq > 0) {
      String key = token.substring(0, eq);
      String val = token.substring(eq + 1);
      key.trim();
      val.trim();
      key.toUpperCase();
      val.toUpperCase();

      if (key == "VOL") {
        applyVolume(val.toInt());
        changed = true;
      } else if (key == "BRI") {
        applyBrightness(val.toInt());
        changed = true;
      } else if (key == "THEME") {
        if (val == "LIGHT") {
          lightTheme = true;
          changed = true;
        } else if (val == "DARK") {
          lightTheme = false;
          changed = true;
        }
      }
    }

    if (comma == -1) break;
    pos = comma + 1;
  }

  if (changed) saveDeviceSettings();
  return cleaned;
}

String askGeminiAudio(const uint8_t* wavData, size_t wavLen) {
  if (geminiApiKey.length() == 0) return "GEMINI_API_KEY is empty";
  if (wavLen <= WAV_HEADER_SIZE + 1600) return "Audio too short";

  showStatus("Encode", "WAV -> Base64...", 1);
  String base64Audio = encodeBase64PSRAM(wavData, wavLen);
  if (base64Audio.length() == 0) return "Base64 alloc failed";

  const char* promptText =
      "Отвечай кратко, по делу и на русском языке. "
      "Если пользователь просит изменить громкость (0..21), яркость экрана (5..100%) "
      "или тему экрана (DARK или LIGHT), в самом конце ответа добавь тег вида "
      "[CMD:VOL=12,BRI=60,THEME=DARK] (только изменённые параметры).";

  String payload;
  payload.reserve(base64Audio.length() + 512);
  payload += "{\"contents\":[{\"parts\":[";
  payload += "{\"text\":\"";
  payload += promptText;
  payload += "\"},";
  payload += "{\"inline_data\":{\"mime_type\":\"audio/wav\",\"data\":\"";
  payload += base64Audio;
  payload += "\"}}";
  payload += "]}]}";
  base64Audio = "";

  showStatus("Gemini", "Sending...", 1);

  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(25);

  HTTPClient https;
  String url = String("https://generativelanguage.googleapis.com/v1beta/models/") +
               GEMINI_MODEL + ":generateContent?key=" + geminiApiKey;

  if (!https.begin(client, url)) return "HTTPS begin failed";
  https.addHeader("Content-Type", "application/json");
  https.setTimeout(25000);

  int httpCode = https.POST(payload);
  payload = "";

  if (httpCode <= 0) {
    String err = "HTTP err: " + https.errorToString(httpCode);
    https.end();
    return err;
  }

  String respBody = https.getString();
  https.end();

  if (httpCode != 200) {
    return "API " + String(httpCode) + ": " + respBody.substring(0, 120);
  }

  JsonDocument doc;
  if (deserializeJson(doc, respBody)) return "JSON parse error";

  const char* replyText = doc["candidates"][0]["content"]["parts"][0]["text"];
  if (!replyText) return "Empty AI response";
  return applyDeviceCommands(String(replyText));
}

void speakText(const String& text) {
  if (text.length() == 0) return;

  String clean = text;
  clean.replace('\n', ' ');
  clean.replace('\r', ' ');
  clean.trim();
  if (clean.length() == 0) return;

  static constexpr int MAX_CHUNK = 180;
  int pos = 0;
  int len = static_cast<int>(clean.length());

  while (pos < len) {
    while (pos < len && clean[pos] == ' ') pos++;
    if (pos >= len) break;

    int end = pos + MAX_CHUNK;
    if (end >= len) {
      end = len;
    } else {
      int spaceIdx = -1;
      for (int i = end; i > pos; i--) {
        if (clean[i] == ' ') {
          spaceIdx = i;
          break;
        }
      }
      if (spaceIdx > pos) end = spaceIdx;
    }

    String chunk = clean.substring(pos, end);
    chunk.trim();
    pos = end;
    if (chunk.length() == 0) continue;

    if (!audio.connecttospeech(chunk.c_str(), TTS_LANG)) break;

    bool interrupted = false;
    while (audio.isRunning()) {
      audio.loop();
      if (digitalRead(PIN_BTN) == LOW) {
        audio.stopSong();
        interrupted = true;
        break;
      }
      delay(1);
    }
    if (interrupted) break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(PIN_BTN, INPUT_PULLUP);
  ledcAttach(PIN_TFT_BLK, PWM_FREQ, PWM_RES_BITS);

  tft.init();
  tft.setRotation(0);
  loadDeviceSettings();
  tft.fillScreen(colBg());

  if (!psramFound()) {
    showStatus("PSRAM Err", "PSRAM not found!", 1);
    while (true) delay(1000);
  }

  wavBuffer = static_cast<uint8_t*>(ps_malloc(MAX_WAV_BYTES));
  if (!wavBuffer) {
    showStatus("Heap Err", "ps_malloc failed", 1);
    while (true) delay(1000);
  }

  initMicI2S();
  initSpeakerI2S();

  bool bootPortal = (digitalRead(PIN_BTN) == LOW);
  setupWiFiAndConfig(bootPortal);
}

void loop() {
  audio.loop();

  if (digitalRead(PIN_BTN) == LOW) {
    delay(25);
    if (digitalRead(PIN_BTN) == LOW) {
      unsigned long pressStart = millis();

      if (viewingPages) {
        while (digitalRead(PIN_BTN) == LOW) {
          if (millis() - pressStart > 4000) {
            setupWiFiAndConfig(true);
            return;
          }
          delay(10);
        }

        if (currentPage + 1 < totalPages) {
          renderPage(currentPage + 1);
        } else {
          viewingPages = false;
          showStatus("Ready", "Hold BTN to talk", 0);
        }
        return;
      }

      recordAudioToPSRAM();
      unsigned long heldMs = millis() - pressStart;

      if (heldMs > 4000) {
        setupWiFiAndConfig(true);
        return;
      }

      String answer = askGeminiAudio(wavBuffer, currentWavSize);
      showPagedMessage("Gemini", answer, 0, true);
      speakText(answer);
    }
  }

  delay(10);
}
