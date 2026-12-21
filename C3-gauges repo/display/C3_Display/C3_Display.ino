// C3_Display.ino — CrowPanel 1.28" rotary display for the C3 restomod.
//
// Hardware setup (display, touch, knob, LEDs, backlight) comes from the
// Elecrow demo; the menus are in c3_ui.cpp and follow "Display software.xlsx".
// Talks to the Teensy over the C3Link UART (GPIO43 TX / GPIO44 RX).
//
// Arduino IDE: ESP32S3 Dev Module, PSRAM = OPI PSRAM, Flash Size = 16MB,
// Partition = "16M Flash (3MB APP/9.9MB FATFS)", USB CDC On Boot = Enabled.
// Libraries: lvgl 9.1.0 (+ Elecrow lv_conf.h), LovyanGFX, Adafruit NeoPixel,
// C3Link (protocol v2). The Elecrow "UI" library is NOT needed.

#define LGFX_USE_V1

#include <lvgl.h>
#include <LovyanGFX.hpp>
#include <Adafruit_NeoPixel.h>
#include <Preferences.h>
#include <C3Link.h>

#include "CST816D.h"
#include "c3_gesture.h"
#include "c3_ui.h"

using namespace c3link;

// ---------------------------------------------------------------- pins
#define TP_I2C_SDA_PIN 6
#define TP_I2C_SCL_PIN 7
#define TP_INT 5
#define TP_RST 13

#define POWER_LIGHT_PIN 40
#define LED_PIN 48
#define LED_NUM 5

#define ENCODER_A_PIN 45
#define ENCODER_B_PIN 42
#define SWITCH_PIN 41

#define SCREEN_BACKLIGHT_PIN 46

#define LINK_PORT   Serial1
#define LINK_TX_PIN 43
#define LINK_RX_PIN 44

// ---------------------------------------------------------------- settings
#define BACKLIGHT_PERCENT     80   // normal screen brightness
#define BACKLIGHT_DIM_PERCENT 30   // with park/headlights on
#define TOUCH_POLL_MS         15
#define SAVE_DELAY_MS         3000 // write settings to flash this long after the last change

// ---------------------------------------------------------------- display driver (Elecrow demo)
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_GC9A01 _panel_instance;
  lgfx::Bus_SPI _bus_instance;

 public:
  LGFX(void) {
    {
      auto cfg = _bus_instance.config();
      cfg.spi_host = SPI2_HOST;
      cfg.spi_mode = 0;
      cfg.freq_write = 80000000;
      cfg.freq_read = 20000000;
      cfg.spi_3wire = true;
      cfg.use_lock = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = 10;
      cfg.pin_mosi = 11;
      cfg.pin_miso = -1;
      cfg.pin_dc = 3;
      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }
    {
      auto cfg = _panel_instance.config();
      cfg.pin_cs = 9;
      cfg.pin_rst = 14;
      cfg.pin_busy = -1;
      cfg.memory_width = 240;
      cfg.memory_height = 240;
      cfg.panel_width = 240;
      cfg.panel_height = 240;
      cfg.offset_x = 0;
      cfg.offset_y = 0;
      cfg.offset_rotation = 0;
      cfg.dummy_read_pixel = 8;
      cfg.dummy_read_bits = 1;
      cfg.readable = false;
      cfg.invert = true;
      cfg.rgb_order = false;
      cfg.dlen_16bit = false;
      cfg.bus_shared = false;
      _panel_instance.config(cfg);
    }
    setPanel(&_panel_instance);
  }
};

LGFX gfx;
CST816D touch(TP_I2C_SDA_PIN, TP_I2C_SCL_PIN, TP_RST, TP_INT);
Adafruit_NeoPixel led(LED_NUM, LED_PIN, NEO_GRB + NEO_KHZ800);
C3Gesture gesture;
Preferences prefs;

static const uint32_t screenWidth = 240;
static const uint32_t screenHeight = 240;
static uint8_t *buf = NULL;
static uint8_t *buf1 = NULL;

// ---------------------------------------------------------------- knob (interrupt driven)
volatile int8_t encoderQuadratureCount = 0;
volatile int32_t encoderPendingDetents = 0;
volatile uint8_t encoderLastState = 0;
volatile uint8_t knobPresses = 0;
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

DRAM_ATTR static const int8_t encoderTransitionTable[16] = {
  0, -1,  1,  0,
  1,  0,  0, -1,
 -1,  0,  0,  1,
  0,  1, -1,  0
};

void IRAM_ATTR encoderISR() {
  uint8_t s = ((uint8_t)digitalRead(ENCODER_A_PIN) << 1) | (uint8_t)digitalRead(ENCODER_B_PIN);
  int8_t m = encoderTransitionTable[(encoderLastState << 2) | s];
  portENTER_CRITICAL_ISR(&encoderMux);
  encoderLastState = s;
  if (m) {
    encoderQuadratureCount += m;
    if (encoderQuadratureCount >= 4)       { encoderPendingDetents++; encoderQuadratureCount -= 4; }
    else if (encoderQuadratureCount <= -4) { encoderPendingDetents--; encoderQuadratureCount += 4; }
  }
  portEXIT_CRITICAL_ISR(&encoderMux);
}

// Knob press reported immediately (the menus don't use knob double-click,
// so there's no need to wait and see if a second click follows).
void IRAM_ATTR buttonISR() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last > 40) knobPresses++;
  last = now;
}

// ---------------------------------------------------------------- link state
Link c3Link;
DisplayState request;
VehicleStatus lastStatus;
bool statusValid = false;
bool linkWasUp = false;
bool requestDirty = true;
uint32_t saveAt = 0;

// ---------------------------------------------------------------- forward decls
void my_disp_flush(lv_display_t *display, const lv_area_t *area, uint8_t *px_map);
void onControllerFrame(uint8_t type, const uint8_t *payload, uint8_t len, void *ctx);
void sendDic(DicButton button, bool hold);
void sendWink();
void loadRequest();
void saveRequest();
void applyBacklight();
void setStatusLed(bool up);
void serviceInputs();
void serviceLink();

// ================================================================= setup
void setup() {
  Serial.begin(115200);
  delay(100);

  LINK_PORT.setRxBufferSize(512);
  LINK_PORT.setTxBufferSize(256);
  LINK_PORT.begin(DEFAULT_BAUD, SERIAL_8N1, LINK_RX_PIN, LINK_TX_PIN);
  c3Link.begin(LINK_PORT, onControllerFrame);

  pinMode(POWER_LIGHT_PIN, OUTPUT);
  digitalWrite(POWER_LIGHT_PIN, LOW);
  pinMode(1, OUTPUT);              // display power rails (Elecrow demo)
  digitalWrite(1, HIGH);
  pinMode(2, OUTPUT);
  digitalWrite(2, HIGH);

  touch.begin();

  gfx.init();
  gfx.initDMA();
  gfx.startWrite();
  gfx.fillScreen(TFT_BLACK);

  pinMode(ENCODER_A_PIN, INPUT);
  pinMode(ENCODER_B_PIN, INPUT);
  pinMode(SWITCH_PIN, INPUT_PULLUP);
  encoderLastState = ((uint8_t)digitalRead(ENCODER_A_PIN) << 1) | (uint8_t)digitalRead(ENCODER_B_PIN);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A_PIN), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B_PIN), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(SWITCH_PIN), buttonISR, FALLING);

  lv_init();
  lv_tick_set_cb(millis);

  size_t buffer_size = screenWidth * screenHeight * sizeof(uint16_t);
  buf = (uint8_t *)heap_caps_malloc(buffer_size, MALLOC_CAP_SPIRAM);
  buf1 = (uint8_t *)heap_caps_malloc(buffer_size, MALLOC_CAP_SPIRAM);
  if (!buf || !buf1) Serial.println("[C3] LVGL buffer allocation failed - is PSRAM enabled?");

  lv_display_t *display = lv_display_create(screenWidth, screenHeight);
  lv_display_set_color_format(display, LV_COLOR_FORMAT_RGB565);
  lv_display_set_flush_cb(display, my_disp_flush);
  lv_display_set_buffers(display, buf, buf1, buffer_size, LV_DISPLAY_RENDER_MODE_FULL);

  loadRequest();                   // "last selections"
  C3UiHooks hooks = {sendDic, sendWink};
  c3ui_init(&request, hooks);      // boots to the ignition screen

  led.begin();
  setStatusLed(false);

  ledcAttach(SCREEN_BACKLIGHT_PIN, 5000, 8);
  applyBacklight();

  Serial.println("[C3] display ready");
}

// ================================================================= loop
void loop() {
  c3Link.poll();
  serviceInputs();
  serviceLink();
  c3ui_tick(millis());
  lv_timer_handler();
  delay(5);
}

// ---------------------------------------------------------------- inputs
void serviceInputs() {
  // knob rotation
  int32_t detents;
  portENTER_CRITICAL(&encoderMux);
  detents = encoderPendingDetents;
  encoderPendingDetents = 0;
  portEXIT_CRITICAL(&encoderMux);
  if (detents) c3ui_input(C3_IN_SPIN, detents);

  // knob press
  if (knobPresses) {
    noInterrupts();
    uint8_t n = knobPresses;
    knobPresses = 0;
    interrupts();
    while (n--) c3ui_input(C3_IN_PRESS);
  }

  // touch gestures
  static uint32_t lastTouchPoll = 0;
  if (millis() - lastTouchPoll >= TOUCH_POLL_MS) {
    lastTouchPoll = millis();
    uint16_t x, y;
    uint8_t g;
    bool down = touch.getTouch(&x, &y, &g);
    switch (gesture.update(down, (int16_t)x, (int16_t)y, millis())) {
      case C3Gesture::TAP:         c3ui_input(C3_IN_TAP);         break;
      case C3Gesture::DOUBLE_TAP:  c3ui_input(C3_IN_DOUBLE_TAP);  break;
      case C3Gesture::SWIPE_LEFT:  c3ui_input(C3_IN_SWIPE_LEFT);  break;
      case C3Gesture::SWIPE_RIGHT: c3ui_input(C3_IN_SWIPE_RIGHT); break;
      default: break;
    }
  }

  if (c3ui_take_request_changed()) {
    requestDirty = true;
    saveAt = millis() + SAVE_DELAY_MS;
  }
  if (saveAt && (int32_t)(millis() - saveAt) >= 0) {
    saveAt = 0;
    saveRequest();
  }
}

// ---------------------------------------------------------------- link
void serviceLink() {
  static uint32_t lastSend = 0;
  uint32_t since = millis() - lastSend;
  if ((requestDirty && since >= 40) || since >= STATE_PERIOD_MS) {
    if (c3Link.send(MSG_DISPLAY_STATE, request)) {
      requestDirty = false;
      lastSend = millis();
    }
  }

  bool up = c3Link.connected() && statusValid;
  if (up != linkWasUp) {
    linkWasUp = up;
    Serial.printf("[C3] controller link %s\n", up ? "UP" : "LOST");
    if (!up) {
      statusValid = false;
      c3ui_set_status(nullptr, false);
    }
    applyBacklight();
    setStatusLed(up);
  }
}

void onControllerFrame(uint8_t type, const uint8_t *payload, uint8_t len, void *ctx) {
  (void)ctx;
  if (type != MSG_VEHICLE_STATUS || len != sizeof(VehicleStatus)) return;
  VehicleStatus s;
  memcpy(&s, payload, sizeof s);
  if (s.protoVersion != PROTOCOL_VERSION) {
    static uint32_t lastWarn = 0;
    if (millis() - lastWarn > 5000) {
      lastWarn = millis();
      Serial.printf("[C3] protocol mismatch: controller v%u, display v%u - reflash both\n",
                    s.protoVersion, PROTOCOL_VERSION);
    }
    return;
  }
  bool lampsChanged = !statusValid || ((s.lampFlags ^ lastStatus.lampFlags) & (LAMP_PARK | LAMP_HEADLIGHTS));
  // Only redraw when something shown on screen changed (status arrives 5x/s).
  bool changed = !statusValid || memcmp(&s, &lastStatus, sizeof s) != 0;
  lastStatus = s;
  statusValid = true;
  if (changed) c3ui_set_status(&s, c3Link.connected());
  if (lampsChanged) applyBacklight();
}

void sendDic(DicButton button, bool hold) {
  DicPress d;
  d.button = button;
  d.longPress = hold ? 1 : 0;
  if (!c3Link.sendReliable(MSG_DIC_BUTTON, d)) Serial.println("[C3] DIC queue full");
}

void sendWink() {
  if (!c3Link.sendReliable(MSG_HEADLIGHT_WINK, nullptr, 0)) Serial.println("[C3] wink queue full");
}

// ---------------------------------------------------------------- settings (flash)
void loadRequest() {
  memset(&request, 0, sizeof request);
  request.protoVersion     = PROTOCOL_VERSION;
  request.hvacFlags        = HVAC_F_POWER | HVAC_F_AUTO | HVAC_F_AC;
  request.setpointF10      = FALLBACK_SETPOINT_F10;
  request.blower           = 2;
  request.hvacMode         = HVAC_VENT;
  request.wiperMode        = WIPER_INTERMITTENT;   // spreadsheet default
  request.wiperDelay       = 5;
  request.exhaustMode      = EXHAUST_CLOSED;
  request.screenBrightness = BACKLIGHT_PERCENT;
  request.headlightMode    = HL_LOW;               // spreadsheet default

  prefs.begin("c3", true);
  DisplayState saved;
  if (prefs.getBytesLength("req") == sizeof saved &&
      prefs.getBytes("req", &saved, sizeof saved) == sizeof saved &&
      saved.protoVersion == PROTOCOL_VERSION) {
    request = saved;
    Serial.println("[C3] restored last selections");
  }
  prefs.end();

  if (request.wiperMode == WIPER_OFF) request.wiperMode = WIPER_INTERMITTENT;  // the rocker is on/off
}

void saveRequest() {
  prefs.begin("c3", false);
  prefs.putBytes("req", &request, sizeof request);
  prefs.end();
}

// ---------------------------------------------------------------- backlight / LED
void applyBacklight() {
  int pct = BACKLIGHT_PERCENT;
  if (statusValid && (lastStatus.lampFlags & (LAMP_PARK | LAMP_HEADLIGHTS))) pct = BACKLIGHT_DIM_PERCENT;
  ledcWrite(SCREEN_BACKLIGHT_PIN, (pct * 255) / 100);
}

void setStatusLed(bool up) {
  led.setBrightness(10);
  led.clear();
  led.setPixelColor(0, up ? led.Color(0, 255, 0) : led.Color(255, 0, 0));
  led.show();
}

// ---------------------------------------------------------------- LVGL flush
void my_disp_flush(lv_display_t *display, const lv_area_t *area, uint8_t *px_map) {
  if (gfx.getStartCount() > 0) gfx.endWrite();
  gfx.pushImageDMA(area->x1, area->y1, area->x2 - area->x1 + 1, area->y2 - area->y1 + 1,
                   (lgfx::rgb565_t *)px_map);
  gfx.waitDMA();
  lv_display_flush_ready(display);
}
