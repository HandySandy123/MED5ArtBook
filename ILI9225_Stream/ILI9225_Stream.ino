// ILI9225 video receiver for Arduino Uno, light-activated with a blank button
// Receives 88x110 RGB565 frames over serial, shows them doubled to 176x220.
//
//  - A phototransistor on A1 switches the screen on when the book is opened
//    (BookOpens) and off when it is closed (BookCloses).
//  - A button on pin 2 colors the screen black when clicked (ToggleBlank) and
//    brings the capture back when clicked again.
//
// Library: "TFT 22 ILI9225" by Nkawu (install via Library Manager).
//
// Wiring (module is 3.3V logic; use voltage dividers on every signal line
// coming from the Uno, and power VCC from 3.3V):
//   A4   -> RST
//   A3   -> RS
//   A5   -> CS
//   11   -> SDI (MOSI)   (fixed: hardware SPI)
//   13   -> CLK          (fixed: hardware SPI)
//   A0   -> LED (backlight)
//   3.3V -> VCC,  GND -> GND
//
// Light sensor:
//   5V -> phototransistor collector
//   phototransistor emitter -> A1, and from the same point through a
//   ~10 kOhm resistor (a 1 kOhm + 10 kOhm trimpot in series works well) to GND.
//   More light = higher voltage on A1.
//
// Button:
//   One leg to pin 2, the other leg to GND (uses the Uno's internal pull-up).

#include <SPI.h>
#include <TFT_22_ILI9225.h>

#define TFT_RST A4
#define TFT_RS  A3
#define TFT_CS  A5
#define TFT_LED A0
#define TFT_BRIGHTNESS 200

// ---- Light sensor settings -------------------------------------------------
#define LIGHT_PIN A1

// 1 = calibration mode: prints the A1 reading to the Serial Monitor (9600 baud)
//     and does nothing else. Use it to find your thresholds, then set to 0.
#define CALIBRATE 0

// Readings are 0..1023. The screen turns ON above LIGHT_ON_LEVEL and OFF
// below LIGHT_OFF_LEVEL. Keep a gap between them so it does not flicker.
#define LIGHT_ON_LEVEL  300
#define LIGHT_OFF_LEVEL 200

// The reading must stay on the new side of the threshold this long (ms)
// before the screen switches.
#define LIGHT_DEBOUNCE_MS 300

// How often the sensor is read (ms). Keeps the serial link responsive.
#define LIGHT_CHECK_MS 50

// ---- Button settings -------------------------------------------------------
// The sketch reads the pin once at boot (button not pressed) and treats any
// change from that level as "pressed", so it works whether the button pulls
// the pin to GND or to 5V. Do not hold the button while the Uno starts up.
// Button between pin 2 and GND: leave BUTTON_MODE as INPUT_PULLUP.
// Button to 5V with its own pull-down resistor: use INPUT instead.
#define BUTTON_PIN 2
#define BUTTON_MODE INPUT_PULLUP
#define BUTTON_DEBOUNCE_MS 50
// ----------------------------------------------------------------------------

// 1 = fast path: talks to the display's registers directly over SPI.
// 0 = slow path using only the public library API.
#define USE_FAST_PATH 1

// Must match BAUD in stream_to_uno.py
#define BAUD 500000

// SPI speed for the fast path. 4 MHz is safe through resistor dividers.
#define FAST_SPI_HZ 4000000

TFT_22_ILI9225 tft(TFT_RST, TFT_RS, TFT_CS, TFT_LED, TFT_BRIGHTNESS);

const uint8_t W = 88;    // incoming width
const uint8_t H = 110;   // incoming height
const uint8_t HEADER = 0xA5;

uint8_t rowBuf[W * 2];

bool screenOn = false;        // set by the light sensor (backlight + drawing)
bool blankScreen = false;     // set by the button (show black instead of video)

uint32_t lastLightChange = 0;
uint32_t lastLightCheck = 0;

bool lastPressed = false;
bool idleLevel = HIGH;        // pin level when the button is not pressed
uint32_t lastButtonChange = 0;

#if USE_FAST_PATH
// ILI9225 registers used below
//   0x03 entry mode (0x1030 = BGR, increment x then y)
//   0x20 / 0x21 GRAM address (x / y)
//   0x22 GRAM write
//   0x36 / 0x37 horizontal window end / start
//   0x38 / 0x39 vertical window end / start
static void tftCommand(uint8_t reg) {
  digitalWrite(TFT_RS, LOW);
  digitalWrite(TFT_CS, LOW);
  SPI.transfer(0x00);
  SPI.transfer(reg);
  digitalWrite(TFT_CS, HIGH);
}

static void tftRegister(uint8_t reg, uint16_t value) {
  tftCommand(reg);
  digitalWrite(TFT_RS, HIGH);
  digitalWrite(TFT_CS, LOW);
  SPI.transfer(value >> 8);
  SPI.transfer(value & 0xFF);
  digitalWrite(TFT_CS, HIGH);
}

// Every row sets up its own window (two screen rows, full width), so nothing
// depends on what the display did before.
static void setRowWindow(uint8_t y) {
  uint16_t y0 = 2 * y;
  tftRegister(0x03, 0x1030);
  tftRegister(0x36, 175);
  tftRegister(0x37, 0);
  tftRegister(0x38, y0 + 1);
  tftRegister(0x39, y0);
  tftRegister(0x20, 0);
  tftRegister(0x21, y0);
  tftCommand(0x22);
}
#endif

// ---- Book open / closed (phototransistor) ----------------------------------

// Called once when light is detected: turns the backlight on and lets
// incoming frames be drawn.
void BookOpens() {
  screenOn = true;
  digitalWrite(TFT_LED, HIGH);
}

// Called once when it gets dark again: turns the backlight off and stops
// drawing. Frames are still received and acknowledged, so the PC script
// never times out.
void BookCloses() {
  screenOn = false;
  digitalWrite(TFT_LED, LOW);
}

// Average a few readings for a steadier value.
int readLight() {
  analogRead(LIGHT_PIN);              // throw away the first reading
  long sum = 0;
  for (uint8_t i = 0; i < 4; i++) sum += analogRead(LIGHT_PIN);
  return sum / 4;
}

void checkLight() {
  if (millis() - lastLightCheck < LIGHT_CHECK_MS) return;
  lastLightCheck = millis();

  int value = readLight();
  // Different thresholds for on and off give hysteresis.
  bool lit = screenOn ? (value > LIGHT_OFF_LEVEL) : (value > LIGHT_ON_LEVEL);

  if (lit == screenOn) {
    lastLightChange = millis();       // no change pending
  } else if (millis() - lastLightChange > LIGHT_DEBOUNCE_MS) {
    if (lit) BookOpens();
    else     BookCloses();
  }
}

// ---- Blank button -----------------------------------------------------------

// First click: color the whole screen black and keep it black.
// Second click: stop blanking, so the next incoming frames show the capture.
void ToggleBlank() {
  blankScreen = !blankScreen;
  if (blankScreen) {
    tft.fillRectangle(0, 0, 175, 219, COLOR_BLACK);
  }
}

void checkButton() {
  bool pressed = (digitalRead(BUTTON_PIN) != idleLevel);
  if (pressed != lastPressed && millis() - lastButtonChange > BUTTON_DEBOUNCE_MS) {
    lastButtonChange = millis();
    lastPressed = pressed;
    if (pressed) ToggleBlank();
  }
}

// ----------------------------------------------------------------------------

void drawRow(uint8_t y) {
  // While blanked, rows that still arrive are drawn as black.
  if (blankScreen) memset(rowBuf, 0, sizeof(rowBuf));

#if USE_FAST_PATH
  SPI.beginTransaction(SPISettings(FAST_SPI_HZ, MSBFIRST, SPI_MODE0));
  setRowWindow(y);

  // One source row becomes two screen rows; each pixel is sent twice.
  digitalWrite(TFT_RS, HIGH);
  digitalWrite(TFT_CS, LOW);
  for (uint8_t pass = 0; pass < 2; pass++) {
    for (uint8_t x = 0; x < W; x++) {
      uint8_t hi = rowBuf[2 * x];
      uint8_t lo = rowBuf[2 * x + 1];
      SPI.transfer(hi);
      SPI.transfer(lo);
      SPI.transfer(hi);
      SPI.transfer(lo);
    }
  }
  digitalWrite(TFT_CS, HIGH);
  SPI.endTransaction();
#else
  for (uint8_t x = 0; x < W; x++) {
    uint16_t c = ((uint16_t)rowBuf[2 * x] << 8) | rowBuf[2 * x + 1];
    tft.fillRectangle(2 * x, 2 * y, 2 * x + 1, 2 * y + 1, c);
  }
#endif
}

#if CALIBRATE

void setup() {
  Serial.begin(9600);
}

void loop() {
  Serial.println(readLight());
  delay(200);
}

#else

void setup() {
  pinMode(BUTTON_PIN, BUTTON_MODE);
  delay(50);
  idleLevel = digitalRead(BUTTON_PIN);   // button is not pressed at boot

  Serial.begin(BAUD);
  Serial.setTimeout(200);
  tft.begin();
  pinMode(TFT_LED, OUTPUT);
  tft.setOrientation(0);
  tft.clear();

  // Start in whatever state the light sensor says right now.
  if (readLight() > LIGHT_ON_LEVEL) BookOpens();
  else                              BookCloses();
  lastLightChange = millis();

  Serial.write('R');  // tell the PC we are ready
}

void loop() {
  checkButton();
  checkLight();

  // Wait for a row header (no delay() here: the Uno must answer quickly)
  if (Serial.available() < 1) return;
  if (Serial.read() != HEADER) return;

  // Row number
  uint32_t t0 = millis();
  while (Serial.available() < 1) {
    if (millis() - t0 > 200) return;
  }
  uint8_t y = Serial.read();
  if (y >= H) return;

  // Row pixel data
  size_t n = Serial.readBytes(rowBuf, sizeof(rowBuf));
  if (n != sizeof(rowBuf)) {
    while (Serial.available()) Serial.read();  // resync
    Serial.write('K');
    return;
  }

  if (screenOn) drawRow(y);   // skip drawing while the screen is off
  Serial.write('K');          // ready for the next row
}

#endif