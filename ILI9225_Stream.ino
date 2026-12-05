// ILI9225 video receiver for Arduino Uno
// Receives 88x110 RGB565 frames over serial, shows them doubled to 176x220.
// The screen is on at boot. A button on pin 2 switches it off and on.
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
//   Button: one leg to pin 2, the other leg to GND.

#include <SPI.h>
#include <TFT_22_ILI9225.h>

#define TFT_RST A4
#define TFT_RS  A3
#define TFT_CS  A5
#define TFT_LED A0
#define TFT_BRIGHTNESS 200

// Button on pin 2. The sketch reads the pin once at boot (button not pressed)
// and treats any change from that level as "pressed", so it works whether the
// button pulls the pin to GND or to 5V. Do not hold the button during boot.
// Button between pin 2 and GND: leave BUTTON_MODE as INPUT_PULLUP.
// Button to 5V with its own pull-down resistor: use INPUT instead.
#define BUTTON_PIN 2
#define BUTTON_MODE INPUT_PULLUP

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

bool screenOn = true;          // on at boot
bool lastPressed = false;
bool idleLevel = HIGH;         // pin level when the button is not pressed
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
// depends on what the display did before. Costs well under a millisecond.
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

void setup() {
  pinMode(BUTTON_PIN, BUTTON_MODE);
  delay(50);
  idleLevel = digitalRead(BUTTON_PIN);   // button is not pressed at boot

  Serial.begin(BAUD);
  Serial.setTimeout(200);
  tft.begin();
  pinMode(TFT_LED, OUTPUT);
  digitalWrite(TFT_LED, HIGH);           // screen on at boot
  tft.setOrientation(0);
  tft.clear();
  Serial.write('R');  // tell the PC we are ready
}

// Each press toggles the backlight. The sketch keeps receiving frames while
// the screen is off, so the PC script never times out.
void checkButton() {
  bool pressed = (digitalRead(BUTTON_PIN) != idleLevel);
  if (pressed != lastPressed && millis() - lastButtonChange > 50) {
    lastButtonChange = millis();
    lastPressed = pressed;
    if (pressed) {
      screenOn = !screenOn;
      //digitalWrite(TFT_LED, screenOn ? HIGH : LOW);
      tft.fillRectangle(0, 0, 176, 220, COLOR_BLACK);
    }
  }
}

void drawRow(uint8_t y) {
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

void loop() {
  checkButton();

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