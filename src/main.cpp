#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <HardwareTimer.h>

// =============================================================================
// Hardware Pin Configuration (STM32F103C8T6 Blue Pill — all on the SAME side)
//   OLED I2C1 : PB6 (SCL), PB7 (SDA), 3.3V, GND
//   Inputs    : PB12 (CH1), PB13 (CH2)
//   Button    : PB14 (optional push button to GND, active LOW)
// =============================================================================
static constexpr uint32_t CH1_PIN       = PB12;  // Channel 1 input (0V / 3.3V)
static constexpr uint32_t CH2_PIN       = PB13;  // Channel 2 input (0V / 3.3V)
static constexpr PinName  CH1_PIN_NAME  = PB_12; // Fast-read PinName for ISR
static constexpr PinName  CH2_PIN_NAME  = PB_13; // Fast-read PinName for ISR
static constexpr uint32_t BUTTON_PIN    = PB14;  // Optional HOLD / Timebase button (active LOW)

// =============================================================================
// Software-Only Mock Signal Mode (no jumper wires required)
//   Set to 1 : Display simulated +3.3V <-> -3.3V square wave directly on OLED
//   Set to 0 : Read real hardware inputs on PB12 (CH1) and PB13 (CH2)
// =============================================================================
#define USE_MOCK_SIGNAL 0
static constexpr uint32_t MOCK_HALF_PERIOD_US = 200000UL; // 200 ms per half-cycle (2.5 Hz)

// =============================================================================
// OLED Display Configuration (0.96" 128x64 SSD1306 I2C)
// =============================================================================
static constexpr uint8_t SCREEN_WIDTH      = 128;
static constexpr uint8_t SCREEN_HEIGHT     = 64;
static constexpr uint8_t OLED_ADDR_PRIMARY = 0x3C;
static constexpr uint8_t OLED_ADDR_ALT     = 0x3D;

// Plot geometry (left 25 px reserved for voltage scale labels + axis)
static constexpr int PLOT_X0     = 26;
static constexpr int PLOT_WIDTH  = SCREEN_WIDTH - PLOT_X0; // 102 samples across screen
static constexpr int Y_SEP_LINE  = 10;                     // Header divider line
static constexpr int Y_POS_3V3   = 17;                     // +3.3V trace row
static constexpr int Y_ZERO_V    = 37;                     //  0.0V trace row
static constexpr int Y_NEG_3V3   = 57;                     // -3.3V trace row
static constexpr int PIX_PER_DIV = 20;                     // 20 px per horizontal time division

// Display refresh interval (~30 FPS; independent of sampling timer)
static constexpr uint32_t RENDER_INTERVAL_MS = 33;

// Button timing thresholds
static constexpr uint32_t BTN_DEBOUNCE_MS   = 40;
static constexpr uint32_t BTN_LONG_PRESS_MS = 600;

// =============================================================================
// Timebase Presets (Aligned to 300 ms bit period / 150 ms Manchester half-bit)
// =============================================================================
struct TimebasePreset {
    uint32_t    sampleUs;  // Microseconds per pixel column
    const char *divLabel;  // Time per 20-pixel division shown in header
};

static constexpr TimebasePreset TIMEBASES[] = {
    {  7500UL, "150ms" }, //  7.5 ms/px -> 0.5 bits/div (~2.5 bits on screen, zoomed in)
    { 15000UL, "300ms" }, // 15.0 ms/px -> 1.0 bit/div  (~5.1 bits on screen, default)
    { 30000UL, "600ms" }, // 30.0 ms/px -> 2.0 bits/div (~10.2 bits / >1 byte on screen)
    { 60000UL, " 1.2s" }, // 60.0 ms/px -> 4.0 bits/div (~20.4 bits / ~2.5 bytes on screen)
};
static constexpr size_t NUM_TIMEBASES = sizeof(TIMEBASES) / sizeof(TIMEBASES[0]);

// =============================================================================
// Global State
// =============================================================================
static Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
static HardwareTimer    sampleTimer(TIM2);

static volatile int8_t   waveBuffer[PLOT_WIDTH] = {0}; // Ring buffer: -1 (-3.3V), 0 (0V), +1 (+3.3V)
static volatile int      writeIndex             = 0;
static volatile uint8_t  latestCh1              = 0;
static volatile uint8_t  latestCh2              = 0;
static volatile int8_t   latestDiff             = 0;
static volatile bool     isPaused               = false;
static size_t            timebaseIdx            = 1;   // Default: 15 ms/px (300 ms/div)
static volatile uint32_t activeSampleUs         = TIMEBASES[1].sampleUs;

#if USE_MOCK_SIGNAL
static volatile uint32_t mockElapsedUs = 0;
static volatile bool     mockHighState = true; // true: +3.3V (CH1=H, CH2=L), false: -3.3V (CH1=L, CH2=H)
#endif

static uint32_t lastRenderMs = 0;

// =============================================================================
// Helper Functions
// =============================================================================
static inline int diffToY(int8_t diff)
{
    if (diff > 0) return Y_POS_3V3;
    if (diff < 0) return Y_NEG_3V3;
    return Y_ZERO_V;
}

static uint8_t detectOledAddress()
{
    Wire.beginTransmission(OLED_ADDR_PRIMARY);
    if (Wire.endTransmission() == 0) {
        return OLED_ADDR_PRIMARY;
    }
    Wire.beginTransmission(OLED_ADDR_ALT);
    if (Wire.endTransmission() == 0) {
        return OLED_ADDR_ALT;
    }
    return 0;
}

// =============================================================================
// Hardware-Timed Differential Sampling ISR (TIM2)
// Runs independently of OLED I2C refresh so time axis stays uniform and jitter-free
// =============================================================================
static void onSampleTimer()
{
    int ch1;
    int ch2;

#if USE_MOCK_SIGNAL
    // Software-only alternating +3.3V <-> -3.3V square wave
    ch1 = mockHighState ? 1 : 0;
    ch2 = mockHighState ? 0 : 1;
    mockElapsedUs += activeSampleUs;
    if (mockElapsedUs >= MOCK_HALF_PERIOD_US) {
        mockElapsedUs -= MOCK_HALF_PERIOD_US;
        mockHighState = !mockHighState;
    }
#else
    // Read both digital inputs back-to-back via direct GPIO registers
    ch1 = digitalReadFast(CH1_PIN_NAME);
    ch2 = digitalReadFast(CH2_PIN_NAME);
#endif

    int8_t diff = static_cast<int8_t>(ch1 - ch2);

    if (!isPaused) {
        latestCh1 = static_cast<uint8_t>(ch1);
        latestCh2 = static_cast<uint8_t>(ch2);
        latestDiff = diff;
        waveBuffer[writeIndex] = diff;
        writeIndex = (writeIndex + 1) % PLOT_WIDTH;
    }
}

static void applyTimebase(size_t idx)
{
    timebaseIdx = idx % NUM_TIMEBASES;
    sampleTimer.pause();
    activeSampleUs = TIMEBASES[timebaseIdx].sampleUs;
    sampleTimer.setOverflow(activeSampleUs, MICROSEC_FORMAT);
    sampleTimer.refresh();
    sampleTimer.resume();

    Serial.print("Timebase: ");
    Serial.print(TIMEBASES[timebaseIdx].divLabel);
    Serial.print("/div (");
    Serial.print(activeSampleUs);
    Serial.println(" us/sample)");
}

// =============================================================================
// Optional External Button Handler (PB14 -> GND)
//   Short press       : Toggle RUN / HOLD (freeze waveform on screen)
//   Long press (0.6s) : Cycle horizontal timebase speed
// =============================================================================
static void handleButton()
{
    static bool     lastRaw      = HIGH;
    static bool     debounced    = HIGH;
    static uint32_t lastChangeMs = 0;
    static uint32_t pressStartMs = 0;
    static bool     longHandled  = false;

    bool raw = digitalRead(BUTTON_PIN);
    uint32_t now = millis();

    if (raw != lastRaw) {
        lastRaw = raw;
        lastChangeMs = now;
    }

    if ((now - lastChangeMs) >= BTN_DEBOUNCE_MS && raw != debounced) {
        debounced = raw;
        if (debounced == LOW) {
            pressStartMs = now;
            longHandled = false;
        } else if (!longHandled) {
            // Short press released -> toggle HOLD/RUN
            noInterrupts();
            isPaused = !isPaused;
            bool pausedNow = isPaused;
            interrupts();
            Serial.println(pausedNow ? "State: HOLD" : "State: RUN");
        }
    }

    if (debounced == LOW && !longHandled && (now - pressStartMs) >= BTN_LONG_PRESS_MS) {
        longHandled = true;
        applyTimebase(timebaseIdx + 1);
    }
}

// =============================================================================
// OLED Rendering
// =============================================================================
static void renderOscilloscope()
{
    int8_t  snapshot[PLOT_WIDTH];
    uint8_t ch1Val;
    uint8_t ch2Val;
    int8_t  diffVal;
    bool    paused;

    // Atomically copy the rolling buffer oldest -> newest
    noInterrupts();
    int startIdx = writeIndex;
    for (int i = 0; i < PLOT_WIDTH; i++) {
        snapshot[i] = waveBuffer[(startIdx + i) % PLOT_WIDTH];
    }
    ch1Val  = latestCh1;
    ch2Val  = latestCh2;
    diffVal = latestDiff;
    paused  = isPaused;
    interrupts();

    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setTextWrap(false);

    // --- 1. Top Header Bar (y = 0..9) ---
    display.setCursor(0, 1);
    if (diffVal > 0) {
        display.print("+3.3V");
    } else if (diffVal < 0) {
        display.print("-3.3V");
    } else {
        display.print(" 0.0V");
    }

    char chStr[10];
    snprintf(chStr, sizeof(chStr), "1:%c 2:%c", ch1Val ? 'H' : 'L', ch2Val ? 'H' : 'L');
    display.setCursor(33, 1);
    display.print(chStr);

#if USE_MOCK_SIGNAL
    display.setCursor(77, 1);
    display.print("SIM");
#endif

    if (paused) {
        // Inverted badge for HOLD state
        display.fillRect(96, 0, 32, 9, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
        display.setCursor(100, 1);
        display.print("HOLD");
        display.setTextColor(SSD1306_WHITE);
    } else {
        display.setCursor(98, 1);
        display.print(TIMEBASES[timebaseIdx].divLabel);
    }

    display.drawFastHLine(0, Y_SEP_LINE, SCREEN_WIDTH, SSD1306_WHITE);

    // --- 2. Y-Axis Labels & Ticks (x = 0..25) ---
    display.setCursor(0, Y_POS_3V3 - 3);
    display.print("+3.3");
    display.setCursor(0, Y_ZERO_V - 3);
    display.print(" 0.0");
    display.setCursor(0, Y_NEG_3V3 - 3);
    display.print("-3.3");

    display.drawFastVLine(PLOT_X0 - 1, Y_SEP_LINE + 1, SCREEN_HEIGHT - Y_SEP_LINE - 1, SSD1306_WHITE);
    display.drawPixel(PLOT_X0 - 2, Y_POS_3V3, SSD1306_WHITE);
    display.drawPixel(PLOT_X0 - 2, Y_ZERO_V,  SSD1306_WHITE);
    display.drawPixel(PLOT_X0 - 2, Y_NEG_3V3, SSD1306_WHITE);

    // --- 3. Subtle Graticule Grid ---
    // Dotted 0.0V center reference line
    for (int x = PLOT_X0 + 2; x < SCREEN_WIDTH; x += 4) {
        display.drawPixel(x, Y_ZERO_V, SSD1306_WHITE);
    }
    // Sparse +3.3V / -3.3V level guides
    for (int x = PLOT_X0 + 10; x < SCREEN_WIDTH; x += 10) {
        display.drawPixel(x, Y_POS_3V3, SSD1306_WHITE);
        display.drawPixel(x, Y_NEG_3V3, SSD1306_WHITE);
    }
    // Bottom time-division tick marks (every 20 px)
    for (int x = PLOT_X0 + PIX_PER_DIV; x < SCREEN_WIDTH; x += PIX_PER_DIV) {
        display.drawFastVLine(x, SCREEN_HEIGHT - 2, 2, SSD1306_WHITE);
    }

    // --- 4. Differential Square Wave Trace (CH1 - CH2) ---
    int prevY = diffToY(snapshot[0]);
    for (int i = 0; i < PLOT_WIDTH; i++) {
        int x = PLOT_X0 + i;
        int y = diffToY(snapshot[i]);

        // Bold 2-px horizontal level so trace clearly stands out above the 1-px grid
        display.drawPixel(x, y, SSD1306_WHITE);
        display.drawPixel(x, y - 1, SSD1306_WHITE);

        // Crisp vertical transition edge whenever level changes
        if (i > 0 && y != prevY) {
            int yTop = min(y, prevY) - 1;
            int yBot = max(y, prevY);
            display.drawFastVLine(x, yTop, (yBot - yTop) + 1, SSD1306_WHITE);
        }

        prevY = y;
    }

    display.display();
}

// =============================================================================
// Setup & Main Loop
// =============================================================================
void setup()
{
    Serial.begin(115200);
    delay(100);
    Serial.println("\n=== STM32 Blue Pill Differential Oscilloscope (CH1 - CH2) ===");
    Serial.println("CH1: PB12 | CH2: PB13 | OLED I2C1: SCL=PB6, SDA=PB7 | Button: PB14");

    // Internal pull-downs ensure floating/unplugged inputs read a clean 0V
    pinMode(CH1_PIN, INPUT_PULLDOWN);
    pinMode(CH2_PIN, INPUT_PULLDOWN);
    pinMode(BUTTON_PIN, INPUT_PULLUP);

#if USE_MOCK_SIGNAL
    Serial.println("Mode: SOFTWARE MOCK (+3.3V <-> -3.3V, 2.5 Hz). Set USE_MOCK_SIGNAL to 0 for live PB12/PB13 inputs.");
#else
    Serial.println("Mode: LIVE INPUTS on PB12 (CH1) and PB13 (CH2).");
#endif

    // Initialize hardware I2C1 (PB6 = SCL, PB7 = SDA) at 400 kHz fast mode
    Wire.begin();
    Wire.setClock(400000);

    uint8_t oledAddr = detectOledAddress();
    if (oledAddr == 0) {
        Serial.println("ERROR: No SSD1306 OLED found on I2C1 (0x3C or 0x3D). Check PB6/PB7/3.3V/GND.");
        while (true) {
            delay(1000);
        }
    }
    Serial.print("SSD1306 OLED detected at 0x");
    Serial.println(oledAddr, HEX);

    if (!display.begin(SSD1306_SWITCHCAPVCC, oledAddr)) {
        Serial.println("ERROR: SSD1306 allocation/init failed.");
        while (true) {
            delay(1000);
        }
    }

    // Start hardware-timed periodic sampler on TIM2
    sampleTimer.attachInterrupt(onSampleTimer);
    applyTimebase(timebaseIdx);

    Serial.println("Controls (PB14 -> GND): Short press = HOLD/RUN, Long press = Change timebase");
    renderOscilloscope();
}

void loop()
{
    handleButton();

    uint32_t now = millis();
    if ((now - lastRenderMs) >= RENDER_INTERVAL_MS) {
        lastRenderMs = now;
        renderOscilloscope();
    }
}
