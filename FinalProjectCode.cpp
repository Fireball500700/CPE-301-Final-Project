// Arduino Mega 2560 (ATmega2560, 16 MHz)
// Only application libraries: LiquidCrystal, Servo and HCSR04.
// Arduino IDE automatically includes its board core header for .ino files.
// The only directly called Arduino core helper is pulseIn(), for the sensor.
// The permitted libraries may use them internally.
#include <LiquidCrystal.h>
#include <Servo.h>
#include <HCSR04.h>

// ---------------- Pins and configuration ----------------
const uint8_t SERVO_PIN = 9, TRIG_PIN = 43, ECHO_PIN = 42;
const uint8_t RS = 26, EN = 24, D4 = 27, D5 = 25, D6 = 22, D7 = 23;
// Yellow PH3 (D6), Blue PH4 (D7), Green PH5 (D8), Servo PH6 (D9)
// Button PB4 (D10), Speaker PB6 (D12), Red PB7 (D13)
// Echo PL7 (D42), Trigger PL6 (D43), Pot PF0 (A0).
const char START_MODE = 'A';
const bool ISOLATE_SENSOR_LEDS = true;
const float MIN_SENSE = 2.0f, MAX_SENSE = 400.0f;
Servo servo1;
LiquidCrystal lcd(RS, EN, D4, D5, D6, D7);
UltraSonicDistanceSensor sensor(TRIG_PIN, ECHO_PIN, 400, 30000UL);

const int OFF_ANGLE = 0, SWEEP_MIN = 0, SWEEP_MAX = 180;
const unsigned long SERVO_MOVE_TIME = 1500UL, SERVO_SETTLE_TIME = 200UL;
int lastServoAngle = -1, manualAngle = 0;
bool servoMoving = false, servoSettling = false;
unsigned long servoMoveStart = 0, lastServoStop = 0, servoCommandCount = 0;

const unsigned long SENSOR_INTERVAL = 100UL, ECHO_TIMEOUT_US = 30000UL;
const unsigned int LED_SETTLE_US = 5000;
unsigned long duration = 0;
float libraryDistance = -1.0f, pulseDistance = -1.0f, distance = -1.0f;
bool waitingForRaw = false, sensorHasReading = false, sensorValid = false;
bool sensorFault = false, sensorPaused = false, pairReady = false;
bool startupSensorTest = true;
uint8_t consecutiveInvalid = 0;
unsigned long triggerCount = 0, validReadings = 0, invalidReadings = 0;
bool savedRedLED = false, savedYellowLED = false;

float dThresh = 0.0f;
unsigned int potentiometerReading = 0;
const unsigned int POT_ZERO_DEADBAND = 2, POT_RESTART_LEVEL = 6;
const unsigned long ZERO_CONFIRM_MS = 150UL, RESTART_CONFIRM_MS = 200UL;
bool powerKnown = false;
int pendingPower = -1;
unsigned long powerSince = 0;

const unsigned long ADC_INTERVAL = 25UL, LCD_INTERVAL = 200UL;
const unsigned long REPORT_INTERVAL = 1000UL, BLUE_INTERVAL = 250UL;
const unsigned long DEBOUNCE_INTERVAL = 50UL;
unsigned long lastADCRead = 0, lastSensorRead = 0, lastLCDUpdate = 0;
unsigned long lastReport = 0, lastDebounceTime = 0;
char currentMode = 'B';
bool systemError = false, projectInitialized = false;
bool lastButtonReading = true, stableButtonState = true;
// ON, system error, sensor error, moving, target 180, below threshold,
// secondary sensor, manual request.
volatile bool State[8] = {false, false, false, false, false, false, false, false};
volatile unsigned int currentTicks = 65535;
volatile uint8_t timer_running = 0;
volatile uint32_t systemMilliseconds = 0;
uint8_t customChar[8] = {0, 10, 31, 31, 14, 4, 0, 0};
uint8_t customChar2[8] = {0, 0, 14, 14, 14, 0, 0, 0};
uint8_t clearChar[8] = {0, 0, 0, 0, 0, 0, 0, 0};

// ---------------- Timer2: 1 ms system clock ----------------
// 16 MHz / 64 / (249 + 1) = 1000 Hz.
// Timer0 timebase stays untouched for the three permitted libraries.
void setupSystemClock() {
    uint8_t oldSREG = SREG;
    cli();
    TCCR2B = 0;
    TIMSK2 = 0;
    TCCR2A = (1 << WGM21);
    TCNT2 = 0;
    OCR2A = 249;
    TIFR2 = (1 << OCF2A);
    systemMilliseconds = 0;
    TIMSK2 = (1 << OCIE2A);
    TCCR2B = (1 << CS22);
    SREG = oldSREG;
}
ISR(TIMER2_COMPA_vect) { ++systemMilliseconds; }
uint32_t systemMillis() {
    uint8_t oldSREG = SREG;
    cli();
    uint32_t result = systemMilliseconds;
    SREG = oldSREG;
    return result;
}

// ---------------- Timer3: free-running 0.5 us clock ----------------
// Prescaler 8: 2 MHz. Wraps every 32.768 ms. All individual
// timing windows must be shorter than one wrap.
void setupMicroTimer() {
    TCCR3B = 0;
    TIMSK3 = 0;
    TCCR3A = 0;
    TCCR3C = 0;
    TCNT3 = 0;
    TIFR3 = (1 << TOV3);
    TCCR3B = (1 << CS31);
}
uint16_t elapsedTicks(uint16_t start) {
    return (uint16_t)(TCNT3 - start);
}
void my_delay_us(unsigned long us) {
    while (us) {
        uint16_t chunk = us > 30000UL ? 30000U : (uint16_t)us;
        uint16_t ticks = (uint16_t)(chunk * 2UL);
        uint16_t start = TCNT3;
        while (elapsedTicks(start) < ticks) { }
        us -= chunk;
    }
}
void my_delay(unsigned long ms) {
    // Chunked to avoid multiplication overflow and Timer3 wrap.
    while (ms) {
        uint16_t chunk = ms > 30UL ? 30U : (uint16_t)ms;
        my_delay_us((unsigned long)chunk * 1000UL);
        ms -= chunk;
    }
}

// ---------------- Small formatting helpers (no libc calls) ----------------
int clampAngle(int angle) {
    if (angle < 0) return 0;
    if (angle > 180) return 180;
    return angle;
}
// Comparisons also reject NaN and infinity; bounded for display conversion.
bool displayable(float x) { return x >= -1000000.0f && x <= 1000000.0f; }
float absoluteFloat(float x) { return x < 0.0f ? -x : x; }
char* appendText(char* dest, const char* src) {
    while (*src) *dest++ = *src++;
    *dest = '\0';
    return dest;
}
char* appendUnsigned(char* dest, unsigned long number) {
    char reverse[10];
    uint8_t n = 0;
    do {
        reverse[n++] = '0' + number % 10UL;
        number /= 10UL;
    } while (number);
    while (n) *dest++ = reverse[--n];
    *dest = '\0';
    return dest;
}
char* appendSigned(char* dest, int number) {
    long value = number;
    if (value < 0) { *dest++ = '-'; value = -value; }
    return appendUnsigned(dest, (unsigned long)value);
}
char* appendFloat(char* dest, float number) {
    if (!displayable(number)) return appendText(dest, "INVALID");
    if (number < 0.0f) { *dest++ = '-'; number = -number; }
    unsigned long scaled = (unsigned long)(number * 100.0f + 0.5f);
    dest = appendUnsigned(dest, scaled / 100UL);
    *dest++ = '.';
    *dest++ = '0' + (scaled / 10UL) % 10UL;
    *dest++ = '0' + scaled % 10UL;
    *dest = '\0';
    return dest;
}
bool textEqual(const char* a, const char* b) {
    while (*a && *a == *b) { ++a; ++b; }
    return *a == *b;
}

// ---------------- UART0: direct register polling, 9600 baud ----------------
bool uartHasTransmitted = false;
void U0init(unsigned long baud) {
    UCSR0B = 0;
    UCSR0A = 0; // normal speed, no double-speed mode
    UBRR0 = (uint16_t)((16000000UL / (16UL * baud)) - 1UL);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00); // 8N1
    UCSR0B = (1 << RXEN0) | (1 << TXEN0);
    uartHasTransmitted = false;
}
void U0putchar(uint8_t data) {
    uint32_t start = systemMillis();
    while (!(UCSR0A & (1 << UDRE0))) {
        if (systemMillis() - start >= 5UL) return;
    }
    uint8_t oldSREG = SREG;
    cli();
    UDR0 = data;
    UCSR0A = (1 << TXC0); // clear TX complete (write-one-to-clear)
    SREG = oldSREG;
    uartHasTransmitted = true;
}
void U0print(const char* text) { while (*text) U0putchar(*text++); }
void U0putword(const char* text) { U0print(text); U0putchar('\r'); U0putchar('\n'); }
bool U0kbhit() { return (UCSR0A & (1 << RXC0)) != 0; }
uint8_t U0getchar() { return UDR0; }
void printNumber(unsigned long number) { char buf[16]; appendUnsigned(buf, number); U0print(buf); }
void printSignedNumber(int number) { char buf[16]; appendSigned(buf, number); U0print(buf); }
void printFloat(float number) { char buf[24]; appendFloat(buf, number); U0print(buf); }
void flushUART() {
    if (!uartHasTransmitted) return;
    uint32_t start = systemMillis();
    while (!(UCSR0A & (1 << TXC0))) {
        if (systemMillis() - start >= 5UL) break;
    }
}

// ---------------- ADC: A0 / ADC0 ----------------
void adc_init() {
    DDRF &= ~(1 << PF0);
    PORTF &= ~(1 << PF0);
    DIDR0 |= (1 << ADC0D);
    ADMUX = (1 << REFS0); // AVcc reference, right adjusted, ADC0
    ADCSRB = 0;
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
}
unsigned int adc_read(uint8_t channel) {
    if (channel > 15) return 0;
    ADMUX = (1 << REFS0) | (channel & 0x07);
    if (channel & 0x08) ADCSRB |= (1 << MUX5);
    else ADCSRB &= ~(1 << MUX5);
    ADCSRA |= (1 << ADSC);
    uint16_t start = TCNT3;
    while (ADCSRA & (1 << ADSC)) {
        if (elapsedTicks(start) >= 4000U) {
            systemError = true;
            State[1] = true;
            return potentiometerReading;
        }
    }
    return ADC & 0x03FF;
}
unsigned int readPotentiometer() {
    adc_init();
    unsigned int value = adc_read(0);
    ADCSRA &= ~(1 << ADEN);
    return value;
}

// ---------------- Timer1: speaker; Timer5: servo ----------------
void setup_timer_regs() {
    TIMSK1 = 0;
    TCCR1A = 0; TCCR1B = 0; TCCR1C = 0;
    TCNT1 = 0; TIFR1 = (1 << TOV1);
    timer_running = 0;
    // Do not reset Timer2 or Timer3: they are already running.
    TIMSK5 &= ~(1 << OCIE5A);
    TCCR5B = 0;
    TIFR5 = (1 << OCF5A);
}
void stopSpeaker() {
    uint8_t oldSREG = SREG;
    cli();
    TCCR1B = 0;
    TIMSK1 &= ~(1 << TOIE1);
    TIFR1 = (1 << TOV1);
    timer_running = 0;
    PORTB &= ~(1 << PB6);
    SREG = oldSREG;
}
void my_speaker(unsigned int freq) {
    if (!freq || !State[0] || systemError) { stopSpeaker(); return; }
    unsigned long ticks = 1000000UL / freq;
    if (!ticks || ticks > 65535UL) return;
    uint8_t oldSREG = SREG;
    cli();
    TCCR1B = 0;
    currentTicks = (unsigned int)ticks;
    TCNT1 = (uint16_t)(65536UL - ticks);
    TIFR1 = (1 << TOV1);
    TIMSK1 |= (1 << TOIE1);
    timer_running = 1;
    TCCR1B = (1 << CS11);
    SREG = oldSREG;
}
ISR(TIMER1_OVF_vect) {
    if (timer_running) {
        TCNT1 = (uint16_t)(65536UL - currentTicks);
        PINB = (1 << PB6); // AVR hardware toggles just PB6
    }
}

// ---------------- LED GPIO ----------------
void setupLEDs() {
    TCCR4A &= ~((1 << COM4A1) | (1 << COM4A0) |
                (1 << COM4B1) | (1 << COM4B0) |
                (1 << COM4C1) | (1 << COM4C0));
    // Disable hardware output compare overrides for red D13 as well.
    TCCR0A &= ~((1 << COM0A1) | (1 << COM0A0));
    TCCR1A &= ~((1 << COM1C1) | (1 << COM1C0));
    DDRH |= (1 << PH3) | (1 << PH4) | (1 << PH5);
    DDRB |= (1 << PB7);
    PORTH &= ~((1 << PH3) | (1 << PH4) | (1 << PH5));
    PORTB &= ~(1 << PB7);
}
void setLEDs(bool red, bool yellow, bool blue) {
    static int previousMask = -1;
    int mask = (red ? 1 : 0) | (yellow ? 2 : 0) | (blue ? 4 : 0);
    if (mask == previousMask) return;
    previousMask = mask;
    uint8_t oldSREG = SREG;
    cli();
    PORTH &= ~(1 << PH5); // green disabled, as in supplied working sketch
    if (red) PORTB |= (1 << PB7); else PORTB &= ~(1 << PB7);
    if (yellow) PORTH |= (1 << PH3); else PORTH &= ~(1 << PH3);
    if (blue) PORTH |= (1 << PH4); else PORTH &= ~(1 << PH4);
    SREG = oldSREG;
}
void updateLEDs() {
    if (!projectInitialized) return;
    if (currentMode == 'B') { setLEDs(false, false, false); return; }
    if (systemError || !State[0]) { setLEDs(true, false, false); return; }
    bool blueFlash = sensorFault && ((systemMillis() / BLUE_INTERVAL) % 2);
    setLEDs(false, true, blueFlash);
}
void prepareSensor() {
    if (!ISOLATE_SENSOR_LEDS) return;
    uint8_t oldSREG = SREG;
    cli();
    savedRedLED = (PORTB & (1 << PB7)) != 0;
    savedYellowLED = (PORTH & (1 << PH3)) != 0;
    PORTB &= ~(1 << PB7);
    PORTH &= ~(1 << PH3);
    SREG = oldSREG;
    my_delay_us(LED_SETTLE_US);
}
void restoreSensorLEDs() {
    if (!ISOLATE_SENSOR_LEDS) return;
    uint8_t oldSREG = SREG;
    cli();
    if (savedRedLED) PORTB |= (1 << PB7); else PORTB &= ~(1 << PB7);
    if (savedYellowLED) PORTH |= (1 << PH3); else PORTH &= ~(1 << PH3);
    SREG = oldSREG;
}

// ---------------- Ultrasonic sensor ----------------
void setupUltrasonic() {
    PORTL &= ~((1 << PL6) | (1 << PL7));
    DDRL |= (1 << PL6);
    DDRL &= ~(1 << PL7);
    lastSensorRead = systemMillis();
}
bool echoHigh() { return (PINL & (1 << PL7)) != 0; }
// Raw comparison reading: direct GPIO trigger and hardware timer delays.
// pulseIn() is permitted for the ultrasonic sensor echo measurement.
float readSensor() {
    PORTL &= ~(1 << PL6);
    my_delay_us(2);
    PORTL |= (1 << PL6);
    my_delay_us(10);
    PORTL &= ~(1 << PL6);

    duration = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);

    if (duration == 0) return -1.0f;
    return duration * 0.0343f / 2.0f;
}
bool validDistance(float measured) {
    return measured >= MIN_SENSE && measured <= MAX_SENSE;
}
void processSensorPair() {
    sensorHasReading = true;
    sensorPaused = false;
    pairReady = true; // invalid readings do not stop sweep
    bool libraryValid = validDistance(libraryDistance);
    bool rawValid = validDistance(pulseDistance);
    if (rawValid) distance = pulseDistance;
    else if (libraryValid) distance = libraryDistance;
    else if (displayable(pulseDistance) && pulseDistance > 0.0f) distance = pulseDistance;
    else distance = libraryDistance;
    float tolerance = pulseDistance * 0.15f;
    if (tolerance < 3.0f) tolerance = 3.0f;
    sensorValid = libraryValid && rawValid && absoluteFloat(libraryDistance - pulseDistance) <= tolerance;
    if (sensorValid) {
        ++validReadings;
        consecutiveInvalid = 0;
        sensorFault = false;
        State[2] = false;
    } else {
        ++invalidReadings;
        if (consecutiveInvalid < 255) ++consecutiveInvalid;
        if (consecutiveInvalid >= 3) { sensorFault = true; State[2] = true; }
    }
    State[5] = State[0] && sensorValid && distance < dThresh;
}
void beginSensorPair() {
    flushUART();
    ADCSRA &= ~(1 << ADEN);
    if (projectInitialized) {
        stopSpeaker();
        TIMSK5 &= ~(1 << OCIE5A);
    }
    prepareSensor();
    libraryDistance = sensor.measureDistanceCm(); // permitted library
    restoreSensorLEDs();
    ++triggerCount;
    waitingForRaw = true;
    lastSensorRead = systemMillis();
}
void completeSensorPair() {
    prepareSensor();
    pulseDistance = readSensor();
    restoreSensorLEDs();
    ++triggerCount;
    waitingForRaw = false;
    lastSensorRead = systemMillis();
    processSensorPair();
}

// ---------------- Servo and door ----------------
bool servoMode() { return currentMode == 'A' || currentMode == 'M'; }
void detachServo() {
    uint8_t oldSREG = SREG;
    cli();
    if (servo1.attached()) servo1.detach();
    TIMSK5 &= ~(1 << OCIE5A);
    TCCR5B = 0;
    TIFR5 = (1 << OCF5A);
    DDRH |= (1 << PH6);
    PORTH &= ~(1 << PH6);
    SREG = oldSREG;
    servoMoving = false;
    State[3] = false;
    servoSettling = true;
    lastServoStop = systemMillis();
}
bool commandServo(int angle, bool force) {
    if (systemError || !servoMode() || !powerKnown) return false;
    angle = clampAngle(angle);
    if (!State[0] && angle != OFF_ANGLE) return false;
    if (servoMoving && lastServoAngle == angle) return true;
    if (lastServoAngle == angle && !force) return true;
    stopSpeaker();
    // Servo library handles its own interrupt protection.
    if (!servo1.attached()) servo1.attach(SERVO_PIN);
    if (servo1.attached()) servo1.write(angle);
    if (!servo1.attached()) {
        systemError = true;
        State[1] = true;
        U0putword("SERVO ATTACH ERROR");
        return false;
    }
    lastServoAngle = angle;
    ++servoCommandCount;
    servoMoving = true;
    servoSettling = false;
    State[3] = true;
    State[4] = angle == SWEEP_MAX;
    servoMoveStart = systemMillis();
    waitingForRaw = false;
    pairReady = false;
    sensorPaused = true;
    U0print("Servo command: "); printSignedNumber(angle); U0putword(" degrees");
    return true;
}
void updateServoMovement() {
    if (!servoMoving || systemMillis() - servoMoveStart < SERVO_MOVE_TIME) return;
    detachServo();
    pairReady = false;
    sensorPaused = true;
    lastSensorRead = systemMillis();
    U0putword("SERVO DETACHED");
    if (!State[0] && lastServoAngle == OFF_ANGLE) {
        U0putword("OFF POSITION COMPLETE"); U0putword("SWEEP STOPPED");
    }
}
void updateServoSettling() {
    if (servoSettling && systemMillis() - lastServoStop >= SERVO_SETTLE_TIME)
        servoSettling = false;
}
void shutdownSystem() {
    State[0] = false; State[7] = false; dThresh = 0.0f;
    stopSpeaker();
    U0putword("SYSTEM OFF"); U0putword("RETURNING TO 0 DEGREES");
}
void restartSystem() {
    State[0] = true;
    U0putword("SYSTEM ON"); U0putword("AUTOMATIC SWEEP ENABLED");
}
void readThreshold() {
    if (currentMode == 'B' || systemError || waitingForRaw) return;
    if (systemMillis() - lastADCRead < ADC_INTERVAL) return;
    lastADCRead = systemMillis();
    potentiometerReading = readPotentiometer();
    if (systemError) return;
    bool requestedOn = (powerKnown && State[0]) ?
        potentiometerReading > POT_ZERO_DEADBAND : potentiometerReading >= POT_RESTART_LEVEL;
    float measuredThreshold = potentiometerReading * MAX_SENSE / 1023.0f;
    if (powerKnown && requestedOn == State[0]) {
        pendingPower = -1;
        dThresh = State[0] ? measuredThreshold : 0.0f;
        return;
    }
    int requestedState = requestedOn ? 1 : 0;
    if (pendingPower != requestedState) {
        pendingPower = requestedState;
        powerSince = systemMillis();
        return;
    }
    unsigned long confirmationTime = requestedOn ? RESTART_CONFIRM_MS : ZERO_CONFIRM_MS;
    if (systemMillis() - powerSince < confirmationTime) return;
    powerKnown = true;
    pendingPower = -1;
    if (requestedOn) { dThresh = measuredThreshold; restartSystem(); }
    else shutdownSystem();
}
void controlDoor() {
    if (!servoMode() || !powerKnown || systemError) return;
    if (!State[0]) {
        if (lastServoAngle != OFF_ANGLE) commandServo(OFF_ANGLE, false);
        return;
    }
    if (pendingPower == 0 || currentMode != 'A') return;
    if (servoMoving || servoSettling || servo1.attached() || !pairReady) return;
    if (lastServoAngle < 0) commandServo(SWEEP_MIN, false);
    else if (lastServoAngle == SWEEP_MIN) commandServo(SWEEP_MAX, false);
    else commandServo(SWEEP_MIN, false);
}
void checkButton() {
    if (!servoMode() || !State[0] || systemError || pendingPower == 0) return;
    bool reading = (PINB & (1 << PB4)) != 0;
    unsigned long now = systemMillis();
    if (reading != lastButtonReading) lastDebounceTime = now;
    lastButtonReading = reading;
    if (now - lastDebounceTime >= DEBOUNCE_INTERVAL && reading != stableButtonState) {
        stableButtonState = reading;
        if (!stableButtonState && currentMode == 'M') {
            manualAngle = lastServoAngle == SWEEP_MIN ? SWEEP_MAX : SWEEP_MIN;
            commandServo(manualAngle, false);
        }
    }
}

// ---------------- Initialization and diagnostic modes ----------------
void initializeProject() {
    if (projectInitialized) return;
    setup_timer_regs();
    setupLEDs();
    DDRB &= ~(1 << PB4); PORTB |= (1 << PB4);
    DDRB |= (1 << PB6); PORTB &= ~(1 << PB6);
    ADCSRA &= ~(1 << ADEN);
    lastButtonReading = (PINB & (1 << PB4)) != 0;
    stableButtonState = lastButtonReading;
    projectInitialized = true;
}
void setMode(char newMode) {
    if (newMode != 'A' && newMode != 'B' && newMode != 'T' && newMode != 'M') return;
    bool wasServoMode = servoMode();
    currentMode = newMode;
    if (newMode == 'B' || newMode == 'T') {
        if (servo1.attached()) detachServo();
        lastServoAngle = -1;
        State[0] = false; State[4] = false;
        dThresh = 0.0f; powerKnown = false; pendingPower = -1;
        stopSpeaker(); ADCSRA &= ~(1 << ADEN);
    } else if (!wasServoMode) {
        powerKnown = false; pendingPower = -1;
        State[0] = false; dThresh = 0.0f;
    }
    State[7] = false;
    waitingForRaw = false; pairReady = false;
    consecutiveInvalid = 0; sensorFault = false; State[2] = false;
    U0print("MODE: "); U0putchar(currentMode); U0putword("");
    updateLEDs();
}
void checkSerialCommands() {
    if (!U0kbhit()) return;
    char command = (char)U0getchar();
    if (command >= 'a' && command <= 'z') command -= 32;
    if (command == '\r' || command == '\n') return;
    if (command == 'P') {
        U0putword("SWEEP MIN: 0"); U0putword("SWEEP MAX: 180");
        U0putword("OFF ANGLE: 0"); U0putword("LED ISOLATION ENABLED");
        return;
    }
    if (servoMode() && powerKnown && !State[0] && (command == 'B' || command == 'T')) {
        U0putword("SYSTEM OFF - POSITION LOCKED"); return;
    }
    if (command == 'A' || command == 'B' || command == 'T' || command == 'M') {
        if (command != currentMode) setMode(command);
        return;
    }
    if (currentMode != 'M' || !powerKnown || !State[0] || systemError || pendingPower == 0) return;
    if (command == 'O') { manualAngle = 180; commandServo(manualAngle, false); return; }
    if (command == 'C') { manualAngle = 0; commandServo(manualAngle, false); return; }
    if ((command == '+' || command == '-') && !servoMoving) {
        manualAngle = clampAngle(manualAngle + (command == '+' ? 5 : -5));
        commandServo(manualAngle, false);
    }
}

// ---------------- LCD: permitted LiquidCrystal library ----------------
void printLCDLine(uint8_t row, const char* text) {
    lcd.setCursor(0, row);
    bool ended = false;
    for (uint8_t i = 0; i < 16; ++i) {
        if (!ended && text[i] == '\0') ended = true;
        lcd.write((uint8_t)(ended ? ' ' : text[i]));
    }
}
void updateLCD() {
    char line1[32], line2[32];
    static char previousLine1[32] = "", previousLine2[32] = "";
    if (currentMode == 'B') {
        if (libraryDistance > 0 && displayable(libraryDistance))
            appendText(appendFloat(appendText(line1, "Lib: "), libraryDistance), " cm");
        else appendText(line1, "Lib: NO ECHO");
        if (pulseDistance > 0 && displayable(pulseDistance))
            appendText(appendFloat(appendText(line2, "Raw: "), pulseDistance), " cm");
        else appendText(line2, "Raw: NO ECHO");
    } else {
        if (!sensorHasReading || !displayable(distance) || distance <= 0.0f)
            appendText(line1, "Dist: NO ECHO");
        else if (distance < MIN_SENSE)
            appendText(appendFloat(appendText(line1, "D:"), distance), "cm SHORT");
        else if (sensorPaused || servoMoving || servoSettling)
            appendText(appendFloat(appendText(line1, "D:"), distance), "cm HOLD");
        else if (!sensorValid)
            appendText(appendFloat(appendText(line1, "D:"), distance), "cm CHECK");
        else appendText(appendFloat(appendText(line1, "Dist: "), distance), " cm");
        if (systemError) appendText(line2, "SYSTEM ERROR");
        else if (!powerKnown) appendText(line2, "Th: WAITING");
        else if (!State[0]) appendText(line2, "Th: 0.00cm OFF");
        else appendText(appendFloat(appendText(line2, "Th: "), dThresh), " cm");
    }
    if (!textEqual(previousLine1, line1)) {
        printLCDLine(0, line1); appendText(previousLine1, line1);
    }
    if (!textEqual(previousLine2, line2)) {
        printLCDLine(1, line2); appendText(previousLine2, line2);
    }
}

// ---------------- Serial diagnostics: direct UART ----------------
void reportReading() {
    U0putword("----------------------");
    U0print("Mode: "); U0putchar(currentMode); U0putword("");
    U0print("LED isolation: "); U0putword(ISOLATE_SENSOR_LEDS ? "ENABLED" : "DISABLED");
    U0print("Library distance: "); printFloat(libraryDistance); U0putword(" cm");
    U0print("PulseIn distance: "); printFloat(pulseDistance); U0putword(" cm");
    U0print("Echo duration: "); printNumber(duration); U0putword(" us");
    U0print("Threshold: "); printFloat(dThresh); U0putword(" cm");
    U0print("ADC: "); printNumber(potentiometerReading); U0putword("");
    U0print("Sensor: ");
    U0putword(sensorPaused ? "PAUSED" : (sensorValid ? "VALID" : "CHECK READING"));
    U0print("Red LED: "); U0putword((PORTB & (1 << PB7)) ? "ON" : "OFF");
    U0print("Yellow LED: "); U0putword((PORTH & (1 << PH3)) ? "ON" : "OFF");
    U0print("Blue LED: "); U0putword((PORTH & (1 << PH4)) ? "ON" : "OFF");
    U0print("Servo target: "); printSignedNumber(lastServoAngle); U0putword(" degrees");
    U0print("Servo: "); U0putword(servo1.attached() ? "ATTACHED" : "DETACHED");
    U0print("Servo writes: "); printNumber(servoCommandCount); U0putword("");
    U0print("Timer5 interrupt: "); U0putword((TIMSK5 & (1 << OCIE5A)) ? "ENABLED" : "DISABLED");
    U0print("Valid/invalid pairs: "); printNumber(validReadings); U0putchar('/'); printNumber(invalidReadings); U0putword("");
    U0print("Trigger count: "); printNumber(triggerCount); U0putword("");
    U0print("Echo idle: "); printNumber(echoHigh() ? 1UL : 0UL); U0putword("");
    U0print("System: "); U0putword(State[0] ? "ON" : "OFF");
    U0print("Sweep: "); U0putword(State[0] && currentMode == 'A' ? "ACTIVE" : "STOPPED");
    U0print("States: ");
    for (uint8_t i = 0; i < 8; ++i) { U0putchar(State[i] ? '1' : '0'); U0putchar(' '); }
    U0putword("");
}

// ---------------- Arduino entry points ----------------
void setup() {
    setupSystemClock();
    setupMicroTimer();
    U0init(9600);
    setupUltrasonic();
    DDRH |= (1 << PH6); PORTH &= ~(1 << PH6);
    lcd.begin(16, 2);
    lcd.createChar(0, clearChar);
    lcd.createChar(1, customChar);
    lcd.createChar(2, customChar2);
    lcd.clear(); lcd.print("Sensor Tester");
    U0putword("INITIAL SENSOR TEST");
    U0putword("RED/YELLOW LED ISOLATION");
    lastSensorRead = systemMillis();
}
void loop() {
    if (waitingForRaw) {
        if (systemMillis() - lastSensorRead >= SENSOR_INTERVAL) {
            completeSensorPair();
            if (startupSensorTest) {
                U0putword("INITIAL SENSOR RESULT");
                reportReading(); updateLCD(); flushUART();
                startupSensorTest = false;
                initializeProject(); setMode(START_MODE); pairReady = true;
                U0putword("SYSTEM READY"); U0putword("LED ISOLATION ACTIVE");
                U0putword("ON: SWEEP 0 TO 180"); U0putword("OFF: RETURN TO 0");
                U0putword("A = AUTOMATIC"); U0putword("B = BASELINE SENSOR");
                U0putword("T = SENSOR AND ADC"); U0putword("M = MANUAL SERVO");
                lastReport = systemMillis(); lastSensorRead = systemMillis();
            }
            updateLCD();
        }
        return;
    }
    if (startupSensorTest) {
        if (systemMillis() - lastSensorRead >= SENSOR_INTERVAL) beginSensorPair();
        return;
    }
    updateServoMovement(); updateServoSettling(); readThreshold(); checkSerialCommands();
    if (systemError) {
        State[0] = false; State[1] = true;
        if (servo1.attached()) detachServo();
        stopSpeaker(); updateLEDs(); updateLCD();
        return;
    }
    controlDoor(); checkButton(); updateLEDs();
    if (systemMillis() - lastLCDUpdate >= LCD_INTERVAL) {
        lastLCDUpdate = systemMillis(); updateLCD();
    }
    if (systemMillis() - lastReport >= REPORT_INTERVAL) {
        lastReport = systemMillis(); reportReading();
    }
    if (!servoMoving && !servo1.attached() && !servoSettling) {
        if (systemMillis() - lastSensorRead >= SENSOR_INTERVAL) beginSensorPair();
    } else sensorPaused = true;
}
