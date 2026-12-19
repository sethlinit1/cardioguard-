#include <Arduino.h>  // Arduino functions for pins, timing and serial data
#include <util/atomic.h>  // Protect shared data while interrupts are briefly paused
#include <SPI.h>
#include <Adafruit_GFX.h>  // Drawing and text functions for the TFT screen
#include <avr/pgmspace.h>  // Read fixed text from flash to save the Uno's working memory

const uint16_t CG_BLACK = 0x0000;  // Screen colours use 5 bits for red, 6 for green and 5 for blue
const uint16_t CG_WHITE = 0xFFFF;
const uint16_t CG_RED = 0xF800;
const uint16_t CG_GREEN = 0x07E0;
const uint16_t CG_YELLOW = 0xFFE0;
const uint16_t CG_ORANGE = 0xFD20;
const uint16_t CG_CYAN = 0x07FF;
const uint16_t CG_DARKGREY = 0x7BEF;
const uint16_t CG_LIGHTGREY = 0xC618;

#define GSM_TERMINAL 0  // 0 disables manual modem commands
#define CG_NOINLINE __attribute__((noinline))  // Keep this function separate when compiling to limit code size

#define FAST_TEST_TIMERS 0  // 0 uses normal SMS delays, 1 uses the shorter test delays

#define BALANCE_AUTO_CHECK 1  // Check the SIM balance automatically

#define BALANCE_USSD "*550#"  // USSD code for the balance enquiry

#if GSM_TERMINAL  // Open the USB serial port only for manual modem commands
  #define DBG_BEGIN() Serial.begin(115200)
#else
  #define DBG_BEGIN() ((void)0)
#endif
#define TFT_SDI 12  // Display data
#define TFT_SCK 13  // Display clock
#define TFT_CS   9  // Chip select
#define TFT_DC   11  // Select data or commands
#define TFT_RST  10  // Display reset

const int ECG_PIN    = A5;  // AD8232 analogue output
const int LO_PLUS    = 3;  // Positive lead detection
const int LO_MINUS   = 4;  // Negative lead detection
const int BUZZER_PIN = 6;  // Passive buzzer
const byte JOY_X = A1, JOY_Y = A0, JOY_SW = 7;  // Joystick axes and centre switch
const byte START_STOP_BUTTON = 0, BT_STATE_PIN = A4;  // D0 for start/stop and A4 for Bluetooth status
const bool JOY_REVERSE_X = false, JOY_REVERSE_Y = false;  // Reverse an axis if the joystick is mounted the other way round
const int JOY_LOW = 350, JOY_HIGH = 674;  // Thresholds for joystick movement
const int JOY_NEUTRAL_LOW = 375, JOY_NEUTRAL_HIGH = 649;  // Centre range for the next movement
#define BT_CONNECTED_LEVEL HIGH  // A HIGH signal on A4 means the Bluetooth module reports a connection
#define USE_BT_STATE_PIN 1  // 1 reads STATE on A4, 0 uses Python dashboard messages

template<uint8_t RxPin, uint8_t TxPin>  // Give each serial port its own receive and transmit pins
class TimedSerial : public Print {  // Timer1 moves bits for both the Bluetooth and GSM modules
public:
  void begin() {  // Set up the pins before sending or receiving bytes
    pinMode(RxPin, INPUT_PULLUP);
    digitalWrite(TxPin, HIGH);  // A serial line stays HIGH between messages
    pinMode(TxPin, OUTPUT);
    input = portInputRegister(digitalPinToPort(RxPin));  // Save the input register address for fast pin reads
    output = portOutputRegister(digitalPinToPort(TxPin));
    rxMask = digitalPinToBitMask(RxPin);
    txMask = digitalPinToBitMask(TxPin);
    listen();
  }

  void listen() {  // Start receiving with an empty input queue
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      rxTail = rxHead;  // Skip any bytes left over from the previous exchange
      rxPhase = 0;
      listening = true;
    }
  }

  void stopListening() {  // Stop reading incoming bits while leaving transmission available
    listening = false;
  }

  uint8_t txFree() const { return (txTail-txHead-1)&15; }  // Count free positions in the circular transmit queue
  uint8_t available() const { return (rxHead - rxTail) & 63; }  // Count received bytes waiting for the main loop

  int read() {
    if (rxHead == rxTail) return -1;  // Return -1 when no byte is available
    uint8_t value = rxBuffer[rxTail];
    rxTail = (rxTail + 1) & 63;  // Wrap the read position back to zero after slot 63
    return value;
  }

  size_t write(uint8_t value) override {  // Queue one byte for Timer1 to transmit
    uint8_t next = (txHead + 1) & 15;
    while (next == txTail) {  }  // Wait for space in the transmit buffer
    txBuffer[txHead] = value;
    txHead = next;
    return 1;
  }

  void tick() {  // Run once per timer tick, three ticks per serial bit
    if (listening) receiveBit((*input & rxMask) != 0);  // Read the input pin only when reception is enabled
    if (txWait) {
      --txWait;
      return;
    }
    if (!txBits) {
      if (txTail == txHead) return;  // Nothing is waiting to be sent
      txFrame = (uint16_t(txBuffer[txTail]) << 1) | 0x200;  // Add a LOW start bit and a HIGH stop bit around the eight data bits
      txTail = (txTail + 1) & 15;
      txBits = 10;  // Send ten bits for each byte
    }
    if (txFrame & 1) *output |= txMask;
    else *output &= uint8_t(~txMask);
    txFrame >>= 1;  // Move the next bit into the lowest position
    --txBits;
    txWait = 2;  // Hold this bit for two more timer ticks
  }

private:
  void receiveBit(bool high) {  // Rebuild one incoming byte from the voltage levels on RX
    if (rxPhase == 0) {
      if (!high) { rxPhase = 1; rxWait = 1; }  // A LOW level may be the start of a new byte
      return;
    }
    if (--rxWait) return;
    rxWait = 3;  // Sample the next bit three timer ticks later
    if (rxPhase == 1) {
      rxPhase = high ? 0 : 2;  // Reject a short pulse if the line has already returned HIGH
      rxByte = 0;
    } else if (rxPhase <= 9) {
      rxByte = (rxByte >> 1) | (high ? 0x80 : 0);  // Insert each received bit as the earlier bits move right
      ++rxPhase;
    } else {
      uint8_t next = (rxHead + 1) & 63;
      if (high && next != rxTail) {  // Save the byte only with a HIGH stop bit and room in the queue
        rxBuffer[rxHead] = rxByte;
        rxHead = next;
      }
      rxPhase = 0;  // Wait for the start of the next byte
    }
  }

  volatile uint8_t *input, *output;
  uint8_t rxMask, txMask, rxWait, rxByte, txWait, txBits;
  uint16_t txFrame;
  volatile bool listening;
  volatile uint8_t rxPhase, rxHead, rxTail, txHead, txTail;
  volatile uint8_t rxBuffer[64], txBuffer[16];  // Separate queues let the main loop and timer exchange data
};

TimedSerial<5, 8> HM10;  // Arduino RX on D5 and TX on D8
TimedSerial<A2, A3> sim;  // Arduino RX on A2 and TX on A3

#if F_CPU != 16000000UL  // The serial and ECG timing calculations assume a 16 MHz clock
#error This sketch requires a 16 MHz Uno
#endif
volatile byte ticksLeft=115, adcHead=0, adcTail=0;  // Head marks where to store a sample, tail marks the next one to send
volatile bool samplingOn=false, joyBusy=false, adcGap=false;  // Track sampling, joystick use of the converter and missed ECG readings
volatile uint16_t ecgRing[32];                     // Buffer ECG samples before transmission
ISR(ADC_vect) {                                   // Read each completed ADC conversion
  uint16_t sample=ADC;                            // Read the 10-bit value from the analogue-to-digital converter
  ADCSRA &= ~_BV(ADIE);                         // Disable this interrupt until the next scheduled ECG conversion
  sample |= ((uint16_t)(PIND & 0x18)) << 7;   // Store both lead status bits above the ECG value
  byte next=(adcHead+1)&31;                     // Wrap the sample position after slot 31
  if (next==adcTail) { adcGap=true; return; }  // Flag a missed sample if the buffer is full
  ecgRing[adcHead]=sample;                    // Save the ECG value together with both lead signals
  adcHead=next;                                  // Publish the new sample after storing it
}

const byte BEEP_PERIOD=55, BEEP_ON=5, BEEP_CYCLES=22;  // Buzzer timing in timer ticks and cycles
volatile byte beepCycles=0, beepPhase=0;
void startSoftBeep() {                 // Ask Timer1 to produce a short beep without pausing the main loop
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {  // Update both timing values before the timer can read them
    beepPhase=0;
    beepCycles=BEEP_CYCLES;
  }
}
ISR(TIMER1_COMPA_vect) {  // Drive both serial ports, the buzzer and ECG sampling
  HM10.tick();  // Advance Bluetooth by one timer tick
  sim.tick();  // Advance the GSM port using the same clock
  if (beepCycles) {
    byte phase=beepPhase;
    if (!phase) PORTD |= _BV(PD6);  // Drive the buzzer pin HIGH at the start of each cycle
    if (phase==BEEP_ON) PORTD &= ~_BV(PD6);  // Drive it LOW for the rest of the cycle
    if (++phase==BEEP_PERIOD) { phase=0; --beepCycles; }
    beepPhase=phase;
  }
  if (samplingOn && --ticksLeft==0) {  // Start a new ECG reading about every four milliseconds
    static byte ninth=0;
    ticksLeft=115;
    if (++ninth==9) { ninth=0; ticksLeft=116; }  // Keep the sampling rate close to 250 Hz
    if (joyBusy || (ADCSRA & (_BV(ADSC)|_BV(ADIE)))) {  // Both the joystick and the ECG sensor share one converter
      adcGap=true;  // Mark the missing sample if the converter is busy
    } else {
      ADCSRA |= _BV(ADIF) | _BV(ADIE) | _BV(ADSC);  // Start the next ECG conversion
    }
  }
}

void beginSerialPorts() {  // Set up both serial links and their shared timer
  HM10.begin();  // Start communication with the Bluetooth module
  sim.begin();  // Set up the SIM800L modem pins
  sim.stopListening();  // Enable modem reception only when needed
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    TCCR1A = 0;
    TCCR1B = 0;
    TCNT1 = 0;  // Start counting from zero
    OCR1A = (F_CPU + 14400UL) / 28800UL - 1;  // About 28,800 ticks per second gives three ticks per bit at 9,600 baud
    TIFR1 = _BV(OCF1A);
    TIMSK1 = _BV(OCIE1A);  // Run the timer interrupt whenever the counter reaches OCR1A
    TCCR1B = _BV(WGM12) | _BV(CS10);  // Restart the count at each match using the full CPU clock
  }
}

#if !defined(__AVR_ATmega328P__) || TFT_SDI!=12 || TFT_SCK!=13 || TFT_DC!=11 || TFT_CS!=9 || TFT_RST!=10
#error This display path requires the original ATmega328P Uno pin map
#endif
#define CG_SET(b) asm volatile("sbi %0,%1" :: "I" (_SFR_IO_ADDR(PORTB)), "I" (b) : "memory")
#define CG_CLR(b) asm volatile("cbi %0,%1" :: "I" (_SFR_IO_ADDR(PORTB)), "I" (b) : "memory")
void serviceSampling();
class Panel : public Adafruit_GFX {                   // Adapt the graphics library to the ST7789 display wiring
  static CG_NOINLINE void shiftByte(byte v) {           // Send one byte by changing the data and clock pins in software
    for (byte mask=0x80; mask; mask>>=1) {           // Send the most significant bit first
      if (v & mask) { CG_SET(4); } else { CG_CLR(4); }  // Put the current bit on the display data pin D12
      asm volatile("nop\n\tnop\n\tnop" ::: "memory");
      CG_SET(5);  // Raise D13 so the display reads the data bit
      asm volatile("nop\n\tnop\n\tnop\n\tnop" ::: "memory");
      CG_CLR(5);  // Lower the clock before changing the data
    }
  }
  static void cmd(byte v) { CG_CLR(3); shiftByte(v); CG_SET(3); }  // Pull D11 LOW for a command and return it HIGH for data
  static void wordOut(uint16_t v) { shiftByte(v>>8); shiftByte(v); }  // Send the high byte of a 16-bit value first

  static void bootByte(byte v) {
    for (byte mask=0x80; mask; mask>>=1) {
      if (v & mask) { CG_SET(4); } else { CG_CLR(4); }
      delayMicroseconds(3);
      CG_SET(5);
      delayMicroseconds(3);
      CG_CLR(5);
    }
  }
  static void bootCmd(byte c, byte n, uint16_t arg) {
    CG_CLR(1); CG_CLR(3);
    bootByte(c);
    CG_SET(3);
    if (n==4) { bootByte(0); bootByte(0); bootByte(arg>>8); }  // Send the start of the screen range and the high byte of its end
    if (n) bootByte((byte)arg);
    CG_SET(1);
  }
public:
  Panel():Adafruit_GFX(320,240) {}
  using Adafruit_GFX::write;
  size_t write(uint8_t ch) override {
    size_t n=Adafruit_GFX::write(ch);
    serviceSampling();  // Send waiting ECG samples between printed characters
    return n;
  }
  void beginPanel() {  // Initialise the display before showing the dashboard
    CG_SET(1); CG_SET(2); CG_SET(3); CG_CLR(4); CG_CLR(5);
    for (byte p=9;p<=13;p++) pinMode(p,OUTPUT);  // Set all five display pins as outputs
    delay(200);  // Allow the display controller to power up
    CG_CLR(2); delay(100); CG_SET(2); delay(180);
    bootCmd(0x01,0,0); delay(160);  // Reset the controller
    bootCmd(0x11,0,0); delay(150);  // Exit sleep mode
    bootCmd(0x3A,1,0x55); delay(20);  // Use 16-bit colour
    bootCmd(0x36,1,0xA0);  // Set landscape orientation
    bootCmd(0x2A,4,319);
    bootCmd(0x2B,4,239);
    bootCmd(0x20,0,0);  // Disable colour inversion
    bootCmd(0x13,0,0); delay(20);  // Enter normal display mode
  }
  void showPanel() {
    bootCmd(0x29,0,0);  // Turn the screen on once the dashboard is ready
  }
  void fillRect(int16_t x,int16_t y,int16_t w,int16_t h,uint16_t c) override {  // Fill a rectangular area using one colour
    if (x<0) { w+=x; x=0; }  // Trim the part of the rectangle outside the left edge
    if (y<0) { h+=y; y=0; }
    if (x+w>320) w=320-x;  // Stop at the right edge of the 320-pixel screen
    if (y+h>240) h=240-y;
    if (w<=0 || h<=0) return;  // Skip rectangles with no visible area
    CG_CLR(1);
    cmd(0x2A); wordOut(x); wordOut(x+w-1);  // Tell the display which columns to update
    cmd(0x2B); wordOut(y); wordOut(y+h-1);  // Tell the display which rows to update
    cmd(0x2C);  // Begin writing pixel colours to display memory
    do { int16_t n=w; do { wordOut(c); } while (--n); } while (--h);
    CG_SET(1);
  }
  void drawPixel(int16_t x,int16_t y,uint16_t c) override { fillRect(x,y,1,1,c); }
  void drawFastHLine(int16_t x,int16_t y,int16_t w,uint16_t c) override { fillRect(x,y,w,1,c); }
  void drawFastVLine(int16_t x,int16_t y,int16_t h,uint16_t c) override { fillRect(x,y,1,h,c); }
};
Panel tft;

byte syncCounter=0, frameSeq=0, frameCRC=0;  // Track the sample count, frame number and error check for Python

const int GRAPH_TOP    = 76;  // Top row reserved for the waveform
const int GRAPH_BOTTOM = 184;
const int GRAPH_HEIGHT = GRAPH_BOTTOM - GRAPH_TOP;
const int GRAPH_CENTER = (GRAPH_TOP + GRAPH_BOTTOM) / 2;  // Vertical midpoint of the ECG trace

const int GRAPH_LEFT  = 7;
const int GRAPH_RIGHT = 312;
const int GRAPH_WIDTH = GRAPH_RIGHT - GRAPH_LEFT + 1;  // Include both edge columns in the graph width

const unsigned long TFT_SWEEP_SAMPLES = 250UL;  // Python sends 50 filtered points per second, so 250 points fill five seconds

uint16_t sweepPos = 0;  // Current position in the sweep

int  previousGraphX = GRAPH_LEFT;
int  previousGraphY = GRAPH_CENTER;
bool havePreviousPoint = false;  // Leave a gap until there is a previous point to connect


#define PHONE_NUMBER "PHONE_NUMBER"  // SMS recipient

const int LOW_BPM_LIMIT  = 60;  // Count readings below this value as low
const int HIGH_BPM_LIMIT = 100;  // Count readings above this value as high
const byte BPM_CONFIRM_COUNT = 3;  // Consecutive readings required for an alert

#if FAST_TEST_TIMERS  // Select short delays only when fast testing is enabled
const unsigned long NORMAL_REARM_MS = 10000UL;  // Require 10 seconds in range before another test alert
const unsigned long SMS_COOLDOWN_MS = 20000UL;  // Wait 20 seconds between test alerts
#else
const unsigned long NORMAL_REARM_MS = 30000UL;  // Require 30 seconds in range before rearming
const unsigned long SMS_COOLDOWN_MS = 300000UL;  // Wait five minutes between alerts
#endif

const unsigned long SMS_RETRY_MS   = 60000UL;  // Retry a failed SMS after one minute
const unsigned long SIM_TIMEOUT_MS = 5000UL;  // End simulation after five seconds without an update

const byte AT_TRIES_MAX            = 5;  // Limit attempts to get a response from the modem
const byte STEP_RETRIES_MAX        = 6;
const unsigned int STEP_RETRY_MS   = 2000;

const unsigned long LOW_BALANCE_X100 = 1000UL;  // Rs 10.00 in hundredths of a rupee
const unsigned long BALANCE_FIRST_MS = 90000UL;  // First check after 90 seconds
const unsigned long BALANCE_CHECK_MS = 21600000UL;  // Repeat every six hours
const unsigned long BALANCE_RETRY_MS = 1800000UL;  // Retry after 30 minutes
const unsigned long BALANCE_REPLY_MS = 15000UL;  // Allow 15 seconds for the network reply

const char CMD_AT[]       PROGMEM = "AT\r\n";  // Ask the modem to confirm it is responding
const char CMD_CMGF[]     PROGMEM = "AT+CMGF=1\r\n";  // Select plain text mode for SMS messages
const char CMD_CMGS[]     PROGMEM = "AT+CMGS=\"" PHONE_NUMBER "\"\r\n";  // Tell the modem which number should receive the message
const char CMD_CUSD[]     PROGMEM = "AT+CUSD=1,\"" BALANCE_USSD "\"\r\n";  // Request the SIM balance from the mobile network
const char CMD_CUSD_END[] PROGMEM = "AT+CUSD=2\r\n";  // End the balance enquiry
const char SMS_LOW[]      PROGMEM = "CARDIOGUARD ALERT: Heart rate below 60 BPM. Current reading: ";
const char SMS_HIGH[]     PROGMEM = "CARDIOGUARD ALERT: Heart rate above 100 BPM. Current reading: ";
const char SMS_SIM_LOW[]  PROGMEM = "CARDIOGUARD SIMULATION TEST (not a patient alert): low rate ";  // Label simulated low readings separately from live alerts
const char SMS_SIM_HIGH[] PROGMEM = "CARDIOGUARD SIMULATION TEST (not a patient alert): high rate ";  // Label simulated high readings separately from live alerts
const char SMS_TEST[]     PROGMEM = "CARDIOGUARD GSM TEST (not an alert). Reading: ";
const char SMS_TAIL[]     PROGMEM = " BPM.\x1A";  // Ctrl+Z submits the SMS
const char SMS_BAL[]      PROGMEM = "CARDIOGUARD NOTICE: SIM balance is low. Balance: Rs ";
const char SMS_BAL_TAIL[] PROGMEM = ". Please reload.\x1A";
const char P_OK[]         PROGMEM = "OK";
const char P_CMGS[]       PROGMEM = "+CMGS:";  // The modem supplies a message reference after accepting an SMS
const char P_ERROR[]      PROGMEM = "ERROR";
const char P_BALANCE[]    PROGMEM = "Balance is Rs.";  // Find this phrase before reading the balance amount

enum { ST_IDLE, ST_ESC, ST_AT, ST_MODE, ST_CMGS, ST_BODY, ST_WAIT };

enum { SMSK_ALERT, SMSK_TEST, SMSK_BAL };

enum { BAL_IDLE, BAL_SEND, BAL_WAIT, BAL_CLOSE, BAL_PAUSE };

byte smsStep = ST_IDLE;  // Track which part of the SMS exchange is in progress
bool smsSending = false;  // True while the command or message is still being sent
byte smsAtTries = 0;
byte waitNext = ST_IDLE;  // Remember which step to resume after a delay
unsigned int waitMs = 0;
byte stepTries = 0;
byte smsKind = SMSK_ALERT;
bool smsLastFailed = false;  // A failed attempt uses the retry delay instead of the normal cooldown

unsigned long smsStateStarted = 0;
unsigned long lastSmsStarted  = 0;
unsigned long normalSince     = 0;

bool hasSmsAttempted = false;
bool smsAlertLatched = false;  // Block repeated alerts until readings return to range long enough

byte lowBpmCount  = 0;  // Count consecutive low readings from Python
byte highBpmCount = 0;  // Count consecutive high readings from Python

const char *smsPrefix = SMS_LOW;
const char *smsTail   = SMS_TAIL;
char smsText[10];  // Holds the BPM or balance as text

byte okIdx = 0, cmgsIdx = 0, errIdx = 0;  // Track how much of each expected modem reply has arrived
bool gotOk = false, gotCmgs = false;

const char *txPart[3];  // Send a message in parts to avoid a large temporary text buffer
byte txRamMask = 0;  // Each set bit marks a segment stored in RAM
byte txIdx = 0, txPos = 0;

byte balStep = BAL_IDLE;  // Track the progress of a SIM balance enquiry
unsigned long balStarted = 0;
unsigned long balNextAt = BALANCE_FIRST_MS;
bool balLowSent = false;  // Prevent repeated warnings for the same low balance
byte balPatIdx = 0;
byte balParse = 0;  // Track whether the modem reply has reached the amount
bool balNeg = false;
bool balHasDot = false;
byte balTextLen = 0;
char balText[10];

#if GSM_TERMINAL
bool termActive = false;
unsigned long termUntil = 0;
#else
const bool termActive = false;
#endif


bool simActive = false;  // Distinguish a simulated reading from a live ECG result
unsigned long lastSimMs = 0;


enum { ELEC_CHECKING, ELEC_CONNECTED, ELEC_DISCONNECTED };

int  displayedBPM = -1;
byte electrodeState = ELEC_CHECKING;  // Start with lead contact unknown

char displayedRhythm[40]    = "Waiting for ECG";
char displayedWarning[40]   = "Waiting for data";

const byte CMD_BUF_SIZE = 128;
char cmdBuf[CMD_BUF_SIZE];
byte cmdLen = 0;
bool cmdOverflow = false;  // Ignore commands too long to fit in the input buffer

byte binaryState = 0;  // Remember which byte of a filtered graph point is expected next
byte filteredLowByte = 0;
byte filteredSeq=0, previousSeq=0;  // Compare point numbers to detect missing data
bool haveSeq=false;
int16_t traceValue[16];
byte traceSeq[16], traceRead=0, traceCount=0;
void clearTraceQueue() {  // Discard old graph points when the display changes
  traceRead=traceCount=0;
  havePreviousPoint=haveSeq=false;
}
void queueTrace(int16_t v,byte seq) {  // Queue a filtered point for the display
  if (traceCount==16) {  // If the queue is full, make room for the newest point
    traceRead=(traceRead+1)&15;
    --traceCount;
    havePreviousPoint=false;
  }
  byte i=(traceRead+traceCount)&15;  // Wrap around the 16 positions in the graph queue
  traceValue[i]=v; traceSeq[i]=seq; ++traceCount;
}


bool btConnected=false, btCandidate=false, everConnected=false;  // Keep the latest pin reading separate from the confirmed connection
unsigned long btChangedAt=0, lastUiMs=0, lastTraceMs=0, lastReadingMs=0;
bool uiPaused=false, uiRecording=false, demoArmed=false;  // Store pause, recording and simulation SMS settings from Python
byte uiQuality=0, uiMode=0, page=0, menuChoice=0;  // Track signal quality, operating mode, screen and selected row
uint16_t historyCount=0, historyNumber=0;
unsigned long recSeconds=0, historyDuration=0;
int historyBpm=-1;
byte historySource=0;
byte smsDisplay=0;  // 0 idle, 1 sending, 2 accepted, 3 failed
byte oldChoice=255;  // 255 means there is no previous menu selection to repaint
bool rowOnly=false, clockDirty=false, menuDataDirty=false;
byte paintedPage=255, paintedChoice=0;
uint16_t paintedBg=0;
bool bpmDirty=false;  // Request an update when the displayed heart rate changes
bool pageDirty=true, fieldsDirty=true, headerDirty=true;  // Each flag identifies a part of the screen that needs repainting
bool renderingGraph=false;
uint16_t accent=CG_YELLOW, panelBg=0x2122;
struct ButtonState { bool raw; bool stable; unsigned long changed; unsigned long pressed; bool held; };
ButtonState joystickButton={HIGH,HIGH,0,0,false};
bool startRaw=HIGH, startStable=HIGH;  // Keep the latest button reading separate from the confirmed state
unsigned long startChanged=0;
bool joyReady=false;  // Wait for the joystick to return to centre
unsigned long lastJoyRead=0;
void clearReading();
void serviceSampling();
void receivePython();
void pollControls();
CG_NOINLINE void serviceDisplayIO() {  // Handle samples, buttons and Bluetooth between display operations
  serviceSampling();
  pollControls();
  receivePython();
}
byte readButton(byte pin,ButtonState &b);
void sendEvent(byte code) {  // Send a control event to Python
  if (!btConnected) return;
  HM10.write(0xE0 | code); HM10.write(0xC0 | code);  // Send the same event number twice with different markers
}


bool matchChar(const char *pat, byte &idx, char c) {  // Compare incoming characters with a stored modem reply
  if (c == (char)pgm_read_byte(pat + idx)) {
    idx++;
    if (pgm_read_byte(pat + idx) == 0) {
      idx = 0;
      return true;
    }
  } else {
    idx = (c == (char)pgm_read_byte(pat)) ? 1 : 0;
  }
  return false;
}

void resetGsmMatch() {  // Clear partial matches before reading a new modem response
  okIdx = cmgsIdx = errIdx = 0;
  gotOk = gotCmgs = false;
}

void txBegin(const char *a, const char *b, const char *c, byte ramMask) {  // Prepare up to three text segments for the modem
  txPart[0] = a;
  txPart[1] = b;
  txPart[2] = c;
  txRamMask = ramMask;
  txIdx = 0;
  txPos = 0;
}

bool txPump() {  // Send one character per call
  while (txIdx < 3) {  // Work through the message segments in order
    const char *p = txPart[txIdx];

    if (p) {
      char c = (txRamMask & (1 << txIdx)) ? p[txPos] : (char)pgm_read_byte(p + txPos);

      if (c) {
        sim.write((uint8_t)c);
        txPos++;
        return false;
      }
    }

    txIdx++;
    txPos = 0;
  }

  return true;
}

unsigned long stepTimeout() {
  if (smsStep == ST_AT)   return 2000UL;  // Allow two seconds for the initial modem response
  if (smsStep == ST_BODY) return 30000UL;  // Allow 30 seconds for network confirmation
  return 15000UL;
}

void smsWait(byte next, unsigned int ms) {  // Schedule the next SMS step while ECG sampling continues
  smsStep = ST_WAIT;
  smsSending = false;
  waitNext = next;
  waitMs = ms;
  smsStateStarted = millis();
}

void smsBeginStep(byte step) {  // Prepare the modem command for the current SMS step
  smsStep = step;
  smsSending = false;

  switch (step) {
    case ST_ESC:  // Cancel unfinished message entry
      sim.write((uint8_t)0x1B);
      break;

    case ST_AT:  // Check that the modem responds
      txBegin(CMD_AT, NULL, NULL, 0);
      smsSending = true;
      break;

    case ST_MODE:  // Select text mode
      txBegin(CMD_CMGF, NULL, NULL, 0);
      smsSending = true;
      break;

    case ST_CMGS:  // Send the recipient number
      txBegin(CMD_CMGS, NULL, NULL, 0);
      smsSending = true;
      break;

    case ST_BODY:  // Combine the message prefix, reading and ending
      txBegin(smsPrefix, smsText, smsTail, 0x02);
      smsSending = true;
      break;
  }

  resetGsmMatch();
  smsStateStarted = millis();
}

void smsFinish(bool ok) {  // Record the result and release the modem
  smsStep = ST_IDLE;
  smsSending = false;
  smsDisplay=ok?2:3; fieldsDirty=true;
  sendEvent(ok?21:22);

  if (smsKind == SMSK_ALERT) {
    smsLastFailed = !ok;

    if (!ok) {
      smsAlertLatched = false;
    }
  } else if (smsKind == SMSK_BAL) {
    if (ok) {
      balLowSent = true;
    } else {
      balNextAt = millis() + BALANCE_RETRY_MS;
    }
  }

  sim.stopListening();
}


bool startSMS(const char *prefix, const char *tail, byte kind, const char *text) {  // Start an SMS only when the modem is available
  if (smsStep != ST_IDLE || balStep != BAL_IDLE) {  // Avoid mixing SMS commands with a balance enquiry
    return false;
  }

  sim.listen();

  smsPrefix = prefix;
  smsTail = tail;
  smsKind = kind;
  strncpy(smsText, text, sizeof(smsText) - 1);
  smsText[sizeof(smsText) - 1] = 0;

  smsAtTries = 1;
  stepTries = 0;

  if (kind == SMSK_ALERT) {  // Apply the alert timer to heart rate messages
    lastSmsStarted = millis();
    hasSmsAttempted = true;
  }

  smsDisplay=1; fieldsDirty=true; sendEvent(20);
  smsBeginStep(ST_ESC);  // Cancel any unfinished SMS entry
  return true;
}

void gsmFeed(char c) {  // Check each incoming character for a modem response
  bool seenOk   = matchChar(P_OK,    okIdx,   c);
  bool seenCmgs = matchChar(P_CMGS,  cmgsIdx, c);
  bool seenErr  = matchChar(P_ERROR, errIdx,  c);

  if (seenErr && smsStep != ST_AT) {
    if (smsStep == ST_MODE && stepTries < STEP_RETRIES_MAX) {  // Retry text mode if the modem is still starting up
      stepTries++;
      smsWait(ST_MODE, STEP_RETRY_MS);
    } else {
      smsWait(ST_IDLE, 400);
    }

    return;
  }

  switch (smsStep) {
    case ST_AT:
      if (seenOk) smsBeginStep(ST_MODE);
      break;

    case ST_MODE:
      if (seenOk) smsBeginStep(ST_CMGS);
      break;

    case ST_CMGS:
      if (c == '>') smsBeginStep(ST_BODY);  // The greater-than sign means the modem is ready for message text
      break;

    case ST_BODY:
      if (seenCmgs) gotCmgs = true;
      if (seenOk)   gotOk = true;

      if (gotCmgs && gotOk) {  // Require both a message reference and OK before recording success
        smsFinish(true);
      }
      break;
  }
}

CG_NOINLINE void drainModem() {
  while (sim.available()) {
    sim.read();
  }
}
void updateSMS() {  // Advance the SMS sequence without blocking ECG sampling
  if (smsStep == ST_IDLE) {
    return;
  }

  if (smsStep == ST_ESC || smsStep == ST_WAIT) {  // Wait for cancellation or a retry delay to finish
    drainModem();

    if (smsStep == ST_ESC) {
      if (millis() - smsStateStarted >= 300) {
        smsBeginStep(ST_AT);
      }
    } else if (millis() - smsStateStarted >= waitMs) {
      if (waitNext == ST_IDLE) {
        smsFinish(false);
      } else {
        smsBeginStep(waitNext);
      }
    }

    return;
  }

  if (smsSending) {
    drainModem();

    if (txPump()) {  // Start timing the response once the last character has gone out
      smsSending = false;
      smsStateStarted = millis();
      resetGsmMatch();
    }
  } else {
    while (sim.available()) {
      char c = (char)sim.read();
      byte before = smsStep;

      gsmFeed(c);

      if (smsStep != before || smsSending) {  // Stop reading when the reply moves the modem to a new step
        break;
      }
    }
  }

  if (smsStep != ST_IDLE && smsStep != ST_WAIT && !smsSending &&
      millis() - smsStateStarted > stepTimeout()) {
    if (smsStep == ST_AT && smsAtTries < AT_TRIES_MAX) {  // Repeat the initial check if the modem has not replied
      smsAtTries++;
      smsBeginStep(ST_AT);
    } else {

      smsFinish(false);
    }
  }
}


unsigned long balanceX100() {
  unsigned long whole = 0;
  byte frac = 0;
  byte fracDigits = 0;
  bool dot = false;

  for (byte i = 0; balText[i]; i++) {
    char c = balText[i];

    if (c == '.') {
      dot = true;
    } else if (!dot) {
      whole = whole * 10 + (c - '0');
    } else if (fracDigits < 2) {
      frac = frac * 10 + (c - '0');
      fracDigits++;
    }
  }

  if (fracDigits == 1) {  // Convert a single decimal digit to hundredths of a rupee
    frac *= 10;
  }

  return whole * 100UL + frac;
}

void balBegin(byte step) {  // Prepare to request the balance or close the network session
  balStep = step;
  balStarted = millis();

  if (step == BAL_SEND) {
    txBegin(CMD_CUSD, NULL, NULL, 0);
  } else if (step == BAL_CLOSE) {
    txBegin(CMD_CUSD_END, NULL, NULL, 0);
  }
}

bool startBalanceCheck() {  // Begin a network balance enquiry
  if (smsStep != ST_IDLE || balStep != BAL_IDLE || termActive) {  // Wait if an SMS, manual command or another check is in progress
    return false;
  }

  sim.listen();

  balPatIdx = 0;
  balParse = 0;
  balNeg = false;
  balHasDot = false;
  balTextLen = 0;
  balText[0] = 0;

  balNextAt = millis() + BALANCE_CHECK_MS;
  balBegin(BAL_SEND);
  return true;
}

void balFeed(char c) {  // Read the balance reply one character at a time
  switch (balParse) {
    case 0:
      if (matchChar(P_BALANCE, balPatIdx, c)) {  // Find the balance label in the network reply
        balParse = 1;
      }
      break;

    case 1:
      if (c == ' ') {
        break;
      }

      if (c == '-' && !balNeg) {  // Remember a negative balance separately from its digits
        balNeg = true;
        break;
      }

      if (c >= '0' && c <= '9') {
        balText[0] = c;
        balText[1] = 0;
        balTextLen = 1;
        balHasDot = false;
        balParse = 2;
      } else {
        balParse = 0;
        balPatIdx = 0;
        balNeg = false;
      }
      break;

    case 2:  // Collect the amount until the numeric text ends
      if (c >= '0' && c <= '9' && balTextLen < sizeof(balText) - 1) {
        balText[balTextLen++] = c;
        balText[balTextLen] = 0;
      } else if (c == '.' && !balHasDot && balTextLen < sizeof(balText) - 1) {
        balText[balTextLen++] = c;
        balText[balTextLen] = 0;
        balHasDot = true;
      } else {
        if (balTextLen > 0 && balText[balTextLen - 1] == '.') {
          balText[--balTextLen] = 0;
        }

        balParse = 3;
      }
      break;
  }
}

void balFinish() {  // Decide whether to retry or send a low balance warning
  balStep = BAL_IDLE;
  sim.stopListening();

  if (balParse != 3) {  // Schedule another check if no complete amount arrived
    balNextAt = millis() + BALANCE_RETRY_MS;
    return;
  }

  bool low = balNeg || balanceX100() < LOW_BALANCE_X100;  // Compare the amount in hundredths of a rupee

  if (!low) {  // Allow a future warning once the balance has recovered
    balLowSent = false;
    return;
  }


  if (!balLowSent) {  // Send only one warning while the balance stays low
    char t[12];
    byte n = 0;

    if (balNeg) {
      t[n++] = '-';
    }

    strcpy(t + n, balText);

    if (!startSMS(SMS_BAL, SMS_BAL_TAIL, SMSK_BAL, t)) {
      balNextAt = millis() + BALANCE_RETRY_MS;
    }
  }
}

void updateBalance() {  // Check the balance in stages so the dashboard can keep updating
  if (balStep == BAL_IDLE) {
#if BALANCE_AUTO_CHECK
    if (smsStep == ST_IDLE && !termActive && (long)(millis() - balNextAt) >= 0) {
      startBalanceCheck();
    }
#endif
    return;
  }

  switch (balStep) {
    case BAL_SEND:
    case BAL_CLOSE:
      drainModem();

      if (txPump()) {
        balBegin(balStep == BAL_SEND ? BAL_WAIT : BAL_PAUSE);
      }
      break;

    case BAL_WAIT:  // Read the network reply while waiting for the amount
      while (sim.available() && balParse != 3) {
        char c = (char)sim.read();
        balFeed(c);
      }

      if (balParse == 3 || millis() - balStarted > BALANCE_REPLY_MS) {  // Close the session after receiving the balance or reaching the timeout
        balBegin(BAL_CLOSE);
      }
      break;

    case BAL_PAUSE:
      drainModem();

      if (millis() - balStarted >= 500) {
        balFinish();
      }
      break;
  }
}


void raiseAlert(bool high, int bpm) {  // Choose the alert text and check how long ago the last attempt began
  unsigned long wait = smsLastFailed ? SMS_RETRY_MS : SMS_COOLDOWN_MS;

  if (!hasSmsAttempted || millis() - lastSmsStarted >= wait) {  // Allow the first alert immediately, then apply the selected delay
    char t[5];
    itoa(bpm, t, 10);

    if (startSMS(simActive ? (high ? SMS_SIM_HIGH : SMS_SIM_LOW) : (high ? SMS_HIGH : SMS_LOW), SMS_TAIL, SMSK_ALERT, t)) {  // Use separate messages for simulated and live readings
      smsAlertLatched = true;
    }
  } else if (!smsLastFailed) {
    smsAlertLatched = true;
  }
}

void checkHeartRateAlert(int bpm) {  // Check the BPM value calculated by Python
  if (bpm<LOW_BPM_LIMIT || bpm>HIGH_BPM_LIMIT) {
    bool high=bpm>HIGH_BPM_LIMIT;
    byte &count=high?highBpmCount:lowBpmCount;  // Update the counter for the side of the range that was crossed
    (high?lowBpmCount:highBpmCount)=0;  // Reset the count for the opposite limit
    normalSince=0;  // An out-of-range reading interrupts the time spent in range
    if (count<255) ++count;  // Stop at 255 so the byte counter cannot wrap back to zero
    if (count>=BPM_CONFIRM_COUNT && !smsAlertLatched) raiseAlert(high,bpm);  // Require three consecutive readings on the same side of the range
  } else {
    lowBpmCount=highBpmCount=0;  // An in-range reading breaks both consecutive counts
    if (!normalSince) normalSince=millis();  // Start timing how long the rate stays within the limits
    if (smsAlertLatched && millis()-normalSince>=NORMAL_REARM_MS) {
      smsAlertLatched=false;  // Allow another alert after sustained normal readings
      normalSince=0;
    }
  }
}

const char WARN_FREQUENT[] PROGMEM="FREQUENT PREMATURE";
const char WARN_POSSIBLE[] PROGMEM="POSSIBLE PREMATURE";
const char WARN_NONE[] PROGMEM="NO PREMATURE";
uint16_t themeAccent() {  // Choose the dashboard colour from the current status
  if (uiPaused) return CG_CYAN;
  if (!btConnected || uiQuality!=1 || displayedBPM<0) return CG_YELLOW;  // Use yellow while waiting for a usable reading
  if (displayedBPM<60 || displayedBPM>100) return CG_RED;  // Use red when the displayed rate is outside 60 to 100 BPM
  if (strstr_P(displayedRhythm,PSTR("IRREGULAR")) || strstr_P(displayedWarning,WARN_POSSIBLE) || strstr_P(displayedWarning,WARN_FREQUENT)) return CG_ORANGE;
  return CG_GREEN;
}
uint16_t themeBackground(uint16_t c) {
  if (c==CG_RED) return 0x3005;
  if (c==CG_GREEN) return 0x0924;
  if (c==CG_ORANGE || c==CG_YELLOW) return 0x2921;
  return 0x0928;
}
CG_NOINLINE void fillArea(int x,int y,int w,int h,uint16_t color) {
  for (int row=0; row<h; ++row) {
    for (int col=0; col<w; col+=64) {
      tft.drawFastHLine(x+col,y+row,min(64,w-col),color);
      serviceDisplayIO();
    }
  }
}
CG_NOINLINE void textAt(int x,int y,uint16_t color,byte size) {
  tft.setCursor(x,y);
  tft.setTextSize(size);
  tft.setTextColor(color);
}
CG_NOINLINE void labelAt(int x,int y,const __FlashStringHelper *s,uint16_t c=CG_WHITE,byte size=1);
CG_NOINLINE void labelAt(int x,int y,const __FlashStringHelper *s,uint16_t c,byte size) {
  textAt(x,y,c,size);
  PGM_P ptr=reinterpret_cast<PGM_P>(s);
  char ch;
  while ((ch=pgm_read_byte(ptr++))) {
    tft.write((uint8_t)ch);
    pollControls();
  }
  serviceDisplayIO();
}
CG_NOINLINE void printNumber(unsigned long n) {
  char buf[11];
  ultoa(n,buf,10);
  tft.print(buf);
  serviceSampling();
}
CG_NOINLINE void printBpm(int bpm) {
  if (bpm<0) tft.print(F("--"));  // Display dashes when a heart rate is unavailable
  else printNumber((unsigned int)bpm);
}
void drawHeader() {  // Draw the operating mode, heart rate and connection status
  fillArea(0,0,320,27,0x0842);
  uint16_t bc=btConnected?CG_CYAN:CG_YELLOW;
  tft.drawFastVLine(8,4,15,bc); tft.drawLine(8,4,13,8,bc); tft.drawLine(13,8,4,16,bc);
  tft.drawLine(8,18,13,14,bc); tft.drawLine(13,14,4,6,bc);
  labelAt(18,5,F("CARDIOGUARD"));
  if (uiMode) labelAt(18,16,F("SIMULATION"),CG_YELLOW);
  else if (uiPaused) labelAt(18,16,F("PAUSED"),CG_CYAN);
  else labelAt(18,16,F("LIVE ECG"),accent);
  textAt(105,5,accent,1);
  tft.print(F("HR ")); printBpm(displayedBPM); tft.print(F(" BPM"));
  if (uiRecording && btConnected && millis()-lastUiMs<3500UL) labelAt(105,16,F("REC"),CG_RED);
#if USE_BT_STATE_PIN  // With STATE enabled, distinguish the first connection from a later loss
  if (!btConnected) labelAt(181,5,everConnected?F("Disconnected"):F("Awaiting link"),bc);
#else
  if (!btConnected) labelAt(181,5,F("Awaiting PC"),bc);
#endif
  else if (!lastUiMs || millis()-lastUiMs>3500UL) labelAt(181,5,F("Connected/no PC"),bc);
  else if (!lastTraceMs || millis()-lastTraceMs>2000UL) labelAt(181,5,F("Connected/no ECG"),bc);
  else labelAt(181,5,F("Connected"),bc);
#if USE_BT_STATE_PIN
  if (!btConnected) labelAt(181,16,F("Advertising"),bc);
#else
  if (!btConnected) labelAt(181,16,F("Link unknown"),bc);
#endif
  else if (uiPaused) labelAt(181,16,F("Analysis paused"),bc);
  else if (uiMode) labelAt(181,16,F("Demo data"),bc);
  else labelAt(181,16,F("BLE"),bc);
  tft.fillCircle(300,12,4,accent==CG_GREEN?CG_GREEN:0x1244);
  tft.fillCircle(312,12,4,(accent==CG_RED||accent==CG_ORANGE)?CG_RED:0x3005);
  tft.drawFastHLine(0,26,320,accent);
}
void drawFooter() {  // Draw the controls shown at the bottom of the current screen
  fillArea(0,222,320,18,0x0842);
  labelAt(7,227,F("L/R:Page"),CG_LIGHTGREY);
  if (page>=2) {
    labelAt(78,227,F("U/D:Move"),accent);
    labelAt(152,227,F("Press:OK"),CG_LIGHTGREY);
  } else {
    labelAt(78,227,F("Hold stick:Home"),CG_LIGHTGREY);
    labelAt(182,227,F("Button:Run/Stop"),accent);
  }
  textAt(298,227,accent,1); printNumber(page==4?4:page+1);
}
void drawCentreLine() {  // Mark the middle of the waveform area
  for (int x=GRAPH_LEFT; x<=GRAPH_RIGHT; x+=20) tft.drawPixel(x,GRAPH_CENTER,CG_DARKGREY);
}
void resetGraph() {  // Restart the sweep without joining its ends
  renderingGraph=true;

  fillArea(GRAPH_LEFT,GRAPH_TOP,GRAPH_WIDTH,GRAPH_HEIGHT+1,CG_BLACK);
  tft.drawRect(GRAPH_LEFT-1,GRAPH_TOP-1,GRAPH_WIDTH+2,GRAPH_HEIGHT+3,accent);
  drawCentreLine(); sweepPos=0; havePreviousPoint=false; haveSeq=false;
  renderingGraph=false;
}
void clearBody() {  // Clear the parts of the previous page that contained text or graphics
  if (paintedBg!=panelBg || paintedPage<1 || paintedPage>4) {
    fillArea(0,28,320,193,panelBg);
    return;
  }
  fillArea(8,34,200,16,panelBg);
  if (paintedPage==1) {
    fillArea(8,60,245,38,panelBg);
    fillArea(8,108,245,37,panelBg);
    fillArea(8,157,245,22,panelBg);
    fillArea(8,190,270,9,panelBg);
    fillArea(8,208,260,9,panelBg);
    return;
  }
  if (paintedPage==3) {
    fillArea(8,62,140,34,panelBg);
    fillArea(8,192,220,22,panelBg);
  } else if (paintedPage==4) fillArea(8,67,230,59,panelBg);
  else fillArea(8,204,180,9,panelBg);
  byte y=paintedPage==2?61:paintedPage==3?111:145;
  byte step=paintedPage==2?19:paintedPage==3?21:20;
  for (byte i=0;i<(paintedPage==2?7:3);++i,y+=step) {
    if (i==paintedChoice) fillArea(8,y-3,304,18,panelBg);
    else fillArea(27,y,170,8,panelBg);
  }
}
void drawStaticScreen() {  // Draw the fixed parts of the selected screen
  renderingGraph=true;
  fillArea(0,27,320,1,panelBg);
  fillArea(0,221,320,1,panelBg);
  if (!page) {
    fillArea(0,73,320,2,panelBg);
    fillArea(0,186,320,1,panelBg);
    fillArea(0,75,6,111,panelBg);
    fillArea(314,75,6,111,panelBg);
  }
  if (headerDirty || paintedPage==255) {
    headerDirty=false;
    drawHeader();
  }
  if (paintedPage==255 || paintedBg!=panelBg || (paintedPage>=2)!=(page>=2)) drawFooter();
  else {
    fillArea(298,227,12,8,0x0842);
    textAt(298,227,accent,1); printNumber(page==4?4:page+1);
  }
  if (page==0) resetGraph();
  renderingGraph=false;
  fieldsDirty=true;
}
void printCondition(int x,int y) {
  const __FlashStringHelper *msg=displayedBPM<0 || uiQuality!=1 ? F("Waiting for ECG") :
    displayedBPM<60 ? F("Possible bradycardia") : displayedBPM>100 ? F("Possible tachycardia") : F("Normal rate");
  labelAt(x,y,msg,accent);
}
CG_NOINLINE void printTwo(unsigned long n) {
  if (n<10) tft.write('0');
  printNumber(n);
}
void printDuration(unsigned long s) {  // Convert elapsed seconds into a readable recording time
  unsigned long minutes=s/60UL;
  printTwo(minutes/60UL); tft.write(':');
  printTwo(minutes%60UL); tft.write(':');
  printTwo(s%60UL);
}
CG_NOINLINE void menuItem(byte i,int y,const __FlashStringHelper *s) {
  if (rowOnly && i!=oldChoice && i!=menuChoice) return;  // When moving the highlight, repaint only the two affected rows
  if (i==menuChoice) {
    fillArea(8,y-3,16,18,0x294A);
    labelAt(12,y,F(">"),accent);
  } else if (rowOnly) fillArea(8,y-3,16,18,panelBg);
  if (!rowOnly) labelAt(27,y,s,CG_WHITE);
}
const char simMenu[] PROGMEM =  // Store simulation menu labels in flash to save RAM
  "Normal rate (75 BPM)\0High rate (120 BPM)\0Low rate (50 BPM)\0"
  "Premature beat pattern\0Irregular rhythm\0Custom BPM (set on PC)\0Stop simulation";
const char histMenu[] PROGMEM =  // Store the recording history options in flash
  "Next saved session\0Open waveform on PC\0Back to recording";
CG_NOINLINE void drawMenu(const char *p,byte count,byte y,byte spacing) {
  for (byte i=0;i<count;i++,y+=spacing) {
    menuItem(i,y,reinterpret_cast<const __FlashStringHelper *>(p));
    while (pgm_read_byte(p++)) {}
  }
}
void printSms(int x,int y) {  // Show the current SMS delivery stage
  labelAt(x,y,F("SMS:"),CG_LIGHTGREY);
  labelAt(x+30,y,smsDisplay==1?F("Sending"):smsDisplay==2?F("Network accepted"):smsDisplay==3?F("Failed"):F("No result"),smsDisplay==3?CG_RED:CG_LIGHTGREY);
}
void drawRows() {
  if (page==2) drawMenu(simMenu,7,61,19);
  else if (page==4) drawMenu(histMenu,3,145,20);
  else {
    menuItem(0,111,uiRecording?F("Stop recording"):F("Start recording"));
    menuItem(1,132,F("Previous recordings")); menuItem(2,153,F("Reset ECG view"));
  }
}
void drawFields() {  // Draw the values and messages for the selected page
  if (page==0) {  // Page 0 shows the live waveform and heart rate
    fillArea(0,28,320,45,panelBg);
    labelAt(8,32,F("HEART RATE"),CG_LIGHTGREY);
    textAt(8,43,accent,3);
    printBpm(displayedBPM);
    labelAt(74,56,F("BPM"),accent); printCondition(113,36);
    textAt(113,51,CG_WHITE,1); tft.print(displayedRhythm);
    labelAt(113,64,F("ECG | nominal 5 s"),CG_LIGHTGREY);
    fillArea(0,187,320,34,panelBg);
    labelAt(7,188,uiMode?F("Electrodes: Sim"):electrodeState==ELEC_CONNECTED?F("Electrodes: OK"):F("Electrodes: Off"),uiMode?CG_YELLOW:electrodeState==ELEC_CONNECTED?CG_GREEN:CG_RED,2);
    labelAt(202,188,uiQuality==1?F("Sig: Good"):uiQuality==2?F("Sig: Poor"):F("Sig: Wait"),accent,2);
    if (uiPaused) labelAt(7,205,F("Analysis paused"),CG_CYAN,2);
    else if (displayedBPM<0 || uiQuality!=1) labelAt(7,205,F("Waiting for ECG"),CG_YELLOW,2);
    else if (strstr_P(displayedWarning,WARN_FREQUENT)) labelAt(7,205,F("Frequent early beats"),CG_ORANGE,2);
    else if (strstr_P(displayedWarning,WARN_POSSIBLE)) labelAt(7,205,F("Possible early beats"),CG_ORANGE,2);
    else if (strstr_P(displayedWarning,WARN_NONE)) labelAt(7,205,F("No early beats flagged"),CG_WHITE,2);
    else { textAt(7,205,CG_WHITE,1); tft.print(displayedWarning); }
    return;
  }
  clearBody();
  if (page==1) {  // Page 1 shows more detail about the reading
    labelAt(8,34,F("HEART CONDITION"),accent,2); printCondition(8,60);
    textAt(8,76,CG_WHITE,1); tft.print(displayedRhythm);
    tft.setCursor(8,89); tft.print(displayedWarning);
    labelAt(8,108,F("RECOMMENDED ACTIONS"),accent);
    const __FlashStringHelper *first, *second=NULL;
    if (displayedBPM<0 || uiQuality!=1) {
      first=F("Check electrodes and minimise movement."); second=F("Wait for a usable signal.");
    } else if (displayedBPM>100) {
      first=F("Stop activity, rest and recheck."); second=F("Seek advice if high rate persists.");
    } else if (displayedBPM<60) {
      first=F("Rest safely. Recheck your heart rate."); second=F("Seek advice if unexpected/persistent.");
    } else if (accent==CG_ORANGE) {
      first=F("Recheck rhythm. Seek medical evaluation"); second=F("if irregular beats recur.");
    } else first=F("No current rate or rhythm warning.");
    labelAt(8,123,first);
    if (second) labelAt(8,136,second);
    labelAt(8,157,F("Chest pain, fainting or breathlessness:"),CG_YELLOW);
    labelAt(8,170,F("Seek emergency medical help."),CG_YELLOW);
    printSms(8,190); labelAt(8,208,F("Educational prototype; not a diagnosis."),CG_LIGHTGREY);
  } else if (page==2) {
    labelAt(8,34,F("ECG SIMULATIONS"),accent,2);
    drawRows();
    labelAt(8,204,F("SMS test opt-in on PC only."),CG_LIGHTGREY);
  } else if (page==3) {
    labelAt(8,34,F("RECORDING"),accent,2);
    labelAt(8,62,uiRecording?F("REC ACTIVE"):F("IDLE"),uiRecording?CG_RED:accent);
    textAt(8,79,CG_WHITE,2); printDuration(recSeconds);
    drawRows();
    labelAt(8,192,F("Full waveform stored on Python PC."),CG_LIGHTGREY);
    labelAt(8,205,F("Saved sessions: "),CG_LIGHTGREY); printNumber(historyCount);
  } else {
    labelAt(8,34,F("SAVED SESSIONS"),accent,2);
    if (!historyCount || !historyNumber) labelAt(8,67,F("No recording summary available."));
    else {
      labelAt(8,67,F("Session ")); printNumber(historyNumber); tft.print('/'); printNumber(historyCount);
      labelAt(8,85,F("Duration: ")); printDuration(historyDuration);
      labelAt(8,101,F("Last valid BPM: ")); printBpm(historyBpm);
      labelAt(8,117,historySource==2?F("Source: Mixed"):historySource==1?F("Source: Simulation"):F("Source: Live"));
    }
    drawRows();
  }
}
CG_NOINLINE int graphX(uint16_t p) {
  return GRAPH_LEFT+p+(p*56U)/249U;
}
void drawFilteredSample(int16_t sample) {  // Plot one filtered ECG value
  long amplitude=(long)sample*(GRAPH_HEIGHT/2-2)/10000L;
  int y=constrain(GRAPH_CENTER-(int)amplitude,GRAPH_TOP+2,GRAPH_BOTTOM-2);
  int x=graphX(sweepPos);
  if (!sweepPos) havePreviousPoint=false;  // Leave the left edge separate from the end of the last sweep
  int start=havePreviousPoint?previousGraphX+1:x;
  for (int col=start;col<=x;col++) {
    tft.drawFastVLine(col,GRAPH_TOP+1,GRAPH_HEIGHT-1,CG_BLACK);
    serviceSampling();
    if ((col-GRAPH_LEFT)%20==0) tft.drawPixel(col,GRAPH_CENTER,CG_DARKGREY);
  }
  if (havePreviousPoint) tft.drawLine(previousGraphX,previousGraphY,x,y,accent);  // Connect consecutive points to form the ECG trace
  else tft.drawPixel(x,y,accent);
  serviceSampling();
  previousGraphX=x; previousGraphY=y; havePreviousPoint=true;
  if (++sweepPos>=TFT_SWEEP_SAMPLES) sweepPos=0;  // Return to the left edge after one complete sweep
}
void plotPending() {  // Process one point or gap per loop
  if (page || pageDirty || uiPaused || !btConnected || renderingGraph) {
    clearTraceQueue(); return;
  }
  if (!traceCount || adcGap || adcHead!=adcTail || HM10.available()>=32) return;  // Give pending ECG and Bluetooth data priority over drawing
  byte seq=traceSeq[traceRead];
  byte gap=haveSeq ? byte(seq-previousSeq-1) : 0;  // Compare point numbers to count missing samples
  if (gap) {
    havePreviousPoint=false;
    if (gap<=5) {  // Leave small gaps visible instead of joining unrelated points
      tft.drawFastVLine(graphX(sweepPos),GRAPH_TOP+1,GRAPH_HEIGHT-1,CG_BLACK);
      if (++sweepPos>=TFT_SWEEP_SAMPLES) sweepPos=0;
      ++previousSeq;
      serviceSampling(); return;
    }
    sweepPos=(sweepPos+gap)%TFT_SWEEP_SAMPLES;
  }
  int16_t v=traceValue[traceRead];
  traceRead=(traceRead+1)&15; --traceCount;
  previousSeq=seq; haveSeq=true;
  drawFilteredSample(v);
}
void goPage(byte next) { clearTraceQueue(); page=next; menuChoice=0; pageDirty=true; }  // Discard old points and reset the selection when changing pages
void updateBluetoothState() {  // Check the Bluetooth link separately from Python dashboard activity
#if USE_BT_STATE_PIN
  bool raw=digitalRead(BT_STATE_PIN)==BT_CONNECTED_LEVEL;  // Read the HM-10 STATE signal on A4
  unsigned long now=millis();
  if (raw!=btCandidate) { btCandidate=raw; btChangedAt=now; }  // Restart the stability timer whenever the pin changes
  if (btConnected!=btCandidate && now-btChangedAt>=250) {  // Accept a connection change only after 250 ms at the same level
    btConnected=btCandidate; if (btConnected) everConnected=true;
    clearReading(); uiPaused=uiRecording=false; uiMode=uiQuality=0;  // Clear the previous session's readings and controls
    lastUiMs=lastTraceMs=0; syncCounter=0; cmdLen=0; binaryState=0; cmdOverflow=false;
    headerDirty=fieldsDirty=true;
  }
  if (btConnected && lastUiMs && now-lastUiMs>3500UL) {  // After 3.5 seconds without Python updates, clear stale data
    lastUiMs=0; uiRecording=false; uiQuality=0; clearReading(); headerDirty=true;
  }
#else
  if (btConnected && millis()-lastUiMs>3500UL) {  // With STATE disabled, Python messages also indicate the connection
    btConnected=false;
    lastUiMs=lastTraceMs=0;
    if (uiRecording && page==3) menuDataDirty=true;
    uiPaused=uiRecording=false;
    uiMode=uiQuality=0;
    clearReading();
    headerDirty=fieldsDirty=true;
  }
#endif
}
byte readButton(byte pin,ButtonState &b) {  // Identify short and long presses of the joystick switch
  unsigned long now=millis(); bool r=digitalRead(pin);
  if (r!=b.raw) { b.raw=r; b.changed=now; }
  if (r!=b.stable && now-b.changed>=30) {  // Ignore brief changes caused by the switch contacts bouncing
    b.stable=r;
    if (r==LOW) { b.pressed=now; b.held=false; }
    else if (!b.held) return 1;  // Report a short press when the button is released
  }
  if (b.stable==LOW && b.raw==LOW && !b.held && now-b.pressed>=900) { b.held=true; return 2; }  // Report a long press once after 900 ms
  return 0;
}
void selectMenuOption() {  // Act on the highlighted menu option
  if (page==4 && menuChoice==2) { goPage(3); return; }
  if (!btConnected || !lastUiMs || millis()-lastUiMs>3500UL) return;  // Only send commands when Python has responded recently
  if (page==2) {
    sendEvent(menuChoice<5 ? 4+menuChoice : menuChoice==5 ? 10 : 9);
    goPage(0);
  } else if (page==3) {
    if (menuChoice==0) sendEvent(2);
    else if (menuChoice==1) { goPage(4); sendEvent(11); }  // Open recording history and request its contents from Python
    else { sendEvent(3); goPage(0); }
  } else if (page==4) {
    if (menuChoice==0) sendEvent(12);
    else if (menuChoice==1) sendEvent(13);
  }
}

byte moves[8], moveIn=0, moveOut=0;
void pushMove(byte action) {  // Save a button press or movement until it can be processed
  byte next=(moveIn+1)&7;
  if (next!=moveOut) { moves[moveIn]=action; moveIn=next; }
}
void pollControls() {  // Read the physical buttons and joystick
  byte b=readButton(JOY_SW,joystickButton);  // Read short and long joystick presses
  if (b) pushMove(b);

  unsigned long now=millis();
  bool r=digitalRead(START_STOP_BUTTON);  // The start/stop button reads LOW when pressed
  if (r!=startRaw) { startRaw=r; startChanged=now; }
  if (r!=startStable && now-startChanged>=30) {  // Debounce the button for 30 ms
    startStable=r;
    if (r==LOW && btConnected && lastUiMs && now-lastUiMs<=3500UL)
      pushMove(3);  // Queue a start/stop request
  }

  if (!joystickButton.raw || !joystickButton.stable || b) {  // Ignore sideways movement while pressing the joystick switch
    joyReady=false;
    return;
  }
  if (now-lastJoyRead<20) return;  // Read the joystick at most once every 20 ms
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (ticksLeft>70 && !(ADCSRA & (_BV(ADSC)|_BV(ADIE)))) joyBusy=true;
  }
  if (!joyBusy) return;  // Skip the joystick if the ECG conversion is due
  lastJoyRead=now;
  analogRead(JOY_X); int x=analogRead(JOY_X);  // Discard the first reading after switching to the X input
  analogRead(JOY_Y); int y=analogRead(JOY_Y);  // Repeat for the Y input
  analogRead(ECG_PIN);  // Switch the converter back to A5 before the next ECG sample
  joyBusy=false;
  if (JOY_REVERSE_X) x=1023-x;
  if (JOY_REVERSE_Y) y=1023-y;

  if (x>=JOY_NEUTRAL_LOW && x<=JOY_NEUTRAL_HIGH &&
      y>=JOY_NEUTRAL_LOW && y<=JOY_NEUTRAL_HIGH) {
    joyReady=true;
    return;
  }
  if (!joyReady) return;  // Wait until both axes have returned to the centre range
  bool horizontal=x<JOY_LOW || x>JOY_HIGH;
  bool vertical=y<JOY_LOW || y>JOY_HIGH;
  if (!horizontal && !vertical) return;
  joyReady=false;  // Require a return to centre before another move

  if (horizontal && (!vertical || abs(x-512)>=abs(y-512))) pushMove(x<JOY_LOW?4:5);
  else pushMove(y<JOY_LOW?6:7);
}
void updateControls() {  // Apply queued control actions in the order they occurred
  pollControls();
  while (moveOut!=moveIn) {
    byte a=moves[moveOut]; moveOut=(moveOut+1)&7;
    if (a==2) goPage(0);  // A long press returns to the waveform
    else if (a==1) selectMenuOption();  // A short press selects the highlighted option
    else if (a==3) sendEvent(uiMode ? 9 : 1);  // Ask Python to stop a simulation or toggle live analysis
    else if (a<=5) goPage(page==4 ? (a==4?3:0) : (page+(a==4?3:1))%4);
    else if (page>=2) {
      byte n=page==2 ? 7 : 3;
      if (oldChoice==255) oldChoice=menuChoice;
      menuChoice=(menuChoice+(a==6?n-1:1))%n;  // Wrap the selection around at the ends of the menu
    }
  }
}
void updateDashboard() {  // Refresh only the screen areas affected by a change
  static unsigned long lastHeader=0, lastFields=0;
  static byte previousLink=255;
  unsigned long now=millis();
  uint16_t c=themeAccent();
  bool changedColor=c!=accent;
  if (changedColor) {
    oldChoice=255;
    accent=c; panelBg=themeBackground(c);
    headerDirty=fieldsDirty=true;
    if (!pageDirty) {
      drawFooter();
      if (page==0) tft.drawRect(GRAPH_LEFT-1,GRAPH_TOP-1,GRAPH_WIDTH+2,GRAPH_HEIGHT+3,accent);
    }
  }
  byte link=!btConnected?0:(!lastUiMs || now-lastUiMs>3500UL)?1:
            (!lastTraceMs || now-lastTraceMs>2000UL)?2:3;
  if (link!=previousLink) { previousLink=link; headerDirty=true; }
  if (pageDirty) {  // Rebuild the screen when changing pages
    if (bpmDirty) headerDirty=true;
    oldChoice=255; bpmDirty=false;
    pageDirty=false;
    drawStaticScreen(); lastHeader=millis();
    fieldsDirty=menuDataDirty=clockDirty=false;
    drawFields(); lastFields=millis();
    paintedPage=page; paintedChoice=menuChoice; paintedBg=panelBg;
    return;
  }
  if (oldChoice!=255 && !changedColor) {
    if (page>=2 && oldChoice!=menuChoice) { rowOnly=true; drawRows(); rowOnly=false; paintedChoice=menuChoice; }
    oldChoice=255;
  }

  if (bpmDirty) {  // Update the heart rate separately when possible
    bpmDirty=false;
    if (!page && !fieldsDirty && !headerDirty) {
      fillArea(8,43,56,24,panelBg);
      textAt(8,43,accent,3); printBpm(displayedBPM);
      fillArea(105,5,72,9,0x0842);
      textAt(105,5,accent,1); tft.print(F("HR ")); printBpm(displayedBPM); tft.print(F(" BPM"));
    } else fieldsDirty=headerDirty=true;
  }
  if (headerDirty && millis()-lastHeader>=500UL) {  // Limit header updates to one every half second here
    headerDirty=false; drawHeader(); lastHeader=millis();
  }
  if (page>=2 && !changedColor && !menuDataDirty) fieldsDirty=false;
  if (page==3 && clockDirty && !fieldsDirty) {
    clockDirty=false;
    fillArea(8,79,140,16,panelBg);
    textAt(8,79,CG_WHITE,2); printDuration(recSeconds);
  }
  if (fieldsDirty && (changedColor || menuDataDirty || displayedBPM<0 || millis()-lastFields>=750UL)) {
    fieldsDirty=menuDataDirty=clockDirty=false;
    drawFields(); lastFields=millis();
    paintedPage=page; paintedChoice=menuChoice; paintedBg=panelBg;
  }
}


void updateElectrodeStatus(bool off) {  // Track lead contact over the last 100 samples
  static byte bits[13]={0}, pos=0, flagged=0;
  byte &slot=bits[pos>>3];  // Store eight lead checks in each byte
  byte mask=1U<<(pos&7);
  if (slot & mask) --flagged;  // Remove the oldest result before storing the newest one
  if (off) { slot |= mask; ++flagged; }
  else slot &= ~mask;
  if (++pos==100) pos=0;
  byte next=electrodeState;
  if (flagged>=75) next=ELEC_DISCONNECTED;  // Show disconnected if at least 75 of 100 samples flag a loose lead
  else if (flagged<=10) next=ELEC_CONNECTED;  // Show connected at 10 or fewer flags, otherwise keep the previous state
  if (next!=electrodeState) {
    electrodeState=next;
    if (!uiMode) {
      if (next==ELEC_DISCONNECTED) clearReading();
      fieldsDirty=true;
    }
  }
}

void putChecked(byte v) {  // Send a byte and include it in the frame error check
  HM10.write(v);
  frameCRC ^= v;
  for (byte i=0;i<8;i++) frameCRC=(frameCRC<<1)^((frameCRC&128)?7:0);
}
void sendECG(uint16_t packet) {  // Pack a raw ECG reading and its lead status for Python
#if USE_BT_STATE_PIN
  if (!btConnected) return;  // Wait for the Bluetooth link before sending samples
#endif
  updateElectrodeStatus((packet & 0x0C00)!=0);  // Check whether either lead is disconnected

  if (!syncCounter) {
    frameCRC=0;
    putChecked(0x80 | (frameSeq++ & 63));  // Start the frame with its sequence number
  }
  putChecked(packet & 127);  // Send the lowest seven bits of the sample
  putChecked(packet >> 7);  // Send the remaining sample bits and lead flags
  if (++syncCounter==10) {  // Send the checksum after ten samples
    HM10.write(frameCRC & 15);
    HM10.write(frameCRC >> 4);
    syncCounter=0;  // Start a fresh frame with the next sample
  }
}


char *trimInPlace(char *s) {
  while (*s == ' ') {
    s++;
  }

  char *e = s + strlen(s);

  while (e > s && e[-1] == ' ') {
    *--e = 0;
  }

  return s;
}

void copyField(char *dst, const char *src, byte cap) {  // Copy text while leaving room for the end marker
  byte i = 0;

  while (i < cap - 1 && src[i]) {
    dst[i] = src[i];
    i++;
  }

  dst[i] = 0;
}

void clearReading() {  // Remove stale readings from the display
  clearTraceQueue();
  bool changed=displayedBPM>=0 || simActive;
  if (changed) {
    haveSeq=false; havePreviousPoint=false;
  }
  displayedBPM=-1; simActive=false; demoArmed=false;
  lowBpmCount=highBpmCount=0; normalSince=0;
  strcpy_P(displayedRhythm,PSTR("Waiting for ECG"));
  strcpy_P(displayedWarning,PSTR("Waiting for data"));
  lastReadingMs=0;
  if (changed) fieldsDirty=headerDirty=true;
}
CG_NOINLINE bool readUnsigned(const char *p,unsigned long &out) {
  if (!p || !*p) return false;
  unsigned long n=0;
  do {
    byte d=(byte)(*p-'0');
    if (d>9 || n>429496729UL || (n==429496729UL && d>5)) return false;  // Reject non-digits and values too large for a 32-bit unsigned number
    n=n*10UL+d;
  } while (*++p);
  out=n;
  return true;
}
CG_NOINLINE bool readBpm(const char *p,int &out) {
  unsigned long n;
  if (!readUnsigned(p,n) || n<1 || n>300) return false;  // Accept only whole-number BPM values from 1 through 300
  out=(int)n;
  return true;
}
void handleSim(char *bpmField) {  // Read simulated heart rate and rhythm settings
  char *parts[4]={bpmField,NULL,NULL,NULL};
  for (byte i=1;i<4;i++) {
    char *comma=strchr(parts[i-1],',');
    if (!comma) break;
    *comma=0;
    parts[i]=comma+1;
  }
  int bpm;
  if (!readBpm(parts[0],bpm) || uiPaused || !btConnected) {
    lowBpmCount=highBpmCount=0; normalSince=0;
    return;
  }
  byte irregular=parts[1]?atoi(parts[1]):0;  // Read the simulated rhythm flag
  byte warning=parts[2]?atoi(parts[2]):0;  // Read the simulated premature beat warning level
  bool flagsValid=parts[1] && (parts[1][0]=='0' || parts[1][0]=='1') && !parts[1][1] &&
                  parts[2] && parts[2][0]>='0' && parts[2][0]<='2' && !parts[2][1];
  bool armed=flagsValid && parts[3] && parts[3][0]=='1' && !parts[3][1];  // Require valid flags and explicit permission for simulated SMS
  if (!simActive || armed!=demoArmed) { lowBpmCount=highBpmCount=0; normalSince=0; }
  simActive=true; demoArmed=armed; lastSimMs=lastReadingMs=millis();
  if (displayedBPM!=bpm) {
        if (!page && displayedBPM>=0) bpmDirty=true;
        else fieldsDirty=headerDirty=true;
      }
  displayedBPM=bpm;
  const char *rhythm=irregular?PSTR("IRREGULAR RHYTHM PATTERN"):PSTR("REGULAR RHYTHM");
  const char *warn=warning==2?PSTR("FREQUENT PREMATURE BEAT PATTERN"):
                   warning==1?PSTR("POSSIBLE PREMATURE BEATS"):PSTR("NO PREMATURE-BEAT WARNING");
  if (strcmp_P(displayedRhythm,rhythm) || strcmp_P(displayedWarning,warn)) fieldsDirty=true;
  strcpy_P(displayedRhythm,rhythm); strcpy_P(displayedWarning,warn);
  if (armed && uiQuality==1) checkHeartRateAlert(bpm);  // Check simulated BPM for alerts only when SMS is armed and quality is good
}
void updateSimTimeout() {  // Clear simulations or live values that have stopped updating
  if ((simActive && millis()-lastSimMs>SIM_TIMEOUT_MS) ||
      (displayedBPM>=0 && millis()-lastReadingMs>10000UL)) clearReading();
}

void processCommand(char *command) {  // Identify the type of text message received from Python
  command = trimInPlace(command);


  if (strcmp_P(command,PSTR("INVALID"))==0) { clearReading(); return; }  // Clear the reading when Python rejects the signal
  if (strncmp_P(command,PSTR("UI,"),3)==0) {  // Read the dashboard mode, quality and recording status
    char *v=strtok(command+3,","); if (!v) return; bool p=atoi(v);
    v=strtok(NULL,","); if (!v) return; bool r=atoi(v);
    v=strtok(NULL,","); if (!v) return; byte q=atoi(v);
    v=strtok(NULL,","); if (!v) return; byte m=atoi(v);
    v=strtok(NULL,","); unsigned long secs; if (!readUnsigned(v,secs)) return;
    v=strtok(NULL,","); if (!v) return; uint16_t n=atoi(v);
#if !USE_BT_STATE_PIN
    if (!btConnected) {
      btConnected=true; everConnected=true;
      clearReading(); headerDirty=fieldsDirty=true;
    }
#endif
    if (m!=uiMode || p!=uiPaused || (q!=1 && uiQuality==1)) clearReading();
    if (p!=uiPaused || r!=uiRecording || q!=uiQuality || m!=uiMode) {
      fieldsDirty=true; headerDirty=true;
    }
    if (page==3 && secs!=recSeconds) clockDirty=true;
    if ((page==3 && r!=uiRecording) || (page>=3 && n!=historyCount))
      menuDataDirty=fieldsDirty=true;
    uiPaused=p; uiRecording=r; uiQuality=q; uiMode=m; recSeconds=secs; historyCount=n;
    lastUiMs=millis(); return;
  }
  if (!btConnected) return;
  if (strncmp_P(command,PSTR("HIST,"),5)==0) {  // Read details of a saved recording from Python
    char *v=strtok(command+5,","); if (!v) return; historyNumber=atoi(v);
    v=strtok(NULL,","); if (!v) return; historyCount=atoi(v);
    v=strtok(NULL,","); if (!readUnsigned(v,historyDuration)) return;
    v=strtok(NULL,","); if (!v) return; historyBpm=atoi(v);
    v=strtok(NULL,","); if (!v) return; historySource=atoi(v);
    if (page>=3) menuDataDirty=fieldsDirty=true;
    return;
  }

  char *hit = strstr_P(command, PSTR("DATA,"));

  if (hit) {
    command = hit;
  } else if ((hit = strstr_P(command, PSTR("SIM,"))) != NULL) {
    command = hit;
  } else if ((hit = strstr_P(command, PSTR("BEEP"))) != NULL) {
    command = hit;
  }

  if (strcmp_P(command, PSTR("BEEP")) == 0) {  // Python requests a beep after detecting a beat
    if (uiPaused || (!uiMode && electrodeState!=ELEC_CONNECTED)) return;  // Skip the beep while paused or when live electrodes are disconnected
    startSoftBeep();  // Start the buzzer without delaying the next sample
    sendEvent(24);  // Tell Python the beep was started


    return;
  }

  if (strncmp_P(command, PSTR("SIM,"), 4) == 0) {  // Handle a simulated reading separately from live results
    handleSim(command + 4);
    return;
  }

  if (strncmp_P(command, PSTR("DATA,"), 5) == 0) {  // Read the heart rate, condition, rhythm and warning sent by Python
    char *bpmField = command + 5;
    char *pCond   = strchr(bpmField, ',');
    char *pRhythm = pCond   ? strchr(pCond + 1, ',')   : NULL;
    char *pWarn   = pRhythm ? strchr(pRhythm + 1, ',') : NULL;

    if (pCond && pRhythm && pWarn) {
      *pCond++ = 0;  // Replace the comma with a text terminator to separate the fields
      *pRhythm++ = 0;
      *pWarn++ = 0;

      if (uiMode || uiPaused || !btConnected || uiQuality!=1 || electrodeState!=ELEC_CONNECTED) return;  // Accept live readings only during active monitoring with good contact and quality
      if (simActive) { lowBpmCount=highBpmCount=0; normalSince=0; }
      simActive = false;  // Resume live ECG readings
      lastReadingMs=millis();  // Remember when the latest live reading arrived

      int bpm;
      if (!readBpm(bpmField,bpm)) { clearReading(); return; }
      if (displayedBPM!=bpm) {
        if (!page && displayedBPM>=0) bpmDirty=true;
        else fieldsDirty=headerDirty=true;
      }
      if (strncmp(displayedRhythm,pRhythm,sizeof(displayedRhythm)-1) ||
          strncmp(displayedWarning,pWarn,sizeof(displayedWarning)-1)) fieldsDirty=true;
      displayedBPM = bpm;  // Store the heart rate calculated on the computer
      checkHeartRateAlert(bpm);  // Check whether this reading contributes to an SMS alert

      copyField(displayedRhythm,    pRhythm, sizeof(displayedRhythm));  // Save the rhythm text for the TFT
      copyField(displayedWarning,   pWarn,   sizeof(displayedWarning));  // Save the premature beat warning for the TFT

    }

    return;
  }

}


void receivePython() {  // Separate binary graph points from text commands on the same link
  byte budget=32;  // Read at most 32 bytes per call to leave time for other tasks
  while (budget-- && HM10.available() > 0) {
    byte c = HM10.read();
    #if USE_BT_STATE_PIN
    if (!btConnected) continue;  // Ignore incoming bytes until the STATE pin confirms a link
    #endif

    if (binaryState==3) { filteredSeq=c; binaryState=4; continue; }
    if (binaryState==1 || binaryState==4) {
      filteredLowByte=c;
      ++binaryState;
      continue;
    }
    if (binaryState==2 || binaryState==5) {
      if (btConnected) lastTraceMs=millis();
      if (btConnected && !page && !uiPaused && !pageDirty && !renderingGraph) {
        if (binaryState==2) ++filteredSeq;  // Supply a sequence number for older packets
        queueTrace((int16_t)(((uint16_t)c<<8)|filteredLowByte),filteredSeq);
      }
      binaryState=0;
      continue;
    }
    if (c==0xF2) { binaryState=3; continue; }  // A point starting with F2 includes a sequence number
    if (c==0xF1) { binaryState=1; continue; }  // An older F1 point contains just the two value bytes

    if (c == '\n') {  // A newline marks the end of a text command
      if (!cmdOverflow) {  // Only process commands that fitted in the buffer
        cmdBuf[cmdLen] = 0;
        processCommand(cmdBuf);
      }

      cmdLen = 0;
      cmdOverflow = false;
    } else if (c != '\r' && c >= 32 && c <= 126) {
      if (cmdLen < CMD_BUF_SIZE - 1) {
        cmdBuf[cmdLen++] = (char)c;
      } else {
        cmdOverflow = true;  // Discard the oversized command at the next newline
      }
    }
  }
}


#if GSM_TERMINAL  // Include manual USB modem controls only when enabled

char termBuf[32];
byte termLen = 0;

void runTerminalLine(char *line) {  // Interpret a line typed in the Serial Monitor
  if (strcasecmp_P(line, PSTR("t")) == 0 || strcasecmp_P(line, PSTR("sms")) == 0) {
    Serial.println(F("TEST SMS requested."));
    startSMS(SMS_TEST, SMS_TAIL, SMSK_TEST, "0");  // Send a test SMS without using a live heart rate
    return;
  }

  if (strcasecmp_P(line, PSTR("bal")) == 0) {  // Request the balance manually
    Serial.println(F("BALANCE CHECK requested."));
    startBalanceCheck();
    return;
  }

  if ((line[0] == 'A' || line[0] == 'a') && (line[1] == 'T' || line[1] == 't')) {
    if (smsStep != ST_IDLE || balStep != BAL_IDLE) {
      Serial.println(F("GSM is busy. Try again in a few seconds."));
      return;
    }

    sim.listen();
    sim.print(line);
    sim.print(F("\r\n"));

    termActive = true;
    termUntil = millis() + 6000UL;
    return;
  }

  Serial.println(F("Unknown. Type t (test SMS), bal (balance) or an AT command. Line ending must be Newline."));
}

void serialTerminal() {  // Pass manual modem replies back to the Serial Monitor
  if (termActive) {
    if (smsStep != ST_IDLE || balStep != BAL_IDLE) {
      termActive = false;
    } else {
      while (sim.available()) {
        Serial.write((uint8_t)sim.read());
      }

      if ((long)(millis() - termUntil) >= 0) {
        termActive = false;
        sim.stopListening();
        Serial.println(F("\n[end of modem reply window]"));
      }
    }
  }

  while (Serial.available()) {
    char c = (char)Serial.read();

    if (c == '\r') {
      continue;
    }

    if (c != '\n') {
      if (termLen < sizeof(termBuf) - 1) {
        termBuf[termLen++] = c;
      }

      continue;
    }

    termBuf[termLen] = 0;
    termLen = 0;

    if (termBuf[0] != 0) {
      runTerminalLine(termBuf);
    }
  }
}

#else

void serialTerminal() {}  // Leave the terminal inactive when manual commands are disabled

#endif


void setup() {  // Run once when the Arduino starts or resets
  DBG_BEGIN();  // Open USB serial only if the GSM terminal is enabled
  beginSerialPorts();  // Start Bluetooth, GSM and the shared Timer1 clock

  pinMode(LO_PLUS, INPUT);  // Read the AD8232 positive lead status on D3
  pinMode(LO_MINUS, INPUT);  // Read the AD8232 negative lead status on D4
  pinMode(BUZZER_PIN, OUTPUT);  // Let Timer1 control the buzzer on D6
  pinMode(JOY_X, INPUT);  // Read horizontal movement on A1
  pinMode(JOY_Y, INPUT);  // Read vertical movement on A0
  pinMode(JOY_SW, INPUT_PULLUP);  // The joystick switch pulls D7 LOW when pressed
#if USE_BT_STATE_PIN
  pinMode(BT_STATE_PIN, INPUT);  // Read the Bluetooth module's STATE output through A4
  btCandidate=(digitalRead(BT_STATE_PIN)==BT_CONNECTED_LEVEL);  // Take the first reading before checking for a stable connection
  btChangedAt=millis();  // Start timing how long the pin stays at this level
#else
  pinMode(BT_STATE_PIN, INPUT_PULLUP);  // Keep A4 from floating if STATE detection is disabled
#endif

  digitalWrite(BUZZER_PIN, LOW);  // Keep the buzzer silent during startup

  tft.beginPanel();  // Initialise the ST7789 screen
  tft.setTextWrap(false);  // Prevent long labels from wrapping onto the next row
  pinMode(START_STOP_BUTTON, INPUT_PULLUP);  // Grounding D0 registers a press
  analogRead(ECG_PIN);  // Select A5 before timed ECG sampling starts

  samplingOn=true;  // Enable timed ECG acquisition
  pageDirty=true;  // Request a complete first screen
  updateDashboard();  // Draw the dashboard before making it visible
  tft.showPanel();  // Show the completed dashboard

}


void loop() {  // Repeat these tasks while Timer1 schedules ECG samples
  updateBluetoothState();  // Check the Bluetooth link and the last Python update
  updateSimTimeout();  // Remove readings that have stopped updating
  receivePython();  // Read commands and filtered ECG points
  serviceSampling();  // Send buffered ECG samples to Python
  updateControls();  // Apply button and joystick input
  updateSMS();  // Process pending text alerts
  updateBalance();  // Handle SIM balance enquiries

  serialTerminal();  // Check for manual commands if the GSM terminal is enabled
  serviceSampling();  // Send samples collected during the modem checks
  plotPending();  // Draw the next filtered point received from Python
  updateDashboard();  // Refresh changed display fields

  serviceSampling();  // Send samples collected while drawing the screen
}

void serviceSampling() {  // Move raw readings from the sample queue to Bluetooth
  if (adcGap) {  // A missed conversion or full queue breaks the sample sequence
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      adcTail=adcHead;  // Discard samples from the interrupted stream
      adcGap=false;
    }
    HM10.write(0xE0 | 23);  // Report a sampling gap to Python
    HM10.write(0xC0 | 23);
    syncCounter=0;  // Start a new frame after the gap
    return;
  }
  for (byte i=0; i<4 && adcHead!=adcTail && !adcGap && HM10.txFree()>=4; ++i) {  // Send up to four samples per call if the Bluetooth queue has room
    uint16_t packet=ecgRing[adcTail];  // Read the oldest sample waiting in the queue
    adcTail=(adcTail+1)&31;  // Wrap back to slot zero after slot 31
    sendECG(packet);  // Send the reading together with its lead status
  }
}
