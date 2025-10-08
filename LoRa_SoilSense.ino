/******************************************************************************* 

Soil Moisture over LoRaWAN (Arduino Uno + XC4392/SX1276 + MCCI LMIC) 

 

 

Reads soil moisture sensor on A0 

 

Averages samples for stability 

 

Sends a 3-byte payload every 60 s via OTAA 

 

Payload (FPort=1, 3 bytes): 

[0..1] uint16_t moisture_raw (0..1023, little-endian) 

[2] uint8_t moisture_pct (0..100, 100 = wet) 

 

SX127x pins (XC4392 shield on Uno): NSS=10, RST=9, DIO0=2, DIO1=6, DIO2=7 

*******************************************************************************/ 

//--------Quick Toggle------
#define AU915_SUBBAND 1
#define DIO0_PIN 2
#define USE_DIO1DIO2 1
//------------------------

#include <lmic.h> 
#include <hal/hal.h>
#include <SPI.h> 

// ---------------- User I/O ---------------- 
const int MOISTURE_PIN = A0; // sensor analog out -> A0 
const unsigned TX_INTERVAL_S = 60; // seconds between uplinks
const int NUM_SAMPLES = 8; // ADC samples to average 

// If your sensor gives HIGH ADC when WET, leave as 1. // If your sensor gives HIGH ADC when DRY, set this to 0 to invert the percent. 
#define MOISTURE_HIGH_MEANS_WET 1 

// ---------------- LoRaWAN IDs/Keys ----------------
// NOTE: AppEUI(JoinEUI) & DevEUI must be LITTLE-endian in LMIC (reverse bytes from TTS console).
// AppKey is BIG-endian (copy as shown in console).
static const u1_t PROGMEM APPEUI[8] = { 0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00 }; // <- reverse your JoinEUI here 
void os_getArtEui (u1_t* buf) { memcpy_P(buf, APPEUI, 8); } 

static const u1_t PROGMEM DEVEUI[8] = { 0xC6, 0x2D, 0x07, 0xD0, 0x7E, 0xD5, 0xB3, 0x70 }; // <- reverse your DevEUI here 
void os_getDevEui (u1_t* buf) { memcpy_P(buf, DEVEUI, 8); } 

static const u1_t PROGMEM APPKEY[16] = { 0xA7, 0xCB, 0x35, 0x10, 0x48, 0xCD, 0x06, 0x1F, 0x04, 0x72, 0x62, 0x7F, 0x38, 0x1A, 0x60, 0x2A }; 
void os_getDevKey (u1_t* buf) { memcpy_P(buf, APPKEY, 16); } 

// ---------------- LMIC scheduling ---------------- 
static osjob_t sendjob; 

// SPI/pins for XC4392 on Uno (SX1276)
#if USE_DIO1DIO2
const lmic_pinmap lmic_pins = { 
   10,  //nss
   LMIC_UNUSED_PIN, //rxtx
  9,             //rst
  {DIO0_PIN, 6, 7} 
  };   //dio, DIO1,DIO2
 #else 
  const lmic_pinmap lmic_pin = {
    10,
    LMIC_UNUSED_PIN,
    9,
    {DIO0_PIN, LMIC_UNUSED_PIN< LMIC_UNUSED_PIN}
  };
  #endif 
  

// ---------------- Helpers ---------------- 
uint16_t readMoistureAveraged() { 
  uint32_t acc = 0;
  for (int i = 0; i < NUM_SAMPLES; ++i) { 
    acc += analogRead(MOISTURE_PIN);// 0..1023
    delay(2); } uint32_t avg = acc / (uint32_t)NUM_SAMPLES; 
    if (avg > 1023) avg = 1023; return (uint16_t)avg;
    } 

// Returns "moisture/wetness %" (0..100). Invert via MOISTURE_HIGH_MEANS_WET flag if needed. 
uint8_t toMoisturePercent(uint16_t raw) { 
  uint32_t p = (uint32_t)raw * 100 + 511; // round to nearest
  p /= 1023; if (p > 100) p = 100;
  uint8_t wet = (uint8_t)p;
  return MOISTURE_HIGH_MEANS_WET ? wet : (uint8_t)(100 - wet); 
  } 

void printHex2(unsigned v) { 
  v &= 0xFF; if (v < 16) Serial.print('0');
  Serial.print(v, HEX);
  } 

// Forward declare
void do_send(osjob_t* j); 

// ---------------- LMIC event handler ----------------
void onEvent (ev_t ev) { 
  Serial.print(os_getTime()); 
  Serial.print(": ");
  switch (ev) {
    case EV_JOINING: Serial.println(F("EV_JOINING")); break; 
    case EV_JOINED: { 
      Serial.println(F("EV_JOINED"));
    u4_t netid; devaddr_t devaddr; u1_t nwkKey[16]; u1_t artKey[16];
    LMIC_getSessionKeys(&netid, &devaddr, nwkKey, artKey); 
    Serial.print(F("netid: ")); Serial.println(netid); 
    Serial.print(F("devaddr: ")); Serial.println(devaddr, HEX); 
    Serial.print(F("AppSKey: "));
    for (size_t i=0;i<sizeof(artKey);++i){ if(i)Serial.print('-'); printHex2(artKey[i]); } 
      Serial.println();
      Serial.print(F("NwkSKey: ")); 
      for (size_t i=0;i<sizeof(nwkKey);++i){ if(i)Serial.print('-'); printHex2(nwkKey[i]); }
        Serial.println(); 
        LMIC_setLinkCheckMode(0); // simpler 
}break;

case EV_JOIN_FAILED:     Serial.println(F("EV_JOIN_FAILED")); break; 
case EV_REJOIN_FAILED:   Serial.println(F("EV_REJOIN_FAILED")); break; 
case EV_TXSTART:         Serial.println(F("EV_TXSTART")); break; 
case EV_TXCANCELED:      Serial.println(F("EV_TXCANCELED")); break; 
case EV_TXCOMPLETE: 
  Serial.println(F("EV_TXCOMPLETE (includes waiting for RX windows)")); 
  if (LMIC.txrxFlags & TXRX_ACK) Serial.println(F("Received ack")); 
  if (LMIC.dataLen) { 
    Serial.print(F("Downlink ")); Serial.print(LMIC.dataLen); Serial.println(F(" bytes")); 
  } 
  os_setTimedCallback(&sendjob, os_getTime() + sec2osticks(TX_INTERVAL_S), do_send); 
  break; 
case EV_RXSTART:         /* timing critical */ break; 
case EV_JOIN_TXCOMPLETE: Serial.println(F("EV_JOIN_TXCOMPLETE: no JoinAccept")); break; 
default: 
  Serial.print(F("Unknown event: ")); Serial.println((unsigned)ev); 
  break; 
  

} } 

// ---------------- Uplink maker ---------------- 
void do_send(osjob_t* j) {
  if (LMIC.opmode & OP_TXRXPEND) { 
    Serial.println(F("OP_TXRXPEND, not sending"));
    return;
  } 

uint16_t raw = readMoistureAveraged(); // 0..1023 
uint8_t pct = toMoisturePercent(raw); // 0..100 (100=wet) 

uint8_t buf[3];
buf[0] = (uint8_t)(raw & 0xFF); 
buf[1] = (uint8_t)((raw >> 8) & 0xFF);
buf[2] = pct; 

Serial.print(F("Moist RAW: "));
Serial.print(raw);
Serial.print(F(" | Wet%: "));
Serial.println(pct); 

LMIC_setTxData2(1, buf, sizeof(buf), 0); // FPort=1, unconfirmed 
Serial.println(F("Uplink queued")); 
} 

// ---------------- Setup/Loop ---------------- 
void setup() {
  Serial.begin(9600);
  delay(50); 
  Serial.println(F("Starting Soil Moisture -> LoRaWAN")); 
os_init();
LMIC_reset(); 

// -------- Region / channels --------
// Set your arduino-lmic build config to the correct region in lmic_project_config.h: 
// #defineCFG_sx1276_radio 1
// #define CFG_au915 1 (for AU915) OR #define CFG_as923 1 (AS923-1) 
#ifdef CFG_au915 

// AU915 MUST match the gateway sub-band (0..7). TTN AU commonly uses FSB2 -> subband 1. 

LMIC_selectSubBand(AU915_SUBBAND); // change if your gateway uses a different AU915 FSB 
#endif 

// Give some RX timing margin for Uno clock accuracy
LMIC_setClockError(MAX_CLOCK_ERROR * 10 / 100); // 10% 

// Kick off first send (will OTAA join if not joined) 
do_send(&sendjob); 
} 

void loop() { 
  os_runloop_once(); 
} 

 
