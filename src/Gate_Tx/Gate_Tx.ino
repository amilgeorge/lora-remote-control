// ---------------------------------------------------------------------------------------------//
// ---------------------------------------------------------------------------------------------//
// ---------------------------------------------------------------------------------------------//
//                                                                                              //
//                          LoRa Remote for Gate Control - Transmitter Code                     //
//                                                                                              //
// Author : Geo Mathews                                                                         //
// Date: 01Jan2026                                                                              //
// Rev: GDHelTecLoRa_GC14                                                                       //
//                                                                                              //
// ---------------------------------------------------------------------------------------------//
// ---------------------------------------------------------------------------------------------//
// ---------------------------------------------------------------------------------------------//

/*
Environment & Libraries
-----------------------
Board - Wifi LoRa 32(V3)
Silicon Labs CP210x USB to UART bridge driver

Libraries:-
LoRa by Sandeep Mistry
Heltec ESP32 Dev-Boards by Heltec Automation
U8g2 bu oliver
Blynk by Volodymyr Shymanskyy
*/

#define DEBUG // Uncomment for debug output
//Serial @ 115200

#include <Arduino.h>
#include <LoRaWan_APP.h>
#include <U8g2lib.h>
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_idf_version.h"
#include <Preferences.h>

//FOR BLYNK/WIFI INTERFACE
// Secrets are provided via src/Gate_Tx/secrets.h (gitignored) or CI-generated from GitHub Secrets.
// Copy src/Gate_Tx/secrets.example.h -> src/Gate_Tx/secrets.h for local builds.
#include "secrets.h"

#ifndef BLYNK_FIRMWARE_VERSION
#define BLYNK_FIRMWARE_VERSION "0.2.1"
#endif

static const char auth[] = BLYNK_AUTH_TOKEN;

#define BLYNK_HEARTBEAT 15
#define BLYNK_STATUS_PIN V5

#include <WiFi.h>
#include <WiFiClient.h>
#ifdef DEBUG
#define BLYNK_PRINT Serial
#endif
#include <BlynkSimpleEsp32.h>
#include "WiFiProv.h"
#include <nvs_flash.h>

// External declaration for the ESP-IDF function needed to stop provisioning.
extern "C" void wifi_prov_mgr_stop_provisioning(void);
// ------------------------------------

// --- PROVISIONING CONFIGURATION ---
const char *PROV_POP_KEY = "1234"; // Proof-of-Possession Key
const char *PROV_SERVICE_NAME = "Gate_BLE_Setup"; // Name visible in BLE App

const char BLYNK_SERVER[] = "blynk.cloud"; // Default Blynk Cloud Server
const int BLYNK_PORT = 80;                 // Default Blynk HTTP/TCP Port (or 443 for SSL)

const int BOTTOM_ROW_Y = 112;

// 'Splash', 64x128px
const unsigned char lcd_bitmap [] PROGMEM = {
	// 'GDesign_Logo_Flat, 64x128px
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x03, 0xc0, 0x3f, 0x80, 0xff, 0xff, 
	0xff, 0x7f, 0x00, 0xe0, 0x07, 0x00, 0xf8, 0xff, 0xff, 0x1f, 0x00, 0xf0, 0x01, 0x00, 0xe0, 0xff, 
	0xff, 0x0f, 0x00, 0xf8, 0x00, 0x00, 0xc0, 0xff, 0xff, 0x07, 0x00, 0x7c, 0x00, 0x00, 0x80, 0xff, 
	0xff, 0x03, 0x00, 0x3e, 0x00, 0x00, 0x00, 0xff, 0xff, 0x01, 0x00, 0x1f, 0x00, 0x00, 0x00, 0xfe, 
	0xff, 0x01, 0xe0, 0x1f, 0x80, 0x0f, 0x00, 0xfc, 0xff, 0x00, 0xfe, 0x0f, 0xe0, 0xff, 0x01, 0xfc, 
	0x7f, 0x00, 0xff, 0x0f, 0x30, 0xc0, 0x07, 0xf8, 0x7f, 0x80, 0xff, 0x07, 0xb8, 0x00, 0x06, 0xf8, 
	0x7f, 0xc0, 0xff, 0x07, 0xb8, 0xfe, 0x0e, 0xf8, 0x3f, 0xc0, 0xff, 0x07, 0xbc, 0xc0, 0x0f, 0xf0, 
	0x3f, 0xc0, 0xff, 0xff, 0xbf, 0xfc, 0x1f, 0xf0, 0x3f, 0xe0, 0x01, 0x00, 0xb8, 0x80, 0x1f, 0xf0, 
	0x3f, 0xe0, 0x03, 0x00, 0xb8, 0xfe, 0x1e, 0xf0, 0x3f, 0xe0, 0x07, 0x00, 0x38, 0x00, 0x1e, 0xf0, 
	0x3f, 0xe0, 0x0f, 0x00, 0xb8, 0x82, 0x1f, 0xf0, 0x3f, 0xe0, 0x0f, 0x00, 0xb8, 0xfc, 0x1f, 0xf0, 
	0x3f, 0xe0, 0x1f, 0x00, 0xb8, 0xf8, 0x1f, 0xf0, 0x3f, 0xc0, 0x3f, 0x00, 0xb8, 0xfe, 0x0f, 0xf0, 
	0x7f, 0xc0, 0xff, 0x07, 0xb8, 0x00, 0x0e, 0xf0, 0x7f, 0x80, 0xff, 0x07, 0xb8, 0xff, 0x06, 0xf8, 
	0x7f, 0x80, 0xff, 0x07, 0x38, 0xc0, 0x03, 0xf8, 0xff, 0x00, 0xfe, 0x03, 0xfc, 0xff, 0x01, 0xfc, 
	0xff, 0x00, 0x00, 0x00, 0xfc, 0x00, 0x00, 0xfc, 0xff, 0x01, 0x00, 0x00, 0x7e, 0x00, 0x00, 0xfe, 
	0xff, 0x03, 0x00, 0x00, 0x3f, 0x00, 0x00, 0xff, 0xff, 0x07, 0x00, 0x00, 0x1f, 0x00, 0x00, 0xff, 
	0xff, 0x0f, 0x00, 0x80, 0x0f, 0x00, 0xc0, 0xff, 0xff, 0x1f, 0x00, 0xe0, 0x07, 0x00, 0xe0, 0xff, 
	0xff, 0x7f, 0x00, 0xf0, 0x03, 0x00, 0xf8, 0xff, 0xff, 0xff, 0x03, 0xfe, 0x03, 0x00, 0xff, 0xff, 
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};
// --------------------------------

#define RF_FREQUENCY 863000000 // Hz
#define TX_OUTPUT_POWER 22 // dBm
#define LORA_BANDWIDTH 0 // 125 kHz
#define LORA_SPREADING_FACTOR 7
#define LORA_CODINGRATE 1 // 4/5
#define LORA_PREAMBLE_LENGTH 8
#define LORA_FIX_LENGTH_PAYLOAD_ON false
#define LORA_IQ_INVERSION_ON false
#define RX_TIMEOUT_VALUE 2000 // 2s for ACK RX
#define BUFFER_SIZE 20
#define DEEP_SLEEP_TIMEOUT 60000 // 60 seconds
#define BUZZER_PIN 45 // Piezo buzzer on GPIO 45
#define BUZZER_FREQ 2000 // 2 kHz tone
#define ACK_DISPLAY_TIMEOUT 2000 // 2s for ACK display
#define WAKEUP_GATE_DELAY 1000 // 1000ms delay between WAKEUP and COMMAND TX
#define BLACK 0 //OLED display color
#define WHITE 1 //OLED display color
// Static encryption key (8 bytes)
const uint8_t ENCRYPTION_KEY[8] = {0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6, 0x07, 0x18};

char txpacket[BUFFER_SIZE];
char rxpacket[BUFFER_SIZE];
char decrypted_packet[BUFFER_SIZE];

bool wakeupSent = false;
bool isPowerSavingActive = false;
// Global Flag to track if the device is in setup mode
bool provisioningActive = false;

int txRetryCount = 0; // Global counter, initialized to 0
const int MAX_RETRIES = 1; // Allows 1 retry after the initial attempt (total 2 TXs)
// ---------------------------------------------------------------------------------------------//

//BLYNK SETUP
BlynkTimer timer;
void blynk_command_trigger(); // Forward declaration

// ** NEW: Wi-Fi Reconnect Flag **
bool wifiRetryAttempted = false; // Tracks if a non-blocking retry is ongoing

Preferences bootLogPrefs;
RTC_DATA_ATTR char lastBlynkEvent[96] = "none";
RTC_DATA_ATTR uint32_t lastBlynkEventMs = 0;
RTC_DATA_ATTR int lastBlynkWifiStatus = -1;
RTC_DATA_ATTR int lastBlynkRssi = 0;
RTC_NOINIT_ATTR char lastBootBlynkEvent[96];
RTC_NOINIT_ATTR uint32_t lastBootBlynkEventMs;
RTC_NOINIT_ATTR int lastBootBlynkWifiStatus;
RTC_NOINIT_ATTR int lastBootBlynkRssi;
RTC_NOINIT_ATTR uint32_t lastBootBlynkMagic;

static void persistBlynkEvent(const char *event) {
    strncpy(lastBlynkEvent, event, sizeof(lastBlynkEvent) - 1);
    lastBlynkEvent[sizeof(lastBlynkEvent) - 1] = '\0';
    lastBlynkEventMs = millis();
    lastBlynkWifiStatus = (int)WiFi.status();
    lastBlynkRssi = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;
    strncpy(lastBootBlynkEvent, lastBlynkEvent, sizeof(lastBootBlynkEvent));
    lastBootBlynkEventMs = lastBlynkEventMs;
    lastBootBlynkWifiStatus = lastBlynkWifiStatus;
    lastBootBlynkRssi = lastBlynkRssi;
    lastBootBlynkMagic = 0xB17ECAFE;
    bootLogPrefs.begin("blynklog", false);
    bootLogPrefs.putString("evt", lastBlynkEvent);
    bootLogPrefs.putUInt("ms", lastBlynkEventMs);
    bootLogPrefs.putInt("wifi", lastBlynkWifiStatus);
    bootLogPrefs.putInt("rssi", lastBlynkRssi);
    bootLogPrefs.end();
}

static void logPersistedBlynkEvent() {
    #ifdef DEBUG
    if (esp_reset_reason() != ESP_RST_POWERON && lastBootBlynkMagic == 0xB17ECAFE) {
        Serial.printf("Prev Blynk event (RTC): %s at %lums wifi=%d rssi=%d\n",
                      lastBootBlynkEvent, (unsigned long)lastBootBlynkEventMs, lastBootBlynkWifiStatus, lastBootBlynkRssi);
    }
    bootLogPrefs.begin("blynklog", true);
    String evt = bootLogPrefs.getString("evt", "none");
    uint32_t ms = bootLogPrefs.getUInt("ms", 0);
    int wifi = bootLogPrefs.getInt("wifi", -1);
    int rssi = bootLogPrefs.getInt("rssi", 0);
    bootLogPrefs.end();
    Serial.printf("Prev Blynk event (NVS): %s at %lums wifi=%d rssi=%d\n", evt.c_str(), (unsigned long)ms, wifi, rssi);
    #endif
}

// Declare callback functions with C linkage
extern "C" {
    void OnTxDone(void);
    void OnTxTimeout(void);
    void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr);
}

static RadioEvents_t RadioEvents;

typedef enum {
    LOWPOWER,
    STATE_RX,
    STATE_TX_WAKEUP,      // First TX step
    STATE_TX_COMMAND,     // Second TX step
    STATE_ANIMATING      // For non-blocking animation
} States_t;
States_t state = STATE_RX;

int16_t Rssi = 0;
bool interrupt_flag = false;
bool blynk_command_flag = false; // for Blynk command
bool receiveflag = false;
bool ackReceived = false;
bool ackDisplayed = false;
bool firstTickDisplayed = false;
unsigned long lastButtonPressTime = 0;
unsigned long ackDisplayStart = 0;
unsigned long transmitStartTime = 0; // Used for TX delay and ACK timeout

// Animation control flags
int animationStep = -1; // -1=Idle, 0=Dot, 1=Arc1, 2=Arc2, 3=Arc3
unsigned long lastAnimationTime = 0; 
const unsigned int ANIMATION_DELAY = 300; // Time between steps in ms

U8G2_SSD1306_128X64_NONAME_F_HW_I2C factory_display(U8G2_R1, /* reset=*/ RST_OLED, /* clock=*/ SCL_OLED, /* data=*/ SDA_OLED);
//#define factory_display u8g2

// ---------------------------------------------------------------------------------------------//

// Encrypt or decrypt data using XOR with the static key
void xor_crypt(char *data, uint16_t length) {
    for (uint16_t i = 0; i < length; i++) {
        data[i] ^= ENCRYPTION_KEY[i % 8];
    }
}

// Simple non-blocking buzzer function
void beepTwice(void) {
    for (int i = 0; i < 2; i++) {
        tone(BUZZER_PIN, BUZZER_FREQ);
        delay(100);
        noTone(BUZZER_PIN);
        delay(100);
    }
}

// -------------------Display Functions (Prototypes & Definitions)-------------------------------//

void drawWifiIcon(){

   factory_display.setFont(u8g2_font_open_iconic_all_2x_t);

   clearWifiIcon();

   if((WiFi.status() == WL_CONNECTED) || (provisioningActive)){
        factory_display.drawGlyph(48,0,281);  
   }
   else{
        factory_display.drawGlyph(48,0,283);
   }
   factory_display.sendBuffer();

    //Revert to standard font
   factory_display.setFont(u8g2_font_helvR08_tr);
}

void clearWifiIcon() {
    // Clear the icon area (A box covering the icon area)
    factory_display.setDrawColor(BLACK);
    factory_display.drawBox(48,0,18,18);
    factory_display.setDrawColor(WHITE); // Restore color
    factory_display.sendBuffer();
}

// Clears the central area where the signal icon is displayed
void clearSignalIconArea() {
    // Using a generous central box to guarantee the icon is cleared.
    // Start Y=30 (below top label), Height=85 (stops at Y=115, above status row Y=118)
    factory_display.setDrawColor(BLACK); 
    factory_display.drawBox(0, 18, 64, BOTTOM_ROW_Y-30);
    factory_display.setDrawColor(WHITE); // Restore color
    factory_display.sendBuffer();
}

void RemoteSymbol(int step){

    if(step==0){
    factory_display.drawFrame(25,38,22,38);
    factory_display.drawBox(30, 52, 5, 10);
    
    // Top orb (filled circle)
    factory_display.drawDisc(25, 38, 3);(21, 38, 4);       // Center at (32,38), radius 3

    //Radiating waves
    factory_display.drawCircle(25, 38, 6);
    factory_display.drawCircle(25, 38, 7);
    }

    for(uint8_t t=0;t<3;++t){  //to draw thick circles
        factory_display.drawCircle(25, 38, (6*step+t));
    }

    factory_display.sendBuffer(); 
}


// Encapsulated function to draw the small ticks next to "Ready !!"
// Step 1: Draw first tick (TX Done)
// Step 2: Draw second tick (ACK Received)
void drawStatusTicks(int step) {
    // Clear any previous ticks first by drawing black over the area
    factory_display.setDrawColor(BLACK);
    factory_display.drawBox(40, BOTTOM_ROW_Y, 27, 16); // Area where ticks are drawn (approx)
    
    factory_display.setDrawColor(WHITE);

    const int X_OFFSET = 7; // Shift ticks 7 pixels to the right
    
    // First Tick (Always drawn if step >= 1)
    if (step >= 1) {
        // Adjusted: X: 43+7=50, 44+7=51, 48+7=55
        factory_display.drawLine(43 + X_OFFSET, 117, 44 + X_OFFSET, 121);
        factory_display.drawLine(44 + X_OFFSET, 121, 48 + X_OFFSET, 112);
    }
    
    // Second Tick (Only drawn if step >= 2)
    if (step >= 2) {
        // Adjusted: X: 51+7=58, 52+7=59, 56+7=63 (Hits the very right edge)
        factory_display.drawLine(51 + X_OFFSET, 117, 52 + X_OFFSET, 121);
        factory_display.drawLine(52 + X_OFFSET, 121, 56 + X_OFFSET, 112);
    }
    
    factory_display.sendBuffer(); // Update the screen immediately
}

// Update the bottom status row (Y=118)
void updateBottomRow(const char* text) {
    
    // --- 1. Define Area and Clear it (Bottom 10 pixels, Text width area) ---
    const int CLEAR_HEIGHT = 16; 
    factory_display.setDrawColor(BLACK); 
    factory_display.drawBox(0, BOTTOM_ROW_Y, 44, CLEAR_HEIGHT); 

    // Set color back to WHITE for drawing the new text
    factory_display.setDrawColor(WHITE); 
    factory_display.setFont(u8g2_font_helvR08_tr);
    factory_display.setFontMode(0);
    
    // --- 2. Display New Text ---
    factory_display.setFontPosTop();
    factory_display.drawStr(0, BOTTOM_ROW_Y, text);
    
    // --- 3. Update Display ---
    factory_display.sendBuffer();
}

// -------------------LoRa Callbacks (Non-Blocking)-------------------------------//

extern "C" void OnTxDone(void) {
    #ifdef DEBUG
    Serial.println("TX done");
    #endif

    if (state == LOWPOWER) {
        if (wakeupSent) {
            // WAKEUP command finished. Next step: COMMAND TX
            
            // FIX: Reset transmitStartTime here to time the 1-second delay for the command TX
            transmitStartTime = millis(); 
            
            state = STATE_TX_COMMAND; 
        } else {
            // GATE COMMAND finished. Next step: Start Animation and listen for ACK
            drawStatusTicks(1); // <--- Draw the first tick
            firstTickDisplayed = true;

            // Start the non-blocking animation sequence
            animationStep = 0; // Starts the dot
            lastAnimationTime = millis() - ANIMATION_DELAY; // Force first step immediately

            state = STATE_ANIMATING; // <-- New state
            Radio.Standby(); 
            Radio.Rx(RX_TIMEOUT_VALUE); // Start listening for ACK
        }
    }
    wakeupSent = false; 
}

extern "C" void OnTxTimeout(void) {
    Radio.Sleep();
    #ifdef DEBUG
    Serial.println("TX Timeout, resetting to RX");
    #endif
    
    // Timeout handling is mainly in loop() via the transmitStartTime check
    state = STATE_RX;
    Radio.Rx(RX_TIMEOUT_VALUE);
}

extern "C" void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
    Rssi = rssi;
    
    // 1. Packet Handling
    if (size <= BUFFER_SIZE) {
        memcpy(rxpacket, payload, size);
        rxpacket[size] = '\0';
        
        memcpy(decrypted_packet, rxpacket, size);
        decrypted_packet[size] = '\0';
        xor_crypt(decrypted_packet, size);
        
        #ifdef DEBUG
        Serial.printf("\nDecrypted: \"%s\" with RSSI %d, length %d\n", decrypted_packet, rssi, size);
        #endif
        
        // 2. ACK Detection and Success Path
        char temp_packet[BUFFER_SIZE];
        strncpy(temp_packet, decrypted_packet, BUFFER_SIZE);
        temp_packet[BUFFER_SIZE - 1] = '\0';

        char *command = strtok(temp_packet, ":");
        
        if (command && strstr(command, "ACK") != NULL) {
            #ifdef DEBUG
            Serial.println("ACK confirmed !");
            #endif
            
            handleProcessedRequest(true); //Send ACK to Blynk

            ackReceived = true;
            beepTwice();
            txRetryCount = 0;

            /*
            // Stop animation and clear icon immediately
            if (animationStep != -1) { 
                clearSignalIconArea(); 
                animationStep = -1;     // Stop non-blocking animation
            }
            */
            
            updateBottomRow("ACK Rx");
            drawStatusTicks(2); // <--- Draw the second tick
            ackDisplayed = true;
            ackDisplayStart = millis();

        } else {
            // Non-ACK packet received
            receiveflag = true;
        }
    } else {
        #ifdef DEBUG
        Serial.println("Error: Received packet too large!");
        #endif
    }
    
    // 3. Radio and State Management
    state = LOWPOWER; 
    Radio.Rx(RX_TIMEOUT_VALUE);
}

// -------------------Initialization and Utility-------------------------------//

void lora_init(void) {
    #ifdef DEBUG
    Serial.println("Starting LoRa initialization...");
    #endif
    Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
    RadioEvents.TxDone = OnTxDone;
    RadioEvents.TxTimeout = OnTxTimeout;
    RadioEvents.RxDone = OnRxDone;
    Radio.Init(&RadioEvents);
    Radio.SetChannel(RF_FREQUENCY);
    Radio.SetTxConfig(MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
                              LORA_SPREADING_FACTOR, LORA_CODINGRATE,
                              LORA_PREAMBLE_LENGTH, LORA_FIX_LENGTH_PAYLOAD_ON,
                              true, 0, 0, LORA_IQ_INVERSION_ON, 3000);
    Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR,
                              LORA_CODINGRATE, 0, LORA_PREAMBLE_LENGTH,
                              0, LORA_FIX_LENGTH_PAYLOAD_ON,
                              0, true, 0, 0, LORA_IQ_INVERSION_ON, true);
    state = STATE_RX;
    Radio.Rx(RX_TIMEOUT_VALUE);
}

void VextON(void) {
    pinMode(Vext, OUTPUT);
    digitalWrite(Vext, LOW);
}

void VextOFF(void) {
    pinMode(Vext, OUTPUT);
    digitalWrite(Vext, HIGH);
}

void interrupt_GPIO0() {
    static unsigned long last_interrupt_time = 0;
    unsigned long interrupt_time = millis();
    if (interrupt_time - last_interrupt_time > 200) {
        interrupt_flag = true;
        lastButtonPressTime = interrupt_time;
    }
    last_interrupt_time = interrupt_time;
}

void setCpuMaxSpeed() {
    // Run at 240 MHz for fast processing during command execution/Wi-Fi communication
    if (getCpuFrequencyMhz() != 240) {
        setCpuFrequencyMhz(240);
        #ifdef DEBUG
        Serial.println("CPU set to 240MHz.");
        #endif
    }
}

void setCpuPowerSaveSpeed() {
    // Run at 40 MHz for power savings during idle time
    if (getCpuFrequencyMhz() != 80) {
        setCpuFrequencyMhz(80);
        #ifdef DEBUG
        Serial.println("CPU set to 80MHz (Power Save).");
        #endif
    }
}

void exitPowerSaving() {
    
    // 1. Restore CPU Speed
    setCpuMaxSpeed();

    // 2. Restore Peripheral Power (VextON)
    if (isPowerSavingActive) { // Only do this if it was actually sleeping
        VextON();
        delay(10); // Wait for Vext to stabilize
        
        // 3. Restore OLED/LoRa
        factory_display.begin(); // Re-initialize display after power-up
        factory_display.setFont(u8g2_font_helvR08_tr);
        factory_display.setPowerSave(0);
        factory_display.clearBuffer();
        drawWifiIcon(); // Redraw Wi-Fi status

/* only display to be turned back ON

        // 4. Restart LoRa Radio (optional, but good practice before TX)
        lora_init(); // This also sets state = STATE_RX

        // 5. Turn OFF Wi-Fi Modem Sleep for fast TX/RX
        WiFi.setSleep(WIFI_PS_NONE);
        #ifdef DEBUG
        Serial.println("Exiting power saving. Wi-Fi set to Normal mode.");
        #endif
// only display to be turned back ON*/

        isPowerSavingActive = false;
        updateBottomRow("Waking up...");
    }
}

void enterPowerSaving() {
    
    if (provisioningActive) {
        return; // Skip power saving and stay awake
    }

    isPowerSavingActive=true;

    #ifdef DEBUG
    Serial.println("Entering power saving (Modem/Light Sleep emulation)...");
    Serial.println("OLED power turned OFF (VextOFF).");
    #endif

    // 1. Manually Power Down the OLED Display
    // VextOFF() turns off the power regulator for the OLED/LoRa module.
    // This is the most effective way to save power on the Heltec board.
    factory_display.clearBuffer();
    factory_display.sendBuffer();
    factory_display.setPowerSave(1); // Sends SSD1306 command to turn off
    delay(5); // Small delay to ensure command executes before VextOFF

    VextOFF(); 

/*Only display to be powered down

    // 2. Power Down the LoRa Radio
    Radio.Sleep();
    
    // 3. Power Down LoRa-related SPI Interface (Optional but good practice)
    // We can skip SPI.end() if other peripherals use SPI, but since LoRa is dormant, 
    // it's generally safe on the Heltec boards after the Radio is put to sleep.
    //SPI.end();

    // 4. Set LoRa and Buzzer Pins to INPUT/LOW for minimum leakage
    // Keep BUZZER_PIN LOW to prevent noise. LoRa pins are less critical
    // since Vext is off, but setting them to INPUT with a pull-down is safer.
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW); // Ensure the buzzer is quiet
    pinMode(BUZZER_PIN, INPUT);     // Switch to input for minimum draw

    // The LoRa pin inputs are mostly handled by Radio.Sleep() and VextOFF().

    // 5. Trigger System-Level Wi-Fi Power Save (Modem Sleep)
    // This tells the Wi-Fi modem to sleep between DTIM cycles, which is Blynk's default mode.
    // We explicitly call setSleep to ensure the minimum power state for the modem.
    // WIFI_PS_MAX_MODEM: Modem Sleep (Keeps connection, minimizes power)
    
        /*Begin 
        //leaving this disabled to avoid Blynk going offline
        WiFi.setSleep(WIFI_PS_MAX_MODEM);

        #ifdef DEBUG
        Serial.println("Wi-Fi set to Modem Sleep mode.");
        #endif
        End */
    
    // 6. Use Light Sleep for the CPU (Optional, but highly effective)
    // Light sleep stops the CPU clock but leaves the Wi-Fi/RTC running.
    // We should only use this if we don't have Blynk/Timer tasks that need to run immediately.
    // Since Blynk.run() needs to be called often, a short light sleep may be disruptive.
    
    // Instead of light sleep, we simply run the Blynk loop frequently and rely
    // on the Wi-Fi modem sleep and the manual peripheral shutdown (OLED, LoRa)
    // to achieve power savings.

    // No esp_deep_sleep_start() or esp_light_sleep_start() is called here.
    // The system remains in a responsive, low-power mode, ready for the next Blynk/button event.


    //Set the CPU to 80Mhz clock to reduce power consumption
//    setCpuPowerSaveSpeed();
// Only display to be powered down*/

}

// BLYNK Event: Executed when the device successfully connects to the Blynk cloud
BLYNK_CONNECTED() {
    persistBlynkEvent("connected");
    #ifdef DEBUG
    Serial.printf("Blynk Connected. WiFi=%d IP=%s RSSI=%d\n", WiFi.status(), WiFi.localIP().toString().c_str(), WiFi.RSSI());
    #endif
    //updateBottomRow("Blynk READY!");
    drawWifiIcon();
    wifiRetryAttempted = false; // Reset retry flag on success
}

BLYNK_DISCONNECTED() {
    persistBlynkEvent("disconnected");
    #ifdef DEBUG
    Serial.printf("Blynk Disconnected. WiFi=%d IP=%s RSSI=%d\n", WiFi.status(), WiFi.localIP().toString().c_str(), WiFi.RSSI());
    #endif
    drawWifiIcon();
}

// BLYNK Command Trigger Function
BLYNK_WRITE(V0) { // Assuming V0 is the virtual pin for the gate command button
    if (param.asInt() == 1) {
        // Only trigger TX if not already busy
        if (state != STATE_TX_WAKEUP && state != STATE_TX_COMMAND && state != STATE_ANIMATING) {
            blynk_command_flag = true; // Set flag to process in loop()
        }
    }
}

void blynk_command_trigger() {
    if (blynk_command_flag) {
        blynk_command_flag = false;
        
        #ifdef DEBUG
        Serial.println("Blynk Command Received - Starting TX");
        #endif

        if (isPowerSavingActive) exitPowerSaving();

        handleProcessedRequest(false); //Clear the status
        
        state = STATE_TX_WAKEUP;
        lastButtonPressTime = millis();
    }
}

// Call this function after the Heltec module successfully processes the request
// and receives its transmission ACK.
void handleProcessedRequest(bool ACK_STATUS) {
 
    // Send the status update to Blynk V5
    if (Blynk.connected()) {
        Blynk.virtualWrite(BLYNK_STATUS_PIN, ACK_STATUS);
    }
}

// Periodic Wi-Fi Reconnect Check **
void wifi_reconnect_check() {
    if (WiFi.status() != WL_CONNECTED) {
        #ifdef DEBUG
        Serial.println("WiFi not connected. Retrying connection...");
        #endif
        WiFi.disconnect(false, false);
        WiFi.mode(WIFI_STA);
        WiFi.begin();
    } else {
        // If connected, ensure the icon is correct; Blynk reconnect is handled in loop() with a short timeout.
        if (!Blynk.connected()) {
            #ifdef DEBUG
            Serial.println("WiFi is up, but Blynk is down. Reconnect will be attempted in loop().");
            #endif
        }
    }
    drawWifiIcon();
}

void startProvisioning() {
    
    // 0. Set the flag to block power saving
    provisioningActive = true;

    // 1. Initialise the BLE Provisioning Service
    // The provision library will automatically start an internal Wi-Fi connection
    // attempt once credentials are received.
    WiFiProv.beginProvision(
        WIFI_PROV_SCHEME_BLE, 
        WIFI_PROV_SCHEME_HANDLER_FREE_BTDM, 
        WIFI_PROV_SECURITY_1, 
        PROV_POP_KEY, 
        PROV_SERVICE_NAME
    );

    #ifdef DEBUG
    Serial.printf("BLE Provisioning started. Connect to '%s' with PoP '%s'\n", PROV_SERVICE_NAME, PROV_POP_KEY);
    #endif

    updateBottomRow("Setup Mode...");
    factory_display.drawStr(0, 60, "BLE Setup!");
    factory_display.drawStr(0, 80, "PoP: 1234");
    factory_display.sendBuffer();

    // 2. Blocking Loop to wait for Provisioning to Complete AND Wi-Fi to Connect
    unsigned long startTime = millis();
    const unsigned long PROV_TIMEOUT = 2L * 60UL * 1000UL; // 2min

    // Loop until connected or timeout
    while (WiFi.status() != WL_CONNECTED  && ((millis() - startTime) < PROV_TIMEOUT)) {
        
        // This is a simple wait for the background provisioning process
        // to complete and the Wi-Fi connection to succeed.
 
        // Display a simple animation while waiting (optional)
        if (millis() % 2000 < 1000) {
            drawWifiIcon(); // Flashing icon (on/off) while provisioning
        } else {
            clearWifiIcon(); 
        }

        delay(1000); // Wait longer to reduce loop iterations during provisioning
    }

    //Reset the flag upon exit
    provisioningActive = false; // Reset regardless of success/failure

    if (WiFi.status() == WL_CONNECTED) {
        #ifdef DEBUG
        Serial.println("\nProvisioning successful and WiFi connected!");
        #endif
        updateBottomRow("SUCCESS!");

        // The WiFiProv library typically cleans up and shuts down the BLE
        // service automatically upon successful Wi-Fi connection.
        // We will rely on that automatic shutdown to save power.        
        wifi_prov_mgr_stop_provisioning();

        // Display final message
        factory_display.clearBuffer();
        factory_display.drawStr(0, 60, "SETUP COMPLETE!");
        factory_display.drawStr(0, 80, "RESTARTING...");
        factory_display.sendBuffer();
        
        // CRITICAL STEP 3: Wait briefly and perform the restart
        delay(3000); 
        ESP.restart(); // Forces a clean boot into the main application logic

        delay(1000); 
    } else {
        // Provisioning timed out after 2min or failed to connect
        #ifdef DEBUG
        Serial.println("\nProvisioning timed out or failed. Entering Local Mode.");
        #endif
        // No need for WiFiProv.endProvision() if the library doesn't expose it.
        // We ensure the BLE radio is off by letting the library go out of scope,
        // but for safety, we assume its internal connection logic is complete.
        updateBottomRow("Timeout.");
        factory_display.clearBuffer();
        //factory_display.drawStr(0, 60, "Setup Timeout!");
        //factory_display.sendBuffer();

        wifi_prov_mgr_stop_provisioning();

    }
}

void connectToWiFi() {
    
    // Attempt to connect using saved credentials (from NVS)
    // WiFi.begin() with no arguments tells the ESP32 to use saved credentials.
    WiFi.begin(); 
    
    #ifdef DEBUG
    Serial.println("Checking NVS for saved WiFi credentials...");
    #endif
    
    long startTime = millis();
    // Try connecting for a maximum of 10 seconds 
    while (WiFi.status() != WL_CONNECTED && ((millis() - startTime) < 10000)) { 
        delay(500);
        #ifdef DEBUG
        Serial.print(".");
        #endif
    }
    
    if (WiFi.status() == WL_CONNECTED) {
        #ifdef DEBUG
        Serial.print("\nWiFi Connected! IP Address: ");
        Serial.println(WiFi.localIP());
        #endif

        // --- BLYNK CONNECTION LOGIC ---
        // Blynk.config() attempts to load a token from NVS first.
        // If no token is found, it uses the hardcoded 'auth' value.
        Blynk.config(auth, BLYNK_SERVER, BLYNK_PORT);

    } else {
        #ifdef DEBUG
        Serial.println("\nWiFi connection failed. Starting BLE Provisioning.");
        #endif
        
        // --- START PROVISIONING ---
        startProvisioning();
    }
}

void factoryResetWifi() {
    Serial.println("--- ABSOLUTE FACTORY RESET: ERASING ENTIRE NVS PARTITION ---");

    // 1. Explicitly stop the Wi-Fi stack entirely.
    WiFi.mode(WIFI_OFF);
    Serial.println("WiFi stack turned OFF.");
    
    // 2. Erase the entire NVS partition. THIS IS THE MOST AGGRESSIVE STEP.
    esp_err_t err = nvs_flash_erase();

    bool success = false;
    if (err == ESP_OK) {
        // NVS must be re-initialized after erasing the flash.
        err = nvs_flash_init();
        if (err == ESP_OK) {
            Serial.println("Entire NVS partition successfully erased and re-initialized.");
            success = true;
        } else {
            Serial.printf("Error re-initializing NVS after erase: %d\n", err);
        }
    } else {
        Serial.printf("Error erasing NVS flash: %d\n", err);
    }

    // ... (Clear display and reboot logic remains the same)
    factory_display.clearBuffer();

    if (success) {
        Serial.println("Final status: ALL credentials wiped. Rebooting to Provisioning.");
        factory_display.drawStr(0, 60, "NVS ERASED");
        factory_display.drawStr(0, 80, "REBOOTING..");
    } else {
        Serial.println("FATAL NVS FAILURE. Cannot guarantee wipe.");
        factory_display.drawStr(0, 60, "ERASE FAILED");
        factory_display.drawStr(0, 80, "Check Serial Log");
    }
    
    factory_display.sendBuffer();
    delay(3000); 
    ESP.restart();
}

void checkFactoryReset() {
    // Modify 0 to the actual pin you use for the factory reset trigger
    const int RESET_PIN = 0; 
    const unsigned long RESET_TIME_MS = 10000; // Hold for 10 seconds

    static unsigned long pressStartTime = 0;
    static bool buttonWasPressed = false;

    // Assuming the button is wired as LOW when pressed (pull-up resistor used)
    if (digitalRead(RESET_PIN) == LOW) { 
        if (!buttonWasPressed) {
            buttonWasPressed = true;
            pressStartTime = millis();
            Serial.println("Button pressed. Hold for 10 seconds to reset.");
        } 
        
        // Show user how long to hold (optional)
        if (buttonWasPressed && (millis() - pressStartTime) < RESET_TIME_MS) {
            // Display countdown or message
        } else if ((millis() - pressStartTime) >= RESET_TIME_MS) {
            // Button has been held for 10 seconds
            factoryResetWifi(); // Execute the reset
        }
    } else {
        // Button is released
        buttonWasPressed = false;
        pressStartTime = 0; 
    }
}

// ---------------------------------------------------------------------------------------------//
//                                  SETUP
// ---------------------------------------------------------------------------------------------//
void setup() {

    setCpuMaxSpeed();

    #ifdef DEBUG
    Serial.begin(115200);
    Serial.printf("\nReset reason: %d\n", (int)esp_reset_reason());
    logPersistedBlynkEvent();
    #endif
    randomSeed(analogRead(0)); 
    VextON();
    delay(100);
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);

    pinMode(0, INPUT_PULLUP);

    attachInterrupt(0, interrupt_GPIO0, FALLING);
    lastButtonPressTime = millis();
    
    factory_display.begin();

    if(esp_sleep_get_wakeup_cause()==0){
        factory_display.clearBuffer();

        //factory_display.drawBitmap(0, 0, 64, 128,lcd_bitmap);
        factory_display.drawXBM(0, 0, 64, 128, lcd_bitmap);
        //factory_display.drawBitmap(0, 0, 64, 128, splash); 
        factory_display.sendBuffer();
        delay(2000);
    }
    
    factory_display.clearBuffer();
    factory_display.setFont(u8g2_font_helvR08_tr);

    connectToWiFi();
    // ------------------------------------------

    // --- NON-BLOCKING WIFI & BLYNK CONNECTION ---
    updateBottomRow("Ready !!");

    drawWifiIcon();

    // Blynk timer to handle non-blocking Blynk/command checks
    timer.setInterval(50L, blynk_command_trigger); 

    // ** NEW: Timer for periodic Wi-Fi re-check/reconnect **
    timer.setInterval(60000L, wifi_reconnect_check); // Check every 60 seconds

    // Timer to update icon in case of unexpected disconnects (every 30 seconds)
    //timer.setInterval(30000L, drawWifiIcon); //Disabling this as 60sec timer already updates wifi icon

    esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();
    #ifdef DEBUG
    Serial.printf("Wake up cause: %d\n", wakeup_reason);
    #endif
    
    lora_init(); // LoRa Initialization
    
    if (wakeup_reason != ESP_SLEEP_WAKEUP_UNDEFINED) {
        delay(100); 
        state = STATE_TX_WAKEUP;
    }

#if ESP_IDF_VERSION_MAJOR >= 5
    {
        esp_task_wdt_config_t wdt_config = {};
        wdt_config.timeout_ms = 30000;
        wdt_config.idle_core_mask = 0;
        wdt_config.trigger_panic = true;
        esp_task_wdt_init(&wdt_config);
    }
#else
    esp_task_wdt_init(30, true);
#endif
    esp_task_wdt_add(NULL);

    #ifdef DEBUG
    Serial.println("Setup complete");
    #endif
}

// ---------------------------------------------------------------------------------------------//
//                                  MAIN LOOP
// ---------------------------------------------------------------------------------------------//
void loop() {
    esp_task_wdt_reset();

    // BLYNK: process when connected; retry connect with bounded timeout when not.
    if (WiFi.status() == WL_CONNECTED) {
        if (Blynk.connected()) {
            Blynk.run();
        } else {
            static unsigned long lastBlynkRetry = 0;
            if (millis() - lastBlynkRetry >= 15000) {
                lastBlynkRetry = millis();
                persistBlynkEvent("connect_attempt");
                #ifdef DEBUG
                Serial.printf("Blynk reconnect attempt. WiFi=%d IP=%s RSSI=%d\n", WiFi.status(), WiFi.localIP().toString().c_str(), WiFi.RSSI());
                #endif
                Blynk.connect(4000);
            }
        }
    }
    timer.run();

    checkFactoryReset();
    
    // 1. Power Saving Check 
    if (!isPowerSavingActive && (unsigned long)(millis() - lastButtonPressTime) >= DEEP_SLEEP_TIMEOUT) {
        //Disabling this for the time being to avoid system going offline from Blynk
        state = LOWPOWER;
        enterPowerSaving();
    }
    // If we're in power saving and the WiFi is connected, we can still run Blynk.
    // If the WiFi status changes while in power saving, the periodic timer will handle the icon update.
    
    // 2. Physical Button Interrupt Check
    if (interrupt_flag) {
        interrupt_flag = false;
        if (digitalRead(0) == 0) {
            if (state != STATE_TX_WAKEUP && state != STATE_TX_COMMAND && state != STATE_ANIMATING) {
                #ifdef DEBUG
                Serial.println("Physical Button Pressed - Starting TX");
                #endif

                if (isPowerSavingActive) exitPowerSaving();
                
                handleProcessedRequest(false); //Update ACK status to Blynk
                txRetryCount = 0;
                
                // Initiate the two-step transmission process
                state = STATE_TX_WAKEUP;
                lastButtonPressTime = millis();
            }
        }
    }

    // 3. Receive Flag Check (For debugging non-ACK packets)
    if (receiveflag && state == LOWPOWER) {
        receiveflag = false;
        #ifdef DEBUG
        Serial.printf("Received non-ACK data: %s\n", decrypted_packet);
        #endif
    }
    
    // 4. SIGNAL ICON CLEARING TIMER CHECK (3000ms after TX) - FAILURE/RETRY PATH
    if (transmitStartTime != 0 && !ackDisplayed && (millis() - transmitStartTime >= 3000)) {
        
        // --- NEW RETRY LOGIC START ---
        if (txRetryCount < MAX_RETRIES) {
            txRetryCount++;
            #ifdef DEBUG
            Serial.printf("ACK Timeout. Retrying transmission sequence #%d...\n", txRetryCount);
            #endif

            // Reset flags and re-initiate the two-step process
            clearSignalIconArea(); // Clear the animated symbol
            animationStep = -1; // Stop the animation logic
            drawStatusTicks(0); // Clear all ticks

            updateBottomRow("Retry..."); 
            transmitStartTime = 0;
            firstTickDisplayed = false; 
            
            // Revert state to start the WAKEUP->COMMAND sequence again
            state = STATE_TX_WAKEUP; 
            
            // Note: VextON/display re-init will be handled by STATE_TX_WAKEUP if power saving is active.
            
        } else {
            // MAX_RETRIES reached. Final failure path.
            #ifdef DEBUG
            Serial.println("Max retries reached. Final TX Timeout, clearing symbol, resetting to RX");
            #endif

            clearSignalIconArea(); // Clear the animated symbol
            animationStep = -1; // Stop the animation logic
            
            // Redraw status without ticks
            updateBottomRow("Failed!");
            drawStatusTicks(0); // <--- Clear all ticks

            handleProcessedRequest(false); //Send final failure status to Blynk
            
            // Reset for next command
            transmitStartTime = 0;
            firstTickDisplayed = false; 
            txRetryCount = 0; // Reset counter for the next button press
            state = STATE_RX;
            Radio.Rx(RX_TIMEOUT_VALUE); // Restart RX listening
        }
    }

    // 5. ACK DISPLAY TIMEOUT CHECK (SUCCESS PATH)
    if (ackDisplayed && (millis() - ackDisplayStart >= ACK_DISPLAY_TIMEOUT) && (state == LOWPOWER || state == STATE_RX)) {
    
    ackDisplayed = false;
    ackReceived = false;
    firstTickDisplayed = false; // <--- Reset the first tick flag on success cleanup
    
    clearSignalIconArea(); // Clear the animated symbol
    // This clears "ACK Rcvd" and prints "Ready !!" (No ticks are drawn permanently now)
    updateBottomRow("Ready !!"); 
    drawStatusTicks(2); //Keeps the ticks displayed

    //handleProcessedRequest(true); //Send ACK to Blynk
    
    factory_display.sendBuffer(); 
    transmitStartTime = 0;
    }

    // ---------------------------------------------------------------------------------------------//
    //                                  STATE MACHINE
    // ---------------------------------------------------------------------------------------------//
    // 6. MAIN STATE MACHINE
    switch (state) {
        case STATE_TX_WAKEUP: { // Initial press, starts WAKEUP TX
            #ifdef DEBUG
            Serial.println("Entering STATE_TX_WAKEUP");
            #endif
            
            if (isPowerSavingActive) exitPowerSaving();

            drawStatusTicks(0); // Clear all ticks

            int randNum = random(0,10000);

            snprintf(txpacket, BUFFER_SIZE, "WAKEUP:%d", randNum);
            txpacket[BUFFER_SIZE - 1] = '\0';
            xor_crypt(txpacket, strlen(txpacket));
            
            Radio.Standby();
            Radio.Send((uint8_t *)txpacket, strlen(txpacket));
            #ifdef DEBUG
            Serial.printf("Sending encrypted WAKEUP:%d\n", randNum);
            #endif

            
            drawWifiIcon(); //update wifi status
            updateBottomRow("Waking...");
            // transmitStartTime is set in OnTxDone when the WAKEUP TX finishes
            wakeupSent = true;
            state = LOWPOWER; // Wait for OnTxDone interrupt
            break;
        }

        case STATE_TX_COMMAND: { // Entered from OnTxDone after WAKEUP TX
            
            // CRITICAL: Non-blocking WAKEUP_GATE_DELAY
            // transmitStartTime was reset in OnTxDone(WAKEUP)
            if (millis() - transmitStartTime < WAKEUP_GATE_DELAY) {
                break; // Still waiting for the delay to pass
            }
            
            // DELAY IS COMPLETE. Now, send the command.
            #ifdef DEBUG
            Serial.println("GATE COMMAND TX initiated after delay."); // Log only when sending
            #endif

            int randNum = random(0,10000); 
            
            snprintf(txpacket, BUFFER_SIZE, "GATE COMMAND:%d", randNum);
            txpacket[BUFFER_SIZE - 1] = '\0';
            xor_crypt(txpacket, strlen(txpacket));
            
            Radio.Standby();
            Radio.Send((uint8_t *)txpacket, strlen(txpacket));
            #ifdef DEBUG
            Serial.printf("Sending encrypted GATE COMMAND:%d\n", randNum); 
            #endif
            updateBottomRow("Tx'ing...."); 
            
            // Start the 3-second ACK timeout timer now that command is sent
            transmitStartTime = millis(); 

            state = LOWPOWER; // Wait for OnTxDone interrupt (for COMMAND)
            break;
        }
        
        case STATE_ANIMATING: { // Entered from OnTxDone after COMMAND TX completes
            // Non-blocking animation control
            if ((millis() - lastAnimationTime >= ANIMATION_DELAY)) {
                
                if (animationStep <= 3) { // Steps 0 (dot) through 3 (arc 3)
                    RemoteSymbol(animationStep);  //Remote symbol                      
                    animationStep++;
                    lastAnimationTime = millis();
                } else {
                    // Animation complete. Clear the symbol and then transition.
                    //clearSignalIconArea(); // Clear symbol upon completion //disabled to retain the remote symbol and it will get cleared once ACK is Rx'ed
                    
                    state = STATE_RX; // Transition to RX now that the animation sequence is done
                    animationStep = -1;     // Stop non-blocking animation
                    // If ACK was missed, the 3-second timeout will handle the cleanup.
                    
                    // No break here, allow fall-through to STATE_RX if the animation just finished
                }
            }
            break;
        }

        case STATE_RX: {
            // Ensure radio is in Rx mode and move to LOWPOWER
            Radio.Rx(RX_TIMEOUT_VALUE);
            state = LOWPOWER;
            break;
        }
        
        case LOWPOWER: {
            // Main state for idling and processing radio interrupts
            Radio.IrqProcess();
            break;
        }
    }
}