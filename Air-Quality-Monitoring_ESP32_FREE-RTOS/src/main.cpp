#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "Adafruit_SHT31.h"
#include "Adafruit_SGP40.h"
#include <ModbusRTU.h>
#include <SoftwareSerial.h>
#include <uRTCLib.h>

/* -------------------- MODBUS CONFIG -------------------- */
#define MODBUS_TX_PIN     14
#define MODBUS_RX_PIN     13
#define MODBUS_DE_PIN     4

#define MODBUS_DEFAULT_SLAVE_ID   1
#define MODBUS_DEFAULT_BAUD       9600

#define MODBUS_DISABLED_VALUE     -9999

// MODBUS Register Addresses - Holding Registers (R/W)
#define HREG_TEMP_ENABLE      0
#define HREG_HUMIDITY_ENABLE  1
#define HREG_PRESSURE_ENABLE  2
#define HREG_AQI_ENABLE       3
#define HREG_TEMP_OFFSET      4
#define HREG_HUMIDITY_OFFSET  5
#define HREG_PRESSURE_OFFSET  6
#define HREG_AQI_OFFSET       7
#define HREG_ALARM_ACK        8
#define HREG_COUNT            9

// MODBUS Register Addresses - Input Registers (R)
#define IREG_TEMP_VALUE       0
#define IREG_HUMIDITY_VALUE   1
#define IREG_PRESSURE_VALUE   2
#define IREG_AQI_VALUE        3
#define IREG_TEMP_UNIT        4
#define IREG_PRESSURE_UNIT    5
#define IREG_COUNT            6

// MODBUS Settings VPs
#define VP_MODBUS_ENABLE      0x5500
#define VP_MODBUS_SLAVE_ID    0x5510
#define VP_MODBUS_BAUD_RATE   0x5530

/* -------------------- DWIN UART CONFIG -------------------- */
#define DWIN_UART Serial2
#define DWIN_RX_PIN 16
#define DWIN_TX_PIN 17
#define DWIN_BAUD   115200

#define DWIN_MAX_FRAME 256

/* -------------------- PRESSURE SENSOR CONFIG -------------------- */
#define PRESSURE_SENSOR_ADDR    0x58
#define PRESSURE_REG_CMD        0x00
#define PRESSURE_CMD_CONVERT    0x0A
#define PRESSURE_REG_PRESS_MSB  0x04
#define PMAX 500.0               // Upper Limit
#define PMIN -500.0              // Lower Limit
#define FULL_SPAN (PMAX - PMIN)  // 1000 Pa
#define DIVISOR_EXPONENT 21  // Change to 24 if values are off by factor of 8
#define DIVISOR pow(2.0, DIVISOR_EXPONENT)
#define NUM_SAMPLE_PA 20  // Number of samples to average for pressure reading

// Conversion constants
#define PA_TO_KPA               0.001f
#define PA_TO_MMH2O             0.10197f  // 1 Pa = 0.10197 mmH2O
bool pressure_ok = false;

/* -------------------- MODBUS GLOBALS -------------------- */
SoftwareSerial modbusSerial(MODBUS_RX_PIN, MODBUS_TX_PIN);
ModbusRTU mb;

bool modbusEnabled = true;          // Default: ON
uint8_t modbusSlaveId = MODBUS_DEFAULT_SLAVE_ID;
uint32_t modbusBaudRate = MODBUS_DEFAULT_BAUD;

// Flag to track if MODBUS needs reinitialization
bool modbusNeedsReinit = false;
bool modbusInternalWrite = false;

/* -------------------- GLOBALS -------------------- */
SemaphoreHandle_t dwinUartMutex;

/* -------------------- EEPROM / PREFERENCES -------------------- */
Preferences preferences;

/* -------------------- SENSORS -------------------- */
Adafruit_SHT31 sht31;
Adafruit_SGP40 sgp;
bool sht31_ok = false;
bool sgp_ok = false;

/* -------------------- VP DATA TYPE -------------------- */
typedef enum {
  VP_TYPE_INT,
  VP_TYPE_STRING
} vp_type_t;

/* -------------------- CALIBRATION & LIMITS STRUCTURE -------------------- */
typedef struct {
  int16_t offset;           // Calibration offset
  int16_t upperLimit;       // Upper limit for alarm
  int16_t lowerLimit;       // Lower limit for alarm
  bool upperLimitSet;       // Is upper limit configured (not "-")
  bool lowerLimitSet;       // Is lower limit configured (not "-")
  bool alarmActive;         // Is alarm currently triggered (value out of limits)
  bool alarmAcknowledged;   // Has alarm been acknowledged by user
  bool dataValid;           // Is sensor data valid (not NaN)
} ParameterConfig;

// Configuration for each parameter (with default values - limits not set)
ParameterConfig tempConfig     = {0, 0, 0, false, false, false, false, false};
ParameterConfig humidityConfig = {0, 0, 0, false, false, false, false, false};
ParameterConfig pressureConfig = {0, 0, 0, false, false, false, false, false};
ParameterConfig aqiConfig      = {0, 0, 0, false, false, false, false, false};
ParameterConfig timeConfig = {0, 0, 0, false, false, false, false, false};

String time_str;

// Current calibrated values (updated in data refresh task)
int currentTempValue = 0;
int currentHumidityValue = 0;
int currentPressureValue = 0;
int currentAqiValue = 0;

// Alarm blink state (toggles every 500ms)
bool alarmBlinkState = false;

// Buzzer sound setting (default: ON)
bool buzzerEnabled = true;

/* -------------------- DATE & TIME VARIABLES -------------------- */
uint8_t rtcYear   = 26;   // 2026 (offset from 2000)
uint8_t rtcMonth  = 1;    // January
uint8_t rtcDay    = 1;    // 1st
uint8_t rtcHour   = 0;    // 00:xx
uint8_t rtcMinute = 0;    // xx:00
uint8_t rtcSecond = 0;    // xx:xx:00

// Mutex for the RTC variables and the DS3231 itself (accessed by multiple tasks)
SemaphoreHandle_t rtcMutex;

// Last minute already shown on the display (used by rtcTask)
volatile uint8_t lastShownMinute = 0;

/* -------------------- PASSWORD CONFIGURATION -------------------- */
#define DEFAULT_SETTINGS_PASSWORD   "123456"
#define ADVANCED_SETTINGS_PASSWORD  "124578"
#define PASSWORD_LENGTH             6

// Settings password (stored in EEPROM, changeable)
char settingsPassword[PASSWORD_LENGTH + 1] = DEFAULT_SETTINGS_PASSWORD;

// Page IDs
#define PAGE_SETTINGS          0x01
#define PAGE_ADVANCED_SETTINGS 0x0A
#define PAGE_DASHBOARD_A         0x08 //Four Widget
#define PAGE_DASHBOARD_B         0x0c //Two Widget
#define PAGE_DASHBOARD_C         0x0d //One Widget
#define PAGE_DASHBOARD_D         0x0e //Three Widget

uint8_t activeDashboardPage = 1;  

void dwinSwitchPage(uint8_t pageId);
void refreshDashboard();
bool readRTCLocked();
bool writeRTCLocked();

void switchDashboardPage(uint8_t pageId)
{
  switch (pageId)
  {
  case 1:
    dwinSwitchPage(PAGE_DASHBOARD_C);
    break;
  case 2:
    dwinSwitchPage(PAGE_DASHBOARD_B);
    break;
  case 3:
    dwinSwitchPage(PAGE_DASHBOARD_D);
    break;
  case 4:
    dwinSwitchPage(PAGE_DASHBOARD_A);
    break;
  
  default:
    dwinSwitchPage(PAGE_DASHBOARD_C);
    break;
  }
}

/* -------------------- VP ADDRESSES -------------------- */
// DWIN RTC Register
#define VP_DWIN_RTC             0x0010

// Calibration Offset VPs (ASCII, 4 bytes)
#define VP_TEMP_CALIBRATION     0x5215
#define VP_PRESSURE_CALIBRATION 0x5225
#define VP_HUMIDITY_CALIBRATION 0x5235
#define VP_AQI_CALIBRATION      0x5245

// Upper Limit VPs (ASCII, 4 bytes)
#define VP_TEMP_UPPER_LIMIT     0x5112
#define VP_PRESSURE_UPPER_LIMIT 0x5122
#define VP_HUMIDITY_UPPER_LIMIT 0x5132
#define VP_AQI_UPPER_LIMIT      0x5142

// Lower Limit VPs (ASCII, 4 bytes)
#define VP_TEMP_LOWER_LIMIT     0x5115
#define VP_PRESSURE_LOWER_LIMIT 0x5125
#define VP_HUMIDITY_LOWER_LIMIT 0x5135
#define VP_AQI_LOWER_LIMIT      0x5145

// Buzzer register address
#define DWIN_BUZZER_VP          0x00A0
#define DWIN_BUZZER_ON          0x000F

// Password VPs (ASCII, 6 bytes)
#define VP_SETTINGS_PASSWORD_ENTRY    0x5350
#define VP_SETTINGS_PASSWORD_CHANGE   0x5360
#define VP_ADVANCED_PASSWORD_ENTRY    0x5370

// Alarm Acknowledge VP
#define VP_ALARM_ACK            0x5001

// Buzzer Sound Setting VP
#define VP_BUZZER_SETTING       0x5151

// Date & Time Input VPs (ASCII)
#define VP_DATE_INPUT           0x5410
#define VP_TIME_INPUT           0x5430

// Factory Reset VP
#define VP_FACTORY_RESET        0x5550

// Username VP
#define VP_USERNAME             0x5440
#define USERNAME_MAX_LENGTH     15
#define DEFAULT_USERNAME        "Name"

// Display Initialization Delay (ms)
#define DISPLAY_INIT_DELAY      2000

// Display reset parameters
#define VP_DISPLAY_RESET            0x0004
#define DISPLAY_RESET_COMMAND       1437227685  // 0x55aa5aa5 = 1443722685 in decimal
#define DISPLAY_RESET_CMD_LENGTH    4

// Parameters of RTC clock
#define RTC_I2C_ADDRESS 0x68
uRTCLib rtc(RTC_I2C_ADDRESS);
bool rtcInit = false;

// Username (stored in EEPROM)
char username[USERNAME_MAX_LENGTH + 1] = DEFAULT_USERNAME;

// Flag to track if page was switched (to trigger refresh)
bool pageSwitched = false;

// Acknowledgement Push button variable
#define BUTTON_ACK_PIN          18
#define BUTTON_DEBOUNCE_MS      100

volatile bool alarmAckButtonPressed = false;
volatile unsigned long lastButtonPressTime = 0;

/* -------------------- BUTTON INTERRUPT SERVICE ROUTINE -------------------- */
void IRAM_ATTR buttonAckISR() {
  unsigned long currentTime = millis();
  
  // Debounce check
  if (currentTime - lastButtonPressTime > BUTTON_DEBOUNCE_MS) {
    alarmAckButtonPressed = true;
    lastButtonPressTime = currentTime;
  }
}

/* -------------------- VP TYPE MAP -------------------- */
vp_type_t getVpType(uint16_t vp) {
  switch (vp) {
    // Data VPs (Text/ASCII)
    case 0x5012:
    case 0x5022:
    case 0x5032:
    case 0x5042:
    // Calibration VPs (Text/ASCII)
    case VP_TEMP_CALIBRATION:
    case VP_HUMIDITY_CALIBRATION:
    case VP_PRESSURE_CALIBRATION:
    case VP_AQI_CALIBRATION:
    // Upper Limit VPs (Text/ASCII)
    case VP_TEMP_UPPER_LIMIT:
    case VP_HUMIDITY_UPPER_LIMIT:
    case VP_PRESSURE_UPPER_LIMIT:
    case VP_AQI_UPPER_LIMIT:
    // Lower Limit VPs (Text/ASCII)
    case VP_TEMP_LOWER_LIMIT:
    case VP_HUMIDITY_LOWER_LIMIT:
    case VP_PRESSURE_LOWER_LIMIT:
    case VP_AQI_LOWER_LIMIT:
    // Password VPs (Text/ASCII)
    case VP_SETTINGS_PASSWORD_ENTRY:
    case VP_SETTINGS_PASSWORD_CHANGE:
    case VP_ADVANCED_PASSWORD_ENTRY:
    // Date & Time VPs (Text/ASCII)
    case VP_DATE_INPUT:
    case VP_TIME_INPUT:
    case VP_MODBUS_SLAVE_ID:
    case VP_MODBUS_BAUD_RATE:
    // Factory Reset VP (Text/ASCII)
    case VP_FACTORY_RESET:
        // Username VP (Text/ASCII)
    case VP_USERNAME:
      return VP_TYPE_STRING;

    // MODBUS Enable VP (INT)
    
    // Settings VPs (INT)
    case 0x5110:  // Temp unit
    case 0x5111:  // Temp enable
    case 0x5120:  // Pressure unit
    case 0x5121:  // Pressure enable
    case 0x5131:  // Humidity enable
    case 0x5141:  // AQI enable
    case VP_ALARM_ACK:      // Alarm acknowledge button
    case VP_BUZZER_SETTING: // Buzzer sound on/off
    case VP_MODBUS_ENABLE:
      return VP_TYPE_INT;

    default:
      return VP_TYPE_INT;
  }
}

void dwinSendVP(uint16_t vp, const uint8_t *data, uint8_t length) {
  if (data == NULL || length == 0 || length > 240) {
    return;
  }

  uint8_t frame[6 + length];
  frame[0] = 0x5A;
  frame[1] = 0xA5;
  frame[2] = 3 + length;
  frame[3] = 0x82;
  frame[4] = vp >> 8;
  frame[5] = vp & 0xFF;
  memcpy(&frame[6], data, length);

  if (xSemaphoreTake(dwinUartMutex, portMAX_DELAY) == pdTRUE) {
    DWIN_UART.write(frame, sizeof(frame));
    DWIN_UART.flush();
    xSemaphoreGive(dwinUartMutex);
  }
}

/* -------------------- HELPER FUNCTIONS -------------------- */
void dwinSendVP_u16(uint16_t vp, uint16_t value) {
  uint8_t data[2] = {(uint8_t)(value >> 8), (uint8_t)(value & 0xFF)};
  dwinSendVP(vp, data, 2);
}

/* -------------------- USERNAME FUNCTIONS -------------------- */
void loadUsernameFromEEPROM() {
  preferences.begin("settings", true);  // Read-only mode
  String storedUsername = preferences.getString("username", DEFAULT_USERNAME);
  preferences.end();

  // Copy to username array
  strncpy(username, storedUsername.c_str(), USERNAME_MAX_LENGTH);
  username[USERNAME_MAX_LENGTH] = '\0';

  Serial.printf("[EEPROM] Loaded username: %s\n", username);
}

void saveUsernameToEEPROM(const char *newUsername) {
  if (newUsername == NULL) return;
  
  preferences.begin("settings", false);  // Read-write mode
  preferences.putString("username", newUsername);
  preferences.end();

  // Update local copy
  strncpy(username, newUsername, USERNAME_MAX_LENGTH);
  username[USERNAME_MAX_LENGTH] = '\0';

  Serial.printf("[EEPROM] Saved username: %s\n", username);
}

void sendUsernameToDwin() {
  uint8_t dataBytes[USERNAME_MAX_LENGTH + 1];
  memset(dataBytes, 0xFF, sizeof(dataBytes));
  
  size_t len = strlen(username);
  if (len > USERNAME_MAX_LENGTH) len = USERNAME_MAX_LENGTH;
  memcpy(dataBytes, username, len);
  
  dwinSendVP(VP_USERNAME, dataBytes, USERNAME_MAX_LENGTH);
  Serial.printf("[DWIN] Sent username: %s\n", username);
}

/* -------------------- DWIN SWITCH PAGE -------------------- */
void dwinSwitchPage(uint8_t pageId) {
  // Command format: 5A A5 07 82 00 84 5A 01 00 XX (XX = page ID)
  uint8_t frame[10] = {
    0x5A, 0xA5, 0x07,
    0x82,
    0x00, 0x84,
    0x5A, 0x01,
    0x00, pageId
  };

  if (xSemaphoreTake(dwinUartMutex, portMAX_DELAY) == pdTRUE) {
    DWIN_UART.write(frame, sizeof(frame));
    DWIN_UART.flush();
    xSemaphoreGive(dwinUartMutex);
  }

  Serial.printf("[PAGE] Switched to page %d\n", pageId);
}

/* -------------------- DWIN READ VP -------------------- */
void dwinReadVP(uint16_t vp, uint8_t wordCount) {
  if (wordCount == 0 || wordCount > 120) return;

  uint8_t frame[7] = {
    0x5A, 0xA5, 4,
    0x83,
    (uint8_t)(vp >> 8), (uint8_t)(vp & 0xFF),
    wordCount
  };

  if (xSemaphoreTake(dwinUartMutex, portMAX_DELAY) == pdTRUE) {
    DWIN_UART.write(frame, sizeof(frame));
    DWIN_UART.flush();
    xSemaphoreGive(dwinUartMutex);
  }
}

/* -------------------- DATE & TIME FUNCTIONS -------------------- */

// Check if year is leap year (year is offset from 2000, e.g., 26 = 2026)
bool isLeapYear(uint8_t year) {
  uint16_t fullYear = 2000 + year;
  return (fullYear % 4 == 0 && fullYear % 100 != 0) || (fullYear % 400 == 0);
}

// Get days in month
uint8_t getDaysInMonth(uint8_t month, uint8_t year) {
  switch (month) {
    case 1:  return 31;  // January
    case 2:  return isLeapYear(year) ? 29 : 28;  // February
    case 3:  return 31;  // March
    case 4:  return 30;  // April
    case 5:  return 31;  // May
    case 6:  return 30;  // June
    case 7:  return 31;  // July
    case 8:  return 31;  // August
    case 9:  return 30;  // September
    case 10: return 31;  // October
    case 11: return 30;  // November
    case 12: return 31;  // December
    default: return 31;
  }
}

// Send current date/time to DWIN RTC register
void dwinUpdateRTC() {
  // Command: 5A A5 0B 82 00 10 [YY] [MM] [DD] [WW] [HH] [mm] [ss] 00
  uint8_t frame[14] = {
    0x5A, 0xA5, 0x0B,
    0x82,
    0x00, 0x10,
    rtcYear,
    rtcMonth,
    rtcDay,
    0x00,       // Week day (not used)
    rtcHour,
    rtcMinute,
    rtcSecond,
    0x00        // End byte
  };

  time_str = (rtcHour < 10 ? "0" : "") + String(rtcHour) + ":" +
             (rtcMinute < 10 ? "0" : "") + String(rtcMinute);
  Serial.printf("[RTC] Updated DWIN RTC: %s\n", time_str.c_str());

  if (xSemaphoreTake(dwinUartMutex, portMAX_DELAY) == pdTRUE) {
    DWIN_UART.write(frame, sizeof(frame));
    DWIN_UART.flush();
    xSemaphoreGive(dwinUartMutex);
  }
}

// Parse date string "DD/MM/YYYY" and update RTC
bool parseDateInput(const char *text) {
  if (text == NULL || strlen(text) < 10) return false;

  // Expected format: DD/MM/YYYY (e.g., "01/02/2026")
  int day, month, year;
  
  if (sscanf(text, "%d/%d/%d", &day, &month, &year) != 3) {
    Serial.println("[RTC] Failed to parse date format");
    return false;
  }

  // Validate ranges
  if (year < 2000 || year > 2099) {
    Serial.printf("[RTC] Invalid year: %d\n", year);
    return false;
  }
  if (month < 1 || month > 12) {
    Serial.printf("[RTC] Invalid month: %d\n", month);
    return false;
  }
  
  uint8_t yearOffset = year - 2000;
  uint8_t maxDays = getDaysInMonth(month, yearOffset);
  
  if (day < 1 || day > maxDays) {
    Serial.printf("[RTC] Invalid day: %d (max %d for month %d)\n", day, maxDays, month);
    return false;
  }

  // Update RTC variables and the RTC module with mutex protection
  bool saved = false;
  if (xSemaphoreTake(rtcMutex, portMAX_DELAY) == pdTRUE) {
    readRTCLocked();  // Get the current time, so only the date changes
    rtcYear = yearOffset;
    rtcMonth = month;
    rtcDay = day;
    saved = writeRTCLocked();
    xSemaphoreGive(rtcMutex);
  }
  if (!saved) return false;

  Serial.printf("[RTC] Date set to: %02d/%02d/%04d\n", rtcDay, rtcMonth, 2000 + rtcYear);
  
  // Immediately update display
  dwinUpdateRTC();
  refreshDashboard();  // Refresh dashboard to reflect new date
  
  return true;
}

// Parse time string "HH;MM" and update RTC
bool parseTimeInput(const char *text) {
  if (text == NULL || strlen(text) < 5) return false;

  // Expected format: HH;MM (e.g., "01;02")
  int hour, minute;
  
  if (sscanf(text, "%d;%d", &hour, &minute) != 2) {
    Serial.println("[RTC] Failed to parse time format");
    return false;
  }

  // Validate ranges
  if (hour < 0 || hour > 23) {
    Serial.printf("[RTC] Invalid hour: %d\n", hour);
    return false;
  }
  if (minute < 0 || minute > 59) {
    Serial.printf("[RTC] Invalid minute: %d\n", minute);
    return false;
  }

  // Update RTC variables and the RTC module with mutex protection
  bool saved = false;
  if (xSemaphoreTake(rtcMutex, portMAX_DELAY) == pdTRUE) {
    readRTCLocked();  // Get the current date, so only the time changes
    rtcHour = hour;
    rtcMinute = minute;
    rtcSecond = 0;  // Reset seconds to 0
    saved = writeRTCLocked();
    lastShownMinute = rtcMinute;  // Display is updated below
    xSemaphoreGive(rtcMutex);
  }
  if (!saved) return false;

  Serial.printf("[RTC] Time set to: %02d:%02d:00\n", rtcHour, rtcMinute);
  
  // Immediately update display
  dwinUpdateRTC();
  refreshDashboard();  // Refresh dashboard to reflect new time
  return true;
}

// Day of week for the DS3231: 1 = Sunday ... 7 = Saturday
uint8_t getDayOfWeek(uint8_t day, uint8_t month, uint8_t year) {
  static const uint8_t t[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
  uint16_t y = 2000 + year;
  if (month < 3) y--;
  return (y + y / 4 - y / 100 + y / 400 + t[month - 1] + day) % 7 + 1;
}

// Copy the RTC module time into the variables. Caller must hold rtcMutex.
bool readRTCLocked() {
  if (!rtcInit) return false;

  // Keep the previous values if the read fails or returns garbage
  if (!rtc.refresh()) return false;
  if (rtc.month() < 1 || rtc.month() > 12 || rtc.day() < 1 || rtc.day() > 31 ||
      rtc.hour() > 23 || rtc.minute() > 59 || rtc.second() > 59) return false;

  rtcYear = rtc.year();
  rtcMonth = rtc.month();
  rtcDay = rtc.day();
  rtcHour = rtc.hour();
  rtcMinute = rtc.minute();
  rtcSecond = rtc.second();
  return true;
}

// Write the variables into the RTC module. Caller must hold rtcMutex.
bool writeRTCLocked() {
  if (!rtcInit) return true;  // No module: time is kept in software only

  // rtc.set() reports no errors, so check that the module answers first
  Wire.beginTransmission(RTC_I2C_ADDRESS);
  if (Wire.endTransmission() != 0) {
    Serial.println("[RTC] Write failed: DS3231 not responding");
    return false;
  }

  rtc.set(rtcSecond, rtcMinute, rtcHour,
          getDayOfWeek(rtcDay, rtcMonth, rtcYear),
          rtcDay, rtcMonth, rtcYear);
  rtc.lostPowerClear();  // Time is valid again
  Serial.println("[RTC] DS3231 updated");
  return true;
}

// Refresh RTC variables from the module
bool refreshRTC() {
  bool ok = false;
  if (xSemaphoreTake(rtcMutex, portMAX_DELAY) == pdTRUE) {
    ok = readRTCLocked();
    xSemaphoreGive(rtcMutex);
  }
  return ok;
}

// Initialize RTC DS3231
bool initRTC() {
  Wire.begin();
  
  // Check if RTC is responding
  Wire.beginTransmission(RTC_I2C_ADDRESS);
  if (Wire.endTransmission() != 0) {
    Serial.println("[ERROR] DS3231 not found on I2C bus");
    return false;
  }

  URTCLIB_WIRE.begin();

  Serial.println("[OK] DS3231 RTC initialized successfully");
  return true;
}

// Increment time by 1 second (called every second)
void rtcTick() {
  if (xSemaphoreTake(rtcMutex, portMAX_DELAY) == pdTRUE) {
    rtcSecond++;
    
    if (rtcSecond >= 60) {
      rtcSecond = 0;
      rtcMinute++;
      
      if (rtcMinute >= 60) {
        rtcMinute = 0;
        rtcHour++;
        
        if (rtcHour >= 24) {
          rtcHour = 0;
          rtcDay++;
          
          uint8_t maxDays = getDaysInMonth(rtcMonth, rtcYear);
          if (rtcDay > maxDays) {
            rtcDay = 1;
            rtcMonth++;
            
            if (rtcMonth > 12) {
              rtcMonth = 1;
              rtcYear++;
              
              // Handle year overflow (99 -> 0)
              if (rtcYear > 99) {
                rtcYear = 0;
              }
            }
          }
        }
      }
    }
    
    xSemaphoreGive(rtcMutex);
  }
}

/* -------------------- RTC TASK -------------------- */
void rtcTask(void *pvParameters) {
  lastShownMinute = rtcMinute;  // setup() has already shown this minute

  while (1) {
    
    if (rtcInit) refreshRTC();  // Time comes from the RTC module
    else rtcTick();             // No module: keep time in software
    
    // Update display whenever the minute changes
    if (rtcMinute != lastShownMinute) {
      lastShownMinute = rtcMinute;
      dwinUpdateRTC();
      Serial.printf("[RTC] %02d/%02d/%04d %02d:%02d:%02d\n", 
                    rtcDay, rtcMonth, 2000 + rtcYear, 
                    rtcHour, rtcMinute, rtcSecond);
      refreshDashboard();  // Refresh dashboard to reflect new time
      // Navigate to dashboard page in every 2 minutes
      if(pageSwitched){
        // activeDashboardPage ? dwinSwitchPage(PAGE_DASHBOARD_A) : dwinSwitchPage(PAGE_DASHBOARD_B);
        switchDashboardPage(activeDashboardPage);
        pageSwitched = false;
      }else pageSwitched++;
    }
    
    vTaskDelay(pdMS_TO_TICKS(1000));  // 1 second delay
  }
}

/* -------------------- PASSWORD FUNCTIONS -------------------- */
void loadPasswordFromEEPROM() {
  preferences.begin("settings", true);  // Read-only mode
  String storedPassword = preferences.getString("password", DEFAULT_SETTINGS_PASSWORD);
  preferences.end();

  // Copy to settingsPassword array
  strncpy(settingsPassword, storedPassword.c_str(), PASSWORD_LENGTH);
  settingsPassword[PASSWORD_LENGTH] = '\0';

  Serial.printf("[EEPROM] Loaded settings password: %s\n", settingsPassword);
}

void savePasswordToEEPROM(const char *newPassword) {
  preferences.begin("settings", false);  // Read-write mode
  preferences.putString("password", newPassword);
  preferences.end();

  // Update local copy
  strncpy(settingsPassword, newPassword, PASSWORD_LENGTH);
  settingsPassword[PASSWORD_LENGTH] = '\0';

  Serial.printf("[EEPROM] Saved new settings password: %s\n", settingsPassword);
}

bool validatePassword(const char *enteredPassword, const char *correctPassword) {
  if (enteredPassword == NULL || correctPassword == NULL) return false;
  return (strncmp(enteredPassword, correctPassword, PASSWORD_LENGTH) == 0);
}

bool isValidPasswordFormat(const char *password) {
  if (password == NULL) return false;
  
  size_t len = strlen(password);
  if (len != PASSWORD_LENGTH) return false;
  
  // Check all characters are digits
  for (size_t i = 0; i < len; i++) {
    if (password[i] < '0' || password[i] > '9') return false;
  }
  
  return true;
}

/* -------------------- ALARM ACKNOWLEDGE FUNCTION -------------------- */
void acknowledgeAllAlarms() {
  bool anyAlarmAcknowledged = false;

  // Acknowledge temperature alarm if active
  if (tempConfig.alarmActive && !tempConfig.alarmAcknowledged) {
    tempConfig.alarmAcknowledged = true;
    anyAlarmAcknowledged = true;
    Serial.println("[ACK] Temperature alarm acknowledged");
  }

  // Acknowledge humidity alarm if active
  if (humidityConfig.alarmActive && !humidityConfig.alarmAcknowledged) {
    humidityConfig.alarmAcknowledged = true;
    anyAlarmAcknowledged = true;
    Serial.println("[ACK] Humidity alarm acknowledged");
  }

  // Acknowledge pressure alarm if active
  if (pressureConfig.alarmActive && !pressureConfig.alarmAcknowledged) {
    pressureConfig.alarmAcknowledged = true;
    anyAlarmAcknowledged = true;
    Serial.println("[ACK] Pressure alarm acknowledged");
  }

  // Acknowledge AQI alarm if active
  if (aqiConfig.alarmActive && !aqiConfig.alarmAcknowledged) {
    aqiConfig.alarmAcknowledged = true;
    anyAlarmAcknowledged = true;
    Serial.println("[ACK] AQI alarm acknowledged");
  }

  if (anyAlarmAcknowledged) {
    Serial.println("[ACK] All active alarms acknowledged");
  } else {
    Serial.println("[ACK] No active alarms to acknowledge");
  }
}

/* -------------------- PAGE 8 WIDGET CONFIG -------------------- */
typedef enum {
  PARAM_BLANK = 0,
  PARAM_PRESSURE = 1,
  PARAM_TEMPERATURE = 2,
  PARAM_HUMIDITY = 3,
  PARAM_AQI = 4,
  PARAM_TIME = 5
} ParameterType;

typedef enum {
  UNIT_F = 0,
  UNIT_C = 1,
  UNIT_MMH2O = 2,
  UNIT_RH = 4,
  UNIT_PA = 3,
  UNIT_AM = 5,
  UNIT_PM = 6,
  UNIT_BLANK = 7
} UnitType;

struct WidgetVPs {
  uint16_t typeVp;
  uint16_t unitVp;
  uint16_t dataVp;
  uint16_t alarmVp;
};

const WidgetVPs widgets[4] = {
  {0x5010, 0x5011, 0x5012, 0x5019},  // A (Top)
  {0x5020, 0x5021, 0x5022, 0x5029},  // B
  {0x5030, 0x5031, 0x5032, 0x5039},  // C
  {0x5040, 0x5041, 0x5042, 0x5049}   // D (Bottom)
};

/*
 * Set a widget.
 * data_str: data string (up to 4 chars), or NULL to fully clear data (all 0xFF)
 */
void setWidget(uint8_t index, ParameterType param, UnitType unit, const char *data_str = "--", uint16_t alarm = 2) {
  if (index >= 4) return;

  const WidgetVPs &w = widgets[index];

  dwinSendVP_u16(w.typeVp, param);
  dwinSendVP_u16(w.unitVp, unit);

  uint8_t dataBytes[4] = {0xFF, 0xFF, 0xFF, 0xFF};
  if (data_str != NULL) {
    size_t len = strlen(data_str);
    if (len > 4) len = 4;
    memcpy(dataBytes, data_str, len);
  }
  dwinSendVP(w.dataVp, dataBytes, 4);

  dwinSendVP_u16(w.alarmVp, alarm);
}

void clearWidget(uint8_t index) {
  setWidget(index, PARAM_BLANK, UNIT_BLANK, NULL, 2);  // NULL → all 0xFF
}

/* -------------------- STATE VARIABLES -------------------- */
bool tempEnabled = false;
bool pressureEnabled = false;
bool humidityEnabled = false;
bool aqiEnabled = false;
bool timeEnabled = false;

UnitType tempUnit = UNIT_C;         // Default °C
UnitType pressureUnit = UNIT_PA; // Default Pa
UnitType timeUnit = UNIT_BLANK; // Default AM

ParameterType shownInWidget[4] = {PARAM_BLANK, PARAM_BLANK, PARAM_BLANK, PARAM_BLANK};

/* -------------------- DASHBOARD REFRESH -------------------- */
void refreshDashboard() {
  ParameterType enabledParams[4];
  uint8_t count = 0;

  if (tempEnabled) enabledParams[count++] = PARAM_TEMPERATURE;
  if (pressureEnabled) enabledParams[count++] = PARAM_PRESSURE;
  if (humidityEnabled) enabledParams[count++] = PARAM_HUMIDITY;
  if (aqiEnabled) enabledParams[count++] = PARAM_AQI;
  if (timeEnabled) enabledParams[count++] = PARAM_TIME;

  // if(count <= 2) {
  //   activeDashboardPage = false;  // Show Dashboard B
  // }
  // else {
  //   activeDashboardPage = true; // Show Dashboard A
  // }
  
  activeDashboardPage = count;

  if(activeDashboardPage == 0) {
    activeDashboardPage = 1;
  }

  // if (count <= 3) {
  //   timeEnabled = true;
  //   enabledParams[count++] = PARAM_TIME;
  // }
  // else {
  //   timeEnabled = false;
  // }

  for (uint8_t i = 0; i < 4; i++) {
    if (i < count) {
      ParameterType param = enabledParams[i];
      UnitType unit;

      switch (param) {
        case PARAM_TEMPERATURE: unit = tempUnit; break;
        case PARAM_PRESSURE:    unit = pressureUnit; break;
        case PARAM_HUMIDITY:    unit = UNIT_RH; break;
        case PARAM_AQI:         unit = UNIT_BLANK; break;
        case PARAM_TIME:        unit = timeUnit; break;
        default:                unit = UNIT_BLANK;
      }

      setWidget(i, param, unit, "--");  // Initial "--" until refresh
      shownInWidget[i] = param;
    } else {
      clearWidget(i);
      shownInWidget[i] = PARAM_BLANK;
    }
  }
}

/* -------------------- CHECK IF STRING IS VALID NUMBER -------------------- */
/*
 * Returns true if the text represents a valid integer (including negative).
 * Returns false if text is "-", empty, or non-numeric.
 */
bool isValidNumber(const char *text) {
  if (text == NULL || text[0] == '\0') return false;
  
  // Skip leading spaces
  while (*text == ' ') text++;
  
  if (*text == '\0') return false;
  
  // Check for just "-" (not a valid number)
  if (text[0] == '-' && text[1] == '\0') return false;
  
  // Check if it's a valid integer format
  const char *p = text;
  
  // Allow leading minus sign
  if (*p == '-') p++;
  
  // Must have at least one digit
  if (*p == '\0') return false;
  
  // Check all remaining characters are digits
  while (*p != '\0') {
    if (*p < '0' || *p > '9') return false;
    p++;
  }
  
  return true;
}

/* -------------------- PARSE ASCII STRING TO INTEGER -------------------- */
int16_t parseAsciiToInt(const char *text) {
  if (!isValidNumber(text)) return 0;
  return (int16_t)atoi(text);
}

/* -------------------- CHECK ALARM CONDITION -------------------- */
/*
 * Checks if value is out of limits.
 * Also resets alarmAcknowledged flag when value returns to normal.
 * Returns true if value is out of limits, false otherwise.
 */
bool checkAlarmCondition(int value, ParameterConfig *config) {
  // No alarm if data is invalid
  if (!config->dataValid) {
    // Reset acknowledged flag when data is invalid
    config->alarmAcknowledged = false;
    return false;
  }
  
  // No alarm if no limits are set
  if (!config->upperLimitSet && !config->lowerLimitSet) {
    config->alarmAcknowledged = false;
    return false;
  }
  
  bool outOfLimits = false;
  
  // Check upper limit (only if set)
  if (config->upperLimitSet && value > config->upperLimit) {
    outOfLimits = true;
  }
  
  // Check lower limit (only if set)
  if (config->lowerLimitSet && value < config->lowerLimit) {
    outOfLimits = true;
  }
  
  // If value is back within limits, reset the acknowledged flag
  // This allows alarm to trigger again if value goes out of limits
  if (!outOfLimits) {
    config->alarmAcknowledged = false;
  }
  
  return outOfLimits;
}

/* -------------------- GET ALARM STATE FOR PARAMETER -------------------- */
/*
 * Returns true if alarm should be actively showing (blinking + buzzer)
 * Alarm shows only if: alarmActive AND NOT alarmAcknowledged
 */
bool shouldShowAlarm(ParameterType param) {
  switch (param) {
    case PARAM_TEMPERATURE: 
      return tempConfig.alarmActive && !tempConfig.alarmAcknowledged;
    case PARAM_PRESSURE:    
      return pressureConfig.alarmActive && !pressureConfig.alarmAcknowledged;
    case PARAM_HUMIDITY:    
      return humidityConfig.alarmActive && !humidityConfig.alarmAcknowledged;
    case PARAM_AQI:         
      return aqiConfig.alarmActive && !aqiConfig.alarmAcknowledged;
    case PARAM_TIME:
      return timeConfig.alarmActive && !timeConfig.alarmAcknowledged;
    default:                
      return false;
  }
}

/* -------------------- ALARM BLINK TASK -------------------- */
void alarmBlinkTask(void *pvParameters) {
  while (1) {
    // Check if ACK button was pressed
    if (alarmAckButtonPressed) {
      alarmAckButtonPressed = false;  // Reset flag
      acknowledgeAllAlarms();
      Serial.println("[BUTTON] Alarm acknowledge button pressed");
    }
    
    // Toggle blink state
    alarmBlinkState = !alarmBlinkState;
    
    bool anyAlarmShowing = false;
    
    // Check each active widget
    for (uint8_t i = 0; i < 4; i++) {
      ParameterType param = shownInWidget[i];
      
      if (param == PARAM_BLANK) {
        // No parameter in this widget, ensure alarm is off
        dwinSendVP_u16(widgets[i].alarmVp, 2);
        continue;
      }
      
      bool showAlarm = shouldShowAlarm(param);
      
      if (showAlarm && buzzerEnabled) {
        // Alarm active and not acknowledged - blink (0 = red line visible, 1 = no red line)
        uint16_t alarmValue = alarmBlinkState ? 2 : 0;
        dwinSendVP_u16(widgets[i].alarmVp, alarmValue);
        anyAlarmShowing = true;
      } else {
        // Alarm not active or acknowledged - ensure alarm is off (no red line)
        dwinSendVP_u16(widgets[i].alarmVp, 2);
      }
    }
    
    // Sound buzzer only if buzzer is enabled AND any alarm is showing
    if (buzzerEnabled && anyAlarmShowing) {
      dwinSendVP_u16(DWIN_BUZZER_VP, DWIN_BUZZER_ON);
    }
    
    vTaskDelay(pdMS_TO_TICKS(500));  // 500ms blink interval
  }
}

/* -------------------- SETTINGS PERSISTENCE FUNCTIONS -------------------- */

// Save all settings to EEPROM
void saveAllSettingsToEEPROM() {
  preferences.begin("settings", false);  // Read-write mode
  
  // Enable states (store as 0=enabled, 1=disabled to match DWIN)
  preferences.putBool("tempEn", tempEnabled);
  preferences.putBool("humEn", humidityEnabled);
  preferences.putBool("presEn", pressureEnabled);
  preferences.putBool("aqiEn", aqiEnabled);
  preferences.putBool("timeEn", timeEnabled);
  
  // Units
  preferences.putUChar("tempUnit", (uint8_t)tempUnit);
  preferences.putUChar("presUnit", (uint8_t)pressureUnit);
  
  // Buzzer
  preferences.putBool("buzzerEn", buzzerEnabled);
  
  // MODBUS Enable
  preferences.putBool("modbusEn", modbusEnabled);
  
  // Calibration offsets
  preferences.putShort("tempOff", tempConfig.offset);
  preferences.putShort("humOff", humidityConfig.offset);
  preferences.putShort("presOff", pressureConfig.offset);
  preferences.putShort("aqiOff", aqiConfig.offset);
  
  // Temperature limits
  preferences.putShort("tempUL", tempConfig.upperLimit);
  preferences.putBool("tempULS", tempConfig.upperLimitSet);
  preferences.putShort("tempLL", tempConfig.lowerLimit);
  preferences.putBool("tempLLS", tempConfig.lowerLimitSet);
  
  // Humidity limits
  preferences.putShort("humUL", humidityConfig.upperLimit);
  preferences.putBool("humULS", humidityConfig.upperLimitSet);
  preferences.putShort("humLL", humidityConfig.lowerLimit);
  preferences.putBool("humLLS", humidityConfig.lowerLimitSet);
  
  // Pressure limits
  preferences.putShort("presUL", pressureConfig.upperLimit);
  preferences.putBool("presULS", pressureConfig.upperLimitSet);
  preferences.putShort("presLL", pressureConfig.lowerLimit);
  preferences.putBool("presLLS", pressureConfig.lowerLimitSet);
  
  // AQI limits
  preferences.putShort("aqiUL", aqiConfig.upperLimit);
  preferences.putBool("aqiULS", aqiConfig.upperLimitSet);
  preferences.putShort("aqiLL", aqiConfig.lowerLimit);
  preferences.putBool("aqiLLS", aqiConfig.lowerLimitSet);
  
  preferences.end();
  
  Serial.println("[EEPROM] All settings saved");
}

// Load all settings from EEPROM
void loadAllSettingsFromEEPROM() {
  preferences.begin("settings", true);  // Read-only mode
  
  // Enable states
  tempEnabled = preferences.getBool("tempEn", false);
  humidityEnabled = preferences.getBool("humEn", false);
  pressureEnabled = preferences.getBool("presEn", false);
  aqiEnabled = preferences.getBool("aqiEn", false);
  timeEnabled = preferences.getBool("timeEn", false);
  // Units
  tempUnit = (UnitType)preferences.getUChar("tempUnit", tempUnit);
  pressureUnit = (UnitType)preferences.getUChar("presUnit", pressureUnit);
  
  // Buzzer
  buzzerEnabled = preferences.getBool("buzzerEn", true);
  
  // MODBUS Enable
  modbusEnabled = preferences.getBool("modbusEn", true);
  
  // Calibration offsets
  tempConfig.offset = preferences.getShort("tempOff", 0);
  humidityConfig.offset = preferences.getShort("humOff", 0);
  pressureConfig.offset = preferences.getShort("presOff", 0);
  aqiConfig.offset = preferences.getShort("aqiOff", 0);
  
  // Temperature limits
  tempConfig.upperLimit = preferences.getShort("tempUL", 0);
  tempConfig.upperLimitSet = preferences.getBool("tempULS", false);
  tempConfig.lowerLimit = preferences.getShort("tempLL", 0);
  tempConfig.lowerLimitSet = preferences.getBool("tempLLS", false);
  
  // Humidity limits
  humidityConfig.upperLimit = preferences.getShort("humUL", 0);
  humidityConfig.upperLimitSet = preferences.getBool("humULS", false);
  humidityConfig.lowerLimit = preferences.getShort("humLL", 0);
  humidityConfig.lowerLimitSet = preferences.getBool("humLLS", false);
  
  // Pressure limits
  pressureConfig.upperLimit = preferences.getShort("presUL", 0);
  pressureConfig.upperLimitSet = preferences.getBool("presULS", false);
  pressureConfig.lowerLimit = preferences.getShort("presLL", 0);
  pressureConfig.lowerLimitSet = preferences.getBool("presLLS", false);
  
  // AQI limits
  aqiConfig.upperLimit = preferences.getShort("aqiUL", 0);
  aqiConfig.upperLimitSet = preferences.getBool("aqiULS", false);
  aqiConfig.lowerLimit = preferences.getShort("aqiLL", 0);
  aqiConfig.lowerLimitSet = preferences.getBool("aqiLLS", false);
  
  preferences.end();
  
  Serial.println("[EEPROM] All settings loaded");
  Serial.printf("  Temp: %s, Unit: %d, Offset: %d\n", 
                tempEnabled ? "ON" : "OFF", tempUnit, tempConfig.offset);
  Serial.printf("  Humidity: %s, Offset: %d\n", 
                humidityEnabled ? "ON" : "OFF", humidityConfig.offset);
  Serial.printf("  Pressure: %s, Unit: %d, Offset: %d\n", 
                pressureEnabled ? "ON" : "OFF", pressureUnit, pressureConfig.offset);
  Serial.printf("  AQI: %s, Offset: %d\n", 
                aqiEnabled ? "ON" : "OFF", aqiConfig.offset);
  Serial.printf("  Time: %s\n", 
                timeEnabled ? "ON" : "OFF");
  Serial.printf("  Buzzer: %s, MODBUS: %s\n", 
                buzzerEnabled ? "ON" : "OFF", modbusEnabled ? "ON" : "OFF");
}

// Sync all settings to DWIN display
void syncSettingsToDwin() {
  Serial.println("[DWIN] Syncing settings to display...");
  
  // Enable states (0=ON, 1=OFF for DWIN)
  dwinSendVP_u16(0x5111, tempEnabled ? 0 : 1);
  vTaskDelay(pdMS_TO_TICKS(20));
  dwinSendVP_u16(0x5131, humidityEnabled ? 0 : 1);
  vTaskDelay(pdMS_TO_TICKS(20));
  dwinSendVP_u16(0x5121, pressureEnabled ? 0 : 1);
  vTaskDelay(pdMS_TO_TICKS(20));
  dwinSendVP_u16(0x5141, aqiEnabled ? 0 : 1);
  vTaskDelay(pdMS_TO_TICKS(20));
  dwinSendVP_u16(0x5560, timeEnabled ? 0 : 1);
  vTaskDelay(pdMS_TO_TICKS(20));
  
  // Units
  dwinSendVP_u16(0x5110, (tempUnit == UNIT_F) ? 0 : 1);
  vTaskDelay(pdMS_TO_TICKS(20));
  dwinSendVP_u16(0x5120, (pressureUnit == UNIT_MMH2O) ? 0 : 1);
  vTaskDelay(pdMS_TO_TICKS(20));
  
  // Buzzer
  dwinSendVP_u16(VP_BUZZER_SETTING, buzzerEnabled ? 0 : 1);
  vTaskDelay(pdMS_TO_TICKS(20));
  
  // MODBUS Enable
  dwinSendVP_u16(VP_MODBUS_ENABLE, modbusEnabled ? 0 : 1);
  vTaskDelay(pdMS_TO_TICKS(20));

  // Username
  sendUsernameToDwin();
  
  // Helper function to send offset/limit as ASCII
  auto sendAsciiValue = [](uint16_t vp, int16_t value, bool isSet) {
    uint8_t dataBytes[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    if (isSet || value != 0) {
      char str[8];
      snprintf(str, sizeof(str), "%d", value);
      size_t len = strlen(str);
      if (len > 4) len = 4;
      memcpy(dataBytes, str, len);
    } else {
      // Send "-" for unset limits
      dataBytes[0] = '-';
    }
    dwinSendVP(vp, dataBytes, 4);
    vTaskDelay(pdMS_TO_TICKS(20));
  };
  
  // Helper for offsets (always show value)
  auto sendOffsetValue = [](uint16_t vp, int16_t value) {
    uint8_t dataBytes[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    char str[8];
    snprintf(str, sizeof(str), "%d", value);
    size_t len = strlen(str);
    if (len > 4) len = 4;
    memcpy(dataBytes, str, len);
    dwinSendVP(vp, dataBytes, 4);
    vTaskDelay(pdMS_TO_TICKS(20));
  };
  
  // Calibration offsets
  sendOffsetValue(VP_TEMP_CALIBRATION, tempConfig.offset);
  sendOffsetValue(VP_HUMIDITY_CALIBRATION, humidityConfig.offset);
  sendOffsetValue(VP_PRESSURE_CALIBRATION, pressureConfig.offset);
  sendOffsetValue(VP_AQI_CALIBRATION, aqiConfig.offset);
  
  // Upper limits
  sendAsciiValue(VP_TEMP_UPPER_LIMIT, tempConfig.upperLimit, tempConfig.upperLimitSet);
  sendAsciiValue(VP_HUMIDITY_UPPER_LIMIT, humidityConfig.upperLimit, humidityConfig.upperLimitSet);
  sendAsciiValue(VP_PRESSURE_UPPER_LIMIT, pressureConfig.upperLimit, pressureConfig.upperLimitSet);
  sendAsciiValue(VP_AQI_UPPER_LIMIT, aqiConfig.upperLimit, aqiConfig.upperLimitSet);
  
  // Lower limits
  sendAsciiValue(VP_TEMP_LOWER_LIMIT, tempConfig.lowerLimit, tempConfig.lowerLimitSet);
  sendAsciiValue(VP_HUMIDITY_LOWER_LIMIT, humidityConfig.lowerLimit, humidityConfig.lowerLimitSet);
  sendAsciiValue(VP_PRESSURE_LOWER_LIMIT, pressureConfig.lowerLimit, pressureConfig.lowerLimitSet);
  sendAsciiValue(VP_AQI_LOWER_LIMIT, aqiConfig.lowerLimit, aqiConfig.lowerLimitSet);
  
  // MODBUS settings (as ASCII)
  {
    char str[8];
    uint8_t dataBytes[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    
    // Slave ID
    snprintf(str, sizeof(str), "%d", modbusSlaveId);
    size_t len = strlen(str);
    if (len > 4) len = 4;
    memcpy(dataBytes, str, len);
    dwinSendVP(VP_MODBUS_SLAVE_ID, dataBytes, 4);
    vTaskDelay(pdMS_TO_TICKS(20));
    
    // Baud Rate (need more bytes)
    uint8_t baudBytes[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    snprintf(str, sizeof(str), "%lu", modbusBaudRate);
    len = strlen(str);
    if (len > 8) len = 8;
    memcpy(baudBytes, str, len);
    dwinSendVP(VP_MODBUS_BAUD_RATE, baudBytes, 8);
    vTaskDelay(pdMS_TO_TICKS(20));
  }
  
  Serial.println("[DWIN] Settings synced to display");
}

// Reset display CPU
void resetDisplay() {
  Serial.println("[DWIN] Resetting display...");
  uint8_t resetCmd[4] = {0x55, 0xAA, 0x5A, 0xA5};  // Command to reset DWIN CPU
  dwinSendVP(VP_DISPLAY_RESET, resetCmd, sizeof(resetCmd));
}

// Factory reset - clear all settings and restart
void factoryReset() {
  Serial.println("[RESET] Factory reset initiated...");
  
  // Clear all namespaces
  preferences.begin("settings", false);
  preferences.clear();
  preferences.end();
  
  preferences.begin("modbus", false);
  preferences.clear();
  preferences.end();
  
  Serial.println("[RESET] EEPROM cleared");
  Serial.println("[RESET] Restarting ESP32...");
  
  delay(1000);

  resetDisplay();
  ESP.restart();
}

/* -------------------- MODBUS CALLBACK FUNCTIONS -------------------- */

// Callback when Holding Register is written by MODBUS master
uint16_t modbusOnHregSet(TRegister* reg, uint16_t val) {
  if (modbusInternalWrite) {
    return val;
  }
  uint16_t regAddr = reg->address.address;
  
  Serial.printf("[MODBUS] Hreg %d written with value: %d\n", regAddr, val);

  switch (regAddr) {
    case HREG_TEMP_ENABLE:
      tempEnabled = (val == 0);
      // Sync to DWIN display
      dwinSendVP_u16(0x5111, val);
      refreshDashboard();
      saveAllSettingsToEEPROM();
      Serial.printf("[MODBUS] Temperature %s\n", tempEnabled ? "ENABLED" : "DISABLED");
      break;

    case HREG_HUMIDITY_ENABLE:
      humidityEnabled = (val == 0);
      dwinSendVP_u16(0x5131, val);
      refreshDashboard();
      saveAllSettingsToEEPROM();
      Serial.printf("[MODBUS] Humidity %s\n", humidityEnabled ? "ENABLED" : "DISABLED");
      break;

    case HREG_PRESSURE_ENABLE:
      pressureEnabled = (val == 0);
      dwinSendVP_u16(0x5121, val);
      refreshDashboard();
      saveAllSettingsToEEPROM();
      Serial.printf("[MODBUS] Pressure %s\n", pressureEnabled ? "ENABLED" : "DISABLED");
      break;

    case HREG_AQI_ENABLE:
      aqiEnabled = (val == 0);
      dwinSendVP_u16(0x5141, val);
      refreshDashboard();
      saveAllSettingsToEEPROM();
      Serial.printf("[MODBUS] AQI %s\n", aqiEnabled ? "ENABLED" : "DISABLED");
      break;

    case HREG_TEMP_OFFSET:
      tempConfig.offset = (int16_t)val;
      // Sync to DWIN display (send as ASCII)
      {
        char offsetStr[8];
        snprintf(offsetStr, sizeof(offsetStr), "%d", tempConfig.offset);
        uint8_t dataBytes[4] = {0xFF, 0xFF, 0xFF, 0xFF};
        size_t len = strlen(offsetStr);
        if (len > 4) len = 4;
        memcpy(dataBytes, offsetStr, len);
        dwinSendVP(VP_TEMP_CALIBRATION, dataBytes, 4);
      }
      saveAllSettingsToEEPROM();
      Serial.printf("[MODBUS] Temp offset set to: %d\n", tempConfig.offset);
      break;

    case HREG_HUMIDITY_OFFSET:
      humidityConfig.offset = (int16_t)val;
      {
        char offsetStr[8];
        snprintf(offsetStr, sizeof(offsetStr), "%d", humidityConfig.offset);
        uint8_t dataBytes[4] = {0xFF, 0xFF, 0xFF, 0xFF};
        size_t len = strlen(offsetStr);
        if (len > 4) len = 4;
        memcpy(dataBytes, offsetStr, len);
        dwinSendVP(VP_HUMIDITY_CALIBRATION, dataBytes, 4);
      }
      saveAllSettingsToEEPROM();
      Serial.printf("[MODBUS] Humidity offset set to: %d\n", humidityConfig.offset);
      break;

    case HREG_PRESSURE_OFFSET:
      pressureConfig.offset = (int16_t)val;
      {
        char offsetStr[8];
        snprintf(offsetStr, sizeof(offsetStr), "%d", pressureConfig.offset);
        uint8_t dataBytes[4] = {0xFF, 0xFF, 0xFF, 0xFF};
        size_t len = strlen(offsetStr);
        if (len > 4) len = 4;
        memcpy(dataBytes, offsetStr, len);
        dwinSendVP(VP_PRESSURE_CALIBRATION, dataBytes, 4);
      }
      saveAllSettingsToEEPROM();
      Serial.printf("[MODBUS] Pressure offset set to: %d\n", pressureConfig.offset);
      break;

    case HREG_AQI_OFFSET:
      aqiConfig.offset = (int16_t)val;
      {
        char offsetStr[8];
        snprintf(offsetStr, sizeof(offsetStr), "%d", aqiConfig.offset);
        uint8_t dataBytes[4] = {0xFF, 0xFF, 0xFF, 0xFF};
        size_t len = strlen(offsetStr);
        if (len > 4) len = 4;
        memcpy(dataBytes, offsetStr, len);
        dwinSendVP(VP_AQI_CALIBRATION, dataBytes, 4);
      }
      saveAllSettingsToEEPROM();
      Serial.printf("[MODBUS] AQI offset set to: %d\n", aqiConfig.offset);
      break;

    case HREG_ALARM_ACK:
      if (val == 1) {
        acknowledgeAllAlarms();
        // Reset the register value back to 0
        mb.Hreg(HREG_ALARM_ACK, 0);
      }
      break;
  }

  return val;
}

/* -------------------- PRESSURE SENSOR FUNCTIONS -------------------- */

// Initialize pressure sensor (check if present)
bool initPressureSensor() {
  Wire.beginTransmission(PRESSURE_SENSOR_ADDR);
  Wire.write(PRESSURE_REG_CMD);
  Wire.write(PRESSURE_CMD_CONVERT);
  uint8_t error = Wire.endTransmission();
  
  if (error == 0) {
    Serial.println("[OK] XGZP6897D pressure sensor found");
    return true;
  } else {
    Serial.println("[ERROR] XGZP6897D pressure sensor not found");
    return false;
  }
}

// Read pressure from sensor (returns value in Pa, or NAN on error)
float readPressurePa() {
  // Step 1: Trigger conversion
  Wire.beginTransmission(PRESSURE_SENSOR_ADDR);
  Wire.write(PRESSURE_REG_CMD);
  Wire.write(PRESSURE_CMD_CONVERT);
  uint8_t error = Wire.endTransmission();
  
  if (error != 0) {
    Serial.println("[PRESSURE] I2C write error");
    return NAN;
  }
  
  // Step 2: Wait for conversion (~2ms)
  delay(2);
  
  // Step 3: Read 3 bytes (pressure only: MSB, CSB, LSB)
  Wire.beginTransmission(PRESSURE_SENSOR_ADDR);
  Wire.write(PRESSURE_REG_PRESS_MSB);
  Wire.endTransmission(false);  // Repeated start
  Wire.requestFrom((uint8_t)PRESSURE_SENSOR_ADDR, (uint8_t)3);
  
  if (Wire.available() < 3) {
    Serial.println("[PRESSURE] I2C read error");
    return NAN;
  }
  
  uint8_t p_msb = Wire.read();  //0x04
  uint8_t p_csb = Wire.read();  //0x05
  uint8_t p_lsb = Wire.read();  //0x06  
  
  // Step 4: Combine into 24-bit value
  uint32_t pressure_raw = ((uint32_t)p_msb << 16) | ((uint32_t)p_csb << 8) | p_lsb;
  
  // Step 5: Convert to signed Pa (24-bit signed)
  float pressure_pa;
  if (pressure_raw > 8388607) {  // 2^23 - 1 (sign bit set = negative)
    pressure_pa = ((int32_t)(pressure_raw - 16777216)) / DIVISOR * FULL_SPAN;
  } else {
    pressure_pa = (int32_t)pressure_raw / DIVISOR * FULL_SPAN;
  }
  
  return pressure_pa;
}

// Read temperature from sensor (returns value in °C, or NAN on error)
float readTemperatureC() {

  // Step 1: Read temperature registers 0x09 and 0x0A
  Wire.beginTransmission(PRESSURE_SENSOR_ADDR);
  Wire.write(0x09);                  // Temperature MSB
  uint8_t error = Wire.endTransmission(false);  // Repeated start

  if (error != 0) {
    Serial.println("[TEMP] I2C write error");
    return NAN;
  }

  // Step 2: Request 2 bytes
  Wire.requestFrom((uint8_t)PRESSURE_SENSOR_ADDR, (uint8_t)2);

  if (Wire.available() < 2) {
    Serial.println("[TEMP] I2C read error");
    return NAN;
  }

  uint8_t temp_msb = Wire.read();    // 0x09
  uint8_t temp_lsb = Wire.read();    // 0x0A

  // Step 3: Combine into signed 16-bit value
  int16_t temp_raw = ((int16_t)temp_msb << 8) | temp_lsb;

  // Step 4: Convert Q8.8 value to °C
  float temperature_c = temp_raw / 256.0f;

  return temperature_c;
}

// Convert Pa to display unit and apply offset
int convertPressureToDisplayUnit(float pressure_pa) {
  int pressure_int;
  
  if (pressureUnit == UNIT_MMH2O) {
    // Convert Pa to mmH2O
    pressure_int = (int)round(pressure_pa * PA_TO_MMH2O);
  } 
  else {
    // Convert Pa to Pa (no conversion, but round to nearest integer)
    pressure_int = (int)round(pressure_pa);
    if(pressure_int <= 3 && pressure_int >= -3) {
      pressure_int = 0; // Treat very small values as zero to avoid noise
    }
  }
  
  // Apply calibration offset after conversion
  pressure_int = pressure_int + pressureConfig.offset;
  
  return pressure_int;
}

/* -------------------- MODBUS INITIALIZATION -------------------- */
void initModbus() {
  Serial.println("[MODBUS] Initializing...");

  // End previous serial if reinitializing
  modbusSerial.end();
  delay(10);

  // Start SoftwareSerial
  modbusSerial.begin(modbusBaudRate);

  // Initialize Modbus RTU
  mb.begin(&modbusSerial, MODBUS_DE_PIN);
  mb.slave(modbusSlaveId);

  // Add Holding Registers (R/W)
  for (uint16_t i = 0; i < HREG_COUNT; i++) {
    mb.addHreg(i, 0);
  }

  // Add Input Registers (R)
  for (uint16_t i = 0; i < IREG_COUNT; i++) {
    mb.addIreg(i, 0);
  }

  // Set initial values for Holding Registers
  mb.Hreg(HREG_TEMP_ENABLE, tempEnabled ? 0 : 1);
  mb.Hreg(HREG_HUMIDITY_ENABLE, humidityEnabled ? 0 : 1);
  mb.Hreg(HREG_PRESSURE_ENABLE, pressureEnabled ? 0 : 1);
  mb.Hreg(HREG_AQI_ENABLE, aqiEnabled ? 0 : 1);
  mb.Hreg(HREG_TEMP_OFFSET, (uint16_t)tempConfig.offset);
  mb.Hreg(HREG_HUMIDITY_OFFSET, (uint16_t)humidityConfig.offset);
  mb.Hreg(HREG_PRESSURE_OFFSET, (uint16_t)pressureConfig.offset);
  mb.Hreg(HREG_AQI_OFFSET, (uint16_t)aqiConfig.offset);
  mb.Hreg(HREG_ALARM_ACK, 0);

  // Set callback for Holding Register writes
  mb.onSetHreg(HREG_TEMP_ENABLE, modbusOnHregSet);
  mb.onSetHreg(HREG_HUMIDITY_ENABLE, modbusOnHregSet);
  mb.onSetHreg(HREG_PRESSURE_ENABLE, modbusOnHregSet);
  mb.onSetHreg(HREG_AQI_ENABLE, modbusOnHregSet);
  mb.onSetHreg(HREG_TEMP_OFFSET, modbusOnHregSet);
  mb.onSetHreg(HREG_HUMIDITY_OFFSET, modbusOnHregSet);
  mb.onSetHreg(HREG_PRESSURE_OFFSET, modbusOnHregSet);
  mb.onSetHreg(HREG_AQI_OFFSET, modbusOnHregSet);
  mb.onSetHreg(HREG_ALARM_ACK, modbusOnHregSet);

  modbusNeedsReinit = false;

  Serial.printf("[MODBUS] Initialized - Slave ID: %d, Baud: %lu\n", 
                modbusSlaveId, modbusBaudRate);
}

/* -------------------- MODBUS UPDATE INPUT REGISTERS -------------------- */
void updateModbusInputRegisters() {
  if (!modbusEnabled) return;

  // Temperature
  if (tempEnabled && tempConfig.dataValid) {
    mb.Ireg(IREG_TEMP_VALUE, (uint16_t)currentTempValue);
  } else {
    mb.Ireg(IREG_TEMP_VALUE, (uint16_t)MODBUS_DISABLED_VALUE);
  }

  // Humidity
  if (humidityEnabled && humidityConfig.dataValid) {
    mb.Ireg(IREG_HUMIDITY_VALUE, (uint16_t)currentHumidityValue);
  } else {
    mb.Ireg(IREG_HUMIDITY_VALUE, (uint16_t)MODBUS_DISABLED_VALUE);
  }

  // Pressure
  if (pressureEnabled && pressureConfig.dataValid) {
    mb.Ireg(IREG_PRESSURE_VALUE, (uint16_t)currentPressureValue);
  } else {
    mb.Ireg(IREG_PRESSURE_VALUE, (uint16_t)MODBUS_DISABLED_VALUE);
  }

  // AQI
  if (aqiEnabled && aqiConfig.dataValid) {
    mb.Ireg(IREG_AQI_VALUE, (uint16_t)currentAqiValue);
  } else {
    mb.Ireg(IREG_AQI_VALUE, (uint16_t)MODBUS_DISABLED_VALUE);
  }

  // Units (0=°F/mmH₂O, 1=°C/kPa)
  mb.Ireg(IREG_TEMP_UNIT, (tempUnit == UNIT_C) ? 1 : 0);
  mb.Ireg(IREG_PRESSURE_UNIT, (pressureUnit == UNIT_PA) ? 1 : 0);  // 0=mmH2O, 1=kPa
}

/* -------------------- MODBUS TASK -------------------- */
void modbusTask(void *pvParameters) {
  while (1) {
    // Check if reinitialization needed (settings changed)
    if (modbusNeedsReinit && modbusEnabled) {
      initModbus();
    }

    // Process MODBUS requests only if enabled
    if (modbusEnabled) {
      mb.task();
      yield();
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

/* -------------------- SENSOR READING & DATA REFRESH TASK -------------------- */
void dwinDataRefreshTask(void *pvParameters) {
  while (1) {
    // Default to "--" (invalid data)
    String temp_str = "--";
    String hum_str  = "--";
    String aqi_str  = "--";
    String pres_str = "--";

    // Reset data valid flags
    tempConfig.dataValid = false;
    humidityConfig.dataValid = false;
    pressureConfig.dataValid = false;
    aqiConfig.dataValid = false;

    float t = NAN, h = NAN;

    // -------- SHT31: Temperature & Humidity --------
    if (sht31_ok) {
      t = sht31.readTemperature();
      h = sht31.readHumidity();

      Serial.printf("[%02d:%02d][SHT] Temperature: %.2f °C\n", rtcMinute, rtcSecond, t);

      // Temperature
      if (!isnan(t)) {
        int temp_int = round(t);
        if (tempUnit == UNIT_F) {
          temp_int = round(t * 1.8f + 32.0f);
        }
        temp_int = temp_int + tempConfig.offset;
        currentTempValue = temp_int;
        temp_str = String(temp_int);
        tempConfig.dataValid = true;
      }

      // Humidity
      if (!isnan(h)) {
        int hum_int = (int)round(h);
        hum_int = hum_int + humidityConfig.offset;
        currentHumidityValue = hum_int;
        hum_str = String(hum_int);
        humidityConfig.dataValid = true;
      }
    }

    // -------- SGP40: AQI (VOC Index) --------
    if (!isnan(t) && !isnan(h) && sgp_ok) {
      int32_t voc = sgp.measureVocIndex(t, h);
      int aqi_int = voc + aqiConfig.offset;
      currentAqiValue = aqi_int;
      aqi_str = String(aqi_int);
      aqiConfig.dataValid = true;
    }

    // -------- XGZP6897D: Pressure --------
    if (pressure_ok) {
      // Get temperature from pressure sensor for compensation
      float pressure_temp = readTemperatureC();
      Serial.printf("[%02d:%02d][PRESSURE] Temperature: %.2f °C\n", rtcMinute, rtcSecond, pressure_temp);

      // Get multiple readings to average out noise
      float pressure_raw[NUM_SAMPLE_PA] = {0};
      for(int i = 0; i < NUM_SAMPLE_PA; i++) {
        pressure_raw[i] = readPressurePa();
        delay(3);  // Small delay between readings
      }

      float pressure_pa = 0;
      for(int i = 0; i < NUM_SAMPLE_PA; i++) {
        pressure_pa += pressure_raw[i];
      }
      pressure_pa /= NUM_SAMPLE_PA;

      if (!isnan(pressure_pa)) {
        int pres_int = convertPressureToDisplayUnit(pressure_pa);
        currentPressureValue = pres_int;
        pres_str = String(pres_int);
        pressureConfig.dataValid = true;
      }
    }

    // Check alarms for each parameter
    tempConfig.alarmActive = checkAlarmCondition(currentTempValue, &tempConfig);
    humidityConfig.alarmActive = checkAlarmCondition(currentHumidityValue, &humidityConfig);
    pressureConfig.alarmActive = checkAlarmCondition(currentPressureValue, &pressureConfig);
    aqiConfig.alarmActive = checkAlarmCondition(currentAqiValue, &aqiConfig);

    // Send data to active widgets
    for (uint8_t i = 0; i < 4; i++) {
      if (shownInWidget[i] == PARAM_BLANK) continue;

      String data_str;
      switch (shownInWidget[i]) {
        case PARAM_TEMPERATURE: data_str = temp_str; break;
        case PARAM_PRESSURE:    data_str = pres_str; break;
        case PARAM_HUMIDITY:    data_str = hum_str;  break;
        case PARAM_AQI:         data_str = aqi_str;  break;
        case PARAM_TIME:        data_str = time_str; break;
        default: continue;
      }

      uint8_t dataBytes[9] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
      size_t len = data_str.length();
      if (len > 9) len = 9;  // Limit to 9 characters for safety
      for (size_t j = 0; j < len; j++) {
        dataBytes[j] = data_str.charAt(j);
      }
      dwinSendVP(widgets[i].dataVp, dataBytes, 9);
    }

    // Update MODBUS input registers with latest sensor data
    updateModbusInputRegisters();
    
    // Sync holding registers (with flag to prevent callback)
    if (modbusEnabled) {
      modbusInternalWrite = true;  // Set flag
      
      mb.Hreg(HREG_TEMP_ENABLE, tempEnabled ? 0 : 1);
      mb.Hreg(HREG_HUMIDITY_ENABLE, humidityEnabled ? 0 : 1);
      mb.Hreg(HREG_PRESSURE_ENABLE, pressureEnabled ? 0 : 1);
      mb.Hreg(HREG_AQI_ENABLE, aqiEnabled ? 0 : 1);
      mb.Hreg(HREG_TEMP_OFFSET, (uint16_t)tempConfig.offset);
      mb.Hreg(HREG_HUMIDITY_OFFSET, (uint16_t)humidityConfig.offset);
      mb.Hreg(HREG_PRESSURE_OFFSET, (uint16_t)pressureConfig.offset);
      mb.Hreg(HREG_AQI_OFFSET, (uint16_t)aqiConfig.offset);
      
      modbusInternalWrite = false;  // Clear flag
    }

    vTaskDelay(pdMS_TO_TICKS(700));
  }
}

/* ----------- Application handlers ----------- */
void handleIntVP(uint16_t vp, uint16_t value) {
  Serial.printf("INT  VP 0x%04X = %d\n", vp, value);

  bool changed = false;
  bool needsSave = false;

  switch (vp) {
    case 0x5110:  // Temp unit
      tempUnit = (value == 0) ? UNIT_F : UNIT_C;
      changed = true;
      needsSave = true;
      break;
    case 0x5111:  // Temp enable
      tempEnabled = (value == 0);
      changed = true;
      needsSave = true;
      break;
    case 0x5120:  // Pressure unit
      pressureUnit = (value == 0) ? UNIT_MMH2O : UNIT_PA;
      changed = true;
      needsSave = true;
      break;
    case 0x5121:  // Pressure enable
      pressureEnabled = (value == 0);
      changed = true;
      needsSave = true;
      break;
    case 0x5131:  // Humidity enable
      humidityEnabled = (value == 0);
      changed = true;
      needsSave = true;
      break;
    case 0x5141:  // AQI enable
      aqiEnabled = (value == 0);
      changed = true;
      needsSave = true;
      break;
    case 0x5560:  // Time
      timeEnabled = (value == 0);
      changed = true;
      needsSave = true;
      break;
    case 0x5161: // Back to Dashboard Button
      Serial.println("[NAV] Back to Dashboard button pressed");
      switchDashboardPage(activeDashboardPage);
      // activeDashboardPage ? dwinSwitchPage(PAGE_DASHBOARD_A) : dwinSwitchPage(PAGE_DASHBOARD_B);
      break;
    
    // Alarm Acknowledge Button
    case VP_ALARM_ACK:
      Serial.println("[ACK] Alarm acknowledge button pressed");
      acknowledgeAllAlarms();
      break;

    // Buzzer Sound Setting
    case VP_BUZZER_SETTING:
      buzzerEnabled = (value == 0);
      Serial.printf("[BUZZER] Alarm sound %s\n", buzzerEnabled ? "ON" : "OFF");
      needsSave = true;
      break;

    // MODBUS Enable/Disable
    case VP_MODBUS_ENABLE:
      modbusEnabled = (value == 0);
      Serial.printf("[MODBUS] %s\n", modbusEnabled ? "ENABLED" : "DISABLED");
      needsSave = true;
      break;
  }

  if (changed) {
    refreshDashboard();
  }
  
  if (needsSave) {
    saveAllSettingsToEEPROM();
  }
}

/* -------------------- MODBUS EEPROM FUNCTIONS -------------------- */
void loadModbusSettingsFromEEPROM() {
  preferences.begin("modbus", true);  // Read-only mode
  modbusSlaveId = preferences.getUChar("slaveId", MODBUS_DEFAULT_SLAVE_ID);
  modbusBaudRate = preferences.getULong("baudRate", MODBUS_DEFAULT_BAUD);
  preferences.end();

  // Validate slave ID (1-247)
  if (modbusSlaveId < 1 || modbusSlaveId > 247) {
    modbusSlaveId = MODBUS_DEFAULT_SLAVE_ID;
  }

  Serial.printf("[MODBUS] Loaded settings - Slave ID: %d, Baud Rate: %lu\n", 
                modbusSlaveId, modbusBaudRate);
}

void saveModbusSlaveIdToEEPROM(uint8_t slaveId) {
  if (slaveId < 1 || slaveId > 247) {
    Serial.println("[MODBUS] Invalid slave ID, not saving");
    return;
  }
  
  preferences.begin("modbus", false);  // Read-write mode
  preferences.putUChar("slaveId", slaveId);
  preferences.end();

  modbusSlaveId = slaveId;
  modbusNeedsReinit = true;
  Serial.printf("[MODBUS] Saved Slave ID: %d\n", modbusSlaveId);
}

void saveModbusBaudRateToEEPROM(uint32_t baudRate) {
  // Validate baud rate
  if (baudRate != 9600 && baudRate != 19200 && baudRate != 38400 && 
      baudRate != 57600 && baudRate != 115200) {
    Serial.printf("[MODBUS] Invalid baud rate: %lu, not saving\n", baudRate);
    return;
  }
  
  preferences.begin("modbus", false);  // Read-write mode
  preferences.putULong("baudRate", baudRate);
  preferences.end();

  modbusBaudRate = baudRate;
  modbusNeedsReinit = true;
  Serial.printf("[MODBUS] Saved Baud Rate: %lu\n", modbusBaudRate);
}

void handleStringVP(uint16_t vp, const char *text) {
  Serial.printf("STR  VP 0x%04X = \"%s\"\n", vp, text);

  // Handle Password VPs first
  switch (vp) {
    // -------- Settings Password Entry --------
    case VP_SETTINGS_PASSWORD_ENTRY:
      Serial.printf("  -> Settings password attempt: %s\n", text);
      if (validatePassword(text, settingsPassword)) {
        Serial.println("  -> Password CORRECT! Switching to Settings page.");
        dwinSwitchPage(PAGE_SETTINGS);
      } else {
        Serial.println("  -> Password INCORRECT!");
      }
      return;

    // -------- Settings Password Change --------
    case VP_SETTINGS_PASSWORD_CHANGE:
      Serial.printf("  -> Settings password change request: %s\n", text);
      if (isValidPasswordFormat(text)) {
        savePasswordToEEPROM(text);
        Serial.println("  -> New password saved successfully!");
      } else {
        Serial.println("  -> Invalid password format! Must be 6 digits.");
      }
      return;

    // -------- Advanced Settings Password Entry --------
    case VP_ADVANCED_PASSWORD_ENTRY:
      Serial.printf("  -> Advanced settings password attempt: %s\n", text);
      if (validatePassword(text, ADVANCED_SETTINGS_PASSWORD)) {
        Serial.println("  -> Password CORRECT! Switching to Advanced Settings page.");
        dwinSwitchPage(PAGE_ADVANCED_SETTINGS);
      } else {
        Serial.println("  -> Password INCORRECT!");
      }
      return;

    // -------- Date Input --------
    case VP_DATE_INPUT:
      Serial.printf("  -> Date input received: %s\n", text);
      if (parseDateInput(text)) {
        Serial.println("  -> Date updated successfully!");
      } else {
        Serial.println("  -> Failed to parse date!");
      }
      return;

    // -------- Time Input --------
    case VP_TIME_INPUT:
      Serial.printf("  -> Time input received: %s\n", text);
      if (parseTimeInput(text)) {
        Serial.println("  -> Time updated successfully!");
      } else {
        Serial.println("  -> Failed to parse time!");
      }
      return;
    
    // -------- MODBUS Slave ID --------
    case VP_MODBUS_SLAVE_ID:
      Serial.printf("  -> MODBUS Slave ID input: %s\n", text);
      if (isValidNumber(text)) {
        int slaveId = atoi(text);
        if (slaveId >= 1 && slaveId <= 247) {
          saveModbusSlaveIdToEEPROM((uint8_t)slaveId);
          Serial.printf("  -> Slave ID set to: %d\n", slaveId);
        } else {
          Serial.println("  -> Invalid Slave ID (must be 1-247)");
        }
      }
      return;

    // -------- MODBUS Baud Rate --------
    case VP_MODBUS_BAUD_RATE:
      Serial.printf("  -> MODBUS Baud Rate input: %s\n", text);
      if (isValidNumber(text)) {
        uint32_t baudRate = (uint32_t)atol(text);
        saveModbusBaudRateToEEPROM(baudRate);
        Serial.printf("  -> Baud Rate set to: %lu\n", baudRate);
      }
      return;
    
    // -------- Factory Reset --------
    case VP_FACTORY_RESET:
      Serial.printf("  -> Factory reset command received: %s\n", text);
      if (strcmp(text, "RESET") == 0) {
        Serial.println("  -> RESET confirmed! Performing factory reset...");
        factoryReset();
      } else {
        Serial.println("  -> Invalid reset command. Send 'RESET' to confirm.");
      }
      return;

    // -------- Username --------
    case VP_USERNAME:
      Serial.printf("  -> Username received: %s\n", text);
      if (strlen(text) > 0 && strlen(text) <= USERNAME_MAX_LENGTH) {
        saveUsernameToEEPROM(text);
        Serial.printf("  -> Username updated to: %s\n", username);
      } else if (strlen(text) == 0) {
        saveUsernameToEEPROM(DEFAULT_USERNAME);
        Serial.println("  -> Empty username, reset to default");
      } else {
        Serial.println("  -> Username too long, not saved");
      }
      return;
  }

  // Handle other string VPs (calibration & limits)
  bool validNum = isValidNumber(text);
  int16_t value = validNum ? parseAsciiToInt(text) : 0;

  switch (vp) {
    // -------- Calibration Offset VPs --------
    case VP_TEMP_CALIBRATION:
      tempConfig.offset = validNum ? value : 0;
      Serial.printf("  -> Temp calibration offset: %d (valid: %s)\n", 
                    tempConfig.offset, validNum ? "yes" : "no");
      saveAllSettingsToEEPROM();
      break;
    case VP_HUMIDITY_CALIBRATION:
      humidityConfig.offset = validNum ? value : 0;
      Serial.printf("  -> Humidity calibration offset: %d (valid: %s)\n", 
                    humidityConfig.offset, validNum ? "yes" : "no");
      saveAllSettingsToEEPROM();
      break;
    case VP_PRESSURE_CALIBRATION:
      pressureConfig.offset = validNum ? value : 0;
      Serial.printf("  -> Pressure calibration offset: %d (valid: %s)\n", 
                    pressureConfig.offset, validNum ? "yes" : "no");
      saveAllSettingsToEEPROM();
      break;
    case VP_AQI_CALIBRATION:
      aqiConfig.offset = validNum ? value : 0;
      Serial.printf("  -> AQI calibration offset: %d (valid: %s)\n", 
                    aqiConfig.offset, validNum ? "yes" : "no");
      saveAllSettingsToEEPROM();
      break;

    // -------- Upper Limit VPs --------
    case VP_TEMP_UPPER_LIMIT:
      tempConfig.upperLimitSet = validNum;
      tempConfig.upperLimit = validNum ? value : 0;
      Serial.printf("  -> Temp upper limit: %d (set: %s)\n", 
                    tempConfig.upperLimit, validNum ? "yes" : "no");
      saveAllSettingsToEEPROM();
      break;
    case VP_HUMIDITY_UPPER_LIMIT:
      humidityConfig.upperLimitSet = validNum;
      humidityConfig.upperLimit = validNum ? value : 0;
      Serial.printf("  -> Humidity upper limit: %d (set: %s)\n", 
                    humidityConfig.upperLimit, validNum ? "yes" : "no");
      saveAllSettingsToEEPROM();
      break;
    case VP_PRESSURE_UPPER_LIMIT:
      pressureConfig.upperLimitSet = validNum;
      pressureConfig.upperLimit = validNum ? value : 0;
      Serial.printf("  -> Pressure upper limit: %d (set: %s)\n", 
                    pressureConfig.upperLimit, validNum ? "yes" : "no");
      saveAllSettingsToEEPROM();
      break;
    case VP_AQI_UPPER_LIMIT:
      aqiConfig.upperLimitSet = validNum;
      aqiConfig.upperLimit = validNum ? value : 0;
      Serial.printf("  -> AQI upper limit: %d (set: %s)\n", 
                    aqiConfig.upperLimit, validNum ? "yes" : "no");
      saveAllSettingsToEEPROM();
      break;

    // -------- Lower Limit VPs --------
    case VP_TEMP_LOWER_LIMIT:
      tempConfig.lowerLimitSet = validNum;
      tempConfig.lowerLimit = validNum ? value : 0;
      Serial.printf("  -> Temp lower limit: %d (set: %s)\n", 
                    tempConfig.lowerLimit, validNum ? "yes" : "no");
      saveAllSettingsToEEPROM();
      break;
    case VP_HUMIDITY_LOWER_LIMIT:
      humidityConfig.lowerLimitSet = validNum;
      humidityConfig.lowerLimit = validNum ? value : 0;
      Serial.printf("  -> Humidity lower limit: %d (set: %s)\n", 
                    humidityConfig.lowerLimit, validNum ? "yes" : "no");
      saveAllSettingsToEEPROM();
      break;
    case VP_PRESSURE_LOWER_LIMIT:
      pressureConfig.lowerLimitSet = validNum;
      pressureConfig.lowerLimit = validNum ? value : 0;
      Serial.printf("  -> Pressure lower limit: %d (set: %s)\n", 
                    pressureConfig.lowerLimit, validNum ? "yes" : "no");
      saveAllSettingsToEEPROM();
      break;
    case VP_AQI_LOWER_LIMIT:
      aqiConfig.lowerLimitSet = validNum;
      aqiConfig.lowerLimit = validNum ? value : 0;
      Serial.printf("  -> AQI lower limit: %d (set: %s)\n", 
                    aqiConfig.lowerLimit, validNum ? "yes" : "no");
      saveAllSettingsToEEPROM();
      break;

    // -------- Data Display VPs (logging only) --------
    case 0x5012:
    case 0x5022:
    case 0x5032:
    case 0x5042:
      break;

    default:
      Serial.printf("  -> Unhandled string VP\n");
      break;
  }
}

/* ----------- Frame Parser ----------- */
void parseDwinFrame(uint8_t *frame, uint16_t len) {
  if (len < 7 || frame[3] != 0x83) return;

  uint16_t vp = (frame[4] << 8) | frame[5];
  uint8_t wordCount = frame[6];
  uint8_t *data = &frame[7];

  vp_type_t type = getVpType(vp);

  if (type == VP_TYPE_INT && wordCount >= 1) {
    uint16_t value = (data[0] << 8) | data[1];
    handleIntVP(vp, value);
  } else if (type == VP_TYPE_STRING) {
    char text[256] = {0};
    uint8_t maxBytes = wordCount * 2;
    uint8_t i = 0;
    while (i < maxBytes && i < sizeof(text) - 1 && data[i] != 0xFF && data[i] != 0x00) {
      text[i] = data[i];
      i++;
    }
    text[i] = '\0';
    handleStringVP(vp, text);
  }
}

void dwinRxTask(void *pvParameters) {
  uint8_t buffer[DWIN_MAX_FRAME];
  uint16_t index = 0;
  uint16_t expectedLen = 0;

  while (1) {
    while (DWIN_UART.available()) {
      uint8_t byteIn = DWIN_UART.read();

      if (index == 0 && byteIn != 0x5A) continue;
      if (index == 1 && byteIn != 0xA5) { index = 0; continue; }

      buffer[index++] = byteIn;

      if (index == 3) expectedLen = buffer[2] + 3;

      if (expectedLen && index >= expectedLen) {
        parseDwinFrame(buffer, expectedLen);
        index = 0;
        expectedLen = 0;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

/* -------------------- ARDUINO SETUP -------------------- */
void setup() {
  Serial.begin(115200);
  Serial.println(F("==========================================="));
  Serial.println(F("ESP32 + FreeRTOS + DWIN + Sensors"));
  Serial.println(F("With Persistence & Factory Reset"));
  Serial.println(F("==========================================="));
  delay(DISPLAY_INIT_DELAY);  // Wait for display to initialize

  // Initialize ACK button
  pinMode(BUTTON_ACK_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BUTTON_ACK_PIN), buttonAckISR, FALLING);
  Serial.println("[OK] ACK button initialized on GPIO 18");

  // Load password from EEPROM
  loadPasswordFromEEPROM();
  
  // Load all settings from EEPROM
  loadAllSettingsFromEEPROM();
  
  // Load MODBUS settings from EEPROM
  loadModbusSettingsFromEEPROM();

  // Load username from EEPROM
  loadUsernameFromEEPROM();

  Wire.begin(21, 22);  // SDA, SCL

  sht31_ok = sht31.begin(0x44);
  if (!sht31_ok) Serial.println("[ERROR] SHT31 not found");
  else Serial.println("[OK] SHT31 initialized");

  sgp_ok = sgp.begin();
  if (!sgp_ok) Serial.println("[ERROR] SGP40 not found");
  else Serial.println("[OK] SGP40 initialized");

  pressure_ok = initPressureSensor();

  rtcInit = initRTC();

  DWIN_UART.begin(DWIN_BAUD, SERIAL_8N1, DWIN_RX_PIN, DWIN_TX_PIN);
  Serial.println("[OK] DWIN UART initialized");
  
  dwinUartMutex = xSemaphoreCreateMutex();
  if (dwinUartMutex == NULL) {
    Serial.println("[FATAL] Failed to create DWIN UART mutex");
    while (1);
  }
  Serial.println("[OK] DWIN UART mutex created");

  rtcMutex = xSemaphoreCreateMutex();
  if (rtcMutex == NULL) {
    Serial.println("[FATAL] Failed to create RTC mutex");
    while (1);
  }
  Serial.println("[OK] RTC mutex created");

  // Load date and time from the RTC module
  if (rtcInit) {
    if (!refreshRTC()) {
      Serial.println("[ERROR] Could not read time from DS3231");
    } else if (rtc.lostPower()) {
      Serial.println("[WARN] DS3231 lost power - set date and time from the display");
    } else {
      Serial.println("[OK] Date and time loaded from DS3231");
    }
  }

  // Sync all settings to DWIN display
  syncSettingsToDwin();
  
  // Initialize dashboard with loaded settings
  refreshDashboard();

  // Create FreeRTOS tasks
  xTaskCreate(dwinRxTask, "DWIN_RX", 4096, NULL, 2, NULL);
  xTaskCreate(dwinDataRefreshTask, "DWIN_REFRESH", 4096, NULL, 2, NULL);
  xTaskCreate(alarmBlinkTask, "ALARM_BLINK", 2048, NULL, 1, NULL);
  xTaskCreate(rtcTask, "RTC_TASK", 4096, NULL, 1, NULL);
  Serial.println("[OK] FreeRTOS tasks created");

  // Send initial date/time to display
  Serial.printf("[RTC]: %02d/%02d/%04d %02d:%02d:%02d\n", 
                rtcDay, rtcMonth, 2000 + rtcYear, 
                rtcHour, rtcMinute, rtcSecond);
  dwinUpdateRTC();

  // Initialize MODBUS
  initModbus();

  // Create MODBUS task
  xTaskCreate(modbusTask, "MODBUS_TASK", 4096, NULL, 1, NULL);
  Serial.println("[OK] MODBUS task created");

  // Log settings
  Serial.printf("[BUZZER] Alarm sound %s\n", buzzerEnabled ? "ON" : "OFF");
  Serial.printf("[MODBUS] %s\n", modbusEnabled ? "ENABLED" : "DISABLED");

  Serial.println(F("==========================================="));
  Serial.println(F("Setup complete! System running."));
  Serial.println(F("==========================================="));
}

/* -------------------- ARDUINO LOOP -------------------- */
void loop()
{
  vTaskDelay(pdMS_TO_TICKS(1000));
  if (Serial.available())
  {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.equalsIgnoreCase("reset"))
    {
      Serial.println("[CMD] Factory reset command received");
      factoryReset();
    }
    else if (cmd.equalsIgnoreCase("reboot"))
    {
      Serial.println("[CMD] Reboot command received");
      resetDisplay();
      ESP.restart();
    }
    else
    {
      Serial.printf("[CMD] Unknown command: %s\n", cmd.c_str());
    }
  }
}