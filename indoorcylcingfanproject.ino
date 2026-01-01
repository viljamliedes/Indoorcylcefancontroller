/*
 * Project: ESP32 BLE Smart Fan Controller for Wahoo Kickr
 * Author: [Your Name/GitHub Username]
 * Date: 2024
 * License: MIT
 * * Description:
 * This sketch connects an ESP32 to a Wahoo Kickr Core (or similar trainer) via BLE.
 * It reads the cycling power (Watts), calculates a moving average, and controls
 * a PWM fan speed based on the rider's FTP and current power output.
 * It also monitors fan RPM via a tachometer signal.
 * * Hardware:
 * - ESP32 Development Board
 * - PWM controllable Fan (4-pin usually)
 * - Wahoo Kickr Core (or any device broadcasting CPS Service 0x1818)
 * * Dependencies:
 * - ESP32 Board definitions for Arduino
 */

#include "BLEDevice.h"
#include "BLEUtils.h"
#include "BLEClient.h"
#include "BLEScan.h"
#include "BLEAdvertisedDevice.h"

// ================================================================
// USER CONFIGURATION (EDIT THESE SETTINGS)
// ================================================================

// Device Settings
const String kickr_address  = "e5:22:62:71:94:76"; // Target Device MAC Address
const int    user_ftp       = 200;                 // Your Functional Threshold Power
const int    start_watts    = user_ftp / 2;       // Watts to start increasing fan speed (Example: 100W)

// Pin Definitions
const int pin_pwm_fan       = 2;  // Fan Control Pin (GPIO2 / D2)
const int pin_tach_fan      = 5;  // Fan Tachometer Pin (GPIO5 / D5)

// Fan Behavior Settings
const int fan_min_percent   = 50; // Minimum fan speed % (to ensure it spins)
const int fan_max_percent   = 100;
const int watts_per_percent = 2;  // How many Watts increase equals +1% fan speed

// PWM Properties
const int pwm_freq          = 25000;
const int pwm_resolution    = 8;

// ================================================================
// SYSTEM CONSTANTS & GLOBALS
// ================================================================

// BLE UUIDs for Cycling Power Service (CPS)
static BLEUUID service_uuid("1818");
static BLEUUID char_uuid("2a63");

// State Flags
static boolean do_connect = false;
static boolean connected  = false;
static boolean do_scan    = false;

// BLE Objects
static BLERemoteCharacteristic* remote_characteristic;
static BLEAdvertisedDevice* target_device;

// Data Buffering (Smoothing)
const int power_buffer_size = 10; // 10 seconds smoothing
int power_buffer[power_buffer_size];
int buffer_index = 0;
int buffer_sum   = 0;
bool buffer_full = false;

// Runtime Variables
int current_power = 0;
int average_power = 0;
int fan_percent   = 0;

// Tachometer Variables
volatile unsigned long tach_count = 0;
unsigned long last_tach_time = 0;
const unsigned long tach_interval_ms = 1000;

// ================================================================
// INTERRUPT HANDLERS
// ================================================================

void IRAM_ATTR on_tach_pulse() {
  tach_count = tach_count + 1;
}

// ================================================================
// LOGIC FUNCTIONS
// ================================================================

// Add new power reading to moving average buffer
void update_power_average(int new_power) {
  if (buffer_full) {
    buffer_sum -= power_buffer[buffer_index];
  }
  
  power_buffer[buffer_index] = new_power;
  buffer_sum += new_power;
  
  buffer_index++;
  if (buffer_index >= power_buffer_size) {
    buffer_index = 0;
    buffer_full = true;
  }
  
  int sample_count = buffer_full ? power_buffer_size : buffer_index;
  average_power = (sample_count > 0) ? (buffer_sum / sample_count) : new_power;
}

// Calculate required fan speed based on power
void calculate_fan_speed() {
  if (average_power <= start_watts) {
    fan_percent = fan_min_percent;
  } else {
    int extra_watts = average_power - start_watts;
    int add_percent = extra_watts / watts_per_percent;
    fan_percent = fan_min_percent + add_percent;
    
    if (fan_percent > fan_max_percent) {
      fan_percent = fan_max_percent;
    }
  }
}

// ================================================================
// BLE CALLBACKS
// ================================================================

// Notification Callback: Triggered when Kickr sends new data
static void on_power_data(BLERemoteCharacteristic* characteristic,
                        uint8_t* data,
                        size_t length,
                        bool is_notify) {
  // Standard CPS Measurement is at least 4 bytes
  // Flags (2 bytes) + Instant Power (2 bytes, sint16)
  if (length < 4) return;

  // Parse Power (Little Endian)
  int16_t power = data[2] | (data[3] << 8);
  current_power = power;
  
  update_power_average(power);
  calculate_fan_speed();
}

class client_callback : public BLEClientCallbacks {
  void onConnect(BLEClient* client) {
    Serial.println("BLE: Connected to Server");
  }

  void onDisconnect(BLEClient* client) {
    connected = false;
    Serial.println("BLE: Disconnected");
  }
};

class scan_callback: public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice device) {
    // Check if found device matches our target MAC address
    if (device.getAddress().toString() == kickr_address.c_str()) {
      Serial.print("BLE: Target Found: ");
      Serial.println(device.getAddress().toString().c_str());
      
      BLEDevice::getScan()->stop();
      target_device = new BLEAdvertisedDevice(device);
      do_connect = true;
      do_scan = true;
    }
  }
};

// ================================================================
// CONNECTION MANAGEMENT
// ================================================================

bool connect_to_server() {
  Serial.print("Connecting to ");
  Serial.println(target_device->getAddress().toString().c_str());

  BLEClient* client = BLEDevice::createClient();
  client->setClientCallbacks(new client_callback());

  // Connect to the remote BLE Server
  if (!client->connect(target_device)) {
    return false;
  }
  
  // Set MTU usually helps with data throughput, though CPS packets are small
  client->setMTU(517);

  // Obtain the Cycling Power Service
  BLERemoteService* remote_service = client->getService(service_uuid);
  if (remote_service == nullptr) {
    Serial.println("Failed to find CPS Service UUID");
    client->disconnect();
    return false;
  }

  // Obtain the Measurement Characteristic
  remote_characteristic = remote_service->getCharacteristic(char_uuid);
  if (remote_characteristic == nullptr) {
    Serial.println("Failed to find Measurement Characteristic UUID");
    client->disconnect();
    return false;
  }

  // Enable Notifications
  if (remote_characteristic->canNotify()) {
    remote_characteristic->registerForNotify(on_power_data);
  }

  connected = true;
  return true;
}

// ================================================================
// MAIN SETUP & LOOP
// ================================================================

void setup() {
  Serial.begin(115200);
  Serial.println("--- Starting BLE Smart Fan Controller ---");

  // Initialize Buffer
  memset(power_buffer, 0, sizeof(power_buffer));

  // Init BLE
  BLEDevice::init("");
  BLEScan* scanner = BLEDevice::getScan();
  scanner->setAdvertisedDeviceCallbacks(new scan_callback());
  scanner->setInterval(1349);
  scanner->setWindow(449);
  scanner->setActiveScan(true);
  scanner->start(5, false);

  // Setup Fan PWM
  // Note: ledcAttach syntax varies by ESP32 Core version. 
  // This is compatible with ESP32 Arduino Core v2.x.
  ledcAttach(pin_pwm_fan, pwm_freq, pwm_resolution);

  // Setup Tachometer
  pinMode(pin_tach_fan, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(pin_tach_fan), on_tach_pulse, FALLING);

  last_tach_time = millis();
}

void loop() {
  // Handle Connection Request
  if (do_connect) {
    if (connect_to_server()) {
      Serial.println("BLE: Listening for data...");
    } else {
      Serial.println("BLE: Connection failed");
    }
    do_connect = false;
  }

  // Handle Re-scanning if disconnected
  if (!connected && do_scan) {
    // Basic debounce to prevent spamming scan start
    delay(500); 
    BLEDevice::getScan()->start(0); // 0 = continuous scan
  }

  // Update Fan Speed (Write PWM)
  int pwm_value = map(fan_percent, 0, 100, 0, 255);
  ledcWrite(pin_pwm_fan, pwm_value);

  // Handle RPM Reporting & Logging (Every 1 second)
  unsigned long current_time = millis();
  if (current_time - last_tach_time >= tach_interval_ms) {
    
    unsigned long pulses = ((tach_count - 25000) / 1000);
    // unsigned long pulses = (tach_count) / 1000;

    // 2 pulses per revolution is standard for many PC fans
    unsigned long rpm = ((pulses * 60) / 2 ); 
    Serial.print("tachcount ");
    Serial.print(tach_count);
    Serial.print("pulses ");
    Serial.print(pulses);
    // Status Printout
    Serial.printf("PWR: %dW | AVG: %dW | FAN: %d%% (PWM %d) | RPM: %lu\n", 
                  current_power, average_power, fan_percent, pwm_value, rpm);

    tach_count = 0;

    last_tach_time = current_time;
  }

  delay(10); // Small yield for stability
}