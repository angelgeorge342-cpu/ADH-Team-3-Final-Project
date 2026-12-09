// BLE RSSI receiver, RIGHT unit (I2C slave 0x09)
// Listens for the phone advertising as "ADH3_BEACON" and serves its RSSI to the STM32 over I2C.

#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <Wire.h>

// ===== CONFIG =====
#define I2C_ADDRESS   0x09      // Left: 0x08, Right: 0x09
#define SDA_PIN       8
#define SCL_PIN       9
#define I2C_SPEED     100000

#define SCAN_TIME     1         // seconds per scan cycle (callback fires on every packet during it)
#define LOST_MS       2000      // no packet for this long -> report "not found" (-127)
#define EMA_ALPHA     0.3f      // smoothing: 0 = frozen, 1 = no smoothing
#define DEBUG_ALL     0         // 1 = print every named BLE device seen (set 0 when done)

const char* beaconName = "ADH3_BEACON";   // Linux laptop: bluetoothctl advertise

// ===== STATE =====
BLEScan* pBLEScan;
volatile int8_t latestRSSI = -127;   // what the STM32 reads
float smoothRSSI = -127.0f;
volatile uint32_t lastSeenMs = 0;
volatile int lastRawRSSI = -127;
volatile bool newPacket = false;
// Callback (BLE task) and loop() can run on different cores -> guard shared state
portMUX_TYPE rssiMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t pktCount = 0;   // target packets received since last report (diagnostic)
volatile uint32_t allCount = 0;   // packets from ANY device since last report (diagnostic)

// ===== I2C: STM32 asks -> send 1 byte (signed dBm) =====
void requestEvent() {
    Wire.write((uint8_t)latestRSSI);
}

// ===== BLE: runs for EVERY advertisement packet received =====
class BeaconCallback : public BLEAdvertisedDeviceCallbacks {
    void onResult(BLEAdvertisedDevice device) override {
        allCount++;   // every advertisement the ESP32 hears, any device
#if DEBUG_ALL
        // Print every named device so we can see what the ESP32 actually hears
        if (device.haveName()) {
            Serial.printf("seen: '%s' %d dBm  %s\n", device.getName().c_str(),
                          device.getRSSI(), device.getAddress().toString().c_str());
        }
#endif
        if (device.haveName() && device.getName() == beaconName) {
            int raw = device.getRSSI();
            // Smooth HERE, per packet, so the value the STM32 reads is never
            // older than the last advertisement (~100 ms), not the last 1 s scan.
            portENTER_CRITICAL(&rssiMux);
            if (smoothRSSI <= -126.0f) smoothRSSI = raw;   // first sighting: jump to it
            else smoothRSSI += EMA_ALPHA * (raw - smoothRSSI);
            latestRSSI = (int8_t)lroundf(smoothRSSI);
            lastRawRSSI = raw;
            lastSeenMs = millis();
            newPacket = true;
            pktCount++;
            portEXIT_CRITICAL(&rssiMux);
        }
    }
};

void setup() {
    Serial.begin(115200);

    Wire.onRequest(requestEvent);
    if (!Wire.begin((uint8_t)I2C_ADDRESS, SDA_PIN, SCL_PIN, I2C_SPEED)) {
        Serial.println("I2C initialization failed!");
        while (true) delay(1000);
    }

    BLEDevice::init("");
    pBLEScan = BLEDevice::getScan();
    // 'true' = report duplicates, so we get every packet, not just the first one per scan
    pBLEScan->setAdvertisedDeviceCallbacks(new BeaconCallback(), true);
    pBLEScan->setActiveScan(true);   // asks for scan response (where the name often lives)
    pBLEScan->setInterval(100);
    pBLEScan->setWindow(99);

    Serial.printf("BLE RSSI Receiver (RIGHT) | I2C 0x%02X | target \"%s\"\n",
                  I2C_ADDRESS, beaconName);
}

void loop() {
    // Blocks SCAN_TIME s; BeaconCallback::onResult fires during it for each matching packet
    pBLEScan->start(SCAN_TIME, false);
    pBLEScan->clearResults();   // free memory, results are already handled in the callback

    // Smoothing now happens in the callback; loop() only reports and times out.
    portENTER_CRITICAL(&rssiMux);
    bool fresh = newPacket;  newPacket = false;
    int raw = lastRawRSSI;
    int8_t smoothed = latestRSSI;
    bool lost = (millis() - lastSeenMs > LOST_MS);
    uint32_t pkts = pktCount;  pktCount = 0;
    uint32_t all  = allCount;  allCount = 0;
    if (lost) { smoothRSSI = -127.0f; latestRSSI = -127; }
    portEXIT_CRITICAL(&rssiMux);

    // pkts = how many beacon packets arrived during this ~1 s scan (expect ~10 at 100 ms interval)
    if (lost)       Serial.printf("Beacon not found | pkts %lu | all %lu\n", (unsigned long)pkts, (unsigned long)all);
    else if (fresh) Serial.printf("raw %d dBm | smoothed %d dBm | pkts %lu | all %lu\n", raw, smoothed, (unsigned long)pkts, (unsigned long)all);
    else            Serial.printf("no new packet | pkts %lu | all %lu\n", (unsigned long)pkts, (unsigned long)all);
}
