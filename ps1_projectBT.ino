#define BLYNK_TEMPLATE_ID "XXXXXXXXX"
#define BLYNK_TEMPLATE_NAME "Environmental Monitoring"
#define BLYNK_AUTH_TOKEN "XXXXXXXXXXXXXXXXXXXX"

char ssid[] = "XXXXXXXXXXX";
char pass[] = "XXXXXX";

#include <BlynkSimpleEsp32.h>
#include <NimBLEDevice.h>
#include <WiFi.h>

HardwareSerial STM(2);

// BLE UUIDs
#define SERVICE_UUID        "12345678-1234-1234-1234-1234567890ab"
#define CHARACTERISTIC_UUID "abcdefab-1234-5678-1234-abcdefabcdef"

NimBLECharacteristic* sensorCharacteristic;

void connectToWiFiAndBlynk()
{
    if (WiFi.status() != WL_CONNECTED)
    {
        Serial.println("Connecting to WiFi...");

        WiFi.begin(ssid, pass);

        while (WiFi.status() != WL_CONNECTED)
        {
            delay(500);
            Serial.print(".");
        }

        Serial.println("\nWiFi Connected");
    }

    if (!Blynk.connected())
    {
        Serial.println("Connecting to Blynk...");

        Blynk.connect();

        if (Blynk.connected())
            Serial.println("Blynk Connected");
        else
            Serial.println("Blynk Connection Failed");
    }
}

void setup()
{
    Serial.begin(115200);
    Serial.println("Connecting to WiFi...");

    WiFi.begin(ssid, pass);

    while (WiFi.status() != WL_CONNECTED)
    {
        delay(500);
        Serial.print(".");
    }

    Serial.println("\nWiFi Connected");

    Blynk.config(BLYNK_AUTH_TOKEN);
    Blynk.connect();

    Serial.println("Connected to WiFi & Blynk");
    STM.begin(115200, SERIAL_8N1, 16, 17);

    Serial.println("ESP32 Ready");

    NimBLEDevice::init("EnvMonitor");

    NimBLEServer *server = NimBLEDevice::createServer();

    NimBLEService *service =
        server->createService(SERVICE_UUID);

    sensorCharacteristic =
        service->createCharacteristic(
            CHARACTERISTIC_UUID,
            NIMBLE_PROPERTY::READ |
            NIMBLE_PROPERTY::NOTIFY
        );

    sensorCharacteristic->setValue("Waiting...");

    service->start();

    NimBLEAdvertising *advertising = NimBLEDevice::getAdvertising();

    advertising->setName("EnvMonitor");     // Advertise device name
    advertising->addServiceUUID(SERVICE_UUID);
    advertising->enableScanResponse(true);  // Put name in scan response if needed
    advertising->start();

    Serial.println("BLE Started");
}

void loop()
{
     static unsigned long lastReconnect = 0;

    if ((WiFi.status() != WL_CONNECTED || !Blynk.connected()) &&
        millis() - lastReconnect > 5000)
    {
        lastReconnect = millis();
        connectToWiFiAndBlynk();
    }

    Blynk.run();
    static String line;

    while (STM.available())
    {
        char c = STM.read();

        if (c == '\n')
{
    Serial.println(line);

    // Variables
    char date[11];
    char timeStr[9];

    float temperature;
    float humidity;
    float pressure;
    float gas;
    float lux;
    int gasValid;

    // Parse CSV
    int fields = sscanf(line.c_str(),
                        "%10[^,],%8[^,],%f,%f,%f,%f,%d,%f",
                        date,
                        timeStr,
                        &temperature,
                        &humidity,
                        &pressure,
                        &gas,
                        &gasValid,
                        &lux);

    if (fields == 8)
    {
        // Send to Blynk
        Blynk.virtualWrite(V0, temperature);
        Blynk.virtualWrite(V1, humidity);
        Blynk.virtualWrite(V2, pressure);
        Blynk.virtualWrite(V3, gas);
        Blynk.virtualWrite(V4, lux);

        Serial.println("Sent to Blynk");
    }
    else
    {
        Serial.printf("Parse Failed (%d)\n", fields);
        line = "";
    }

    // BLE Notification
    sensorCharacteristic->setValue(line.c_str());
    sensorCharacteristic->notify();

    line = "";
}
        else if (c != '\r')
        {
            line += c;
        }
    }
}