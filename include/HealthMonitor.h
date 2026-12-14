#ifndef HEALTHMONITOR_H
#define HEALTHMONITOR_H

#include <Arduino.h>
#if defined(ESP8266)
#include <ESP8266WiFi.h>
#elif defined(ESP32)
#include <WiFi.h>
#else
#error "HealthMonitor requires an ESP8266 or ESP32 target"
#endif
#include <time.h>

// Configuration
#define HEALTH_CHECK_INTERVAL 60000      // 60 seconds
#define HEALTH_RSSI_GOOD -70             // dBm
#define HEALTH_RSSI_POOR -80             // dBm
#define HEALTH_HEAP_LOW 10000            // bytes
#define HEALTH_HEAP_CRITICAL 5000        // bytes
#define HEALTH_SENSOR_READ_TIMEOUT 300   // seconds
#define HEALTH_MQTT_FAILURE_RESET 300000 // reset MQTT failures after 5 minutes

class HealthMonitor {
public:
    enum HealthStatus {
        HEALTHY,
        DEGRADED,
        CRITICAL,
        UNKNOWN
    };

    struct WiFiHealth {
        bool connected;
        int rssi;
        String ip;
    };

    struct MQTTHealth {
        bool connected;
        uint32_t failures;
        uint32_t reconnects;
    };

    struct SystemHealth {
        uint32_t uptime;
        uint32_t freeHeap;
        uint32_t minFreeHeap;
        uint32_t maxAllocHeap;
        String version;
    };

    struct LoopHealth {
        uint32_t iterationsPerSecond;
        uint32_t averageDurationUs;
        uint32_t maxDurationUs;
    };

    struct SensorHealth {
        String type;
        bool operational;
        uint32_t lastReadAge;  // seconds since last read
    };

    struct NTPHealth {
        bool synced;
        time_t timestamp;
    };

    struct HealthData {
        HealthStatus status;
        WiFiHealth wifi;
        MQTTHealth mqtt;
        SystemHealth system;
        LoopHealth loop;
        SensorHealth sensor;
        NTPHealth ntp;
    };

    HealthMonitor();
    void begin(const char* fwVersion);
    bool shouldUpdate();  // Check if it's time to update
    void update();        // Collect all metrics
    
    // Status
    HealthStatus getStatus();
    String getStatusString();
    HealthData getData();
    String getStatusJSON();
    
    // Event recording
    void recordMQTTFailure();
    void recordMQTTReconnect();
    void recordLoopIteration(uint32_t durationUs);
    void recordSensorRead();
    void setSensorType(const char* type);
    void setSensorOperational(bool operational);
    void setMQTTConnected(bool connected);
    
    // Configuration
    void setCheckInterval(uint32_t intervalMs);
    uint32_t getCheckInterval();
    
private:
    HealthStatus calculateStatus();
    void collectWiFiHealth();
    void collectMQTTHealth();
    void collectSystemHealth();
    void collectLoopHealth();
    void collectSensorHealth();
    void collectNTPHealth();
    
    // State
    HealthData _data;
    unsigned long _lastUpdate;
    unsigned long _lastSensorRead;
    unsigned long _lastMqttFailure;
    unsigned long _loopRateWindowStart;
    uint32_t _loopRateIterationCount;
    uint32_t _loopSampleCount;
    uint64_t _loopDurationTotalUs;
    uint32_t _loopMaxDurationUs;
    uint32_t _checkInterval;
    String _firmwareVersion;
    String _sensorType;
    bool _sensorOperational;
    bool _mqttConnected;
};

#endif // HEALTHMONITOR_H
