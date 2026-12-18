// health.h: the same small "health" report on every board in the vortex
// cooler (controller, thermistor reader, PWM switcher, fan controller, power
// meter, regulator bridge), so memory and temperature can be watched across
// all of them. Call healthTick() from loop() and add healthJson() to a status
// reply as  ,"health":{...}
//
//   uptime_s      seconds since boot
//   reset_reason  why the board last started (a crash shows here)
//   heap_free     free heap now, bytes (internal RAM on an ESP32)
//   heap_min      lowest free heap since boot
//   heap_largest  largest free block: below ~2 KB, allocations start failing
//   rssi          Wi-Fi signal, dBm
//   cpu_temp_c    the chip's own temperature sensor (ESP32 only, about +-5 C,
//                 reads the die, which runs warmer than the air in the box).
//                 The ESP8266 has none: null unless the sketch passes a
//                 temperature from another sensor on the board.
#pragma once
#include <Arduino.h>
#if defined( ESP8266 )
#include <ESP8266WiFi.h>
#elif defined( ESP32 )
#include <WiFi.h>
#include <esp_heap_caps.h>
#endif

static uint32_t healthHeapMin = UINT32_MAX;

inline uint32_t healthHeapFree() {
#if defined( ESP32 )
    return heap_caps_get_free_size( MALLOC_CAP_INTERNAL );
#else
    return ESP.getFreeHeap();
#endif
}

// Call often from loop(). On an ESP32 the IDF keeps the minimum itself.
inline void healthTick() {
#if !defined( ESP32 )
    const uint32_t f = healthHeapFree();
    if( f < healthHeapMin )
        healthHeapMin = f;
#endif
}

inline String healthResetReason() {
#if defined( ESP32 )
    switch( esp_reset_reason() ) {
    case ESP_RST_POWERON:
        return "power on";
    case ESP_RST_SW:
        return "software restart";
    case ESP_RST_PANIC:
        return "crash (panic)";
    case ESP_RST_INT_WDT:
        return "interrupt watchdog";
    case ESP_RST_TASK_WDT:
        return "task watchdog";
    case ESP_RST_WDT:
        return "watchdog";
    case ESP_RST_BROWNOUT:
        return "brownout";
    case ESP_RST_DEEPSLEEP:
        return "deep sleep";
    case ESP_RST_EXT:
        return "reset pin";
    default:
        return "other";
    }
#else
    return ESP.getResetReason();
#endif
}

// The health object, braces included. boardTempC: a temperature from another
// sensor on the board, used when the chip has no sensor of its own.
inline String healthJson( float boardTempC = NAN ) {
    float t = boardTempC;
#if defined( ESP32 )
    if( isnan( t ) )
        t = temperatureRead();
#endif
    String s;
    s.reserve( 200 );
    s += F( "{\"uptime_s\":" );
    s += millis() / 1000;
    s += F( ",\"reset_reason\":\"" );
    s += healthResetReason();
    s += F( "\",\"heap_free\":" );
    s += healthHeapFree();
    s += F( ",\"heap_min\":" );
#if defined( ESP32 )
    s += (uint32_t)heap_caps_get_minimum_free_size( MALLOC_CAP_INTERNAL );
    s += F( ",\"heap_largest\":" );
    s += (uint32_t)heap_caps_get_largest_free_block( MALLOC_CAP_INTERNAL );
#else
    s += healthHeapMin == UINT32_MAX ? healthHeapFree() : healthHeapMin;
    s += F( ",\"heap_largest\":" );
    s += ESP.getMaxFreeBlockSize();
#endif
    s += F( ",\"rssi\":" );
    s += WiFi.RSSI();
    s += F( ",\"cpu_temp_c\":" );
    s += isnan( t ) ? String( "null" ) : String( t, 1 );
    s += '}';
    return s;
}
