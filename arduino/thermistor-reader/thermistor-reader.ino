// Eight-channel NTC thermistor reader
//
// Hardware: Wemos D1 mini v4 (ESP8266), LC Tech ADS1256 module, SH1106 128x64 I2C OLED.
// Each channel is a divider: VREF (2.5 V, ADR03 pin 6) -> 39k -> AINx -> NTC -> GND,
// read single-ended against AINCOM. The reading is ratiometric, so VREF drops out:
//   R_ntc = R_fixed * code / (2^22 - code)
//
// Pinout (GPIO numbers):
//   ADS1256 SCLK  -> GPIO14      SH1106 SDA -> GPIO4
//   ADS1256 DIN   -> GPIO13      SH1106 SCL -> GPIO5
//   ADS1256 DOUT  -> GPIO12      SH1106 VCC -> 3V3
//   ADS1256 CS    -> GPIO15      SH1106 GND -> GND
//   ADS1256 DRDY  -> GPIO16
//   ADS1256 PDWN  -> 3V3 (or GPIO2, see PIN_ADS_PDWN)
//   AHT10 SDA     -> GPIO0 (D3)  AHT10 SCL -> GPIO2 (D4), VCC 3V3, optional
//   (enclosure temperature and humidity; on its own pins because the AHT10
//   is known to upset other devices on a shared I2C bus)
//   ADS1256 5V    -> VBUS (5 V)
//   ADS1256 GND   -> GND
//
// Libraries: ESP8266 Arduino core, U8g2.
// Copy secrets.h.example to secrets.h and fill in your network.
//
// HTTP endpoints:
//   /                web page, refreshes every second
//   /api/temps       JSON, all channels (slope_c_per_min: least-squares slope over the last 60 s)
//   /api/temp?ch=N   plain text temperature of channel N (0-7) in C, "nan" if invalid
//   /api/history     JSON, the last HISTORY_POINTS readings of every channel (for the graph)
//   /chart.umd.js    Chart.js, served from flash (chart_js.h)

#include "chart_js.h" // gzipped Chart.js, served at /chart.umd.js
#include "health.h"
#include "secrets.h"
#include <ESP8266WebServer.h>
#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <SPI.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <math.h>
#include <stdarg.h>

// ---------------------------------------------------------------- settings

const char *HOSTNAME = "thermistors"; // also http://thermistors.local

// Static IP. Set USE_STATIC_IP to 0 for DHCP.
#define USE_STATIC_IP 1
IPAddress STATIC_IP( 192, 168, 8, 51 );
IPAddress STATIC_GATEWAY( 192, 168, 8, 1 );
IPAddress STATIC_SUBNET( 255, 255, 255, 0 );
IPAddress STATIC_DNS( 192, 168, 8, 1 );

// Thermistor and divider values. Measure each 39k resistor and enter it for best accuracy.
const float R_FIXED[8] = { 39200, 39300, 39000, 39000, 38800, 38600, 39000, 39100 };
const float NTC_R25 = 10000.0f;                      // NTC resistance at 25 C
const float NTC_BETA = 3950.0f;                      // B value from the thermistor's data sheet
float TEMP_OFFSET_C[8] = { 0, 0, 0, 0, 0, 0, 0, 0 }; // per-channel calibration offset

// Temperature history for the web page graph: one point every HISTORY_INTERVAL_S seconds.
// 600 points at 5 s is 50 minutes and uses about 9.6 KB of RAM.
const uint16_t HISTORY_POINTS = 600;
const uint16_t HISTORY_INTERVAL_S = 5;

// Same labels as the main controller (peliter-ai-v12).
// T0 CT cold tower, T1 AM ambient (room air), T2 RM between radiators, T3 HI hot pump -> Peltier,
// T4 CI cold pump -> Peltier, T5 CO Peltier -> tower top, T6 HO Peltier -> radiator 1,
// T7 RO radiator 2 -> hot tank.
const char *CHANNEL_NAMES[8] = { "T0 CT", "T1 AM", "T2 RM", "T3 HI", "T4 CI", "T5 CO", "T6 HO", "T7 RO" };

// Smoothing: 1.0 = none, smaller = smoother but slower (new = old + a * (raw - old)).
const float FILTER_ALPHA = 0.8f;

// ADS1256 data rate and oversampling.
// Each channel takes OVERSAMPLE back-to-back conversions and averages them. Averaging N
// samples at R SPS spans N/R seconds, which cancels mains hum at every multiple of R/N Hz.
// Make N/R a multiple of 0.1 s to cancel both 50 and 60 Hz. Scan time is about 8 * N / R.
//   DRATE         OVERSAMPLE  window   8-channel scan
//   0x23 10 SPS        1      100 ms   0.8 s   (no oversampling)
//   0x72 60 SPS        6      100 ms   0.8 s
//   0x72 60 SPS       12      200 ms   1.6 s   (default)
//   0x82 100 SPS      20      200 ms   1.6 s
//   0x92 500 SPS     100      200 ms   1.6 s
// Other codes: 0x63 50 SPS, 0xA1 1000 SPS. Above about 500 SPS the ESP8266 may miss samples
// while WiFi is busy; it then just averages over a slightly longer window.
const uint8_t ADS_DRATE = 0x72;
const uint16_t OVERSAMPLE = 12;
const uint16_t ADS_SPS = 60; // the rate ADS_DRATE selects; keep the two in step

// ---------------------------------------------------------------- pins

const uint8_t PIN_ADS_CS = 15;
const uint8_t PIN_ADS_DRDY = 16;
const int PIN_ADS_PDWN = -1; // set to 2 if PDWN is wired to GPIO2 instead of 3V3
const uint8_t PIN_I2C_SDA = 4;
const uint8_t PIN_I2C_SCL = 5;
const uint8_t PIN_AHT_SDA = 0; // D3, has a pull-up on the D1 mini, high at boot as GPIO0 must be
const uint8_t PIN_AHT_SCL = 2; // D4, likewise for GPIO2
// SCLK GPIO14, MISO GPIO12, MOSI GPIO13 are the fixed hardware SPI pins.

// ---------------------------------------------------------------- ADS1256

enum : uint8_t {
    REG_STATUS = 0x00,
    REG_MUX = 0x01,
    REG_ADCON = 0x02,
    REG_DRATE = 0x03,
    CMD_WAKEUP = 0x00,
    CMD_RDATA = 0x01,
    CMD_SDATAC = 0x0F,
    CMD_RREG = 0x10,
    CMD_WREG = 0x50,
    CMD_SELFCAL = 0xF0,
    CMD_SYNC = 0xFC,
    CMD_RESET = 0xFE
};

// fCLKIN is 7.68 MHz, so SCLK must stay under 1.92 MHz.
SPISettings adsSpi( 1000000, MSBFIRST, SPI_MODE1 );

const float CODE_VREF = 4194304.0f; // 2^22: code for an input equal to VREF at PGA 1

enum ChanStatus : uint8_t { ST_NODATA, ST_OK, ST_OPEN, ST_SHORT, ST_ADCERR };
const char *STATUS_TEXT[] = { "nodata", "ok", "open", "short", "adc_error" };

struct Channel {
    int32_t raw = 0;
    float ohms = NAN;
    float tempC = NAN;
    ChanStatus status = ST_NODATA;
    uint32_t updatedMs = 0;
};
Channel chans[8];

bool adsReady = false;
uint8_t convCh = 0;        // channel being converted now
uint32_t convStartMs = 0;  // start of the current sample, for the DRDY timeout
bool drdyArmed = false;    // DRDY has gone high since the last read, so a low means new data
uint16_t unarmedReads = 0; // samples in a row taken without seeing DRDY go high
int64_t sampleSum = 0;     // oversampling accumulator for convCh
uint16_t sampleCount = 0;
uint32_t scanCount = 0;
uint32_t scanStartUs = 0; // when the current 8-channel scan started
uint32_t lastAdsInitMs = 0;

// ---------------------------------------------------------------- log
//
// logf() prints a line to Serial and keeps it in a ring buffer served at /log,
// so ADC restarts and Wi-Fi drops can be read over the network. Each line starts
// with the uptime in seconds.
char logBuf[3072]; // small: the ESP8266 has only ~25 KB of heap left
size_t logHead = 0;
bool logWrapped = false;

void logf( const char *fmt, ... ) {
    char line[200];
    const uint32_t ms = millis();
    int n = snprintf( line, sizeof( line ), "%lu.%03lu ", (unsigned long)( ms / 1000 ), (unsigned long)( ms % 1000 ) );
    va_list ap;
    va_start( ap, fmt );
    vsnprintf( line + n, sizeof( line ) - n, fmt, ap );
    va_end( ap );
    size_t len = strlen( line );
    if( len > 0 && line[len - 1] != '\n' && len < sizeof( line ) - 1 ) {
        line[len++] = '\n';
        line[len] = 0;
    }
    Serial.print( line );
    for( size_t i = 0; i < len; i++ ) {
        logBuf[logHead++] = line[i];
        if( logHead == sizeof( logBuf ) ) {
            logHead = 0;
            logWrapped = true;
        }
    }
}

// ADC restart and loop-stall diagnostics, also in /api/temps
uint32_t adcRestarts = 0;      // DRDY timeouts since boot
uint32_t lastAdcRestartMs = 0; // millis() of the last one, 0 = none
uint32_t loopGapMs = 0;        // time between the last two loop() passes
uint32_t maxLoopGapMs = 0;     // longest since boot
uint32_t heapMin = UINT32_MAX; // lowest free heap seen by loop() since boot

// ---------------------------------------------------------------- slope

// Rate of change of every channel, a least-squares line through the readings of the
// last SLOPE_WINDOW_S seconds, in C per minute. Fed once per 8-channel scan (~1.6 s).
const uint16_t SLOPE_WINDOW_S = 60;
const uint8_t SLOPE_SLOTS = 64; // > SLOPE_WINDOW_S / scan time
uint32_t slopeMs[SLOPE_SLOTS];
float slopeVal[SLOPE_SLOTS][8]; // NAN = no good reading in that scan
uint8_t slopeHead = 0, slopeCount = 0;

void slopeAddScan() {
    slopeMs[slopeHead] = millis();
    for( uint8_t i = 0; i < 8; i++ )
        slopeVal[slopeHead][i] = chans[i].status == ST_OK ? chans[i].tempC : NAN;
    slopeHead = ( slopeHead + 1 ) % SLOPE_SLOTS;
    if( slopeCount < SLOPE_SLOTS )
        slopeCount++;
}

// C per minute, NAN until there are at least 20 s of good readings in the window.
float slopePerMin( uint8_t ch ) {
    const uint32_t now = millis();
    float sx = 0, sy = 0;
    uint8_t n = 0;
    uint32_t first = 0, last = 0;
    float yRef = NAN;
    // pass 1: means (x in s relative to now, y relative to the newest reading, for float precision)
    for( uint8_t k = 0; k < slopeCount; k++ ) {
        uint8_t j = ( slopeHead + SLOPE_SLOTS - 1 - k ) % SLOPE_SLOTS; // newest first
        uint32_t age = now - slopeMs[j];
        if( age > SLOPE_WINDOW_S * 1000UL )
            break;
        float v = slopeVal[j][ch];
        if( isnan( v ) )
            continue;
        if( isnan( yRef ) ) {
            yRef = v;
            last = slopeMs[j];
        }
        first = slopeMs[j];
        sx += -(float)age / 1000.0f;
        sy += v - yRef;
        n++;
    }
    if( n < 5 || last - first < 20000 )
        return NAN;
    const float mx = sx / n, my = sy / n;
    // pass 2: centred sums
    float sxx = 0, sxy = 0;
    for( uint8_t k = 0; k < slopeCount; k++ ) {
        uint8_t j = ( slopeHead + SLOPE_SLOTS - 1 - k ) % SLOPE_SLOTS;
        uint32_t age = now - slopeMs[j];
        if( age > SLOPE_WINDOW_S * 1000UL )
            break;
        float v = slopeVal[j][ch];
        if( isnan( v ) )
            continue;
        float dx = -(float)age / 1000.0f - mx, dy = ( v - yRef ) - my;
        sxx += dx * dx;
        sxy += dx * dy;
    }
    return sxx > 0 ? sxy / sxx * 60.0f : NAN;
}

void adsSelect() {
    SPI.beginTransaction( adsSpi );
    digitalWrite( PIN_ADS_CS, LOW );
    delayMicroseconds( 1 );
}
void adsDeselect() {
    delayMicroseconds( 1 );
    digitalWrite( PIN_ADS_CS, HIGH );
    SPI.endTransaction();
}

void adsCommand( uint8_t cmd ) {
    adsSelect();
    SPI.transfer( cmd );
    adsDeselect();
}

void adsWriteReg( uint8_t reg, uint8_t val ) {
    adsSelect();
    SPI.transfer( CMD_WREG | reg );
    SPI.transfer( 0x00 ); // one register
    SPI.transfer( val );
    adsDeselect();
    delayMicroseconds( 5 );
}

uint8_t adsReadReg( uint8_t reg ) {
    adsSelect();
    SPI.transfer( CMD_RREG | reg );
    SPI.transfer( 0x00 );
    delayMicroseconds( 7 ); // t6 = 50 clock periods
    uint8_t v = SPI.transfer( 0xFF );
    adsDeselect();
    return v;
}

bool adsWaitDrdy( uint32_t timeoutMs ) {
    uint32_t t0 = millis();
    while( digitalRead( PIN_ADS_DRDY ) == HIGH ) {
        if( millis() - t0 > timeoutMs )
            return false;
        yield();
    }
    return true;
}

// Read the latest conversion. The ADC keeps converting the same channel.
int32_t adsReadData() {
    adsSelect();
    SPI.transfer( CMD_RDATA );
    delayMicroseconds( 7 );
    uint32_t v = (uint32_t)SPI.transfer( 0xFF ) << 16;
    v |= (uint32_t)SPI.transfer( 0xFF ) << 8;
    v |= SPI.transfer( 0xFF );
    adsDeselect();
    if( v & 0x800000 )
        v |= 0xFF000000; // sign extend 24 to 32 bits
    return (int32_t)v;
}

// Start converting the next channel, then read the result of the one that just finished.
// This is the multiplexer cycling sequence from the ADS1256 data sheet.
int32_t adsSwitchAndRead( uint8_t nextCh ) {
    adsWriteReg( REG_MUX, ( nextCh << 4 ) | 0x08 ); // AINx vs AINCOM
    adsCommand( CMD_SYNC );
    delayMicroseconds( 5 );
    adsCommand( CMD_WAKEUP );
    delayMicroseconds( 2 );
    return adsReadData();
}

bool adsInit() {
    lastAdsInitMs = millis();
    if( PIN_ADS_PDWN >= 0 ) {
        pinMode( PIN_ADS_PDWN, OUTPUT );
        digitalWrite( PIN_ADS_PDWN, LOW );
        delay( 2 );
        digitalWrite( PIN_ADS_PDWN, HIGH );
        delay( 30 );
    }
    adsCommand( CMD_SDATAC );
    delay( 1 );
    adsCommand( CMD_RESET );
    delay( 5 );
    if( !adsWaitDrdy( 500 ) ) {
        logf( "ADS1256: no DRDY after reset" );
        return false;
    }
    adsCommand( CMD_SDATAC );
    delay( 1 );

    uint8_t id = adsReadReg( REG_STATUS ) >> 4;
    if( id != 3 ) {
        logf( "ADS1256: bad ID %u (expected 3)", id );
        return false;
    }

    // Write all four registers in one burst with auto-calibration off. With auto-cal on,
    // each write that changes the buffer, gain or rate starts a calibration, and the
    // writes that follow during it can be lost (the data rate stayed at 30k SPS).
    const uint8_t want[4] = {
        0x02,     // STATUS: MSB first, auto-cal off, input buffer on
        0x08,     // MUX: AIN0 vs AINCOM
        0x00,     // ADCON: clock out off, sensor detect off, PGA 1
        ADS_DRATE // DRATE
    };
    bool regsOk = false;
    for( uint8_t attempt = 0; attempt < 3 && !regsOk; attempt++ ) {
        adsWaitDrdy( 100 );
        adsSelect();
        SPI.transfer( CMD_WREG | REG_STATUS );
        SPI.transfer( 3 ); // four registers
        for( uint8_t i = 0; i < 4; i++ )
            SPI.transfer( want[i] );
        adsDeselect();
        delay( 2 );
        uint8_t st = adsReadReg( REG_STATUS ), mux = adsReadReg( REG_MUX );
        uint8_t adcon = adsReadReg( REG_ADCON ), dr = adsReadReg( REG_DRATE );
        logf( "ADS1256 regs: STATUS=0x%02X MUX=0x%02X ADCON=0x%02X DRATE=0x%02X\n", st, mux, adcon, dr );
        regsOk = ( st & 0x0E ) == want[0] && mux == want[1] && ( adcon & 0x7F ) == want[2] && dr == want[3];
        if( !regsOk )
            logf( "ADS1256: register readback mismatch, retrying" );
    }
    if( !regsOk )
        return false;

    adsCommand( CMD_SELFCAL ); // offset and gain calibration at the new settings
    delay( 1 );
    if( !adsWaitDrdy( 3000 ) ) {
        logf( "ADS1256: self-cal timeout" );
        return false;
    }
    logf( "ADS1256 ready: DRATE 0x%02X, %u samples per channel\n", ADS_DRATE, OVERSAMPLE );

    convCh = 0;
    sampleSum = 0;
    sampleCount = 0;
    drdyArmed = false;
    scanStartUs = micros();
    adsCommand( CMD_SYNC );
    delayMicroseconds( 5 );
    adsCommand( CMD_WAKEUP );
    convStartMs = millis();
    return true;
}

void updateChannel( uint8_t ch, double code ) {
    Channel &c = chans[ch];
    c.raw = (int32_t)lround( code );
    c.updatedMs = millis();
    float ratio = (float)( code / CODE_VREF ); // AIN / VREF
    if( ratio > 0.985f ) {                     // colder than about -70 C: thermistor missing or open
        c.status = ST_OPEN;
        c.ohms = NAN;
        c.tempC = NAN;
        return;
    }
    if( ratio < 0.004f ) { // under about 160 ohms: shorted
        c.status = ST_SHORT;
        c.ohms = NAN;
        c.tempC = NAN;
        return;
    }
    float r = R_FIXED[ch] * ratio / ( 1.0f - ratio );
    float t = 1.0f / ( 1.0f / 298.15f + logf( r / NTC_R25 ) / NTC_BETA ) - 273.15f + TEMP_OFFSET_C[ch];
    if( c.status == ST_OK && !isnan( c.tempC ) && FILTER_ALPHA < 1.0f ) {
        t = c.tempC + FILTER_ALPHA * ( t - c.tempC );
    }
    c.ohms = r;
    c.tempC = t;
    c.status = ST_OK;
}

void serviceAdc() {
    if( !adsReady ) {
        if( millis() - lastAdsInitMs > 5000 ) {
            adsReady = adsInit();
        }
        return;
    }
    uint32_t elapsed = millis() - convStartMs;
    bool drdyLow = digitalRead( PIN_ADS_DRDY ) == LOW;
    // DRDY goes high after each read and low when the next sample is ready, so
    // normally a low only counts after a high has been seen (drdyArmed). But when
    // a loop() pass takes longer than one conversion (16.7 ms at 60 SPS: a display
    // update or a web request), the next sample is ready before we look again and
    // DRDY is only high for a moment, which polling can't catch. That used to look
    // like DRDY stuck low and restarted the ADC (2026-12-18 log: "DRDY stuck low,
    // loop gap 19 ms"). So a low also counts once two conversion periods have
    // passed since the last read. A line that really is stuck low is caught by
    // counting samples taken that way in a row.
    const uint32_t UNARMED_OK_MS = 2000 / ADS_SPS + 1;
    const uint16_t UNARMED_LIMIT = 50;
    if( !drdyLow )
        drdyArmed = true;
    if( drdyLow && ( drdyArmed || elapsed >= UNARMED_OK_MS ) ) {
        if( drdyArmed ) {
            unarmedReads = 0;
        } else if( ++unarmedReads >= UNARMED_LIMIT ) {
            adcRestarts++;
            lastAdcRestartMs = millis();
            logf( "ADC restart #%lu: DRDY low for %u samples in a row without going high. Check the DRDY wire to GPIO16", (unsigned long)adcRestarts,
                  unarmedReads );
            unarmedReads = 0;
            for( auto &c : chans ) {
                c.status = ST_ADCERR;
                c.tempC = NAN;
                c.ohms = NAN;
            }
            adsReady = adsInit();
            return;
        }
        drdyArmed = false;
        if( sampleCount + 1 < OVERSAMPLE ) {
            // More samples to take on this channel: read and let the ADC keep going.
            sampleSum += adsReadData();
            sampleCount++;
            convStartMs = millis();
            return;
        }
        // Last sample: switch to the next channel and read this one's final sample.
        uint8_t next = ( convCh + 1 ) & 7;
        sampleSum += adsSwitchAndRead( next );
        sampleCount++;
        updateChannel( convCh, (double)sampleSum / sampleCount );
        sampleSum = 0;
        sampleCount = 0;
        if( convCh == 7 ) {
            scanCount++;
            slopeAddScan();
            // Time from the start of channel 0 to the end of channel 7, and the samples per
            // second that works out to (8 channels x OVERSAMPLE samples in that time).
            uint32_t nowUs = micros();
            float scanS = ( nowUs - scanStartUs ) / 1e6f;
            scanStartUs = nowUs;
            float sps = scanS > 0 ? ( 8.0f * OVERSAMPLE ) / scanS : 0;
            Serial.printf( "scan %lu  %.3f s  %.1f SPS:", (unsigned long)scanCount, scanS, sps );
            for( uint8_t i = 0; i < 8; i++ ) {
                if( chans[i].status == ST_OK )
                    Serial.printf( " %.2f", chans[i].tempC );
                else
                    Serial.printf( " %s", STATUS_TEXT[chans[i].status] );
            }
            Serial.println();
        }
        convCh = next;
        convStartMs = millis();
    } else if( elapsed > 2000 ) {
        // Log enough to tell a stalled loop (loop gap near or over 2 s: the
        // conversions happened, the code just didn't look) from a real ADC or
        // wiring fault (short loop gap: DRDY never came).
        adcRestarts++;
        lastAdcRestartMs = millis();
        logf( "ADC restart #%lu: DRDY %s, %lu ms since last sample, ch %u sample %u/%u, armed %d, loop gap %lu ms, heap %u", (unsigned long)adcRestarts,
              drdyLow ? "stuck low" : "never came", (unsigned long)elapsed, convCh, sampleCount, OVERSAMPLE, drdyArmed, (unsigned long)loopGapMs,
              ESP.getFreeHeap() );
        for( auto &c : chans ) {
            c.status = ST_ADCERR;
            c.tempC = NAN;
            c.ohms = NAN;
        }
        adsReady = adsInit();
    }
}

// ---------------------------------------------------------------- enclosure sensor
//
// Optional AHT10 inside the case, for the "is it overheating with the lid on?"
// question. The ESP8266's Wire is bit-banged, so the AHT10 gets its own pins by
// pointing Wire at them for each transaction and back at the OLED's pins after.
// A reading every AHT_PERIOD_MS: start a measurement, read it 100 ms later.
// Missing sensor: boxTempC stays NAN and it's retried every 30 s.
const uint8_t AHT_ADDR = 0x38;
const uint32_t AHT_PERIOD_MS = 5000;
float boxTempC = NAN;
float boxRh = NAN;
bool ahtOk = false;
bool ahtMeasuring = false;
uint32_t ahtLastMs = 0;
uint32_t ahtStartMs = 0;

void ahtBus( bool on ) {
    if( on ) {
        Wire.begin( PIN_AHT_SDA, PIN_AHT_SCL );
        Wire.setClock( 100000 );
    } else {
        Wire.begin( PIN_I2C_SDA, PIN_I2C_SCL );
        Wire.setClock( 400000 );
    }
}

bool ahtWrite3( uint8_t a, uint8_t b, uint8_t c ) {
    Wire.beginTransmission( AHT_ADDR );
    Wire.write( a );
    Wire.write( b );
    Wire.write( c );
    return Wire.endTransmission() == 0;
}

void serviceAht() {
    const uint32_t now = millis();
    if( !ahtMeasuring ) {
        if( now - ahtLastMs < ( ahtOk ? AHT_PERIOD_MS : 30000UL ) && ahtLastMs != 0 )
            return;
        ahtLastMs = now;
        ahtBus( true );
        bool ok = true;
        if( !ahtOk ) // calibrate / initialise
            ok = ahtWrite3( 0xE1, 0x08, 0x00 );
        if( ok )
            ok = ahtWrite3( 0xAC, 0x33, 0x00 ); // start a measurement
        ahtBus( false );
        if( ok ) {
            ahtMeasuring = true;
            ahtStartMs = now;
        } else {
            static bool scanned = false;
            if( !scanned ) { // once per boot: what's on the AHT10 pins?
                scanned = true;
                pinMode( PIN_AHT_SDA, INPUT );
                pinMode( PIN_AHT_SCL, INPUT );
                const int sda = digitalRead( PIN_AHT_SDA ), scl = digitalRead( PIN_AHT_SCL );
                // try both ways round, at 100 kHz and 20 kHz, in case the wires are crossed
                String found;
                const uint8_t pins[2][2] = { { PIN_AHT_SDA, PIN_AHT_SCL }, { PIN_AHT_SCL, PIN_AHT_SDA } };
                for( int w = 0; w < 2; w++ ) {
                    for( uint32_t hz : { 100000UL, 20000UL } ) {
                        Wire.begin( pins[w][0], pins[w][1] );
                        Wire.setClock( hz );
                        for( uint8_t a = 0x08; a < 0x78; a++ ) {
                            Wire.beginTransmission( a );
                            if( Wire.endTransmission() == 0 ) {
                                char t[48];
                                snprintf( t, sizeof( t ), " 0x%02X (SDA GPIO%u, %lu kHz)", a, pins[w][0], (unsigned long)( hz / 1000 ) );
                                found += t;
                            }
                        }
                    }
                }
                ahtBus( false );
                logf( "AHT10 not found. GPIO%u (SDA) idles %s, GPIO%u (SCL) idles %s. Devices answering:%s", PIN_AHT_SDA, sda ? "high" : "LOW", PIN_AHT_SCL,
                      scl ? "high" : "LOW", found.length() ? found.c_str() : " none" );
            }
            if( ahtOk )
                logf( "AHT10 not answering" );
            ahtOk = false;
            boxTempC = boxRh = NAN;
        }
        return;
    }
    if( now - ahtStartMs < 100 )
        return;
    ahtMeasuring = false;
    uint8_t b[6] = {};
    ahtBus( true );
    const bool got = Wire.requestFrom( AHT_ADDR, (uint8_t)6 ) == 6;
    for( int i = 0; got && i < 6; i++ )
        b[i] = Wire.read();
    ahtBus( false );
    if( !got || ( b[0] & 0x80 ) ) { // no answer, or still busy
        if( ahtOk )
            logf( "AHT10 read failed" );
        ahtOk = false;
        boxTempC = boxRh = NAN;
        return;
    }
    const uint32_t h = ( (uint32_t)b[1] << 12 ) | ( (uint32_t)b[2] << 4 ) | ( b[3] >> 4 );
    const uint32_t t = ( (uint32_t)( b[3] & 0x0F ) << 16 ) | ( (uint32_t)b[4] << 8 ) | b[5];
    if( !ahtOk )
        logf( "AHT10 found" );
    ahtOk = true;
    boxRh = h * 100.0f / 1048576.0f;
    boxTempC = t * 200.0f / 1048576.0f - 50.0f;
}

// ---------------------------------------------------------------- display

U8G2_SH1106_128X64_NONAME_F_HW_I2C oled( U8G2_R0, U8X8_PIN_NONE, PIN_I2C_SCL, PIN_I2C_SDA );
uint32_t lastDisplayMs = 0;

void drawCell( uint8_t ch, int x, int y ) {
    char buf[12];
    const Channel &c = chans[ch];
    if( c.status == ST_OK )
        snprintf( buf, sizeof( buf ), "%u%7.3f", ch, c.tempC );
    else if( c.status == ST_OPEN )
        snprintf( buf, sizeof( buf ), "%u  OPEN", ch );
    else if( c.status == ST_SHORT )
        snprintf( buf, sizeof( buf ), "%u  SHRT", ch );
    else if( c.status == ST_ADCERR )
        snprintf( buf, sizeof( buf ), "%u   ERR", ch );
    else
        snprintf( buf, sizeof( buf ), "%u  ----", ch );
    oled.drawStr( x, y, buf );
}

void updateDisplay() {
    oled.clearBuffer();
    oled.setFont( u8g2_font_7x13_tf );
    for( uint8_t row = 0; row < 4; row++ ) {
        int y = 13 + row * 16;
        drawCell( row, 1, y );      // left column: channels 0-3
        drawCell( row + 4, 66, y ); // right column: channels 4-7
    }
    oled.drawVLine( 63, 0, 64 );
    // Small marker in the top right corner while WiFi is down
    if( WiFi.status() != WL_CONNECTED && ( millis() / 500 ) % 2 )
        oled.drawBox( 124, 0, 4, 4 );
    oled.sendBuffer();
}

void showMessage( const char *l1, const char *l2 ) {
    oled.clearBuffer();
    oled.setFont( u8g2_font_7x13_tf );
    oled.drawStr( 0, 20, l1 );
    oled.drawStr( 0, 40, l2 );
    oled.sendBuffer();
}

// ---------------------------------------------------------------- WiFi

ESP8266WebServer server( 80 );
uint32_t lastWifiCheckMs = 0;
uint32_t lastWifiBeginMs = 0;
bool wasConnected = false;
bool mdnsStarted = false;

void wifiBegin() {
    WiFi.disconnect();
#if USE_STATIC_IP
    WiFi.config( STATIC_IP, STATIC_GATEWAY, STATIC_SUBNET, STATIC_DNS );
#endif
    WiFi.begin( WIFI_SSID, WIFI_PASSWORD );
    lastWifiBeginMs = millis();
}

void serviceWifi() {
    if( millis() - lastWifiCheckMs < 1000 )
        return;
    lastWifiCheckMs = millis();
    bool connected = WiFi.status() == WL_CONNECTED;
    if( connected && !wasConnected ) {
        logf( "WiFi connected: %s  RSSI %d dBm\n", WiFi.localIP().toString().c_str(), WiFi.RSSI() );
        if( !mdnsStarted && MDNS.begin( HOSTNAME ) ) {
            MDNS.addService( "http", "tcp", 80 );
            mdnsStarted = true;
        }
    } else if( !connected && wasConnected ) {
        logf( "WiFi lost, reconnecting" );
    }
    wasConnected = connected;
    // The core retries on its own; start over if that hasn't worked within 30 s.
    if( !connected && millis() - lastWifiBeginMs > 30000 ) {
        logf( "WiFi: restarting connection" );
        wifiBegin();
    }
}

// ---------------------------------------------------------------- web

// Chart.js is served by the device itself from chart_js.h, so the graph works without internet.
const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Thermistors</title>
<script src="/chart.umd.js"></script>
<style>
body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:0;padding:16px}
h1{font-size:1.2em;margin:0 0 12px}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(150px,1fr));gap:10px}
.c{background:#222;border-radius:8px;padding:12px;border-left:4px solid #444}
.n{color:#9ab;font-size:.9em}.t{font-size:2em;font-weight:600;margin-top:4px}
.r{color:#777;font-size:.8em}.sl{color:#cbd5e1;font-size:.95em;margin-top:2px}.bad .t{color:#e66}
.chart{background:#222;border-radius:8px;padding:10px;margin-top:12px;height:360px}
#s{color:#777;font-size:.8em;margin-top:12px}
</style></head><body>
<h1>Thermistors</h1><div class="grid" id="g"></div>
<div class="chart"><canvas id="chart"></canvas></div><div id="s"></div>
<script>
const COLORS=['#3b82f6','#22c55e','#f59e0b','#ef4444','#a855f7','#06b6d4','#ec4899','#eab308'];
let chart=null,interval=5,lastAdd=0,maxPoints=600;
// rate of change over the last 60 s, shown on the cold tower (T0) and hot tank (T1) cards
function fmtSlope(v){return (v>0?'+':v<0?'\u2212':'')+Math.abs(v).toFixed(3)+' &deg;C/min';}
function label(t){return new Date(t).toLocaleTimeString([],{hour:'2-digit',minute:'2-digit',second:'2-digit'});}
function makeChart(names){
 chart=new Chart(document.getElementById('chart'),{type:'line',
  data:{labels:[],datasets:names.map((n,i)=>({label:n,data:[],borderColor:COLORS[i],backgroundColor:COLORS[i],
   borderWidth:2,pointRadius:0,tension:0.2,spanGaps:false}))},
  options:{responsive:true,maintainAspectRatio:false,animation:false,interaction:{mode:'index',intersect:false},
   plugins:{legend:{labels:{color:'#ddd'}},tooltip:{callbacks:{label:c=>c.dataset.label+': '+(c.parsed.y==null?'-':c.parsed.y.toFixed(2)+' °C')}}},
   scales:{x:{ticks:{color:'#999',maxTicksLimit:8,maxRotation:0}},y:{ticks:{color:'#999'},title:{display:true,text:'°C',color:'#999'}}}}});
}
function addPoint(t,vals){
 chart.data.labels.push(label(t));
 vals.forEach((v,i)=>chart.data.datasets[i].data.push(v));
 if(chart.data.labels.length>maxPoints){chart.data.labels.shift();chart.data.datasets.forEach(d=>d.data.shift());}
}
async function loadHistory(names){
 makeChart(names);
 try{
  const h=await (await fetch('/api/history',{cache:'no-store'})).json();
  interval=h.interval_s;maxPoints=h.max_points;
  const n=h.ch[0].length,now=Date.now();
  for(let k=0;k<n;k++)addPoint(now-(n-1-k)*interval*1000,h.ch.map(a=>a[k]));
  chart.update();
 }catch(e){}
 lastAdd=Date.now();
}
async function tick(){
 try{
  const d=await (await fetch('/api/temps',{cache:'no-store'})).json();
  document.getElementById('g').innerHTML=d.channels.map(c=>{
   const ok=c.status==='ok';
   return `<div class="c ${ok?'':'bad'}" style="border-left-color:${COLORS[c.ch]}"><div class="n">${c.name}</div>`+
    `<div class="t">${ok?c.temp_c.toFixed(2)+' &deg;C':c.status.toUpperCase()}</div>`+
    (c.ch<2?`<div class="sl">${ok&&c.slope_c_per_min!=null?fmtSlope(c.slope_c_per_min):'slope --'}</div>`:'')+
    `<div class="r">${ok?(c.ohms/1000).toFixed(3)+' k&Omega;':'&nbsp;'} &middot; raw ${c.raw}</div></div>`;
  }).join('');
  document.getElementById('s').textContent=`scan ${d.scan} · uptime ${d.uptime_s} s · RSSI ${d.rssi} dBm · ${d.adc_restarts} ADC restarts · ${d.box_temp_c!=null?'case '+d.box_temp_c.toFixed(1)+' \u00b0C '+d.box_rh.toFixed(0)+'% RH · ':''}RAM free ${(d.heap_free/1024).toFixed(1)} KB (min ${(d.heap_min/1024).toFixed(1)}, largest block ${(d.heap_largest/1024).toFixed(1)})`;
  if(!chart&&typeof Chart!=='undefined')await loadHistory(d.channels.map(c=>c.name));
  if(chart&&Date.now()-lastAdd>=interval*1000){
   lastAdd=Date.now();
   addPoint(lastAdd,d.channels.map(c=>c.status==='ok'?c.temp_c:null));
   chart.update();
  }
 }catch(e){document.getElementById('s').textContent='connection lost';}
}
tick();setInterval(tick,1000);
</script></body></html>)rawliteral";

// ---------------------------------------------------------------- history

int16_t history[HISTORY_POINTS][8]; // centi-degrees C, HIST_NONE = no reading
const int16_t HIST_NONE = INT16_MIN;
uint16_t histHead = 0; // next slot to write
uint16_t histCount = 0;
uint32_t lastHistMs = 0;

void serviceHistory() {
    if( millis() - lastHistMs < HISTORY_INTERVAL_S * 1000UL )
        return;
    lastHistMs = millis();
    for( uint8_t i = 0; i < 8; i++ ) {
        const Channel &c = chans[i];
        bool fresh = c.status == ST_OK && millis() - c.updatedMs < 10000;
        float v = c.tempC * 100.0f;
        history[histHead][i] = ( fresh && v > -32000 && v < 32000 ) ? (int16_t)lroundf( v ) : HIST_NONE;
    }
    histHead = ( histHead + 1 ) % HISTORY_POINTS;
    if( histCount < HISTORY_POINTS )
        histCount++;
}

void addCommonHeaders() {
    server.sendHeader( "Access-Control-Allow-Origin", "*" );
    server.sendHeader( "Cache-Control", "no-store" );
}

void handleRoot() {
    addCommonHeaders();
    server.send_P( 200, "text/html", INDEX_HTML );
}

void handleTemps() {
    String s;
    s.reserve( 1700 );
    s += F( "{\"device\":\"" );
    s += HOSTNAME;
    s += F( "\",\"uptime_s\":" );
    s += millis() / 1000;
    s += F( ",\"oversample\":" );
    s += OVERSAMPLE;
    s += F( ",\"scan\":" );
    s += scanCount;
    s += F( ",\"rssi\":" );
    s += WiFi.RSSI();
    s += F( ",\"adc_restarts\":" );
    s += adcRestarts;
    s += F( ",\"last_adc_restart_s\":" );
    s += lastAdcRestartMs ? String( lastAdcRestartMs / 1000 ) : String( "null" );
    s += F( ",\"max_loop_ms\":" );
    s += maxLoopGapMs;
    s += F( ",\"heap_free\":" );
    s += ESP.getFreeHeap();
    s += F( ",\"heap_min\":" );
    s += heapMin;
    s += F( ",\"heap_largest\":" );
    s += ESP.getMaxFreeBlockSize();
    s += F( ",\"box_temp_c\":" );
    s += isnan( boxTempC ) ? String( "null" ) : String( boxTempC, 2 );
    s += F( ",\"box_rh\":" );
    s += isnan( boxRh ) ? String( "null" ) : String( boxRh, 1 );
    s += F( ",\"health\":" );
    s += healthJson( boxTempC );
    s += F( ",\"channels\":[" );
    uint32_t now = millis();
    for( uint8_t i = 0; i < 8; i++ ) {
        const Channel &c = chans[i];
        bool ok = c.status == ST_OK;
        if( i )
            s += ',';
        s += F( "{\"ch\":" );
        s += i;
        s += F( ",\"name\":\"" );
        s += CHANNEL_NAMES[i];
        s += F( "\",\"temp_c\":" );
        s += ok ? String( c.tempC, 3 ) : String( "null" );
        s += F( ",\"ohms\":" );
        s += ok ? String( c.ohms, 1 ) : String( "null" );
        s += F( ",\"raw\":" );
        s += c.raw;
        s += F( ",\"status\":\"" );
        s += STATUS_TEXT[c.status];
        s += F( "\",\"age_ms\":" );
        s += c.updatedMs ? String( now - c.updatedMs ) : String( "null" );
        float sl = ok ? slopePerMin( i ) : NAN;
        s += F( ",\"slope_c_per_min\":" );
        s += isnan( sl ) ? String( "null" ) : String( sl, 4 );
        s += '}';
    }
    s += F( "]}" );
    addCommonHeaders();
    server.send( 200, "application/json", s );
}

// History as {"interval_s":5,"max_points":600,"ch":[[oldest..newest] x 8]}, streamed in
// pieces because the whole thing is too big to build in RAM at once.
void handleHistory() {
    addCommonHeaders();
    server.setContentLength( CONTENT_LENGTH_UNKNOWN );
    server.send( 200, "application/json", "" );
    String s;
    s.reserve( 1100 );
    s += F( "{\"interval_s\":" );
    s += HISTORY_INTERVAL_S;
    s += F( ",\"max_points\":" );
    s += HISTORY_POINTS;
    s += F( ",\"ch\":[" );
    uint16_t start = ( histHead + HISTORY_POINTS - histCount ) % HISTORY_POINTS;
    for( uint8_t ch = 0; ch < 8; ch++ ) {
        s += ch ? F( ",[" ) : F( "[" );
        for( uint16_t k = 0; k < histCount; k++ ) {
            int16_t v = history[( start + k ) % HISTORY_POINTS][ch];
            if( k )
                s += ',';
            if( v == HIST_NONE )
                s += F( "null" );
            else
                s += String( v / 100.0f, 2 );
            if( s.length() > 1000 ) {
                server.sendContent( s );
                s = "";
            }
        }
        s += ']';
    }
    s += F( "]}" );
    server.sendContent( s );
    server.sendContent( "" ); // end of chunked response
}

void handleChartJs() {
    server.sendHeader( "Cache-Control", "max-age=86400" );
    server.sendHeader( "Content-Encoding", "gzip" );
    server.send_P( 200, "application/javascript", (PGM_P)chart_js_gz, chart_js_gz_len );
}

void handleTemp() {
    addCommonHeaders();
    if( !server.hasArg( "ch" ) ) {
        server.send( 400, "text/plain", "missing ch=0..7\n" );
        return;
    }
    int ch = server.arg( "ch" ).toInt();
    if( ch < 0 || ch > 7 ) {
        server.send( 400, "text/plain", "ch must be 0..7\n" );
        return;
    }
    const Channel &c = chans[ch];
    server.send( 200, "text/plain", c.status == ST_OK ? String( c.tempC, 3 ) : String( "nan" ) );
}

// /log: the log ring buffer, oldest line first
void handleLog() {
    const size_t n = logWrapped ? sizeof( logBuf ) : logHead;
    char *out = (char *)malloc( n + 1 );
    if( !out ) {
        server.send( 503, "text/plain", "out of memory\n" );
        return;
    }
    size_t k = 0;
    if( logWrapped ) {
        memcpy( out, logBuf + logHead, sizeof( logBuf ) - logHead );
        k = sizeof( logBuf ) - logHead;
    }
    memcpy( out + k, logBuf, logHead );
    out[n] = 0;
    // drop the partial first line of a wrapped buffer
    const char *start = out;
    if( logWrapped ) {
        const char *nl = strchr( out, '\n' );
        if( nl )
            start = nl + 1;
    }
    addCommonHeaders();
    server.send( 200, "text/plain", start );
    free( out );
}

// Times one loop() step and logs it if it held the loop up for long.
template <typename F> void timed( const char *what, F f ) {
    const uint32_t t0 = millis();
    f();
    const uint32_t dt = millis() - t0;
    if( dt >= 300 )
        logf( "%s took %lu ms", what, (unsigned long)dt );
}

// ---------------------------------------------------------------- setup / loop

void setup() {
    Serial.begin( 115200 );
    Serial.println();
    logf( "Thermistor reader starting, reset reason: %s", ESP.getResetReason().c_str() );
    // After a crash, log where it happened. Decode epc1 with addr2line against
    // the .elf of the same build.
    const rst_info *ri = ESP.getResetInfoPtr();
    if( ri && ( ri->reason == REASON_EXCEPTION_RST || ri->reason == REASON_SOFT_WDT_RST || ri->reason == REASON_WDT_RST ) )
        logf( "crash info: %s", ESP.getResetInfo().c_str() );

    pinMode( PIN_ADS_CS, OUTPUT );
    digitalWrite( PIN_ADS_CS, HIGH );
    pinMode( PIN_ADS_DRDY, INPUT );
    SPI.begin();

    oled.begin();
    oled.setBusClock( 400000 );
    oled.setDisplayRotation( U8G2_R2 );
    showMessage( "Thermistors", "WiFi..." );

    WiFi.persistent( false );
    WiFi.mode( WIFI_STA );
    WiFi.setSleepMode( WIFI_NONE_SLEEP );
    WiFi.hostname( HOSTNAME );
    WiFi.setAutoReconnect( true );
    wifiBegin();

    server.on( "/", handleRoot );
    server.on( "/api/temps", handleTemps );
    server.on( "/log", handleLog );
    server.on( "/api/temp", handleTemp );
    server.on( "/api/history", handleHistory );
    server.on( "/chart.umd.js", handleChartJs );
    server.onNotFound( []() { server.send( 404, "text/plain", "not found\n" ); } );
    server.begin();

    adsReady = adsInit();

    // Show the IP address for a few seconds if WiFi comes up quickly
    uint32_t t0 = millis();
    while( WiFi.status() != WL_CONNECTED && millis() - t0 < 10000 )
        delay( 100 );
    if( WiFi.status() == WL_CONNECTED ) {
        showMessage( WiFi.localIP().toString().c_str(), HOSTNAME );
        delay( 3000 );
    }
    convStartMs = millis(); // the conversion started in adsInit() is long done; DRDY is still valid
    scanStartUs = micros();
}

void loop() {
    static uint32_t lastLoopMs = millis();
    const uint32_t now = millis();
    loopGapMs = now - lastLoopMs;
    lastLoopMs = now;
    if( loopGapMs > maxLoopGapMs )
        maxLoopGapMs = loopGapMs;
    const uint32_t heapNow = ESP.getFreeHeap();
    if( heapNow < heapMin )
        heapMin = heapNow;

    serviceAdc();
    timed( "WiFi check", serviceWifi );
    timed( "AHT10", serviceAht );
    timed( "history", serviceHistory );
    timed( "web request", []() { server.handleClient(); } );
    if( mdnsStarted )
        timed( "mDNS", []() { MDNS.update(); } );
    if( millis() - lastDisplayMs >= 500 ) {
        lastDisplayMs = millis();
        timed( "display", updateDisplay );
    }
}
