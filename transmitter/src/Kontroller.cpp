#include <Arduino.h>
#include "EspNowRcLink/Transmitter.h"

// ======================================================
// Beallitasok
// ======================================================

#define PPM_PIN 19
#define CHANNELS 8

// PPM hatarok
#define PPM_SYNC_US       3000
#define PPM_MIN_US         800
#define PPM_MAX_US        2200

// Ha 100 ms-ig nem jon ervenyes PPM frame,
// nem kuldunk tovabb RC csomagokat.
#define PPM_TIMEOUT_US   100000UL

// ESP-NOW RC kuldesi periodus
#define SEND_INTERVAL_MS 20

// Serial kiiras
#define DEBUG_INTERVAL_MS 250


// ======================================================
// ESP-NOW RC transmitter
// ======================================================

EspNowRcLink::Transmitter tx;


// ======================================================
// PPM valtozok
// ======================================================

// Ebbe epul az aktualis PPM frame
volatile uint16_t ppmBuilding[CHANNELS];

// Ide kerul az utolso teljes, ervenyes frame
volatile uint16_t ppmChannels[CHANNELS];

// Aktualis csatorna index
volatile uint8_t ppmIndex = 0;

// Utolso jel el ideje
volatile uint32_t lastEdgeUs = 0;

// Utolso TELJES ervenyes PPM frame ideje
volatile uint32_t lastValidFrameUs = 0;


// ======================================================
// PPM interrupt
// ======================================================

void IRAM_ATTR ppmISR()
{
    uint32_t now = micros();
    uint32_t diff = now - lastEdgeUs;

    lastEdgeUs = now;

    // ------------------------------------------
    // Sync gap
    // ------------------------------------------

    if (diff > PPM_SYNC_US)
    {
        // Csak akkor fogadjuk el,
        // ha pontosan 8 csatornat kaptunk
        if (ppmIndex == CHANNELS)
        {
            for (uint8_t i = 0; i < CHANNELS; i++)
            {
                ppmChannels[i] = ppmBuilding[i];
            }

            lastValidFrameUs = now;
        }

        ppmIndex = 0;
        return;
    }


    // ------------------------------------------
    // Normal RC csatorna
    // ------------------------------------------

    if (
        diff >= PPM_MIN_US &&
        diff <= PPM_MAX_US &&
        ppmIndex < CHANNELS
    )
    {
        ppmBuilding[ppmIndex] = diff;
        ppmIndex++;
    }
}


// ======================================================
// PPM snapshot keszitese
// ======================================================

bool readPpm(uint16_t *values)
{
    uint32_t lastFrame;

    noInterrupts();

    lastFrame = lastValidFrameUs;

    for (uint8_t i = 0; i < CHANNELS; i++)
    {
        values[i] = ppmChannels[i];
    }

    interrupts();


    // Meg nem kaptunk egyetlen teljes frame-et sem
    if (lastFrame == 0)
    {
        return false;
    }


    // Ellenorizzuk, hogy friss-e a jel
    uint32_t age = micros() - lastFrame;

    if (age > PPM_TIMEOUT_US)
    {
        return false;
    }

    return true;
}


// ======================================================
// ESP-NOW csatornak elkuldese
// ======================================================

void sendChannels(const uint16_t *values)
{
    size_t i = 0;

    for (
        size_t c = EspNowRcLink::RC_CHANNEL_MIN;
        c <= EspNowRcLink::RC_CHANNEL_MAX;
        c++
    )
    {
        // espnow-rclink ervenyes tartomanya
        uint16_t value = constrain(
            values[i],
            880,
            2120
        );

        tx.setChannel(c, value);

        i++;
    }

    // Jelezzuk a librarynak,
    // hogy a csatornak keszen allnak kuldesre
    tx.commit();
}


// ======================================================
// Debug
// ======================================================

void printChannels(const uint16_t *values)
{
    for (uint8_t i = 0; i < CHANNELS; i++)
    {
        Serial.print("CH");
        Serial.print(i + 1);
        Serial.print(": ");
        Serial.print(values[i]);

        if (i < CHANNELS - 1)
        {
            Serial.print("   ");
        }
    }

    Serial.println();
}


// ======================================================
// SETUP
// ======================================================

void setup()
{
    Serial.begin(115200);

    delay(500);

    Serial.println();
    Serial.println("==============================");
    Serial.println("RadioMaster -> PPM -> ESP-NOW");
    Serial.println("==============================");
    Serial.println();

    Serial.print("PPM GPIO: ");
    Serial.println(PPM_PIN);


    // ------------------------------------------
    // PPM input
    // ------------------------------------------

    pinMode(PPM_PIN, INPUT);

    attachInterrupt(
        digitalPinToInterrupt(PPM_PIN),
        ppmISR,
        RISING
    );


    // ------------------------------------------
    // ESP-NOW RC Link
    // ------------------------------------------

    Serial.println("ESP-NOW transmitter inditasa...");

    // true = a library kezeli a WiFi-t
    tx.begin(true);

    Serial.println("ESP-NOW transmitter elindult.");
    Serial.println("Varakozas PPM jelre...");
}


// ======================================================
// LOOP
// ======================================================

void loop()
{
    // Nagyon fontos:
    // ezt folyamatosan hivni kell,
    // ez kezeli a pairinget es az ESP-NOW kommunikaciot.
    tx.update();


    static uint32_t nextSend = 0;
    static uint32_t lastDebug = 0;
    static bool ppmWasOk = false;

    uint32_t nowMs = millis();


    // ==================================================
    // 50 Hz-es RC kuldes
    // ==================================================

    if ((int32_t)(nowMs - nextSend) >= 0)
    {
        nextSend = nowMs + SEND_INTERVAL_MS;

        uint16_t values[CHANNELS];

        bool ppmOk = readPpm(values);

        if (ppmOk)
        {
            sendChannels(values);

            if (!ppmWasOk)
            {
                Serial.println("PPM OK - RC adas aktiv.");
                ppmWasOk = true;
            }
        }
        else
        {
            // FONTOS:
            // ilyenkor NEM commitolunk uj RC csomagot.
            //
            // Tehat ha megszakad a Pocket -> ESP32 PPM,
            // nem kuldjuk tovabb a regi beragadt stick
            // ertekeket.

            if (ppmWasOk)
            {
                Serial.println("!!! PPM LOST !!!");
                ppmWasOk = false;
            }
        }
    }


    // ==================================================
    // Debug kiiras
    // ==================================================

    if (nowMs - lastDebug >= DEBUG_INTERVAL_MS)
    {
        lastDebug = nowMs;

        uint16_t values[CHANNELS];

        if (readPpm(values))
        {
            printChannels(values);
        }
    }
}