/*
 * M5Mp3 Winamp-style MP3 Player for M5Stack Cardputer-Adv
 * WITH BLUETOOTH SPEAKER SUPPORT
 *
 * ============================================================================
 * CREDITS
 * ============================================================================
 *
 * Adapted from M5Mp3 by VolosR: https://github.com/VolosR/M5Mp3
 * Bluetooth A2DP support added on top of original work.
 *
 * ============================================================================
 * CHANGES FROM ORIGINAL
 * ============================================================================
 *
 * - Replaced ESP32-audioI2S with ESP8266Audio
 * - Uses M5Cardputer.Speaker (ES8311) OR Bluetooth A2DP speaker
 * - Press 'b' to open Bluetooth menu (scan / connect / disconnect)
 * - Press 'r' for random track (was 'b' before)
 * - Custom AudioOutput classes for both local speaker and BT
 * - Removed ESP32Time dependency (uses millis() instead)
 * - Added ES8311 audio codec support
 *
 * ============================================================================
 * LIBRARIES REQUIRED
 * ============================================================================
 *
 * - ESP8266Audio          https://github.com/earlephilhower/ESP8266Audio
 * - ESP32-A2DP            https://github.com/pschatzmann/ESP32-A2DP
 * - M5Cardputer           (included with M5Stack board support)
 *
 * IMPORTANT: ESP32-A2DP must be version >= 1.8.0
 * Install via Arduino Library Manager or PlatformIO.
 *
 * ============================================================================
 * BLUETOOTH MENU CONTROLS
 * ============================================================================
 *
 *  b          - Open / close Bluetooth menu
 *  UP  (;)    - Move cursor up in BT menu
 *  DOWN (.)   - Move cursor down in BT menu
 *  ENTER      - Connect to selected device  (in BT menu)
 *              OR confirm action
 *  d          - Disconnect current BT speaker (anywhere)
 *
 * ============================================================================
 * AUDIO OUTPUT ROUTING
 * ============================================================================
 *
 *  No BT connected  →  M5Cardputer built-in speaker (ES8311)
 *  BT connected     →  Bluetooth A2DP speaker
 *                       (built-in speaker is muted automatically)
 */

#include <SPI.h>
#include <FS.h>
#include <SD.h>
#include <M5Cardputer.h>

// ESP8266Audio
#include <AudioOutput.h>
#include <AudioFileSourceSD.h>
#include <AudioFileSourceID3.h>
#include <AudioGeneratorMP3.h>

// Bluetooth A2DP
#include "BluetoothA2DPSource.h"

#include "font.h"

// ============================================================
//  Display sprites
// ============================================================
M5Canvas sprite(&M5Cardputer.Display);
M5Canvas spr(&M5Cardputer.Display);

// ============================================================
//  microSD card pins
// ============================================================
#define SD_SCK  40
#define SD_MISO 39
#define SD_MOSI 14
#define SD_CS   12

// ============================================================
//  Bluetooth state
// ============================================================
BluetoothA2DPSource a2dpSource;

#define BT_MAX_DEVICES 10
struct BTDevice {
    char name[64];
    uint8_t address[6];
    bool valid;
};
BTDevice btDevices[BT_MAX_DEVICES];
int btDeviceCount   = 0;
int btMenuCursor    = 0;
bool btMenuOpen     = false;
bool btConnected    = false;
bool btScanning     = false;
char btConnectedName[64] = "";

// ============================================================
//  Shared PCM ring-buffer for BT streaming
//  The audio decoder writes here; the A2DP callback reads it.
// ============================================================
#define BT_BUF_SAMPLES  4096          // stereo int16 pairs
static int16_t  btRingBuf[BT_BUF_SAMPLES * 2]; // L+R interleaved
static volatile uint32_t btWriteIdx = 0;
static volatile uint32_t btReadIdx  = 0;
static SemaphoreHandle_t btBufMutex = nullptr;

// ============================================================
//  AudioOutput: built-in M5Cardputer speaker
// ============================================================
class AudioOutputM5CardputerSpeaker : public AudioOutput {
public:
    AudioOutputM5CardputerSpeaker(m5::Speaker_Class* spk) : _spk(spk) {}
    virtual ~AudioOutputM5CardputerSpeaker() {}

    virtual bool begin()  override { return true; }

    virtual bool ConsumeSample(int16_t sample[2]) override {
        if (_idx < kBufSz) {
            int32_t sum = (int32_t)sample[0] + (int32_t)sample[1];
            _buf[_triIdx][_idx++] = (int16_t)(sum / 2);
            return true;
        }
        flush();
        return false;
    }

    virtual void flush() override {
        if (_idx == 0) return;
        uint32_t wait = 0;
        while (_spk->isPlaying() && wait++ < 1000)
            vTaskDelay(1 / portTICK_PERIOD_MS);
        _spk->playRaw(_buf[_triIdx], _idx, hertz, false);
        _triIdx = (_triIdx + 1) % 3;
        _idx = 0;
    }

    virtual bool stop() override {
        flush();
        while (_spk->isPlaying())
            vTaskDelay(1 / portTICK_PERIOD_MS);
        return true;
    }

private:
    m5::Speaker_Class* _spk;
    static constexpr size_t kBufSz = 1536;
    int16_t _buf[3][kBufSz];
    size_t  _idx     = 0;
    size_t  _triIdx  = 0;
};

// ============================================================
//  AudioOutput: Bluetooth A2DP (writes into ring buffer)
// ============================================================
class AudioOutputBT : public AudioOutput {
public:
    AudioOutputBT() {}
    virtual ~AudioOutputBT() {}

    virtual bool begin()  override { return true; }

    virtual bool ConsumeSample(int16_t sample[2]) override {
        // Check if there's room in the ring buffer
        uint32_t nextWrite = (btWriteIdx + 2) % (BT_BUF_SAMPLES * 2);
        if (nextWrite == btReadIdx) return false;  // full

        btRingBuf[btWriteIdx]     = sample[0];  // L
        btRingBuf[btWriteIdx + 1] = sample[1];  // R
        btWriteIdx = (btWriteIdx + 2) % (BT_BUF_SAMPLES * 2);
        return true;
    }

    virtual void flush() override {}
    virtual bool stop()  override { return true; }
};

// ============================================================
//  A2DP source callback — called by BT stack on Core 0
// ============================================================
int32_t btAudioCallback(Frame* frame, int32_t frameCount) {
    int32_t filled = 0;
    for (int32_t i = 0; i < frameCount; i++) {
        if (btReadIdx == btWriteIdx) {
            // Buffer empty — send silence
            frame[i].channel1 = 0;
            frame[i].channel2 = 0;
        } else {
            frame[i].channel1 = btRingBuf[btReadIdx];
            frame[i].channel2 = btRingBuf[btReadIdx + 1];
            btReadIdx = (btReadIdx + 2) % (BT_BUF_SAMPLES * 2);
            filled++;
        }
    }
    return frameCount;
}

// ============================================================
//  BT scan result callback
// ============================================================
void btScanCallback(BTAdvertisedDevice* device) {
    if (btDeviceCount >= BT_MAX_DEVICES) return;
    // Only show devices that have a name (likely audio devices)
    if (device->haveName()) {
        strncpy(btDevices[btDeviceCount].name,
                device->getName().c_str(), 63);
        memcpy(btDevices[btDeviceCount].address,
               device->getAddress().getNative(), 6);
        btDevices[btDeviceCount].valid = true;
        btDeviceCount++;
        Serial.printf("BT device found: %s\n", device->getName().c_str());
    }
}

// ============================================================
//  Global variables
// ============================================================
unsigned short grays[18];
unsigned short gray;
unsigned short light;
int n            = 0;
int volume       = 10;  // 0–21
int bri          = 0;
int brightness[5]= {50, 100, 150, 200, 250};
bool isPlaying   = true;
bool stoped      = false;
bool nextS       = false;
bool volUp       = false;
int  g[14]       = {0};
int  graphSpeed  = 0;
int  textPos     = 60;
int  sliderPos   = 0;

TaskHandle_t handleAudioTask = NULL;

unsigned long trackStartTime    = 0;
unsigned long trackElapsedSeconds = 0;

#define MAX_FILES 100
String audioFiles[MAX_FILES];
int fileCount = 0;

// ESP8266Audio objects
AudioFileSourceSD* audioFile  = nullptr;
AudioFileSourceID3* audioId3  = nullptr;
AudioGeneratorMP3* audioMp3   = nullptr;

// Output objects (only one active at a time)
AudioOutputM5CardputerSpeaker* audioOutLocal = nullptr;
AudioOutputBT*                  audioOutBT   = nullptr;
AudioOutput*                    audioOut     = nullptr;  // active pointer

// ============================================================
//  Helpers
// ============================================================
void resetClock() {
    trackStartTime    = millis();
    trackElapsedSeconds = 0;
}

String getTimeString() {
    unsigned long elapsed = trackElapsedSeconds;
    if (trackStartTime > 0 && !stoped)
        elapsed = (millis() - trackStartTime) / 1000;
    int minutes = elapsed / 60;
    int seconds = elapsed % 60;
    char buf[6];
    snprintf(buf, sizeof(buf), "%02d:%02d", minutes, seconds);
    return String(buf);
}

// Switch audio output to BT
void switchToBT() {
    // Mute built-in speaker
    M5Cardputer.Speaker.setVolume(0);
    audioOut = audioOutBT;
    // Restart current track through new output
    nextS = true;
}

// Switch audio output to local speaker
void switchToLocal() {
    uint8_t vol = map(volume, 0, 21, 0, 255);
    M5Cardputer.Speaker.setVolume(vol);
    audioOut = audioOutLocal;
    nextS = true;
}

// ============================================================
//  Bluetooth menu — scan, list, connect, disconnect
// ============================================================
void startBTScan() {
    btDeviceCount = 0;
    btMenuCursor  = 0;
    btScanning    = true;
    memset(btDevices, 0, sizeof(btDevices));

    // Initialize BT if not already
    if (!btConnected) {
        a2dpSource.set_auto_reconnect(false);
        // We use discovery mode only here; actual connect done on selection
        BTScan* pScan = BTDevice::getScan();
        pScan->setAdvertisedDeviceCallbacks(new class BtScanCB(), true);
        pScan->setActiveScan(true);
        pScan->start(5, false);  // 5-second scan
    }
    btScanning = false;
}

// Simple BT scan callback wrapper class
class BtScanCB : public BTAdvertisedDeviceCallbacks {
    void onResult(BTAdvertisedDevice* device) override {
        btScanCallback(device);
    }
};

void connectBTDevice(int idx) {
    if (idx < 0 || idx >= btDeviceCount) return;
    Serial.printf("Connecting to BT: %s\n", btDevices[idx].name);
    strncpy(btConnectedName, btDevices[idx].name, 63);

    // Reset ring buffer
    btWriteIdx = 0;
    btReadIdx  = 0;

    // Start A2DP source — it will connect to the chosen device
    a2dpSource.start(btDevices[idx].name, btAudioCallback);

    btConnected = true;
    switchToBT();
    btMenuOpen = false;
}

void disconnectBT() {
    if (!btConnected) return;
    a2dpSource.stop();
    btConnected = false;
    memset(btConnectedName, 0, sizeof(btConnectedName));
    switchToLocal();
    Serial.println("BT disconnected");
}

// ============================================================
//  Draw Bluetooth overlay menu
// ============================================================
void drawBTMenu() {
    // Dark overlay
    sprite.fillRect(0, 0, 240, 135, 0x0000);
    sprite.fillRoundRect(10, 8, 220, 119, 6, 0x0841);

    // Title bar
    sprite.fillRoundRect(10, 8, 220, 18, 6, 0x001F);
    sprite.fillRect(10, 18, 220, 8, 0x001F);
    sprite.setTextFont(0);
    sprite.setTextColor(WHITE, 0x001F);
    sprite.setTextDatum(MC_DATUM);

    if (btConnected) {
        sprite.drawString("BT: " + String(btConnectedName), 120, 18);
    } else if (btScanning) {
        sprite.drawString("SCANNING...", 120, 18);
    } else {
        sprite.drawString("BLUETOOTH DEVICES", 120, 18);
    }

    sprite.setTextDatum(0);

    // Device list
    int listY = 30;
    if (btDeviceCount == 0 && !btScanning) {
        sprite.setTextColor(0x7BEF, 0x0841);
        sprite.drawString("No devices found.", 20, listY + 10);
        sprite.drawString("Press ENTER to scan.", 20, listY + 22);
    } else {
        for (int i = 0; i < btDeviceCount && i < 6; i++) {
            bool selected = (i == btMenuCursor);
            uint16_t bg = selected ? 0x001F : 0x0841;
            uint16_t fg = selected ? YELLOW : 0x7BEF;
            sprite.fillRect(14, listY + (i * 14), 212, 13, bg);
            sprite.setTextColor(fg, bg);
            String label = String(btDevices[i].name);
            if (label.length() > 26) label = label.substring(0, 25) + "~";
            sprite.drawString(label, 18, listY + 2 + (i * 14));
        }
    }

    // Currently connected indicator
    if (btConnected) {
        sprite.setTextColor(GREEN, 0x0841);
        sprite.drawString("Connected: " + String(btConnectedName), 14, 114);
    }

    // Footer hints
    sprite.setTextColor(0x4208, 0x0841);
    sprite.drawString(";/. nav  ENTER=conn  d=disc  b=close", 14, 125);

    sprite.pushSprite(0, 0);
}

// ============================================================
//  Main draw (unchanged from original, + BT icon)
// ============================================================
void draw() {
    // If BT menu is open, draw that instead
    if (btMenuOpen) {
        if (graphSpeed == 0) drawBTMenu();
        graphSpeed++;
        if (graphSpeed == 4) graphSpeed = 0;
        return;
    }

    if (graphSpeed == 0) {
        gray  = grays[15];
        light = grays[11];
        sprite.fillRect(0, 0, 240, 135, gray);
        sprite.fillRect(4, 8, 130, 122, BLACK);
        sprite.fillRect(129, 8, 5, 122, 0x0841);

        sliderPos = map(n, 0, fileCount, 8, 110);
        sprite.fillRect(129, sliderPos, 5, 20, grays[2]);
        sprite.fillRect(131, sliderPos + 4, 1, 12, grays[16]);

        sprite.fillRect(4, 2, 50, 2, ORANGE);
        sprite.fillRect(84, 2, 50, 2, ORANGE);
        sprite.fillRect(190, 2, 45, 2, ORANGE);
        sprite.fillRect(190, 6, 45, 3, grays[4]);
        sprite.drawFastVLine(3, 9, 120, light);
        sprite.drawFastVLine(134, 9, 120, light);
        sprite.drawFastHLine(3, 129, 130, light);
        sprite.drawFastHLine(0, 0, 240, light);
        sprite.drawFastHLine(0, 134, 240, light);
        sprite.fillRect(139, 0, 3, 135, BLACK);
        sprite.fillRect(148, 14, 86, 42, BLACK);
        sprite.fillRect(148, 59, 86, 16, BLACK);
        sprite.fillTriangle(162, 18, 162, 26, 168, 22, GREEN);
        sprite.fillRect(162, 30, 6, 6, RED);
        sprite.drawFastVLine(143, 0, 135, light);
        sprite.drawFastVLine(238, 0, 135, light);
        sprite.drawFastVLine(138, 0, 135, light);
        sprite.drawFastVLine(148, 14, 42, light);
        sprite.drawFastHLine(148, 14, 86, light);

        // Buttons
        for (int i = 0; i < 4; i++)
            sprite.fillRoundRect(148 + (i * 22), 94, 18, 18, 3, grays[4]);

        // Button icons
        sprite.fillRect(220, 104, 8, 2, grays[13]);
        sprite.fillRect(220, 108, 8, 2, grays[13]);
        sprite.fillTriangle(228, 102, 228, 106, 231, 105, grays[13]);
        sprite.fillTriangle(220, 106, 220, 110, 217, 109, grays[13]);

        if (!stoped) {
            sprite.fillRect(152, 104, 3, 6, grays[13]);
            sprite.fillRect(157, 104, 3, 6, grays[13]);
        } else {
            sprite.fillTriangle(156, 102, 156, 110, 160, 106, grays[13]);
        }

        // Volume bar
        sprite.fillRoundRect(172, 82, 60, 3, 2, YELLOW);
        sprite.fillRoundRect(155 + ((volume / 5) * 17), 80, 10, 8, 2, grays[2]);
        sprite.fillRoundRect(157 + ((volume / 5) * 17), 82, 6, 4, 2, grays[10]);

        // Brightness bar
        sprite.fillRoundRect(172, 124, 30, 3, 2, MAGENTA);
        sprite.fillRoundRect(172 + (bri * 5), 122, 10, 8, 2, grays[2]);
        sprite.fillRoundRect(174 + (bri * 5), 124, 6, 4, 2, grays[10]);

        // Battery
        sprite.drawRect(206, 119, 28, 12, GREEN);
        sprite.fillRect(234, 122, 3, 6, GREEN);

        // BT indicator (top-right corner, blue dot when connected)
        if (btConnected) {
            sprite.fillCircle(235, 8, 4, 0x001F);   // blue dot
            sprite.setTextColor(WHITE, gray);
            sprite.setTextFont(0);
            sprite.setTextDatum(0);
            sprite.drawString("BT", 225, 3);
        }

        // Spectrum graph
        for (int i = 0; i < 14; i++) {
            if (!stoped)
                g[i] = random(1, 5);
            for (int j = 0; j < g[i]; j++)
                sprite.fillRect(172 + (i * 4), 50 - j * 3, 3, 2, grays[4]);
        }

        sprite.setTextFont(0);
        sprite.setTextDatum(0);

        // Track list
        if (n < 5) {
            for (int i = 0; i < 10; i++) {
                if (i == n) sprite.setTextColor(WHITE, BLACK);
                else        sprite.setTextColor(GREEN, BLACK);
                if (i < fileCount)
                    sprite.drawString(audioFiles[i].substring(1, 20), 8, 10 + (i * 12));
            }
        }
        int yos = 0;
        if (n >= 5) {
            for (int i = n - 5; i < n - 5 + 10; i++) {
                if (i == n) sprite.setTextColor(WHITE, BLACK);
                else        sprite.setTextColor(GREEN, BLACK);
                if (i < fileCount)
                    sprite.drawString(audioFiles[i].substring(1, 20), 8, 10 + (yos * 12));
                yos++;
            }
        }

        sprite.setTextColor(grays[1], gray);
        sprite.drawString("WINAMP", 150, 4);
        sprite.setTextColor(grays[2], gray);
        sprite.drawString("LIST", 58, 0);
        sprite.setTextColor(grays[4], gray);
        sprite.drawString("VOL", 150, 80);
        sprite.drawString("LIG", 150, 122);

        if (isPlaying) {
            sprite.setTextColor(grays[8], BLACK);
            sprite.drawString("P", 152, 18);
            sprite.drawString("L", 152, 27);
            sprite.drawString("A", 152, 36);
            sprite.drawString("Y", 152, 45);
        } else {
            sprite.setTextColor(grays[8], BLACK);
            sprite.drawString("S", 152, 18);
            sprite.drawString("T", 152, 27);
            sprite.drawString("O", 152, 36);
            sprite.drawString("P", 152, 45);
        }

        sprite.setTextColor(GREEN, BLACK);
        sprite.setFont(&DSEG7_Classic_Mini_Regular_16);
        if (!stoped) {
            if (trackStartTime > 0)
                trackElapsedSeconds = (millis() - trackStartTime) / 1000;
            sprite.drawString(getTimeString(), 172, 18);
        }
        sprite.setTextFont(0);

        // Battery %
        int percent = 0;
        float bv = M5Cardputer.Power.getBatteryVoltage();
        if      (bv > 4.2f) percent = 100;
        else if (bv < 3.0f) percent = 1;
        else                percent = map((int)(bv * 100), 300, 420, 1, 100);
        sprite.setTextDatum(3);
        sprite.drawString(String(percent) + "%", 220, 121);

        sprite.setTextColor(BLACK, grays[4]);
        sprite.drawString("B", 220, 96);
        sprite.drawString("N", 198, 96);
        sprite.drawString("P", 176, 96);
        sprite.drawString("A", 154, 96);
        sprite.setTextColor(BLACK, grays[5]);
        sprite.drawString(">>", 202, 103);
        sprite.drawString("<<", 180, 103);

        spr.fillSprite(BLACK);
        spr.setTextColor(GREEN, BLACK);
        if (!stoped && n < fileCount)
            spr.drawString(audioFiles[n].substring(1, audioFiles[n].length()), textPos, 4);
        textPos -= 2;
        if (textPos < -300) textPos = 90;
        spr.pushSprite(&sprite, 148, 59);

        sprite.pushSprite(0, 0);
    }
    graphSpeed++;
    if (graphSpeed == 4) graphSpeed = 0;
}

// ============================================================
//  TFT + input task (Core 0)
// ============================================================
void Task_TFT(void *pvParameters) {
    while (1) {
        M5Cardputer.update();

        if (M5Cardputer.Keyboard.isChange()) {

            // ── BT MENU OPEN ───────────────────────────────────
            if (btMenuOpen) {
                if (M5Cardputer.Keyboard.isKeyPressed('b')) {
                    btMenuOpen = false;  // close menu
                }
                if (M5Cardputer.Keyboard.isKeyPressed(';')) {
                    btMenuCursor--;
                    if (btMenuCursor < 0) btMenuCursor = max(0, btDeviceCount - 1);
                }
                if (M5Cardputer.Keyboard.isKeyPressed('.')) {
                    btMenuCursor++;
                    if (btMenuCursor >= btDeviceCount) btMenuCursor = 0;
                }
                if (M5Cardputer.Keyboard.isKeyPressed(KEY_ENTER)) {
                    if (btDeviceCount == 0) {
                        // No devices yet — scan
                        btScanning = true;
                        startBTScan();
                    } else {
                        // Connect to selected device
                        connectBTDevice(btMenuCursor);
                    }
                }
                if (M5Cardputer.Keyboard.isKeyPressed('d')) {
                    disconnectBT();
                    btMenuOpen = false;
                }

            // ── NORMAL MODE ────────────────────────────────────
            } else {
                if (M5Cardputer.Keyboard.isKeyPressed('a')) {
                    isPlaying = !isPlaying;
                    stoped    = !stoped;
                }

                if (M5Cardputer.Keyboard.isKeyPressed('v')) {
                    isPlaying = false;
                    volUp = true;
                    volume += 5;
                    if (volume > 20) volume = 5;
                }

                if (M5Cardputer.Keyboard.isKeyPressed('l')) {
                    bri++;
                    if (bri == 5) bri = 0;
                    M5Cardputer.Display.setBrightness(brightness[bri]);
                }

                if (M5Cardputer.Keyboard.isKeyPressed('n')) {
                    resetClock();
                    isPlaying = false;
                    textPos   = 90;
                    n++;
                    if (n >= fileCount) n = 0;
                    nextS = 1;
                }

                if (M5Cardputer.Keyboard.isKeyPressed('p')) {
                    resetClock();
                    isPlaying = false;
                    textPos   = 90;
                    n--;
                    if (n < 0) n = fileCount - 1;
                    nextS = 1;
                }

                if (M5Cardputer.Keyboard.isKeyPressed(';')) {
                    n--;
                    if (n >= fileCount) n = 0;
                }

                if (M5Cardputer.Keyboard.isKeyPressed('.')) {
                    n++;
                    if (n < 0) n = fileCount - 1;
                }

                if (M5Cardputer.Keyboard.isKeyPressed(KEY_ENTER)) {
                    resetClock();
                    stoped    = false;
                    isPlaying = false;
                    textPos   = 90;
                    nextS     = 1;
                }

                // 'b' → open Bluetooth menu (was random; random moved to 'r')
                if (M5Cardputer.Keyboard.isKeyPressed('b')) {
                    btMenuOpen = true;
                    // Auto-scan when opening menu if no devices known
                    if (btDeviceCount == 0 && !btConnected) {
                        btScanning = true;
                        startBTScan();
                    }
                }

                // 'r' → random track  (was 'b' in original)
                if (M5Cardputer.Keyboard.isKeyPressed('r')) {
                    resetClock();
                    isPlaying = false;
                    textPos   = 90;
                    n = random(0, fileCount);
                    nextS = 1;
                }

                // 'd' → disconnect BT from anywhere
                if (M5Cardputer.Keyboard.isKeyPressed('d') && btConnected) {
                    disconnectBT();
                }
            }
        }

        draw();
        vTaskDelay(40 / portTICK_PERIOD_MS);
    }
}

// ============================================================
//  Audio task (Core 1)
// ============================================================
void Task_Audio(void *pvParameters) {
    while (1) {
        if (volUp) {
            if (audioOutLocal)
                audioOutLocal->SetGain((float)volume / 21.0f);
            if (!btConnected) {
                uint8_t vol = map(volume, 0, 21, 0, 255);
                M5Cardputer.Speaker.setVolume(vol);
            }
            isPlaying = 1;
            volUp = 0;
        }

        if (nextS) {
            // Stop current playback
            if (audioMp3 && audioMp3->isRunning())
                audioMp3->stop();
            delete audioId3;  audioId3  = nullptr;
            delete audioFile; audioFile = nullptr;
            // Don't delete audioMp3 — reuse it

            // Load new file through current active output
            if (n < fileCount) {
                audioFile = new AudioFileSourceSD(audioFiles[n].c_str());
                audioId3  = new AudioFileSourceID3(audioFile);
                if (!audioMp3) audioMp3 = new AudioGeneratorMP3();
                audioMp3->begin(audioId3, audioOut);
            }

            isPlaying = 1;
            nextS     = 0;
        }

        if (isPlaying && audioMp3) {
            if (!stoped) {
                if (audioMp3->isRunning()) {
                    if (!audioMp3->loop()) {
                        // End of file
                        resetClock();
                        n++;
                        if (n >= fileCount) n = 0;
                        nextS = 1;
                    }
                } else {
                    resetClock();
                    n++;
                    if (n >= fileCount) n = 0;
                    nextS = 1;
                }
            }
        }

        vTaskDelay(10 / portTICK_PERIOD_MS);
    }
}

// ============================================================
//  List MP3 files on SD card
// ============================================================
void listFiles(fs::FS &fs, const char *dirname, uint8_t levels) {
    Serial.printf("Listing directory: %s\n", dirname);
    File root = fs.open(dirname);
    if (!root || !root.isDirectory()) { Serial.println("Bad dir"); return; }

    File file = root.openNextFile();
    while (file && fileCount < MAX_FILES) {
        if (file.isDirectory()) {
            if (levels) listFiles(fs, file.name(), levels - 1);
        } else {
            String fn = file.name();
            fn.toLowerCase();
            if (fn.endsWith(".mp3")) {
                audioFiles[fileCount++] = "/" + String(file.name());
                Serial.println(file.name());
            }
        }
        file = root.openNextFile();
    }
    Serial.printf("Found %d MP3 files\n", fileCount);
}

// ============================================================
//  Setup
// ============================================================
void setup() {
    Serial.begin(115200);
    Serial.println("M5Mp3 Winamp + BT");
    delay(500);

    resetClock();

    auto cfg = M5.config();
    M5Cardputer.begin(cfg, true);
    M5Cardputer.Display.setRotation(1);
    M5Cardputer.Display.setBrightness(brightness[bri]);

    sprite.createSprite(240, 135);
    spr.createSprite(86, 16);

    // SD card
    SPI.begin(SD_SCK, SD_MISO, SD_MOSI);
    if (!SD.begin(SD_CS)) {
        M5Cardputer.Display.fillScreen(BLACK);
        M5Cardputer.Display.setTextColor(RED);
        M5Cardputer.Display.setCursor(10, 60);
        M5Cardputer.Display.println("SD Card Error!");
        while (1) delay(1000);
    }

    listFiles(SD, "/", MAX_FILES);

    if (fileCount == 0) {
        M5Cardputer.Display.fillScreen(BLACK);
        M5Cardputer.Display.setTextColor(YELLOW);
        M5Cardputer.Display.setCursor(10, 60);
        M5Cardputer.Display.println("No MP3 files!");
        while (1) delay(1000);
    }

    // Built-in speaker setup
    M5Cardputer.Speaker.begin();
    uint8_t vol = map(volume, 0, 21, 0, 255);
    M5Cardputer.Speaker.setVolume(vol);

    // Create both output objects; local is default
    audioOutLocal = new AudioOutputM5CardputerSpeaker(&M5Cardputer.Speaker);
    audioOutLocal->SetGain((float)volume / 21.0f);
    audioOutBT = new AudioOutputBT();
    audioOut   = audioOutLocal;  // default: built-in speaker

    // Ring-buffer mutex
    btBufMutex = xSemaphoreCreateMutex();

    // Start first track
    audioFile = new AudioFileSourceSD(audioFiles[n].c_str());
    audioId3  = new AudioFileSourceID3(audioFile);
    audioMp3  = new AudioGeneratorMP3();
    audioMp3->begin(audioId3, audioOut);

    // Grayscale palette
    int co = 214;
    for (int i = 0; i < 18; i++) {
        grays[i] = M5Cardputer.Display.color565(co, co, co + 40);
        co -= 13;
    }

    // Tasks
    xTaskCreatePinnedToCore(Task_TFT,   "Task_TFT",   20480, NULL, 2, NULL,             0);
    xTaskCreatePinnedToCore(Task_Audio, "Task_Audio", 10240, NULL, 3, &handleAudioTask, 1);

    Serial.println("Setup complete!");
}

void loop() {
    // Empty — everything runs in tasks
}
