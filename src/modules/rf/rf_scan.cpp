#include "rf_scan.h"
#include "core/led_control.h"
#include "core/sd_functions.h"
#include "core/type_convertion.h"
#include "rf_send.h"
#include <Arduino.h>
#include <globals.h>
#include <sstream>
#include <vector>

RFScan::RFScan() { setup(); }

RFScan::~RFScan() { deinitRfModule(); }

void RFScan::setup() {
    if (!initRfModule("rx", bruceConfigPins.rfFreq)) { return; }

    RCSwitch_Enable_Receive(rcswitch);

    if (bruceConfigPins.rfScanRange < 0 || bruceConfigPins.rfScanRange > 3) {
        bruceConfigPins.setRfScanRange(3);
    }
    if (bruceConfigPins.rfModule != CC1101_SPI_MODULE) { bruceConfigPins.setRfFxdFreq(1); }

    display_info(received, signals, ReadRAW, codesOnly, autoSave, title);

    if (bruceConfigPins.rfFxdFreq) frequency = bruceConfigPins.rfFreq;

    // Clear cache for RAW signal
    rcswitch.resetAvailable();
    returnToMenu = false;
    restartScan = false;

    return loop();
}

void RFScan::loop() {
    while (1) {
        if (check(EscPress) || returnToMenu) return;
        if (check(NextPress)) {
            select_menu_option();
            if (returnToMenu) return;
            return setup();
        }
        if (restartScan) return setup();

        if (bruceConfigPins.rfFxdFreq) frequency = bruceConfigPins.rfFreq;
        if (frequency <= 0) init_freqs();

        while (frequency <= 0) { // FastScan
            if (check(EscPress) || returnToMenu) return;
            if (check(NextPress)) {
                select_menu_option();
                if (returnToMenu) return;
                return setup();
            }

            if (fast_scan()) return setup(); // frequency found, reset
        }

        if (rcswitch.available() && !ReadRAW) {
            read_rcswitch();
            if (autoSave && (lastSavedKey != received.key || received.key == 0)) save_signal();
        }
        if (rcswitch.RAWavailable() && ReadRAW) {
            read_raw();
            if (autoSave && (lastSavedKey != received.key || received.key == 0)) save_signal();
        }
    }
}

void RFScan::RCSwitch_Enable_Receive(RCSwitch rcswitch) {
    if (bruceConfigPins.rfModule == CC1101_SPI_MODULE) {
        rcswitch.enableReceive(bruceConfigPins.CC1101_bus.io0);
    } else {
        rcswitch.enableReceive(bruceConfigPins.rfRx);
    }
}

void RFScan::init_freqs() {
    for (int i = 0; i < _MAX_TRIES; i++) {
        _freqs[i].freq = 433.92;
        _freqs[i].rssi = -75;
    }
    _try = 0;
}

bool RFScan::fast_scan() {

    if (idx < range_limits[bruceConfigPins.rfScanRange][0] ||
        idx > range_limits[bruceConfigPins.rfScanRange][1]) {
        idx = range_limits[bruceConfigPins.rfScanRange][0];
    }
    float checkFrequency = subghz_frequency_list[idx];
    setMHZ(checkFrequency);
    tft.drawPixel(0, 0, 0); // To make sure CC1101 shared with TFT works properly
    vTaskDelay(5 / portTICK_PERIOD_MS);
    rssi = ELECHOUSE_cc1101.getRssi();
    if (rssi > rssiThreshold) {
        _freqs[_try].freq = checkFrequency;
        _freqs[_try].rssi = rssi;
        _try++;
        if (_try >= _MAX_TRIES) {
            int max_index = 0;
            for (int i = 1; i < _MAX_TRIES; ++i) {
                if (_freqs[i].rssi > _freqs[max_index].rssi) { max_index = i; }
            }

            bruceConfigPins.setRfFreq(_freqs[max_index].freq, 2); // change to fixed frequency
            frequency = _freqs[max_index].freq;
            setMHZ(frequency);
            Serial.println("Frequency Found: " + String(frequency));
            rcswitch.resetAvailable();
            // When changing to fixed frequency, need to restart the module to reset the registers
            // so we get good signal reception at this frequency
            deinitRfModule();

            return true;
        }
    }
    ++idx;
    return false;
}

void RFScan::read_rcswitch() {
    // Add decoded data only (if any) to the RCCode
    uint64_t decoded = rcswitch.getReceivedValue();

    if (decoded) { // if there is a value decoded by RCSwitch, show it
        Serial.println("RcSwitch signal captured");
        blinkLed();
        ++signals;
        found_freq = frequency;
        received.frequency = long(frequency * 1000000);
        received.key = decoded;
        received.preset = String(rcswitch.getReceivedProtocol());
        received.protocol = "RcSwitch";
        received.te = rcswitch.getReceivedDelay();
        received.Bit = rcswitch.getReceivedBitlength();
        received.filepath = "signal_" + String(signals);
        received.data = "";

        frequency = 0;
        display_info(received, signals, ReadRAW, codesOnly, autoSave, title);
    }

    rcswitch.resetAvailable();
}

void RFScan::read_raw() {
    // Add RAW data (& decoded data if any) to the RCCode
    vTaskDelay(400 / portTICK_PERIOD_MS); // wait for all the signal to be read
    found_freq = frequency;
    // If using CC1101, ignore very weak signals
    if (bruceConfigPins.rfModule == CC1101_SPI_MODULE) {
        int current_rssi = ELECHOUSE_cc1101.getRssi();
        if (current_rssi < -85) {
            rcswitch.resetAvailable();
            Serial.println("Ignored weak signal with RSSI: " + String(current_rssi));
            return; // do nothing for weak signals
        }
    }
    unsigned int *raw = rcswitch.getRAWReceivedRawdata();
    uint64_t decoded = rcswitch.getReceivedValue();
    int transitions = 0;
    String _data = "";
    std::vector<int> durations;
    std::vector<int> indexed_durations;
    uint64_t result = 0;
    uint8_t repetition = 0;

    received.te = 0;
    for (transitions = 0; transitions < RCSWITCH_RAW_MAX_CHANGES; transitions++) {
        if (raw[transitions] == 0) break;
        if (transitions > 0) _data += " ";
        signed int sign = (transitions % 2 == 0) ? 1 : -1;

        int duration = sign * (int)raw[transitions];
        if (duration < -5000 && repetition < 2) { repetition += 1; }
        _data += String(duration);
        if (received.te == 0 && duration > 0) received.te = duration;

        if (!decoded && repetition == 1 && duration >= -5000) {
            int index = find_pulse_index(indexed_durations, duration);
            if (index == -1) {
                indexed_durations.push_back(abs(duration));
                index = indexed_durations.size() - 1;
            }
            durations.push_back(index); // Store indexes for CRC calculation
        }
    }
    decode_fsk_pwm_like((const int *)raw, transitions);

    received.data = _data;
    Serial.println("Raw data :" + received.data);
    received.filepath = "signal_" + String(signals);
    received.frequency = long(frequency * 1000000);

    // if there is a value decoded by RCSwitch, show it
    if (decoded) {
        Serial.println("RcSwitch signal captured");
        blinkLed();
        ++signals;
        received.key = decoded;
        received.preset = String(rcswitch.getReceivedProtocol());
        received.protocol = "RcSwitch";
        received.indexed_durations = {};
        received.te = rcswitch.getReceivedDelay();
        received.Bit = rcswitch.getReceivedBitlength();
        frequency = 0;
        display_info(received, signals, ReadRAW, codesOnly, autoSave, title);
    }
    // if there is no value decoded by RCSwitch, but we calculated a CRC, show it
    else if (repetition >= 2 && !durations.empty()) {
        Serial.println("Raw signal captured");
        blinkLed();
        ++signals;
        received.preset = "0";
        received.protocol = "RAW";
        received.key = crc64_ecma(durations); // Calculate CRC-64
        received.indexed_durations = indexed_durations;
        received.Bit = durations.size();
        frequency = 0;
        display_info(received, signals, ReadRAW, codesOnly, autoSave, title);
    }
    // If there is no decoded value and no CRC calculated, only show the data when specified
    else if (!codesOnly) {
        Serial.println("Raw data captured");
        blinkLed();
        ++signals;
        received.preset = "0";
        received.protocol = "RAW";
        received.key = 0;
        received.indexed_durations = {};
        received.Bit = 0;
        frequency = 0;
        display_info(received, signals, ReadRAW, codesOnly, autoSave, title);
    }

    rcswitch.resetAvailable();
}

void RFScan::select_menu_option() {
#if !defined(T_EMBED_1101) && !defined(CONFIG_IDF_TARGET_ESP32C5)
    rcswitch.disableReceive(); // it is causing T-Embed to restart
#endif

    options = {};

    if (received.protocol != "") options.emplace_back("Replay", [this]() { set_option(REPLAY); });
    if (received.data != "" && received.protocol != "RAW")
        options.emplace_back("Replay as RAW", [this]() { set_option(REPLAY_RAW); });

    if (received.protocol != "") options.emplace_back("Save Signal", [this]() { set_option(SAVE); });
    if (received.data != "" && received.protocol != "RAW")
        options.emplace_back("Save as RAW", [this]() { set_option(SAVE_RAW); });

    if (received.protocol != "") options.emplace_back("Reset Signal", [this]() { set_option(RESET); });

    if (bruceConfigPins.rfModule == CC1101_SPI_MODULE)
        options.emplace_back("Range", [this]() { set_option(RANGE); });
    if (bruceConfigPins.rfModule == CC1101_SPI_MODULE && !bruceConfigPins.rfFxdFreq)
        options.emplace_back("Threshold", [this]() { set_option(THRESHOLD); });

    if (ReadRAW)
        options.emplace_back("Mode = RAW", [&]() {
            ReadRAW = false;
            return select_menu_option();
        });
    else
        options.emplace_back("Mode = Decode", [&]() {
            ReadRAW = true;
            return select_menu_option();
        });

    if (ReadRAW && codesOnly)
        options.emplace_back("Filter = Code", [&]() {
            codesOnly = false;
            return select_menu_option();
        });
    else if (ReadRAW)
        options.emplace_back("Filter = All", [&]() {
            codesOnly = true;
            return select_menu_option();
        });

    if (autoSave)
        options.emplace_back("Save = Auto", [&]() {
            autoSave = false;
            return select_menu_option();
        });
    else
        options.emplace_back("Save = Manual", [&]() {
            autoSave = true;
            return select_menu_option();
        });
    options.emplace_back("Modulation", [this]() { setModulationMenu(); });
    options.emplace_back("Close Menu", [this]() { set_option(CLOSE_MENU); });
    options.emplace_back("Main Menu", [this]() { set_option(MAIN_MENU); });

    loopOptions(options);
}

void RFScan::set_option(RFMenuOption option) {
    switch (option) {
        case REPLAY:
        case REPLAY_RAW: replay_signal(option == REPLAY_RAW); break;

        case SAVE:
        case SAVE_RAW: save_signal(option == SAVE_RAW); break;

        case RANGE: rf_range_selection(); break; // using a common function to other features
        case RESET: reset_signals(); break;
        case THRESHOLD: set_threshold(); break;

        case CLOSE_MENU: break;

        case MAIN_MENU: returnToMenu = true; return;
    }

    restartScan = true;
    deinitRfModule();
    vTaskDelay(1000 / portTICK_PERIOD_MS);
}

void RFScan::replay_signal(bool asRaw) {
    String actualProtocol = received.protocol;
    if (asRaw) { received.protocol = "RAW"; }
    sendRfCommand(received);
    addToRecentCodes(received);
    received.protocol = actualProtocol;
}

void RFScan::save_signal(bool asRaw) {
    asRaw = asRaw || received.protocol == "RAW";
    Serial.println(asRaw ? "RCSwitch_SaveSignal RAW true" : "RCSwitch_SaveSignal RAW false");
    decimalToHexString(received.key, hexString);
    RCSwitch_SaveSignal(found_freq, received, asRaw, hexString, autoSave);
    lastSavedKey = received.key;
}

void RFScan::reset_signals() {
    received.Bit = 0;
    received.data = "";
    received.key = 0;
    received.preset = "";
    received.protocol = "";
    signals = 0;
}

void RFScan::set_threshold() {
    options = {
        {"(-55) More Accurate", [&]() { rssiThreshold = -55; }},
        {"(-60)",               [&]() { rssiThreshold = -60; }},
        {"(-65) Default ",      [&]() { rssiThreshold = -65; }},
        {"(-70)",               [&]() { rssiThreshold = -70; }},
        {"(-75)",               [&]() { rssiThreshold = -75; }},
        {"(-80) Less Accurate", [&]() { rssiThreshold = -80; }},
    };
    loopOptions(options);
}
/*
// Using similar function from rf_utils.h
void RFScan::set_range() {
    bool chooseFixedOpt = false;

    options = {
        {String("Fxd [" + String(bruceConfigPins.rfFreq) + "]").c_str(),
         [=]() { bruceConfigPins.setRfScanRange(bruceConfigPins.rfScanRange, 1); } },
        {"Choose Fxd",                                                   [&]() { chooseFixedOpt = true; } },
        {subghz_frequency_ranges[0],                                     [=]() {
bruceConfigPins.setRfScanRange(0); }}, {subghz_frequency_ranges[1],                                     [=]()
{ bruceConfigPins.setRfScanRange(1); }}, {subghz_frequency_ranges[2], [=]() {
bruceConfigPins.setRfScanRange(2); }}, {subghz_frequency_ranges[3],                                     [=]()
{ bruceConfigPins.setRfScanRange(3); }},
    };

    loopOptions(options);

    if (chooseFixedOpt) { // Range
        options.clear();
        int ind = 0;
        int arraySize = sizeof(subghz_frequency_list) / sizeof(subghz_frequency_list[0]);
        for (int i = 0; i < arraySize; i++) {
            String tmp = String(subghz_frequency_list[i], 2) + "Mhz";
            options.emplace_back(tmp.c_str(), [=]() { bruceConfigPins.rfFreq = subghz_frequency_list[i]; });
            if (int(frequency * 100) == int(subghz_frequency_list[i] * 100)) ind = i;
        }
        loopOptions(options, ind);
        options.clear();
        bruceConfigPins.setRfScanRange(bruceConfigPins.rfScanRange, 1);
    }

    if (bruceConfigPins.rfFxdFreq) displayTextLine("Scan freq set to " + String(bruceConfigPins.rfFreq));
    else displayTextLine("Range set to " + String(subghz_frequency_ranges[bruceConfigPins.rfScanRange]));
}
*/
void display_info(RfCodes received, int signals, bool ReadRAW, bool codesOnly, bool autoSave, String title) {
    if (title != "") drawMainBorderWithTitle(title);
    else drawMainBorder();

    if (received.protocol != "") display_signal_data(received);

    tft.setTextColor(getColorVariation(bruceConfig.priColor), bruceConfig.bgColor);

    if (!ReadRAW) padprintln("Recording: Only RCSwitch codes.");
    else if (codesOnly) padprintln("Recording: RAW with CRC or RCSwitch.");
    else padprintln("Recording: Any RAW signal.");

    if (autoSave) padprintln("Auto save: Enabled");

    if (bruceConfigPins.rfFxdFreq)
        padprintln(
            "Scanning: " + String(bruceConfigPins.rfFreq) +
            " MHz Modulation: " + String(bruceConfigPins.rfModulation)
        );
    else padprintln("Scanning: " + String(subghz_frequency_ranges[bruceConfigPins.rfScanRange]));

    padprintln("Total signals found: " + String(signals));

    tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);

    padprintln("");
    padprintln("Press [NEXT] for options.");
}

void display_signal_data(RfCodes received) {
    std::string txt = received.data.c_str();
    std::stringstream ss(txt);
    std::string palavra;
    int transitions = 0;
    char hexString[64];

    while (ss >> palavra) transitions++;

    if (received.preset != "")
        padprintln("Protocol: " + String(received.protocol) + "(" + received.preset + ")");
    else padprintln("Protocol: " + String(received.protocol));

    if (received.key > 0) {
        decimalToHexString(received.key, hexString);
        if (received.protocol == "RAW") {
            padprintln("Lenght: " + String(received.Bit) + " transitions");
            // tft.setCursor(tft.getCursorX(), tft.getCursorY() + 2);
            padprintln("Record length: " + String(transitions) + " transitions");
        } else {
            padprintln("Lenght: " + String(received.Bit) + " bits");
            const char *b = dec2binWzerofill(received.key, min(received.Bit, 40));
            // tft.setCursor(tft.getCursorX(), tft.getCursorY() + 2);
            padprintln("Binary: " + String(b));
        }
    } else {
        strcpy(hexString, "No code identified");
        padprintln("Lenght: No code identified");
        padprintln("Record length: " + String(transitions) + " transitions");
    }

    if (received.protocol == "RAW") {
        // Convert durations string into bits and hex
        std::istringstream ss(received.data.c_str());
        int v;
        std::vector<int> absd;
        while (ss >> v) absd.push_back(abs(v));

        std::string bits;
        for (size_t i = 0; i + 1 < absd.size(); i += 2) {
            int a = absd[i];
            int b = absd[i + 1];
            if (a == 0 || b == 0) break;
            // classifying: if first duration < second -> 0, else 1
            bits.push_back((a < b) ? '0' : '1');
        }

        // convert bits to hex bytes
        std::string hexOut;
        for (size_t i = 0; i < bits.size(); i += 8) {
            uint8_t byte = 0;
            size_t chunk = std::min((size_t)8, bits.size() - i);
            for (size_t j = 0; j < chunk; ++j) { byte = (byte << 1) | (bits[i + j] - '0'); }
            if (chunk < 8) byte <<= (8 - chunk);
            char buf[3];
            sprintf(buf, "%02X", byte);
            hexOut += buf;
        }

        if (!hexOut.empty()) padprintln("Hex: " + String(hexOut.c_str()));
        else padprintln("CRC: " + String(hexString));
    } else padprintln("Key: " + String(hexString));

    // if (bruceConfigPins.rfModule == CC1101_SPI_MODULE) {
    //     int rssi = ELECHOUSE_cc1101.getRssi();
    //     tft.drawPixel(0, 0, 0);
    //     padprintln("Rssi: " + String(rssi));
    // }

    // if (!received.indexed_durations.empty()) {
    //     padprint("PulseLenghts: ");
    //     for (int i = 0; i < received.indexed_durations.size(); i++) {
    //         if (i < received.indexed_durations.size() - 1)
    //             tft.print(String(received.indexed_durations[i]) + "us, ");
    //         else tft.println(String(received.indexed_durations[i]) + "us");
    //     }
    // } else if (received.te) padprintln("PulseLenght: " + String(received.te) + "us");
    // else padprintln("PulseLenght: unknown");

    // padprintln("Frequency: " + String(received.frequency) + " Hz");
    padprintln("");
}

static String bits_to_hex_msb(const std::vector<uint8_t> &bits) {
    String out;
    uint8_t byte = 0;
    int n = 0;
    for (uint8_t b : bits) {
        byte = (uint8_t)((byte << 1) | (b & 1));
        n++;
        if (n == 8) {
            char buf[3];
            snprintf(buf, sizeof(buf), "%02x", byte);
            out += buf;
            byte = 0;
            n = 0;
        }
    }
    return out;
}

static String flush_frame_impl(std::vector<uint8_t> &bits) {
    if (bits.size() < 16) { // слишком коротко — считаем мусором
        bits.clear();
        return;
    }
    String hx = bits_to_hex_msb(bits);
    Serial.printf("FRAME bits=%u hex=%s\n", (unsigned)bits.size(), hx.c_str());
    return hx.c_str();
}

// raw[]: массив длительностей между фронтами (может быть signed — берём abs())
static String decode_fsk_pwm_like(const int *raw, int raw_len) {
    const int gap_us = 1800; // конец кадра (у вас reset ~1760)
    const int thr_us = 525;  // порог между 350 и 700

    std::vector<uint8_t> bits;
    bits.reserve(2048);
    bits.clear();

    Serial.printf("Decoding FSK/PWM-like signal, raw_len=%d\n", raw_len);

    int i = 0;
    while (i + 1 < raw_len) {
        int d0 = abs(raw[i]);
        if (d0 == 0) break;

        if (d0 >= gap_us) { // gap -> закрыть кадр
            return flush_frame_impl(bits);
            i++;
            continue;
        }

        int d1 = abs(raw[i + 1]);
        if (d1 == 0) break;

        if (d1 >= gap_us) { // gap во второй половине
            return flush_frame_impl(bits);
            i += 2;
            continue;
        }

        // отсекаем явный мусор
        if (d0 < 150 || d0 > 1200 || d1 < 150 || d1 > 1200) {
            i += 2;
            continue;
        }

        // бит по ширине HIGH (первое значение в паре)
        uint8_t bit = (d0 < thr_us) ? 1 : 0;
        bits.push_back(bit);

        i += 2;
    }

    // на случай если кадр закончился по raw_len/0
    return flush_frame_impl(bits);
}

bool RCSwitch_SaveSignal(float frequency, RfCodes codes, bool raw, char *key, bool autoSave) {
    FS *fs;
    String filename = "";

    if (!getFsStorage(fs)) {
        displayError("No space left on device", true);
        return false;
    }

    if (!codes.key && codes.data == "") {
        Serial.println("Empty signal, it was not saved.");
        return false;
    }

    String subfile_out = "Filetype: Bruce SubGhz File\nVersion 1\n";
    subfile_out += "Frequency: " + String(int(frequency * 1000000)) + "\n";
    if (!raw) {
        subfile_out += "Preset: " + String(codes.preset) + "\n";
        subfile_out += "Protocol: RcSwitch\n";
        subfile_out += "Bit: " + String(codes.Bit) + "\n";
        subfile_out += "Key: " + String(key) + "\n";
        subfile_out += "TE: " + String(codes.te) + "\n";
        filename = "rcs.sub";
        // subfile_out += "RAW_Data: " + codes.data;
    } else {
        // save as raw
        if (codes.preset == "1") {
            codes.preset = "FuriHalSubGhzPresetOok270Async";
        } else if (codes.preset == "2") {
            codes.preset = "FuriHalSubGhzPresetOok650Async";
        }

        subfile_out += "Preset: " + String(codes.preset) + "\n";
        subfile_out += "Protocol: RAW\n";
        subfile_out += "RAW_Data: " + codes.data;
        filename = "raw.sub";
    }

    String filepath = "/BruceRF";
    if (autoSave) filepath += "/autoSaved";
    File file = createNewFile(fs, filepath, filename);

    if (file) {
        file.println(subfile_out);
        if (!autoSave) displaySuccess(file.path());
    } else {
        displayError("Error saving file", true);
    }

    file.close();
    return true;
}

String rf_scan(float start_freq, float stop_freq, int max_loops) {
    // derived from https://github.com/mcore1976/cc1101-tool/blob/main/cc1101-tool-esp32.ino#L480

    if (bruceConfigPins.rfModule != CC1101_SPI_MODULE) {
        displayError("rf scanning is available with CC1101 only", true);
        return ""; // only CC1101 is supported for this
    }
    if (!initRfModule("rx", start_freq)) return "";

    ELECHOUSE_cc1101.setRxBW(256);

    float settingf1 = start_freq;
    float settingf2 = stop_freq;
    float freq = 0;
    long compare_freq = 0;
    float mark_freq;
    int rssi;
    int mark_rssi = -100;
    String out = "";

    while (max_loops || !check(EscPress)) {
        vTaskDelay(1 / portTICK_PERIOD_MS);
        max_loops -= 1;

        setMHZ(freq);

        rssi = ELECHOUSE_cc1101.getRssi();
        if (rssi > -75) {
            if (rssi > mark_rssi) {
                mark_rssi = rssi;
                mark_freq = freq;
            };
        };

        freq += 0.01;

        if (freq > settingf2) {
            freq = settingf1;

            if (mark_rssi > -75) {
                long fr = mark_freq * 100;
                if (fr == compare_freq) {
                    Serial.print(F("\r\nSignal found at  "));
                    Serial.print(F("Freq: "));
                    Serial.print(mark_freq);
                    Serial.print(F(" Rssi: "));
                    Serial.println(mark_rssi);
                    mark_rssi = -100;
                    compare_freq = 0;
                    mark_freq = 0;
                    out += String(mark_freq) + ",";
                } else {
                    compare_freq = mark_freq * 100;
                    freq = mark_freq - 0.10;
                    mark_freq = 0;
                    mark_rssi = -100;
                };
            };
        }; // end of IF freq>stop frequency
    }; // End of While

    deinitRfModule();
    return out;
}

String RCSwitch_Read(float frequency, int max_loops, bool raw) {
    RCSwitch rcswitch = RCSwitch();
    RfCodes received;

    if (!frequency) frequency = bruceConfigPins.rfFreq; // default from config

    char hexString[64];

RestartRec:
    drawMainBorder();
    tft.setCursor(10, 28);
    tft.setTextSize(FP);
    tft.println("Waiting for a " + String(frequency) + " MHz " + "signal.");

    // init receive
    if (!initRfModule("rx", frequency)) return "";
    if (bruceConfigPins.rfModule == CC1101_SPI_MODULE) { // CC1101 in use
        rcswitch.enableReceive(bruceConfigPins.CC1101_bus.io0);
        Serial.println("CC1101 enableReceive()");

    } else {
        rcswitch.enableReceive(bruceConfigPins.rfRx);
    }
    while (!check(EscPress)) {
        if (rcswitch.available()) {
            // Serial.println("Available");
            long value = rcswitch.getReceivedValue();
            // Serial.println("getReceivedValue()");
            if (value) {
                // Serial.println("has value");
                unsigned int *_raw = rcswitch.getReceivedRawdata();
                received.frequency = long(frequency * 1000000);
                received.key = rcswitch.getReceivedValue();
                received.protocol = "RcSwitch";
                received.preset = rcswitch.getReceivedProtocol();
                received.te = rcswitch.getReceivedDelay();
                received.Bit = rcswitch.getReceivedBitlength();
                received.filepath = "unsaved";
                // Serial.println(received.te*2);
                //  derived from https://github.com/sui77/rc-switch/tree/master/examples/ReceiveDemo_Advanced
                received.data = "";
                int sign = +1;
                // if(received.preset.invertedSignal) sign = -1;
                for (int i = 0; i < received.Bit * 2; i++) {
                    if (i > 0) received.data += " ";
                    if (i % 2 == 0) sign = +1;
                    else sign = -1;
                    received.data += String(sign * (int)_raw[i]);
                }
                // Serial.println(received.protocol);
                // Serial.println(received.data);
                decimalToHexString(received.key, hexString);

                display_info(received, 1, raw);
            }
            rcswitch.resetAvailable();
        }
        if (raw && rcswitch.RAWavailable()) {
            // if no value were decoded, show raw data to be saved
            vTaskDelay(100 / portTICK_PERIOD_MS); // give it time to process and store all signal

            unsigned int *_raw = rcswitch.getRAWReceivedRawdata();
            int transitions = 0;
            signed int sign = 1;
            for (transitions = 0; transitions < RCSWITCH_RAW_MAX_CHANGES; transitions++) {
                if (_raw[transitions] == 0) break;
                if (transitions > 0) received.data += " ";
                if (transitions % 2 == 0) sign = +1;
                else sign = -1;
                received.data += String(sign * (int)_raw[transitions]);
            }
            if (transitions > 20) {
                received.frequency = long(frequency * 1000000);
                received.protocol = "RAW";
                received.preset = "0"; // ????
                received.filepath = "unsaved";
                received.data = "";

                display_info(received, 1, raw);
            }
            // ResetSignal:
            rcswitch.resetAvailable();
        }

        if (received.key > 0 ||
            received.data.length() > 20) { // RAW data does not have "key", 20 is more than 5 transitions
            // switch to raw mode if decoding failed
            if (received.preset == 0) {
                Serial.println("signal decoding failed, switching to RAW mode");
                // displayWarning("signal decoding failed, switching to RAW mode", true);
                raw = true;
                // TODO: show a dialog/warning?
                // raw = yesNoDialog("decoding failed, save as RAW?");
            }
            String subfile_out = "Filetype: Bruce SubGhz File\nVersion 1\n";
            subfile_out += "Frequency: " + String(int(frequency * 1000000)) + "\n";
            if (!raw) {
                subfile_out += "Preset: " + String(received.preset) + "\n";
                subfile_out += "Protocol: RcSwitch\n";
                subfile_out += "Bit: " + String(received.Bit) + "\n";
                subfile_out += "Key: " + String(hexString) + "\n";
                subfile_out += "TE: " + String(received.te) + "\n";
            } else {
                // save as raw
                if (received.preset == "1") received.preset = "FuriHalSubGhzPresetOok270Async";
                else if (received.preset == "2") received.preset = "FuriHalSubGhzPresetOok650Async";
                subfile_out += "Preset: " + String(received.preset) + "\n";
                subfile_out += "Protocol: RAW\n";
                subfile_out += "RAW_Data: " + received.data;
            }
            // headless mode
            return subfile_out;

            if (check(SelPress)) {
                int chosen = 0;
                options = {
                    {"Replay signal", [&]() { chosen = 1; }},
                    {"Save signal",   [&]() { chosen = 2; }},
                };
                loopOptions(options);
                if (chosen == 1) {
                    rcswitch.disableReceive();
                    sendRfCommand(received);
                    addToRecentCodes(received);
                    goto RestartRec;
                } else if (chosen == 2) {
                    decimalToHexString(received.key, hexString);
                    RCSwitch_SaveSignal(frequency, received, raw, hexString);
                    vTaskDelay(1000 / portTICK_PERIOD_MS);
                    drawMainBorder();
                    tft.setCursor(10, 28);
                    tft.setTextSize(FP);
                    tft.println("Waiting for a " + String(frequency) + " MHz " + "signal.");
                }
            }
        }
        if (max_loops > 0) {
            // headless mode, quit if nothing received after max_loops
            max_loops -= 1;
            vTaskDelay(1000 / portTICK_PERIOD_MS);
            if (max_loops == 0) {
                Serial.println("timeout");
                return "";
            }
        }
    }
Exit:
    vTaskDelay(1 / portTICK_PERIOD_MS);

    deinitRfModule();

    return "";
}
