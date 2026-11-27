#include <Arduino.h>
#include "pins.h"
#include "Audio_Controller.h"

#include "AudioFileSourceFS.h"
#include "AudioFileSourceID3.h"
#include "AudioGeneratorMP3.h"
#include "AudioOutputI2S.h"

#include "FS.h"
#include "SPIFFS.h"
#include "SD_MMC.h"

extern int16_t Volume;
extern bool useSDCard;
extern fs::SDMMCFS SD_MMC;

static float gain = 0.50;

static AudioGeneratorMP3  *mp3  = nullptr;
static AudioFileSourceFS  *file = nullptr;
static AudioFileSourceID3 *id3  = nullptr;
static AudioOutputI2S     *out  = nullptr;

static bool audioReady = false;

static void MDCallback(void *cbData, const char *type, bool isUnicode, const char *string)
{
    if (!cbData || !type || !string) return;
    if (isUnicode) string += 2;
}

void SetAudioGain(float newGain)
{
    gain = newGain;

    if (out != nullptr)
    {
        out->SetGain(gain);
    }

    Serial.printf("Audio gain set to: %.2f\n", gain);
}

void UpdateGainFromVolume()
{
    float newGain = (float)Volume / 10.0f;
    SetAudioGain(newGain);
}

static bool AudioFileExists(const char *fname)
{
    if (fname == nullptr) return false;

    if (useSDCard)
    {
        return SD_MMC.exists(fname);
    }
    else
    {
        return SPIFFS.exists(fname);
    }
}

static AudioFileSourceFS *OpenAudioFile(const char *fname)
{
    if (fname == nullptr) return nullptr;

    if (useSDCard)
    {
        return new AudioFileSourceFS(SD_MMC, fname);
    }
    else
    {
        return new AudioFileSourceFS(SPIFFS, fname);
    }
}

void CleanupAudio()
{
    if (mp3 != nullptr)
    {
        if (mp3->isRunning())
        {
            mp3->stop();
        }

        delete mp3;
        mp3 = nullptr;
    }

    if (id3 != nullptr)
    {
        delete id3;
        id3 = nullptr;
    }

    if (file != nullptr)
    {
        delete file;
        file = nullptr;
    }

    if (out != nullptr)
    {
        out->stop();
        delete out;
        out = nullptr;
    }
}

bool InitializeAudioSystem()
{
    audioReady = false;

    if (useSDCard)
    {
        // SD_MMC should already be mounted by checkSDCard() in main code.
        Serial.println("Audio source: SD card");
        audioReady = true;
        return true;
    }

    Serial.println("Audio source: SPIFFS");

    if (!SPIFFS.begin(true))
    {
        Serial.println("SPIFFS mount failed for audio");
        return false;
    }

    audioReady = true;
    return true;
}

static bool StartAudioFile(const char *fname)
{
    if (!audioReady)
    {
        Serial.println("Audio system not ready");
        return false;
    }

    if (fname == nullptr)
    {
        return false;
    }

    CleanupAudio();

    if (!AudioFileExists(fname))
    {
        if (useSDCard)
        {
            Serial.printf("Audio file not found in SD: %s\n", fname);
        }
        else
        {
            Serial.printf("Audio file not found in SPIFFS: %s\n", fname);
        }
        return false;
    }

    file = OpenAudioFile(fname);
    if (file == nullptr)
    {
        Serial.printf("Failed to open audio file: %s\n", fname);
        CleanupAudio();
        return false;
    }

    id3 = new AudioFileSourceID3(file);
    if (id3 == nullptr)
    {
        Serial.println("Failed to create ID3 source");
        CleanupAudio();
        return false;
    }

    id3->RegisterMetadataCB(MDCallback, (void *)"ID3TAG");

    out = new AudioOutputI2S();
    if (out == nullptr)
    {
        Serial.println("Failed to create I2S output");
        CleanupAudio();
        return false;
    }

    out->SetPinout(I2S_BCLK, I2S_LRC, I2S_DOUT);
    UpdateGainFromVolume();

    mp3 = new AudioGeneratorMP3();
    if (mp3 == nullptr)
    {
        Serial.println("Failed to create MP3 generator");
        CleanupAudio();
        return false;
    }

    bool success = mp3->begin(id3, out);

    if (!success)
    {
        Serial.printf("Failed to start audio: %s\n", fname);
        CleanupAudio();
        return false;
    }

    if (useSDCard)
    {
        Serial.printf("Playing audio from SD: %s\n", fname);
    }
    else
    {
        Serial.printf("Playing audio from SPIFFS: %s\n", fname);
    }

    return true;
}

void Init_AudioController()
{
    StartAudioFile("/audio/sys.mp3");
}

void AudioController_PlayFile(uint8_t no)
{
    char fname[40];
    snprintf(fname, sizeof(fname), "/audio/%u.mp3", no);
    StartAudioFile(fname);
}

void AudioController_PlayFile_Name(const char *name)
{
    if (name == nullptr) return;

    char fname[100];
    snprintf(fname, sizeof(fname), "/audio/%s.mp3", name);

    StartAudioFile(fname);
}

void AudioController_Task()
{
    if (mp3 != nullptr && mp3->isRunning())
    {
        if (!mp3->loop())
        {
            CleanupAudio();
        }
    }
}

bool AudioController_IsPlaying()
{
    return (mp3 != nullptr && mp3->isRunning());
}

void AudioController_Stop()
{
    CleanupAudio();
}
