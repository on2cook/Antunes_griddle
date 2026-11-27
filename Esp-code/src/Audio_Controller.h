#ifndef AUDIO_CONTROLLER_H
#define AUDIO_CONTROLLER_H

#include <Arduino.h>
#include <stdint.h>

bool InitializeAudioSystem();
void SetAudioGain(float newGain);
void UpdateGainFromVolume();

/**
 * @brief Initialize I2S and prepare default audio file.
 */
void Init_AudioController();

/**
 * @brief Tick function for audio playing task. Call this regularly in loop().
 */
void AudioController_Task();

/**
 * @brief Play audio file using index number.
 * Example: no = 1 will play /audio/1.mp3
 */
void AudioController_PlayFile(uint8_t no);

/**
 * @brief Play audio file using name without .mp3 extension.
 * Example: name = "I Start" will play /audio/I Start.mp3
 */
void AudioController_PlayFile_Name(const char *name);

/**
 * @brief Check if audio is currently playing.
 */
bool AudioController_IsPlaying();

/**
 * @brief Stop currently playing audio.
 */
void AudioController_Stop();

#endif
