/*
  AudioFileSourceFS
  Input Arduion "file" to be used by AudioGenerator
  
  Copyright (C) 2017  Earle F. Philhower, III

  This program is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/

#ifndef _AUDIOFILESOURCESPIFFS_H
#define _AUDIOFILESOURCESPIFFS_H

#include <Arduino.h>
#include <FS.h>
#include <SPIFFS.h>
#include "SD_MMC.h"
extern bool useSDCard;

#include "AudioFileSource.h"
#include "AudioFileSourceFS.h"

// Yes, I know SPIFFS is deprecated
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"

class AudioFileSourceSPIFFS : public AudioFileSourceFS
{
  public:
    AudioFileSourceSPIFFS() 
      : AudioFileSourceFS(useSDCard ? static_cast<FS&>(SD_MMC) : static_cast<FS&>(SPIFFS)) {}

    AudioFileSourceSPIFFS(const char *filename) 
      : AudioFileSourceFS(useSDCard ? static_cast<FS&>(SD_MMC) : static_cast<FS&>(SPIFFS), filename) {}
};

#endif

