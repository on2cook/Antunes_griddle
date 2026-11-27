#include "..\TKS_GLOBE_VARIES.inc"
#include "HXT_Editor_V001_20180423.mcu"
#include "..\BS86D12C_CTOUCH_V501\BS86D12C_CTOUCH_V501.AEX"

        #define IIC_ADDRESS     0A0H
        #define IIC_SDA_PU  SET PAPU.3
        #define IIC_SCL_PU  SET PAPU.1
        #define IIC_SDA_PIN IIC_SDA_ON_PA3
        #define IIC_SCL_PIN IIC_SCL_ON_PA1