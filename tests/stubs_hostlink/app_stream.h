/* Host test stub of App/app_stream.h: the names app_hostlink_ext.c uses */
#pragma once
#include <stdint.h>
#define APP_STREAM_SAMPLE_RATE_HZ 24000u
#define APP_STREAM_FRAME_SAMPLES  64u
#define APP_STREAM_ROUTE_ALL      0x0Fu
typedef enum { APP_STREAM_MODE_DEFAULT = 0, APP_STREAM_MODE_CUSTOM = 1 } AppStreamMode;
typedef enum { APP_STREAM_TAP_DEMOD = 0, APP_STREAM_TAP_AUDIO = 1 } AppStreamTapPoint;
AppStreamMode App_Stream_GetMode(void);
void App_Stream_SetMode(AppStreamMode mode);
void App_Stream_SetDemodTap(AppStreamTapPoint tap);
void App_Stream_SetHostAudioRoutes(uint8_t routes);
