#include "app_stream.h"

#include "bsp_log.h"

#define LOG_TAG "app.stream"

static AppStreamMode s_mode = APP_STREAM_MODE_DEFAULT;
static bool          s_host_audio;

void App_Stream_SetMode(AppStreamMode mode) {
    if (mode == s_mode) {
        return;
    }
    s_mode = mode;
    LOG_INFO("stream mode %s",
             mode == APP_STREAM_MODE_CUSTOM ? "custom" : "default");
}

AppStreamMode App_Stream_GetMode(void) {
    return s_mode;
}

void App_Stream_SetHostAudio(bool on) {
    if (on == s_host_audio) {
        return;
    }
    s_host_audio = on;
    LOG_INFO("stream host audio %s", on ? "on" : "off");
}

bool App_Stream_GetHostAudio(void) {
    return s_host_audio;
}
