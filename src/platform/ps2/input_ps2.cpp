
#include "platform/input.h"
#include "platform/sys.h"
#include <kernel.h>
#include <libpad.h>
#include <loadfile.h>

namespace {
alignas(64) char s_padBuf[256];
bool s_open = false, s_analogSet = false;

void neutral(InputPad* pad) {
    pad->buttons = 0;
    pad->lx = pad->ly = pad->rx = pad->ry = 128;
}

InputPad s_now;
// One snapshot for buttons, movement and camera per game frame.
InputPad s_lastAnalog = {0,128,128,128,128};
int s_missed = 0, s_dropCount = 0;
int s_center[4] = {128,128,128,128}, s_sum[4] = {}, s_count = 0;

void captureLook(const InputPad& p) {
    s_lastAnalog = p;
    s_missed = 0;
    if (s_count >= 16) return;
    const int a[] = {p.lx,p.ly,p.rx,p.ry};
    for (int k = 0; k < 4; ++k)
        if (a[k] < 112 || a[k] > 144) return;
    for (int k = 0; k < 4; ++k) s_sum[k] += a[k];
    if (++s_count == 16)
        for (int k = 0; k < 4; ++k) s_center[k] = (s_sum[k] + 8) / 16;
}
void missLook(bool disconnect) {
    if (s_missed < 3) ++s_missed;
    if (s_missed == 1) ++s_dropCount;
    if (disconnect) {
        s_missed = 3;
        s_count = 0;
        for (int k = 0; k < 4; ++k) { s_sum[k] = 0; s_center[k] = 128; }
    }
    if (s_missed >= 3) neutral(&s_lastAnalog);
}
unsigned char centered(int value, int center) {
    const int v = value - center + 128;
    return v < 1 ? 1 : v > 255 ? 255 : v;
}
}

void inputInit() {

    extern bool g_ps2OwnIop;
    if (!g_ps2OwnIop) {
        SifLoadModule("rom0:SIO2MAN", 0, 0);
        SifLoadModule("rom0:PADMAN", 0, 0);
    }
    if (padInit(0) != 1) return;
    s_open = padPortOpen(0, 0, s_padBuf) != 0;
    neutral(&s_now);

}

namespace {
void readPad(InputPad* pad) {
    neutral(pad);
    if (!s_open) return;
    const int state = padGetState(0, 0);
    // A busy controller can still supply a complete report. Only reject
    // disconnected/error states before trying padRead.
    if (state == PAD_STATE_DISCONN || state == PAD_STATE_ERROR) {
        missLook(state == PAD_STATE_DISCONN);
        if (state == PAD_STATE_DISCONN) s_analogSet = false;
        return;
    }

    if (!s_analogSet && state == PAD_STATE_STABLE) {
        s_analogSet = padSetMainMode(0, 0, PAD_MMODE_DUALSHOCK, PAD_MMODE_LOCK) == 1;
        if (s_analogSet) return;
    }
    struct padButtonStatus st = {};
    if (!padRead(0, 0, &st) || !st.mode || !st.btns) { missLook(false); return; }
    pad->buttons = 0xFFFFu ^ st.btns;
    if ((st.mode >> 4) == 0x7) {
        pad->lx = st.ljoy_h; pad->ly = st.ljoy_v;
        pad->rx = st.rjoy_h; pad->ry = st.rjoy_v;

        captureLook(*pad);
        if (!pad->rx && !pad->ry) pad->rx = 1;
    } else {
        // A digital report during a mode change isn't a disconnect.
        missLook(false);
    }
}
}

unsigned int g_ps2SampleUs = 0;
void inputPeek(InputPad* pad) {
    g_ps2SampleUs = sysTimeUs();
    readPad(&s_now);
    *pad = s_now;
}
void inputSticks(InputPad* pad) { *pad = s_now; }

// Keep short read gaps out of camera motion only. Never replay buttons.
int ps2CameraPad(InputPad* pad) {
    const InputPad p = s_lastAnalog;
    const int cx = s_center[0], cy = s_center[1], rx = s_center[2], ry = s_center[3];
    const int drops = s_dropCount, missed = s_missed;
    neutral(pad);
    if (missed < 3) {
        pad->lx = centered(p.lx, cx); pad->ly = centered(p.ly, cy);
        pad->rx = centered(p.rx, rx); pad->ry = centered(p.ry, ry);
    }
    return drops;
}

void inputRead(InputPad* pad) { inputPeek(pad); }

void ps2InputStop() { s_open = false; }
bool inputStripSystem(InputPad*) { return false; }
