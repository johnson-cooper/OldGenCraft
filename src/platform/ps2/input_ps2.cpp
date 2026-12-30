
#include "platform/input.h"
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
volatile unsigned int s_tapped = 0;
volatile int s_unread = 0;
int s_wake = -1, s_intc = -1;

// Only the polling thread writes these. Snapshot them with s_now.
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
void readPad(InputPad* pad);

int onVblank(int) { iSignalSema(s_wake); ExitHandler(); return 0; }
void padThread(void*) {
    for (;;) {
        WaitSema(s_wake);
        InputPad p;
        readPad(&p);
        DI();
        if (++s_unread > 15) s_tapped = 0;
        s_tapped |= p.buttons & ~s_now.buttons;
        s_now = p;
        EI();
    }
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
    ee_sema_t sema = {};
    sema.max_count = 1;
    s_wake = CreateSema(&sema);
    static unsigned char stack[0x2000] __attribute__((aligned(16)));
    ee_thread_t td = {};
    td.func = (void*)padThread;
    td.stack = stack;
    td.stack_size = sizeof stack;
    td.gp_reg = &_gp;
    td.initial_priority = 0x17;
    const int th = s_wake >= 0 ? CreateThread(&td) : -1;
    if (th < 0 || StartThread(th, 0) < 0) { s_wake = -1; return; }
    // PADMAN starts the SIO2 transfer at VBlank start. Give it time to publish.
    s_intc = AddIntcHandler(INTC_VBLANK_E, onVblank, -1);
    if (s_intc < 0) { s_wake = -1; return; }
    EnableIntc(INTC_VBLANK_E);
}

namespace {
void readPad(InputPad* pad) {
    neutral(pad);
    if (!s_open) return;
    const int state = padGetState(0, 0);
    if (state != PAD_STATE_STABLE && state != PAD_STATE_FINDCTP1) {
        missLook(state == PAD_STATE_DISCONN);
        if (state == PAD_STATE_DISCONN) s_analogSet = false;
        return;
    }

    if (!s_analogSet && state == PAD_STATE_STABLE) {
        padSetMainMode(0, 0, PAD_MMODE_DUALSHOCK, PAD_MMODE_LOCK);
        s_analogSet = true;
        return;
    }
    struct padButtonStatus st;
    if (!padRead(0, 0, &st) || !st.mode || !st.btns) { missLook(false); return; }
    pad->buttons = 0xFFFFu ^ st.btns;
    if ((st.mode >> 4) == 0x7) {
        pad->lx = st.ljoy_h; pad->ly = st.ljoy_v;
        pad->rx = st.rjoy_h; pad->ry = st.rjoy_v;

        captureLook(*pad);
        if (!pad->rx && !pad->ry) pad->rx = 1;
    } else missLook(true);
}
}

void inputPeek(InputPad* pad) {
    if (s_wake < 0) { readPad(pad); return; }
    DI();
    *pad = s_now;
    pad->buttons |= s_tapped;
    s_tapped = 0;
    s_unread = 0;
    EI();
}
void inputSticks(InputPad* pad) {
    if (s_wake < 0) { readPad(pad); return; }
    DI();
    *pad = s_now;
    EI();
}

// Keep short read gaps out of camera motion only. Never replay buttons.
int ps2CameraPad(InputPad* pad) {
    if (s_wake < 0) readPad(pad);
    DI();
    const InputPad p = s_lastAnalog;
    const int cx = s_center[0], cy = s_center[1], rx = s_center[2], ry = s_center[3];
    const int drops = s_dropCount, missed = s_missed;
    EI();
    neutral(pad);
    if (missed < 3) {
        pad->lx = centered(p.lx, cx); pad->ly = centered(p.ly, cy);
        pad->rx = centered(p.rx, rx); pad->ry = centered(p.ry, ry);
    }
    return drops;
}

void inputRead(InputPad* pad) { inputPeek(pad); }

void ps2InputStop() { if (s_intc >= 0) RemoveIntcHandler(INTC_VBLANK_E, s_intc); s_intc = -1; }
bool inputStripSystem(InputPad*) { return false; }
