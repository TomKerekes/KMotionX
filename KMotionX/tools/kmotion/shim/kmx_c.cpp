/*
 * kmx_c - a C interface to KMotionX's CKMotionDLL for the KMotion tool (Python, ctypes).
 *
 * One handle = one client connection to KMotionServer, which the server serves beside
 * other clients (LinuxCNC's kmotion-motion, kmxWeb); the board token serializes the
 * commands. Console output from the board and the library's error messages are queued
 * here and read out by the Python side.
 */
#include <atomic>
#include <cstdio>
#include <cstring>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <chrono>
#include <vector>
#include "KMotionDLL.h"

static std::mutex g_mx;
static std::deque<std::string> g_console, g_errors;

// the Linux port's MessageBox prints to the terminal and waits for Enter on stdin, which
// would freeze a GUI: route it into the error queue instead. Questions get "no"/"cancel",
// a GUI cannot answer them for the user.
extern MB_USER_CALLBACK *mb_callback;
static int messagebox_handler(const wchar_t *title, const wchar_t *msg, uint32_t uType)
{
    std::string text;
    if (title) { char b[256]; snprintf(b, sizeof b, "%ls: ", title); text += b; }
    if (msg) { char b[2048]; snprintf(b, sizeof b, "%ls", msg); text += b; }
    {
        std::lock_guard<std::mutex> lock(g_mx);
        if (g_errors.size() < 200) g_errors.push_back(text);
    }
    uint32_t options = uType & 0xf;
    if (options == MB_YESNO) return IDNO;
    if (options == MB_OKCANCEL) return IDCANCEL;
    return IDOK;
}

static int console_handler(const char *msg)
{
    std::lock_guard<std::mutex> lock(g_mx);
    if (g_console.size() < 2000) g_console.push_back(msg ? msg : "");
    return 0;
}
static void err_handler(const char *msg)
{
    std::lock_guard<std::mutex> lock(g_mx);
    if (g_errors.size() < 200) g_errors.push_back(msg ? msg : "");
}
static int pop(std::deque<std::string> &q, char *buf, int len)
{
    std::lock_guard<std::mutex> lock(g_mx);
    if (q.empty() || len <= 0) return 0;
    snprintf(buf, len, "%s", q.front().c_str());
    q.pop_front();
    return (int) strlen(buf);
}

extern "C" {

// board_id 0 = the first board the server finds (USB id, Kogna serial or static IP otherwise)
void *kmx_open(int board_id)
{
    mb_callback = messagebox_handler;
    CKMotionDLL *km = new CKMotionDLL(board_id);
    km->SetErrMsgCallback(err_handler);
    return km;
}
void kmx_close(void *h) { delete (CKMotionDLL *) h; }

// console lines (printf from C programs) are pushed by the server to the client that
// registered; kmx_console_read drains them
int kmx_set_console(void *h) { return ((CKMotionDLL *) h)->SetConsoleCallback(console_handler); }
int kmx_service_console(void *h) { return ((CKMotionDLL *) h)->ServiceConsole(); }
int kmx_console_read(char *buf, int len) { return pop(g_console, buf, len); }
int kmx_error_read(char *buf, int len) { return pop(g_errors, buf, len); }

// one console command; the reply buffer should hold MAX_LINE (2560) bytes
int kmx_write_line(void *h, const char *s) { return ((CKMotionDLL *) h)->WriteLine(s); }
int kmx_write_read(void *h, const char *s, char *reply, int len)
{
    char r[MAX_LINE + 1];
    r[0] = 0;
    int rc = ((CKMotionDLL *) h)->WriteLineReadLine(s, r);
    snprintf(reply, len, "%s", r);
    return rc;
}

// firmware check and board type (BOARD_TYPE_KFLOP / BOARD_TYPE_KOGNA as in PC-DSP.h)
int kmx_check_version(void *h, int *board_type) { return ((CKMotionDLL *) h)->CheckKMotionVersion(board_type); }
int kmx_board_type(void *h)
{
    int type = 0;
    if (((CKMotionDLL *) h)->CheckKMotionVersion(&type, true)) return -1;
    return type;
}

// the whole MAIN_STATUS block as the library fills it; Python mirrors the struct and
// checks kmx_status_size() against its own layout
int kmx_status_size(void) { return (int) sizeof(MAIN_STATUS); }
int kmx_status(void *h, void *buf, int len)
{
    MAIN_STATUS st;
    memset(&st, 0, sizeof st);
    int rc = ((CKMotionDLL *) h)->GetStatus(st, true);
    if (rc) return rc;
    if (len < (int) sizeof st) return -2;
    memcpy(buf, &st, sizeof st);
    return 0;
}

// C programs: compile with tcc67 for the connected board type, download to the thread
int kmx_compile_load(void *h, const char *path, int thread, char *err, int errlen)
{
    if (err && errlen > 0) err[0] = 0;
    return ((CKMotionDLL *) h)->CompileAndLoadCoff(path, thread, err, errlen > 0 ? errlen - 1 : 0);
}
int kmx_load(void *h, const char *path, int thread) { return ((CKMotionDLL *) h)->LoadCoff(thread, path, 0); }

// compile only (tcc67 for the given board type), to the .out file for that thread; and the
// .out name the library derives from a source name and a thread
int kmx_compile(void *h, const char *path, const char *out, int board_type, int thread, char *err, int errlen)
{
    if (err && errlen > 0) err[0] = 0;
    return ((CKMotionDLL *) h)->Compile(path, out, board_type, thread, err, errlen > 0 ? errlen - 1 : 0);
}
int kmx_out_name(void *h, int thread, const char *path, char *out, int outlen)
{
    ((CKMotionDLL *) h)->ConvertToOut(thread, path, out, outlen);
    return 0;
}

// the console's way: an echoed command, then the board's reply lines read back until its
// "Ready"; the token is held across the sequence so other clients do not interleave
int kmx_wait_token(void *h, int timeout_ms) { return ((CKMotionDLL *) h)->WaitToken(false, timeout_ms, "kmotion-tool"); }
void kmx_release_token(void *h) { ((CKMotionDLL *) h)->ReleaseToken(); }
int kmx_write_line_echo(void *h, const char *s) { return ((CKMotionDLL *) h)->WriteLineWithEcho(s); }
int kmx_read_line_timeout(void *h, char *buf, int len, int timeout_ms)
{
    char r[MAX_LINE + 1];
    r[0] = 0;
    int rc = ((CKMotionDLL *) h)->ReadLineTimeOut(r, timeout_ms);
    snprintf(buf, len, "%s", r);
    return rc;
}
int kmx_check_ready(void *h) { return ((CKMotionDLL *) h)->CheckForReady(); }
int kmx_disconnect(void *h) { return ((CKMotionDLL *) h)->Disconnect(); }
int kmx_const(int which)
{
    switch (which) {
    case 0: return KMOTION_LOCKED;
    case 1: return KMOTION_IN_USE;
    case 2: return KMOTION_READY;
    case 3: return KMOTION_NOT_CONNECTED;
    case 4: return KMOTION_TIMEOUT;
    }
    return -1;
}

// firmware: load an image "packed to flash" (PackToFlash 1) or into RAM for the KFLOP's
// boot loader recovery (2); the recovery handshake lock; and the whole New Version
// sequence as KMotion.exe does it: LoadCoff(-1, image, 1), then ProgFlashImage under the
// token and CheckForReady until READY. Returns 0 done, 1 timeout, 2 the board reported
// an error (flash in an undefined state), 3 the image download failed.
int kmx_load_pack(void *h, const char *path, int pack) { return ((CKMotionDLL *) h)->LoadCoff(-1, path, pack); }
int kmx_lock_recovery(void *h) { return ((CKMotionDLL *) h)->KMotionLockRecovery(); }
int kmx_flash_new_version(void *h, const char *path, int timeout_s)
{
    CKMotionDLL *km = (CKMotionDLL *) h;
    if (km->LoadCoff(-1, path, 1)) return 3;
    if (km->WaitToken(false, 5000, "ProgFlashImage") != KMOTION_LOCKED) return 3;
    int rc = 1;
    if (km->WriteLineWithEcho("ProgFlashImage") == 0) {
        for (int i = 0; i < timeout_s * 2; i++) {
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            int r = km->CheckForReady();
            if (r == KMOTION_READY) { rc = 0; break; }
            if (r == KMOTION_ERROR) { rc = 2; break; }
        }
    } else {
        rc = 3;
    }
    km->ReleaseToken();
    return rc;
}

// The link's throughput, as the "Test USB/Ethernet" button of the Windows C# example
// SimpleFormsCS measures it: nwords 32-bit words (a counting pattern) go into the board's
// gather buffer as hex text (SetGatherHex 0 nwords, then per_line words a line: the firmware
// reads 8 a line on a KFLOP and 256 on a Kogna), then come back (GetGatherHex) and are
// compared. Each half holds the board token, so no other client reaches the board during it,
// and the first nwords words of the gather buffer are overwritten.
//   - The lines are made before the clock starts: the times are the link's, not sprintf's.
//   - The upload's clock stops when the board has answered a Version sent behind the data, that
//     is when it has taken every line (SimpleFormsCS stops at its last write, with the tail
//     still in the PC's buffers). The chars counted are SimpleFormsCS's: the data lines' text
//     out, the reply lines as read back in.
//   - Neither half can be abandoned midway (the board counts the words in, and sends every word
//     asked for), so there is no cancel; a download that goes wrong is read to its end.
// Returns 0 done, 1 no token (board busy or not connected), 2 a write failed, 3 a read timed
// out, each of them plus 10 when it happened in the download (the upload's numbers stand), 4 bad
// data (*bad_word: the first word that differs, or where a line was no hex), 5 bad arguments.
// kmx_link_progress, from any thread: 0 idle, 1 upload, 2 download; *words done.
static std::atomic<int> g_link_phase{0}, g_link_words{0};
int kmx_link_progress(int *words)
{
    if (words) *words = g_link_words.load();
    return g_link_phase.load();
}
int kmx_link_test(void *h, int nwords, int per_line, double *up_s, long long *up_chars,
                  double *down_s, long long *down_chars, int *bad_word)
{
    CKMotionDLL *km = (CKMotionDLL *) h;
    typedef std::chrono::steady_clock clk;
    auto since = [](clk::time_point t) { return std::chrono::duration<double>(clk::now() - t).count(); };
    *up_s = *down_s = 0;
    *up_chars = *down_chars = 0;
    *bad_word = -1;
    if (nwords <= 0 || per_line <= 0 || per_line * 9 > MAX_LINE - 16) return 5;
    std::vector<std::string> lines;
    lines.reserve(nwords / per_line + 1);
    std::string line;
    for (int i = 0; i < nwords; i++) {
        char hex[16];
        snprintf(hex, sizeof hex, "%08X", (unsigned) i);
        line += hex;
        if (i % per_line == per_line - 1 || i == nwords - 1) {
            lines.push_back(line);
            line.clear();
        } else {
            line += ' ';
        }
    }
    char cmd[64], reply[MAX_LINE + 1];
    int rc = 0;

    // PC -> board
    g_link_words = 0;
    g_link_phase = 1;
    if (km->WaitToken(false, 5000, "link test") != KMOTION_LOCKED) { g_link_phase = 0; return 1; }
    clk::time_point t0 = clk::now();
    snprintf(cmd, sizeof cmd, "SetGatherHex 0 %d", nwords);
    if (km->WriteLine(cmd)) rc = 2;
    for (size_t k = 0; !rc && k < lines.size(); k++) {
        if (km->WriteLine(lines[k].c_str())) { rc = 2; break; }
        *up_chars += (long long) lines[k].size();
        long long done = (long long) (k + 1) * per_line;
        g_link_words = done < nwords ? (int) done : nwords;
    }
    if (!rc) {
        if (km->WriteLine("Version")) rc = 2;
        else if (km->ReadLineTimeOut(reply, 30000)) rc = 3;
    }
    *up_s = since(t0);
    km->ReleaseToken();

    // board -> PC
    if (!rc) {
        g_link_words = 0;
        g_link_phase = 2;
        if (km->WaitToken(false, 5000, "link test") != KMOTION_LOCKED) { g_link_phase = 0; return 11; }
        clk::time_point t1 = clk::now();
        snprintf(cmd, sizeof cmd, "GetGatherHex 0 %d", nwords);
        if (km->WriteLine(cmd)) rc = 12;
        int i = 0;
        bool garbage = false;
        while (!rc && !garbage && i < nwords) {
            if (km->ReadLineTimeOut(reply, 10000)) { rc = 13; break; }
            *down_chars += (long long) strlen(reply);
            const char *p = reply;
            int got = 0;
            for (;;) {
                while (*p == ' ') p++;
                if (*p == 0 || *p == '\r' || *p == '\n') break;
                unsigned w = 0;
                int digits = 0;
                for (; digits < 8; digits++, p++) {
                    int c = (unsigned char) *p, d;
                    if (c >= '0' && c <= '9') d = c - '0';
                    else if (c >= 'A' && c <= 'F') d = c - 'A' + 10;
                    else if (c >= 'a' && c <= 'f') d = c - 'a' + 10;
                    else break;
                    w = w << 4 | (unsigned) d;
                }
                if (!digits || !(*p == ' ' || *p == 0 || *p == '\r' || *p == '\n') || i >= nwords) { garbage = true; break; }
                if (w != (unsigned) i && *bad_word < 0) *bad_word = i;
                i++;
                got++;
            }
            if (!got) garbage = true;
            g_link_words = i;
        }
        *down_s = since(t1);
        if (garbage) {
            if (*bad_word < 0) *bad_word = i;
            // whatever else the board has to say, so that it does not answer the next command
            clk::time_point t2 = clk::now();
            while (since(t2) < 30 && km->ReadLineTimeOut(reply, 500) == 0) { }
        }
        km->ReleaseToken();
        if (!rc && *bad_word >= 0) rc = 4;
    }
    g_link_phase = 0;
    return rc;
}

// the board this connection is on, as the server knows it (KMotion.exe's title): a KFLOP's
// USB location ID or a Kogna's IP address (a.b.c.d from the high byte down); -1 while the
// server has no connection to it. A local query: nothing goes to the board
int kmx_usb_location(void *h) { return ((CKMotionDLL *) h)->USBLocation(); }

// which boards the server sees
int kmx_list_locations(void *h, int *list, int max)
{
    int n = 0, tmp[256];
    if (((CKMotionDLL *) h)->ListLocations(&n, tmp)) return -1;
    if (n > max) n = max;
    memcpy(list, tmp, n * sizeof(int));
    return n;
}

} // extern "C"
