#define AMBE_HW_IMPLEMENTATION
#include "ambe_hw.h"
#include "dsd.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <cmath>
#include <stdint.h>

#if defined(_WIN32) || defined(__CYGWIN__)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <sys/select.h>
#include <sys/time.h>
#include <sys/ioctl.h>
#include <time.h>
#include <errno.h>
#endif

static const unsigned char AMBE_START_BYTE         = 0x61U;
static const unsigned char AMBE_TYPE_CONTROL       = 0x00U;
static const unsigned char AMBE_TYPE_AMBE          = 0x01U;
static const unsigned char AMBE_TYPE_AUDIO         = 0x02U;
static const unsigned char AMBE_CONTROL_RATEP      = 0x0AU;
static const unsigned char AMBE_CONTROL_INIT       = 0x0BU;
static const unsigned char AMBE_CONTROL_PARITYBYTE = 0x2FU;
static const unsigned char AMBE_CONTROL_PRODID     = 0x30U;
static const unsigned char AMBE_CONTROL_RESET      = 0x33U;
static const unsigned char AMBE_CONTROL_READY      = 0x39U;
static const unsigned char AMBE_CONTROL_PARITYMODE = 0x3FU;
static const unsigned char AMBE3003_PKT_CHANNEL0   = 0x40U; // Timeslot 1
static const unsigned char AMBE3003_PKT_CHANNEL1   = 0x41U; // Timeslot 2

// Parity-free control packets (used once parity is disabled or already off)
static const unsigned char PKT_REQ_PRODID[] = {
    AMBE_START_BYTE, 0x00U, 0x01U, AMBE_TYPE_CONTROL, AMBE_CONTROL_PRODID
};

static const unsigned char PKT_SOFT_RESET[] = {
    AMBE_START_BYTE, 0x00U, 0x01U, AMBE_TYPE_CONTROL, AMBE_CONTROL_RESET
};

// With AMBE3003 packet parity enabled at reset (0x2F + XOR of bytes after 0x61)
static const unsigned char PKT_REQ_PRODID_PAR[] = {
    AMBE_START_BYTE, 0x00U, 0x03U, AMBE_TYPE_CONTROL, AMBE_CONTROL_PRODID,
    AMBE_CONTROL_PARITYBYTE, 0x1CU
};

static const unsigned char PKT_SOFT_RESET_PAR[] = {
    AMBE_START_BYTE, 0x00U, 0x03U, AMBE_TYPE_CONTROL, AMBE_CONTROL_RESET,
    AMBE_CONTROL_PARITYBYTE, 0x1FU
};

// Disable packet parity mode (required after reset on DVstick-33 / AMBE3003)
static const unsigned char PKT_DISABLE_PARITY[] = {
    AMBE_START_BYTE, 0x00U, 0x04U, AMBE_TYPE_CONTROL, AMBE_CONTROL_PARITYMODE,
    0x00U, AMBE_CONTROL_PARITYBYTE, 0x14U
};

// AMBE3003 RATEP 12-byte parameter payloads for channel-prefixed RATEP packets
static const unsigned char RATEP_PAYLOAD_3600X2450[12] = {
    0x04U, 0x31U, 0x07U, 0x54U, 0x24U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x6FU, 0x48U
};

static const unsigned char RATEP_PAYLOAD_3600X2400[12] = {
    0x01U, 0x30U, 0x07U, 0x63U, 0x40U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x48U
};

enum AmbeRateMode
{
    AMBE_RATE_NONE      = 0,
    AMBE_RATE_3600X2450 = 2450,
    AMBE_RATE_3600X2400 = 3600
};

// DMR / P25p2 / NXDN / YSF V/D1 72-bit air-frame interleave schedule matching dmr_const.h (rW, rX, rY, rZ)
static const int DMR_RW[36] = {
    0, 1, 0, 1, 0, 1,
    0, 1, 0, 1, 0, 1,
    0, 1, 0, 1, 0, 1,
    0, 1, 0, 1, 0, 2,
    0, 2, 0, 2, 0, 2,
    0, 2, 0, 2, 0, 2
};

static const int DMR_RX[36] = {
    23, 10, 22,  9, 21,  8,
    20,  7, 19,  6, 18,  5,
    17,  4, 16,  3, 15,  2,
    14,  1, 13,  0, 12, 10,
    11,  9, 10,  8,  9,  7,
     8,  6,  7,  5,  6,  4
};

static const int DMR_RY[36] = {
    0, 2, 0, 2, 0, 2,
    0, 2, 0, 3, 0, 3,
    1, 3, 1, 3, 1, 3,
    1, 3, 1, 3, 1, 3,
    1, 3, 1, 3, 1, 3,
    1, 3, 1, 3, 1, 3
};

static const int DMR_RZ[36] = {
     5,  3,  4,  2,  3,  1,
     2,  0,  1, 13,  0, 12,
    22, 11, 21, 10, 20,  9,
    19,  8, 18,  7, 17,  6,
    16,  5, 15,  4, 14,  3,
    13,  2, 12,  1, 11,  0
};

// Golay(23,12) generator polynomials matching mbelib ecc.c golayGenerator[12] and fec.c Golay_23_12_m_G
static const uint16_t GOLAY_GEN[12] = {
    0x63aU, 0x31dU, 0x7b4U, 0x3daU, 0x1edU, 0x6ccU,
    0x366U, 0x1b3U, 0x6e3U, 0x54bU, 0x49fU, 0x475U
};

// D-STAR 72-bit air-frame interleave coordinates matching dstar_const.h (dW, dX)
static const int DSTAR_DW[72] = {
    0, 0, 3, 2, 1, 1, 0, 0, 1, 1, 0, 0,
    3, 2, 1, 1, 3, 2, 1, 1, 0, 0, 3, 2,
    0, 0, 3, 2, 1, 1, 0, 0, 1, 1, 0, 0,
    3, 2, 1, 1, 3, 2, 1, 1, 0, 0, 3, 2,
    0, 0, 3, 2, 1, 1, 0, 0, 1, 1, 0, 0,
    3, 2, 1, 1, 3, 3, 2, 1, 0, 0, 3, 3
};

static const int DSTAR_DX[72] = {
    10, 22, 11,  9, 10, 22, 11, 23,  8, 20,  9, 21,
    10,  8,  9, 21,  8,  6,  7, 19,  8, 20,  9,  7,
     6, 18,  7,  5,  6, 18,  7, 19,  4, 16,  5, 17,
     6,  4,  5, 17,  4,  2,  3, 15,  4, 16,  5,  3,
     2, 14,  3,  1,  2, 14,  3, 15,  0, 12,  1, 13,
     2,  0,  1, 13,  0, 12, 10, 11,  0, 12,  1, 13
};

static int g_ambe_active = 0;
static int g_channel_rate[2] = {AMBE_RATE_NONE, AMBE_RATE_NONE};
static const dsd_opts *g_opts = NULL;
static dsd_state *g_state = NULL;
static const mbe_parms *g_slot2_mp = NULL;
static char g_port_label[64] = {0};
static int g_latency_timer_ms = -1;
static char g_last_dev_path[64] = {0};
static char g_last_port_label[64] = {0};

static bool g_channel_needs_init[2] = {false, false};
static int g_frame_muted[2] = {0, 0};
static int g_frame_hw_decoded[2] = {0, 0};
static int g_consecutive_errors = 0;
static bool g_io_error = false;
static bool g_auto_reconnect = false;
static bool g_user_disabled = false;
static uint64_t g_next_reconnect_ms = 0;
static const uint64_t AMBE_RECONNECT_INTERVAL_MS = 5000ULL;

// Captured 72-bit over-the-air AMBE+2 frame (before mbelib in-place ECC/demodulation) and post-ECC 49-bit voice
static char g_captured_ambe_fr[4][24] = {{0}};
static char g_captured_ambe_d[49] = {0};
static int g_captured_e0 = 0;
static int g_captured_e1 = 0;
static bool g_captured_fr_valid = false;

// Cumulative per-call bit-error rate (BER) counters per slot
static uint64_t g_ber_err_total[2] = {0, 0};
static uint64_t g_ber_bit_total[2] = {0, 0};
static uint64_t g_call_last_frame_ms[2] = {0, 0};

// Per-slot 6x peak-ceiling limiter (starts at 6x, ducks on hot peaks with 300ms hold + +3 dB/s release, resets per call)
static const float AMBE_RX_AGC_INIT_GAIN    = 6.0f;      // +15.6 dB starting gain (100% gauge)
static const float AMBE_RX_AGC_MIN_GAIN     = 1.0f;      //   0.0 dB floor (never below raw unity)
static const float AMBE_RX_AGC_MAX_GAIN     = 6.0f;      // +15.6 dB ceiling (100% gauge)
static const float AMBE_RX_AGC_PEAK_CEIL    = 0.88f;     //  -1.1 dBFS 20ms-lookahead peak ceiling
static const float AMBE_RX_AGC_KNEE         = 0.88f;     // soft-knee threshold
static const float AMBE_RX_AGC_HOLD_THRESH  = 0.70f;     // -3.1 dBFS peak keeps hold active (prevents pumping on hot speech)
static const float AMBE_RX_AGC_RELEASE_RATE = 1.006932f; // +3.0 dB/s gentle release per 20ms frame back toward 6x
static const int   AMBE_RX_AGC_HOLD_FRAMES  = 15;        // 300ms hold after ducking or near-ceiling peaks
static const uint64_t AMBE_RX_AGC_GAP_MS    = 2000ULL;   // fallback reset on >2s idle gap

struct AmbeRxAgcState
{
    float gain;
    uint64_t last_frame_ms;
    int hold_frames;
};

static AmbeRxAgcState g_rx_agc[2] = {
    { AMBE_RX_AGC_INIT_GAIN, 0ULL, 0 },
    { AMBE_RX_AGC_INIT_GAIN, 0ULL, 0 }
};

static void reset_rx_agc(int slot)
{
    if (slot < 0 || slot > 1)
        return;
    g_rx_agc[slot].gain = AMBE_RX_AGC_INIT_GAIN;
    g_rx_agc[slot].last_frame_ms = 0ULL;
    g_rx_agc[slot].hold_frames = 0;
}

static void get_time_str(char *buf, size_t len)
{
    time_t t = ::time(NULL);
    struct tm *ptm = ::localtime(&t);
    if (ptm)
        snprintf(buf, len, "%02d:%02d:%02d", ptm->tm_hour, ptm->tm_min, ptm->tm_sec);
    else
        snprintf(buf, len, "00:00:00");
}

static uint64_t get_monotonic_ms(void)
{
#if defined(_WIN32) || defined(__CYGWIN__)
    return (uint64_t)::GetTickCount64();
#else
    struct timespec ts;
    if (::clock_gettime(CLOCK_MONOTONIC, &ts) == 0)
    {
        return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000ULL);
    }
    return 0;
#endif
}

static bool is_payload_logging(void)
{
    return (g_opts != NULL && g_opts->payload == 1);
}

static bool is_inline_payload_mode(void)
{
    return (g_opts != NULL && g_opts->dmr_stereo == 0 && g_opts->dmr_mono == 0);
}

static const char *ambe_dev_name(void)
{
    return g_ambe_active ? "AMBE3003" : "AMBE";
}

static void format_hex_bytes(char *dst, size_t dstSize, const unsigned char *data, unsigned int len)
{
    if (dstSize == 0)
        return;
    size_t pos = 0;
    if (data != NULL)
    {
        for (unsigned int i = 0; i < len && pos + 2 < dstSize; i++)
        {
            snprintf(dst + pos, dstSize - pos, "%02X", data[i]);
            pos += 2;
        }
    }
    dst[pos] = '\0';
}

static void print_ambe_payload_line(bool inlineCtx, const char *line)
{
    if (inlineCtx)
    {
        if (is_inline_payload_mode())
            fprintf(stderr, "\n %s", line);
        else
            fprintf(stderr, " %s\n", line);
    }
    else
    {
        fprintf(stderr, " %s\n", line);
        fflush(stderr);
    }
}

static void log_ambe_control_pkt(const char *tag, const unsigned char *tx, unsigned int txLen,
                                 const unsigned char *rx, int rxLen, bool inlineCtx)
{
    if (!is_payload_logging())
        return;

    char txHex[128];
    if (tx == NULL || txLen == 0U)
        snprintf(txHex, sizeof(txHex), "NONE");
    else
        format_hex_bytes(txHex, sizeof(txHex), tx, txLen);

    char rxDesc[192];
    if (rx == NULL)
    {
        snprintf(rxDesc, sizeof(rxDesc), "(no-rx)");
    }
    else if (rxLen <= 0)
    {
        snprintf(rxDesc, sizeof(rxDesc), "RX=ERR/TIMEOUT(%d)", rxLen);
    }
    else
    {
        char rxHex[80];
        unsigned int showLen = (rxLen > 32) ? 32U : (unsigned int)rxLen;
        format_hex_bytes(rxHex, sizeof(rxHex), rx, showLen);

        if (txLen >= 5U && tx[3] == AMBE_TYPE_CONTROL && tx[4] == AMBE_CONTROL_PRODID && rxLen > 5)
        {
            char prodAscii[64];
            size_t p = 0;
            for (int i = 5; i < rxLen && p + 1 < sizeof(prodAscii); i++)
            {
                unsigned char c = rx[i];
                if (c == 0x00U)
                    break;
                if (c >= 0x20U && c <= 0x7EU)
                    prodAscii[p++] = (char)c;
            }
            prodAscii[p] = '\0';
            snprintf(rxDesc, sizeof(rxDesc), "RX=%s \"%s\"", rxHex, prodAscii);
        }
        else
        {
            snprintf(rxDesc, sizeof(rxDesc), "RX=%s", rxHex);
        }
    }

    char line[384];
    snprintf(line, sizeof(line), "%s CMD=%s -> %s", tag, txHex, rxDesc);
    print_ambe_payload_line(inlineCtx, line);
}

static bool is_silent_ambe_d(const char ambe_d[49])
{
    bool allZero = true;
    for (int i = 0; i < 49; i++)
    {
        if (ambe_d[i] & 1)
        {
            allZero = false;
            break;
        }
    }
    if (allZero)
        return true;

    int b0 = ((ambe_d[0] & 1) << 6) |
             ((ambe_d[1] & 1) << 5) |
             ((ambe_d[2] & 1) << 4) |
             ((ambe_d[3] & 1) << 3) |
             ((ambe_d[37] & 1) << 2) |
             ((ambe_d[38] & 1) << 1) |
             (ambe_d[39] & 1);
    return (b0 >= 120 && b0 <= 123);
}

static bool is_valid_ambe_header(const unsigned char hdr[6], unsigned char expectedType)
{
    if (hdr[0] != AMBE_START_BYTE)
        return false;
    unsigned int payloadLen = ((unsigned int)hdr[1] << 8) | (unsigned int)hdr[2];
    unsigned char pktType = hdr[3];
    if (pktType != expectedType)
        return false;

    if (pktType == AMBE_TYPE_AUDIO)
    {
        // AMBE3003 audio packet: 61 01 43 02 [40|41] 00 A0 <320 PCM bytes> (payloadLen = 323)
        if (payloadLen == 323U &&
            (hdr[4] == AMBE3003_PKT_CHANNEL0 || hdr[4] == AMBE3003_PKT_CHANNEL1) &&
            hdr[5] == 0x00U)
            return true;
        return false;
    }
    if (pktType == AMBE_TYPE_CONTROL)
    {
        return (payloadLen >= 1U && payloadLen <= 64U);
    }
    return false;
}

#if defined(_WIN32) || defined(__CYGWIN__)

static bool is_fatal_win32_error(DWORD err)
{
    return (err == ERROR_GEN_FAILURE ||
            err == ERROR_DEVICE_NOT_CONNECTED ||
            err == ERROR_BAD_COMMAND ||
            err == ERROR_ACCESS_DENIED ||
            err == ERROR_INVALID_HANDLE);
}

struct Win32SerialPort
{
    HANDLE handle;
    OVERLAPPED readOverlapped;
    OVERLAPPED writeOverlapped;
};

static void close_win32_port(Win32SerialPort *port)
{
    if (port->handle != INVALID_HANDLE_VALUE)
    {
        ::CancelIo(port->handle);
        ::CloseHandle(port->handle);
        port->handle = INVALID_HANDLE_VALUE;
    }
    if (port->readOverlapped.hEvent != NULL)
    {
        ::CloseHandle(port->readOverlapped.hEvent);
        port->readOverlapped.hEvent = NULL;
    }
    if (port->writeOverlapped.hEvent != NULL)
    {
        ::CloseHandle(port->writeOverlapped.hEvent);
        port->writeOverlapped.hEvent = NULL;
    }
}

static bool open_win32_port(Win32SerialPort *port, const char *devPath, DWORD baudRate)
{
    close_win32_port(port);

    DWORD errCode = 0;
    HANDLE h = ::CreateFileA(
        devPath,
        GENERIC_READ | GENERIC_WRITE,
        0,
        NULL,
        OPEN_EXISTING,
        FILE_FLAG_OVERLAPPED,
        NULL
    );

    if (h == INVALID_HANDLE_VALUE)
    {
        DWORD err = ::GetLastError();
        if (err == ERROR_ACCESS_DENIED || err == ERROR_SHARING_VIOLATION)
        {
            ::Sleep(75);
            h = ::CreateFileA(
                devPath,
                GENERIC_READ | GENERIC_WRITE,
                0,
                NULL,
                OPEN_EXISTING,
                FILE_FLAG_OVERLAPPED,
                NULL
            );
        }
    }

    if (h == INVALID_HANDLE_VALUE)
        return false;

    ::SetupComm(h, 4096, 4096);

    DCB dcb;
    memset(&dcb, 0, sizeof(DCB));
    dcb.DCBlength = sizeof(DCB);

    if (::GetCommState(h, &dcb) == 0)
    {
        ::ClearCommError(h, &errCode, NULL);
        ::CloseHandle(h);
        return false;
    }

    dcb.BaudRate = baudRate;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.fParity = FALSE;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fInX = FALSE;
    dcb.fOutX = FALSE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;

    if (::SetCommState(h, &dcb) == 0)
    {
        ::ClearCommError(h, &errCode, NULL);
        ::CloseHandle(h);
        return false;
    }

    COMMTIMEOUTS timeouts;
    memset(&timeouts, 0, sizeof(timeouts));
    timeouts.ReadIntervalTimeout = 1UL;
    timeouts.ReadTotalTimeoutMultiplier = 0UL;
    timeouts.ReadTotalTimeoutConstant = 25UL;
    timeouts.WriteTotalTimeoutMultiplier = 0UL;
    timeouts.WriteTotalTimeoutConstant = 50UL;

    if (!::SetCommTimeouts(h, &timeouts))
    {
        ::ClearCommError(h, &errCode, NULL);
        ::CloseHandle(h);
        return false;
    }

    ::EscapeCommFunction(h, SETDTR);
    ::EscapeCommFunction(h, SETRTS);
    ::ClearCommError(h, &errCode, NULL);
    ::PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR | PURGE_RXABORT | PURGE_TXABORT);

    memset(&port->readOverlapped, 0, sizeof(OVERLAPPED));
    memset(&port->writeOverlapped, 0, sizeof(OVERLAPPED));
    port->readOverlapped.hEvent = ::CreateEventA(NULL, TRUE, FALSE, NULL);
    port->writeOverlapped.hEvent = ::CreateEventA(NULL, TRUE, FALSE, NULL);
    port->handle = h;
    return true;
}

static bool win32_write_all(Win32SerialPort *port, const unsigned char *buffer, DWORD length)
{
    if (port->handle == INVALID_HANDLE_VALUE)
    {
        g_io_error = true;
        return false;
    }

    DWORD ptr = 0;
    while (ptr < length)
    {
        DWORD bytes = 0;
        ::ResetEvent(port->writeOverlapped.hEvent);
        BOOL res = ::WriteFile(port->handle, buffer + ptr, length - ptr, &bytes, &port->writeOverlapped);
        if (!res)
        {
            DWORD error = ::GetLastError();
            if (error != ERROR_IO_PENDING)
            {
                if (is_fatal_win32_error(error))
                    g_io_error = true;
                return false;
            }
            DWORD waitRes = ::WaitForSingleObject(port->writeOverlapped.hEvent, 150);
            if (waitRes != WAIT_OBJECT_0)
            {
                ::CancelIo(port->handle);
                return false;
            }
            if (!::GetOverlappedResult(port->handle, &port->writeOverlapped, &bytes, FALSE))
            {
                if (is_fatal_win32_error(::GetLastError()))
                    g_io_error = true;
                return false;
            }
        }
        if (bytes == 0)
            return false;
        ptr += bytes;
    }
    return true;
}

static int win32_read_bytes(Win32SerialPort *port, unsigned char *buffer, DWORD length, int timeoutMs)
{
    if (port->handle == INVALID_HANDLE_VALUE)
    {
        g_io_error = true;
        return -1;
    }

    uint64_t startMs = get_monotonic_ms();
    DWORD totalRead = 0;

    while (totalRead < length)
    {
        int elapsed = (int)(get_monotonic_ms() - startMs);
        int remMs = timeoutMs - elapsed;
        if (remMs <= 0)
            return -1;

        DWORD errCode = 0;
        COMSTAT stat;
        if (!::ClearCommError(port->handle, &errCode, &stat))
        {
            g_io_error = true;
            return -1;
        }

        DWORD toRead = length - totalRead;
        DWORD bytes = 0;
        ::ResetEvent(port->readOverlapped.hEvent);
        BOOL res = ::ReadFile(port->handle, buffer + totalRead, toRead, &bytes, &port->readOverlapped);
        if (!res)
        {
            DWORD error = ::GetLastError();
            if (error != ERROR_IO_PENDING)
            {
                if (is_fatal_win32_error(error))
                    g_io_error = true;
                return -1;
            }
            DWORD waitSlice = (DWORD)((remMs < 35) ? remMs : 35);
            DWORD waitRes = ::WaitForSingleObject(port->readOverlapped.hEvent, waitSlice);
            if (waitRes == WAIT_TIMEOUT)
            {
                ::CancelIo(port->handle);
                ::GetOverlappedResult(port->handle, &port->readOverlapped, &bytes, TRUE);
                totalRead += bytes;
                continue;
            }
            if (waitRes != WAIT_OBJECT_0)
            {
                ::CancelIo(port->handle);
                return -1;
            }
            if (!::GetOverlappedResult(port->handle, &port->readOverlapped, &bytes, FALSE))
            {
                if (is_fatal_win32_error(::GetLastError()))
                    g_io_error = true;
                return -1;
            }
        }
        totalRead += bytes;
    }

    return (int)totalRead;
}

static bool iequals_ascii(const char *a, const char *b)
{
    if (a == NULL || b == NULL)
        return false;
    while (*a != '\0' && *b != '\0')
    {
        unsigned char ca = (unsigned char)*a++;
        unsigned char cb = (unsigned char)*b++;
        if (ca >= 'A' && ca <= 'Z')
            ca = (unsigned char)(ca + ('a' - 'A'));
        if (cb >= 'A' && cb <= 'Z')
            cb = (unsigned char)(cb + ('a' - 'A'));
        if (ca != cb)
            return false;
    }
    return (*a == '\0' && *b == '\0');
}

static int get_win32_ftdi_latency_timer(const char *displayPort)
{
    if (displayPort == NULL || displayPort[0] == '\0')
        return -1;

    const char *portName = displayPort;
    if (strncmp(portName, "\\\\.\\", 4) == 0)
        portName += 4;
    if (portName[0] == '\0')
        return -1;

    HKEY hRoot = NULL;
    if (::RegOpenKeyExA(HKEY_LOCAL_MACHINE, "SYSTEM\\CurrentControlSet\\Enum\\FTDIBUS", 0, KEY_READ, &hRoot) != ERROR_SUCCESS)
        return -1;

    int result = -1;
    char devName[256];
    for (DWORD devIdx = 0;; devIdx++)
    {
        DWORD devNameLen = (DWORD)sizeof(devName);
        LONG rc = ::RegEnumKeyExA(hRoot, devIdx, devName, &devNameLen, NULL, NULL, NULL, NULL);
        if (rc == ERROR_NO_MORE_ITEMS)
            break;
        if (rc != ERROR_SUCCESS)
            continue;

        HKEY hDev = NULL;
        if (::RegOpenKeyExA(hRoot, devName, 0, KEY_READ, &hDev) != ERROR_SUCCESS)
            continue;

        char instName[256];
        for (DWORD instIdx = 0;; instIdx++)
        {
            DWORD instNameLen = (DWORD)sizeof(instName);
            LONG irc = ::RegEnumKeyExA(hDev, instIdx, instName, &instNameLen, NULL, NULL, NULL, NULL);
            if (irc == ERROR_NO_MORE_ITEMS)
                break;
            if (irc != ERROR_SUCCESS)
                continue;

            char paramsSubkey[300];
            snprintf(paramsSubkey, sizeof(paramsSubkey), "%s\\Device Parameters", instName);

            HKEY hParams = NULL;
            if (::RegOpenKeyExA(hDev, paramsSubkey, 0, KEY_READ, &hParams) != ERROR_SUCCESS)
                continue;

            char regPort[64] = {0};
            DWORD regPortLen = (DWORD)sizeof(regPort);
            DWORD regPortType = 0;
            if (::RegQueryValueExA(hParams, "PortName", NULL, &regPortType, (LPBYTE)regPort, &regPortLen) == ERROR_SUCCESS &&
                regPortType == REG_SZ)
            {
                regPort[sizeof(regPort) - 1] = '\0';
                if (iequals_ascii(regPort, portName))
                {
                    DWORD latencyVal = 0;
                    DWORD latencyLen = (DWORD)sizeof(latencyVal);
                    DWORD latencyType = 0;
                    if (::RegQueryValueExA(hParams, "LatencyTimer", NULL, &latencyType, (LPBYTE)&latencyVal, &latencyLen) == ERROR_SUCCESS &&
                        latencyType == REG_DWORD)
                    {
                        result = (int)latencyVal;
                    }
                    ::RegCloseKey(hParams);
                    break;
                }
            }
            ::RegCloseKey(hParams);
        }

        ::RegCloseKey(hDev);
        if (result >= 0)
            break;
    }

    ::RegCloseKey(hRoot);
    return result;
}

struct AmbeSerialPort
{
    Win32SerialPort win;
};

static AmbeSerialPort g_ambe_port = {{INVALID_HANDLE_VALUE, {0}, {0}}};

static bool ambe_port_open(AmbeSerialPort *p, const char *devPath)
{
    p->win.handle = INVALID_HANDLE_VALUE;
    memset(&p->win.readOverlapped, 0, sizeof(OVERLAPPED));
    memset(&p->win.writeOverlapped, 0, sizeof(OVERLAPPED));
    return open_win32_port(&p->win, devPath, 921600UL);
}

static void ambe_port_close(AmbeSerialPort *p)
{
    close_win32_port(&p->win);
}

static bool ambe_port_is_open(const AmbeSerialPort *p)
{
    return (p->win.handle != INVALID_HANDLE_VALUE);
}

static bool ambe_port_write_all(AmbeSerialPort *p, const unsigned char *buf, unsigned int len)
{
    return win32_write_all(&p->win, buf, (DWORD)len);
}

static int ambe_port_read_bytes(AmbeSerialPort *p, unsigned char *buf, unsigned int len, int timeoutMs)
{
    return win32_read_bytes(&p->win, buf, len, timeoutMs);
}

static void ambe_sleep_ms(int ms)
{
    if (ms > 0)
        ::Sleep((DWORD)ms);
}

static void ambe_port_hw_reset_uart(AmbeSerialPort *p)
{
    if (p->win.handle == INVALID_HANDLE_VALUE)
        return;
    // Keep DTR/RTS asserted while pulsing UART Break to trigger AMBE3003 reset
    ::EscapeCommFunction(p->win.handle, SETDTR);
    ::EscapeCommFunction(p->win.handle, SETRTS);
    ::SetCommBreak(p->win.handle);
    ::Sleep(10);
    ::ClearCommBreak(p->win.handle);
    ::Sleep(100);
}

static void ambe_port_purge(AmbeSerialPort *p, bool includeTx)
{
    if (p->win.handle == INVALID_HANDLE_VALUE)
        return;
    DWORD errCode = 0;
    ::ClearCommError(p->win.handle, &errCode, NULL);
    ::PurgeComm(p->win.handle, includeTx ? (PURGE_RXCLEAR | PURGE_TXCLEAR) : PURGE_RXCLEAR);
}

static bool ambe_port_comm_ok(AmbeSerialPort *p)
{
    DWORD commErrors = 0;
    return (p->win.handle != INVALID_HANDLE_VALUE) &&
           (::ClearCommError(p->win.handle, &commErrors, NULL) != 0);
}

static int ambe_port_ftdi_latency(const char *displayPort, const char *devPath)
{
    (void)devPath;
    return get_win32_ftdi_latency_timer(displayPort);
}

#else // POSIX (Linux / macOS)

static int open_posix_serial(const char *devPath, speed_t speedConstant)
{
    int fd = ::open(devPath, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0)
        return -1;

    if (!::isatty(fd))
    {
        ::close(fd);
        return -1;
    }

    struct termios tio;
    if (::tcgetattr(fd, &tio) < 0)
    {
        ::close(fd);
        return -1;
    }

    tio.c_lflag &= ~(ECHO | ECHOE | ICANON | IEXTEN | ISIG);
    tio.c_iflag &= ~(BRKINT | ICRNL | INPCK | ISTRIP | IXON | IXOFF | IXANY);
    tio.c_cflag &= ~(CSIZE | CSTOPB | PARENB | CRTSCTS);
    tio.c_cflag |= (CS8 | CLOCAL | CREAD);
    tio.c_oflag &= ~(OPOST);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 1;

    ::cfsetospeed(&tio, speedConstant);
    ::cfsetispeed(&tio, speedConstant);

    if (::tcsetattr(fd, TCSANOW, &tio) < 0)
    {
        ::close(fd);
        return -1;
    }

#if defined(TIOCMGET) && defined(TIOCMSET) && defined(TIOCM_DTR) && defined(TIOCM_RTS)
    int mctrl = 0;
    if (::ioctl(fd, TIOCMGET, &mctrl) == 0)
    {
        mctrl |= (TIOCM_DTR | TIOCM_RTS);
        ::ioctl(fd, TIOCMSET, &mctrl);
    }
#endif

    ::tcflush(fd, TCIOFLUSH);
    return fd;
}

static bool posix_write_all(int fd, const unsigned char *buf, unsigned int len)
{
    unsigned int written = 0;
    while (written < len)
    {
        ssize_t n = ::write(fd, buf + written, len - written);
        if (n < 0)
        {
            if (errno == EAGAIN || errno == EINTR)
                continue;
            g_io_error = true;
            return false;
        }
        written += (unsigned int)n;
    }
    return true;
}

static int posix_read_bytes(int fd, unsigned char *buf, unsigned int len, int timeoutMs)
{
    uint64_t startMs = get_monotonic_ms();
    unsigned int got = 0;
    while (got < len)
    {
        int elapsed = (int)(get_monotonic_ms() - startMs);
        int remMs = timeoutMs - elapsed;
        if (remMs <= 0)
            return -1;

        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(fd, &fds);
        struct timeval tv;
        tv.tv_sec = remMs / 1000;
        tv.tv_usec = (remMs % 1000) * 1000;

        int r = ::select(fd + 1, &fds, NULL, NULL, &tv);
        if (r < 0)
        {
            if (errno == EINTR)
                continue;
            g_io_error = true;
            return -1;
        }
        if (r == 0)
            return -1;

        ssize_t n = ::read(fd, buf + got, len - got);
        if (n <= 0)
        {
            if (n < 0 && (errno == EAGAIN || errno == EINTR))
                continue;
            g_io_error = true;
            return -1;
        }
        got += (unsigned int)n;
    }
    return (int)got;
}

static int get_posix_ftdi_latency_timer(const char *devPath)
{
    if (devPath == NULL || devPath[0] == '\0')
        return -1;

    const char *slash = strrchr(devPath, '/');
    const char *baseName = (slash != NULL) ? (slash + 1) : devPath;
    if (baseName[0] == '\0')
        return -1;

    char sysfsPath[256];
    snprintf(sysfsPath, sizeof(sysfsPath), "/sys/bus/usb-serial/devices/%s/latency_timer", baseName);

    FILE *fp = ::fopen(sysfsPath, "r");
    if (fp == NULL)
        return -1;

    int val = -1;
    if (::fscanf(fp, "%d", &val) != 1)
        val = -1;
    ::fclose(fp);
    return val;
}

struct AmbeSerialPort
{
    int fd;
};

static AmbeSerialPort g_ambe_port = {-1};

static bool ambe_port_open(AmbeSerialPort *p, const char *devPath)
{
#ifdef B921600
    p->fd = open_posix_serial(devPath, B921600);
    return (p->fd >= 0);
#else
    (void)devPath;
    p->fd = -1;
    return false;
#endif
}

static void ambe_port_close(AmbeSerialPort *p)
{
    if (p->fd >= 0)
    {
        ::close(p->fd);
        p->fd = -1;
    }
}

static bool ambe_port_is_open(const AmbeSerialPort *p)
{
    return (p->fd >= 0);
}

static bool ambe_port_write_all(AmbeSerialPort *p, const unsigned char *buf, unsigned int len)
{
    if (p->fd < 0)
    {
        g_io_error = true;
        return false;
    }
    return posix_write_all(p->fd, buf, len);
}

static int ambe_port_read_bytes(AmbeSerialPort *p, unsigned char *buf, unsigned int len, int timeoutMs)
{
    if (p->fd < 0)
        return -1;
    return posix_read_bytes(p->fd, buf, len, timeoutMs);
}

static void ambe_sleep_ms(int ms)
{
    if (ms > 0)
        usleep((useconds_t)ms * 1000U);
}

static void ambe_port_hw_reset_uart(AmbeSerialPort *p)
{
    if (p->fd < 0)
        return;
#if defined(TIOCMGET) && defined(TIOCMSET) && defined(TIOCM_DTR) && defined(TIOCM_RTS)
    int mctrl = 0;
    if (::ioctl(p->fd, TIOCMGET, &mctrl) == 0)
    {
        mctrl |= (TIOCM_DTR | TIOCM_RTS);
        ::ioctl(p->fd, TIOCMSET, &mctrl);
    }
#endif
    ::tcsendbreak(p->fd, 0);
    usleep(100000);
}

static void ambe_port_purge(AmbeSerialPort *p, bool includeTx)
{
    if (p->fd >= 0)
        ::tcflush(p->fd, includeTx ? TCIOFLUSH : TCIFLUSH);
}

static bool ambe_port_comm_ok(AmbeSerialPort *p)
{
    return (p->fd >= 0);
}

static int ambe_port_ftdi_latency(const char *displayPort, const char *devPath)
{
    (void)displayPort;
    return get_posix_ftdi_latency_timer(devPath);
}

#endif

static void purge_rx_buffer(void)
{
    ambe_port_purge(&g_ambe_port, false);
}

static int ambe_read_packet(AmbeSerialPort *port, unsigned char *buf, unsigned int maxLen,
                            unsigned char expectedType, int timeoutMs)
{
    uint64_t startMs = get_monotonic_ms();
    unsigned int hdrSize = (expectedType == AMBE_TYPE_AUDIO) ? 6U : 4U;
    unsigned char hdr[6] = {0};

    // Fast path for AMBE3003 audio packets: read fixed 327-byte response in a single read
    if (expectedType == AMBE_TYPE_AUDIO)
    {
        const unsigned int expectedTotal = 327U;
        if (expectedTotal <= maxLen)
        {
            if (ambe_port_read_bytes(port, buf, expectedTotal, timeoutMs) != (int)expectedTotal)
                return -1;

            if (is_valid_ambe_header(buf, AMBE_TYPE_AUDIO) && buf[6] == 0xA0U)
                return (int)expectedTotal;

            // Resync within already-read bytes if stray bytes preceded the packet header
            for (unsigned int offset = 1U; offset + hdrSize <= expectedTotal; offset++)
            {
                if (is_valid_ambe_header(buf + offset, AMBE_TYPE_AUDIO))
                {
                    unsigned int pLen = ((unsigned int)buf[offset + 1] << 8) | (unsigned int)buf[offset + 2];
                    unsigned int tLen = pLen + 4U;
                    if (tLen > maxLen || tLen < expectedTotal - offset)
                        return -1;
                    unsigned int have = expectedTotal - offset;
                    memmove(buf, buf + offset, have);
                    unsigned int missing = tLen - have;
                    if (missing > 0 && ambe_port_read_bytes(port, buf + have, missing, 100) != (int)missing)
                        return -1;
                    return (int)tLen;
                }
            }

            memcpy(hdr, buf + expectedTotal - hdrSize, hdrSize);
        }
    }
    else
    {
        if (ambe_port_read_bytes(port, hdr, hdrSize, timeoutMs) != (int)hdrSize)
            return -1;
    }

    while (!is_valid_ambe_header(hdr, expectedType))
    {
        int elapsed = (int)(get_monotonic_ms() - startMs);
        if (elapsed >= timeoutMs)
            return -1;
        for (unsigned int i = 0; i + 1 < hdrSize; i++)
            hdr[i] = hdr[i + 1];
        if (ambe_port_read_bytes(port, &hdr[hdrSize - 1], 1, timeoutMs - elapsed) != 1)
            return -1;
    }

    unsigned int payloadLen = ((unsigned int)hdr[1] << 8) | (unsigned int)hdr[2];
    unsigned int totalLen = payloadLen + 4U;
    if (totalLen > maxLen || totalLen < hdrSize)
        return -1;

    memcpy(buf, hdr, hdrSize);
    unsigned int remBytes = totalLen - hdrSize;
    if (remBytes > 0)
    {
        int remTimeout = timeoutMs - (int)(get_monotonic_ms() - startMs);
        if (remTimeout < 150)
            remTimeout = 150;
        if (ambe_port_read_bytes(port, buf + hdrSize, remBytes, remTimeout) != (int)remBytes)
            return -1;
    }

    return (int)totalLen;
}

static void build_ambe3003_ratep_pkt(unsigned char pkt[18], unsigned char chIdx, int targetRate)
{
    const unsigned char *payload = (targetRate == AMBE_RATE_3600X2400)
                                       ? RATEP_PAYLOAD_3600X2400
                                       : RATEP_PAYLOAD_3600X2450;
    pkt[0] = AMBE_START_BYTE;
    pkt[1] = 0x00U;
    pkt[2] = 0x0EU;
    pkt[3] = AMBE_TYPE_CONTROL;
    pkt[4] = (unsigned char)(AMBE3003_PKT_CHANNEL0 + chIdx);
    pkt[5] = AMBE_CONTROL_RATEP;
    memcpy(pkt + 6, payload, 12);
}

static void build_ambe3003_init_pkt(unsigned char pkt[7], unsigned char chIdx, unsigned char flags)
{
    pkt[0] = AMBE_START_BYTE;
    pkt[1] = 0x00U;
    pkt[2] = 0x03U;
    pkt[3] = AMBE_TYPE_CONTROL;
    pkt[4] = (unsigned char)(AMBE3003_PKT_CHANNEL0 + chIdx);
    pkt[5] = AMBE_CONTROL_INIT;
    pkt[6] = flags;
}

static bool is_ambe3003_chan_ack(const unsigned char *resp, int rlen, unsigned char chIdx, unsigned char fieldId)
{
    if (rlen < 6 || resp[3] != AMBE_TYPE_CONTROL ||
        resp[4] != (unsigned char)(AMBE3003_PKT_CHANNEL0 + chIdx))
    {
        return false;
    }
    if (rlen >= 8 && resp[5] == 0x00U && resp[6] == fieldId && resp[7] == 0x00U)
        return true;
    return (resp[5] == fieldId);
}

static bool send_and_check_ambe3003_ctrl(AmbeSerialPort *port, const char *tag,
                                         const unsigned char *pkt, unsigned int pktLen,
                                         unsigned char chIdx, unsigned char fieldId,
                                         bool inlineCtx)
{
    int maxAttempts = inlineCtx ? 1 : 2;
    int readTimeout = inlineCtx ? 100 : 200;

    for (int attempt = 0; attempt < maxAttempts; attempt++)
    {
        if (attempt > 0)
            ambe_port_purge(port, false);

        if (!ambe_port_write_all(port, pkt, pktLen))
            return false;

        unsigned char resp[512];
        unsigned char lastResp[512];
        int lastLen = -1;
        memset(lastResp, 0, sizeof(lastResp));
        uint64_t deadline = get_monotonic_ms() + (uint64_t)readTimeout;

        for (int p = 0; p < 4; p++)
        {
            int remMs = (int)(deadline - get_monotonic_ms());
            if (remMs <= 0)
                break;

            memset(resp, 0, sizeof(resp));
            int rlen = ambe_read_packet(port, resp, sizeof(resp), AMBE_TYPE_CONTROL, remMs);
            if (rlen > 0)
            {
                memcpy(lastResp, resp, (size_t)rlen);
                lastLen = rlen;
            }
            if (is_ambe3003_chan_ack(resp, rlen, chIdx, fieldId))
            {
                log_ambe_control_pkt(tag, pkt, pktLen, resp, rlen, inlineCtx);
                return true;
            }
            if (rlen <= 0)
                break;
        }

        log_ambe_control_pkt(tag, pkt, pktLen, lastResp, lastLen, inlineCtx);
        if (g_io_error)
            return false;
    }

    return false;
}

static bool disable_ambe3003_parity(AmbeSerialPort *port, bool inlineCtx)
{
    const char *tag = inlineCtx ? "AMBE3003 RECOVER DISABLE_PARITY" : "AMBE3003 DISABLE_PARITY";

    for (int attempt = 0; attempt < 2; attempt++)
    {
        if (attempt > 0)
            ambe_port_purge(port, false);

        if (!ambe_port_write_all(port, PKT_DISABLE_PARITY, sizeof(PKT_DISABLE_PARITY)))
            return false;

        unsigned char resp[512];
        unsigned char lastResp[512];
        int lastLen = -1;
        memset(lastResp, 0, sizeof(lastResp));
        uint64_t deadline = get_monotonic_ms() + 200ULL;

        for (int p = 0; p < 4; p++)
        {
            int remMs = (int)(deadline - get_monotonic_ms());
            if (remMs <= 0)
                break;

            memset(resp, 0, sizeof(resp));
            int rlen = ambe_read_packet(port, resp, sizeof(resp), AMBE_TYPE_CONTROL, remMs);
            if (rlen > 0)
            {
                memcpy(lastResp, resp, (size_t)rlen);
                lastLen = rlen;
            }
            if (rlen >= 5 && resp[3] == AMBE_TYPE_CONTROL && resp[4] == AMBE_CONTROL_PARITYMODE)
            {
                log_ambe_control_pkt(tag, PKT_DISABLE_PARITY, sizeof(PKT_DISABLE_PARITY), resp, rlen, inlineCtx);
                ambe_port_purge(port, false);
                return true;
            }
            if (rlen <= 0)
                break;
        }

        log_ambe_control_pkt(tag, PKT_DISABLE_PARITY, sizeof(PKT_DISABLE_PARITY), lastResp, lastLen, inlineCtx);
        if (g_io_error)
            return false;
    }

    ambe_port_purge(port, false);
    return false;
}

static bool try_probe_prodid(AmbeSerialPort *port, const char *displayPort, const char *label,
                             const unsigned char *pkt, unsigned int pktLen, int timeoutMs,
                             unsigned char resp[512])
{
    memset(resp, 0, 512);
    if (!ambe_port_write_all(port, pkt, pktLen))
        return false;

    unsigned char lastResp[512];
    int lastLen = -1;
    memset(lastResp, 0, sizeof(lastResp));
    uint64_t deadline = get_monotonic_ms() + (uint64_t)timeoutMs;

    for (int p = 0; p < 6; p++)
    {
        int remMs = (int)(deadline - get_monotonic_ms());
        if (remMs <= 0)
            break;

        memset(resp, 0, 512);
        int rlen = ambe_read_packet(port, resp, 512, AMBE_TYPE_CONTROL, remMs);
        if (rlen > 0)
        {
            memcpy(lastResp, resp, (size_t)rlen);
            lastLen = rlen;
        }
        if (rlen < 5)
            break;

        if (resp[3] == AMBE_TYPE_CONTROL && resp[4] == AMBE_CONTROL_PRODID && rlen >= 6)
        {
            char tag[96];
            snprintf(tag, sizeof(tag), "AMBE Probe %s@921600 %s", displayPort, label);
            log_ambe_control_pkt(tag, pkt, pktLen, resp, rlen, false);
            return true;
        }

        if (resp[3] == AMBE_TYPE_CONTROL && resp[4] == AMBE_CONTROL_READY)
        {
            char readyTag[96];
            snprintf(readyTag, sizeof(readyTag), "AMBE Probe %s@921600 READY", displayPort);
            log_ambe_control_pkt(readyTag, NULL, 0U, resp, rlen, false);
        }
    }

    if (lastLen > 0)
        memcpy(resp, lastResp, (size_t)lastLen);
    char tag[96];
    snprintf(tag, sizeof(tag), "AMBE Probe %s@921600 %s", displayPort, label);
    log_ambe_control_pkt(tag, pkt, pktLen, resp, lastLen, false);
    return false;
}

static void drain_reset_ready(AmbeSerialPort *port, const char *tag,
                              const unsigned char *txPkt, unsigned int txLen,
                              int waitMs, bool inlineCtx)
{
    unsigned char resp[512];
    unsigned char lastResp[512];
    int lastLen = -1;
    memset(lastResp, 0, sizeof(lastResp));
    uint64_t deadline = get_monotonic_ms() + (uint64_t)waitMs;

    for (int p = 0; p < 4; p++)
    {
        int remMs = (int)(deadline - get_monotonic_ms());
        if (remMs <= 0)
            break;

        memset(resp, 0, sizeof(resp));
        int rlen = ambe_read_packet(port, resp, sizeof(resp), AMBE_TYPE_CONTROL, remMs);
        if (rlen > 0)
        {
            memcpy(lastResp, resp, (size_t)rlen);
            lastLen = rlen;
        }
        if (rlen >= 5 && resp[3] == AMBE_TYPE_CONTROL && resp[4] == AMBE_CONTROL_READY)
        {
            log_ambe_control_pkt(tag, txPkt, txLen, resp, rlen, inlineCtx);
            ambe_sleep_ms(50);
            ambe_port_purge(port, true);
            return;
        }
        if (rlen <= 0)
            break;
    }

    log_ambe_control_pkt(tag, txPkt, txLen, lastResp, lastLen, inlineCtx);
    ambe_sleep_ms(50);
    ambe_port_purge(port, true);
}

static void send_soft_reset_and_wait(AmbeSerialPort *port, const char *tag,
                                     const unsigned char *resetPkt, unsigned int resetLen,
                                     bool inlineCtx)
{
    unsigned char flushZeros[350];
    memset(flushZeros, 0, sizeof(flushZeros));
    ambe_port_write_all(port, flushZeros, sizeof(flushZeros));
    if (ambe_port_write_all(port, resetPkt, resetLen))
        drain_reset_ready(port, tag, resetPkt, resetLen, 250, inlineCtx);
    else
        ambe_port_purge(port, true);
}

static bool probe_ambe3003_port(const char *devPath, const char *displayPort)
{
    AmbeSerialPort port;
    if (!ambe_port_open(&port, devPath))
        return false;

    g_io_error = false;
    ambe_sleep_ms(20);
    ambe_port_purge(&port, true);

    unsigned char resp[512];
    memset(resp, 0, sizeof(resp));
    bool identified = false;
    bool parityEnabled = true;

    // Step A: Direct non-destructive PRODID probe (handles already-running sticks with parity ON or OFF)
    if (try_probe_prodid(&port, displayPort, "PRODID(direct,par)",
                         PKT_REQ_PRODID_PAR, sizeof(PKT_REQ_PRODID_PAR), 150, resp))
    {
        identified = true;
        parityEnabled = true;
    }
    else if (!g_io_error)
    {
        ambe_port_purge(&port, false);
        if (try_probe_prodid(&port, displayPort, "PRODID(direct)",
                             PKT_REQ_PRODID, sizeof(PKT_REQ_PRODID), 150, resp))
        {
            identified = true;
            parityEnabled = false;
        }
    }

    // Step B: Hardware UART Break reset fallback (puts DVstick-33 / AMBE3003 into deterministic reset state)
    if (!identified && !g_io_error)
    {
        char readyTag[96];
        snprintf(readyTag, sizeof(readyTag), "AMBE Probe %s@921600 HW_RESET READY", displayPort);
        ambe_port_hw_reset_uart(&port);
        drain_reset_ready(&port, readyTag, NULL, 0U, 250, false);

        if (try_probe_prodid(&port, displayPort, "PRODID(par)",
                             PKT_REQ_PRODID_PAR, sizeof(PKT_REQ_PRODID_PAR), 200, resp))
        {
            identified = true;
            parityEnabled = true;
        }
        else if (!g_io_error)
        {
            ambe_port_purge(&port, false);
            if (try_probe_prodid(&port, displayPort, "PRODID(nopar)",
                                 PKT_REQ_PRODID, sizeof(PKT_REQ_PRODID), 200, resp))
            {
                identified = true;
                parityEnabled = false;
            }
        }
    }

    // Step C: Soft-reset fallback for both parity ON and parity OFF states
    if (!identified && !g_io_error)
    {
        char resetTag[96];
        snprintf(resetTag, sizeof(resetTag), "AMBE Probe %s@921600 SOFT_RESET(par)", displayPort);
        send_soft_reset_and_wait(&port, resetTag, PKT_SOFT_RESET_PAR, sizeof(PKT_SOFT_RESET_PAR), false);

        if (try_probe_prodid(&port, displayPort, "PRODID(soft_reset,par)",
                             PKT_REQ_PRODID_PAR, sizeof(PKT_REQ_PRODID_PAR), 200, resp))
        {
            identified = true;
            parityEnabled = true;
        }
        else if (!g_io_error)
        {
            snprintf(resetTag, sizeof(resetTag), "AMBE Probe %s@921600 SOFT_RESET", displayPort);
            send_soft_reset_and_wait(&port, resetTag, PKT_SOFT_RESET, sizeof(PKT_SOFT_RESET), false);

            if (try_probe_prodid(&port, displayPort, "PRODID(soft_reset2,par)",
                                 PKT_REQ_PRODID_PAR, sizeof(PKT_REQ_PRODID_PAR), 200, resp))
            {
                identified = true;
                parityEnabled = true;
            }
            else if (!g_io_error)
            {
                ambe_port_purge(&port, false);
                if (try_probe_prodid(&port, displayPort, "PRODID(soft_reset2)",
                                     PKT_REQ_PRODID, sizeof(PKT_REQ_PRODID), 200, resp))
                {
                    identified = true;
                    parityEnabled = false;
                }
            }
        }
    }

    // Step D: Disable packet parity mode and configure both AMBE3003 decoder channels (with 1 recovery retry)
    if (identified)
    {
        bool configured = false;
        for (int cfgAttempt = 0; cfgAttempt < 2 && !g_io_error; cfgAttempt++)
        {
            if (cfgAttempt > 0)
            {
                char resetTag[96];
                snprintf(resetTag, sizeof(resetTag), "AMBE3003 %s CFG_RETRY SOFT_RESET", displayPort);
                if (parityEnabled)
                    send_soft_reset_and_wait(&port, resetTag, PKT_SOFT_RESET_PAR, sizeof(PKT_SOFT_RESET_PAR), false);
                else
                    send_soft_reset_and_wait(&port, resetTag, PKT_SOFT_RESET, sizeof(PKT_SOFT_RESET), false);
                parityEnabled = true;
            }

            if (parityEnabled)
            {
                if (!disable_ambe3003_parity(&port, false))
                    continue;
                parityEnabled = false;
            }

            bool chOk = true;
            for (unsigned char ch = 0; ch < 2; ch++)
            {
                unsigned char ratepPkt[18];
                unsigned char initPkt[7];
                char tag[64];

                build_ambe3003_ratep_pkt(ratepPkt, ch, AMBE_RATE_3600X2450);
                snprintf(tag, sizeof(tag), "AMBE3003 CH%u RATEP 3600x2450", (unsigned int)ch);
                if (!send_and_check_ambe3003_ctrl(&port, tag, ratepPkt, sizeof(ratepPkt),
                                                 ch, AMBE_CONTROL_RATEP, false))
                {
                    chOk = false;
                    break;
                }

                build_ambe3003_init_pkt(initPkt, ch, 0x03U);
                snprintf(tag, sizeof(tag), "AMBE3003 CH%u INIT", (unsigned int)ch);
                if (!send_and_check_ambe3003_ctrl(&port, tag, initPkt, sizeof(initPkt),
                                                 ch, AMBE_CONTROL_INIT, false))
                {
                    chOk = false;
                    break;
                }
            }

            if (chOk)
            {
                configured = true;
                break;
            }
        }

        if (configured)
        {
            snprintf(g_port_label, sizeof(g_port_label), "%s", displayPort);
            snprintf(g_last_dev_path, sizeof(g_last_dev_path), "%s", devPath);
            snprintf(g_last_port_label, sizeof(g_last_port_label), "%s", displayPort);
            g_ambe_port = port;
            g_ambe_active = 1;
            g_channel_rate[0] = AMBE_RATE_3600X2450;
            g_channel_rate[1] = AMBE_RATE_3600X2450;
            g_channel_needs_init[0] = false;
            g_channel_needs_init[1] = false;
            reset_rx_agc(0);
            reset_rx_agc(1);
            g_io_error = false;
            g_auto_reconnect = false;
            g_next_reconnect_ms = 0;
            int latencyMs = ambe_port_ftdi_latency(g_port_label, devPath);
            g_latency_timer_ms = latencyMs;
            if (latencyMs > 0)
                fprintf(stderr, "AMBE3003 Detected on %s (921600 baud, LatencyTimer=%d ms)\n",
                        g_port_label, latencyMs);
            else
                fprintf(stderr, "AMBE3003 Detected on %s (921600 baud)\n",
                        g_port_label);
            if (latencyMs > 1)
                fprintf(stderr, "WARNING: FTDI LatencyTimer on %s is %d ms (set to 1 ms in Device Manager to prevent audio stuttering)\n",
                        g_port_label, latencyMs);
            fflush(stderr);
            return true;
        }
    }

    ambe_port_close(&port);
    g_io_error = false;
    return false;
}

static bool ensure_channel_rate(int slot, int targetRate)
{
    int chIdx = (slot == 1) ? 1 : 0;
    if (g_channel_rate[chIdx] == targetRate)
        return true;

    if (!ambe_port_is_open(&g_ambe_port))
        return false;

    const char *rateLabel = (targetRate == AMBE_RATE_3600X2400) ? "3600x2400" : "3600x2450";
    unsigned char ratepPkt[18];
    build_ambe3003_ratep_pkt(ratepPkt, (unsigned char)chIdx, targetRate);

    char tag[64];
    snprintf(tag, sizeof(tag), "AMBE3003 [S%d] RATEP %s", chIdx + 1, rateLabel);
    if (send_and_check_ambe3003_ctrl(&g_ambe_port, tag, ratepPkt, sizeof(ratepPkt),
                                     (unsigned char)chIdx, AMBE_CONTROL_RATEP, true))
    {
        g_channel_rate[chIdx] = targetRate;
        return true;
    }

    purge_rx_buffer();
    return false;
}

static bool decode_ambe_frame(short *audioFrame, const unsigned char *mbeFrame,
                              unsigned char numBits, unsigned char numBytes, int slot,
                              const char *modeTag, int e0, int e1)
{
    unsigned char pkt[20];
    const unsigned int hdrLen = 7U;
    const unsigned int totalPktLen = 7U + (unsigned int)numBytes;
    unsigned char pktChan = (slot == 1) ? AMBE3003_PKT_CHANNEL1 : AMBE3003_PKT_CHANNEL0;

    pkt[0] = AMBE_START_BYTE;                // 0x61
    pkt[1] = 0x00U;
    pkt[2] = (unsigned char)(3U + numBytes); // 12 (0x0C) for 9-byte 72-bit frame
    pkt[3] = AMBE_TYPE_AMBE;                 // 0x01
    pkt[4] = pktChan;                        // 0x40 (Timeslot 1) or 0x41 (Timeslot 2)
    pkt[5] = 0x01U;                          // CHAND
    pkt[6] = numBits;                        // 72 (0x48)
    memcpy(pkt + 7, mbeFrame, numBytes);

    unsigned char resp[512];
    memset(resp, 0, sizeof(resp));
    int rlen = -1;
    bool writeOk = false;

    if (ambe_port_is_open(&g_ambe_port))
    {
        writeOk = ambe_port_write_all(&g_ambe_port, pkt, totalPktLen);
        if (writeOk)
            rlen = ambe_read_packet(&g_ambe_port, resp, sizeof(resp), AMBE_TYPE_AUDIO, 200);
    }

    const int pcmOffset = 7;
    bool validResp = (writeOk && rlen == 327 && resp[3] == AMBE_TYPE_AUDIO &&
                      resp[4] == pktChan && resp[5] == 0x00U && resp[6] == 0xA0U);

    if (!validResp)
    {
        if (writeOk)
            purge_rx_buffer();
        if (is_payload_logging())
        {
            char cmdHex[32];
            char payHex[48];
            char rxHex[40];
            format_hex_bytes(cmdHex, sizeof(cmdHex), pkt, hdrLen);
            format_hex_bytes(payHex, sizeof(payHex), mbeFrame, numBytes);
            if (rlen > 0)
                format_hex_bytes(rxHex, sizeof(rxHex), resp, (rlen > 16) ? 16U : (unsigned int)rlen);
            else
                snprintf(rxHex, sizeof(rxHex), "NONE");

            char line[256];
            snprintf(line, sizeof(line),
                     "%s [S%d] %s e0=%d e1=%d CMD=%s PAYLOAD=%s -> RX=ERR(rlen=%d hdr=%s)",
                     ambe_dev_name(), slot + 1, (modeTag != NULL) ? modeTag : "AMBE",
                     e0, e1, cmdHex, payHex, rlen, rxHex);
            print_ambe_payload_line(true, line);
        }
        return false;
    }

    const uint8_t *q = resp + pcmOffset;
    int peak = 0;
    for (int i = 0; i < 160; i++, q += 2)
    {
        short sample = (short)((q[0] << 8) | q[1]);
        audioFrame[i] = sample;
        int av = (sample < 0) ? -(int)sample : (int)sample;
        if (av > peak)
            peak = av;
    }

    if (is_payload_logging())
    {
        char cmdHex[32];
        char payHex[48];
        char rxHdrHex[24];
        format_hex_bytes(cmdHex, sizeof(cmdHex), pkt, hdrLen);
        format_hex_bytes(payHex, sizeof(payHex), mbeFrame, numBytes);
        format_hex_bytes(rxHdrHex, sizeof(rxHdrHex), resp, (unsigned int)pcmOffset);

        char line[256];
        snprintf(line, sizeof(line),
                 "%s [S%d] %s e0=%d e1=%d CMD=%s PAYLOAD=%s -> RX=%s (160 samples, peak=%d)",
                 ambe_dev_name(), slot + 1, (modeTag != NULL) ? modeTag : "AMBE",
                 e0, e1, cmdHex, payHex, rxHdrHex, peak);
        print_ambe_payload_line(true, line);
    }

    return true;
}

static bool is_disabled_port_str(const char *s)
{
    if (s == NULL || s[0] == '\0')
        return false;
    return (strcmp(s, "0") == 0 ||
            strcmp(s, "none") == 0 || strcmp(s, "NONE") == 0 ||
            strcmp(s, "off") == 0 || strcmp(s, "OFF") == 0 ||
            strcmp(s, "false") == 0 || strcmp(s, "FALSE") == 0);
}

static bool is_scanner_serial_port(const char *candidate)
{
    if (g_opts == NULL || g_opts->resume <= 0 || g_opts->serial_dev[0] == '\0' || candidate == NULL)
        return false;
    return (strstr(g_opts->serial_dev, candidate) != NULL || strstr(candidate, g_opts->serial_dev) != NULL);
}

static int ambe_hw_init_internal(const void *opts, const void *state, bool manualToggle)
{
    g_opts = (const dsd_opts *)opts;
    g_state = (dsd_state *)state;
    ambe_hw_close();
    g_opts = (const dsd_opts *)opts;
    g_state = (dsd_state *)state;
    g_slot2_mp = (g_state != NULL) ? g_state->cur_mp2 : NULL;

    if (!manualToggle && g_opts != NULL && g_opts->audio_out_type == 9 &&
        g_opts->dmr_stereo_wav == 0 && g_opts->static_wav_file == 0 &&
        g_opts->wav_out_f == NULL && g_opts->wav_out_fR == NULL)
    {
        return 0;
    }

    const char *envVars[] = {"AMBE_PORT", "AMBE3003_PORT", "DVSERIAL_PORT"};
    const char *envPort = NULL;
    for (size_t e = 0; e < sizeof(envVars) / sizeof(envVars[0]); e++)
    {
        const char *val = getenv(envVars[e]);
        if (val && val[0])
        {
            envPort = val;
            break;
        }
    }

    if (is_disabled_port_str(envPort))
    {
        if (!manualToggle)
        {
            fprintf(stderr, "AMBE hardware disabled via environment, using MBElib\n");
            fflush(stderr);
            return 0;
        }
        envPort = NULL;
    }

#if defined(_WIN32) || defined(__CYGWIN__)
    if (envPort && envPort[0])
    {
        char devPath[64];
        if (strncmp(envPort, "\\\\.\\", 4) == 0)
            snprintf(devPath, sizeof(devPath), "%s", envPort);
        else
            snprintf(devPath, sizeof(devPath), "\\\\.\\%s", envPort);

        if (probe_ambe3003_port(devPath, envPort))
            return 1;
    }

    if (g_last_dev_path[0] != '\0' && probe_ambe3003_port(g_last_dev_path, g_last_port_label))
        return 1;

    for (int i = 1; i <= 64; i++)
    {
        char devPath[32];
        char displayPort[16];
        char ntTarget[256] = {0};
        snprintf(displayPort, sizeof(displayPort), "COM%d", i);
        if (is_scanner_serial_port(displayPort))
            continue;
        // Skip non-existent COM ports and Bluetooth virtual RFCOMM ports that stall on open
        if (::QueryDosDeviceA(displayPort, ntTarget, sizeof(ntTarget)) == 0)
            continue;
        if (strstr(ntTarget, "BthModem") != NULL || strstr(ntTarget, "BTHENUM") != NULL)
            continue;

        snprintf(devPath, sizeof(devPath), "\\\\.\\COM%d", i);
        if (strcmp(devPath, g_last_dev_path) == 0)
            continue;
        if (probe_ambe3003_port(devPath, displayPort))
            return 1;
    }
#else
    if (envPort && envPort[0])
    {
        if (probe_ambe3003_port(envPort, envPort))
            return 1;
    }

    if (g_last_dev_path[0] != '\0' && probe_ambe3003_port(g_last_dev_path, g_last_dev_path))
        return 1;

    for (int i = 0; i < 16; i++)
    {
        char devPath[32];
        snprintf(devPath, sizeof(devPath), "/dev/ttyUSB%d", i);
        if (is_scanner_serial_port(devPath) || strcmp(devPath, g_last_dev_path) == 0)
            continue;
        if (probe_ambe3003_port(devPath, devPath))
            return 1;
    }

    for (int i = 0; i < 16; i++)
    {
        char devPath[32];
        snprintf(devPath, sizeof(devPath), "/dev/ttyACM%d", i);
        if (is_scanner_serial_port(devPath) || strcmp(devPath, g_last_dev_path) == 0)
            continue;
        if (probe_ambe3003_port(devPath, devPath))
            return 1;
    }
#endif

    return 0;
}

extern "C" int ambe_hw_init(const void *opts, const void *state)
{
    g_user_disabled = false;
    return ambe_hw_init_internal(opts, state, false);
}

extern "C" int ambe_hw_try_reconnect(const void *opts, const void *state)
{
    if (g_ambe_active || g_user_disabled)
        return -1;

    const char *envVars[] = {"AMBE_PORT", "AMBE3003_PORT", "DVSERIAL_PORT"};
    for (size_t e = 0; e < sizeof(envVars) / sizeof(envVars[0]); e++)
    {
        const char *val = getenv(envVars[e]);
        if (val && val[0])
        {
            if (is_disabled_port_str(val))
                return -1;
            break;
        }
    }

    const dsd_opts *o = (const dsd_opts *)opts;
    if (o != NULL)
    {
        if (o->audio_out_type == 9 &&
            o->dmr_stereo_wav == 0 && o->static_wav_file == 0 &&
            o->wav_out_f == NULL && o->wav_out_fR == NULL)
        {
            return -1;
        }
        if (o->frame_tetra == 1 || o->frame_m17 == 1 ||
            o->frame_aprs == 1 || o->analog_only == 1 ||
            o->frame_provoice == 1)
        {
            return -1;
        }
        if (o->frame_p25p1 == 1 &&
            o->frame_p25p2 == 0 && o->frame_dmr == 0 &&
            o->frame_dstar == 0 && o->frame_x2tdma == 0 &&
            o->frame_nxdn48 == 0 && o->frame_nxdn96 == 0 &&
            o->frame_dpmr == 0 && o->frame_ysf == 0)
        {
            return -1;
        }
    }

    return ambe_hw_init_internal(opts, state, false) ? 1 : 0;
}

extern "C" void ambe_hw_release_lock(void)
{
    if (g_state != NULL)
    {
        g_state->dmr_fid = 0;
        g_state->dmr_fidR = 0;
    }
    g_frame_muted[0] = 0;
    g_frame_muted[1] = 0;
    g_frame_hw_decoded[0] = 0;
    g_frame_hw_decoded[1] = 0;
    reset_rx_agc(0);
    reset_rx_agc(1);
    g_captured_fr_valid = false;
    ambe_hw_reset_call(0);
    ambe_hw_reset_call(1);
}

extern "C" void ambe_hw_reset_call(int slot)
{
    if (slot < 0 || slot > 1)
        return;
    g_channel_needs_init[slot] = true;
    g_frame_muted[slot] = 0;
    g_frame_hw_decoded[slot] = 0;
    g_ber_err_total[slot] = 0;
    g_ber_bit_total[slot] = 0;
    g_call_last_frame_ms[slot] = 0;
    reset_rx_agc(slot);
    if (g_state != NULL)
    {
        dsd_state *st = (dsd_state *)g_state;
        if (slot == 0)
        {
            st->errs = 0;
            st->errs2 = 0;
            if (!(st->data_header_valid[0] == 1 && st->dmr_so == 0x100))
            {
                st->dmr_so = 0;
                st->payload_algid = 0;
                st->payload_mi = 0;
                st->payload_miP = 0;
                st->payload_keyid = 0;
            }
            st->dropL = 256;
            st->DMRvcL = 0;
        }
        else
        {
            st->errsR = 0;
            st->errs2R = 0;
            if (!(st->data_header_valid[1] == 1 && st->dmr_soR == 0x100))
            {
                st->dmr_soR = 0;
                st->payload_algidR = 0;
                st->payload_miR = 0;
                st->payload_miN = 0;
                st->payload_keyidR = 0;
            }
            st->dropR = 256;
            st->DMRvcR = 0;
        }
    }
}

extern "C" void ambe_hw_record_ber(int slot, int err_bits, int total_bits)
{
    if (slot < 0 || slot > 1 || total_bits <= 0)
        return;
    uint64_t now_ms = get_monotonic_ms();
    // Reset the per-call counters if > 600 ms elapsed since the last voice frame on this slot
    if (g_call_last_frame_ms[slot] != 0 && (now_ms - g_call_last_frame_ms[slot] > 600ULL))
    {
        g_ber_err_total[slot] = 0;
        g_ber_bit_total[slot] = 0;
    }
    g_call_last_frame_ms[slot] = now_ms;
    if (err_bits < 0)
        err_bits = 0;
    if (err_bits > total_bits)
        err_bits = total_bits;

    g_ber_err_total[slot] += (uint64_t)err_bits;
    g_ber_bit_total[slot] += (uint64_t)total_bits;
}

extern "C" float ambe_hw_get_slot_ber(int slot)
{
    if (slot < 0 || slot > 1 || g_ber_bit_total[slot] == 0)
        return 0.0f;
    float ber = (100.0f * (float)g_ber_err_total[slot]) / (float)g_ber_bit_total[slot];
    if (ber > 99.9f)
        ber = 99.9f;
    return ber;
}

extern "C" void ambe_hw_reset_slot(int slot)
{
    if (slot < 0 || slot > 1)
        return;
    g_channel_needs_init[slot] = true;
    g_frame_muted[slot] = 0;
    g_frame_hw_decoded[slot] = 0;
    reset_rx_agc(slot);
    if (g_state != NULL)
    {
        if (slot == 0)
        {
            g_state->errs = 0;
            g_state->errs2 = 0;
        }
        else if (slot == 1)
        {
            g_state->errsR = 0;
            g_state->errs2R = 0;
        }

        if (slot == 0 && g_state->dmrburstL == 9)
        {
            g_state->dmr_so = 0;
            g_state->dmr_fid = 0;
            g_state->payload_algid = 0;
            g_state->payload_mi = 0;
            g_state->payload_miP = 0;
            g_state->payload_keyid = 0;
            g_state->dropL = 256;
            g_state->DMRvcL = 0;
        }
        else if (slot == 1 && g_state->dmrburstR == 9)
        {
            g_state->dmr_soR = 0;
            g_state->dmr_fidR = 0;
            g_state->payload_algidR = 0;
            g_state->payload_miR = 0;
            g_state->payload_miN = 0;
            g_state->payload_keyidR = 0;
            g_state->dropR = 256;
            g_state->DMRvcR = 0;
        }
    }
}

extern "C" int ambe_hw_toggle(const void *opts, const void *state)
{
    char timestr[16];
    get_time_str(timestr, sizeof(timestr));
    g_auto_reconnect = false;
    g_next_reconnect_ms = 0;
    if (g_ambe_active)
    {
        g_user_disabled = true;
        fprintf(stderr, "\n%s AMBE3003 disabled on %s, switching to MBElib\n",
                timestr, g_port_label);
        fflush(stderr);
        ambe_hw_close();
        return 0;
    }
    g_user_disabled = false;
    fprintf(stderr, "\n%s Probing for AMBE3003...\n", timestr);
    fflush(stderr);
    return ambe_hw_init_internal(opts, state, true);
}

extern "C" void ambe_hw_close(void)
{
    if (g_ambe_active && !g_io_error && ambe_port_is_open(&g_ambe_port))
    {
        if (ambe_port_write_all(&g_ambe_port, PKT_SOFT_RESET, sizeof(PKT_SOFT_RESET)))
        {
            log_ambe_control_pkt("AMBE3003 CLOSE SOFT_RESET", PKT_SOFT_RESET,
                                 sizeof(PKT_SOFT_RESET), NULL, 0, false);
            ambe_sleep_ms(15);
        }
    }
    ambe_port_close(&g_ambe_port);
    g_ambe_active = 0;
    g_channel_rate[0] = AMBE_RATE_NONE;
    g_channel_rate[1] = AMBE_RATE_NONE;
    g_channel_needs_init[0] = false;
    g_channel_needs_init[1] = false;
    g_frame_muted[0] = 0;
    g_frame_muted[1] = 0;
    g_frame_hw_decoded[0] = 0;
    g_frame_hw_decoded[1] = 0;
    reset_rx_agc(0);
    reset_rx_agc(1);
    g_captured_fr_valid = false;
    g_consecutive_errors = 0;
    g_io_error = false;
    g_port_label[0] = '\0';
    g_latency_timer_ms = -1;
}

static void maybe_auto_reconnect(void);

extern "C" int ambe_hw_is_active(void)
{
    return g_ambe_active;
}

static bool is_current_mode_hw_ambe(void)
{
    if (!g_ambe_active)
        return false;

    // Modes that exclusively use non-AMBE codecs (IMBE, ACELP, Codec2, AFSK, analog, .imb/.dmb playback) run in software
    if (g_opts != NULL)
    {
        if (g_opts->frame_tetra == 1 || g_opts->frame_m17 == 1 ||
            g_opts->frame_aprs == 1 || g_opts->analog_only == 1 ||
            g_opts->frame_provoice == 1)
        {
            return false;
        }
        if (g_opts->playfiles == 1 && g_state != NULL &&
            (g_state->mbe_file_type == 0 || g_state->mbe_file_type == 2))
        {
            return false;
        }
        if (g_opts->frame_p25p1 == 1 &&
            g_opts->frame_p25p2 == 0 && g_opts->frame_dmr == 0 &&
            g_opts->frame_dstar == 0 && g_opts->frame_x2tdma == 0 &&
            g_opts->frame_nxdn48 == 0 && g_opts->frame_nxdn96 == 0 &&
            g_opts->frame_dpmr == 0 && g_opts->frame_ysf == 0)
        {
            return false;
        }
    }

    if (g_state != NULL && g_state->carrier == 1)
    {
        int st = g_state->synctype;
        // EDACS / ProVoice
        if (st == 14 || st == 15 || st == 37 || st == 38)
            return false;
        // Active P25 Phase 1 FDMA voice (HDU / LDU1 / LDU2); keep hardware status shown on TSBK CC
        if ((st == 0 || st == 1) &&
            (g_state->dmrburstL == 25 || g_state->dmrburstL == 26 || g_state->dmrburstL == 27))
        {
            return false;
        }
        // YSF Voice Wide Full-Rate (VWFR)
        if ((st == 30 || st == 31) && g_state->ysf_dt == 3)
            return false;
    }

    return true;
}

extern "C" int ambe_hw_is_gain_bypassed(void)
{
    return is_current_mode_hw_ambe() ? 1 : 0;
}

extern "C" float ambe_hw_get_slot_gain_pct(int slot)
{
    if (slot < 0 || slot > 1)
        slot = 0;
    float gain = g_rx_agc[slot].gain;
    uint64_t last_ms = g_rx_agc[slot].last_frame_ms;
    if (last_ms != 0ULL)
    {
        uint64_t now_ms = get_monotonic_ms();
        if (now_ms > last_ms && (now_ms - last_ms) > AMBE_RX_AGC_GAP_MS)
            gain = AMBE_RX_AGC_INIT_GAIN;
    }
    float pct = (gain / AMBE_RX_AGC_MAX_GAIN) * 100.0f;
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    return pct;
}

extern "C" const char *ambe_hw_status_str(void)
{
    if (!g_ambe_active)
    {
        if (g_auto_reconnect)
            maybe_auto_reconnect();
        if (!g_ambe_active)
            return "MBElib";
    }

    if (!is_current_mode_hw_ambe())
        return "MBElib";

    const char *dev = "AMBE3003";
    if (g_latency_timer_ms > 1)
    {
        static char statusBuf[96];
        snprintf(statusBuf, sizeof(statusBuf), "%s][WARNING: LatencyTimer=%dms", dev, g_latency_timer_ms);
        return statusBuf;
    }
    return dev;
}

static bool is_slot_playable(int slot)
{
    if (g_opts == NULL || g_state == NULL)
        return true;

    // Skip hardware I/O when audio output is muted (-o null) and no WAV file is being written
    if (g_opts->audio_out == 0 && g_opts->wav_out_f == NULL && g_opts->wav_out_fR == NULL)
        return false;

    int st = g_state->synctype;
    int tg = (slot == 0) ? g_state->lasttg : g_state->lasttgR;
    if (slot == 0 && (st == 28 || st == 29))
        tg = g_state->nxdn_last_tg;

    bool isHeldTg = (g_state->tg_hold != 0 && tg != 0 && (uint32_t)tg == g_state->tg_hold);

    // Respect TG Hold if set (an explicit TG hold overrides slot off and group block/allow rules)
    if (g_state->tg_hold != 0 && !isHeldTg)
        return false;

    if (!isHeldTg)
    {
        // Respect user slot on/off toggles
        if (slot == 0 && g_opts->slot1_on == 0)
            return false;
        if (slot == 1 && g_opts->slot2_on == 0)
            return false;

        // Respect call-type lockouts (group/private)
        int8_t gi = g_state->gi[slot];
        if (gi == 0 && g_opts->trunk_tune_group_calls == 0)
            return false;
        if (gi == 1 && g_opts->trunk_tune_private_calls == 0)
            return false;
        if ((g_opts->dmr_stereo == 1 || g_opts->dmr_mono == 1) && gi == -1 &&
            (g_opts->trunk_tune_group_calls == 0 || g_opts->trunk_tune_private_calls == 0))
            return false;

        // Respect group block/allow list
        char mode[8] = "";
        if (g_opts->trunk_use_allow_list == 1)
            snprintf(mode, sizeof(mode), "B");
        for (unsigned int i = 0; i < g_state->group_tally; i++)
        {
            if (g_state->group_array[i].groupNumber == (unsigned long)tg)
            {
                snprintf(mode, sizeof(mode), "%s", g_state->group_array[i].groupMode);
                break;
            }
        }
        if (strcmp(mode, "B") == 0)
            return false;
    }

    // Check encryption and scrambling status matching dsd_mbe.c / dsd_audio2.c
    uint8_t alg = (slot == 0) ? g_state->payload_algid : g_state->payload_algidR;
    unsigned long long int rkey = (slot == 0) ? g_state->R : g_state->RR;
    int aesLoaded = g_state->aes_key_loaded[slot];
    bool isEncrypted = false;
    bool hasKey = false;

    if (st == 35 || st == 36) // P25 Phase 2
    {
        // Mute if Phase 2 scrambling parameters (WACN/SYSID/CC) are missing
        if (g_state->p2_wacn == 0 || g_state->p2_sysid == 0 || g_state->p2_cc == 0)
            return false;
        if (alg != 0 && alg != 0x80)
        {
            isEncrypted = true;
            hasKey = ((alg == 0xAA && rkey != 0) ||
                      (alg == 0x81 && g_state->R != 0) ||
                      ((alg == 0x84 || alg == 0x89) && aesLoaded == 1));
            if (g_opts->reverse_mute == 0 && !hasKey && g_opts->unmute_encrypted_p25 == 0)
                return false;
        }
    }
    else if (st == 28 || st == 29) // NXDN
    {
        if (g_state->nxdn_cipher_type != 0)
        {
            isEncrypted = true;
            hasKey = (((g_state->nxdn_cipher_type == 0x01 || g_state->nxdn_cipher_type == 0x02) && g_state->R != 0) ||
                      (g_state->nxdn_cipher_type == 0x03 && g_state->aes_key_loaded[0] == 1));
            if (g_opts->reverse_mute == 0 && !hasKey)
                return false;
        }
    }
    else if (g_opts->dmr_stereo == 1 || g_opts->dmr_mono == 1) // DMR
    {
        if (slot == 0 && g_state->dmr_so == 0x100)
        {
            if (g_state->data_header_valid[0] == 1)
                return false;
            g_state->dmr_so = 0;
            g_state->payload_algid = 0;
            g_state->payload_keyid = 0;
            g_state->payload_mi = 0;
        }
        else if (slot == 1 && g_state->dmr_soR == 0x100)
        {
            if (g_state->data_header_valid[1] == 1)
                return false;
            g_state->dmr_soR = 0;
            g_state->payload_algidR = 0;
            g_state->payload_keyidR = 0;
            g_state->payload_miR = 0;
        }
        alg = (slot == 0) ? g_state->payload_algid : g_state->payload_algidR;
        uint16_t so = (slot == 0) ? g_state->dmr_so : g_state->dmr_soR;
        uint8_t muteEnc = (slot == 0) ? g_opts->dmr_mute_encL : g_opts->dmr_mute_encR;
        unsigned long long int mi = (slot == 0) ? g_state->payload_mi : g_state->payload_miR;
        unsigned long long int miDes = (slot == 0) ? g_state->payload_miP : g_state->payload_miN;

        bool hasStaticKey = (g_state->K != 0 || g_state->K1 != 0 || g_state->vtx_key_loaded == 1 ||
                             g_state->ken_sc == 1 || g_state->any_bp == 1 || g_state->straight_ks == 1 ||
                             g_state->tyt_ap == 1 || g_state->tyt_bp == 1 || g_state->tyt_ep == 1 ||
                             g_state->retevis_ap == 1 || g_state->baofeng_ap == 1 ||
                             g_state->csi_ee == 1 || g_state->rc2_context != NULL ||
                             (g_state->straight_ks == 0x26 && g_state->forced_alg_id == 0x26));
        bool hasDynamicCfg = (rkey != 0 || aesLoaded == 1 ||
                              (g_state->forced_alg_id > 1 && g_state->forced_alg_id != 0x16) ||
                              g_state->keyloader == 1);

        isEncrypted = (((so >> 6) & 1) != 0) || (alg != 0 && alg != 0x80);
        // Late Entry before VLC/PI/EMB LC: mute until link control or MI locks when dynamic cipher is configured
        if (!isEncrypted && (so & 0x8000) == 0 && alg == 0 && mi == 0 &&
            hasDynamicCfg && !hasStaticKey)
        {
            isEncrypted = true;
        }


        if (isEncrypted)
        {
            if (alg == 0)
            {
                hasKey = hasStaticKey;
            }
            else if (alg == 0x02 || alg == 0x21)
            {
                hasKey = (rkey != 0 && mi != 0);
            }
            else if (alg == 0x22)
            {
                hasKey = (rkey != 0 && mi != 0 && miDes != 0);
            }
            else if (alg == 0x24 || alg == 0x25 || (alg >= 0x31 && alg <= 0x3A))
            {
                hasKey = (aesLoaded == 1 && mi != 0);
            }
            else if (alg == 0x26)
            {
                hasKey = (g_state->straight_ks == 0x26);
            }
            else
            {
                hasKey = hasStaticKey;
            }
            bool waitingForMi = false;
            if (alg == 0 && hasDynamicCfg && !hasStaticKey)
                waitingForMi = true;
            else if ((alg == 0x02 || alg == 0x21) && (rkey != 0 || g_state->keyloader == 1) && mi == 0)
                waitingForMi = true;
            else if (alg == 0x22 && (rkey != 0 || g_state->keyloader == 1) && (mi == 0 || miDes == 0))
                waitingForMi = true;
            else if ((alg == 0x24 || alg == 0x25 || (alg >= 0x31 && alg <= 0x3A)) &&
                     (aesLoaded == 1 || g_state->keyloader == 1) && mi == 0)
                waitingForMi = true;

            if (g_opts->reverse_mute == 0 && !hasKey && (muteEnc == 1 || waitingForMi))
                return false;
        }
    }

    if (g_opts->reverse_mute == 1 && (!isEncrypted || hasKey))
        return false;

    return true;
}

extern "C" const char *ambe_hw_slot_status_str(int slot)
{
    if (slot < 0 || slot > 1 || g_opts == NULL || g_state == NULL)
        return "";

    uint64_t now_ms = get_monotonic_ms();
    bool inVoice = false;
    if (g_state->carrier == 1)
    {
        if (g_opts->dmr_stereo == 1)
        {
            uint8_t burst = (slot == 0) ? g_state->dmrburstL : g_state->dmrburstR;
            inVoice = (burst == 16 || burst == 21 || (slot == 0 && (burst == 26 || burst == 27)));
        }
        else if (slot == 0)
        {
            inVoice = (g_call_last_frame_ms[0] != 0 && (now_ms - g_call_last_frame_ms[0] <= 250ULL)) ||
                      (g_state->dmrburstL == 26 || g_state->dmrburstL == 27);
        }
    }

    if (inVoice)
    {
        int st = g_state->synctype;
        int tg = (slot == 0) ? g_state->lasttg : g_state->lasttgR;
        if (slot == 0 && (st == 28 || st == 29))
            tg = g_state->nxdn_last_tg;

        bool isHeldTg = (g_state->tg_hold != 0 && tg != 0 && (uint32_t)tg == g_state->tg_hold);
        if (g_state->tg_hold != 0 && !isHeldTg)
            return "*Muted (TG Hold)";

        if (!isHeldTg)
        {
            if ((slot == 0 && g_opts->slot1_on == 0) || (slot == 1 && g_opts->slot2_on == 0))
                return "";

            int8_t gi = g_state->gi[slot];
            if (gi == 0 && g_opts->trunk_tune_group_calls == 0)
                return "*Muted (Group)";
            if (gi == 1 && g_opts->trunk_tune_private_calls == 0)
                return "*Muted (Private)";

            char mode[8] = "";
            if (g_opts->trunk_use_allow_list == 1)
                snprintf(mode, sizeof(mode), "B");
            for (unsigned int i = 0; i < g_state->group_tally; i++)
            {
                if (g_state->group_array[i].groupNumber == (unsigned long)tg)
                {
                    snprintf(mode, sizeof(mode), "%s", g_state->group_array[i].groupMode);
                    break;
                }
            }
            if (strcmp(mode, "B") == 0)
                return "*Muted (TG)";
        }

        uint8_t alg = (slot == 0) ? g_state->payload_algid : g_state->payload_algidR;
        unsigned long long int rkey = (slot == 0) ? g_state->R : g_state->RR;
        int aesLoaded = g_state->aes_key_loaded[slot];
        bool isEncrypted = false;
        bool hasKey = false;

        if (st == 35 || st == 36) // P25 Phase 2
        {
            if (g_state->p2_wacn == 0 || g_state->p2_sysid == 0 || g_state->p2_cc == 0)
                return "*Muted (No Parms)";
            if (alg != 0 && alg != 0x80)
            {
                isEncrypted = true;
                hasKey = ((alg == 0xAA && rkey != 0) ||
                          (alg == 0x81 && g_state->R != 0) ||
                          ((alg == 0x84 || alg == 0x89) && aesLoaded == 1));
                if (g_opts->reverse_mute == 0 && !hasKey && g_opts->unmute_encrypted_p25 == 0)
                    return "*Muted (ENC)";
            }
        }
        else if (st == 0 || st == 1) // P25 Phase 1
        {
            if (alg != 0 && alg != 0x80)
            {
                isEncrypted = true;
                hasKey = (((alg == 0xAA || alg == 0x81 || alg == 0x9F || alg == 0x83) && g_state->R != 0) ||
                          ((alg == 0x84 || alg == 0x89 || alg == 0x83) && aesLoaded == 1));
                if (g_opts->reverse_mute == 0 && !hasKey && g_opts->unmute_encrypted_p25 == 0)
                    return "*Muted (ENC)";
            }
        }
        else if (st == 28 || st == 29) // NXDN
        {
            if (g_state->nxdn_cipher_type != 0)
            {
                isEncrypted = true;
                hasKey = (((g_state->nxdn_cipher_type == 0x01 || g_state->nxdn_cipher_type == 0x02) && g_state->R != 0) ||
                          (g_state->nxdn_cipher_type == 0x03 && g_state->aes_key_loaded[0] == 1));
                if (g_opts->reverse_mute == 0 && !hasKey)
                    return "*Muted (ENC)";
            }
        }
        else if (g_opts->dmr_stereo == 1 || g_opts->dmr_mono == 1) // DMR
        {
            uint16_t so = (slot == 0) ? g_state->dmr_so : g_state->dmr_soR;
            if (so == 0x100)
            {
                so = 0;
                alg = 0;
            }
            uint8_t muteEnc = (slot == 0) ? g_opts->dmr_mute_encL : g_opts->dmr_mute_encR;
            unsigned long long int mi = (slot == 0) ? g_state->payload_mi : g_state->payload_miR;
            unsigned long long int miDes = (slot == 0) ? g_state->payload_miP : g_state->payload_miN;

            bool hasStaticKey = (g_state->K != 0 || g_state->K1 != 0 || g_state->vtx_key_loaded == 1 ||
                                 g_state->ken_sc == 1 || g_state->any_bp == 1 || g_state->straight_ks == 1 ||
                                 g_state->tyt_ap == 1 || g_state->tyt_bp == 1 || g_state->tyt_ep == 1 ||
                                 g_state->retevis_ap == 1 || g_state->baofeng_ap == 1 ||
                                 g_state->csi_ee == 1 || g_state->rc2_context != NULL ||
                                 (g_state->straight_ks == 0x26 && g_state->forced_alg_id == 0x26));
            bool hasDynamicCfg = (rkey != 0 || aesLoaded == 1 ||
                                  (g_state->forced_alg_id > 1 && g_state->forced_alg_id != 0x16) ||
                                  g_state->keyloader == 1);

            isEncrypted = (((so >> 6) & 1) != 0) || (alg != 0 && alg != 0x80);
            if (!isEncrypted && (so & 0x8000) == 0 && alg == 0 && mi == 0 &&
                hasDynamicCfg && !hasStaticKey)
            {
                isEncrypted = true;
            }


            if (isEncrypted)
            {
                if (alg == 0)
                    hasKey = hasStaticKey;
                else if (alg == 0x02 || alg == 0x21)
                    hasKey = (rkey != 0 && mi != 0);
                else if (alg == 0x22)
                    hasKey = (rkey != 0 && mi != 0 && miDes != 0);
                else if (alg == 0x24 || alg == 0x25 || (alg >= 0x31 && alg <= 0x3A))
                    hasKey = (aesLoaded == 1 && mi != 0);
                else if (alg == 0x26)
                    hasKey = (g_state->straight_ks == 0x26);
                else
                    hasKey = hasStaticKey;

                bool waitingForMi = false;
                if (alg == 0 && hasDynamicCfg && !hasStaticKey)
                    waitingForMi = true;
                else if ((alg == 0x02 || alg == 0x21) && (rkey != 0 || g_state->keyloader == 1) && mi == 0)
                    waitingForMi = true;
                else if (alg == 0x22 && (rkey != 0 || g_state->keyloader == 1) && (mi == 0 || miDes == 0))
                    waitingForMi = true;
                else if ((alg == 0x24 || alg == 0x25 || (alg >= 0x31 && alg <= 0x3A)) &&
                         (aesLoaded == 1 || g_state->keyloader == 1) && mi == 0)
                    waitingForMi = true;

                if (g_opts->reverse_mute == 0 && !hasKey && !waitingForMi && muteEnc == 1)
                {
                    return "*Muted (ENC)";
                }
            }
        }

        if (g_opts->reverse_mute == 1 && (!isEncrypted || hasKey))
            return "*Muted (Rev)";
    }

    return "";
}

extern "C" int ambe_hw_was_frame_muted(int slot)
{
    if (slot < 0 || slot > 1)
        return 0;
    if (g_state != NULL)
    {
        int st = g_state->synctype;
        // IMBE modes (P25p1, ProVoice, YSF VWFR) and .imb/.dmb playback never go through AMBE hardware
        if (st == 0 || st == 1 || st == 14 || st == 15 || st == 37 || st == 38 ||
            ((st == 30 || st == 31) && g_state->ysf_dt == 3) ||
            (g_opts != NULL && g_opts->playfiles == 1 &&
             (g_state->mbe_file_type == 0 || g_state->mbe_file_type == 2)))
        {
            return 0;
        }
    }
    return g_frame_muted[slot];
}

extern "C" int ambe_hw_is_slot_hw_decoded(int slot)
{
    if (!g_ambe_active || slot < 0 || slot > 1)
        return 0;
    if (g_state != NULL)
    {
        int st = g_state->synctype;
        // IMBE modes (P25p1, ProVoice, YSF VWFR) and .imb/.dmb playback never go through AMBE hardware
        if (st == 0 || st == 1 || st == 14 || st == 15 || st == 37 || st == 38 ||
            ((st == 30 || st == 31) && g_state->ysf_dt == 3) ||
            (g_opts != NULL && g_opts->playfiles == 1 &&
             (g_state->mbe_file_type == 0 || g_state->mbe_file_type == 2)))
        {
            return 0;
        }
    }
    return g_frame_hw_decoded[slot];
}

static void fill_err_str(char *err_str, const int *errs2)
{
    if (err_str != NULL)
    {
        int n = (errs2 != NULL) ? *errs2 : 0;
        if (n < 0) n = 0;
        if (n > 63) n = 63;
        for (int i = 0; i < n; i++)
            err_str[i] = '=';
        err_str[n] = '\0';
    }
}

static void apply_rx_agc_and_limiter(int slot, float *aout_buf, const short audioFrame[160])
{
    if (slot < 0 || slot > 1)
    {
        for (int i = 0; i < 160; i++)
            aout_buf[i] = (float)audioFrame[i];
        return;
    }

    AmbeRxAgcState *st = &g_rx_agc[slot];
    uint64_t now_ms = get_monotonic_ms();
    if (st->last_frame_ms != 0ULL && now_ms > st->last_frame_ms &&
        (now_ms - st->last_frame_ms) > AMBE_RX_AGC_GAP_MS)
    {
        reset_rx_agc(slot);
    }
    st->last_frame_ms = now_ms;

    float raw[160];
    float frame_peak = 0.0f;
    for (int i = 0; i < 160; i++)
    {
        float x = (float)audioFrame[i] / 32768.0f;
        raw[i] = x;
        float ax = fabsf(x);
        if (ax > frame_peak)
            frame_peak = ax;
    }

    float prev_gain = st->gain;
    float next_gain = prev_gain;
    // Instant 20ms lookahead peak ceiling so hot talkers and alert tones never clip,
    // with 300ms hold + gentle +3 dB/s recovery so one-off PTT pops don't pin the whole call down.
    if (frame_peak > 0.0f && (frame_peak * prev_gain) > AMBE_RX_AGC_PEAK_CEIL)
    {
        float pk_cap = AMBE_RX_AGC_PEAK_CEIL / frame_peak;
        if (pk_cap < next_gain)
            next_gain = pk_cap;
        st->hold_frames = AMBE_RX_AGC_HOLD_FRAMES;
    }
    else if (frame_peak * prev_gain >= AMBE_RX_AGC_HOLD_THRESH)
    {
        st->hold_frames = AMBE_RX_AGC_HOLD_FRAMES;
    }
    else if (prev_gain < AMBE_RX_AGC_MAX_GAIN)
    {
        if (st->hold_frames > 0)
        {
            st->hold_frames--;
        }
        else
        {
            next_gain = prev_gain * AMBE_RX_AGC_RELEASE_RATE;
            if (frame_peak > 0.0f && (frame_peak * next_gain) > AMBE_RX_AGC_PEAK_CEIL)
                next_gain = AMBE_RX_AGC_PEAK_CEIL / frame_peak;
        }
    }
    if (next_gain < AMBE_RX_AGC_MIN_GAIN)
        next_gain = AMBE_RX_AGC_MIN_GAIN;
    if (next_gain > AMBE_RX_AGC_MAX_GAIN)
        next_gain = AMBE_RX_AGC_MAX_GAIN;
    st->gain = next_gain;

    int ramp_len = (next_gain < prev_gain) ? 16 : ((next_gain > prev_gain) ? 160 : 0);
    for (int i = 0; i < 160; i++)
    {
        float g = next_gain;
        if (ramp_len > 0 && i < ramp_len)
        {
            float t = (float)(i + 1) / (float)ramp_len;
            g = prev_gain + (next_gain - prev_gain) * t;
        }
        float s = raw[i] * g;
        float abs_s = fabsf(s);
        if (abs_s > AMBE_RX_AGC_KNEE)
        {
            float limited = AMBE_RX_AGC_KNEE +
                (1.0f - AMBE_RX_AGC_KNEE) * tanhf((abs_s - AMBE_RX_AGC_KNEE) / (1.0f - AMBE_RX_AGC_KNEE));
            s = (s >= 0.0f) ? limited : -limited;
        }
        float pcm = s * 32768.0f;
        if (pcm > 32767.0f)
            pcm = 32767.0f;
        else if (pcm < -32768.0f)
            pcm = -32768.0f;
        aout_buf[i] = pcm;
    }
}

static void finish_hardware_frame(int slot, float *aout_buf, const short audioFrame[160], const int *errs2, char *err_str)
{
    g_consecutive_errors = 0;
    if (slot >= 0 && slot <= 1)
        g_frame_hw_decoded[slot] = 1;
    apply_rx_agc_and_limiter(slot, aout_buf, audioFrame);
    fill_err_str(err_str, errs2);
}

static void ensure_decoder_initialized(int slot)
{
    if (slot < 0 || slot > 1)
        return;

    bool needsInit = g_channel_needs_init[slot];
    g_channel_needs_init[slot] = false;
    if (!needsInit)
        return;

    unsigned char resp[64];
    memset(resp, 0, sizeof(resp));
    int rlen = -1;
    unsigned char pkt[7];
    build_ambe3003_init_pkt(pkt, (unsigned char)slot, 0x02U);

    if (ambe_port_is_open(&g_ambe_port) && ambe_port_write_all(&g_ambe_port, pkt, sizeof(pkt)))
    {
        rlen = ambe_read_packet(&g_ambe_port, resp, sizeof(resp), AMBE_TYPE_CONTROL, 50);
        char tag[64];
        snprintf(tag, sizeof(tag), "AMBE3003 [S%d] INIT_DEC", slot + 1);
        log_ambe_control_pkt(tag, pkt, sizeof(pkt), resp, rlen, true);
    }
}

static void recover_hardware_device(void)
{
    int savedRate0 = (g_channel_rate[0] != AMBE_RATE_NONE) ? g_channel_rate[0] : AMBE_RATE_3600X2450;
    int savedRate1 = (g_channel_rate[1] != AMBE_RATE_NONE) ? g_channel_rate[1] : AMBE_RATE_3600X2450;
    unsigned char resp[512];

    if (!ambe_port_is_open(&g_ambe_port))
        return;

    ambe_port_hw_reset_uart(&g_ambe_port);
    memset(resp, 0, sizeof(resp));
    int rlen = ambe_read_packet(&g_ambe_port, resp, sizeof(resp), AMBE_TYPE_CONTROL, 150);
    log_ambe_control_pkt("AMBE3003 RECOVER HW_RESET READY", NULL, 0U, resp, rlen, true);

    if (rlen < 5 || resp[3] != AMBE_TYPE_CONTROL || resp[4] != AMBE_CONTROL_READY)
    {
        unsigned char flushZeros[350];
        memset(flushZeros, 0, sizeof(flushZeros));
        ambe_port_write_all(&g_ambe_port, flushZeros, sizeof(flushZeros));
        if (ambe_port_write_all(&g_ambe_port, PKT_SOFT_RESET_PAR, sizeof(PKT_SOFT_RESET_PAR)))
        {
            memset(resp, 0, sizeof(resp));
            rlen = ambe_read_packet(&g_ambe_port, resp, sizeof(resp), AMBE_TYPE_CONTROL, 150);
            log_ambe_control_pkt("AMBE3003 RECOVER SOFT_RESET", PKT_SOFT_RESET_PAR,
                                 sizeof(PKT_SOFT_RESET_PAR), resp, rlen, true);
        }
    }

    ambe_sleep_ms(50);
    ambe_port_purge(&g_ambe_port, true);

    disable_ambe3003_parity(&g_ambe_port, true);

    g_channel_rate[0] = AMBE_RATE_NONE;
    g_channel_rate[1] = AMBE_RATE_NONE;
    g_channel_needs_init[0] = true;
    g_channel_needs_init[1] = true;
    ensure_channel_rate(0, savedRate0);
    ensure_channel_rate(1, savedRate1);
}

static void handle_hardware_error(void)
{
    g_consecutive_errors++;
    bool statusOk = ambe_port_comm_ok(&g_ambe_port);
    bool fatal = (!statusOk || g_io_error);

    // If the serial interface is still connected, attempt an un-wedge reset on the 5th consecutive timeout
    if (!fatal && g_consecutive_errors == 5)
    {
        recover_hardware_device();
    }

    if (fatal || g_consecutive_errors >= 25)
    {
        char timestr[16];
        get_time_str(timestr, sizeof(timestr));
        fprintf(stderr, "\n%s AMBE3003 connection lost on %s, falling back to MBElib\n",
                timestr, g_port_label);
        fflush(stderr);
        g_io_error = true; // Skip soft-reset write during close
        ambe_hw_close();
        if (g_last_dev_path[0] != '\0')
        {
            g_auto_reconnect = true;
            g_next_reconnect_ms = get_monotonic_ms() + AMBE_RECONNECT_INTERVAL_MS;
        }
    }
}

static void maybe_auto_reconnect(void)
{
    if (g_ambe_active || !g_auto_reconnect || g_last_dev_path[0] == '\0')
        return;

    uint64_t now_ms = get_monotonic_ms();
    if (now_ms < g_next_reconnect_ms)
        return;
    g_next_reconnect_ms = now_ms + AMBE_RECONNECT_INTERVAL_MS;

#if defined(_WIN32) || defined(__CYGWIN__)
    if (g_last_port_label[0] != '\0' && strncmp(g_last_port_label, "\\\\.\\", 4) != 0)
    {
        char ntTarget[256] = {0};
        if (::QueryDosDeviceA(g_last_port_label, ntTarget, sizeof(ntTarget)) == 0)
            return;
    }
    if (probe_ambe3003_port(g_last_dev_path, g_last_port_label))
    {
        g_auto_reconnect = false;
    }
#else
    if (::access(g_last_dev_path, R_OK | W_OK) != 0)
        return;
    if (probe_ambe3003_port(g_last_dev_path, g_last_dev_path))
    {
        g_auto_reconnect = false;
    }
#endif
}

static void pack_ambe3600x2450_frame(unsigned char mbeFrame[9], const char ambe_fr[4][24])
{
    memset(mbeFrame, 0, 9);
    for (int i = 0; i < 36; i++)
    {
        unsigned char b1 = (unsigned char)(ambe_fr[DMR_RW[i]][DMR_RX[i]] & 1);
        unsigned char b0 = (unsigned char)(ambe_fr[DMR_RY[i]][DMR_RZ[i]] & 1);
        unsigned char dibit = (unsigned char)((b1 << 1) | b0);
        mbeFrame[i >> 2] |= (unsigned char)(dibit << (6 - 2 * (i & 3)));
    }
}

static void encode_ambe3600x2450_from_d(unsigned char mbeFrame[9], const char ambe_d[49], int errs, int errs2)
{
    char fr[4][24];
    memset(fr, 0, sizeof(fr));

    // C0: 12 voice bits (ambe_d[0..11] at fr[0][23..12]) + 11 Golay(23,12) parity bits (fr[0][11..1]) + overall even parity (fr[0][0])
    uint16_t parity0 = 0;
    for (int i = 0; i < 12; i++)
    {
        char bit = (char)(ambe_d[i] & 1);
        fr[0][23 - i] = bit;
        if (bit)
            parity0 ^= GOLAY_GEN[i];
    }
    for (int b = 0; b < 11; b++)
    {
        fr[0][b + 1] = (char)((parity0 >> b) & 1);
    }
    int sum0 = 0;
    for (int i = 1; i < 24; i++)
    {
        sum0 ^= (fr[0][i] & 1);
    }
    fr[0][0] = (char)sum0;

    // C1: 12 voice bits (ambe_d[12..23] at fr[1][22..11]) + 11 Golay(23,12) parity bits (fr[1][10..0])
    uint16_t parity1 = 0;
    for (int i = 0; i < 12; i++)
    {
        char bit = (char)(ambe_d[12 + i] & 1);
        fr[1][22 - i] = bit;
        if (bit)
            parity1 ^= GOLAY_GEN[i];
    }
    for (int b = 0; b < 11; b++)
    {
        fr[1][b] = (char)((parity1 >> b) & 1);
    }

    // C2: 11 uncoded voice bits (ambe_d[24..34] at fr[2][10..0])
    for (int i = 0; i < 11; i++)
    {
        fr[2][10 - i] = (char)(ambe_d[24 + i] & 1);
    }

    // C3: 14 uncoded voice bits (ambe_d[35..48] at fr[3][13..0])
    for (int i = 0; i < 14; i++)
    {
        fr[3][13 - i] = (char)(ambe_d[35 + i] & 1);
    }

    // Inject over-the-air error counts into C0 and C1 parity bits so the hardware Golay decoder
    // corrects the parity flips without altering the decrypted 49 voice bits while registering
    // the exact RF bit-error counts (E0, E1) for native DVSI error mitigation / frame repeat / muting.
    int e0 = (errs > 0) ? errs : 0;
    int e1 = (errs2 > e0) ? (errs2 - e0) : 0;

    int flip0 = (e0 > 3) ? 3 : e0;
    for (int k = 0; k < flip0; k++)
    {
        fr[0][1 + k] ^= 1;
    }
    if (e0 >= 4)
    {
        // Flip the 24th overall parity bit as well to signal a 4-error uncorrectable C0 condition
        fr[0][0] ^= 1;
    }

    int flip1 = (e1 > 3) ? 3 : e1;
    for (int k = 0; k < flip1; k++)
    {
        fr[1][k] ^= 1;
    }

    // Modulate C1 with the PRNG seeded from the 12 voice bits of C0 (involution)
    mbe_demodulateAmbe3600x2450Data(fr);

    pack_ambe3600x2450_frame(mbeFrame, fr);
}

static bool is_unmodified_ambe_d(const char ambe_d[49], const char ref_d[49])
{
    for (int i = 0; i < 49; i++)
    {
        if ((ambe_d[i] & 1) != (ref_d[i] & 1))
            return false;
    }
    return true;
}

extern "C" int ambe_hw_eccAmbe3600x2450C0(char ambe_fr[4][24])
{
    memcpy(g_captured_ambe_fr, ambe_fr, sizeof(g_captured_ambe_fr));
    g_captured_fr_valid = false;
    int errs = mbe_eccAmbe3600x2450C0(ambe_fr);

    // mbelib's mbe_golay2312 only counts bit errors in the 12 data bits (fr[0][23..12]) and ignores
    // both the 11 Golay parity bits (fr[0][11..1]) and the 24th Extended Golay parity bit (fr[0][0]).
    // Compute the full Extended Golay(24,12) error count (0..4, including 4-bit uncorrectable C0 detection).
    uint16_t parity0 = 0;
    int w0 = 0;
    for (int i = 0; i < 12; i++)
    {
        char bit = (char)(ambe_fr[0][23 - i] & 1);
        if (bit)
            parity0 ^= GOLAY_GEN[i];
        if (bit != (g_captured_ambe_fr[0][23 - i] & 1))
            w0++;
    }
    for (int b = 0; b < 11; b++)
    {
        char pbit = (char)((parity0 >> b) & 1);
        if (pbit != (g_captured_ambe_fr[0][b + 1] & 1))
            w0++;
    }
    int p24 = 0;
    for (int i = 0; i < 24; i++)
    {
        p24 ^= (g_captured_ambe_fr[0][i] & 1);
    }
    g_captured_e0 = w0 + (p24 ^ (w0 & 1));
    if (errs > g_captured_e0)
        g_captured_e0 = errs;

    return g_captured_e0;
}

extern "C" int ambe_hw_eccAmbe3600x2450Data(char ambe_fr[4][24], char *ambe_d)
{
    char c1_before[23];
    memcpy(c1_before, ambe_fr[1], 23);

    int errs = mbe_eccAmbe3600x2450Data(ambe_fr, ambe_d);
    if (ambe_d != NULL)
    {
        memcpy(g_captured_ambe_d, ambe_d, 49);

        // Compute the full 23-bit Golay(23,12) error count (0..3) on PRNG-demodulated C1
        // including parity bit flips (fr[1][10..0]) that mbelib's mbe_golay2312 does not count.
        uint16_t parity1 = 0;
        int w1 = 0;
        for (int i = 0; i < 12; i++)
        {
            char bit = (char)(ambe_d[12 + i] & 1);
            if (bit)
                parity1 ^= GOLAY_GEN[i];
            if (bit != (c1_before[22 - i] & 1))
                w1++;
        }
        for (int b = 0; b < 11; b++)
        {
            char pbit = (char)((parity1 >> b) & 1);
            if (pbit != (c1_before[b] & 1))
                w1++;
        }
        g_captured_e1 = w1;
        if (errs > g_captured_e1)
            g_captured_e1 = errs;
        g_captured_fr_valid = true;
        return g_captured_e1;
    }
    return errs;
}

extern "C" void ambe_hw_processAmbe2450Dataf(float *aout_buf, int *errs, int *errs2, char *err_str,
                                             char ambe_d[49], mbe_parms *cur_mp, mbe_parms *prev_mp,
                                             mbe_parms *prev_mp_enhanced, int uvquality)
{
    bool hasCapturedFr = g_captured_fr_valid;
    g_captured_fr_valid = false;

    if (!g_ambe_active && g_auto_reconnect)
        maybe_auto_reconnect();

    int slot = (cur_mp != NULL && cur_mp == g_slot2_mp) ? 1 : 0;
    g_frame_hw_decoded[slot] = 0;

    int in_e0 = (errs != NULL) ? *errs : 0;
    int in_e2 = (errs2 != NULL) ? *errs2 : 0;
    if (hasCapturedFr)
    {
        int mbe_e1 = (in_e2 > in_e0) ? (in_e2 - in_e0) : 0;
        int e0 = (g_captured_e0 > in_e0) ? g_captured_e0 : in_e0;
        int e1 = (g_captured_e1 > mbe_e1) ? g_captured_e1 : mbe_e1;
        in_e0 = e0;
        in_e2 = e0 + e1;
        if (errs != NULL)
            *errs = in_e0;
        if (errs2 != NULL)
            *errs2 = in_e2;
        ambe_hw_record_ber(slot, in_e2, 47);
    }
    else
    {
        ambe_hw_record_ber(slot, in_e2, 47);
    }

    g_frame_muted[slot] = 0;

    if (!is_slot_playable(slot))
    {
        if (g_ambe_active && is_payload_logging())
        {
            const char *reason = ambe_hw_slot_status_str(slot);
            if (reason == NULL || reason[0] == '\0')
                reason = "unplayable";
            char line[128];
            snprintf(line, sizeof(line), "%s [S%d] MUTE/SKIP (%s)", ambe_dev_name(), slot + 1, reason);
            print_ambe_payload_line(true, line);
        }
        g_channel_needs_init[slot] = true;
        g_frame_muted[slot] = 1;
        reset_rx_agc(slot);
        memset(aout_buf, 0, 160 * sizeof(float));
        if (g_state != NULL)
        {
            if (slot == 0)
            {
                memset(g_state->s_l, 0, sizeof(g_state->s_l));
                memset(g_state->s_lu, 0, sizeof(g_state->s_lu));
                memset(g_state->f_l, 0, sizeof(g_state->f_l));
            }
            else
            {
                memset(g_state->s_r, 0, sizeof(g_state->s_r));
                memset(g_state->s_ru, 0, sizeof(g_state->s_ru));
                memset(g_state->f_r, 0, sizeof(g_state->f_r));
            }
        }
        if (cur_mp != NULL && prev_mp != NULL && prev_mp_enhanced != NULL)
            mbe_initMbeParms(cur_mp, prev_mp, prev_mp_enhanced);
        fill_err_str(err_str, errs2);
        return;
    }

    // Detect DMR RC4 frames where dsd_mbe.c skipped rc4_voice_decrypt because state->errs >= 3,
    // leaving ambe_d unmodified as undecrypted ciphertext (intended to repeat/mute rather than play raw ciphertext).
    bool rc4SkippedDecrypt = false;
    if (hasCapturedFr && in_e0 >= 3 && g_state != NULL && !is_silent_ambe_d(ambe_d))
    {
        if (slot == 0 && g_state->payload_algid == 0x21 && g_state->R != 0 && g_state->payload_mi != 0)
            rc4SkippedDecrypt = true;
        else if (slot == 1 && g_state->payload_algidR == 0x21 && g_state->RR != 0 && g_state->payload_miR != 0)
            rc4SkippedDecrypt = true;
    }

    if (g_ambe_active)
    {

        unsigned char mbeFrame[9];
        const char *modeTag = "D49";
        int frame_e0 = 0;
        int frame_e1 = 0;
        if (hasCapturedFr && !rc4SkippedDecrypt && is_unmodified_ambe_d(ambe_d, g_captured_ambe_d))
        {
            // Unencrypted 3600x2450 voice: send the raw 72-bit over-the-air frame directly to hardware
            int mbe_e1 = (in_e2 > in_e0) ? (in_e2 - in_e0) : 0;
            frame_e0 = (g_captured_e0 > in_e0) ? g_captured_e0 : in_e0;
            frame_e1 = (g_captured_e1 > mbe_e1) ? g_captured_e1 : mbe_e1;
            modeTag = "RAW72";
            pack_ambe3600x2450_frame(mbeFrame, g_captured_ambe_fr);
        }
        else if (rc4SkippedDecrypt)
        {
            // Undecrypted high-BER RC4 frame: inject uncorrectable C0+C1 errors (e0=4, e1=3) so hardware repeats/mutes
            frame_e0 = 4;
            frame_e1 = 3;
            modeTag = "RC4-MUTE";
            encode_ambe3600x2450_from_d(mbeFrame, ambe_d, 4, 7);
        }
        else if (hasCapturedFr)
        {
            // Decrypted live 3600x2450 voice: use full Extended Golay(24,12) C0 (0..4) and Golay(23,12) C1 (0..3) error counts
            int mbe_e1 = (in_e2 > in_e0) ? (in_e2 - in_e0) : 0;
            int e0 = (g_captured_e0 > in_e0) ? g_captured_e0 : in_e0;
            int e1 = (g_captured_e1 > mbe_e1) ? g_captured_e1 : mbe_e1;
            frame_e0 = e0;
            frame_e1 = e1;
            modeTag = "DEC72";
            encode_ambe3600x2450_from_d(mbeFrame, ambe_d, e0, e0 + e1);
        }
        else
        {
            // 49-bit-only source (.amb playback or YSF V/D Mode 2):
            // Note that readAmbe2450Data (.amb) sets errs = errs2 (single combined error byte).
            int e0 = in_e0;
            int e1 = (in_e2 > in_e0) ? (in_e2 - in_e0) : 0;
            if (in_e0 == in_e2 && in_e2 > 0)
            {
                e1 = (in_e2 > 3) ? 3 : in_e2;
                e0 = in_e2 - e1;
            }
            frame_e0 = e0;
            frame_e1 = e1;
            modeTag = "D49";
            encode_ambe3600x2450_from_d(mbeFrame, ambe_d, e0, e0 + e1);
        }

        short audioFrame[160];
        memset(audioFrame, 0, sizeof(audioFrame));
        bool ok = false;

        // AMBE3003: Timeslot 1 (slot 0) -> 0x40, Timeslot 2 (slot 1) -> 0x41
        if (ensure_channel_rate(slot, AMBE_RATE_3600X2450))
        {
            ensure_decoder_initialized(slot);
            ok = decode_ambe_frame(audioFrame, mbeFrame, 72U, 9U, slot, modeTag, frame_e0, frame_e1);
        }

        if (ok)
        {
            finish_hardware_frame(slot, aout_buf, audioFrame, errs2, err_str);
            return;
        }
        else
        {
            handle_hardware_error();
        }
    }

    if (rc4SkippedDecrypt)
    {
        int mute_e0 = 4;
        int mute_e2 = 7;
        mbe_processAmbe2450Dataf(aout_buf, &mute_e0, &mute_e2, err_str, ambe_d, cur_mp, prev_mp, prev_mp_enhanced, uvquality);
        return;
    }
    mbe_processAmbe2450Dataf(aout_buf, errs, errs2, err_str, ambe_d, cur_mp, prev_mp, prev_mp_enhanced, uvquality);
}

extern "C" void ambe_hw_processAmbe3600x2400Framef(float *aout_buf, int *errs, int *errs2, char *err_str,
                                                   char ambe_fr[4][24], char ambe_d[49], mbe_parms *cur_mp,
                                                   mbe_parms *prev_mp, mbe_parms *prev_mp_enhanced, int uvquality)
{
    if (!g_ambe_active && g_auto_reconnect)
        maybe_auto_reconnect();

    int slot = (cur_mp != NULL && cur_mp == g_slot2_mp) ? 1 : 0;
    g_frame_hw_decoded[slot] = 0;
    g_frame_muted[slot] = 0;

    if (!is_slot_playable(slot))
    {
        if (g_ambe_active && is_payload_logging())
        {
            const char *reason = ambe_hw_slot_status_str(slot);
            if (reason == NULL || reason[0] == '\0')
                reason = "unplayable";
            char line[128];
            snprintf(line, sizeof(line), "%s [S%d] MUTE/SKIP (%s)", ambe_dev_name(), slot + 1, reason);
            print_ambe_payload_line(true, line);
        }
        g_channel_needs_init[slot] = true;
        g_frame_muted[slot] = 1;
        reset_rx_agc(slot);
        *errs = mbe_eccAmbe3600x2400C0(ambe_fr);
        *errs2 = *errs;
        mbe_demodulateAmbe3600x2400Data(ambe_fr);
        *errs2 += mbe_eccAmbe3600x2400Data(ambe_fr, ambe_d);
        ambe_hw_record_ber(slot, *errs2, 48);
        memset(aout_buf, 0, 160 * sizeof(float));
        fill_err_str(err_str, errs2);
        return;
    }

    if (g_ambe_active)
    {
        // Reconstruct 72-bit (9-byte) D-STAR air frame before mbelib demodulates ambe_fr in-place
        unsigned char dstarFrame[9];
        memset(dstarFrame, 0, sizeof(dstarFrame));
        for (int i = 0; i < 72; i++)
        {
            unsigned char bit = (unsigned char)(ambe_fr[DSTAR_DW[i]][DSTAR_DX[i]] & 1);
            dstarFrame[i >> 3] |= (unsigned char)(bit << (i & 7));
        }

        // Populate errs, errs2, and ambe_d via mbelib ECC so error bars and payload logging continue to work
        *errs = mbe_eccAmbe3600x2400C0(ambe_fr);
        *errs2 = *errs;
        mbe_demodulateAmbe3600x2400Data(ambe_fr);
        *errs2 += mbe_eccAmbe3600x2400Data(ambe_fr, ambe_d);
        ambe_hw_record_ber(slot, *errs2, 48);

        short audioFrame[160];
        memset(audioFrame, 0, sizeof(audioFrame));
        bool ok = false;

        if (ensure_channel_rate(slot, AMBE_RATE_3600X2400))
        {
            ensure_decoder_initialized(slot);
            int dstar_e1 = (*errs2 > *errs) ? (*errs2 - *errs) : 0;
            ok = decode_ambe_frame(audioFrame, dstarFrame, 72U, 9U, slot, "DSTAR72", *errs, dstar_e1);
        }

        if (ok)
        {
            finish_hardware_frame(slot, aout_buf, audioFrame, errs2, err_str);
            return;
        }
        else
        {
            handle_hardware_error();
        }

        mbe_processAmbe2400Dataf(aout_buf, errs, errs2, err_str, ambe_d, cur_mp, prev_mp, prev_mp_enhanced, uvquality);
        return;
    }

    mbe_processAmbe3600x2400Framef(aout_buf, errs, errs2, err_str, ambe_fr, ambe_d, cur_mp, prev_mp, prev_mp_enhanced, uvquality);
    ambe_hw_record_ber(slot, *errs2, 48);
}

extern "C" void ambe_hw_initMbeParms(mbe_parms *cur_mp, mbe_parms *prev_mp, mbe_parms *prev_mp_enhanced)
{
    mbe_initMbeParms(cur_mp, prev_mp, prev_mp_enhanced);
    int slot = (cur_mp != NULL && cur_mp == g_slot2_mp) ? 1 : 0;
    ambe_hw_reset_slot(slot);
    if (slot == 1 || (g_opts != NULL && g_opts->playfiles == 1))
        ambe_hw_release_lock();
}

extern "C" int ambe_hw_eccImbe7200x4400Data(char imbe_fr[8][23], char *imbe_d)
{
    g_frame_hw_decoded[0] = 0;
    g_frame_muted[0] = 0;
    int errs2 = mbe_eccImbe7200x4400Data(imbe_fr, imbe_d);
    int total_errs = (g_state != NULL) ? (g_state->errs + errs2) : errs2;
    ambe_hw_record_ber(0, total_errs, 115);
    return errs2;
}

extern "C" void ambe_hw_processAmbe3600x2450Framef(float *aout_buf, int *errs, int *errs2, char *err_str,
                                                   char ambe_fr[4][24], char ambe_d[49], mbe_parms *cur_mp,
                                                   mbe_parms *prev_mp, mbe_parms *prev_mp_enhanced, int uvquality)
{
    *errs = ambe_hw_eccAmbe3600x2450C0(ambe_fr);
    *errs2 = *errs;
    mbe_demodulateAmbe3600x2450Data(ambe_fr);
    *errs2 += ambe_hw_eccAmbe3600x2450Data(ambe_fr, ambe_d);
    ambe_hw_processAmbe2450Dataf(aout_buf, errs, errs2, err_str, ambe_d, cur_mp, prev_mp, prev_mp_enhanced, uvquality);
}
