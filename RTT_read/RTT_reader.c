#include <stdio.h>
#include <windows.h>

#ifndef JLINK_DLL_PATH
#define JLINK_DLL_PATH "JLink_x64.dll"
#endif

#define JLINK_TIF_SWD 1
#define JLINK_SPEED_KHZ 8000
#define JLINK_DEVICE "nRF54L15_M33"
#define JLINK_RTTERMINAL_CMD_START 0
#define JLINK_RTTERMINAL_CMD_STOP 1
#define RTT_START_ATTEMPTS 100
#define RTT_START_RETRY_DELAY_MS 10

typedef const char *(__cdecl *JLINKARM_OpenFunc)(void);
typedef void(__cdecl *JLINKARM_CloseFunc)(void);
typedef int(__cdecl *JLINKARM_ConnectFunc)(void);
typedef int(__cdecl *JLINKARM_ExecCommandFunc)(const char *pCommand, char *pBuffer, int BufferSize);
typedef void(__cdecl *JLINKARM_SetSpeedFunc)(int Speed);
typedef int(__cdecl *JLINKARM_TIF_SelectFunc)(int Interface);
typedef int(__cdecl *JLINK_RTTERMINAL_ControlFunc)(int Cmd, unsigned CtrlBlockAddr);
typedef int(__cdecl *JLINK_RTTERMINAL_ReadFunc)(unsigned BufferIndex, void *pBuffer, unsigned BufferSize);

typedef struct RTTReaderJLink {
    HMODULE dll;
    int is_open;
    int rtt_started;
    JLINKARM_OpenFunc open;
    JLINKARM_CloseFunc close;
    JLINKARM_ConnectFunc connect;
    JLINKARM_ExecCommandFunc exec_command;
    JLINKARM_SetSpeedFunc set_speed;
    JLINKARM_TIF_SelectFunc tif_select;
    JLINK_RTTERMINAL_ControlFunc rtt_control;
    JLINK_RTTERMINAL_ReadFunc rtt_read;
} RTTReaderJLink;

static volatile LONG g_stop_requested = 0;

static FARPROC load_symbol(HMODULE dll, const char *name)
{
    FARPROC symbol = GetProcAddress(dll, name);

    if (!symbol)
    {
        fprintf(stderr, "Failed to load %s from %s\n", name, JLINK_DLL_PATH);
    }

    return symbol;
}

static int load_jlink(RTTReaderJLink *jlink)
{
    jlink->dll = LoadLibraryA(JLINK_DLL_PATH);
    if (!jlink->dll)
    {
        fprintf(stderr, "Failed to load %s (error %lu)\n", JLINK_DLL_PATH, GetLastError());
        return 1;
    }

    jlink->open = (JLINKARM_OpenFunc)load_symbol(jlink->dll, "JLINKARM_Open");
    jlink->close = (JLINKARM_CloseFunc)load_symbol(jlink->dll, "JLINKARM_Close");
    jlink->connect = (JLINKARM_ConnectFunc)load_symbol(jlink->dll, "JLINKARM_Connect");
    jlink->exec_command = (JLINKARM_ExecCommandFunc)load_symbol(jlink->dll, "JLINKARM_ExecCommand");
    jlink->set_speed = (JLINKARM_SetSpeedFunc)load_symbol(jlink->dll, "JLINKARM_SetSpeed");
    jlink->tif_select = (JLINKARM_TIF_SelectFunc)load_symbol(jlink->dll, "JLINKARM_TIF_Select");
    jlink->rtt_control = (JLINK_RTTERMINAL_ControlFunc)load_symbol(jlink->dll, "JLINK_RTTERMINAL_Control");
    jlink->rtt_read = (JLINK_RTTERMINAL_ReadFunc)load_symbol(jlink->dll, "JLINK_RTTERMINAL_Read");

    if (!jlink->open || !jlink->close || !jlink->connect || !jlink->exec_command ||
        !jlink->set_speed || !jlink->tif_select || !jlink->rtt_control || !jlink->rtt_read)
    {
        FreeLibrary(jlink->dll);
        jlink->dll = NULL;
        return 1;
    }

    return 0;
}

static int configure_and_connect(RTTReaderJLink *jlink)
{
    const char *open_error;
    char command[64];
    char error_buf[256];

    open_error = jlink->open();
    if (open_error)
    {
        fprintf(stderr, "Failed to open J-Link: %s\n", open_error);
        return 1;
    }
    jlink->is_open = 1;

    snprintf(command, sizeof(command), "device = %s", JLINK_DEVICE);
    error_buf[0] = '\0';
    if (jlink->exec_command(command, error_buf, sizeof(error_buf)) < 0)
    {
        fprintf(stderr, "Failed to select J-Link device %s: %s\n", JLINK_DEVICE, error_buf);
        return 1;
    }

    if (jlink->tif_select(JLINK_TIF_SWD) < 0)
    {
        fprintf(stderr, "Failed to select SWD interface\n");
        return 1;
    }

    jlink->set_speed(JLINK_SPEED_KHZ);

    if (jlink->connect() < 0)
    {
        fprintf(stderr, "Failed to connect to target\n");
        return 1;
    }

    return 0;
}

static int start_rtt(RTTReaderJLink *jlink)
{
    int attempt;

    for (attempt = 0; attempt < RTT_START_ATTEMPTS; ++attempt)
    {
        int result = jlink->rtt_control(JLINK_RTTERMINAL_CMD_START, 0);

        if (result >= 0)
        {
            jlink->rtt_started = 1;
            return 0;
        }

        Sleep(RTT_START_RETRY_DELAY_MS);
    }

    fprintf(stderr, "Failed to start RTT terminal; RTT control block was not found\n");
    return 1;
}

static void cleanup_jlink(RTTReaderJLink *jlink)
{
    if (jlink->rtt_started)
    {
        jlink->rtt_control(JLINK_RTTERMINAL_CMD_STOP, 0);
        jlink->rtt_started = 0;
    }

    if (jlink->is_open)
    {
        jlink->close();
        jlink->is_open = 0;
    }

    if (jlink->dll)
    {
        FreeLibrary(jlink->dll);
        jlink->dll = NULL;
    }
}

void RTT_reader_stop(void)
{
    InterlockedExchange(&g_stop_requested, 1);
}

void RTT_reader_reset_stop(void)
{
    InterlockedExchange(&g_stop_requested, 0);
}

int RTT_reader_run(void)
{
    RTTReaderJLink jlink;
    char buf[256];
    int result = 0;

    ZeroMemory(&jlink, sizeof(jlink));
    RTT_reader_reset_stop();

    if (load_jlink(&jlink) != 0)
    {
        return 1;
    }

    if (configure_and_connect(&jlink) != 0)
    {
        cleanup_jlink(&jlink);
        return 1;
    }

    if (start_rtt(&jlink) != 0)
    {
        cleanup_jlink(&jlink);
        return 1;
    }

    printf("Connected. Reading RTT...\n");

    while (!InterlockedCompareExchange(&g_stop_requested, 0, 0))
    {
        int n = jlink.rtt_read(0, buf, sizeof(buf));

        if (n > 0)
        {
            fwrite(buf, 1, n, stdout);
            fflush(stdout);
        }
        else
        {
            Sleep(1);
        }
    }

    cleanup_jlink(&jlink);
    return result;
}
