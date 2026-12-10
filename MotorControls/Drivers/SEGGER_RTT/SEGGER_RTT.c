#include "SEGGER_RTT.h"
#include <stdint.h>
#include <string.h>

static char _acUpBuffer[BUFFER_SIZE_UP];
static char _acDownBuffer[BUFFER_SIZE_DOWN];

// Initialized control block matching Segger J-Link discovery
SEGGER_RTT_CB _SEGGER_RTT = {
    "SEGGER RTT",
    SEGGER_RTT_MAX_NUM_UP_BUFFERS,
    SEGGER_RTT_MAX_NUM_DOWN_BUFFERS,
    {{"Terminal", &_acUpBuffer[0], sizeof(_acUpBuffer), 0, 0, SEGGER_RTT_MODE_NO_BLOCK_SKIP}},
    {{"Terminal", &_acDownBuffer[0], sizeof(_acDownBuffer), 0, 0, SEGGER_RTT_MODE_NO_BLOCK_SKIP}}};

void SEGGER_RTT_Init(void) {
    // Ensure the control block string is present
    if (_SEGGER_RTT.acID[0] == '\0') {
        strcpy(_SEGGER_RTT.acID, "SEGGER RTT");
        _SEGGER_RTT.MaxNumUpBuffers = SEGGER_RTT_MAX_NUM_UP_BUFFERS;
        _SEGGER_RTT.MaxNumDownBuffers = SEGGER_RTT_MAX_NUM_DOWN_BUFFERS;
        _SEGGER_RTT.aUp[0].sName = "Terminal";
        _SEGGER_RTT.aUp[0].pBuffer = _acUpBuffer;
        _SEGGER_RTT.aUp[0].SizeOfBuffer = sizeof(_acUpBuffer);
        _SEGGER_RTT.aUp[0].WrOff = 0;
        _SEGGER_RTT.aUp[0].RdOff = 0;
        _SEGGER_RTT.aUp[0].Flags = SEGGER_RTT_MODE_NO_BLOCK_SKIP;

        _SEGGER_RTT.aDown[0].sName = "Terminal";
        _SEGGER_RTT.aDown[0].pBuffer = _acDownBuffer;
        _SEGGER_RTT.aDown[0].SizeOfBuffer = sizeof(_acDownBuffer);
        _SEGGER_RTT.aDown[0].WrOff = 0;
        _SEGGER_RTT.aDown[0].RdOff = 0;
        _SEGGER_RTT.aDown[0].Flags = SEGGER_RTT_MODE_NO_BLOCK_SKIP;
    }
}

int SEGGER_RTT_ConfigUpBuffer(unsigned BufferIndex, const char *sName, void *pBuffer, unsigned BufferSize,
                              unsigned Flags) {
    SEGGER_RTT_BUFFER_UP *pUp;

    SEGGER_RTT_Init();
    if (BufferIndex >= (unsigned)_SEGGER_RTT.MaxNumUpBuffers) {
        return -1;
    }
    pUp = &_SEGGER_RTT.aUp[BufferIndex];
    if (BufferIndex > 0U) {
        if (pBuffer == NULL || BufferSize <= 1U) {
            return -1;
        }
        pUp->sName = sName;
        pUp->pBuffer = (char *)pBuffer;
        pUp->SizeOfBuffer = BufferSize;
        pUp->RdOff = 0U;
        pUp->WrOff = 0U;
    }
    pUp->Flags = Flags & SEGGER_RTT_MODE_MASK;
    __asm volatile("dmb" ::: "memory");
    return 0;
}

unsigned SEGGER_RTT_Write(unsigned BufferIndex, const void *pBuffer, unsigned NumBytes) {
    unsigned              NumBytesToWrite = NumBytes;
    unsigned              WrOff;
    unsigned              RdOff;
    const char           *pSrc = (const char *)pBuffer;
    SEGGER_RTT_BUFFER_UP *pRing;

    if (BufferIndex >= (unsigned)_SEGGER_RTT.MaxNumUpBuffers || pBuffer == NULL || NumBytes == 0U) {
        return 0;
    }
    pRing = &_SEGGER_RTT.aUp[BufferIndex];
    if (pRing->pBuffer == NULL || pRing->SizeOfBuffer <= 1U) {
        return 0;
    }
    WrOff = pRing->WrOff;
    RdOff = pRing->RdOff;
    if (WrOff >= pRing->SizeOfBuffer || RdOff >= pRing->SizeOfBuffer) {
        return 0;
    }

    // Calculate available space
    unsigned Avail;
    if (RdOff <= WrOff) {
        Avail = pRing->SizeOfBuffer - 1 - WrOff + RdOff;
    } else {
        Avail = RdOff - WrOff - 1;
    }

    if (NumBytesToWrite > Avail) {
        if (pRing->Flags == SEGGER_RTT_MODE_NO_BLOCK_SKIP) {
            return 0; // Skip if buffer full
        }
        NumBytesToWrite = Avail;
    }

    // Copy bytes
    while (NumBytesToWrite > 0) {
        unsigned NumContig;
        if (WrOff >= RdOff) {
            NumContig = pRing->SizeOfBuffer - WrOff;
            if (RdOff == 0) {
                NumContig--; // Leave 1 byte empty
            }
        } else {
            NumContig = RdOff - WrOff - 1;
        }
        if (NumContig > NumBytesToWrite) {
            NumContig = NumBytesToWrite;
        }
        if (NumContig > 0) {
            memcpy(pRing->pBuffer + WrOff, pSrc, NumContig);
            pSrc += NumContig;
            NumBytesToWrite -= NumContig;
            WrOff += NumContig;
            if (WrOff >= pRing->SizeOfBuffer) {
                WrOff = 0;
            }
        } else {
            break;
        }
    }
    __asm volatile("dmb" ::: "memory");
    pRing->WrOff = WrOff;
    return NumBytes - NumBytesToWrite;
}

unsigned SEGGER_RTT_WriteString(unsigned BufferIndex, const char *s) {
    return SEGGER_RTT_Write(BufferIndex, s, (unsigned)strlen(s));
}

unsigned SEGGER_RTT_Read(unsigned BufferIndex, void *pBuffer, unsigned BufferSize) {
    unsigned                NumBytesRead = 0;
    unsigned                WrOff;
    unsigned                RdOff;
    char                   *pDst = (char *)pBuffer;
    SEGGER_RTT_BUFFER_DOWN *pRing;

    if (BufferIndex >= (unsigned)_SEGGER_RTT.MaxNumDownBuffers || pBuffer == NULL || BufferSize == 0U) {
        return 0;
    }
    pRing = &_SEGGER_RTT.aDown[BufferIndex];
    if (pRing->pBuffer == NULL || pRing->SizeOfBuffer <= 1U) {
        return 0;
    }
    RdOff = pRing->RdOff;
    WrOff = pRing->WrOff;
    if (WrOff >= pRing->SizeOfBuffer || RdOff >= pRing->SizeOfBuffer) {
        return 0;
    }

    while (NumBytesRead < BufferSize && RdOff != WrOff) {
        unsigned NumContig;
        if (WrOff > RdOff) {
            NumContig = WrOff - RdOff;
        } else {
            NumContig = pRing->SizeOfBuffer - RdOff;
        }
        if (NumContig > (BufferSize - NumBytesRead)) {
            NumContig = BufferSize - NumBytesRead;
        }
        memcpy(pDst + NumBytesRead, pRing->pBuffer + RdOff, NumContig);
        NumBytesRead += NumContig;
        RdOff += NumContig;
        if (RdOff >= pRing->SizeOfBuffer) {
            RdOff = 0;
        }
    }
    __asm volatile("dmb" ::: "memory");
    pRing->RdOff = RdOff;
    return NumBytesRead;
}

int SEGGER_RTT_HasKey(void) {
    SEGGER_RTT_BUFFER_DOWN *pRing = &_SEGGER_RTT.aDown[0];
    return (pRing->RdOff != pRing->WrOff);
}

int SEGGER_RTT_GetKey(void) {
    SEGGER_RTT_BUFFER_DOWN *pRing = &_SEGGER_RTT.aDown[0];
    unsigned                RdOff = pRing->RdOff;
    if (RdOff != pRing->WrOff) {
        int c = (unsigned char)pRing->pBuffer[RdOff];
        RdOff++;
        if (RdOff >= pRing->SizeOfBuffer) {
            RdOff = 0;
        }
        pRing->RdOff = RdOff;
        return c;
    }
    return -1;
}
