// The data flash chip behind AP_Logger_Block (HAL_LOGGING_DATAFLASH_DRIVER in
// hwdef.h): a 16 MiB chip that takes every page write, keeps nothing and
// reads back as erased. AP_Logger's front end, its block backend and the IO
// thread run as on a board with a W25Q; the SPI transfers and the chip's
// write and erase times are missing.

#include <AP_Logger/AP_Logger_Block.h>

#include <string.h>

#include "Bench.h"

#if HAL_LOGGING_ENABLED

namespace {

class DiscardingFlash : public AP_Logger_Block {
public:
    DiscardingFlash(AP_Logger &front, LoggerMessageWriter_DFLogStart *writer)
        : AP_Logger_Block(front, writer)
    {
    }

    void Init() override
    {
        df_PageSize = 256;
        df_PagePerBlock = 256;
        df_PagePerSector = 16;
        df_NumPages = 65536;
        AP_Logger_Block::Init();
    }
    bool CardInserted() const override { return true; }

private:
    void BufferToPage(uint32_t) override { Bench::note_log_page(); }
    void PageToBuffer(uint32_t) override { memset(buffer, 0xFF, df_PageSize); }
    void SectorErase(uint32_t) override {}
    void Sector4kErase(uint32_t) override {}
    void StartErase() override {}
    bool InErase() override { return false; }
};

}

AP_Logger_Backend *BaochipLoggerFlash::probe(AP_Logger &front,
                                             LoggerMessageWriter_DFLogStart *writer)
{
    return NEW_NOTHROW DiscardingFlash(front, writer);
}

#endif
