#include "../../peripherals/mmc/sd_card_base.h"

#include <cerfcore/boards/board_context.h>
#include <cerfcore/core/cerf_emulator.h>
#include <cerfcore/core/cerf_paths.h>
#include <cerfcore/core/device_config.h>
#include <cerfcore/core/fatal.h>
#include <cerfcore/core/log.h>
#include "../../storage/host_directory_fat32_image.h"
#include "chevy_mylink_family_id.h"

namespace cerfcore {

namespace {

constexpr uint32_t kSdCardSlotIndex = 0u;

/* This card is this project's own emulated removable storage card, not a
   model of a specific real physical part the way EmmcCardBase's existing
   SkHynixH26m52002ckr is (that one cites a real datasheet) - chevy_mylink's
   real hardware takes a genuinely removable SD card, so there is no single
   "the" card to model, and these CID values are a reasonable synthetic
   identity, not a datasheet-grounded one. The one thing that IS grounded:
   OCR.CCS=1 (SDHC/SDXC, block-addressed) in sd_card_base.cpp's ACMD41
   response, matching this card's real backing content being far larger than
   the 2 GiB SDSC byte-addressing limit. */
constexpr SdCardCid kCid = {
    0x03u,                         // MID (arbitrary, not a registered manufacturer ID)
    'C', 'F',                      // OID
    'C', 'E', 'R', 'F', 'D',       // product name (5 chars)
    0x10u,                         // PRV (revision 1.0)
    0x00u, 0x00u, 0x00u, 0x01u,    // PSN (serial number)
    0x01u, 0x80u,                  // MDT (manufacturing date) + reserved nibble
    0x00u,                         // CRC7 + stop bit, synthesized by the host controller
};

/* The card's content comes straight from a real host directory (storage.sdcard
   in cerf.json) via HostDirectoryFat32Image - no pre-built .img file, and no
   fixed capacity: C_SIZE (Physical Layer Simplified Spec 4.10 Table 5-16,
   CSD version 2.0) is derived at OnReady from whatever that directory's real
   content adds up to, in 512 KiB (1024-sector) units. */
constexpr uint32_t kCsdUnitSectors = 1024u;  // (C_SIZE+1) units of 512 KiB each

class ChevyMylinkSdCard : public SdCardBase {
public:
    using SdCardBase::SdCardBase;

    bool ShouldRegister() override {
        auto* bd = emu_.TryGet<BoardContext>();
        return bd && bd->GetBoardFamilyId() == BoardFamilyId::ChevyMylink;
    }

    uint32_t SlotIndex() const override { return kSdCardSlotIndex; }

    void OnReady() override {
        SdCardBase::OnReady();
        BuildStore();
    }

protected:
    SdCardCid Cid() const override { return kCid; }

    SdCsdFields Csd() const override {
        SdCsdFields csd{};
        csd.taac          = 0x0Eu;
        csd.nsac          = 0x00u;
        csd.tran_speed    = 0x32u;  // 25 MHz, the standard SD default speed value
        csd.ccc           = 0x5B5u;
        csd.read_bl_len   = 9u;     // 2^9 = 512 bytes
        csd.c_size        = c_size_;
        csd.erase_blk_en  = 1u;
        csd.sector_size   = 0x7Fu;
        csd.wp_grp_size   = 0u;
        csd.wp_grp_enable = 0u;     // "shall be set to 0" for SDHC/SDXC (Spec 4.10 Table 5-16)
        csd.r2w_factor    = 2u;
        csd.write_bl_len  = 9u;
        return csd;
    }

    uint32_t SectorCount() const override { return reported_sectors_; }

    void ReadBlock(uint32_t sector, uint8_t* out) override {
        if (!store_.ReadSectors(sector, 1u, out)) {
            emu_.Get<Fatal>().Die(
                "SD card in slot %u: sector %u cannot be read from the built image",
                kSdCardSlotIndex, sector);
        }
    }

    void WriteBlock(uint32_t sector, const uint8_t* data) override {
        if (!store_.WriteSectors(sector, 1u, data)) {
            emu_.Get<Fatal>().Die(
                "SD card in slot %u: sector %u cannot be written to the built image",
                kSdCardSlotIndex, sector);
        }
    }

private:
    void BuildStore() {
        const DeviceConfig& cfg = emu_.Get<DeviceConfig>();
        const std::string   dir = ResolveDeviceFile(cfg.device_name, cfg.storage_sdcard);
        std::string          error;
        if (!store_.Build(dir, "SD CARD", error)) {
            emu_.Get<Fatal>().Die(
                "SD card in slot %u: storage.sdcard %s cannot be built into a FAT32 "
                "image: %s", kSdCardSlotIndex, dir.c_str(), error.c_str());
        }
        const uint64_t total_sectors = store_.SectorCount();
        if (total_sectors < kCsdUnitSectors) {
            emu_.Get<Fatal>().Die(
                "SD card in slot %u: storage.sdcard %s built only %llu sectors, "
                "under the %u-sector minimum this CSD model can express",
                kSdCardSlotIndex, dir.c_str(), static_cast<unsigned long long>(total_sectors),
                kCsdUnitSectors);
        }
        c_size_ = static_cast<uint32_t>(total_sectors / kCsdUnitSectors) - 1u;
        reported_sectors_ = (c_size_ + 1u) * kCsdUnitSectors;
        LOG(Boot, "SD card in slot %u: built from storage.sdcard %s, %u sectors reported "
                  "(%llu built)\n", kSdCardSlotIndex, dir.c_str(), reported_sectors_,
            static_cast<unsigned long long>(total_sectors));
    }

    HostDirectoryFat32Image store_;
    uint32_t                 c_size_            = 0u;
    uint32_t                 reported_sectors_  = 0u;
};

}  // namespace

REGISTER_SERVICE_AS(ChevyMylinkSdCard, MmcCard);

}
