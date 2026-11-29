#pragma once

#include <cerfcore/peripherals/peripheral_base.h>

#include <array>
#include <cstdint>
#include <vector>

namespace cerfcore {

class StateWriter;
class StateReader;
class Au1300DbdmaConf;
class Au1300Irq;

/* Au1300 DBDMA (Descriptor-Based DMA controller) - see au1300_dbdma.cpp for
   the full grounding comment. Pulled out to a header, unlike this project's
   other Au1300 peripherals, only because Au1300Sd0 needs to reach into a
   channel's descriptor ring directly: SDIO0's data path moves bytes through
   DBDMA channels 6/7, and nothing else in this project yet needs one
   peripheral to drive another's descriptor-ring state this way. */
class Au1300Dbdma : public Peripheral {
public:
    using Peripheral::Peripheral;

    bool ShouldRegister() override;
    void OnReady() override;

    uint32_t MmioBase() const override;
    uint32_t MmioSize() const override;

    uint32_t ReadWord(uint32_t addr) override;
    void     WriteWord(uint32_t addr, uint32_t value) override;

    void SaveState(StateWriter& w) override;
    void RestoreState(StateReader& r) override;

    /* Moves one block through channel `channel`'s current descriptor
       (au1xxx_ddma_desc_t, Linux au1xxx_dbdma.h): `to_host` true copies
       `bytes` into guest memory at the descriptor's dest0 address (a
       card-to-host read); false fills `bytes` (already sized to the
       transfer length by the caller) from the descriptor's source0
       address (a host-to-card write). Halts if the channel has no valid
       (DSCR_CMD0_V) descriptor armed, or if bytes.size() exceeds the
       descriptor's own byte count (dscr_cmd1, the armed buffer's
       capacity - confirmed live to be a fixed, generically-sized value
       that does not shrink to match each individual transfer, so this
       is a capacity check, not an equality one) - both would mean the
       guest driver did not prepare the transfer the way
       au1xmmc_prepare_data() always does before issuing the SD command,
       which is not a case this model has seen or can safely guess at.
       Clears the descriptor's valid bit when done, matching
       au1xxx_dbdma_get_dest()'s "this does not set the valid bit, you
       will have to put another destination buffer to keep the DMA
       going" - this project does not yet need multi-block DMA chaining,
       so re-arming is left to the guest's own next put_dest/put_source
       call, exactly as on real hardware. */
    void TransferBlock(uint32_t channel, bool to_host, std::vector<uint8_t>& bytes);

    static constexpr uint32_t kNumChannels = 16u;
    static constexpr uint32_t kChanStride  = 0x100u;

private:
    struct Channel {
        uint32_t cfg     = 0;
        uint32_t desptr   = 0;
        uint32_t statptr  = 0;
        uint32_t dbell    = 0;
        uint32_t irq      = 0;
        uint32_t bytecnt  = 0;
    };

    Au1300DbdmaConf* conf_ = nullptr;
    Channel chans_[kNumChannels];
};

/* Au1300 DBDMA's global config region - see au1300_dbdma.cpp for the full
   grounding comment. Exposed here (rather than staying anonymous-namespace
   like every other Au1300 peripheral) only so Au1300Dbdma can reach
   MarkChannelDone() when a channel's transfer finishes. */
class Au1300DbdmaConf : public Peripheral {
public:
    using Peripheral::Peripheral;

    bool ShouldRegister() override;
    void OnReady() override;

    uint32_t MmioBase() const override;
    uint32_t MmioSize() const override;

    uint32_t ReadWord(uint32_t addr) override;
    void     WriteWord(uint32_t addr, uint32_t value) override;

    void SaveState(StateWriter& w) override;
    void RestoreState(StateReader& r) override;

    /* Marks channel `channel` done in ddma_intstat (bit N = channel N,
       per this header's own "Interrupt status/enable is bits 15:0 for
       channels 15 to zero" comment) and raises AU1300_DDMA_INT if that
       bit is enabled in ddma_inten - the shared completion signal every
       DBDMA channel's real interrupt line feeds into. */
    void MarkChannelDone(uint32_t channel);

    /* Clears channel `channel`'s bit in ddma_intstat once the guest clears
       that channel's own ddma_irq (see Au1300Dbdma::WriteWord's kChanIrq
       case) - intstat is a read-only mirror of the per-channel bits, not
       an independently writable register. */
    void ClearChannelIrq(uint32_t channel);

private:
    void UpdateIrq();

    Au1300Irq* irq_ = nullptr;
    uint32_t conf_ = 0;
    uint32_t intstat_ = 0;
    uint32_t throttle_ = 0;
    uint32_t inten_ = 0;
};

}
