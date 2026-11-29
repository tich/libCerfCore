#include "au1300_dbdma.h"

#include <cerfcore/boards/board_context.h>
#include "au1300_id.h"
#include "au1300_irq.h"
#include <cerfcore/core/byte_order.h>
#include <cerfcore/core/cerf_emulator.h>
#include <cerfcore/core/fatal.h>
#include <cerfcore/core/log.h>
#include <cerfcore/cpu/emulated_memory.h>
#include <cerfcore/socs/guest_cpu_reset.h>
#include <cerfcore/state/state_stream.h>
#include "../../peripherals/peripheral_dispatcher.h"

#include <cstring>

namespace cerfcore {

/* Au1300 DBDMA (Descriptor-Based DMA controller), Linux arch/mips/
   include/asm/mach-au1x00/au1xxx_dbdma.h (au1x_dma_chan_t) and au1000.h
   (AU1550_DBDMA_PHYS_ADDR=0x14002000, shared with Au1300 per that
   constant's per-SoC mask). 16 channels (Linux's NUM_DBDMA_CHANS), each
   a 7-word register block (ddma_cfg/desptr/statptr/dbell/irq/stat/
   bytecnt at +0x00/+0x04/+0x08/+0x0C/+0x10/+0x14/+0x18) padded to a
   256-byte (0x100) window per that header's own "remainder, up to the
   256 byte boundary, is reserved" comment - 16 * 0x100 = 0x1000 bytes,
   which independently confirms the sibling Au1300DbdmaConf's placement
   right after this block (chevy_mylink nk.exe reaches it via a channel
   handle pointer + 0x1000, see that class's own comment).

   chevy_mylink nk.exe writes 0 to channel 0's ddma_cfg (decompiled VA
   0xC0452C9C, the same shared generic MMIO-write trampoline this
   project has already seen reused across PSC_SEL writes - evidently a
   generic "write this word to that device register" OAL helper, not
   specific to any one driver) immediately before the DBDMA_CONF write
   this file's sibling class models - i.e. clearing/disabling the
   channel as the first step of configuring it.

   Channel 7 (SDIO0 RX) rings its doorbell exactly once at boot, before
   any SD_CMD is issued (confirmed live) - matching Linux's
   au1xxx_dbdma_start() (sets ddma_desptr + rings ddma_dbell once to
   begin using "the current descriptor pointer"), not a per-transfer
   au1xxx_dbdma_put_dest()/put_source() ring (which also rings the
   doorbell on every call in Linux, but this project's BSP evidently
   does not, since only one ring was ever observed across a full card
   identification sequence). TransferBlock (declared in au1300_dbdma.h)
   therefore does not wait for a doorbell event - it reads the channel's
   CURRENT descriptor straight from guest memory at the moment
   Au1300Sd0 needs to move a block, matching au1xmmc_prepare_data()'s
   real ordering (the guest always arms dest0/cmd1 via put_dest/
   put_source before issuing the SD command that triggers the
   transfer). */

namespace {

constexpr uint32_t kDbdmaPhysAddr = 0x14002000u;
constexpr uint32_t kDbdmaBlockSize = Au1300Dbdma::kNumChannels * Au1300Dbdma::kChanStride;

constexpr uint32_t kChanCfg      = 0x00u;
constexpr uint32_t kChanDesptr   = 0x04u;
constexpr uint32_t kChanStatptr  = 0x08u;
constexpr uint32_t kChanDbell    = 0x0Cu;
constexpr uint32_t kChanIrq      = 0x10u;
constexpr uint32_t kChanStat     = 0x14u;
constexpr uint32_t kChanByteCnt  = 0x18u;

constexpr uint32_t kStatHalted = 1u << 0;  /* DDMA_STAT_H */

/* au1xxx_ddma_desc_t (au1xxx_dbdma.h): the 32-byte, 32-byte-aligned
   "standard" descriptor every DBDMA ring entry uses. Only the first
   8 words are hardware-defined; the rest is Linux's own software
   bookkeeping, not part of the real register/memory contract this
   model needs to honor. */
constexpr uint32_t kDescCmd0    = 0x00u;
constexpr uint32_t kDescCmd1    = 0x04u;
constexpr uint32_t kDescSource0 = 0x08u;
constexpr uint32_t kDescDest0   = 0x10u;

constexpr uint32_t kDscrCmd0V = 1u << 31;  /* DSCR_CMD0_V: descriptor valid */

}  /* namespace */

bool Au1300Dbdma::ShouldRegister() {
    auto* bd = emu_.TryGet<BoardContext>();
    return bd && bd->GetSocId() == SocId::Au1300;
}

void Au1300Dbdma::OnReady() {
    conf_ = &emu_.Get<Au1300DbdmaConf>();
    emu_.Get<GuestCpuReset>().RegisterResetListener([this](ResetLineKind) {
        for (Channel& c : chans_) c = Channel{};
    });
    emu_.Get<PeripheralDispatcher>().Register(this);
}

uint32_t Au1300Dbdma::MmioBase() const { return kDbdmaPhysAddr; }
uint32_t Au1300Dbdma::MmioSize() const { return kDbdmaBlockSize; }

uint32_t Au1300Dbdma::ReadWord(uint32_t addr) {
    const uint32_t off = addr - MmioBase();
    Channel& c = chans_[off / kChanStride];
    switch (off % kChanStride) {
        case kChanCfg:     return c.cfg;
        case kChanDesptr:  return c.desptr;
        case kChanStatptr: return c.statptr;
        case kChanDbell:   return c.dbell;
        case kChanIrq:     return c.irq;
        case kChanStat:    return kStatHalted;
        case kChanByteCnt: return c.bytecnt;
        default: HaltUnsupportedAccess("ReadWord", addr, 0);
    }
}

void Au1300Dbdma::WriteWord(uint32_t addr, uint32_t value) {
    const uint32_t off = addr - MmioBase();
    Channel& c = chans_[off / kChanStride];
    switch (off % kChanStride) {
        case kChanCfg:     c.cfg = value;    return;
        case kChanDesptr:  c.desptr = value;  return;
        case kChanStatptr: c.statptr = value; return;
        case kChanDbell:
            /* Trace instrument (chevy_mylink SD mount investigation):
               channels 6/7 are SDIO0 TX/RX (HalInitDmaChannel log); a
               doorbell ring here is the only way to tell whether the
               guest's SD driver moves card data through DBDMA at all,
               since this model does not yet move any real bytes. */
            if (off / kChanStride == 6u || off / kChanStride == 7u) {
                LOG(Boot, "Au1300 DBDMA: doorbell rung on channel %u "
                          "(SDIO0 %s), desptr=0x%08X\n",
                    static_cast<unsigned>(off / kChanStride),
                    off / kChanStride == 6u ? "TX" : "RX", c.desptr);
            }
            c.dbell = value;
            return;
        case kChanIrq: {
            /* au1xxx_dbdma.h on ddma_irq: "Reflected in global intstat,
               don't clear this until global intstat is read/used" - i.e.
               ddma_irq (per channel) is the real bit; the global
               ddma_intstat Au1300DbdmaConf models is a live mirror of it,
               not an independently-clearable register. A channel can only
               stop being reported in intstat by the guest clearing ITS
               OWN ddma_irq here - found live: the guest only ever
               toggled ddma_inten (the enable mask) in an endless loop
               after a transfer completed, never touching ddma_intstat at
               all, because intstat was never designed to be writable in
               the first place. */
            const bool was_pending = (c.irq & 1u) != 0u;
            c.irq = value;
            if (was_pending && (value & 1u) == 0u) conf_->ClearChannelIrq(off / kChanStride);
            return;
        }
        case kChanByteCnt: c.bytecnt = value; return;
        default: HaltUnsupportedAccess("WriteWord", addr, value);
    }
}

void Au1300Dbdma::SaveState(StateWriter& w) {
    for (const Channel& c : chans_) {
        w.Write("cfg", c.cfg);
        w.Write("desptr", c.desptr);
        w.Write("statptr", c.statptr);
        w.Write("dbell", c.dbell);
        w.Write("irq", c.irq);
        w.Write("bytecnt", c.bytecnt);
    }
}
void Au1300Dbdma::RestoreState(StateReader& r) {
    for (Channel& c : chans_) {
        r.Read("cfg", c.cfg);
        r.Read("desptr", c.desptr);
        r.Read("statptr", c.statptr);
        r.Read("dbell", c.dbell);
        r.Read("irq", c.irq);
        r.Read("bytecnt", c.bytecnt);
    }
}

void Au1300Dbdma::TransferBlock(uint32_t channel, bool to_host, std::vector<uint8_t>& bytes) {
    const uint32_t desptr = chans_[channel].desptr;
    EmulatedMemory& mem = emu_.Get<EmulatedMemory>();

    uint8_t desc[32];
    mem.CopyOut(desptr, desc, sizeof(desc));
    const uint32_t cmd0 = cerf::le::U32(desc, kDescCmd0);
    const uint32_t cmd1 = cerf::le::U32(desc, kDescCmd1);

    if ((cmd0 & kDscrCmd0V) == 0u) {
        emu_.Get<Fatal>().Die(
            "Au1300 DBDMA: channel %u has no valid descriptor armed at "
            "0x%08X (cmd0=0x%08X) for a %s transfer - the guest is expected "
            "to arm dest0/cmd1 via put_dest/put_source before issuing the "
            "SD command that triggers this",
            channel, desptr, cmd0, to_host ? "card-to-host" : "host-to-card");
    }
    /* cmd1 is the armed buffer's capacity, not the exact transfer length -
       confirmed live: channel 7's descriptor carries cmd1=16384 (a fixed,
       generically-sized DMA buffer set up once) while the actual transfer
       here is ACMD51's 8-byte SCR. Real hardware moves only as many bytes
       as the SD controller's own block actually contains; the descriptor
       just bounds how large a transfer the buffer can hold. */
    if (bytes.size() > cmd1) {
        emu_.Get<Fatal>().Die(
            "Au1300 DBDMA: channel %u's descriptor at 0x%08X only has room "
            "for %u bytes, but the %s side has %zu bytes",
            channel, desptr, cmd1, to_host ? "card" : "guest buffer",
            bytes.size());
    }

    if (to_host) {
        const uint32_t dest0 = cerf::le::U32(desc, kDescDest0);
        mem.CopyIn(dest0, bytes.data(), bytes.size());
    } else {
        const uint32_t source0 = cerf::le::U32(desc, kDescSource0);
        mem.CopyOut(source0, bytes.data(), bytes.size());
    }

    /* au1xxx_dbdma_get_dest(): consuming a descriptor does not re-arm it -
       the guest's own next put_dest/put_source call sets V again. */
    cerf::le::Put32(desc + kDescCmd0, cmd0 & ~kDscrCmd0V);
    mem.CopyIn(desptr, desc, sizeof(desc));

    /* DDMA_IRQ_IN (au1xxx_dbdma.h): "Always set when descriptor processing
       done, regardless of interrupt enable state." Found needed live: the
       SD_CMD response IRQ alone was not enough to unstall the guest after
       ACMD51 - it also waits on the DMA channel's own completion signal
       (au1xmmc_dbdma_callback(), wired through this channel's interrupt
       in the real driver), which nothing raised before this. */
    chans_[channel].irq |= 1u;
    conf_->MarkChannelDone(channel);
}

namespace {

/* Au1300 DBDMA's global config region, Linux AU1550_DBDMA_CONF_PHYS_ADDR=
   0x14003000 (shared with Au1300 per that constant's per-SoC mask,
   despite the Au1550-only-looking name) - the dbdma_global_t struct
   (ddma_config/intstat/throttle/inten at +0x00/+0x04/+0x08/+0x0C) that
   sits immediately after the 16-channel block the sibling Au1300Dbdma
   models (16 * 0x100 = 0x1000 bytes, exactly the gap between
   0x14002000 and 0x14003000 - independent confirmation of both
   addresses, since chevy_mylink nk.exe reaches this register via a
   channel handle pointer + 0x1000, decompiled VA 0xC045375C).

   chevy_mylink nk.exe writes 7 to ddma_config (+0x00) here right after
   allocating and clearing a DMA channel - "HalInitDmaChannel: Channel
   0 initialized for I2S TX" / "...Channel 1...I2S RX" confirm this is
   the I2S driver's own DMA channel setup, not a guess at what the two
   channels are for. It then reads ddma_inten (+0x0C, decompiled VA
   0x801067DC). None of these four registers' bit layouts are
   confirmed from a primary source against something this boot
   sequence depends on, so every one is only stored/returned verbatim,
   never interpreted - same FATAL-FIRST-for-anything-unconfirmed
   convention the sibling PSC files use, now satisfied for all four
   dbdma_global_t registers Linux's header names. */

constexpr uint32_t kDbdmaConfPhysAddr = 0x14003000u;
constexpr uint32_t kDbdmaConfBlockSize = 0x10u;  /* through ddma_inten (+0x0C) */

constexpr uint32_t kRegConf    = 0x00u;
constexpr uint32_t kRegIntStat = 0x04u;
constexpr uint32_t kRegThrottle = 0x08u;
constexpr uint32_t kRegInten   = 0x0Cu;

/* AU1300_DDMA_INT, Linux arch/mips/include/asm/mach-au1x00/au1000.h (v3.5
   tree, same enum as Au1300Sd0's kSd0IrqSource): "#define AU1300_DDMA_INT
   (AU1300_FIRST_INT + 75)" - GPIC source 75, the single shared line every
   DBDMA channel's completion feeds into (this header's own "Interrupt
   status/enable is bits 15:0 for channels 15 to zero" comment: one
   intstat/inten bit per channel, one shared CPU interrupt line). Needed
   live: after wiring AU1300_SD0_INT, the guest's SD mount thread still
   stalled after ACMD51's data phase - the real driver's DMA completion
   callback (au1xmmc_dbdma_callback() in the Linux equivalent) is woken by
   this interrupt, not by the SD_CMD response one. */
constexpr int kDdmaIrqSource = 75;

}  /* namespace */

bool Au1300DbdmaConf::ShouldRegister() {
    auto* bd = emu_.TryGet<BoardContext>();
    return bd && bd->GetSocId() == SocId::Au1300;
}

void Au1300DbdmaConf::OnReady() {
    irq_ = &emu_.Get<Au1300Irq>();
    emu_.Get<GuestCpuReset>().RegisterResetListener([this](ResetLineKind) {
        conf_ = 0;
        intstat_ = 0;
        inten_ = 0;
        UpdateIrq();
    });
    emu_.Get<PeripheralDispatcher>().Register(this);
}

uint32_t Au1300DbdmaConf::MmioBase() const { return kDbdmaConfPhysAddr; }
uint32_t Au1300DbdmaConf::MmioSize() const { return kDbdmaConfBlockSize; }

uint32_t Au1300DbdmaConf::ReadWord(uint32_t addr) {
    switch (addr - MmioBase()) {
        case kRegConf:     return conf_;
        case kRegIntStat:  return intstat_;
        case kRegThrottle: return throttle_;
        case kRegInten:    return inten_;
        default: HaltUnsupportedAccess("ReadWord", addr, 0);
    }
}

void Au1300DbdmaConf::WriteWord(uint32_t addr, uint32_t value) {
    switch (addr - MmioBase()) {
        case kRegConf:     conf_ = value;     return;
        case kRegIntStat:
            /* Confirmed live: the guest never writes this register at all
               (only ddma_inten and the per-channel ddma_irq) - consistent
               with au1xxx_dbdma.h's own comment that intstat is a live
               mirror of the per-channel ddma_irq bits, not an
               independently-clearable register (see Au1300Dbdma::
               WriteWord's kChanIrq case, which is the real clear path).
               Stored verbatim on the off chance something does write it,
               but nothing is known to rely on that. */
            intstat_ = value;
            UpdateIrq();
            return;
        case kRegThrottle: throttle_ = value; return;
        case kRegInten:
            inten_ = value;
            UpdateIrq();
            return;
        default: HaltUnsupportedAccess("WriteWord", addr, value);
    }
}

void Au1300DbdmaConf::SaveState(StateWriter& w) {
    w.Write("conf", conf_);
    w.Write("intstat", intstat_);
    w.Write("throttle", throttle_);
    w.Write("inten", inten_);
}
void Au1300DbdmaConf::RestoreState(StateReader& r) {
    r.Read("conf", conf_);
    r.Read("intstat", intstat_);
    r.Read("throttle", throttle_);
    r.Read("inten", inten_);
}

void Au1300DbdmaConf::MarkChannelDone(uint32_t channel) {
    intstat_ |= (1u << channel);
    UpdateIrq();
}

void Au1300DbdmaConf::ClearChannelIrq(uint32_t channel) {
    intstat_ &= ~(1u << channel);
    UpdateIrq();
}

void Au1300DbdmaConf::UpdateIrq() {
    const bool pending = (intstat_ & inten_) != 0u;
    if (pending) irq_->AssertIrq(kDdmaIrqSource);
    else         irq_->DeAssertIrq(kDdmaIrqSource);
}

REGISTER_SERVICE(Au1300Dbdma);
REGISTER_SERVICE(Au1300DbdmaConf);

}
