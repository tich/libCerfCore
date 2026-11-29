#include <cerfcore/peripherals/peripheral_base.h>

#include <cerfcore/boards/board_context.h>
#include "au1300_dbdma.h"
#include "au1300_id.h"
#include "au1300_irq.h"
#include <cerfcore/core/cerf_emulator.h>
#include <cerfcore/core/fatal.h>
#include <cerfcore/core/log.h>
#include <cerfcore/socs/guest_cpu_reset.h>
#include <cerfcore/state/state_stream.h>
#include "../../peripherals/mmc/mmc_card.h"
#include "../../peripherals/peripheral_dispatcher.h"

#include <array>
#include <cstdint>
#include <vector>

namespace cerfcore {

/* Au1300 SD0 (SD/MMC card controller), PA 0x10600000 - confirmed live:
   chevy_mylink nk.exe writes 0 to +0x0C (decompiled VA 0xC0452C9C, the
   same generic MMIO-write trampoline this project has seen reused
   everywhere), right after "SDIOInitializeSlot:: Slot:0x0" and the
   HalInitDmaChannel calls assigning DBDMA channels 6/7 to SDIO0 TX/RX
   (au1300_dbdma.cpp). +0x0C is SD_ENABLE in Linux's au1100_mmc.h
   (SD0_BASE=0xB0600000, confirmed matching 0x10600000 physical), and
   writing 0 there (CE=0, R=0: controller disabled, not reset) is the
   same "disable before configuring" idiom this project has already
   seen for every other Au1300 peripheral's own init sequence.

   Register layout and bit fields (SD_TXPORT=0x00 through SD_TIMEOUT=0x38)
   are Linux's arch/mips/include/asm/mach-au1x00/au1100_mmc.h verbatim
   (fetched from the v2.6.30 kernel tree) - the Au1100-era data book this
   header cites is the only primary source found for this controller;
   Au1200/Au1300 are assumed to share it (confirmed, beyond SD_ENABLE's
   offset/bits matching the live access above, by this class now
   successfully driving SdCardBase's command state machine end to end).

   Command dispatch (SD_CMD, SD_CMDARG -> MmcCard::Command(), results into
   SD_RESP0-3) is grounded in drivers/mmc/host/au1xmmc.c (same v2.6.30
   tree): au1xmmc_send_command() builds the SD_CMD word from the opcode
   (CI), response class (RT), and issues it with SD_CMD_GO; the real
   hardware clears GO the moment the command goes out (that driver
   busy-waits "while (SD_CMD & GO) nop"), so this model clears it
   synchronously on the same write. au1xmmc_cmd_complete()'s comments
   on SD_RESP0-3 establish the hardware's 8-bit CRC-shift for long (R2,
   136-bit CID/CSD) responses, and that short (R1/R1B/R3) responses land
   in SD_RESP0 unshifted - both reproduced here (EncodeLongResponse,
   below) against SdCardBase::Command()'s clean response[0..3] (same
   128-bit, out[3]=MSB convention EncodeSdCid/EncodeSdCsdV2 already use).

   SDIO0's block data path (CT!=0 in SD_CMD) is not modeled yet - it goes
   either through DBDMA channels 6/7 (already assigned, not yet wired to
   any real transfer) or through SD_TXPORT/SD_RXPORT PIO (au1xmmc.c's
   fallback when DBDMA isn't available), and nothing in this project's
   boot trace has needed it to actually move bytes yet; Fatal::Die's on
   it below until a live trace shows which one chevy_mylink's BSP uses. */

namespace {

constexpr uint32_t kBase = 0x10600000u;
constexpr uint32_t kSize = 0x0000003Cu;  /* through SD_TIMEOUT (+0x38) */

constexpr uint32_t kOffTxPort  = 0x00u;
constexpr uint32_t kOffRxPort  = 0x04u;
constexpr uint32_t kOffConfig  = 0x08u;
constexpr uint32_t kOffEnable  = 0x0Cu;
constexpr uint32_t kOffConfig2 = 0x10u;
constexpr uint32_t kOffBlkSize = 0x14u;
constexpr uint32_t kOffStatus  = 0x18u;
constexpr uint32_t kOffDebug   = 0x1Cu;
constexpr uint32_t kOffCmd     = 0x20u;
constexpr uint32_t kOffCmdArg  = 0x24u;
constexpr uint32_t kOffResp3   = 0x28u;
constexpr uint32_t kOffResp2   = 0x2Cu;
constexpr uint32_t kOffResp1   = 0x30u;
constexpr uint32_t kOffResp0   = 0x34u;
constexpr uint32_t kOffTimeout = 0x38u;

/* SD_CMD bit definitions (au1100_mmc.h). */
constexpr uint32_t kCmdGo      = 0x00000001u;
constexpr uint32_t kCmdCtMask  = 0x000000F0u;
constexpr uint32_t kCmdCt0     = 0x00000000u;  /* no data phase */
/* CT_2 (0x20) is single-block read; CT_1/CT_3/CT_4 (write, multi-write,
   multi-read) are not modeled yet (see IssueCommand's Fatal::Die) - left
   unnamed here since an unused-but-defined constant would fail this
   project's -Werror build. */
constexpr uint32_t kCmdCt2     = 0x00000020u;  /* single-block read */
constexpr uint32_t kCmdCiMask  = 0x0000FF00u;
constexpr uint32_t kCmdCiShift = 8u;
constexpr uint32_t kCmdRtMask  = 0x00FF0000u;
constexpr uint32_t kCmdRt0     = 0x00000000u;  /* no response */
constexpr uint32_t kCmdRt2     = 0x00020000u;  /* R2: 136-bit CID/CSD */

/* HalInitDmaChannel's own naming ("Channel 6 initialized for SDIO0 TX",
   "Channel 7...SDIO0 RX") - channel 7 carries card-to-host read data
   (the host receives); channel 6 (host -> card writes) is unused until
   CT_1/CT_3 write support is added. */
constexpr uint32_t kDmaChanRx = 7u;  /* card -> host (read) */

/* SD_STATUS bit definitions (au1100_mmc.h): CR = command response ready,
   set by the hardware once a command's response (or lack of one) is
   latched into SD_RESP0-3, cleared by writing it back (write-1-to-clear,
   au1xmmc_irq()'s "au_writel(status, HOST_STATUS(host))" and
   au1xmmc_send_command()'s "au_writel(SD_STATUS_CR, ...)"). */
constexpr uint32_t kStatusCr  = 0x00010000u;
/* RAT = Response Available Timeout: the host asked for a response (RT!=0)
   and the card's protocol state machine gave none (e.g. CMD5 on a non-SDIO
   card). au1xmmc.c's STATUS_TIMEOUT macro and its CMD5-era comment on
   mmc_resp_type() establish this as the bit a real host polls to tell
   "no card" apart from "card declined to answer this particular command". */
constexpr uint32_t kStatusRat = 0x00020000u;

/* AU1300_SD0_INT, Linux arch/mips/include/asm/mach-au1x00/au1000.h (v3.5
   tree, where Au1300 support was added - absent from the v2.6.30 tree
   this file's other comments cite): "#define AU1300_SD0_INT
   (AU1300_FIRST_INT + 89)" - GPIC source 89 (bank 2 bit 25 = 64+25),
   immediately after AU1300_UART0_INT (+88) and before AU1300_USB_INT
   (+90, this project's own already-grounded kUsbIrqSource in
   au1300_ehci.cpp) - that neighbor is an independent cross-check, since
   both numbers come from the same enum.

   Without this, the guest's SD driver (like Linux's au1xmmc.c, whose
   au1xmmc_send_command() does not busy-wait for a response outside the
   single STOP_CMD case) has no way to learn a command completed - it
   waits on an interrupt-signalled event that nothing ever sets, and the
   whole SD mount thread stalls forever after the first command. Found
   live: CMD5 got its correct RAT timeout response, and the driver never
   issued another SD_CMD for the rest of a 20 s boot. */
constexpr int kSd0IrqSource = 89;

class Au1300Sd0 : public Peripheral {
public:
    using Peripheral::Peripheral;

    bool ShouldRegister() override {
        auto* bd = emu_.TryGet<BoardContext>();
        return bd && bd->GetSocId() == SocId::Au1300;
    }

    void OnReady() override {
        irq_   = &emu_.Get<Au1300Irq>();
        dbdma_ = &emu_.Get<Au1300Dbdma>();
        emu_.Get<GuestCpuReset>().RegisterResetListener([this](ResetLineKind) {
            regs_.fill(0u);
            UpdateIrq();
        });
        emu_.Get<PeripheralDispatcher>().Register(this);
    }

    uint32_t MmioBase() const override { return kBase; }
    uint32_t MmioSize() const override { return kSize; }

    uint32_t ReadWord(uint32_t addr) override {
        const uint32_t off = addr - kBase;
        switch (off) {
            case kOffTxPort: case kOffRxPort: case kOffConfig: case kOffEnable:
            case kOffConfig2: case kOffBlkSize: case kOffStatus: case kOffDebug:
            case kOffCmd: case kOffCmdArg: case kOffResp3: case kOffResp2:
            case kOffResp1: case kOffResp0: case kOffTimeout:
                return regs_[off / 4u];
            default: HaltUnsupportedAccess("ReadWord", addr, 0);
        }
    }

    void WriteWord(uint32_t addr, uint32_t value) override {
        const uint32_t off = addr - kBase;
        switch (off) {
            case kOffTxPort: case kOffRxPort: case kOffEnable:
            case kOffConfig2: case kOffBlkSize: case kOffDebug:
            case kOffCmdArg: case kOffResp3: case kOffResp2:
            case kOffResp1: case kOffResp0: case kOffTimeout:
                regs_[off / 4u] = value;
                return;
            case kOffConfig:
                /* au1xmmc.c's AU1XMMC_INTERRUPTS write at reset reuses this
                   same register's bits (SD_CONFIG_CR/RAT/...) as the IRQ
                   enable mask for the identically-named SD_STATUS bits -
                   the project's own IRQ_ON/IRQ_OFF helpers in that driver
                   only ever touch SD_CONFIG, never a separate mask
                   register, so there is none to model. */
                regs_[off / 4u] = value;
                UpdateIrq();
                return;
            case kOffCmd:
                /* SD_CMD_GO self-clears the instant the command goes on the
                   line (au1xmmc.c busy-waits for this); this model issues
                   the command synchronously, so it is already clear. */
                regs_[off / 4u] = value & ~kCmdGo;
                if ((value & kCmdGo) != 0u) IssueCommand(value);
                return;
            case kOffStatus:
                /* Write-1-to-clear, same SET/CLR idiom this project's other
                   status registers (USB_CTL's INT_STATUS, DBDMA) use;
                   confirmed by the live write of 0xFFFFFFFF ("clear all")
                   right after init, decompiled VA 0xC09B2B8C. */
                regs_[off / 4u] &= ~value;
                UpdateIrq();
                return;
            default: HaltUnsupportedAccess("WriteWord", addr, value);
        }
    }

    void SaveState(StateWriter& w) override { w.WriteBytes("regs", regs_.data(), sizeof(regs_)); }
    void RestoreState(StateReader& r) override { r.ReadBytes("regs", regs_.data(), sizeof(regs_)); }

private:
    MmcCard* CardForSlot() {
        auto* card = emu_.TryGet<MmcCard>();
        return (card != nullptr && card->SlotIndex() == 0u) ? card : nullptr;
    }

    void IssueCommand(uint32_t cmd_word) {
        const uint32_t ct = cmd_word & kCmdCtMask;
        if (ct != kCmdCt0 && ct != kCmdCt2) {
            emu_.Get<Fatal>().Die(
                "Au1300 SD0: SD_CMD 0x%08X requests a data phase (CT=0x%X) - "
                "only single-block read (CT_2) is modeled so far",
                cmd_word, ct);
        }

        const auto index = static_cast<uint8_t>((cmd_word & kCmdCiMask) >> kCmdCiShift);
        const uint32_t rt = cmd_word & kCmdRtMask;

        MmcCard* card = CardForSlot();
        if (card == nullptr) {
            emu_.Get<Fatal>().Die(
                "Au1300 SD0: CMD%u issued with no card in slot 0 - an empty "
                "SD slot is not modeled", static_cast<unsigned>(index));
        }

        uint32_t resp[4] = {0u, 0u, 0u, 0u};
        const uint32_t argument = regs_[kOffCmdArg / 4u];
        const MmcCommandResult result = card->Command(index, argument, resp);

        /* Trace instrument (chevy_mylink SD mount investigation): every
           command this controller dispatches, since nothing else in this
           boot logs SD0 traffic and the guest's own command sequence past
           CMD5 is otherwise invisible. */
        LOG(Boot, "Au1300 SD0: CMD%u arg=0x%08X rt=0x%06X -> result=%d resp0=0x%08X\n",
            static_cast<unsigned>(index), argument, rt, static_cast<int>(result), resp[0]);

        switch (result) {
            case MmcCommandResult::NoResponse:
                if (rt == kCmdRt0) {
                    /* Host asked for no response and the card gave none -
                       e.g. CMD0, which has no response in the protocol. */
                    regs_[kOffStatus / 4u] |= kStatusCr;
                } else {
                    /* Host asked for a response and the card gave none -
                       e.g. CMD5 (IO_SEND_OP_COND) on this non-SDIO card,
                       which the Physical Layer Simplified Spec's card
                       identification flow (Figure 4-2) expects a real SD
                       host to read as "not SDIO" via a response timeout,
                       not as a protocol error. au1xmmc.c's STATUS_TIMEOUT
                       == SD_STATUS_RAT confirms RAT is that timeout bit. */
                    regs_[kOffStatus / 4u] |= kStatusRat;
                }
                break;
            case MmcCommandResult::Short:
                if (rt == kCmdRt0 || rt == kCmdRt2) {
                    emu_.Get<Fatal>().Die(
                        "Au1300 SD0: CMD%u answered with a short response "
                        "while SD_CMD 0x%08X asks for response type 0x%06X",
                        static_cast<unsigned>(index), cmd_word, rt);
                }
                regs_[kOffResp0 / 4u] = resp[0];
                regs_[kOffStatus / 4u] |= kStatusCr;
                if (ct == kCmdCt2) MoveReadBlock(card, index);
                break;
            case MmcCommandResult::Long:
                if (rt != kCmdRt2) {
                    emu_.Get<Fatal>().Die(
                        "Au1300 SD0: CMD%u answered with a long response "
                        "while SD_CMD 0x%08X asks for response type 0x%06X",
                        static_cast<unsigned>(index), cmd_word, rt);
                }
                EncodeLongResponse(resp);
                regs_[kOffStatus / 4u] |= kStatusCr;
                break;
        }
        UpdateIrq();
    }

    /* Moves the block the command just produced (card->ReadData()) to the
       guest over DBDMA channel 7 (SDIO0 RX), then ends the data phase the
       same way CMD17/18 leave SdCardBase in SdState::Data expecting.
       Evidence this is the right channel/ordering: channel 7's doorbell
       rang once at boot (au1300_dbdma.cpp's grounding comment), and
       au1xmmc_prepare_data() always arms the descriptor before
       au1xmmc_send_command() issues the SD_CMD that triggers it, so the
       descriptor this reads is expected to already be valid by now. */
    void MoveReadBlock(MmcCard* card, uint8_t index) {
        std::vector<uint8_t> data = card->ReadData();
        if (data.empty()) {
            emu_.Get<Fatal>().Die(
                "Au1300 SD0: CMD%u's SD_CMD asked for a single-block read "
                "but the card produced no data", static_cast<unsigned>(index));
        }
        dbdma_->TransferBlock(kDmaChanRx, /*to_host=*/true, data);
        card->EndDataPhase();
    }

    /* AU1300_SD0_INT fires whenever an enabled SD_STATUS bit is set -
       SD_CONFIG doubles as that enable mask (see the kOffConfig write
       case above). */
    void UpdateIrq() {
        const bool pending = (regs_[kOffStatus / 4u] & regs_[kOffConfig / 4u]) != 0u;
        if (pending) irq_->AssertIrq(kSd0IrqSource);
        else         irq_->DeAssertIrq(kSd0IrqSource);
    }

    /* au1xmmc_cmd_complete(): "The CRC is omitted from the response, so
       really we only got 120 bytes, but the engine expects 128 bits, so
       we have to shift things up": r[i] = SD_RESP3,RESP2,RESP1,RESP0 in
       that order; driver_resp[i] = (r[i]&0xFFFFFF)<<8 | (r[i+1]>>24) for
       i<3, driver_resp[3] = (r[3]&0xFFFFFF)<<8. driver_resp[0] is the
       most-significant word (MMC core convention), matching this
       project's clean[3] (EncodeSdCid/EncodeSdCsdV2's out[3]=MSB). This
       inverts that formula to recover the raw register contents; each
       register's otherwise-unconstrained top byte (never read back by
       the formula) is set from the adjacent clean word's low byte, or 0
       at the two ends where there is no adjacent word to take it from. */
    void EncodeLongResponse(const uint32_t clean[4]) {
        regs_[kOffResp3 / 4u] = (clean[3] >> 8) & 0x00FFFFFFu;
        regs_[kOffResp2 / 4u] = ((clean[2] >> 8) & 0x00FFFFFFu) | ((clean[3] & 0xFFu) << 24u);
        regs_[kOffResp1 / 4u] = ((clean[1] >> 8) & 0x00FFFFFFu) | ((clean[2] & 0xFFu) << 24u);
        regs_[kOffResp0 / 4u] = ((clean[0] >> 8) & 0x00FFFFFFu) | ((clean[1] & 0xFFu) << 24u);
    }

    Au1300Irq*                        irq_   = nullptr;
    Au1300Dbdma*                      dbdma_ = nullptr;
    std::array<uint32_t, kSize / 4u> regs_{};
};

}  /* namespace */

REGISTER_SERVICE(Au1300Sd0);

}
