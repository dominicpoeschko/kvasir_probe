#pragma once
// What the probe keeps of a client that drives the debug wire itself, transfer by transfer (CMSIS-DAP, CmsisDap.hpp):
// the debug port registers it wrote that the probe's own sessions write too, and of the access ports of the two cores
// - which the probe's sessions use - enough to know the register an access reaches. Service.hpp hands the wire between
// that client and its own sessions with it:
//   - before the probe's own turn: DPBANKSEL 0 and overrun detection on again (Kvasir::Swd::Dap needs both), and the
//     CSW and TAR of the core access ports the client used read, to be put back;
//   - before the client's next turn: those CSW and TAR, its CTRL/STAT and its SELECT back, and its data phase.
// A read of a core's DHCSR is told apart here, so that DHCSR.S_RESET_ST is one bit for every session (Service.hpp).
// So is a write of the RP-AP's CTRL: a client that has set RESCUE_RESTART there and not cleared it again holds the chip
// in reset (RP2350 datasheet Table 100: "write to 1 to put the chip in reset then write to 0 to restart the chip"),
// between two of its commands. No access port of a core answers then, so the hand-over above cannot be made: the
// probe's sessions wait (Service::guestKeepsChip).
// And a write that shows the client at work on the target, not only watching it (works()): Service::guestWorks.
//
// The facts: SELECT holds the address of an access port register but its low four bits, and DPBANKSEL there
// (IHI 0074E B2.2.11); CTRL/STAT is at 0x4 with DPBANKSEL 0 (Table B2-3); a line reset sets DPBANKSEL to 0 (B4.3.3).
// A MEM-AP's TAR moves by the access size behind a DRW access with CSW.AddrInc 0b01 (C2.2.2), never behind BD0-BD3,
// which reach (TAR[31:4] << 4) + n x 4 ("Banked Data Registers, BD0 to BD3", C2.2).
#include "kvasir_probe/core/Wire.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <kvasir/Swd/CortexM.hpp>
#include <kvasir/Swd/Phy.hpp>
#include <kvasir/Swd/Protocol.hpp>
#include <kvasir/Swd/targets/Rp2350.hpp>
#include <optional>

namespace KvasirProbe {

struct GuestWire {
    /// The access ports the probe's own sessions use: those of the RP2350's cores.
    static constexpr std::array<std::uint32_t, Limit::cores> coreAps{
      Kvasir::Swd::Rp2350::Ap::core0,
      Kvasir::Swd::Rp2350::Ap::core1};

    struct Port {
        bool touched{};   // the client reached it since its connect
        // what CSW and TAR hold as far as the client's own accesses tell
        std::optional<std::uint32_t> csw{};
        std::optional<std::uint32_t> tar{};
        // read before the probe's own turn, for the client's next
        std::optional<std::uint32_t> savedCsw{};
        std::optional<std::uint32_t> savedTar{};
    };

    std::optional<std::uint32_t>   select{};     // the client's last SELECT write
    std::optional<std::uint32_t>   ctrlStat{};   // its last CTRL/STAT write
    Kvasir::Swd::DataPhase         phase{Kvasir::Swd::DataPhase::always};
    std::array<Port, Limit::cores> ports{};
    bool keepsChip{};   // RP-AP CTRL.RESCUE_RESTART is set: the chip is held in reset
    bool wrote{};       // a write of works() was taken: Service looks and clears it
    bool last{};        // the client used the wire last
    bool yielded{};     // the probe's sessions used it since
    // A transfer of the client's was answered FAULT and no ABORT write of its cleared the sticky flags since: they FAULT
    // every access but a DPIDR or CTRL/STAT read and an ABORT write (IHI 0074E B4.2.4), the hand-over's too.
    bool faulted{};
    // CTRL/STAT's sticky flags the hand-over cleared for the probe's turn: still the client's, shown in its CTRL/STAT
    // reads until its own ABORT write clears them.
    std::uint32_t sticky{};

    /// The register address A[3:2] of a request (bits 3 and 4 of its byte, Protocol.hpp request()).
    static constexpr std::uint8_t addressOf(std::uint8_t request) {
        return static_cast<std::uint8_t>((((request >> 3U) & 1U) << 2U)
                                         | (((request >> 4U) & 1U) << 3U));
    }

    /// The ABORT bits that clear these CTRL/STAT sticky flags (B2.2.1, B2.2.3).
    static constexpr std::uint32_t abortFor(std::uint32_t flags) {
        namespace Dp = Kvasir::Swd::Dp;
        return ((flags & Dp::CtrlStat::stickyCmp) != 0 ? Dp::Abort::stkCmpClr : 0U)
             | ((flags & Dp::CtrlStat::stickyErr) != 0 ? Dp::Abort::stkErrClr : 0U)
             | ((flags & Dp::CtrlStat::wdataErr) != 0 ? Dp::Abort::wdErrClr : 0U)
             | ((flags & Dp::CtrlStat::stickyOrun) != 0 ? Dp::Abort::orunErrClr : 0U);
    }

    /// The CTRL/STAT sticky flags these ABORT bits clear.
    static constexpr std::uint32_t clearedBy(std::uint32_t abort) {
        namespace Dp = Kvasir::Swd::Dp;
        return ((abort & Dp::Abort::stkCmpClr) != 0 ? Dp::CtrlStat::stickyCmp : 0U)
             | ((abort & Dp::Abort::stkErrClr) != 0 ? Dp::CtrlStat::stickyErr : 0U)
             | ((abort & Dp::Abort::wdErrClr) != 0 ? Dp::CtrlStat::wdataErr : 0U)
             | ((abort & Dp::Abort::orunErrClr) != 0 ? Dp::CtrlStat::stickyOrun : 0U);
    }

    /// What a read of the client's that was acknowledged OK hands it: CTRL/STAT with the flags the hand-over cleared.
    [[nodiscard]] constexpr std::uint32_t shown(Kvasir::Swd::Transfer const& t,
                                                std::uint32_t                data) const {
        bool const ctrlStatRead = !t.isAccessPort() && t.isRead()
                               && addressOf(t.request) == Kvasir::Swd::Dp::ctrlStat && bankZero();
        return ctrlStatRead ? data | sticky : data;
    }

    /// A transfer of the client's was acknowledged OK (a read: its access was made, its value may come later). The
    /// core whose DHCSR it read, if it was a read of one.
    constexpr std::optional<std::uint8_t> took(Kvasir::Swd::Transfer const& t) {
        namespace Dp       = Kvasir::Swd::Dp;
        namespace Reg      = Kvasir::Swd::MemApRegister;
        auto const address = addressOf(t.request);
        if(!t.isAccessPort()) {
            if(!t.isRead() && address == Dp::abort) {
                sticky &= ~clearedBy(t.data);
                if((t.data & (Dp::Abort::stkErrClr | Dp::Abort::wdErrClr)) != 0) {
                    faulted = false;
                }
            } else if(!t.isRead() && address == Dp::select) {
                select = t.data;
            } else if(!t.isRead() && address == Dp::ctrlStat && bankZero()) {
                ctrlStat = t.data;
            }
            return std::nullopt;
        }
        if(!select) {
            // which port it reached is not known: any of them, with what it holds
            for(auto& p : ports) {
                p.touched = true;
                p.csw.reset();
                p.tar.reset();
            }
            return std::nullopt;
        }
        std::uint32_t const at     = (*select & ~0xFU) | address;
        std::uint32_t const offset = at & 0xFFFU;
        if(at == Kvasir::Swd::Rp2350::RpAp::ctrl && !t.isRead()) {
            keepsChip = (t.data & Kvasir::Swd::Rp2350::RpAp::ctrlRescueRestart) != 0;
            wrote     = true;
            return std::nullopt;
        }
        for(std::size_t i = 0; i != coreAps.size(); ++i) {
            if((at & ~0xFFFU) != coreAps[i]) { continue; }
            auto& p   = ports[i];
            p.touched = true;
            if(offset == Reg::csw) {
                if(!t.isRead()) { p.csw = t.data; }
                return std::nullopt;
            }
            if(offset == Reg::tar) {
                if(!t.isRead()) { p.tar = t.data; }
                return std::nullopt;
            }
            bool reads = false;
            if(offset == Reg::drw) {
                reads = t.isRead() && p.tar == Kvasir::Swd::Scs::dhcsr && wordSized(p.csw);
                wrote = wrote || (!t.isRead() && works(p.tar));
                advance(p);
            } else if(offset >= bd0 && offset < bd0 + 0x10U) {
                reads = t.isRead() && p.tar
                     && ((*p.tar & ~0xFU) | (offset - bd0)) == Kvasir::Swd::Scs::dhcsr
                     && wordSized(p.csw);
                wrote = wrote
                     || (!t.isRead()
                         && works(p.tar ? std::optional{(*p.tar & ~0xFU) | (offset - bd0)}
                                        : std::nullopt));
            }
            return reads ? std::optional{static_cast<std::uint8_t>(i)} : std::nullopt;
        }
        return std::nullopt;
    }

    /// The client drove a line reset: DPBANKSEL is 0 (B4.3.3).
    constexpr void lineReset() {
        if(select) { *select &= ~0xFU; }
    }

    /// SELECT as the client wants it, or unknown: DPBANKSEL is not known to be 0.
    [[nodiscard]] constexpr bool bankZero() const { return !select || (*select & 0xFU) == 0; }

    /// Whether a write to this address is work on the target - memory (a load, a flash routine's code and data, a
    /// peripheral), a core register (DCRDR: how a routine is called) or a reset (AIRCR) - and not what a debugger that
    /// watches, halts and steps writes: the rest of the core's own registers (0xE000'0000 up, DDI 0553B B8.1:
    /// DHCSR, DCRSR, DEMCR, the breakpoint unit). Not known where: work.
    static constexpr bool works(std::optional<std::uint32_t> at) {
        namespace Scs = Kvasir::Swd::Scs;
        return !at || *at < 0xE000'0000U || *at == Scs::dcrdr || *at == Scs::aircr;
    }

private:
    static constexpr std::uint32_t bd0 = Kvasir::Swd::MemApRegister::bd0;

    static constexpr bool wordSized(std::optional<std::uint32_t> const& csw) {
        return csw
            && (*csw & Kvasir::Swd::MemApRegister::Csw::sizeMask)
                 == Kvasir::Swd::MemApRegister::Csw::sizeWord;
    }

    // DRW accessed: TAR by the access size with AddrInc single (C2.2.2), on the 10 bits the increment is guaranteed
    // for; packed or a size this does not know: not known any more.
    static constexpr void advance(Port& p) {
        namespace Csw = Kvasir::Swd::MemApRegister::Csw;
        if(!p.tar) { return; }
        if(!p.csw) {
            p.tar.reset();
            return;
        }
        auto const inc = *p.csw & Csw::addrIncMask;
        if(inc == Csw::addrIncOff) { return; }
        auto const size = *p.csw & Csw::sizeMask;
        if(inc != Csw::addrIncSingle || size > Csw::sizeWord) {
            p.tar.reset();
            return;
        }
        std::uint32_t const step = 1U << size;
        p.tar                    = (*p.tar & ~0x3FFU) | ((*p.tar + step) & 0x3FFU);
    }
};

}   // namespace KvasirProbe
