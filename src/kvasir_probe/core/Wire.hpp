#pragma once
// The probe's end of the wire protocol (uc_log/probe/Wire.hpp): the messages with the SDK's static containers, and
// the proof that every one of them fits a frame.
#include <cstddef>
#include <cstdint>
#include <kvasir/Util/ContainerFamily.hpp>
#include <uc_log/probe/Wire.hpp>

namespace KvasirProbe {

using W = uc_log::probe::Wire<Kvasir::StaticContainers>;

namespace Limit = uc_log::probe::Limit;
using uc_log::probe::AccessKind;
using uc_log::probe::AccessOp;
using uc_log::probe::AddressMode;
using uc_log::probe::BootWords;
using uc_log::probe::Chip;
using uc_log::probe::CoreState;
using uc_log::probe::Counters;
using uc_log::probe::DebugKey;
using uc_log::probe::Failure;
using uc_log::probe::Frame;
using uc_log::probe::Freeing;
using uc_log::probe::FreeStep;
using uc_log::probe::Ipv4;
using uc_log::probe::KiloHertz;
using uc_log::probe::Micros;
using uc_log::probe::Millis;
using uc_log::probe::PcCount;
using uc_log::probe::PlaceStart;
using uc_log::probe::Preamble;
using uc_log::probe::ProbeTime;
using uc_log::probe::ProfileEnd;
using uc_log::probe::ProfileMode;
using uc_log::probe::ProfileTotals;
using uc_log::probe::RawAnswer;
using uc_log::probe::RawOp;
using uc_log::probe::Refusal;
using uc_log::probe::ResetKind;
using uc_log::probe::Restart;
using uc_log::probe::RttChange;
using uc_log::probe::RttResume;
using uc_log::probe::RttRing;
using uc_log::probe::RunEnded;
using uc_log::probe::schemaHash;
using uc_log::probe::SessionChange;
using uc_log::probe::SettingField;
using uc_log::probe::StartedBy;
using uc_log::probe::TargetChange;
using uc_log::probe::WaitFor;
using uc_log::probe::WriteWord;

static_assert(W::fits,
              "a Request, an Answer or a Block of the probe's containers is longer than a frame");
static_assert(aglio::maxSerializedSizeV<W::ProfileCounts,
                                        std::uint32_t>
                  <= aglio::maxSerializedSizeV<W::RttData,
                                               std::uint32_t>
                && aglio::maxSerializedSizeV<W::ProfileSamples,
                                             std::uint32_t>
                     <= aglio::maxSerializedSizeV<W::RttData,
                                                  std::uint32_t>,
              "a profile's blocks make a stream's buffers no longer than the log's blocks do");

}   // namespace KvasirProbe
