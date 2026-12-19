#include "LA9310_OFDMReceiver.h"

#include "chips/LA9310/firmware/LA9310_FW_Impl.h"
#include "chips/LA9310/firmware/iqplayer_commands.h"
#include "chips/LA9310/firmware/ofdm_rx_if.h"
#include "chips/LA9310/firmware/vspa_memorymap.h"
#include "chips/LA9310/vspa/VSPA_mailbox.h"
#include "comms/PCIe/LA9310_PCIe.h"
#include "limesuiteng/Logger.h"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <thread>

namespace lime {

static constexpr uint32_t vspa_cpu_id = 0;
static constexpr uint32_t vspa_mbox_id = 0;
static constexpr uint32_t dmem_line_words = 32; ///< the firmware DMAs whole 128 byte DMEM lines

static_assert(sizeof(ofdm_config_t) == 14 * 4, "VSPA layout");
static_assert(sizeof(ofdm_status_t) == 26 * 4, "VSPA layout");

/// Interface 2: one pipe, the config without pipes and the status without what interface 3 appended. The host writes
/// and reads only those fields of it: what follows them in DMEM is other data.
static constexpr uint32_t ofdm_if_version_2 = 0x4F460002u;
/// Interface 3: as 4, without the skipped runs (pipe_skip_from_lo, pipe_skip_to_lo): it posts a record per lost symbol
static constexpr uint32_t ofdm_if_version_3 = 0x4F460003u;
static constexpr size_t ofdm_v2_status_words = 14;
static_assert(offsetof(ofdm_status_t, pipes) == ofdm_v2_status_words * 4, "VSPA layout");
static_assert(sizeof(ofdm_trailer_t) == OFDM_TRAILER_WORDS * 4, "VSPA layout");

/// @brief The record as the firmware lays it out (ofdm_rx_if.h): the whole FFT output at word OFDM_BAND_OFFSET, the
/// trailer right after it, whole DMEM lines.
static void RecordLayout(uint32_t& recordWords, uint32_t& bandOffsetWords)
{
    recordWords = (OFDM_BAND_OFFSET + OFDM_BAND_WORDS + OFDM_TRAILER_WORDS + dmem_line_words - 1) & ~(dmem_line_words - 1);
    bandOffsetWords = OFDM_BAND_OFFSET;
}

static uint32_t BitReverse10(uint32_t x)
{
    uint32_t r = 0;
    for (int b = 0; b < 10; ++b, x >>= 1)
        r = (r << 1) | (x & 1);
    return r;
}

/// @brief Sign-magnitude 16 bit (VSPA assembly kernels' format) to two's complement
static inline int16_t FromSM16(uint32_t v)
{
    const int32_t magnitude = v & 0x7FFF;
    return static_cast<int16_t>((v & 0x8000) ? -magnitude : magnitude);
}

static inline uint64_t Join(uint32_t lo, uint32_t hi)
{
    return (static_cast<uint64_t>(hi) << 32) | lo;
}

LA9310_OFDMReceiver::LA9310_OFDMReceiver(std::shared_ptr<LA9310_FW_Impl> fw, std::shared_ptr<LA9310_PCIe> pcie)
    : fw(fw)
    , pcie(pcie)
{
}

LA9310_OFDMReceiver::~LA9310_OFDMReceiver()
{
    Stop();
    FreeRing();
}

bool LA9310_OFDMReceiver::IsSupported(LA9310_FW_Impl& fw)
{
    return fw.GetVSPAHIF(VSPA_MMAP_OFDM_CONFIG) != nullptr && fw.GetVSPAHIF(VSPA_MMAP_OFDM_STATUS) != nullptr;
}

void LA9310_OFDMReceiver::FreeRing()
{
    if (ring.size())
    {
        // a record DMA the firmware started before it stopped lasts a few microseconds
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        pcie->FreeDMABuffer(ring);
        ring = DMA_Buffer();
    }
}

OpStatus LA9310_OFDMReceiver::Command(uint32_t opcode, uint32_t msbData, uint32_t lsb)
{
    if (!fw->mailbox)
        return OpStatus::NotConnected;
    const uint32_t msb = (opcode << 24) | (msbData & 0xFFFFFF);
    uint64_t response = 0;
    OpStatus status = fw->mailbox->Message(vspa_cpu_id, vspa_mbox_id, (static_cast<uint64_t>(msb) << 32) | lsb, &response);
    if (status != OpStatus::Success)
        return status;
    // VSPA lime_Result codes match OpStatus values
    return static_cast<OpStatus>(static_cast<int32_t>(response & 0xFFFFFFFF));
}

OpStatus LA9310_OFDMReceiver::Start(const Config& config)
{
    std::lock_guard<std::mutex> lock(mutex);
    volatile ofdm_config_t* vcfg = static_cast<volatile ofdm_config_t*>(fw->GetVSPAHIF(VSPA_MMAP_OFDM_CONFIG));
    const volatile ofdm_status_t* vstatus = static_cast<const volatile ofdm_status_t*>(fw->GetVSPAHIF(VSPA_MMAP_OFDM_STATUS));
    if (!vcfg || !vstatus)
        return ReportError(OpStatus::NotSupported, "OFDM receiver: the loaded VSPA firmware has no OFDM path");
    // Older OFDM firmware has a shorter config: writing this one would overwrite what follows it in DMEM
    const uint32_t version = vstatus->version;
    if (version != OFDM_IF_VERSION && version != ofdm_if_version_3 && version != ofdm_if_version_2)
        return ReportError(OpStatus::NotSupported,
            "OFDM receiver: the VSPA firmware's OFDM interface is 0x%08X, this LimeSuiteNG needs 0x%08X, 0x%08X or 0x%08X",
            version,
            OFDM_IF_VERSION,
            ofdm_if_version_3,
            ofdm_if_version_2);
    const bool v3 = version != ofdm_if_version_2; // interface 3 or later
    const uint32_t firmwarePipes = v3 ? vstatus->pipes : 1;
    const uint32_t nchannels = config.channels ? config.channels : 1;
    if (nchannels > firmwarePipes || nchannels > OFDM_MAX_PIPES)
        return ReportError(OpStatus::NotSupported,
            "OFDM receiver: %u channels, the loaded VSPA firmware demodulates %u",
            nchannels,
            firmwarePipes);
    if (config.fftSize != OFDM_N)
        return ReportError(OpStatus::NotSupported, "OFDM receiver: FFT size %u, only %u is supported", config.fftSize, OFDM_N);
    if (config.activeBins == 0 || (config.activeBins & 1) || config.activeBins > OFDM_MAX_BINS ||
        config.ringSymbols < 2 * OFDM_MAX_SYMBOLS_PER_GO || (config.ringSymbols & (config.ringSymbols - 1)) ||
        config.inputShift != 0 || config.longCPPeriod == 0)
        return ReportError(OpStatus::InvalidValue,
            "OFDM receiver: %u active bins, ring of %u symbols, input shift %u (must be 0), long CP period %u",
            config.activeBins,
            config.ringSymbols,
            config.inputShift,
            config.longCPPeriod);

    // A restart first stops the firmware, so that it no longer writes the old ring
    OpStatus status = Command(MBOX_OPC_OFDM_STOP, 0, 0);
    if (status != OpStatus::Success)
        return ReportError(status, "OFDM receiver: stop command failed");

    uint32_t recordWords = 0, bandOffset = 0;
    RecordLayout(recordWords, bandOffset);
    // one ring per channel, back to back
    const size_t ringBytes = static_cast<size_t>(recordWords) * 4 * config.ringSymbols * nchannels;
    if (ring.size() < ringBytes)
    {
        FreeRing();
        // Cached: the CPU reads a whole record per symbol, one uncached load per word would take longer than a symbol.
        // Read() polls the VSPA's progress instead, and syncs a record only once it is due.
        status = pcie->AllocDMABuffer(ringBytes, ring, DMAPool::Cached, DMADirection::FromDevice);
        if (status != OpStatus::Success)
        {
            ring = DMA_Buffer();
            return ReportError(status, "OFDM receiver: no DMA memory for a ring of %zu bytes", ringBytes);
        }
    }
    // An empty slot has no trailer magic: not yet demodulated
    memset(ring.va<void>(), 0, ring.size());
    pcie->DMA_SyncForDevice(ring);

    vcfg->nbins = config.activeBins;
    vcfg->cp_short = config.cpShort;
    vcfg->cp_long = config.cpLong;
    vcfg->long_period = config.longCPPeriod;
    vcfg->window_backoff = config.windowBackoff;
    vcfg->host_ring_addr = static_cast<uint32_t>(ring.endpoint_pa());
    vcfg->host_ring_slots = config.ringSymbols;
    vcfg->anchor_ts_lo = static_cast<uint32_t>(config.anchorTimestamp);
    vcfg->anchor_ts_hi = static_cast<uint32_t>(config.anchorTimestamp >> 32);
    vcfg->anchor_sym_lo = static_cast<uint32_t>(config.anchorSymbol);
    vcfg->anchor_sym_hi = static_cast<uint32_t>(config.anchorSymbol >> 32);
    vcfg->input_shift = 0;
    vcfg->anchor_phase = static_cast<uint32_t>(config.anchorSymbol % config.longCPPeriod);
    if (v3)
        vcfg->pipes = nchannels;
    // The configuration and the mailbox are separate PCIe targets: nothing keeps the START message behind the writes
    // above, and the VSPA sometimes refused a configuration it read half written. Reading it back waits for them.
    std::atomic_thread_fence(std::memory_order_seq_cst);
    if (vcfg->nbins != config.activeBins || vcfg->cp_short != config.cpShort || vcfg->cp_long != config.cpLong ||
        vcfg->long_period != config.longCPPeriod || vcfg->window_backoff != config.windowBackoff ||
        vcfg->host_ring_addr != static_cast<uint32_t>(ring.endpoint_pa()) || vcfg->host_ring_slots != config.ringSymbols ||
        vcfg->anchor_ts_lo != static_cast<uint32_t>(config.anchorTimestamp) ||
        vcfg->anchor_ts_hi != static_cast<uint32_t>(config.anchorTimestamp >> 32) ||
        vcfg->anchor_sym_lo != static_cast<uint32_t>(config.anchorSymbol) ||
        vcfg->anchor_sym_hi != static_cast<uint32_t>(config.anchorSymbol >> 32) || vcfg->input_shift != 0 ||
        vcfg->anchor_phase != static_cast<uint32_t>(config.anchorSymbol % config.longCPPeriod) ||
        (v3 && vcfg->pipes != nchannels))
        return ReportError(OpStatus::Error, "OFDM receiver: the configuration written to the VSPA does not read back");

    status = Command(MBOX_OPC_OFDM_START, 0, 0);
    if (status != OpStatus::Success)
        return ReportError(status, "OFDM receiver: the VSPA refused the configuration");
    if (vstatus->record_bytes != recordWords * 4 || vstatus->band_offset_words != bandOffset)
    {
        Command(MBOX_OPC_OFDM_STOP, 0, 0);
        return ReportError(OpStatus::Error,
            "OFDM receiver: record layout mismatch, VSPA %u bytes band at word %u, host %u bytes band at word %u",
            vstatus->record_bytes,
            vstatus->band_offset_words,
            recordWords * 4,
            bandOffset);
    }
    slots = config.ringSymbols;
    channels = nchannels;
    perPipeStatus = v3 && firmwarePipes > 1;
    skipStatus = perPipeStatus && version == OFDM_IF_VERSION;
    anchorSymbol = config.anchorSymbol;
    recordBytes = recordWords * 4;
    bandOffsetWords = bandOffset;
    nbins = config.activeBins;
    // The FFT output is in bit-reversed order; band bin j is FFT bin (N - nbins/2 + j) % N
    bandIndex.resize(nbins);
    for (uint32_t j = 0; j < nbins; ++j)
        bandIndex[j] = static_cast<uint16_t>(BitReverse10((OFDM_N - nbins / 2 + j) & (OFDM_N - 1)));
    deviceStatus = vstatus;
    return OpStatus::Success;
}

OpStatus LA9310_OFDMReceiver::Shift(uint64_t fromSymbol, int32_t deltaSamples)
{
    if (deltaSamples < -(1 << 23) || deltaSamples >= (1 << 23))
        return ReportError(OpStatus::OutOfRange, "OFDM receiver: shift of %i samples", deltaSamples);
    std::lock_guard<std::mutex> lock(mutex);
    return Command(MBOX_OPC_OFDM_SHIFT, static_cast<uint32_t>(deltaSamples), static_cast<uint32_t>(fromSymbol));
}

OpStatus LA9310_OFDMReceiver::Stop()
{
    std::lock_guard<std::mutex> lock(mutex);
    if (!fw->GetVSPAHIF(VSPA_MMAP_OFDM_CONFIG))
        return OpStatus::Success; // firmware replaced meanwhile
    return Command(MBOX_OPC_OFDM_STOP, 0, 0);
}

/// @brief The next symbol the VSPA demodulates on the pipe: the records before it are posted (or on their way)
static inline uint32_t PipeProgress(const volatile ofdm_status_t* status, bool perPipe, uint8_t pipe)
{
    return perPipe ? status->pipe_next_sym_lo[pipe] : status->next_sym_lo;
}

IOFDMReceiver::ReadResult LA9310_OFDMReceiver::ReadChannel(uint64_t symbol, uint8_t channel, complex16_t* bins, uint64_t* timestamp)
{
    if (!slots || !deviceStatus || channel >= channels)
        return ReadResult::Lost;
    // Not on this timeline (a restart cleared the ring): waiting for it would last until the ring wrapped
    if (symbol < anchorSymbol)
        return ReadResult::Lost;
    const uint32_t symLo = static_cast<uint32_t>(symbol);
    // The VSPA publishes the next symbol it will demodulate once the records before it are on their way: until then
    // there is nothing to sync. One PCIe read.
    const int32_t done = static_cast<int32_t>(PipeProgress(deviceStatus, perPipeStatus, channel) - symLo); // modulo 2^32
    if (done <= 0)
        return ReadResult::NotYet;
    // Firmwares with several pipes skip runs of lost symbols without records: the pipe's last run is published before
    // the pipe's progress moves past it. (An older run, overwritten since, ends as a slot overrun below.)
    if (skipStatus)
    {
        const uint32_t skipFrom = deviceStatus->pipe_skip_from_lo[channel];
        const uint32_t skipTo = deviceStatus->pipe_skip_to_lo[channel];
        if (static_cast<int32_t>(symLo - skipFrom) >= 0 && static_cast<int32_t>(symLo - skipTo) < 0)
            return ReadResult::Lost;
    }
    // The slot is reused for symbol + slots: it is gone once the VSPA can have started on that one (it demodulates up
    // to OFDM_MAX_SYMBOLS_PER_GO symbols past the one it has published)
    if (static_cast<uint32_t>(done) + OFDM_MAX_SYMBOLS_PER_GO > slots)
        return ReadResult::Lost;

    const uint32_t slot = channel * slots + (symLo & (slots - 1));
    const DMA_Buffer record = ring.subspan(static_cast<size_t>(slot) * recordBytes, recordBytes);
    pcie->DMA_SyncForCPU(record);
    const ofdm_trailer_t* t = reinterpret_cast<const ofdm_trailer_t*>(record.va<uint8_t>() + (bandOffsetWords + OFDM_BAND_WORDS) * 4);
    if (t->magic != OFDM_TRAILER_MAGIC || t->check != ~t->sym_lo)
        return ReadResult::NotYet; // the record's DMA is still in flight
    const uint64_t posted = Join(t->sym_lo, t->sym_hi);
    if (posted < symbol)
        return ReadResult::NotYet;
    if (posted > symbol || (t->flags & OFDM_REC_LOST))
        return ReadResult::Lost;
    const uint64_t ts = Join(t->ts_lo, t->ts_hi);

    // The trailer is DMA'd last, the band has landed: drop any of its lines the CPU fetched before (prefetch)
    pcie->DMA_SyncForCPU(record);
    const uint32_t* fft = reinterpret_cast<const uint32_t*>(record.va<uint8_t>() + bandOffsetWords * 4);
    const uint16_t* index = bandIndex.data();
    for (uint32_t j = 0; j < nbins; ++j)
    {
        const uint32_t w = fft[index[j]]; // Im_sm16 << 16 | Re_sm16
        bins[j] = complex16_t(FromSM16(w & 0xFFFF), FromSM16(w >> 16));
    }
    // Still the same symbol: the VSPA has not started overwriting the slot meanwhile
    const uint32_t doneAfter = PipeProgress(deviceStatus, perPipeStatus, channel) - symLo;
    if (doneAfter + OFDM_MAX_SYMBOLS_PER_GO > slots)
        return ReadResult::Lost;
    if (timestamp)
        *timestamp = ts;
    return ReadResult::Ready;
}

OpStatus LA9310_OFDMReceiver::GetStatus(Status& status)
{
    const volatile ofdm_status_t* v = static_cast<const volatile ofdm_status_t*>(fw->GetVSPAHIF(VSPA_MMAP_OFDM_STATUS));
    if (!v)
        return OpStatus::NotSupported;
    status.active = v->active != 0;
    status.nextSymbol = Join(v->next_sym_lo, v->next_sym_hi);
    status.nextTimestamp = Join(v->next_ts_lo, v->next_ts_hi);
    status.symbolsDone = v->symbols_done;
    status.symbolsLost = v->symbols_lost;
    status.dmaWaits = v->dma_waits;
    status.ringGaps = v->ring_gaps;
    status.shiftsApplied = v->shifts_applied;
    status.lastError = v->last_error;
    // interface 2 firmware has other data after its status
    const bool v3 = v->version == OFDM_IF_VERSION || v->version == ofdm_if_version_3;
    status.maxChannels = v3 ? v->pipes : 1;
    status.fftDeferrals = v3 ? v->fft_deferrals : 0;
    return OpStatus::Success;
}

} // namespace lime
