#ifndef LIMESUITENG_IOFDMRECEIVER_H
#define LIMESUITENG_IOFDMRECEIVER_H

#include <cstdint>

#include "limesuiteng/OpStatus.h"
#include "limesuiteng/complex.h"

namespace lime {

/// @brief OFDM demodulation in the device (CP removal + FFT) of Rx channel 0, alongside its time-domain stream.
///
/// The host anchors a symbol timeline on the Rx stream's timestamps: symbol anchorSymbol has its cyclic prefix start at
/// anchorTimestamp, the following ones follow back to back with the CP pattern of the configuration. For every symbol
/// whose FFT window (fftSize samples from windowBackoff before the end of its CP) has been received, the device posts
/// the active bins into a ring of host memory, from where Read() takes them. The time-domain stream keeps running:
/// the Rx stream of channel 0 must be streaming while the receiver is used.
///
/// Bins come out of a unitary FFT (|X|^2 summed over all bins equals |x|^2 summed over the window) of the stream's
/// samples scaled by 2^inputShift, before any phase compensation.
class IOFDMReceiver
{
  public:
    struct Config {
        uint32_t fftSize{ 1024 }; ///< Only 1024 is supported
        uint32_t activeBins{ 0 }; ///< Even, bins centred on DC that are posted (LimeSDR-Micro: at most 768)
        uint32_t cpShort{ 0 }; ///< CP length of normal symbols, in stream samples
        uint32_t cpLong{ 0 }; ///< CP length of the first symbol of every longCPPeriod symbols
        uint32_t longCPPeriod{ 7 }; ///< Symbol k has the long CP when k % longCPPeriod == 0 (7 << numerology for NR)
        uint32_t windowBackoff{ 0 }; ///< The FFT window starts this many samples before the end of the CP
        uint32_t ringSymbols{ 64 }; ///< Host ring length in symbols, power of 2: how far behind Read() can be
        uint64_t anchorTimestamp{ 0 }; ///< Rx stream timestamp of the CP start of anchorSymbol
        uint64_t anchorSymbol{ 0 }; ///< Absolute symbol index of the anchor
        /// 0..4: the device's 16-bit FFT runs on the stream's samples x 2^inputShift. Higher keeps more precision on
        /// weak signals, lower more headroom: with a 12-bit stream, 4 overflows from about -30 dBFS (rms), 2 from about
        /// -18 dBFS. 0 for a 16-bit stream.
        uint32_t inputShift{ 2 };
    };

    struct Status {
        bool active{ false };
        uint64_t nextSymbol{ 0 }; ///< Next symbol the device demodulates
        uint64_t nextTimestamp{ 0 }; ///< Stream timestamp of its CP start
        uint32_t symbolsDone{ 0 };
        uint32_t symbolsLost{ 0 }; ///< Windows that were not (or no longer) in the device's sample ring
        uint32_t dmaWaits{ 0 };
        uint32_t ringGaps{ 0 }; ///< Discontinuities of the time-domain stream seen by the device
        uint32_t shiftsApplied{ 0 };
        int32_t lastError{ 0 }; ///< OpStatus of the last command the device refused
    };

    enum class ReadResult {
        Ready, ///< bins hold the symbol
        NotYet, ///< not demodulated yet
        Lost, ///< the device could not demodulate it (window not received, or before the anchor), or the ring has moved past it
    };

    virtual ~IOFDMReceiver() {}

    /// @brief Starts (or restarts) demodulation with a new configuration and anchor.
    /// @return NotSupported for an unsupported fftSize, InvalidValue for a configuration the device refuses
    virtual OpStatus Start(const Config& config) = 0;

    /// @brief Moves the symbol timeline: from symbol fromSymbol on, every CP start is deltaSamples later. Must be issued
    /// before the device has demodulated fromSymbol, OutOfRange otherwise. Shifts accumulate.
    virtual OpStatus Shift(uint64_t fromSymbol, int32_t deltaSamples) = 0;

    /// @brief Stops demodulation.
    virtual OpStatus Stop() = 0;

    /// @brief Takes a demodulated symbol out of the host ring.
    /// @param symbol Absolute symbol index
    /// @param bins activeBins values, fftshifted: bins[j] is FFT bin (fftSize - activeBins / 2 + j) % fftSize
    /// @param timestamp If not null, receives the stream timestamp of the symbol's CP start
    virtual ReadResult Read(uint64_t symbol, complex16_t* bins, uint64_t* timestamp = nullptr) = 0;

    /// @brief Reads the device side counters.
    virtual OpStatus GetStatus(Status& status) = 0;
};

} // namespace lime

#endif
