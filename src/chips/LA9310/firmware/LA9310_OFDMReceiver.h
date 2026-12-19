#ifndef LIME_LA9310_OFDMRECEIVER_H
#define LIME_LA9310_OFDMRECEIVER_H

#include <memory>
#include <mutex>
#include <vector>

#include "limesuiteng/IOFDMReceiver.h"
#include "comms/DMA_Buffer.h"

struct ofdm_status_t;

namespace lime {

class LA9310_FW_Impl;
class LA9310_PCIe;

/// @brief IOFDMReceiver of the LimeSDR-Micro's VSPA OFDM firmware builds (ofdm_rx_if.h): limesdr-micro-iqplayer-ofdm and
/// -ofdm-trx demodulate Rx pipe 0, limesdr-micro-iqplayer-ofdm-rx2 pipes 0 and 1 (interface 3). The VSPA DMAs one record
/// per symbol and pipe into a ring of host memory per pipe; the CPU polls the VSPA's progress, then syncs and reads the
/// record. Interface 2 firmware (one pipe) is still supported.
///
/// The VSPA keeps up with decimation by 4 at 15.36 MS/s (61.44 MS/s ADC, LimeSDR-Micro rxoversample 4), not yet with 8
/// or 2: the Rx stream's oversampling must be set accordingly.
class LA9310_OFDMReceiver : public IOFDMReceiver
{
  public:
    LA9310_OFDMReceiver(std::shared_ptr<LA9310_FW_Impl> fw, std::shared_ptr<LA9310_PCIe> pcie);
    ~LA9310_OFDMReceiver() override;

    /// @return Whether the loaded VSPA firmware has the OFDM path
    static bool IsSupported(LA9310_FW_Impl& fw);

    OpStatus Start(const Config& config) override;
    OpStatus Shift(uint64_t fromSymbol, int32_t deltaSamples) override;
    OpStatus Stop() override;
    ReadResult ReadChannel(uint64_t symbol, uint8_t channel, complex16_t* bins, uint64_t* timestamp = nullptr) override;
    OpStatus GetStatus(Status& status) override;

  private:
    OpStatus Command(uint32_t opcode, uint32_t msbData, uint32_t lsb);
    void FreeRing();

    std::shared_ptr<LA9310_FW_Impl> fw;
    std::shared_ptr<LA9310_PCIe> pcie;
    std::mutex mutex; ///< Start/Stop/Shift against each other; Read() runs without it
    DMA_Buffer ring;
    uint32_t slots{ 0 }; ///< per channel
    uint32_t channels{ 0 };
    bool perPipeStatus{ false }; ///< the firmware keeps per-pipe progress (interface 3, more than one pipe)
    bool skipStatus{ false }; ///< the firmware skips runs of lost symbols without records (interface 4, several pipes)
    uint64_t anchorSymbol{ 0 }; ///< the timeline starts there: earlier symbols are never posted
    uint32_t recordBytes{ 0 };
    uint32_t bandOffsetWords{ 0 };
    uint32_t nbins{ 0 };
    std::vector<uint16_t> bandIndex; ///< band bin j is FFT output word bandIndex[j] (bit-reversed order)
    const volatile ofdm_status_t* deviceStatus{ nullptr }; ///< VSPA DMEM, looked up by Start()
};

} // namespace lime

#endif
