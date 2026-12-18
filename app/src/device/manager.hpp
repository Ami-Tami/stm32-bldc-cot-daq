#pragma once
#include "common/packet.h"
#include <string>
#include <vector>
#include <functional>
#include <span>
#include <filesystem>
#include <fstream>
#include <thread>
#include <mutex>

#define MAX_PATH 260

namespace Render {
class ImGuiManager;
}

namespace Device {
class PacketParser {
   public:
    using PacketCallback = std::function<void(const packet_header_t *)>;

    PacketParser() {}
    ~PacketParser() {}

    void SetCallback(PacketCallback cb) { m_callback = cb; }
    void Feed(const std::span<const uint8_t> data);

   private:
    std::vector<uint8_t> m_buffer;
    PacketCallback m_callback = nullptr;
};

class FFTHandler {
   public:
    FFTHandler() : m_hasSpeedFFT(false) {};
    ~FFTHandler() {};

    inline void SetupFFT(size_t speedRevSize, size_t adcRevSize, size_t revCount) {
        m_speedSize = speedRevSize * revCount;
        m_adcSize = adcRevSize * revCount;

        m_speedRevSize = speedRevSize;
        m_adcRevSize = adcRevSize;
    }

    void ParseSpeed(const std::vector<double> &data);
    void ParseADC(const std::vector<uint16_t> &data);
    void CalculateFFT();

    inline bool HasSpeedFFT() const { return m_hasSpeedFFT; }

    inline const std::vector<double> GetSpeedPlot() const { return m_speedPlot; }
    const std::vector<double> GetADCPlot(int i, bool raw = false) const;

    inline const std::vector<double> &GetSpeedFFT() const {
        std::lock_guard lock(m_mutex);
        return m_speedOutput;
    }
    inline const std::vector<double> &GetADCFFT(int i) const {
        std::lock_guard lock(m_mutex);
        return m_adcOutput[i];
    }

    inline double GetSpeedAverage() const { return m_speedAverage; }

   private:
    size_t m_speedSize;
    size_t m_adcSize;
    size_t m_speedRevSize;
    size_t m_adcRevSize;

    std::vector<double> m_speedSamples;
    std::vector<double> m_speedOutput;
    std::vector<double> m_speedPlot;
    double m_speedAverage;

    std::vector<double> m_adcSamples[ADC_CHANNEL_COUNT];
    std::vector<double> m_adcOutput[ADC_CHANNEL_COUNT];
    std::vector<double> m_adcPlot[ADC_CHANNEL_COUNT];

    bool m_hasSpeedFFT;
    mutable std::mutex m_mutex;
};

class Manager {
   public:
    friend class Render::ImGuiManager;

    Manager() : m_rotationsToAnalise(20) {}
    ~Manager() { this->EndCapture(); }

    static Manager &Get() {
        static Manager instance;
        return instance;
    }

    void Init();
    void Deinit();
    void SendConfig();
    void UpdatePaths();

    void BeginCapture();
    void EndCapture();

    void ExportToCSV(bool raw = false);

    inline const FFTHandler &GetFFT() const { return m_fft; }
    inline config_t &GetConfig() { return m_deviceConfig; }

    inline const std::string &GetDeviceName() const { return m_deviceName; }
    inline uint32_t GetDeviceClock() const { return m_deviceInfo.clock; }
    inline const device_conf_t &GetDeviceInfo() const { return m_deviceInfo; }

    inline uint32_t GetEffectiveResolution(bool isADC) const {
        if (m_deviceConfig.adc_div == 0) return 0;
        else if (m_deviceConfig.encoder_resolution == 0) return 0;

        uint32_t base = m_deviceConfig.encoder_resolution;
        if (isADC) base /= m_deviceConfig.adc_div;

        return base << m_deviceConfig.encoder_mode;
    }
    inline uint32_t GetADCResolution() const { return m_adcResolution;  }

   private:
    void _ProcessPacket(const packet_header_t *header);
    void _OnDataReceive(const std::span<uint8_t> &data);

    static void _OnConnect();
    static void _OnDisconnect();
    static void __OnDataReceive(const std::span<uint8_t> &data) { Manager::Get()._OnDataReceive(data); }
    static void __ProcessPacket(const packet_header_t *header) { Manager::Get()._ProcessPacket(header); }

    PacketParser m_parser;
    FFTHandler m_fft;
    bool m_isCapturing;
    int m_rotationsToAnalise;

    std::filesystem::path m_outputPath;
    config_t m_deviceConfig;
    std::string m_deviceName = "";
    device_conf_t m_deviceInfo;
    uint32_t m_adcResolution;

    std::filesystem::path m_timerValuePath;
    std::ofstream m_timerValueFile;

    std::filesystem::path m_adcValuesPath;
    std::ofstream m_adcValuesFile;

    std::thread m_fftThread;
};
}  // namespace Device
